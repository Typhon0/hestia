use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::time::Duration;

use chrono::{DateTime, NaiveDate, SecondsFormat, Utc};
use chrono_tz::Europe::Paris;
use futures_util::future::try_join_all;
use thiserror::Error;
use url::Url;

use crate::clock::paris_day_start_ms;
use crate::config::{normalize_influx_url, InfluxConfig};
use crate::domain::gas::{
    DHW_KW, HEAT_KW, REF_BASE_KWH, REF_SLOPE, START_KWH, TARGET_BASE_KWH, TARGET_SLOPE,
};
use crate::domain::types::DailyEnergy;

const INFLUX_TIMEOUT: Duration = Duration::from_secs(30);

#[derive(Debug, Error)]
pub enum InfluxError {
    #[error("InfluxDB returned HTTP {0}")]
    Http(u16),
    #[error("InfluxDB transport failed: {0}")]
    Transport(String),
    #[error("invalid InfluxDB CSV: {0}")]
    Csv(String),
    #[error("invalid InfluxDB date/range: {0}")]
    DateRange(String),
    #[error("invalid InfluxDB configuration: {0}")]
    Config(String),
    #[error("InfluxDB series {entity_id} failed: {source}")]
    Series {
        entity_id: &'static str,
        #[source]
        source: Box<InfluxError>,
    },
}

/// Minimal InfluxDB v2 query client. Authentication is applied per request,
/// never stored in reqwest's client-wide headers or included in `Debug`.
pub struct InfluxClient {
    client: reqwest::Client,
    config: InfluxConfig,
}

/// Daily InfluxDB aggregates used to reconstruct historical `DailyEnergy` rows.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InfluxSeries {
    pub est_kwh: BTreeMap<NaiveDate, f64>,
    pub gazpar_kwh: BTreeMap<NaiveDate, f64>,
    pub dju: BTreeMap<NaiveDate, f64>,
    pub outside_c: BTreeMap<NaiveDate, f64>,
    pub starts: BTreeMap<NaiveDate, f64>,
    pub total_hours: BTreeMap<NaiveDate, f64>,
    pub dhw_hours: BTreeMap<NaiveDate, f64>,
}

#[derive(Clone, Copy)]
enum SeriesTarget {
    EstimatedKwh,
    GazparKwh,
    Dju,
    OutsideC,
    Starts,
    TotalHours,
    DhwHours,
}

#[derive(Clone, Copy)]
struct SeriesDefinition {
    entity_id: &'static str,
    function: &'static str,
    target: SeriesTarget,
}

const SERIES_DEFINITIONS: [SeriesDefinition; 7] = [
    SeriesDefinition {
        entity_id: "gaz_kwh_jour_effectif",
        function: "max",
        target: SeriesTarget::EstimatedKwh,
    },
    SeriesDefinition {
        entity_id: "gaz_kwh_jour",
        function: "max",
        target: SeriesTarget::GazparKwh,
    },
    SeriesDefinition {
        entity_id: "gaz_dju_jour",
        function: "mean",
        target: SeriesTarget::Dju,
    },
    SeriesDefinition {
        entity_id: "vitrocrossal_300_cu3a_outside_temperature",
        function: "mean",
        target: SeriesTarget::OutsideC,
    },
    SeriesDefinition {
        entity_id: "vitrocrossal_allumages_jour",
        function: "max",
        target: SeriesTarget::Starts,
    },
    SeriesDefinition {
        entity_id: "vitrocrossal_bruleur_temps_total_jour",
        function: "max",
        target: SeriesTarget::TotalHours,
    },
    SeriesDefinition {
        entity_id: "vitrocrossal_bruleur_temps_ecs_jour",
        function: "max",
        target: SeriesTarget::DhwHours,
    },
];

impl fmt::Debug for InfluxClient {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("InfluxClient")
            .field("config", &self.config)
            .finish_non_exhaustive()
    }
}

impl InfluxClient {
    pub fn new(config: InfluxConfig) -> Result<Self, InfluxError> {
        let url = normalize_influx_url(&config.url)
            .map_err(|error| InfluxError::Config(error.to_string()))?;
        let config = InfluxConfig { url, ..config };
        let client = reqwest::Client::builder()
            .timeout(INFLUX_TIMEOUT)
            .redirect(reqwest::redirect::Policy::none())
            .build()
            .map_err(|error| InfluxError::Transport(error.to_string()))?;
        Ok(Self { client, config })
    }

    fn query_url(&self) -> Result<Url, InfluxError> {
        let mut url =
            Url::parse(&self.config.url).map_err(|error| InfluxError::Config(error.to_string()))?;
        url.set_fragment(None);
        url.set_query(None);
        {
            let mut segments = url.path_segments_mut().map_err(|_| {
                InfluxError::Config("InfluxDB URL cannot contain path segments".to_owned())
            })?;
            segments.pop_if_empty();
            for segment in ["api", "v2", "query"] {
                segments.push(segment);
            }
        }
        url.query_pairs_mut().append_pair("org", &self.config.org);
        Ok(url)
    }

    async fn query_series(
        &self,
        start_paris: NaiveDate,
        definition: &SeriesDefinition,
    ) -> Result<BTreeMap<NaiveDate, f64>, InfluxError> {
        let query = build_daily_flux_query(
            &self.config.bucket,
            definition.entity_id,
            start_paris,
            Utc::now(),
            definition.function,
        );
        if query.is_empty() {
            return Err(InfluxError::DateRange(format!(
                "cannot build a query starting at {start_paris}"
            )));
        }
        let authorization =
            reqwest::header::HeaderValue::from_str(&format!("Token {}", self.config.token))
                .map_err(|_| {
                    InfluxError::Config(
                        "InfluxDB token contains invalid header characters".to_owned(),
                    )
                })?;
        let response = self
            .client
            .post(self.query_url()?)
            .header(reqwest::header::AUTHORIZATION, authorization)
            .header(reqwest::header::CONTENT_TYPE, "application/vnd.flux")
            .header(reqwest::header::ACCEPT, "application/csv")
            .body(query)
            .send()
            .await
            .map_err(|error| InfluxError::Transport(error.to_string()))?;
        let status = response.status();
        if !status.is_success() {
            return Err(InfluxError::Http(status.as_u16()));
        }
        let raw = response
            .text()
            .await
            .map_err(|error| InfluxError::Transport(error.to_string()))?;
        Ok(parse_influx_csv(&raw))
    }

    /// Fetch every historical series concurrently so failures identify the
    /// exact entity without exposing credentials in logs or error messages.
    ///
    /// All seven daily Flux queries run at once via `try_join_all`; the
    /// per-entity `InfluxError::Series` context is attached inside each
    /// future, identical to the previous sequential loop.
    pub async fn fetch_backfill_series(
        &self,
        start_paris: NaiveDate,
    ) -> Result<InfluxSeries, InfluxError> {
        let fetched = try_join_all(SERIES_DEFINITIONS.iter().map(|definition| async move {
            let values = self
                .query_series(start_paris, definition)
                .await
                .map_err(|error| InfluxError::Series {
                    entity_id: definition.entity_id,
                    source: Box::new(error),
                })?;
            Ok((definition.target, values))
        }))
        .await?;
        let mut series = InfluxSeries::default();
        for (target, values) in fetched {
            match target {
                SeriesTarget::EstimatedKwh => series.est_kwh = values,
                SeriesTarget::GazparKwh => series.gazpar_kwh = values,
                SeriesTarget::Dju => series.dju = values,
                SeriesTarget::OutsideC => series.outside_c = values,
                SeriesTarget::Starts => series.starts = values,
                SeriesTarget::TotalHours => series.total_hours = values,
                SeriesTarget::DhwHours => series.dhw_hours = values,
            }
        }
        Ok(series)
    }
}

/// Result of merging InfluxDB history into the requested existing-day range.
/// Totals include inserted, enriched, and preserved rows; only the first two
/// groups are returned in `rows_to_upsert`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BackfillPlan {
    pub rows_to_upsert: Vec<DailyEnergy>,
    pub inserted: usize,
    pub enriched: usize,
    pub skipped: usize,
    pub sum_est_kwh: f64,
    pub sum_gazpar_kwh: f64,
    pub sum_ref_kwh: f64,
}

#[derive(Clone, Copy, Default)]
struct EstimatedEnergy {
    total: f64,
    heat: f64,
    dhw: f64,
}

#[derive(Clone, Copy)]
enum MergeOutcome {
    Inserted,
    Enriched,
    Skipped,
}

fn finite_series_value(
    values: &BTreeMap<NaiveDate, f64>,
    date: NaiveDate,
    field: &str,
) -> Option<f64> {
    match values.get(&date).copied() {
        Some(value) if value.is_finite() => Some(value),
        Some(_) => {
            tracing::warn!(%date, field, "ignoring non-finite InfluxDB backfill value");
            None
        }
        None => None,
    }
}

fn average_dju(series: &InfluxSeries, date: NaiveDate, dju_base_c: f64) -> Option<f64> {
    if let Some(dju) = finite_series_value(&series.dju, date, "gaz_dju_jour") {
        return Some(dju);
    }
    let outside = finite_series_value(
        &series.outside_c,
        date,
        "vitrocrossal_300_cu3a_outside_temperature",
    )?;
    if !dju_base_c.is_finite() {
        tracing::warn!(%date, "ignoring non-finite DJU base temperature");
        return None;
    }
    Some((dju_base_c - outside).max(0.0))
}

fn hours_to_seconds(hours: Option<f64>, field: &str, date: NaiveDate) -> f64 {
    let Some(hours) = hours else {
        return 0.0;
    };
    let seconds = (hours.max(0.0) * 3_600.0).round();
    if seconds.is_finite() {
        seconds
    } else {
        tracing::warn!(%date, field, "ignoring out-of-range InfluxDB hours");
        0.0
    }
}

fn estimate_energy(
    total_s: f64,
    dhw_s: f64,
    starts: u64,
    direct_total: Option<f64>,
) -> EstimatedEnergy {
    let heat_s = (total_s - dhw_s).max(0.0);
    let modeled_heat = heat_s / 3_600.0 * HEAT_KW + starts as f64 * START_KWH;
    let modeled_dhw = dhw_s / 3_600.0 * DHW_KW;
    match direct_total {
        Some(total) => {
            let total = total.max(0.0);
            let dhw = modeled_dhw.max(0.0).min(total);
            EstimatedEnergy {
                total,
                heat: (total - dhw).max(0.0),
                dhw,
            }
        }
        None => EstimatedEnergy {
            total: modeled_heat + modeled_dhw,
            heat: modeled_heat,
            dhw: modeled_dhw,
        },
    }
}

/// Round to 1 decimal place, matching `gas.rs`'s `round_to(value, 1)` so
/// InfluxDB-backfilled rows and live-computed rows agree exactly.
fn round_to_1(value: f64) -> f64 {
    (value * 10.0).round() / 10.0
}

fn build_influx_day(
    series: &InfluxSeries,
    date: NaiveDate,
    avg_dju: Option<f64>,
    now_ms: i64,
) -> DailyEnergy {
    let total_s = hours_to_seconds(
        finite_series_value(
            &series.total_hours,
            date,
            "vitrocrossal_bruleur_temps_total_jour",
        ),
        "vitrocrossal_bruleur_temps_total_jour",
        date,
    );
    let dhw_s = hours_to_seconds(
        finite_series_value(
            &series.dhw_hours,
            date,
            "vitrocrossal_bruleur_temps_ecs_jour",
        ),
        "vitrocrossal_bruleur_temps_ecs_jour",
        date,
    )
    .min(total_s);
    let starts = finite_series_value(&series.starts, date, "vitrocrossal_allumages_jour")
        .map(|value| value.max(0.0).round() as u64)
        .unwrap_or(0);
    let direct_total = finite_series_value(&series.est_kwh, date, "gaz_kwh_jour_effectif");
    let estimated = estimate_energy(total_s, dhw_s, starts, direct_total);
    let gazpar_kwh =
        finite_series_value(&series.gazpar_kwh, date, "gaz_kwh_jour").filter(|value| *value > 0.0);
    DailyEnergy {
        paris_date: date.format("%Y-%m-%d").to_string(),
        burner_starts: starts,
        total_burner_s: total_s,
        dhw_burner_s: dhw_s,
        heat_burner_s: (total_s - dhw_s).max(0.0),
        estimated_kwh: estimated.total,
        estimated_heat_kwh: estimated.heat,
        estimated_dhw_kwh: estimated.dhw,
        avg_dju,
        ref_kwh: avg_dju.map(|dju| round_to_1(REF_BASE_KWH + REF_SLOPE * dju)),
        target_kwh: avg_dju.map(|dju| round_to_1(TARGET_BASE_KWH + TARGET_SLOPE * dju)),
        gazpar_kwh,
        gazpar_m3: None,
        converter_factor: None,
        finalized: true,
        updated_at_ms: now_ms,
    }
}

fn fill_missing(target: &mut Option<f64>, incoming: Option<f64>) -> bool {
    if target.is_none() && incoming.is_some() {
        *target = incoming;
        true
    } else {
        false
    }
}

fn same_day_content(left: &DailyEnergy, right: &DailyEnergy) -> bool {
    let mut left = left.clone();
    let mut right = right.clone();
    left.updated_at_ms = 0;
    right.updated_at_ms = 0;
    left == right
}

fn merge_day(
    existing: Option<&DailyEnergy>,
    incoming: DailyEnergy,
    overwrite_existing: bool,
    now_ms: i64,
) -> (DailyEnergy, MergeOutcome) {
    let Some(existing) = existing else {
        return (incoming, MergeOutcome::Inserted);
    };
    if overwrite_existing {
        let mut candidate = incoming;
        // No InfluxDB series replaces these two HA-owned metadata fields.
        candidate.gazpar_m3 = existing.gazpar_m3;
        candidate.converter_factor = existing.converter_factor;
        if same_day_content(existing, &candidate) {
            return (existing.clone(), MergeOutcome::Skipped);
        }
        return (candidate, MergeOutcome::Enriched);
    }

    let mut candidate = existing.clone();
    let mut changed = false;
    changed |= fill_missing(&mut candidate.avg_dju, incoming.avg_dju);
    changed |= fill_missing(&mut candidate.ref_kwh, incoming.ref_kwh);
    changed |= fill_missing(&mut candidate.target_kwh, incoming.target_kwh);
    changed |= fill_missing(&mut candidate.gazpar_kwh, incoming.gazpar_kwh);
    if changed {
        candidate.updated_at_ms = now_ms;
        (candidate, MergeOutcome::Enriched)
    } else {
        (candidate, MergeOutcome::Skipped)
    }
}

fn series_contains(series: &InfluxSeries, date: NaiveDate) -> bool {
    [
        &series.est_kwh,
        &series.gazpar_kwh,
        &series.dju,
        &series.outside_c,
        &series.starts,
        &series.total_hours,
        &series.dhw_hours,
    ]
    .into_iter()
    .any(|values| values.contains_key(&date))
}

fn candidate_dates(
    series: &InfluxSeries,
    existing: &BTreeMap<String, DailyEnergy>,
    today_paris: NaiveDate,
) -> BTreeSet<NaiveDate> {
    let mut dates = BTreeSet::new();
    for values in [
        &series.est_kwh,
        &series.gazpar_kwh,
        &series.dju,
        &series.outside_c,
        &series.starts,
        &series.total_hours,
        &series.dhw_hours,
    ] {
        dates.extend(values.keys().copied().filter(|date| *date < today_paris));
    }
    // Existing rows supply the requested range for totals. They are never
    // overwritten unless at least one InfluxDB series actually contains them.
    for key in existing.keys() {
        match NaiveDate::parse_from_str(key, "%Y-%m-%d") {
            Ok(date) => {
                if date < today_paris {
                    dates.insert(date);
                }
            }
            Err(error) => {
                tracing::warn!(%key, %error, "ignoring invalid existing daily-energy date");
            }
        }
    }
    dates
}

fn add_to_sum(sum: &mut f64, value: f64, field: &str, date: &str) {
    if value.is_finite() {
        *sum += value;
    } else {
        tracing::warn!(%date, field, "ignoring non-finite value in backfill totals");
    }
}

fn accumulate_totals(plan: &mut BackfillPlan, day: &DailyEnergy) {
    add_to_sum(
        &mut plan.sum_est_kwh,
        day.estimated_kwh,
        "estimated_kwh",
        &day.paris_date,
    );
    if let Some(value) = day.gazpar_kwh {
        add_to_sum(
            &mut plan.sum_gazpar_kwh,
            value,
            "gazpar_kwh",
            &day.paris_date,
        );
    }
    if let Some(value) = day.ref_kwh {
        add_to_sum(&mut plan.sum_ref_kwh, value, "ref_kwh", &day.paris_date);
    }
}

/// Build a deterministic historical merge. `series` and `existing` must already
/// be limited to the requested `start_paris..today_paris` range (the runtime's
/// Flux `range(start:)` enforces the series lower bound). Totals cover that whole
/// supplied range, while dates on or after `today_paris` are always excluded.
pub fn build_backfill_rows(
    series: &InfluxSeries,
    existing: &BTreeMap<String, DailyEnergy>,
    today_paris: NaiveDate,
    dju_base_c: f64,
    overwrite_existing: bool,
    now_ms: i64,
) -> BackfillPlan {
    let mut plan = BackfillPlan::default();
    for date in candidate_dates(series, existing, today_paris) {
        let date_key = date.format("%Y-%m-%d").to_string();
        let avg_dju = average_dju(series, date, dju_base_c);
        let incoming = build_influx_day(series, date, avg_dju, now_ms);
        let has_series = series_contains(series, date);
        let (merged, outcome) = merge_day(
            existing.get(&date_key),
            incoming,
            overwrite_existing && has_series,
            now_ms,
        );
        accumulate_totals(&mut plan, &merged);
        match outcome {
            MergeOutcome::Inserted => {
                plan.inserted += 1;
                plan.rows_to_upsert.push(merged);
            }
            MergeOutcome::Enriched => {
                plan.enriched += 1;
                plan.rows_to_upsert.push(merged);
            }
            MergeOutcome::Skipped => plan.skipped += 1,
        }
    }
    plan
}

/// Return the UTC instant of a Paris calendar-day start. Noon UTC is only a
/// probe inside the requested Paris date; the existing calendar helper finds
/// the actual midnight across DST transitions.
fn paris_start_ms(date: NaiveDate) -> Option<i64> {
    let probe = date.and_hms_opt(12, 0, 0)?.and_utc().timestamp_millis();
    paris_day_start_ms(probe).ok()
}

fn escape_flux_string(raw: &str) -> String {
    let mut escaped = String::with_capacity(raw.len());
    for character in raw.chars() {
        match character {
            '\\' => escaped.push_str("\\\\"),
            '"' => escaped.push_str("\\\""),
            '\n' => escaped.push_str("\\n"),
            '\r' => escaped.push_str("\\r"),
            other => escaped.push(other),
        }
    }
    escaped
}

/// Build one daily aggregate query. An unrepresentable date returns an empty
/// string with a warning; the network client turns that into a range error.
///
/// The range carries an explicit `stop` (usually `Utc::now()`) and a
/// `|> group()` merges all tables before `aggregateWindow`, so tag changes
/// over time can never split one entity into multiple tables whose daily
/// buckets would overwrite each other.
pub fn build_daily_flux_query(
    bucket: &str,
    entity_id: &str,
    start_paris: NaiveDate,
    stop_utc: DateTime<Utc>,
    fn_name: &str,
) -> String {
    let Some(start_ms) = paris_start_ms(start_paris) else {
        tracing::warn!(%start_paris, "invalid InfluxDB backfill start date");
        return String::new();
    };
    let Some(start) = DateTime::<Utc>::from_timestamp_millis(start_ms) else {
        tracing::warn!(%start_paris, "InfluxDB backfill start is outside the UTC range");
        return String::new();
    };
    let start = start.to_rfc3339_opts(SecondsFormat::Secs, true);
    let stop = stop_utc.to_rfc3339_opts(SecondsFormat::Secs, true);
    format!(
        concat!(
            "import \"timezone\"\n",
            "option location = timezone.location(name: \"Europe/Paris\")\n",
            "from(bucket: \"{}\")\n",
            "  |> range(start: {}, stop: {})\n",
            "  |> filter(fn: (r) => r[\"entity_id\"] == \"{}\" and r[\"_field\"] == \"value\")\n",
            "  |> group()\n",
            "  |> aggregateWindow(every: 1d, fn: {}, timeSrc: \"_start\", createEmpty: false)\n",
            "  |> keep(columns: [\"_time\", \"_value\"])"
        ),
        escape_flux_string(bucket),
        start,
        stop,
        escape_flux_string(entity_id),
        fn_name
    )
}

#[derive(Clone, Copy)]
enum CsvFieldState {
    Unquoted,
    Quoted,
    Closed,
}

/// Parse one RFC4180-style row, including quoted commas and escaped `""`.
fn parse_csv_row(line: &str) -> Result<Vec<String>, String> {
    let mut fields = Vec::new();
    let mut field = String::new();
    let mut state = CsvFieldState::Unquoted;
    let mut characters = line.chars().peekable();
    while let Some(character) = characters.next() {
        match state {
            CsvFieldState::Unquoted => match character {
                ',' => fields.push(std::mem::take(&mut field)),
                '"' if field.is_empty() => state = CsvFieldState::Quoted,
                other => field.push(other),
            },
            CsvFieldState::Quoted => {
                if character == '"' {
                    if characters.peek() == Some(&'"') {
                        characters.next();
                        field.push('"');
                    } else {
                        state = CsvFieldState::Closed;
                    }
                } else {
                    field.push(character);
                }
            }
            CsvFieldState::Closed => match character {
                ',' => {
                    fields.push(std::mem::take(&mut field));
                    state = CsvFieldState::Unquoted;
                }
                '\r' if characters.peek().is_none() => {}
                _ => return Err("unexpected character after a closing quote".to_owned()),
            },
        }
    }
    if matches!(state, CsvFieldState::Quoted) {
        return Err("unterminated quoted field".to_owned());
    }
    fields.push(field);
    Ok(fields)
}

fn csv_columns(header: &[String]) -> Option<(usize, usize)> {
    let time = header.iter().position(|field| field.trim() == "_time")?;
    let value = header.iter().position(|field| field.trim() == "_value")?;
    Some((time, value))
}

/// Parse InfluxDB annotated CSV, resetting header state at each empty table
/// separator. Invalid points are skipped explicitly rather than coerced.
pub fn parse_influx_csv(raw_csv: &str) -> BTreeMap<NaiveDate, f64> {
    let mut values = BTreeMap::new();
    let mut expect_header = true;
    let mut columns = None;
    for (line_index, raw_line) in raw_csv.lines().enumerate() {
        let line = raw_line.strip_suffix('\r').unwrap_or(raw_line);
        if line.trim().is_empty() {
            expect_header = true;
            columns = None;
            continue;
        }
        if line.starts_with('#') {
            continue;
        }
        let row = match parse_csv_row(line) {
            Ok(row) => row,
            Err(error) => {
                tracing::warn!(line = line_index + 1, %error, "skipping malformed InfluxDB CSV row");
                columns = None;
                expect_header = false;
                continue;
            }
        };
        if expect_header {
            columns = csv_columns(&row);
            if columns.is_none() {
                tracing::warn!(
                    line = line_index + 1,
                    "InfluxDB CSV header lacks _time/_value"
                );
            }
            expect_header = false;
            continue;
        }
        let Some((time_index, value_index)) = columns else {
            continue;
        };
        let Some(time_raw) = row.get(time_index) else {
            tracing::warn!(line = line_index + 1, "skipping InfluxDB row without _time");
            continue;
        };
        let Some(value_raw) = row.get(value_index) else {
            tracing::warn!(
                line = line_index + 1,
                "skipping InfluxDB row without _value"
            );
            continue;
        };
        let timestamp = match DateTime::parse_from_rfc3339(time_raw.trim()) {
            Ok(timestamp) => timestamp,
            Err(error) => {
                tracing::warn!(line = line_index + 1, %error, "skipping invalid InfluxDB _time");
                continue;
            }
        };
        let value = match value_raw.trim().parse::<f64>() {
            Ok(value) if value.is_finite() => value,
            _ => {
                tracing::warn!(
                    line = line_index + 1,
                    "skipping empty/non-finite InfluxDB _value"
                );
                continue;
            }
        };
        values.insert(timestamp.with_timezone(&Paris).date_naive(), value);
    }
    values
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::InfluxConfig;
    use crate::domain::types::DailyEnergy;
    use chrono::NaiveDate;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::{TcpListener, TcpStream};
    use tokio::task::JoinHandle;

    fn date(raw: &str) -> NaiveDate {
        NaiveDate::parse_from_str(raw, "%Y-%m-%d").unwrap()
    }

    async fn read_request(stream: &mut TcpStream) -> String {
        let mut bytes = Vec::new();
        let mut buffer = [0_u8; 1024];
        let header_end = loop {
            let read = stream.read(&mut buffer).await.unwrap();
            assert!(read > 0, "client closed before sending headers");
            bytes.extend_from_slice(&buffer[..read]);
            if let Some(position) = bytes.windows(4).position(|window| window == b"\r\n\r\n") {
                break position + 4;
            }
        };
        let headers = String::from_utf8_lossy(&bytes[..header_end]).into_owned();
        let content_length = headers
            .lines()
            .find_map(|line| {
                let (name, value) = line.split_once(':')?;
                name.eq_ignore_ascii_case("content-length")
                    .then(|| value.trim().parse::<usize>().ok())?
            })
            .unwrap_or(0);
        let mut body = bytes.split_off(header_end);
        while body.len() < content_length {
            let read = stream.read(&mut buffer).await.unwrap();
            assert!(read > 0, "client closed before sending its body");
            body.extend_from_slice(&buffer[..read]);
        }
        body.truncate(content_length);
        format!("{headers}{}", String::from_utf8_lossy(&body))
    }

    async fn write_csv(stream: &mut TcpStream, value: usize) {
        let csv = format!(
            "#datatype,string,long,dateTime:RFC3339,double\r\n\
             #group,false,false,false,false\r\n\
             #default,,,,\r\n\
             ,result,table,_time,_value\r\n\
             ,,0,2026-12-19T23:00:00Z,{value}\r\n"
        );
        let response = format!(
            "HTTP/1.1 200 OK\r\nContent-Type: text/csv\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{csv}",
            csv.len()
        );
        stream.write_all(response.as_bytes()).await.unwrap();
    }

    fn spawn_series_server() -> (String, JoinHandle<()>) {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let listener = TcpListener::from_std(listener).unwrap();
        let task = tokio::spawn(async move {
            for _ in 0..SERIES_DEFINITIONS.len() {
                let (mut stream, _) = listener.accept().await.unwrap();
                let request = read_request(&mut stream).await;
                let lowercase = request.to_ascii_lowercase();
                assert!(lowercase.contains("authorization: token test-token\r\n"));
                assert!(lowercase.contains("content-type: application/vnd.flux\r\n"));
                assert!(lowercase.contains("accept: application/csv\r\n"));
                assert!(request.contains("Europe/Paris"));
                let index = SERIES_DEFINITIONS
                    .iter()
                    .position(|definition| {
                        request
                            .contains(&format!("r[\"entity_id\"] == \"{}\"", definition.entity_id))
                    })
                    .unwrap();
                write_csv(&mut stream, index + 1).await;
            }
        });
        (format!("http://{address}"), task)
    }

    #[test]
    fn flux_query_has_the_exact_paris_daily_shape() {
        // 2026-12-28T00:00:00Z
        let stop = DateTime::<Utc>::from_timestamp_millis(1_798_416_000_000).unwrap();
        let query =
            build_daily_flux_query("heating", "sensor.outside", date("2026-12-20"), stop, "max");
        let expected = concat!(
            "import \"timezone\"\n",
            "option location = timezone.location(name: \"Europe/Paris\")\n",
            "from(bucket: \"heating\")\n",
            "  |> range(start: 2026-12-19T23:00:00Z, stop: 2026-12-28T00:00:00Z)\n",
            "  |> filter(fn: (r) => r[\"entity_id\"] == \"sensor.outside\" and r[\"_field\"] == \"value\")\n",
            "  |> group()\n",
            "  |> aggregateWindow(every: 1d, fn: max, timeSrc: \"_start\", createEmpty: false)\n",
            "  |> keep(columns: [\"_time\", \"_value\"])"
        );

        assert_eq!(query, expected);
    }

    #[test]
    fn lot_b_flux_query_has_explicit_stop_and_group_before_aggregate() {
        // 2026-12-28T00:00:00Z
        let stop = DateTime::<Utc>::from_timestamp_millis(1_798_416_000_000).unwrap();
        let query = build_daily_flux_query(
            "heating",
            "sensor.outside",
            date("2026-12-20"),
            stop,
            "mean",
        );
        assert!(
            query.contains("|> range(start: 2026-12-19T23:00:00Z, stop: 2026-12-28T00:00:00Z)"),
            "missing explicit stop: {query}"
        );
        let group_at = query.find("|> group()").expect("missing |> group()");
        let aggregate_at = query
            .find("|> aggregateWindow")
            .expect("missing aggregateWindow");
        assert!(
            group_at < aggregate_at,
            "|> group() must precede |> aggregateWindow: {query}"
        );
    }

    #[test]
    fn flux_query_uses_exact_dst_aware_paris_midnights() {
        // 2026-12-28T00:00:00Z
        let stop = DateTime::<Utc>::from_timestamp_millis(1_798_416_000_000).unwrap();
        for (day, expected_start) in [
            ("2026-03-29", "2026-03-28T23:00:00Z"),
            ("2026-10-25", "2026-10-24T22:00:00Z"),
        ] {
            let query =
                build_daily_flux_query("heating", "sensor.outside", date(day), stop, "mean");
            assert!(
                query.contains(&format!("|> range(start: {expected_start}, stop:")),
                "wrong start for {day}: {query}"
            );
            assert!(query.contains("timeSrc: \"_start\""));
            assert!(query.contains("fn: mean"));
        }
    }

    #[test]
    fn flux_query_escapes_bucket_and_entity_strings() {
        // 2026-12-28T00:00:00Z
        let stop = DateTime::<Utc>::from_timestamp_millis(1_798_416_000_000).unwrap();
        let query = build_daily_flux_query(
            "he\"ating\\west",
            "sensor.out\"side\\temp",
            date("2026-12-20"),
            stop,
            "max",
        );

        assert!(query.contains(r##"from(bucket: "he\"ating\\west")"##));
        assert!(query.contains(r##"r["entity_id"] == "sensor.out\"side\\temp""##));
    }

    #[test]
    fn client_builds_an_encoded_query_url_and_redacts_debug() {
        let client = InfluxClient::new(InfluxConfig {
            url: "http://127.0.0.1:8086/root/".to_owned(),
            org: "home assistant/west".to_owned(),
            bucket: "heating".to_owned(),
            token: "client-secret".to_owned(),
        })
        .unwrap();

        let url = client.query_url().unwrap();
        let debug = format!("{client:?}");

        assert_eq!(url.path(), "/root/api/v2/query");
        assert!(url.as_str().contains("org=home+assistant%2Fwest"));
        assert!(!debug.contains("client-secret"), "leaked: {debug}");
        assert!(debug.contains("<redacted>"));
    }

    #[test]
    fn client_configuration_errors_do_not_leak_the_token() {
        let error = InfluxClient::new(InfluxConfig {
            url: "ftp://127.0.0.1:8086".to_owned(),
            org: "homeassistant".to_owned(),
            bucket: "heating".to_owned(),
            token: "never-print-this".to_owned(),
        })
        .unwrap_err()
        .to_string();

        assert!(!error.contains("never-print-this"), "leaked: {error}");
    }

    #[tokio::test]
    async fn fetch_preserves_http_errors_and_never_follows_redirects() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let listener = TcpListener::from_std(listener).unwrap();
        let server = tokio::spawn(async move {
            // Read every request before answering any of them: all seven
            // queries are in flight concurrently, and no response is sent
            // until each request arrived, so try_join_all cannot cancel the
            // remaining queries early.
            let mut streams = Vec::new();
            for _ in 0..SERIES_DEFINITIONS.len() {
                let (mut stream, _) = listener.accept().await.unwrap();
                let request = read_request(&mut stream).await;
                assert!(request.contains("Europe/Paris"));
                streams.push(stream);
            }
            let response = concat!(
                "HTTP/1.1 302 Found\r\n",
                "Location: http://127.0.0.1:0/redirected\r\n",
                "Content-Length: 0\r\n",
                "Connection: close\r\n\r\n"
            );
            for mut stream in streams {
                // The client may already have cancelled this query after the
                // first 302 surfaced; a failed write is not a test failure.
                let _ = stream.write_all(response.as_bytes()).await;
            }
        });
        let client = InfluxClient::new(InfluxConfig {
            url: format!("http://{address}"),
            org: "homeassistant".to_owned(),
            bucket: "heating".to_owned(),
            token: "test-token".to_owned(),
        })
        .unwrap();

        let error = client
            .fetch_backfill_series(date("2026-12-01"))
            .await
            .unwrap_err();
        server.await.unwrap();

        match &error {
            InfluxError::Series { entity_id, source } => {
                // With concurrent queries any of the seven series can surface
                // first; every one of them must preserve the HTTP 302.
                assert!(
                    SERIES_DEFINITIONS
                        .iter()
                        .any(|definition| definition.entity_id == *entity_id),
                    "unexpected series context: {entity_id}"
                );
                assert!(matches!(source.as_ref(), InfluxError::Http(302)));
            }
            other => panic!("unexpected error kind: {other:?}"),
        }
        assert!(!error.to_string().contains("test-token"));
    }

    #[test]
    fn annotated_multi_table_csv_maps_values_to_paris_dates() {
        let raw = r#"#datatype,string,long,string,dateTime:RFC3339,double
#group,false,false,false,false,false
#default,,,,,
,result,table,note,_time,_value
,,0,"comma,value",2026-12-19T23:00:00Z,12.5
,,0,"spring",2026-03-28T23:00:00Z,7.5
,,0,"fall",2026-10-24T22:00:00Z,8.5
,,0,"nan",2026-12-22T00:00:00Z,NaN
,,0,"inf",2026-12-22T00:00:00Z,inf
,,0,"empty",2026-12-22T00:00:00Z,
,,0,"bad time",not-a-time,1.0
,,0,"unterminated,2026-12-22T00:00:00Z,2.0

#datatype,string,long,double,string,dateTime:RFC3339
#group,false,false,false,false,false
#default,,,,,
,result,table,_value,note,_time
,,1,"42.25","escaped ""quote"", and comma",2026-12-21T12:00:00Z
,,1,"bad value",2026-12-22T12:00:00Z,not-a-number
"#;

        let values = parse_influx_csv(raw);

        assert_eq!(values.len(), 4, "unexpected values: {values:?}");
        assert_eq!(values.get(&date("2026-12-20")), Some(&12.5));
        assert_eq!(values.get(&date("2026-03-29")), Some(&7.5));
        assert_eq!(values.get(&date("2026-10-25")), Some(&8.5));
        assert_eq!(values.get(&date("2026-12-21")), Some(&42.25));
        assert!(!values.contains_key(&date("2026-12-22")));
    }

    #[tokio::test]
    async fn fetch_backfill_series_queries_all_seven_entities() {
        let (url, server) = spawn_series_server();
        let client = InfluxClient::new(InfluxConfig {
            url,
            org: "homeassistant".to_owned(),
            bucket: "heating".to_owned(),
            token: "test-token".to_owned(),
        })
        .unwrap();

        let series = client
            .fetch_backfill_series(date("2026-12-01"))
            .await
            .unwrap();
        server.await.unwrap();

        let expected = date("2026-12-20");
        assert_eq!(series.est_kwh.get(&expected), Some(&1.0));
        assert_eq!(series.gazpar_kwh.get(&expected), Some(&2.0));
        assert_eq!(series.dju.get(&expected), Some(&3.0));
        assert_eq!(series.outside_c.get(&expected), Some(&4.0));
        assert_eq!(series.starts.get(&expected), Some(&5.0));
        assert_eq!(series.total_hours.get(&expected), Some(&6.0));
        assert_eq!(series.dhw_hours.get(&expected), Some(&7.0));
    }

    #[tokio::test]
    async fn lot_c_backfill_fetches_all_seven_series_concurrently() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let listener = TcpListener::from_std(listener).unwrap();
        let server = tokio::spawn(async move {
            // Read ALL seven requests before writing ANY response: a
            // sequential client would deadlock here (it waits for response 1
            // before sending request 2), so completing proves try_join_all
            // ran the queries concurrently.
            let mut pending = Vec::new();
            for _ in 0..SERIES_DEFINITIONS.len() {
                let (mut stream, _) = listener.accept().await.unwrap();
                let request = read_request(&mut stream).await;
                let lowercase = request.to_ascii_lowercase();
                assert!(lowercase.contains("authorization: token test-token\r\n"));
                assert!(request.contains("Europe/Paris"));
                let index = SERIES_DEFINITIONS
                    .iter()
                    .position(|definition| {
                        request
                            .contains(&format!("r[\"entity_id\"] == \"{}\"", definition.entity_id))
                    })
                    .unwrap();
                pending.push((stream, index));
            }
            let mut seen: Vec<usize> = pending.iter().map(|(_, index)| *index).collect();
            seen.sort_unstable();
            assert_eq!(seen, (0..SERIES_DEFINITIONS.len()).collect::<Vec<_>>());
            for (mut stream, index) in pending {
                write_csv(&mut stream, index + 1).await;
            }
        });
        let client = InfluxClient::new(InfluxConfig {
            url: format!("http://{address}"),
            org: "homeassistant".to_owned(),
            bucket: "heating".to_owned(),
            token: "test-token".to_owned(),
        })
        .unwrap();

        let series = tokio::time::timeout(
            Duration::from_secs(10),
            client.fetch_backfill_series(date("2026-12-01")),
        )
        .await
        .expect("backfill deadlocked: the seven Flux queries did not run concurrently")
        .unwrap();
        server.await.unwrap();

        // Identical series to the sequential fetch.
        let expected = date("2026-12-20");
        assert_eq!(series.est_kwh.get(&expected), Some(&1.0));
        assert_eq!(series.gazpar_kwh.get(&expected), Some(&2.0));
        assert_eq!(series.dju.get(&expected), Some(&3.0));
        assert_eq!(series.outside_c.get(&expected), Some(&4.0));
        assert_eq!(series.starts.get(&expected), Some(&5.0));
        assert_eq!(series.total_hours.get(&expected), Some(&6.0));
        assert_eq!(series.dhw_hours.get(&expected), Some(&7.0));
    }

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-9,
            "expected {expected}, got {actual}"
        );
    }

    fn plan(
        series: &InfluxSeries,
        existing: &BTreeMap<String, DailyEnergy>,
        overwrite_existing: bool,
        now_ms: i64,
    ) -> BackfillPlan {
        build_backfill_rows(
            series,
            existing,
            date("2026-12-20"),
            18.0,
            overwrite_existing,
            now_ms,
        )
    }

    #[test]
    fn backfill_plan_excludes_today_and_uses_the_direct_ha_total() {
        let past = date("2026-12-19");
        let mut series = InfluxSeries::default();
        series.est_kwh.insert(past, 40.0);
        series.gazpar_kwh.insert(past, 35.0);
        series.dju.insert(past, 10.0);
        series.total_hours.insert(past, 2.0);
        series.dhw_hours.insert(past, 0.5);
        series.starts.insert(past, 3.0);
        series.dju.insert(date("2026-12-20"), 99.0);
        series.est_kwh.insert(date("2026-12-21"), 500.0);

        let plan = plan(&series, &BTreeMap::new(), false, 1_000);

        assert_eq!(plan.inserted, 1);
        assert_eq!(plan.enriched, 0);
        assert_eq!(plan.skipped, 0);
        assert_eq!(plan.rows_to_upsert.len(), 1);
        let row = &plan.rows_to_upsert[0];
        assert_eq!(row.paris_date, "2026-12-19");
        assert_eq!(row.burner_starts, 3);
        assert_close(row.total_burner_s, 7_200.0);
        assert_close(row.dhw_burner_s, 1_800.0);
        assert_close(row.heat_burner_s, 5_400.0);
        assert_close(row.estimated_kwh, 40.0);
        assert_close(row.estimated_dhw_kwh, 10.25);
        assert_close(row.estimated_heat_kwh, 29.75);
        assert_eq!(row.avg_dju, Some(10.0));
        assert_eq!(row.ref_kwh, Some(87.5));
        assert_eq!(row.target_kwh, Some(74.0));
        assert_eq!(row.gazpar_kwh, Some(35.0));
        assert!(row.finalized);
        assert_close(plan.sum_est_kwh, 40.0);
        assert_close(plan.sum_gazpar_kwh, 35.0);
        assert_close(plan.sum_ref_kwh, 87.5);
    }

    #[test]
    fn backfill_plan_preserves_ha_fields_and_enriches_only_missing_values() {
        let mut ha_day = DailyEnergy::empty("2026-12-19", 123);
        ha_day.burner_starts = 7;
        ha_day.total_burner_s = 1_000.0;
        ha_day.dhw_burner_s = 200.0;
        ha_day.heat_burner_s = 800.0;
        ha_day.estimated_kwh = 50.0;
        ha_day.estimated_heat_kwh = 45.0;
        ha_day.estimated_dhw_kwh = 5.0;
        ha_day.target_kwh = Some(66.0);
        ha_day.gazpar_m3 = Some(4.2);
        ha_day.converter_factor = Some(11.1);
        ha_day.finalized = true;
        let mut untouched = DailyEnergy::empty("2026-12-18", 123);
        untouched.estimated_kwh = 6.0;
        untouched.avg_dju = Some(1.0);
        untouched.ref_kwh = Some(2.0);
        untouched.target_kwh = Some(3.0);
        untouched.gazpar_kwh = Some(4.0);
        let existing = BTreeMap::from([
            (ha_day.paris_date.clone(), ha_day),
            (untouched.paris_date.clone(), untouched),
        ]);
        let mut series = InfluxSeries::default();
        let past = date("2026-12-19");
        series.dju.insert(past, 8.0);
        series.gazpar_kwh.insert(past, 42.0);
        series.total_hours.insert(past, 9.0);
        series.est_kwh.insert(past, 999.0);
        series.starts.insert(past, 10.0);

        let plan = plan(&series, &existing, false, 1_000);

        assert_eq!(plan.inserted, 0);
        assert_eq!(plan.enriched, 1);
        assert_eq!(plan.skipped, 1);
        assert_eq!(plan.rows_to_upsert.len(), 1);
        let row = &plan.rows_to_upsert[0];
        assert_eq!(row.burner_starts, 7);
        assert_close(row.total_burner_s, 1_000.0);
        assert_close(row.dhw_burner_s, 200.0);
        assert_close(row.heat_burner_s, 800.0);
        assert_close(row.estimated_kwh, 50.0);
        assert_close(row.estimated_heat_kwh, 45.0);
        assert_close(row.estimated_dhw_kwh, 5.0);
        assert_eq!(row.avg_dju, Some(8.0));
        assert_eq!(row.ref_kwh, Some(73.0));
        assert_eq!(row.target_kwh, Some(66.0));
        assert_eq!(row.gazpar_kwh, Some(42.0));
        assert_eq!(row.gazpar_m3, Some(4.2));
        assert_eq!(row.converter_factor, Some(11.1));
        assert_eq!(row.updated_at_ms, 1_000);
        assert_close(plan.sum_est_kwh, 56.0);
        assert_close(plan.sum_gazpar_kwh, 46.0);
        assert_close(plan.sum_ref_kwh, 75.0);
    }

    #[test]
    fn backfill_plan_overwrite_clamps_dhw_and_is_idempotent() {
        let mut existing_day = DailyEnergy::empty("2026-12-19", 123);
        existing_day.burner_starts = 99;
        existing_day.estimated_kwh = 999.0;
        existing_day.avg_dju = Some(1.0);
        existing_day.ref_kwh = Some(85.0);
        existing_day.target_kwh = Some(70.0);
        existing_day.gazpar_kwh = Some(30.0);
        existing_day.gazpar_m3 = Some(4.2);
        existing_day.converter_factor = Some(11.1);
        let existing = BTreeMap::from([(existing_day.paris_date.clone(), existing_day)]);
        let mut series = InfluxSeries::default();
        let past = date("2026-12-19");
        series.dju.insert(past, 10.0);
        series.gazpar_kwh.insert(past, 0.0);
        series.total_hours.insert(past, 1.0);
        series.dhw_hours.insert(past, 3.0);
        series.starts.insert(past, 2.0);

        let first = plan(&series, &existing, true, 1_000);

        assert_eq!(first.inserted, 0);
        assert_eq!(first.enriched, 1);
        assert_eq!(first.skipped, 0);
        let row = first.rows_to_upsert[0].clone();
        assert_eq!(row.burner_starts, 2);
        assert_close(row.total_burner_s, 3_600.0);
        assert_close(row.dhw_burner_s, 3_600.0);
        assert_close(row.heat_burner_s, 0.0);
        assert_close(row.estimated_heat_kwh, 0.2);
        assert_close(row.estimated_dhw_kwh, 20.5);
        assert_close(row.estimated_kwh, 20.7);
        assert_eq!(row.avg_dju, Some(10.0));
        assert_eq!(row.ref_kwh, Some(87.5));
        assert_eq!(row.target_kwh, Some(74.0));
        assert_eq!(row.gazpar_kwh, None);
        assert_eq!(row.gazpar_m3, Some(4.2));
        assert_eq!(row.converter_factor, Some(11.1));
        assert!(row.finalized);

        let merged = BTreeMap::from([(row.paris_date.clone(), row)]);
        let second = plan(&series, &merged, true, 9_999);
        assert_eq!(second.inserted, 0);
        assert_eq!(second.enriched, 0);
        assert_eq!(second.skipped, 1);
        assert!(second.rows_to_upsert.is_empty());
        assert_close(second.sum_est_kwh, 20.7);
        assert_close(second.sum_gazpar_kwh, 0.0);
        assert_close(second.sum_ref_kwh, 87.5);
    }

    #[test]
    fn backfill_plan_derives_missing_dju_from_outside_temperature() {
        let mut series = InfluxSeries::default();
        series.outside_c.insert(date("2026-12-19"), 12.5);
        series.outside_c.insert(date("2026-12-18"), 20.0);
        series.outside_c.insert(date("2026-12-17"), 0.0);
        series.dju.insert(date("2026-12-17"), 7.0);

        let plan = plan(&series, &BTreeMap::new(), false, 1_000);

        assert_eq!(plan.inserted, 3);
        let mild = plan
            .rows_to_upsert
            .iter()
            .find(|row| row.paris_date == "2026-12-19")
            .unwrap();
        assert_eq!(mild.avg_dju, Some(5.5));
        // ref/target are rounded to 1 decimal like gas.rs: 54.875 -> 54.9.
        assert_eq!(mild.ref_kwh, Some(54.9));
        assert_eq!(mild.target_kwh, Some(46.1));
        let warm = plan
            .rows_to_upsert
            .iter()
            .find(|row| row.paris_date == "2026-12-18")
            .unwrap();
        assert_eq!(warm.avg_dju, Some(0.0));
        assert_eq!(warm.ref_kwh, Some(15.0));
        assert_eq!(warm.target_kwh, Some(12.0));
        let direct = plan
            .rows_to_upsert
            .iter()
            .find(|row| row.paris_date == "2026-12-17")
            .unwrap();
        assert_eq!(direct.avg_dju, Some(7.0));
        // 65.75 -> 65.8 after 1-decimal rounding (half away from zero).
        assert_eq!(direct.ref_kwh, Some(65.8));
        assert_eq!(direct.target_kwh, Some(55.4));
    }

    #[test]
    fn lot_b_build_influx_day_rounds_ref_and_target_to_one_decimal() {
        let day = date("2026-12-19");
        let series = InfluxSeries::default();

        // 15.0 + 7.25 * 3.333 = 39.16425 -> 39.2
        // 12.0 + 6.20 * 3.333 = 32.6646  -> 32.7
        let row = build_influx_day(&series, day, Some(3.333), 1_000);
        assert_eq!(row.ref_kwh, Some(39.2));
        assert_eq!(row.target_kwh, Some(32.7));

        // Values already exact at 1 decimal are unchanged.
        let row = build_influx_day(&series, day, Some(10.0), 1_000);
        assert_eq!(row.ref_kwh, Some(87.5));
        assert_eq!(row.target_kwh, Some(74.0));

        // No DJU -> no reference values at all.
        let row = build_influx_day(&series, day, None, 1_000);
        assert_eq!(row.ref_kwh, None);
        assert_eq!(row.target_kwh, None);
    }
}
