//! One-shot seeding of persisted engine state from Home Assistant history.

use std::collections::{BTreeMap, BTreeSet};

use anyhow::{Context, Result};
use chrono::{Duration as ChronoDuration, TimeZone, Timelike};
use chrono_tz::Europe::Paris;

use crate::clock::{paris_date, paris_datetime, Clock, SystemClock};
use crate::config::Config;
use crate::domain::model::{EngineState, WorldSnapshot};
use crate::domain::telemetry;
use crate::domain::types::{BinaryInterval, DailyEnergy, IntervalKind, TempSample};
use crate::ha::decoder;
use crate::ha::rest_client::{HaStateHistoryPoint, RestClient};
use crate::ha::ws_client::WsClient;
use crate::store::queries::WINDOW_24H_MS;
use crate::store::StoreActor;

use super::{format_timestamp, load_state, persist_state, InstanceLock};

const OUTSIDE_TEMPERATURE_ENTITY: &str = "sensor.vitrocrossal_300_cu3a_outside_temperature";
const BURNER_ENTITY: &str = "binary_sensor.vitrocrossal_300_cu3a_burner";
const DHW_CHARGING_ENTITY: &str = "binary_sensor.vitrocrossal_300_cu3a_dhw_charging";

#[derive(Default)]
struct HistorySeed {
    outside_ok: bool,
    binary_ok: bool,
    outside: Vec<HaStateHistoryPoint>,
    binary: Vec<HaStateHistoryPoint>,
}

#[derive(Default)]
struct SeedSummary {
    temp_samples: usize,
    intervals: usize,
    daily_rows: usize,
    first_charge_done_latched: bool,
}

/// One-shot helper seed. Existing SQLite state, especially an active boost,
/// is loaded first and is never replaced by a boot-time default.
pub async fn seed_from_ha(config: Config) -> Result<()> {
    // Hold the guard through store shutdown; contention fails before any I/O.
    let _instance_lock =
        InstanceLock::acquire(&config.sqlite_path).context("acquire seed instance lock")?;
    let ws = WsClient::new(config.ha_ws_url.clone(), config.ha_token.clone());
    ws.connect().await.context("HA websocket seed connection")?;
    let result = async {
        let states = ws.get_states().await.context("HA seed get_states")?;
        let snapshot = decoder::snapshot_from_states(&states);
        let store = StoreActor::open(&config.sqlite_path).context("open seed store")?;
        let now = SystemClock.now_ms();
        let mut state = load_state(&store, now).await?;
        state.observe_ha_transitions(&snapshot);
        state.seed_helpers_from_snapshot(&snapshot);

        let rest = RestClient::new(config.ha_url.clone(), config.ha_token.clone());
        let end_iso = format_timestamp(now)?;
        let mut history = HistorySeed::default();
        let outside_start_iso = format_timestamp(now.saturating_sub(WINDOW_24H_MS))?;
        match rest
            .get_history_period(
                &outside_start_iso,
                &end_iso,
                &[OUTSIDE_TEMPERATURE_ENTITY],
            )
            .await
        {
            Ok(groups) => {
                history.outside_ok = true;
                history.outside = groups.into_iter().flatten().collect();
            }
            Err(error) => {
                tracing::warn!(%error, "outside history unavailable; using current sample");
            }
        }

        let binary_start_iso = format_timestamp(seed_window_start_ms(now)?)?;
        match rest
            .get_history_period(
                &binary_start_iso,
                &end_iso,
                &[BURNER_ENTITY, DHW_CHARGING_ENTITY],
            )
            .await
        {
            Ok(groups) => {
                history.binary_ok = true;
                history.binary = groups.into_iter().flatten().collect();
            }
            Err(error) => {
                tracing::warn!(%error, "binary history unavailable; using official daily fallbacks");
            }
        }

        let summary = apply_history_seed(&store, &mut state, &snapshot, &history, now).await?;
        println!(
            "seed-from-ha: temp_samples={} intervals={} daily_rows={} first_charge_done_latched={}",
            summary.temp_samples,
            summary.intervals,
            summary.daily_rows,
            summary.first_charge_done_latched
        );
        store.shutdown().await.context("seed store shutdown")?;
        Ok(())
    }
    .await;
    let disconnect = ws.disconnect().await;
    match (result, disconnect) {
        (Err(error), _) => Err(error),
        (Ok(()), Err(error)) => Err(error.into()),
        (Ok(()), Ok(())) => Ok(()),
    }
}

/// Build the optional one-shot outside sample without admitting NaN or infinity.
fn outside_seed_sample(
    snapshot: &WorldSnapshot,
    now_ms: i64,
) -> Option<crate::domain::types::TempSample> {
    let temperature = snapshot.outside_temperature.finite()?;
    Some(TempSample::new("outside", now_ms, temperature))
}

fn seed_window_start_ms(now_ms: i64) -> Result<i64> {
    let local = paris_datetime(now_ms).context("seed current time")?;
    let yesterday = local
        .date_naive()
        .checked_add_signed(ChronoDuration::days(-1))
        .context("seed yesterday date")?;
    let midnight = yesterday
        .and_hms_opt(0, 0, 0)
        .context("seed yesterday midnight")?;
    Paris
        .from_local_datetime(&midnight)
        .earliest()
        .map(|datetime| datetime.timestamp_millis())
        .context("seed yesterday midnight occurrence")
}

fn paris_date_offset(now_ms: i64, days: i64) -> Result<String> {
    let local = paris_datetime(now_ms).context("seed current time")?;
    let date = local
        .date_naive()
        .checked_add_signed(ChronoDuration::days(days))
        .context("seed daily date offset")?;
    Ok(date.format("%Y-%m-%d").to_string())
}

/// Convert valid history into sorted samples, retaining only the latest
/// pre-window anchor needed by the trailing-24 h zero-order-hold integrator.
fn outside_history_samples(
    points: &[HaStateHistoryPoint],
    start_ms: i64,
    end_ms: i64,
) -> Vec<TempSample> {
    let mut samples: Vec<TempSample> = points
        .iter()
        .filter(|point| point.entity_id == OUTSIDE_TEMPERATURE_ENTITY)
        .filter(|point| point.last_changed_ms <= end_ms)
        .filter_map(|point| match point.state.trim().parse::<f64>() {
            Ok(value) if value.is_finite() => {
                Some(TempSample::new("outside", point.last_changed_ms, value))
            }
            _ => {
                tracing::warn!(
                    timestamp_ms = point.last_changed_ms,
                    "skipping non-numeric outside-temperature history point"
                );
                None
            }
        })
        .collect();
    samples.sort_by_key(|sample| sample.ts_ms);
    samples.dedup_by_key(|sample| sample.ts_ms);
    if let Some(anchor) = samples.iter().rposition(|sample| sample.ts_ms <= start_ms) {
        samples = samples.split_off(anchor);
    }
    samples
}

/// Reconstruct one binary entity's intervals without bridging invalid gaps.
fn reconstruct_binary_intervals(
    kind: IntervalKind,
    points: &[HaStateHistoryPoint],
    start_ms: i64,
    end_ms: i64,
) -> Vec<BinaryInterval> {
    let entity_id = match kind {
        IntervalKind::Burner => BURNER_ENTITY,
        IntervalKind::DhwCharging => DHW_CHARGING_ENTITY,
    };
    let mut points: Vec<&HaStateHistoryPoint> = points
        .iter()
        .filter(|point| point.entity_id == entity_id && point.last_changed_ms <= end_ms)
        .collect();
    points.sort_by_key(|point| point.last_changed_ms);

    let mut intervals = Vec::new();
    let mut current: Option<bool> = None;
    let mut open_started_ms: Option<i64> = None;
    for point in points {
        let timestamp_ms = point.last_changed_ms;
        let value = match point.state.trim().to_ascii_lowercase().as_str() {
            "on" => Some(true),
            "off" => Some(false),
            _ => {
                tracing::warn!(
                    entity_id,
                    timestamp_ms,
                    state = %point.state,
                    "invalid binary history state closes the certain interval"
                );
                None
            }
        };
        let Some(value) = value else {
            if let Some(opened_ms) = open_started_ms.take() {
                push_clipped_interval(
                    &mut intervals,
                    kind,
                    opened_ms,
                    Some(timestamp_ms),
                    start_ms,
                    end_ms,
                );
            }
            current = None;
            continue;
        };

        match current {
            None => {
                current = Some(value);
                if value {
                    open_started_ms = Some(timestamp_ms.max(start_ms));
                }
            }
            Some(previous) if previous == value => {}
            Some(_) => {
                if let Some(opened_ms) = open_started_ms.take() {
                    push_clipped_interval(
                        &mut intervals,
                        kind,
                        opened_ms,
                        Some(timestamp_ms),
                        start_ms,
                        end_ms,
                    );
                }
                current = Some(value);
                if value {
                    open_started_ms = Some(timestamp_ms.max(start_ms));
                }
            }
        }
    }
    if let Some(opened_ms) = open_started_ms {
        push_clipped_interval(&mut intervals, kind, opened_ms, None, start_ms, end_ms);
    }
    intervals
}

fn push_clipped_interval(
    intervals: &mut Vec<BinaryInterval>,
    kind: IntervalKind,
    started_at_ms: i64,
    ended_at_ms: Option<i64>,
    window_start_ms: i64,
    window_end_ms: i64,
) {
    let started_at_ms = started_at_ms.max(window_start_ms);
    let ended_at_ms = ended_at_ms.map(|timestamp| timestamp.min(window_end_ms));
    if started_at_ms >= window_end_ms {
        return;
    }
    if ended_at_ms.is_some_and(|end| end <= started_at_ms) {
        return;
    }
    intervals.push(BinaryInterval {
        kind,
        started_at_ms,
        ended_at_ms,
    });
}

/// Merge history without replacing an existing observation or creating two opens.
fn merge_seed_interval(state: &mut EngineState, interval: BinaryInterval) {
    if state.binary_intervals.iter().any(|existing| {
        existing.kind == interval.kind && existing.started_at_ms == interval.started_at_ms
    }) {
        return;
    }
    if interval.ended_at_ms.is_none()
        && state
            .binary_intervals
            .iter()
            .any(|existing| existing.kind == interval.kind && existing.ended_at_ms.is_none())
    {
        return;
    }
    state.binary_intervals.push(interval);
    state.binary_intervals.sort_by(|left, right| {
        left.started_at_ms
            .cmp(&right.started_at_ms)
            .then_with(|| left.kind.as_str().cmp(right.kind.as_str()))
    });
}

/// Seed an official daily value without overwriting an existing telemetry estimate.
fn seed_official_daily_energy(state: &mut EngineState, paris_date: &str, value: f64, now_ms: i64) {
    if !value.is_finite() {
        tracing::warn!(paris_date, "skipping non-finite official daily energy");
        return;
    }
    if let Some(day) = state.daily_energy.get_mut(paris_date) {
        day.gazpar_kwh = Some(value);
        if day.updated_at_ms == 0 {
            day.estimated_kwh = value;
            day.updated_at_ms = now_ms;
            day.finalized = paris_date != crate::clock::paris_date(now_ms);
        }
        return;
    }
    let mut day = DailyEnergy::empty(paris_date, now_ms);
    day.estimated_kwh = value;
    day.gazpar_kwh = Some(value);
    day.finalized = paris_date != crate::clock::paris_date(now_ms);
    state.daily_energy.insert(paris_date.to_owned(), day);
}

/// Latch today's completed first DHW charge during the evening seed window.
///
/// Returns `true` only when this call newly records today's Paris date.
pub fn latch_first_charge_done_date(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    dhw_burner_h_today: Option<f64>,
) -> bool {
    let Ok(local) = paris_datetime(now_ms) else {
        return false;
    };
    let seconds = local.hour() * 3_600 + local.minute() * 60 + local.second();
    if !(19 * 3_600 + 5 * 60..22 * 3_600).contains(&seconds) {
        return false;
    }
    let target = match snapshot.dhw_target.valid() {
        Some(target) if target.is_finite() => *target,
        _ => return false,
    };
    if target > 15.0 || !matches!(snapshot.dhw_charging.valid(), Some(false)) {
        return false;
    }
    let hours = dhw_burner_h_today.or_else(|| snapshot.dhw_burner_h_today.valid().copied());
    let Some(hours) = hours.filter(|hours| hours.is_finite()) else {
        return false;
    };
    if hours < 0.25 {
        return false;
    }
    let today = local.format("%Y-%m-%d").to_string();
    if state.first_charge_done_date.as_deref() == Some(today.as_str()) {
        return false;
    }
    state.first_charge_done_date = Some(today);
    true
}

fn has_valid_binary_points(points: &[HaStateHistoryPoint], entity_id: &str) -> bool {
    points.iter().any(|point| {
        point.entity_id == entity_id
            && (point.state.trim().eq_ignore_ascii_case("on")
                || point.state.trim().eq_ignore_ascii_case("off"))
    })
}

/// Apply fetched history to both the in-memory engine state and SQLite.
async fn apply_history_seed(
    store: &StoreActor,
    state: &mut EngineState,
    snapshot: &WorldSnapshot,
    history: &HistorySeed,
    now_ms: i64,
) -> Result<SeedSummary> {
    let mut summary = SeedSummary::default();
    let mut daily_dates = BTreeSet::new();
    let window_start_ms = seed_window_start_ms(now_ms)?;

    let mut samples = BTreeMap::new();
    if history.outside_ok {
        for sample in outside_history_samples(
            &history.outside,
            now_ms.saturating_sub(WINDOW_24H_MS),
            now_ms,
        ) {
            samples.insert(sample.ts_ms, sample);
        }
    }
    if let Some(sample) = outside_seed_sample(snapshot, now_ms) {
        samples.insert(sample.ts_ms, sample);
    }
    for sample in samples.into_values() {
        state.record_temp_sample(sample.clone());
        store
            .temp_insert(sample)
            .await
            .context("seed outside temperature history")?;
        summary.temp_samples += 1;
    }

    let mut db_intervals = Vec::new();
    for stored in store
        .intervals_between(None, window_start_ms, now_ms)
        .await
        .context("load existing seed intervals")?
    {
        let interval = stored.to_domain();
        merge_seed_interval(state, interval.clone());
        db_intervals.push(interval);
    }

    let binary_usable = history.binary_ok
        && has_valid_binary_points(&history.binary, BURNER_ENTITY)
        && has_valid_binary_points(&history.binary, DHW_CHARGING_ENTITY);
    if binary_usable {
        for kind in [IntervalKind::Burner, IntervalKind::DhwCharging] {
            for interval in
                reconstruct_binary_intervals(kind, &history.binary, window_start_ms, now_ms)
            {
                if db_intervals.iter().any(|existing| {
                    existing.kind == interval.kind
                        && existing.started_at_ms == interval.started_at_ms
                }) {
                    continue;
                }
                if interval.ended_at_ms.is_none()
                    && db_intervals.iter().any(|existing| {
                        existing.kind == interval.kind && existing.ended_at_ms.is_none()
                    })
                {
                    continue;
                }
                store
                    .interval_insert(interval.clone(), "history")
                    .await
                    .context("insert seed binary interval")?;
                db_intervals.push(interval.clone());
                merge_seed_interval(state, interval);
                summary.intervals += 1;
            }
        }
        if let Some(rows) = telemetry::recompute_seed_daily_energy(state, now_ms) {
            for day in rows {
                daily_dates.insert(day.paris_date.clone());
                store
                    .daily_upsert(day)
                    .await
                    .context("persist recomputed seed daily energy")?;
            }
        }
        // Mark fetched binary history as prior observation for the cold-start
        // guard, including a legitimately zero-consumption day. The generic
        // evaluation timestamp alone is never evidence of burner history.
        state.zero_history_date = Some(paris_date(now_ms));
        state.last_evaluation_ms = Some(now_ms);
    }

    let today = paris_date(now_ms);
    let yesterday = paris_date_offset(now_ms, -1)?;
    if !binary_usable {
        if let Some(value) = snapshot.gaz_kwh_hier.finite() {
            seed_official_daily_energy(state, &yesterday, value, now_ms);
            let day = state
                .daily_energy
                .get(&yesterday)
                .cloned()
                .context("seed yesterday official energy")?;
            daily_dates.insert(yesterday.clone());
            store.daily_upsert(day).await.context("persist yesterday")?;
        }
    }
    for (date, reading) in [
        (paris_date_offset(now_ms, -2)?, &snapshot.gaz_kwh_avant_hier),
        (paris_date_offset(now_ms, -3)?, &snapshot.gaz_kwh_j_3),
    ] {
        if let Some(value) = reading.finite() {
            seed_official_daily_energy(state, &date, value, now_ms);
            let day = state
                .daily_energy
                .get(&date)
                .cloned()
                .context("seed official daily energy")?;
            daily_dates.insert(date.clone());
            store
                .daily_upsert(day)
                .await
                .context("persist official day")?;
        }
    }

    let dhw_burner_h_today = state
        .daily_energy
        .get(&today)
        .map(|day| day.dhw_burner_s / 3_600.0)
        .filter(|hours| *hours > 0.0);
    summary.first_charge_done_latched =
        latch_first_charge_done_date(snapshot, state, now_ms, dhw_burner_h_today);
    persist_state(store, state, now_ms).await?;
    summary.daily_rows = daily_dates.len();
    Ok(summary)
}

#[cfg(test)]
mod tests {
    use super::super::tests::paris_ms;
    use super::super::ENGINE_STATE_KEY;
    use super::*;
    use crate::domain::engine;
    use crate::domain::types::SensorReading;
    use std::time::Duration;

    fn history_point(entity_id: &str, state: &str, last_changed_ms: i64) -> HaStateHistoryPoint {
        HaStateHistoryPoint {
            entity_id: entity_id.to_owned(),
            state: state.to_owned(),
            last_changed_ms,
        }
    }

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    #[tokio::test]
    async fn seed_from_ha_rejects_active_instance_lock_before_network_or_store() {
        let root = std::env::temp_dir().join(format!(
            "hestia-seed-lock-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        let sqlite_path = root.join("hestia.db");
        let held = InstanceLock::acquire(&sqlite_path).unwrap();
        let config = Config::from_lookup(|key| match key {
            "HA_URL" => Some("http://127.0.0.1:9".to_owned()),
            "HA_WS_URL" => Some("ws://127.0.0.1:9/api/websocket".to_owned()),
            "HA_TOKEN" => Some("dummy".to_owned()),
            "MQTT_HOST" => Some("127.0.0.1".to_owned()),
            "HESTIA_SQLITE_PATH" => Some(sqlite_path.to_string_lossy().into_owned()),
            _ => None,
        })
        .unwrap();

        let error = tokio::time::timeout(Duration::from_secs(2), seed_from_ha(config))
            .await
            .expect("seed lock contention was not rejected promptly")
            .unwrap_err();
        let message = format!("{error:#}");
        assert!(message.contains("acquire seed instance lock"), "{message}");
        assert!(message.contains("another hestiad process"), "{message}");
        assert!(!sqlite_path.exists(), "seed opened SQLite before locking");

        drop(held);
        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn outside_seed_sample_rejects_non_finite_temperatures() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut snapshot = WorldSnapshot::default();
            snapshot.outside_temperature = SensorReading::Valid(value);
            assert!(outside_seed_sample(&snapshot, 1).is_none());
        }

        let mut snapshot = WorldSnapshot::default();
        snapshot.outside_temperature = SensorReading::Valid(4.5);
        let sample = outside_seed_sample(&snapshot, 1).unwrap();
        assert_eq!(sample.sensor_key, "outside");
        assert_eq!(sample.ts_ms, 1);
        assert_eq!(sample.temp_c, 4.5);
    }

    #[test]
    fn outside_history_samples_are_finite_sorted_and_keep_the_latest_anchor() {
        let start = paris_ms("2026-12-20", "12:00:00");
        let end = paris_ms("2026-12-21", "12:00:00");
        let points = vec![
            history_point(
                "sensor.vitrocrossal_300_cu3a_outside_temperature",
                "100",
                start - 2_000,
            ),
            history_point(
                "sensor.vitrocrossal_300_cu3a_outside_temperature",
                "99",
                start - 1,
            ),
            history_point(
                "sensor.vitrocrossal_300_cu3a_outside_temperature",
                "6.5",
                start + 1_000,
            ),
            history_point(
                "sensor.vitrocrossal_300_cu3a_outside_temperature",
                "NaN",
                start + 2_000,
            ),
            history_point("sensor.other", "100", start + 3_000),
            history_point(
                "sensor.vitrocrossal_300_cu3a_outside_temperature",
                "7.5",
                end,
            ),
            history_point(
                "sensor.vitrocrossal_300_cu3a_outside_temperature",
                "inf",
                end + 1,
            ),
        ];

        let samples = outside_history_samples(&points, start, end);

        assert_eq!(samples.len(), 3);
        assert_eq!(samples[0].temp_c, 99.0);
        assert_eq!(samples[0].ts_ms, start - 1);
        assert_eq!(samples[1].temp_c, 6.5);
        assert_eq!(samples[1].ts_ms, start + 1_000);
        assert_eq!(samples[2].temp_c, 7.5);
        assert_eq!(samples[2].ts_ms, end);
        assert!(samples.iter().all(|sample| sample.sensor_key == "outside"));
    }

    #[test]
    fn binary_history_reconstructs_closed_and_open_intervals() {
        let start = paris_ms("2026-12-21", "00:00:00");
        let end = paris_ms("2026-12-21", "20:00:00");
        let entity = "binary_sensor.vitrocrossal_300_cu3a_burner";
        let points = vec![
            history_point(entity, "off", start - 3_600_000),
            history_point(entity, "on", paris_ms("2026-12-21", "10:00:00")),
            history_point(entity, "off", paris_ms("2026-12-21", "10:30:00")),
            history_point(entity, "on", paris_ms("2026-12-21", "19:00:00")),
        ];

        let intervals = reconstruct_binary_intervals(IntervalKind::Burner, &points, start, end);

        assert_eq!(intervals.len(), 2);
        assert_eq!(
            intervals[0].started_at_ms,
            paris_ms("2026-12-21", "10:00:00")
        );
        assert_eq!(
            intervals[0].ended_at_ms,
            Some(paris_ms("2026-12-21", "10:30:00"))
        );
        assert_eq!(
            intervals[1].started_at_ms,
            paris_ms("2026-12-21", "19:00:00")
        );
        assert_eq!(intervals[1].ended_at_ms, None);

        let clipped = reconstruct_binary_intervals(
            IntervalKind::Burner,
            &[
                history_point(entity, "on", start - 3_600_000),
                history_point(entity, "off", start + 3_600_000),
            ],
            start,
            end,
        );
        assert_eq!(clipped.len(), 1);
        assert_eq!(clipped[0].started_at_ms, start);
        assert_eq!(clipped[0].ended_at_ms, Some(start + 3_600_000));
    }

    #[test]
    fn binary_history_does_not_bridge_unknown_gaps() {
        let start = paris_ms("2026-12-21", "00:00:00");
        let end = paris_ms("2026-12-21", "20:00:00");
        let entity = "binary_sensor.vitrocrossal_300_cu3a_burner";
        let points = vec![
            history_point(entity, "on", paris_ms("2026-12-21", "10:00:00")),
            history_point(entity, "unavailable", paris_ms("2026-12-21", "11:00:00")),
            history_point(entity, "off", paris_ms("2026-12-21", "12:00:00")),
            history_point(entity, "on", paris_ms("2026-12-21", "13:00:00")),
        ];

        let intervals = reconstruct_binary_intervals(IntervalKind::Burner, &points, start, end);

        assert_eq!(intervals.len(), 2);
        assert_eq!(
            intervals[0].ended_at_ms,
            Some(paris_ms("2026-12-21", "11:00:00"))
        );
        assert_eq!(
            intervals[1].started_at_ms,
            paris_ms("2026-12-21", "13:00:00")
        );
        assert_eq!(intervals[1].ended_at_ms, None);
    }

    #[test]
    fn seed_interval_merge_preserves_existing_open_intervals() {
        let mut state = EngineState::default();
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, 100));

        merge_seed_interval(
            &mut state,
            BinaryInterval {
                kind: IntervalKind::Burner,
                started_at_ms: 100,
                ended_at_ms: Some(200),
            },
        );
        merge_seed_interval(&mut state, BinaryInterval::new(IntervalKind::Burner, 300));
        merge_seed_interval(
            &mut state,
            BinaryInterval {
                kind: IntervalKind::Burner,
                started_at_ms: 400,
                ended_at_ms: Some(500),
            },
        );

        assert_eq!(state.binary_intervals.len(), 2);
        assert_eq!(state.binary_intervals[0].started_at_ms, 100);
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert_eq!(state.binary_intervals[1].started_at_ms, 400);
    }

    #[test]
    fn official_daily_seed_preserves_existing_telemetry_estimates() {
        let now = paris_ms("2026-12-21", "12:00:00");
        let mut state = EngineState::default();

        seed_official_daily_energy(&mut state, "2026-12-19", 42.0, now);
        let seeded = state.daily_energy.get("2026-12-19").unwrap();
        assert_eq!(seeded.estimated_kwh, 42.0);
        assert_eq!(seeded.gazpar_kwh, Some(42.0));
        assert!(seeded.finalized);

        let mut existing = DailyEnergy::empty("2026-12-20", 123);
        existing.estimated_kwh = 35.0;
        state.daily_energy.insert("2026-12-20".to_owned(), existing);
        seed_official_daily_energy(&mut state, "2026-12-20", 42.0, now);
        let existing = state.daily_energy.get("2026-12-20").unwrap();
        assert_eq!(existing.estimated_kwh, 35.0);
        assert_eq!(existing.gazpar_kwh, Some(42.0));
        assert_eq!(existing.updated_at_ms, 123);
    }

    #[tokio::test]
    async fn apply_history_seed_persists_samples_intervals_daily_rows_and_latch() {
        let store = StoreActor::open(":memory:").unwrap();
        let now = paris_ms("2026-12-21", "20:58:00");
        let start = paris_ms("2026-12-20", "00:00:00");
        let mut snapshot = WorldSnapshot {
            outside_temperature: valid(5.0),
            burner: valid(true),
            dhw_charging: valid(false),
            dhw_target: valid(10.0),
            gaz_kwh_hier: valid(50.0),
            gaz_kwh_avant_hier: valid(40.0),
            gaz_kwh_j_3: valid(30.0),
            ..WorldSnapshot::default()
        };
        snapshot.dhw_burner_h_today = SensorReading::Unknown;
        let history = HistorySeed {
            outside_ok: true,
            binary_ok: true,
            outside: vec![
                history_point(OUTSIDE_TEMPERATURE_ENTITY, "4.0", now - 7_200_000),
                history_point(OUTSIDE_TEMPERATURE_ENTITY, "6.0", now - 3_600_000),
            ],
            binary: vec![
                history_point(BURNER_ENTITY, "off", start - 3_600_000),
                history_point(DHW_CHARGING_ENTITY, "off", start - 3_600_000),
                history_point(BURNER_ENTITY, "on", paris_ms("2026-12-21", "19:00:00")),
                history_point(
                    DHW_CHARGING_ENTITY,
                    "on",
                    paris_ms("2026-12-21", "19:00:00"),
                ),
                history_point(BURNER_ENTITY, "off", paris_ms("2026-12-21", "19:30:00")),
                history_point(
                    DHW_CHARGING_ENTITY,
                    "off",
                    paris_ms("2026-12-21", "19:30:00"),
                ),
                history_point(BURNER_ENTITY, "on", paris_ms("2026-12-21", "20:30:00")),
            ],
        };
        let mut state = EngineState::default();

        let summary = apply_history_seed(&store, &mut state, &snapshot, &history, now)
            .await
            .unwrap();

        assert_eq!(summary.temp_samples, 3);
        assert_eq!(summary.intervals, 3);
        assert_eq!(summary.daily_rows, 4);
        assert!(summary.first_charge_done_latched);
        assert_eq!(state.temp_samples.len(), 3);
        assert_eq!(state.binary_intervals.len(), 3);
        assert_eq!(
            state
                .binary_intervals
                .iter()
                .filter(|interval| interval.kind == IntervalKind::Burner
                    && interval.ended_at_ms.is_none())
                .count(),
            1
        );
        assert_eq!(state.first_charge_done_date.as_deref(), Some("2026-12-21"));
        assert_eq!(
            store
                .temp_between("outside", now - 86_400_000, now + 1)
                .await
                .unwrap()
                .len(),
            3
        );
        assert_eq!(
            store
                .intervals_between(None, start, now + 1)
                .await
                .unwrap()
                .len(),
            3
        );
        let official = store.daily_get("2026-12-19").await.unwrap().unwrap();
        assert_eq!(official.estimated_kwh, 40.0);
        assert_eq!(official.gazpar_kwh, Some(40.0));
        let today = store.daily_get("2026-12-21").await.unwrap().unwrap();
        assert!(today.dhw_burner_s >= 1_800.0);
        assert!(store.kv_get(ENGINE_STATE_KEY).await.unwrap().is_some());
        store.shutdown().await.unwrap();
    }

    #[tokio::test]
    async fn apply_history_seed_falls_back_to_current_point_and_official_days() {
        let store = StoreActor::open(":memory:").unwrap();
        let now = paris_ms("2026-12-21", "12:00:00");
        let snapshot = WorldSnapshot {
            outside_temperature: valid(5.0),
            gaz_kwh_hier: valid(50.0),
            gaz_kwh_avant_hier: valid(40.0),
            gaz_kwh_j_3: valid(30.0),
            ..WorldSnapshot::default()
        };
        let mut state = EngineState::default();

        let summary =
            apply_history_seed(&store, &mut state, &snapshot, &HistorySeed::default(), now)
                .await
                .unwrap();

        assert_eq!(summary.temp_samples, 1);
        assert_eq!(summary.intervals, 0);
        assert_eq!(summary.daily_rows, 3);
        assert!(!summary.first_charge_done_latched);
        assert_eq!(state.temp_samples.len(), 1);
        assert!(state.binary_intervals.is_empty());
        assert!(!state.daily_energy.contains_key("2026-12-21"));
        assert_eq!(
            state.daily_energy.get("2026-12-20").unwrap().estimated_kwh,
            50.0
        );
        store.shutdown().await.unwrap();
    }

    #[tokio::test]
    async fn all_off_seed_history_backs_zero_without_an_evaluation_timestamp() {
        let store = StoreActor::open(":memory:").unwrap();
        let now = paris_ms("2026-12-21", "12:00:00");
        let start = seed_window_start_ms(now).unwrap();
        let snapshot = WorldSnapshot {
            outside_temperature: valid(5.0),
            dju_base_temperature: valid(18.0),
            burner: valid(false),
            dhw_charging: valid(false),
            gaz_kwh_jour: SensorReading::Unknown,
            ..WorldSnapshot::default()
        };
        let history = HistorySeed {
            binary_ok: true,
            binary: vec![
                history_point(BURNER_ENTITY, "off", start),
                history_point(DHW_CHARGING_ENTITY, "off", start),
            ],
            ..HistorySeed::default()
        };
        let mut state = EngineState::default();

        let summary = apply_history_seed(&store, &mut state, &snapshot, &history, now)
            .await
            .unwrap();
        assert_eq!(summary.intervals, 0);
        assert_eq!(summary.daily_rows, 2);
        state.last_evaluation_ms = None;

        let output = engine::evaluate(
            &snapshot,
            &state,
            now + 60_000,
            &crate::domain::model::DomainConfig::default(),
            &[],
        );
        let ratio = output
            .sensors
            .iter()
            .find(|sensor| sensor.entity_id == "sensor.gaz_ratio_objectif_jour")
            .unwrap();
        assert_eq!(ratio.value, "0.0");
        store.shutdown().await.unwrap();
    }
}
