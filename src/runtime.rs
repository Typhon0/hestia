//! Async runtime wiring for `hestiad`.
//!
//! The domain engine is pure. This module owns the network/event loop and the
//! actor-backed persistence boundary; a MQTT failure is logged and never
//! allowed to interrupt WS heating control or the WS heartbeat.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{anyhow, Context, Result};
use chrono::{
    DateTime, Datelike, Duration as ChronoDuration, NaiveDate, NaiveTime, SecondsFormat, TimeZone,
    Timelike, Utc,
};
use chrono_tz::Europe::Paris;
use serde_json::json;
use tokio::sync::mpsc;
use tokio::task::JoinHandle;

use crate::clock::{next_local_occurrence, paris_date, paris_datetime, Clock, SystemClock};
use crate::config::Config;
use crate::domain::engine::{self, EngineOutput};
use crate::domain::model::{EngineState, WorldSnapshot};
use crate::domain::telemetry;
use crate::domain::types::{
    Alert, BinaryInterval, ControlDomain, DailyEnergy, DomainEvent, IntervalKind, SensorValue,
    TempSample, ValveLockState,
};
use crate::ha::decoder::{self, HaState};
use crate::ha::executor::{Executor, Outcome};
use crate::ha::publisher::{
    MqttDiscoveryPublisher, PublishError, SensorDefinition, StatePublisher,
};
use crate::ha::rest_client::{HaStateHistoryPoint, RestClient};
use crate::ha::ws_client::{HaEvent, WsClient};
use crate::ha::{CommandTransport, ServiceRequest};
use crate::influx::{build_backfill_rows, BackfillPlan, InfluxClient};
use crate::notify::Notifier;
use crate::store::queries::WINDOW_24H_MS;
use crate::store::sqlite::ShadowDiffEntry;
use crate::store::{NewActionLog, StoreActor};

const ENGINE_STATE_KEY: &str = "engine_state";
const TRV_LOCK_KEY: &str = "trv_blocked_lock";
const HEARTBEAT_ENTITY: &str = "input_datetime.hestia_heartbeat";
const HEARTBEAT_SENSOR: &str = "sensor.hestia_heartbeat";
const OUTSIDE_TEMPERATURE_ENTITY: &str = "sensor.vitrocrossal_300_cu3a_outside_temperature";
const BURNER_ENTITY: &str = "binary_sensor.vitrocrossal_300_cu3a_burner";
const DHW_CHARGING_ENTITY: &str = "binary_sensor.vitrocrossal_300_cu3a_dhw_charging";
const TICK_S: u64 = 60;
const STATE_COALESCE: Duration = Duration::from_millis(150);
const SCHEDULED_WAKEUP_TIMES: [(u32, u32); 6] =
    [(0, 0), (3, 30), (6, 0), (19, 0), (20, 30), (22, 0)];

/// Next strict-future Paris wall-clock wakeup, or an immediate/past-due TRV
/// recovery resume. Calendar arithmetic stays in `clock.rs`; the one-tick
/// fallback is only for an unrepresentable timestamp.
pub fn next_scheduled_wakeup_ms(now_ms: i64, valve_lock: &ValveLockState) -> i64 {
    let next_paris_ms = SCHEDULED_WAKEUP_TIMES
        .into_iter()
        .filter_map(|(hour, minute)| {
            let time = NaiveTime::from_hms_opt(hour, minute, 0)?;
            next_local_occurrence(now_ms, time).ok()
        })
        .min()
        .unwrap_or_else(|| now_ms.saturating_add(60_000));
    match valve_lock {
        ValveLockState::AutoRecovering { resume_at_ms, .. } => {
            next_paris_ms.min((*resume_at_ms).max(now_ms))
        }
        ValveLockState::Normal
        | ValveLockState::Suspecting { .. }
        | ValveLockState::Locked { .. } => next_paris_ms,
    }
}

fn lock_path_for(sqlite_path: &Path) -> PathBuf {
    let mut lock_path = sqlite_path.as_os_str().to_os_string();
    lock_path.push(".lock");
    PathBuf::from(lock_path)
}

/// Exclusive per-database lifetime guard for the daemon and applying backfills.
/// The lock file remains on disk; the OS lock itself is released on drop.
#[derive(Debug)]
pub struct InstanceLock {
    file: std::fs::File,
    path: PathBuf,
}

impl InstanceLock {
    pub fn acquire(sqlite_path: impl AsRef<Path>) -> Result<Self> {
        let path = lock_path_for(sqlite_path.as_ref());
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).with_context(|| {
                    format!("create instance-lock directory {}", parent.display())
                })?;
            }
        }
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(&path)
            .with_context(|| format!("open instance lock {}", path.display()))?;
        match file.try_lock() {
            Ok(()) => Ok(Self { file, path }),
            Err(std::fs::TryLockError::WouldBlock) => Err(anyhow!(
                "another hestiad process holds {}; stop hestiad run before running backfill-month",
                path.display()
            )),
            Err(std::fs::TryLockError::Error(error)) => {
                Err(error).with_context(|| format!("lock instance file {}", path.display()))
            }
        }
    }
}

impl Drop for InstanceLock {
    fn drop(&mut self) {
        if let Err(error) = self.file.unlock() {
            tracing::warn!(path = %self.path.display(), %error, "failed to release instance lock");
        }
    }
}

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

/// Run the daemon until SIGINT or SIGTERM. No network is opened by config
/// validation or by any of the offline subcommands below.
pub async fn run(config: Config) -> Result<()> {
    let mut daemon = Daemon::new(config).await?;
    let publisher = daemon.publisher.clone();
    let mqtt_task = tokio::spawn(async move { publisher.run().await });
    let result = daemon.event_loop().await;
    let cleanup = daemon.shutdown(mqtt_task).await;
    match (result, cleanup) {
        (Err(error), _) => Err(error),
        (Ok(()), Err(error)) => Err(error),
        (Ok(()), Ok(())) => Ok(()),
    }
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

pub const SHADOW_TRANSIENT_MS: i64 = 150_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DivergenceClass {
    Transient,
    Persistent,
}

impl DivergenceClass {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Transient => "transient",
            Self::Persistent => "persistent",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShadowEpisode {
    pub subject: String,
    pub class: DivergenceClass,
    pub rust_value: String,
    pub start_ms: i64,
    pub end_ms: i64,
    pub span_s: f64,
    pub count: usize,
}

#[derive(Debug)]
struct OpenShadowEpisode {
    rust_value: Option<String>,
    start_ms: i64,
    end_ms: i64,
    count: usize,
}

impl OpenShadowEpisode {
    fn new(row: &ShadowDiffEntry) -> Self {
        Self {
            rust_value: row.rust_value.clone(),
            start_ms: row.ts_ms,
            end_ms: row.ts_ms,
            count: 1,
        }
    }
}

fn finish_shadow_episode(
    subject: String,
    open: OpenShadowEpisode,
    now_ms: i64,
    transient_threshold_ms: i64,
) -> ShadowEpisode {
    let duration_ms = open.end_ms.saturating_sub(open.start_ms);
    let aged_ms = now_ms.saturating_sub(open.end_ms);
    let class = if duration_ms < transient_threshold_ms && aged_ms > transient_threshold_ms {
        DivergenceClass::Transient
    } else {
        DivergenceClass::Persistent
    };
    ShadowEpisode {
        subject,
        class,
        rust_value: open.rust_value.unwrap_or_default(),
        start_ms: open.start_ms,
        end_ms: open.end_ms,
        span_s: duration_ms as f64 / 1_000.0,
        count: open.count,
    }
}

/// Group diverged rows into per-subject episodes. Interleaved subjects stay
/// independent; a fresh burst remains persistent until it has aged past the
/// transient threshold, even when its own duration is short.
pub fn classify_shadow_episodes(
    rows: &[ShadowDiffEntry],
    now_ms: i64,
    transient_threshold_ms: i64,
) -> Vec<ShadowEpisode> {
    let mut ordered = rows.to_vec();
    ordered.sort_by(|left, right| {
        left.ts_ms
            .cmp(&right.ts_ms)
            .then_with(|| left.id.cmp(&right.id))
    });

    let mut open = BTreeMap::<String, OpenShadowEpisode>::new();
    let mut episodes = Vec::new();
    for row in &ordered {
        if !row.diverged {
            if let Some(previous) = open.remove(&row.subject) {
                episodes.push(finish_shadow_episode(
                    row.subject.clone(),
                    previous,
                    now_ms,
                    transient_threshold_ms,
                ));
            }
            continue;
        }

        let gap_exceeds = open.get(&row.subject).is_some_and(|previous| {
            row.ts_ms.saturating_sub(previous.end_ms) > transient_threshold_ms
        });
        match open.remove(&row.subject) {
            Some(previous) if previous.rust_value != row.rust_value || gap_exceeds => {
                episodes.push(finish_shadow_episode(
                    row.subject.clone(),
                    previous,
                    now_ms,
                    transient_threshold_ms,
                ));
                open.insert(row.subject.clone(), OpenShadowEpisode::new(row));
            }
            Some(mut previous) => {
                previous.end_ms = row.ts_ms;
                previous.count += 1;
                open.insert(row.subject.clone(), previous);
            }
            None => {
                open.insert(row.subject.clone(), OpenShadowEpisode::new(row));
            }
        }
    }
    for (subject, previous) in open {
        episodes.push(finish_shadow_episode(
            subject,
            previous,
            now_ms,
            transient_threshold_ms,
        ));
    }
    episodes.sort_by(|left, right| {
        left.start_ms
            .cmp(&right.start_ms)
            .then_with(|| left.subject.cmp(&right.subject))
            .then_with(|| left.end_ms.cmp(&right.end_ms))
    });
    episodes
}

fn shadow_episode_counts(episodes: &[ShadowEpisode]) -> (usize, usize) {
    let mut counts = (0, 0);
    for episode in episodes {
        match episode.class {
            DivergenceClass::Transient => counts.0 += 1,
            DivergenceClass::Persistent => counts.1 += 1,
        }
    }
    counts
}

#[derive(Debug, PartialEq, Eq)]
struct ShadowSubjectSummary {
    subject: String,
    total: usize,
    diverged: usize,
    last_rust: String,
    last_ha: String,
}

/// Summarize chronological store rows; the last row supplies the live values.
fn summarize_shadow_rows(rows: &[ShadowDiffEntry]) -> Vec<ShadowSubjectSummary> {
    let mut grouped: BTreeMap<String, ShadowSubjectSummary> = BTreeMap::new();
    for row in rows {
        let summary = grouped
            .entry(row.subject.clone())
            .or_insert_with(|| ShadowSubjectSummary {
                subject: row.subject.clone(),
                total: 0,
                diverged: 0,
                last_rust: String::new(),
                last_ha: String::new(),
            });
        summary.total += 1;
        summary.diverged += usize::from(row.diverged);
        summary.last_rust = row.rust_value.clone().unwrap_or_default();
        summary.last_ha = row.ha_live_value.clone().unwrap_or_default();
    }
    grouped.into_values().collect()
}

/// Print the recorded shadow comparison rows without contacting HA or MQTT.
pub async fn report_shadow(config: Config) -> Result<()> {
    let store =
        StoreActor::open_read_only(&config.sqlite_path).context("open shadow store read-only")?;
    let rows = store
        .shadow_between(0, i64::MAX)
        .await
        .context("read shadow_diff_log")?;
    let episodes = classify_shadow_episodes(&rows, SystemClock.now_ms(), SHADOW_TRANSIENT_MS);
    println!("subject\ttotal\tdiverged\tlast_rust\tlast_ha");
    for summary in summarize_shadow_rows(&rows) {
        println!(
            "{}\t{}\t{}\t{}\t{}",
            summary.subject, summary.total, summary.diverged, summary.last_rust, summary.last_ha
        );
    }

    println!(
        "\ndivergence episodes (threshold={}s):",
        SHADOW_TRANSIENT_MS / 1_000
    );
    println!("subject\tclass\trust\tspan_s\tcount\tstart_ms\tend_ms");
    for episode in &episodes {
        println!(
            "{}\t{}\t{}\t{:.3}\t{}\t{}\t{}",
            episode.subject,
            episode.class.as_str(),
            episode.rust_value,
            episode.span_s,
            episode.count,
            episode.start_ms,
            episode.end_ms
        );
    }

    println!("\nrecent divergences:");
    println!("subject\tdiverged\trust\tHA live\treason");
    let mut diverged = 0usize;
    for row in rows.iter().filter(|row| row.diverged) {
        diverged += 1;
        println!(
            "{}\t{}\t{}\t{}\t{}",
            row.subject,
            row.diverged,
            row.rust_value.as_deref().unwrap_or(""),
            row.ha_live_value.as_deref().unwrap_or(""),
            row.reason.as_deref().unwrap_or("")
        );
    }
    let (transient, persistent) = shadow_episode_counts(&episodes);
    println!(
        "{} rows, {} divergences, {} transient episodes, {} persistent episodes",
        rows.len(),
        diverged,
        transient,
        persistent
    );
    store.shutdown().await.context("shadow store shutdown")?;
    Ok(())
}

/// Options for one native InfluxDB historical backfill.
#[derive(Clone, Debug, PartialEq)]
pub struct BackfillOptions {
    pub since: Option<NaiveDate>,
    pub days: Option<u32>,
    pub dry_run: bool,
    pub overwrite_existing: bool,
    pub dju_base: f64,
}

impl Default for BackfillOptions {
    fn default() -> Self {
        Self {
            since: None,
            days: None,
            dry_run: false,
            overwrite_existing: false,
            dju_base: 18.0,
        }
    }
}

/// Validate options and resolve the inclusive start date. `None` means the
/// default month-to-date range is empty because today is the first of the month.
fn backfill_start(options: &BackfillOptions, today: NaiveDate) -> Result<Option<NaiveDate>> {
    if !options.dju_base.is_finite() {
        return Err(anyhow!("--dju-base must be finite"));
    }
    match (options.since, options.days) {
        (Some(_), Some(_)) => Err(anyhow!("--since and --days are mutually exclusive")),
        (Some(since), None) => {
            if since >= today {
                Err(anyhow!("--since {since} must be before today {today}"))
            } else {
                Ok(Some(since))
            }
        }
        (None, Some(days)) => {
            if days == 0 {
                return Err(anyhow!("--days must be greater than zero"));
            }
            let duration = ChronoDuration::try_days(i64::from(days))
                .context("--days is outside the supported range")?;
            let start = today
                .checked_sub_signed(duration)
                .context("--days is outside the supported calendar range")?;
            Ok(Some(start))
        }
        (None, None) => {
            let start = NaiveDate::from_ymd_opt(today.year(), today.month(), 1)
                .context("construct the current Paris month start")?;
            if start == today {
                Ok(None)
            } else {
                Ok(Some(start))
            }
        }
    }
}

/// Load persisted state, then make the relational daily rows authoritative so
/// applying a range can never drop unrelated rows from `kv_state`.
async fn load_backfill_state(
    store: &StoreActor,
    now_ms: i64,
) -> Result<(EngineState, Vec<DailyEnergy>)> {
    let mut state = load_state(store, now_ms).await?;
    let days = store
        .daily_between("0000-01-01", "9999-12-31")
        .await
        .context("load daily_energy for backfill")?;
    for day in &days {
        state
            .daily_energy
            .insert(day.paris_date.clone(), day.clone());
    }
    Ok((state, days))
}

fn existing_backfill_days(
    days: &[DailyEnergy],
    start: NaiveDate,
    today: NaiveDate,
) -> Result<BTreeMap<String, DailyEnergy>> {
    let mut existing = BTreeMap::new();
    for day in days {
        let date = NaiveDate::parse_from_str(&day.paris_date, "%Y-%m-%d")
            .with_context(|| format!("invalid daily_energy date {}", day.paris_date))?;
        if date >= start && date < today {
            existing.insert(day.paris_date.clone(), day.clone());
        }
    }
    Ok(existing)
}

async fn apply_backfill_plan(
    store: &StoreActor,
    state: &mut EngineState,
    rows: &[DailyEnergy],
    now_ms: i64,
) -> Result<()> {
    if rows.is_empty() {
        return Ok(());
    }
    for row in rows {
        store
            .daily_upsert(row.clone())
            .await
            .with_context(|| format!("upsert backfill row {}", row.paris_date))?;
        state
            .daily_energy
            .insert(row.paris_date.clone(), row.clone());
    }
    persist_state(store, state, now_ms).await
}

fn print_backfill_summary(
    options: &BackfillOptions,
    start: NaiveDate,
    today: NaiveDate,
    plan: &BackfillPlan,
) {
    let mode = if options.dry_run { "dry-run" } else { "apply" };
    let suffix = if options.dry_run {
        " (dry-run: SQLite unchanged)"
    } else {
        ""
    };
    println!(
        "backfill-month: mode={mode} range={start}..{today} inserted={} enriched={} skipped={} sum_est={:.1} sum_gazpar={:.1} sum_ref={:.1}{suffix}",
        plan.inserted,
        plan.enriched,
        plan.skipped,
        plan.sum_est_kwh,
        plan.sum_gazpar_kwh,
        plan.sum_ref_kwh
    );
}

/// Backfill historical daily energy from InfluxDB v2. Dry-run uses a read-only
/// store and no instance lock; apply holds the lock through store shutdown.
pub async fn backfill_month(config: Config, options: BackfillOptions) -> Result<BackfillPlan> {
    let influx = config.influx.clone().ok_or_else(|| {
        anyhow!("backfill-month requires INFLUX_URL and INFLUX_TOKEN to be configured")
    })?;
    let now_ms = SystemClock.now_ms();
    let today = paris_datetime(now_ms)
        .context("resolve today for backfill-month")?
        .date_naive();
    let Some(start) = backfill_start(&options, today)? else {
        println!("backfill-month: nothing to backfill before today {today}");
        return Ok(BackfillPlan::default());
    };

    let instance_lock = if options.dry_run {
        None
    } else {
        Some(InstanceLock::acquire(&config.sqlite_path).context("acquire backfill instance lock")?)
    };
    let store = if options.dry_run {
        StoreActor::open_read_only(&config.sqlite_path).context("open read-only backfill store")?
    } else {
        StoreActor::open(&config.sqlite_path).context("open backfill store")?
    };

    let result: Result<BackfillPlan> = async {
        let (mut state, days) = load_backfill_state(&store, now_ms).await?;
        let existing = existing_backfill_days(&days, start, today)?;
        let client = InfluxClient::new(influx).context("construct InfluxDB client")?;
        let series = client
            .fetch_backfill_series(start)
            .await
            .with_context(|| format!("fetch InfluxDB backfill series from {start}"))?;
        let plan = build_backfill_rows(
            &series,
            &existing,
            today,
            options.dju_base,
            options.overwrite_existing,
            now_ms,
        );
        if !options.dry_run {
            apply_backfill_plan(&store, &mut state, &plan.rows_to_upsert, now_ms).await?;
        }
        Ok(plan)
    }
    .await;

    let shutdown = store.shutdown().await;
    drop(instance_lock);
    let plan = result?;
    shutdown.context("backfill store shutdown")?;
    print_backfill_summary(&options, start, today, &plan);
    Ok(plan)
}

/// Create a consistent online SQLite backup and verify its integrity and schema.
///
/// The backup is written to a unique temporary file next to the destination,
/// verified there, then atomically renamed over the destination. A same-day
/// retry therefore succeeds idempotently and readers never observe a partial
/// file. Daily `hestia-YYYY-MM-DD.db` files older than 30 days are pruned
/// afterwards; unrelated files are never touched.
pub async fn backup(config: Config, out: PathBuf) -> Result<()> {
    if let Some(parent) = out.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)
                .with_context(|| format!("create backup directory {}", parent.display()))?;
        }
    }
    let store = StoreActor::open(&config.sqlite_path).context("open backup store")?;
    let result = async {
        let tmp = backup_tmp_path(&out);
        let written = async {
            store
                .backup(tmp.clone())
                .await
                .with_context(|| format!("VACUUM INTO {}", tmp.display()))?;
            verify_backup_destination(&tmp).await
        }
        .await;
        match written {
            Ok(()) => {
                std::fs::rename(&tmp, &out).with_context(|| {
                    format!("atomically rename {} to {}", tmp.display(), out.display())
                })?;
                Ok(())
            }
            Err(error) => {
                // Never leave a temp file behind on failure.
                if let Err(cleanup) = std::fs::remove_file(&tmp) {
                    if cleanup.kind() != std::io::ErrorKind::NotFound {
                        tracing::warn!(
                            path = %tmp.display(),
                            %cleanup,
                            "failed to remove incomplete backup temp file"
                        );
                    }
                }
                Err(error)
            }
        }
    }
    .await;
    let shutdown = store.shutdown().await;
    result?;
    shutdown.context("backup store shutdown")?;
    let now_ms = SystemClock.now_ms();
    if let Err(error) = prune_old_backups(&out, now_ms) {
        tracing::warn!(%error, "backup retention prune failed; continuing");
    }
    println!("backup written and verified: {}", out.display());
    Ok(())
}

/// Unique temp path next to the destination: same directory (so the final
/// `rename` is atomic on one filesystem), hidden dot-file name carrying the
/// pid and current time so concurrent or repeated runs never collide.
fn backup_tmp_path(out: &Path) -> PathBuf {
    let file_name = out
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "hestia-backup.db".to_owned());
    let now_ms = SystemClock.now_ms();
    let tmp_name = format!(".{file_name}.tmp.{}.{now_ms}", std::process::id());
    match out.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => parent.join(tmp_name),
        _ => PathBuf::from(tmp_name),
    }
}

/// Number of daily backup generations retained (Q1: 30 quotidiens).
pub const BACKUP_RETENTION_DAYS: i64 = 30;

/// Prune `hestia-YYYY-MM-DD.db` files strictly older than
/// [`BACKUP_RETENTION_DAYS`] days in the destination's directory. Only the
/// exact dated pattern is matched, so unrelated files are never touched.
/// Best-effort per file: a removal failure is logged and skipped.
fn prune_old_backups(out: &Path, now_ms: i64) -> Result<()> {
    let Some(parent) = out.parent() else {
        return Ok(());
    };
    if parent.as_os_str().is_empty() {
        return Ok(());
    }
    let today = paris_datetime(now_ms)
        .context("prune backup reference date")?
        .date_naive();
    let cutoff = today - ChronoDuration::days(BACKUP_RETENTION_DAYS);
    let entries = std::fs::read_dir(parent)
        .with_context(|| format!("read backup directory {}", parent.display()))?;
    for entry in entries {
        let entry = entry.with_context(|| format!("read backup directory {}", parent.display()))?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        let Some(date_str) = name
            .strip_prefix("hestia-")
            .and_then(|rest| rest.strip_suffix(".db"))
        else {
            continue;
        };
        if date_str.len() != 10 {
            continue;
        }
        let Ok(date) = NaiveDate::parse_from_str(date_str, "%Y-%m-%d") else {
            continue;
        };
        if date >= cutoff {
            continue;
        }
        let path = entry.path();
        match std::fs::remove_file(&path) {
            Ok(()) => {
                tracing::info!(path = %path.display(), "pruned expired daily backup");
            }
            Err(error) => {
                tracing::warn!(path = %path.display(), %error, "failed to prune expired backup");
            }
        }
    }
    Ok(())
}

async fn verify_backup_destination(path: &Path) -> Result<()> {
    let path = path.to_path_buf();
    tokio::task::spawn_blocking(move || crate::store::sqlite::verify_backup(&path))
        .await
        .context("backup destination verification task")?
        .context("backup destination verification")?;
    Ok(())
}

/// Dump every persistent key/value and safety lock as JSON for rollback.
pub async fn dump_state(config: Config) -> Result<()> {
    let store = StoreActor::open(&config.sqlite_path).context("open dump store")?;
    let dump = store.dump_state().await.context("dump persistent state")?;
    println!(
        "{}",
        serde_json::to_string_pretty(&dump).context("serialize state dump")?
    );
    store.shutdown().await.context("dump store shutdown")?;
    Ok(())
}

/// Publish only changed values and cache a value solely after broker acceptance.
/// Full discovery/state republish remains the MQTT publisher's responsibility.
async fn publish_changed_values(
    publisher: &dyn StatePublisher,
    definitions: &BTreeMap<String, SensorDefinition>,
    last_published: &mut HashMap<String, SensorValue>,
    values: &[SensorValue],
) {
    for value in values {
        if last_published.get(&value.entity_id) == Some(value) {
            continue;
        }
        let Some(definition) = definitions.get(&value.entity_id) else {
            tracing::warn!(
                entity_id = %value.entity_id,
                "skipping non-canonical sensor publication"
            );
            continue;
        };
        match publisher.publish_sensor(definition, value).await {
            Ok(()) => {
                last_published.insert(value.entity_id.clone(), value.clone());
            }
            Err(error) => {
                // MQTT is deliberately not in the heating safety path.
                tracing::warn!(%error, entity_id = %value.entity_id, "MQTT state publication failed");
            }
        }
    }
}

/// Return whether the WS heartbeat helper exists; log its absence only once.
fn should_send_ws_heartbeat(states: &BTreeMap<String, HaState>, missing_logged: &mut bool) -> bool {
    if states.contains_key(HEARTBEAT_ENTITY) {
        return true;
    }
    if !*missing_logged {
        tracing::info!(
            entity_id = HEARTBEAT_ENTITY,
            "heartbeat helper is absent; WS heartbeat paused until it is deployed"
        );
        *missing_logged = true;
    }
    false
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EventDisposition {
    Ignore,
    Coalesce,
    Immediate,
}

fn event_disposition(event: &HaEvent, publish_shadow_prefix: bool) -> EventDisposition {
    if event.command.is_some() || event.entity_id == HEARTBEAT_ENTITY {
        EventDisposition::Immediate
    } else if decoder::is_input_entity_for_mode(&event.entity_id, publish_shadow_prefix) {
        EventDisposition::Coalesce
    } else {
        EventDisposition::Ignore
    }
}

/// Set the burst deadline once; later events never extend the latency cap.
fn arm_coalesce_deadline(
    current: Option<tokio::time::Instant>,
    now: tokio::time::Instant,
) -> Option<tokio::time::Instant> {
    match current {
        Some(deadline) => Some(deadline),
        None => Some(now + STATE_COALESCE),
    }
}

fn quota_sync_due(last_quota_date: Option<&str>, now_ms: i64) -> bool {
    let date = paris_date(now_ms);
    last_quota_date != Some(date.as_str())
}

/// Return `Some(paris_date)` once the local Europe/Paris wall clock has
/// reached 03:30 and no purge has been recorded for that calendar date yet.
/// Pure: no I/O, no mutation; the caller records the date only on success so
/// a transient store error retries on the next evaluation tick.
fn should_run_daily_purge(now_ms: i64, last_purge_date: Option<&str>) -> Option<String> {
    let local = paris_datetime(now_ms).ok()?;
    let hour = local.hour();
    let minute = local.minute();
    if hour < 3 || (hour == 3 && minute < 30) {
        return None;
    }
    let today = local.format("%Y-%m-%d").to_string();
    if last_purge_date == Some(today.as_str()) {
        return None;
    }
    Some(today)
}

/// Return true only for the first close notification so it is logged once.
fn mark_mqtt_commands_closed(mqtt_commands_open: &mut bool) -> bool {
    if !*mqtt_commands_open {
        return false;
    }
    *mqtt_commands_open = false;
    true
}

/// Map an engine alert key to the control domain that owns it, so a partial
/// cutover keeps the not-yet-migrated domains in shadow. Pure: no I/O, no
/// mutation. Keys are matched by their stable prefixes; `burner_short_cycles`
/// belongs to `gas_factor` (legacy `vitrocrossal_alerte_court_cycle`). Any
/// unmapped key returns `None`, which stays shadow — the safe default for a
/// future alert whose domain has not been classified yet.
fn alert_domain(alert: &Alert) -> Option<ControlDomain> {
    let key = alert.key.as_str();
    if key.starts_with("aeration_") {
        Some(ControlDomain::Aeration)
    } else if key.starts_with("ecs_") {
        Some(ControlDomain::Ecs)
    } else if key.starts_with("gas_") || key == "burner_short_cycles" {
        Some(ControlDomain::GasFactor)
    } else if key.starts_with("heating_") {
        Some(ControlDomain::Heating)
    } else if key.starts_with("trv_") {
        Some(ControlDomain::Trv)
    } else if key.starts_with("curve_") {
        Some(ControlDomain::Curve)
    } else {
        None
    }
}

/// Per-alert shadow gating during partial cutover: an alert is live only when
/// its own domain is enabled. Enabling `gas_factor` alone must not un-shadow
/// `heating`, `trv`, `ecs`, `aeration`, or `curve` alerts.
fn alert_is_shadow(alert: &Alert, control_domains: &BTreeSet<ControlDomain>) -> bool {
    alert_domain(alert).is_none_or(|domain| !control_domains.contains(&domain))
}

struct Daemon {
    config: Config,
    clock: SystemClock,
    instance_lock: InstanceLock,
    store: StoreActor,
    ws: Arc<WsClient>,
    executor: Arc<Executor>,
    notifier: Arc<Notifier>,
    publisher: Arc<MqttDiscoveryPublisher>,
    definitions: BTreeMap<String, SensorDefinition>,
    commands: mpsc::Receiver<DomainEvent>,
    states: BTreeMap<String, HaState>,
    state: EngineState,
    pending_events: Vec<DomainEvent>,
    started_at_ms: i64,
    last_published: HashMap<String, SensorValue>,
    last_quota_date: Option<String>,
    last_purge_date: Option<String>,
    heartbeat_entity_missing_logged: bool,
}

impl Daemon {
    async fn new(config: Config) -> Result<Self> {
        let instance_lock =
            InstanceLock::acquire(&config.sqlite_path).context("acquire daemon instance lock")?;
        let store = StoreActor::open(&config.sqlite_path).context("open runtime store")?;
        let ws = Arc::new(WsClient::new(
            config.ha_ws_url.clone(),
            config.ha_token.clone(),
        ));
        let rest = Arc::new(RestClient::new(
            config.ha_url.clone(),
            config.ha_token.clone(),
        ));
        let ws_transport: Arc<dyn CommandTransport> = ws.clone();
        let rest_transport: Arc<dyn CommandTransport> = rest.clone();
        let notifier = Arc::new(Notifier::from_config_with_transport(&config, ws.clone()));
        let executor = Arc::new(
            Executor::new(
                config.control_domains.clone(),
                Duration::from_secs(config.in_flight_ttl_s),
                config.max_vicare_writes_per_day(),
                ws_transport,
                Some(rest_transport),
            )
            .with_notifier(notifier.clone())
            .with_vicare_target_service(config.vicare_target_service.clone()),
        );
        let (command_tx, commands) = mpsc::channel(64);
        let definitions_vec = canonical_definitions();
        let publisher = Arc::new(
            MqttDiscoveryPublisher::from_config(&config, definitions_vec.clone(), command_tx)
                .context("construct MQTT publisher")?,
        );
        let definitions = definitions_vec
            .into_iter()
            .map(|definition| (definition.canonical_entity_id(), definition))
            .collect();

        ws.connect()
            .await
            .context("initial HA websocket connection")?;
        let states = ws.get_states().await.context("initial HA resync")?;
        let states = state_map(states);
        let now = SystemClock.now_ms();
        let state = load_state(&store, now).await?;
        Ok(Self {
            config,
            clock: SystemClock,
            instance_lock,
            store,
            ws,
            executor,
            notifier,
            publisher,
            definitions,
            commands,
            states,
            state,
            pending_events: Vec::new(),
            started_at_ms: now,
            last_published: HashMap::new(),
            last_quota_date: None,
            last_purge_date: None,
            heartbeat_entity_missing_logged: false,
        })
    }

    fn snapshot(&self) -> WorldSnapshot {
        // Zero-clone `O(log N)` lookups straight from the state cache.
        decoder::snapshot_from_state_map(&self.states)
    }

    async fn event_loop(&mut self) -> Result<()> {
        let mut ticker = tokio::time::interval(Duration::from_secs(TICK_S));
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        // Evaluate the complete initial snapshot before any event-driven write.
        let now = self.clock.now_ms();
        self.sync_quota(now).await?;
        self.evaluate_once(now).await?;
        self.send_heartbeat(now).await?;

        let mut mqtt_commands_open = true;
        let mut coalesce_deadline: Option<tokio::time::Instant> = None;
        loop {
            let loop_start_ms = self.clock.now_ms();
            let scheduled_wakeup_ms =
                next_scheduled_wakeup_ms(loop_start_ms, &self.state.valve_lock);
            let scheduled_delay_ms =
                scheduled_wakeup_ms.saturating_sub(loop_start_ms).max(0) as u64;
            let scheduled_wakeup =
                tokio::time::Instant::now() + Duration::from_millis(scheduled_delay_ms);
            let coalesce_wakeup = coalesce_deadline.unwrap_or(scheduled_wakeup);
            tokio::select! {
                _ = tokio::time::sleep_until(coalesce_wakeup), if coalesce_deadline.is_some() => {
                    coalesce_deadline = None;
                    let now = self.clock.now_ms();
                    self.evaluate_once(now).await?;
                }
                _ = tokio::time::sleep_until(scheduled_wakeup) => {
                    coalesce_deadline = None;
                    let now = self.clock.now_ms();
                    self.evaluate_once(now).await?;
                }
                _ = ticker.tick() => {
                    coalesce_deadline = None;
                    let now = self.clock.now_ms();
                    self.evaluate_once(now).await?;
                    self.send_heartbeat(now).await?;
                }
                event = self.ws.next_event() => {
                    match event {
                        Ok(event) => {
                            let immediate = match event_disposition(&event, self.config.publish_shadow_prefix) {
                                EventDisposition::Ignore => continue,
                                EventDisposition::Immediate => true,
                                EventDisposition::Coalesce => false,
                            };
                            let now = self.clock.now_ms();
                            self.apply_event(event, now);
                            if immediate {
                                coalesce_deadline = None;
                                self.evaluate_once(now).await?;
                            } else {
                                coalesce_deadline = arm_coalesce_deadline(
                                    coalesce_deadline,
                                    tokio::time::Instant::now(),
                                );
                            }
                        }
                        Err(error) => {
                            tracing::warn!(%error, "HA websocket lost; resync required");
                            match self.reconnect().await {
                                Ok(ReconnectOutcome::Connected) => {
                                    coalesce_deadline = None;
                                }
                                Ok(ReconnectOutcome::Shutdown) => break,
                                Err(reconnect_error) => {
                                    tracing::warn!(%reconnect_error, "HA reconnect failed");
                                    // Back off only on failure, and stay
                                    // responsive to shutdown during the wait.
                                    match race_shutdown(
                                        tokio::time::sleep(Duration::from_secs(1)),
                                        wait_for_shutdown(),
                                    )
                                    .await?
                                    {
                                        ShutdownRace::Completed(()) => {}
                                        ShutdownRace::Shutdown => break,
                                    }
                                }
                            }
                        }
                    }
                }
                command = self.commands.recv(), if mqtt_commands_open => {
                    match command {
                        Some(event) => {
                            self.pending_events.push(event);
                            coalesce_deadline = None;
                            let now = self.clock.now_ms();
                            self.evaluate_once(now).await?;
                        }
                        None => {
                            if mark_mqtt_commands_closed(&mut mqtt_commands_open) {
                                tracing::warn!(
                                    "MQTT command channel closed; continuing on HA WebSocket only"
                                );
                            }
                        }
                    }
                }
                shutdown = wait_for_shutdown() => {
                    shutdown?;
                    break;
                }
            }
        }
        Ok(())
    }

    fn apply_event(&mut self, event: HaEvent, now_ms: i64) {
        let HaEvent {
            entity_id,
            new_state,
            command,
            ..
        } = event;
        if let Some(command) = command {
            self.pending_events.push(command);
            return;
        }
        match new_state {
            Some(state) => {
                self.observe_state(&state, now_ms);
                self.states.insert(state.entity_id.clone(), state);
            }
            None => {
                self.states.remove(&entity_id);
            }
        }
    }

    fn observe_state(&self, state: &HaState, now_ms: i64) {
        self.executor
            .observe(&state.entity_id, &state.state, now_ms);
        // Climate and water-heater targets are attributes, while most number
        // and helper entities expose their value as the state itself.
        for key in ["temperature", "active_vicare_mode"] {
            if let Some(value) = state.attributes.get(key).and_then(json_scalar_string) {
                self.executor.observe(&state.entity_id, value, now_ms);
            }
        }
    }

    async fn reconnect(&mut self) -> Result<ReconnectOutcome> {
        let mut backoff_s = 1u64;
        for _attempt in 0..6 {
            match race_shutdown(self.ws.connect(), wait_for_shutdown()).await? {
                ShutdownRace::Completed(Ok(())) => {
                    let states = self.ws.get_states().await.context("reconnect resync")?;
                    self.states = state_map(states);
                    let now = self.clock.now_ms();
                    for state in self.states.values() {
                        self.observe_state(state, now);
                    }
                    self.sync_quota(now).await?;
                    self.evaluate_once(now).await?;
                    return Ok(ReconnectOutcome::Connected);
                }
                ShutdownRace::Completed(Err(error)) => {
                    tracing::warn!(%error, backoff_s, "HA reconnect attempt failed");
                }
                ShutdownRace::Shutdown => return Ok(ReconnectOutcome::Shutdown),
            }
            match race_shutdown(
                tokio::time::sleep(Duration::from_secs(backoff_s)),
                wait_for_shutdown(),
            )
            .await?
            {
                ShutdownRace::Completed(()) => {}
                ShutdownRace::Shutdown => return Ok(ReconnectOutcome::Shutdown),
            }
            backoff_s = (backoff_s * 2).min(60);
        }
        Err(anyhow!("HA websocket did not recover after six attempts"))
    }

    async fn evaluate_once(&mut self, now_ms: i64) -> Result<()> {
        self.sync_quota_if_due(now_ms).await?;
        self.maybe_run_daily_purge(now_ms).await;
        let snapshot = self.snapshot();
        let previous = self.state.clone();
        let events = std::mem::take(&mut self.pending_events);
        let output = engine::evaluate(
            &snapshot,
            &self.state,
            now_ms,
            &self.config.domain_config(),
            &events,
        );
        self.state = output.state.clone();

        for command in &output.commands {
            if command.vicare_cost() > 0 {
                self.sync_quota(now_ms).await?;
            }
            let record = self
                .executor
                .execute_record(command.clone(), &snapshot, now_ms)
                .await;
            if record.outcome == Outcome::Ok {
                self.state.confirm(command, now_ms);
            }
            self.record_action(&record).await?;
        }

        self.publish_values(&output, now_ms).await;
        self.notify_alerts(&output).await;
        self.persist_evaluation(&previous, &snapshot, &output, now_ms)
            .await?;
        Ok(())
    }

    async fn sync_quota_if_due(&mut self, now_ms: i64) -> Result<()> {
        if quota_sync_due(self.last_quota_date.as_deref(), now_ms) {
            self.sync_quota(now_ms).await?;
        }
        Ok(())
    }

    async fn sync_quota(&mut self, now_ms: i64) -> Result<()> {
        let date = paris_date(now_ms);
        let persisted = self
            .store
            .vicare_writes_for_date(&date)
            .await
            .context("read ViCare daily quota")?;
        self.executor
            .sync_quota_from_ledger_at(&date, persisted, now_ms);
        self.last_quota_date = Some(date);
        Ok(())
    }

    /// Run the daily SQLite retention purge once per Europe/Paris calendar
    /// date, at or after 03:30 local time. The date is recorded only on
    /// success so a transient store error retries on the next tick.
    async fn maybe_run_daily_purge(&mut self, now_ms: i64) {
        let Some(today) = should_run_daily_purge(now_ms, self.last_purge_date.as_deref()) else {
            return;
        };
        match self.store.purge(now_ms).await {
            Ok(report) => {
                tracing::info!(
                    date = %today,
                    temp_samples = report.temp_samples,
                    binary_intervals = report.binary_intervals,
                    action_log = report.action_log,
                    shadow_diff_log = report.shadow_diff_log,
                    "daily SQLite purge completed"
                );
                self.last_purge_date = Some(today);
            }
            Err(error) => {
                tracing::warn!(%error, date = %today, "daily SQLite purge failed; will retry");
            }
        }
    }

    async fn record_action(&self, record: &crate::ha::executor::ExecutionRecord) -> Result<()> {
        tracing::info!(
            outcome = record.outcome.as_str(),
            domain = %record.domain,
            action = %record.action,
            reason = %record.reason,
            "HA command outcome"
        );
        // Shadow and watchdog outcomes return before request construction in
        // the executor. Reconstruct the pure request mapping for the audit
        // record only; this performs no I/O and cannot mutate HA.
        let request = record.request.clone().or_else(|| {
            self.executor
                .request_for(&record.command, record.ts_ms)
                .ok()
        });
        let entry = match request {
            Some(request) => NewActionLog {
                ts_ms: record.ts_ms,
                paris_date: paris_date(record.ts_ms),
                domain_group: record.domain.as_str().to_owned(),
                domain: request.domain,
                service: request.service,
                entity_id: request.entity_id,
                payload_json: serde_json::to_string(&request.data)
                    .context("encode action_log payload")?,
                vicare_cost: record.vicare_cost,
                outcome: record.outcome.as_str().to_owned(),
                reason: record.reason.clone(),
            },
            None => NewActionLog {
                ts_ms: record.ts_ms,
                paris_date: paris_date(record.ts_ms),
                domain_group: record.domain.as_str().to_owned(),
                domain: "unknown".to_owned(),
                service: record.action.clone(),
                entity_id: String::new(),
                payload_json: "null".to_owned(),
                vicare_cost: record.vicare_cost,
                outcome: record.outcome.as_str().to_owned(),
                reason: record.reason.clone(),
            },
        };
        self.store
            .action_log(entry)
            .await
            .context("persist action_log")?;
        Ok(())
    }

    async fn publish_values(&mut self, output: &EngineOutput, now_ms: i64) {
        let mut values = output.sensors.clone();
        let mode = if self.config.control_domains.is_empty() {
            "shadow"
        } else {
            "active"
        };
        let domains = self
            .config
            .control_domains
            .iter()
            .map(|domain| domain.as_str())
            .collect::<Vec<_>>()
            .join(",");
        values.push(
            SensorValue::new("sensor.hestia_mode", mode)
                .with_attribute("control_domains", domains)
                .with_attribute("corrected_metrics", self.config.corrected_metrics),
        );
        let uptime_s = now_ms.saturating_sub(self.started_at_ms).max(0) / 1_000;
        values.push(SensorValue::new(
            "sensor.hestia_uptime_seconds",
            uptime_s.to_string(),
        ));
        values.push(
            SensorValue::new(
                "sensor.hestia_vicare_writes_today",
                self.executor
                    .quota_for_date(&paris_date(now_ms))
                    .to_string(),
            )
            .with_attribute("paris_date", paris_date(now_ms)),
        );
        let last_decision = self.executor.last_action().map_or_else(
            || "idle".to_owned(),
            |record| format!("{}:{}", record.action, record.outcome.as_str()),
        );
        values.push(
            SensorValue::new("sensor.hestia_last_decision", last_decision)
                .with_attribute("commands", output.commands.len() as u64)
                .with_attribute("alerts", output.alerts.len() as u64)
                .with_attribute("evaluation_ms", now_ms),
        );

        publish_changed_values(
            self.publisher.as_ref(),
            &self.definitions,
            &mut self.last_published,
            &values,
        )
        .await;
    }

    async fn notify_alerts(&self, output: &EngineOutput) {
        for alert in &output.alerts {
            let shadow = alert_is_shadow(alert, &self.config.control_domains);
            if let Err(error) = self.notifier.send(alert, shadow).await {
                tracing::warn!(%error, key = %alert.key, "notification failed");
            }
        }
    }

    async fn persist_evaluation(
        &self,
        previous: &EngineState,
        snapshot: &WorldSnapshot,
        output: &EngineOutput,
        now_ms: i64,
    ) -> Result<()> {
        persist_state(&self.store, &self.state, now_ms).await?;
        for sample in &output.new_temp_samples {
            self.store
                .temp_insert(sample.clone())
                .await
                .context("persist temp_sample")?;
        }
        for (date, day) in &self.state.daily_energy {
            if previous.daily_energy.get(date) != Some(day) {
                self.store
                    .daily_upsert(day.clone())
                    .await
                    .context("persist daily_energy")?;
            }
        }
        for diff in &output.shadow_diffs {
            self.store
                .shadow_log(now_ms, diff.clone())
                .await
                .context("persist shadow_diff_log")?;
        }
        self.sync_interval(
            IntervalKind::Burner,
            snapshot.burner.valid().copied(),
            now_ms,
        )
        .await?;
        self.sync_interval(
            IntervalKind::DhwCharging,
            snapshot.dhw_charging.valid().copied(),
            now_ms,
        )
        .await?;
        Ok(())
    }

    async fn sync_interval(
        &self,
        kind: IntervalKind,
        current: Option<bool>,
        now_ms: i64,
    ) -> Result<()> {
        sync_interval_store(&self.store, &self.state, kind, current, now_ms).await
    }

    async fn send_heartbeat(&mut self, now_ms: i64) -> Result<()> {
        let timestamp = format_timestamp(now_ms)?;
        // This is the independent safety channel, not a domain regulation
        // write. It remains on WS even when all ControlDomains are `none`,
        // but only once the Phase 3 heartbeat helper actually exists.
        if should_send_ws_heartbeat(&self.states, &mut self.heartbeat_entity_missing_logged) {
            let request = ServiceRequest::new(
                "input_datetime",
                "set_datetime",
                HEARTBEAT_ENTITY,
                json!({ "timestamp": now_ms.div_euclid(1_000) }),
            );
            if let Err(error) = self.ws.call_service(request).await {
                tracing::warn!(%error, "WS heartbeat failed");
            }
        }
        let Some(definition) = self.definitions.get(HEARTBEAT_SENSOR).cloned() else {
            tracing::warn!("canonical heartbeat definition missing; skipping MQTT heartbeat");
            return Ok(());
        };
        let value =
            SensorValue::new(HEARTBEAT_SENSOR, timestamp).with_attribute("channel", "websocket");
        if let Err(error) = self.publisher.publish_sensor(&definition, &value).await {
            tracing::warn!(%error, "MQTT heartbeat observability publication failed");
        }
        Ok(())
    }

    async fn shutdown(self, mqtt_task: JoinHandle<Result<(), PublishError>>) -> Result<()> {
        let Self {
            instance_lock,
            store,
            ws,
            publisher,
            ..
        } = self;
        let mut errors = Vec::new();
        if let Err(error) = publisher.graceful_disconnect().await {
            errors.push(format!("MQTT disconnect: {error}"));
        }
        match tokio::time::timeout(Duration::from_secs(5), mqtt_task).await {
            Ok(Ok(Ok(()))) => {}
            Ok(Ok(Err(error))) => errors.push(format!("MQTT event loop: {error}")),
            Ok(Err(error)) => errors.push(format!("MQTT task: {error}")),
            Err(_) => errors.push("MQTT task shutdown timed out".to_owned()),
        }
        if let Err(error) = ws.disconnect().await {
            errors.push(format!("WS disconnect: {error}"));
        }
        if let Err(error) = store.shutdown().await {
            errors.push(format!("store shutdown: {error}"));
        }
        drop(instance_lock);
        if errors.is_empty() {
            Ok(())
        } else {
            Err(anyhow!(errors.join("; ")))
        }
    }
}

async fn sync_interval_store(
    store: &StoreActor,
    state: &EngineState,
    kind: IntervalKind,
    current: Option<bool>,
    now_ms: i64,
) -> Result<()> {
    let open = store
        .open_interval(kind)
        .await
        .context("open interval read")?;
    match (current, open) {
        (Some(true), None) => {
            let started_at_ms = state
                .binary_intervals
                .iter()
                .rev()
                .find(|interval| interval.kind == kind && interval.ended_at_ms.is_none())
                .map(|interval| interval.started_at_ms);
            if let Some(started_at_ms) = started_at_ms {
                store
                    .interval_start(kind, started_at_ms)
                    .await
                    .context("start binary interval")?;
            }
        }
        (Some(false), Some(_)) => {
            store
                .interval_close_open(kind, now_ms)
                .await
                .context("close binary interval")?;
        }
        (Some(true), Some(_)) | (Some(false), None) | (None, _) => {}
    }
    Ok(())
}

enum ReconnectOutcome {
    Connected,
    Shutdown,
}

enum ShutdownRace<T> {
    Completed(T),
    Shutdown,
}

async fn race_shutdown<F, S>(future: F, shutdown: S) -> Result<ShutdownRace<F::Output>>
where
    F: std::future::Future,
    S: std::future::Future<Output = Result<()>>,
{
    tokio::select! {
        output = future => Ok(ShutdownRace::Completed(output)),
        result = shutdown => {
            result?;
            Ok(ShutdownRace::Shutdown)
        }
    }
}

async fn wait_for_shutdown() -> Result<()> {
    #[cfg(unix)]
    {
        let mut terminate =
            tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
                .context("install SIGTERM handler")?;
        tokio::select! {
            result = tokio::signal::ctrl_c() => { result.context("SIGINT handler")?; }
            _ = terminate.recv() => {}
        }
    }
    #[cfg(not(unix))]
    {
        tokio::signal::ctrl_c().await.context("SIGINT handler")?;
    }
    Ok(())
}

fn json_scalar_string(value: &serde_json::Value) -> Option<String> {
    match value {
        serde_json::Value::String(value) => Some(value.clone()),
        serde_json::Value::Number(value) => Some(value.to_string()),
        serde_json::Value::Bool(value) => Some(value.to_string()),
        serde_json::Value::Null | serde_json::Value::Array(_) | serde_json::Value::Object(_) => {
            None
        }
    }
}

fn state_map(states: Vec<HaState>) -> BTreeMap<String, HaState> {
    states
        .into_iter()
        .filter(|state| {
            decoder::is_input_entity(&state.entity_id) || state.entity_id == HEARTBEAT_ENTITY
        })
        .map(|state| (state.entity_id.clone(), state))
        .collect()
}

fn format_timestamp(now_ms: i64) -> Result<String> {
    DateTime::<Utc>::from_timestamp_millis(now_ms)
        .map(|datetime| datetime.to_rfc3339_opts(SecondsFormat::Millis, true))
        .ok_or_else(|| anyhow!("timestamp {now_ms} is outside the representable range"))
}

async fn load_state(store: &StoreActor, now_ms: i64) -> Result<EngineState> {
    let mut state = match store
        .kv_get(ENGINE_STATE_KEY)
        .await
        .context("load engine_state")?
    {
        Some(json) => serde_json::from_str(&json).context("decode engine_state JSON")?,
        None => EngineState::default(),
    };
    state
        .validate_finite()
        .map_err(|error| anyhow!("invalid persisted engine_state: {error}"))?;
    // The dedicated safety_locks row is authoritative for an active valve
    // lock: if kv_state was reset (or written by an older build) while the
    // lock row still reports Locked, restore it instead of silently losing
    // the safety lock.
    if let Some(persisted_lock) = store
        .safety_get(TRV_LOCK_KEY)
        .await
        .context("load TRV safety lock")?
    {
        if matches!(persisted_lock, ValveLockState::Locked { .. }) && !state.valve_lock.is_locked()
        {
            tracing::warn!(
                persisted = ?persisted_lock,
                in_memory = ?state.valve_lock,
                "safety_locks reports a locked TRV while engine_state does not; restoring the lock"
            );
            state.valve_lock = persisted_lock;
        }
    }
    // An open DB interval is authoritative after a crash. Add it to the
    // in-memory geometry without inventing a second open interval.
    for kind in [IntervalKind::Burner, IntervalKind::DhwCharging] {
        if let Some(open) = store
            .open_interval(kind)
            .await
            .context("load open interval")?
        {
            let interval = open.to_domain();
            if !state.binary_intervals.contains(&interval) {
                state.binary_intervals.push(interval);
            }
        }
    }
    // Keep the clock argument explicit at this boundary; all persisted
    // timestamps remain absolute epoch ms and no local +86400s arithmetic is
    // used for recovery.
    let _ = now_ms;
    Ok(state)
}

async fn persist_state(store: &StoreActor, state: &EngineState, now_ms: i64) -> Result<()> {
    state
        .validate_finite()
        .map_err(|error| anyhow!("invalid engine_state: {error}"))?;
    let json = serde_json::to_string(state).context("encode engine_state")?;
    store
        .kv_set(ENGINE_STATE_KEY, &json, now_ms)
        .await
        .context("persist engine_state")?;
    store
        .safety_set(TRV_LOCK_KEY, state.valve_lock.clone(), now_ms)
        .await
        .context("persist TRV safety lock")?;
    Ok(())
}

/// Canonical MQTT Discovery definitions. Existing legacy unique IDs are
/// explicit where dashboards/InfluxDB depend on them; new IDs are deterministic
/// and never random, so a broker move cannot create `*_2` entities.
fn canonical_definitions() -> Vec<SensorDefinition> {
    let specs = [
        (
            "sensor.chauffage_statut",
            "chauffage_statut",
            None,
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.statut_chauffage_global",
            "heating_statut_global",
            None,
            None,
            None,
            "mdi:home-thermometer",
        ),
        (
            "sensor.regime_loi_d_eau",
            "heating_curve_regime",
            None,
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.consigne_chauffage_salon",
            "consigne_chauffage_salon",
            Some("°C"),
            None,
            None,
            "mdi:thermometer",
        ),
        (
            "sensor.consigne_chauffage_chambre",
            "consigne_chauffage_chambre",
            Some("°C"),
            None,
            None,
            "mdi:thermometer",
        ),
        (
            "sensor.chauffage_sante_globale",
            "chauffage_sante_globale",
            None,
            None,
            None,
            "mdi:heart-pulse",
        ),
        (
            "binary_sensor.vanne_chambre_anomalie_debit",
            "vanne_chambre_anomalie_debit",
            None,
            Some("problem"),
            None,
            "mdi:valve-closed",
        ),
        (
            "binary_sensor.securite_vanne_chambre_bloquee",
            "securite_vanne_chambre_bloquee",
            None,
            Some("problem"),
            None,
            "mdi:valve-closed",
        ),
        (
            "binary_sensor.chute_temperature_chambre",
            "chute_temperature_chambre",
            None,
            Some("opening"),
            None,
            "mdi:window-open",
        ),
        (
            "binary_sensor.chute_temperature_salon",
            "chute_temperature_salon",
            None,
            Some("opening"),
            None,
            "mdi:window-open",
        ),
        (
            "sensor.vitrocrossal_allumages_derniere_heure",
            "vitrocrossal_burner_starts_last_hour",
            None,
            None,
            Some("measurement"),
            "mdi:fire-circle",
        ),
        (
            "sensor.vitrocrossal_allumages_jour",
            "vitrocrossal_burner_starts_daily_history",
            None,
            None,
            Some("measurement"),
            "mdi:fire-circle",
        ),
        (
            "sensor.vitrocrossal_allumages_hier",
            "vitrocrossal_burner_starts_yesterday_history",
            None,
            None,
            Some("measurement"),
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_ecs_jour",
            "vitrocrossal_burner_time_dhw_daily",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:water-boiler",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_total_jour",
            "vitrocrossal_burner_time_total_daily",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:clock-outline",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_total_hier",
            "vitrocrossal_burner_time_total_yesterday",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_ecs_hier",
            "vitrocrossal_burner_time_dhw_yesterday",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_heures_bruleur_jour",
            "vitrocrossal_burner_hours_today_display",
            Some("h"),
            None,
            None,
            "mdi:clock-outline",
        ),
        (
            "sensor.vitrocrossal_heures_bruleur_hier",
            "vitrocrossal_burner_hours_yesterday_display",
            Some("h"),
            None,
            None,
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_duree_moyenne_cycle",
            "vitrocrossal_avg_cycle_duration",
            Some("min"),
            None,
            None,
            "mdi:timer-outline",
        ),
        (
            "sensor.vitrocrossal_statut_cycle",
            "vitrocrossal_cycle_status",
            None,
            None,
            None,
            "mdi:fire-circle",
        ),
        (
            "sensor.vitrocrossal_efficacite_condensation",
            "vitrocrossal_condensation_efficiency",
            None,
            None,
            None,
            "mdi:water-percent",
        ),
        (
            "sensor.vitrocrossal_depart_recommande_loi_d_eau",
            "vitrocrossal_flow_target_recommended",
            Some("°C"),
            Some("temperature"),
            None,
            "mdi:chart-bell-curve-cumulative",
        ),
        (
            "sensor.vitrocrossal_conseil_loi_d_eau",
            "vitrocrossal_heating_curve_advisor",
            None,
            None,
            None,
            "mdi:head-lightbulb-outline",
        ),
        (
            "sensor.vitrocrossal_puissance_bruleur_live",
            "vitrocrossal_burner_power_live",
            Some("kW"),
            Some("power"),
            None,
            "mdi:flash",
        ),
        (
            "sensor.temperature_exterieure_moyenne_24h",
            "outside_temp_mean_24h",
            Some("°C"),
            Some("temperature"),
            Some("measurement"),
            "mdi:thermometer",
        ),
        (
            "sensor.gaz_kwh_jour_effectif",
            "gaz_kwh_today_effective",
            Some("kWh"),
            Some("energy"),
            Some("total"),
            "mdi:fire",
        ),
        (
            "sensor.gaz_m3_jour_effectif",
            "gaz_m3_today_effective",
            Some("m³"),
            Some("gas"),
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_cout_jour",
            "gaz_cost_today",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_kwh_hier",
            "gaz_kwh_yesterday",
            Some("kWh"),
            Some("energy"),
            Some("total"),
            "mdi:history",
        ),
        (
            "sensor.gaz_kwh_avant_hier",
            "gaz_kwh_before_yesterday",
            Some("kWh"),
            Some("energy"),
            None,
            "mdi:history",
        ),
        (
            "sensor.gaz_kwh_j_3",
            "gaz_kwh_j_minus_3",
            Some("kWh"),
            Some("energy"),
            None,
            "mdi:history",
        ),
        (
            "sensor.gaz_cout_hier",
            "gaz_cost_yesterday",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_date",
            "gaz_official_last_day_date",
            None,
            None,
            None,
            "mdi:calendar-check",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_kwh",
            "gaz_official_last_day_kwh",
            Some("kWh"),
            Some("energy"),
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_m3",
            "gaz_official_last_day_m3",
            Some("m³"),
            Some("gas"),
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_cout",
            "gaz_official_last_day_cost",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_officiel_recalage_date",
            "gaz_official_alignment_status",
            None,
            None,
            None,
            "mdi:calendar-sync",
        ),
        (
            "sensor.gaz_officiel_ecart_telemetrie",
            "gaz_official_telemetry_delta",
            Some("kWh"),
            None,
            None,
            "mdi:delta",
        ),
        (
            "sensor.gaz_cout_mois",
            "gaz_cost_month",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_cout_annee",
            "gaz_cost_year",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_projection_mois",
            "gaz_month_projection_kwh",
            Some("kWh"),
            None,
            None,
            "mdi:chart-line",
        ),
        (
            "sensor.gaz_projection_cout_mois",
            "gaz_month_projection_cost",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_reference_jour_kwh",
            "gaz_reference_daily_kwh_sensor",
            Some("kWh/j"),
            None,
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_objectif_jour_kwh",
            "gaz_target_daily_kwh_sensor",
            Some("kWh/j"),
            None,
            None,
            "mdi:target",
        ),
        (
            "sensor.gaz_economie_jour_kwh",
            "gaz_daily_saving_kwh",
            Some("kWh"),
            None,
            None,
            "mdi:leaf",
        ),
        (
            "sensor.gaz_economie_jour_pourcentage",
            "gaz_daily_saving_percent",
            Some("%"),
            None,
            None,
            "mdi:percent",
        ),
        (
            "sensor.gaz_ecart_objectif_jour",
            "gaz_daily_target_delta",
            Some("kWh"),
            None,
            None,
            "mdi:target",
        ),
        (
            "sensor.gaz_ratio_objectif_jour",
            "gaz_daily_target_ratio",
            Some("%"),
            None,
            None,
            "mdi:gauge",
        ),
        (
            "sensor.gaz_economie_cumulee_mois_kwh",
            "gaz_monthly_cumulative_saving_kwh",
            Some("kWh"),
            None,
            None,
            "mdi:leaf-circle",
        ),
        (
            "sensor.gaz_economie_cumulee_mois_eur",
            "gaz_monthly_cumulative_saving_eur",
            Some("€"),
            None,
            None,
            "mdi:cash-multiple",
        ),
        (
            "sensor.gaz_conso_moyenne_journaliere_mois",
            "gaz_daily_avg_month",
            Some("kWh/j"),
            None,
            None,
            "mdi:calendar-today",
        ),
        (
            "sensor.gaz_statut_economie",
            "gaz_saving_status",
            None,
            None,
            None,
            "mdi:home-thermometer",
        ),
        (
            "sensor.gaz_dju_jour",
            "gaz_dju_day",
            Some("DJU"),
            None,
            None,
            "mdi:snowflake-thermometer",
        ),
        (
            "sensor.gaz_fraction_journee_ecoulee",
            "gaz_day_progress_fraction",
            None,
            None,
            None,
            "mdi:progress-clock",
        ),
        (
            "sensor.gaz_intensite_energetique",
            "gaz_energy_intensity",
            Some("kWh/DJU"),
            None,
            None,
            "mdi:chart-bell-curve",
        ),
        (
            "sensor.gaz_part_ecs_pourcentage",
            "gaz_share_dhw_percent",
            Some("%"),
            None,
            None,
            "mdi:water-boiler",
        ),
        (
            "sensor.gaz_part_chauffage_pourcentage",
            "gaz_share_heating_percent",
            Some("%"),
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.gaz_kwh_ecs_jour",
            "gaz_kwh_dhw_today",
            Some("kWh"),
            None,
            None,
            "mdi:water-boiler",
        ),
        (
            "sensor.gaz_kwh_chauffage_jour",
            "gaz_kwh_heating_today",
            Some("kWh"),
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.gaz_cout_ecs_jour",
            "gaz_cost_dhw_today",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_cout_chauffage_jour",
            "gaz_cost_heating_today",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_statut_ecs",
            "gaz_ecs_status",
            None,
            None,
            None,
            "mdi:water-boiler-auto",
        ),
        (
            "sensor.heating_kwh_per_dj",
            "heating_kwh_per_dj",
            Some("kWh/DJU"),
            None,
            Some("measurement"),
            "mdi:fire-circle",
        ),
        (
            "sensor.gaz_total_kwh_per_dj",
            "gaz_total_kwh_per_dj",
            Some("kWh/DJU"),
            None,
            Some("measurement"),
            "mdi:gas-burner",
        ),
        (
            "sensor.heating_condensing_ratio",
            "heating_condensing_ratio",
            Some("%"),
            None,
            None,
            "mdi:water-percent",
        ),
        (
            "sensor.heating_short_cycles",
            "heating_short_cycles",
            Some("cycles/h"),
            None,
            Some("measurement"),
            "mdi:chart-timeline-variant",
        ),
        (
            "sensor.heating_setpoint_gap",
            "heating_setpoint_gap",
            Some("°C"),
            None,
            Some("measurement"),
            "mdi:thermometer-chevron-up",
        ),
        (
            "sensor.hestia_heartbeat",
            "hestia_heartbeat",
            None,
            None,
            None,
            "mdi:heart-pulse",
        ),
        (
            "sensor.hestia_mode",
            "hestia_mode",
            None,
            None,
            None,
            "mdi:shield-check",
        ),
        (
            "sensor.hestia_uptime_seconds",
            "hestia_uptime_seconds",
            Some("s"),
            None,
            Some("measurement"),
            "mdi:timer-outline",
        ),
        (
            "sensor.hestia_vicare_writes_today",
            "hestia_vicare_writes_today",
            Some("writes"),
            None,
            Some("measurement"),
            "mdi:counter",
        ),
        (
            "sensor.hestia_last_decision",
            "hestia_last_decision",
            None,
            None,
            None,
            "mdi:information-outline",
        ),
        (
            "binary_sensor.hestia_ecs_boost_active",
            "hestia_ecs_boost_active",
            None,
            Some("running"),
            None,
            "mdi:water-boiler",
        ),
    ];
    specs
        .into_iter()
        .map(
            |(entity_id, unique_id, unit, device_class, state_class, icon)| {
                let mut definition = SensorDefinition::new(entity_id, unique_id, entity_id);
                if let Some(unit) = unit {
                    definition = definition.with_unit(unit);
                }
                if let Some(device_class) = device_class {
                    definition = definition.with_device_class(device_class);
                }
                if let Some(state_class) = state_class {
                    definition = definition.with_state_class(state_class);
                }
                definition.with_icon(icon)
            },
        )
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::{BinaryInterval, DailyEnergy, SensorReading, TempSample};
    use crate::ha::publisher::{FakePublisher, StatePublisher};
    use crate::ha::rest_client::HaStateHistoryPoint;
    use crate::store::sqlite::ShadowDiffEntry;
    use chrono::{NaiveDate, NaiveTime, TimeZone};
    use chrono_tz::Europe::Paris;

    fn paris_ms(date: &str, time: &str) -> i64 {
        let date = NaiveDate::parse_from_str(date, "%Y-%m-%d").unwrap();
        let time = NaiveTime::parse_from_str(time, "%H:%M:%S").unwrap();
        Paris
            .from_local_datetime(&chrono::NaiveDateTime::new(date, time))
            .single()
            .unwrap()
            .timestamp_millis()
    }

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

    #[test]
    fn instance_lock_rejects_double_acquire_and_releases_on_drop() {
        let root = std::env::temp_dir().join(format!(
            "hestia-instance-lock-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        let sqlite_path = root.join("nested").join("hestia.db");
        let lock_path = lock_path_for(&sqlite_path);
        assert_eq!(
            lock_path,
            PathBuf::from(format!("{}.lock", sqlite_path.display()))
        );

        let first = InstanceLock::acquire(&sqlite_path).unwrap();
        assert!(lock_path.exists(), "lock parent directory was not created");
        let error = InstanceLock::acquire(&sqlite_path).unwrap_err();
        let message = format!("{error:#}");
        assert!(message.contains("another hestiad process"), "{message}");
        assert!(message.contains("stop hestiad run"), "{message}");
        assert!(
            message.contains(&lock_path.display().to_string()),
            "{message}"
        );

        drop(first);
        let second = InstanceLock::acquire(&sqlite_path).unwrap();
        drop(second);
        std::fs::remove_dir_all(&root).ok();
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

    #[tokio::test]
    async fn dropped_mqtt_command_sender_latches_branch_closed() {
        let (command_tx, mut command_rx) = mpsc::channel::<DomainEvent>(1);
        drop(command_tx);
        assert!(command_rx.recv().await.is_none());

        let mut mqtt_commands_open = true;
        assert!(mark_mqtt_commands_closed(&mut mqtt_commands_open));
        assert!(!mqtt_commands_open);
        assert!(!mark_mqtt_commands_closed(&mut mqtt_commands_open));
    }

    #[tokio::test]
    async fn shutdown_race_cancels_pending_connect_and_backoff() {
        let connect = tokio::time::timeout(
            Duration::from_millis(50),
            race_shutdown(std::future::pending::<()>(), async { Ok(()) }),
        )
        .await
        .expect("pending connect ignored shutdown")
        .unwrap();
        assert!(matches!(connect, ShutdownRace::Shutdown));

        let backoff = tokio::time::timeout(
            Duration::from_millis(50),
            race_shutdown(tokio::time::sleep(Duration::from_secs(60)), async {
                tokio::time::sleep(Duration::from_millis(5)).await;
                Ok(())
            }),
        )
        .await
        .expect("backoff sleep ignored shutdown")
        .unwrap();
        assert!(matches!(backoff, ShutdownRace::Shutdown));
    }

    #[tokio::test]
    async fn sync_interval_cold_boot_on_without_open_state_interval_is_noop() {
        let store = StoreActor::open(":memory:").unwrap();
        let state = EngineState::default();

        sync_interval_store(&store, &state, IntervalKind::Burner, Some(true), 1_000)
            .await
            .unwrap();

        assert!(store
            .open_interval(IntervalKind::Burner)
            .await
            .unwrap()
            .is_none());
        assert!(store
            .intervals_between(None, 0, 2_000)
            .await
            .unwrap()
            .is_empty());

        let mut observed = EngineState::default();
        observed
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, 500));
        sync_interval_store(&store, &observed, IntervalKind::Burner, Some(true), 1_000)
            .await
            .unwrap();
        let rows = store.intervals_between(None, 0, 2_000).await.unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].started_at_ms, 500);
        store.shutdown().await.unwrap();
    }

    #[test]
    fn backfill_start_resolves_explicit_days_and_paris_month_defaults() {
        let today = NaiveDate::from_ymd_opt(2026, 12, 20).unwrap();
        let options = BackfillOptions::default();
        assert_eq!(
            backfill_start(&options, today).unwrap(),
            NaiveDate::from_ymd_opt(2026, 12, 1)
        );

        let options = BackfillOptions {
            since: Some(NaiveDate::from_ymd_opt(2026, 11, 1).unwrap()),
            ..BackfillOptions::default()
        };
        assert_eq!(
            backfill_start(&options, today).unwrap(),
            NaiveDate::from_ymd_opt(2026, 11, 1)
        );

        let options = BackfillOptions {
            days: Some(2),
            ..BackfillOptions::default()
        };
        assert_eq!(
            backfill_start(&options, today).unwrap(),
            NaiveDate::from_ymd_opt(2026, 12, 18)
        );

        let first = NaiveDate::from_ymd_opt(2026, 12, 1).unwrap();
        assert_eq!(
            backfill_start(&BackfillOptions::default(), first).unwrap(),
            None
        );
    }

    #[test]
    fn backfill_start_rejects_invalid_ranges_and_dju_base() {
        let today = NaiveDate::from_ymd_opt(2026, 12, 20).unwrap();
        let cases = [
            BackfillOptions {
                since: Some(today),
                ..BackfillOptions::default()
            },
            BackfillOptions {
                days: Some(0),
                ..BackfillOptions::default()
            },
            BackfillOptions {
                since: Some(today.pred_opt().unwrap()),
                days: Some(2),
                ..BackfillOptions::default()
            },
            BackfillOptions {
                dju_base: f64::NAN,
                ..BackfillOptions::default()
            },
        ];
        for options in cases {
            assert!(backfill_start(&options, today).is_err(), "{options:?}");
        }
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
    async fn publish_changed_values_dedups_and_caches_only_successes() {
        let fake = FakePublisher::new();
        let publisher: &dyn StatePublisher = &fake;
        let definition = SensorDefinition::new("sensor.test", "hestia_test", "Test");
        let definitions = BTreeMap::from([("sensor.test".to_owned(), definition)]);
        let mut cache = std::collections::HashMap::new();
        let value = SensorValue::new("sensor.test", "19.0").with_attribute("code", "optimal");

        publish_changed_values(
            publisher,
            &definitions,
            &mut cache,
            std::slice::from_ref(&value),
        )
        .await;
        assert_eq!(cache.get("sensor.test"), Some(&value));
        let sent = fake.published_messages().len();
        assert!(sent > 0);

        publish_changed_values(
            publisher,
            &definitions,
            &mut cache,
            std::slice::from_ref(&value),
        )
        .await;
        assert_eq!(fake.published_messages().len(), sent);

        let changed = SensorValue::new("sensor.test", "20.0").with_attribute("code", "optimal");
        publish_changed_values(
            publisher,
            &definitions,
            &mut cache,
            std::slice::from_ref(&changed),
        )
        .await;
        assert!(fake.published_messages().len() > sent);
        assert_eq!(cache.get("sensor.test"), Some(&changed));

        let wrong_definition = SensorDefinition::new("sensor.other", "hestia_other", "Other");
        let invalid_definitions = BTreeMap::from([("sensor.test".to_owned(), wrong_definition)]);
        let mut failed_cache = std::collections::HashMap::new();
        publish_changed_values(
            publisher,
            &invalid_definitions,
            &mut failed_cache,
            std::slice::from_ref(&value),
        )
        .await;
        assert!(failed_cache.is_empty());
    }

    fn event(entity_id: &str, command: Option<DomainEvent>) -> HaEvent {
        HaEvent {
            entity_id: entity_id.to_owned(),
            old_state: None,
            new_state: None,
            command,
        }
    }

    #[test]
    fn lot3_event_disposition_separates_coalesced_and_immediate_evaluations() {
        assert_eq!(
            event_disposition(&event("light.salon", None), false),
            EventDisposition::Ignore
        );
        assert_eq!(
            event_disposition(&event("sensor.thermo_1_temperature", None), false),
            EventDisposition::Coalesce
        );
        assert_eq!(
            event_disposition(&event(HEARTBEAT_ENTITY, None), false),
            EventDisposition::Immediate
        );
        assert_eq!(
            event_disposition(
                &event("hestia_command", Some(DomainEvent::EcsBoost1h)),
                false
            ),
            EventDisposition::Immediate
        );
    }

    #[test]
    fn lot_b_event_disposition_drops_self_published_echoes_unless_shadow_parity() {
        for entity_id in decoder::SELF_PUBLISHED_ENTITIES {
            assert_eq!(
                event_disposition(&event(entity_id, None), false),
                EventDisposition::Ignore,
                "echo loop still open for {entity_id}"
            );
            assert_eq!(
                event_disposition(&event(entity_id, None), true),
                EventDisposition::Coalesce,
                "live shadow parity lost for {entity_id}"
            );
        }
    }

    #[test]
    fn lot3_coalesce_deadline_is_set_once_for_a_burst() {
        let start = tokio::time::Instant::now();
        let first = arm_coalesce_deadline(None, start);
        assert_eq!(first, Some(start + Duration::from_millis(150)));

        let later = arm_coalesce_deadline(first, start + Duration::from_millis(75));
        assert_eq!(later, first, "a burst must not extend the latency cap");
    }

    #[test]
    fn lot3_quota_sync_due_tracks_the_paris_date() {
        let before = paris_ms("2026-03-28", "23:30:00");
        let after = paris_ms("2026-03-29", "00:30:00");
        assert!(quota_sync_due(None, before));
        assert!(!quota_sync_due(Some("2026-03-28"), before));
        assert!(quota_sync_due(Some("2026-03-28"), after));
        assert!(!quota_sync_due(Some("2026-03-29"), after));
    }

    #[test]
    fn lot_a_daily_purge_triggers_at_0330_paris_at_most_once_per_date() {
        // Before 03:30 local: no purge.
        let before = paris_ms("2026-12-21", "03:29:00");
        assert_eq!(should_run_daily_purge(before, None), None);
        let at_0300 = paris_ms("2026-12-21", "03:00:00");
        assert_eq!(should_run_daily_purge(at_0300, None), None);
        let midnight = paris_ms("2026-12-21", "00:00:00");
        assert_eq!(should_run_daily_purge(midnight, None), None);

        // Exactly 03:30 local: triggers.
        let at_0330 = paris_ms("2026-12-21", "03:30:00");
        assert_eq!(
            should_run_daily_purge(at_0330, None),
            Some("2026-12-21".to_owned())
        );

        // After 03:30 local: still triggers (e.g. daemon started late).
        let at_noon = paris_ms("2026-12-21", "12:00:00");
        assert_eq!(
            should_run_daily_purge(at_noon, None),
            Some("2026-12-21".to_owned())
        );
        let at_2359 = paris_ms("2026-12-21", "23:59:00");
        assert_eq!(
            should_run_daily_purge(at_2359, None),
            Some("2026-12-21".to_owned())
        );

        // Already purged today: does not trigger again.
        assert_eq!(should_run_daily_purge(at_noon, Some("2026-12-21")), None);
        assert_eq!(should_run_daily_purge(at_2359, Some("2026-12-21")), None);

        // Next calendar date: triggers again.
        let next_day = paris_ms("2026-12-22", "03:30:00");
        assert_eq!(
            should_run_daily_purge(next_day, Some("2026-12-21")),
            Some("2026-12-22".to_owned())
        );

        // Summer time (UTC+2): 03:30 CEST = 01:30 UTC.
        let summer_0330 = paris_ms("2026-07-15", "03:30:00");
        assert_eq!(
            should_run_daily_purge(summer_0330, None),
            Some("2026-07-15".to_owned())
        );
        let summer_before = paris_ms("2026-07-15", "03:29:00");
        assert_eq!(should_run_daily_purge(summer_before, None), None);
    }

    #[test]
    fn lot3_state_map_keeps_only_inputs_and_the_heartbeat() {
        let entity_ids = [
            "sensor.thermo_1_temperature",
            "binary_sensor.vitrocrossal_300_cu3a_burner",
            "climate.vitrocrossal_300_cu3a_heating",
            HEARTBEAT_ENTITY,
            "light.salon",
            "sensor.hestia_mode",
            "timer.hot_water_boost",
            "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump",
        ];
        let states = entity_ids
            .into_iter()
            .map(|entity_id| HaState {
                entity_id: entity_id.to_owned(),
                state: "0".to_owned(),
                attributes: Default::default(),
            })
            .collect();

        let mapped = state_map(states);
        let retained: BTreeSet<_> = mapped.keys().map(String::as_str).collect();

        assert_eq!(
            retained,
            BTreeSet::from([
                "sensor.thermo_1_temperature",
                "binary_sensor.vitrocrossal_300_cu3a_burner",
                "climate.vitrocrossal_300_cu3a_heating",
                HEARTBEAT_ENTITY,
            ])
        );
    }

    #[test]
    fn heartbeat_gate_silences_a_missing_helper_until_it_appears() {
        let mut states = BTreeMap::new();
        let mut missing_logged = false;

        assert!(!should_send_ws_heartbeat(&states, &mut missing_logged));
        assert!(missing_logged);
        assert!(!should_send_ws_heartbeat(&states, &mut missing_logged));

        states.insert(
            HEARTBEAT_ENTITY.to_owned(),
            HaState {
                entity_id: HEARTBEAT_ENTITY.to_owned(),
                state: "2026-12-21 12:00:00".to_owned(),
                attributes: Default::default(),
            },
        );
        assert!(should_send_ws_heartbeat(&states, &mut missing_logged));
    }

    fn shadow_entry(
        id: i64,
        subject: &str,
        rust_value: Option<&str>,
        ha_live_value: Option<&str>,
        diverged: bool,
    ) -> ShadowDiffEntry {
        ShadowDiffEntry {
            id,
            ts_ms: id,
            subject: subject.to_owned(),
            rust_value: rust_value.map(str::to_owned),
            ha_live_value: ha_live_value.map(str::to_owned),
            diverged,
            reason: None,
        }
    }

    #[test]
    fn shadow_summary_groups_subjects_and_keeps_the_latest_values() {
        let rows = vec![
            shadow_entry(1, "vicare_target", Some("19"), Some("18"), true),
            shadow_entry(2, "ecs_target", Some("50"), Some("10"), true),
            shadow_entry(3, "vicare_target", Some("20"), None, false),
        ];

        let summary = summarize_shadow_rows(&rows);

        assert_eq!(summary.len(), 2);
        assert_eq!(summary[0].subject, "ecs_target");
        assert_eq!(summary[0].total, 1);
        assert_eq!(summary[0].diverged, 1);
        assert_eq!(summary[1].subject, "vicare_target");
        assert_eq!(summary[1].total, 2);
        assert_eq!(summary[1].diverged, 1);
        assert_eq!(summary[1].last_rust, "20");
        assert_eq!(summary[1].last_ha, "");
    }

    fn timed_shadow_row(
        id: i64,
        ts_ms: i64,
        subject: &str,
        rust_value: Option<&str>,
        diverged: bool,
    ) -> ShadowDiffEntry {
        ShadowDiffEntry {
            id,
            ts_ms,
            subject: subject.to_owned(),
            rust_value: rust_value.map(str::to_owned),
            ha_live_value: None,
            diverged,
            reason: None,
        }
    }

    #[test]
    fn shadow_episodes_classifies_an_aged_zigbee_burst_as_transient() {
        let rows = vec![
            timed_shadow_row(3, 2_000, "trv", Some("25"), true),
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 1_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 1_000_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        let episode = &episodes[0];
        assert_eq!(episode.class, DivergenceClass::Transient);
        assert_eq!(episode.subject, "trv");
        assert_eq!(episode.rust_value, "25");
        assert_eq!(episode.start_ms, 0);
        assert_eq!(episode.end_ms, 2_000);
        assert_eq!(episode.span_s, 2.0);
        assert_eq!(episode.count, 3);
    }

    #[test]
    fn shadow_episodes_classifies_an_aged_vicare_burst_as_transient() {
        let rows = vec![
            timed_shadow_row(1, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(2, 107_000, "vicare_target", Some("19"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        assert_eq!(episodes[0].class, DivergenceClass::Transient);
        assert_eq!(episodes[0].span_s, 107.0);
        assert_eq!(episodes[0].count, 2);
    }

    #[test]
    fn shadow_episodes_keeps_a_sustained_burst_persistent() {
        let rows = vec![
            timed_shadow_row(1, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(2, 90_000, "vicare_target", Some("19"), true),
            timed_shadow_row(3, 180_000, "vicare_target", Some("19"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        assert_eq!(episodes[0].class, DivergenceClass::Persistent);
        assert_eq!(episodes[0].span_s, 180.0);
    }

    #[test]
    fn shadow_episodes_keeps_a_recent_open_burst_persistent() {
        let rows = vec![
            timed_shadow_row(1, 1_000, "trv", Some("25"), true),
            timed_shadow_row(2, 2_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 100_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        assert_eq!(episodes[0].class, DivergenceClass::Persistent);
        assert_eq!(episodes[0].span_s, 1.0);
    }

    #[test]
    fn shadow_episodes_splits_on_a_matching_non_diverged_row() {
        let rows = vec![
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 1_000, "trv", Some("25"), false),
            timed_shadow_row(3, 2_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 2);
        assert_eq!(episodes[0].start_ms, 0);
        assert_eq!(episodes[1].start_ms, 2_000);
        assert!(episodes
            .iter()
            .all(|episode| episode.class == DivergenceClass::Transient));
    }

    #[test]
    fn shadow_episodes_splits_when_the_rust_value_changes() {
        let rows = vec![
            timed_shadow_row(1, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(2, 1_000, "vicare_target", Some("20"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 2);
        assert_eq!(episodes[0].rust_value, "19");
        assert_eq!(episodes[1].rust_value, "20");
    }

    #[test]
    fn shadow_episodes_splits_when_the_gap_exceeds_the_threshold() {
        let rows = vec![
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 1_000, "trv", Some("25"), true),
            timed_shadow_row(3, 152_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 2);
        assert_eq!(episodes[0].count, 2);
        assert_eq!(episodes[0].end_ms, 1_000);
        assert_eq!(episodes[1].count, 1);
        assert_eq!(episodes[1].start_ms, 152_000);
    }

    #[test]
    fn shadow_episodes_returns_empty_for_empty_or_non_diverged_input() {
        assert!(classify_shadow_episodes(&[], 500_000, SHADOW_TRANSIENT_MS).is_empty());
        let rows = vec![timed_shadow_row(1, 0, "trv", Some("25"), false)];
        assert!(classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS).is_empty());
    }

    #[test]
    fn shadow_episode_counts_separates_transient_and_persistent() {
        let rows = vec![
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(3, 90_000, "vicare_target", Some("19"), true),
            timed_shadow_row(4, 180_000, "vicare_target", Some("19"), true),
        ];
        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(shadow_episode_counts(&episodes), (1, 1));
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

    #[tokio::test]
    async fn persist_state_rejects_non_finite_values_before_writing() {
        let path = std::env::temp_dir().join(format!(
            "hestia-persist-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ));
        let store = StoreActor::open(&path).unwrap();

        let mut engine_float = EngineState::default();
        engine_float.last_dju = Some(f64::NAN);
        let mut daily_float = EngineState::default();
        let mut day = DailyEnergy::empty("2026-01-15", 0);
        day.total_burner_s = f64::INFINITY;
        daily_float.daily_energy.insert(day.paris_date.clone(), day);
        let mut sample_float = EngineState::default();
        sample_float
            .temp_samples
            .push(TempSample::new("outside", 1, f64::NEG_INFINITY));

        for (field, state) in [
            ("last_dju", engine_float),
            ("daily_energy[2026-01-15].total_burner_s", daily_float),
            ("temp_samples[0].temp_c", sample_float),
        ] {
            let error = persist_state(&store, &state, 1).await.unwrap_err();
            assert!(error.to_string().contains(field), "{error}");
            assert_eq!(store.kv_get(ENGINE_STATE_KEY).await.unwrap(), None);
        }

        store.shutdown().await.unwrap();
        for suffix in ["", "-wal", "-shm"] {
            std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
        }
    }

    #[tokio::test]
    async fn backup_cli_creates_an_independently_readable_destination() {
        let source = std::env::temp_dir().join(format!(
            "hestia-backup-source-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ));
        let destination = std::env::temp_dir().join(format!(
            "hestia-backup-destination-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ));
        let config = Config::from_lookup(|key| match key {
            "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
            "HA_TOKEN" => Some("dummy".to_owned()),
            "MQTT_HOST" => Some("127.0.0.1".to_owned()),
            "HESTIA_SQLITE_PATH" => Some(source.to_string_lossy().into_owned()),
            _ => None,
        })
        .unwrap();
        let store = StoreActor::open(&source).unwrap();
        store.kv_set("key", "value", 1).await.unwrap();
        store.shutdown().await.unwrap();

        backup(config, destination.clone()).await.unwrap();

        let backup = StoreActor::open(&destination).unwrap();
        assert_eq!(backup.integrity_check().await.unwrap(), "ok");
        assert_eq!(
            backup.kv_get("key").await.unwrap(),
            Some("value".to_owned())
        );
        backup.shutdown().await.unwrap();
        for path in [&source, &destination] {
            for suffix in ["", "-wal", "-shm"] {
                std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
            }
        }
    }

    fn backup_test_path(tag: &str) -> PathBuf {
        std::env::temp_dir().join(format!(
            "hestia-{tag}-backup-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ))
    }

    fn valid_backup(tag: &str) -> PathBuf {
        let path = backup_test_path(tag);
        let store = crate::store::SqliteStore::open_in_memory().unwrap();
        store.kv_set("key", "value", 1).unwrap();
        store.backup(&path).unwrap();
        path
    }

    async fn assert_backup_rejected_without_mutation(path: &Path, expected_error: &str) {
        let before = std::fs::read(path).unwrap();
        let result = verify_backup_destination(path).await;
        let after = std::fs::read(path).unwrap();
        let sidecars_exist = ["-wal", "-shm"]
            .iter()
            .any(|suffix| PathBuf::from(format!("{}{suffix}", path.display())).exists());
        for suffix in ["", "-wal", "-shm", "-journal"] {
            std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
        }

        let error = result.unwrap_err();
        let message = format!("{error:#}");
        assert!(
            message.contains(expected_error),
            "expected `{expected_error}` in `{message}`"
        );
        assert_eq!(after, before, "verification changed the destination bytes");
        assert!(!sidecars_exist, "verification created SQLite sidecars");
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_an_empty_file_without_mutating_it() {
        let path = backup_test_path("empty");
        std::fs::write(&path, b"").unwrap();
        assert_backup_rejected_without_mutation(
            &path,
            "missing required Hestia table `schema_meta`",
        )
        .await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_a_foreign_database_without_mutating_it() {
        let path = backup_test_path("foreign");
        let connection = rusqlite::Connection::open(&path).unwrap();
        connection
            .execute_batch("CREATE TABLE unrelated (id INTEGER PRIMARY KEY); INSERT INTO unrelated VALUES (1);")
            .unwrap();
        connection.close().unwrap();
        assert_backup_rejected_without_mutation(
            &path,
            "missing required Hestia table `schema_meta`",
        )
        .await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_a_non_database() {
        let path = backup_test_path("invalid");
        std::fs::write(&path, b"not a sqlite database").unwrap();
        assert_backup_rejected_without_mutation(&path, "backup destination").await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_a_wrong_schema_version() {
        let path = valid_backup("wrong-version");
        let connection = rusqlite::Connection::open(&path).unwrap();
        let updated = connection
            .execute("UPDATE schema_meta SET version = 99 WHERE version = 1", [])
            .unwrap();
        assert_eq!(updated, 1);
        connection.close().unwrap();

        assert_backup_rejected_without_mutation(&path, "expected schema version 1, found 99").await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_logical_corruption() {
        let path = valid_backup("corrupt");
        let connection = rusqlite::Connection::open(&path).unwrap();
        // Leave every Hestia table and the schema version readable, but orphan
        // the index b-tree so integrity_check returns a non-ok diagnostic.
        connection
            .execute_batch(
                "PRAGMA writable_schema = ON;
                 DELETE FROM sqlite_master
                 WHERE type = 'index' AND name = 'idx_action_log_ts';
                 PRAGMA schema_version = 42;",
            )
            .unwrap();
        connection.close().unwrap();

        assert_backup_rejected_without_mutation(&path, "integrity_check failed").await;
    }

    // --- Lot B regression tests ---

    #[tokio::test]
    async fn lot_b_load_state_restores_locked_valve_from_safety_locks() {
        let store = StoreActor::open(":memory:").unwrap();
        let locked = ValveLockState::Locked {
            locked_at_ms: 1_000,
            reason: "scripted lock".to_owned(),
        };
        // kv_state says Normal (or is missing entirely) while the dedicated
        // safety row still reports Locked: the lock must be restored.
        store
            .safety_set(TRV_LOCK_KEY, locked.clone(), 1_000)
            .await
            .unwrap();
        let state = load_state(&store, 2_000).await.unwrap();
        assert_eq!(
            state.valve_lock, locked,
            "safety_locks Locked must win over a reset kv_state"
        );

        // A kv_state that already agrees is left untouched.
        let mut agreeing = EngineState::default();
        agreeing.valve_lock = locked.clone();
        let json = serde_json::to_string(&agreeing).unwrap();
        store.kv_set(ENGINE_STATE_KEY, &json, 2_000).await.unwrap();
        let state = load_state(&store, 3_000).await.unwrap();
        assert_eq!(state.valve_lock, locked);

        // A non-locked safety row never overrides the kv_state.
        let store2 = StoreActor::open(":memory:").unwrap();
        store2
            .safety_set(TRV_LOCK_KEY, ValveLockState::Normal, 1_000)
            .await
            .unwrap();
        let mut suspecting = EngineState::default();
        suspecting.valve_lock = ValveLockState::Suspecting {
            anomaly_since_ms: 5,
            accumulated_hot_ms: 6,
            last_hot_boiler_ms: None,
            last_recovery_ms: None,
        };
        let json = serde_json::to_string(&suspecting).unwrap();
        store2.kv_set(ENGINE_STATE_KEY, &json, 2_000).await.unwrap();
        let state = load_state(&store2, 3_000).await.unwrap();
        assert_eq!(state.valve_lock, suspecting.valve_lock);

        store.shutdown().await.unwrap();
        store2.shutdown().await.unwrap();
    }

    #[test]
    fn lot_b_alert_domain_maps_every_engine_alert_key() {
        let cases: &[(&str, Option<ControlDomain>)] = &[
            ("aeration_chambre_detected", Some(ControlDomain::Aeration)),
            ("aeration_salon_detected", Some(ControlDomain::Aeration)),
            ("ecs_invalid_timestamp", Some(ControlDomain::Ecs)),
            ("ecs_legionella_hard_stop", Some(ControlDomain::Ecs)),
            ("ecs_heating_fault", Some(ControlDomain::Ecs)),
            (
                "gas_evening_overconsumption",
                Some(ControlDomain::GasFactor),
            ),
            (
                "gas_absence_overconsumption",
                Some(ControlDomain::GasFactor),
            ),
            ("burner_short_cycles", Some(ControlDomain::GasFactor)),
            ("heating_room_sensors_lost", Some(ControlDomain::Heating)),
            ("heating_room_sensor_lost", Some(ControlDomain::Heating)),
            ("trv_low_voltage", Some(ControlDomain::Trv)),
            ("trv_calibration", Some(ControlDomain::Trv)),
            ("trv_valve_alarm", Some(ControlDomain::Trv)),
            ("trv_valve_locked", Some(ControlDomain::Trv)),
            ("trv_return_lock_reminder", Some(ControlDomain::Trv)),
            ("trv_morning_reminder", Some(ControlDomain::Trv)),
            ("curve_shift_drift", Some(ControlDomain::Curve)),
            ("vicare_daily_quota_warning", None),
            ("some_future_unmapped_alert", None),
        ];
        for (key, expected) in cases {
            let alert = Alert::new(*key, crate::domain::types::Severity::Warning, "t", "m");
            assert_eq!(
                alert_domain(&alert),
                *expected,
                "wrong domain for alert key {key}"
            );
        }
    }

    #[test]
    fn lot_b_partial_cutover_keeps_other_domains_in_shadow() {
        let gas_only = BTreeSet::from([ControlDomain::GasFactor]);
        let gas_alert = Alert::new(
            "gas_evening_overconsumption",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );
        let heating_alert = Alert::new(
            "heating_room_sensor_lost",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );
        let trv_alert = Alert::new(
            "trv_valve_locked",
            crate::domain::types::Severity::Critical,
            "t",
            "m",
        );
        let unmapped = Alert::new(
            "vicare_daily_quota_warning",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );

        // Enabling gas_factor alone must not un-shadow heating/trv alerts.
        assert!(!alert_is_shadow(&gas_alert, &gas_only));
        assert!(alert_is_shadow(&heating_alert, &gas_only));
        assert!(alert_is_shadow(&trv_alert, &gas_only));
        assert!(alert_is_shadow(&unmapped, &gas_only));

        // Full shadow: everything is shadow.
        let none = BTreeSet::new();
        assert!(alert_is_shadow(&gas_alert, &none));
        assert!(alert_is_shadow(&heating_alert, &none));

        // Full cutover: every mapped domain is live; unmapped stays shadow.
        let all = BTreeSet::from(ControlDomain::ALL);
        assert!(!alert_is_shadow(&gas_alert, &all));
        assert!(!alert_is_shadow(&heating_alert, &all));
        assert!(!alert_is_shadow(&trv_alert, &all));
        assert!(alert_is_shadow(&unmapped, &all));
    }

    #[tokio::test]
    async fn lot_b_backup_is_atomic_idempotent_and_prunes_after_thirty_days() {
        let root = std::env::temp_dir().join(format!(
            "hestia-lotb-backup-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        let source = root.join("hestia.db");
        std::fs::create_dir_all(&root).unwrap();
        // Date the destination with the real current Paris date so the
        // backup's own retention prune (which uses the real clock) always
        // keeps it, whenever this test runs.
        let now_ms = SystemClock.now_ms();
        let today = paris_datetime(now_ms).unwrap().date_naive();
        let out = root
            .join("backups")
            .join(format!("hestia-{}.db", today.format("%Y-%m-%d")));
        let config = Config::from_lookup(|key| match key {
            "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
            "HA_TOKEN" => Some("dummy".to_owned()),
            "MQTT_HOST" => Some("127.0.0.1".to_owned()),
            "HESTIA_SQLITE_PATH" => Some(source.to_string_lossy().into_owned()),
            _ => None,
        })
        .unwrap();
        let store = StoreActor::open(&source).unwrap();
        store.kv_set("key", "value", 1).await.unwrap();
        store.shutdown().await.unwrap();

        // Same-day retry to the SAME path succeeds idempotently (atomic
        // temp-file + rename), where a plain VACUUM INTO would fail because
        // the destination already exists.
        backup(config.clone(), out.clone()).await.unwrap();
        backup(config.clone(), out.clone()).await.unwrap();
        let verify = StoreActor::open(&out).unwrap();
        assert_eq!(verify.integrity_check().await.unwrap(), "ok");
        assert_eq!(
            verify.kv_get("key").await.unwrap(),
            Some("value".to_owned())
        );
        verify.shutdown().await.unwrap();
        // No temp file was left behind.
        let leftovers: Vec<_> = std::fs::read_dir(out.parent().unwrap())
            .unwrap()
            .filter_map(|entry| entry.ok())
            .map(|entry| entry.file_name().to_string_lossy().into_owned())
            .filter(|name| name.contains(".tmp."))
            .collect();
        assert!(
            leftovers.is_empty(),
            "temp files left behind: {leftovers:?}"
        );

        // Retention: files strictly older than 30 days are pruned; newer
        // files and unrelated names are never touched.
        let dir = out.parent().unwrap();
        let dated = |days_ago: i64| {
            dir.join(format!(
                "hestia-{}.db",
                (today - ChronoDuration::days(days_ago)).format("%Y-%m-%d")
            ))
        };
        let old = dated(31);
        let edge = dated(30);
        let new = dated(1);
        let unrelated = dir.join("hestia-2020-01-10.db.bak");
        let bad_name = dir.join("hestia-not-a-date.db");
        let other = dir.join("random.txt");
        for path in [&old, &edge, &new, &unrelated, &bad_name, &other] {
            std::fs::write(path, b"x").unwrap();
        }
        prune_old_backups(&out, now_ms).unwrap();
        assert!(!old.exists(), "31-day-old backup must be pruned");
        assert!(edge.exists(), "exactly 30-day-old backup must be kept");
        assert!(new.exists(), "recent backup must be kept");
        assert!(unrelated.exists(), "unrelated suffix must never be touched");
        assert!(bad_name.exists(), "non-date name must never be touched");
        assert!(other.exists(), "unrelated file must never be touched");
        assert!(out.exists(), "the just-written backup must be kept");

        std::fs::remove_dir_all(&root).ok();
    }
}
