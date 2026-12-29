//! Boiler telemetry domain: burner/DHW interval tracking, energy model, cycle
//! health, short-cycle alerting, condensation estimate and global health.
//!
//! Replaces the legacy `vitrocrossal_telemetry.yaml` / `gaz_performance.yaml`
//! template sensors and the `vitrocrossal_alerte_court_cycle` automation with a
//! deterministic, restart-persistent evaluation.
//!
//! # Invariants
//!
//! * **Intervals witness observed edges only.** `burner` and `dhw_charging`
//!   levels are tracked as persisted [`BinaryInterval`]s. Only `Valid` readings
//!   drive transitions; invalid readings never fabricate an edge. A level
//!   already ON at a cold boot is adopted into `last_*` without inventing a
//!   start timestamp (no phantom start, no fabricated runtime). Because the
//!   intervals live in the persisted `EngineState`, restarts are transparent.
//! * **Geometric DHW/heat split.** Per burner interval, DHW time is the
//!   geometric intersection `burner ∩ dhw` (clipped to the burner window, merged
//!   disjoint) and heat time is the complement `burner \ dhw`. DHW can therefore
//!   never exceed burner time — even when a DHW charge outlasts its burner run —
//!   and heat is a sum of non-negative durations, guaranteed >= 0.
//! * **Europe/Paris midnight split.** Every portion is split at local calendar
//!   midnights, so 23 h/25 h DST days are handled by construction. Daily totals
//!   are keyed by the exact Paris date (`YYYY-MM-DD`).
//! * **Retention.** Intervals overlapping today or yesterday (Paris) are always
//!   retained in full, so those daily aggregates are exact; only today's and
//!   yesterday's `DailyEnergy` entries are rewritten, older dates are final.
//! * **Field ownership.** Telemetry writes only `burner_starts`,
//!   `total_burner_s`, `dhw_burner_s`, `heat_burner_s`, `estimated_*`,
//!   `finalized` and `updated_at_ms`. `avg_dju`, `ref_kwh`, `target_kwh`,
//!   `gazpar_*` and `converter_factor` belong to the gas domain and are never
//!   touched here.
//! * **Energy model (GRDF-calibrated).** `estimated_kwh = heat_h * 8.0 +
//!   starts * 0.10 + dhw_h * 20.5`; the start term is attributed to heating
//!   (`estimated_heat_kwh = heat_h * 8.0 + starts * 0.10`,
//!   `estimated_dhw_kwh = dhw_h * 20.5`).
//! * **Matrix power.** `P(mod) = 4.5 + ((clamp(mod, 18, 100) - 18) / 82) * 19.1`
//!   kW PCS when the burner is ON, `0.0` when OFF, and unknown (never phantom
//!   power) when the level or the modulation is unknown.
//! * **Missing data stays missing.** Before any burner/DHW level has been
//!   observed, every optional output is `None` and sensors publish
//!   `unavailable` rather than a fabricated zero.

use super::model::{EngineState, WorldSnapshot};
use super::types::{
    Alert, BinaryInterval, Command, CycleHealth, DailyEnergy, IntervalKind, SensorReading,
    SensorValue, Severity,
};
use chrono::{Duration, TimeZone};
use chrono_tz::Europe::Paris;
use std::collections::BTreeMap;

/// Sliding window for `starts_last_hour`.
const LAST_HOUR_MS: i64 = 3_600_000;
/// Matrix curve floor, kW PCS at 18 % modulation.
const MATRIX_MIN_KW: f64 = 4.5;
/// Matrix curve span, kW PCS between 18 % and 100 % modulation.
const MATRIX_SPAN_KW: f64 = 19.1;
const MOD_MIN_PCT: f64 = 18.0;
const MOD_MAX_PCT: f64 = 100.0;
const MOD_SPAN_PCT: f64 = MOD_MAX_PCT - MOD_MIN_PCT;
/// GRDF-calibrated energy model coefficients.
const HEAT_KW: f64 = 8.0;
const START_KWH: f64 = 0.10;
const DHW_KW: f64 = 20.5;
/// Cycle health thresholds on the day's average cycle duration, minutes.
const CYCLE_OPTIMAL_MIN_MINUTES: f64 = 18.0;
const CYCLE_MODERATE_MIN_MINUTES: f64 = 10.0;
/// Short-cycle alert: more than 6 starts/h, sustained 15 min, DHW off >= 10 min,
/// at most one alert every 2 h (legacy automation conditions).
const SHORT_CYCLE_STARTS_PER_HOUR: u64 = 6;
const SHORT_CYCLE_SUSTAIN_MS: i64 = 15 * 60_000;
const SHORT_CYCLE_ANTIREPEAT_MS: i64 = 2 * 3_600_000;
const DHW_OFF_GUARD_MS: i64 = 10 * 60_000;
/// Blind-observation gap beyond which an open burner/DHW interval is closed
/// at the last valid observation (power cut, daemon down, ViCare
/// `unavailable`) instead of accruing phantom runtime. A real cycle keeps
/// receiving `Valid` readings at least every minute, so it never trips this.
pub const OBSERVATION_GAP_CLOSE_MS: i64 = 10 * 60_000;
/// Minimum duration of an interval considered by the boot auto-repair
/// (`runtime::repair_outage_intervals`): only intervals longer than this can
/// be outage-corrupted, which keeps short legitimate cycles out of scope.
pub const OUTAGE_REPAIR_MIN_DURATION_MS: i64 = 60 * 60_000;
/// Global health: short-cycle signal (legacy health sensor used >= 5 starts/h
/// or the short-cycle status).
const HEALTH_SHORT_CYCLE_STARTS: u64 = 5;
/// Global health: gas ratio alert threshold, % of the day target.
const GAS_RATIO_ALERT_PCT: f64 = 130.0;
/// Global health: low battery / voltage floors.
const LOW_VOLTAGE_MV: f64 = 2350.0;
const LOW_BATTERY_PCT: f64 = 20.0;
/// Unified condensation thresholds, °C on the single supply probe.
const CONDENSATION_MAX_C: f64 = 54.0;
const CONDENSATION_PARTIAL_C: f64 = 60.0;
/// Unified condensation efficiency figures: maximal band 94-98 %, partial band
/// 88-92 %, out of range below 88 % (legacy point claims ~98/~92/<88 were
/// majorations; the bands below are the corrected honest ranges).
const CONDENSATION_MAX_CEILING_PCT: f64 = 98.0;
const CONDENSATION_MAX_FLOOR_PCT: f64 = 94.0;
const CONDENSATION_PARTIAL_CEILING_PCT: f64 = 92.0;
const CONDENSATION_PARTIAL_FLOOR_PCT: f64 = 88.0;
const CONDENSATION_OUT_OF_RANGE_CEILING_PCT: f64 = 88.0;

/// Outcome of one telemetry evaluation.
///
/// `Default` is derived so sibling domains (e.g. gas) can build stub decisions
/// in their own tests; every field defaults to empty/`None`/`0`.
#[derive(Debug, Default)]
pub struct TelemetryDecision {
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
    pub starts_last_hour: u64,
    pub dhw_burner_h_today: Option<f64>,
    pub daily: Option<DailyEnergy>,
    pub cycle_health: Option<CycleHealth>,
    pub burner_power_kw: Option<f64>,
}

/// Canonical condensation band on the single ViCare supply probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CondensationBand {
    /// Burner off: no condensation claim.
    Rest,
    /// DHW charging: high temperature is normal, no condensation claim.
    Dhw,
    /// supply <= 54 °C: maximal condensation, estimated 94-98 %.
    Maximal,
    /// supply <= 60 °C: partial condensation, estimated 88-92 %.
    Partial,
    /// supply > 60 °C: out of the condensing range, below 88 %.
    OutOfRange,
}

impl CondensationBand {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Rest => "rest",
            Self::Dhw => "dhw",
            Self::Maximal => "maximal",
            Self::Partial => "partial",
            Self::OutOfRange => "out_of_range",
        }
    }

    /// French dashboard label; [`Self::as_str`] remains the stable machine code.
    pub fn label_fr(self) -> &'static str {
        match self {
            Self::Rest => "Repos",
            Self::Dhw => "🔵 Production Eau Chaude (T° élevée normale)",
            Self::Maximal => "🟢 Condensation Maximale (94–98 %)",
            Self::Partial => "🟡 Condensation Partielle (88–92 %)",
            Self::OutOfRange => "🟠 Hors plage condensation (< 88 %)",
        }
    }
}

/// Global heating health, highest-priority issue first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HealthState {
    ValveLocked,
    LowBattery,
    ValveFault,
    ShortCycles,
    GasOverconsumption,
    FrostProtection,
    Optimal,
}

impl HealthState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ValveLocked => "valve_locked",
            Self::LowBattery => "low_battery",
            Self::ValveFault => "valve_fault",
            Self::ShortCycles => "short_cycles",
            Self::GasOverconsumption => "gas_overconsumption",
            Self::FrostProtection => "frost_protection",
            Self::Optimal => "optimal",
        }
    }

    /// French dashboard label; [`Self::as_str`] remains the stable machine code.
    pub fn label_fr(self) -> &'static str {
        match self {
            Self::ValveLocked => "🔴 Vanne chambre verrouillée",
            Self::LowBattery => "🟠 Piles sonde/vanne faibles",
            Self::ValveFault => "🟠 Défaut vanne chambre",
            Self::ShortCycles => "🔴 Courts-cycles détectés",
            Self::GasOverconsumption => "🟠 Surconsommation (> +30 % cible)",
            Self::FrostProtection => "🔵 Antigel A3 actif",
            Self::Optimal => "🟢 Optimal",
        }
    }
}

/// Per-date aggregation of the retained intervals.
#[derive(Debug, Default, Clone, Copy)]
struct DayAggregate {
    total_burner_s: f64,
    dhw_burner_s: f64,
    heat_burner_s: f64,
    burner_starts: u64,
}

/// Which part of a burner window a portion belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Portion {
    Dhw,
    Heat,
}

/// A half-open ms time window `[start, end)`.
type Window = (i64, i64);

/// `(dhw, heat)` portion lists of one burner window.
type Coverage = (Vec<Window>, Vec<Window>);

/// Evaluates boiler telemetry.
///
/// Pure and deterministic: only `snapshot`, `state` and `now_ms` are read.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> TelemetryDecision {
    evaluate_with_metrics(snapshot, state, now_ms, true)
}

/// Evaluate with an explicit condensation/metrics policy for raw shadow parity.
pub fn evaluate_with_metrics(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    corrected_metrics: bool,
) -> TelemetryDecision {
    track_level(&snapshot.burner, state, IntervalKind::Burner, now_ms);
    track_level(
        &snapshot.dhw_charging,
        state,
        IntervalKind::DhwCharging,
        now_ms,
    );
    reconcile_open_intervals(state, now_ms);
    prune_intervals(state, now_ms);

    let observed = is_observed(state);
    let burner_on = state.last_burner;
    let dhw_on = state.last_dhw_charging;

    let frame = paris_day_frame(now_ms);
    let aggregates = aggregate_by_paris_date(state, now_ms);

    let mut daily_today: Option<DailyEnergy> = None;
    if observed {
        if let Some((today, yesterday, _)) = &frame {
            update_daily_energy(state, &aggregates, today, yesterday, now_ms);
            daily_today = state.daily_energy.get(today).cloned();
        }
    }

    let starts_last_hour = count_starts_last_hour(state, now_ms);
    let cycle_health = cycle_health(burner_on, daily_today.as_ref());
    let dhw_burner_h_today = daily_today.as_ref().map(|day| day.dhw_burner_s / 3_600.0);
    let modulation = burner_modulation_pct(snapshot);
    let burner_power = burner_power_kw(burner_on, modulation);
    let avg_cycle_min = avg_cycle_minutes(daily_today.as_ref());

    let mut alerts = Vec::new();
    if let Some(alert) = short_cycle_alert(state, starts_last_hour, dhw_on, avg_cycle_min, now_ms) {
        alerts.push(alert);
    }

    let supply_c = supply_probe_c(snapshot);
    let band = match burner_on {
        Some(on) => condensation_band_with_policy(
            on,
            matches!(dhw_on, Some(true)),
            supply_c,
            corrected_metrics,
        ),
        None => None,
    };
    let health = global_health(
        snapshot,
        state,
        starts_last_hour,
        cycle_health,
        gas_ratio_pct(daily_today.as_ref(), now_ms),
    );

    let mut sensors = vec![
        starts_last_hour_sensor(starts_last_hour),
        starts_today_sensor(daily_today.as_ref()),
        avg_cycle_sensor(daily_today.as_ref()),
        cycle_status_sensor(cycle_health),
        power_sensor(burner_power),
        burner_hours_sensor(daily_today.as_ref()),
        dhw_hours_sensor(daily_today.as_ref()),
        condensation_sensor(band, supply_c, modulation, corrected_metrics),
        health_sensor(health),
    ];
    sensors.extend(history_sensors(state, daily_today.as_ref(), now_ms));

    TelemetryDecision {
        // Telemetry is read-only towards actuators: alerts flow to the notify
        // module, and the thermal-sink reaction belongs to the TRV domain
        // (which consumes `starts_last_hour`).
        commands: Vec::new(),
        alerts,
        sensors,
        starts_last_hour,
        dhw_burner_h_today,
        daily: daily_today,
        cycle_health,
        burner_power_kw: burner_power,
    }
}

// ---------------------------------------------------------------------------
// Level tracking
// ---------------------------------------------------------------------------

/// Tracks one binary level as persisted [`BinaryInterval`]s.
///
/// Invariants:
/// - Only `Valid` readings drive transitions; `Unknown`/`Unavailable`/
///   `NullAttribute`/`ParseError` never fabricate an edge.
/// - Intervals witness observed edges only: a level already ON at a cold boot
///   is adopted into `last_*` without inventing a start timestamp.
/// - A transition closes any open interval of the kind before opening a new
///   one, so at most one open interval per kind exists.
/// - Outage safety: a blind observation gap longer than
///   [`OBSERVATION_GAP_CLOSE_MS`] closes any open interval at the last
///   `Valid` observation (never at the reconnect time), so a power cut or a
///   sustained ViCare outage cannot inflate the accrued runtime. The level
///   is then reset to `None` and the current reading is processed normally:
///   a `Valid` reading is adopted cleanly, without inventing a start or
///   retroactive runtime.
fn track_level(
    reading: &SensorReading<bool>,
    state: &mut EngineState,
    kind: IntervalKind,
    now_ms: i64,
) {
    // The cutoff is the last `Valid` reading of this kind, falling back to
    // the previous evaluation timestamp for legacy persisted states that
    // predate valid-ts tracking. `engine::evaluate` sets
    // `last_evaluation_ms` after the domain pass, so it always holds the
    // previous tick's timestamp here (persisted across restarts).
    let cutoff = valid_ts_of(state, kind).or(state.last_evaluation_ms);
    let tracked_on = level_of(state, kind) == Some(true)
        || state
            .binary_intervals
            .iter()
            .any(|interval| interval.kind == kind && interval.ended_at_ms.is_none());
    if tracked_on {
        if let Some(cutoff) = cutoff {
            // `now_ms >= cutoff` guards the backward-clock case explicitly;
            // `saturating_sub` alone would already yield 0 there.
            if now_ms >= cutoff && now_ms.saturating_sub(cutoff) > OBSERVATION_GAP_CLOSE_MS {
                close_open_intervals_clamped(state, kind, cutoff);
                set_level(state, kind, None);
                set_valid_ts(state, kind, None);
            }
        }
    }
    let current = match reading.valid() {
        Some(value) => *value,
        // Invalid readings never advance the last-valid timestamp, so a
        // sustained outage closes the open interval as soon as the gap
        // exceeds OBSERVATION_GAP_CLOSE_MS.
        None => return,
    };
    match level_of(state, kind) {
        None => set_level(state, kind, Some(current)),
        Some(previous) if previous == current => {}
        Some(_) => {
            close_open_intervals(state, kind, now_ms);
            if current {
                state
                    .binary_intervals
                    .push(BinaryInterval::new(kind, now_ms));
            }
            set_level(state, kind, Some(current));
        }
    }
    // Backward-clock safe: a `now_ms` older than the persisted last-valid
    // timestamp never overwrites it.
    if valid_ts_of(state, kind).is_none_or(|prev| now_ms >= prev) {
        set_valid_ts(state, kind, Some(now_ms));
    }
}

/// Last timestamp at which the kind's level was observed `Valid`.
fn valid_ts_of(state: &EngineState, kind: IntervalKind) -> Option<i64> {
    match kind {
        IntervalKind::Burner => state.last_burner_valid_ts_ms,
        IntervalKind::DhwCharging => state.last_dhw_valid_ts_ms,
    }
}

/// Persists the last-valid timestamp for the kind.
fn set_valid_ts(state: &mut EngineState, kind: IntervalKind, value: Option<i64>) {
    match kind {
        IntervalKind::Burner => state.last_burner_valid_ts_ms = value,
        IntervalKind::DhwCharging => state.last_dhw_valid_ts_ms = value,
    }
}

/// Closes every open interval of `kind` at `cutoff_ms`, clamped to each
/// interval's start so a cutoff predating the start never creates a
/// negative-length interval.
fn close_open_intervals_clamped(state: &mut EngineState, kind: IntervalKind, cutoff_ms: i64) {
    for interval in state.binary_intervals.iter_mut() {
        if interval.kind == kind && interval.ended_at_ms.is_none() {
            interval.ended_at_ms = Some(cutoff_ms.max(interval.started_at_ms));
        }
    }
}

/// Find the first blind gap `> OBSERVATION_GAP_CLOSE_MS` inside
/// `[start_ms, end_ms]` using ascending `sample_ts_ms` (defensively
/// filtered to `[start_ms, end_ms]` and sorted, so unsorted caller input is
/// handled cleanly). Returns `Some(truncated_end_ms)` guaranteed
/// `start_ms <= truncated_end_ms < end_ms`, or `None` when telemetry stayed
/// continuous (never clips a real long winter cycle).
pub fn gap_truncated_end(start_ms: i64, end_ms: i64, sample_ts_ms: &[i64]) -> Option<i64> {
    if end_ms <= start_ms {
        return None;
    }
    let mut samples: Vec<i64> = sample_ts_ms
        .iter()
        .copied()
        .filter(|ts| *ts >= start_ms && *ts <= end_ms)
        .collect();
    samples.sort_unstable();
    let mut prev = start_ms;
    for ts in samples {
        if ts.saturating_sub(prev) > OBSERVATION_GAP_CLOSE_MS {
            return Some(prev);
        }
        if ts > prev {
            prev = ts;
        }
    }
    if end_ms.saturating_sub(prev) > OBSERVATION_GAP_CLOSE_MS {
        return Some(prev);
    }
    None
}

/// Migration hardening: an open interval must imply "level currently ON". If a
/// persisted state violates that (older daemon versions), the dangling interval
/// is closed at the observation time instead of growing forever.
fn reconcile_open_intervals(state: &mut EngineState, now_ms: i64) {
    for kind in [IntervalKind::Burner, IntervalKind::DhwCharging] {
        if !matches!(level_of(state, kind), Some(true)) {
            close_open_intervals(state, kind, now_ms);
        }
    }
}

/// Closes every open interval of `kind` at `now_ms` (defensive: the tracking
/// invariant allows at most one, but a persisted state must never keep several).
fn close_open_intervals(state: &mut EngineState, kind: IntervalKind, now_ms: i64) {
    for interval in state.binary_intervals.iter_mut() {
        if interval.kind == kind && interval.ended_at_ms.is_none() {
            interval.end(now_ms);
        }
    }
}

/// Current tracked level for the kind.
fn level_of(state: &EngineState, kind: IntervalKind) -> Option<bool> {
    match kind {
        IntervalKind::Burner => state.last_burner,
        IntervalKind::DhwCharging => state.last_dhw_charging,
    }
}

/// Persists the tracked level for the kind.
fn set_level(state: &mut EngineState, kind: IntervalKind, value: Option<bool>) {
    match kind {
        IntervalKind::Burner => state.last_burner = value,
        IntervalKind::DhwCharging => state.last_dhw_charging = value,
    }
}

/// End of an interval for aggregation: the persisted end, or `now_ms` while the
/// level is still ON (open interval). Open intervals therefore accrue runtime up
/// to the current evaluation — across restarts too, since they are persisted.
fn effective_end(interval: &BinaryInterval, now_ms: i64) -> i64 {
    match interval.ended_at_ms {
        Some(end) => end,
        None => now_ms,
    }
}

/// True once any burner/DHW level has actually been observed. A fresh cold boot
/// with only invalid readings has observed nothing, so every optional output
/// stays `None` instead of fabricating zeros.
fn is_observed(state: &EngineState) -> bool {
    state.last_burner.is_some()
        || state.last_dhw_charging.is_some()
        || !state.binary_intervals.is_empty()
}

/// Drops intervals that ended at or before the start of yesterday (Paris).
///
/// Any interval overlapping today or yesterday is retained in full, so the
/// daily aggregates for those dates stay exact; older dates are never
/// rewritten, which bounds the persisted state.
fn prune_intervals(state: &mut EngineState, now_ms: i64) {
    let Some((_, _, cutoff)) = paris_day_frame(now_ms) else {
        return;
    };
    state
        .binary_intervals
        .retain(|interval| effective_end(interval, now_ms) > cutoff);
}

/// Burner ignitions observed in `(now - 1 h, now]`.
///
/// Intervals only ever witness observed edges (never a cold-boot adoption), so
/// this count never includes a fabricated start.
fn count_starts_last_hour(state: &EngineState, now_ms: i64) -> u64 {
    state
        .binary_intervals
        .iter()
        .filter(|interval| interval.kind == IntervalKind::Burner)
        .filter(|interval| {
            interval.started_at_ms > now_ms - LAST_HOUR_MS && interval.started_at_ms <= now_ms
        })
        .count() as u64
}

// ---------------------------------------------------------------------------
// Paris calendar helpers
// ---------------------------------------------------------------------------

/// Exact Europe/Paris calendar date (`YYYY-MM-DD`) containing `ms`.
fn paris_date(ms: i64) -> Option<String> {
    crate::clock::paris_datetime(ms)
        .ok()
        .map(|dt| dt.format("%Y-%m-%d").to_string())
}

/// Returns `(today, yesterday, start_of_yesterday_ms)` for the Paris calendar
/// day containing `now_ms`. Midnights are local calendar events, so DST days
/// (23 h/25 h) are handled by construction; Paris midnights are never
/// ambiguous or nonexistent (transitions happen at 02:00/03:00).
fn paris_day_frame(now_ms: i64) -> Option<(String, String, i64)> {
    let dt = crate::clock::paris_datetime(now_ms).ok()?;
    let today = dt.format("%Y-%m-%d").to_string();
    let yesterday_date = dt.date_naive().checked_add_signed(Duration::days(-1))?;
    let yesterday = yesterday_date.format("%Y-%m-%d").to_string();
    let midnight = yesterday_date.and_hms_opt(0, 0, 0)?;
    let start_ms = Paris
        .from_local_datetime(&midnight)
        .earliest()?
        .timestamp_millis();
    Some((today, yesterday, start_ms))
}

/// Start of yesterday (Europe/Paris) for `now_ms`: the retention cutoff
/// below which intervals are pruned. Exposed for the runtime boot repair,
/// which scans the intervals overlapping today and yesterday.
pub fn retention_cutoff_ms(now_ms: i64) -> Option<i64> {
    paris_day_frame(now_ms).map(|(_, _, cutoff)| cutoff)
}

/// Start of the next Paris calendar day after `ms`.
fn next_paris_midnight_ms(ms: i64) -> Option<i64> {
    crate::clock::next_paris_midnight_ms(ms).ok()
}

/// Splits `[start_ms, end_ms)` at Europe/Paris local midnights, yielding
/// `(paris_date, piece_start_ms, piece_end_ms)` pieces. Durations are real
/// elapsed milliseconds, so DST days split correctly by construction.
fn split_by_paris_midnight(start_ms: i64, end_ms: i64) -> Vec<(String, i64, i64)> {
    let mut pieces = Vec::new();
    let mut cursor = start_ms;
    while cursor < end_ms {
        let Some(dt) = crate::clock::paris_datetime(cursor).ok() else {
            break;
        };
        let date = dt.format("%Y-%m-%d").to_string();
        let Some(midnight) = next_paris_midnight_ms(cursor) else {
            break;
        };
        if midnight <= cursor {
            // Defensive: never loop forever on a non-advancing boundary.
            break;
        }
        let piece_end = end_ms.min(midnight);
        pieces.push((date, cursor, piece_end));
        cursor = piece_end;
    }
    pieces
}

// ---------------------------------------------------------------------------
// Geometric aggregation
// ---------------------------------------------------------------------------

/// Geometric aggregation of the retained intervals per Europe/Paris date.
///
/// Invariants:
/// - DHW time is the geometric intersection `burner ∩ dhw`, clipped to each
///   burner window, so DHW can never exceed burner time even when a DHW charge
///   outlasts its burner run.
/// - Heat time is the complement `burner \ dhw` inside each burner window,
///   computed from merged (disjoint) DHW coverage: a sum of non-negative
///   durations, guaranteed >= 0.
/// - `total = dhw + heat` per date, so the three counters are exactly
///   consistent with each other.
/// - A burner start is attributed to the Paris date of its start timestamp.
fn aggregate_by_paris_date(state: &EngineState, now_ms: i64) -> BTreeMap<String, DayAggregate> {
    let mut map: BTreeMap<String, DayAggregate> = BTreeMap::new();
    let dhw_windows: Vec<Window> = state
        .binary_intervals
        .iter()
        .filter(|interval| interval.kind == IntervalKind::DhwCharging)
        .map(|interval| (interval.started_at_ms, effective_end(interval, now_ms)))
        .filter(|&(start, end)| end > start)
        .collect();

    for interval in state
        .binary_intervals
        .iter()
        .filter(|interval| interval.kind == IntervalKind::Burner)
    {
        let start = interval.started_at_ms;
        let end = effective_end(interval, now_ms);
        if end <= start {
            continue;
        }
        if let Some(date) = paris_date(start) {
            map.entry(date).or_default().burner_starts += 1;
        }
        let (dhw_portions, heat_portions) = burner_coverage(start, end, &dhw_windows);
        for (portion_start, portion_end) in dhw_portions {
            accumulate_portion(&mut map, portion_start, portion_end, Portion::Dhw);
        }
        for (portion_start, portion_end) in heat_portions {
            accumulate_portion(&mut map, portion_start, portion_end, Portion::Heat);
        }
    }

    for aggregate in map.values_mut() {
        aggregate.total_burner_s = aggregate.dhw_burner_s + aggregate.heat_burner_s;
    }
    map
}

/// Splits one burner window `[start, end)` into `(dhw, heat)` portion lists.
///
/// DHW portions are the merged intersection with the DHW windows, clipped to
/// the burner window; heat portions are the complement. Both are disjoint and
/// inside `[start, end)`, which is what guarantees `heat >= 0` and
/// `dhw <= total`.
fn burner_coverage(start: i64, end: i64, dhw_windows: &[Window]) -> Coverage {
    let mut coverage: Vec<Window> = dhw_windows
        .iter()
        .filter_map(|&(dhw_start, dhw_end)| {
            let clipped_start = dhw_start.max(start);
            let clipped_end = dhw_end.min(end);
            if clipped_end > clipped_start {
                Some((clipped_start, clipped_end))
            } else {
                None
            }
        })
        .collect();
    coverage.sort_by_key(|&(portion_start, _)| portion_start);

    let mut merged: Vec<Window> = Vec::with_capacity(coverage.len());
    for (portion_start, portion_end) in coverage {
        match merged.last_mut() {
            Some(last) if portion_start <= last.1 => last.1 = last.1.max(portion_end),
            _ => merged.push((portion_start, portion_end)),
        }
    }

    let mut heat: Vec<Window> = Vec::new();
    let mut cursor = start;
    for &(portion_start, portion_end) in &merged {
        if portion_start > cursor {
            heat.push((cursor, portion_start));
        }
        cursor = cursor.max(portion_end);
    }
    if cursor < end {
        heat.push((cursor, end));
    }
    (merged, heat)
}

/// Attributes a portion's duration to its Europe/Paris date(s), splitting at
/// local midnights.
fn accumulate_portion(
    map: &mut BTreeMap<String, DayAggregate>,
    start_ms: i64,
    end_ms: i64,
    portion: Portion,
) {
    for (date, piece_start, piece_end) in split_by_paris_midnight(start_ms, end_ms) {
        let seconds = (piece_end - piece_start) as f64 / 1000.0;
        let aggregate = map.entry(date).or_default();
        match portion {
            Portion::Dhw => aggregate.dhw_burner_s += seconds,
            Portion::Heat => aggregate.heat_burner_s += seconds,
        }
    }
}

// ---------------------------------------------------------------------------
// Daily energy
// ---------------------------------------------------------------------------

/// Rewrites the telemetry-owned fields of today's and yesterday's
/// [`DailyEnergy`] entries.
///
/// Ownership invariant: `avg_dju`, `ref_kwh`, `target_kwh`, `gazpar_*` and
/// `converter_factor` belong to the gas domain and are never touched here.
/// Dates older than yesterday are final and never rewritten (their intervals
/// may already be pruned, so recomputing them could corrupt persisted totals).
/// `finalized` marks a Paris date as fully elapsed. Rollover writes an
/// unfinalized yesterday from its aggregate; without an aggregate it only
/// finalizes an existing entry, preserving persisted totals, and never
/// fabricates a missing yesterday row (cold boot has no history to finalize).
/// Finalized entries are preserved because retained intervals may be partial.
fn update_daily_energy(
    state: &mut EngineState,
    aggregates: &BTreeMap<String, DayAggregate>,
    today: &str,
    yesterday: &str,
    now_ms: i64,
) {
    for (date, aggregate) in aggregates {
        if date.as_str() != today && date.as_str() != yesterday {
            continue;
        }
        let entry = state.daily_mut(date, now_ms);
        write_day_aggregate(entry, aggregate, date.as_str() == today, now_ms);
    }
    // Live counter: today's entry exists even before the first ignition.
    if !aggregates.contains_key(today) {
        let entry = state.daily_mut(today, now_ms);
        write_day_aggregate(entry, &DayAggregate::default(), true, now_ms);
    }
    if !aggregates.contains_key(yesterday) {
        // No new intervals for yesterday: finalize an existing unfinalized
        // row, but never fabricate a finalized 0 kWh row on cold boot.
        if let Some(entry) = state.daily_energy.get_mut(yesterday) {
            if !entry.finalized {
                entry.finalized = true;
                entry.updated_at_ms = now_ms;
            }
        }
    }
}

/// Recompute yesterday and today from retained intervals for `seed-from-ha`.
///
/// Gas-owned fields are preserved. Callers must invoke this only when binary
/// history was actually observed; an empty/failed history request must not
/// fabricate zero-valued daily rows.
pub fn recompute_seed_daily_energy(
    state: &mut EngineState,
    now_ms: i64,
) -> Option<Vec<DailyEnergy>> {
    let (today, yesterday, _) = paris_day_frame(now_ms)?;
    let aggregates = aggregate_by_paris_date(state, now_ms);
    for (date, is_today) in [(yesterday.as_str(), false), (today.as_str(), true)] {
        let aggregate = aggregates.get(date).copied().unwrap_or_default();
        let entry = state.daily_mut(date, now_ms);
        write_day_aggregate(entry, &aggregate, is_today, now_ms);
    }
    Some(vec![
        state.daily_energy.get(&yesterday)?.clone(),
        state.daily_energy.get(&today)?.clone(),
    ])
}

/// Writes the telemetry-owned fields of one daily entry from an aggregate.
fn write_day_aggregate(
    entry: &mut DailyEnergy,
    aggregate: &DayAggregate,
    is_today: bool,
    now_ms: i64,
) {
    if entry.finalized && !is_today {
        return;
    }
    entry.burner_starts = aggregate.burner_starts;
    entry.total_burner_s = aggregate.total_burner_s;
    entry.dhw_burner_s = aggregate.dhw_burner_s;
    entry.heat_burner_s = aggregate.heat_burner_s;
    let heat_h = aggregate.heat_burner_s / 3_600.0;
    let dhw_h = aggregate.dhw_burner_s / 3_600.0;
    entry.estimated_heat_kwh = heat_h * HEAT_KW + aggregate.burner_starts as f64 * START_KWH;
    entry.estimated_dhw_kwh = dhw_h * DHW_KW;
    entry.estimated_kwh = entry.estimated_heat_kwh + entry.estimated_dhw_kwh;
    entry.finalized = !is_today;
    entry.updated_at_ms = now_ms;
}

/// Day's average cycle duration in minutes (`total_burner_s / starts / 60`),
/// when computable.
fn avg_cycle_minutes(day: Option<&DailyEnergy>) -> Option<f64> {
    let day = day?;
    if day.burner_starts == 0 || day.total_burner_s <= 0.0 {
        return None;
    }
    Some(day.total_burner_s / day.burner_starts as f64 / 60.0)
}

// ---------------------------------------------------------------------------
// Cycle health
// ---------------------------------------------------------------------------

/// Cycle health from the burner level and the day's totals, or `None` when
/// either is unknown.
fn cycle_health(burner_on: Option<bool>, day: Option<&DailyEnergy>) -> Option<CycleHealth> {
    let on = burner_on?;
    let day = day?;
    Some(classify_cycle(on, day.burner_starts, day.total_burner_s))
}

/// Legacy `sensor.vitrocrossal_statut_cycle` semantics on the Paris day's
/// totals: average cycle duration = `total_burner_s / starts / 60` minutes.
///
/// - no start today and burner OFF → [`CycleHealth::Stopped`]
/// - burner ON with at most one start today → [`CycleHealth::FirstCycleInProgress`]
///   (the first cycle of the day is still running; this also covers a cycle
///   that began before midnight, which the legacy template mislabelled)
/// - average >= 18 min → [`CycleHealth::Optimal`], >= 10 min →
///   [`CycleHealth::Moderate`], otherwise [`CycleHealth::ShortCycle`]
pub fn classify_cycle(
    burner_on: bool,
    starts_today: u64,
    total_burner_s_today: f64,
) -> CycleHealth {
    if starts_today == 0 {
        return if burner_on {
            CycleHealth::FirstCycleInProgress
        } else {
            CycleHealth::Stopped
        };
    }
    if burner_on && starts_today <= 1 {
        return CycleHealth::FirstCycleInProgress;
    }
    let avg_minutes = total_burner_s_today / starts_today as f64 / 60.0;
    if avg_minutes >= CYCLE_OPTIMAL_MIN_MINUTES {
        CycleHealth::Optimal
    } else if avg_minutes >= CYCLE_MODERATE_MIN_MINUTES {
        CycleHealth::Moderate
    } else {
        CycleHealth::ShortCycle
    }
}

/// Stable machine-readable code for the published cycle status sensor.
pub fn cycle_status_code(health: CycleHealth) -> &'static str {
    match health {
        CycleHealth::Stopped => "stopped",
        CycleHealth::FirstCycleInProgress => "first_cycle",
        CycleHealth::Optimal => "optimal",
        CycleHealth::Moderate => "moderate",
        CycleHealth::ShortCycle => "short_cycle",
    }
}

/// French dashboard label for the published cycle status sensor.
pub fn cycle_status_label_fr(health: CycleHealth) -> &'static str {
    match health {
        CycleHealth::Stopped => "À l'arrêt",
        CycleHealth::FirstCycleInProgress => "🟢 En cours (1er cycle)",
        CycleHealth::Optimal => "🟢 Optimal (Cycles longs)",
        CycleHealth::Moderate => "🟡 Modéré",
        CycleHealth::ShortCycle => "🔴 Court-cycle détecté",
    }
}

// ---------------------------------------------------------------------------
// Burner power (Matrix curve)
// ---------------------------------------------------------------------------

fn burner_modulation_pct(snapshot: &WorldSnapshot) -> Option<f64> {
    snapshot.burner_modulation.finite()
}

/// Matrix burner power curve, kW PCS:
/// `P(mod) = 4.5 + ((clamp(mod, 18, 100) - 18) / 82) * 19.1` — 4.5 kW at 18 %
/// modulation, 23.6 kW at 100 %. Non-finite modulation is rejected.
pub fn matrix_power_kw(modulation_pct: f64) -> Option<f64> {
    if !modulation_pct.is_finite() {
        return None;
    }
    let clamped = modulation_pct.clamp(MOD_MIN_PCT, MOD_MAX_PCT);
    Some(MATRIX_MIN_KW + ((clamped - MOD_MIN_PCT) / MOD_SPAN_PCT) * MATRIX_SPAN_KW)
}

/// Instantaneous burner power: `0.0` when the burner is OFF, the Matrix curve
/// when ON, and `None` when the level or the modulation is unknown (never
/// inject phantom power — the legacy availability clause).
pub fn burner_power_kw(burner_on: Option<bool>, modulation_pct: Option<f64>) -> Option<f64> {
    match burner_on? {
        false => Some(0.0),
        true => matrix_power_kw(modulation_pct?),
    }
}

// ---------------------------------------------------------------------------
// Condensation estimate (unified, corrected)
// ---------------------------------------------------------------------------

/// Canonical condensation band on the single ViCare supply probe.
///
/// UNIFIED thresholds 54 °C / 60 °C (corrected): the legacy code carried two
/// divergent scales (54/60 with ~98/~92/<88 % in `vitrocrossal_telemetry.yaml`
/// and 45/50/55 with 98/94/90/80 % in `heating_analytics.yaml`); this function
/// is the single canonical model. `boiler_temperature` and `supply_temperature`
/// are the same physical probe (ViCare exposes no return or flue sensor), so
/// the estimate is a ceiling majoration, not a measurement.
///
/// Corrected for the locked physical floor C5:48 (burner cutoff ≈ 52 °C): the
/// heating cruise sits inside the maximal band; DHW charging (65-75 °C) is out
/// of range by design and reported as [`CondensationBand::Dhw`], not as a fault.
/// Returns `None` when the burner is ON but the supply probe is unknown.
pub fn condensation_band(
    burner_on: bool,
    dhw_on: bool,
    supply_c: Option<f64>,
) -> Option<CondensationBand> {
    condensation_band_with_policy(burner_on, dhw_on, supply_c, true)
}

pub fn condensation_band_with_policy(
    burner_on: bool,
    dhw_on: bool,
    supply_c: Option<f64>,
    corrected_metrics: bool,
) -> Option<CondensationBand> {
    if !burner_on {
        return Some(CondensationBand::Rest);
    }
    if dhw_on {
        return Some(CondensationBand::Dhw);
    }
    match supply_c {
        None => None,
        Some(t) if !t.is_finite() => None,
        Some(t) if corrected_metrics && t <= CONDENSATION_MAX_C => Some(CondensationBand::Maximal),
        Some(t) if corrected_metrics && t <= CONDENSATION_PARTIAL_C => {
            Some(CondensationBand::Partial)
        }
        Some(t) if !corrected_metrics && t <= 45.0 => Some(CondensationBand::Maximal),
        Some(t) if !corrected_metrics && t <= 55.0 => Some(CondensationBand::Partial),
        Some(_) => Some(CondensationBand::OutOfRange),
    }
}

/// Legacy analytics point estimate on the raw 45/50/55 °C scale.
///
/// Raw shadow mode uses this exact scale for both condensation compatibility
/// sensors. Corrected mode intentionally replaces it with the unified bands.
pub fn legacy_condensation_point_pct(supply_c: f64) -> Option<f64> {
    if !supply_c.is_finite() {
        return None;
    }
    Some(if supply_c <= 45.0 {
        98.0
    } else if supply_c <= 50.0 {
        94.0
    } else if supply_c <= 55.0 {
        90.0
    } else {
        80.0
    })
}

/// Ceiling of the estimated efficiency range per band — the unified
/// (98, 94 / 92, 88) model: maximal band 94-98 %, partial band 88-92 %, out of
/// range below 88 %. `Rest`/`Dhw` carry no condensation claim.
pub fn condensation_efficiency_ceiling_pct(band: CondensationBand) -> Option<f64> {
    match band {
        CondensationBand::Maximal => Some(CONDENSATION_MAX_CEILING_PCT),
        CondensationBand::Partial => Some(CONDENSATION_PARTIAL_CEILING_PCT),
        CondensationBand::OutOfRange => Some(CONDENSATION_OUT_OF_RANGE_CEILING_PCT),
        CondensationBand::Rest | CondensationBand::Dhw => None,
    }
}

/// Floor of the estimated efficiency range per band (see
/// [`condensation_efficiency_ceiling_pct`]).
pub fn condensation_efficiency_floor_pct(band: CondensationBand) -> Option<f64> {
    match band {
        CondensationBand::Maximal => Some(CONDENSATION_MAX_FLOOR_PCT),
        CondensationBand::Partial => Some(CONDENSATION_PARTIAL_FLOOR_PCT),
        CondensationBand::OutOfRange | CondensationBand::Rest | CondensationBand::Dhw => None,
    }
}

/// The single supply-probe reading: `supply_temperature` with
/// `boiler_temperature` as fallback — both are the same physical probe, so the
/// model is unified on one value instead of diverging per sensor.
fn supply_probe_c(snapshot: &WorldSnapshot) -> Option<f64> {
    snapshot
        .supply_temperature
        .finite()
        .or_else(|| snapshot.boiler_temperature.finite())
}

// ---------------------------------------------------------------------------
// Short-cycle alert
// ---------------------------------------------------------------------------

/// Short-cycle alert (legacy `vitrocrossal_alerte_court_cycle`): fires when
/// `starts_last_hour > 6` has held continuously for 15 min AND DHW has been off
/// for at least 10 min (a DHW charge legitimately causes long burner runs that
/// look like a start burst on the sliding window), at most once every 2 h.
fn short_cycle_alert(
    state: &mut EngineState,
    starts_last_hour: u64,
    dhw_on: Option<bool>,
    avg_cycle_min: Option<f64>,
    now_ms: i64,
) -> Option<Alert> {
    if starts_last_hour <= SHORT_CYCLE_STARTS_PER_HOUR {
        state.short_cycle_since_ms = None;
        return None;
    }
    let since = match state.short_cycle_since_ms {
        Some(since) => since,
        None => {
            state.short_cycle_since_ms = Some(now_ms);
            now_ms
        }
    };
    if now_ms - since < SHORT_CYCLE_SUSTAIN_MS {
        return None;
    }
    if !dhw_off_long_enough(state, dhw_on, now_ms) {
        return None;
    }
    if let Some(last_alert) = state.last_short_cycle_alert_ms {
        if now_ms - last_alert < SHORT_CYCLE_ANTIREPEAT_MS {
            return None;
        }
    }
    state.last_short_cycle_alert_ms = Some(now_ms);
    let avg_text = match avg_cycle_min {
        Some(minutes) => format!("{minutes:.1}"),
        None => "n/a".to_owned(),
    };
    Some(Alert::new(
        "burner_short_cycles",
        Severity::Warning,
        "Fréquence d'allumage élevée persistante",
        format!(
            "{} démarrages brûleur sur la dernière heure (> {} maintenu {} min). \
             Durée moyenne du jour : {} min/cycle. \
             Vérifiez le codage chaudière C5:48 et l'ouverture des robinets manuels.",
            starts_last_hour,
            SHORT_CYCLE_STARTS_PER_HOUR,
            SHORT_CYCLE_SUSTAIN_MS / 60_000,
            avg_text
        ),
    ))
}

/// DHW off for at least 10 min: false while charging; measured from the last
/// DHW interval end; satisfied when DHW was observed OFF and never charged
/// (no recorded charge can explain the starts); unknown level → false
/// (conservative: no alert on unknown data).
fn dhw_off_long_enough(state: &EngineState, dhw_on: Option<bool>, now_ms: i64) -> bool {
    match dhw_on {
        Some(true) | None => false,
        Some(false) => {
            let last_end = state
                .binary_intervals
                .iter()
                .filter(|interval| interval.kind == IntervalKind::DhwCharging)
                .filter_map(|interval| interval.ended_at_ms)
                .max();
            match last_end {
                Some(end) => now_ms - end >= DHW_OFF_GUARD_MS,
                None => true,
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Global health
// ---------------------------------------------------------------------------

/// Estimated-vs-target gas ratio (%) using the same Paris diurnal fraction as
/// the gas domain. `target_kwh` remains the persisted full-day value; only the
/// comparison is prorated, so intraday health cannot wait for late evening.
pub fn gas_ratio_pct(day: Option<&DailyEnergy>, now_ms: i64) -> Option<f64> {
    let day = day?;
    let local = crate::clock::paris_datetime(now_ms).ok()?;
    let target = day.target_kwh? * super::gas::diurnal_fraction(&local);
    if target <= 0.0 || !target.is_finite() {
        return None;
    }
    Some(day.estimated_kwh / target * 100.0)
}

/// True when a valid reading sits below `floor`; invalid readings never count
/// as low (missing data is not a low battery).
fn below_floor(reading: &SensorReading<f64>, floor: f64) -> bool {
    matches!(reading.valid(), Some(value) if *value < floor)
}

/// Global heating health, highest-priority issue first (legacy « Chauffage Santé
/// Globale »): lock > low battery/voltage > valve alarm/calibration > short
/// cycles > gas ratio > 130 % > frost > optimal.
pub fn global_health(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    starts_last_hour: u64,
    cycle: Option<CycleHealth>,
    gas_ratio: Option<f64>,
) -> HealthState {
    if state.valve_lock.is_locked() || matches!(snapshot.security_valve_locked.valid(), Some(true))
    {
        return HealthState::ValveLocked;
    }
    if below_floor(&snapshot.trv_voltage, LOW_VOLTAGE_MV)
        || below_floor(&snapshot.trv_battery, LOW_BATTERY_PCT)
        || below_floor(&snapshot.bedroom_battery, LOW_BATTERY_PCT)
        || below_floor(&snapshot.salon_battery, LOW_BATTERY_PCT)
    {
        return HealthState::LowBattery;
    }
    if matches!(snapshot.trv_valve_alarm.valid(), Some(true))
        || matches!(snapshot.trv_calibrated.valid(), Some(false))
    {
        return HealthState::ValveFault;
    }
    if starts_last_hour >= HEALTH_SHORT_CYCLE_STARTS
        || matches!(cycle, Some(CycleHealth::ShortCycle))
    {
        return HealthState::ShortCycles;
    }
    if matches!(gas_ratio, Some(ratio) if ratio > GAS_RATIO_ALERT_PCT) {
        return HealthState::GasOverconsumption;
    }
    if matches!(snapshot.frost_protection.valid(), Some(true)) {
        return HealthState::FrostProtection;
    }
    HealthState::Optimal
}

// ---------------------------------------------------------------------------
// Canonical sensors
// ---------------------------------------------------------------------------

fn starts_last_hour_sensor(starts_last_hour: u64) -> SensorValue {
    SensorValue::new(
        "sensor.vitrocrossal_allumages_derniere_heure",
        starts_last_hour.to_string(),
    )
}

fn starts_today_sensor(day: Option<&DailyEnergy>) -> SensorValue {
    let value = match day {
        Some(day) => day.burner_starts.to_string(),
        None => "unavailable".to_owned(),
    };
    SensorValue::new("sensor.vitrocrossal_allumages_jour", value)
}

fn format_finite(value: Option<f64>, decimals: usize) -> String {
    match value {
        Some(value) if value.is_finite() => format!("{value:.decimals$}"),
        Some(_) | None => "unavailable".to_owned(),
    }
}

fn avg_cycle_sensor(day: Option<&DailyEnergy>) -> SensorValue {
    SensorValue::new(
        "sensor.vitrocrossal_duree_moyenne_cycle",
        format_finite(avg_cycle_minutes(day), 1),
    )
}

fn cycle_status_sensor(health: Option<CycleHealth>) -> SensorValue {
    match health {
        Some(health) => SensorValue::new(
            "sensor.vitrocrossal_statut_cycle",
            cycle_status_label_fr(health),
        )
        .with_attribute("code", cycle_status_code(health)),
        None => SensorValue::new("sensor.vitrocrossal_statut_cycle", "unavailable"),
    }
}

fn power_sensor(power_kw: Option<f64>) -> SensorValue {
    SensorValue::new(
        "sensor.vitrocrossal_puissance_bruleur_live",
        format_finite(power_kw, 1),
    )
}

fn burner_hours_sensor(day: Option<&DailyEnergy>) -> SensorValue {
    SensorValue::new(
        "sensor.vitrocrossal_bruleur_temps_total_jour",
        format_finite(day.map(|day| day.total_burner_s / 3_600.0), 2),
    )
}

fn dhw_hours_sensor(day: Option<&DailyEnergy>) -> SensorValue {
    SensorValue::new(
        "sensor.vitrocrossal_bruleur_temps_ecs_jour",
        format_finite(day.map(|day| day.dhw_burner_s / 3_600.0), 2),
    )
}

/// Previous-day and display compatibility registers. Dates are selected by
/// Europe/Paris calendar arithmetic, never by the legacy 23:59:45/50 shifts.
fn history_sensors(
    state: &EngineState,
    today: Option<&DailyEnergy>,
    now_ms: i64,
) -> Vec<SensorValue> {
    let yesterday = crate::clock::paris_datetime(now_ms)
        .ok()
        .and_then(|local| local.date_naive().checked_add_signed(Duration::days(-1)))
        .map(|date| date.format("%Y-%m-%d").to_string())
        .and_then(|date| state.daily_energy.get(&date));
    let starts = yesterday.map_or_else(
        || "unavailable".to_owned(),
        |day| day.burner_starts.to_string(),
    );
    let total_yesterday = day_hours(yesterday.map(|day| day.total_burner_s));
    let dhw_yesterday = day_hours(yesterday.map(|day| day.dhw_burner_s));
    let total_today = day_hours(today.map(|day| day.total_burner_s));
    vec![
        SensorValue::new("sensor.vitrocrossal_allumages_hier", starts),
        SensorValue::new(
            "sensor.vitrocrossal_bruleur_temps_total_hier",
            total_yesterday.clone(),
        ),
        SensorValue::new("sensor.vitrocrossal_bruleur_temps_ecs_hier", dhw_yesterday),
        SensorValue::new("sensor.vitrocrossal_heures_bruleur_jour", total_today),
        SensorValue::new("sensor.vitrocrossal_heures_bruleur_hier", total_yesterday),
    ]
}

fn day_hours(seconds: Option<f64>) -> String {
    format_finite(seconds.map(|seconds| seconds / 3_600.0), 2)
}

/// Canonical condensation sensor.
///
/// Intentionally carries NO `seuil_alerte` attribute: the legacy
/// `seuil_alerte: 3` (heating_analytics.yaml) was stale — the real short-cycle
/// alert threshold is > 6 starts/h — and must not be republished.
fn condensation_sensor(
    band: Option<CondensationBand>,
    supply_c: Option<f64>,
    modulation: Option<f64>,
    corrected_metrics: bool,
) -> SensorValue {
    let value = match band {
        Some(band) => band.label_fr().to_owned(),
        None => "unavailable".to_owned(),
    };
    let mut sensor = SensorValue::new("sensor.vitrocrossal_efficacite_condensation", value);
    if let Some(supply) = supply_c.filter(|value| value.is_finite()) {
        sensor = sensor.with_attribute("temperature_depart", supply);
    }
    if let Some(modulation) = modulation.filter(|value| value.is_finite()) {
        sensor = sensor.with_attribute("modulation_bruleur", modulation);
    }
    if let Some(band) = band {
        sensor = sensor.with_attribute("code", band.as_str());
        let (ceiling, floor) = if corrected_metrics {
            (
                condensation_efficiency_ceiling_pct(band),
                condensation_efficiency_floor_pct(band),
            )
        } else {
            let point = match band {
                CondensationBand::Maximal
                | CondensationBand::Partial
                | CondensationBand::OutOfRange => supply_c.and_then(legacy_condensation_point_pct),
                CondensationBand::Rest | CondensationBand::Dhw => None,
            };
            (point, None)
        };
        if let Some(ceiling) = ceiling {
            sensor = sensor.with_attribute("efficiency_max_pct", ceiling);
        }
        if let Some(floor) = floor {
            sensor = sensor.with_attribute("efficiency_min_pct", floor);
        }
    }
    sensor
}

fn health_sensor(health: HealthState) -> SensorValue {
    SensorValue::new("sensor.chauffage_sante_globale", health.label_fr())
        .with_attribute("code", health.as_str())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::{SensorReading, ValveLockState};

    /// Paris local timestamp for tests; panics on an invalid local time.
    fn paris_ms(year: i32, month: u32, day: u32, hour: u32, minute: u32, second: u32) -> i64 {
        match Paris
            .with_ymd_and_hms(year, month, day, hour, minute, second)
            .single()
        {
            Some(dt) => dt.timestamp_millis(),
            None => panic!("invalid test timestamp"),
        }
    }

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    /// Snapshot with only the telemetry-relevant inputs set.
    fn snapshot(burner: SensorReading<bool>, dhw: SensorReading<bool>) -> WorldSnapshot {
        WorldSnapshot {
            burner,
            dhw_charging: dhw,
            burner_modulation: valid(30.0),
            supply_temperature: valid(45.0),
            boiler_temperature: valid(45.0),
            trv_voltage: valid(3000.0),
            trv_battery: valid(100.0),
            bedroom_battery: valid(100.0),
            salon_battery: valid(100.0),
            trv_valve_alarm: valid(false),
            trv_calibrated: valid(true),
            security_valve_locked: valid(false),
            frost_protection: valid(false),
            ..WorldSnapshot::default()
        }
    }

    fn sensor<'a>(decision: &'a TelemetryDecision, entity_id: &str) -> &'a SensorValue {
        match decision.sensors.iter().find(|s| s.entity_id == entity_id) {
            Some(sensor) => sensor,
            None => panic!("missing sensor {entity_id}"),
        }
    }

    fn day_entry<'a>(state: &'a EngineState, date: &str) -> &'a DailyEnergy {
        match state.daily_energy.get(date) {
            Some(entry) => entry,
            None => panic!("missing daily entry {date}"),
        }
    }

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-9,
            "expected {expected}, got {actual}"
        );
    }

    const DAY: (i32, u32, u32) = (2026, 1, 15);
    const NEXT_DAY: (i32, u32, u32) = (2026, 1, 16);

    fn t(hour: u32, minute: u32, second: u32) -> i64 {
        paris_ms(DAY.0, DAY.1, DAY.2, hour, minute, second)
    }

    /// Builds `count` closed burner intervals ending `step_s` apart, the last
    /// one ending `last_end_offset_s` before `now`.
    fn seed_burner_starts(state: &mut EngineState, now: i64, offsets_s: &[i64]) {
        for offset_s in offsets_s {
            let start = now - offset_s * 1000;
            let mut interval = BinaryInterval::new(IntervalKind::Burner, start);
            interval.end(start + 60_000);
            state.binary_intervals.push(interval);
        }
    }

    /// EngineState with only the tracked levels set (struct-update syntax).
    fn state_with(burner: Option<bool>, dhw: Option<bool>) -> EngineState {
        EngineState {
            last_burner: burner,
            last_dhw_charging: dhw,
            ..EngineState::default()
        }
    }

    #[test]
    fn cold_boot_with_invalid_readings_observes_nothing() {
        let now = t(10, 0, 0);
        let snap = snapshot(SensorReading::Unknown, SensorReading::Unavailable);
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now);

        assert_eq!(decision.starts_last_hour, 0);
        assert_eq!(decision.daily, None);
        assert_eq!(decision.dhw_burner_h_today, None);
        assert_eq!(decision.cycle_health, None);
        assert_eq!(decision.burner_power_kw, None);
        assert!(decision.alerts.is_empty());
        assert!(state.binary_intervals.is_empty());
        assert_eq!(state.last_burner, None);
        assert_eq!(state.last_dhw_charging, None);
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_statut_cycle").value,
            "unavailable"
        );
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_puissance_bruleur_live").value,
            "unavailable"
        );
    }

    #[test]
    fn cold_boot_burner_off_reports_stopped_and_zero_power() {
        let now = t(10, 0, 0);
        let snap = snapshot(valid(false), valid(false));
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now);

        assert_eq!(decision.starts_last_hour, 0);
        assert_eq!(decision.cycle_health, Some(CycleHealth::Stopped));
        assert_eq!(decision.burner_power_kw, Some(0.0));
        assert_eq!(decision.dhw_burner_h_today, Some(0.0));
        assert!(matches!(
            decision.daily,
            Some(ref d) if d.burner_starts == 0 && d.total_burner_s == 0.0
        ));
        // Cold-boot adoption fabricates no interval.
        assert!(state.binary_intervals.is_empty());
        let cycle = sensor(&decision, "sensor.vitrocrossal_statut_cycle");
        assert_eq!(cycle.value, "À l'arrêt");
        assert_eq!(
            cycle
                .attributes
                .get("code")
                .and_then(|value| value.as_str()),
            Some("stopped")
        );
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_puissance_bruleur_live").value,
            "0.0"
        );
    }

    #[test]
    fn burner_edges_open_and_close_intervals() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();

        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t0 + 600_000,
        );
        let decision = evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 660_000,
        );

        assert_eq!(state.binary_intervals.len(), 1);
        let interval = &state.binary_intervals[0];
        assert_eq!(interval.kind, IntervalKind::Burner);
        assert_eq!(interval.started_at_ms, t0);
        assert_eq!(interval.ended_at_ms, Some(t0 + 660_000));

        assert!(matches!(
            decision.daily,
            Some(ref d)
                if d.burner_starts == 1
                    && (d.total_burner_s - 660.0).abs() < 1e-9
                    && (d.heat_burner_s - 660.0).abs() < 1e-9
                    && d.dhw_burner_s == 0.0
        ));
        // 660 s / 1 start = 11 min per cycle → Moderate.
        assert_eq!(decision.cycle_health, Some(CycleHealth::Moderate));
        assert_eq!(decision.starts_last_hour, 1);
        let want_kwh = 660.0 / 3600.0 * 8.0 + 0.10;
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.estimated_kwh - want_kwh).abs() < 1e-9
        ));
    }

    #[test]
    fn dhw_intersection_splits_burner_into_dhw_and_heat() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();

        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        // Keepalive evaluations every 5 min: real telemetry is continuous,
        // so no blind gap > 10 min may ever open (outage gap-close guard).
        evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t0 + 300_000,
        );
        evaluate(
            &snapshot(valid(true), valid(true)),
            &mut state,
            t0 + 600_000,
        );
        for step in 1..=3 {
            evaluate(
                &snapshot(valid(true), valid(true)),
                &mut state,
                t0 + 600_000 + step * 300_000,
            );
        }
        evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t0 + 1_800_000,
        );
        for step in 1..=5 {
            evaluate(
                &snapshot(valid(true), valid(false)),
                &mut state,
                t0 + 1_800_000 + step * 300_000,
            );
        }
        let decision = evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 3_600_000,
        );

        assert!(matches!(
            decision.daily,
            Some(ref d)
                if d.burner_starts == 1
                    && (d.total_burner_s - 3_600.0).abs() < 1e-9
                    && (d.dhw_burner_s - 1_200.0).abs() < 1e-9
                    && (d.heat_burner_s - 2_400.0).abs() < 1e-9
        ));
        let want_dhw = 1_200.0 / 3600.0 * 20.5;
        let want_heat = 2_400.0 / 3600.0 * 8.0 + 0.10;
        assert!(matches!(
            decision.daily,
            Some(ref d)
                if (d.estimated_dhw_kwh - want_dhw).abs() < 1e-9
                    && (d.estimated_heat_kwh - want_heat).abs() < 1e-9
                    && (d.estimated_kwh - (want_dhw + want_heat)).abs() < 1e-9
        ));
        assert!(matches!(
            decision.dhw_burner_h_today,
            Some(h) if (h - 1_200.0 / 3600.0).abs() < 1e-12
        ));
        // 3600 s / 1 start = 60 min per cycle → Optimal.
        assert_eq!(decision.cycle_health, Some(CycleHealth::Optimal));
    }

    #[test]
    fn dhw_outlasting_burner_never_makes_heat_negative() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();

        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        evaluate(
            &snapshot(valid(true), valid(true)),
            &mut state,
            t0 + 300_000,
        );
        // Burner stops while DHW keeps charging.
        let mid = evaluate(
            &snapshot(valid(false), valid(true)),
            &mut state,
            t0 + 600_000,
        );
        assert!(matches!(
            mid.daily,
            Some(ref d)
                if (d.total_burner_s - 600.0).abs() < 1e-9
                    && (d.dhw_burner_s - 300.0).abs() < 1e-9
                    && (d.heat_burner_s - 300.0).abs() < 1e-9
        ));
        // DHW finally stops long after the burner: the extra DHW time is not
        // counted as burner time, and heat stays >= 0.
        let end = evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 3_600_000,
        );
        assert!(matches!(
            end.daily,
            Some(ref d)
                if (d.total_burner_s - 600.0).abs() < 1e-9
                    && (d.dhw_burner_s - 300.0).abs() < 1e-9
                    && (d.heat_burner_s - 300.0).abs() < 1e-9
        ));
    }

    #[test]
    fn intervals_split_at_paris_midnight() {
        let start = paris_ms(DAY.0, DAY.1, DAY.2, 23, 50, 0);
        let end = paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 0, 10, 0);
        let mut state = EngineState::default();

        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            start - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, start);
        // Keepalive evaluations every 5 min across midnight: continuous
        // telemetry, so the outage gap-close never fires.
        for step in 1..=3 {
            evaluate(
                &snapshot(valid(true), valid(false)),
                &mut state,
                start + step * 300_000,
            );
        }
        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, end);

        let today = "2026-01-16";
        let yesterday = "2026-01-15";
        let today_entry = day_entry(&state, today);
        let yesterday_entry = day_entry(&state, yesterday);
        assert!((today_entry.total_burner_s - 600.0).abs() < 1e-9);
        assert_eq!(today_entry.burner_starts, 0);
        assert!(!today_entry.finalized);
        assert!((yesterday_entry.total_burner_s - 600.0).abs() < 1e-9);
        assert_eq!(yesterday_entry.burner_starts, 1);
        assert!(yesterday_entry.finalized);
        // The decision carries today's entry.
        assert!(matches!(decision.daily, Some(ref d) if d.paris_date == today));
    }

    #[test]
    fn lot2_cold_boot_without_yesterday_history_fabricates_no_row() {
        let now = paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 0, 5, 0);
        let mut state = state_with(Some(false), Some(false));

        let _ = evaluate(&snapshot(valid(false), valid(false)), &mut state, now);

        // Cold boot has no yesterday history: no finalized 0 kWh row may be
        // fabricated. Today's live counter still exists.
        assert_eq!(state.daily_energy.get("2026-01-15"), None);
        assert!(state.daily_energy.contains_key("2026-01-16"));
    }

    #[test]
    fn lot2_unfinalized_yesterday_row_is_finalized_without_new_intervals() {
        let now = paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 0, 5, 0);
        let mut existing = state_with(Some(false), Some(false));
        {
            let entry = existing.daily_mut("2026-01-15", 50);
            entry.total_burner_s = 120.0;
            entry.estimated_kwh = 12.0;
        }
        let _ = evaluate(&snapshot(valid(false), valid(false)), &mut existing, now);
        let yesterday = day_entry(&existing, "2026-01-15");
        assert!(yesterday.finalized);
        assert_close(yesterday.total_burner_s, 120.0);
        assert_close(yesterday.estimated_kwh, 12.0);
    }

    #[test]
    fn lot2_finalized_backfill_survives_partial_midnight_interval() {
        let now = paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 0, 5, 0);
        let mut state = state_with(Some(false), Some(false));
        let mut backfill = DailyEnergy::empty("2026-01-15", 123);
        backfill.burner_starts = 7;
        backfill.total_burner_s = 5_000.0;
        backfill.dhw_burner_s = 1_000.0;
        backfill.heat_burner_s = 4_000.0;
        backfill.estimated_kwh = 40.0;
        backfill.estimated_heat_kwh = 35.0;
        backfill.estimated_dhw_kwh = 5.0;
        backfill.ref_kwh = Some(99.0);
        backfill.finalized = true;
        state
            .daily_energy
            .insert(backfill.paris_date.clone(), backfill);
        let mut partial = BinaryInterval::new(
            IntervalKind::Burner,
            paris_ms(DAY.0, DAY.1, DAY.2, 23, 55, 0),
        );
        partial.end(now);
        state.binary_intervals.push(partial);

        let _ = evaluate(&snapshot(valid(false), valid(false)), &mut state, now);

        let yesterday = day_entry(&state, "2026-01-15");
        assert!(yesterday.finalized);
        assert_eq!(yesterday.burner_starts, 7);
        assert_close(yesterday.total_burner_s, 5_000.0);
        assert_close(yesterday.dhw_burner_s, 1_000.0);
        assert_close(yesterday.heat_burner_s, 4_000.0);
        assert_close(yesterday.estimated_kwh, 40.0);
        assert_eq!(yesterday.ref_kwh, Some(99.0));
        assert_eq!(yesterday.updated_at_ms, 123);
    }

    #[test]
    fn dst_day_durations_use_real_elapsed_time() {
        // 2026-03-29 is the European spring-forward day (02:00 → 03:00).
        let start = paris_ms(2026, 3, 29, 1, 30, 0);
        let end = paris_ms(2026, 3, 29, 3, 30, 0);
        let mut state = EngineState::default();

        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            start - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, start);
        // Keepalive evaluations every 5 min of real elapsed time across the
        // DST jump: continuous telemetry, so the outage gap-close never
        // fires. `end` is exactly `start + 3_600_000` real ms.
        for step in 1..12 {
            evaluate(
                &snapshot(valid(true), valid(false)),
                &mut state,
                start + step * 300_000,
            );
        }
        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, end);

        // Wall clock says 2 h, but the missing hour never existed: 3600 s real.
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 3_600.0).abs() < 1e-9
        ));
    }

    #[test]
    fn starts_last_hour_counts_only_recent_ignitions() {
        let now = t(12, 0, 0);
        let mut state = state_with(Some(true), Some(false));
        seed_burner_starts(&mut state, now, &[3_500, 100, 3_700]);
        // One still-open interval that started over an hour ago: not a start
        // inside the window, but its runtime still counts today.
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, now - 3_700_000));

        let decision = evaluate(&snapshot(valid(true), valid(false)), &mut state, now);

        assert_eq!(decision.starts_last_hour, 2);
    }

    #[test]
    fn restart_continuity_keeps_open_intervals() {
        let t0 = t(10, 0, 0);
        // Simulated persisted state: burner ON for 10 min with an open interval.
        let mut state = state_with(Some(true), Some(false));
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, t0 - 600_000));

        // Still ON after the « restart »: no new interval, runtime keeps accruing.
        let decision = evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 600.0).abs() < 1e-9
        ));

        // Invalid reading: nothing changes, the interval stays open.
        let decision = evaluate(
            &snapshot(SensorReading::Unknown, valid(false)),
            &mut state,
            t0 + 60_000,
        );
        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 660.0).abs() < 1e-9
        ));

        // OFF transition closes the interval at the observation time.
        let decision = evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 120_000,
        );
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t0 + 120_000));
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 720.0).abs() < 1e-9
        ));
    }

    #[test]
    fn short_cycle_alert_requires_sustain_dhw_guard_and_antirepeat() {
        let t0 = t(10, 0, 0);
        let mut state = state_with(Some(false), Some(false));
        // 7 ignitions inside the last 10 minutes.
        let offsets: Vec<i64> = (0..7).map(|index| 600 - index * 80).collect();
        seed_burner_starts(&mut state, t0, &offsets);

        // Condition just became true: sustain timer starts, no alert yet.
        let first = evaluate(&snapshot(valid(false), valid(false)), &mut state, t0);
        assert!(first.alerts.is_empty());
        assert_eq!(state.short_cycle_since_ms, Some(t0));

        // 14 min later: still sustained but under 15 min.
        let second = evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 14 * 60_000,
        );
        assert!(second.alerts.is_empty());

        // 15 min later: alert fires (DHW never charged → guard satisfied).
        let third = evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 15 * 60_000,
        );
        assert_eq!(third.alerts.len(), 1);
        assert_eq!(third.alerts[0].key, "burner_short_cycles");
        assert_eq!(third.alerts[0].severity, Severity::Warning);
        assert_eq!(state.last_short_cycle_alert_ms, Some(t0 + 15 * 60_000));

        // Anti-repeat: no second alert within 2 h.
        let fourth = evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 16 * 60_000,
        );
        assert!(fourth.alerts.is_empty());

        // Condition clears → sustain timer resets.
        let later = t0 + 2 * 3_600_000;
        let fifth = evaluate(&snapshot(valid(false), valid(false)), &mut state, later);
        assert!(fifth.alerts.is_empty());
        assert_eq!(state.short_cycle_since_ms, None);
    }

    #[test]
    fn short_cycle_alert_is_neutralized_by_recent_dhw_charge() {
        let t0 = t(10, 0, 0);
        let offsets: Vec<i64> = (0..7).map(|index| 600 - index * 80).collect();

        // DHW charge ended only 5 min ago: inside the 10 min guard window.
        let mut state = state_with(Some(false), Some(false));
        seed_burner_starts(&mut state, t0, &offsets);
        let mut dhw = BinaryInterval::new(IntervalKind::DhwCharging, t0 - 3_000_000);
        dhw.end(t0 - 300_000);
        state.binary_intervals.push(dhw);
        state.short_cycle_since_ms = Some(t0 - 20 * 60_000);

        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, t0);
        assert!(decision.alerts.is_empty());

        // DHW charge ended 11 min ago: guard satisfied, alert fires.
        let mut state = state_with(Some(false), Some(false));
        seed_burner_starts(&mut state, t0, &offsets);
        let mut dhw = BinaryInterval::new(IntervalKind::DhwCharging, t0 - 3_000_000);
        dhw.end(t0 - 660_000);
        state.binary_intervals.push(dhw);
        state.short_cycle_since_ms = Some(t0 - 20 * 60_000);

        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, t0);
        assert_eq!(decision.alerts.len(), 1);

        // DHW currently charging: neutralized.
        let mut state = state_with(Some(false), Some(true));
        seed_burner_starts(&mut state, t0, &offsets);
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::DhwCharging, t0 - 60_000));
        state.short_cycle_since_ms = Some(t0 - 20 * 60_000);

        let decision = evaluate(&snapshot(valid(false), valid(true)), &mut state, t0);
        assert!(decision.alerts.is_empty());
    }

    #[test]
    fn cycle_health_classification_matches_legacy_thresholds() {
        assert_eq!(classify_cycle(false, 0, 0.0), CycleHealth::Stopped);
        assert_eq!(
            classify_cycle(true, 0, 600.0),
            CycleHealth::FirstCycleInProgress
        );
        assert_eq!(
            classify_cycle(true, 1, 600.0),
            CycleHealth::FirstCycleInProgress
        );
        // 600 s / 1 start = 10 min → Moderate (boundary inclusive).
        assert_eq!(classify_cycle(false, 1, 600.0), CycleHealth::Moderate);
        // 600 s / 2 starts = 5 min → ShortCycle.
        assert_eq!(classify_cycle(false, 2, 600.0), CycleHealth::ShortCycle);
        // 5400 s / 5 starts = 18 min → Optimal (boundary inclusive).
        assert_eq!(classify_cycle(false, 5, 5_400.0), CycleHealth::Optimal);
        // 3000 s / 3 starts = 16.67 min → Moderate.
        assert_eq!(classify_cycle(false, 3, 3_000.0), CycleHealth::Moderate);
        // Burner ON with 2 starts classifies by average like any other case.
        assert_eq!(classify_cycle(true, 2, 600.0), CycleHealth::ShortCycle);
    }

    #[test]
    fn matrix_power_curve_and_clamping() {
        assert_eq!(burner_power_kw(Some(false), Some(50.0)), Some(0.0));
        assert_eq!(burner_power_kw(None, Some(50.0)), None);
        assert_eq!(burner_power_kw(Some(true), None), None);
        assert!(matches!(
            burner_power_kw(Some(true), Some(18.0)),
            Some(p) if (p - 4.5).abs() < 1e-12
        ));
        assert!(matches!(
            burner_power_kw(Some(true), Some(100.0)),
            Some(p) if (p - 23.6).abs() < 1e-12
        ));
        // Clamping below 18 % and above 100 %.
        assert!(matches!(
            burner_power_kw(Some(true), Some(10.0)),
            Some(p) if (p - 4.5).abs() < 1e-12
        ));
        assert!(matches!(
            burner_power_kw(Some(true), Some(120.0)),
            Some(p) if (p - 23.6).abs() < 1e-12
        ));
        // 50 % → 4.5 + (32/82)*19.1
        let want = 4.5 + (32.0_f64 / 82.0) * 19.1;
        assert!(matches!(
            burner_power_kw(Some(true), Some(50.0)),
            Some(p) if (p - want).abs() < 1e-12
        ));
        assert_eq!(burner_power_kw(Some(true), Some(f64::NAN)), None);
    }

    #[test]
    fn condensation_bands_use_unified_thresholds() {
        assert_eq!(
            condensation_band(false, false, Some(50.0)),
            Some(CondensationBand::Rest)
        );
        assert_eq!(
            condensation_band(true, true, Some(70.0)),
            Some(CondensationBand::Dhw)
        );
        assert_eq!(
            condensation_band(true, false, Some(54.0)),
            Some(CondensationBand::Maximal)
        );
        assert_eq!(
            condensation_band(true, false, Some(54.1)),
            Some(CondensationBand::Partial)
        );
        assert_eq!(
            condensation_band(true, false, Some(60.0)),
            Some(CondensationBand::Partial)
        );
        assert_eq!(
            condensation_band(true, false, Some(60.1)),
            Some(CondensationBand::OutOfRange)
        );
        assert_eq!(condensation_band(true, false, None), None);
        assert_eq!(condensation_band(true, false, Some(f64::NAN)), None);
        assert_eq!(
            condensation_band_with_policy(true, false, Some(50.0), false),
            Some(CondensationBand::Partial)
        );
        assert_eq!(
            condensation_band_with_policy(true, false, Some(50.0), true),
            Some(CondensationBand::Maximal)
        );

        assert_eq!(
            condensation_efficiency_ceiling_pct(CondensationBand::Maximal),
            Some(98.0)
        );
        assert_eq!(
            condensation_efficiency_floor_pct(CondensationBand::Maximal),
            Some(94.0)
        );
        assert_eq!(
            condensation_efficiency_ceiling_pct(CondensationBand::Partial),
            Some(92.0)
        );
        assert_eq!(
            condensation_efficiency_floor_pct(CondensationBand::Partial),
            Some(88.0)
        );
        assert_eq!(
            condensation_efficiency_ceiling_pct(CondensationBand::OutOfRange),
            Some(88.0)
        );
        assert_eq!(
            condensation_efficiency_floor_pct(CondensationBand::OutOfRange),
            None
        );
        assert_eq!(
            condensation_efficiency_ceiling_pct(CondensationBand::Rest),
            None
        );
        assert_eq!(
            condensation_efficiency_ceiling_pct(CondensationBand::Dhw),
            None
        );
    }

    #[test]
    fn french_sensor_labels_keep_stable_machine_codes() {
        for (band, label, code) in [
            (CondensationBand::Rest, "Repos", "rest"),
            (
                CondensationBand::Dhw,
                "🔵 Production Eau Chaude (T° élevée normale)",
                "dhw",
            ),
            (
                CondensationBand::Maximal,
                "🟢 Condensation Maximale (94–98 %)",
                "maximal",
            ),
            (
                CondensationBand::Partial,
                "🟡 Condensation Partielle (88–92 %)",
                "partial",
            ),
            (
                CondensationBand::OutOfRange,
                "🟠 Hors plage condensation (< 88 %)",
                "out_of_range",
            ),
        ] {
            let published = condensation_sensor(Some(band), Some(45.0), Some(30.0), true);
            assert_eq!(published.value, label);
            assert_eq!(
                published
                    .attributes
                    .get("code")
                    .and_then(|value| value.as_str()),
                Some(code)
            );
        }

        for (health, label, code) in [
            (CycleHealth::Stopped, "À l'arrêt", "stopped"),
            (
                CycleHealth::FirstCycleInProgress,
                "🟢 En cours (1er cycle)",
                "first_cycle",
            ),
            (CycleHealth::Optimal, "🟢 Optimal (Cycles longs)", "optimal"),
            (CycleHealth::Moderate, "🟡 Modéré", "moderate"),
            (
                CycleHealth::ShortCycle,
                "🔴 Court-cycle détecté",
                "short_cycle",
            ),
        ] {
            let published = cycle_status_sensor(Some(health));
            assert_eq!(published.value, label);
            assert_eq!(
                published
                    .attributes
                    .get("code")
                    .and_then(|value| value.as_str()),
                Some(code)
            );
        }

        for (health, label, code) in [
            (
                HealthState::ValveLocked,
                "🔴 Vanne chambre verrouillée",
                "valve_locked",
            ),
            (
                HealthState::LowBattery,
                "🟠 Piles sonde/vanne faibles",
                "low_battery",
            ),
            (
                HealthState::ValveFault,
                "🟠 Défaut vanne chambre",
                "valve_fault",
            ),
            (
                HealthState::ShortCycles,
                "🔴 Courts-cycles détectés",
                "short_cycles",
            ),
            (
                HealthState::GasOverconsumption,
                "🟠 Surconsommation (> +30 % cible)",
                "gas_overconsumption",
            ),
            (
                HealthState::FrostProtection,
                "🔵 Antigel A3 actif",
                "frost_protection",
            ),
            (HealthState::Optimal, "🟢 Optimal", "optimal"),
        ] {
            let published = health_sensor(health);
            assert_eq!(published.value, label);
            assert_eq!(
                published
                    .attributes
                    .get("code")
                    .and_then(|value| value.as_str()),
                Some(code)
            );
        }
    }

    #[test]
    fn published_sensors_never_carry_stale_seuil_alerte() {
        let now = t(10, 0, 0);
        let snap = snapshot(valid(true), valid(false));
        let mut state = state_with(Some(true), None);

        let decision = evaluate(&snap, &mut state, now);

        assert!(!decision.sensors.is_empty());
        for sensor in &decision.sensors {
            assert!(
                !sensor.attributes.contains_key("seuil_alerte"),
                "stale seuil_alerte on {}",
                sensor.entity_id
            );
        }
        let condensation = sensor(&decision, "sensor.vitrocrossal_efficacite_condensation");
        assert_eq!(condensation.value, "🟢 Condensation Maximale (94–98 %)");
        assert_eq!(
            condensation
                .attributes
                .get("code")
                .and_then(|value| value.as_str()),
            Some("maximal")
        );
        assert_eq!(
            condensation
                .attributes
                .get("efficiency_max_pct")
                .and_then(|v| v.as_f64()),
            Some(98.0)
        );
        assert_eq!(
            condensation
                .attributes
                .get("efficiency_min_pct")
                .and_then(|v| v.as_f64()),
            Some(94.0)
        );
    }

    #[test]
    fn raw_metrics_keep_legacy_condensation_points() {
        for (supply, expected) in [(50.0, 94.0), (52.0, 90.0), (56.0, 80.0)] {
            let mut snap = snapshot(valid(true), valid(false));
            snap.supply_temperature = valid(supply);
            snap.boiler_temperature = valid(supply);
            let mut state = state_with(Some(true), Some(false));

            let decision = evaluate_with_metrics(&snap, &mut state, t(10, 0, 0), false);
            let condensation = sensor(&decision, "sensor.vitrocrossal_efficacite_condensation");

            assert_eq!(
                condensation
                    .attributes
                    .get("efficiency_max_pct")
                    .and_then(|value| value.as_f64()),
                Some(expected),
                "wrong legacy estimate at {supply} °C"
            );
            assert_eq!(
                condensation.attributes.get("efficiency_min_pct"),
                None,
                "legacy point estimates must not acquire a corrected range at {supply} °C"
            );
        }
    }

    #[test]
    fn non_finite_persisted_values_are_not_formatted_as_states() {
        let mut day = DailyEnergy::empty("2026-01-15", 0);
        day.burner_starts = 1;
        day.total_burner_s = f64::NAN;
        day.dhw_burner_s = f64::INFINITY;
        day.heat_burner_s = f64::NEG_INFINITY;
        day.estimated_kwh = f64::NAN;

        assert_eq!(avg_cycle_sensor(Some(&day)).value, "unavailable");
        assert_eq!(burner_hours_sensor(Some(&day)).value, "unavailable");
        assert_eq!(dhw_hours_sensor(Some(&day)).value, "unavailable");
        assert_eq!(power_sensor(Some(f64::NAN)).value, "unavailable");
        assert_eq!(day_hours(Some(f64::INFINITY)), "unavailable");
    }

    #[test]
    fn global_health_priority_order() {
        let now = t(10, 0, 0);
        let mut state = EngineState::default();

        // All clear → optimal.
        let snap = snapshot(valid(false), valid(false));
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🟢 Optimal"
        );

        // Frost beats optimal.
        let mut snap = snapshot(valid(false), valid(false));
        snap.frost_protection = valid(true);
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🔵 Antigel A3 actif"
        );

        // Gas ratio > 130 % beats frost. Seed a gas-domain target and burner
        // runtime so the estimate exceeds it.
        let mut snap = snapshot(valid(false), valid(false));
        snap.frost_protection = valid(true);
        {
            let entry = state.daily_mut("2026-01-15", now);
            entry.target_kwh = Some(1.0);
            let mut interval = BinaryInterval::new(IntervalKind::Burner, now - 3_600_000);
            interval.end(now - 60_000);
            state.binary_intervals.push(interval);
        }
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🟠 Surconsommation (> +30 % cible)"
        );

        // Short cycles beat gas ratio.
        let mut snap = snapshot(valid(false), valid(false));
        snap.frost_protection = valid(true);
        seed_burner_starts(&mut state, now, &[300, 250, 200, 150, 100]);
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🔴 Courts-cycles détectés"
        );

        // Valve alarm/calibration beats short cycles.
        let mut snap = snapshot(valid(false), valid(false));
        snap.trv_calibrated = valid(false);
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🟠 Défaut vanne chambre"
        );

        // Low battery/voltage beats valve fault.
        let mut snap = snapshot(valid(false), valid(false));
        snap.trv_calibrated = valid(false);
        snap.trv_voltage = valid(2_000.0);
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🟠 Piles sonde/vanne faibles"
        );

        // Lock beats everything.
        let mut snap = snapshot(valid(false), valid(false));
        snap.trv_voltage = valid(2_000.0);
        snap.security_valve_locked = valid(true);
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🔴 Vanne chambre verrouillée"
        );

        // Rust-side valve lock also triggers the top priority.
        let mut state = EngineState {
            valve_lock: ValveLockState::Locked {
                locked_at_ms: now,
                reason: "test".to_owned(),
            },
            ..EngineState::default()
        };
        let snap = snapshot(valid(false), valid(false));
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🔴 Vanne chambre verrouillée"
        );
    }

    #[test]
    fn invalid_battery_readings_are_not_low_battery() {
        let now = t(10, 0, 0);
        let mut snap = snapshot(valid(false), valid(false));
        snap.trv_voltage = SensorReading::Unknown;
        snap.trv_battery = SensorReading::Unavailable;
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now);

        assert_eq!(
            sensor(&decision, "sensor.chauffage_sante_globale").value,
            "🟢 Optimal"
        );
    }

    #[test]
    fn telemetry_preserves_gas_domain_fields() {
        let now = t(10, 0, 0);
        let mut state = state_with(Some(false), Some(false));
        {
            let entry = state.daily_mut("2026-01-15", now);
            entry.target_kwh = Some(42.0);
            entry.ref_kwh = Some(90.0);
            entry.avg_dju = Some(11.5);
            entry.gazpar_kwh = Some(55.0);
            entry.gazpar_m3 = Some(5.2);
            entry.converter_factor = Some(10.55);
        }
        let mut interval = BinaryInterval::new(IntervalKind::Burner, now - 600_000);
        interval.end(now - 60_000);
        state.binary_intervals.push(interval);

        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, now);

        let entry = day_entry(&state, "2026-01-15");
        // Gas-owned fields preserved.
        assert_eq!(entry.target_kwh, Some(42.0));
        assert_eq!(entry.ref_kwh, Some(90.0));
        assert_eq!(entry.avg_dju, Some(11.5));
        assert_eq!(entry.gazpar_kwh, Some(55.0));
        assert_eq!(entry.gazpar_m3, Some(5.2));
        assert_eq!(entry.converter_factor, Some(10.55));
        // Telemetry-owned fields updated.
        assert_eq!(entry.burner_starts, 1);
        assert!((entry.total_burner_s - 540.0).abs() < 1e-9);
        assert!(entry.estimated_kwh > 0.0);
        assert!(matches!(decision.daily, Some(ref d) if d.paris_date == "2026-01-15"));
    }

    #[test]
    fn seed_recompute_uses_telemetry_geometry_for_today_and_yesterday() {
        let now = paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 12, 0, 0);
        let mut state = EngineState::default();
        let mut burner = BinaryInterval::new(
            IntervalKind::Burner,
            paris_ms(DAY.0, DAY.1, DAY.2, 23, 30, 0),
        );
        burner.end(paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 0, 30, 0));
        state.binary_intervals.push(burner);
        let mut dhw = BinaryInterval::new(
            IntervalKind::DhwCharging,
            paris_ms(DAY.0, DAY.1, DAY.2, 23, 45, 0),
        );
        dhw.end(paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 0, 15, 0));
        state.binary_intervals.push(dhw);
        state.daily_mut("2026-01-15", 1).ref_kwh = Some(99.0);

        let rows = recompute_seed_daily_energy(&mut state, now).unwrap();

        assert_eq!(rows.len(), 2);
        let yesterday = day_entry(&state, "2026-01-15");
        assert_eq!(yesterday.burner_starts, 1);
        assert_close(yesterday.total_burner_s, 1800.0);
        assert_close(yesterday.dhw_burner_s, 900.0);
        assert_close(yesterday.heat_burner_s, 900.0);
        assert!(yesterday.finalized);
        assert_eq!(yesterday.ref_kwh, Some(99.0));
        let today = day_entry(&state, "2026-01-16");
        assert_eq!(today.burner_starts, 0);
        assert_close(today.total_burner_s, 1800.0);
        assert_close(today.dhw_burner_s, 900.0);
        assert_close(today.heat_burner_s, 900.0);
        assert!(!today.finalized);
    }

    #[test]
    fn canonical_telemetry_sensors_are_published() {
        let now = t(10, 0, 0);
        let mut state = state_with(Some(true), Some(false));
        let mut interval = BinaryInterval::new(IntervalKind::Burner, now - 600_000);
        interval.end(now - 60_000);
        state.binary_intervals.push(interval);

        let mut snap = snapshot(valid(false), valid(false));
        snap.burner_modulation = valid(50.0);
        let decision = evaluate(&snap, &mut state, now);

        for entity_id in [
            "sensor.vitrocrossal_allumages_derniere_heure",
            "sensor.vitrocrossal_allumages_jour",
            "sensor.vitrocrossal_duree_moyenne_cycle",
            "sensor.vitrocrossal_statut_cycle",
            "sensor.vitrocrossal_puissance_bruleur_live",
            "sensor.vitrocrossal_bruleur_temps_total_jour",
            "sensor.vitrocrossal_bruleur_temps_ecs_jour",
            "sensor.vitrocrossal_efficacite_condensation",
            "sensor.chauffage_sante_globale",
        ] {
            sensor(&decision, entity_id);
        }
        // Burner OFF → 0 kW regardless of modulation.
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_puissance_bruleur_live").value,
            "0.0"
        );
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_allumages_derniere_heure").value,
            "1"
        );
    }

    #[test]
    fn lot3_non_finite_burner_modulation_is_rejected_at_extraction() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut snap = snapshot(valid(true), valid(false));
            snap.burner_modulation = valid(value);
            assert_eq!(burner_modulation_pct(&snap), None, "accepted {value}");
        }

        let mut snap = snapshot(valid(true), valid(false));
        snap.burner_modulation = valid(50.0);
        assert_eq!(burner_modulation_pct(&snap), Some(50.0));
        snap.burner_modulation = SensorReading::Unknown;
        assert_eq!(burner_modulation_pct(&snap), None);
    }

    #[test]
    fn lot3_non_finite_supply_probe_is_rejected() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut snap = snapshot(valid(true), valid(false));
            snap.supply_temperature = valid(value);
            snap.boiler_temperature = SensorReading::Unknown;
            assert_eq!(supply_probe_c(&snap), None, "accepted {value}");
        }
    }

    #[test]
    fn lot3_non_finite_supply_uses_only_a_finite_boiler_fallback() {
        let mut snap = snapshot(valid(true), valid(false));
        snap.supply_temperature = valid(f64::NAN);
        snap.boiler_temperature = valid(42.0);
        assert_eq!(supply_probe_c(&snap), Some(42.0));

        snap.boiler_temperature = valid(f64::INFINITY);
        assert_eq!(supply_probe_c(&snap), None);
    }

    #[test]
    fn lot3_telemetry_does_not_emit_the_gas_owned_energy_sensor() {
        let now = t(10, 0, 0);
        let mut state = state_with(Some(false), Some(false));
        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, now);

        assert!(decision
            .sensors
            .iter()
            .all(|sensor| sensor.entity_id != "sensor.gaz_kwh_jour_effectif"));
    }

    #[test]
    fn lot2_gas_ratio_uses_the_intraday_prorated_target() {
        let mut day = DailyEnergy::empty("2026-01-15", 0);
        day.target_kwh = Some(100.0);
        day.estimated_kwh = 60.0;
        let now = paris_ms(2026, 1, 15, 12, 0, 0);

        let ratio = gas_ratio_pct(Some(&day), now);

        assert_close(ratio.unwrap_or(0.0), 150.0);
        let health = global_health(
            &snapshot(valid(false), valid(false)),
            &EngineState::default(),
            0,
            None,
            ratio,
        );
        assert_eq!(health, HealthState::GasOverconsumption);
    }

    // --- Lot 2 batch 3 triage (pass 2) -------------------------------------

    #[test]
    fn lot2b_short_cycle_antirepeat_window_boundaries() {
        let t0 = t(10, 0, 0);
        let make_state = |now: i64, last_alert: i64| {
            let mut state = state_with(Some(false), Some(false));
            let offsets: Vec<i64> = (0..7).map(|index| 600 - index * 80).collect();
            seed_burner_starts(&mut state, now, &offsets);
            state.short_cycle_since_ms = Some(now - 20 * 60_000);
            state.last_short_cycle_alert_ms = Some(last_alert);
            state
        };
        // 90 min after the last alert: still inside the 2 h antirepeat window.
        let now = t0 + 90 * 60_000;
        let mut state = make_state(now, t0);
        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, now);
        assert!(
            decision.alerts.is_empty(),
            "90 min < 2 h antirepeat must suppress the alert"
        );
        assert_eq!(state.last_short_cycle_alert_ms, Some(t0));
        // Exactly 2 h after the last alert: the antirepeat has elapsed.
        let now = t0 + 2 * 3_600_000;
        let mut state = make_state(now, t0);
        let decision = evaluate(&snapshot(valid(false), valid(false)), &mut state, now);
        assert_eq!(decision.alerts.len(), 1, "exactly 2 h must fire again");
        assert_eq!(decision.alerts[0].key, "burner_short_cycles");
        assert_eq!(state.last_short_cycle_alert_ms, Some(now));
    }

    #[test]
    fn lot2b_dangling_open_interval_is_closed_at_observation() {
        let now = t(10, 0, 0);
        // Persisted state violating the tracking invariant: open intervals
        // while the tracked levels say OFF / unknown.
        let mut state = state_with(Some(false), None);
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, now - 600_000));
        state.binary_intervals.push(BinaryInterval::new(
            IntervalKind::DhwCharging,
            now - 300_000,
        ));

        let _ = evaluate(
            &snapshot(valid(false), SensorReading::Unknown),
            &mut state,
            now,
        );

        assert_eq!(state.binary_intervals.len(), 2);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(now));
        assert_eq!(state.binary_intervals[1].ended_at_ms, Some(now));
        // Positive control: levels ON keep their open intervals open.
        let mut state = state_with(Some(true), Some(true));
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, now - 600_000));
        state.binary_intervals.push(BinaryInterval::new(
            IntervalKind::DhwCharging,
            now - 300_000,
        ));
        let _ = evaluate(&snapshot(valid(true), valid(true)), &mut state, now);
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert_eq!(state.binary_intervals[1].ended_at_ms, None);
    }

    #[test]
    fn lot2b_is_observed_each_disjunct_alone_marks_observed() {
        let now = t(10, 0, 0);
        let today = "2026-01-15";
        // (a) Only the burner level is known.
        let mut state = state_with(Some(false), None);
        let decision = evaluate(
            &snapshot(valid(false), SensorReading::Unknown),
            &mut state,
            now,
        );
        assert!(
            decision.daily.is_some(),
            "burner level alone must mark observed"
        );
        assert!(state.daily_energy.contains_key(today));
        // (b) Only the DHW level is known.
        let mut state = state_with(None, Some(false));
        let decision = evaluate(
            &snapshot(SensorReading::Unknown, valid(false)),
            &mut state,
            now,
        );
        assert!(
            decision.daily.is_some(),
            "dhw level alone must mark observed"
        );
        // (c) Only intervals are present, both levels unknown.
        let mut state = EngineState::default();
        let mut interval = BinaryInterval::new(IntervalKind::Burner, now - 600_000);
        interval.end(now - 60_000);
        state.binary_intervals.push(interval);
        let decision = evaluate(
            &snapshot(SensorReading::Unknown, SensorReading::Unknown),
            &mut state,
            now,
        );
        assert!(
            decision.daily.is_some(),
            "intervals alone must mark observed"
        );
        // (d) Negative control: nothing observed at all.
        let mut state = EngineState::default();
        let decision = evaluate(
            &snapshot(SensorReading::Unknown, SensorReading::Unknown),
            &mut state,
            now,
        );
        assert!(decision.daily.is_none());
    }

    #[test]
    fn lot2b_prune_drops_intervals_ended_at_or_before_yesterday_cutoff() {
        let now = paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 12, 0, 0);
        let cutoff = paris_ms(DAY.0, DAY.1, DAY.2, 0, 0, 0);
        let mut state = state_with(Some(false), Some(false));
        // Ended exactly at the cutoff (start of yesterday): pruned (strict >).
        let mut at_cutoff = BinaryInterval::new(IntervalKind::Burner, cutoff - 3_600_000);
        at_cutoff.end(cutoff);
        state.binary_intervals.push(at_cutoff);
        // Ended 1 ms after the cutoff: kept.
        let mut just_after = BinaryInterval::new(IntervalKind::Burner, cutoff - 3_600_000);
        just_after.end(cutoff + 1);
        state.binary_intervals.push(just_after);
        // Ended two days before the cutoff: pruned.
        let mut old = BinaryInterval::new(IntervalKind::Burner, cutoff - 3 * 86_400_000);
        old.end(cutoff - 2 * 86_400_000);
        state.binary_intervals.push(old);

        let _ = evaluate(&snapshot(valid(false), valid(false)), &mut state, now);

        let ends: Vec<Option<i64>> = state
            .binary_intervals
            .iter()
            .map(|interval| interval.ended_at_ms)
            .collect();
        assert_eq!(
            ends,
            vec![Some(cutoff + 1)],
            "only the post-cutoff interval survives: {ends:?}"
        );
    }

    #[test]
    fn lot2b_starts_last_hour_window_boundaries_are_exact() {
        let now = t(12, 0, 0);
        let mut state = state_with(Some(false), Some(false));
        // Start exactly at now - 1 h: excluded (strict >).
        let mut at_window_start = BinaryInterval::new(IntervalKind::Burner, now - 3_600_000);
        at_window_start.end(now - 3_600_000 + 60_000);
        state.binary_intervals.push(at_window_start);
        // Start 1 ms inside the window: included.
        let mut just_inside = BinaryInterval::new(IntervalKind::Burner, now - 3_600_000 + 1);
        just_inside.end(now - 3_600_000 + 60_001);
        state.binary_intervals.push(just_inside);
        // Start exactly at now: included (<= now).
        let mut at_now = BinaryInterval::new(IntervalKind::Burner, now);
        at_now.end(now);
        state.binary_intervals.push(at_now);
        // Start after now: excluded defensively.
        let mut in_future = BinaryInterval::new(IntervalKind::Burner, now + 1);
        in_future.end(now + 60_001);
        state.binary_intervals.push(in_future);

        assert_eq!(count_starts_last_hour(&state, now), 2);
    }

    #[test]
    fn lot2b_burner_coverage_merges_overlaps_and_pins_boundaries() {
        // Overlapping DHW windows merge into their union (no double counting).
        let (dhw, heat) = burner_coverage(0, 1_000_000, &[(100_000, 500_000), (300_000, 700_000)]);
        assert_eq!(dhw, vec![(100_000, 700_000)]);
        assert_eq!(heat, vec![(0, 100_000), (700_000, 1_000_000)]);
        // Disjoint DHW windows stay separate; the gap is heat.
        let (dhw, heat) = burner_coverage(0, 1_000_000, &[(100_000, 200_000), (600_000, 700_000)]);
        assert_eq!(dhw, vec![(100_000, 200_000), (600_000, 700_000)]);
        assert_eq!(
            heat,
            vec![(0, 100_000), (200_000, 600_000), (700_000, 1_000_000)]
        );
        // Unsorted input is sorted by window start.
        let (dhw, heat) = burner_coverage(0, 1_000_000, &[(600_000, 700_000), (100_000, 200_000)]);
        assert_eq!(dhw, vec![(100_000, 200_000), (600_000, 700_000)]);
        assert_eq!(
            heat,
            vec![(0, 100_000), (200_000, 600_000), (700_000, 1_000_000)]
        );
        // A DHW window touching the burner start edge clips to nothing:
        // no zero-length portion may appear.
        let (dhw, heat) = burner_coverage(0, 1_000_000, &[(-100_000, 0)]);
        assert!(dhw.is_empty(), "touching edge must clip away: {dhw:?}");
        assert_eq!(heat, vec![(0, 1_000_000)]);
        // A DHW window starting exactly at the burner start leaves no
        // zero-length heat gap before it.
        let (dhw, heat) = burner_coverage(0, 1_000_000, &[(0, 500_000)]);
        assert_eq!(dhw, vec![(0, 500_000)]);
        assert_eq!(heat, vec![(500_000, 1_000_000)]);
        // DHW coverage reaching exactly the burner end leaves no
        // zero-length heat tail.
        let (dhw, heat) = burner_coverage(0, 1_000_000, &[(0, 1_000_000)]);
        assert_eq!(dhw, vec![(0, 1_000_000)]);
        assert!(heat.is_empty(), "no zero-length tail: {heat:?}");
        // A DHW window extending past the burner end is clipped to it.
        let (dhw, heat) = burner_coverage(0, 1_000_000, &[(500_000, 2_000_000)]);
        assert_eq!(dhw, vec![(500_000, 1_000_000)]);
        assert_eq!(heat, vec![(0, 500_000)]);
    }

    #[test]
    fn lot2b_avg_cycle_minutes_guard_boundaries_and_formula() {
        let mut day = DailyEnergy::empty("2026-01-15", 0);
        assert_eq!(avg_cycle_minutes(None), None);
        // No start today: None even with a positive total.
        day.burner_starts = 0;
        day.total_burner_s = 600.0;
        assert_eq!(avg_cycle_minutes(Some(&day)), None);
        // Total exactly 0.0 with starts > 0: None (<= boundary).
        day.burner_starts = 2;
        day.total_burner_s = 0.0;
        assert_eq!(avg_cycle_minutes(Some(&day)), None);
        // Negative total: None.
        day.total_burner_s = -5.0;
        assert_eq!(avg_cycle_minutes(Some(&day)), None);
        // Formula: 1200 s / 2 starts / 60 = 10.0 min exactly.
        day.total_burner_s = 1_200.0;
        assert_eq!(avg_cycle_minutes(Some(&day)), Some(10.0));
        assert_eq!(avg_cycle_sensor(Some(&day)).value, "10.0");
        // Non-integer average.
        day.burner_starts = 3;
        day.total_burner_s = 1_000.0;
        assert_close(
            avg_cycle_minutes(Some(&day)).unwrap_or(f64::NAN),
            1_000.0 / 3.0 / 60.0,
        );
    }

    #[test]
    fn lot2b_condensation_legacy_scale_boundaries() {
        // Legacy (raw shadow) scale: 45 / 55 °C boundaries, exact values.
        assert_eq!(
            condensation_band_with_policy(true, false, Some(40.0), false),
            Some(CondensationBand::Maximal)
        );
        assert_eq!(
            condensation_band_with_policy(true, false, Some(45.0), false),
            Some(CondensationBand::Maximal)
        );
        assert_eq!(
            condensation_band_with_policy(true, false, Some(45.1), false),
            Some(CondensationBand::Partial)
        );
        assert_eq!(
            condensation_band_with_policy(true, false, Some(55.0), false),
            Some(CondensationBand::Partial)
        );
        assert_eq!(
            condensation_band_with_policy(true, false, Some(55.1), false),
            Some(CondensationBand::OutOfRange)
        );
        assert_eq!(
            condensation_band_with_policy(true, false, Some(56.0), false),
            Some(CondensationBand::OutOfRange)
        );
        // Corrected scale is unaffected by the legacy arms.
        assert_eq!(
            condensation_band_with_policy(true, false, Some(70.0), true),
            Some(CondensationBand::OutOfRange)
        );
        // Non-finite supply is rejected on both scales.
        assert_eq!(
            condensation_band_with_policy(true, false, Some(f64::INFINITY), true),
            None
        );
        assert_eq!(
            condensation_band_with_policy(true, false, Some(f64::INFINITY), false),
            None
        );
        // Legacy point estimates at the exact 45 / 50 / 55 °C boundaries.
        assert_eq!(legacy_condensation_point_pct(45.0), Some(98.0));
        assert_eq!(legacy_condensation_point_pct(45.1), Some(94.0));
        assert_eq!(legacy_condensation_point_pct(50.0), Some(94.0));
        assert_eq!(legacy_condensation_point_pct(50.1), Some(90.0));
        assert_eq!(legacy_condensation_point_pct(55.0), Some(90.0));
        assert_eq!(legacy_condensation_point_pct(55.1), Some(80.0));
        assert_eq!(legacy_condensation_point_pct(f64::NAN), None);
        assert_eq!(legacy_condensation_point_pct(f64::INFINITY), None);
    }

    #[test]
    fn lot2b_gas_ratio_rejects_non_positive_and_non_finite_targets() {
        let now = paris_ms(DAY.0, DAY.1, DAY.2, 12, 0, 0);
        let mut day = DailyEnergy::empty("2026-01-15", 0);
        day.estimated_kwh = 10.0;
        // No target at all.
        assert_eq!(gas_ratio_pct(Some(&day), now), None);
        // Zero target: None, never a division by zero.
        day.target_kwh = Some(0.0);
        assert_eq!(gas_ratio_pct(Some(&day), now), None);
        // Negative target: None.
        day.target_kwh = Some(-5.0);
        assert_eq!(gas_ratio_pct(Some(&day), now), None);
        // NaN target: None.
        day.target_kwh = Some(f64::NAN);
        assert_eq!(gas_ratio_pct(Some(&day), now), None);
        // No day at all.
        assert_eq!(gas_ratio_pct(None, now), None);
        // Positive target: finite positive ratio.
        day.target_kwh = Some(100.0);
        let ratio = gas_ratio_pct(Some(&day), now).unwrap_or(f64::NAN);
        assert!(
            ratio.is_finite() && ratio > 0.0,
            "ratio must compute: {ratio}"
        );
    }

    #[test]
    fn lot2b_global_health_each_sensor_alone_and_exact_floors() {
        let state = EngineState::default();
        let base = || snapshot(valid(false), valid(false));
        // Each low sensor alone triggers LowBattery.
        let mut snap = base();
        snap.trv_voltage = valid(2_000.0);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::LowBattery
        );
        let mut snap = base();
        snap.trv_battery = valid(10.0);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::LowBattery
        );
        let mut snap = base();
        snap.bedroom_battery = valid(10.0);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::LowBattery
        );
        let mut snap = base();
        snap.salon_battery = valid(10.0);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::LowBattery
        );
        // Exact floors are NOT low (strict <).
        let mut snap = base();
        snap.trv_voltage = valid(LOW_VOLTAGE_MV);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::Optimal
        );
        let mut snap = base();
        snap.trv_battery = valid(LOW_BATTERY_PCT);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::Optimal
        );
        let mut snap = base();
        snap.bedroom_battery = valid(LOW_BATTERY_PCT);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::Optimal
        );
        let mut snap = base();
        snap.salon_battery = valid(LOW_BATTERY_PCT);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::Optimal
        );
        // Valve alarm alone triggers ValveFault.
        let mut snap = base();
        snap.trv_valve_alarm = valid(true);
        assert_eq!(
            global_health(&snap, &state, 0, None, None),
            HealthState::ValveFault
        );
        // ShortCycle status alone (few recent starts) triggers ShortCycles.
        assert_eq!(
            global_health(&base(), &state, 0, Some(CycleHealth::ShortCycle), None),
            HealthState::ShortCycles
        );
        // starts_last_hour boundary: exactly 5 triggers, 4 does not.
        assert_eq!(
            global_health(&base(), &state, 5, None, None),
            HealthState::ShortCycles
        );
        assert_eq!(
            global_health(&base(), &state, 4, None, None),
            HealthState::Optimal
        );
        // Gas ratio boundary: exactly 130 % is not overconsumption (strict >).
        assert_eq!(
            global_health(&base(), &state, 0, None, Some(GAS_RATIO_ALERT_PCT)),
            HealthState::Optimal
        );
        assert_eq!(
            global_health(&base(), &state, 0, None, Some(GAS_RATIO_ALERT_PCT + 0.1)),
            HealthState::GasOverconsumption
        );
    }

    #[test]
    fn lot2b_hours_sensors_format_computed_values() {
        let mut day = DailyEnergy::empty("2026-01-15", 0);
        day.total_burner_s = 3_600.0;
        day.dhw_burner_s = 7_200.0;
        assert_eq!(burner_hours_sensor(Some(&day)).value, "1.00");
        assert_eq!(dhw_hours_sensor(Some(&day)).value, "2.00");
        assert_eq!(day_hours(Some(3_600.0)), "1.00");
        assert_eq!(day_hours(Some(5_400.0)), "1.50");
        assert_eq!(day_hours(None), "unavailable");
        assert_eq!(burner_hours_sensor(None).value, "unavailable");
        assert_eq!(dhw_hours_sensor(None).value, "unavailable");
    }

    #[test]
    fn lot2b_history_sensors_read_the_paris_yesterday_row() {
        let now = paris_ms(NEXT_DAY.0, NEXT_DAY.1, NEXT_DAY.2, 12, 0, 0);
        let mut state = EngineState::default();
        {
            let entry = state.daily_mut("2026-01-15", 1);
            entry.burner_starts = 3;
            entry.total_burner_s = 5_400.0;
            entry.dhw_burner_s = 1_800.0;
        }
        {
            let entry = state.daily_mut("2026-01-16", 2);
            entry.total_burner_s = 3_600.0;
        }
        let today = state.daily_energy.get("2026-01-16").cloned();
        let sensors = history_sensors(&state, today.as_ref(), now);
        assert_eq!(sensors.len(), 5);
        let value = |entity: &str| {
            sensors
                .iter()
                .find(|sensor| sensor.entity_id == entity)
                .unwrap_or_else(|| panic!("missing {entity}"))
                .value
                .clone()
        };
        assert_eq!(value("sensor.vitrocrossal_allumages_hier"), "3");
        assert_eq!(
            value("sensor.vitrocrossal_bruleur_temps_total_hier"),
            "1.50"
        );
        assert_eq!(value("sensor.vitrocrossal_bruleur_temps_ecs_hier"), "0.50");
        assert_eq!(value("sensor.vitrocrossal_heures_bruleur_jour"), "1.00");
        assert_eq!(value("sensor.vitrocrossal_heures_bruleur_hier"), "1.50");
        // Without a yesterday row every history register is unavailable.
        let state = EngineState::default();
        let sensors = history_sensors(&state, None, now);
        assert!(sensors.iter().all(|sensor| sensor.value == "unavailable"));
    }

    // --- Outage-safe energy tracking (power cut 29/12) ----------------------
    // Boundary literals below are hard-coded (600_000 ms = 10 min) on purpose:
    // they must stay independent of the constants under test.

    #[test]
    fn outage_constants_are_pinned() {
        // Hard literals: kills any mutant on the constant definitions.
        assert_eq!(OBSERVATION_GAP_CLOSE_MS, 600_000);
        assert_eq!(OUTAGE_REPAIR_MIN_DURATION_MS, 3_600_000);
    }

    #[test]
    fn outage_power_cut_replay_closes_at_last_valid_observation() {
        // Exact Dec 29 2026 replay: burner ON at 15:02:14, last valid sample
        // at 15:04:54, power cut, `Unavailable` at 20:59:52, `Valid(false)`
        // at 21:38:45. The interval must close at 15:04:54 (160 s), never
        // accrue the 396.5 min of the blind gap.
        let at = |hour, minute, second| paris_ms(2026, 12, 29, hour, minute, second);
        let t_start = at(15, 2, 14);
        let t_last_valid = at(15, 4, 54);
        let t_unavailable = at(20, 59, 52);
        let t_off = at(21, 38, 45);
        let mut state = EngineState::default();

        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            at(15, 0, 0),
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t_start);
        evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t_last_valid,
        );
        // Power cut: no evaluation between 15:04:54 and 20:59:52.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t_unavailable,
        );

        assert_eq!(state.binary_intervals.len(), 1);
        let interval = &state.binary_intervals[0];
        assert_eq!(interval.started_at_ms, t_start);
        assert_eq!(interval.ended_at_ms, Some(t_last_valid));
        assert_eq!(state.last_burner, None);
        assert_eq!(state.last_burner_valid_ts_ms, None);
        let entry = day_entry(&state, "2026-12-29");
        assert_close(entry.total_burner_s, 160.0);

        // Reconnect reads OFF: adopted cleanly, no new interval and no
        // retroactive runtime (still 160 s, never 396.5 min = 23 790 s).
        let _ = evaluate(&snapshot(valid(false), valid(false)), &mut state, t_off);
        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(state.last_burner, Some(false));
        let entry = day_entry(&state, "2026-12-29");
        assert_close(entry.total_burner_s, 160.0);
    }

    #[test]
    fn outage_reconnect_with_valid_true_adopts_level_without_retroactive_runtime() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        let t_last = t0 + 120_000;
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t_last);

        // Reconnect with Valid(true) after a blind gap > 10 min.
        let t_reconnect = t_last + 11 * 60_000;
        let decision = evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t_reconnect,
        );

        // The old interval closed at the last valid observation...
        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t_last));
        // ...and the reconnecting Valid(true) is adopted with NO new
        // interval: no phantom start, no retroactive runtime.
        assert_eq!(state.last_burner, Some(true));
        assert_eq!(state.last_burner_valid_ts_ms, Some(t_reconnect));
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 120.0).abs() < 1e-9
        ));

        // A second sustained outage on the adopted level (no open interval)
        // still resets the level to None once the gap exceeds 10 min.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t_reconnect + 11 * 60_000,
        );
        assert_eq!(state.last_burner, None);
        assert_eq!(state.last_burner_valid_ts_ms, None);
        assert_eq!(state.binary_intervals.len(), 1);
    }

    #[test]
    fn outage_sustained_unavailable_closes_at_ten_minutes_plus_one_ms() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        // Last valid observation is exactly t0.
        assert_eq!(state.last_burner_valid_ts_ms, Some(t0));

        // Exactly 10 min blind (600_000 ms): still open, strict > boundary.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0 + 600_000,
        );
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert_eq!(state.last_burner, Some(true));
        // Invalid readings never advanced the last-valid timestamp.
        assert_eq!(state.last_burner_valid_ts_ms, Some(t0));

        // 10 min + 1 ms: closes at the last valid timestamp.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0 + 600_001,
        );
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t0));
        assert_eq!(state.last_burner, None);
        assert_eq!(state.last_burner_valid_ts_ms, None);

        // Sustained outage: further invalid readings change nothing.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0 + 900_000,
        );
        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t0));
    }

    #[test]
    fn outage_real_ninety_minute_cycle_stays_open_and_accrues_fully() {
        let t0 = t(8, 0, 0);
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);

        // A real long winter cycle: Valid(true) every 60 s for 90 min.
        let mut decision = None;
        for minute in 1..=90_i64 {
            decision = Some(evaluate(
                &snapshot(valid(true), valid(false)),
                &mut state,
                t0 + minute * 60_000,
            ));
        }
        let decision = decision.expect("at least one evaluation");

        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(
            state.binary_intervals[0].ended_at_ms, None,
            "a real continuous cycle is never clipped"
        );
        assert_eq!(state.last_burner_valid_ts_ms, Some(t0 + 90 * 60_000));
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 90.0 * 60.0).abs() < 1e-9
        ));
    }

    #[test]
    fn outage_short_restart_keeps_seamless_continuity() {
        let t0 = t(10, 0, 0);
        // 40 s restart (e.g. rebuild): transparent continuity.
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        let decision = evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t0 + 40_000,
        );
        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 40.0).abs() < 1e-9
        ));

        // Exactly 10 min restart: the boundary is NOT a close (strict >).
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        let decision = evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t0 + 600_000,
        );
        assert_eq!(
            state.binary_intervals[0].ended_at_ms, None,
            "exactly 10 min must not close"
        );
        assert!(matches!(
            decision.daily,
            Some(ref d) if (d.total_burner_s - 600.0).abs() < 1e-9
        ));
    }

    #[test]
    fn outage_backward_clock_neither_closes_nor_overwrites_valid_ts() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        let t_later = t0 + 120_000;
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t_later);
        assert_eq!(state.last_burner_valid_ts_ms, Some(t_later));

        // Clock jumps back before the last valid observation.
        let t_back = t0 + 60_000;
        let _ = evaluate(&snapshot(valid(true), valid(false)), &mut state, t_back);
        assert_eq!(
            state.binary_intervals[0].ended_at_ms, None,
            "backward clock must not close"
        );
        assert_eq!(
            state.last_burner_valid_ts_ms,
            Some(t_later),
            "backward clock must not overwrite the newer valid ts"
        );
        // Invalid reading on a backward clock: still no close.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t_back,
        );
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert_eq!(state.last_burner_valid_ts_ms, Some(t_later));
    }

    #[test]
    fn outage_gap_close_clamps_cutoff_to_interval_start() {
        let t0 = t(10, 0, 0);
        // Legacy persisted state: open interval started at t0, no valid-ts
        // tracking yet, last evaluation long before the start (clock skew).
        let mut state = state_with(Some(true), Some(false));
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, t0));
        state.last_evaluation_ms = Some(t0 - 20 * 60_000);

        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0 + 60_000,
        );
        // cutoff = last_evaluation_ms (t0 - 20 min), gap = 21 min > 10 min:
        // close, but clamped to the interval start — never negative length.
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t0));
        assert_eq!(state.last_burner, None);
        assert_eq!(state.last_burner_valid_ts_ms, None);
    }

    #[test]
    fn outage_gap_close_fires_on_open_interval_even_when_level_not_on() {
        let t0 = t(10, 0, 0);
        // Dangling persisted state: open interval while the level reads OFF.
        let mut state = state_with(Some(false), Some(false));
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, t0));
        state.last_burner_valid_ts_ms = Some(t0);

        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0 + 11 * 60_000,
        );
        // Closed at the last valid observation (t0), not at the evaluation
        // time — the open-interval disjunct alone must trigger the close.
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t0));
    }

    #[test]
    fn outage_gap_close_applies_to_dhw_charging_too() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(false), valid(true)), &mut state, t0);
        assert_eq!(state.last_dhw_valid_ts_ms, Some(t0));

        // Both readings invalid: the DHW gap-close must fire while the burner
        // side (level OFF, no open interval) is left strictly untouched.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, SensorReading::Unavailable),
            &mut state,
            t0 + 600_001,
        );
        assert_eq!(state.binary_intervals.len(), 1);
        assert_eq!(state.binary_intervals[0].kind, IntervalKind::DhwCharging);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t0));
        assert_eq!(state.last_dhw_charging, None);
        assert_eq!(state.last_dhw_valid_ts_ms, None);
        // Burner untouched: still OFF with its own valid ts unadvanced.
        assert_eq!(state.last_burner, Some(false));
        assert_eq!(state.last_burner_valid_ts_ms, Some(t0));
    }

    #[test]
    fn outage_same_timestamp_reevaluation_does_not_close() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        // Second evaluation at the exact same timestamp (event-driven double
        // tick): cutoff == now, gap = 0 — must not close.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0,
        );
        assert_eq!(state.binary_intervals[0].ended_at_ms, None);
        assert_eq!(state.last_burner, Some(true));
        assert_eq!(state.last_burner_valid_ts_ms, Some(t0));
    }

    #[test]
    fn outage_untracked_level_without_open_interval_is_left_alone() {
        let t0 = t(10, 0, 0);
        // Level unknown and no open interval: nothing to close, and the
        // persisted valid ts must not be cleared by a spurious gap-close.
        let mut state = state_with(None, Some(false));
        state.last_burner_valid_ts_ms = Some(t0);
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0 + 11 * 60_000,
        );
        assert_eq!(state.last_burner_valid_ts_ms, Some(t0));
        assert_eq!(state.last_burner, None);
        assert!(state.binary_intervals.is_empty());
    }

    #[test]
    fn outage_gap_close_only_touches_open_intervals_of_the_kind() {
        let t0 = t(10, 0, 0);
        let mut state = EngineState::default();
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 - 60_000,
        );
        // First cycle: closed interval ending at t0 + 60 s.
        evaluate(&snapshot(valid(true), valid(false)), &mut state, t0);
        evaluate(
            &snapshot(valid(false), valid(false)),
            &mut state,
            t0 + 60_000,
        );
        // Second cycle: open interval, last valid observation at t0 + 120 s.
        evaluate(
            &snapshot(valid(true), valid(false)),
            &mut state,
            t0 + 120_000,
        );

        // Blind gap > 10 min, then Unavailable: only the open interval
        // closes, at the last valid observation; the closed one is untouched.
        let _ = evaluate(
            &snapshot(SensorReading::Unavailable, valid(false)),
            &mut state,
            t0 + 120_000 + 11 * 60_000,
        );
        assert_eq!(state.binary_intervals.len(), 2);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(t0 + 60_000));
        assert_eq!(state.binary_intervals[1].ended_at_ms, Some(t0 + 120_000));
    }

    #[test]
    fn gap_truncated_end_boundaries() {
        // end <= start: never truncates.
        assert_eq!(gap_truncated_end(1_000, 1_000, &[]), None);
        assert_eq!(gap_truncated_end(1_000, 500, &[750]), None);
        // Gap at the very start (first sample too late, or no sample at all).
        assert_eq!(gap_truncated_end(0, 1_200_000, &[660_000]), Some(0));
        assert_eq!(gap_truncated_end(0, 1_200_000, &[]), Some(0));
        // Continuous telemetry: no truncation (real long cycle never clipped).
        let continuous: Vec<i64> = (0..=90).map(|minute| minute * 60_000).collect();
        assert_eq!(gap_truncated_end(0, 90 * 60_000, &continuous), None);
        // Exact 10 min gap: NOT a blind gap (strict >).
        assert_eq!(gap_truncated_end(0, 1_200_000, &[0, 600_000]), None);
        assert_eq!(gap_truncated_end(0, 600_000, &[]), None);
        // 10 min + 1 ms: truncates at the last observed sample.
        assert_eq!(gap_truncated_end(0, 1_200_000, &[0, 600_001]), Some(0));
        assert_eq!(gap_truncated_end(0, 600_001, &[]), Some(0));
        // Samples beyond the window are inert: a far-future sample must not
        // fabricate a gap when the window itself is short.
        assert_eq!(gap_truncated_end(0, 600_000, &[0, 1_200_000]), None);
        assert_eq!(gap_truncated_end(0, 600_000, &[1_200_000]), None);
    }

    #[test]
    fn gap_truncated_end_dec29_middle_gap_and_unsorted_samples() {
        let at = |hour, minute, second| paris_ms(2026, 12, 29, hour, minute, second);
        let start = at(15, 2, 14);
        let end = at(21, 38, 45);
        let last_before_cut = at(15, 4, 54);
        let first_after_cut = at(21, 34, 1);

        // Exact Dec 29 case: samples up to 15:04:54 (160 s = 5 × 32 s), then
        // nothing until 21:34:01 — a 389 min blind gap.
        let mut samples: Vec<i64> = (0..=5).map(|k| start + k * 32_000).collect();
        samples.push(first_after_cut);
        assert_eq!(
            gap_truncated_end(start, end, &samples),
            Some(last_before_cut)
        );

        // Unsorted input plus out-of-range samples: filtered and sorted.
        let messy = [
            first_after_cut,
            start - 5_000,
            end + 5_000,
            last_before_cut,
            start,
        ];
        assert_eq!(gap_truncated_end(start, end, &messy), Some(last_before_cut));

        // Gap at the end: continuous samples, then silence past 10 min.
        let tail_gap_end = last_before_cut + 11 * 60_000;
        assert_eq!(
            gap_truncated_end(start, tail_gap_end, &[start, last_before_cut]),
            Some(last_before_cut)
        );
        // Continuous samples up to the end: no truncation.
        assert_eq!(
            gap_truncated_end(start, last_before_cut, &[start, last_before_cut]),
            None
        );
    }

    #[test]
    fn retention_cutoff_is_yesterday_paris_midnight() {
        assert_eq!(
            retention_cutoff_ms(paris_ms(2026, 12, 30, 12, 0, 0)),
            Some(paris_ms(2026, 12, 29, 0, 0, 0))
        );
        assert_eq!(
            retention_cutoff_ms(paris_ms(2026, 12, 29, 0, 30, 0)),
            Some(paris_ms(2026, 12, 28, 0, 0, 0))
        );
    }
}
