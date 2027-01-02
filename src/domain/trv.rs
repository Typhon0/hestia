//! Bedroom radiator-valve control and valve-lock safety.
//!
//! This module is a pure actuator: it reads a snapshot and persistent state,
//! then returns proposed commands. In particular, proposing a write never
//! advances a confirmed cooldown; the executor must call `EngineState::confirm`
//! after a successful write.
//!
//! Lot 1 adds the TRV external-sensor manager (`trv_sensor_manager`): when
//! `DomainConfig.trv_force_external` is on, the daemon drives
//! `select.thermostat1_sensor` so the TRV regulates on `thermo_1` (priming
//! then switch to `external`, fallback to `internal` after 30 min of sensor
//! loss, recovery after 10 min of continuous validity, 30 min anti-chatter
//! between select writes). With the flag off the manager is skipped entirely
//! and only the external-value sync exists.
//!
//! Lot 4 adds the weekly valve exercise (`trv_exercise`): when
//! `DomainConfig.trv_exercise_enabled` is on, a non-blocking sequence
//! (`5 °C` for 20 s, then `25 °C` for 60 s, then back to the normal target)
//! runs on Sunday between 12:00 and 20:00 Europe/Paris, at most once per
//! 7 days, to keep the valve from seizing. Same `resume_at_ms` pattern as
//! `AutoRecovering` (zero `sleep`); any safety/priority condition breaking
//! mid-sequence aborts it immediately.

use super::model::{DomainConfig, EngineState, WorldSnapshot};
use super::types::{
    Alert, Command, CommandAction, Confirmation, ControlDomain, DomainEvent, HelperValue,
    SensorReading, SensorValue, Severity, TrvSensor, ValveLockState, VicareMode,
};
use chrono::{Datelike, Timelike};
use serde::{Deserialize, Serialize};

const OPEN_TARGET_C: f64 = 25.0;
const CLOSED_TARGET_OFFSET_C: f64 = 2.0;
const MIN_CLOSED_TARGET_C: f64 = 12.0;
const OPEN_DEMAND_MARGIN_C: f64 = 0.05;
const CLOSED_DEMAND_MARGIN_C: f64 = 0.35;
const TARGET_COMPARISON_EPSILON_C: f64 = 0.05;
const ANTICHATTER_MS: i64 = 1_200_000;
const LARGE_COLD_DELTA_C: f64 = 0.8;
const LARGE_HOT_DELTA_C: f64 = 0.5;

const EXTERNAL_MIN_C: i64 = 0;
const EXTERNAL_MAX_C: i64 = 55;
const EXTERNAL_HYSTERESIS_C: f64 = 0.7;
const EXTERNAL_COOLDOWN_MS: i64 = 900_000;

/// Bedroom sensor (thermo_1) continuously invalid before the TRV select
/// falls back to `internal` (30 min).
const SENSOR_LOSS_FALLBACK_MS: i64 = 30 * 60_000;
/// Bedroom sensor continuously valid before priming/switching back to
/// `external` (10 min).
const SENSOR_RECOVERY_MS: i64 = 10 * 60_000;
/// Minimum delay between two `select.thermostat1_sensor` writes, both
/// directions (anti-chatter, 30 min).
const SELECT_WRITE_COOLDOWN_MS: i64 = 30 * 60_000;
/// Anti-spam cooldown of the `trv_sensor_fallback_internal` alert (24 h).
const FALLBACK_ALERT_COOLDOWN_MS: i64 = 24 * 60 * 60_000;
/// Tolerance between the observed external input and `round(bedroom)` for
/// the manager to consider that the TRV already carries our value (1 °C).
const EXTERNAL_INPUT_MATCH_C: f64 = 1.0;

const PUITS_EMERGENCY_STARTS: u64 = 5;
const PUITS_OPEN_LIMIT_C: f64 = 19.0;
const PUITS_CLOSED_LIMIT_C: f64 = 18.5;
const PUITS_WINDOW_START_MIN: u32 = 8 * 60;
const PUITS_WINDOW_END_MIN: u32 = 21 * 60 + 30;
/// Anti-yoyo (incident 29/12): the emergency exits only at or below this
/// start count, not at the entry threshold — the sliding 60 min window made
/// `starts_last_hour` oscillate 5 ↔ 4 and yoyo the TRV 14 ↔ 25 °C.
const PUITS_EMERGENCY_EXIT_STARTS: u64 = 3;
/// Minimum time the emergency stays latched before it can exit (backward-clock
/// safe: a clock jump backwards cannot pin the emergency forever).
const PUITS_MIN_HOLD_MS: i64 = 15 * MINUTE_MS;

const LOW_VOLTAGE_MV: f64 = 2_350.0;
const CALIBRATION_DELAY_MS: i64 = 15 * 60_000;
const ALERT_REPEAT_MS: i64 = 24 * 60 * 60_000;

const MINUTE_MS: i64 = 60_000;

const ANOMALY_MIN_TRV_SET_C: f64 = 24.0;
const ANOMALY_MIN_BOILER_C: f64 = 32.0;
const ANOMALY_BEDROOM_MARGIN_C: f64 = 0.5;
const ANOMALY_CURRENT_OFFSET_C: f64 = 1.5;
const ANOMALY_CURRENT_FLOOR_C: f64 = 18.0;
const ANOMALY_RISE_WINDOW_MS: i64 = 30 * MINUTE_MS;
const ANOMALY_MIN_RISE_C: f64 = 0.4;
/// IEEE-754 tolerance: real +0.4 °C pairs (e.g. 16.0 → 16.4) subtract to
/// 0.3999999999999986 < 0.4_f64 — relax the threshold to not reject them.
const ANOMALY_RISE_EPSILON_C: f64 = 1e-9;
const RECOVERY_HOT_MS: i64 = 35 * MINUTE_MS;
const LOCK_HOT_MINUTES: i64 = 70;
const LOCK_HOT_MS: i64 = LOCK_HOT_MINUTES * MINUTE_MS;
const COLD_RESET_MS: i64 = 15 * MINUTE_MS;
const RECOVERY_RESUME_MS: i64 = 20_000;
const RECOVERY_INTERVAL_MS: i64 = 60 * 60_000;
const RECOVERY_CLOSED_TARGET_C: f64 = 5.0;
/// Lot 4 exercise: target of the closed step (5 °C).
const EXERCISE_CLOSED_TARGET_C: f64 = 5.0;
/// Lot 4 exercise: duration of the closed step (20 s).
const EXERCISE_CLOSING_MS: i64 = 20_000;
/// Lot 4 exercise: duration of the open step at 25 °C (60 s).
const EXERCISE_OPENING_MS: i64 = 60_000;
/// Lot 4 exercise: minimum interval between two completed exercises (7 days).
const EXERCISE_INTERVAL_MS: i64 = 7 * 24 * 3_600_000;
/// Lot 4 exercise start window: Sunday, Paris local hours `[12, 20)`.
const EXERCISE_WINDOW_START_HOUR: u32 = 12;
const EXERCISE_WINDOW_END_HOUR: u32 = 20;
const REARM_CURRENT_C: f64 = 18.0;
const REARM_BEDROOM_C: f64 = 16.5;
const REARM_BATTERY_PERCENT: f64 = 30.0;
const LOCK_MIRROR_ENTITY_ID: &str = "input_boolean.securite_vanne_chambre_bloquee";

/// The result of one pure TRV evaluation.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TrvDecision {
    pub desired_target: Option<f64>,
    pub anomaly_active: bool,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

impl TrvDecision {
    fn empty() -> Self {
        Self {
            desired_target: None,
            anomaly_active: false,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
        }
    }
}

/// Persistent state of the TRV external-sensor manager (Lot 1), stored in
/// `EngineState.trv_sensor_mgr`. Integers and bools only, so
/// `EngineState::validate_finite` needs no change and legacy `kv_state`
/// payloads without this key deserialize to defaults.
///
/// `fallback_active` is a published/diagnostic flag only: the observed
/// `select.thermostat1_sensor` value is the source of truth and every
/// decision re-derives from it plus the validity trackers, so a failed or
/// shadowed write can never wedge the manager.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TrvSensorManagerState {
    /// Since when the bedroom sensor (thermo_1) has been continuously valid.
    pub bedroom_valid_since_ms: Option<i64>,
    /// Since when the bedroom sensor has been continuously invalid.
    pub bedroom_invalid_since_ms: Option<i64>,
    /// Last confirmed `select.thermostat1_sensor` write (both directions
    /// share this anti-chatter cooldown). Advanced only by
    /// `EngineState::confirm`, never by a proposal.
    pub last_select_write_ms: Option<i64>,
    /// Diagnostic flag set when the fallback `Internal` write is proposed,
    /// cleared when the `External` write is proposed.
    pub fallback_active: bool,
    /// Last `trv_sensor_fallback_internal` alert, recorded at proposal time
    /// (24 h anti-spam that does not depend on confirmation, so shadow mode
    /// cannot spam).
    pub last_fallback_alert_ms: Option<i64>,
}

/// Phase of the Lot 4 weekly valve exercise. Non-blocking like
/// `ValveLockState::AutoRecovering`: each active phase carries the
/// `resume_at_ms` timestamp at which the next step fires; the runtime just
/// re-evaluates on its regular tick (zero `sleep`). Persisted in
/// `EngineState.trv_exercise`, so a daemon restart mid-sequence resumes
/// cleanly at the stored `resume_at_ms`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum TrvExercisePhase {
    #[default]
    Idle,
    /// 5 °C written; the 25 °C step fires at `resume_at_ms`.
    Closing { resume_at_ms: i64 },
    /// 25 °C written; the return to the normal target fires at `resume_at_ms`.
    Opening { resume_at_ms: i64 },
}

/// Persistent state of the Lot 4 weekly valve exercise, stored in
/// `EngineState.trv_exercise`. Integers/enums only, so
/// `EngineState::validate_finite` needs no change and legacy `kv_state`
/// payloads without this key deserialize to defaults.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct TrvExerciseState {
    pub phase: TrvExercisePhase,
    /// Completion timestamp of the last full sequence; the next exercise is
    /// due once `now_ms - last_done_ms >= 7 days` (never done yet = due).
    /// Only set when the `Opening` step completes, never on an abort.
    pub last_done_ms: Option<i64>,
}

impl TrvExerciseState {
    /// Whether a sequence is in progress: drives the TRV target override and
    /// the thermal-learning `disturbed` marking of the chambre window.
    pub fn active(&self) -> bool {
        !matches!(self.phase, TrvExercisePhase::Idle)
    }
}

/// TRV-relevant subset of the domain configuration, passed through the
/// pure evaluation so legacy callers keep their default behaviour.
#[derive(Debug, Clone, Copy)]
struct TrvRuntimeConfig {
    puits_normal_enabled: bool,
    force_external: bool,
    external_refresh_min: u32,
    trv_exercise_enabled: bool,
}

/// Evaluate with the production default: normal heat-dump mode is disabled,
/// the TRV sensor manager is off and the external-value refresh uses its
/// production default (30 min).
///
/// `DomainConfig` is deliberately not an input to this legacy entry point.
/// The explicit helpers below are the only way to enable `puits_normal` or
/// the external-sensor manager, which keeps the default safe for callers
/// that do not have configuration available.
#[allow(clippy::too_many_arguments)]
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    bedroom_target: Option<f64>,
    heating_active: Option<bool>,
    aeration_active: bool,
    starts_last_hour: u64,
    events: &[DomainEvent],
) -> TrvDecision {
    evaluate_inner(
        snapshot,
        state,
        now_ms,
        bedroom_target,
        heating_active,
        aeration_active,
        starts_last_hour,
        events,
        TrvRuntimeConfig {
            puits_normal_enabled: false,
            force_external: false,
            external_refresh_min: 30,
            trv_exercise_enabled: false,
        },
    )
}

/// Evaluate with an explicit `puits_normal` opt-in for configuration adapters
/// and focused tests.  Emergency heat dump remains governed by its own gates.
/// The TRV sensor manager stays off and the refresh keeps its default.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_with_puits_normal(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    bedroom_target: Option<f64>,
    heating_active: Option<bool>,
    aeration_active: bool,
    starts_last_hour: u64,
    events: &[DomainEvent],
    puits_normal_enabled: bool,
) -> TrvDecision {
    evaluate_inner(
        snapshot,
        state,
        now_ms,
        bedroom_target,
        heating_active,
        aeration_active,
        starts_last_hour,
        events,
        TrvRuntimeConfig {
            puits_normal_enabled,
            force_external: false,
            external_refresh_min: 30,
            trv_exercise_enabled: false,
        },
    )
}

/// Evaluate with the full domain configuration (Lot 1): `puits_normal`,
/// the TRV external-sensor manager (`trv_force_external`), the external
/// value refresh period (`trv_external_refresh_min`) and the Lot 4 weekly
/// valve exercise (`trv_exercise_enabled`).
#[allow(clippy::too_many_arguments)]
pub fn evaluate_with_config(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    bedroom_target: Option<f64>,
    heating_active: Option<bool>,
    aeration_active: bool,
    starts_last_hour: u64,
    events: &[DomainEvent],
    config: &DomainConfig,
) -> TrvDecision {
    evaluate_inner(
        snapshot,
        state,
        now_ms,
        bedroom_target,
        heating_active,
        aeration_active,
        starts_last_hour,
        events,
        TrvRuntimeConfig {
            puits_normal_enabled: config.puits_normal_enabled,
            force_external: config.trv_force_external,
            external_refresh_min: config.trv_external_refresh_min,
            trv_exercise_enabled: config.trv_exercise_enabled,
        },
    )
}

#[allow(clippy::too_many_arguments)]
fn evaluate_inner(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    bedroom_target: Option<f64>,
    heating_active: Option<bool>,
    aeration_active: bool,
    starts_last_hour: u64,
    events: &[DomainEvent],
    config: TrvRuntimeConfig,
) -> TrvDecision {
    let previous_eval_ms = state.trv_last_eval_ms;
    let previous_zone_home = state.last_zone_home;
    let current_zone_home = snapshot.zone_home.valid().copied();
    let away = is_away(snapshot, state);
    let returned_home =
        is_returning_home(previous_zone_home, current_zone_home, state, snapshot, away);
    let target = finite_option(bedroom_target);
    let temperature = snapshot.bedroom_temperature.finite();
    let anomaly = anomaly_input(snapshot, state, target, heating_active, now_ms);
    let lock_update = update_valve_lock(
        snapshot,
        state,
        now_ms,
        previous_eval_ms,
        anomaly,
        events,
        away,
        returned_home,
    );
    let anomaly_active = !matches!(&state.valve_lock, ValveLockState::Normal);
    let frost = is_frost(snapshot);
    let locked = matches!(&state.valve_lock, ValveLockState::Locked { .. })
        || snapshot.security_valve_locked.valid().copied() == Some(true);
    // Lot 4 weekly valve exercise: advance the non-blocking sequence after
    // the valve-lock update (it aborts whenever the lock leaves `Normal`)
    // and thread its target override into the control decision.
    let exercise_update = advance_trv_exercise(
        snapshot,
        state,
        now_ms,
        target,
        temperature,
        heating_active,
        aeration_active,
        frost,
        config.trv_exercise_enabled,
    );
    let control = build_control(
        snapshot,
        state,
        now_ms,
        target,
        temperature,
        heating_active,
        aeration_active,
        starts_last_hour,
        away,
        locked,
        frost,
        config.puits_normal_enabled,
        &lock_update,
        &exercise_update,
    );
    state.trv_open_demand = control.demand;

    let mut decision = TrvDecision::empty();
    decision.desired_target = control.desired_target;
    decision.anomaly_active = anomaly_active;
    if let Some(command) = control.command {
        decision.commands.push(command);
    }
    if let Some(command) = window_detection_command(snapshot) {
        decision.commands.push(command);
    }
    // Lot 1 TRV sensor manager: validity trackers first, then the select
    // commands/alerts. Skipped entirely when `trv_force_external` is off so
    // the behaviour stays byte-identical to before (no tracker mutation, no
    // select command, no alert).
    if config.force_external {
        trv_sensor_manager(
            snapshot,
            state,
            now_ms,
            &mut decision.commands,
            &mut decision.alerts,
        );
    }
    if let Some(command) = external_temperature_command(snapshot, state, now_ms, &config) {
        decision.commands.push(command);
    }
    if let Some(command) = mirror_lock_command(snapshot, state, &lock_update) {
        decision.commands.push(command);
    }

    collect_alerts(snapshot, state, now_ms, &lock_update, &mut decision.alerts);
    decision.sensors = state_sensors(&decision.desired_target, anomaly_active, state, locked);

    // Presence is observed state, not a proposed write.  Keeping the last
    // zone count lets a later evaluation distinguish a return from a timed
    // rearm while the house is empty.
    if let Some(count) = current_zone_home {
        state.last_zone_home = Some(count);
    }
    match snapshot.absence_forced.valid().copied() {
        Some(true) => {
            if state.absence_forced_since_ms.is_none() {
                state.absence_forced_since_ms = Some(now_ms);
            }
        }
        Some(false) => state.absence_forced_since_ms = None,
        None => {}
    }
    state.trv_last_eval_ms = Some(now_ms);
    decision
}

fn finite_option(value: Option<f64>) -> Option<f64> {
    match value {
        Some(value) if value.is_finite() => Some(value),
        Some(_) | None => None,
    }
}

fn closed_target(target: f64) -> f64 {
    (target - CLOSED_TARGET_OFFSET_C).max(MIN_CLOSED_TARGET_C)
}

fn demand_at_temperature(temperature: f64, target: f64, currently_open: bool) -> bool {
    if currently_open {
        temperature < target - OPEN_DEMAND_MARGIN_C
    } else {
        temperature < target - CLOSED_DEMAND_MARGIN_C
    }
}

fn current_target(snapshot: &WorldSnapshot, state: &EngineState) -> Option<f64> {
    match snapshot.trv_temperature.finite() {
        Some(value) => Some(value),
        None => finite_option(state.trv_last_target_c),
    }
}

fn last_set_ms(snapshot: &WorldSnapshot, state: &EngineState) -> Option<i64> {
    let observed = snapshot.trv_last_set_ms.valid().copied();
    match (state.trv_last_set_ms, observed) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(left), None) => Some(left),
        (None, Some(right)) => Some(right),
        (None, None) => None,
    }
}

fn is_frost(snapshot: &WorldSnapshot) -> bool {
    snapshot.frost_protection.valid().copied() == Some(true) || snapshot.any_frost_risk()
}

fn is_away(snapshot: &WorldSnapshot, state: &EngineState) -> bool {
    let forced = snapshot.absence_forced.valid().copied();
    if forced == Some(true) {
        return true;
    }
    if let Some(count) = snapshot.zone_home.valid().copied() {
        return count == 0;
    }
    if snapshot.house_empty_since_ms.valid().copied().is_some() {
        return true;
    }
    // An explicit false is newer than the persisted forced-away marker.  A
    // separate house-empty marker still takes precedence when one exists.
    if forced.is_none() && state.absence_forced_since_ms.is_some() {
        return true;
    }
    if state.house_empty_since_ms.is_some() {
        return true;
    }
    match state.last_zone_home {
        Some(count) => count == 0,
        None => false,
    }
}

fn is_returning_home(
    previous_zone_home: Option<u32>,
    current_zone_home: Option<u32>,
    state: &EngineState,
    snapshot: &WorldSnapshot,
    away: bool,
) -> bool {
    if away {
        return false;
    }
    let was_away = match previous_zone_home {
        Some(count) => count == 0,
        None => state.absence_forced_since_ms.is_some() || state.house_empty_since_ms.is_some(),
    };
    if !was_away {
        return false;
    }
    match current_zone_home {
        Some(count) => count > 0,
        None => snapshot.absence_forced.valid().copied() == Some(false),
    }
}

fn paris_minutes(now_ms: i64) -> Option<u32> {
    let local = crate::clock::paris_datetime(now_ms).ok()?;
    Some(local.hour() * 60 + local.minute())
}

fn same_paris_date(left_ms: i64, right_ms: i64) -> bool {
    match (
        crate::clock::paris_datetime(left_ms).ok(),
        crate::clock::paris_datetime(right_ms).ok(),
    ) {
        (Some(left), Some(right)) => left.date_naive() == right.date_naive(),
        _ => false,
    }
}

fn morning_reminder_due(last_reminder_ms: Option<i64>, now_ms: i64) -> bool {
    match last_reminder_ms {
        Some(last) => !same_paris_date(last, now_ms),
        None => true,
    }
}

/// Emergency heat dump uses the Paris interval `[08:00, 21:30)`.
fn in_puits_window(now_ms: i64) -> bool {
    match paris_minutes(now_ms) {
        Some(minutes) => (PUITS_WINDOW_START_MIN..PUITS_WINDOW_END_MIN).contains(&minutes),
        None => false,
    }
}

#[derive(Debug, Clone, Copy)]
struct AnomalyInput {
    /// All non-boiler/burner conditions.  Keeping this separate from `hot`
    /// lets a short cold boiler or burner-off pause retain the existing
    /// suspicion.
    shape: bool,
    /// Kleene 3-valued "effective hot": `Some(true)` only when the boiler is
    /// at or above 32 °C AND the burner is on; `Some(false)` when either is
    /// definitively cold/off; `None` when either reading is unavailable
    /// (pauses the counter without incrementing or resetting).
    hot: Option<bool>,
    full: bool,
}

/// Cold-start guard (incident 28/12: false `trv_valve_locked` during an
/// empty-house cold start): true when the bedroom shows a net rise of at
/// least `ANOMALY_MIN_RISE_C` over the last `ANOMALY_RISE_WINDOW_MS`,
/// anchored on the **earliest** valid `chambre` sample in the window, so a
/// short dip-then-bounce back to baseline does not reset the suspicion.
/// Non-finite, future-dated or too-old samples are ignored; with no valid
/// sample in the window (cold boot, empty history) this returns `false`,
/// preserving the existing safety behaviour.  The sensor key matches
/// `aeration::KEY_BEDROOM` (kept local to avoid a cross-module dependency).
fn bedroom_is_rising(state: &EngineState, current_bedroom: f64, now_ms: i64) -> bool {
    let anchor = state
        .temp_samples
        .iter()
        .filter(|sample| {
            sample.sensor_key == "chambre"
                && sample.temp_c.is_finite()
                && sample.ts_ms <= now_ms
                && now_ms
                    .checked_sub(sample.ts_ms)
                    .is_some_and(|age| age <= ANOMALY_RISE_WINDOW_MS)
        })
        .min_by_key(|sample| sample.ts_ms);
    match anchor {
        Some(sample) => {
            current_bedroom - sample.temp_c >= ANOMALY_MIN_RISE_C - ANOMALY_RISE_EPSILON_C
        }
        None => false,
    }
}

fn anomaly_input(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    bedroom_target: Option<f64>,
    heating_active: Option<bool>,
    now_ms: i64,
) -> AnomalyInput {
    let bedroom = snapshot.bedroom_temperature.finite();
    let trv_set = current_target(snapshot, state);
    let trv_current = snapshot.trv_current_temperature.finite();
    let boiler = snapshot.boiler_temperature.finite();
    let pump_on = snapshot.circulation_pump.valid().copied() == Some(true);
    let dhw_off = snapshot.dhw_charging.valid().copied() == Some(false);
    let mode_allows_heat = match snapshot.vicare_mode.valid().copied() {
        Some(VicareMode::Dhw) => false,
        Some(VicareMode::DhwAndHeating)
        | Some(VicareMode::ForcedNormal)
        | Some(VicareMode::ForcedReduced)
        | Some(VicareMode::Standby)
        | None => true,
    };
    let hot_boiler = boiler.map(|value| value >= ANOMALY_MIN_BOILER_C);
    let burner_on = snapshot.burner.valid().copied();
    let hot = match (hot_boiler, burner_on) {
        (Some(true), Some(true)) => Some(true),
        (Some(false), _) | (_, Some(false)) => Some(false),
        _ => None,
    };
    let shape = match (
        heating_active,
        bedroom_target,
        bedroom,
        trv_set,
        trv_current,
    ) {
        (Some(true), Some(target), Some(bedroom), Some(set), Some(current)) => {
            dhw_off
                && mode_allows_heat
                && pump_on
                && set >= ANOMALY_MIN_TRV_SET_C
                && bedroom < target - ANOMALY_BEDROOM_MARGIN_C
                && current < (bedroom + ANOMALY_CURRENT_OFFSET_C).max(ANOMALY_CURRENT_FLOOR_C)
                && !bedroom_is_rising(state, bedroom, now_ms)
        }
        _ => false,
    };
    AnomalyInput {
        shape,
        hot,
        full: shape && hot == Some(true),
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct LockUpdate {
    force_target: Option<f64>,
    force_write: bool,
    suppress_target_write: bool,
    newly_locked: bool,
    rearmed: bool,
    mirror_rearmed: bool,
    return_reminder: bool,
}

fn explicit_rearm(events: &[DomainEvent]) -> bool {
    events.iter().any(|event| match event {
        DomainEvent::RearmTrvLock => true,
        DomainEvent::EcsBoost1h
        | DomainEvent::EcsBoostCancel
        | DomainEvent::ResetThermalSalon
        | DomainEvent::ResetThermalChambre => false,
    })
}

fn latest_timestamp(left: Option<i64>, right: Option<i64>) -> Option<i64> {
    match (left, right) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(left), None) => Some(left),
        (None, Some(right)) => Some(right),
        (None, None) => None,
    }
}

fn recovery_allowed(last_recovery_ms: Option<i64>, now_ms: i64) -> bool {
    match last_recovery_ms {
        Some(last) => now_ms >= last && now_ms.saturating_sub(last) >= RECOVERY_INTERVAL_MS,
        None => true,
    }
}

fn physical_rearm(snapshot: &WorldSnapshot, previous_battery_pct: Option<f64>) -> bool {
    let current_ok = match snapshot.trv_current_temperature.finite() {
        Some(value) => value > REARM_CURRENT_C,
        None => false,
    };
    let bedroom_ok = match snapshot.bedroom_temperature.finite() {
        Some(value) => value > REARM_BEDROOM_C,
        None => false,
    };
    let battery_replaced = previous_battery_pct
        .is_some_and(|previous| previous <= REARM_BATTERY_PERCENT)
        && snapshot
            .trv_battery
            .finite()
            .is_some_and(|current| current > REARM_BATTERY_PERCENT);
    current_ok || bedroom_ok || battery_replaced
}

/// Advance the persistent valve safety state without sleeping or doing I/O.
///
/// Invariants: only samples with the boiler at or above 32°C AND the burner
/// on add effective hot time (Kleene 3-valued logic: an unavailable boiler
/// or burner pauses the counter without incrementing or resetting it); a
/// cold/off gap shorter than fifteen minutes retains it, while a continuous
/// gap at or above fifteen minutes clears it.  Auto-recovery is a
/// timestamped, non-blocking state, and `Locked` has no wall-clock rearm
/// path.
#[allow(clippy::too_many_arguments)]
fn update_valve_lock(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    previous_eval_ms: Option<i64>,
    anomaly: AnomalyInput,
    events: &[DomainEvent],
    away: bool,
    returned_home: bool,
) -> LockUpdate {
    let update = advance_valve_lock(
        snapshot,
        state,
        now_ms,
        previous_eval_ms,
        anomaly,
        events,
        away,
        returned_home,
    );
    if let Some(current) = snapshot.trv_battery.finite() {
        state.last_trv_battery_pct = Some(current);
    }
    update
}

#[allow(clippy::too_many_arguments)]
fn advance_valve_lock(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    previous_eval_ms: Option<i64>,
    anomaly: AnomalyInput,
    events: &[DomainEvent],
    away: bool,
    returned_home: bool,
) -> LockUpdate {
    let previous_battery_pct = state.last_trv_battery_pct;
    let previous = std::mem::take(&mut state.valve_lock);
    let mut update = LockUpdate::default();
    let rearm_event = explicit_rearm(events);

    match previous {
        ValveLockState::Normal => {
            if anomaly.full {
                state.valve_lock = ValveLockState::Suspecting {
                    anomaly_since_ms: now_ms,
                    accumulated_hot_ms: 0,
                    last_hot_boiler_ms: Some(now_ms),
                    last_recovery_ms: state.trv_last_recovery_ms,
                };
            } else {
                state.valve_lock = ValveLockState::Normal;
            }
        }
        ValveLockState::Suspecting {
            anomaly_since_ms,
            accumulated_hot_ms,
            last_hot_boiler_ms,
            last_recovery_ms,
        } => {
            if rearm_event {
                state.valve_lock = ValveLockState::Normal;
                update.rearmed = true;
                return update;
            }
            if !anomaly.shape {
                state.valve_lock = ValveLockState::Normal;
                update.rearmed = true;
                return update;
            }

            // Count only the interval since the latest relevant observation.
            // Using the later of the last evaluation and last hot sample avoids
            // turning a cold gap into hot time after a restart or a cold pause.
            let baseline = match (previous_eval_ms, last_hot_boiler_ms) {
                (Some(previous), Some(last_hot)) => previous.max(last_hot).max(anomaly_since_ms),
                (Some(previous), None) => previous.max(anomaly_since_ms),
                (None, Some(last_hot)) => last_hot.max(anomaly_since_ms),
                (None, None) => anomaly_since_ms,
            };
            let elapsed = if now_ms >= baseline {
                now_ms.saturating_sub(baseline)
            } else {
                0
            };
            let mut accumulated = accumulated_hot_ms;
            let mut last_hot = last_hot_boiler_ms;
            let mut since = anomaly_since_ms;
            match anomaly.hot {
                Some(true) => {
                    accumulated = accumulated.saturating_add(elapsed);
                    last_hot = Some(now_ms);
                }
                Some(false) => {
                    if let Some(last) = last_hot {
                        if now_ms >= last && now_ms.saturating_sub(last) >= COLD_RESET_MS {
                            accumulated = 0;
                            since = now_ms;
                            last_hot = None;
                        }
                    }
                }
                None => {}
            }

            if accumulated >= LOCK_HOT_MS {
                state.valve_lock = ValveLockState::Locked {
                    locked_at_ms: now_ms,
                    reason: format!(
                        "{LOCK_HOT_MINUTES} minutes of effective hot-boiler and burner anomaly"
                    ),
                };
                update.force_target = Some(RECOVERY_CLOSED_TARGET_C);
                update.force_write = true;
                update.newly_locked = true;
                update.return_reminder = returned_home;
                return update;
            }

            let last_recovery = latest_timestamp(last_recovery_ms, state.trv_last_recovery_ms);
            if accumulated >= RECOVERY_HOT_MS && recovery_allowed(last_recovery, now_ms) {
                state.trv_last_recovery_ms = Some(now_ms);
                state.valve_lock = ValveLockState::AutoRecovering {
                    resume_at_ms: now_ms.saturating_add(RECOVERY_RESUME_MS),
                    accumulated_hot_ms: accumulated,
                    last_hot_boiler_ms: match last_hot {
                        Some(value) => value,
                        None => now_ms,
                    },
                };
                update.force_target = Some(RECOVERY_CLOSED_TARGET_C);
                update.force_write = true;
                return update;
            }

            state.valve_lock = ValveLockState::Suspecting {
                anomaly_since_ms: since,
                accumulated_hot_ms: accumulated,
                last_hot_boiler_ms: last_hot,
                last_recovery_ms: last_recovery,
            };
        }
        ValveLockState::AutoRecovering {
            resume_at_ms,
            accumulated_hot_ms,
            last_hot_boiler_ms,
        } => {
            // Events are intentionally ignored throughout AutoRecovering.  In
            // particular, an early RearmTrvLock must not bypass the resume.
            if now_ms < resume_at_ms {
                state.valve_lock = ValveLockState::AutoRecovering {
                    resume_at_ms,
                    accumulated_hot_ms,
                    last_hot_boiler_ms,
                };
                update.force_target = Some(RECOVERY_CLOSED_TARGET_C);
                update.suppress_target_write = true;
                return update;
            }
            state.valve_lock = ValveLockState::Suspecting {
                anomaly_since_ms: now_ms,
                accumulated_hot_ms,
                last_hot_boiler_ms: Some(last_hot_boiler_ms),
                last_recovery_ms: state.trv_last_recovery_ms,
            };
            update.force_target = Some(OPEN_TARGET_C);
            update.force_write = true;
        }
        ValveLockState::Locked {
            locked_at_ms,
            reason,
        } => {
            let can_physical_rearm = !away && physical_rearm(snapshot, previous_battery_pct);
            if rearm_event || can_physical_rearm {
                state.valve_lock = ValveLockState::Normal;
                update.rearmed = true;
                update.mirror_rearmed = true;
            } else {
                state.valve_lock = ValveLockState::Locked {
                    locked_at_ms,
                    reason,
                };
                update.force_target = Some(RECOVERY_CLOSED_TARGET_C);
                update.return_reminder = returned_home;
            }
        }
    }
    update
}

/// Lot 4 weekly valve exercise — outcome of advancing the sequence for one
/// tick. Mirrors [`LockUpdate`]: the exercise never sleeps, it only stores
/// `resume_at_ms` timestamps and lets the next evaluation fire the next step.
#[derive(Debug, Clone, Copy, Default)]
struct ExerciseUpdate {
    /// Target imposed by the exercise this tick (sequence start, step, or
    /// hold). Overrides the normal/puits target; the valve-lock force wins.
    force_target: Option<f64>,
    /// Bypass every write gate (mid-sequence steps): the 20 s / 60 s steps
    /// must complete despite the 20-min anti-chatter advanced by the
    /// previous step write.
    force_write: bool,
    /// Hold position: suppress every target write this tick.
    suppress_target_write: bool,
    /// Return to the normal target now (sequence completed or aborted):
    /// bypasses only the anti-chatter left by the exercise's own writes, so
    /// the valve never stays at an exercise target because of them.
    resume_normal: bool,
}

/// Sunday Paris local window `[12 h, 20 h)` for the Lot 4 exercise start.
/// Outside the window the start is simply postponed to the next tick; past
/// 20 h the week is skipped (the window is Sunday-only).
fn in_exercise_window(now_ms: i64) -> bool {
    match crate::clock::paris_datetime(now_ms) {
        Ok(local) => {
            local.weekday() == chrono::Weekday::Sun
                && (EXERCISE_WINDOW_START_HOUR..EXERCISE_WINDOW_END_HOUR).contains(&local.hour())
        }
        Err(_) => false,
    }
}

/// Whether a completed exercise is due: never done yet, or at least 7 days
/// since `last_done_ms`. A backward clock step (`now_ms < last`) blocks
/// conservatively, like [`recovery_allowed`].
fn exercise_due(last_done_ms: Option<i64>, now_ms: i64) -> bool {
    match last_done_ms {
        None => true,
        Some(last) => now_ms >= last && now_ms.saturating_sub(last) >= EXERCISE_INTERVAL_MS,
    }
}

/// The 20-min TRV write anti-chatter, required before STARTING an exercise
/// (mid-sequence steps bypass it via [`ExerciseUpdate::force_write`]).
fn exercise_antichatter_elapsed(last_set_ms: Option<i64>, now_ms: i64) -> bool {
    match last_set_ms {
        None => true,
        Some(last) => now_ms >= last && now_ms.saturating_sub(last) >= ANTICHATTER_MS,
    }
}

/// Whether the bedroom is calling for heat this tick: the persisted heating
/// demand bit, or a room temperature below its target. A target with no
/// valid room temperature cannot prove the room is warm enough (conservative
/// demand); no target at all means no call for heat.
fn bedroom_heat_demand(state: &EngineState, target: Option<f64>, temperature: Option<f64>) -> bool {
    if state.heating_bedroom_demand {
        return true;
    }
    match (target, temperature) {
        (Some(target), Some(temperature)) => temperature < target,
        (Some(_), None) => true,
        (None, _) => false,
    }
}

/// Advance the Lot 4 weekly valve exercise by one tick, without sleeping.
///
/// Sequence: `5 °C` (`Closing`, 20 s) → `25 °C` (`Opening`, 60 s) → normal
/// target, then `last_done_ms` is recorded. Start gates (all required):
/// flag on, Sunday `[12 h, 20 h)` Paris, ≥ 7 days since the last completed
/// exercise, valve lock `Normal` (and no observed security lock), no frost,
/// no chambre aeration, heating inactive (`Some(false)`) with no bedroom
/// heat demand, valid TRV target reading, and the 20-min write anti-chatter
/// elapsed. While a sequence is active, any broken safety/priority
/// condition aborts it immediately (`Idle`, no `last_done_ms`, normal
/// control resumes) so it can be retried later in the window or next week.
#[allow(clippy::too_many_arguments)]
fn advance_trv_exercise(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    target: Option<f64>,
    temperature: Option<f64>,
    heating_active: Option<bool>,
    aeration_active: bool,
    frost: bool,
    exercise_enabled: bool,
) -> ExerciseUpdate {
    let mut update = ExerciseUpdate::default();
    // Safety/priority conditions, shared by the start gates and the
    // mid-sequence interruption.
    let lock_normal = matches!(&state.valve_lock, ValveLockState::Normal)
        && snapshot.security_valve_locked.valid().copied() != Some(true);
    let conditions_ok = exercise_enabled
        && !frost
        && lock_normal
        && heating_active == Some(false)
        && !bedroom_heat_demand(state, target, temperature)
        && !aeration_active
        && snapshot.trv_temperature.finite().is_some();

    let phase = std::mem::take(&mut state.trv_exercise.phase);
    match phase {
        TrvExercisePhase::Idle => {
            state.trv_exercise.phase = TrvExercisePhase::Idle;
            if !conditions_ok
                || !in_exercise_window(now_ms)
                || !exercise_due(state.trv_exercise.last_done_ms, now_ms)
                || !exercise_antichatter_elapsed(last_set_ms(snapshot, state), now_ms)
            {
                return update;
            }
            // Start: close to 5 °C for 20 s. The anti-chatter was verified
            // above, so this first write keeps the normal write gates.
            state.trv_exercise.phase = TrvExercisePhase::Closing {
                resume_at_ms: now_ms.saturating_add(EXERCISE_CLOSING_MS),
            };
            update.force_target = Some(EXERCISE_CLOSED_TARGET_C);
        }
        TrvExercisePhase::Closing { resume_at_ms } => {
            if !conditions_ok {
                // Abort: the normal control takes over immediately; no
                // `last_done_ms`, so the exercise can be retried later.
                state.trv_exercise.phase = TrvExercisePhase::Idle;
                update.resume_normal = true;
                return update;
            }
            if now_ms < resume_at_ms {
                // Hold the 5 °C step; suppress any other target write.
                state.trv_exercise.phase = TrvExercisePhase::Closing { resume_at_ms };
                update.force_target = Some(EXERCISE_CLOSED_TARGET_C);
                update.suppress_target_write = true;
                return update;
            }
            // +20 s: open to 25 °C for 60 s, bypassing the anti-chatter.
            state.trv_exercise.phase = TrvExercisePhase::Opening {
                resume_at_ms: now_ms.saturating_add(EXERCISE_OPENING_MS),
            };
            update.force_target = Some(OPEN_TARGET_C);
            update.force_write = true;
        }
        TrvExercisePhase::Opening { resume_at_ms } => {
            if !conditions_ok {
                state.trv_exercise.phase = TrvExercisePhase::Idle;
                update.resume_normal = true;
                return update;
            }
            if now_ms < resume_at_ms {
                state.trv_exercise.phase = TrvExercisePhase::Opening { resume_at_ms };
                update.force_target = Some(OPEN_TARGET_C);
                update.suppress_target_write = true;
                return update;
            }
            // +60 s: sequence complete — record it and return to the normal
            // target, bypassing the anti-chatter left by the 25 °C write.
            state.trv_exercise.phase = TrvExercisePhase::Idle;
            state.trv_exercise.last_done_ms = Some(now_ms);
            update.resume_normal = true;
        }
    }
    update
}

struct ControlDecision {
    desired_target: Option<f64>,
    demand: bool,
    command: Option<Command>,
}

/// Puits emergency latch (anti-yoyo, incident 29/12): enters when
/// `starts_last_hour >= PUITS_EMERGENCY_STARTS` and exits only when
/// `starts_last_hour <= PUITS_EMERGENCY_EXIT_STARTS` **and** the minimum hold
/// `PUITS_MIN_HOLD_MS` has elapsed — the sliding 60 min window alone made the
/// start count oscillate across a single threshold and yoyo the TRV.
///
/// Returns `(active, exited)`: `exited` is true only on the tick the latch
/// releases (including an ineligibility clear while active), so the caller can
/// keep the `large_delta` anti-chatter bypass suppressed for the
/// return-to-normal write. Any ineligibility (outside the Paris window, away,
/// locked, aeration) clears the latch immediately. The hold check is
/// backward-clock safe: a `None` timestamp or `now_ms < since` counts as
/// elapsed so a clock jump cannot pin the emergency forever.
fn update_puits_emergency(
    state: &mut EngineState,
    starts_last_hour: u64,
    now_ms: i64,
    eligible: bool,
) -> (bool, bool) {
    let was_active = state.trv_puits_emergency_active;
    if !eligible {
        state.trv_puits_emergency_active = false;
        state.trv_puits_emergency_since_ms = None;
        return (false, was_active);
    }
    if !was_active {
        if starts_last_hour >= PUITS_EMERGENCY_STARTS {
            state.trv_puits_emergency_active = true;
            state.trv_puits_emergency_since_ms = Some(now_ms);
            return (true, false);
        }
        return (false, false);
    }
    let hold_elapsed = state
        .trv_puits_emergency_since_ms
        .is_none_or(|since| now_ms < since || now_ms.saturating_sub(since) >= PUITS_MIN_HOLD_MS);
    if starts_last_hour <= PUITS_EMERGENCY_EXIT_STARTS && hold_elapsed {
        state.trv_puits_emergency_active = false;
        state.trv_puits_emergency_since_ms = None;
        return (false, true);
    }
    (true, false)
}

#[allow(clippy::too_many_arguments)]
fn build_control(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    target: Option<f64>,
    temperature: Option<f64>,
    heating_active: Option<bool>,
    aeration_active: bool,
    starts_last_hour: u64,
    away: bool,
    locked: bool,
    frost: bool,
    puits_normal_enabled: bool,
    lock_update: &LockUpdate,
    exercise_update: &ExerciseUpdate,
) -> ControlDecision {
    // Invariant: the persistent demand bit is the previous open/closed
    // actuator state used by the two hysteresis thresholds.  The observed
    // setpoint is used for write comparison, not as a second demand state.
    let currently_open = state.trv_open_demand;
    let (mut desired_target, mut demand) =
        normal_control(target, temperature, currently_open, aeration_active, frost);
    let eligible = in_puits_window(now_ms) && !away && !locked && !aeration_active;
    let (emergency, emergency_exited) =
        update_puits_emergency(state, starts_last_hour, now_ms, eligible);
    let normal_puits = puits_normal_enabled
        && heating_active == Some(true)
        && !away
        && !locked
        && !aeration_active;
    let puits_active = emergency || normal_puits;

    if lock_update.force_target.is_none() && puits_active && !frost && !aeration_active {
        match temperature {
            Some(value) => {
                // Fixed 19.0/18.5 °C limits (incident 30/12: the dynamic
                // target + 1.5 °C cap shrank the heat-dump surface and
                // worsened boiler short-cycles — 62 starts / 6.4 min avg).
                // The anti-yoyo latch and the large_delta suppression keep
                // this wide band from yoyoing.
                let limit = if currently_open {
                    PUITS_OPEN_LIMIT_C
                } else {
                    PUITS_CLOSED_LIMIT_C
                };
                demand = value < limit;
                desired_target = Some(if demand {
                    OPEN_TARGET_C
                } else {
                    match target {
                        Some(value) => closed_target(value),
                        None => MIN_CLOSED_TARGET_C,
                    }
                });
            }
            None => {
                desired_target = None;
                demand = false;
            }
        }
    }

    // Lot 4 exercise: while a sequence is active its target overrides the
    // normal/puits target. The valve-lock safety force below still wins (the
    // exercise aborts whenever the lock leaves `Normal`, so both are never
    // set on the same tick).
    if let Some(forced) = exercise_update.force_target {
        desired_target = Some(forced);
        demand = forced >= ANOMALY_MIN_TRV_SET_C;
    }

    if let Some(forced) = lock_update.force_target {
        desired_target = Some(forced);
        demand = forced >= ANOMALY_MIN_TRV_SET_C;
    }

    let large_delta = match (temperature, target) {
        (Some(temperature), Some(target)) => {
            temperature < target - LARGE_COLD_DELTA_C || temperature > target + LARGE_HOT_DELTA_C
        }
        _ => false,
    };
    // Suspicion alone is not a lock: ordinary anti-chatter still applies
    // until a locked/forced safety transition requires an immediate write.
    // `large_delta` never bypasses the anti-chatter while the puits heat dump
    // is active or just exited: during a heat dump the bedroom is guaranteed
    // to sit above its target, so the bypass would defeat the 20 min
    // anti-chatter on every puits write (incident 29/12 yoyo). Frost, lock,
    // aeration and forced writes always keep their bypass.
    let bypass = frost
        || locked
        || aeration_active
        || (large_delta && !puits_active && !emergency_exited)
        || lock_update.force_write
        || exercise_update.force_write;
    let reason = if lock_update.force_target.is_some() {
        "valve-lock safety"
    } else if exercise_update.force_target.is_some() || exercise_update.resume_normal {
        "weekly valve exercise"
    } else if frost {
        "frost protection"
    } else if aeration_active {
        "aeration"
    } else if puits_active {
        "puits heat dump"
    } else {
        "bedroom temperature demand"
    };
    let command = match desired_target {
        Some(desired) => make_target_command(
            snapshot,
            state,
            now_ms,
            desired,
            reason,
            frost,
            bypass,
            lock_update,
            exercise_update,
        ),
        None => None,
    };
    ControlDecision {
        desired_target,
        demand,
        command,
    }
}

fn normal_control(
    target: Option<f64>,
    temperature: Option<f64>,
    currently_open: bool,
    aeration_active: bool,
    frost: bool,
) -> (Option<f64>, bool) {
    if frost {
        return (Some(OPEN_TARGET_C), true);
    }
    if aeration_active {
        return (target.map(closed_target), false);
    }
    match (target, temperature) {
        (Some(target), Some(temperature)) => {
            let demand = demand_at_temperature(temperature, target, currently_open);
            let desired = if demand {
                OPEN_TARGET_C
            } else {
                closed_target(target)
            };
            (Some(desired), demand)
        }
        _ => (None, false),
    }
}

#[allow(clippy::too_many_arguments)]
fn make_target_command(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    now_ms: i64,
    desired: f64,
    reason: &str,
    frost: bool,
    bypass: bool,
    lock_update: &LockUpdate,
    exercise_update: &ExerciseUpdate,
) -> Option<Command> {
    if lock_update.suppress_target_write || exercise_update.suppress_target_write {
        return None;
    }
    // Mid-sequence exercise steps bypass every write gate (the 20 s / 60 s
    // steps must complete despite the 20-min anti-chatter); the sequence
    // start and the return-to-normal write keep the observed-target checks.
    let force_write = lock_update.force_write || exercise_update.force_write;
    // A normal write needs a trustworthy observed target.  Forced safety
    // writes and frost protection are the explicit exceptions: they must still
    // be able to protect the valve and the room when HA data is stale.
    if !force_write && !frost && snapshot.trv_temperature.finite().is_none() {
        return None;
    }
    if !force_write {
        if let Some(current) = current_target(snapshot, state) {
            if (current - desired).abs() <= TARGET_COMPARISON_EPSILON_C {
                return None;
            }
        }
        // The return-to-normal write (sequence completed or aborted)
        // bypasses only the anti-chatter left by the exercise's own writes.
        if !bypass && !exercise_update.resume_normal {
            if let Some(last) = last_set_ms(snapshot, state) {
                if now_ms < last || now_ms.saturating_sub(last) < ANTICHATTER_MS {
                    return None;
                }
            }
        }
    }
    let mut command = Command::new(
        ControlDomain::Trv,
        CommandAction::SetTrvTarget(desired),
        reason,
    )
    .with_confirmation(Confirmation::TrvTarget(desired));
    if frost {
        command = command.with_frost_bypass();
    }
    Some(command)
}

/// Window detection is explicitly disabled when HA reports it enabled.  No
/// command in this module enables HVAC heat; the TRV is an actuator only.
fn window_detection_command(snapshot: &WorldSnapshot) -> Option<Command> {
    match snapshot.window_detection.valid().copied() {
        Some(true) => Some(Command::new(
            ControlDomain::Trv,
            CommandAction::SetWindowDetectionOff,
            "keep window detection off",
        )),
        Some(false) | None => None,
    }
}

/// Observed position of `select.thermostat1_sensor`. Any reading that is not
/// a case-insensitive `internal`/`external` (including `Unknown`,
/// `Unavailable`, `ParseError` or an unexpected option string) is
/// `Unknown`: no blind write is ever derived from it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ObservedTrvSensor {
    Internal,
    External,
    Unknown,
}

fn observed_trv_sensor(snapshot: &WorldSnapshot) -> ObservedTrvSensor {
    match snapshot.trv_sensor.valid() {
        Some(value) if value.eq_ignore_ascii_case("external") => ObservedTrvSensor::External,
        Some(value) if value.eq_ignore_ascii_case("internal") => ObservedTrvSensor::Internal,
        _ => ObservedTrvSensor::Unknown,
    }
}

/// Set `slot` to `now_ms` when unset, and reset it on a backward clock step
/// (`now_ms < stored`) so every elapsed-time computation stays saturating
/// and never underflows or panics.
fn track_since(slot: &mut Option<i64>, now_ms: i64) {
    match *slot {
        None => *slot = Some(now_ms),
        Some(stored) if now_ms < stored => *slot = Some(now_ms),
        Some(_) => {}
    }
}

/// Continuous elapsed time since `since`, saturating at zero.
fn continuous_ms(since: Option<i64>, now_ms: i64) -> Option<i64> {
    since.map(|stored| now_ms.saturating_sub(stored).max(0))
}

/// Anti-chatter cooldown between two `select` writes, both directions. A
/// backward clock step blocks the write (conservative): no select write
/// while the clock is inconsistent.
fn select_write_cooldown_elapsed(last_write_ms: Option<i64>, now_ms: i64) -> bool {
    match last_write_ms {
        None => true,
        Some(last) => now_ms >= last && now_ms.saturating_sub(last) >= SELECT_WRITE_COOLDOWN_MS,
    }
}

/// 24 h alert anti-spam with the same semantics as `mold::cooldown_elapsed`:
/// a backward clock step (`now_ms < last`) counts as elapsed, so an NTP
/// correction never silences the alert forever.
fn alert_cooldown_elapsed(last_alert_ms: Option<i64>, now_ms: i64) -> bool {
    last_alert_ms.is_none_or(|last| {
        now_ms
            .checked_sub(last)
            .is_none_or(|elapsed| !(0..FALLBACK_ALERT_COOLDOWN_MS).contains(&elapsed))
    })
}

/// TRV external-sensor manager (Lot 1). Only called when
/// `config.trv_force_external` is on.
///
/// Each pass first refreshes the bedroom validity trackers, then derives the
/// wanted select position from the *observed* select (the source of truth)
/// and the trackers:
///
/// * **Fallback**: bedroom invalid continuously >= 30 min while the select
///   is observed `external` -> propose `SetTrvSensor(Internal)` and the
///   `trv_sensor_fallback_internal` Warning alert (24 h anti-spam recorded
///   at proposal time, so shadow mode cannot spam).
/// * **Priming then switch**: select observed `internal` and bedroom valid
///   continuously >= 10 min -> once the observed external input carries our
///   value (`|v - round(bedroom)| < 1 °C`), propose
///   `SetTrvSensor(External)`. Recovery from a fallback uses this same path.
/// * At least 30 min between two select writes, both directions.
/// * Observed select `Unknown`: no select command, trackers still updated.
///
/// `fallback_active` is set/cleared at proposal time as a diagnostic flag
/// only; a manual flip back to `internal` by the user while the bedroom is
/// healthy is re-corrected by this same Priming -> External path once the
/// 30 min select cooldown has elapsed.
fn trv_sensor_manager(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    commands: &mut Vec<Command>,
    alerts: &mut Vec<Alert>,
) {
    let bedroom_valid = snapshot.bedroom_temperature.finite().is_some();
    {
        let mgr = &mut state.trv_sensor_mgr;
        if bedroom_valid {
            mgr.bedroom_invalid_since_ms = None;
            track_since(&mut mgr.bedroom_valid_since_ms, now_ms);
        } else {
            mgr.bedroom_valid_since_ms = None;
            track_since(&mut mgr.bedroom_invalid_since_ms, now_ms);
        }
    }
    let (valid_since_ms, invalid_since_ms, last_select_write_ms, last_fallback_alert_ms) = {
        let mgr = &state.trv_sensor_mgr;
        (
            mgr.bedroom_valid_since_ms,
            mgr.bedroom_invalid_since_ms,
            mgr.last_select_write_ms,
            mgr.last_fallback_alert_ms,
        )
    };
    let cooldown_ok = select_write_cooldown_elapsed(last_select_write_ms, now_ms);
    match observed_trv_sensor(snapshot) {
        ObservedTrvSensor::External => {
            let lost = continuous_ms(invalid_since_ms, now_ms)
                .is_some_and(|ms| ms >= SENSOR_LOSS_FALLBACK_MS);
            if lost && cooldown_ok {
                state.trv_sensor_mgr.fallback_active = true;
                commands.push(
                    Command::new(
                        ControlDomain::Trv,
                        CommandAction::SetTrvSensor(TrvSensor::Internal),
                        "bedroom sensor lost; fall back to the internal TRV sensor",
                    )
                    .with_confirmation(Confirmation::TrvSensor(TrvSensor::Internal)),
                );
                if alert_cooldown_elapsed(last_fallback_alert_ms, now_ms) {
                    state.trv_sensor_mgr.last_fallback_alert_ms = Some(now_ms);
                    alerts.push(Alert::new(
                        "trv_sensor_fallback_internal",
                        Severity::Warning,
                        "TRV sensor fallback to internal",
                        "Bedroom sensor (thermo_1) has been invalid for at least 30 minutes; \
                         the TRV temperature sensor select was switched back to internal",
                    ));
                }
            }
        }
        ObservedTrvSensor::Internal => {
            let recovered =
                continuous_ms(valid_since_ms, now_ms).is_some_and(|ms| ms >= SENSOR_RECOVERY_MS);
            if recovered && cooldown_ok {
                let input_matches = match (
                    snapshot.bedroom_temperature.finite(),
                    snapshot.trv_external_input.finite(),
                ) {
                    (Some(bedroom), Some(observed)) => {
                        (observed - bedroom.round()).abs() < EXTERNAL_INPUT_MATCH_C
                    }
                    _ => false,
                };
                if input_matches {
                    state.trv_sensor_mgr.fallback_active = false;
                    commands.push(
                        Command::new(
                            ControlDomain::Trv,
                            CommandAction::SetTrvSensor(TrvSensor::External),
                            "bedroom sensor healthy; switch TRV to the external sensor",
                        )
                        .with_confirmation(Confirmation::TrvSensor(TrvSensor::External)),
                    );
                }
            }
        }
        ObservedTrvSensor::Unknown => {}
    }
}

/// External temperature value command (Lot 1 decision table).
///
/// The observed `number.thermostat1_external_temperature_input` takes
/// precedence over the persisted `trv_last_external_value`, which remains
/// only a diagnostic mirror (updated by `confirm` / `observe_ha_transitions`)
/// and is never used as a hysteresis reference anymore:
///
/// | observed input | write? |
/// | --- | --- |
/// | `Unavailable`, `ParseError`, non-finite `Valid` | no (conservative) |
/// | `Unknown` / `NullAttribute` | yes (15 min cooldown); fixes the "we believe we wrote 18" regression |
/// | `Valid(v)` | yes only if `round(T) != round(v)` and `\|T − v\| >= 0.7 °C` |
/// | `Valid(v)` + refresh due | yes even when unchanged |
///
/// Refresh due = `external_refresh_min > 0` AND select observed `external`
/// AND bedroom valid AND `now − last_external_sync_ms >= refresh_min` (or
/// never synced). The 15 min cooldown still applies to refresh writes, so a
/// `refresh_min` below 15 is effectively 15.
///
/// Select precondition: the value is written when the select is observed
/// `external` (as before), or during the Priming phase — `force_external`
/// on, select observed `internal` and bedroom valid continuously for at
/// least 10 min. The `fallback_active` guard is subsumed: "bedroom valid
/// continuously for at least 10 min" *is* the recovery criterion. An
/// observed select that is `Unknown` never authorizes a write (no blind
/// writes), and with `force_external` off a non-`external` select never
/// authorizes one (unchanged behaviour). Never write when the bedroom
/// temperature is not finite.
fn external_temperature_command(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    now_ms: i64,
    config: &TrvRuntimeConfig,
) -> Option<Command> {
    let temperature = snapshot.bedroom_temperature.finite()?;
    let rounded = temperature.round();
    if !rounded.is_finite() {
        return None;
    }
    let value = rounded.clamp(EXTERNAL_MIN_C as f64, EXTERNAL_MAX_C as f64) as i64;

    let select = observed_trv_sensor(snapshot);
    let priming = config.force_external
        && select == ObservedTrvSensor::Internal
        && continuous_ms(state.trv_sensor_mgr.bedroom_valid_since_ms, now_ms)
            .is_some_and(|ms| ms >= SENSOR_RECOVERY_MS);
    let allowed = match select {
        ObservedTrvSensor::External => true,
        ObservedTrvSensor::Internal => priming,
        ObservedTrvSensor::Unknown => false,
    };
    if !allowed {
        return None;
    }

    // 15 min cooldown between two value writes, refresh writes included.
    if let Some(last_sync) = state.trv_last_external_sync_ms {
        if now_ms < last_sync || now_ms.saturating_sub(last_sync) < EXTERNAL_COOLDOWN_MS {
            return None;
        }
    }

    let refresh_due = config.external_refresh_min > 0
        && select == ObservedTrvSensor::External
        && match state.trv_last_external_sync_ms {
            None => true,
            Some(last_sync) => {
                now_ms >= last_sync
                    && now_ms.saturating_sub(last_sync)
                        >= i64::from(config.external_refresh_min) * 60_000
            }
        };

    let reason = match &snapshot.trv_external_input {
        SensorReading::Unavailable | SensorReading::ParseError(_) => return None,
        SensorReading::Valid(observed) if !observed.is_finite() => return None,
        SensorReading::Unknown | SensorReading::NullAttribute => {
            // The entity carries no value: the persisted "last written"
            // value must not be trusted (regression: we believed we had
            // written 18 while HA showed nothing). Write unconditionally,
            // subject to the cooldown above.
            if select == ObservedTrvSensor::External {
                "external bedroom sensor selected"
            } else {
                "prime external sensor value before select switch"
            }
        }
        SensorReading::Valid(observed) => {
            let observed = *observed;
            if refresh_due {
                "periodic external sensor refresh"
            } else {
                // The observed input is the hysteresis reference.
                let changed = rounded != observed.round()
                    && (temperature - observed).abs() >= EXTERNAL_HYSTERESIS_C;
                if !changed {
                    return None;
                }
                if select == ObservedTrvSensor::External {
                    "external bedroom sensor selected"
                } else {
                    "prime external sensor value before select switch"
                }
            }
        }
    };
    Some(
        Command::new(
            ControlDomain::Trv,
            CommandAction::SetExternalTemperature(value),
            reason,
        )
        .with_confirmation(Confirmation::ExternalTemperature(value)),
    )
}

fn mirror_lock_command(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    update: &LockUpdate,
) -> Option<Command> {
    let locked = matches!(&state.valve_lock, ValveLockState::Locked { .. });
    let observed = snapshot.security_valve_locked.valid().copied();
    let changed = update.newly_locked || update.mirror_rearmed;
    // Mirror every observed mismatch, including a stale `true` left by a
    // restart.  With no observation, only a real transition justifies a write.
    let needs_mirror = match observed {
        Some(value) => value != locked,
        None => changed || locked,
    };
    if !needs_mirror {
        return None;
    }
    Some(Command::new(
        ControlDomain::Mirror,
        CommandAction::SetHelper {
            entity_id: LOCK_MIRROR_ENTITY_ID.to_owned(),
            value: HelperValue::Bool(locked),
        },
        "mirror bedroom valve lock state",
    ))
}

fn alert_due(last_alert_ms: Option<i64>, now_ms: i64) -> bool {
    match last_alert_ms {
        Some(last) => now_ms >= last && now_ms.saturating_sub(last) >= ALERT_REPEAT_MS,
        None => true,
    }
}

fn low_voltage_alert(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> Option<Alert> {
    let voltage = snapshot.trv_voltage.finite()?;
    if voltage >= LOW_VOLTAGE_MV {
        state.last_low_voltage_alert_ms = None;
        return None;
    }
    // One notification per continuous low-voltage episode.  A valid recovery
    // clears the marker above, allowing a later episode to notify again.
    if state.last_low_voltage_alert_ms.is_some() {
        return None;
    }
    state.last_low_voltage_alert_ms = Some(now_ms);
    Some(Alert::new(
        "trv_low_voltage",
        Severity::Warning,
        "TRV low voltage",
        format!("TRV voltage is {voltage} mV; below {LOW_VOLTAGE_MV} mV"),
    ))
}

fn calibration_alert(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> Option<Alert> {
    match snapshot.trv_calibrated.valid().copied() {
        Some(true) => {
            state.calibration_loss_since_ms = None;
            state.last_calibration_alert_ms = None;
            None
        }
        Some(false) => {
            let since = match state.calibration_loss_since_ms {
                Some(since) => since,
                None => {
                    state.calibration_loss_since_ms = Some(now_ms);
                    now_ms
                }
            };
            if now_ms < since || now_ms.saturating_sub(since) < CALIBRATION_DELAY_MS {
                return None;
            }
            if state.last_calibration_alert_ms.is_some() {
                return None;
            }
            state.last_calibration_alert_ms = Some(now_ms);
            Some(Alert::new(
                "trv_calibration",
                Severity::Warning,
                "TRV calibration lost",
                "TRV calibration has been off for at least 15 minutes",
            ))
        }
        None => None,
    }
}

fn valve_alarm_alert(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> Option<Alert> {
    match snapshot.trv_valve_alarm.valid().copied() {
        Some(true) => {
            if state.last_valve_alarm_alert_ms.is_some() {
                return None;
            }
            state.last_valve_alarm_alert_ms = Some(now_ms);
            Some(Alert::new(
                "trv_valve_alarm",
                Severity::Critical,
                "TRV valve alarm",
                "The bedroom radiator valve reports an alarm",
            ))
        }
        Some(false) => {
            state.last_valve_alarm_alert_ms = None;
            None
        }
        None => None,
    }
}

fn collect_alerts(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    update: &LockUpdate,
    alerts: &mut Vec<Alert>,
) {
    if let Some(alert) = low_voltage_alert(snapshot, state, now_ms) {
        alerts.push(alert);
    }
    if let Some(alert) = calibration_alert(snapshot, state, now_ms) {
        alerts.push(alert);
    }
    if let Some(alert) = valve_alarm_alert(snapshot, state, now_ms) {
        alerts.push(alert);
    }
    if update.newly_locked {
        alerts.push(Alert::new(
            "trv_valve_locked",
            Severity::Critical,
            "Bedroom TRV locked",
            "Effective hot-boiler and burner anomaly reached 70 minutes; bedroom demand is cut",
        ));
    }
    if update.return_reminder
        && !update.rearmed
        && alert_due(state.last_return_lock_reminder_ms, now_ms)
    {
        state.last_return_lock_reminder_ms = Some(now_ms);
        alerts.push(Alert::new(
            "trv_return_lock_reminder",
            Severity::Warning,
            "Bedroom TRV remains locked",
            "The house has returned, but the valve lock still requires a valid rearm",
        ));
    }

    // A 10:00 reminder is limited to an existing attention condition, so a
    // healthy valve does not generate a daily notification.  The persistent
    // reminder timestamp deduplicates by Paris calendar date, including DST
    // days with 23 or 25 elapsed hours, and prevents 10:00 spam.
    let attention = matches!(&state.valve_lock, ValveLockState::Locked { .. })
        || snapshot.trv_calibrated.valid().copied() == Some(false)
        || snapshot.trv_valve_alarm.valid().copied() == Some(true)
        || match snapshot.trv_voltage.finite() {
            Some(value) => value < LOW_VOLTAGE_MV,
            None => false,
        };
    let at_ten = match paris_minutes(now_ms) {
        Some(minutes) => minutes == 10 * 60,
        None => false,
    };
    if attention && at_ten && morning_reminder_due(state.last_return_lock_reminder_ms, now_ms) {
        state.last_return_lock_reminder_ms = Some(now_ms);
        alerts.push(Alert::new(
            "trv_morning_reminder",
            Severity::Info,
            "TRV attention reminder",
            "Check the bedroom TRV attention condition",
        ));
    }
}

fn lock_state_name(state: &ValveLockState) -> &'static str {
    match state {
        ValveLockState::Normal => "normal",
        ValveLockState::Suspecting { .. } => "suspecting",
        ValveLockState::AutoRecovering { .. } => "auto_recovering",
        ValveLockState::Locked { .. } => "locked",
    }
}

fn state_sensors(
    desired_target: &Option<f64>,
    anomaly_active: bool,
    state: &EngineState,
    locked: bool,
) -> Vec<SensorValue> {
    let target = match desired_target {
        Some(value) if value.is_finite() => value.to_string(),
        Some(_) | None => "unavailable".to_owned(),
    };
    let lock_state = lock_state_name(&state.valve_lock);
    let accumulated_hot_ms = state.valve_lock.accumulated_hot_ms();
    // These are the canonical legacy IDs. Target and state-machine diagnostics
    // travel as attributes instead of creating parallel, non-contract entities.
    vec![
        SensorValue::new(
            "binary_sensor.vanne_chambre_anomalie_debit",
            if anomaly_active { "on" } else { "off" },
        )
        .with_attribute("desired_target_c", target.clone())
        .with_attribute("lock_state", lock_state)
        .with_attribute("accumulated_hot_ms", accumulated_hot_ms),
        SensorValue::new(
            "binary_sensor.securite_vanne_chambre_bloquee",
            if locked { "on" } else { "off" },
        )
        .with_attribute("desired_target_c", target)
        .with_attribute("lock_state", lock_state)
        .with_attribute("accumulated_hot_ms", accumulated_hot_ms),
    ]
}

#[cfg(test)]
mod tests {
    use super::{
        evaluate, evaluate_with_config, evaluate_with_puits_normal, state_sensors, TrvDecision,
        TrvSensorManagerState, MINUTE_MS,
    };
    use crate::domain::model::{DomainConfig, EngineState, WorldSnapshot};
    use crate::domain::types::{
        Command, CommandAction, Confirmation, ControlDomain, DomainEvent, SensorReading, Severity,
        TrvSensor, ValveLockState, VicareMode,
    };
    use chrono::TimeZone;

    const NOW: i64 = 1_700_000_000_000;

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn trv_config(force_external: bool, refresh_min: u32) -> DomainConfig {
        DomainConfig {
            trv_force_external: force_external,
            trv_external_refresh_min: refresh_min,
            ..DomainConfig::default()
        }
    }

    fn snapshot() -> WorldSnapshot {
        let mut snapshot = WorldSnapshot::default();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.bedroom_temperature = valid(18.0);
        snapshot.trv_temperature = valid(16.0);
        snapshot.trv_current_temperature = valid(18.0);
        snapshot.trv_sensor = valid("internal".to_owned());
        snapshot.trv_external_input = valid(0.0);
        snapshot.trv_voltage = valid(3_000.0);
        snapshot.trv_battery = valid(100.0);
        snapshot.trv_calibrated = valid(true);
        snapshot.trv_valve_alarm = valid(false);
        snapshot.trv_hvac_state = valid("off".to_owned());
        snapshot.window_detection = valid(false);
        snapshot.boiler_temperature = valid(20.0);
        snapshot.burner = valid(false);
        snapshot.circulation_pump = valid(false);
        snapshot.dhw_charging = valid(false);
        snapshot.frost_protection = valid(false);
        snapshot.zone_home = valid(1);
        snapshot.absence_forced = valid(false);
        snapshot.security_valve_locked = valid(false);
        snapshot
    }

    fn run(snapshot: &WorldSnapshot, state: &mut EngineState, now_ms: i64) -> TrvDecision {
        evaluate(
            snapshot,
            state,
            now_ms,
            Some(18.0),
            Some(false),
            false,
            0,
            &[],
        )
    }

    fn run_with_config(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        now_ms: i64,
        config: &DomainConfig,
    ) -> TrvDecision {
        evaluate_with_config(
            snapshot,
            state,
            now_ms,
            Some(18.0),
            Some(false),
            false,
            0,
            &[],
            config,
        )
    }

    fn paris_ms_on(year: i32, month: u32, day: u32, hour: u32, minute: u32) -> i64 {
        match chrono_tz::Europe::Paris
            .with_ymd_and_hms(year, month, day, hour, minute, 0)
            .single()
        {
            Some(value) => value.timestamp_millis(),
            None => panic!("test timestamp must exist"),
        }
    }

    fn paris_ms(hour: u32, minute: u32) -> i64 {
        paris_ms_on(2026, 1, 15, hour, minute)
    }

    fn has_target(decision: &TrvDecision, expected: f64) -> bool {
        decision
            .commands
            .iter()
            .any(|command| match &command.action {
                CommandAction::SetTrvTarget(value) => (*value - expected).abs() < 0.001,
                CommandAction::SetVicareMode(_)
                | CommandAction::SetVicareHeatingTarget(_)
                | CommandAction::SetDhwTarget(_)
                | CommandAction::SetCurveShift(_)
                | CommandAction::SetCurveSlope(_)
                | CommandAction::SetTrvHvacHeat
                | CommandAction::SetWindowDetectionOff
                | CommandAction::SetExternalTemperature(_)
                | CommandAction::SetTrvSensor(_)
                | CommandAction::SetHelper { .. }
                | CommandAction::StartTimer { .. }
                | CommandAction::CancelTimer { .. }
                | CommandAction::Heartbeat => false,
            })
    }

    fn external_command(decision: &TrvDecision) -> Option<&Command> {
        decision
            .commands
            .iter()
            .find(|command| matches!(&command.action, CommandAction::SetExternalTemperature(_)))
    }

    fn select_commands(decision: &TrvDecision) -> Vec<&Command> {
        decision
            .commands
            .iter()
            .filter(|command| matches!(&command.action, CommandAction::SetTrvSensor(_)))
            .collect()
    }

    fn anomaly_snapshot() -> WorldSnapshot {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(16.0);
        snapshot.trv_temperature = valid(25.0);
        snapshot.trv_current_temperature = valid(17.0);
        snapshot.boiler_temperature = valid(40.0);
        snapshot.burner = valid(true);
        snapshot.circulation_pump = valid(true);
        snapshot.dhw_charging = valid(false);
        snapshot
    }

    fn evaluate_anomaly(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        now_ms: i64,
        events: &[DomainEvent],
    ) -> TrvDecision {
        evaluate(
            snapshot,
            state,
            now_ms,
            Some(20.0),
            Some(true),
            false,
            0,
            events,
        )
    }

    #[test]
    fn demand_hysteresis_uses_narrow_open_and_wide_closed_thresholds() {
        let mut closed_snapshot = snapshot();
        closed_snapshot.bedroom_temperature = valid(17.8);
        closed_snapshot.trv_temperature = valid(16.0);
        let mut closed_state = EngineState::default();
        let closed = run(&closed_snapshot, &mut closed_state, NOW);
        assert_eq!(closed.desired_target, Some(16.0));
        assert!(!closed_state.trv_open_demand);

        let mut open_snapshot = closed_snapshot.clone();
        open_snapshot.trv_temperature = valid(25.0);
        let mut open_state = EngineState::default();
        open_state.trv_open_demand = true;
        let open = run(&open_snapshot, &mut open_state, NOW);
        assert_eq!(open.desired_target, Some(25.0));
        assert!(open_state.trv_open_demand);
    }

    #[test]
    fn persistent_demand_state_controls_open_closed_hysteresis() {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(17.8);
        snapshot.trv_temperature = valid(16.0);
        let mut state = EngineState::default();
        state.trv_open_demand = true;
        let decision = run(&snapshot, &mut state, NOW);
        assert_eq!(decision.desired_target, Some(25.0));
    }

    #[test]
    fn closed_target_is_clamped_to_twelve_degrees() {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(9.7);
        snapshot.trv_temperature = valid(12.0);
        let mut state = EngineState::default();
        let decision = evaluate(
            &snapshot,
            &mut state,
            NOW,
            Some(10.0),
            Some(false),
            false,
            0,
            &[],
        );
        assert_eq!(decision.desired_target, Some(12.0));
    }

    #[test]
    fn external_temperature_requires_hysteresis_and_cooldown() {
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.bedroom_temperature = valid(18.8);
        // Lot 1: the OBSERVED external input is now the hysteresis reference
        // (it takes precedence over the persisted `trv_last_external_value`).
        // The setup models "HA shows the value 18 we previously wrote", so the
        // observed input must read 18 — the default snapshot helper's 0.0
        // would legitimately make every temperature look changed.
        snapshot.trv_external_input = valid(18.0);
        let mut state = EngineState::default();
        state.trv_last_external_value = Some(18);
        state.trv_last_external_sync_ms = Some(NOW - 900_000);
        let decision = run(&snapshot, &mut state, NOW);
        let command = match external_command(&decision) {
            Some(command) => command,
            None => panic!("expected an external-temperature command"),
        };
        match &command.action {
            CommandAction::SetExternalTemperature(value) => assert_eq!(*value, 19),
            _ => panic!("unexpected command action"),
        }
        match &command.confirmation {
            Some(Confirmation::ExternalTemperature(value)) => assert_eq!(*value, 19),
            _ => panic!("external write must carry a confirmation"),
        }
        assert_eq!(state.trv_last_external_value, Some(18));
        assert_eq!(state.trv_last_external_sync_ms, Some(NOW - 900_000));
        state.confirm(command, NOW);
        assert_eq!(state.trv_last_external_value, Some(19));
        assert_eq!(state.trv_last_external_sync_ms, Some(NOW));

        let mut hysteresis_state = EngineState::default();
        hysteresis_state.trv_last_external_value = Some(18);
        hysteresis_state.trv_last_external_sync_ms = Some(NOW - 900_000);
        snapshot.bedroom_temperature = valid(18.6);
        let hysteresis = run(&snapshot, &mut hysteresis_state, NOW);
        assert!(external_command(&hysteresis).is_none());

        let mut cooldown_state = EngineState::default();
        cooldown_state.trv_last_external_value = Some(18);
        cooldown_state.trv_last_external_sync_ms = Some(NOW - 899_000);
        snapshot.bedroom_temperature = valid(19.0);
        let cooldown = run(&snapshot, &mut cooldown_state, NOW);
        assert!(external_command(&cooldown).is_none());
    }

    #[test]
    fn puits_normal_is_opt_in_and_emergency_is_time_and_presence_gated() {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(18.0);
        let mut state = EngineState::default();
        let normal_default = evaluate(
            &snapshot,
            &mut state,
            paris_ms(12, 0),
            Some(18.0),
            Some(true),
            false,
            0,
            &[],
        );
        assert_eq!(normal_default.desired_target, Some(16.0));

        let mut enabled_state = EngineState::default();
        let normal_enabled = evaluate_with_puits_normal(
            &snapshot,
            &mut enabled_state,
            paris_ms(12, 0),
            Some(18.0),
            Some(true),
            false,
            0,
            &[],
            true,
        );
        assert_eq!(normal_enabled.desired_target, Some(25.0));

        let mut emergency_state = EngineState::default();
        let emergency = evaluate(
            &snapshot,
            &mut emergency_state,
            paris_ms(12, 0),
            Some(18.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert_eq!(emergency.desired_target, Some(25.0));

        let mut away_state = EngineState::default();
        snapshot.zone_home = valid(0);
        let away = evaluate(
            &snapshot,
            &mut away_state,
            paris_ms(12, 0),
            Some(18.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert_eq!(away.desired_target, Some(16.0));
    }

    #[test]
    fn puits_emergency_window_is_start_inclusive_and_end_exclusive() {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(18.0);
        for (hour, minute, expected) in
            [(7, 59, 16.0), (8, 0, 25.0), (21, 29, 25.0), (21, 30, 16.0)]
        {
            let mut state = EngineState::default();
            let decision = evaluate(
                &snapshot,
                &mut state,
                paris_ms(hour, minute),
                Some(18.0),
                Some(true),
                false,
                5,
                &[],
            );
            assert_eq!(
                decision.desired_target,
                Some(expected),
                "at {hour:02}:{minute:02}"
            );
        }
    }

    /// Fixed puits limits (incident 30/12: the dynamic target + 1.5 °C cap
    /// was reverted), pinned in hardcoded literals (never via the constants
    /// themselves, so mutating a constant moves only one side): the heat dump
    /// uses 19.0/18.5 °C whatever the bedroom target.
    #[test]
    fn puits_limits_are_fixed_at_19_0_and_18_5_regardless_of_target() {
        // Valve closed: reopens only below the fixed closed limit 18.5 °C —
        // at exactly 18.5 °C it stays closed, for any target.
        for (target, closed) in [(16.0_f64, 14.0_f64), (18.0, 16.0)] {
            let mut snap = snapshot();
            snap.bedroom_temperature = valid(18.5);
            let mut state = EngineState::default();
            let at_limit = evaluate(
                &snap,
                &mut state,
                paris_ms(12, 0),
                Some(target),
                Some(true),
                false,
                5,
                &[],
            );
            assert_eq!(at_limit.desired_target, Some(closed), "target {target}");
            assert!(!state.trv_open_demand, "target {target}");

            snap.bedroom_temperature = valid(18.4);
            let mut state = EngineState::default();
            let below = evaluate(
                &snap,
                &mut state,
                paris_ms(12, 0),
                Some(target),
                Some(true),
                false,
                5,
                &[],
            );
            assert_eq!(below.desired_target, Some(25.0), "target {target}");
            assert!(state.trv_open_demand, "target {target}");
        }
        // Valve open: closes only at or above the fixed open limit 19.0 °C —
        // at exactly 19.0 °C it closes, below it stays open.
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(19.0);
        let mut state = EngineState {
            trv_open_demand: true,
            ..EngineState::default()
        };
        let at_limit = evaluate(
            &snap,
            &mut state,
            paris_ms(12, 0),
            Some(16.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert_eq!(at_limit.desired_target, Some(14.0));
        assert!(!state.trv_open_demand);

        snap.bedroom_temperature = valid(18.9);
        let mut state = EngineState {
            trv_open_demand: true,
            ..EngineState::default()
        };
        let below = evaluate(
            &snap,
            &mut state,
            paris_ms(12, 0),
            Some(16.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert_eq!(below.desired_target, Some(25.0));
        assert!(state.trv_open_demand);
    }

    /// Emergency latch state machine, pinned in hardcoded literals: entry at
    /// exactly 5 starts, exit only at <= 3 starts after exactly 900_000 ms.
    #[test]
    fn puits_emergency_latch_hysteresis_and_hold_are_exact() {
        let mut state = EngineState::default();
        // Below the entry threshold: stays inactive, no timestamp.
        assert_eq!(
            super::update_puits_emergency(&mut state, 4, 1_000_000, true),
            (false, false)
        );
        assert!(!state.trv_puits_emergency_active);
        assert_eq!(state.trv_puits_emergency_since_ms, None);
        // Entry at exactly 5 starts.
        assert_eq!(
            super::update_puits_emergency(&mut state, 5, 1_000_000, true),
            (true, false)
        );
        assert!(state.trv_puits_emergency_active);
        assert_eq!(state.trv_puits_emergency_since_ms, Some(1_000_000));
        // 4 starts (the Dec 29 oscillation) never exits, even after the hold.
        assert_eq!(
            super::update_puits_emergency(&mut state, 4, 1_900_000, true),
            (true, false)
        );
        assert!(state.trv_puits_emergency_active);
        // 3 starts but hold short by 1 ms: stays active.
        assert_eq!(
            super::update_puits_emergency(&mut state, 3, 1_899_999, true),
            (true, false)
        );
        assert!(state.trv_puits_emergency_active);
        // 3 starts and hold exactly elapsed: clean exit, reported once.
        assert_eq!(
            super::update_puits_emergency(&mut state, 3, 1_900_000, true),
            (false, true)
        );
        assert!(!state.trv_puits_emergency_active);
        assert_eq!(state.trv_puits_emergency_since_ms, None);
        // Once exited, 4 starts does not re-enter (entry needs >= 5).
        assert_eq!(
            super::update_puits_emergency(&mut state, 4, 1_901_000, true),
            (false, false)
        );
        // Re-entry at 5 starts restarts the hold from the new timestamp.
        assert_eq!(
            super::update_puits_emergency(&mut state, 5, 2_000_000, true),
            (true, false)
        );
        assert_eq!(state.trv_puits_emergency_since_ms, Some(2_000_000));
    }

    /// The hold check is backward-clock safe: `now_ms < since` (or a missing
    /// timestamp) counts as elapsed so a clock jump cannot pin the emergency.
    #[test]
    fn puits_emergency_hold_is_backward_clock_safe() {
        let mut state = EngineState::default();
        assert_eq!(
            super::update_puits_emergency(&mut state, 5, 1_000_000, true),
            (true, false)
        );
        // Clock jumps back before `since`: hold counts as elapsed, so a low
        // start count exits instead of pinning the emergency forever.
        assert_eq!(
            super::update_puits_emergency(&mut state, 3, 500_000, true),
            (false, true)
        );
        assert!(!state.trv_puits_emergency_active);
        // Exactly at `since` the hold has just started (elapsed 0): no exit
        // even at a low start count — pins the strict `now_ms < since`.
        let mut state = EngineState {
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: Some(1_000_000),
            ..EngineState::default()
        };
        assert_eq!(
            super::update_puits_emergency(&mut state, 3, 1_000_000, true),
            (true, false)
        );
        assert!(state.trv_puits_emergency_active);
        // A missing `since` timestamp also counts as hold elapsed.
        let mut state = EngineState {
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: None,
            ..EngineState::default()
        };
        assert_eq!(
            super::update_puits_emergency(&mut state, 3, 500_000, true),
            (false, true)
        );
        // ...but a high start count still keeps the emergency active.
        let mut state = EngineState {
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: None,
            ..EngineState::default()
        };
        assert_eq!(
            super::update_puits_emergency(&mut state, 4, 500_000, true),
            (true, false)
        );
        assert!(state.trv_puits_emergency_active);
    }

    /// Any ineligibility clears the latch immediately and reports the exit
    /// (so the caller suppresses the `large_delta` bypass on that tick).
    #[test]
    fn puits_emergency_clears_immediately_when_not_eligible() {
        let mut state = EngineState {
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: Some(1_000_000),
            ..EngineState::default()
        };
        assert_eq!(
            super::update_puits_emergency(&mut state, 5, 2_000_000, false),
            (false, true)
        );
        assert!(!state.trv_puits_emergency_active);
        assert_eq!(state.trv_puits_emergency_since_ms, None);
        // Ineligible while inactive: no-op, no exit reported, and no entry
        // even at 5 starts.
        let mut state = EngineState::default();
        assert_eq!(
            super::update_puits_emergency(&mut state, 5, 2_000_000, false),
            (false, false)
        );
        assert!(!state.trv_puits_emergency_active);
        assert_eq!(state.trv_puits_emergency_since_ms, None);
    }

    /// Exact Dec 29 08:43 → 09:05 UTC replay (incident: 5 bascules 14 ↔ 25 °C
    /// in 22 min): `starts_last_hour` oscillates 5 → 4 → 5 → 4 → 5 while the
    /// bedroom sits at 17.3 °C for a 16.0 °C target. The latch must stay
    /// engaged the whole time and no 14 ↔ 25 °C yoyo may occur.
    #[test]
    fn puits_emergency_replay_dec29_oscillating_starts_never_yoyos() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(17.3);
        snap.trv_temperature = valid(16.0);
        let mut state = EngineState::default();
        // (Paris time, starts_last_hour) — the exact incident oscillation.
        let ticks = [
            (paris_ms(8, 43), 5u64),
            (paris_ms(8, 44), 4),
            (paris_ms(8, 50), 5),
            (paris_ms(8, 51), 4),
            (paris_ms(8, 58), 5),
            (paris_ms(9, 5), 4),
        ];
        let mut writes = Vec::new();
        for (now_ms, starts) in ticks {
            let decision = evaluate(
                &snap,
                &mut state,
                now_ms,
                Some(16.0),
                Some(true),
                false,
                starts,
                &[],
            );
            assert!(
                state.trv_puits_emergency_active,
                "latch must hold at starts={starts}"
            );
            for command in &decision.commands {
                if let CommandAction::SetTrvTarget(value) = command.action {
                    writes.push(value);
                    // Simulate the executor confirmation + HA echo so the
                    // next tick observes the write (production loop).
                    state.trv_last_set_ms = Some(now_ms);
                    state.trv_last_target_c = Some(value);
                    snap.trv_temperature = valid(value);
                }
            }
        }
        // A single write on the first tick: bedroom 17.3 °C is below the
        // fixed closed limit 18.5 °C, so the heat dump opens to 25.0 °C.
        // Every later tick has already converged (17.3 °C stays below the
        // fixed open limit 19.0 °C, the valve held open by the latch) —
        // zero yoyo 14 ↔ 25, which the large_delta bypass alone used to
        // cause on every oscillation of the sliding start count.
        assert_eq!(writes, vec![25.0]);
        assert!(state.trv_open_demand);
    }

    /// Each puits gate closing on an active latch clears it on the very next
    /// tick: away, locked, aeration, and outside the [08:00, 21:30) window.
    #[test]
    fn puits_emergency_exits_immediately_when_gates_close() {
        let active_state = || EngineState {
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: Some(paris_ms(8, 0)),
            ..EngineState::default()
        };
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(18.0);

        // Away.
        let mut state = active_state();
        snap.zone_home = valid(0);
        evaluate(
            &snap,
            &mut state,
            paris_ms(12, 0),
            Some(16.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert!(!state.trv_puits_emergency_active, "away clears the latch");
        assert_eq!(state.trv_puits_emergency_since_ms, None);

        // Locked (physical security switch).
        let mut state = active_state();
        snap.zone_home = valid(1);
        snap.security_valve_locked = valid(true);
        evaluate(
            &snap,
            &mut state,
            paris_ms(12, 0),
            Some(16.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert!(!state.trv_puits_emergency_active, "lock clears the latch");
        assert_eq!(state.trv_puits_emergency_since_ms, None);

        // Aeration.
        let mut state = active_state();
        snap.security_valve_locked = valid(false);
        evaluate(
            &snap,
            &mut state,
            paris_ms(12, 0),
            Some(16.0),
            Some(true),
            true,
            5,
            &[],
        );
        assert!(
            !state.trv_puits_emergency_active,
            "aeration clears the latch"
        );
        assert_eq!(state.trv_puits_emergency_since_ms, None);

        // Outside the Paris window (21:30 is exclusive, 07:59 too early).
        for now_ms in [paris_ms(21, 30), paris_ms(7, 59)] {
            let mut state = active_state();
            evaluate(
                &snap,
                &mut state,
                now_ms,
                Some(16.0),
                Some(true),
                false,
                5,
                &[],
            );
            assert!(
                !state.trv_puits_emergency_active,
                "window exit clears the latch"
            );
            assert_eq!(state.trv_puits_emergency_since_ms, None);
        }
    }

    /// `large_delta` must not bypass the anti-chatter while the puits heat
    /// dump is active: during a dump the bedroom is guaranteed to sit above
    /// its target, so the bypass would defeat the 20 min anti-chatter on
    /// every puits write (incident 29/12). A start count of 4 keeps the
    /// latch engaged even after the 15 min hold.
    #[test]
    fn large_delta_does_not_bypass_antichatter_during_puits() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(19.5);
        snap.trv_temperature = valid(25.0);
        let mut state = EngineState {
            trv_open_demand: true,
            trv_last_set_ms: Some(paris_ms(8, 43)),
            trv_last_target_c: Some(25.0),
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: Some(paris_ms(8, 43)),
            ..EngineState::default()
        };
        // 08:48 — 5 min after the last write, starts=4: bedroom 19.5 °C is
        // above the fixed open limit 19.0 °C, so the puits wants to close
        // to 14.0 °C, but the large hot delta must NOT bypass the anti-chatter.
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(8, 48),
            Some(16.0),
            Some(true),
            false,
            4,
            &[],
        );
        assert_eq!(decision.desired_target, Some(14.0));
        assert!(
            !has_target(&decision, 14.0),
            "anti-chatter must hold during puits"
        );
        assert!(state.trv_puits_emergency_active);
        // 09:04 — 21 min after the last write and still starts=4 (past the
        // 15 min hold): the latch holds and the closing write goes through.
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(9, 4),
            Some(16.0),
            Some(true),
            false,
            4,
            &[],
        );
        assert!(state.trv_puits_emergency_active, "starts=4 never exits");
        assert!(has_target(&decision, 14.0));
    }

    /// On the emergency exit tick the return-to-normal write must respect the
    /// anti-chatter too (`emergency_exited` keeps `large_delta` suppressed),
    /// while normal control keeps its `large_delta` bypass afterwards.
    #[test]
    fn large_delta_stays_suppressed_on_the_puits_exit_tick() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(17.3);
        snap.trv_temperature = valid(25.0);
        let mut state = EngineState {
            trv_open_demand: true,
            trv_last_set_ms: Some(paris_ms(8, 30)),
            trv_last_target_c: Some(25.0),
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: Some(paris_ms(8, 30)),
            ..EngineState::default()
        };
        // 08:46 — 16 min hold elapsed, starts dropped to 3: the latch exits.
        // Normal control wants the closed target 14.0 °C (bedroom 17.3 > 16.0)
        // but the last write is only 16 min old: no immediate slam-back.
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(8, 46),
            Some(16.0),
            Some(true),
            false,
            3,
            &[],
        );
        assert!(!state.trv_puits_emergency_active, "latch exited");
        assert_eq!(state.trv_puits_emergency_since_ms, None);
        assert_eq!(decision.desired_target, Some(14.0));
        assert!(
            !has_target(&decision, 14.0),
            "exit tick must respect the anti-chatter"
        );
        // 08:47 — still inside the 20 min anti-chatter but now in normal
        // control: the large hot delta bypasses it again (pre-existing
        // behaviour outside puits), so the return write fires.
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(8, 47),
            Some(16.0),
            Some(true),
            false,
            3,
            &[],
        );
        assert!(has_target(&decision, 14.0));
    }

    /// Safety bypasses are preserved while the puits latch is engaged:
    /// frost, the physical lock switch and aeration always bypass the
    /// anti-chatter, even inside the 20 min window.
    #[test]
    fn frost_lock_and_aeration_keep_their_bypass_during_puits() {
        let active_state = || EngineState {
            trv_last_set_ms: Some(paris_ms(8, 43)),
            trv_last_target_c: Some(25.0),
            trv_puits_emergency_active: true,
            trv_puits_emergency_since_ms: Some(paris_ms(8, 43)),
            ..EngineState::default()
        };
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(18.0);
        snap.trv_temperature = valid(25.0);

        // Frost: opens to 25 °C immediately despite the recent 14.0 °C write.
        let mut state = active_state();
        state.trv_last_target_c = Some(14.0);
        snap.trv_temperature = valid(14.0);
        snap.frost_protection = valid(true);
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(8, 48),
            Some(16.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert!(has_target(&decision, 25.0), "frost bypasses during puits");

        // Physical lock switch: the latch clears (ineligible) and the write
        // still bypasses the anti-chatter via `locked` alone — the large hot
        // delta is suppressed on this exit tick, so only `locked` can explain
        // the write.
        let mut state = active_state();
        snap.frost_protection = valid(false);
        snap.trv_temperature = valid(25.0);
        snap.security_valve_locked = valid(true);
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(8, 48),
            Some(16.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert!(!state.trv_puits_emergency_active);
        assert!(has_target(&decision, 14.0), "locked bypasses during puits");

        // Aeration: same isolation — the latch clears and only
        // `aeration_active` keeps the bypass alive on the exit tick.
        let mut state = active_state();
        snap.security_valve_locked = valid(false);
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(8, 48),
            Some(16.0),
            Some(true),
            true,
            5,
            &[],
        );
        assert!(!state.trv_puits_emergency_active);
        assert!(
            has_target(&decision, 14.0),
            "aeration bypasses during puits"
        );
    }

    #[test]
    fn hot_time_recovers_without_blocking_and_ignores_early_rearm() {
        let snapshot = anomaly_snapshot();
        let mut state = EngineState::default();
        let started = evaluate_anomaly(&snapshot, &mut state, NOW, &[]);
        assert!(started.anomaly_active);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 0),
            _ => panic!("anomaly should enter Suspecting"),
        }

        let recovery_time = NOW + 35 * MINUTE_MS;
        let recovery = evaluate_anomaly(&snapshot, &mut state, recovery_time, &[]);
        assert!(has_target(&recovery, 5.0));
        let resume_at = match &state.valve_lock {
            ValveLockState::AutoRecovering { resume_at_ms, .. } => *resume_at_ms,
            _ => panic!("35 effective hot minutes should enter AutoRecovering"),
        };
        assert_eq!(resume_at, recovery_time + 20_000);

        let early = evaluate_anomaly(
            &snapshot,
            &mut state,
            recovery_time + 19_000,
            &[DomainEvent::RearmTrvLock],
        );
        assert!(!has_target(&early, 25.0));
        assert!(matches!(
            &state.valve_lock,
            ValveLockState::AutoRecovering { .. }
        ));

        let resumed = evaluate_anomaly(&snapshot, &mut state, resume_at, &[]);
        assert!(has_target(&resumed, 25.0));
        assert!(matches!(
            &state.valve_lock,
            ValveLockState::Suspecting { .. }
        ));
    }

    #[test]
    fn continuous_cold_for_fifteen_minutes_resets_effective_hot_time() {
        let mut snapshot = anomaly_snapshot();
        let mut state = EngineState::default();
        evaluate_anomaly(&snapshot, &mut state, NOW, &[]);
        evaluate_anomaly(&snapshot, &mut state, NOW + 10 * MINUTE_MS, &[]);

        snapshot.boiler_temperature = valid(20.0);
        snapshot.burner = valid(false);
        evaluate_anomaly(&snapshot, &mut state, NOW + 11 * MINUTE_MS, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 10 * MINUTE_MS),
            _ => panic!("short cold pause must retain Suspecting"),
        }

        evaluate_anomaly(&snapshot, &mut state, NOW + 25 * MINUTE_MS, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 0),
            _ => panic!("continuous cold should reset hot time without locking"),
        }
    }

    #[test]
    fn locked_state_cuts_demand_mirrors_without_vicare_cost_and_rearms_explicitly() {
        let snapshot = anomaly_snapshot();
        let mut state = EngineState::default();
        state.valve_lock = ValveLockState::Suspecting {
            anomaly_since_ms: NOW - 69 * MINUTE_MS,
            accumulated_hot_ms: 69 * MINUTE_MS,
            last_hot_boiler_ms: Some(NOW - MINUTE_MS),
            last_recovery_ms: Some(NOW - 2 * 60 * MINUTE_MS),
        };
        state.trv_last_eval_ms = Some(NOW - MINUTE_MS);
        let locked = evaluate_anomaly(&snapshot, &mut state, NOW, &[]);
        match &state.valve_lock {
            ValveLockState::Locked { reason, .. } => assert_eq!(
                reason,
                "70 minutes of effective hot-boiler and burner anomaly"
            ),
            _ => panic!("69 + 1 effective hot minutes should lock"),
        }
        assert!(!state.trv_open_demand);
        assert_eq!(locked.desired_target, Some(5.0));
        assert!(locked
            .alerts
            .iter()
            .any(|alert| alert.severity == crate::domain::types::Severity::Critical));
        assert!(locked.commands.iter().any(|command| {
            command.domain == ControlDomain::Mirror && command.vicare_cost() == 0
        }));
        assert!(locked.sensors.iter().any(|sensor| {
            sensor.entity_id == "binary_sensor.vanne_chambre_anomalie_debit" && sensor.value == "on"
        }));
        assert!(locked.sensors.iter().any(|sensor| {
            sensor.entity_id == "binary_sensor.securite_vanne_chambre_bloquee"
                && sensor.value == "on"
        }));
        assert!(!locked.sensors.iter().any(|sensor| {
            sensor.entity_id.starts_with("sensor.trv_")
                || sensor.entity_id == "binary_sensor.trv_anomaly_active"
        }));

        let rearmed = evaluate_anomaly(
            &snapshot,
            &mut state,
            NOW + MINUTE_MS,
            &[DomainEvent::RearmTrvLock],
        );
        assert!(matches!(&state.valve_lock, ValveLockState::Normal));
        assert!(!rearmed.anomaly_active);
        assert!(!rearmed
            .commands
            .iter()
            .any(|command| command.domain == ControlDomain::Mirror));
    }

    #[test]
    fn forced_absence_return_can_remind_without_a_zone_count() {
        let mut snapshot = snapshot();
        snapshot.zone_home = SensorReading::Unknown;
        snapshot.absence_forced = valid(false);
        snapshot.bedroom_temperature = valid(16.0);
        snapshot.trv_current_temperature = valid(17.0);
        snapshot.trv_battery = valid(20.0);
        snapshot.security_valve_locked = valid(true);
        let mut state = EngineState::default();
        state.absence_forced_since_ms = Some(NOW - 60 * MINUTE_MS);
        state.valve_lock = ValveLockState::Locked {
            locked_at_ms: NOW - 60 * MINUTE_MS,
            reason: "test lock".to_owned(),
        };
        let decision = run(&snapshot, &mut state, NOW);
        assert!(decision
            .alerts
            .iter()
            .any(|alert| alert.key.contains("return")));
        assert!(matches!(&state.valve_lock, ValveLockState::Locked { .. }));
    }

    #[test]
    fn normal_state_clears_a_stale_lock_mirror() {
        let mut snapshot = snapshot();
        snapshot.security_valve_locked = valid(true);
        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, NOW);
        assert!(decision.commands.iter().any(|command| {
            command.domain == ControlDomain::Mirror
                && command.vicare_cost() == 0
                && matches!(
                    &command.action,
                    CommandAction::SetHelper {
                        value: crate::domain::types::HelperValue::Bool(false),
                        ..
                    }
                )
        }));
    }

    #[test]
    fn morning_reminder_uses_the_paris_calendar_day_across_dst() {
        let mut snapshot = snapshot();
        snapshot.trv_voltage = valid(2_300.0);
        let mut state = EngineState::default();
        state.last_return_lock_reminder_ms = Some(paris_ms_on(2026, 3, 28, 10, 0));
        let decision = run(&snapshot, &mut state, paris_ms_on(2026, 3, 29, 10, 0));
        assert!(decision
            .alerts
            .iter()
            .any(|alert| alert.key == "trv_morning_reminder"));
    }

    #[test]
    fn low_voltage_and_valve_alarm_are_reported() {
        let mut snapshot = snapshot();
        snapshot.trv_voltage = valid(2_349.0);
        snapshot.trv_valve_alarm = valid(true);
        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, NOW);
        assert!(decision
            .alerts
            .iter()
            .any(|alert| alert.key.contains("voltage")));
        assert!(decision
            .alerts
            .iter()
            .any(|alert| alert.key.contains("valve")));
    }

    #[test]
    fn suspicion_alone_does_not_bypass_antichatter() {
        let mut snapshot = anomaly_snapshot();
        snapshot.bedroom_temperature = valid(19.3);
        snapshot.trv_temperature = valid(24.5);
        snapshot.trv_battery = valid(20.0);
        let mut state = EngineState::default();
        state.valve_lock = ValveLockState::Suspecting {
            anomaly_since_ms: NOW,
            accumulated_hot_ms: 0,
            last_hot_boiler_ms: Some(NOW),
            last_recovery_ms: None,
        };
        state.trv_last_eval_ms = Some(NOW);
        state.trv_last_set_ms = Some(NOW - 1_000);
        let decision = evaluate(
            &snapshot,
            &mut state,
            NOW,
            Some(20.0),
            Some(true),
            false,
            0,
            &[],
        );
        assert!(!has_target(&decision, 25.0));
    }

    #[test]
    fn clearing_suspicion_does_not_mirror_a_lock_that_never_existed() {
        let snapshot = snapshot();
        let mut state = EngineState::default();
        state.valve_lock = ValveLockState::Suspecting {
            anomaly_since_ms: NOW - MINUTE_MS,
            accumulated_hot_ms: 0,
            last_hot_boiler_ms: Some(NOW - MINUTE_MS),
            last_recovery_ms: None,
        };
        let decision = run(&snapshot, &mut state, NOW);
        assert!(!decision
            .commands
            .iter()
            .any(|command| command.domain == ControlDomain::Mirror));
    }

    #[test]
    fn missing_observed_target_suppresses_a_normal_write() {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(16.0);
        snapshot.trv_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, NOW);
        assert!(!decision
            .commands
            .iter()
            .any(|command| { matches!(&command.action, CommandAction::SetTrvTarget(_)) }));
    }

    #[test]
    fn frost_can_write_despite_a_stale_observed_target() {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(7.9);
        snapshot.trv_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        state.trv_last_set_ms = Some(NOW);
        let decision = run(&snapshot, &mut state, NOW);
        assert!(has_target(&decision, 25.0));
        assert!(decision.commands.iter().any(|command| command.frost_bypass));
    }

    #[test]
    fn persisted_hot_timestamp_limits_the_next_hot_delta() {
        let snapshot = anomaly_snapshot();
        let mut state = EngineState::default();
        state.valve_lock = ValveLockState::Suspecting {
            anomaly_since_ms: NOW - 34 * MINUTE_MS,
            accumulated_hot_ms: 34 * MINUTE_MS,
            last_hot_boiler_ms: Some(NOW - MINUTE_MS),
            last_recovery_ms: None,
        };
        let decision = evaluate_anomaly(&snapshot, &mut state, NOW, &[]);
        assert!(has_target(&decision, 5.0));
        match &state.valve_lock {
            ValveLockState::AutoRecovering {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 35 * MINUTE_MS),
            _ => panic!("expected the persisted hot time to reach recovery"),
        }
    }

    #[test]
    fn non_finite_desired_target_is_published_as_unavailable() {
        let state = EngineState::default();
        let sensors = state_sensors(&Some(f64::NAN), false, &state, false);
        assert!(sensors.iter().all(|sensor| {
            sensor
                .attributes
                .get("desired_target_c")
                .and_then(|value| value.as_str())
                == Some("unavailable")
        }));
    }

    #[test]
    fn continuous_alert_episode_does_not_repeat_after_a_day() {
        let mut snapshot = snapshot();
        snapshot.trv_voltage = valid(2_300.0);
        let mut state = EngineState::default();
        let first = run(&snapshot, &mut state, NOW);
        assert!(first
            .alerts
            .iter()
            .any(|alert| alert.key.contains("voltage")));
        let later = run(&snapshot, &mut state, NOW + 24 * 60 * 60_000);
        assert!(!later
            .alerts
            .iter()
            .any(|alert| alert.key.contains("voltage")));
    }

    #[test]
    fn lot2_dhw_and_heating_allows_anomaly_detection() {
        let mut snapshot = anomaly_snapshot();
        snapshot.vicare_mode = valid(VicareMode::DhwAndHeating);
        let mut state = EngineState::default();

        let decision = evaluate_anomaly(&snapshot, &mut state, NOW, &[]);

        assert!(decision.anomaly_active);
        assert!(matches!(
            state.valve_lock,
            ValveLockState::Suspecting { .. }
        ));
    }

    // --- Lot 1: external value decision table ---------------------------------

    #[test]
    fn external_value_unknown_input_writes_despite_matching_persisted_value() {
        // Regression of the real bug: the persisted state said "18 written"
        // while HA observed nothing; the old code compared against the
        // persisted value and never re-wrote. `Unknown` (and `NullAttribute`)
        // now trigger a write unconditionally (subject to the cooldown).
        for reading in [SensorReading::Unknown, SensorReading::NullAttribute] {
            let mut snapshot = snapshot();
            snapshot.trv_sensor = valid("external".to_owned());
            snapshot.trv_external_input = reading;
            snapshot.bedroom_temperature = valid(18.4); // round = 18 == persisted 18
            let mut state = EngineState::default();
            state.trv_last_external_value = Some(18);
            state.trv_last_external_sync_ms = Some(NOW - 900_000);
            let decision = run(&snapshot, &mut state, NOW);
            let command = external_command(&decision).expect("unknown input must trigger a write");
            match &command.action {
                CommandAction::SetExternalTemperature(value) => assert_eq!(*value, 18),
                _ => panic!("unexpected command action"),
            }
        }
    }

    #[test]
    fn external_value_unavailable_parse_error_and_non_finite_never_write() {
        let cases: Vec<SensorReading<f64>> = vec![
            SensorReading::Unavailable,
            SensorReading::ParseError("bad number".to_owned()),
            SensorReading::Valid(f64::NAN),
        ];
        for reading in cases {
            let label = format!("{reading:?}");
            let mut snapshot = snapshot();
            snapshot.trv_sensor = valid("external".to_owned());
            snapshot.trv_external_input = reading;
            snapshot.bedroom_temperature = valid(19.2);
            let mut state = EngineState::default();
            state.trv_last_external_sync_ms = Some(NOW - 900_000);
            let decision = run(&snapshot, &mut state, NOW);
            assert!(
                external_command(&decision).is_none(),
                "conservative no-write for {label}"
            );
        }
    }

    #[test]
    fn external_value_observed_input_takes_precedence_over_persisted() {
        // Observed Valid(0) vs persisted 18, room 18.4 => write 18: the
        // observed reference 0 differs from round(18.4) and |18.4 − 0| >= 0.7.
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.trv_external_input = valid(0.0);
        snapshot.bedroom_temperature = valid(18.4);
        let mut state = EngineState::default();
        state.trv_last_external_value = Some(18);
        state.trv_last_external_sync_ms = Some(NOW - 900_000);
        let decision = run(&snapshot, &mut state, NOW);
        let command = external_command(&decision).expect("observed 0 must not suppress the write");
        match &command.action {
            CommandAction::SetExternalTemperature(value) => assert_eq!(*value, 18),
            _ => panic!("unexpected command action"),
        }
    }

    #[test]
    fn external_value_hysteresis_and_cooldown_use_the_observed_reference() {
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.trv_external_input = valid(18.0);
        let base = EngineState {
            trv_last_external_sync_ms: Some(NOW - 900_000),
            ..EngineState::default()
        };

        // round differs (19 vs 18) but |18.6 − 18.0| = 0.6 < 0.7 => no write.
        snapshot.bedroom_temperature = valid(18.6);
        let mut state = base.clone();
        assert!(external_command(&run(&snapshot, &mut state, NOW)).is_none());

        // round equal (18 vs 18) => no write.
        snapshot.bedroom_temperature = valid(18.4);
        let mut state = base.clone();
        assert!(external_command(&run(&snapshot, &mut state, NOW)).is_none());

        // |18.75 − 18.0| = 0.75 >= 0.7 and round 19 != 18 => write 19.
        // (18.75 is exactly representable in f64; 18.7 − 18.0 would be
        // 0.69999… and legitimately fail the 0.7 threshold.)
        snapshot.bedroom_temperature = valid(18.75);
        let mut state = base.clone();
        let decision = run(&snapshot, &mut state, NOW);
        let command = external_command(&decision).expect("hysteresis reached");
        match &command.action {
            CommandAction::SetExternalTemperature(value) => assert_eq!(*value, 19),
            _ => panic!("unexpected command action"),
        }

        // The 15 min cooldown still applies with the observed reference.
        snapshot.bedroom_temperature = valid(19.0);
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 899_000),
            ..EngineState::default()
        };
        assert!(external_command(&run(&snapshot, &mut state, NOW)).is_none());
    }

    #[test]
    fn external_value_refresh_respects_period_cooldown_and_preconditions() {
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.trv_external_input = valid(18.0);
        snapshot.bedroom_temperature = valid(18.2); // stable: round 18 == observed 18

        // refresh_min = 0 => never, even hours later.
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 5 * 3_600_000),
            ..EngineState::default()
        };
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(false, 0));
        assert!(
            external_command(&decision).is_none(),
            "refresh 0 disables the refresh"
        );

        // refresh_min = 30: not before 30 min...
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 29 * MINUTE_MS),
            ..EngineState::default()
        };
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(false, 30));
        assert!(external_command(&decision).is_none(), "29 min < 30 min");

        // ... but at 30 min, even when the value is unchanged.
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 30 * MINUTE_MS),
            ..EngineState::default()
        };
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(false, 30));
        assert!(
            external_command(&decision).is_some(),
            "refresh due at 30 min"
        );

        // Never when the bedroom sensor is invalid.
        let mut invalid = snapshot.clone();
        invalid.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 60 * MINUTE_MS),
            ..EngineState::default()
        };
        let decision = run_with_config(&invalid, &mut state, NOW, &trv_config(false, 30));
        assert!(external_command(&decision).is_none());

        // Never when the select is observed internal (refresh requires external).
        let mut internal = snapshot.clone();
        internal.trv_sensor = valid("internal".to_owned());
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 60 * MINUTE_MS),
            ..EngineState::default()
        };
        let decision = run_with_config(&internal, &mut state, NOW, &trv_config(false, 30));
        assert!(external_command(&decision).is_none());

        // Never synced => refresh due immediately.
        let mut state = EngineState::default();
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(false, 30));
        assert!(
            external_command(&decision).is_some(),
            "never synced => refresh due"
        );

        // A refresh_min below 15 is effectively 15: the cooldown still applies.
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 10 * MINUTE_MS),
            ..EngineState::default()
        };
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(false, 5));
        assert!(
            external_command(&decision).is_none(),
            "10 min < 15 min cooldown"
        );
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 15 * MINUTE_MS),
            ..EngineState::default()
        };
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(false, 5));
        assert!(
            external_command(&decision).is_some(),
            "15 min: cooldown and refresh both due"
        );
    }

    #[test]
    fn external_value_clamp_zero_to_fifty_five_is_unchanged() {
        for (room, expected) in [(-3.2, 0), (61.7, 55), (18.4, 18)] {
            let mut snapshot = snapshot();
            snapshot.trv_sensor = valid("external".to_owned());
            snapshot.trv_external_input = SensorReading::Unknown;
            snapshot.bedroom_temperature = valid(room);
            let mut state = EngineState::default();
            let decision = run(&snapshot, &mut state, NOW);
            let command = external_command(&decision).expect("unknown input writes");
            match &command.action {
                CommandAction::SetExternalTemperature(value) => {
                    assert_eq!(*value, expected, "room {room}")
                }
                _ => panic!("unexpected command action"),
            }
        }
    }

    #[test]
    fn external_value_priming_write_requires_flag_and_ten_minutes_valid() {
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("internal".to_owned());
        snapshot.trv_external_input = valid(0.0); // stale, mismatching
        snapshot.bedroom_temperature = valid(18.4);

        // Flag off => no write with select internal (unchanged behaviour),
        // even with a fake valid tracker.
        let mut state = EngineState::default();
        state.trv_sensor_mgr.bedroom_valid_since_ms = Some(NOW - 15 * MINUTE_MS);
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(false, 30));
        assert!(external_command(&decision).is_none());

        // Flag on but bedroom valid for less than 10 min => no priming write.
        let mut state = EngineState::default();
        let decision = run_with_config(&snapshot, &mut state, NOW, &trv_config(true, 30));
        assert!(
            external_command(&decision).is_none(),
            "validity tracker just started"
        );

        // Flag on, bedroom valid >= 10 min, select internal => priming write.
        let cfg = trv_config(true, 30);
        let mut state = EngineState::default();
        let t0 = NOW - 15 * MINUTE_MS;
        let _ = run_with_config(&snapshot, &mut state, t0, &cfg);
        let decision = run_with_config(&snapshot, &mut state, NOW, &cfg);
        let command = external_command(&decision).expect("priming write expected");
        match &command.action {
            CommandAction::SetExternalTemperature(value) => assert_eq!(*value, 18),
            _ => panic!("unexpected command action"),
        }
        assert_eq!(
            command.reason,
            "prime external sensor value before select switch"
        );
        // The manager must not switch the select before the input matches.
        assert!(select_commands(&decision).is_empty());

        // Never when the bedroom is invalid, even with the flag on.
        let mut invalid = snapshot.clone();
        invalid.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        state.trv_sensor_mgr.bedroom_valid_since_ms = Some(NOW - 15 * MINUTE_MS);
        let decision = run_with_config(&invalid, &mut state, NOW, &trv_config(true, 30));
        assert!(external_command(&decision).is_none());
    }

    // --- Lot 1: TRV sensor manager --------------------------------------------

    #[test]
    fn manager_primes_the_value_then_switches_the_select_exactly_once() {
        let cfg = trv_config(true, 30);
        let mut snapshot = snapshot();
        snapshot.trv_external_input = valid(0.0); // stale, does not match
        let mut state = EngineState::default();
        let t0 = NOW;

        // t0: bedroom becomes valid; priming needs 10 continuous minutes.
        let decision = run_with_config(&snapshot, &mut state, t0, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(external_command(&decision).is_none());

        let decision = run_with_config(&snapshot, &mut state, t0 + 5 * MINUTE_MS, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(external_command(&decision).is_none());

        // t0+10min: priming value write allowed while the select is still
        // internal, but no select command until the observed input matches.
        let decision = run_with_config(&snapshot, &mut state, t0 + 10 * MINUTE_MS, &cfg);
        assert!(select_commands(&decision).is_empty());
        let value_command = external_command(&decision)
            .expect("priming write expected")
            .clone();
        state.confirm(&value_command, t0 + 10 * MINUTE_MS);

        // HA echoes the written value: the observed input now matches.
        snapshot.trv_external_input = valid(18.0);
        let decision = run_with_config(&snapshot, &mut state, t0 + 11 * MINUTE_MS, &cfg);
        let commands = select_commands(&decision);
        assert_eq!(commands.len(), 1, "switch proposed exactly once");
        match &commands[0].action {
            CommandAction::SetTrvSensor(TrvSensor::External) => {}
            other => panic!("unexpected action {other:?}"),
        }
        match &commands[0].confirmation {
            Some(Confirmation::TrvSensor(TrvSensor::External)) => {}
            other => panic!("unexpected confirmation {other:?}"),
        }
        let select_command = commands[0].clone();
        state.confirm(&select_command, t0 + 11 * MINUTE_MS);
        assert_eq!(
            state.trv_sensor_mgr.last_select_write_ms,
            Some(t0 + 11 * MINUTE_MS)
        );

        // t0+12min: select still observed internal (echo lag) but the 30 min
        // cooldown blocks any re-proposal.
        let decision = run_with_config(&snapshot, &mut state, t0 + 12 * MINUTE_MS, &cfg);
        assert!(select_commands(&decision).is_empty());

        // t0+41min: cooldown elapsed and the select is now observed external.
        snapshot.trv_sensor = valid("external".to_owned());
        let decision = run_with_config(&snapshot, &mut state, t0 + 41 * MINUTE_MS, &cfg);
        assert!(select_commands(&decision).is_empty());
    }

    #[test]
    fn manager_falls_back_after_thirty_minutes_invalid_with_anti_spam_alert() {
        let cfg = trv_config(true, 30);
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let t0 = NOW;

        let decision = run_with_config(&snapshot, &mut state, t0, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(decision.alerts.is_empty());

        // Not at 29 min.
        let decision = run_with_config(&snapshot, &mut state, t0 + 29 * MINUTE_MS, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(decision.alerts.is_empty());

        // At 30 min: fallback command + Warning alert.
        let decision = run_with_config(&snapshot, &mut state, t0 + 30 * MINUTE_MS, &cfg);
        let commands = select_commands(&decision);
        assert_eq!(commands.len(), 1);
        match &commands[0].action {
            CommandAction::SetTrvSensor(TrvSensor::Internal) => {}
            other => panic!("unexpected action {other:?}"),
        }
        assert!(state.trv_sensor_mgr.fallback_active);
        assert_eq!(decision.alerts.len(), 1);
        assert_eq!(decision.alerts[0].key, "trv_sensor_fallback_internal");
        assert_eq!(decision.alerts[0].severity, Severity::Warning);
        let command = commands[0].clone();
        state.confirm(&command, t0 + 30 * MINUTE_MS);

        // t0+31min: select still observed external (echo lag); the cooldown
        // blocks the command and the 24 h anti-spam blocks the alert.
        let decision = run_with_config(&snapshot, &mut state, t0 + 31 * MINUTE_MS, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(decision.alerts.is_empty());

        // 23 h later: the command is re-proposed but the alert is not.
        let decision = run_with_config(
            &snapshot,
            &mut state,
            t0 + 30 * MINUTE_MS + 23 * 60 * MINUTE_MS,
            &cfg,
        );
        assert_eq!(select_commands(&decision).len(), 1);
        assert!(decision.alerts.is_empty());

        // 24 h after the first alert: the alert fires again.
        let decision = run_with_config(
            &snapshot,
            &mut state,
            t0 + 30 * MINUTE_MS + 24 * 60 * MINUTE_MS,
            &cfg,
        );
        assert_eq!(decision.alerts.len(), 1);
        assert_eq!(decision.alerts[0].key, "trv_sensor_fallback_internal");
    }

    #[test]
    fn manager_fallback_alert_cooldown_is_backward_clock_safe() {
        let cfg = trv_config(true, 30);
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        state.trv_sensor_mgr.bedroom_invalid_since_ms = Some(NOW - 31 * MINUTE_MS);
        // Persisted alert timestamp in the FUTURE (the clock stepped back):
        // `now < last` counts as elapsed, so the alert is not silenced forever.
        state.trv_sensor_mgr.last_fallback_alert_ms = Some(NOW + 3_600_000);
        let decision = run_with_config(&snapshot, &mut state, NOW, &cfg);
        assert_eq!(decision.alerts.len(), 1);
        assert_eq!(decision.alerts[0].key, "trv_sensor_fallback_internal");
    }

    #[test]
    fn manager_recovery_requires_ten_minutes_continuous_valid() {
        let cfg = trv_config(true, 30);
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("internal".to_owned());
        snapshot.trv_external_input = valid(0.0); // stale
        let mut state = EngineState::default();
        // Fallback already happened: select internal, flag set, write confirmed.
        state.trv_sensor_mgr.fallback_active = true;
        state.trv_sensor_mgr.bedroom_invalid_since_ms = Some(NOW - 40 * MINUTE_MS);
        state.trv_sensor_mgr.last_select_write_ms = Some(NOW - 40 * MINUTE_MS);
        let t0 = NOW;

        // The bedroom sensor returns at t0.
        let decision = run_with_config(&snapshot, &mut state, t0, &cfg);
        assert!(select_commands(&decision).is_empty());

        // t0+9min: not yet recovered.
        let decision = run_with_config(&snapshot, &mut state, t0 + 9 * MINUTE_MS, &cfg);
        assert!(select_commands(&decision).is_empty());

        // t0+10min: recovered, but the observed input must carry our value first.
        let decision = run_with_config(&snapshot, &mut state, t0 + 10 * MINUTE_MS, &cfg);
        assert!(
            select_commands(&decision).is_empty(),
            "no switch before the observed input matches"
        );
        let value_command = external_command(&decision)
            .expect("priming write expected")
            .clone();
        state.confirm(&value_command, t0 + 10 * MINUTE_MS);

        // Input echoed: the switch is proposed and the diagnostic flag clears.
        snapshot.trv_external_input = valid(18.0);
        let decision = run_with_config(&snapshot, &mut state, t0 + 11 * MINUTE_MS, &cfg);
        let commands = select_commands(&decision);
        assert_eq!(commands.len(), 1);
        match &commands[0].action {
            CommandAction::SetTrvSensor(TrvSensor::External) => {}
            other => panic!("unexpected action {other:?}"),
        }
        assert!(
            !state.trv_sensor_mgr.fallback_active,
            "flag cleared at proposal time"
        );
    }

    #[test]
    fn manager_flickering_bedroom_never_flips_the_select() {
        let cfg = trv_config(true, 30);
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("internal".to_owned());
        snapshot.trv_external_input = valid(18.0); // would match if valid long enough
        let mut state = EngineState::default();
        let t0 = NOW;
        let mut total_select = 0;
        let mut total_alerts = 0;
        // 2 h of valid 5 min / invalid 1 min cycles: the continuous-valid
        // tracker never reaches 10 min and the invalid tracker never reaches
        // 30 min, so the select must never move.
        for cycle in 0..20 {
            let base = t0 + cycle * 6 * MINUTE_MS;
            for minute in 0..5 {
                snapshot.bedroom_temperature = valid(18.0);
                let decision =
                    run_with_config(&snapshot, &mut state, base + minute * MINUTE_MS, &cfg);
                total_select += select_commands(&decision).len();
                total_alerts += decision.alerts.len();
            }
            snapshot.bedroom_temperature = SensorReading::Unknown;
            let decision = run_with_config(&snapshot, &mut state, base + 5 * MINUTE_MS, &cfg);
            total_select += select_commands(&decision).len();
            total_alerts += decision.alerts.len();
        }
        assert_eq!(
            total_select, 0,
            "flickering sensor must never flip the select"
        );
        assert_eq!(total_alerts, 0);
    }

    #[test]
    fn manager_disabled_flag_leaves_zero_trace() {
        let cfg = trv_config(false, 30);
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        for minute in 0..45 {
            let decision = run_with_config(&snapshot, &mut state, NOW + minute * MINUTE_MS, &cfg);
            assert!(select_commands(&decision).is_empty());
            assert!(decision.alerts.is_empty());
        }
        assert_eq!(
            state.trv_sensor_mgr,
            TrvSensorManagerState::default(),
            "flag off => manager state untouched (byte-identical behaviour)"
        );
    }

    #[test]
    fn manager_unknown_select_emits_no_blind_write_but_keeps_trackers() {
        let cfg = trv_config(true, 30);
        let mut snap = snapshot();
        snap.trv_sensor = SensorReading::Unknown;
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let decision = run_with_config(&snap, &mut state, NOW, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(decision.alerts.is_empty());
        assert_eq!(state.trv_sensor_mgr.bedroom_invalid_since_ms, Some(NOW));

        // Even fully primed (valid >= 10 min + matching input), an unknown
        // select never authorizes a select write nor a value write.
        let mut primed = snapshot();
        primed.trv_sensor = SensorReading::Unavailable;
        primed.trv_external_input = valid(18.0);
        let mut state = EngineState::default();
        state.trv_sensor_mgr.bedroom_valid_since_ms = Some(NOW - 15 * MINUTE_MS);
        let decision = run_with_config(&primed, &mut state, NOW, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(external_command(&decision).is_none());
    }

    #[test]
    fn manager_backward_clock_step_resets_trackers_without_panicking() {
        let cfg = trv_config(true, 30);
        let mut snapshot = snapshot();
        let mut state = EngineState::default();
        let _ = run_with_config(&snapshot, &mut state, NOW, &cfg);
        assert_eq!(state.trv_sensor_mgr.bedroom_valid_since_ms, Some(NOW));

        // Backward step: now < stored => the tracker resets to now.
        let earlier = NOW - 3_600_000;
        let _ = run_with_config(&snapshot, &mut state, earlier, &cfg);
        assert_eq!(state.trv_sensor_mgr.bedroom_valid_since_ms, Some(earlier));

        // A select cooldown timestamp in the "future" blocks conservatively.
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.bedroom_temperature = SensorReading::Unknown;
        state.trv_sensor_mgr.bedroom_invalid_since_ms = Some(earlier - 31 * MINUTE_MS);
        state.trv_sensor_mgr.last_select_write_ms = Some(NOW);
        let decision = run_with_config(&snapshot, &mut state, earlier, &cfg);
        assert!(
            select_commands(&decision).is_empty(),
            "backward step blocks the select write"
        );
        assert!(decision.alerts.is_empty());
    }

    #[test]
    fn manager_shadow_reproposal_is_idempotent_and_does_not_spam_alerts() {
        let cfg = trv_config(true, 30);
        let mut snapshot = snapshot();
        snapshot.trv_sensor = valid("external".to_owned());
        snapshot.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        state.trv_sensor_mgr.bedroom_invalid_since_ms = Some(NOW - 31 * MINUTE_MS);

        // Shadow mode: confirmations never apply. Re-evaluating keeps
        // proposing the same command (idempotent) but alerts only once,
        // because the anti-spam timestamp is recorded at proposal time.
        let mut alert_count = 0;
        for minute in 0..5 {
            let decision = run_with_config(&snapshot, &mut state, NOW + minute * MINUTE_MS, &cfg);
            assert_eq!(select_commands(&decision).len(), 1);
            alert_count += decision.alerts.len();
        }
        assert_eq!(alert_count, 1, "24 h anti-spam recorded at proposal time");
        assert_eq!(
            state.trv_sensor_mgr.last_select_write_ms, None,
            "no confirmation => no cooldown advance"
        );
    }

    // --- Lot 2 mutation triage: boundary and guard tests ----------------------

    use crate::domain::types::HelperValue;

    fn has_alert(decision: &TrvDecision, key: &str) -> bool {
        decision.alerts.iter().any(|alert| alert.key == key)
    }

    fn mirror_bool_command(decision: &TrvDecision) -> Option<bool> {
        decision.commands.iter().find_map(|command| {
            if command.domain != ControlDomain::Mirror {
                return None;
            }
            match &command.action {
                CommandAction::SetHelper {
                    value: HelperValue::Bool(flag),
                    ..
                } => Some(*flag),
                _ => None,
            }
        })
    }

    fn locked_state(since_ms: i64) -> EngineState {
        EngineState {
            valve_lock: ValveLockState::Locked {
                locked_at_ms: since_ms,
                reason: "test".to_owned(),
            },
            ..EngineState::default()
        }
    }

    /// The select-write anti-chatter cooldown blocks at 29 min and allows at
    /// exactly 30 min (pins SELECT_WRITE_COOLDOWN_MS).
    #[test]
    fn select_write_cooldown_boundary_at_thirty_minutes() {
        let cfg = trv_config(true, 30);
        let mut snap = snapshot();
        snap.trv_sensor = valid("internal".to_owned());
        snap.trv_external_input = valid(18.0); // matches round(bedroom 18.0)
        let base = EngineState {
            trv_sensor_mgr: TrvSensorManagerState {
                bedroom_valid_since_ms: Some(NOW - 15 * MINUTE_MS),
                ..TrvSensorManagerState::default()
            },
            ..EngineState::default()
        };

        let mut blocked = base.clone();
        blocked.trv_sensor_mgr.last_select_write_ms = Some(NOW - 29 * MINUTE_MS);
        let decision = run_with_config(&snap, &mut blocked, NOW, &cfg);
        assert!(
            select_commands(&decision).is_empty(),
            "29 min < 30 min cooldown"
        );

        let mut allowed = base.clone();
        allowed.trv_sensor_mgr.last_select_write_ms = Some(NOW - 30 * MINUTE_MS);
        let decision = run_with_config(&snap, &mut allowed, NOW, &cfg);
        assert_eq!(
            select_commands(&decision).len(),
            1,
            "exactly 30 min: cooldown elapsed"
        );
    }

    /// The calibration-lost alert waits for the full 15 min delay and fires at
    /// exactly 15 min (pins CALIBRATION_DELAY_MS and the delay guard).
    #[test]
    fn calibration_alert_waits_the_full_fifteen_minutes() {
        let mut snap = snapshot();
        snap.trv_calibrated = valid(false);
        let mut state = EngineState::default();

        let first = run(&snap, &mut state, NOW);
        assert!(!has_alert(&first, "trv_calibration"));
        assert_eq!(state.calibration_loss_since_ms, Some(NOW));

        let early = run(&snap, &mut state, NOW + 14 * MINUTE_MS);
        assert!(!has_alert(&early, "trv_calibration"), "14 min < 15 min");

        let due = run(&snap, &mut state, NOW + 15 * MINUTE_MS);
        assert!(has_alert(&due, "trv_calibration"), "exactly 15 min: alert");
    }

    /// The calibration alert still fires when the loss started earlier than
    /// the delay (pins the strict `elapsed < CALIBRATION_DELAY_MS` comparison).
    #[test]
    fn calibration_alert_fires_beyond_the_delay() {
        let mut snap = snapshot();
        snap.trv_calibrated = valid(false);
        let mut state = EngineState {
            calibration_loss_since_ms: Some(NOW),
            ..EngineState::default()
        };
        let decision = run(&snap, &mut state, NOW + 16 * MINUTE_MS);
        assert!(has_alert(&decision, "trv_calibration"));
    }

    /// The return-lock reminder repeats only after 24 h (pins ALERT_REPEAT_MS
    /// and alert_due) across successive away/return cycles.
    #[test]
    fn return_lock_reminder_repeats_only_after_twenty_four_hours() {
        let t0 = NOW;
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_zone_home: Some(0),
            last_trv_battery_pct: Some(100.0),
            ..locked_state(t0 - 60 * MINUTE_MS)
        };

        // Return observed while locked: the reminder fires.
        let first = run(&snap, &mut state, t0);
        assert!(has_alert(&first, "trv_return_lock_reminder"));
        assert_eq!(state.last_return_lock_reminder_ms, Some(t0));

        // Away again: no reminder, the lock is held.
        snap.zone_home = valid(0);
        let away = run(&snap, &mut state, t0 + 60 * MINUTE_MS);
        assert!(!has_alert(&away, "trv_return_lock_reminder"));

        // Return again 23 h later: the 24 h anti-spam still blocks.
        snap.zone_home = valid(1);
        let early = run(&snap, &mut state, t0 + 23 * 60 * MINUTE_MS);
        assert!(!has_alert(&early, "trv_return_lock_reminder"));

        // Away, then return at exactly 24 h: the reminder repeats.
        snap.zone_home = valid(0);
        let _ = run(&snap, &mut state, t0 + 23 * 60 * MINUTE_MS + 30 * MINUTE_MS);
        snap.zone_home = valid(1);
        let due = run(&snap, &mut state, t0 + 24 * 60 * MINUTE_MS);
        assert!(has_alert(&due, "trv_return_lock_reminder"));
    }

    /// Auto-recovery is blocked within one hour of the previous recovery
    /// (pins RECOVERY_INTERVAL_MS and recovery_allowed).
    #[test]
    fn auto_recovery_blocked_within_the_hour() {
        let snap = anomaly_snapshot();
        let t0 = NOW;
        let mut state = EngineState {
            valve_lock: ValveLockState::Suspecting {
                anomaly_since_ms: t0 - 40 * MINUTE_MS,
                accumulated_hot_ms: 35 * MINUTE_MS,
                last_hot_boiler_ms: Some(t0 - MINUTE_MS),
                last_recovery_ms: Some(t0 - 30 * MINUTE_MS),
            },
            trv_last_recovery_ms: Some(t0 - 30 * MINUTE_MS),
            trv_last_eval_ms: Some(t0 - MINUTE_MS),
            ..EngineState::default()
        };
        let decision = evaluate_anomaly(&snap, &mut state, t0, &[]);
        assert!(matches!(
            state.valve_lock,
            ValveLockState::Suspecting { .. }
        ));
        assert!(!has_target(&decision, 5.0));
    }

    /// Auto-recovery is allowed at exactly one hour since the previous one.
    #[test]
    fn auto_recovery_allowed_at_exactly_one_hour() {
        let snap = anomaly_snapshot();
        let t0 = NOW;
        let mut state = EngineState {
            valve_lock: ValveLockState::Suspecting {
                anomaly_since_ms: t0 - 40 * MINUTE_MS,
                accumulated_hot_ms: 35 * MINUTE_MS,
                last_hot_boiler_ms: Some(t0 - MINUTE_MS),
                last_recovery_ms: Some(t0 - 60 * MINUTE_MS),
            },
            trv_last_recovery_ms: Some(t0 - 60 * MINUTE_MS),
            trv_last_eval_ms: Some(t0 - MINUTE_MS),
            ..EngineState::default()
        };
        let decision = evaluate_anomaly(&snap, &mut state, t0, &[]);
        assert!(matches!(
            state.valve_lock,
            ValveLockState::AutoRecovering { .. }
        ));
        assert!(has_target(&decision, 5.0));
    }

    /// The recovery cooldown uses the latest of the persisted recovery
    /// timestamps (pins latest_timestamp).
    #[test]
    fn auto_recovery_uses_the_latest_recovery_timestamp() {
        let snap = anomaly_snapshot();
        let t0 = NOW;
        let mut state = EngineState {
            valve_lock: ValveLockState::Suspecting {
                anomaly_since_ms: t0 - 40 * MINUTE_MS,
                accumulated_hot_ms: 35 * MINUTE_MS,
                last_hot_boiler_ms: Some(t0 - MINUTE_MS),
                last_recovery_ms: Some(t0 - 30 * MINUTE_MS),
            },
            trv_last_recovery_ms: Some(t0 - 10 * MINUTE_MS),
            trv_last_eval_ms: Some(t0 - MINUTE_MS),
            ..EngineState::default()
        };
        let decision = evaluate_anomaly(&snap, &mut state, t0, &[]);
        assert!(matches!(
            state.valve_lock,
            ValveLockState::Suspecting { .. }
        ));
        assert!(!has_target(&decision, 5.0));
    }

    /// Physical rearm needs the TRV current temperature strictly above 18 C.
    #[test]
    fn physical_rearm_current_temperature_boundary() {
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(18.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_trv_battery_pct: Some(100.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let _ = run(&snap, &mut state, NOW);
        assert!(matches!(state.valve_lock, ValveLockState::Locked { .. }));
    }

    /// Physical rearm needs the bedroom strictly above 16.5 C.
    #[test]
    fn physical_rearm_bedroom_temperature_boundary() {
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.bedroom_temperature = valid(16.5);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_trv_battery_pct: Some(100.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let _ = run(&snap, &mut state, NOW);
        assert!(matches!(state.valve_lock, ValveLockState::Locked { .. }));
    }

    /// Physical rearm via battery replacement needs the new level strictly
    /// above 30 %.
    #[test]
    fn physical_rearm_battery_boundary() {
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(30.0);
        let mut state = EngineState {
            last_trv_battery_pct: Some(20.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let _ = run(&snap, &mut state, NOW);
        assert!(matches!(state.valve_lock, ValveLockState::Locked { .. }));
    }

    /// finite_option rejects non-finite values.
    #[test]
    fn finite_option_rejects_non_finite_values() {
        assert_eq!(super::finite_option(Some(f64::NAN)), None);
        assert_eq!(super::finite_option(Some(f64::INFINITY)), None);
        assert_eq!(super::finite_option(Some(18.0)), Some(18.0));
        assert_eq!(super::finite_option(None), None);
    }

    /// The open-demand threshold is strict at exactly target - 0.05 C.
    #[test]
    fn open_demand_threshold_boundary_is_strict() {
        let temp = 18.0 - super::OPEN_DEMAND_MARGIN_C;
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(temp);
        let mut state = EngineState {
            trv_open_demand: true,
            ..EngineState::default()
        };
        let decision = run(&snap, &mut state, NOW);
        assert_eq!(decision.desired_target, Some(16.0));
        assert!(!state.trv_open_demand);
    }

    /// The closed-demand threshold is strict at exactly target - 0.35 C.
    #[test]
    fn closed_demand_threshold_boundary_is_strict() {
        let temp = 18.0 - super::CLOSED_DEMAND_MARGIN_C;
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(temp);
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, NOW);
        assert_eq!(decision.desired_target, Some(16.0));
        assert!(!state.trv_open_demand);
    }

    /// With every HA presence reading unknown, away is derived from the
    /// persisted last_zone_home count (which gates the emergency heat dump).
    #[test]
    fn away_falls_back_to_last_zone_home_count() {
        let mut snap = snapshot();
        snap.zone_home = SensorReading::Unknown;
        snap.house_empty_since_ms = SensorReading::Unknown;
        snap.absence_forced = SensorReading::Unknown;
        snap.bedroom_temperature = valid(18.0);
        let mut state = EngineState {
            last_zone_home: Some(0),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(12, 0),
            Some(18.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert_eq!(decision.desired_target, Some(16.0));
    }

    /// A locked valve with no observed return emits no return reminder.
    #[test]
    fn return_reminder_not_emitted_without_observed_return() {
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_zone_home: Some(1),
            last_trv_battery_pct: Some(100.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let decision = run(&snap, &mut state, NOW);
        assert!(!has_alert(&decision, "trv_return_lock_reminder"));
        assert!(matches!(state.valve_lock, ValveLockState::Locked { .. }));
    }

    /// An observed return while locked emits the return reminder.
    #[test]
    fn return_reminder_emitted_on_observed_return() {
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_zone_home: Some(0),
            last_trv_battery_pct: Some(100.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let decision = run(&snap, &mut state, NOW);
        assert!(has_alert(&decision, "trv_return_lock_reminder"));
    }

    /// The 10:00 attention reminder is deduplicated by Paris calendar date.
    #[test]
    fn morning_reminder_not_repeated_on_the_same_paris_date() {
        let mut snap = snapshot();
        snap.trv_voltage = valid(2_300.0); // attention condition
        let mut state = EngineState {
            last_return_lock_reminder_ms: Some(paris_ms(10, 0)),
            ..EngineState::default()
        };
        let decision = run(&snap, &mut state, paris_ms(10, 0));
        assert!(!has_alert(&decision, "trv_morning_reminder"));
    }

    /// The anomaly shape requires the DHW charge to be off.
    #[test]
    fn anomaly_requires_dhw_not_charging() {
        let mut snap = anomaly_snapshot();
        snap.dhw_charging = valid(true);
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The anomaly shape requires the circulation pump on.
    #[test]
    fn anomaly_requires_circulation_pump_on() {
        let mut snap = anomaly_snapshot();
        snap.circulation_pump = valid(false);
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The anomaly shape requires the TRV setpoint at or above 24 C.
    #[test]
    fn anomaly_requires_trv_set_at_least_24() {
        let mut snap = anomaly_snapshot();
        snap.trv_temperature = valid(23.0);
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The anomaly shape requires the bedroom below target - 0.5 C.
    #[test]
    fn anomaly_requires_bedroom_below_target_minus_margin() {
        let mut snap = anomaly_snapshot();
        snap.bedroom_temperature = valid(19.6);
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The bedroom margin comparison is strict at exactly target - 0.5 C.
    #[test]
    fn anomaly_bedroom_margin_boundary_is_strict() {
        let mut snap = anomaly_snapshot();
        snap.bedroom_temperature = valid(19.5); // == 20.0 - 0.5 exactly
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The bedroom margin is subtracted from the target, not added or divided.
    #[test]
    fn anomaly_bedroom_margin_is_subtracted_from_target() {
        let mut snap = anomaly_snapshot();
        snap.bedroom_temperature = valid(20.0);
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The anomaly shape requires the TRV current temperature below
    /// max(bedroom + 1.5, 18.0).
    #[test]
    fn anomaly_requires_current_below_bedroom_plus_offset() {
        let mut snap = anomaly_snapshot();
        snap.trv_current_temperature = valid(18.5); // >= max(16.0 + 1.5, 18.0)
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The current-temperature comparison is strict at the threshold.
    #[test]
    fn anomaly_current_threshold_boundary_is_strict() {
        let mut snap = anomaly_snapshot();
        snap.trv_current_temperature = valid(18.0); // == max(16.0 + 1.5, 18.0)
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The current offset is added to the bedroom temperature, not multiplied.
    #[test]
    fn anomaly_current_offset_is_added_not_multiplied() {
        let mut snap = anomaly_snapshot();
        snap.bedroom_temperature = valid(17.0);
        snap.trv_current_temperature = valid(19.0); // > max(17.0 + 1.5, 18.0)
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The current offset is added to the bedroom temperature, not subtracted.
    #[test]
    fn anomaly_current_offset_is_added_not_subtracted() {
        let mut snap = anomaly_snapshot();
        snap.bedroom_temperature = valid(17.0);
        snap.trv_current_temperature = valid(18.2); // < max(17.0 + 1.5, 18.0)
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(decision.anomaly_active);
        assert!(matches!(
            state.valve_lock,
            ValveLockState::Suspecting { .. }
        ));
    }

    /// A full anomaly (lock path) requires a hot boiler, not just the shape.
    #[test]
    fn anomaly_full_requires_a_hot_boiler() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(20.0); // shape holds, hot == Some(false)
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// The puits demand limit comparison is strict at exactly the fixed
    /// closed limit (18.5 C, whatever the target).
    #[test]
    fn puits_demand_limit_boundary_is_strict() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(18.5); // == fixed closed limit
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms(12, 0),
            Some(18.0),
            Some(true),
            false,
            5,
            &[],
        );
        assert_eq!(decision.desired_target, Some(16.0));
    }

    /// A large cold delta bypasses the anti-chatter cooldown.
    #[test]
    fn large_delta_bypasses_antichatter() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(15.0);
        snap.trv_temperature = valid(16.0);
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW - 1_000),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(20.0),
            Some(false),
            false,
            0,
            &[],
        );
        assert!(has_target(&decision, 25.0));
    }

    /// The large cold delta comparison is strict at exactly target - 0.8 C.
    #[test]
    fn large_delta_cold_boundary_is_strict() {
        let temp = 20.0 - super::LARGE_COLD_DELTA_C;
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(temp);
        snap.trv_temperature = valid(16.0);
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW - 1_000),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(20.0),
            Some(false),
            false,
            0,
            &[],
        );
        assert_eq!(decision.desired_target, Some(25.0));
        assert!(!has_target(&decision, 25.0), "antichatter still applies");
    }

    /// The large hot delta comparison is strict at exactly target + 0.5 C.
    #[test]
    fn large_delta_hot_boundary_is_strict() {
        let temp = 20.0 + super::LARGE_HOT_DELTA_C;
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(temp);
        snap.trv_temperature = valid(16.0);
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW - 1_000),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(20.0),
            Some(false),
            false,
            0,
            &[],
        );
        assert_eq!(decision.desired_target, Some(18.0));
        assert!(!has_target(&decision, 18.0), "antichatter still applies");
    }

    /// The large hot delta adds 0.5 C to the target, it does not subtract it.
    #[test]
    fn large_delta_hot_margin_is_added_to_target() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(20.0);
        snap.trv_temperature = valid(16.0);
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW - 1_000),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(20.0),
            Some(false),
            false,
            0,
            &[],
        );
        assert_eq!(decision.desired_target, Some(18.0));
        assert!(!has_target(&decision, 18.0), "antichatter still applies");
    }

    /// Frost bypasses the anti-chatter cooldown even with a stale target.
    #[test]
    fn frost_bypasses_antichatter_with_stale_target() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(7.9);
        snap.trv_temperature = SensorReading::Unknown;
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(8.0),
            Some(false),
            false,
            0,
            &[],
        );
        assert!(has_target(&decision, 25.0));
    }

    /// An observed valve lock bypasses the anti-chatter cooldown.
    #[test]
    fn valve_lock_bypasses_antichatter() {
        let mut snap = snapshot();
        snap.security_valve_locked = valid(true);
        snap.bedroom_temperature = valid(17.5);
        snap.trv_temperature = valid(16.0);
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(18.0),
            Some(false),
            false,
            0,
            &[],
        );
        assert!(has_target(&decision, 25.0));
    }

    /// Aeration bypasses the anti-chatter cooldown.
    #[test]
    fn aeration_bypasses_antichatter() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(17.5);
        snap.trv_temperature = valid(15.0);
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW),
            ..EngineState::default()
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(18.0),
            Some(false),
            true,
            0,
            &[],
        );
        assert!(has_target(&decision, 16.0));
    }

    /// No target write when the observed target already equals the desired one.
    #[test]
    fn no_target_write_when_observed_equals_desired() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(19.0);
        snap.trv_temperature = valid(16.0); // == closed_target(18.0)
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, NOW);
        assert_eq!(decision.desired_target, Some(16.0));
        assert!(!decision
            .commands
            .iter()
            .any(|command| matches!(command.action, CommandAction::SetTrvTarget(_))));
    }

    /// A target difference above the epsilon still triggers a write (pins the
    /// `<= TARGET_COMPARISON_EPSILON_C` skip direction).
    #[test]
    fn target_write_when_difference_exceeds_epsilon() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(19.0);
        snap.trv_temperature = valid(16.1); // 0.1 > 0.05 epsilon
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, NOW);
        assert_eq!(decision.desired_target, Some(16.0));
        assert!(has_target(&decision, 16.0));
    }

    /// The anti-chatter cooldown allows a write at exactly 20 min elapsed.
    #[test]
    fn antichatter_allows_write_at_exactly_twenty_minutes() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(17.5);
        snap.trv_temperature = valid(16.0);
        let mut state = EngineState {
            trv_last_set_ms: Some(NOW - 1_200_000),
            ..EngineState::default()
        };
        let decision = run(&snap, &mut state, NOW);
        assert!(has_target(&decision, 25.0));
    }

    /// Window detection reported enabled produces the keep-off command.
    #[test]
    fn window_detection_off_command_when_reported_enabled() {
        let mut snap = snapshot();
        snap.window_detection = valid(true);
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, NOW);
        assert!(decision
            .commands
            .iter()
            .any(|command| matches!(command.action, CommandAction::SetWindowDetectionOff)));
    }

    /// An unrecognised select string is Unknown: no select command and no
    /// external value write are derived from it.
    #[test]
    fn unrecognised_select_string_authorizes_no_write() {
        let cfg = trv_config(true, 30);
        let mut snap = snapshot();
        snap.trv_sensor = valid("foo".to_owned());
        snap.trv_external_input = valid(18.0);
        let mut state = EngineState {
            trv_sensor_mgr: TrvSensorManagerState {
                bedroom_valid_since_ms: Some(NOW - 15 * MINUTE_MS),
                ..TrvSensorManagerState::default()
            },
            ..EngineState::default()
        };
        let decision = run_with_config(&snap, &mut state, NOW, &cfg);
        assert!(select_commands(&decision).is_empty());
        assert!(external_command(&decision).is_none());
    }

    /// The external-input match tolerance is strict at exactly 1 C.
    #[test]
    fn external_input_match_boundary_is_strict() {
        let cfg = trv_config(true, 30);
        let mut snap = snapshot();
        snap.trv_sensor = valid("internal".to_owned());
        snap.bedroom_temperature = valid(18.0);
        snap.trv_external_input = valid(19.0); // |19 - round(18)| == 1.0 exactly
        let mut state = EngineState {
            trv_sensor_mgr: TrvSensorManagerState {
                bedroom_valid_since_ms: Some(NOW - 15 * MINUTE_MS),
                ..TrvSensorManagerState::default()
            },
            ..EngineState::default()
        };
        let decision = run_with_config(&snap, &mut state, NOW, &cfg);
        assert!(select_commands(&decision).is_empty());
    }

    /// A non-finite observed external input never writes, even when a periodic
    /// refresh is due.
    #[test]
    fn external_refresh_with_non_finite_input_never_writes() {
        let cfg = trv_config(false, 30);
        let mut snap = snapshot();
        snap.trv_sensor = valid("external".to_owned());
        snap.bedroom_temperature = valid(18.2);
        snap.trv_external_input = valid(f64::NAN);
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 30 * MINUTE_MS),
            ..EngineState::default()
        };
        let decision = run_with_config(&snap, &mut state, NOW, &cfg);
        assert!(external_command(&decision).is_none());
    }

    /// With the select observed external, an unknown input write carries the
    /// "external bedroom sensor selected" reason.
    #[test]
    fn external_unknown_input_reason_when_select_external() {
        let mut snap = snapshot();
        snap.trv_sensor = valid("external".to_owned());
        snap.trv_external_input = SensorReading::Unknown;
        snap.bedroom_temperature = valid(18.4);
        let mut state = EngineState {
            trv_last_external_sync_ms: Some(NOW - 900_000),
            ..EngineState::default()
        };
        let decision = run(&snap, &mut state, NOW);
        let command = external_command(&decision).expect("unknown input writes");
        assert_eq!(command.reason, "external bedroom sensor selected");
    }

    /// A rearm without a lock observation still mirrors the cleared state.
    #[test]
    fn mirror_emitted_on_rearm_without_observation() {
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.security_valve_locked = SensorReading::Unknown;
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_trv_battery_pct: Some(100.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let decision = evaluate(
            &snap,
            &mut state,
            NOW,
            Some(18.0),
            Some(false),
            false,
            0,
            &[DomainEvent::RearmTrvLock],
        );
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
        assert_eq!(mirror_bool_command(&decision), Some(false));
    }

    /// A persisted lock without observation is mirrored as locked.
    #[test]
    fn mirror_emitted_for_persisted_lock_without_observation() {
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.security_valve_locked = SensorReading::Unknown;
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_trv_battery_pct: Some(100.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let decision = run(&snap, &mut state, NOW);
        assert!(matches!(state.valve_lock, ValveLockState::Locked { .. }));
        assert_eq!(mirror_bool_command(&decision), Some(true));
    }

    /// A healthy valve at 10:00 produces no morning reminder.
    #[test]
    fn morning_reminder_requires_an_attention_condition() {
        let snap = snapshot();
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, paris_ms(10, 0));
        assert!(!has_alert(&decision, "trv_morning_reminder"));
    }

    /// A locked valve at 10:00 produces the morning reminder.
    #[test]
    fn morning_reminder_fires_for_locked_valve() {
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(16.0);
        snap.trv_current_temperature = valid(17.0);
        snap.trv_battery = valid(100.0);
        let mut state = EngineState {
            last_trv_battery_pct: Some(100.0),
            ..locked_state(NOW - 60 * MINUTE_MS)
        };
        let decision = run(&snap, &mut state, paris_ms(10, 0));
        assert!(has_alert(&decision, "trv_morning_reminder"));
    }

    /// An uncalibrated TRV at 10:00 produces the morning reminder.
    #[test]
    fn morning_reminder_fires_for_uncalibrated_trv() {
        let mut snap = snapshot();
        snap.trv_calibrated = valid(false);
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, paris_ms(10, 0));
        assert!(has_alert(&decision, "trv_morning_reminder"));
    }

    /// The low-voltage attention condition is strict at exactly 2350 mV.
    #[test]
    fn morning_reminder_voltage_boundary_is_strict() {
        let mut snap = snapshot();
        snap.trv_voltage = valid(2_350.0);
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, paris_ms(10, 0));
        assert!(!has_alert(&decision, "trv_morning_reminder"));
    }

    /// The morning reminder only fires at exactly 10:00 Paris.
    #[test]
    fn morning_reminder_requires_ten_oclock() {
        let mut snap = snapshot();
        snap.trv_voltage = valid(2_300.0); // attention condition
        let mut state = EngineState::default();
        let decision = run(&snap, &mut state, paris_ms(12, 0));
        assert!(!has_alert(&decision, "trv_morning_reminder"));
    }

    /// lock_state_name labels every valve-lock state.
    #[test]
    fn lock_state_name_labels_all_states() {
        fn label(state: &EngineState) -> Option<String> {
            state_sensors(&Some(16.0), false, state, false)
                .first()
                .and_then(|sensor| sensor.attributes.get("lock_state"))
                .and_then(|value| value.as_str())
                .map(str::to_owned)
        }
        assert_eq!(label(&EngineState::default()).as_deref(), Some("normal"));
        let suspecting = EngineState {
            valve_lock: ValveLockState::Suspecting {
                anomaly_since_ms: 0,
                accumulated_hot_ms: 0,
                last_hot_boiler_ms: None,
                last_recovery_ms: None,
            },
            ..EngineState::default()
        };
        assert_eq!(label(&suspecting).as_deref(), Some("suspecting"));
        let recovering = EngineState {
            valve_lock: ValveLockState::AutoRecovering {
                resume_at_ms: 0,
                accumulated_hot_ms: 0,
                last_hot_boiler_ms: 0,
            },
            ..EngineState::default()
        };
        assert_eq!(label(&recovering).as_deref(), Some("auto_recovering"));
        assert_eq!(label(&locked_state(0)).as_deref(), Some("locked"));
    }

    /// state_sensors publishes a finite desired target as its numeric label.
    #[test]
    fn state_sensors_publishes_finite_target_label() {
        let state = EngineState::default();
        let sensors = state_sensors(&Some(16.5), false, &state, false);
        let target = sensors
            .first()
            .and_then(|sensor| sensor.attributes.get("desired_target_c"))
            .and_then(|value| value.as_str());
        assert_eq!(target, Some("16.5"));
    }

    // --- Lot 4: weekly valve exercise -----------------------------------------

    use super::{TrvExercisePhase, TrvExerciseState};

    /// DomainConfig with only the Lot 4 exercise flag set.
    fn exercise_config(enabled: bool) -> DomainConfig {
        DomainConfig {
            trv_exercise_enabled: enabled,
            ..DomainConfig::default()
        }
    }

    /// Sunday 2026-01-18 (Europe/Paris) at the given local time.
    fn sunday_ms(hour: u32, minute: u32) -> i64 {
        paris_ms_on(2026, 1, 18, hour, minute)
    }

    #[allow(clippy::too_many_arguments)]
    fn run_exercise(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        now_ms: i64,
        config: &DomainConfig,
        bedroom_target: Option<f64>,
        heating_active: Option<bool>,
        aeration_active: bool,
    ) -> TrvDecision {
        evaluate_with_config(
            snapshot,
            state,
            now_ms,
            bedroom_target,
            heating_active,
            aeration_active,
            0,
            &[],
            config,
        )
    }

    /// Default exercise run: bedroom target 18 °C, heating inactive, no aeration.
    fn run_exercise_default(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        now_ms: i64,
        config: &DomainConfig,
    ) -> TrvDecision {
        run_exercise(
            snapshot,
            state,
            now_ms,
            config,
            Some(18.0),
            Some(false),
            false,
        )
    }

    fn trv_targets(decision: &TrvDecision) -> Vec<f64> {
        decision
            .commands
            .iter()
            .filter_map(|command| match &command.action {
                CommandAction::SetTrvTarget(value) => Some(*value),
                _ => None,
            })
            .collect()
    }

    fn exercise_command(decision: &TrvDecision) -> Option<&Command> {
        decision
            .commands
            .iter()
            .find(|command| command.reason == "weekly valve exercise")
    }

    /// Start the exercise at `t0` (confirming the 5 °C write and echoing it).
    fn started_exercise(t0: i64, config: &DomainConfig) -> (WorldSnapshot, EngineState) {
        let mut snapshot = snapshot();
        let mut state = EngineState::default();
        let decision = run_exercise_default(&snapshot, &mut state, t0, config);
        let start = exercise_command(&decision)
            .expect("exercise must start")
            .clone();
        state.confirm(&start, t0);
        snapshot.trv_temperature = valid(5.0);
        (snapshot, state)
    }

    /// Advance a started exercise to the Opening phase (confirming the 25 °C
    /// write and echoing it).
    fn opening_exercise(t0: i64, config: &DomainConfig) -> (WorldSnapshot, EngineState) {
        let (mut snapshot, mut state) = started_exercise(t0, config);
        let decision = run_exercise_default(&snapshot, &mut state, t0 + 20_000, config);
        let step = exercise_command(&decision).expect("exercise step").clone();
        state.confirm(&step, t0 + 20_000);
        snapshot.trv_temperature = valid(25.0);
        (snapshot, state)
    }

    #[test]
    fn exercise_full_sequence_runs_non_blocking_and_records_completion() {
        let config = exercise_config(true);
        let mut snapshot = snapshot();
        let mut state = EngineState::default();
        let t0 = sunday_ms(12, 0);

        // Start: 5 °C written, phase Closing with resume_at_ms = t0 + 20 s.
        let decision = run_exercise_default(&snapshot, &mut state, t0, &config);
        assert_eq!(trv_targets(&decision), vec![5.0]);
        assert_eq!(decision.desired_target, Some(5.0));
        let start = exercise_command(&decision)
            .expect("exercise start command")
            .clone();
        assert_eq!(start.domain, ControlDomain::Trv);
        assert_eq!(start.vicare_cost(), 0);
        assert_eq!(start.confirmation, Some(Confirmation::TrvTarget(5.0)));
        match state.trv_exercise.phase {
            TrvExercisePhase::Closing { resume_at_ms } => {
                assert_eq!(resume_at_ms, t0 + 20_000)
            }
            other => panic!("expected Closing, got {other:?}"),
        }
        assert_eq!(state.trv_exercise.last_done_ms, None);
        assert!(
            !state.trv_open_demand,
            "5 °C step => demand bit stays closed"
        );
        // The executor confirms the write and HA echoes the new target.
        state.confirm(&start, t0);
        snapshot.trv_temperature = valid(5.0);

        // Hold at t0+10 s: no write, target held at 5 °C.
        let hold = run_exercise_default(&snapshot, &mut state, t0 + 10_000, &config);
        assert!(trv_targets(&hold).is_empty(), "hold suppresses writes");
        assert_eq!(hold.desired_target, Some(5.0));
        assert!(matches!(
            state.trv_exercise.phase,
            TrvExercisePhase::Closing { .. }
        ));

        // +20 s: 25 °C step, bypassing the 20-min anti-chatter (the 5 °C
        // write was confirmed only 20 s ago).
        let step = run_exercise_default(&snapshot, &mut state, t0 + 20_000, &config);
        assert_eq!(trv_targets(&step), vec![25.0]);
        assert_eq!(step.desired_target, Some(25.0));
        match state.trv_exercise.phase {
            TrvExercisePhase::Opening { resume_at_ms } => {
                assert_eq!(resume_at_ms, t0 + 80_000)
            }
            other => panic!("expected Opening, got {other:?}"),
        }
        let step_command = exercise_command(&step)
            .expect("exercise step command")
            .clone();
        assert!(state.trv_open_demand, "25 °C step => demand bit open");
        state.confirm(&step_command, t0 + 20_000);
        snapshot.trv_temperature = valid(25.0);

        // Hold at t0+50 s: no write, target held at 25 °C.
        let hold = run_exercise_default(&snapshot, &mut state, t0 + 50_000, &config);
        assert!(trv_targets(&hold).is_empty());
        assert_eq!(hold.desired_target, Some(25.0));
        assert!(matches!(
            state.trv_exercise.phase,
            TrvExercisePhase::Opening { .. }
        ));

        // +60 s: sequence complete — Idle, last_done_ms recorded, and the
        // normal target (16 °C) written immediately despite the anti-chatter
        // left by the 25 °C write 60 s ago.
        let done = run_exercise_default(&snapshot, &mut state, t0 + 80_000, &config);
        assert_eq!(trv_targets(&done), vec![16.0]);
        assert_eq!(done.desired_target, Some(16.0));
        assert!(
            exercise_command(&done).is_some(),
            "the return-to-normal write carries the exercise reason"
        );
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(state.trv_exercise.last_done_ms, Some(t0 + 80_000));
        assert!(!state.trv_exercise.active());

        // The following ticks are back to normal control with no exercise.
        snapshot.trv_temperature = valid(16.0);
        let later = run_exercise_default(&snapshot, &mut state, t0 + 140_000, &config);
        assert!(trv_targets(&later).is_empty());
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
    }

    #[test]
    fn exercise_start_window_is_sunday_twelve_to_twenty_paris() {
        let config = exercise_config(true);
        let cases = [
            (
                sunday_ms(11, 59),
                false,
                "Sunday 11:59 is before the window",
            ),
            (sunday_ms(12, 0), true, "Sunday 12:00 opens the window"),
            (sunday_ms(15, 30), true, "Sunday afternoon"),
            (sunday_ms(19, 59), true, "Sunday 19:59 is still inside"),
            (sunday_ms(20, 0), false, "Sunday 20:00 closes the window"),
            (paris_ms_on(2026, 1, 17, 12, 0), false, "Saturday"),
            (paris_ms_on(2026, 1, 19, 12, 0), false, "Monday"),
        ];
        for (now_ms, expected, label) in cases {
            let snapshot = snapshot();
            let mut state = EngineState::default();
            let decision = run_exercise_default(&snapshot, &mut state, now_ms, &config);
            assert_eq!(
                state.trv_exercise.active(),
                expected,
                "{label}: active={}",
                state.trv_exercise.active()
            );
            assert_eq!(exercise_command(&decision).is_some(), expected, "{label}");
        }
    }

    #[test]
    fn exercise_requires_seven_days_since_the_last_completion() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let week_ms = 7 * 24 * 3_600_000_i64;

        // Just under 7 days: no start.
        let mut state = EngineState::default();
        state.trv_exercise.last_done_ms = Some(t0 - week_ms + 1);
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Exactly 7 days: start.
        let mut state = EngineState::default();
        state.trv_exercise.last_done_ms = Some(t0 - week_ms);
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&decision), vec![5.0]);

        // Never done: start.
        let mut state = EngineState::default();
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&decision), vec![5.0]);

        // Backward clock step (last_done in the future): blocks safely.
        let mut state = EngineState::default();
        state.trv_exercise.last_done_ms = Some(t0 + 3_600_000);
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // The next Sunday (exactly 7 days after a completion) starts again.
        let mut state = EngineState::default();
        state.trv_exercise.last_done_ms = Some(t0);
        let next_sunday = paris_ms_on(2026, 1, 25, 12, 0);
        let decision = run_exercise_default(&snapshot(), &mut state, next_sunday, &config);
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&decision), vec![5.0]);
    }

    #[test]
    fn exercise_is_postponed_while_busy_then_starts_when_clear() {
        let config = exercise_config(true);
        let snapshot = snapshot();
        let mut state = EngineState::default();

        // Sunday 12:00 but heating active: postponed, no start.
        let decision = run_exercise(
            &snapshot,
            &mut state,
            sunday_ms(12, 0),
            &config,
            Some(18.0),
            Some(true),
            false,
        );
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Sunday 12:30 but aeration active: still postponed.
        let decision = run_exercise(
            &snapshot,
            &mut state,
            sunday_ms(12, 30),
            &config,
            Some(18.0),
            Some(false),
            true,
        );
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Sunday 15:00, clear: starts.
        let decision = run_exercise_default(&snapshot, &mut state, sunday_ms(15, 0), &config);
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&decision), vec![5.0]);
    }

    #[test]
    fn exercise_busy_all_afternoon_is_skipped_for_the_week() {
        let config = exercise_config(true);
        let snapshot = snapshot();
        let mut state = EngineState::default();

        // Busy (aeration) at every tick from 12:00 to 19:59: never starts.
        for hour in 12..20 {
            let decision = run_exercise(
                &snapshot,
                &mut state,
                sunday_ms(hour, 0),
                &config,
                Some(18.0),
                Some(false),
                true,
            );
            assert!(!state.trv_exercise.active(), "hour {hour}");
            assert!(exercise_command(&decision).is_none(), "hour {hour}");
        }
        // 20:00 clear: the window is closed, still no start.
        let decision = run_exercise_default(&snapshot, &mut state, sunday_ms(20, 0), &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());
        // Next Sunday 12:00 clear: starts (never completed => due).
        let decision = run_exercise_default(
            &snapshot,
            &mut state,
            paris_ms_on(2026, 1, 25, 12, 0),
            &config,
        );
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&decision), vec![5.0]);
    }

    #[test]
    fn exercise_aborts_on_frost_without_recording_completion() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (mut snapshot, mut state) = started_exercise(t0, &config);

        // Frost mid-Closing: immediate abort, normal control takes over.
        snapshot.bedroom_temperature = valid(7.0);
        let decision = run_exercise_default(&snapshot, &mut state, t0 + 10_000, &config);
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(state.trv_exercise.last_done_ms, None);
        // Frost protection opens the valve immediately (bypass).
        assert!(has_target(&decision, 25.0));
        assert!(decision.commands.iter().any(|command| command.frost_bypass));

        // The frost clears at 13:00: the exercise can retry (no last_done).
        snapshot.bedroom_temperature = valid(18.0);
        snapshot.trv_temperature = valid(25.0);
        let retry = run_exercise_default(&snapshot, &mut state, sunday_ms(13, 0), &config);
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&retry), vec![5.0]);
    }

    #[test]
    fn exercise_aborts_on_heating_demand_mid_opening() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (snapshot, mut state) = opening_exercise(t0, &config);

        // Heating becomes active mid-Opening: abort, no last_done_ms.
        let decision = run_exercise(
            &snapshot,
            &mut state,
            t0 + 30_000,
            &config,
            Some(18.0),
            Some(true),
            false,
        );
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(state.trv_exercise.last_done_ms, None);
        // Normal control resumes immediately: the return write bypasses the
        // anti-chatter left by the exercise's own 25 °C write.
        assert_eq!(trv_targets(&decision), vec![16.0]);
    }

    #[test]
    fn exercise_aborts_on_valve_lock_and_lock_blocks_the_start() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (mut snap, mut state) = opening_exercise(t0, &config);

        // Observed security lock mid-Opening: abort.
        snap.security_valve_locked = valid(true);
        let decision = run_exercise_default(&snap, &mut state, t0 + 30_000, &config);
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(state.trv_exercise.last_done_ms, None);
        // Normal control resumes (locked bypasses the anti-chatter).
        assert_eq!(trv_targets(&decision), vec![16.0]);

        // An observed security lock blocks the start.
        let mut observed_lock = snapshot();
        observed_lock.security_valve_locked = valid(true);
        let mut state = EngineState::default();
        let decision = run_exercise_default(&observed_lock, &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // A persisted Locked state blocks the start (target None: no demand;
        // cold room: no physical rearm, so the lock persists this tick).
        let mut cold = snapshot();
        cold.bedroom_temperature = valid(16.0);
        cold.trv_current_temperature = valid(17.0);
        let mut state = EngineState::default();
        state.valve_lock = ValveLockState::Locked {
            locked_at_ms: t0 - 60_000,
            reason: "test".to_owned(),
        };
        let decision = run_exercise(&cold, &mut state, t0, &config, None, Some(false), false);
        assert!(matches!(state.valve_lock, ValveLockState::Locked { .. }));
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());
    }

    #[test]
    fn exercise_aborts_on_aeration() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (snapshot, mut state) = started_exercise(t0, &config);

        let decision = run_exercise(
            &snapshot,
            &mut state,
            t0 + 10_000,
            &config,
            Some(18.0),
            Some(false),
            true,
        );
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(state.trv_exercise.last_done_ms, None);
        // Aeration closes the valve to the normal closed target immediately.
        assert_eq!(trv_targets(&decision), vec![16.0]);
    }

    #[test]
    fn exercise_aborts_when_the_flag_is_turned_off_mid_sequence() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (snapshot, mut state) = opening_exercise(t0, &config);

        // Operator turns the flag off mid-Opening: immediate abort.
        let disabled = exercise_config(false);
        let decision = run_exercise_default(&snapshot, &mut state, t0 + 30_000, &disabled);
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(state.trv_exercise.last_done_ms, None);
        assert_eq!(trv_targets(&decision), vec![16.0]);
    }

    #[test]
    fn exercise_aborts_on_invalid_trv_readings_and_they_block_the_start() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (mut snap, mut state) = started_exercise(t0, &config);

        snap.trv_temperature = SensorReading::Unknown;
        let decision = run_exercise_default(&snap, &mut state, t0 + 10_000, &config);
        assert_eq!(state.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(state.trv_exercise.last_done_ms, None);
        // Normal control applies its own gates: no write without a
        // trustworthy observed target.
        assert!(trv_targets(&decision).is_empty());
        assert_eq!(decision.desired_target, Some(16.0));

        // Invalid TRV readings also block the start.
        let mut invalid = snapshot();
        invalid.trv_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let decision = run_exercise_default(&invalid, &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());
    }

    #[test]
    fn exercise_start_requires_no_bedroom_heat_demand() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);

        // Room below its target: call for heat, no start.
        let mut snap = snapshot();
        snap.bedroom_temperature = valid(17.0);
        let mut state = EngineState::default();
        let decision = run_exercise_default(&snap, &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Persisted heating demand bit: no start even at/above target.
        let mut state = EngineState::default();
        state.heating_bedroom_demand = true;
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Target set but room temperature unknown: conservative, no start.
        let mut snap = snapshot();
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let decision = run_exercise_default(&snap, &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // No bedroom target at all: no call for heat, the exercise starts.
        let mut state = EngineState::default();
        let decision = run_exercise(
            &snapshot(),
            &mut state,
            t0,
            &config,
            None,
            Some(false),
            false,
        );
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&decision), vec![5.0]);
    }

    #[test]
    fn exercise_start_respects_the_twenty_minute_antichatter() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);

        // Write 1 min ago (persisted): blocked.
        let mut state = EngineState::default();
        state.trv_last_set_ms = Some(t0 - 60_000);
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Write observed 19 min ago: blocked.
        let mut snap = snapshot();
        snap.trv_last_set_ms = valid(t0 - 19 * 60_000);
        let mut state = EngineState::default();
        let decision = run_exercise_default(&snap, &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Exactly 20 min: allowed.
        let mut state = EngineState::default();
        state.trv_last_set_ms = Some(t0 - 1_200_000);
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(state.trv_exercise.active());
        assert_eq!(trv_targets(&decision), vec![5.0]);

        // A write at the very same instant: blocked (now == last).
        let mut state = EngineState::default();
        state.trv_last_set_ms = Some(t0);
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());

        // Backward clock step (last write in the future): blocked.
        let mut state = EngineState::default();
        state.trv_last_set_ms = Some(t0 + 60_000);
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        assert!(!state.trv_exercise.active());
        assert!(exercise_command(&decision).is_none());
    }

    #[test]
    fn exercise_hold_suppresses_writes_even_with_echo_lag_and_large_delta() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (mut snap, mut state) = started_exercise(t0, &config);

        // HA echo lag (observed target still 16 °C) + warm room (large delta
        // vs the 18 °C target => bypass): the hold must still suppress
        // every write.
        snap.trv_temperature = valid(16.0);
        snap.bedroom_temperature = valid(19.0);
        let decision = run_exercise_default(&snap, &mut state, t0 + 10_000, &config);
        assert!(trv_targets(&decision).is_empty(), "hold suppresses writes");
        assert_eq!(decision.desired_target, Some(5.0));
        assert!(matches!(
            state.trv_exercise.phase,
            TrvExercisePhase::Closing { .. }
        ));
    }

    #[test]
    fn exercise_step_write_bypasses_the_epsilon_even_when_observed_matches() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (mut snap, mut state) = started_exercise(t0, &config);

        // Observed target already at the step value (e.g. an external write
        // during the hold): the mid-sequence step still bypasses every write
        // gate, like the AutoRecovering resume.
        snap.trv_temperature = valid(25.0);
        let decision = run_exercise_default(&snap, &mut state, t0 + 20_000, &config);
        assert_eq!(trv_targets(&decision), vec![25.0]);
        assert!(matches!(
            state.trv_exercise.phase,
            TrvExercisePhase::Opening { .. }
        ));
    }

    #[test]
    fn exercise_resumes_cleanly_after_a_restart_mid_sequence() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);

        // Start, then simulate a restart: persist and reload the state.
        let (mut snapshot, state) = started_exercise(t0, &config);
        let json = serde_json::to_string(&state).unwrap();
        let mut restored: EngineState = serde_json::from_str(&json).unwrap();
        assert!(matches!(
            restored.trv_exercise.phase,
            TrvExercisePhase::Closing { .. }
        ));

        // Before resume_at_ms: hold, no write.
        let hold = run_exercise_default(&snapshot, &mut restored, t0 + 10_000, &config);
        assert!(trv_targets(&hold).is_empty());
        assert!(matches!(
            restored.trv_exercise.phase,
            TrvExercisePhase::Closing { .. }
        ));

        // At resume_at_ms: the 25 °C step fires.
        let step = run_exercise_default(&snapshot, &mut restored, t0 + 20_000, &config);
        assert_eq!(trv_targets(&step), vec![25.0]);
        let step_command = exercise_command(&step).expect("step after restart").clone();
        restored.confirm(&step_command, t0 + 20_000);
        snapshot.trv_temperature = valid(25.0);

        // Restart again mid-Opening: persist and reload.
        let json = serde_json::to_string(&restored).unwrap();
        let mut restored: EngineState = serde_json::from_str(&json).unwrap();
        assert!(matches!(
            restored.trv_exercise.phase,
            TrvExercisePhase::Opening { .. }
        ));

        // At the Opening resume: completion, last_done_ms, normal target.
        let done = run_exercise_default(&snapshot, &mut restored, t0 + 80_000, &config);
        assert_eq!(trv_targets(&done), vec![16.0]);
        assert_eq!(restored.trv_exercise.phase, TrvExercisePhase::Idle);
        assert_eq!(restored.trv_exercise.last_done_ms, Some(t0 + 80_000));
    }

    #[test]
    fn exercise_hold_survives_a_backward_clock_step() {
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let (snapshot, mut state) = started_exercise(t0, &config);

        // Clock steps back below resume_at_ms: hold, no panic, phase kept.
        let earlier = t0 - 60_000; // Sunday 11:59
        let decision = run_exercise_default(&snapshot, &mut state, earlier, &config);
        assert!(trv_targets(&decision).is_empty());
        match state.trv_exercise.phase {
            TrvExercisePhase::Closing { resume_at_ms } => {
                assert_eq!(resume_at_ms, t0 + 20_000)
            }
            other => panic!("phase must be kept, got {other:?}"),
        }

        // The clock catches up: the step fires at resume_at_ms.
        let step = run_exercise_default(&snapshot, &mut state, t0 + 20_000, &config);
        assert_eq!(trv_targets(&step), vec![25.0]);
    }

    #[test]
    fn exercise_disabled_flag_emits_zero_exercise_commands() {
        let config = exercise_config(false);
        let mut state = EngineState::default();
        for minute in 0..30 {
            let decision =
                run_exercise_default(&snapshot(), &mut state, sunday_ms(12, minute), &config);
            assert!(exercise_command(&decision).is_none(), "minute {minute}");
            assert!(trv_targets(&decision).is_empty(), "minute {minute}");
            assert!(!state.trv_exercise.active(), "minute {minute}");
        }
        assert_eq!(state.trv_exercise, TrvExerciseState::default());
    }

    #[test]
    fn exercise_commands_are_trv_domain_zero_cost_with_confirmation() {
        // Shadow mode (no control domain enabled) drops these at the
        // executor (ha/executor.rs gates every command on its domain, tested
        // there for the `trv` domain); the domain level guarantees the
        // properties that gate and the quota accounting rely on.
        let config = exercise_config(true);
        let t0 = sunday_ms(12, 0);
        let mut state = EngineState::default();
        let decision = run_exercise_default(&snapshot(), &mut state, t0, &config);
        let command = exercise_command(&decision).expect("exercise start");
        assert_eq!(command.domain, ControlDomain::Trv);
        assert_eq!(command.vicare_cost(), 0);
        assert!(matches!(
            command.confirmation,
            Some(Confirmation::TrvTarget(5.0))
        ));
        assert!(!command.frost_bypass);
    }

    // --- Cold-start guard (incident 28/12): bedroom_is_rising ----------------

    use super::bedroom_is_rising;
    use crate::domain::types::TempSample;

    /// Plain UTC timestamp helper (the guard only reasons about elapsed
    /// milliseconds, never about local time).
    fn utc_ms(year: i32, month: u32, day: u32, hour: u32, minute: u32) -> i64 {
        match chrono::Utc
            .with_ymd_and_hms(year, month, day, hour, minute, 0)
            .single()
        {
            Some(value) => value.timestamp_millis(),
            None => panic!("test timestamp must exist"),
        }
    }

    /// Builds a state whose `temp_samples` are exactly `samples`. Window and
    /// threshold literals in these tests are deliberately independent of the
    /// production constants (`30 * MINUTE_MS`, `0.4`) so that a mutated
    /// constant cannot move the goalposts.
    fn rising_state(samples: &[(&str, i64, f64)]) -> EngineState {
        let mut state = EngineState::default();
        for (key, ts_ms, temp_c) in samples {
            state
                .temp_samples
                .push(TempSample::new(*key, *ts_ms, *temp_c));
        }
        state
    }

    /// Empty history (cold boot, unit tests without samples): no anchor, so
    /// the guard is inactive and the pre-guard safety behaviour is preserved.
    #[test]
    fn bedroom_is_rising_empty_history_is_false() {
        let state = EngineState::default();
        assert!(!bedroom_is_rising(&state, 20.0, NOW));
    }

    /// Window edge: a sample exactly 30 min old is still inside the window
    /// (`age <= ANOMALY_RISE_WINDOW_MS`); one 1 ms older is outside.
    #[test]
    fn bedroom_is_rising_window_edge_is_inclusive() {
        let at_edge = rising_state(&[("chambre", NOW - 30 * MINUTE_MS, 13.5)]);
        assert!(bedroom_is_rising(&at_edge, 14.0, NOW));
        let one_ms_too_old = rising_state(&[("chambre", NOW - 30 * MINUTE_MS - 1, 13.5)]);
        assert!(!bedroom_is_rising(&one_ms_too_old, 14.0, NOW));
        let recent = rising_state(&[("chambre", NOW - 5 * MINUTE_MS, 13.5)]);
        assert!(bedroom_is_rising(&recent, 14.0, NOW));
    }

    /// Future-dated samples (backward clock step) are ignored; a sample at
    /// exactly `now_ms` is valid.
    #[test]
    fn bedroom_is_rising_future_samples_are_ignored() {
        let future = rising_state(&[("chambre", NOW + 1, 13.5)]);
        assert!(!bedroom_is_rising(&future, 14.0, NOW));
        let at_now = rising_state(&[("chambre", NOW, 13.5)]);
        assert!(bedroom_is_rising(&at_now, 14.0, NOW));
    }

    /// Non-finite sample temperatures are ignored, even when they would be
    /// the earliest anchor in the window.
    #[test]
    fn bedroom_is_rising_non_finite_samples_are_ignored() {
        let nan_only = rising_state(&[("chambre", NOW - 5 * MINUTE_MS, f64::NAN)]);
        assert!(!bedroom_is_rising(&nan_only, 14.0, NOW));
        let nan_earliest = rising_state(&[
            ("chambre", NOW - 20 * MINUTE_MS, f64::NAN),
            ("chambre", NOW - 5 * MINUTE_MS, 13.5),
        ]);
        assert!(bedroom_is_rising(&nan_earliest, 14.0, NOW));
    }

    /// Only `chambre` samples anchor the bedroom rise; other sensor keys are
    /// ignored even when they are earlier.
    #[test]
    fn bedroom_is_rising_ignores_other_sensor_keys() {
        let wrong_key = rising_state(&[("salon", NOW - 5 * MINUTE_MS, 13.5)]);
        assert!(!bedroom_is_rising(&wrong_key, 14.0, NOW));
        let wrong_key_earlier = rising_state(&[
            ("salon", NOW - 20 * MINUTE_MS, 20.0),
            ("chambre", NOW - 5 * MINUTE_MS, 13.5),
        ]);
        assert!(bedroom_is_rising(&wrong_key_earlier, 14.0, NOW));
    }

    /// Threshold boundary: exactly +0.4 °C counts (`>=`), +0.39 °C does not;
    /// a flat or cooling room never counts.
    #[test]
    fn bedroom_is_rising_threshold_boundary() {
        let state = rising_state(&[("chambre", NOW - 5 * MINUTE_MS, 13.5)]);
        // 13.9 - 13.5 == 0.4 >= ANOMALY_MIN_RISE_C (0.4).
        assert!(bedroom_is_rising(&state, 13.9, NOW));
        assert!(!bedroom_is_rising(&state, 13.89, NOW));
        assert!(bedroom_is_rising(&state, 14.25, NOW));
        assert!(!bedroom_is_rising(&state, 13.5, NOW));
        assert!(!bedroom_is_rising(&state, 13.4, NOW));
    }

    /// IEEE-754 regression: real Aqara +0.4 °C pairs subtract to
    /// 0.3999999999999986 < 0.4_f64 in f64. Without `ANOMALY_RISE_EPSILON_C`
    /// the guard silently rejects ~40 % of genuine +0.4 °C rises. These
    /// pairs must all read as rising; a +0.39 °C rise must not.
    #[test]
    fn bedroom_is_rising_handles_ieee754_0_4_c_pairs() {
        for (anchor, current) in [
            (13.8_f64, 14.2_f64),
            (16.0, 16.4),
            (16.6, 17.0),
            (16.8, 17.2),
            (17.0, 17.4),
        ] {
            let state = rising_state(&[("chambre", NOW - 5 * MINUTE_MS, anchor)]);
            assert!(
                bedroom_is_rising(&state, current, NOW),
                "{anchor} -> {current} (+0.4 °C) must read as rising"
            );
        }
        // +0.39 °C is below the threshold even with the epsilon.
        let state = rising_state(&[("chambre", NOW - 5 * MINUTE_MS, 16.0)]);
        assert!(!bedroom_is_rising(&state, 16.39, NOW));

        // Exact boundary: `current - anchor == 0.4 - 1e-9` must still count
        // (`>=`), killing any `>=` -> `>` mutant on the relaxed threshold.
        // Using anchor = 0.0 makes the subtraction exact in f64.
        let boundary = 0.4_f64 - 1e-9_f64;
        let state = rising_state(&[("chambre", NOW - 5 * MINUTE_MS, 0.0)]);
        assert!(
            bedroom_is_rising(&state, boundary, NOW),
            "exact threshold boundary must count (>=, not >)"
        );
    }

    /// The anchor is the EARLIEST valid sample, not the minimum temperature:
    /// a dip-then-bounce back to baseline must not read as a rise.
    #[test]
    fn bedroom_is_rising_dip_then_bounce_is_false() {
        let state = rising_state(&[
            ("chambre", NOW - 20 * MINUTE_MS, 16.0),
            ("chambre", NOW - 10 * MINUTE_MS, 15.4),
            ("chambre", NOW - 5 * MINUTE_MS, 15.9),
        ]);
        // Earliest anchor 16.0 => 15.9 - 16.0 = -0.1. A minimum-temperature
        // anchor (15.4) would wrongly report +0.5.
        assert!(!bedroom_is_rising(&state, 15.9, NOW));
    }

    /// Earliest-sample selection, both directions: the earliest sample in the
    /// window wins over later ones, whatever their temperatures.
    #[test]
    fn bedroom_is_rising_uses_the_earliest_sample_in_the_window() {
        let earlier_low = rising_state(&[
            ("chambre", NOW - 20 * MINUTE_MS, 13.5),
            ("chambre", NOW - 5 * MINUTE_MS, 14.5),
        ]);
        assert!(bedroom_is_rising(&earlier_low, 14.0, NOW));
        let earlier_high = rising_state(&[
            ("chambre", NOW - 20 * MINUTE_MS, 14.5),
            ("chambre", NOW - 5 * MINUTE_MS, 13.5),
        ]);
        assert!(!bedroom_is_rising(&earlier_high, 14.0, NOW));
    }

    /// Extreme timestamps (backward clock step, i64 extremes) never panic and
    /// never anchor: the age computation uses `checked_sub`.
    #[test]
    fn bedroom_is_rising_extreme_timestamps_are_safe() {
        let far_past = rising_state(&[("chambre", i64::MIN, 13.5)]);
        assert!(!bedroom_is_rising(&far_past, 14.0, NOW));
        let far_future = rising_state(&[("chambre", i64::MAX, 13.5)]);
        assert!(!bedroom_is_rising(&far_future, 14.0, NOW));
    }

    /// Dec 28 incident replay: empty-house cold start, bedroom
    /// 13.6 → 14.0 → 15.0 → 15.8 °C across 09:00–09:45 UTC (still rising at
    /// 10:00), boiler ≥ 32 °C, burner on, pump on, TRV set 25 °C, TRV
    /// internal sensor below the 18 °C floor the whole time. Every other
    /// anomaly-shape condition holds at every tick, so without the
    /// cold-start guard the shape would accumulate hot time and falsely lock
    /// the valve (the incident fired at 09:39). With the guard the ≥ 0.4 °C
    /// net rise over the last 30 min suppresses the shape: the state stays
    /// `Normal` at every tick and the radiator is never cut to 5 °C.
    #[test]
    fn cold_start_rising_bedroom_never_locks_the_valve() {
        let t0900 = utc_ms(2026, 12, 28, 9, 0);
        let mut state = EngineState::default();
        // Overnight pre-history (the daemon samples every cycle): the
        // cold-soaked house was still near 13 °C before the heating picked up.
        state.record_temp_sample(TempSample::new("chambre", t0900 - 30 * MINUTE_MS, 13.0));
        state.record_temp_sample(TempSample::new("chambre", t0900 - 15 * MINUTE_MS, 13.3));

        // (time, bedroom °C, TRV internal °C) — boiler hot (40 °C) throughout.
        let ticks = [
            (t0900, 13.6, 13.6),
            (t0900 + 15 * MINUTE_MS, 14.0, 14.2),
            (t0900 + 30 * MINUTE_MS, 15.0, 15.0),
            (t0900 + 45 * MINUTE_MS, 15.8, 15.6),
            (t0900 + 60 * MINUTE_MS, 16.1, 16.0),
        ];
        for (now_ms, bedroom, trv_current) in ticks {
            let mut snap = anomaly_snapshot();
            snap.bedroom_temperature = valid(bedroom);
            snap.trv_current_temperature = valid(trv_current);
            state.record_temp_sample(TempSample::new("chambre", now_ms, bedroom));
            let decision = evaluate_anomaly(&snap, &mut state, now_ms, &[]);
            assert!(
                matches!(state.valve_lock, ValveLockState::Normal),
                "rising cold start must stay Normal at {now_ms}, got {:?}",
                state.valve_lock
            );
            assert!(!decision.anomaly_active);
            assert!(!has_alert(&decision, "trv_valve_locked"));
            assert!(
                !has_target(&decision, 5.0),
                "radiator must never be cut to 5 °C at {now_ms}"
            );
        }
    }

    /// Control replay: a flat-then-cooling bedroom (13.6 → 13.4 °C) shows no
    /// rise, so the guard stays inactive and the valve still locks after 70
    /// minutes of effective hot-boiler-and-burner anomaly — the guard must
    /// not neuter the safety.
    #[test]
    fn flat_or_cooling_bedroom_still_locks_after_70_minutes() {
        let t0900 = utc_ms(2026, 12, 28, 9, 0);
        let mut state = EngineState::default();
        let mut lock_decision = None;
        for step in 0..24_i64 {
            let now_ms = t0900 + step * 5 * MINUTE_MS;
            let bedroom = if step < 6 { 13.6 } else { 13.4 };
            let mut snap = anomaly_snapshot();
            snap.bedroom_temperature = valid(bedroom);
            snap.trv_current_temperature = valid(13.8);
            state.record_temp_sample(TempSample::new("chambre", now_ms, bedroom));
            let decision = evaluate_anomaly(&snap, &mut state, now_ms, &[]);
            if has_alert(&decision, "trv_valve_locked") {
                lock_decision = Some(decision);
                break;
            }
        }
        let decision = lock_decision.expect("a flat/cooling room must still lock");
        assert!(matches!(state.valve_lock, ValveLockState::Locked { .. }));
        assert!(has_target(&decision, 5.0), "the lock cuts demand to 5 °C");
        assert!(decision.alerts.iter().any(|alert| {
            alert.key == "trv_valve_locked" && alert.severity == Severity::Critical
        }));
    }

    // --- Incident 01–02/01/2027: valve_lock false positives (16/16) ----------
    // All boundary literals below are hard-coded (60_000 ms/min, 900_000 ms
    // cold reset, 2_100_000 ms recovery, 4_200_000 ms lock, 32.0 °C boiler,
    // 0.4 °C rise) so a mutated constant cannot move the goalposts.

    /// Kleene logic: a hot boiler with the burner definitively off is NOT an
    /// effective hot anomaly — `full` stays false and the state stays Normal.
    #[test]
    fn anomaly_full_requires_burner_on() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(40.0);
        snap.burner = valid(false);
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// Kleene logic: a hot boiler with an unavailable burner yields
    /// `hot = None` — from `Normal` the state stays `Normal`; from
    /// `Suspecting` the counter pauses (no increment, no reset) even past
    /// the 15-minute cold-reset threshold.
    #[test]
    fn anomaly_hot_is_none_when_burner_unavailable_and_boiler_hot() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(40.0);
        snap.burner = SensorReading::Unavailable;

        // From Normal: hot = None => full = false => stays Normal.
        let mut state = EngineState::default();
        let decision = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        assert!(!decision.anomaly_active);
        assert!(matches!(state.valve_lock, ValveLockState::Normal));

        // From Suspecting: hot = None pauses the counter — no increment and
        // no reset, even when the pause exceeds 15 minutes (900_000 ms).
        let mut state = EngineState {
            valve_lock: ValveLockState::Suspecting {
                anomaly_since_ms: NOW - 600_000,
                accumulated_hot_ms: 600_000,
                last_hot_boiler_ms: Some(NOW - 60_000),
                last_recovery_ms: None,
            },
            trv_last_eval_ms: Some(NOW - 60_000),
            ..EngineState::default()
        };
        let _ = evaluate_anomaly(&snap, &mut state, NOW, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 600_000),
            other => panic!("expected Suspecting, got {other:?}"),
        }
        // 20 minutes later (well past the 15 min cold-reset threshold):
        // still paused, still no reset.
        let _ = evaluate_anomaly(&snap, &mut state, NOW + 20 * 60_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 600_000),
            other => panic!("expected Suspecting, got {other:?}"),
        }
    }

    /// Kleene logic: an unavailable boiler with the burner definitively off
    /// yields `hot = Some(false)` — the cold/off reset applies: retained
    /// under 15 minutes, reset to zero at 15 minutes continuous.
    #[test]
    fn anomaly_hot_is_false_when_burner_off_and_boiler_unavailable() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = SensorReading::Unavailable;
        snap.burner = valid(false);
        let mut state = EngineState {
            valve_lock: ValveLockState::Suspecting {
                anomaly_since_ms: NOW - 600_000,
                accumulated_hot_ms: 600_000,
                last_hot_boiler_ms: Some(NOW),
                last_recovery_ms: None,
            },
            trv_last_eval_ms: Some(NOW),
            ..EngineState::default()
        };
        // 14m59s of continuous burner-off: retained.
        let _ = evaluate_anomaly(&snap, &mut state, NOW + 899_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 600_000),
            other => panic!("expected Suspecting, got {other:?}"),
        }
        // 15m00s: reset to zero.
        let _ = evaluate_anomaly(&snap, &mut state, NOW + 900_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 0),
            other => panic!("expected Suspecting, got {other:?}"),
        }
    }

    /// Burner off (with a hot boiler) for exactly 15 minutes resets the
    /// effective hot time: retained at 14m59s (899_000 ms), reset at 15m00s
    /// (900_000 ms). Hard literals kill any `<`/`<=` mutant on
    /// `COLD_RESET_MS`.
    #[test]
    fn burner_off_for_fifteen_minutes_resets_effective_hot_time() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(40.0);
        snap.burner = valid(false);
        let mut state = EngineState {
            valve_lock: ValveLockState::Suspecting {
                anomaly_since_ms: NOW - 600_000,
                accumulated_hot_ms: 600_000,
                last_hot_boiler_ms: Some(NOW),
                last_recovery_ms: None,
            },
            trv_last_eval_ms: Some(NOW),
            ..EngineState::default()
        };
        let _ = evaluate_anomaly(&snap, &mut state, NOW + 899_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 600_000, "14m59s must retain"),
            other => panic!("expected Suspecting, got {other:?}"),
        }
        let _ = evaluate_anomaly(&snap, &mut state, NOW + 900_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 0, "15m00s must reset"),
            other => panic!("expected Suspecting, got {other:?}"),
        }
    }

    /// Burner short-cycling (3 min ON / 4 min OFF) with an 11 min OFF gap on
    /// a hot boiler: OFF gaps shorter than 15 min retain the accumulated hot
    /// time with zero inflation, and continuous ON eventually locks at
    /// 70 min (4_200_000 ms) on a flat bedroom.
    #[test]
    fn burner_cycling_with_11_min_off_gap_still_accumulates() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(40.0);
        let mut state = EngineState::default();
        let t0 = NOW;

        // 3 min ON → Suspecting, accumulated = 3 min.
        snap.burner = valid(true);
        let _ = evaluate_anomaly(&snap, &mut state, t0, &[]);
        let _ = evaluate_anomaly(&snap, &mut state, t0 + 3 * 60_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 3 * 60_000),
            other => panic!("expected Suspecting, got {other:?}"),
        }

        // 4 min OFF → retained (4 < 15), zero inflation.
        snap.burner = valid(false);
        let _ = evaluate_anomaly(&snap, &mut state, t0 + 7 * 60_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 3 * 60_000, "OFF gap must not inflate"),
            other => panic!("expected Suspecting, got {other:?}"),
        }

        // 11 min OFF gap (last hot was t0+3min; at t0+14min the gap is
        // 11 min < 15 min) → still retained.
        let _ = evaluate_anomaly(&snap, &mut state, t0 + 14 * 60_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(
                *accumulated_hot_ms,
                3 * 60_000,
                "11 min OFF gap must retain"
            ),
            other => panic!("expected Suspecting, got {other:?}"),
        }

        // Burner back ON → accumulation resumes from the retained value.
        snap.burner = valid(true);
        let _ = evaluate_anomaly(&snap, &mut state, t0 + 17 * 60_000, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(
                *accumulated_hot_ms,
                6 * 60_000,
                "ON resumes from retained value"
            ),
            other => panic!("expected Suspecting, got {other:?}"),
        }

        // Continuous ON from 6 min → AutoRecovering at 35 min (resumes
        // 20 s later, second recovery blocked by the 1 h interval), then
        // locks at 70 min total.
        let mut locked = false;
        for minute in 18..200 {
            let now_ms = t0 + minute * 60_000;
            let _ = evaluate_anomaly(&snap, &mut state, now_ms, &[]);
            if matches!(&state.valve_lock, ValveLockState::Locked { .. }) {
                locked = true;
                break;
            }
        }
        assert!(locked, "continuous ON must eventually lock at 70 min");
    }

    /// Incident 02/01/2027 05:42 replay: 30 min burner OFF post-DHW on a
    /// residual hot boiler (≥ 40 °C), then only 11.6 min ON across
    /// 2 min / 9 min / 0.6 min bursts. The 30 min OFF resets any prior
    /// accumulation (≥ 15 min) and 11.6 min ON never reaches the 35 min
    /// recovery threshold — zero AutoRecovering, zero Locked, zero 5 °C
    /// pulse.
    #[test]
    fn replay_jan02_0542_post_dhw_pause_does_not_lock() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(40.0);
        let mut state = EngineState::default();
        let t0 = NOW;

        // 30 min burner OFF post-DHW: from Normal this never even enters
        // Suspecting (full = false because burner is off).
        snap.burner = valid(false);
        for minute in 0..30 {
            let decision = evaluate_anomaly(&snap, &mut state, t0 + minute * 60_000, &[]);
            assert!(!decision.anomaly_active, "OFF minute {minute}");
            assert!(matches!(state.valve_lock, ValveLockState::Normal));
        }

        // 11.6 min ON across 2 min / 9 min / 0.6 min bursts — well under the
        // 35 min recovery threshold (2_100_000 ms).
        snap.burner = valid(true);
        let bursts = [2.0_f64, 9.0, 0.6];
        let mut elapsed_ms = 30 * 60_000_i64;
        for burst_min in bursts {
            let burst_ms = (burst_min * 60_000.0) as i64;
            let steps = (burst_ms / 60_000).max(1);
            for step in 0..steps {
                let now_ms = t0 + elapsed_ms + step * 60_000;
                let decision = evaluate_anomaly(&snap, &mut state, now_ms, &[]);
                assert!(
                    !matches!(state.valve_lock, ValveLockState::AutoRecovering { .. }),
                    "never AutoRecovering at {now_ms}"
                );
                assert!(
                    !matches!(state.valve_lock, ValveLockState::Locked { .. }),
                    "never Locked at {now_ms}"
                );
                assert!(!has_target(&decision, 5.0), "no 5 °C pulse at {now_ms}");
            }
            elapsed_ms += burst_ms;
        }
        // Total ON = 11.6 min = 696_000 ms < 2_100_000 ms recovery threshold.
        assert!(elapsed_ms - 30 * 60_000 < 2_100_000);
    }

    /// Incident 02/01/2027 16:35 replay: only 6.3 min burner ON across 3
    /// bursts while the chambre rises 12.4 → 12.6 → 12.8 → 13.0 °C. The
    /// rising-bedroom guard (≥ 0.4 °C over 30 min) suppresses the anomaly
    /// shape — zero 5 °C pulse, returns to Normal.
    #[test]
    fn replay_jan02_1635_short_cycling_does_not_pulse() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(40.0);
        snap.burner = valid(true);
        let mut state = EngineState::default();
        let t0 = NOW;

        // Chambre rising: 12.4 → 12.6 → 12.8 → 13.0 °C across the bursts.
        // Each step is +0.2 °C; over the 30 min window the net rise reaches
        // +0.6 °C ≥ 0.4 °C, so the cold-start guard suppresses the shape.
        let ticks = [
            (0_i64, 12.4_f64),
            (2 * 60_000, 12.6),
            (4 * 60_000, 12.8),
            (6 * 60_000 + 18_000, 13.0),
        ];
        for (offset_ms, bedroom) in ticks {
            let now_ms = t0 + offset_ms;
            snap.bedroom_temperature = valid(bedroom);
            snap.trv_current_temperature = valid(bedroom + 1.0);
            state.record_temp_sample(TempSample::new("chambre", now_ms, bedroom));
            let decision = evaluate_anomaly(&snap, &mut state, now_ms, &[]);
            assert!(
                !has_target(&decision, 5.0),
                "no 5 °C pulse at offset {offset_ms}"
            );
            assert!(
                !matches!(state.valve_lock, ValveLockState::Locked { .. }),
                "never Locked at offset {offset_ms}"
            );
        }
        // 6.3 min ON total — far below the 35 min recovery threshold.
        assert!(matches!(state.valve_lock, ValveLockState::Normal));
    }

    /// Incident worst cases 01/01/2027 21:00 and 02/01/2027 04:21 replay:
    /// 28.6 min and 29.7 min of sliding rising(0.4 °C) bedroom — the
    /// cold-start guard (≥ 0.4 °C over 30 min) suppresses the anomaly shape
    /// throughout — zero 5 °C pulse, zero Locked.
    #[test]
    fn replay_jan01_2100_and_jan02_0421_worst_cases_do_not_pulse() {
        for (label, total_min) in [("01-01 21:00", 28.6_f64), ("01-02 04:21", 29.7_f64)] {
            let mut snap = anomaly_snapshot();
            snap.boiler_temperature = valid(40.0);
            snap.burner = valid(true);
            let mut state = EngineState::default();
            let t0 = NOW;

            // Sliding rising bedroom: +0.4 °C spread across the window so
            // that at every tick the earliest sample in the 30 min window
            // shows a net rise ≥ 0.4 °C.
            let steps = (total_min * 2.0) as i64; // one tick per 30 s
            for step in 0..=steps {
                let offset_ms = step * 30_000;
                let progress = step as f64 / steps as f64;
                let bedroom = 12.0 + 0.4 * progress + 0.4; // always ≥ +0.4 vs anchor
                snap.bedroom_temperature = valid(bedroom);
                snap.trv_current_temperature = valid(bedroom + 1.0);
                state.record_temp_sample(TempSample::new("chambre", t0 + offset_ms, bedroom));
                let decision = evaluate_anomaly(&snap, &mut state, t0 + offset_ms, &[]);
                assert!(
                    !has_target(&decision, 5.0),
                    "{label}: no 5 °C pulse at step {step}"
                );
                assert!(
                    !matches!(state.valve_lock, ValveLockState::Locked { .. }),
                    "{label}: never Locked at step {step}"
                );
            }
        }
    }

    /// Auto-recovery grants a 35 min window to prove warming: after
    /// `AutoRecovering` triggers at 35 min burner ON (2_100_000 ms) and
    /// resumes at 25 °C, a +0.4 °C bedroom rise over the following minutes
    /// trips the cold-start guard and returns the state to `Normal` — the
    /// total ON time stays under 70 min (4_200_000 ms), so `Locked` is
    /// never reached.
    #[test]
    fn auto_recovery_grants_35_minutes_to_prove_warming() {
        let mut snap = anomaly_snapshot();
        snap.boiler_temperature = valid(40.0);
        snap.burner = valid(true);
        let mut state = EngineState::default();
        let t0 = NOW;

        // 35 min continuous ON on a flat bedroom → AutoRecovering.
        let _ = evaluate_anomaly(&snap, &mut state, t0, &[]);
        let recovery_ms = t0 + 35 * 60_000;
        let decision = evaluate_anomaly(&snap, &mut state, recovery_ms, &[]);
        assert!(
            matches!(state.valve_lock, ValveLockState::AutoRecovering { .. }),
            "35 min ON must trigger AutoRecovering"
        );
        assert!(has_target(&decision, 5.0));

        // Resume 20 s later at 25 °C → back to Suspecting with 35 min kept.
        let resume_ms = recovery_ms + 20_000;
        let decision = evaluate_anomaly(&snap, &mut state, resume_ms, &[]);
        assert!(has_target(&decision, 25.0));
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 35 * 60_000),
            other => panic!("expected Suspecting after resume, got {other:?}"),
        }

        // The bedroom now warms: record an anchor sample at the resume
        // temperature, then step up by the real-world +0.4 °C (16.0 → 16.4).
        // Without the IEEE-754 epsilon this pair subtracts to
        // 0.3999999999999986 < 0.4_f64 and the guard would stay blind; with
        // `ANOMALY_RISE_EPSILON_C` it correctly trips the rising guard
        // (≥ 0.4 °C over 30 min) → Normal, well before the 70 min lock.
        let anchor_ms = resume_ms + 60_000;
        snap.bedroom_temperature = valid(16.0);
        state.record_temp_sample(TempSample::new("chambre", anchor_ms, 16.0));
        let _ = evaluate_anomaly(&snap, &mut state, anchor_ms, &[]);

        // +0.4 °C step 5 min later: rise from the anchor = 0.4 (modulo f64).
        let warm_ms = anchor_ms + 5 * 60_000;
        snap.bedroom_temperature = valid(16.4);
        snap.trv_current_temperature = valid(17.4);
        state.record_temp_sample(TempSample::new("chambre", warm_ms, 16.4));
        let decision = evaluate_anomaly(&snap, &mut state, warm_ms, &[]);
        assert!(
            matches!(state.valve_lock, ValveLockState::Normal),
            "rising bedroom must clear the suspicion"
        );
        assert!(!has_target(&decision, 5.0));

        // Total ON time: 35 min + ~6 min = ~41 min < 70 min — never Locked.
        assert!(!matches!(state.valve_lock, ValveLockState::Locked { .. }));
    }
}
