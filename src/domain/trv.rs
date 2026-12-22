//! Bedroom radiator-valve control and valve-lock safety.
//!
//! This module is a pure actuator: it reads a snapshot and persistent state,
//! then returns proposed commands. In particular, proposing a write never
//! advances a confirmed cooldown; the executor must call `EngineState::confirm`
//! after a successful write.

use super::model::{EngineState, WorldSnapshot};
use super::types::{
    Alert, Command, CommandAction, Confirmation, ControlDomain, DomainEvent, HelperValue,
    SensorReading, SensorValue, Severity, ValveLockState, VicareMode,
};
use chrono::Timelike;
use chrono_tz::Europe::Paris;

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

const PUITS_EMERGENCY_STARTS: u64 = 5;
const PUITS_OPEN_LIMIT_C: f64 = 19.0;
const PUITS_CLOSED_LIMIT_C: f64 = 18.5;
const PUITS_WINDOW_START_MIN: u32 = 8 * 60;
const PUITS_WINDOW_END_MIN: u32 = 21 * 60 + 30;

const LOW_VOLTAGE_MV: f64 = 2_350.0;
const CALIBRATION_DELAY_MS: i64 = 15 * 60_000;
const ALERT_REPEAT_MS: i64 = 24 * 60 * 60_000;

const ANOMALY_MIN_TRV_SET_C: f64 = 24.0;
const ANOMALY_MIN_BOILER_C: f64 = 32.0;
const ANOMALY_BEDROOM_MARGIN_C: f64 = 0.5;
const ANOMALY_CURRENT_OFFSET_C: f64 = 1.5;
const ANOMALY_CURRENT_FLOOR_C: f64 = 18.0;
const RECOVERY_HOT_MS: i64 = 15 * 60_000;
const LOCK_HOT_MS: i64 = 35 * 60_000;
const COLD_RESET_MS: i64 = 10 * 60_000;
const RECOVERY_RESUME_MS: i64 = 20_000;
const RECOVERY_INTERVAL_MS: i64 = 60 * 60_000;
const RECOVERY_CLOSED_TARGET_C: f64 = 5.0;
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

/// Evaluate with the production default: normal heat-dump mode is disabled.
///
/// `DomainConfig` is deliberately not an input to the engine's TRV call.  The
/// explicit helper below is the only way to enable `puits_normal`, which keeps
/// the default safe for callers that do not have configuration available.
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
        false,
    )
}

/// Evaluate with an explicit `puits_normal` opt-in for configuration adapters
/// and focused tests.  Emergency heat dump remains governed by its own gates.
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
        puits_normal_enabled,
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
    puits_normal_enabled: bool,
) -> TrvDecision {
    let previous_eval_ms = state.trv_last_eval_ms;
    let previous_zone_home = state.last_zone_home;
    let current_zone_home = read_value(&snapshot.zone_home);
    let away = is_away(snapshot, state);
    let returned_home =
        is_returning_home(previous_zone_home, current_zone_home, state, snapshot, away);
    let target = finite_option(bedroom_target);
    let temperature = read_finite(&snapshot.bedroom_temperature);
    let anomaly = anomaly_input(snapshot, state, target, heating_active);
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
        || read_value(&snapshot.security_valve_locked) == Some(true);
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
        puits_normal_enabled,
        &lock_update,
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
    if let Some(command) = external_temperature_command(snapshot, state, now_ms) {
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
    match read_value(&snapshot.absence_forced) {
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

/// Read a sensor without converting any failure mode into a numeric default.
fn read_value<T: Clone>(reading: &SensorReading<T>) -> Option<T> {
    match reading {
        SensorReading::Valid(value) => Some(value.clone()),
        SensorReading::Unavailable
        | SensorReading::Unknown
        | SensorReading::NullAttribute
        | SensorReading::ParseError(_) => None,
    }
}

fn read_finite(reading: &SensorReading<f64>) -> Option<f64> {
    match read_value(reading) {
        Some(value) if value.is_finite() => Some(value),
        Some(_) | None => None,
    }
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
    match read_finite(&snapshot.trv_temperature) {
        Some(value) => Some(value),
        None => finite_option(state.trv_last_target_c),
    }
}

fn last_set_ms(snapshot: &WorldSnapshot, state: &EngineState) -> Option<i64> {
    let observed = read_value(&snapshot.trv_last_set_ms);
    match (state.trv_last_set_ms, observed) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(left), None) => Some(left),
        (None, Some(right)) => Some(right),
        (None, None) => None,
    }
}

fn is_frost(snapshot: &WorldSnapshot) -> bool {
    read_value(&snapshot.frost_protection) == Some(true) || snapshot.any_frost_risk()
}

fn is_away(snapshot: &WorldSnapshot, state: &EngineState) -> bool {
    let forced = read_value(&snapshot.absence_forced);
    if forced == Some(true) {
        return true;
    }
    if let Some(count) = read_value(&snapshot.zone_home) {
        return count == 0;
    }
    if read_value(&snapshot.house_empty_since_ms).is_some() {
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
        None => read_value(&snapshot.absence_forced) == Some(false),
    }
}

fn paris_local(now_ms: i64) -> Option<chrono::DateTime<chrono_tz::Tz>> {
    let utc = chrono::DateTime::from_timestamp_millis(now_ms)?;
    Some(utc.with_timezone(&Paris))
}

fn paris_minutes(now_ms: i64) -> Option<u32> {
    let local = paris_local(now_ms)?;
    Some(local.hour() * 60 + local.minute())
}

fn same_paris_date(left_ms: i64, right_ms: i64) -> bool {
    match (paris_local(left_ms), paris_local(right_ms)) {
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
    /// All non-boiler conditions.  Keeping this separate from `hot` lets a
    /// short cold boiler pause retain the existing suspicion.
    shape: bool,
    hot: Option<bool>,
    full: bool,
}

fn anomaly_input(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    bedroom_target: Option<f64>,
    heating_active: Option<bool>,
) -> AnomalyInput {
    let bedroom = read_finite(&snapshot.bedroom_temperature);
    let trv_set = current_target(snapshot, state);
    let trv_current = read_finite(&snapshot.trv_current_temperature);
    let boiler = read_finite(&snapshot.boiler_temperature);
    let pump_on = read_value(&snapshot.circulation_pump) == Some(true);
    let dhw_off = read_value(&snapshot.dhw_charging) == Some(false);
    let mode_allows_heat = match read_value(&snapshot.vicare_mode) {
        Some(VicareMode::Dhw) => false,
        Some(VicareMode::DhwAndHeating)
        | Some(VicareMode::ForcedNormal)
        | Some(VicareMode::ForcedReduced)
        | Some(VicareMode::Standby)
        | None => true,
    };
    let hot = boiler.map(|value| value >= ANOMALY_MIN_BOILER_C);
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
        DomainEvent::EcsBoost1h | DomainEvent::EcsBoostCancel => false,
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
    let current_ok = match read_finite(&snapshot.trv_current_temperature) {
        Some(value) => value > REARM_CURRENT_C,
        None => false,
    };
    let bedroom_ok = match read_finite(&snapshot.bedroom_temperature) {
        Some(value) => value > REARM_BEDROOM_C,
        None => false,
    };
    let battery_replaced = previous_battery_pct
        .is_some_and(|previous| previous <= REARM_BATTERY_PERCENT)
        && read_finite(&snapshot.trv_battery)
            .is_some_and(|current| current > REARM_BATTERY_PERCENT);
    current_ok || bedroom_ok || battery_replaced
}

/// Advance the persistent valve safety state without sleeping or doing I/O.
///
/// Invariants: only boiler samples at or above 32°C add effective hot time;
/// a cold gap shorter than ten minutes retains it, while a continuous gap at
/// or above ten minutes clears it.  Auto-recovery is a timestamped,
/// non-blocking state, and `Locked` has no wall-clock rearm path.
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
    if let Some(current) = read_finite(&snapshot.trv_battery) {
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
                    reason: "35 minutes of effective hot-boiler anomaly".to_owned(),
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

struct ControlDecision {
    desired_target: Option<f64>,
    demand: bool,
    command: Option<Command>,
}

#[allow(clippy::too_many_arguments)]
fn build_control(
    snapshot: &WorldSnapshot,
    state: &EngineState,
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
) -> ControlDecision {
    // Invariant: the persistent demand bit is the previous open/closed
    // actuator state used by the two hysteresis thresholds.  The observed
    // setpoint is used for write comparison, not as a second demand state.
    let currently_open = state.trv_open_demand;
    let (mut desired_target, mut demand) =
        normal_control(target, temperature, currently_open, aeration_active, frost);
    let emergency = starts_last_hour >= PUITS_EMERGENCY_STARTS
        && in_puits_window(now_ms)
        && !away
        && !locked
        && !aeration_active;
    let normal_puits = puits_normal_enabled
        && heating_active == Some(true)
        && !away
        && !locked
        && !aeration_active;
    let puits_active = emergency || normal_puits;

    if lock_update.force_target.is_none() && puits_active && !frost && !aeration_active {
        match temperature {
            Some(value) => {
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
    let bypass = frost || locked || aeration_active || large_delta || lock_update.force_write;
    let reason = if lock_update.force_target.is_some() {
        "valve-lock safety"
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
) -> Option<Command> {
    if lock_update.suppress_target_write {
        return None;
    }
    // A normal write needs a trustworthy observed target.  Forced safety
    // writes and frost protection are the explicit exceptions: they must still
    // be able to protect the valve and the room when HA data is stale.
    if !lock_update.force_write && !frost && read_finite(&snapshot.trv_temperature).is_none() {
        return None;
    }
    if !lock_update.force_write {
        if let Some(current) = current_target(snapshot, state) {
            if (current - desired).abs() <= TARGET_COMPARISON_EPSILON_C {
                return None;
            }
        }
        if !bypass {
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
    match read_value(&snapshot.window_detection) {
        Some(true) => Some(Command::new(
            ControlDomain::Trv,
            CommandAction::SetWindowDetectionOff,
            "keep window detection off",
        )),
        Some(false) | None => None,
    }
}

fn external_temperature_command(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    now_ms: i64,
) -> Option<Command> {
    let selection = read_value(&snapshot.trv_sensor)?;
    if !selection.eq_ignore_ascii_case("external") {
        return None;
    }
    let temperature = read_finite(&snapshot.bedroom_temperature)?;
    let rounded = temperature.round();
    if !rounded.is_finite() {
        return None;
    }
    let value = rounded.clamp(EXTERNAL_MIN_C as f64, EXTERNAL_MAX_C as f64) as i64;
    let last_value = match state.trv_last_external_value {
        Some(value) => Some(value),
        None => match read_finite(&snapshot.trv_external_input) {
            Some(value) if value.is_finite() => Some(value.round() as i64),
            Some(_) | None => None,
        },
    };
    if let Some(last) = last_value {
        if value == last || (temperature - last as f64).abs() < EXTERNAL_HYSTERESIS_C {
            return None;
        }
    }
    if let Some(last_sync) = state.trv_last_external_sync_ms {
        if now_ms < last_sync || now_ms.saturating_sub(last_sync) < EXTERNAL_COOLDOWN_MS {
            return None;
        }
    }
    Some(
        Command::new(
            ControlDomain::Trv,
            CommandAction::SetExternalTemperature(value),
            "external bedroom sensor selected",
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
    let observed = read_value(&snapshot.security_valve_locked);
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
    let voltage = read_finite(&snapshot.trv_voltage)?;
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
    match read_value(&snapshot.trv_calibrated) {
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
    match read_value(&snapshot.trv_valve_alarm) {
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
            "Effective hot-boiler anomaly reached 35 minutes; bedroom demand is cut",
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
        || read_value(&snapshot.trv_calibrated) == Some(false)
        || read_value(&snapshot.trv_valve_alarm) == Some(true)
        || match read_finite(&snapshot.trv_voltage) {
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
    use super::{evaluate, evaluate_with_puits_normal, state_sensors, TrvDecision};
    use crate::domain::model::{EngineState, WorldSnapshot};
    use crate::domain::types::{
        Command, CommandAction, Confirmation, ControlDomain, DomainEvent, SensorReading,
        ValveLockState, VicareMode,
    };
    use chrono::TimeZone;

    const NOW: i64 = 1_700_000_000_000;
    const MINUTE_MS: i64 = 60_000;

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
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

    fn anomaly_snapshot() -> WorldSnapshot {
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(16.0);
        snapshot.trv_temperature = valid(25.0);
        snapshot.trv_current_temperature = valid(17.0);
        snapshot.boiler_temperature = valid(40.0);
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

        let recovery_time = NOW + 15 * MINUTE_MS;
        let recovery = evaluate_anomaly(&snapshot, &mut state, recovery_time, &[]);
        assert!(has_target(&recovery, 5.0));
        let resume_at = match &state.valve_lock {
            ValveLockState::AutoRecovering { resume_at_ms, .. } => *resume_at_ms,
            _ => panic!("15 effective hot minutes should enter AutoRecovering"),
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
    fn continuous_cold_for_ten_minutes_resets_effective_hot_time() {
        let mut snapshot = anomaly_snapshot();
        let mut state = EngineState::default();
        evaluate_anomaly(&snapshot, &mut state, NOW, &[]);
        evaluate_anomaly(&snapshot, &mut state, NOW + 10 * MINUTE_MS, &[]);

        snapshot.boiler_temperature = valid(20.0);
        evaluate_anomaly(&snapshot, &mut state, NOW + 11 * MINUTE_MS, &[]);
        match &state.valve_lock {
            ValveLockState::Suspecting {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 10 * MINUTE_MS),
            _ => panic!("short cold pause must retain Suspecting"),
        }

        evaluate_anomaly(&snapshot, &mut state, NOW + 21 * MINUTE_MS, &[]);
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
            anomaly_since_ms: NOW - 35 * MINUTE_MS,
            accumulated_hot_ms: 35 * MINUTE_MS,
            last_hot_boiler_ms: Some(NOW - MINUTE_MS),
            last_recovery_ms: Some(NOW - 2 * 60 * MINUTE_MS),
        };
        state.trv_last_eval_ms = Some(NOW - MINUTE_MS);
        let locked = evaluate_anomaly(&snapshot, &mut state, NOW, &[]);
        assert!(matches!(&state.valve_lock, ValveLockState::Locked { .. }));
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
            anomaly_since_ms: NOW - 14 * MINUTE_MS,
            accumulated_hot_ms: 14 * MINUTE_MS,
            last_hot_boiler_ms: Some(NOW - MINUTE_MS),
            last_recovery_ms: None,
        };
        let decision = evaluate_anomaly(&snapshot, &mut state, NOW, &[]);
        assert!(has_target(&decision, 5.0));
        match &state.valve_lock {
            ValveLockState::AutoRecovering {
                accumulated_hot_ms, ..
            } => assert_eq!(*accumulated_hot_ms, 15 * MINUTE_MS),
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
}
