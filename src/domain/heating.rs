//! Deterministic heating regulation.
//!
//! The physical boiler coding is locked at C5:48.  This module only calculates
//! ambient targets and ViCare requests; it never writes boiler coding or curve
//! parameters.  All HA values are treated as strict [`SensorReading`] values:
//! an invalid measurement is never replaced by a numeric measurement fallback.

use crate::domain::model::{EngineState, WorldSnapshot};
use crate::domain::types::{
    AbsenceTier, Alert, Command, CommandAction, Confirmation, ControlDomain, HelperValue,
    SensorReading, SensorValue, Severity, VicareMode,
};
use chrono::Timelike;

const HYSTERESIS_C: f64 = 0.4;
const FROST_THRESHOLD_C: f64 = 8.0;
const SENSOR_LOSS_ALERT_MS: i64 = 30 * 60 * 1_000;
const MINIMUM_HEAT_MS: i64 = 900 * 1_000;
const DAY_OFF_COOLDOWN_MS: i64 = 2_700 * 1_000;
const NIGHT_OFF_COOLDOWN_MS: i64 = 1_500 * 1_000;
const AWAY_STOP_MS: i64 = 600 * 1_000;
const AWAY_START_MS: i64 = 1_800 * 1_000;
const FORCED_DHW_GRACE_MS: i64 = 120 * 1_000;
const POST_ECS_HOT_MS: i64 = 15 * 60 * 1_000;
const PREHEAT_BEFORE_MS: i64 = 3 * 60 * 60 * 1_000;
const PREHEAT_AFTER_MS: i64 = 2 * 60 * 60 * 1_000;
const VICARE_FLOOR_C: f64 = 19.0;
const VICARE_BOOST_MAX_C: f64 = 21.0;
const VICARE_SMALL_BOOST_MAX_C: f64 = 20.0;
const LOST_SENSOR_SAFETY_TARGET_C: f64 = 17.0;
const TARGET_EPSILON_C: f64 = 0.05;
const UNAVAILABLE: &str = "unavailable";
const VICARE_MODE_CHANGE_MIRROR_ENTITY: &str = "input_datetime.vicare_last_mode_change";
const HOUSE_EMPTY_SINCE_MIRROR_ENTITY: &str = "input_datetime.house_empty_since";

/// The complete pure heating result consumed by the engine and by adapters.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct HeatingDecision {
    pub salon_target: Option<f64>,
    pub bedroom_target: Option<f64>,
    pub salon_demand: bool,
    pub bedroom_demand: bool,
    pub absence_tier: Option<AbsenceTier>,
    pub desired_mode: Option<VicareMode>,
    pub vicare_target: Option<f64>,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

#[derive(Debug, Clone, Copy)]
struct PresenceContext {
    someone_home: Option<bool>,
    forced: bool,
    forced_since_ms: Option<i64>,
    tier: Option<AbsenceTier>,
}

#[derive(Debug, Clone, Copy)]
struct SensorLossContext {
    salon_lost: bool,
    bedroom_lost: bool,
    alert_due: bool,
}

#[derive(Debug, Clone, Copy)]
struct ObservedHeating {
    mode: Option<VicareMode>,
    active: Option<bool>,
}

#[derive(Debug, Clone, Copy)]
struct RoomDemands {
    salon: bool,
    bedroom: bool,
    frost: bool,
}

/// Evaluate one heating pass without accessing a clock, network, or database.
///
/// Invariant: proposing a command never confirms it.  In particular, this
/// function does not advance `vicare_last_mode_change_ms` or
/// `vicare_last_target_c`; executors must return success and apply the attached
/// [`Confirmation`] before those values change.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    aeration_chambre_active: bool,
    aeration_salon_active: bool,
) -> HeatingDecision {
    let presence = update_presence(snapshot, state, now_ms);
    let sensor_loss = update_sensor_loss(snapshot, state, now_ms);
    let observed = observe_heating(snapshot, state, now_ms);
    let post_ecs_hot = update_dhw_and_check_post_hot(snapshot, state, now_ms);
    let targets = targets_for_presence(snapshot, presence.tier, now_ms);
    let demands = calculate_demands(
        snapshot,
        state,
        targets,
        aeration_chambre_active,
        aeration_salon_active,
    );
    let both_lost = sensor_loss.salon_lost && sensor_loss.bedroom_lost;
    let desired_mode = desired_mode(snapshot, targets, demands, both_lost);
    let vicare_target = desired_mode.and_then(|_| {
        calculate_vicare_target(
            snapshot,
            targets,
            demands,
            presence.tier,
            both_lost,
            post_ecs_hot,
            now_ms,
        )
    });
    let commands = build_commands(
        snapshot,
        state,
        observed,
        desired_mode,
        vicare_target,
        presence,
        demands.frost,
        both_lost,
        now_ms,
    );
    let alerts = build_sensor_alerts(sensor_loss, both_lost, state, now_ms);
    let sensors = build_sensors(targets, presence, desired_mode, snapshot);

    // Demand is observed thermal state, not confirmation of a ViCare write.
    state.salon_demand = demands.salon;
    state.heating_bedroom_demand = demands.bedroom;

    HeatingDecision {
        salon_target: targets.salon,
        bedroom_target: targets.bedroom,
        salon_demand: demands.salon,
        bedroom_demand: demands.bedroom,
        absence_tier: presence.tier,
        desired_mode,
        vicare_target,
        commands,
        alerts,
        sensors,
    }
}

#[derive(Debug, Clone, Copy)]
struct Targets {
    salon: Option<f64>,
    bedroom: Option<f64>,
}

fn valid_copy<T: Copy>(reading: &SensorReading<T>) -> Option<T> {
    match reading {
        SensorReading::Valid(value) => Some(*value),
        SensorReading::Unavailable
        | SensorReading::Unknown
        | SensorReading::NullAttribute
        | SensorReading::ParseError(_) => None,
    }
}

fn elapsed_ms(now_ms: i64, since_ms: i64) -> Option<i64> {
    now_ms.checked_sub(since_ms).filter(|elapsed| *elapsed >= 0)
}

fn latest_observed_timestamp(cached: Option<i64>, reading: &SensorReading<i64>) -> Option<i64> {
    match (cached, valid_copy(reading)) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(left), None) => Some(left),
        (None, Some(right)) => Some(right),
        (None, None) => None,
    }
}

fn local_hour(now_ms: i64) -> Option<f64> {
    let local = crate::clock::paris_datetime(now_ms).ok()?;
    Some(
        f64::from(local.hour())
            + f64::from(local.minute()) / 60.0
            + f64::from(local.second()) / 3_600.0,
    )
}

fn update_presence(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> PresenceContext {
    let previous_home = state.last_zone_home;
    let current_home = valid_copy(&snapshot.zone_home);
    let someone_home = current_home.or(previous_home).map(|count| count > 0);

    if someone_home == Some(true) {
        state.house_empty_since_ms = None;
    } else if current_home == Some(0) {
        match previous_home {
            Some(previous) if previous > 0 => {
                // Only an observed home-to-empty transition starts a new
                // interval. A stale HA helper must not replace this timestamp.
                if state.house_empty_since_ms.is_none() {
                    state.house_empty_since_ms = Some(now_ms);
                }
            }
            None if state.house_empty_since_ms.is_none() => {
                // Direct domain callers do not pass through the engine's cold
                // boot observer, so preserve the same explicit seed fallback.
                if let Some(empty_since) = valid_copy(&snapshot.house_empty_since_ms) {
                    state.house_empty_since_ms = Some(empty_since);
                }
            }
            Some(_) | None => {}
        }
    }
    if let Some(count) = current_home {
        state.last_zone_home = Some(count);
    }

    let (forced, forced_since_ms) = update_forced_absence(snapshot, state, now_ms);
    let tier = classify_absence(
        snapshot,
        someone_home,
        forced,
        state.house_empty_since_ms,
        now_ms,
    );
    PresenceContext {
        someone_home,
        forced,
        forced_since_ms,
        tier,
    }
}

fn update_forced_absence(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> (bool, Option<i64>) {
    let forced_reading = valid_copy(&snapshot.absence_forced);
    match forced_reading {
        Some(true) => {
            if state.absence_forced_since_ms.is_none() {
                state.absence_forced_since_ms = Some(now_ms);
            }
        }
        Some(false) => state.absence_forced_since_ms = None,
        None => {}
    }
    let forced = match forced_reading {
        Some(value) => value,
        None => state.absence_forced_since_ms.is_some(),
    };
    (forced, state.absence_forced_since_ms)
}

fn classify_absence(
    snapshot: &WorldSnapshot,
    someone_home: Option<bool>,
    forced: bool,
    empty_since_ms: Option<i64>,
    now_ms: i64,
) -> Option<AbsenceTier> {
    let away_duration_ms = match (someone_home, empty_since_ms) {
        (Some(false), Some(since)) => elapsed_ms(now_ms, since),
        _ => None,
    };
    let return_expected_ms = valid_copy(&snapshot.return_expected_ms);
    let preheat = someone_home == Some(false)
        && return_expected_ms
            .and_then(|returned| returned.checked_sub(now_ms))
            .is_some_and(|difference| {
                (-PREHEAT_AFTER_MS..=PREHEAT_BEFORE_MS).contains(&difference)
            });

    if preheat {
        Some(AbsenceTier::PreheatingReturn)
    } else if forced {
        Some(AbsenceTier::ForcedAway)
    } else {
        match (someone_home, away_duration_ms) {
            (Some(true), _) => Some(AbsenceTier::Present),
            (Some(false), Some(duration)) if duration < 2 * 60 * 60 * 1_000 => {
                Some(AbsenceTier::ShortOuting)
            }
            (Some(false), Some(duration)) if duration < 4 * 60 * 60 * 1_000 => {
                Some(AbsenceTier::MediumAway)
            }
            (Some(false), Some(_)) => Some(AbsenceTier::LongAway),
            (Some(false), None) | (None, _) => None,
        }
    }
}

fn normal_targets(snapshot: &WorldSnapshot, now_ms: i64) -> Targets {
    let hour = local_hour(now_ms);
    let salon = match valid_copy(&snapshot.schedule_salon) {
        Some(true) => match hour {
            Some(value) if value < 8.0 || value >= 21.5 => snapshot.heating_salon_night.finite(),
            Some(value) if value >= 18.0 => snapshot.heating_salon_evening.finite(),
            Some(_) => snapshot.heating_salon_day.finite(),
            None => None,
        },
        Some(false) => snapshot.heating_salon_night.finite(),
        None => None,
    };
    let bedroom = match valid_copy(&snapshot.schedule_bedroom) {
        Some(true) => snapshot.heating_chambre_sleep.finite(),
        Some(false) => snapshot.heating_chambre_eco.finite(),
        None => None,
    };
    Targets { salon, bedroom }
}

fn targets_for_presence(
    snapshot: &WorldSnapshot,
    tier: Option<AbsenceTier>,
    now_ms: i64,
) -> Targets {
    match tier {
        Some(AbsenceTier::MediumAway) => Targets {
            salon: snapshot.heating_salon_away_short.finite(),
            bedroom: snapshot.heating_chambre_eco.finite(),
        },
        Some(AbsenceTier::LongAway) | Some(AbsenceTier::ForcedAway) => Targets {
            salon: snapshot.heating_salon_away.finite(),
            bedroom: snapshot.heating_chambre_away.finite(),
        },
        Some(AbsenceTier::Present)
        | Some(AbsenceTier::ShortOuting)
        | Some(AbsenceTier::PreheatingReturn)
        | None => normal_targets(snapshot, now_ms),
    }
}

fn update_sensor_loss(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> SensorLossContext {
    let salon_lost = snapshot.salon_temperature.finite().is_none();
    let bedroom_lost = snapshot.bedroom_temperature.finite().is_none();
    update_loss_timestamp(salon_lost, &mut state.salon_sensor_loss_since_ms, now_ms);
    update_loss_timestamp(
        bedroom_lost,
        &mut state.bedroom_sensor_loss_since_ms,
        now_ms,
    );

    if !salon_lost && !bedroom_lost {
        state.last_sensor_alert_ms = None;
    }
    let salon_due = salon_lost
        && state
            .salon_sensor_loss_since_ms
            .and_then(|since| elapsed_ms(now_ms, since))
            .is_some_and(|elapsed| elapsed >= SENSOR_LOSS_ALERT_MS);
    let bedroom_due = bedroom_lost
        && state
            .bedroom_sensor_loss_since_ms
            .and_then(|since| elapsed_ms(now_ms, since))
            .is_some_and(|elapsed| elapsed >= SENSOR_LOSS_ALERT_MS);
    SensorLossContext {
        salon_lost,
        bedroom_lost,
        alert_due: salon_due || bedroom_due,
    }
}

fn update_loss_timestamp(lost: bool, timestamp: &mut Option<i64>, now_ms: i64) {
    match (lost, *timestamp) {
        (true, None) => *timestamp = Some(now_ms),
        (false, _) => *timestamp = None,
        (true, Some(_)) => {}
    }
}

fn observe_heating(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> ObservedHeating {
    let mode = valid_copy(&snapshot.vicare_mode);
    let active = snapshot.heating_active();
    let observed_change = latest_observed_timestamp(
        state.vicare_last_mode_change_ms,
        &snapshot.vicare_last_mode_change_ms,
    );
    match active {
        Some(true) => {
            if state.heating_started_ms.is_none() {
                let started_at = match (state.heating_stopped_ms, observed_change) {
                    // A known stopped interval followed by active HA state is
                    // a new observed start, not the older confirmed write.
                    (Some(_), _) => now_ms,
                    (None, Some(timestamp)) => timestamp,
                    (None, None) => now_ms,
                };
                state.heating_started_ms = Some(started_at);
            }
        }
        Some(false) if state.heating_started_ms.is_some() => {
            state.heating_stopped_ms = Some(now_ms);
            state.heating_started_ms = None;
        }
        Some(false) => {}
        None => {}
    }
    ObservedHeating { mode, active }
}

fn update_dhw_and_check_post_hot(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> bool {
    let charging = valid_copy(&snapshot.dhw_charging);
    match charging {
        Some(true) => {
            // A new charge ends any earlier post-charge dissipation window.
            // `ecs_last_charging` itself belongs to the ECS evaluator, which
            // runs later in the engine and must see the original transition.
            state.ecs_last_charge_off_ms = None;
        }
        Some(false)
            if state.ecs_last_charging == Some(true) && state.ecs_last_charge_off_ms.is_none() =>
        {
            state.ecs_last_charge_off_ms = Some(now_ms);
        }
        Some(false) => {}
        None => {}
    }

    if charging != Some(false) {
        return false;
    }
    let supply_hot = snapshot
        .supply_temperature
        .finite()
        .is_some_and(|value| value > 50.0);
    supply_hot
        && state
            .ecs_last_charge_off_ms
            .and_then(|since| elapsed_ms(now_ms, since))
            .is_some_and(|elapsed| elapsed < POST_ECS_HOT_MS)
}

fn calculate_demands(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    targets: Targets,
    aeration_chambre_active: bool,
    aeration_salon_active: bool,
) -> RoomDemands {
    let salon_temperature = snapshot.salon_temperature.finite();
    let bedroom_temperature = snapshot.bedroom_temperature.finite();
    let (salon, salon_frost) = room_demand(
        salon_temperature,
        targets.salon,
        state.salon_demand,
        aeration_salon_active,
    );
    let (bedroom, bedroom_frost) = room_demand(
        bedroom_temperature,
        targets.bedroom,
        state.heating_bedroom_demand,
        aeration_chambre_active,
    );
    let bedroom_locked =
        state.valve_lock.is_locked() || snapshot.security_valve_locked.valid() == Some(&true);
    let bedroom = if bedroom_locked && !bedroom_frost {
        false
    } else {
        bedroom
    };
    RoomDemands {
        salon,
        bedroom,
        frost: salon_frost || bedroom_frost,
    }
}

/// Return `(demand, frost)`.  Frost is evaluated before aeration and target
/// availability so a valid sub-8C measurement always calls for heat.
fn room_demand(
    temperature: Option<f64>,
    target: Option<f64>,
    previous_demand: bool,
    aeration_active: bool,
) -> (bool, bool) {
    let frost = temperature.is_some_and(|value| value < FROST_THRESHOLD_C);
    if frost {
        return (true, true);
    }
    if aeration_active {
        return (false, false);
    }
    match (temperature, target) {
        (Some(measured), Some(target)) => {
            let threshold = if previous_demand {
                target
            } else {
                target - HYSTERESIS_C
            };
            (measured < threshold, false)
        }
        (Some(_), None) | (None, Some(_)) | (None, None) => (false, false),
    }
}

fn desired_mode(
    snapshot: &WorldSnapshot,
    targets: Targets,
    demands: RoomDemands,
    both_lost: bool,
) -> Option<VicareMode> {
    if both_lost || demands.salon || demands.bedroom || demands.frost {
        return Some(VicareMode::ForcedNormal);
    }

    // A missing target on a readable room prevents a safe conclusion that the
    // house needs no heat.  A lost room is intentionally excluded: the other
    // room must continue to regulate during single-sensor degradation.
    let salon_lost = snapshot.salon_temperature.finite().is_none();
    let bedroom_lost = snapshot.bedroom_temperature.finite().is_none();
    let salon_known =
        salon_lost || (snapshot.salon_temperature.finite().is_some() && targets.salon.is_some());
    let bedroom_known = bedroom_lost
        || (snapshot.bedroom_temperature.finite().is_some() && targets.bedroom.is_some());
    if salon_known && bedroom_known {
        Some(VicareMode::Dhw)
    } else {
        None
    }
}

fn max_target(left: Option<f64>, right: Option<f64>) -> Option<f64> {
    match (left, right) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(value), None) | (None, Some(value)) => Some(value),
        (None, None) => None,
    }
}

fn calculate_vicare_target(
    snapshot: &WorldSnapshot,
    targets: Targets,
    demands: RoomDemands,
    tier: Option<AbsenceTier>,
    both_lost: bool,
    post_ecs_hot: bool,
    now_ms: i64,
) -> Option<f64> {
    if both_lost {
        return Some(LOST_SENSOR_SAFETY_TARGET_C);
    }

    let any_demand = demands.salon || demands.bedroom;
    let target_option = if any_demand {
        // The floor is a safety constant, not a substitute for a missing HA
        // measurement.  It also covers a frost demand with unavailable targets.
        let base_max = match max_target(targets.salon, targets.bedroom) {
            Some(value) => value,
            None if demands.frost => VICARE_FLOOR_C,
            None => return None,
        };
        let salon_temperature = snapshot.salon_temperature.finite();
        let deficit = match (targets.salon, salon_temperature) {
            (Some(target), Some(measured)) => Some(target - measured),
            (Some(_), None) | (None, Some(_)) | (None, None) => None,
        };
        let large_deficit = demands.salon && deficit.is_some_and(|value| value >= 0.6);
        let morning_demand =
            demands.salon && local_hour(now_ms).is_some_and(|hour| (8.0..9.0).contains(&hour));
        let calculated = if large_deficit {
            if salon_temperature.is_some_and(|value| value < 17.5) {
                (base_max + 2.0).min(VICARE_BOOST_MAX_C)
            } else {
                (base_max + 1.0).min(VICARE_SMALL_BOOST_MAX_C)
            }
        } else if morning_demand {
            (base_max + 1.0).min(VICARE_SMALL_BOOST_MAX_C)
        } else {
            base_max.max(VICARE_FLOOR_C)
        };
        Some(calculated.max(VICARE_FLOOR_C))
    } else {
        match tier {
            Some(AbsenceTier::MediumAway)
            | Some(AbsenceTier::LongAway)
            | Some(AbsenceTier::ForcedAway) => targets.salon,
            Some(AbsenceTier::Present)
            | Some(AbsenceTier::ShortOuting)
            | Some(AbsenceTier::PreheatingReturn) => snapshot.heating_salon_night.finite(),
            None => targets.salon,
        }
    };
    let mut target = target_option?;

    if post_ecs_hot {
        target = target.min(VICARE_FLOOR_C);
    }
    Some(target)
}

fn mode_change_needed(observed: ObservedHeating, desired: VicareMode) -> bool {
    match (observed.mode, observed.active) {
        (Some(current), _) => current != desired,
        (None, Some(active)) => active != desired.is_heating(),
        (None, None) => false,
    }
}

/// Check a cooldown only against an observed/confirmed timestamp.  No numeric
/// duration is fabricated for a missing timestamp; a future timestamp fails
/// closed.  This preserves startup availability while never advancing state.
fn cooldown_passed(now_ms: i64, since_ms: Option<i64>, required_ms: i64) -> bool {
    match since_ms {
        None => true,
        Some(since) => elapsed_ms(now_ms, since).is_some_and(|elapsed| elapsed >= required_ms),
    }
}

fn forced_dhw_grace(presence: PresenceContext, desired: VicareMode, now_ms: i64) -> bool {
    if !presence.forced
        || presence.tier != Some(AbsenceTier::ForcedAway)
        || desired != VicareMode::Dhw
    {
        return false;
    }
    presence
        .forced_since_ms
        .and_then(|since| elapsed_ms(now_ms, since))
        .is_some_and(|elapsed| elapsed < FORCED_DHW_GRACE_MS)
}

fn off_cooldown_ms(now_ms: i64) -> Option<i64> {
    match local_hour(now_ms) {
        Some(hour) if hour >= 8.0 => Some(DAY_OFF_COOLDOWN_MS),
        Some(_) => Some(NIGHT_OFF_COOLDOWN_MS),
        None => None,
    }
}

#[allow(clippy::too_many_arguments)]
fn mode_cooldown_allows(
    observed: ObservedHeating,
    desired: VicareMode,
    presence: PresenceContext,
    state: &EngineState,
    snapshot: &WorldSnapshot,
    frost: bool,
    now_ms: i64,
) -> bool {
    if frost || forced_dhw_grace(presence, desired, now_ms) {
        return true;
    }
    let Some(current_active) = observed.active else {
        return false;
    };
    let desired_active = desired.is_heating();
    let last_change = latest_observed_timestamp(
        state.vicare_last_mode_change_ms,
        &snapshot.vicare_last_mode_change_ms,
    );
    let away = presence.tier.is_some_and(|tier| tier.is_away());

    if away && current_active != desired_active {
        let required = if current_active {
            AWAY_STOP_MS
        } else {
            AWAY_START_MS
        };
        let since = if current_active {
            last_change.or(state.heating_started_ms)
        } else {
            last_change.or(state.heating_stopped_ms)
        };
        return cooldown_passed(now_ms, since, required);
    }

    if current_active && !desired_active {
        return cooldown_passed(
            now_ms,
            state.heating_started_ms.or(last_change),
            MINIMUM_HEAT_MS,
        );
    }
    if !current_active {
        let Some(required) = off_cooldown_ms(now_ms) else {
            return false;
        };
        return cooldown_passed(now_ms, state.heating_stopped_ms.or(last_change), required);
    }

    // Exact mode changes within the heating class still need anti-rebound
    // protection, although they are not normal start/stop transitions.
    cooldown_passed(now_ms, last_change, MINIMUM_HEAT_MS)
}

#[allow(clippy::too_many_arguments)]
fn build_commands(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    observed: ObservedHeating,
    desired_mode: Option<VicareMode>,
    vicare_target: Option<f64>,
    presence: PresenceContext,
    frost: bool,
    both_lost: bool,
    now_ms: i64,
) -> Vec<Command> {
    let mut commands = Vec::new();
    if let Some(desired) = desired_mode {
        if mode_change_needed(observed, desired)
            && mode_cooldown_allows(observed, desired, presence, state, snapshot, frost, now_ms)
        {
            let reason = if frost {
                "frost protection below 8C"
            } else if both_lost {
                "both room sensors lost; 17C safety heating"
            } else if desired.is_heating() {
                "room heating demand"
            } else {
                "room heating targets reached"
            };
            let mut command = Command::new(
                ControlDomain::Heating,
                CommandAction::SetVicareMode(desired),
                reason,
            )
            .with_confirmation(Confirmation::VicareMode);
            if frost {
                command = command.with_frost_bypass();
            }
            commands.push(command);
        }
    }

    // Mode and mirror safety writes are independent of target telemetry.
    // Only target synchronization requires a Valid, finite current target.
    if let (Some(desired_target), Some(current_target)) =
        (vicare_target, snapshot.vicare_temperature.finite())
    {
        if (desired_target - current_target).abs() > TARGET_EPSILON_C {
            let mut command = Command::new(
                ControlDomain::Heating,
                CommandAction::SetVicareHeatingTarget(desired_target),
                "synchronize ViCare ambient target",
            )
            .with_confirmation(Confirmation::VicareTarget(desired_target));
            if frost {
                command = command.with_frost_bypass();
            }
            commands.push(command);
        }
    }
    if let Some(command) = mirror_mode_change_command(snapshot, state) {
        commands.push(command);
    }
    if let Some(command) = mirror_house_empty_since_command(snapshot, state) {
        commands.push(command);
    }
    commands
}

/// Mirror a newer confirmed/observed cooldown for a safe Phase 3 rollback.
/// The executor's `mirror` domain gate is authoritative; this command has no
/// ViCare cost and never confirms itself. Timestamps are compared at 1-second
/// granularity: HA `input_datetime` helpers echo at second resolution, so a
/// sub-second difference must not retrigger the mirror (echo loop).
fn mirror_mode_change_command(snapshot: &WorldSnapshot, state: &EngineState) -> Option<Command> {
    let timestamp_ms = state.vicare_last_mode_change_ms?;
    let observed_ms = valid_copy(&snapshot.vicare_last_mode_change_ms);
    let needed = match observed_ms {
        Some(observed_ms) => timestamp_ms.div_euclid(1_000) > observed_ms.div_euclid(1_000),
        None => true,
    };
    if !needed {
        return None;
    }
    Some(Command::new(
        ControlDomain::Mirror,
        CommandAction::SetHelper {
            entity_id: VICARE_MODE_CHANGE_MIRROR_ENTITY.to_owned(),
            value: HelperValue::Timestamp(timestamp_ms),
        },
        "mirror ViCare mode cooldown for rollback",
    ))
}

/// Mirror the authoritative departure timestamp until HA echoes it back.
/// Compared at 1-second granularity: HA `input_datetime` helpers echo at
/// second resolution, so a sub-second difference is already converged.
fn mirror_house_empty_since_command(
    snapshot: &WorldSnapshot,
    state: &EngineState,
) -> Option<Command> {
    let timestamp_ms = state.house_empty_since_ms?;
    if valid_copy(&snapshot.house_empty_since_ms).map(|ms| ms.div_euclid(1_000))
        == Some(timestamp_ms.div_euclid(1_000))
    {
        return None;
    }
    Some(Command::new(
        ControlDomain::Mirror,
        CommandAction::SetHelper {
            entity_id: HOUSE_EMPTY_SINCE_MIRROR_ENTITY.to_owned(),
            value: HelperValue::Timestamp(timestamp_ms),
        },
        "mirror house departure timestamp for rollback",
    ))
}

fn build_sensor_alerts(
    loss: SensorLossContext,
    both_lost: bool,
    state: &mut EngineState,
    now_ms: i64,
) -> Vec<Alert> {
    let latest_loss_since = match (loss.salon_lost, loss.bedroom_lost) {
        (true, true) => match (
            state.salon_sensor_loss_since_ms,
            state.bedroom_sensor_loss_since_ms,
        ) {
            (Some(salon), Some(bedroom)) => Some(salon.max(bedroom)),
            (Some(salon), None) => Some(salon),
            (None, Some(bedroom)) => Some(bedroom),
            (None, None) => None,
        },
        (true, false) => state.salon_sensor_loss_since_ms,
        (false, true) => state.bedroom_sensor_loss_since_ms,
        (false, false) => None,
    };
    let new_episode = match (state.last_sensor_alert_ms, latest_loss_since) {
        (None, _) => true,
        (Some(_), None) => false,
        (Some(last_alert), Some(loss_since)) => loss_since > last_alert,
    };
    // Alert once per continuous loss episode, not on every ten-minute pass.
    if !loss.alert_due || !new_episode {
        return Vec::new();
    }
    state.last_sensor_alert_ms = Some(now_ms);
    let (key, severity, title, message) = if both_lost {
        (
            "heating_room_sensors_lost",
            Severity::Critical,
            "Both room temperature sensors are unavailable",
            "Both room sensors have been lost for at least 30 minutes; forcedNormal 17C safety heating is active.",
        )
    } else {
        (
            "heating_room_sensor_lost",
            Severity::Warning,
            "Room temperature sensor unavailable",
            "One room sensor has been lost for at least 30 minutes; the other room continues to regulate.",
        )
    };
    vec![Alert::new(key, severity, title, message)]
}

fn status_text(
    snapshot: &WorldSnapshot,
    presence: PresenceContext,
    desired_mode: Option<VicareMode>,
) -> String {
    let away = match presence.tier {
        Some(AbsenceTier::PreheatingReturn) => false,
        Some(AbsenceTier::ShortOuting)
        | Some(AbsenceTier::MediumAway)
        | Some(AbsenceTier::LongAway)
        | Some(AbsenceTier::ForcedAway) => true,
        Some(AbsenceTier::Present) | None => presence.someone_home == Some(false),
    };
    if away {
        return "Absence".to_owned();
    }
    let mode = desired_mode.or_else(|| valid_copy(&snapshot.vicare_mode));
    match mode {
        Some(VicareMode::ForcedNormal) => "Chauffage actif".to_owned(),
        Some(VicareMode::Dhw) => "Eau chaude seule".to_owned(),
        Some(VicareMode::DhwAndHeating) => "Normal (Chauffage + ECS)".to_owned(),
        Some(VicareMode::ForcedReduced) => "Reduit".to_owned(),
        Some(VicareMode::Standby) => "Veille".to_owned(),
        None => "Inconnu".to_owned(),
    }
}

fn target_text(value: Option<f64>) -> String {
    match value {
        Some(value) if value.is_finite() => format!("{value:.1}"),
        Some(_) | None => UNAVAILABLE.to_owned(),
    }
}

fn build_sensors(
    targets: Targets,
    presence: PresenceContext,
    desired_mode: Option<VicareMode>,
    snapshot: &WorldSnapshot,
) -> Vec<SensorValue> {
    let salon = target_text(targets.salon);
    let bedroom = target_text(targets.bedroom);
    vec![
        SensorValue::new("sensor.consigne_chauffage_salon", salon),
        SensorValue::new("sensor.consigne_chauffage_chambre", bedroom),
        SensorValue::new(
            "sensor.chauffage_statut",
            status_text(snapshot, presence, desired_mode),
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::evaluate;
    use crate::domain::model::{EngineState, WorldSnapshot};
    use crate::domain::types::{
        AbsenceTier, CommandAction, Confirmation, SensorReading, VicareMode,
    };

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn ms(value: &str) -> i64 {
        match chrono::DateTime::parse_from_rfc3339(value) {
            Ok(timestamp) => timestamp.timestamp_millis(),
            Err(_) => panic!("invalid test timestamp"),
        }
    }

    fn snapshot() -> WorldSnapshot {
        WorldSnapshot {
            heating_state: valid("off".to_owned()),
            vicare_mode: valid(VicareMode::Dhw),
            vicare_temperature: valid(19.0),
            supply_temperature: valid(45.0),
            dhw_charging: valid(false),
            bedroom_temperature: valid(19.0),
            salon_temperature: valid(19.0),
            zone_home: valid(1),
            schedule_salon: valid(true),
            schedule_bedroom: valid(true),
            absence_forced: valid(false),
            heating_chambre_sleep: valid(17.0),
            heating_chambre_eco: valid(16.0),
            heating_chambre_away: valid(14.0),
            heating_salon_day: valid(19.0),
            heating_salon_evening: valid(19.0),
            heating_salon_night: valid(17.0),
            heating_salon_away: valid(16.0),
            heating_salon_away_short: valid(18.0),
            ..WorldSnapshot::default()
        }
    }

    fn day_ms() -> i64 {
        ms("2026-01-15T12:00:00Z")
    }

    fn mode_commands(decision: &super::HeatingDecision) -> Vec<&crate::domain::types::Command> {
        decision
            .commands
            .iter()
            .filter(|command| matches!(command.action, CommandAction::SetVicareMode(_)))
            .collect()
    }

    #[test]
    fn cold_salon_demand_is_strict_and_publishes_room_targets() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = valid(18.5);
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert!(decision.salon_demand);
        assert!(!decision.bedroom_demand);
        assert_eq!(decision.salon_target, Some(19.0));
        assert_eq!(decision.bedroom_target, Some(17.0));
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert_eq!(decision.vicare_target, Some(19.0));
        assert!(decision.sensors.iter().any(|sensor| {
            sensor.entity_id == "sensor.consigne_chauffage_salon" && sensor.value == "19.0"
        }));
        assert!(decision.sensors.iter().any(|sensor| {
            sensor.entity_id == "sensor.consigne_chauffage_chambre" && sensor.value == "17.0"
        }));
        assert!(decision
            .sensors
            .iter()
            .any(|sensor| { sensor.entity_id == "sensor.chauffage_statut" }));
    }

    #[test]
    fn missing_room_temperature_never_becomes_zero_or_frost_demand() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert!(!decision.salon_demand);
        assert!(!decision.bedroom_demand);
        assert_ne!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(decision.alerts.is_empty());
        assert!(!decision.commands.iter().any(|command| command.frost_bypass));
    }

    #[test]
    fn hysteresis_keeps_an_existing_demand_until_the_full_target() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        snapshot.salon_temperature = valid(18.8);
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 1_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);
        assert!(decision.salon_demand);

        snapshot.salon_temperature = valid(19.0);
        let decision = evaluate(&snapshot, &mut state, now + 1_000, false, false);
        assert!(!decision.salon_demand);
    }

    #[test]
    fn frost_bypasses_aeration_and_mode_cooldown() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = valid(7.9);
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now),
            heating_stopped_ms: Some(now),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, true);

        assert!(decision.salon_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(mode_commands(&decision)
            .iter()
            .any(|command| command.frost_bypass));
    }

    #[test]
    fn absence_tiers_select_the_specified_targets() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = valid(now - 60 * 60 * 1_000);
        let mut state = EngineState {
            house_empty_since_ms: Some(now - 60 * 60 * 1_000),
            last_zone_home: Some(0),
            ..EngineState::default()
        };

        let short = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(short.absence_tier, Some(AbsenceTier::ShortOuting));
        assert_eq!(short.salon_target, Some(19.0));
        assert_eq!(short.bedroom_target, Some(17.0));

        snapshot.house_empty_since_ms = valid(now - 3 * 60 * 60 * 1_000);
        state.house_empty_since_ms = Some(now - 3 * 60 * 60 * 1_000);
        let medium = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(medium.absence_tier, Some(AbsenceTier::MediumAway));
        assert_eq!(medium.salon_target, Some(18.0));
        assert_eq!(medium.bedroom_target, Some(16.0));

        snapshot.house_empty_since_ms = valid(now - 4 * 60 * 60 * 1_000);
        state.house_empty_since_ms = Some(now - 4 * 60 * 60 * 1_000);
        let long = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(long.absence_tier, Some(AbsenceTier::LongAway));
        assert_eq!(long.salon_target, Some(16.0));
        assert_eq!(long.bedroom_target, Some(14.0));

        snapshot.absence_forced = valid(true);
        let forced = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(forced.absence_tier, Some(AbsenceTier::ForcedAway));
        assert_eq!(forced.salon_target, Some(16.0));
        assert_eq!(forced.bedroom_target, Some(14.0));
        assert!(!forced
            .commands
            .iter()
            .any(|command| { matches!(command.action, CommandAction::SetDhwTarget(_)) }));
    }

    #[test]
    fn preheat_window_overrides_forced_absence_targets() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.zone_home = valid(0);
        snapshot.absence_forced = valid(true);
        snapshot.return_expected_ms = valid(now + 60 * 60 * 1_000);
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(decision.salon_target, Some(19.0));
        assert_eq!(decision.bedroom_target, Some(17.0));
        assert!(decision.sensors.iter().any(|sensor| {
            sensor.entity_id == "sensor.chauffage_statut" && sensor.value != "Absence"
        }));
    }

    #[test]
    fn vicare_boost_is_capped_during_hot_post_ecs_period() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = valid(16.0);
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let boosted = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(boosted.vicare_target, Some(21.0));

        snapshot.supply_temperature = valid(51.0);
        state.ecs_last_charging = Some(false);
        state.ecs_last_charge_off_ms = Some(now - 5 * 60 * 1_000);
        let capped = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(capped.vicare_target, Some(19.0));
    }

    #[test]
    fn invalid_vicare_temperature_suppresses_target_but_not_mode_writes() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = valid(18.0);
        snapshot.vicare_temperature = SensorReading::NullAttribute;
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(mode_commands(&decision).len(), 1);
        assert!(!decision
            .commands
            .iter()
            .any(|command| { matches!(command.action, CommandAction::SetVicareHeatingTarget(_)) }));
    }

    #[test]
    fn both_lost_sensors_force_seventeen_and_alert_after_thirty_minutes() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = SensorReading::Unavailable;
        snapshot.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState {
            salon_sensor_loss_since_ms: Some(now - 30 * 60 * 1_000),
            bedroom_sensor_loss_since_ms: Some(now - 30 * 60 * 1_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert_eq!(decision.vicare_target, Some(17.0));
        assert_eq!(decision.alerts.len(), 1);
    }

    #[test]
    fn proposed_mode_command_does_not_advance_confirmed_cooldown() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        snapshot.salon_temperature = valid(19.0);
        snapshot.bedroom_temperature = valid(17.0);
        let previous_change = now - 1_000_000;
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(previous_change),
            heating_started_ms: Some(now - 1_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);
        let command = match mode_commands(&decision).into_iter().next() {
            Some(command) => command,
            None => panic!("a DHW transition should be proposed"),
        };
        assert_eq!(command.confirmation, Some(Confirmation::VicareMode));
        assert_eq!(state.vicare_last_mode_change_ms, Some(previous_change));

        state.confirm(command, now);
        assert_eq!(state.vicare_last_mode_change_ms, Some(now));
    }

    #[test]
    fn return_home_clears_the_departure_timestamp() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.zone_home = valid(1);
        snapshot.house_empty_since_ms = valid(now - 3 * 60 * 60 * 1_000);
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 3 * 60 * 60 * 1_000),
            ..EngineState::default()
        };

        let _ = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(state.house_empty_since_ms, None);
    }

    #[test]
    fn observed_restart_uses_the_observation_time() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 100_000),
            heating_stopped_ms: Some(now - 10_000),
            ..EngineState::default()
        };

        let _ = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(state.heating_started_ms, Some(now));
    }

    #[test]
    fn preheat_does_not_use_forced_absence_dhw_grace() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        snapshot.zone_home = valid(0);
        snapshot.absence_forced = valid(true);
        snapshot.return_expected_ms = valid(now + 60 * 60 * 1_000);
        let mut state = EngineState {
            absence_forced_since_ms: Some(now),
            vicare_last_mode_change_ms: Some(now),
            heating_started_ms: Some(now),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert!(mode_commands(&decision).is_empty());
    }

    #[test]
    fn one_lost_sensor_leaves_the_other_room_in_control() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = SensorReading::Unavailable;
        snapshot.bedroom_temperature = valid(16.0);
        let mut state = EngineState {
            salon_sensor_loss_since_ms: Some(now - 30 * 60 * 1_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert!(!decision.salon_demand);
        assert!(decision.bedroom_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert_eq!(decision.alerts.len(), 1);
    }

    #[test]
    fn away_start_waits_eighteen_hundred_seconds() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = valid(now - 3 * 60 * 60 * 1_000);
        snapshot.salon_temperature = valid(17.0);
        let previous_change = now - 600_000;
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(previous_change),
            heating_stopped_ms: Some(previous_change),
            ..EngineState::default()
        };

        let early = evaluate(&snapshot, &mut state, now, false, false);
        assert!(mode_commands(&early).is_empty());

        let ready = evaluate(&snapshot, &mut state, now + 1_200_000, false, false);
        assert_eq!(mode_commands(&ready).len(), 1);
    }

    #[test]
    fn missing_night_target_does_not_fall_back_to_day_target() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_temperature = valid(17.0);
        snapshot.heating_salon_night = SensorReading::Unknown;
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(decision.vicare_target, None);
        assert!(!decision
            .commands
            .iter()
            .any(|command| { matches!(command.action, CommandAction::SetVicareHeatingTarget(_)) }));
    }

    #[test]
    fn unknown_departure_history_does_not_invent_an_absence_tier() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = SensorReading::Unknown;
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(decision.absence_tier, None);
        assert_eq!(state.house_empty_since_ms, None);
    }

    #[test]
    fn non_heating_mode_change_also_respects_off_cooldown() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::Standby);
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 1_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert!(mode_commands(&decision).is_empty());
    }

    #[test]
    fn minimum_heat_is_exactly_nine_hundred_seconds() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        snapshot.bedroom_temperature = valid(17.0);
        let started = now - 899_000;
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(started),
            heating_started_ms: Some(started),
            ..EngineState::default()
        };

        let early = evaluate(&snapshot, &mut state, now, false, false);
        assert!(mode_commands(&early).is_empty());

        let ready = evaluate(&snapshot, &mut state, now + 1_000, false, false);
        assert_eq!(mode_commands(&ready).len(), 1);
    }

    #[test]
    fn forced_absence_dhw_grace_ends_at_120_seconds() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        snapshot.zone_home = valid(0);
        snapshot.absence_forced = valid(true);
        let mut state = EngineState {
            absence_forced_since_ms: Some(now - 119_000),
            vicare_last_mode_change_ms: Some(now - 1_000),
            heating_started_ms: Some(now - 1_000),
            ..EngineState::default()
        };

        let grace = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(mode_commands(&grace).len(), 1);

        let expired = evaluate(&snapshot, &mut state, now + 1_000, false, false);
        assert!(mode_commands(&expired).is_empty());
    }

    #[test]
    fn away_stop_waits_six_hundred_seconds() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = valid(now - 3 * 60 * 60 * 1_000);
        let previous = now - 599_000;
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(previous),
            heating_started_ms: Some(previous),
            ..EngineState::default()
        };

        let early = evaluate(&snapshot, &mut state, now, false, false);
        assert!(mode_commands(&early).is_empty());

        let ready = evaluate(&snapshot, &mut state, now + 1_000, false, false);
        assert_eq!(mode_commands(&ready).len(), 1);
    }

    #[test]
    fn off_cooldown_boundaries_use_paris_day_and_night() {
        for (now, salon_temperature, elapsed_ms) in [
            (ms("2026-01-15T12:00:00Z"), 18.5, 2_699_000),
            (ms("2026-01-15T23:30:00Z"), 16.5, 1_499_000),
        ] {
            let mut snapshot = snapshot();
            snapshot.salon_temperature = valid(salon_temperature);
            let mut state = EngineState {
                heating_stopped_ms: Some(now - elapsed_ms),
                ..EngineState::default()
            };

            let early = evaluate(&snapshot, &mut state, now, false, false);
            assert!(mode_commands(&early).is_empty(), "now={now}");

            let ready = evaluate(&snapshot, &mut state, now + 1_000, false, false);
            assert_eq!(mode_commands(&ready).len(), 1, "now={now}");
        }
    }

    #[test]
    fn morning_salon_boost_adds_one_and_caps_at_twenty() {
        let now = ms("2026-01-15T07:30:00Z");
        let mut snapshot = snapshot();
        snapshot.heating_salon_day = valid(19.5);
        snapshot.salon_temperature = valid(19.0);
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        assert!(decision.salon_demand);
        assert_eq!(decision.vicare_target, Some(20.0));
    }

    #[test]
    fn target_command_uses_confirmation_for_runtime_success() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.salon_temperature = valid(16.0);
        snapshot.vicare_temperature = valid(17.0);
        let mut state = EngineState {
            vicare_last_target_c: Some(17.0),
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);
        let command = match decision
            .commands
            .iter()
            .find(|command| matches!(&command.action, CommandAction::SetVicareHeatingTarget(_)))
        {
            Some(command) => command,
            None => panic!("a ViCare target command should be proposed"),
        };
        match &command.action {
            CommandAction::SetVicareHeatingTarget(value) => assert_eq!(*value, 21.0),
            _ => panic!("expected a ViCare target command"),
        }
        assert_eq!(command.confirmation, Some(Confirmation::VicareTarget(21.0)));
        assert_eq!(state.vicare_last_target_c, Some(17.0));

        state.confirm(command, now);
        assert_eq!(state.vicare_last_target_c, Some(21.0));
    }

    #[test]
    fn mirror_commands_ignore_subsecond_echo_differences() {
        // HA input_datetime helpers echo at 1-second resolution: a state
        // timestamp with non-zero milliseconds is already converged when HA
        // echoes the same second, and must not retrigger the mirror.
        let echoed_ms = 1_766_361_600_000;
        let mut snapshot = snapshot();
        snapshot.vicare_last_mode_change_ms = valid(echoed_ms);
        snapshot.house_empty_since_ms = valid(echoed_ms);
        let state = EngineState {
            vicare_last_mode_change_ms: Some(1_766_361_600_450),
            house_empty_since_ms: Some(1_766_361_600_450),
            ..EngineState::default()
        };

        assert!(super::mirror_mode_change_command(&snapshot, &state).is_none());
        assert!(super::mirror_house_empty_since_command(&snapshot, &state).is_none());
    }

    #[test]
    fn mirror_commands_emit_on_full_second_difference() {
        let echoed_ms = 1_766_361_600_000;
        let mut snapshot = snapshot();
        snapshot.vicare_last_mode_change_ms = valid(echoed_ms);
        snapshot.house_empty_since_ms = valid(echoed_ms);
        let state = EngineState {
            vicare_last_mode_change_ms: Some(1_766_361_601_000),
            house_empty_since_ms: Some(1_766_361_601_000),
            ..EngineState::default()
        };

        assert!(super::mirror_mode_change_command(&snapshot, &state).is_some());
        assert!(super::mirror_house_empty_since_command(&snapshot, &state).is_some());
    }
}
