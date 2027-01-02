//! Deterministic heating regulation.
//!
//! The physical boiler coding is locked at C5:48.  This module only calculates
//! ambient targets and ViCare requests; it never writes boiler coding or curve
//! parameters.  All HA values are treated as strict [`SensorReading`] values:
//! an invalid measurement is never replaced by a numeric measurement fallback.

use crate::domain::model::{EngineState, WorldSnapshot};
use crate::domain::thermal::{
    inertia_decision, InertiaInput, ThermalContext, ThermalModel, INERTIA_DAY_OFF_COOLDOWN_MS,
    INERTIA_MAX_MODE_STARTS_PER_HOUR, INERTIA_MIN_HEAT_MS, INERTIA_NIGHT_OFF_COOLDOWN_MS,
};
use crate::domain::types::{
    AbsenceTier, Alert, Command, CommandAction, Confirmation, ControlDomain, HelperValue,
    SensorReading, SensorValue, Severity, ThermalControlMode, VicareMode,
};
use chrono::Timelike;
use serde::{Deserialize, Serialize};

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
/// Lot 2 optimal stop: maximum early-setback anticipation window.
const OPTIMAL_STOP_WINDOW_MS: i64 = 60 * 60 * 1_000;
/// Lot 2 optimal stop: simulation horizon, minutes.
const OPTIMAL_STOP_WINDOW_MIN: f64 = 60.0;
/// Lot 2 salon early-stop wall-clock time (Europe/Paris), matching the
/// `normal_targets` `hour >= 21.5` setback transition.
const SALON_STOP_TIME: (u32, u32) = (21, 30);
const VICARE_FLOOR_C: f64 = 19.0;
const VICARE_BOOST_MAX_C: f64 = 21.0;
const VICARE_SMALL_BOOST_MAX_C: f64 = 20.0;
const LOST_SENSOR_SAFETY_TARGET_C: f64 = 17.0;
const TARGET_EPSILON_C: f64 = 0.05;
const UNAVAILABLE: &str = "unavailable";
const VICARE_MODE_CHANGE_MIRROR_ENTITY: &str = "input_datetime.vicare_last_mode_change";
const HOUSE_EMPTY_SINCE_MIRROR_ENTITY: &str = "input_datetime.house_empty_since";
const ABSENCE_FORCED_ENTITY: &str = "input_boolean.chauffage_mode_absence_forcee";

/// Explainability reason for one heating pass (Lot 3).
///
/// Computed in the **same pass** as `desired_mode` and `commands` by
/// [`evaluate_with_thermal`] — never by a second computation that could
/// drift from the actuation. The state published on
/// `sensor.hestia_heating_decision` is the stable snake_case [`as_str`]
/// value; the `label` attribute carries the human-readable French
/// [`label_fr`].
///
/// Precedence (highest first), verified unambiguous by unit tests:
/// `Frost` > `SensorsLost` > `CooldownBlocked` (mode change needed and
/// blocked) > `PreheatingReturn` > `Away` (away and not heating) >
/// `DemandBoth`/`DemandSalon`/`DemandChambre` > `InertiaStop` (Full mode
/// only, inertia cut salon with no bedroom demand) > `OptimalStop`
/// (optimal stop active, no demand) > `Idle` > `Unknown`.
///
/// `Away` uses a single stable `"away"` state string for every away tier;
/// the tier detail is carried by the `absence_tier` attribute and reflected
/// in the per-tier French label.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum HeatingReason {
    /// Frost protection below 8 °C — beats every other reason.
    Frost,
    /// Both room sensors lost — 17 °C safety fallback active.
    SensorsLost,
    /// Coordinated preheat window before an expected return.
    PreheatingReturn,
    /// Away tier active and no heating demand.
    Away(AbsenceTier),
    /// Salon room demand only.
    DemandSalon,
    /// Bedroom room demand only.
    DemandChambre,
    /// Both rooms demand heat.
    DemandBoth,
    /// Lot 3 inertia anticipation stop (Full mode only).
    InertiaStop,
    /// Lot 2 end-of-day optimal stop suppressed the demand.
    OptimalStop,
    /// A desired mode change is blocked by a cooldown.
    CooldownBlocked,
    /// Targets reached, system at rest.
    Idle,
    /// Insufficient data to conclude.
    #[default]
    Unknown,
}

impl HeatingReason {
    /// Stable snake_case state string published on the MQTT sensor.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Frost => "frost",
            Self::SensorsLost => "sensors_lost",
            Self::PreheatingReturn => "preheating_return",
            Self::Away(_) => "away",
            Self::DemandSalon => "demand_salon",
            Self::DemandChambre => "demand_chambre",
            Self::DemandBoth => "demand_both",
            Self::InertiaStop => "inertia_stop",
            Self::OptimalStop => "optimal_stop",
            Self::CooldownBlocked => "cooldown_blocked",
            Self::Idle => "idle",
            Self::Unknown => "unknown",
        }
    }

    /// Human-readable French label published as the `label` attribute.
    pub const fn label_fr(self) -> &'static str {
        match self {
            Self::Frost => "Hors-gel prioritaire (< 8 °C)",
            Self::SensorsLost => "Sondes d'ambiance perdues (repli 17 °C)",
            Self::PreheatingReturn => "Préchauffage retour prévu",
            Self::Away(AbsenceTier::ShortOuting) => "Absence courte (consignes normales)",
            Self::Away(AbsenceTier::MediumAway) => "Absence (consignes réduites)",
            Self::Away(AbsenceTier::LongAway) => "Absence prolongée (consignes réduites)",
            Self::Away(AbsenceTier::ForcedAway) => "Absence forcée (consignes réduites)",
            Self::Away(AbsenceTier::Present) | Self::Away(AbsenceTier::PreheatingReturn) => {
                "Absence (consignes réduites)"
            }
            Self::DemandSalon => "Demande salon",
            Self::DemandChambre => "Demande chambre",
            Self::DemandBoth => "Demande salon et chambre",
            Self::InertiaStop => "Arrêt anticipé par inertie",
            Self::OptimalStop => "Arrêt anticipé fin de journée",
            Self::CooldownBlocked => "Temporisation chaudière active",
            Self::Idle => "Consignes atteintes (repos)",
            Self::Unknown => "Données insuffisantes / inconnues",
        }
    }
}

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
    /// Unified Lot 3 inertia decision (`none | stop | start |
    /// inertia_blocked_short_cycle | not_learned | outside_band`), computed
    /// once per pass by [`evaluate_with_thermal`] and republished verbatim
    /// by `thermal::evaluate` as `inertia_shadow_decision` — shadow
    /// publication and `Full`-mode actuation can never drift apart.
    pub inertia_decision: Option<&'static str>,
    /// Lot 3 explainability reason, computed in the same pass as
    /// `desired_mode` and `commands` (zero drift).
    pub reason: HeatingReason,
    /// Lot 3 cooldown block timestamp: `since_ms + required_ms` when
    /// `mode_cooldown_allows` blocks a desired mode change, `None`
    /// otherwise. Computed by the same [`CooldownStatus`] that gates the
    /// command, so display and actuation can never diverge.
    pub blocked_until_ms: Option<i64>,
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
///
/// Backward-compatible Lot 1 entry point: delegates with a shadow thermal
/// context, so behaviour is identical to pre-Lot-2 regulation.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    aeration_chambre_active: bool,
    aeration_salon_active: bool,
) -> HeatingDecision {
    evaluate_with_thermal(
        snapshot,
        state,
        now_ms,
        aeration_chambre_active,
        aeration_salon_active,
        &ThermalContext::shadow(),
    )
}

/// Evaluate one heating pass with the Lot 2+3 thermal context.
///
/// When `context.mode` is `Shadow` the regulation is byte-identical to Lot 1
/// (fixed 3 h preheat window, no latching, no TRV deferral, no optimal stop,
/// no inertia actuation — the inertia decision is still computed and
/// published for shadow observation). `Schedule` and `Full` activate the
/// coordinated adaptive preheating and the end-of-day optimal stop; `Full`
/// additionally activates the Lot 3 inertia regulation with reduced
/// cooldown floors.
pub fn evaluate_with_thermal(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    aeration_chambre_active: bool,
    aeration_salon_active: bool,
    context: &ThermalContext,
) -> HeatingDecision {
    let lot2 = context.mode != ThermalControlMode::Shadow;
    // Capture the return-home edge before `update_presence` advances
    // `state.last_zone_home` to the current count: the forced-absence
    // auto-clear below must see the genuine `0 -> >0` transition, never the
    // already-updated value.
    let returned_home = state.last_zone_home == Some(0)
        && matches!(snapshot.zone_home.valid().copied(), Some(count) if count > 0);
    let presence = update_presence(
        snapshot,
        state,
        now_ms,
        lot2,
        context.boiler_preheat_before_ms,
    );
    let sensor_loss = update_sensor_loss(snapshot, state, now_ms);
    let observed = observe_heating(snapshot, state, now_ms);
    let post_ecs_hot = update_dhw_and_check_post_hot(snapshot, state, now_ms);
    let mut targets = targets_for_presence(snapshot, presence.tier, now_ms);
    if lot2 {
        apply_deferred_bedroom_trv(
            snapshot,
            state,
            now_ms,
            presence.tier,
            context,
            &mut targets,
        );
        apply_optimal_stop(
            snapshot,
            state,
            now_ms,
            presence.tier,
            context,
            &mut targets,
        );
    } else {
        // Shadow mode: the published flags reflect the actual (inactive)
        // optimal-stop state.
        state.salon_optimal_stop_active = false;
        state.chambre_optimal_stop_active = false;
    }
    let both_lost = sensor_loss.salon_lost && sensor_loss.bedroom_lost;
    let mut demands = calculate_demands(
        snapshot,
        state,
        targets,
        aeration_chambre_active,
        aeration_salon_active,
    );
    // Lot 3: unified inertia decision, computed exactly once per pass in
    // every mode — the shadow publication and the Full-mode actuation
    // read the same string, so they can never drift apart.
    let inertia = inertia_decision(&InertiaInput {
        salon_temp_c: snapshot.salon_temperature.finite(),
        salon_target_c: targets.salon,
        previous_salon_demand: state.salon_demand,
        salon_learned: state.thermal.salon.learned(),
        salon_model: context.salon_model.as_ref(),
        aeration_salon_active,
        both_lost,
        mode_starts_last_hour: state.heating_mode_starts_last_hour(now_ms),
        outdoor_fn: &*context.outdoor_fn,
        sun_fn: &*context.sun_fn,
        now_ms,
    });
    let full = context.mode == ThermalControlMode::Full;
    // Strict salon/bedroom decoupling: an inertia stop clears ONLY the
    // salon demand — a legitimate bedroom demand must keep
    // `desired_mode = ForcedNormal`.
    let inertia_stop_active = full && inertia == "stop" && demands.salon;
    let inertia_start_active = full && inertia == "start";
    if inertia_stop_active {
        demands.salon = false;
    } else if inertia_start_active {
        demands.salon = true;
    }
    if full && inertia == "inertia_blocked_short_cycle" {
        tracing::warn!(
            decision = inertia,
            mode_starts_last_hour = state.heating_mode_starts_last_hour(now_ms),
            max_starts_per_hour = INERTIA_MAX_MODE_STARTS_PER_HOUR,
            "inertia start blocked by the anti-short-cycle brake"
        );
    }
    let floors = CooldownFloors::new(
        context.mode,
        state.thermal.salon.learned() && context.salon_model.is_some(),
        presence.tier.is_some_and(|tier| tier.is_away()),
        both_lost,
        inertia_stop_active,
    );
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
    // Lot 3: compute the cooldown status exactly once per pass. The same
    // `CooldownStatus` gates the command in `build_commands` and feeds the
    // `blocked_until_ms` display attribute — display and actuation can
    // never drift apart. Computed whenever a desired mode exists; both
    // downstream consumers (`build_commands`, `compute_reason`) independently
    // check `mode_change_needed` before reading `cooldown`, so the value is
    // only ever observed on an actual mode-change path.
    let cooldown = match desired_mode {
        Some(desired) => mode_cooldown_allows(
            observed,
            desired,
            presence,
            state,
            snapshot,
            demands.frost,
            floors,
            now_ms,
        ),
        None => CooldownStatus::allowed(),
    };
    let commands = build_commands(
        snapshot,
        state,
        observed,
        desired_mode,
        vicare_target,
        demands.frost,
        both_lost,
        inertia_stop_active,
        cooldown,
        returned_home,
    );
    let alerts = build_sensor_alerts(sensor_loss, both_lost, state, now_ms);
    // Lot 3: explainability reason, computed in the same pass as
    // `desired_mode` and `commands` — never a second computation.
    let reason = compute_reason(
        demands,
        both_lost,
        presence,
        desired_mode,
        observed,
        cooldown,
        inertia_stop_active,
        full,
        state.salon_optimal_stop_active,
        state.chambre_optimal_stop_active,
    );
    let blocked_until_ms = if reason == HeatingReason::CooldownBlocked {
        cooldown.blocked_until_ms
    } else {
        None
    };
    let mut sensors = build_sensors(targets, presence, desired_mode, snapshot);
    sensors.push(build_decision_sensor(
        reason,
        blocked_until_ms,
        targets,
        presence,
        Some(inertia),
        state.salon_optimal_stop_active,
        state.chambre_optimal_stop_active,
        snapshot.return_expected_ms.valid().copied(),
        context.boiler_preheat_before_ms,
        now_ms,
    ));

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
        inertia_decision: Some(inertia),
        reason,
        blocked_until_ms,
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Targets {
    pub(crate) salon: Option<f64>,
    pub(crate) bedroom: Option<f64>,
}

fn elapsed_ms(now_ms: i64, since_ms: i64) -> Option<i64> {
    now_ms.checked_sub(since_ms).filter(|elapsed| *elapsed >= 0)
}

fn latest_observed_timestamp(cached: Option<i64>, reading: &SensorReading<i64>) -> Option<i64> {
    match (cached, reading.valid().copied()) {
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
    lot2: bool,
    boiler_preheat_before_ms: i64,
) -> PresenceContext {
    let previous_home = state.last_zone_home;
    let current_home = snapshot.zone_home.valid().copied();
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
                if let Some(empty_since) = snapshot.house_empty_since_ms.valid().copied() {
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
    let preheat = update_preheat_latch(
        state,
        someone_home,
        snapshot.return_expected_ms.valid().copied(),
        now_ms,
        lot2,
        boiler_preheat_before_ms,
    );
    let tier = classify_absence(
        someone_home,
        forced,
        state.house_empty_since_ms,
        now_ms,
        preheat,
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
    let forced_reading = snapshot.absence_forced.valid().copied();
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

/// Preheat-window decision with Lot 2 anti-chatter latching.
///
/// * Shadow (`lot2 == false`): the exact Lot 1 fixed window
///   `[-PREHEAT_AFTER_MS ; PREHEAT_BEFORE_MS]`, no latch side effects.
/// * Schedule/Full: the window upper bound becomes the coordinated
///   `boiler_preheat_before_ms`; once `PreheatingReturn` is entered for a
///   given `return_expected_ms` it stays latched (even if the adaptive
///   estimate fluctuates) until the real return, a changed expectation, or
///   the post-return grace expiry — which also clears the TRV latch.
fn update_preheat_latch(
    state: &mut EngineState,
    someone_home: Option<bool>,
    return_expected_ms: Option<i64>,
    now_ms: i64,
    lot2: bool,
    boiler_preheat_before_ms: i64,
) -> bool {
    if !lot2 {
        return someone_home == Some(false)
            && return_expected_ms
                .and_then(|returned| returned.checked_sub(now_ms))
                .is_some_and(|difference| {
                    (-PREHEAT_AFTER_MS..=PREHEAT_BEFORE_MS).contains(&difference)
                });
    }
    let expired = return_expected_ms
        .is_some_and(|returned| now_ms > returned.saturating_add(PREHEAT_AFTER_MS));
    if someone_home == Some(true) || return_expected_ms.is_none() || expired {
        state.preheat_latched_return_ms = None;
        state.preheat_trv_latched_return_ms = None;
    }
    let Some(return_ms) = return_expected_ms else {
        return false;
    };
    if someone_home != Some(false) {
        return false;
    }
    // A changed return expectation invalidates both latches.
    if state
        .preheat_latched_return_ms
        .is_some_and(|latched| latched != return_ms)
    {
        state.preheat_latched_return_ms = None;
        state.preheat_trv_latched_return_ms = None;
    }
    let in_window = return_ms.checked_sub(now_ms).is_some_and(|difference| {
        (-PREHEAT_AFTER_MS..=boiler_preheat_before_ms).contains(&difference)
    });
    let latched = state.preheat_latched_return_ms == Some(return_ms)
        && now_ms <= return_ms.saturating_add(PREHEAT_AFTER_MS);
    let active = in_window || latched;
    if active {
        state.preheat_latched_return_ms = Some(return_ms);
    }
    active
}

fn classify_absence(
    someone_home: Option<bool>,
    forced: bool,
    empty_since_ms: Option<i64>,
    now_ms: i64,
    preheat: bool,
) -> Option<AbsenceTier> {
    let away_duration_ms = match (someone_home, empty_since_ms) {
        (Some(false), Some(since)) => elapsed_ms(now_ms, since),
        _ => None,
    };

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

pub(crate) fn normal_targets(snapshot: &WorldSnapshot, now_ms: i64) -> Targets {
    let hour = local_hour(now_ms);
    let salon = match snapshot.schedule_salon.valid().copied() {
        Some(true) => match hour {
            Some(value) if value < 8.0 || value >= 21.5 => snapshot.heating_salon_night.finite(),
            Some(value) if value >= 18.0 => snapshot.heating_salon_evening.finite(),
            Some(_) => snapshot.heating_salon_day.finite(),
            None => None,
        },
        Some(false) => snapshot.heating_salon_night.finite(),
        None => None,
    };
    let bedroom = match snapshot.schedule_bedroom.valid().copied() {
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

/// Lot 2 deferred bedroom TRV opening during `PreheatingReturn`.
///
/// While the coordinated preheat is running and the chambre adaptive lead
/// time says the bedroom must not be heated yet (`now < return - chambre
/// preheat`), the bedroom target is held at the away value so no bedroom
/// demand reaches the TRV. Once the opening time arrives — or the opening
/// already fired for this `return_expected_ms` — the normal target applies
/// and the TRV latch is set. Frost protection, valve lock and cooldowns stay
/// authoritative downstream (they never read this hold as a safety override).
fn apply_deferred_bedroom_trv(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    tier: Option<AbsenceTier>,
    context: &ThermalContext,
    targets: &mut Targets,
) {
    if tier != Some(AbsenceTier::PreheatingReturn) {
        return;
    }
    let (Some(chambre_preheat_ms), Some(return_ms)) = (
        context.chambre_preheat_ms,
        snapshot.return_expected_ms.valid().copied(),
    ) else {
        // Unlearned chambre model (or unknown return): normal target at once.
        return;
    };
    let open_at_ms = return_ms.saturating_sub(chambre_preheat_ms);
    if state.preheat_trv_latched_return_ms != Some(return_ms) && now_ms < open_at_ms {
        targets.bedroom = snapshot.heating_chambre_away.finite();
    } else {
        state.preheat_trv_latched_return_ms = Some(return_ms);
    }
}

/// Next Europe/Paris occurrence of a wall-clock time, `None` when the clock
/// or the time is invalid.
fn stop_time_ms(now_ms: i64, hour: u32, minute: u32) -> Option<i64> {
    let time = chrono::NaiveTime::from_hms_opt(hour, minute, 0)?;
    crate::clock::next_local_occurrence(now_ms, time).ok()
}

/// Per-room inputs for the Lot 2 optimal stop decision.
struct OptimalStopRoom<'a> {
    learned: bool,
    model: Option<&'a ThermalModel>,
    room_temp: Option<f64>,
    current_target: Option<f64>,
    stop_ts_ms: Option<i64>,
}

/// Lot 2 optimal stop (end-of-day early setback) state machine for one room.
///
/// Returns whether the optimal stop is active (caller then substitutes the
/// reduced target). The comfort floor is always `current_target -
/// HYSTERESIS_C`, never the next schedule target. Safety cancellation
/// persists `cancelled_until_ms = stop_ts_ms` to forbid immediate
/// re-engagement, and never fires when less than [`MINIMUM_HEAT_MS`] remains
/// (a micro-restart right before the setback would be pointless).
fn update_optimal_stop(
    active: &mut bool,
    cancelled_until_ms: &mut Option<i64>,
    room: OptimalStopRoom<'_>,
    context: &ThermalContext,
    now_ms: i64,
) -> bool {
    // An expired cancellation clears first.
    if cancelled_until_ms.is_some_and(|until_ms| now_ms >= until_ms) {
        *cancelled_until_ms = None;
    }
    let Some(stop_ts_ms) = room.stop_ts_ms else {
        *active = false;
        return false;
    };
    let Some(remaining_ms) = stop_ts_ms.checked_sub(now_ms) else {
        *active = false;
        return false;
    };
    if remaining_ms <= 0 || remaining_ms > OPTIMAL_STOP_WINDOW_MS {
        *active = false;
        return false;
    }
    let (Some(temp), Some(target)) = (room.room_temp, room.current_target) else {
        *active = false;
        return false;
    };
    if !room.learned {
        *active = false;
        return false;
    }
    let comfort_floor = target - HYSTERESIS_C;
    if *cancelled_until_ms == Some(stop_ts_ms) {
        *active = false;
        return false;
    }
    if *active {
        if temp < comfort_floor && remaining_ms >= MINIMUM_HEAT_MS {
            *active = false;
            *cancelled_until_ms = Some(stop_ts_ms);
            return false;
        }
        // Below the floor with less than MINIMUM_HEAT_MS left: keep the stop
        // active rather than trigger a pointless micro-restart.
        return true;
    }
    let Some(model) = room.model else {
        return false;
    };
    let remaining_min = remaining_ms as f64 / 60_000.0;
    let cooling_minutes = model.predict_cooling_minutes(
        temp,
        comfort_floor,
        &*context.outdoor_fn,
        &*context.sun_fn,
        now_ms,
        OPTIMAL_STOP_WINDOW_MIN,
    );
    // Engage when the room cannot cool to the comfort floor before the
    // setback (never within the horizon, or only after the stop time).
    *active = match cooling_minutes {
        None => true,
        Some(minutes) => minutes >= remaining_min,
    };
    *active
}

/// Lot 2 optimal stop for both rooms. Active only in `Present` tier; the
/// salon stops early toward the 21:30 setback (`heating_salon_night`), the
/// chambre only when `chambre_stop_time` is configured (toward
/// `heating_chambre_eco`). Outside the `Present` tier both flags read false.
fn apply_optimal_stop(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    tier: Option<AbsenceTier>,
    context: &ThermalContext,
    targets: &mut Targets,
) {
    if tier != Some(AbsenceTier::Present) {
        state.salon_optimal_stop_active = false;
        state.chambre_optimal_stop_active = false;
        return;
    }
    let salon_active = update_optimal_stop(
        &mut state.salon_optimal_stop_active,
        &mut state.salon_optimal_stop_cancelled_until_ms,
        OptimalStopRoom {
            learned: state.thermal.salon.learned(),
            model: context.salon_model.as_ref(),
            room_temp: snapshot.salon_temperature.finite(),
            current_target: targets.salon,
            stop_ts_ms: stop_time_ms(now_ms, SALON_STOP_TIME.0, SALON_STOP_TIME.1),
        },
        context,
        now_ms,
    );
    if salon_active {
        targets.salon = snapshot.heating_salon_night.finite();
    }
    let chambre_stop_ts_ms = context
        .chambre_stop_time
        .and_then(|(hour, minute)| stop_time_ms(now_ms, hour, minute));
    let chambre_active = update_optimal_stop(
        &mut state.chambre_optimal_stop_active,
        &mut state.chambre_optimal_stop_cancelled_until_ms,
        OptimalStopRoom {
            learned: state.thermal.chambre.learned(),
            model: context.chambre_model.as_ref(),
            room_temp: snapshot.bedroom_temperature.finite(),
            current_target: targets.bedroom,
            stop_ts_ms: chambre_stop_ts_ms,
        },
        context,
        now_ms,
    );
    if chambre_active {
        targets.bedroom = snapshot.heating_chambre_eco.finite();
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
    let mode = snapshot.vicare_mode.valid().copied();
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
    let charging = snapshot.dhw_charging.valid().copied();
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

/// Result of a cooldown check: whether the transition is allowed, and when
/// it would unblock (`since_ms + required_ms`) when blocked. Computed once
/// per pass and shared by the command gate and the `blocked_until_ms`
/// display attribute, so the two can never diverge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CooldownStatus {
    allowed: bool,
    blocked_until_ms: Option<i64>,
}

impl CooldownStatus {
    const fn allowed() -> Self {
        Self {
            allowed: true,
            blocked_until_ms: None,
        }
    }

    const fn blocked(blocked_until_ms: Option<i64>) -> Self {
        Self {
            allowed: false,
            blocked_until_ms,
        }
    }
}

/// Check a cooldown only against an observed/confirmed timestamp.  No numeric
/// duration is fabricated for a missing timestamp; a future timestamp fails
/// closed.  This preserves startup availability while never advancing state.
/// Returns the full [`CooldownStatus`] so the caller can publish the exact
/// `blocked_until_ms` (`since + required`) alongside the allow/deny gate.
fn cooldown_status(now_ms: i64, since_ms: Option<i64>, required_ms: i64) -> CooldownStatus {
    match since_ms {
        None => CooldownStatus::allowed(),
        Some(since) => match elapsed_ms(now_ms, since) {
            Some(elapsed) if elapsed >= required_ms => CooldownStatus::allowed(),
            _ => CooldownStatus::blocked(since.checked_add(required_ms)),
        },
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

/// Lot 3 cooldown floors handed to [`mode_cooldown_allows`].
///
/// The standard floors (`15 / 45 / 25 min`, no brake) apply everywhere
/// except `Full` mode with a learned, solved salon model, not away, and
/// not on a lost-sensor safety transition — where the reduced Lot 3
/// floors and the `< 2` commanded-starts-per-hour brake apply. Frost and
/// forced-DHW grace bypass cooldowns entirely before the floors are
/// consulted, and away cooldowns stay strictly authoritative.
#[derive(Debug, Clone, Copy)]
struct CooldownFloors {
    /// Minimum heat time before a stop transition.
    minimum_heat_ms: i64,
    /// Off cooldown before a start, daytime (Paris hour >= 8).
    day_off_ms: i64,
    /// Off cooldown before a start, nighttime.
    night_off_ms: i64,
    /// Anti-short-cycle brake on commanded mode starts, when active.
    max_starts_per_hour: Option<usize>,
}

impl CooldownFloors {
    fn new(
        mode: ThermalControlMode,
        salon_model_ready: bool,
        away: bool,
        both_lost: bool,
        inertia_stop_active: bool,
    ) -> Self {
        let reduced = mode == ThermalControlMode::Full && salon_model_ready && !away && !both_lost;
        Self {
            // The 10 min floor applies ONLY to inertia stops; optimal-stop
            // (Lot 2) and standard cuts keep MINIMUM_HEAT_MS (15 min).
            minimum_heat_ms: if reduced && inertia_stop_active {
                INERTIA_MIN_HEAT_MS
            } else {
                MINIMUM_HEAT_MS
            },
            day_off_ms: if reduced {
                INERTIA_DAY_OFF_COOLDOWN_MS
            } else {
                DAY_OFF_COOLDOWN_MS
            },
            night_off_ms: if reduced {
                INERTIA_NIGHT_OFF_COOLDOWN_MS
            } else {
                NIGHT_OFF_COOLDOWN_MS
            },
            max_starts_per_hour: reduced.then_some(INERTIA_MAX_MODE_STARTS_PER_HOUR),
        }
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
    floors: CooldownFloors,
    now_ms: i64,
) -> CooldownStatus {
    if frost || forced_dhw_grace(presence, desired, now_ms) {
        return CooldownStatus::allowed();
    }
    let Some(current_active) = observed.active else {
        return CooldownStatus::blocked(None);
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
        return cooldown_status(now_ms, since, required);
    }

    if current_active && !desired_active {
        return cooldown_status(
            now_ms,
            state.heating_started_ms.or(last_change),
            floors.minimum_heat_ms,
        );
    }
    if !current_active {
        let Some(hour) = local_hour(now_ms) else {
            return CooldownStatus::blocked(None);
        };
        // Lot 3 anti-short-cycle brake: whenever the reduced off cooldown
        // applies (Full + learned salon model), commanded heating-mode
        // starts are capped per sliding hour — never the raw burner count.
        if let Some(max_starts) = floors.max_starts_per_hour {
            if state.heating_mode_starts_last_hour(now_ms) >= max_starts {
                return CooldownStatus::blocked(None);
            }
        }
        let required = if hour >= 8.0 {
            floors.day_off_ms
        } else {
            floors.night_off_ms
        };
        return cooldown_status(now_ms, state.heating_stopped_ms.or(last_change), required);
    }

    // Exact mode changes within the heating class still need anti-rebound
    // protection, although they are not normal start/stop transitions.
    cooldown_status(now_ms, last_change, MINIMUM_HEAT_MS)
}

#[allow(clippy::too_many_arguments)]
fn build_commands(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    observed: ObservedHeating,
    desired_mode: Option<VicareMode>,
    vicare_target: Option<f64>,
    frost: bool,
    both_lost: bool,
    inertia_stop_active: bool,
    cooldown: CooldownStatus,
    returned_home: bool,
) -> Vec<Command> {
    let mut commands = Vec::new();
    if let Some(desired) = desired_mode {
        if mode_change_needed(observed, desired) && cooldown.allowed {
            let reason = if frost {
                "frost protection below 8C"
            } else if both_lost {
                "both room sensors lost; 17C safety heating"
            } else if inertia_stop_active && !desired.is_heating() {
                "inertia anticipation stop"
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
            .with_confirmation(Confirmation::VicareMode(desired));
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
    if let Some(command) = clear_forced_absence_command(snapshot, returned_home) {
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
    let observed_ms = snapshot.vicare_last_mode_change_ms.valid().copied();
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
    if snapshot
        .house_empty_since_ms
        .valid()
        .copied()
        .map(|ms| ms.div_euclid(1_000))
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

/// Auto-clear the forced-absence helper on an observed `0 -> >0` return home
/// (incident 2027-01-01: the house stayed stuck in forced absence — 16 °C
/// salon / 14 °C chambre — for 2 h 21 min until a manual reset).
///
/// Emits only on a genuine empty-to-occupied edge (`previous_home == Some(0)`
/// with a current count `> 0`) while the helper still reads `Valid(true)`.
/// A helper turned `on` manually while still at home (`previous_home` `None`
/// or `Some(> 0)`) must stay `on`, and a cold boot (`previous_home == None`)
/// never clears. The presence evaluation itself is untouched: on the return
/// tick the tier is still `ForcedAway` (the snapshot still reads `on`), and
/// the house exits forced absence on the next tick once HA echoes the
/// cleared helper. `SetHelper` carries no ViCare cost and no confirmation.
fn clear_forced_absence_command(snapshot: &WorldSnapshot, returned_home: bool) -> Option<Command> {
    if !returned_home || snapshot.absence_forced.valid().copied() != Some(true) {
        return None;
    }
    Some(Command::new(
        ControlDomain::Heating,
        CommandAction::SetHelper {
            entity_id: ABSENCE_FORCED_ENTITY.to_owned(),
            value: HelperValue::Bool(false),
        },
        "auto-clear forced absence on return home",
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
    let mode = desired_mode.or_else(|| snapshot.vicare_mode.valid().copied());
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

/// Lot 3 explainability reason, computed in the same pass as `desired_mode`
/// and `commands`. Precedence (highest first), each variant unambiguous:
///
/// 1. `Frost` — frost demand beats everything.
/// 2. `SensorsLost` — both room sensors lost (17 °C fallback).
/// 3. `CooldownBlocked` — a mode change is needed and the cooldown blocks it.
/// 4. `PreheatingReturn` — coordinated preheat window active.
/// 5. `Away` — away tier and not heating.
/// 6. `DemandBoth` / `DemandSalon` / `DemandChambre` — room demands.
/// 7. `InertiaStop` — Full mode only, inertia cut salon, no bedroom demand.
/// 8. `OptimalStop` — optimal stop active, no demand.
/// 9. `Idle` — desired mode known, targets reached.
/// 10. `Unknown` — insufficient data.
#[allow(clippy::too_many_arguments)]
fn compute_reason(
    demands: RoomDemands,
    both_lost: bool,
    presence: PresenceContext,
    desired_mode: Option<VicareMode>,
    observed: ObservedHeating,
    cooldown: CooldownStatus,
    inertia_stop_active: bool,
    full: bool,
    salon_optimal_stop_active: bool,
    chambre_optimal_stop_active: bool,
) -> HeatingReason {
    // 1. Frost beats everything.
    if demands.frost {
        return HeatingReason::Frost;
    }
    // 2. Both room sensors lost.
    if both_lost {
        return HeatingReason::SensorsLost;
    }
    // 3. Cooldown blocked a needed mode change.
    if let Some(desired) = desired_mode {
        if mode_change_needed(observed, desired) && !cooldown.allowed {
            return HeatingReason::CooldownBlocked;
        }
    }
    // 4. Coordinated preheat window active.
    if presence.tier == Some(AbsenceTier::PreheatingReturn) {
        return HeatingReason::PreheatingReturn;
    }
    // 5. Away and not heating. At this point in the precedence chain Frost
    //    and SensorsLost have already returned, so `desired_mode` is
    //    `ForcedNormal` (heating) exactly when `demands.salon ||
    //    demands.bedroom` — the `desired_mode.is_heating()` term would be
    //    redundant. `heating` is simply the room demands.
    let heating = demands.salon || demands.bedroom;
    if presence.tier.is_some_and(|tier| tier.is_away()) && !heating {
        return HeatingReason::Away(presence.tier.unwrap_or(AbsenceTier::LongAway));
    }
    // 6. Room demands.
    if demands.salon && demands.bedroom {
        return HeatingReason::DemandBoth;
    }
    if demands.salon {
        return HeatingReason::DemandSalon;
    }
    if demands.bedroom {
        return HeatingReason::DemandChambre;
    }
    // 7. Inertia stop: Full mode only, inertia cut the salon demand and no
    //    bedroom demand survives (otherwise DemandChambre/DemandBoth won).
    if full && inertia_stop_active && !demands.bedroom {
        return HeatingReason::InertiaStop;
    }
    // 8. Optimal stop active and no demand remains.
    if salon_optimal_stop_active || chambre_optimal_stop_active {
        return HeatingReason::OptimalStop;
    }
    // 9. Idle: desired mode known, targets reached.
    if desired_mode.is_some() {
        return HeatingReason::Idle;
    }
    // 10. Unknown: insufficient data.
    HeatingReason::Unknown
}

/// Build the `sensor.hestia_heating_decision` sensor value (Lot 3
/// explainability). State = stable snake_case reason; attributes carry the
/// French label, cooldown block timestamp, room targets, absence tier,
/// inertia decision, optimal-stop flags and the computed preheat start
/// (ISO-8601 Europe/Paris). Optional attributes are omitted when absent or
/// non-finite — never emitted as JSON `null`.
#[allow(clippy::too_many_arguments)]
fn build_decision_sensor(
    reason: HeatingReason,
    blocked_until_ms: Option<i64>,
    targets: Targets,
    presence: PresenceContext,
    inertia_decision: Option<&'static str>,
    salon_optimal_stop_active: bool,
    chambre_optimal_stop_active: bool,
    return_expected_ms: Option<i64>,
    boiler_preheat_before_ms: i64,
    now_ms: i64,
) -> SensorValue {
    let mut sensor = SensorValue::new("sensor.hestia_heating_decision", reason.as_str())
        .with_attribute("label", reason.label_fr())
        .with_attribute("salon_optimal_stop_active", salon_optimal_stop_active)
        .with_attribute("chambre_optimal_stop_active", chambre_optimal_stop_active);
    if let Some(blocked_until_ms) = blocked_until_ms {
        sensor = sensor.with_attribute("blocked_until_ms", blocked_until_ms);
    }
    if let Some(salon) = targets.salon.filter(|value| value.is_finite()) {
        sensor = sensor.with_attribute("salon_target", salon);
    }
    if let Some(bedroom) = targets.bedroom.filter(|value| value.is_finite()) {
        sensor = sensor.with_attribute("bedroom_target", bedroom);
    }
    if let Some(tier) = presence.tier {
        sensor = sensor.with_attribute("absence_tier", tier.as_str());
    }
    if let Some(inertia) = inertia_decision {
        sensor = sensor.with_attribute("inertia_decision", inertia);
    }
    // `preheat_start` = `return_expected_ms - boiler_preheat_before_ms`,
    // formatted as ISO-8601 Europe/Paris. Emitted only while a return is
    // actually expected: the house must be empty (`someone_home ==
    // Some(false)`) and the return must not be past its post-return grace
    // window (`now_ms <= ret_ms + PREHEAT_AFTER_MS`), so a stale date is
    // never published while the house is present. Omitted when the return
    // is unknown, expired, or the timestamp is unrepresentable.
    let preheat_start_ms = match (presence.someone_home, return_expected_ms) {
        (Some(false), Some(ret_ms)) if now_ms <= ret_ms.saturating_add(PREHEAT_AFTER_MS) => {
            ret_ms.checked_sub(boiler_preheat_before_ms)
        }
        _ => None,
    };
    if let Some(preheat_start_ms) = preheat_start_ms {
        if let Ok(local) = crate::clock::paris_datetime(preheat_start_ms) {
            sensor = sensor.with_attribute("preheat_start", local.to_rfc3339());
        }
    }
    sensor
}

#[cfg(test)]
mod tests {
    use super::evaluate;
    use crate::domain::model::{EngineState, WorldSnapshot};
    use crate::domain::types::{
        AbsenceTier, CommandAction, Confirmation, ControlDomain, HelperValue, SensorReading,
        VicareMode,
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

    fn forced_absence_clear_commands(
        decision: &super::HeatingDecision,
    ) -> Vec<&crate::domain::types::Command> {
        decision
            .commands
            .iter()
            .filter(|command| {
                matches!(
                    &command.action,
                    CommandAction::SetHelper { entity_id, .. }
                        if entity_id == super::ABSENCE_FORCED_ENTITY
                )
            })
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
        assert_eq!(
            command.confirmation,
            Some(Confirmation::VicareMode(VicareMode::Dhw))
        );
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
    fn return_home_auto_clears_the_forced_absence_helper() {
        let now = day_ms();
        let mut snapshot = snapshot();
        snapshot.zone_home = valid(1);
        snapshot.absence_forced = valid(true);
        let mut state = EngineState {
            last_zone_home: Some(0),
            ..EngineState::default()
        };

        let decision = evaluate(&snapshot, &mut state, now, false, false);

        let clears = forced_absence_clear_commands(&decision);
        assert_eq!(clears.len(), 1);
        assert_eq!(clears[0].domain, ControlDomain::Heating);
        assert_eq!(
            clears[0].action,
            CommandAction::SetHelper {
                entity_id: super::ABSENCE_FORCED_ENTITY.to_owned(),
                value: HelperValue::Bool(false),
            }
        );
        assert_eq!(clears[0].reason, "auto-clear forced absence on return home");
        assert_eq!(clears[0].confirmation, None);
        assert_eq!(clears[0].vicare_cost(), 0);

        // Any occupant count > 0 is a return, not just exactly one.
        let mut snapshot_two = snapshot.clone();
        snapshot_two.zone_home = valid(2);
        let mut state_two = EngineState {
            last_zone_home: Some(0),
            ..EngineState::default()
        };
        let decision_two = evaluate(&snapshot_two, &mut state_two, now, false, false);
        assert_eq!(forced_absence_clear_commands(&decision_two).len(), 1);

        // Once the helper has been cleared, later ticks emit nothing.
        snapshot.absence_forced = valid(false);
        let next = evaluate(&snapshot, &mut state, now + 60_000, false, false);
        assert!(forced_absence_clear_commands(&next).is_empty());
    }

    #[test]
    fn forced_absence_clear_requires_a_genuine_return_edge() {
        let now = day_ms();
        let mut home = snapshot();
        home.zone_home = valid(1);
        home.absence_forced = valid(true);

        // Helper turned `on` manually while still at home (1 -> 1): it must
        // stay `on` — no return edge occurred.
        let mut state = EngineState {
            last_zone_home: Some(1),
            ..EngineState::default()
        };
        let decision = evaluate(&home, &mut state, now, false, false);
        assert!(forced_absence_clear_commands(&decision).is_empty());

        // Cold boot: no previous count observed, never clear.
        let mut state = EngineState::default();
        let decision = evaluate(&home, &mut state, now, false, false);
        assert!(forced_absence_clear_commands(&decision).is_empty());

        // Still away (0 -> 0): no return edge.
        let mut away = snapshot();
        away.zone_home = valid(0);
        away.absence_forced = valid(true);
        let mut state = EngineState {
            last_zone_home: Some(0),
            ..EngineState::default()
        };
        let decision = evaluate(&away, &mut state, now, false, false);
        assert!(forced_absence_clear_commands(&decision).is_empty());

        // Current count unreadable: fail closed, no edge detected.
        let mut unreadable = snapshot();
        unreadable.zone_home = SensorReading::Unavailable;
        unreadable.absence_forced = valid(true);
        let mut state = EngineState {
            last_zone_home: Some(0),
            ..EngineState::default()
        };
        let decision = evaluate(&unreadable, &mut state, now, false, false);
        assert!(forced_absence_clear_commands(&decision).is_empty());
    }

    #[test]
    fn forced_absence_clear_requires_the_helper_still_on() {
        let now = day_ms();
        for reading in [
            valid(false),
            SensorReading::Unavailable,
            SensorReading::Unknown,
        ] {
            let mut snapshot = snapshot();
            snapshot.zone_home = valid(1);
            snapshot.absence_forced = reading.clone();
            let mut state = EngineState {
                last_zone_home: Some(0),
                ..EngineState::default()
            };
            let decision = evaluate(&snapshot, &mut state, now, false, false);
            assert!(
                forced_absence_clear_commands(&decision).is_empty(),
                "absence_forced = {reading:?} must not emit a clear"
            );
        }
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

    // --- Lot 2: coordinated adaptive preheating & optimal stop -----------------

    use super::evaluate_with_thermal;
    use crate::domain::thermal::{ThermalContext, ThermalModel, TriggerRoom};
    use crate::domain::types::ThermalControlMode;

    const MIN_MS: i64 = 60_000;

    /// Hand-built Lot 2 context with constant simulation weather (5 °C
    /// outdoor, no sun) so preheat/cooling simulations are deterministic.
    fn lot2_context(
        mode: ThermalControlMode,
        boiler_preheat_before_ms: i64,
        chambre_preheat_ms: Option<i64>,
        salon_model: Option<ThermalModel>,
        chambre_model: Option<ThermalModel>,
    ) -> ThermalContext {
        ThermalContext {
            mode,
            chambre_stop_time: None,
            boiler_preheat_before_ms,
            chambre_preheat_ms,
            trigger_room: TriggerRoom::Both,
            salon_model,
            chambre_model,
            salon_target_c: None,
            chambre_target_c: None,
            outdoor_fn: Box::new(|_| 5.0),
            sun_fn: Box::new(|_| 0.0),
        }
    }

    /// Physically consistent model with an adjustable cooling constant:
    /// at `q_now = 0` the room cools toward the 5 °C outdoor temperature at
    /// a rate governed by `k` only.
    fn cooling_model(k: f64) -> ThermalModel {
        ThermalModel {
            h: 10.0,
            c: 0.02,
            k,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        }
    }

    fn mark_learned(state: &mut EngineState) {
        state.thermal.salon.heat_windows = 9.0;
        state.thermal.salon.idle_windows = 9.0;
        state.thermal.chambre.heat_windows = 9.0;
        state.thermal.chambre.idle_windows = 9.0;
    }

    /// Away-for-5h snapshot with a return expected in `ret_in_ms`.
    fn away_snapshot(now: i64, ret_in_ms: i64) -> WorldSnapshot {
        let mut snapshot = snapshot();
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = valid(now - 5 * 60 * MIN_MS);
        snapshot.return_expected_ms = valid(now + ret_in_ms);
        snapshot
    }

    fn away_state(now: i64) -> EngineState {
        EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 5 * 60 * MIN_MS),
            ..EngineState::default()
        }
    }

    /// 2026-01-15T20:00:00Z = 21:00 Europe/Paris (winter, UTC+1): the salon
    /// evening target applies and the 21:30 setback is 30 min away.
    fn evening_ms() -> i64 {
        ms("2026-01-15T20:00:00Z")
    }

    /// Evening snapshot: present, salon at the 19.5 °C evening target.
    fn evening_snapshot(now: i64) -> WorldSnapshot {
        let mut snapshot = snapshot();
        snapshot.salon_temperature = valid(19.5);
        snapshot.heating_salon_evening = valid(19.5);
        snapshot.heating_salon_night = valid(17.0);
        let _ = now;
        snapshot
    }

    #[test]
    fn shadow_mode_ignores_the_thermal_context_end_to_end() {
        let now = evening_ms();
        let snapshot = away_snapshot(now, 2 * 60 * MIN_MS);
        let mut learned = away_state(now);
        mark_learned(&mut learned);
        // A context that would change everything in Schedule mode: 30 min
        // boiler window, deferred TRV, slow-cooling models inside the optimal
        // stop window, configured chambre stop time.
        let mut context = lot2_context(
            ThermalControlMode::Shadow,
            30 * MIN_MS,
            Some(20 * MIN_MS),
            Some(cooling_model(0.02)),
            Some(cooling_model(0.02)),
        );
        context.chambre_stop_time = Some((21, 45));

        let mut state_a = learned.clone();
        let mut state_b = learned.clone();
        let decision_a = evaluate(&snapshot, &mut state_a, now, false, false);
        let decision_b =
            evaluate_with_thermal(&snapshot, &mut state_b, now, false, false, &context);

        // Byte-identical regulation and state: Shadow never reads the
        // context for regulation. The Lot 3 inertia decision is a shadow
        // observation, not regulation: the backward-compat shadow context
        // carries no model ("not_learned"), while the Shadow-mode context
        // reports what its model implies ("outside_band": 19.0 °C sits at
        // the 19.0 °C target, outside [18.6, 19.0)). The Lot 3
        // explainability sensor (`sensor.hestia_heating_decision`) is
        // observability, not regulation: its `inertia_decision` attribute
        // and `preheat_start` (which reads `boiler_preheat_before_ms`)
        // legitimately differ between the two shadow contexts, so it is
        // excluded from the regulation comparison along with `reason` and
        // `blocked_until_ms`.
        assert_eq!(decision_a.inertia_decision, Some("not_learned"));
        assert_eq!(decision_b.inertia_decision, Some("outside_band"));
        let regulation = |decision: &super::HeatingDecision| super::HeatingDecision {
            inertia_decision: None,
            reason: super::HeatingReason::Unknown,
            blocked_until_ms: None,
            sensors: decision
                .sensors
                .iter()
                .filter(|sensor| sensor.entity_id != "sensor.hestia_heating_decision")
                .cloned()
                .collect(),
            ..decision.clone()
        };
        assert_eq!(regulation(&decision_a), regulation(&decision_b));
        assert_eq!(state_a, state_b);
        // The fixed 3 h Lot 1 window still applies (2 h < 3 h): preheating,
        // where a 30 min coordinated window would not engage.
        assert_eq!(decision_a.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(state_a.preheat_latched_return_ms, None);
        assert_eq!(state_a.preheat_trv_latched_return_ms, None);
        assert!(!state_a.salon_optimal_stop_active);
        assert!(!state_a.chambre_optimal_stop_active);
    }

    #[test]
    fn schedule_mode_uses_the_coordinated_boiler_preheat_window() {
        let now = day_ms();
        let context = lot2_context(ThermalControlMode::Schedule, 45 * MIN_MS, None, None, None);
        // Return in 40 min: inside the 45 min coordinated window.
        let snapshot = away_snapshot(now, 40 * MIN_MS);
        let mut state = away_state(now);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(state.preheat_latched_return_ms, Some(now + 40 * MIN_MS));

        // Return in 50 min: outside the 45 min window, long away instead.
        let snapshot = away_snapshot(now, 50 * MIN_MS);
        let mut state = away_state(now);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::LongAway));
        assert_eq!(state.preheat_latched_return_ms, None);

        // Shadow keeps the fixed 3 h window for the same 50 min return.
        let mut state = away_state(now);
        let decision = evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
    }

    #[test]
    fn preheat_latch_survives_fluctuation_and_clears_on_return_change_or_expiry() {
        let now = day_ms();
        let ret_ms = now + 50 * MIN_MS;
        let mut state = away_state(now);
        // Enter PreheatingReturn with a 60 min coordinated window.
        let wide = lot2_context(ThermalControlMode::Schedule, 60 * MIN_MS, None, None, None);
        let snap = away_snapshot(now, 50 * MIN_MS);
        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &wide);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(state.preheat_latched_return_ms, Some(ret_ms));

        // +30 min fluctuation: the estimate shrinks to 30 min. Ten minutes
        // later the return is 40 min away — outside the new window — but the
        // latch keeps PreheatingReturn engaged.
        let narrow = lot2_context(ThermalControlMode::Schedule, 30 * MIN_MS, None, None, None);
        let later = now + 10 * MIN_MS;
        let snap = away_snapshot(later, 40 * MIN_MS);
        let decision = evaluate_with_thermal(&snap, &mut state, later, false, false, &narrow);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(state.preheat_latched_return_ms, Some(ret_ms));

        // Return home: both latches clear.
        state.preheat_trv_latched_return_ms = Some(ret_ms);
        let mut home = snapshot();
        home.zone_home = valid(1);
        let decision = evaluate_with_thermal(&home, &mut state, later, false, false, &narrow);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::Present));
        assert_eq!(state.preheat_latched_return_ms, None);
        assert_eq!(state.preheat_trv_latched_return_ms, None);

        // A changed return expectation clears both latches and does not
        // re-enter on the stale latch.
        let mut state = away_state(now);
        state.preheat_latched_return_ms = Some(ret_ms);
        state.preheat_trv_latched_return_ms = Some(ret_ms);
        let moved_ret = ret_ms + 40 * MIN_MS;
        let snapshot = away_snapshot(now, 90 * MIN_MS);
        debug_assert_eq!(snapshot.return_expected_ms.valid(), Some(&moved_ret));
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &narrow);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::LongAway));
        assert_eq!(state.preheat_latched_return_ms, None);
        assert_eq!(state.preheat_trv_latched_return_ms, None);

        // Past the post-return grace (ret + 2 h): latches clear, no preheat.
        let mut state = away_state(now);
        state.preheat_latched_return_ms = Some(ret_ms);
        state.preheat_trv_latched_return_ms = Some(ret_ms);
        let expired = ret_ms + 2 * 60 * MIN_MS + 1;
        let mut snapshot = away_snapshot(expired, 0);
        snapshot.return_expected_ms = valid(ret_ms);
        let decision = evaluate_with_thermal(&snapshot, &mut state, expired, false, false, &wide);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::LongAway));
        assert_eq!(state.preheat_latched_return_ms, None);
        assert_eq!(state.preheat_trv_latched_return_ms, None);
    }

    #[test]
    fn deferred_bedroom_trv_holds_away_target_until_open_time_then_latches() {
        let now = day_ms();
        let ret_ms = now + 50 * MIN_MS;
        let context = lot2_context(
            ThermalControlMode::Schedule,
            60 * MIN_MS,
            Some(20 * MIN_MS),
            None,
            None,
        );
        let mut state = away_state(now);
        let mut snapshot = away_snapshot(now, 50 * MIN_MS);
        snapshot.bedroom_temperature = valid(15.0);

        // Before `ret - chambre_preheat` (now + 30 min): the bedroom target
        // is held at the away value, suppressing the bedroom demand.
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(decision.bedroom_target, Some(14.0));
        assert!(!decision.bedroom_demand);
        assert_eq!(state.preheat_trv_latched_return_ms, None);

        // At now + 35 min the opening time has passed: normal target, demand
        // resumes, and the TRV latch is set for this return.
        let later = now + 35 * MIN_MS;
        let snapshot = away_snapshot(later, 15 * MIN_MS);
        let mut snapshot = snapshot;
        snapshot.bedroom_temperature = valid(15.0);
        let decision = evaluate_with_thermal(&snapshot, &mut state, later, false, false, &context);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(decision.bedroom_target, Some(17.0));
        assert!(decision.bedroom_demand);
        assert_eq!(state.preheat_trv_latched_return_ms, Some(ret_ms));

        // Once latched, the normal target applies immediately.
        let even_later = now + 40 * MIN_MS;
        let mut snapshot = away_snapshot(even_later, 10 * MIN_MS);
        snapshot.bedroom_temperature = valid(15.0);
        let decision =
            evaluate_with_thermal(&snapshot, &mut state, even_later, false, false, &context);
        assert_eq!(decision.bedroom_target, Some(17.0));
        assert_eq!(state.preheat_trv_latched_return_ms, Some(ret_ms));

        // Unlearned chambre (no adaptive lead time): normal target at once.
        let context = lot2_context(ThermalControlMode::Schedule, 60 * MIN_MS, None, None, None);
        let mut state = away_state(now);
        let mut snapshot = away_snapshot(now, 50 * MIN_MS);
        snapshot.bedroom_temperature = valid(15.0);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.bedroom_target, Some(17.0));
        assert_eq!(state.preheat_trv_latched_return_ms, None);
    }

    #[test]
    fn optimal_stop_engages_only_when_the_room_cannot_cool_to_the_comfort_floor() {
        let now = evening_ms();
        // Slow cooling (k = 0.02): 19.5 -> 19.1 takes ~84 min, unreachable
        // within the 60 min horizon -> engage 30 min before the 21:30 stop.
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let snapshot = evening_snapshot(now);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(decision.salon_target, Some(17.0));

        // Medium cooling (k = 0.04): floor reached in ~42 min >= 30 min
        // remaining -> still engage.
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.04)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(decision.salon_target, Some(17.0));

        // Fast cooling (k = 0.08): the floor is reached in ~21 min < 30 min
        // remaining -> do NOT engage. This pins the floor to
        // `current_target - HYSTERESIS_C` (19.1 °C): against the next target
        // (17.0 °C) the same model would cool for hours and wrongly engage.
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.08)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(!state.salon_optimal_stop_active);
        assert_eq!(decision.salon_target, Some(19.5));
    }

    #[test]
    fn optimal_stop_respects_the_sixty_minute_cap() {
        // 20:00 Paris: the 21:30 setback is 90 min away, outside the cap.
        let now = ms("2026-01-15T19:00:00Z");
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let snapshot = evening_snapshot(now);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(!state.salon_optimal_stop_active);
        assert_eq!(decision.salon_target, Some(19.5));
    }

    #[test]
    fn optimal_stop_boiler_cut_respects_minimum_heat_ms() {
        let now = evening_ms();
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut snapshot = evening_snapshot(now);
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        // Boiler started 5 min ago: the optimal stop may engage, but the
        // mode cut must wait for the 15 min minimum heat.
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 5 * MIN_MS),
            heating_started_ms: Some(now - 5 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        assert!(
            mode_commands(&decision).is_empty(),
            "cut blocked by MINIMUM_HEAT_MS"
        );

        // After 20 min of heating the same cut is allowed.
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 20 * MIN_MS),
            heating_started_ms: Some(now - 20 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(mode_commands(&decision).len(), 1);
    }

    #[test]
    fn optimal_stop_cancels_below_the_floor_and_persists_the_cancellation() {
        let now = evening_ms();
        let stop_ts_ms = now + 30 * MIN_MS; // 21:30 Paris = 20:30 UTC
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let snapshot = evening_snapshot(now);
        let _ = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);

        // Five minutes later the room is below the comfort floor with 25 min
        // remaining (>= 15 min): cancel and persist the cancellation.
        let later = now + 5 * MIN_MS;
        let mut snapshot = evening_snapshot(later);
        snapshot.salon_temperature = valid(19.0);
        let decision = evaluate_with_thermal(&snapshot, &mut state, later, false, false, &context);
        assert!(!state.salon_optimal_stop_active);
        assert_eq!(
            state.salon_optimal_stop_cancelled_until_ms,
            Some(stop_ts_ms)
        );
        assert_eq!(decision.salon_target, Some(19.5));

        // The cancellation forbids re-engagement for this setback.
        let decision = evaluate_with_thermal(&snapshot, &mut state, later, false, false, &context);
        assert!(!state.salon_optimal_stop_active);
        assert_eq!(decision.salon_target, Some(19.5));

        // After the setback time the cancellation clears (and the next
        // setback is a full day away, outside the cap).
        let after = stop_ts_ms + 5 * MIN_MS;
        let snapshot = evening_snapshot(after);
        let _ = evaluate_with_thermal(&snapshot, &mut state, after, false, false, &context);
        assert_eq!(state.salon_optimal_stop_cancelled_until_ms, None);
        assert!(!state.salon_optimal_stop_active);
    }

    #[test]
    fn optimal_stop_does_not_cancel_when_less_than_minimum_heat_remains() {
        let now = evening_ms();
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let snapshot = evening_snapshot(now);
        let _ = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);

        // 21:20 Paris: 10 min before the setback, below the floor. No
        // pointless micro-restart: the stop stays active.
        let late = now + 20 * MIN_MS;
        let mut snapshot = evening_snapshot(late);
        snapshot.salon_temperature = valid(19.0);
        let decision = evaluate_with_thermal(&snapshot, &mut state, late, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(state.salon_optimal_stop_cancelled_until_ms, None);
        assert_eq!(decision.salon_target, Some(17.0));
    }

    #[test]
    fn chambre_optimal_stop_requires_the_configured_stop_time() {
        // 21:15 Paris: a 22:00 chambre stop is 45 min away.
        let now = ms("2026-01-15T20:15:00Z");
        let mut context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            None,
            Some(cooling_model(0.02)),
        );
        context.chambre_stop_time = Some((22, 0));
        let mut state = EngineState::default();
        // Only the chambre model is learned.
        state.thermal.chambre.heat_windows = 9.0;
        state.thermal.chambre.idle_windows = 9.0;
        let mut snapshot = snapshot();
        snapshot.bedroom_temperature = valid(17.0);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.chambre_optimal_stop_active);
        assert_eq!(decision.bedroom_target, Some(16.0));
        assert!(!state.salon_optimal_stop_active);

        // Without `HESTIA_CHAMBRE_STOP_TIME` the chambre never stops early.
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            None,
            Some(cooling_model(0.02)),
        );
        let mut state = EngineState::default();
        state.thermal.chambre.heat_windows = 9.0;
        state.thermal.chambre.idle_windows = 9.0;
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(!state.chambre_optimal_stop_active);
        assert_eq!(decision.bedroom_target, Some(17.0));
    }

    #[test]
    fn frost_and_lost_sensors_override_preheat_latching_and_optimal_stop() {
        let now = day_ms();
        // Frost during a deferred TRV hold: the frost demand wins over the
        // held away target.
        let context = lot2_context(
            ThermalControlMode::Schedule,
            60 * MIN_MS,
            Some(20 * MIN_MS),
            None,
            None,
        );
        let mut state = away_state(now);
        let mut snapshot = away_snapshot(now, 50 * MIN_MS);
        snapshot.bedroom_temperature = valid(7.5);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.bedroom_target, Some(14.0));
        assert!(decision.bedroom_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(mode_commands(&decision)
            .iter()
            .any(|command| command.frost_bypass));

        // Frost inside the optimal stop window: never engages from a frost
        // temperature, and an active stop cancels while frost heats.
        let evening = evening_ms();
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let mut snapshot = evening_snapshot(evening);
        snapshot.salon_temperature = valid(7.5);
        let decision =
            evaluate_with_thermal(&snapshot, &mut state, evening, false, false, &context);
        assert!(!state.salon_optimal_stop_active);
        assert!(decision.salon_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));

        // Frost while a latched preheat is active: the latch only selects
        // targets, the frost demand and its cooldown bypass stay
        // authoritative.
        let latched_now = day_ms();
        let ret_ms = latched_now + 50 * MIN_MS;
        let wide = lot2_context(ThermalControlMode::Schedule, 60 * MIN_MS, None, None, None);
        let narrow = lot2_context(ThermalControlMode::Schedule, 30 * MIN_MS, None, None, None);
        let mut state = away_state(latched_now);
        let snap = away_snapshot(latched_now, 50 * MIN_MS);
        let _ = evaluate_with_thermal(&snap, &mut state, latched_now, false, false, &wide);
        assert_eq!(state.preheat_latched_return_ms, Some(ret_ms));
        // The window shrinks (fluctuation) but the latch holds the episode...
        let later = latched_now + 10 * MIN_MS;
        let mut snap = away_snapshot(later, 40 * MIN_MS);
        snap.salon_temperature = valid(7.5);
        let decision = evaluate_with_thermal(&snap, &mut state, later, false, false, &narrow);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert!(decision.salon_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(mode_commands(&decision)
            .iter()
            .any(|command| command.frost_bypass));

        // Both sensors lost inside the window: the 17 °C safety fallback
        // stays authoritative and the flags read false.
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let mut snapshot = evening_snapshot(evening);
        snapshot.salon_temperature = SensorReading::Unavailable;
        snapshot.bedroom_temperature = SensorReading::Unknown;
        let decision =
            evaluate_with_thermal(&snapshot, &mut state, evening, false, false, &context);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert_eq!(decision.vicare_target, Some(17.0));
        assert!(!state.salon_optimal_stop_active);
        assert!(!state.chambre_optimal_stop_active);
    }

    // --- Lot 3: inertia regulation (Full mode) --------------------------------

    /// Stop-scenario model: residual heat (`q_now = 1`) overshoots the
    /// target within minutes after a stop (constant 5 °C outdoor, no sun —
    /// matches `lot2_context` weather).
    fn inertia_stop_model(q_now: f64) -> ThermalModel {
        ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.02,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now,
        }
    }

    /// Start-scenario model: from cold with a slow `tau` and strong `k`,
    /// the room keeps cooling for about an hour after a start command.
    fn inertia_start_model() -> ThermalModel {
        ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.5,
            s: 0.0,
            tau_min: 90.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        }
    }

    /// Midday snapshot: salon inside the day-target band, boiler observed
    /// through `vicare_mode` (which drives `heating_active`).
    fn band_snapshot(now: i64, salon_temp: f64, mode: VicareMode) -> WorldSnapshot {
        let mut snapshot = snapshot();
        snapshot.salon_temperature = valid(salon_temp);
        snapshot.vicare_mode = valid(mode);
        let _ = now;
        snapshot
    }

    #[test]
    fn lot3_full_inertia_stop_clears_salon_demand_with_ten_minute_floor() {
        let now = day_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        // Salon calling for heat (previous demand), 18.8 °C inside
        // [18.6, 19.0), residual heat projects an overshoot >= 19.0 °C.
        let snapshot = band_snapshot(now, 18.8, VicareMode::ForcedNormal);
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 12 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 12 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);

        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(
            !decision.salon_demand,
            "inertia stop clears the salon demand"
        );
        assert!(!decision.bedroom_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        // 12 min of heat >= the reduced 10 min inertia floor: the cut fires.
        let commands = mode_commands(&decision);
        assert_eq!(commands.len(), 1);
        assert_eq!(
            commands[0].action,
            CommandAction::SetVicareMode(VicareMode::Dhw)
        );
        assert_eq!(commands[0].reason, "inertia anticipation stop");

        // 8 min of heat < 10 min: the demand is still cleared (the decision
        // is published) but the mode command waits for the floor.
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 8 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 8 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(!decision.salon_demand);
        assert!(
            mode_commands(&decision).is_empty(),
            "cut blocked by INERTIA_MIN_HEAT_MS (10 min)"
        );

        // Schedule mode: same decision string, zero actuation.
        let schedule = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 12 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 12 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &schedule);
        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(decision.salon_demand, "Schedule never acts on inertia");
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(mode_commands(&decision).is_empty());
    }

    #[test]
    fn lot3_inertia_stop_never_clears_a_legitimate_bedroom_demand() {
        let now = day_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        // Bedroom cold (15.0 < 16.6): a legitimate bedroom demand coexists
        // with the salon inertia stop.
        let mut snapshot = band_snapshot(now, 18.8, VicareMode::ForcedNormal);
        snapshot.bedroom_temperature = valid(15.0);
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 12 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 12 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);

        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(!decision.salon_demand, "salon demand cleared by inertia");
        assert!(decision.bedroom_demand, "bedroom demand must survive");
        assert_eq!(
            decision.desired_mode,
            Some(VicareMode::ForcedNormal),
            "the bedroom demand keeps the boiler heating"
        );
        assert!(
            mode_commands(&decision).is_empty(),
            "no mode transition while the bedroom still calls for heat"
        );
    }

    #[test]
    fn lot3_full_inertia_start_uses_reduced_off_cooldown_and_brake() {
        let now = day_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_start_model()),
            None,
        );
        // Salon idle (previous demand false), 18.8 °C inside the band, the
        // projected trough crosses 18.6 °C -> anticipate the start.
        let snapshot = band_snapshot(now, 18.8, VicareMode::Dhw);
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 30 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 30 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);

        assert_eq!(decision.inertia_decision, Some("start"));
        assert!(decision.salon_demand, "inertia start sets the salon demand");
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        // 30 min off >= the reduced 20 min daytime floor, brake open (0 < 2).
        let commands = mode_commands(&decision);
        assert_eq!(commands.len(), 1);
        assert_eq!(
            commands[0].action,
            CommandAction::SetVicareMode(VicareMode::ForcedNormal)
        );

        // 15 min off < 20 min reduced daytime floor: no command yet.
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 15 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 15 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("start"));
        assert!(decision.salon_demand);
        assert!(
            mode_commands(&decision).is_empty(),
            "start blocked by INERTIA_DAY_OFF_COOLDOWN_MS (20 min)"
        );

        // Hard brake: 2 commanded mode starts in the sliding hour block the
        // inertia start at the decision level.
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 30 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 30 * MIN_MS),
            heating_mode_start_times_ms: vec![now - 10 * MIN_MS, now - 20 * MIN_MS],
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(
            decision.inertia_decision,
            Some("inertia_blocked_short_cycle")
        );
        assert!(!decision.salon_demand, "blocked start keeps the demand off");
        assert!(mode_commands(&decision).is_empty());

        // A single start in the hour leaves the brake open.
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 30 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 30 * MIN_MS),
            heating_mode_start_times_ms: vec![now - 10 * MIN_MS],
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("start"));
        assert_eq!(mode_commands(&decision).len(), 1);
    }

    #[test]
    fn lot3_full_inertia_start_at_night_uses_fifteen_minute_floor() {
        // 23:30 UTC = 00:30 Europe/Paris: night target 17.0 °C applies.
        let now = ms("2026-01-15T23:30:00Z");
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_start_model()),
            None,
        );
        // 16.8 °C inside the night band [16.6, 17.0).
        let snapshot = band_snapshot(now, 16.8, VicareMode::Dhw);
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 16 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 16 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.salon_target, Some(17.0));
        assert_eq!(decision.inertia_decision, Some("start"));
        assert!(
            mode_commands(&decision).len() == 1,
            "16 min off >= the reduced 15 min night floor"
        );

        // 14 min off < 15 min: blocked.
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 14 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 14 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("start"));
        assert!(mode_commands(&decision).is_empty());
    }

    #[test]
    fn lot3_shadow_and_schedule_keep_standard_cooldowns_and_report_same_decision() {
        let now = day_ms();
        // Standard (non-inertia) start: 18.5 °C is below the band floor, so
        // the regular hysteresis demands heat in every mode.
        let snapshot = band_snapshot(now, 18.5, VicareMode::Dhw);
        let starts = vec![now - 10 * MIN_MS, now - 20 * MIN_MS];
        for mode in [
            ThermalControlMode::Shadow,
            ThermalControlMode::Schedule,
            ThermalControlMode::Full,
        ] {
            let context = lot2_context(mode, 180 * MIN_MS, None, Some(inertia_start_model()), None);
            // 30 min off: standard 45 min daytime floor blocks Shadow and
            // Schedule; the reduced 20 min floor lets Full through.
            let mut state = EngineState {
                heating_stopped_ms: Some(now - 30 * MIN_MS),
                vicare_last_mode_change_ms: Some(now - 30 * MIN_MS),
                ..EngineState::default()
            };
            mark_learned(&mut state);
            let decision =
                evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
            assert!(decision.salon_demand, "regular hysteresis demand: {mode:?}");
            assert_eq!(
                decision.inertia_decision,
                Some("outside_band"),
                "same decision string in every mode: {mode:?}"
            );
            match mode {
                ThermalControlMode::Full => assert_eq!(mode_commands(&decision).len(), 1),
                _ => assert!(
                    mode_commands(&decision).is_empty(),
                    "standard 45 min floor untouched in {mode:?}"
                ),
            }

            // 50 min off with 2 commanded starts in the hour: the Lot 3
            // brake blocks Full only; Shadow/Schedule have no brake and
            // their standard 45 min floor has passed.
            let mut state = EngineState {
                heating_stopped_ms: Some(now - 50 * MIN_MS),
                vicare_last_mode_change_ms: Some(now - 50 * MIN_MS),
                heating_mode_start_times_ms: starts.clone(),
                ..EngineState::default()
            };
            mark_learned(&mut state);
            let decision =
                evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
            match mode {
                ThermalControlMode::Full => assert!(
                    mode_commands(&decision).is_empty(),
                    "anti-short-cycle brake blocks the Full-mode start"
                ),
                _ => assert_eq!(
                    mode_commands(&decision).len(),
                    1,
                    "no brake outside Full: {mode:?}"
                ),
            }
        }

        // Inertia-start scenario: the exact same decision string is
        // reported in all three modes, but only Full actuates it.
        let snapshot = band_snapshot(now, 18.8, VicareMode::Dhw);
        for (mode, expected_demand) in [
            (ThermalControlMode::Shadow, false),
            (ThermalControlMode::Schedule, false),
            (ThermalControlMode::Full, true),
        ] {
            let context = lot2_context(mode, 180 * MIN_MS, None, Some(inertia_start_model()), None);
            let mut state = EngineState {
                heating_stopped_ms: Some(now - 30 * MIN_MS),
                vicare_last_mode_change_ms: Some(now - 30 * MIN_MS),
                ..EngineState::default()
            };
            mark_learned(&mut state);
            let decision =
                evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
            assert_eq!(
                decision.inertia_decision,
                Some("start"),
                "identical shadow string in {mode:?}"
            );
            assert_eq!(
                decision.salon_demand, expected_demand,
                "actuation only in Full: {mode:?}"
            );
        }
    }

    #[test]
    fn lot3_optimal_stop_keeps_fifteen_minute_minimum_heat_in_full_mode() {
        let now = evening_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut snapshot = evening_snapshot(now);
        snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
        snapshot.heating_state = valid("heat".to_owned());
        // Boiler started 12 min ago: above the 10 min inertia floor but
        // below the 15 min standard floor. The optimal stop is NOT an
        // inertia stop, so MINIMUM_HEAT_MS stays authoritative.
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 12 * MIN_MS),
            heating_started_ms: Some(now - 12 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(
            decision.inertia_decision,
            Some("outside_band"),
            "19.5 °C vs the 17.0 °C night target is outside the band"
        );
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        assert!(
            mode_commands(&decision).is_empty(),
            "optimal-stop cut still gated by MINIMUM_HEAT_MS (15 min) in Full"
        );

        // After 16 min the same cut is allowed.
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 16 * MIN_MS),
            heating_started_ms: Some(now - 16 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(mode_commands(&decision).len(), 1);
    }

    #[test]
    fn lot3_frost_and_lost_sensors_override_inertia() {
        let now = day_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        // Frost: 7.5 °C with a model that would project an overshoot — the
        // frost demand and its cooldown bypass stay strictly authoritative.
        let snapshot = band_snapshot(now, 7.5, VicareMode::Dhw);
        let mut state = EngineState {
            salon_demand: true,
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("outside_band"));
        assert!(decision.salon_demand, "frost demand is never cleared");
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(mode_commands(&decision)
            .iter()
            .any(|command| command.frost_bypass));

        // Both sensors lost: the 17 °C fallback wins, no inertia simulation.
        let mut snapshot = band_snapshot(now, 18.8, VicareMode::Dhw);
        snapshot.salon_temperature = SensorReading::Unavailable;
        snapshot.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snapshot, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("none"));
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert_eq!(decision.vicare_target, Some(17.0));
    }

    // --- Lot 2 mutation triage: boundary and guard tests ----------------------

    /// The sensor-loss alert waits for the full 30 min and fires at exactly
    /// 30 min (pins SENSOR_LOSS_ALERT_MS against arithmetic mutants that
    /// shrink the constant).
    #[test]
    fn sensor_loss_alert_requires_the_full_thirty_minutes() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = SensorReading::Unavailable;
        let mut state = EngineState {
            salon_sensor_loss_since_ms: Some(now - 29 * MIN_MS),
            ..EngineState::default()
        };
        let early = evaluate(&snap, &mut state, now, false, false);
        assert!(early.alerts.is_empty(), "29 min < 30 min: no alert yet");

        let mut state = EngineState {
            salon_sensor_loss_since_ms: Some(now - 30 * MIN_MS),
            ..EngineState::default()
        };
        let due = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(due.alerts.len(), 1, "exactly 30 min: alert due");
    }

    /// The post-return preheat grace extends PREHEAT_AFTER_MS (2 h) past the
    /// expected return: a return expected 1 h + 1 s ago is still inside the
    /// fixed Lot 1 window (pins PREHEAT_AFTER_MS against arithmetic mutants,
    /// which all shrink the constant below 1 h + 1 s).
    #[test]
    fn preheat_grace_covers_return_expected_one_hour_ago() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(now - 5 * 60 * MIN_MS);
        snap.return_expected_ms = valid(now - 3_601_000); // 1 h + 1 s ago
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 5 * 60 * MIN_MS),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
    }

    /// A mode-change timestamp observed only in the HA snapshot (not yet
    /// mirrored into the state) still blocks the start cooldown.
    #[test]
    fn cooldown_honours_snapshot_only_mode_change_timestamp() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // demand -> ForcedNormal desired
        snap.vicare_mode = valid(VicareMode::Dhw); // observed inactive
        snap.vicare_last_mode_change_ms = valid(now - 60_000); // 1 min ago
        let mut state = EngineState::default(); // no mirrored timestamp
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(
            mode_commands(&decision).is_empty(),
            "recent observed mode change must block the start (45 min day floor)"
        );
    }

    /// local_hour includes the seconds term: at 21:30:01 Paris the hour is
    /// 21.5003 (>= 21.5 setback); dropping or multiplying the seconds term
    /// moves it below 21.5 and wrongly selects the evening target.
    #[test]
    fn local_hour_seconds_term_counts_at_the_setback_boundary() {
        let now = ms("2026-01-15T20:30:01Z"); // 21:30:01 Europe/Paris
        let mut snap = snapshot();
        snap.heating_salon_evening = valid(19.5);
        snap.heating_salon_night = valid(17.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(
            decision.salon_target,
            Some(17.0),
            "21:30:01 is past the 21:30 setback"
        );
    }

    /// Only an observed home -> empty transition starts a new empty interval:
    /// a stale `last_zone_home = 0` must not seed `house_empty_since_ms`.
    #[test]
    fn empty_interval_requires_an_observed_home_to_empty_transition() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = SensorReading::Unknown;
        let mut state = EngineState {
            last_zone_home: Some(0),
            ..EngineState::default()
        };
        let _ = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(state.house_empty_since_ms, None);
    }

    /// The cold-boot seed fallback must not overwrite an existing departure
    /// timestamp with the HA helper value.
    #[test]
    fn cold_boot_seed_does_not_overwrite_existing_departure_timestamp() {
        let now = day_ms();
        let t1 = now - 3 * 60 * MIN_MS;
        let t2 = now - 60 * MIN_MS;
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(t2);
        let mut state = EngineState {
            house_empty_since_ms: Some(t1),
            ..EngineState::default()
        };
        let _ = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(state.house_empty_since_ms, Some(t1));
    }

    /// At exactly return + PREHEAT_AFTER_MS the preheat is not yet expired:
    /// both latches survive (pins the strict `>` expiry comparison).
    #[test]
    fn preheat_latch_survives_at_exact_grace_expiry() {
        let now = day_ms();
        let ret = now + 50 * MIN_MS;
        let at = ret + 2 * 60 * MIN_MS; // exactly return + 2 h
        let context = lot2_context(ThermalControlMode::Schedule, 60 * MIN_MS, None, None, None);
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(at - 5 * 60 * MIN_MS);
        snap.return_expected_ms = valid(ret);
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(at - 5 * 60 * MIN_MS),
            preheat_latched_return_ms: Some(ret),
            preheat_trv_latched_return_ms: Some(ret),
            ..EngineState::default()
        };
        let decision = evaluate_with_thermal(&snap, &mut state, at, false, false, &context);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(state.preheat_latched_return_ms, Some(ret));
        assert_eq!(state.preheat_trv_latched_return_ms, Some(ret));
    }

    /// Someone being home clears the preheat latches even when a return is
    /// still expected (pins the `||` chain against an `&&` mutant, which by
    /// precedence becomes `(home && no_return) || expired`).
    #[test]
    fn preheat_latches_clear_when_home_with_pending_return() {
        let now = day_ms();
        let ret = now + 60 * MIN_MS;
        let context = lot2_context(ThermalControlMode::Schedule, 60 * MIN_MS, None, None, None);
        let mut snap = snapshot();
        snap.zone_home = valid(1);
        snap.return_expected_ms = valid(ret);
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 5 * 60 * MIN_MS),
            preheat_latched_return_ms: Some(ret),
            preheat_trv_latched_return_ms: Some(ret),
            ..EngineState::default()
        };
        let _ = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert_eq!(state.preheat_latched_return_ms, None);
        assert_eq!(state.preheat_trv_latched_return_ms, None);
    }

    /// Exactly 2 h away is MediumAway, not ShortOuting.
    #[test]
    fn absence_tier_boundary_at_exactly_two_hours() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(now - 2 * 60 * MIN_MS);
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 2 * 60 * MIN_MS),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::MediumAway));
    }

    /// Exactly 08:00 Paris selects the day target, not the night target.
    #[test]
    fn normal_targets_boundary_at_exactly_eight_am() {
        let now = ms("2026-01-15T07:00:00Z"); // 08:00:00 Europe/Paris
        let mut snap = snapshot();
        snap.heating_salon_day = valid(19.0);
        snap.heating_salon_night = valid(17.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.salon_target, Some(19.0));
    }

    /// At the exact deferred-TRV open time the bedroom target is released and
    /// the latch is set (pins the strict `now_ms < open_at_ms` hold).
    #[test]
    fn deferred_trv_releases_at_exact_open_time() {
        let now = day_ms();
        let ret = now + 50 * MIN_MS;
        let open_at = ret - 20 * MIN_MS; // = now + 30 min
        let context = lot2_context(
            ThermalControlMode::Schedule,
            60 * MIN_MS,
            Some(20 * MIN_MS),
            None,
            None,
        );
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(open_at - 5 * 60 * MIN_MS);
        snap.return_expected_ms = valid(ret);
        snap.bedroom_temperature = valid(15.0);
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(open_at - 5 * 60 * MIN_MS),
            ..EngineState::default()
        };
        let decision = evaluate_with_thermal(&snap, &mut state, open_at, false, false, &context);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(decision.bedroom_target, Some(17.0));
        assert_eq!(state.preheat_trv_latched_return_ms, Some(ret));
    }

    /// A persisted optimal-stop cancellation clears at its exact expiry
    /// (pins the `now_ms >= until_ms` clear), here with the setback far
    /// outside the engagement window.
    #[test]
    fn optimal_stop_cancellation_clears_at_exact_expiry() {
        let now = day_ms(); // 13:00 Paris: the 21:30 setback is 8.5 h away
        let context = lot2_context(ThermalControlMode::Schedule, 180 * MIN_MS, None, None, None);
        let snap = snapshot();
        let mut state = EngineState {
            salon_optimal_stop_cancelled_until_ms: Some(now),
            ..EngineState::default()
        };
        let _ = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert_eq!(state.salon_optimal_stop_cancelled_until_ms, None);
    }

    /// With exactly 60 min to the setback the optimal stop still engages
    /// (pins the strict `remaining_ms > OPTIMAL_STOP_WINDOW_MS` cap).
    #[test]
    fn optimal_stop_engages_at_exactly_sixty_minutes_remaining() {
        let now = ms("2026-01-15T19:30:00Z"); // 20:30 Paris: 21:30 in 60 min
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let snap = evening_snapshot(now);
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert_eq!(decision.salon_target, Some(17.0));
    }

    /// An active optimal stop is kept when the room sits exactly at the
    /// comfort floor (pins the strict `temp < comfort_floor` cancel).
    #[test]
    fn optimal_stop_kept_at_exact_comfort_floor() {
        let now = evening_ms(); // 21:00 Paris
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let snap = evening_snapshot(now);
        let _ = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);

        // 21:05 Paris, 25 min remaining (>= MINIMUM_HEAT_MS), room exactly at
        // the comfort floor computed with the same expression as the code.
        let later = now + 5 * MIN_MS;
        let floor = 19.5 - super::HYSTERESIS_C;
        let mut snap = evening_snapshot(later);
        snap.salon_temperature = valid(floor);
        let decision = evaluate_with_thermal(&snap, &mut state, later, false, false, &context);
        assert!(
            state.salon_optimal_stop_active,
            "at the floor the stop holds"
        );
        assert_eq!(state.salon_optimal_stop_cancelled_until_ms, None);
        assert_eq!(decision.salon_target, Some(17.0));
    }

    /// Loss timestamps are set organically on the first invalid pass and the
    /// alert waits for the full 30 min (pins update_loss_timestamp and the
    /// bedroom due condition).
    #[test]
    fn sensor_loss_timestamps_organically_track_and_alert_at_thirty_minutes() {
        let t0 = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = SensorReading::Unavailable;
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();

        let first = evaluate(&snap, &mut state, t0, false, false);
        assert!(first.alerts.is_empty());
        assert_eq!(state.salon_sensor_loss_since_ms, Some(t0));
        assert_eq!(state.bedroom_sensor_loss_since_ms, Some(t0));

        let early = evaluate(&snap, &mut state, t0 + 5 * MIN_MS, false, false);
        assert!(early.alerts.is_empty(), "5 min < 30 min: no alert");

        let due = evaluate(&snap, &mut state, t0 + 30 * MIN_MS, false, false);
        assert_eq!(due.alerts.len(), 1, "30 min: alert due");
    }

    /// Full sensor recovery clears the alert-episode marker so a later
    /// episode can alert again (pins both `!` on the recovery condition).
    #[test]
    fn sensor_recovery_clears_alert_episode_marker() {
        let t0 = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = SensorReading::Unavailable;
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let _ = evaluate(&snap, &mut state, t0, false, false);
        let due = evaluate(&snap, &mut state, t0 + 30 * MIN_MS, false, false);
        assert_eq!(due.alerts.len(), 1);
        assert_eq!(state.last_sensor_alert_ms, Some(t0 + 30 * MIN_MS));

        snap.salon_temperature = valid(19.0);
        snap.bedroom_temperature = valid(19.0);
        let _ = evaluate(&snap, &mut state, t0 + 31 * MIN_MS, false, false);
        assert_eq!(state.last_sensor_alert_ms, None);
        assert_eq!(state.salon_sensor_loss_since_ms, None);
        assert_eq!(state.bedroom_sensor_loss_since_ms, None);
    }

    /// While one sensor remains continuously lost, a partial recovery must
    /// not clear the episode marker and re-trigger the alert.
    #[test]
    fn no_realert_during_continuous_loss_after_partial_recovery() {
        let t0 = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = SensorReading::Unavailable;
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let _ = evaluate(&snap, &mut state, t0, false, false);
        let _ = evaluate(&snap, &mut state, t0 + 30 * MIN_MS, false, false);
        assert_eq!(state.last_sensor_alert_ms, Some(t0 + 30 * MIN_MS));

        // Salon recovers; bedroom stays lost.
        snap.salon_temperature = valid(19.0);
        let partial = evaluate(&snap, &mut state, t0 + 31 * MIN_MS, false, false);
        assert!(partial.alerts.is_empty(), "same continuous episode");
        let still = evaluate(&snap, &mut state, t0 + 32 * MIN_MS, false, false);
        assert!(still.alerts.is_empty(), "same continuous episode");
        assert_eq!(state.last_sensor_alert_ms, Some(t0 + 30 * MIN_MS));
    }

    /// An observed stop transition records `heating_stopped_ms` and clears
    /// `heating_started_ms`.
    #[test]
    fn observed_stop_transition_records_stopped_timestamp() {
        let now = day_ms();
        let snap = snapshot(); // vicare_mode Dhw -> observed inactive
        let mut state = EngineState {
            heating_started_ms: Some(now - 60_000),
            ..EngineState::default()
        };
        let _ = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(state.heating_started_ms, None);
        assert_eq!(state.heating_stopped_ms, Some(now));
    }

    /// No charge-off timestamp is recorded without a prior charging state.
    #[test]
    fn dhw_charge_off_not_recorded_without_prior_charging() {
        let now = day_ms();
        let snap = snapshot(); // dhw_charging = false
        let mut state = EngineState {
            ecs_last_charging: Some(false),
            ..EngineState::default()
        };
        let _ = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(state.ecs_last_charge_off_ms, None);
    }

    /// The charging -> idle transition records the charge-off timestamp.
    #[test]
    fn dhw_charge_off_recorded_on_charging_to_idle_transition() {
        let now = day_ms();
        let snap = snapshot();
        let mut state = EngineState {
            ecs_last_charging: Some(true),
            ..EngineState::default()
        };
        let _ = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(state.ecs_last_charge_off_ms, Some(now));
    }

    /// An existing charge-off timestamp is not overwritten while the state
    /// still reads charging.
    #[test]
    fn dhw_charge_off_timestamp_not_overwritten_while_charging_state() {
        let now = day_ms();
        let t_old = now - 60 * MIN_MS;
        let snap = snapshot();
        let mut state = EngineState {
            ecs_last_charging: Some(true),
            ecs_last_charge_off_ms: Some(t_old),
            ..EngineState::default()
        };
        let _ = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(state.ecs_last_charge_off_ms, Some(t_old));
    }

    /// Supply at exactly 50.0 C is not "hot", so the post-ECS cap does not
    /// apply to the boosted target.
    #[test]
    fn post_ecs_hot_boundary_at_exactly_fifty_degrees() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(16.0); // large deficit -> 21.0 boost
        snap.supply_temperature = valid(50.0);
        let mut state = EngineState {
            ecs_last_charging: Some(false),
            ecs_last_charge_off_ms: Some(now - 5 * MIN_MS),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.vicare_target, Some(21.0));
    }

    /// Hot supply without a recent charge-off does not cap the target.
    #[test]
    fn post_ecs_hot_requires_a_recent_charge_off() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(16.0);
        snap.supply_temperature = valid(51.0);
        let mut state = EngineState {
            ecs_last_charging: Some(false),
            ..EngineState::default() // no charge-off record
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.vicare_target, Some(21.0));
    }

    /// The post-ECS hot window ends at exactly 15 min after the charge-off.
    #[test]
    fn post_ecs_hot_window_ends_at_exactly_fifteen_minutes() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(16.0);
        snap.supply_temperature = valid(51.0);
        let mut state = EngineState {
            ecs_last_charging: Some(false),
            ecs_last_charge_off_ms: Some(now - 15 * MIN_MS),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.vicare_target, Some(21.0));
    }

    /// Exactly 8.0 C is not frost: with the target equal to the measurement
    /// there is no demand and no frost bypass.
    #[test]
    fn frost_threshold_boundary_at_exactly_eight_degrees() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(8.0);
        snap.heating_salon_day = valid(8.0); // target == measured
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(!decision.salon_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        assert!(!decision.commands.iter().any(|command| command.frost_bypass));
    }

    /// A readable room with a missing target keeps the mode undecided
    /// (salon side).
    #[test]
    fn desired_mode_none_when_salon_target_missing() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.heating_salon_day = SensorReading::Unknown; // salon target None
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.desired_mode, None);
    }

    /// A readable room with a missing target keeps the mode undecided
    /// (bedroom side).
    #[test]
    fn desired_mode_none_when_bedroom_target_missing() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.heating_chambre_sleep = SensorReading::Unknown; // bedroom target None
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.desired_mode, None);
    }

    /// A frost demand with no available targets still gets the 19 C floor.
    #[test]
    fn frost_demand_without_targets_uses_the_nineteen_degree_floor() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(7.0); // frost
        snap.heating_salon_day = SensorReading::Unknown;
        snap.heating_chambre_sleep = SensorReading::Unknown;
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(decision.salon_demand);
        assert_eq!(decision.vicare_target, Some(19.0));
    }

    /// At exactly 17.5 C the large-deficit boost is the small +1.0 one,
    /// capped at 20.0 C.
    #[test]
    fn boost_boundary_at_exactly_seventeen_point_five() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(17.5);
        snap.heating_salon_day = valid(19.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(decision.salon_demand);
        assert_eq!(decision.vicare_target, Some(20.0));
    }

    /// The large boost adds 2.0 C to the base target; it does not multiply
    /// the base by 2 (here floored back to the 19 C safety floor).
    #[test]
    fn large_boost_adds_two_degrees() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(9.0);
        snap.heating_salon_day = valid(10.0);
        snap.heating_chambre_sleep = valid(10.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(decision.salon_demand);
        assert_eq!(decision.vicare_target, Some(19.0));
    }

    /// No mode command when the observed mode already equals the desired one.
    #[test]
    fn no_mode_command_when_observed_mode_matches_desired() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // demand -> ForcedNormal
        snap.vicare_mode = valid(VicareMode::ForcedNormal); // already heating
        snap.heating_state = valid("heat".to_owned());
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_started_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(mode_commands(&decision).is_empty());
    }

    /// With the mode reading unknown, the heating_state fallback drives the
    /// change detection.
    #[test]
    fn mode_change_detected_from_heating_state_when_mode_unknown() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // demand -> ForcedNormal
        snap.vicare_mode = SensorReading::Unknown;
        snap.heating_state = valid("off".to_owned()); // observed inactive
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(mode_commands(&decision).len(), 1);
    }

    /// An inertia stop coexisting with a legitimate bedroom demand keeps the
    /// boiler heating: the command reason is the room demand, not the
    /// inertia stop.
    #[test]
    fn inertia_stop_with_bedroom_demand_uses_room_heating_reason() {
        let now = day_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        let mut snap = band_snapshot(now, 18.8, VicareMode::Dhw);
        snap.bedroom_temperature = valid(15.0); // legitimate bedroom demand
        let mut state = EngineState {
            salon_demand: true,
            heating_stopped_ms: Some(now - 30 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 30 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(decision.bedroom_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        let commands = mode_commands(&decision);
        assert_eq!(commands.len(), 1);
        assert_eq!(commands[0].reason, "room heating demand");
    }

    /// No target write when the desired target equals the observed one.
    #[test]
    fn no_target_command_when_desired_equals_observed() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // demand, vicare_target = 19.0
        snap.vicare_temperature = valid(19.0); // already there
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.vicare_target, Some(19.0));
        assert!(!decision
            .commands
            .iter()
            .any(|command| { matches!(command.action, CommandAction::SetVicareHeatingTarget(_)) }));
    }

    /// A difference of exactly TARGET_EPSILON_C does not trigger a write.
    #[test]
    fn target_command_epsilon_boundary_at_exactly_point_zero_five() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.schedule_salon = valid(false); // salon target = night value
        snap.heating_salon_night = valid(0.05);
        snap.vicare_temperature = valid(0.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.vicare_target, Some(0.05));
        assert!(!decision
            .commands
            .iter()
            .any(|command| { matches!(command.action, CommandAction::SetVicareHeatingTarget(_)) }));
    }

    /// A loss episode whose start equals the last alert timestamp is not a
    /// new episode.
    #[test]
    fn sensor_alert_not_repeated_when_loss_since_equals_last_alert() {
        let now = day_ms();
        let t = now - 30 * MIN_MS;
        let mut snap = snapshot();
        snap.salon_temperature = SensorReading::Unavailable;
        let mut state = EngineState {
            salon_sensor_loss_since_ms: Some(t),
            last_sensor_alert_ms: Some(t),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(decision.alerts.is_empty(), "same episode: no new alert");
    }

    /// A loss that predates the last alert belongs to the same episode.
    #[test]
    fn sensor_alert_not_repeated_when_loss_predates_last_alert() {
        let now = day_ms();
        let t0 = now - 50 * MIN_MS;
        let mut snap = snapshot();
        snap.salon_temperature = SensorReading::Unavailable;
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState {
            salon_sensor_loss_since_ms: Some(t0),
            bedroom_sensor_loss_since_ms: Some(t0 + 20 * MIN_MS),
            last_sensor_alert_ms: Some(t0 + 30 * MIN_MS),
            ..EngineState::default()
        };
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(decision.alerts.is_empty(), "same episode: no new alert");
    }

    /// The status sensor publishes exact French labels.
    #[test]
    fn status_text_publishes_exact_labels() {
        let now = day_ms();
        let status = |decision: &super::HeatingDecision| {
            decision
                .sensors
                .iter()
                .find(|sensor| sensor.entity_id == "sensor.chauffage_statut")
                .map(|sensor| sensor.value.as_str())
                .unwrap_or("")
                .to_owned()
        };

        // Away -> "Absence".
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(now - 3 * 60 * MIN_MS);
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 3 * 60 * MIN_MS),
            ..EngineState::default()
        };
        assert_eq!(
            status(&evaluate(&snap, &mut state, now, false, false)),
            "Absence"
        );

        // Heating demand -> "Chauffage actif".
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5);
        let mut state = EngineState::default();
        assert_eq!(
            status(&evaluate(&snap, &mut state, now, false, false)),
            "Chauffage actif"
        );

        // Idle, DHW-only desired -> "Eau chaude seule".
        let snap = snapshot();
        let mut state = EngineState::default();
        assert_eq!(
            status(&evaluate(&snap, &mut state, now, false, false)),
            "Eau chaude seule"
        );

        // Undecided mode with unknown observed mode -> "Inconnu".
        let mut snap = snapshot();
        snap.heating_salon_day = SensorReading::Unknown;
        snap.vicare_mode = SensorReading::Unknown;
        let mut state = EngineState::default();
        assert_eq!(
            status(&evaluate(&snap, &mut state, now, false, false)),
            "Inconnu"
        );

        // Undecided mode with observed standby -> "Veille".
        let mut snap = snapshot();
        snap.heating_salon_day = SensorReading::Unknown;
        snap.vicare_mode = valid(VicareMode::Standby);
        let mut state = EngineState::default();
        assert_eq!(
            status(&evaluate(&snap, &mut state, now, false, false)),
            "Veille"
        );
    }

    /// Away with an unknown departure history still reads "Absence".
    #[test]
    fn status_absence_with_unknown_departure_history() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = SensorReading::Unknown;
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.absence_tier, None);
        let status = decision
            .sensors
            .iter()
            .find(|sensor| sensor.entity_id == "sensor.chauffage_statut")
            .map(|sensor| sensor.value.as_str());
        assert_eq!(status, Some("Absence"));
    }

    /// target_text renders non-finite values as "unavailable".
    #[test]
    fn target_text_non_finite_values_are_unavailable() {
        assert_eq!(super::target_text(Some(f64::NAN)), "unavailable");
        assert_eq!(super::target_text(Some(f64::INFINITY)), "unavailable");
        assert_eq!(super::target_text(Some(f64::NEG_INFINITY)), "unavailable");
        assert_eq!(super::target_text(None), "unavailable");
        assert_eq!(super::target_text(Some(19.04)), "19.0");
    }

    /// Full mode with a learned salon but no solved model keeps the standard
    /// cooldown floors (the reduced Lot 3 floors need both).
    #[test]
    fn full_mode_standard_floors_without_solved_model() {
        let now = day_ms();
        let context = lot2_context(ThermalControlMode::Full, 180 * MIN_MS, None, None, None);
        let snap = band_snapshot(now, 18.5, VicareMode::Dhw);
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 30 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 30 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state); // learned, but context.salon_model is None
        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert!(decision.salon_demand);
        assert!(
            mode_commands(&decision).is_empty(),
            "standard 45 min day floor applies without a solved model"
        );
    }

    // --- Lot 3: HeatingReason explainability ---------------------------------

    use super::{build_decision_sensor, compute_reason, CooldownStatus, HeatingReason};

    /// `as_str` maps every variant to its stable snake_case state string.
    #[test]
    fn heating_reason_as_str_covers_every_variant() {
        assert_eq!(HeatingReason::Frost.as_str(), "frost");
        assert_eq!(HeatingReason::SensorsLost.as_str(), "sensors_lost");
        assert_eq!(
            HeatingReason::PreheatingReturn.as_str(),
            "preheating_return"
        );
        assert_eq!(
            HeatingReason::Away(AbsenceTier::ShortOuting).as_str(),
            "away"
        );
        assert_eq!(
            HeatingReason::Away(AbsenceTier::MediumAway).as_str(),
            "away"
        );
        assert_eq!(HeatingReason::Away(AbsenceTier::LongAway).as_str(), "away");
        assert_eq!(
            HeatingReason::Away(AbsenceTier::ForcedAway).as_str(),
            "away"
        );
        assert_eq!(HeatingReason::DemandSalon.as_str(), "demand_salon");
        assert_eq!(HeatingReason::DemandChambre.as_str(), "demand_chambre");
        assert_eq!(HeatingReason::DemandBoth.as_str(), "demand_both");
        assert_eq!(HeatingReason::InertiaStop.as_str(), "inertia_stop");
        assert_eq!(HeatingReason::OptimalStop.as_str(), "optimal_stop");
        assert_eq!(HeatingReason::CooldownBlocked.as_str(), "cooldown_blocked");
        assert_eq!(HeatingReason::Idle.as_str(), "idle");
        assert_eq!(HeatingReason::Unknown.as_str(), "unknown");
    }

    /// `label_fr` maps every variant to its French label; `Away` reflects
    /// the tier.
    #[test]
    fn heating_reason_label_fr_covers_every_variant() {
        assert_eq!(
            HeatingReason::Frost.label_fr(),
            "Hors-gel prioritaire (< 8 °C)"
        );
        assert_eq!(
            HeatingReason::SensorsLost.label_fr(),
            "Sondes d'ambiance perdues (repli 17 °C)"
        );
        assert_eq!(
            HeatingReason::PreheatingReturn.label_fr(),
            "Préchauffage retour prévu"
        );
        assert_eq!(
            HeatingReason::Away(AbsenceTier::ShortOuting).label_fr(),
            "Absence courte (consignes normales)"
        );
        assert_eq!(
            HeatingReason::Away(AbsenceTier::MediumAway).label_fr(),
            "Absence (consignes réduites)"
        );
        assert_eq!(
            HeatingReason::Away(AbsenceTier::LongAway).label_fr(),
            "Absence prolongée (consignes réduites)"
        );
        assert_eq!(
            HeatingReason::Away(AbsenceTier::ForcedAway).label_fr(),
            "Absence forcée (consignes réduites)"
        );
        assert_eq!(HeatingReason::DemandSalon.label_fr(), "Demande salon");
        assert_eq!(HeatingReason::DemandChambre.label_fr(), "Demande chambre");
        assert_eq!(
            HeatingReason::DemandBoth.label_fr(),
            "Demande salon et chambre"
        );
        assert_eq!(
            HeatingReason::InertiaStop.label_fr(),
            "Arrêt anticipé par inertie"
        );
        assert_eq!(
            HeatingReason::OptimalStop.label_fr(),
            "Arrêt anticipé fin de journée"
        );
        assert_eq!(
            HeatingReason::CooldownBlocked.label_fr(),
            "Temporisation chaudière active"
        );
        assert_eq!(
            HeatingReason::Idle.label_fr(),
            "Consignes atteintes (repos)"
        );
        assert_eq!(
            HeatingReason::Unknown.label_fr(),
            "Données insuffisantes / inconnues"
        );
    }

    /// `HeatingReason::default()` is `Unknown` (required by
    /// `HeatingDecision::default()`).
    #[test]
    fn heating_reason_default_is_unknown() {
        assert_eq!(HeatingReason::default(), HeatingReason::Unknown);
    }

    /// Frost beats everything: even with both sensors lost, a cooldown
    /// block, preheating, away, demands, inertia and optimal stop all
    /// active, the reason is `Frost`.
    #[test]
    fn reason_frost_beats_everything() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(7.5); // frost
        snap.bedroom_temperature = SensorReading::Unavailable; // also lost
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(now - 5 * 60 * MIN_MS);
        snap.return_expected_ms = valid(now + 30 * MIN_MS); // preheating
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 5 * 60 * MIN_MS),
            salon_sensor_loss_since_ms: Some(now - 30 * MIN_MS),
            heating_stopped_ms: Some(now), // cooldown would block
            ..EngineState::default()
        };
        mark_learned(&mut state);
        state.salon_optimal_stop_active = true;

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.reason, HeatingReason::Frost);
        assert_eq!(decision.reason.as_str(), "frost");
    }

    /// Both sensors lost (without frost) yields `SensorsLost`.
    #[test]
    fn reason_sensors_lost_when_both_lost() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = SensorReading::Unavailable;
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.reason, HeatingReason::SensorsLost);
        assert_eq!(decision.desired_mode, Some(VicareMode::ForcedNormal));
        assert_eq!(decision.vicare_target, Some(17.0));
    }

    /// A desired mode change blocked by the minimum-heat cooldown yields
    /// `CooldownBlocked` with the exact `blocked_until_ms`.
    #[test]
    fn reason_cooldown_blocked_with_exact_blocked_until_ms() {
        let now = day_ms();
        let mut snap = snapshot();
        // Salon at target, bedroom at target -> desired Dhw; observed
        // ForcedNormal (heating) -> mode change needed (stop).
        snap.vicare_mode = valid(VicareMode::ForcedNormal);
        snap.heating_state = valid("heat".to_owned());
        snap.salon_temperature = valid(19.0);
        snap.bedroom_temperature = valid(17.0);
        // Heating started 5 min ago: MINIMUM_HEAT_MS is 15 min, so the stop
        // is blocked until started + 15 min.
        let started = now - 5 * MIN_MS;
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(started),
            heating_started_ms: Some(started),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.reason, HeatingReason::CooldownBlocked);
        assert_eq!(
            decision.blocked_until_ms,
            Some(started + super::MINIMUM_HEAT_MS),
            "blocked_until_ms = heating_started_ms + MINIMUM_HEAT_MS"
        );
        assert!(mode_commands(&decision).is_empty(), "stop is blocked");
    }

    /// Cooldown block on a start (off cooldown) also reports the exact
    /// `blocked_until_ms`.
    #[test]
    fn reason_cooldown_blocked_on_start_with_exact_blocked_until_ms() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // demand -> ForcedNormal desired
        snap.vicare_mode = valid(VicareMode::Dhw); // observed inactive
                                                   // Stopped 10 min ago: DAY_OFF_COOLDOWN_MS is 45 min (daytime).
        let stopped = now - 10 * MIN_MS;
        let mut state = EngineState {
            heating_stopped_ms: Some(stopped),
            vicare_last_mode_change_ms: Some(stopped),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.reason, HeatingReason::CooldownBlocked);
        assert_eq!(
            decision.blocked_until_ms,
            Some(stopped + super::DAY_OFF_COOLDOWN_MS),
            "blocked_until_ms = heating_stopped_ms + DAY_OFF_COOLDOWN_MS"
        );
        assert!(mode_commands(&decision).is_empty(), "start is blocked");
    }

    /// When the cooldown has passed, the reason is NOT `CooldownBlocked`
    /// and `blocked_until_ms` is `None`.
    #[test]
    fn reason_not_cooldown_blocked_when_cooldown_passed() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // demand
        snap.vicare_mode = valid(VicareMode::Dhw);
        let stopped = now - 60 * MIN_MS; // well past the 45 min day floor
        let mut state = EngineState {
            heating_stopped_ms: Some(stopped),
            vicare_last_mode_change_ms: Some(stopped),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.reason, HeatingReason::DemandSalon);
        assert_eq!(decision.blocked_until_ms, None);
        assert_eq!(mode_commands(&decision).len(), 1);
    }

    /// Preheating return tier yields `PreheatingReturn`.
    #[test]
    fn reason_preheating_return() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(now - 5 * 60 * MIN_MS);
        snap.return_expected_ms = valid(now + 60 * MIN_MS); // inside 3 h window
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 5 * 60 * MIN_MS),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::PreheatingReturn));
        assert_eq!(decision.reason, HeatingReason::PreheatingReturn);
    }

    /// Away tier with no heating demand yields `Away` with the tier.
    #[test]
    fn reason_away_when_away_and_not_heating() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(now - 5 * 60 * MIN_MS); // LongAway
                                                                  // Rooms at their away targets: no demand.
        snap.salon_temperature = valid(16.0); // = heating_salon_away
        snap.bedroom_temperature = valid(14.0); // = heating_chambre_away
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 5 * 60 * MIN_MS),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::LongAway));
        assert_eq!(decision.reason, HeatingReason::Away(AbsenceTier::LongAway));
        assert_eq!(decision.reason.as_str(), "away");
    }

    /// Away tier WITH a heating demand yields the demand reason, not `Away`.
    #[test]
    fn reason_demand_beats_away_when_heating() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.house_empty_since_ms = valid(now - 5 * 60 * MIN_MS); // LongAway
        snap.salon_temperature = valid(10.0); // well below away target -> demand
        let mut state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now - 5 * 60 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.absence_tier, Some(AbsenceTier::LongAway));
        assert_eq!(decision.reason, HeatingReason::DemandSalon);
    }

    /// Salon-only demand yields `DemandSalon`.
    #[test]
    fn reason_demand_salon() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // below 19.0 - 0.4
        snap.bedroom_temperature = valid(17.0); // at target
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(decision.salon_demand);
        assert!(!decision.bedroom_demand);
        assert_eq!(decision.reason, HeatingReason::DemandSalon);
    }

    /// Bedroom-only demand yields `DemandChambre`.
    #[test]
    fn reason_demand_chambre() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(19.0); // at target
        snap.bedroom_temperature = valid(15.0); // below 17.0 - 0.4
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(!decision.salon_demand);
        assert!(decision.bedroom_demand);
        assert_eq!(decision.reason, HeatingReason::DemandChambre);
    }

    /// Both rooms demanding yields `DemandBoth`.
    #[test]
    fn reason_demand_both() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5);
        snap.bedroom_temperature = valid(15.0);
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(decision.salon_demand);
        assert!(decision.bedroom_demand);
        assert_eq!(decision.reason, HeatingReason::DemandBoth);
    }

    /// Inertia stop in Full mode (salon cut, no bedroom demand) yields
    /// `InertiaStop`.
    #[test]
    fn reason_inertia_stop_only_in_full_mode() {
        let now = day_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        // Salon calling for heat (previous demand), 18.8 °C inside the
        // band, residual heat projects an overshoot -> inertia stop.
        let snap = band_snapshot(now, 18.8, VicareMode::ForcedNormal);
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 12 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 12 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(!decision.salon_demand, "inertia cut the salon demand");
        assert!(!decision.bedroom_demand);
        assert_eq!(decision.reason, HeatingReason::InertiaStop);

        // Schedule mode: same inertia decision string, but the salon demand
        // is NOT cut, so the reason is DemandSalon, not InertiaStop.
        let schedule = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 12 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 12 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);
        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &schedule);
        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(decision.salon_demand, "Schedule never acts on inertia");
        assert_eq!(decision.reason, HeatingReason::DemandSalon);
    }

    /// Inertia stop with a legitimate bedroom demand yields `DemandChambre`,
    /// not `InertiaStop`.
    #[test]
    fn reason_inertia_stop_yields_to_bedroom_demand() {
        let now = day_ms();
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(1.0)),
            None,
        );
        let mut snap = band_snapshot(now, 18.8, VicareMode::ForcedNormal);
        snap.bedroom_temperature = valid(15.0); // legitimate bedroom demand
        let mut state = EngineState {
            salon_demand: true,
            heating_started_ms: Some(now - 12 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 12 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert_eq!(decision.inertia_decision, Some("stop"));
        assert!(!decision.salon_demand);
        assert!(decision.bedroom_demand);
        assert_eq!(decision.reason, HeatingReason::DemandChambre);
    }

    /// Optimal stop active with no demand yields `OptimalStop`.
    #[test]
    fn reason_optimal_stop_when_active_and_no_demand() {
        let now = evening_ms();
        let context = lot2_context(
            ThermalControlMode::Schedule,
            180 * MIN_MS,
            None,
            Some(cooling_model(0.02)),
            None,
        );
        let mut state = EngineState::default();
        mark_learned(&mut state);
        let snap = evening_snapshot(now);

        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert!(state.salon_optimal_stop_active);
        assert!(!decision.salon_demand);
        assert!(!decision.bedroom_demand);
        assert_eq!(decision.reason, HeatingReason::OptimalStop);
    }

    /// Idle when targets are reached and the desired mode is known.
    #[test]
    fn reason_idle_when_targets_reached() {
        let now = day_ms();
        let snap = snapshot(); // salon 19.0 = target, bedroom 19.0 > 17.0 target
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert!(!decision.salon_demand);
        assert!(!decision.bedroom_demand);
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        assert_eq!(decision.reason, HeatingReason::Idle);
    }

    /// Unknown when the desired mode cannot be determined (missing target
    /// on a readable room).
    #[test]
    fn reason_unknown_when_desired_mode_undetermined() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.heating_salon_day = SensorReading::Unknown; // salon target None
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.desired_mode, None);
        assert_eq!(decision.reason, HeatingReason::Unknown);
    }

    /// The decision sensor publishes the reason as state and the French
    /// label as attribute.
    #[test]
    fn decision_sensor_publishes_reason_state_and_label() {
        let now = day_ms();
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.5); // demand
        let mut state = EngineState {
            vicare_last_mode_change_ms: Some(now - 3_000_000),
            heating_stopped_ms: Some(now - 3_000_000),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        let sensor = decision
            .sensors
            .iter()
            .find(|s| s.entity_id == "sensor.hestia_heating_decision")
            .expect("decision sensor must be emitted");
        assert_eq!(sensor.value, "demand_salon");
        assert_eq!(
            sensor.attributes.get("label").and_then(|v| v.as_str()),
            Some("Demande salon")
        );
        assert_eq!(
            sensor
                .attributes
                .get("salon_target")
                .and_then(|v| v.as_f64()),
            Some(19.0)
        );
        assert_eq!(
            sensor
                .attributes
                .get("bedroom_target")
                .and_then(|v| v.as_f64()),
            Some(17.0)
        );
        assert_eq!(
            sensor
                .attributes
                .get("salon_optimal_stop_active")
                .and_then(|v| v.as_bool()),
            Some(false)
        );
        assert_eq!(
            sensor
                .attributes
                .get("chambre_optimal_stop_active")
                .and_then(|v| v.as_bool()),
            Some(false)
        );
        assert!(sensor.attributes.contains_key("inertia_decision"));
    }

    /// `preheat_start` is formatted as ISO-8601 Europe/Paris when
    /// `return_expected_ms` is valid, the house is empty and the return is
    /// not past its post-return grace window.
    #[test]
    fn decision_sensor_preheat_start_is_paris_iso8601() {
        let now = day_ms(); // 2026-01-15T12:00:00Z = 13:00 Paris (UTC+1)
        let return_ms = now + 2 * 60 * MIN_MS; // 15:00 Paris
        let boiler_preheat_ms = 60 * MIN_MS; // 1 h
                                             // preheat_start = return - 1 h = 14:00 Paris = 13:00 UTC
        let expected_start_ms = return_ms - boiler_preheat_ms;

        let sensor = build_decision_sensor(
            HeatingReason::PreheatingReturn,
            None,
            super::Targets {
                salon: Some(19.0),
                bedroom: Some(17.0),
            },
            super::PresenceContext {
                someone_home: Some(false),
                forced: false,
                forced_since_ms: None,
                tier: Some(AbsenceTier::PreheatingReturn),
            },
            Some("not_learned"),
            false,
            false,
            Some(return_ms),
            boiler_preheat_ms,
            now,
        );

        let preheat_start = sensor
            .attributes
            .get("preheat_start")
            .and_then(|v| v.as_str())
            .expect("preheat_start must be present");
        // Verify it parses as RFC 3339 and matches the expected instant.
        let parsed = chrono::DateTime::parse_from_rfc3339(preheat_start)
            .expect("preheat_start must be valid RFC 3339");
        assert_eq!(parsed.timestamp_millis(), expected_start_ms);
        // Winter Paris is UTC+1: the offset must be +01:00.
        assert!(preheat_start.ends_with("+01:00"), "got {preheat_start}");
    }

    /// `preheat_start` is omitted while the house is present, even with a
    /// valid future return (the stale-date bug observed live).
    #[test]
    fn decision_sensor_omits_preheat_start_when_present() {
        let now = day_ms();
        let sensor = build_decision_sensor(
            HeatingReason::Idle,
            None,
            super::Targets {
                salon: Some(19.0),
                bedroom: Some(17.0),
            },
            super::PresenceContext {
                someone_home: Some(true),
                forced: false,
                forced_since_ms: None,
                tier: Some(AbsenceTier::Present),
            },
            Some("none"),
            false,
            false,
            Some(now + 2 * 60 * MIN_MS),
            60 * MIN_MS,
            now,
        );
        assert!(!sensor.attributes.contains_key("preheat_start"));
    }

    /// `preheat_start` is omitted once the return is past its post-return
    /// grace window (`now_ms > ret_ms + PREHEAT_AFTER_MS`), still emitted at
    /// the exact boundary (`<=`), and never emitted when the presence is
    /// unknown.
    #[test]
    fn decision_sensor_omits_preheat_start_when_return_expired() {
        let return_ms = day_ms() - 60 * MIN_MS;
        let boiler_preheat_ms = 60 * MIN_MS;
        let sensor_at = |someone_home: Option<bool>, now_ms: i64| {
            build_decision_sensor(
                HeatingReason::PreheatingReturn,
                None,
                super::Targets {
                    salon: Some(19.0),
                    bedroom: Some(17.0),
                },
                super::PresenceContext {
                    someone_home,
                    forced: false,
                    forced_since_ms: None,
                    tier: Some(AbsenceTier::PreheatingReturn),
                },
                Some("none"),
                false,
                false,
                Some(return_ms),
                boiler_preheat_ms,
                now_ms,
            )
        };
        // Expired: now > return + PREHEAT_AFTER_MS (2 h).
        let expired = sensor_at(Some(false), return_ms + super::PREHEAT_AFTER_MS + 1);
        assert!(!expired.attributes.contains_key("preheat_start"));
        // Exact boundary: now == return + PREHEAT_AFTER_MS still emits.
        let boundary = sensor_at(Some(false), return_ms + super::PREHEAT_AFTER_MS);
        assert!(boundary.attributes.contains_key("preheat_start"));
        // Unknown presence: never emits, whatever the return.
        let unknown = sensor_at(None, return_ms);
        assert!(!unknown.attributes.contains_key("preheat_start"));
    }

    /// `preheat_start` is omitted when `return_expected_ms` is `None`.
    #[test]
    fn decision_sensor_omits_preheat_start_when_no_return_expected() {
        let sensor = build_decision_sensor(
            HeatingReason::Idle,
            None,
            super::Targets {
                salon: Some(19.0),
                bedroom: Some(17.0),
            },
            super::PresenceContext {
                someone_home: Some(true),
                forced: false,
                forced_since_ms: None,
                tier: Some(AbsenceTier::Present),
            },
            Some("none"),
            false,
            false,
            None, // no return expected
            180 * MIN_MS,
            day_ms(),
        );
        assert!(!sensor.attributes.contains_key("preheat_start"));
    }

    /// Optional attributes are omitted when absent: no `blocked_until_ms`,
    /// no `absence_tier`, no `salon_target`/`bedroom_target` when `None`.
    #[test]
    fn decision_sensor_omits_absent_optional_attributes() {
        let sensor = build_decision_sensor(
            HeatingReason::Unknown,
            None, // no block
            super::Targets {
                salon: None,
                bedroom: None,
            },
            super::PresenceContext {
                someone_home: None,
                forced: false,
                forced_since_ms: None,
                tier: None, // no tier
            },
            None, // no inertia decision
            false,
            false,
            None,
            180 * MIN_MS,
            day_ms(),
        );
        assert!(!sensor.attributes.contains_key("blocked_until_ms"));
        assert!(!sensor.attributes.contains_key("absence_tier"));
        assert!(!sensor.attributes.contains_key("salon_target"));
        assert!(!sensor.attributes.contains_key("bedroom_target"));
        assert!(!sensor.attributes.contains_key("inertia_decision"));
        assert!(!sensor.attributes.contains_key("preheat_start"));
        // Always-present attributes.
        assert!(sensor.attributes.contains_key("label"));
        assert!(sensor.attributes.contains_key("salon_optimal_stop_active"));
        assert!(sensor
            .attributes
            .contains_key("chambre_optimal_stop_active"));
    }

    /// Non-finite targets are omitted from the decision sensor attributes.
    #[test]
    fn decision_sensor_omits_non_finite_targets() {
        let sensor = build_decision_sensor(
            HeatingReason::Idle,
            None,
            super::Targets {
                salon: Some(f64::NAN),
                bedroom: Some(f64::INFINITY),
            },
            super::PresenceContext {
                someone_home: Some(true),
                forced: false,
                forced_since_ms: None,
                tier: Some(AbsenceTier::Present),
            },
            Some("none"),
            false,
            false,
            None,
            180 * MIN_MS,
            day_ms(),
        );
        assert!(!sensor.attributes.contains_key("salon_target"));
        assert!(!sensor.attributes.contains_key("bedroom_target"));
    }

    /// `blocked_until_ms` attribute is present only when the reason is
    /// `CooldownBlocked` and the cooldown computed a timestamp.
    #[test]
    fn decision_sensor_blocked_until_ms_attribute() {
        let sensor = build_decision_sensor(
            HeatingReason::CooldownBlocked,
            Some(1_700_000_000_000),
            super::Targets {
                salon: Some(19.0),
                bedroom: Some(17.0),
            },
            super::PresenceContext {
                someone_home: Some(true),
                forced: false,
                forced_since_ms: None,
                tier: Some(AbsenceTier::Present),
            },
            Some("none"),
            false,
            false,
            None,
            180 * MIN_MS,
            day_ms(),
        );
        assert_eq!(
            sensor
                .attributes
                .get("blocked_until_ms")
                .and_then(|v| v.as_i64()),
            Some(1_700_000_000_000)
        );
    }

    /// `absence_tier` attribute carries the snake_case tier string.
    #[test]
    fn decision_sensor_absence_tier_attribute() {
        for (tier, expected) in [
            (AbsenceTier::Present, "present"),
            (AbsenceTier::ShortOuting, "short_outing"),
            (AbsenceTier::MediumAway, "medium_away"),
            (AbsenceTier::LongAway, "long_away"),
            (AbsenceTier::ForcedAway, "forced_away"),
            (AbsenceTier::PreheatingReturn, "preheating_return"),
        ] {
            let sensor = build_decision_sensor(
                HeatingReason::Away(tier),
                None,
                super::Targets {
                    salon: Some(16.0),
                    bedroom: Some(14.0),
                },
                super::PresenceContext {
                    someone_home: Some(false),
                    forced: false,
                    forced_since_ms: None,
                    tier: Some(tier),
                },
                Some("none"),
                false,
                false,
                None,
                180 * MIN_MS,
                day_ms(),
            );
            assert_eq!(
                sensor
                    .attributes
                    .get("absence_tier")
                    .and_then(|v| v.as_str()),
                Some(expected),
                "tier {tier:?}"
            );
        }
    }

    /// `compute_reason` directly: CooldownBlocked requires both a needed
    /// mode change AND a blocked cooldown.
    #[test]
    fn compute_reason_cooldown_blocked_requires_mode_change_and_block() {
        let presence = super::PresenceContext {
            someone_home: Some(true),
            forced: false,
            forced_since_ms: None,
            tier: Some(AbsenceTier::Present),
        };
        let demands = super::RoomDemands {
            salon: false,
            bedroom: false,
            frost: false,
        };
        // Observed heating, desired Dhw -> mode change needed.
        let observed = super::ObservedHeating {
            mode: Some(VicareMode::ForcedNormal),
            active: Some(true),
        };
        // Blocked cooldown -> CooldownBlocked.
        let reason = compute_reason(
            demands,
            false,
            presence,
            Some(VicareMode::Dhw),
            observed,
            CooldownStatus::blocked(Some(12345)),
            false,
            false,
            false,
            false,
        );
        assert_eq!(reason, HeatingReason::CooldownBlocked);

        // Allowed cooldown -> not CooldownBlocked (falls to Idle).
        let reason = compute_reason(
            demands,
            false,
            presence,
            Some(VicareMode::Dhw),
            observed,
            CooldownStatus::allowed(),
            false,
            false,
            false,
            false,
        );
        assert_eq!(reason, HeatingReason::Idle);

        // No mode change needed (observed == desired) -> not CooldownBlocked
        // even when the cooldown status is blocked.
        let observed_same = super::ObservedHeating {
            mode: Some(VicareMode::Dhw),
            active: Some(false),
        };
        let reason = compute_reason(
            demands,
            false,
            presence,
            Some(VicareMode::Dhw),
            observed_same,
            CooldownStatus::blocked(Some(12345)),
            false,
            false,
            false,
            false,
        );
        assert_eq!(reason, HeatingReason::Idle);
    }

    /// End-to-end: when no mode change is needed, `blocked_until_ms` is
    /// `None` even if `mode_cooldown_allows` would return a blocked status
    /// (the cooldown is computed but never observed on a non-change path).
    /// Kills the `reason == CooldownBlocked` → `!=` mutant on the
    /// `blocked_until_ms` assignment in `evaluate_with_thermal`.
    #[test]
    fn blocked_until_ms_none_when_no_mode_change_needed() {
        let now = day_ms();
        let mut snap = snapshot();
        // Observed mode == desired mode (Dhw): no mode change needed.
        snap.vicare_mode = valid(VicareMode::Dhw);
        snap.heating_state = valid("off".to_owned());
        snap.salon_temperature = valid(19.0); // at target, no demand
        snap.bedroom_temperature = valid(17.0); // at target, no demand
                                                // Recent stop: the off cooldown would block a start if one were
                                                // needed — but no start is needed (already in Dhw).
        let stopped = now - MIN_MS;
        let mut state = EngineState {
            heating_stopped_ms: Some(stopped),
            vicare_last_mode_change_ms: Some(stopped),
            ..EngineState::default()
        };

        let decision = evaluate(&snap, &mut state, now, false, false);
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        assert_eq!(decision.reason, HeatingReason::Idle);
        assert_eq!(
            decision.blocked_until_ms, None,
            "no mode change needed: blocked_until_ms must be None even though the cooldown would block"
        );
        assert!(mode_commands(&decision).is_empty());
    }

    /// Full mode with no demands and no inertia stop: the reason is `Idle`,
    /// not `InertiaStop`. Kills the `full && inertia_stop_active` →
    /// `full || inertia_stop_active` mutant in `compute_reason` (which would
    /// wrongly return `InertiaStop` whenever `full` is true).
    #[test]
    fn reason_idle_in_full_mode_without_inertia_stop() {
        let now = day_ms();
        // Full mode with a learned model that does NOT project an inertia
        // stop (q_now = 0: no residual heat, no overshoot).
        let context = lot2_context(
            ThermalControlMode::Full,
            180 * MIN_MS,
            None,
            Some(inertia_stop_model(0.0)),
            None,
        );
        // Rooms at their targets: no demands, no inertia stop.
        let snap = band_snapshot(now, 19.0, VicareMode::Dhw);
        let mut state = EngineState {
            heating_stopped_ms: Some(now - 60 * MIN_MS),
            vicare_last_mode_change_ms: Some(now - 60 * MIN_MS),
            ..EngineState::default()
        };
        mark_learned(&mut state);

        let decision = evaluate_with_thermal(&snap, &mut state, now, false, false, &context);
        assert!(!decision.salon_demand);
        assert!(!decision.bedroom_demand);
        assert_eq!(
            decision.inertia_decision,
            Some("outside_band"),
            "19.0 °C at the 19.0 °C target is outside the inertia band"
        );
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        assert_eq!(
            decision.reason,
            HeatingReason::Idle,
            "Full mode without inertia stop and without demand must be Idle, not InertiaStop"
        );
    }
}
