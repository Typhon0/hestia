//! Deterministic domestic-hot-water (ECS) control.
//!
//! All calendar rules use Europe/Paris. Boost state comes only from persisted
//! `EngineState` and explicit domain events; the HA timer is an output mirror,
//! never an input. Circulation-pump state is deliberately not an input.

use super::model::{EngineState, WorldSnapshot};
use super::types::{
    Alert, Command, CommandAction, Confirmation, ControlDomain, DomainEvent, EcsState, HelperValue,
    SensorValue, Severity,
};
use chrono::{Datelike, NaiveDate, Timelike, Weekday};

const OFF_C: u8 = 10;
const NORMAL_C: u8 = 50;
const LEGIONELLA_C: u8 = 60;
/// Strict storage threshold for the ECS first-charge transition.
const FIRST_CHARGE_STORAGE_C: f64 = 48.0;

const EVENING_START_MIN: u32 = 19 * 60;
const FIRST_CHARGE_START_MIN: u32 = 19 * 60 + 5;
const LEGIONELLA_WAIT_MIN: u32 = 20 * 60 + 30;
const HARD_STOP_MIN: u32 = 22 * 60;
const LATE_RETURN_START_MIN: u32 = 21 * 60 + 15;
const MORNING_START_MIN: u32 = 6 * 60;
const MORNING_END_MIN: u32 = 6 * 60 + 30;

const BOOST_MS: i64 = 60 * 60 * 1_000;
const RECHARGE_MS: i64 = 45 * 60 * 1_000;
const FOUR_HOURS_MS: i64 = 4 * 60 * 60 * 1_000;
const TWO_HOURS_MS: i64 = 2 * 60 * 60 * 1_000;
const FIVE_HOURS_MS: i64 = 5 * 60 * 60 * 1_000;
const FAULT_DELAY_MS: i64 = 20 * 60 * 1_000;
const TARGET_EPSILON_C: f64 = 0.05;

const BOOST_TIMER_ENTITY: &str = "timer.hot_water_boost";
const MORNING_FLAG_ENTITY: &str = "input_boolean.ecs_rattrapage_matinal_requis";
const LEGIONELLA_FLAG_ENTITY: &str = "input_boolean.ecs_rattrapage_legionelle";

/// Output of one pure ECS evaluation.
#[derive(Debug, Clone)]
pub struct EcsDecision {
    pub target_c: Option<f64>,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

#[derive(Debug, Clone, Copy)]
struct LocalFrame {
    now_ms: i64,
    date: NaiveDate,
    weekday: Weekday,
    minute_of_day: u32,
}

impl LocalFrame {
    fn at(now_ms: i64) -> Option<Self> {
        let local = crate::clock::paris_datetime(now_ms).ok()?;
        let date = local.date_naive();
        Some(Self {
            now_ms,
            date,
            weekday: date.weekday(),
            minute_of_day: local.hour() * 60 + local.minute(),
        })
    }

    fn date_key(&self) -> String {
        self.date.format("%Y-%m-%d").to_string()
    }

    fn in_evening(&self) -> bool {
        self.minute_of_day >= EVENING_START_MIN && self.minute_of_day < HARD_STOP_MIN
    }
}

#[derive(Debug, Clone)]
struct EvalInput {
    frame: LocalFrame,
    date: String,
    storage_c: Option<f64>,
    current_target_c: Option<f64>,
    charging: Option<bool>,
    home: Option<bool>,
    forced: Option<bool>,
    returned_home: bool,
    weekend_absent: bool,
    return_expected_ms: Option<i64>,
    house_empty_since_ms: Option<i64>,
}

impl EvalInput {
    fn new(
        snapshot: &WorldSnapshot,
        frame: LocalFrame,
        returned_home: bool,
        stored_empty_since_ms: Option<i64>,
    ) -> Self {
        Self {
            frame,
            date: frame.date_key(),
            storage_c: snapshot.dhw_storage_temperature.finite(),
            current_target_c: snapshot.dhw_target.finite(),
            charging: snapshot.dhw_charging.valid().copied(),
            home: snapshot.someone_home(),
            forced: snapshot.absence_forced.valid().copied(),
            returned_home,
            weekend_absent: snapshot.ecs_weekend_absent.valid().copied() == Some(true),
            return_expected_ms: snapshot.return_expected_ms.valid().copied(),
            house_empty_since_ms: snapshot
                .house_empty_since_ms
                .valid()
                .copied()
                .or(stored_empty_since_ms),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Schedule {
    target_c: u8,
    reason: &'static str,
}

impl Schedule {
    const fn new(target_c: u8, reason: &'static str) -> Self {
        Self { target_c, reason }
    }
}

/// Evaluate ECS without accessing a clock, network, timer entity, or database.
///
/// Safety priority is manual restore/boost, an active recharge, legionella,
/// return/morning catch-up, then the normal evening schedule. An invalid
/// timestamp produces no writes and leaves persisted state untouched.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    events: &[DomainEvent],
    dhw_burner_h_today: Option<f64>,
) -> EcsDecision {
    let Some(frame) = LocalFrame::at(now_ms) else {
        return invalid_timestamp_decision();
    };
    let returned_home = update_presence(snapshot, state);
    let input = EvalInput::new(snapshot, frame, returned_home, state.house_empty_since_ms);
    update_charge_transition(&input, state);

    let mut decision = empty_decision();
    apply_weekend_skip(&input, state, &mut decision);
    let hard_stop = hard_stop_pending(&input, state);
    let restore_override = process_events(&input, state, events, hard_stop, &mut decision);
    let schedule = select_target(&input, state, restore_override, &mut decision);
    decision.target_c = Some(f64::from(schedule.target_c));
    push_target_command(&input, schedule, &mut decision);
    update_fault_alert(&input, state, dhw_burner_h_today, &mut decision);
    let mut boost = SensorValue::new(
        "binary_sensor.hestia_ecs_boost_active",
        if matches!(&state.ecs_state, EcsState::BoostActive { .. }) {
            "on"
        } else {
            "off"
        },
    );
    if let EcsState::BoostActive {
        ends_at_utc,
        restore_c,
    } = &state.ecs_state
    {
        boost = boost
            .with_attribute("ends_at_ms", *ends_at_utc)
            .with_attribute("restore_c", *restore_c);
    }
    decision.sensors.push(boost);
    decision
}

fn empty_decision() -> EcsDecision {
    EcsDecision {
        target_c: None,
        commands: Vec::new(),
        alerts: Vec::new(),
        sensors: Vec::new(),
    }
}

fn invalid_timestamp_decision() -> EcsDecision {
    let mut decision = empty_decision();
    decision.sensors.push(SensorValue::new(
        "binary_sensor.hestia_ecs_boost_active",
        "unavailable",
    ));
    decision.alerts.push(Alert::new(
        "ecs_invalid_timestamp",
        Severity::Critical,
        "ECS timestamp invalid",
        "The evaluation timestamp is outside the supported range; no ECS write was issued.",
    ));
    decision
}

fn finite_value(value: Option<f64>) -> Option<f64> {
    match value {
        Some(value) if value.is_finite() => Some(value),
        Some(_) | None => None,
    }
}

/// A return is recognized only from an observed zero-to-positive home-count
/// transition. Booting while somebody is home must not create a return recharge.
fn update_presence(snapshot: &WorldSnapshot, state: &mut EngineState) -> bool {
    let current = snapshot.zone_home.valid().copied();
    match current {
        Some(current) => {
            let returned = match state.last_zone_home_for_ecs {
                Some(previous) => previous == 0 && current > 0,
                None => false,
            };
            state.last_zone_home_for_ecs = Some(current);
            returned
        }
        None => false,
    }
}

/// Only a real valid on-to-off transition can latch the first charge. Invalid
/// readings never coerce to `false`, and the daily latch keeps the rest of the
/// evening off, including the end of a manual boost.
fn update_charge_transition(input: &EvalInput, state: &mut EngineState) {
    if state.ecs_last_charging == Some(true) && input.charging == Some(false) {
        state.ecs_last_charge_off_ms = Some(input.frame.now_ms);
        let in_window = input.frame.minute_of_day >= FIRST_CHARGE_START_MIN
            && input.frame.minute_of_day < HARD_STOP_MIN;
        let storage_ok = match input.storage_c {
            Some(storage) => storage > FIRST_CHARGE_STORAGE_C,
            None => false,
        };
        let target_ok = match input.current_target_c {
            Some(target) => target < 55.0,
            None => false,
        };
        if in_window && storage_ok && target_ok {
            state.first_charge_done_date = Some(input.date.clone());
        }
    }
    state.ecs_last_charging = input.charging;
}

fn hard_stop_pending(input: &EvalInput, state: &EngineState) -> bool {
    match &state.ecs_state {
        EcsState::AntiLegionellaActive => input.frame.minute_of_day >= HARD_STOP_MIN,
        EcsState::Off
        | EcsState::EveningCharge { .. }
        | EcsState::BoostActive { .. }
        | EcsState::LateReturnRecharge { .. }
        | EcsState::MorningCatchup { .. } => false,
    }
}

fn process_events(
    input: &EvalInput,
    state: &mut EngineState,
    events: &[DomainEvent],
    hard_stop: bool,
    decision: &mut EcsDecision,
) -> Option<u8> {
    let mut restore_override = None;
    for event in events {
        match event {
            DomainEvent::EcsBoost1h => {
                // The 22:00 legionella hard-stop is absolute, including against
                // a simultaneous manual event.
                if hard_stop || boost_blocked(input) {
                    continue;
                }
                let restore_c = restore_target_c(input, state);
                state.ecs_state = EcsState::BoostActive {
                    ends_at_utc: input.frame.now_ms.saturating_add(BOOST_MS),
                    restore_c,
                };
                decision.commands.push(Command::new(
                    ControlDomain::Mirror,
                    CommandAction::StartTimer {
                        entity_id: BOOST_TIMER_ENTITY.to_owned(),
                        duration_s: 3_600,
                    },
                    "accepted ECS boost; visual timer mirror only",
                ));
                restore_override = None;
            }
            DomainEvent::EcsBoostCancel => {
                let cancelled = cancel_boost(input, state, decision);
                if cancelled.is_some() {
                    restore_override = cancelled;
                }
            }
            DomainEvent::RearmTrvLock
            | DomainEvent::ResetThermalSalon
            | DomainEvent::ResetThermalChambre => {}
        }
    }
    restore_override
}

fn boost_blocked(input: &EvalInput) -> bool {
    if input.forced == Some(true) {
        return true;
    }
    if !input.frame.in_evening() {
        return false;
    }
    let high_target = match input.current_target_c {
        Some(target) => target > 44.0,
        None => false,
    };
    high_target || input.charging == Some(true)
}

fn cancel_boost(
    input: &EvalInput,
    state: &mut EngineState,
    decision: &mut EcsDecision,
) -> Option<u8> {
    let active = match &state.ecs_state {
        EcsState::BoostActive { .. } => true,
        EcsState::Off
        | EcsState::EveningCharge { .. }
        | EcsState::AntiLegionellaActive
        | EcsState::LateReturnRecharge { .. }
        | EcsState::MorningCatchup { .. } => false,
    };
    if !active {
        return None;
    }
    let restore_c = restore_target_c(input, state);
    state.ecs_state = EcsState::Off;
    push_cancel_timer(decision, "cancelled ECS boost; visual timer mirror only");
    Some(restore_c)
}

/// Restore is recomputed at cancel/expiry rather than trusting a stale stored
/// value. In particular, a first charge completed during boost forces OFF.
fn restore_target_c(input: &EvalInput, state: &EngineState) -> u8 {
    let evening = input.frame.in_evening();
    let not_forced = input.forced == Some(false);
    let not_done = state.first_charge_done_date.as_deref() != Some(input.date.as_str());
    if evening && not_forced && not_done {
        NORMAL_C
    } else {
        OFF_C
    }
}

fn push_cancel_timer(decision: &mut EcsDecision, reason: &'static str) {
    decision.commands.push(Command::new(
        ControlDomain::Mirror,
        CommandAction::CancelTimer {
            entity_id: BOOST_TIMER_ENTITY.to_owned(),
        },
        reason,
    ));
}

fn apply_weekend_skip(input: &EvalInput, state: &mut EngineState, decision: &mut EcsDecision) {
    if !input.frame.in_evening()
        || !is_weekend_skip_day(input.frame.weekday)
        || !input.weekend_absent
        || !empty_for_four_hours(input)
        || return_expected_soon(input)
        || state.ecs_last_weekend_skip_date.as_deref() == Some(input.date.as_str())
    {
        return;
    }

    // Latch once per local date. Sunday's legionella request is deliberately
    // subordinate to this skip, so it cannot re-enable charging that evening.
    state.ecs_last_weekend_skip_date = Some(input.date.clone());
    set_flag(
        &mut state.ecs_rattrapage_matinal_requis,
        MORNING_FLAG_ENTITY,
        true,
        "weekend ECS absence; morning catch-up requested",
        decision,
    );
    if input.frame.weekday == Weekday::Sun {
        set_flag(
            &mut state.ecs_rattrapage_legionelle,
            LEGIONELLA_FLAG_ENTITY,
            true,
            "Sunday ECS absence; legionella catch-up requested",
            decision,
        );
    }
}

fn is_weekend_skip_day(day: Weekday) -> bool {
    match day {
        Weekday::Fri | Weekday::Sat | Weekday::Sun => true,
        Weekday::Mon | Weekday::Tue | Weekday::Wed | Weekday::Thu => false,
    }
}

fn empty_for_four_hours(input: &EvalInput) -> bool {
    match input.house_empty_since_ms {
        Some(since_ms) => input.frame.now_ms.saturating_sub(since_ms) >= FOUR_HOURS_MS,
        None => false,
    }
}

/// The return interval is inclusive. `None` means that no return is planned.
fn return_expected_soon(input: &EvalInput) -> bool {
    match input.return_expected_ms {
        Some(expected_ms) => {
            expected_ms >= input.frame.now_ms.saturating_sub(TWO_HOURS_MS)
                && expected_ms <= input.frame.now_ms.saturating_add(FIVE_HOURS_MS)
        }
        None => false,
    }
}

fn set_flag(
    flag: &mut bool,
    entity_id: &'static str,
    value: bool,
    reason: &'static str,
    decision: &mut EcsDecision,
) {
    if *flag == value {
        return;
    }
    *flag = value;
    decision.commands.push(Command::new(
        ControlDomain::Ecs,
        CommandAction::SetHelper {
            entity_id: entity_id.to_owned(),
            value: HelperValue::Bool(value),
        },
        reason,
    ));
}

fn forced_absence_schedule(state: &mut EngineState, decision: &mut EcsDecision) -> Schedule {
    let boost_active = matches!(&state.ecs_state, EcsState::BoostActive { .. });
    state.ecs_state = EcsState::Off;
    if boost_active {
        push_cancel_timer(decision, "forced absence cancelled ECS boost");
    }
    Schedule::new(OFF_C, "forced absence; ECS suspended")
}

fn select_target(
    input: &EvalInput,
    state: &mut EngineState,
    restore_override: Option<u8>,
    decision: &mut EcsDecision,
) -> Schedule {
    if input.forced == Some(true) {
        return forced_absence_schedule(state, decision);
    }
    if let Some(target_c) = restore_override {
        set_off_or_evening(state, target_c);
        return Schedule::new(target_c, "manual boost cancel restore");
    }

    // Every EcsState variant is handled explicitly. Active SQLite boosts are
    // preserved on boot; only their expiry/cancel path emits a timer mirror.
    match state.ecs_state.clone() {
        EcsState::BoostActive { ends_at_utc, .. } => {
            if input.frame.now_ms < ends_at_utc {
                return Schedule::new(NORMAL_C, "active one-hour ECS boost");
            }
            let restore_c = restore_target_c(input, state);
            set_off_or_evening(state, restore_c);
            push_cancel_timer(decision, "expired ECS boost; visual timer mirror only");
            return Schedule::new(restore_c, "expired ECS boost restore");
        }
        EcsState::LateReturnRecharge {
            ends_at_utc,
            target_c,
        } => {
            if input.frame.now_ms < ends_at_utc {
                return Schedule::new(target_c, "active late-return recharge");
            }
            state.ecs_state = EcsState::Off;
        }
        EcsState::MorningCatchup { ends_at_utc } => {
            if input.frame.now_ms < ends_at_utc {
                return Schedule::new(NORMAL_C, "active morning catch-up");
            }
            state.ecs_state = EcsState::Off;
        }
        EcsState::AntiLegionellaActive => {}
        EcsState::Off | EcsState::EveningCharge { .. } => {}
    }

    if let Some(schedule) = legionella_schedule(input, state, decision) {
        return schedule;
    }
    if let Some(schedule) = return_schedule(input, state) {
        return schedule;
    }
    if let Some(schedule) = morning_schedule(input, state, decision) {
        return schedule;
    }
    normal_schedule(input, state)
}

fn set_off_or_evening(state: &mut EngineState, target_c: u8) {
    if target_c == NORMAL_C {
        state.ecs_state = EcsState::EveningCharge { target_c: NORMAL_C };
    } else {
        state.ecs_state = EcsState::Off;
    }
}

fn legionella_schedule(
    input: &EvalInput,
    state: &mut EngineState,
    decision: &mut EcsDecision,
) -> Option<Schedule> {
    let active = match &state.ecs_state {
        EcsState::AntiLegionellaActive => true,
        EcsState::Off
        | EcsState::EveningCharge { .. }
        | EcsState::BoostActive { .. }
        | EcsState::LateReturnRecharge { .. }
        | EcsState::MorningCatchup { .. } => false,
    };
    let first_charge_done = state.first_charge_done_date.as_deref() == Some(input.date.as_str());
    let sunday_start = input.frame.weekday == Weekday::Sun
        && input.frame.in_evening()
        && (input.frame.minute_of_day < LEGIONELLA_WAIT_MIN || !first_charge_done);
    let rattrapage_start = state.ecs_rattrapage_legionelle && input.frame.in_evening();
    if !active && !sunday_start && !rattrapage_start {
        return None;
    }

    let skipped = state.ecs_last_weekend_skip_date.as_deref() == Some(input.date.as_str());
    if skipped && input.frame.in_evening() {
        return None;
    }
    if !input.frame.in_evening() {
        if input.frame.minute_of_day >= HARD_STOP_MIN {
            return Some(legionella_hard_stop(input, state, decision));
        }
        state.ecs_state = EcsState::Off;
        return Some(Schedule::new(OFF_C, "outside legionella window"));
    }

    state.ecs_state = EcsState::AntiLegionellaActive;
    match input.storage_c {
        Some(storage) if storage > 54.0 && input.frame.minute_of_day >= LEGIONELLA_WAIT_MIN => {
            // Latch completion so a later Sunday evaluation cannot restart the
            // cycle, and so any boost ending today restores OFF rather than 50.
            state.ecs_state = EcsState::Off;
            state.first_charge_done_date = Some(input.date.clone());
            set_flag(
                &mut state.ecs_rattrapage_legionelle,
                LEGIONELLA_FLAG_ENTITY,
                false,
                "legionella storage threshold reached",
                decision,
            );
            Some(Schedule::new(OFF_C, "legionella storage threshold reached"))
        }
        Some(storage) if storage <= 54.0 && input.frame.minute_of_day >= LEGIONELLA_WAIT_MIN => {
            Some(Schedule::new(LEGIONELLA_C, "post-20:30 legionella hold"))
        }
        Some(_) | None => {
            // Before 20:30 the scheduled 60°C hold applies. At any time, an
            // unavailable sensor never proves that the cycle is complete.
            Some(Schedule::new(LEGIONELLA_C, "legionella charge active"))
        }
    }
}

fn legionella_hard_stop(
    input: &EvalInput,
    state: &mut EngineState,
    decision: &mut EcsDecision,
) -> Schedule {
    state.ecs_state = EcsState::Off;
    match input.storage_c {
        Some(storage) if storage > 54.0 => {
            set_flag(
                &mut state.ecs_rattrapage_legionelle,
                LEGIONELLA_FLAG_ENTITY,
                false,
                "legionella complete at hard-stop",
                decision,
            );
        }
        Some(_) | None => {
            set_flag(
                &mut state.ecs_rattrapage_legionelle,
                LEGIONELLA_FLAG_ENTITY,
                true,
                "legionella hard-stop; catch-up remains required",
                decision,
            );
            decision.alerts.push(Alert::new(
                "ecs_legionella_hard_stop",
                Severity::Critical,
                "ECS legionella hard-stop",
                "DHW storage did not exceed 54°C before 22:00; rattrapage remains set.",
            ));
        }
    }
    Schedule::new(OFF_C, "22:00 legionella hard-stop")
}

fn return_schedule(input: &EvalInput, state: &mut EngineState) -> Option<Schedule> {
    if !input.returned_home {
        return None;
    }
    let storage_low = match input.storage_c {
        Some(storage) => storage < 45.0,
        None => false,
    };
    if !storage_low {
        return None;
    }

    let minute = input.frame.minute_of_day;
    if (EVENING_START_MIN..LATE_RETURN_START_MIN).contains(&minute) {
        state.ecs_state = EcsState::EveningCharge { target_c: NORMAL_C };
        Some(Schedule::new(
            NORMAL_C,
            "return home; normal evening charge",
        ))
    } else if !(MORNING_END_MIN..LATE_RETURN_START_MIN).contains(&minute) {
        state.ecs_state = EcsState::LateReturnRecharge {
            ends_at_utc: input.frame.now_ms.saturating_add(RECHARGE_MS),
            target_c: NORMAL_C,
        };
        Some(Schedule::new(NORMAL_C, "return home; 45-minute recharge"))
    } else {
        None
    }
}

fn morning_schedule(
    input: &EvalInput,
    state: &mut EngineState,
    decision: &mut EcsDecision,
) -> Option<Schedule> {
    if !(MORNING_START_MIN..=MORNING_END_MIN).contains(&input.frame.minute_of_day)
        || !state.ecs_rattrapage_matinal_requis
        || input.home != Some(true)
        || input.forced != Some(false)
    {
        return None;
    }
    let storage_c = input.storage_c?;
    if storage_c >= 42.0 {
        set_flag(
            &mut state.ecs_rattrapage_matinal_requis,
            MORNING_FLAG_ENTITY,
            false,
            "morning ECS catch-up satisfied; storage is at least 42C",
            decision,
        );
        return None;
    }

    state.ecs_state = EcsState::MorningCatchup {
        ends_at_utc: input.frame.now_ms.saturating_add(RECHARGE_MS),
    };
    set_flag(
        &mut state.ecs_rattrapage_matinal_requis,
        MORNING_FLAG_ENTITY,
        false,
        "morning ECS catch-up started",
        decision,
    );
    Some(Schedule::new(NORMAL_C, "06:00-06:30 morning catch-up"))
}

fn normal_schedule(input: &EvalInput, state: &mut EngineState) -> Schedule {
    let first_charge_done = state.first_charge_done_date.as_deref() == Some(input.date.as_str());
    let skipped = state.ecs_last_weekend_skip_date.as_deref() == Some(input.date.as_str());
    if input.frame.in_evening() && !first_charge_done && !skipped {
        state.ecs_state = EcsState::EveningCharge { target_c: NORMAL_C };
        return Schedule::new(NORMAL_C, "normal 19:00-22:00 ECS charge");
    }

    state.ecs_state = EcsState::Off;
    if skipped {
        Schedule::new(OFF_C, "weekend absence skip")
    } else if first_charge_done {
        Schedule::new(OFF_C, "first ECS charge already complete")
    } else {
        Schedule::new(OFF_C, "outside the normal ECS evening window")
    }
}

/// This is the sole SetDhwTarget emission point, guaranteeing at most one DHW
/// write per evaluation. Like heating, trv and curve, a missing/unavailable or
/// non-finite observed target suppresses the write so an offline ViCare entity
/// never burns the daily write quota every in-flight TTL (incident 29/12).
/// No legacy C5 entity is written here.
fn push_target_command(input: &EvalInput, schedule: Schedule, decision: &mut EcsDecision) {
    let Some(current) = input.current_target_c else {
        return;
    };
    let target_c = f64::from(schedule.target_c);
    if (current - target_c).abs() <= TARGET_EPSILON_C {
        return;
    }
    let command = Command::new(
        ControlDomain::Ecs,
        CommandAction::SetDhwTarget(target_c),
        schedule.reason,
    )
    .with_confirmation(Confirmation::DhwTarget(target_c));
    decision.commands.insert(0, command);
}

/// Fault timing is continuous: any failed condition resets the episode. One
/// Warning is emitted per episode at the 20-minute boundary, never every tick.
fn update_fault_alert(
    input: &EvalInput,
    state: &mut EngineState,
    dhw_burner_h_today: Option<f64>,
    decision: &mut EcsDecision,
) {
    if !fault_conditions_hold(input, dhw_burner_h_today) {
        state.ecs_fault_since_ms = None;
        state.ecs_last_fault_alert_ms = None;
        return;
    }

    let since_ms = match state.ecs_fault_since_ms {
        Some(since_ms) => since_ms,
        None => {
            state.ecs_fault_since_ms = Some(input.frame.now_ms);
            return;
        }
    };
    if input.frame.now_ms.saturating_sub(since_ms) < FAULT_DELAY_MS
        || state.ecs_last_fault_alert_ms.is_some()
    {
        return;
    }

    state.ecs_last_fault_alert_ms = Some(input.frame.now_ms);
    decision.alerts.push(Alert::new(
        "ecs_heating_fault",
        Severity::Warning,
        "ECS heating fault",
        "DHW storage stayed below 35°C for 20 minutes with less than 0.2 burner hours today.",
    ));
}

fn fault_conditions_hold(input: &EvalInput, dhw_burner_h_today: Option<f64>) -> bool {
    let storage_low = match input.storage_c {
        Some(storage) => storage < 35.0,
        None => false,
    };
    let burner_low = match finite_value(dhw_burner_h_today) {
        Some(hours) => hours < 0.2,
        None => false,
    };
    input.frame.in_evening()
        && storage_low
        && input.home == Some(true)
        && input.forced == Some(false)
        && input.charging == Some(false)
        && burner_low
}

#[cfg(test)]
mod tests {
    use super::{empty_decision, evaluate, push_target_command, EvalInput, LocalFrame, Schedule};
    use crate::domain::model::{EngineState, WorldSnapshot};
    use crate::domain::types::{
        Alert, CommandAction, ControlDomain, DomainEvent, EcsState, SensorReading, Severity,
    };
    use chrono::{NaiveDate, NaiveDateTime, NaiveTime, TimeZone};
    use chrono_tz::Europe::Paris;

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn paris_ms(date: &str, time: &str) -> i64 {
        let parsed_date = NaiveDate::parse_from_str(date, "%Y-%m-%d");
        let parsed_time = NaiveTime::parse_from_str(time, "%H:%M:%S");
        match (parsed_date, parsed_time) {
            (Ok(date), Ok(time)) => {
                let local = NaiveDateTime::new(date, time);
                match Paris.from_local_datetime(&local).single() {
                    Some(value) => value.timestamp_millis(),
                    None => panic!("invalid local test fixture"),
                }
            }
            _ => panic!("invalid test fixture"),
        }
    }

    fn base_snapshot() -> WorldSnapshot {
        WorldSnapshot {
            dhw_target: valid(10.0),
            dhw_storage_temperature: valid(50.0),
            dhw_charging: valid(false),
            zone_home: valid(1),
            absence_forced: valid(false),
            ecs_weekend_absent: valid(false),
            ecs_rattrapage_legionelle: valid(false),
            ecs_rattrapage_matinal_requis: valid(false),
            ..WorldSnapshot::default()
        }
    }

    fn run_at(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        date: &str,
        time: &str,
        events: &[DomainEvent],
    ) -> super::EcsDecision {
        evaluate(snapshot, state, paris_ms(date, time), events, Some(1.0))
    }

    fn run_with_burner(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        date: &str,
        time: &str,
        burner_h: Option<f64>,
    ) -> super::EcsDecision {
        evaluate(snapshot, state, paris_ms(date, time), &[], burner_h)
    }

    fn target(decision: &super::EcsDecision) -> f64 {
        match decision.target_c {
            Some(value) => value,
            None => panic!("expected a target"),
        }
    }

    fn dhw_targets(decision: &super::EcsDecision) -> Vec<f64> {
        decision
            .commands
            .iter()
            .filter_map(|command| match &command.action {
                CommandAction::SetDhwTarget(value) => Some(*value),
                _ => None,
            })
            .collect()
    }

    fn has_timer_command(decision: &super::EcsDecision, start: bool) -> bool {
        decision.commands.iter().any(|command| {
            command.domain == ControlDomain::Mirror
                && match &command.action {
                    CommandAction::StartTimer {
                        entity_id,
                        duration_s,
                    } => start && entity_id == "timer.hot_water_boost" && *duration_s == 3_600,
                    CommandAction::CancelTimer { entity_id } => {
                        !start && entity_id == "timer.hot_water_boost"
                    }
                    _ => false,
                }
        })
    }

    fn alert<'a>(decision: &'a super::EcsDecision, key: &str) -> Option<&'a Alert> {
        decision.alerts.iter().find(|alert| alert.key == key)
    }

    #[test]
    fn local_evening_window_targets_50_and_off_targets_10() {
        let snapshot = base_snapshot();
        for (date, time, expected) in [
            ("2026-01-05", "18:59:00", 10.0),
            ("2026-01-05", "19:00:00", 50.0),
            ("2026-01-05", "21:59:00", 50.0),
            ("2026-01-05", "22:00:00", 10.0),
        ] {
            let mut state = EngineState::default();
            let decision = run_at(&snapshot, &mut state, date, time, &[]);
            assert_eq!(target(&decision), expected, "{date} {time}");
        }
    }

    #[test]
    fn first_charge_off_latches_date_and_boost_expiry_stays_off() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(50.0);
        snapshot.dhw_storage_temperature = valid(49.0);
        let mut state = EngineState::default();
        state.ecs_last_charging = Some(true);

        let charged = run_at(&snapshot, &mut state, "2026-01-05", "19:05:00", &[]);
        assert_eq!(target(&charged), 10.0);
        assert_eq!(state.first_charge_done_date.as_deref(), Some("2026-01-05"));
        assert_eq!(dhw_targets(&charged), vec![10.0]);

        snapshot.dhw_target = valid(10.0);
        let boosted = run_at(
            &snapshot,
            &mut state,
            "2026-01-05",
            "19:50:00",
            &[DomainEvent::EcsBoost1h],
        );
        assert_eq!(target(&boosted), 50.0);
        assert!(has_timer_command(&boosted, true));
        assert_eq!(dhw_targets(&boosted), vec![50.0]);

        snapshot.dhw_target = valid(50.0);
        let expired = run_at(&snapshot, &mut state, "2026-01-05", "20:50:00", &[]);
        assert_eq!(target(&expired), 10.0);
        assert!(has_timer_command(&expired, false));
        assert_eq!(state.first_charge_done_date.as_deref(), Some("2026-01-05"));
    }

    #[test]
    fn first_charge_requires_the_exact_transition_window_and_thresholds() {
        for (time, storage, current_target, previous_charging, charging) in [
            ("19:04:59", 49.0, 50.0, true, false),
            ("19:05:00", 48.0, 50.0, true, false),
            ("19:05:00", 49.0, 55.0, true, false),
            ("19:05:00", 49.0, 50.0, false, false),
            ("19:05:00", 49.0, 50.0, true, true),
            ("22:00:00", 49.0, 50.0, true, false),
        ] {
            let mut snapshot = base_snapshot();
            snapshot.dhw_target = valid(current_target);
            snapshot.dhw_storage_temperature = valid(storage);
            snapshot.dhw_charging = valid(charging);
            let mut state = EngineState::default();
            state.ecs_last_charging = Some(previous_charging);
            let decision = run_at(&snapshot, &mut state, "2026-01-05", time, &[]);
            assert_eq!(state.first_charge_done_date, None, "{time}");
            assert_ne!(target(&decision), 60.0);
        }
    }

    #[test]
    fn legionella_cut_is_immediate_and_does_not_restart() {
        let mut snapshot = base_snapshot();
        let mut state = EngineState::default();
        let started = run_at(&snapshot, &mut state, "2026-01-04", "19:00:00", &[]);
        assert_eq!(target(&started), 60.0);
        assert!(matches!(state.ecs_state, EcsState::AntiLegionellaActive));

        snapshot.dhw_target = valid(60.0);
        snapshot.dhw_storage_temperature = valid(54.0);
        let waiting = run_at(&snapshot, &mut state, "2026-01-04", "20:30:00", &[]);
        assert_eq!(target(&waiting), 60.0);

        snapshot.dhw_storage_temperature = valid(55.0);
        let cut = run_at(&snapshot, &mut state, "2026-01-04", "20:31:00", &[]);
        assert_eq!(target(&cut), 10.0);
        assert_eq!(state.first_charge_done_date.as_deref(), Some("2026-01-04"));

        snapshot.dhw_storage_temperature = valid(50.0);
        let later = run_at(&snapshot, &mut state, "2026-01-04", "20:32:00", &[]);
        assert_eq!(target(&later), 10.0);
    }

    #[test]
    fn sunday_start_is_not_blocked_by_the_normal_first_charge_latch() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(50.0);
        snapshot.dhw_storage_temperature = valid(49.0);
        let mut state = EngineState::default();
        state.ecs_last_charging = Some(true);
        let decision = run_at(&snapshot, &mut state, "2026-01-04", "19:05:00", &[]);
        assert_eq!(target(&decision), 60.0);
        assert!(matches!(state.ecs_state, EcsState::AntiLegionellaActive));
    }

    #[test]
    fn legionella_holds_60_before_the_20_30_storage_check() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(60.0);
        snapshot.dhw_storage_temperature = valid(55.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::AntiLegionellaActive;
        let decision = run_at(&snapshot, &mut state, "2026-01-04", "20:29:00", &[]);
        assert_eq!(target(&decision), 60.0);
    }

    #[test]
    fn legionella_hard_stop_sets_flag_and_one_critical_alert() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(60.0);
        snapshot.dhw_storage_temperature = valid(54.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::AntiLegionellaActive;

        let stopped = run_at(&snapshot, &mut state, "2026-01-04", "22:00:00", &[]);
        assert_eq!(target(&stopped), 10.0);
        assert!(state.ecs_rattrapage_legionelle);
        let critical = alert(&stopped, "ecs_legionella_hard_stop");
        assert!(matches!(
            critical.map(|value| value.severity),
            Some(Severity::Critical)
        ));

        let later = run_at(&snapshot, &mut state, "2026-01-04", "22:01:00", &[]);
        assert_eq!(target(&later), 10.0);
        assert!(alert(&later, "ecs_legionella_hard_stop").is_none());
    }

    #[test]
    fn rattrapage_flag_starts_legionella_on_a_weekday() {
        let mut snapshot = base_snapshot();
        snapshot.ecs_rattrapage_legionelle = valid(true);
        let mut state = EngineState::default();
        state.ecs_rattrapage_legionelle = true;
        let decision = run_at(&snapshot, &mut state, "2026-01-05", "19:00:00", &[]);
        assert_eq!(target(&decision), 60.0);
    }

    #[test]
    fn weekend_absence_skip_sets_flags_and_suppresses_sunday_legionella() {
        for (date, sunday) in [("2026-01-02", false), ("2026-01-04", true)] {
            let now = paris_ms(date, "19:00:00");
            let mut snapshot = base_snapshot();
            snapshot.zone_home = valid(0);
            snapshot.ecs_weekend_absent = valid(true);
            snapshot.house_empty_since_ms = valid(now - 4 * 60 * 60 * 1_000);
            snapshot.return_expected_ms = valid(now + 6 * 60 * 60 * 1_000);
            let mut state = EngineState::default();
            let decision = run_at(&snapshot, &mut state, date, "19:00:00", &[]);
            assert_eq!(target(&decision), 10.0);
            assert!(state.ecs_rattrapage_matinal_requis);
            assert_eq!(state.ecs_rattrapage_legionelle, sunday);
            assert_eq!(state.ecs_last_weekend_skip_date.as_deref(), Some(date));
        }
    }

    #[test]
    fn expected_return_inside_five_hours_blocks_weekend_skip() {
        let date = "2026-01-02";
        let now = paris_ms(date, "19:00:00");
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.ecs_weekend_absent = valid(true);
        snapshot.house_empty_since_ms = valid(now - 4 * 60 * 60 * 1_000);
        snapshot.return_expected_ms = valid(now + 5 * 60 * 60 * 1_000);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, date, "19:00:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert!(!state.ecs_rattrapage_matinal_requis);
        assert_eq!(state.ecs_last_weekend_skip_date, None);
    }

    #[test]
    fn return_home_uses_normal_or_forty_five_minute_recharge_by_time() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(44.0);
        let mut state = EngineState::default();
        state.last_zone_home_for_ecs = Some(0);
        let normal = run_at(&snapshot, &mut state, "2026-01-07", "20:00:00", &[]);
        assert_eq!(target(&normal), 50.0);
        assert!(matches!(
            state.ecs_state,
            EcsState::EveningCharge { target_c: 50 }
        ));

        let mut state = EngineState::default();
        state.last_zone_home_for_ecs = Some(0);
        let started = run_at(&snapshot, &mut state, "2026-01-07", "21:15:00", &[]);
        assert_eq!(target(&started), 50.0);
        let start_ms = paris_ms("2026-01-07", "21:15:00");
        assert!(matches!(
            state.ecs_state,
            EcsState::LateReturnRecharge { ends_at_utc, target_c: 50 }
                if ends_at_utc == start_ms + 45 * 60 * 1_000
        ));

        let active = run_at(&snapshot, &mut state, "2026-01-07", "21:59:00", &[]);
        assert_eq!(target(&active), 50.0);
        let ended = run_at(&snapshot, &mut state, "2026-01-07", "22:00:00", &[]);
        assert_eq!(target(&ended), 10.0);
    }

    #[test]
    fn morning_catchup_consumes_flag_and_lasts_forty_five_minutes() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(41.0);
        snapshot.ecs_rattrapage_matinal_requis = valid(true);
        let mut state = EngineState::default();
        state.ecs_rattrapage_matinal_requis = true;
        let started = run_at(&snapshot, &mut state, "2026-01-06", "06:00:00", &[]);
        assert_eq!(target(&started), 50.0);
        assert!(!state.ecs_rattrapage_matinal_requis);
        let start_ms = paris_ms("2026-01-06", "06:00:00");
        assert!(matches!(
            state.ecs_state,
            EcsState::MorningCatchup { ends_at_utc }
                if ends_at_utc == start_ms + 45 * 60 * 1_000
        ));

        let active = run_at(&snapshot, &mut state, "2026-01-06", "06:44:00", &[]);
        assert_eq!(target(&active), 50.0);
        let ended = run_at(&snapshot, &mut state, "2026-01-06", "06:45:00", &[]);
        assert_eq!(target(&ended), 10.0);
    }

    #[test]
    fn morning_catchup_clears_satisfied_flag_but_preserves_forced_absence() {
        for (storage, forced, expected_flag) in [(42.0, false, false), (41.0, true, true)] {
            let mut snapshot = base_snapshot();
            snapshot.dhw_storage_temperature = valid(storage);
            snapshot.absence_forced = valid(forced);
            snapshot.ecs_rattrapage_matinal_requis = valid(true);
            let mut state = EngineState::default();
            state.ecs_rattrapage_matinal_requis = true;
            let decision = run_at(&snapshot, &mut state, "2026-01-06", "06:00:00", &[]);
            assert_eq!(target(&decision), 10.0);
            assert_eq!(state.ecs_rattrapage_matinal_requis, expected_flag);
            assert!(matches!(state.ecs_state, EcsState::Off));
        }
    }

    #[test]
    fn evening_boost_is_blocked_by_high_target_or_charging() {
        for (current_target, charging) in [(50.0, false), (10.0, true)] {
            let mut snapshot = base_snapshot();
            snapshot.dhw_target = valid(current_target);
            snapshot.dhw_charging = valid(charging);
            let mut state = EngineState::default();
            let decision = run_at(
                &snapshot,
                &mut state,
                "2026-01-05",
                "19:30:00",
                &[DomainEvent::EcsBoost1h],
            );
            assert!(!has_timer_command(&decision, true));
            assert!(!matches!(state.ecs_state, EcsState::BoostActive { .. }));
        }
    }

    #[test]
    fn boost_cancel_restores_and_mirrors_timer() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(50.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::BoostActive {
            ends_at_utc: paris_ms("2026-01-05", "21:00:00"),
            restore_c: 50,
        };
        let cancelled = run_at(
            &snapshot,
            &mut state,
            "2026-01-05",
            "20:00:00",
            &[DomainEvent::EcsBoostCancel],
        );
        assert_eq!(target(&cancelled), 50.0);
        assert!(has_timer_command(&cancelled, false));
        assert!(cancelled.sensors.iter().any(|sensor| {
            sensor.entity_id == "binary_sensor.hestia_ecs_boost_active" && sensor.value == "off"
        }));

        state.first_charge_done_date = Some("2026-01-05".to_owned());
        state.ecs_state = EcsState::BoostActive {
            ends_at_utc: paris_ms("2026-01-05", "21:00:00"),
            restore_c: 50,
        };
        let cancelled_off = run_at(
            &snapshot,
            &mut state,
            "2026-01-05",
            "20:00:00",
            &[DomainEvent::EcsBoostCancel],
        );
        assert_eq!(target(&cancelled_off), 10.0);
        assert!(matches!(state.ecs_state, EcsState::Off));
    }

    #[test]
    fn boot_preserves_active_sqlite_boost_without_timer_writes() {
        let snapshot = base_snapshot();
        let ends_at_utc = paris_ms("2026-01-05", "13:00:00");
        let mut state = EngineState::default();
        state.ecs_state = EcsState::BoostActive {
            ends_at_utc,
            restore_c: 10,
        };
        let decision = run_at(&snapshot, &mut state, "2026-01-05", "12:00:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert!(decision.sensors.iter().any(|sensor| {
            sensor.entity_id == "binary_sensor.hestia_ecs_boost_active" && sensor.value == "on"
        }));
        assert!(matches!(
            state.ecs_state,
            EcsState::BoostActive {
                ends_at_utc: actual_end,
                restore_c: 10
            } if actual_end == ends_at_utc
        ));
        assert!(!has_timer_command(&decision, true));
        assert!(!has_timer_command(&decision, false));
        assert_eq!(dhw_targets(&decision), vec![50.0]);
    }

    #[test]
    fn heating_fault_alerts_once_after_twenty_minutes() {
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(34.0);
        let mut state = EngineState::default();
        let started = run_with_burner(&snapshot, &mut state, "2026-01-05", "19:00:00", Some(0.1));
        assert!(alert(&started, "ecs_heating_fault").is_none());

        let early = run_with_burner(&snapshot, &mut state, "2026-01-05", "19:19:59", Some(0.1));
        assert!(alert(&early, "ecs_heating_fault").is_none());

        let fired = run_with_burner(&snapshot, &mut state, "2026-01-05", "19:20:00", Some(0.1));
        assert!(matches!(
            alert(&fired, "ecs_heating_fault").map(|value| value.severity),
            Some(Severity::Warning)
        ));

        let repeated = run_with_burner(&snapshot, &mut state, "2026-01-05", "19:21:00", Some(0.1));
        assert!(alert(&repeated, "ecs_heating_fault").is_none());
    }

    #[test]
    fn heating_fault_requires_every_safety_condition() {
        for (storage, home, forced, charging, burner_h, time) in [
            (35.0, 1, false, false, Some(0.1), "19:20:00"),
            (34.0, 0, false, false, Some(0.1), "19:20:00"),
            (34.0, 1, true, false, Some(0.1), "19:20:00"),
            (34.0, 1, false, true, Some(0.1), "19:20:00"),
            (34.0, 1, false, false, Some(0.2), "19:20:00"),
            (34.0, 1, false, false, None, "19:20:00"),
            (34.0, 1, false, false, Some(0.1), "22:00:00"),
        ] {
            let mut snapshot = base_snapshot();
            snapshot.dhw_storage_temperature = valid(storage);
            snapshot.zone_home = valid(home);
            snapshot.absence_forced = valid(forced);
            snapshot.dhw_charging = valid(charging);
            let mut state = EngineState::default();
            state.ecs_fault_since_ms = Some(paris_ms("2026-01-05", "19:00:00"));
            let decision = run_with_burner(&snapshot, &mut state, "2026-01-05", time, burner_h);
            assert!(alert(&decision, "ecs_heating_fault").is_none());
            assert_eq!(state.ecs_fault_since_ms, None);
        }
    }

    #[test]
    fn invalid_timestamp_fails_without_blind_writes() {
        let snapshot = base_snapshot();
        let mut state = EngineState::default();
        state.ecs_state = EcsState::BoostActive {
            ends_at_utc: 1_000,
            restore_c: 50,
        };
        let decision = evaluate(&snapshot, &mut state, i64::MAX, &[], Some(1.0));
        assert_eq!(decision.target_c, None);
        assert!(decision.commands.is_empty());
        assert_eq!(decision.sensors.len(), 1);
        assert_eq!(
            decision.sensors[0].entity_id,
            "binary_sensor.hestia_ecs_boost_active"
        );
        assert_eq!(decision.sensors[0].value, "unavailable");
        assert!(matches!(
            state.ecs_state,
            EcsState::BoostActive {
                ends_at_utc: 1_000,
                restore_c: 50
            }
        ));
    }

    #[test]
    fn lot2_morning_catchup_window_and_high_storage_flag_clear() {
        for time in ["06:00:00", "06:15:00", "06:30:00"] {
            let mut snapshot = base_snapshot();
            snapshot.dhw_storage_temperature = valid(41.0);
            let mut state = EngineState::default();
            state.ecs_rattrapage_matinal_requis = true;

            let decision = run_at(&snapshot, &mut state, "2026-01-06", time, &[]);

            assert_eq!(target(&decision), 50.0, "{time}");
            let start_ms = paris_ms("2026-01-06", time);
            assert!(matches!(
                state.ecs_state,
                EcsState::MorningCatchup { ends_at_utc }
                    if ends_at_utc == start_ms + 45 * 60 * 1_000
            ));
            assert!(!state.ecs_rattrapage_matinal_requis, "{time}");
        }

        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(42.0);
        snapshot.dhw_target = valid(50.0);
        let mut state = EngineState::default();
        state.ecs_rattrapage_matinal_requis = true;
        let decision = run_at(&snapshot, &mut state, "2026-01-06", "06:15:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert!(matches!(state.ecs_state, EcsState::Off));
        assert!(!state.ecs_rattrapage_matinal_requis);
        assert!(decision.commands.iter().any(|command| matches!(
            &command.action,
            CommandAction::SetHelper {
                entity_id,
                value: crate::domain::types::HelperValue::Bool(false),
            } if entity_id == "input_boolean.ecs_rattrapage_matinal_requis"
        )));

        snapshot.dhw_storage_temperature = valid(41.0);
        let mut state = EngineState::default();
        state.ecs_rattrapage_matinal_requis = true;
        let decision = run_at(&snapshot, &mut state, "2026-01-06", "06:31:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert!(state.ecs_rattrapage_matinal_requis);
        assert!(!matches!(state.ecs_state, EcsState::MorningCatchup { .. }));
    }

    // ---- Lot 2 mutation triage: targeted tests for survived mutants ----

    fn dhw_target_reasons(decision: &super::EcsDecision) -> Vec<(f64, &str)> {
        decision
            .commands
            .iter()
            .filter_map(|command| match &command.action {
                CommandAction::SetDhwTarget(value) => Some((*value, command.reason.as_str())),
                _ => None,
            })
            .collect()
    }

    fn helper_commands(decision: &super::EcsDecision) -> Vec<(&str, bool)> {
        decision
            .commands
            .iter()
            .filter_map(|command| match &command.action {
                CommandAction::SetHelper {
                    entity_id,
                    value: crate::domain::types::HelperValue::Bool(flag),
                } => Some((entity_id.as_str(), *flag)),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn lot2_return_at_21h_uses_evening_charge_not_late_recharge() {
        // Pins LATE_RETURN_START_MIN = 21:15 from below: at 21:00 the first
        // return window (19:00..21:15) still applies.
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(44.0);
        let mut state = EngineState::default();
        state.last_zone_home_for_ecs = Some(0);
        let decision = run_at(&snapshot, &mut state, "2026-01-07", "21:00:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert!(matches!(
            state.ecs_state,
            EcsState::EveningCharge { target_c: 50 }
        ));
    }

    #[test]
    fn lot2_morning_catchup_never_starts_before_06h() {
        // Pins MORNING_START_MIN = 06:00 from below: at 05:00 every other
        // catch-up condition holds, yet no recharge may start.
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(41.0);
        snapshot.ecs_rattrapage_matinal_requis = valid(true);
        let mut state = EngineState::default();
        state.ecs_rattrapage_matinal_requis = true;
        let decision = run_at(&snapshot, &mut state, "2026-01-06", "05:00:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert!(matches!(state.ecs_state, EcsState::Off));
        assert!(state.ecs_rattrapage_matinal_requis);
        assert!(helper_commands(&decision).is_empty());
    }

    #[test]
    fn lot2_boost_stays_active_until_the_full_hour_elapses() {
        // Pins BOOST_MS = 60 min from below: 59 minutes after the boost the
        // state must still be BoostActive with no cancel-timer mirror.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(10.0);
        let mut state = EngineState::default();
        let boosted = run_at(
            &snapshot,
            &mut state,
            "2026-01-05",
            "19:50:00",
            &[DomainEvent::EcsBoost1h],
        );
        assert!(matches!(state.ecs_state, EcsState::BoostActive { .. }));
        assert!(has_timer_command(&boosted, true));

        let still_active = run_at(&snapshot, &mut state, "2026-01-05", "20:49:00", &[]);
        assert_eq!(target(&still_active), 50.0);
        assert!(matches!(state.ecs_state, EcsState::BoostActive { .. }));
        assert!(!has_timer_command(&still_active, false));
    }

    #[test]
    fn lot2_weekend_skip_requires_four_full_hours_empty() {
        // Pins FOUR_HOURS_MS = 4h from below: 3 h empty must not latch the skip.
        let date = "2026-01-02";
        let now = paris_ms(date, "19:00:00");
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.ecs_weekend_absent = valid(true);
        snapshot.house_empty_since_ms = valid(now - 3 * 60 * 60 * 1_000);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, date, "19:00:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert_eq!(state.ecs_last_weekend_skip_date, None);
        assert!(!state.ecs_rattrapage_matinal_requis);
        assert!(!state.ecs_rattrapage_legionelle);
        assert!(helper_commands(&decision).is_empty());
    }

    #[test]
    fn lot2_return_expected_exactly_two_hours_ago_still_blocks_skip() {
        // Pins TWO_HOURS_MS = 2h: the return interval is inclusive, so a
        // return expected exactly now-2h counts as "soon" and blocks the skip.
        let date = "2026-01-02";
        let now = paris_ms(date, "19:00:00");
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.ecs_weekend_absent = valid(true);
        snapshot.house_empty_since_ms = valid(now - 4 * 60 * 60 * 1_000);
        snapshot.return_expected_ms = valid(now - 2 * 60 * 60 * 1_000);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, date, "19:00:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert_eq!(state.ecs_last_weekend_skip_date, None);
        assert!(!state.ecs_rattrapage_matinal_requis);
    }

    #[test]
    fn lot2_return_expected_over_two_hours_ago_allows_skip() {
        // Upper pin for TWO_HOURS_MS: just outside the inclusive interval the
        // skip proceeds (all other conditions met).
        let date = "2026-01-02";
        let now = paris_ms(date, "19:00:00");
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.ecs_weekend_absent = valid(true);
        snapshot.house_empty_since_ms = valid(now - 4 * 60 * 60 * 1_000);
        snapshot.return_expected_ms = valid(now - 2 * 60 * 60 * 1_000 - 1_000);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, date, "19:00:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert_eq!(state.ecs_last_weekend_skip_date.as_deref(), Some(date));
        assert!(state.ecs_rattrapage_matinal_requis);
    }

    #[test]
    fn lot2_non_finite_burner_hours_never_trigger_fault_alert() {
        // Pins finite_value's is_finite guard: -inf burner hours must read as
        // "no data" (burner_low = false), not as "almost no hours burned".
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(34.0);
        let mut state = EngineState::default();
        state.ecs_fault_since_ms = Some(paris_ms("2026-01-05", "19:00:00"));
        let decision = run_with_burner(
            &snapshot,
            &mut state,
            "2026-01-05",
            "19:20:00",
            Some(f64::NEG_INFINITY),
        );
        assert!(alert(&decision, "ecs_heating_fault").is_none());
        assert_eq!(state.ecs_fault_since_ms, None);
    }

    #[test]
    fn lot2_still_zero_home_count_is_not_a_return() {
        // Pins `current > 0` in update_presence: a 0 -> 0 transition must not
        // trigger a return recharge.
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.dhw_storage_temperature = valid(44.0);
        let mut state = EngineState::default();
        state.last_zone_home_for_ecs = Some(0);
        let decision = run_at(&snapshot, &mut state, "2026-01-07", "21:15:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert!(matches!(
            state.ecs_state,
            EcsState::EveningCharge { target_c: 50 }
        ));
    }

    #[test]
    fn lot2_legionella_hard_stop_vetoes_simultaneous_boost() {
        // Pins hard_stop_pending: at 22:00 with AntiLegionellaActive a manual
        // boost event must be ignored (no timer mirror, no BoostActive state).
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(60.0);
        snapshot.dhw_storage_temperature = valid(54.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::AntiLegionellaActive;
        let decision = run_at(
            &snapshot,
            &mut state,
            "2026-01-04",
            "22:00:00",
            &[DomainEvent::EcsBoost1h],
        );
        assert_eq!(target(&decision), 10.0);
        assert!(!has_timer_command(&decision, true));
        assert!(matches!(state.ecs_state, EcsState::Off));
        assert!(state.ecs_rattrapage_legionelle);
        assert!(matches!(
            alert(&decision, "ecs_legionella_hard_stop").map(|value| value.severity),
            Some(Severity::Critical)
        ));
    }

    #[test]
    fn lot2_boost_allowed_at_exactly_44_degree_target() {
        // Pins `target > 44.0` in boost_blocked: 44.0 is not "high", so the
        // boost is accepted.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(44.0);
        let mut state = EngineState::default();
        let decision = run_at(
            &snapshot,
            &mut state,
            "2026-01-05",
            "19:30:00",
            &[DomainEvent::EcsBoost1h],
        );
        assert!(has_timer_command(&decision, true));
        assert!(matches!(state.ecs_state, EcsState::BoostActive { .. }));
        assert_eq!(target(&decision), 50.0);
    }

    #[test]
    fn lot2_weekend_skip_never_latches_outside_the_evening() {
        // Pins the first `||` of apply_weekend_skip: at Saturday noon every
        // other skip condition holds, yet `!in_evening` must veto the skip.
        let date = "2026-01-03";
        let now = paris_ms(date, "12:00:00");
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.ecs_weekend_absent = valid(true);
        snapshot.house_empty_since_ms = valid(now - 4 * 60 * 60 * 1_000);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, date, "12:00:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert_eq!(state.ecs_last_weekend_skip_date, None);
        assert!(!state.ecs_rattrapage_matinal_requis);
        assert!(!state.ecs_rattrapage_legionelle);
        assert!(helper_commands(&decision).is_empty());
    }

    #[test]
    fn lot2_weekend_skip_never_latches_on_a_weekday() {
        // Pins is_weekend_skip_day and the second `||`: Monday evening with
        // every other skip condition met must not latch the skip.
        let date = "2026-01-05";
        let now = paris_ms(date, "19:00:00");
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.ecs_weekend_absent = valid(true);
        snapshot.house_empty_since_ms = valid(now - 4 * 60 * 60 * 1_000);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, date, "19:00:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert_eq!(state.ecs_last_weekend_skip_date, None);
        assert!(!state.ecs_rattrapage_matinal_requis);
        assert!(helper_commands(&decision).is_empty());
    }

    #[test]
    fn lot2_late_return_recharge_expires_exactly_at_ends_at() {
        // Pins the LateReturnRecharge arm comparison in select_target: at
        // now == ends_at (and just after) the recharge is over. The state is
        // set directly so no intermediate evaluation can reset it first.
        let ends_at = paris_ms("2026-01-07", "22:00:00");
        for time in ["22:00:00", "22:01:00"] {
            let snapshot = base_snapshot();
            let mut state = EngineState::default();
            state.ecs_state = EcsState::LateReturnRecharge {
                ends_at_utc: ends_at,
                target_c: 50,
            };
            let decision = run_at(&snapshot, &mut state, "2026-01-07", time, &[]);
            assert_eq!(target(&decision), 10.0, "{time}");
            assert!(matches!(state.ecs_state, EcsState::Off), "{time}");
        }
    }

    #[test]
    fn lot2_boost_cancel_restore_latches_evening_charge_state() {
        // Pins set_off_or_evening: a cancel restoring 50C must leave the state
        // in EveningCharge, not Off.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(50.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::BoostActive {
            ends_at_utc: paris_ms("2026-01-05", "21:00:00"),
            restore_c: 50,
        };
        let decision = run_at(
            &snapshot,
            &mut state,
            "2026-01-05",
            "20:00:00",
            &[DomainEvent::EcsBoostCancel],
        );
        assert_eq!(target(&decision), 50.0);
        assert!(matches!(
            state.ecs_state,
            EcsState::EveningCharge { target_c: 50 }
        ));
    }

    #[test]
    fn lot2_sunday_legionella_does_not_restart_at_20h30_when_charge_done() {
        // Pins `minute < LEGIONELLA_WAIT_MIN` in sunday_start: at exactly 20:30
        // with the first charge already done and no active cycle, Sunday must
        // stay OFF.
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(50.0);
        let mut state = EngineState::default();
        state.first_charge_done_date = Some("2026-01-04".to_owned());
        let decision = run_at(&snapshot, &mut state, "2026-01-04", "20:30:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert!(!matches!(state.ecs_state, EcsState::AntiLegionellaActive));
    }

    #[test]
    fn lot2_legionella_before_20h30_uses_charge_active_reason() {
        // Pins the second match-arm guard in legionella_schedule: before 20:30
        // with storage <= 54 the schedule must come from the fallthrough arm
        // ("legionella charge active"), not the post-20:30 hold arm.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(10.0);
        snapshot.dhw_storage_temperature = valid(50.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::AntiLegionellaActive;
        let decision = run_at(&snapshot, &mut state, "2026-01-04", "20:00:00", &[]);
        assert_eq!(target(&decision), 60.0);
        assert_eq!(
            dhw_target_reasons(&decision),
            vec![(60.0, "legionella charge active")]
        );
    }

    #[test]
    fn lot2_legionella_at_20h30_with_storage_54_uses_post_wait_hold_reason() {
        // Pins the second match arm from the other side: at exactly 20:30 with
        // storage == 54 the post-20:30 hold arm must produce the schedule.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(10.0);
        snapshot.dhw_storage_temperature = valid(54.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::AntiLegionellaActive;
        let decision = run_at(&snapshot, &mut state, "2026-01-04", "20:30:00", &[]);
        assert_eq!(target(&decision), 60.0);
        assert_eq!(
            dhw_target_reasons(&decision),
            vec![(60.0, "post-20:30 legionella hold")]
        );
    }

    #[test]
    fn lot2_legionella_hard_stop_with_hot_storage_clears_flag_without_alert() {
        // Pins the `storage > 54.0` guard of legionella_hard_stop: storage above
        // 54 at 22:00 means the cycle completed — flag cleared, no alert.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(60.0);
        snapshot.dhw_storage_temperature = valid(55.0);
        let mut state = EngineState::default();
        state.ecs_state = EcsState::AntiLegionellaActive;
        state.ecs_rattrapage_legionelle = true;
        let decision = run_at(&snapshot, &mut state, "2026-01-04", "22:00:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert!(!state.ecs_rattrapage_legionelle);
        assert!(alert(&decision, "ecs_legionella_hard_stop").is_none());
        assert!(helper_commands(&decision)
            .contains(&("input_boolean.ecs_rattrapage_legionelle", false)));
    }

    #[test]
    fn lot2_return_with_storage_at_45_does_not_recharge() {
        // Pins `storage < 45.0` in return_schedule: exactly 45.0 is not "low",
        // so a return at 21:15 must not start the late recharge.
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(45.0);
        let mut state = EngineState::default();
        state.last_zone_home_for_ecs = Some(0);
        let decision = run_at(&snapshot, &mut state, "2026-01-07", "21:15:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert!(matches!(
            state.ecs_state,
            EcsState::EveningCharge { target_c: 50 }
        ));
    }

    #[test]
    fn lot2_morning_catchup_requires_the_flag() {
        // Pins the `|| !state.ecs_rattrapage_matinal_requis` term: inside the
        // window with every other condition met but no flag, nothing starts.
        let mut snapshot = base_snapshot();
        snapshot.dhw_storage_temperature = valid(41.0);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, "2026-01-06", "06:15:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert!(matches!(state.ecs_state, EcsState::Off));
        assert!(!state.ecs_rattrapage_matinal_requis);
        assert!(helper_commands(&decision).is_empty());
    }

    #[test]
    fn lot2_morning_catchup_requires_someone_home() {
        // Pins the `|| input.home != Some(true)` term: inside the window with
        // the flag set but nobody home, nothing starts and the flag survives.
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.dhw_storage_temperature = valid(41.0);
        snapshot.ecs_rattrapage_matinal_requis = valid(true);
        let mut state = EngineState::default();
        state.ecs_rattrapage_matinal_requis = true;
        let decision = run_at(&snapshot, &mut state, "2026-01-06", "06:15:00", &[]);
        assert_eq!(target(&decision), 10.0);
        assert!(matches!(state.ecs_state, EcsState::Off));
        assert!(state.ecs_rattrapage_matinal_requis);
        assert!(helper_commands(&decision).is_empty());
    }

    #[test]
    fn lot2_unchanged_target_emits_no_dhw_write() {
        // Pins `(current - target_c).abs() <= TARGET_EPSILON_C` in
        // push_target_command: when the HA target already equals the schedule
        // target, no SetDhwTarget is sent.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = valid(50.0);
        let mut state = EngineState::default();
        let decision = run_at(&snapshot, &mut state, "2026-01-05", "19:00:00", &[]);
        assert_eq!(target(&decision), 50.0);
        assert!(dhw_targets(&decision).is_empty());
        assert!(dhw_target_reasons(&decision).is_empty());
    }

    // ---- Incident 29/12: an offline ViCare entity must not burn the write quota ----

    /// EvalInput built through the production constructor with a controlled
    /// `dhw_target` reading (white-box access for `push_target_command`).
    fn input_with_dhw_target(reading: SensorReading<f64>) -> EvalInput {
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = reading;
        let frame =
            LocalFrame::at(paris_ms("2026-01-05", "12:00:00")).expect("valid local test frame");
        EvalInput::new(&snapshot, frame, false, None)
    }

    #[test]
    fn unavailable_or_non_finite_dhw_target_emits_no_set_dhw_target() {
        // Incident 29/12: while ViCare is offline the observed target reads
        // Unavailable/Unknown/non-finite. No SetDhwTarget may be emitted in
        // any schedule mode, while the desired target (ecs_target sensor) and
        // the state machine keep working normally.
        for reading in [
            SensorReading::Unavailable,
            SensorReading::Unknown,
            SensorReading::Valid(f64::NAN),
        ] {
            let mut snapshot = base_snapshot();
            snapshot.dhw_target = reading;

            // Outside the evening window: schedule target 10 °C.
            let mut state = EngineState::default();
            let decision = run_at(&snapshot, &mut state, "2026-01-05", "12:00:00", &[]);
            assert_eq!(target(&decision), 10.0);
            assert!(dhw_targets(&decision).is_empty());

            // Normal evening window: schedule target 50 °C.
            let mut state = EngineState::default();
            let decision = run_at(&snapshot, &mut state, "2026-01-05", "19:30:00", &[]);
            assert_eq!(target(&decision), 50.0);
            assert!(dhw_targets(&decision).is_empty());

            // Manual boost: schedule target 50 °C, timer mirror and state kept.
            let mut state = EngineState::default();
            let decision = run_at(
                &snapshot,
                &mut state,
                "2026-01-05",
                "12:00:00",
                &[DomainEvent::EcsBoost1h],
            );
            assert_eq!(target(&decision), 50.0);
            assert!(matches!(state.ecs_state, EcsState::BoostActive { .. }));
            assert!(has_timer_command(&decision, true));
            assert!(dhw_targets(&decision).is_empty());

            // Sunday legionella: schedule target 60 °C, state machine kept.
            let mut state = EngineState::default();
            let decision = run_at(&snapshot, &mut state, "2026-01-04", "19:00:00", &[]);
            assert_eq!(target(&decision), 60.0);
            assert!(matches!(state.ecs_state, EcsState::AntiLegionellaActive));
            assert!(dhw_targets(&decision).is_empty());
        }
    }

    #[test]
    fn finite_dhw_target_reading_resumes_the_write_immediately() {
        // The first finite reading back applies the expected target on the
        // very next evaluation, without waiting for any timer.
        let mut snapshot = base_snapshot();
        snapshot.dhw_target = SensorReading::Unavailable;
        let mut state = EngineState::default();
        let offline = run_at(&snapshot, &mut state, "2026-01-05", "12:00:00", &[]);
        assert_eq!(target(&offline), 10.0);
        assert!(dhw_targets(&offline).is_empty());

        snapshot.dhw_target = valid(50.0);
        let back = run_at(&snapshot, &mut state, "2026-01-05", "12:00:00", &[]);
        assert_eq!(target(&back), 10.0);
        assert_eq!(dhw_targets(&back), vec![10.0]);
    }

    #[test]
    fn set_dhw_target_epsilon_boundary_skips_at_exactly_point_zero_five() {
        // Mirrors heating.rs `target_command_epsilon_boundary_at_exactly_point_zero_five`.
        // With the schedule target at 0 °C the f64 subtraction is exact, so
        // |current - target| == TARGET_EPSILON_C is reachable and must skip
        // (inclusive boundary) while a larger difference must write. For the
        // production targets 10/50/60 °C an exact 0.05 difference is not
        // representable: fl(0.05) is an odd multiple of 2^-56, whereas every
        // exact difference near those targets is a multiple of 2^-49 or
        // coarser — hence the white-box schedule target 0 here.
        for (current, expect_write) in [(0.04_f64, false), (0.05_f64, false), (0.06_f64, true)] {
            let input = input_with_dhw_target(valid(current));
            let mut decision = empty_decision();
            push_target_command(
                &input,
                Schedule::new(0, "epsilon boundary test"),
                &mut decision,
            );
            let expected = if expect_write { vec![0.0] } else { Vec::new() };
            assert_eq!(dhw_targets(&decision), expected, "current={current}");
        }

        // End-to-end at a production target: 10.04 °C observed vs the 10 °C
        // schedule skips (difference below epsilon), 10.06 °C writes.
        for (current, expect_write) in [(10.04_f64, false), (10.06_f64, true)] {
            let mut snapshot = base_snapshot();
            snapshot.dhw_target = valid(current);
            let mut state = EngineState::default();
            let decision = run_at(&snapshot, &mut state, "2026-01-05", "12:00:00", &[]);
            assert_eq!(target(&decision), 10.0);
            let expected = if expect_write { vec![10.0] } else { Vec::new() };
            assert_eq!(dhw_targets(&decision), expected, "current={current}");
        }
    }
}
