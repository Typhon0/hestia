//! Pure water-law decisions for the locked C5:48 installation setting.
//!
//! The physical floor is C5:48 and the parallel shift is fixed at +4.  This
//! module only evaluates the supplied snapshot; it never reads a clock, a
//! secret, a network service, or a live Home Assistant/MQTT connection.

use super::model::{EngineState, WorldSnapshot};
use super::types::{
    Alert, Command, CommandAction, Confirmation, ControlDomain, SensorReading, SensorValue,
};
use chrono::{DateTime, Timelike};
use chrono_tz::Tz;

const FIXED_SHIFT: f64 = 4.0;
const SHIFT_ANTI_REBOUND_MS: i64 = 7_200_000;
const SLOPE_ANTI_REBOUND_MS: i64 = 72_000_000;
const SLOPE_MIN: f64 = 1.1;
const SLOPE_MAX: f64 = 1.3;
const SLOPE_STEP: f64 = 0.1;
const COLD_OUTSIDE_C: f64 = -1.0;
const MIN_SALON_TARGET_C: f64 = 18.5;
const MIN_SALON_ERROR_C: f64 = 0.8;
const UNAVAILABLE: &str = "unavailable";
const REGIME_LABEL: &str = "Plancher C5:48 (Shift +4)";
const REGIME_ENTITY: &str = "sensor.regime_loi_d_eau";
const STATUS_ENTITY: &str = "sensor.statut_chauffage_global";
const FLOW_ENTITY: &str = "sensor.vitrocrossal_depart_recommande_loi_d_eau";
const ADVICE_ENTITY: &str = "sensor.vitrocrossal_conseil_loi_d_eau";

/// The pure result contributed by the C5:48 water-law evaluator.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CurveDecision {
    pub desired_shift: Option<f64>,
    pub recommended_flow: Option<f64>,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

#[derive(Debug, Clone, Copy)]
enum SlopeDirection {
    Increase,
    Decrease,
}

/// Evaluate the fixed C5:48 shift and the once-daily slope calibration.
///
/// Invariant: proposing a command never advances either observed/confirmed
/// change timestamp.  Only `EngineState::confirm` may do that after a successful
/// executor write.  The slope evaluation date is a separate idempotency marker,
/// not a cooldown timestamp.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    salon_target: Option<f64>,
    heating_active: Option<bool>,
) -> CurveDecision {
    let mut commands = Vec::new();
    if let Some(command) = shift_command(snapshot, state, now_ms) {
        commands.push(command);
    }
    if let Some(command) = evaluate_slope(snapshot, state, now_ms, salon_target, heating_active) {
        commands.push(command);
    }

    let recommended_flow = recommended_flow(snapshot);
    let sensors = vec![
        regime_sensor(snapshot),
        status_sensor(snapshot, salon_target, heating_active),
        flow_sensor(snapshot, recommended_flow),
        advice_sensor(snapshot, heating_active),
    ];

    CurveDecision {
        desired_shift: desired_shift(snapshot),
        recommended_flow,
        commands,
        alerts: Vec::new(),
        sensors,
    }
}

fn finite_value(value: Option<f64>) -> Option<f64> {
    match value {
        Some(value) if value.is_finite() => Some(value),
        Some(_) | None => None,
    }
}

/// Both the enable flag and the DHW reading must be present and explicitly
/// permit a write.  Unknown or unavailable never means "off" or "on".
fn writes_allowed(snapshot: &WorldSnapshot) -> bool {
    let enabled = snapshot.curve_autotuning_enabled.valid().copied();
    let dhw_charging = snapshot.dhw_charging.valid().copied();
    match enabled {
        Some(true) => match dhw_charging {
            Some(false) => true,
            Some(true) | None => false,
        },
        Some(false) | None => false,
    }
}

fn desired_shift(snapshot: &WorldSnapshot) -> Option<f64> {
    if writes_allowed(snapshot) && snapshot.curve_shift.finite().is_some() {
        Some(FIXED_SHIFT)
    } else {
        None
    }
}

/// Use the latest observed timestamp available to a direct caller as well as
/// the engine-imported state.  No timestamp is synthesized for a missing value.
fn latest_timestamp(state: Option<i64>, reading: &SensorReading<i64>) -> Option<i64> {
    match (state, reading.valid().copied()) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(left), None) => Some(left),
        (None, Some(right)) => Some(right),
        (None, None) => None,
    }
}

/// A future timestamp and a backward clock both fail closed; exactly the
/// cooldown boundary is eligible for a new confirmed write.
fn cooldown_elapsed(now_ms: i64, last_change_ms: Option<i64>, cooldown_ms: i64) -> bool {
    match last_change_ms {
        Some(last_change_ms) => now_ms.saturating_sub(last_change_ms) >= cooldown_ms,
        None => true,
    }
}

fn shift_command(snapshot: &WorldSnapshot, state: &EngineState, now_ms: i64) -> Option<Command> {
    if !writes_allowed(snapshot) {
        return None;
    }
    let current = snapshot.curve_shift.finite()?;
    if current == FIXED_SHIFT {
        return None;
    }
    let last_change = latest_timestamp(
        state.curve_last_shift_change_ms,
        &snapshot.curve_last_shift_change_ms,
    );
    if !cooldown_elapsed(now_ms, last_change, SHIFT_ANTI_REBOUND_MS) {
        return None;
    }

    Some(
        Command::new(
            ControlDomain::Curve,
            CommandAction::SetCurveShift(FIXED_SHIFT),
            "C5:48 fixed Shift +4 year-round; anti-rebound 7200s",
        )
        .with_confirmation(Confirmation::CurveShift),
    )
}

/// The C5:48 schedule uses the inclusive local 20:30–20:45 window, never a
/// UTC time or floating default. The date marker keeps it idempotent.
fn is_slope_window(local: &DateTime<Tz>) -> bool {
    local.hour() == 20 && (30..=45).contains(&local.minute())
}

fn evaluate_slope(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    salon_target: Option<f64>,
    heating_active: Option<bool>,
) -> Option<Command> {
    let local = crate::clock::paris_datetime(now_ms).ok()?;
    if !is_slope_window(&local) {
        return None;
    }
    let date = local.date_naive().to_string();
    if state.curve_last_slope_eval_date.as_deref() == Some(date.as_str()) {
        return None;
    }

    let (current, desired, direction) =
        slope_proposal(snapshot, state, now_ms, salon_target, heating_active)?;

    // Stamp only after every proposal gate passes, so a DHW pause or missing
    // reading can be retried later inside the window. This is not a write
    // confirmation and never touches curve_last_slope_change_ms.
    state.curve_last_slope_eval_date = Some(date);
    let action = match direction {
        SlopeDirection::Increase => "increase",
        SlopeDirection::Decrease => "decrease",
    };
    let reason = format!(
        "C5:48 slope {action} in 20:30-20:45 Europe/Paris window: {current:.2} -> {desired:.2}; anti-rebound 72000s"
    );
    Some(
        Command::new(
            ControlDomain::Curve,
            CommandAction::SetCurveSlope(desired),
            reason,
        )
        .with_confirmation(Confirmation::CurveSlope),
    )
}

/// Calculate one bounded slope step only when every condition and every needed
/// reading is explicitly available.  The returned tuple is current, desired,
/// and direction; no missing reading is replaced by a nominal float.
fn slope_proposal(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    now_ms: i64,
    salon_target: Option<f64>,
    heating_active: Option<bool>,
) -> Option<(f64, f64, SlopeDirection)> {
    if !writes_allowed(snapshot) {
        return None;
    }
    let current = snapshot.curve_slope.finite()?;
    let outside = snapshot.outside_temperature.finite()?;
    let salon_temperature = snapshot.salon_temperature.finite()?;
    let target = finite_value(salon_target)?;
    let home = snapshot.zone_home.valid().copied()?;
    let active = heating_active?;

    if home == 0 || outside > COLD_OUTSIDE_C || !active || target < MIN_SALON_TARGET_C {
        return None;
    }
    let error = target - salon_temperature;
    if !error.is_finite() || error.abs() < MIN_SALON_ERROR_C {
        return None;
    }
    let last_change = latest_timestamp(
        state.curve_last_slope_change_ms,
        &snapshot.curve_last_slope_change_ms,
    );
    if !cooldown_elapsed(now_ms, last_change, SLOPE_ANTI_REBOUND_MS) {
        return None;
    }

    let direction = if error > 0.0 {
        SlopeDirection::Increase
    } else {
        SlopeDirection::Decrease
    };
    let unclamped = match direction {
        SlopeDirection::Increase => current + SLOPE_STEP,
        SlopeDirection::Decrease => current - SLOPE_STEP,
    };
    if !unclamped.is_finite() {
        return None;
    }
    let desired = round_one(unclamped.clamp(SLOPE_MIN, SLOPE_MAX));
    if !desired.is_finite() {
        return None;
    }
    let moves_in_requested_direction = match direction {
        SlopeDirection::Increase => desired > current,
        SlopeDirection::Decrease => desired < current,
    };
    if !moves_in_requested_direction {
        return None;
    }
    Some((current, desired, direction))
}

fn round_one(value: f64) -> f64 {
    (value * 10.0).round() / 10.0
}

fn recommended_flow(snapshot: &WorldSnapshot) -> Option<f64> {
    let outside = snapshot.outside_temperature.finite()?;
    let slope = snapshot.curve_slope.finite()?;
    let shift = snapshot.curve_shift.finite()?;
    flow_for(outside, slope, shift)
}

/// `dt` is the non-negative difference from the 20°C reference.  The observed
/// shift describes the current curve; the controlled C5:48 target remains +4.
fn flow_for(outside: f64, slope: f64, shift: f64) -> Option<f64> {
    let dt = (20.0 - outside).max(0.0);
    let flow = 20.0 + slope * (0.68 * dt + 0.007 * dt.powi(2)) + shift;
    if flow.is_finite() {
        Some(flow)
    } else {
        None
    }
}

fn unavailable_sensor(entity_id: &'static str) -> SensorValue {
    SensorValue::new(entity_id, UNAVAILABLE)
}

fn with_optional_text(
    sensor: SensorValue,
    key: &'static str,
    value: Option<String>,
) -> SensorValue {
    match value {
        Some(value) => sensor.with_attribute(key, value),
        None => sensor,
    }
}

fn bool_text(value: Option<bool>) -> Option<String> {
    match value {
        Some(true) => Some("on".to_owned()),
        Some(false) => Some("off".to_owned()),
        None => None,
    }
}

fn regime_sensor(snapshot: &WorldSnapshot) -> SensorValue {
    let sensor = SensorValue::new(REGIME_ENTITY, REGIME_LABEL);
    let sensor = with_optional_text(
        sensor,
        "shift_actuel",
        snapshot.curve_shift.finite().map(|value| value.to_string()),
    );
    let sensor = with_optional_text(
        sensor,
        "pente_actuelle",
        snapshot.curve_slope.finite().map(|value| value.to_string()),
    );
    let sensor = with_optional_text(
        sensor,
        "temperature_depart",
        snapshot
            .supply_temperature
            .finite()
            .map(|value| value.to_string()),
    );
    with_optional_text(
        sensor,
        "ballon_ecs_en_charge",
        bool_text(snapshot.dhw_charging.valid().copied()),
    )
}

fn status_value(
    snapshot: &WorldSnapshot,
    salon_target: Option<f64>,
    heating_active: Option<bool>,
) -> Option<String> {
    let absence_forced = snapshot.absence_forced.valid().copied()?;
    let home = snapshot.zone_home.valid().copied()?;
    let dhw_charging = snapshot.dhw_charging.valid().copied()?;

    if absence_forced {
        return Some("Mode Absence Prolongée (Forcée)".to_owned());
    }
    if home == 0 {
        return Some("Mode Absence (Éco)".to_owned());
    }
    if dhw_charging {
        return Some("Chauffe Ballon ECS (200L)".to_owned());
    }

    let active = heating_active?;
    if !active {
        return Some("Veille Sanitaire (DHW)".to_owned());
    }
    let salon_temperature = snapshot.salon_temperature.finite()?;
    let target = finite_value(salon_target)?;
    if salon_temperature < target {
        Some("Relance Dynamique (+4)".to_owned())
    } else {
        Some("Croisière Condensation (+4)".to_owned())
    }
}

fn status_sensor(
    snapshot: &WorldSnapshot,
    salon_target: Option<f64>,
    heating_active: Option<bool>,
) -> SensorValue {
    let sensor = match status_value(snapshot, salon_target, heating_active) {
        Some(value) => SensorValue::new(STATUS_ENTITY, value),
        None => unavailable_sensor(STATUS_ENTITY),
    };
    let sensor = with_optional_text(
        sensor,
        "salon_temp",
        snapshot
            .salon_temperature
            .finite()
            .map(|value| format!("{value}°C")),
    );
    let sensor = with_optional_text(
        sensor,
        "salon_target",
        finite_value(salon_target).map(|value| format!("{value}°C")),
    );
    let sensor = with_optional_text(
        sensor,
        "chambre_temp",
        snapshot
            .bedroom_temperature
            .finite()
            .map(|value| format!("{value}°C")),
    );
    let sensor = with_optional_text(
        sensor,
        "pente",
        snapshot.curve_slope.finite().map(|value| value.to_string()),
    );
    let sensor = with_optional_text(
        sensor,
        "shift",
        snapshot.curve_shift.finite().map(|value| value.to_string()),
    );
    let sensor = with_optional_text(
        sensor,
        "depart_chaudiere",
        snapshot
            .supply_temperature
            .finite()
            .map(|value| format!("{value}°C")),
    );
    with_optional_text(
        sensor,
        "auto_tuning_actif",
        bool_text(snapshot.curve_autotuning_enabled.valid().copied()),
    )
}

fn flow_sensor(snapshot: &WorldSnapshot, recommended: Option<f64>) -> SensorValue {
    let value = match recommended {
        Some(value) => value,
        None => return unavailable_sensor(FLOW_ENTITY),
    };
    let sensor = SensorValue::new(FLOW_ENTITY, format!("{value:.1}"));
    let sensor = with_optional_text(
        sensor,
        "pente",
        snapshot.curve_slope.finite().map(|value| value.to_string()),
    );
    let sensor = with_optional_text(
        sensor,
        "parallele",
        snapshot.curve_shift.finite().map(|value| value.to_string()),
    );
    let sensor = with_optional_text(
        sensor,
        "temperature_exterieure",
        snapshot
            .outside_temperature
            .finite()
            .map(|value| value.to_string()),
    );
    let sensor = with_optional_text(
        sensor,
        "temperature_depart_reelle",
        snapshot
            .supply_temperature
            .finite()
            .map(|value| value.to_string()),
    );
    sensor
        .with_attribute("reference_0_degres", "38.0")
        .with_attribute(
            "formule",
            "Viessmann Loi d'eau Vitotronic (Plancher C5:48, Shift +4)",
        )
}

fn climate_zone(outside: f64) -> &'static str {
    if outside >= 12.0 {
        "Douceur (> 12°C)"
    } else if outside >= 5.0 {
        "Demi-saison (5°C à 12°C)"
    } else if outside >= 0.0 {
        "Frais / Proche du gel (0°C à 5°C)"
    } else if outside >= -5.0 {
        "Gel (-5°C à 0°C)"
    } else {
        "Grand froid (< -5°C)"
    }
}

fn unavailable_advice() -> SensorValue {
    SensorValue::new(ADVICE_ENTITY, UNAVAILABLE)
        .with_attribute("recommandation_action", UNAVAILABLE)
        .with_attribute("zone_climatique", UNAVAILABLE)
}

/// Publish C5:48 advice only from complete readings.  The fixed +4 regime never
/// emits a reactive parallel-shift recommendation.
fn advice_sensor(snapshot: &WorldSnapshot, heating_active: Option<bool>) -> SensorValue {
    let outside = match snapshot.outside_temperature.finite() {
        Some(value) => value,
        None => return unavailable_advice(),
    };
    let salon = match snapshot.salon_temperature.finite() {
        Some(value) => value,
        None => return unavailable_advice(),
    };
    let bedroom = match snapshot.bedroom_temperature.finite() {
        Some(value) => value,
        None => return unavailable_advice(),
    };
    let slope = match snapshot.curve_slope.finite() {
        Some(value) => value,
        None => return unavailable_advice(),
    };
    let shift = match snapshot.curve_shift.finite() {
        Some(value) => value,
        None => return unavailable_advice(),
    };
    let active = match heating_active {
        Some(value) => value,
        None => return unavailable_advice(),
    };

    let low_room = salon < 18.2 || bedroom < 16.2;
    let state = if outside <= 0.0 && low_room && active {
        "❄️ Recommander Pente 1.2 (Grand froid) — Plancher C5:48 (Shift +4)".to_owned()
    } else if outside < -3.0 {
        "👀 Vigilance Grand Froid (Surveiller) — Plancher C5:48 (Shift +4)".to_owned()
    } else {
        format!("🟢 Réglage optimal (Pente {slope} / Shift +4 / Plancher C5:48)")
    };
    let action = if outside <= COLD_OUTSIDE_C && low_room {
        format!(
            "Vérifier la pente ViCare (actuellement {slope}, auto-ajustable entre 1.1 et 1.3 à 20h30). Plancher C5:48 (Shift +4)."
        )
    } else if outside > 5.0 && low_room {
        "Plancher C5:48 actif côté chaudière (Shift fixe +4). Vérifier le débit des radiateurs et le déblocage de la vanne chambre.".to_owned()
    } else if outside < -3.0 {
        "Grand froid détecté. La boucle lente ajuste automatiquement la pente (1.1–1.3) à 20h30 si besoin. Plancher C5:48 (Shift +4).".to_owned()
    } else {
        format!("Aucun changement requis (Pente {slope} / Shift fixe +4 / Plancher C5:48).")
    };

    SensorValue::new(ADVICE_ENTITY, state)
        .with_attribute("recommandation_action", action)
        .with_attribute("zone_climatique", climate_zone(outside))
        .with_attribute("shift_actuel", shift.to_string())
}

#[cfg(test)]
mod tests {
    use super::{evaluate, CurveDecision};
    use crate::domain::model::{EngineState, WorldSnapshot};
    use crate::domain::types::{Command, CommandAction, Confirmation, SensorReading, SensorValue};
    use chrono::{NaiveDate, NaiveDateTime, NaiveTime, TimeZone};
    use chrono_tz::Europe::Paris;

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn paris_ms(date: &str, time: &str) -> i64 {
        let date = match NaiveDate::parse_from_str(date, "%Y-%m-%d") {
            Ok(value) => value,
            Err(_) => panic!("invalid test date"),
        };
        let time = match NaiveTime::parse_from_str(time, "%H:%M:%S") {
            Ok(value) => value,
            Err(_) => panic!("invalid test time"),
        };
        let local = NaiveDateTime::new(date, time);
        match Paris.from_local_datetime(&local).single() {
            Some(value) => value.timestamp_millis(),
            None => panic!("ambiguous or missing test time"),
        }
    }

    fn snapshot() -> WorldSnapshot {
        WorldSnapshot {
            curve_shift: valid(4.0),
            curve_slope: valid(1.2),
            outside_temperature: valid(5.0),
            supply_temperature: valid(45.0),
            salon_temperature: valid(19.0),
            bedroom_temperature: valid(19.0),
            zone_home: valid(1),
            absence_forced: valid(false),
            dhw_charging: valid(false),
            curve_autotuning_enabled: valid(true),
            ..WorldSnapshot::default()
        }
    }

    fn command(decision: &CurveDecision, predicate: impl Fn(&Command) -> bool) -> &Command {
        match decision.commands.iter().find(|command| predicate(command)) {
            Some(command) => command,
            None => panic!("expected curve command"),
        }
    }

    fn sensor<'a>(decision: &'a CurveDecision, entity_id: &str) -> &'a SensorValue {
        match decision
            .sensors
            .iter()
            .find(|sensor| sensor.entity_id == entity_id)
        {
            Some(sensor) => sensor,
            None => panic!("expected curve sensor {entity_id}"),
        }
    }

    fn is_shift(command: &Command) -> bool {
        matches!(&command.action, CommandAction::SetCurveShift(_))
    }

    fn is_slope(command: &Command) -> bool {
        matches!(&command.action, CommandAction::SetCurveSlope(_))
    }

    #[test]
    fn fixed_shift_is_proposed_without_advancing_cooldown() {
        let now = paris_ms("2026-01-15", "12:00:00");
        let mut snapshot = snapshot();
        snapshot.curve_shift = valid(2.0);
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, Some(19.0), Some(true));

        assert_eq!(decision.desired_shift, Some(4.0));
        let command = command(&decision, is_shift);
        assert!(matches!(&command.action, CommandAction::SetCurveShift(value) if *value == 4.0));
        assert_eq!(command.confirmation, Some(Confirmation::CurveShift));
        assert_eq!(state.curve_last_shift_change_ms, None);
        state.confirm(command, now);
        assert_eq!(state.curve_last_shift_change_ms, Some(now));
    }

    #[test]
    fn shift_cooldown_and_dhw_pause_suppress_writes() {
        let now = paris_ms("2026-01-15", "12:00:00");
        let mut snapshot = snapshot();
        snapshot.curve_shift = valid(2.0);
        let previous = now - 1_000;
        let mut state = EngineState {
            curve_last_shift_change_ms: Some(previous),
            ..EngineState::default()
        };

        let cooled_down = evaluate(&snapshot, &mut state, now, Some(19.0), Some(true));
        assert!(!cooled_down.commands.iter().any(is_shift));
        assert_eq!(state.curve_last_shift_change_ms, Some(previous));

        state.curve_last_shift_change_ms = None;
        snapshot.dhw_charging = valid(true);
        let paused = evaluate(&snapshot, &mut state, now, Some(19.0), Some(true));
        assert!(!paused.commands.iter().any(is_shift));
        assert_eq!(state.curve_last_shift_change_ms, None);
    }

    #[test]
    fn slope_is_adjusted_once_at_paris_2030_without_advancing_cooldown() {
        let now = paris_ms("2026-01-15", "20:30:00");
        let mut snapshot = snapshot();
        snapshot.outside_temperature = valid(-2.0);
        snapshot.salon_temperature = valid(18.0);
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, Some(19.0), Some(true));

        let command = command(&decision, is_slope);
        assert!(
            matches!(&command.action, CommandAction::SetCurveSlope(value) if (*value - 1.3).abs() < 1e-9)
        );
        assert_eq!(command.confirmation, Some(Confirmation::CurveSlope));
        assert_eq!(state.curve_last_slope_change_ms, None);
        assert_eq!(
            state.curve_last_slope_eval_date.as_deref(),
            Some("2026-01-15")
        );

        let repeated = evaluate(&snapshot, &mut state, now, Some(19.0), Some(true));
        assert!(!repeated.commands.iter().any(is_slope));
        assert_eq!(state.curve_last_slope_change_ms, None);
    }

    #[test]
    fn flow_and_advice_use_c5_48_and_required_attributes() {
        let now = paris_ms("2026-01-15", "12:00:00");
        let mut snapshot = snapshot();
        snapshot.outside_temperature = valid(0.0);
        snapshot.curve_slope = valid(1.1);
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, Some(19.0), Some(true));

        let expected = 20.0 + 1.1 * (0.68 * 20.0 + 0.007 * 20.0_f64.powi(2)) + 4.0;
        let actual = match decision.recommended_flow {
            Some(value) => value,
            None => panic!("expected a recommended flow"),
        };
        assert!((actual - expected).abs() < 1e-9);
        assert_eq!(
            sensor(&decision, "sensor.regime_loi_d_eau").value,
            "Plancher C5:48 (Shift +4)"
        );
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_depart_recommande_loi_d_eau").value,
            "42.0"
        );
        let advice = sensor(&decision, "sensor.vitrocrossal_conseil_loi_d_eau");
        assert!(advice.attributes.contains_key("recommandation_action"));
        assert!(advice.attributes.contains_key("zone_climatique"));
    }

    #[test]
    fn missing_readings_are_unavailable_and_never_written() {
        let now = paris_ms("2026-01-15", "20:30:00");
        let mut snapshot = snapshot();
        snapshot.curve_shift = SensorReading::Unknown;
        snapshot.curve_slope = SensorReading::NullAttribute;
        snapshot.outside_temperature = SensorReading::Unavailable;
        snapshot.salon_temperature = SensorReading::Unknown;
        snapshot.dhw_charging = SensorReading::Unknown;
        snapshot.curve_autotuning_enabled = SensorReading::Unknown;
        let mut state = EngineState::default();

        let decision = evaluate(&snapshot, &mut state, now, None, None);

        assert_eq!(decision.recommended_flow, None);
        assert!(decision.commands.is_empty());
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_depart_recommande_loi_d_eau").value,
            "unavailable"
        );
        assert_eq!(
            sensor(&decision, "sensor.vitrocrossal_conseil_loi_d_eau").value,
            "unavailable"
        );
        assert_eq!(state.curve_last_shift_change_ms, None);
        assert_eq!(state.curve_last_slope_change_ms, None);
    }

    #[test]
    fn lot2_dhw_pause_defers_slope_date_until_later_window() {
        let mut snapshot = snapshot();
        snapshot.outside_temperature = valid(-2.0);
        snapshot.salon_temperature = valid(18.0);
        snapshot.dhw_charging = valid(true);
        let mut state = EngineState::default();

        let paused = evaluate(
            &snapshot,
            &mut state,
            paris_ms("2026-01-15", "20:30:00"),
            Some(19.0),
            Some(true),
        );
        assert!(!paused.commands.iter().any(is_slope));
        assert_eq!(state.curve_last_slope_eval_date, None);

        snapshot.dhw_charging = valid(false);
        let resumed = evaluate(
            &snapshot,
            &mut state,
            paris_ms("2026-01-15", "20:35:00"),
            Some(19.0),
            Some(true),
        );
        assert!(resumed.commands.iter().any(is_slope));
        assert_eq!(
            state.curve_last_slope_eval_date.as_deref(),
            Some("2026-01-15")
        );
    }

    #[test]
    fn lot2_slope_window_includes_20_45_but_not_20_46() {
        for (time, expected) in [("20:45:00", true), ("20:46:00", false)] {
            let mut snapshot = snapshot();
            snapshot.outside_temperature = valid(-2.0);
            snapshot.salon_temperature = valid(18.0);
            let mut state = EngineState::default();

            let decision = evaluate(
                &snapshot,
                &mut state,
                paris_ms("2026-01-15", time),
                Some(19.0),
                Some(true),
            );

            assert_eq!(decision.commands.iter().any(is_slope), expected, "{time}");
            assert_eq!(
                state.curve_last_slope_eval_date.is_some(),
                expected,
                "{time}"
            );
        }
    }

    // ---- Lot 2 mutation triage: targeted tests for survived mutants ----

    fn slope_value(decision: &CurveDecision) -> Option<f64> {
        decision
            .commands
            .iter()
            .find_map(|command| match &command.action {
                CommandAction::SetCurveSlope(value) => Some(*value),
                _ => None,
            })
    }

    fn attr<'a>(sensor: &'a SensorValue, key: &str) -> Option<&'a str> {
        sensor.attributes.get(key).and_then(|value| value.as_str())
    }

    fn advice(decision: &CurveDecision) -> &SensorValue {
        sensor(decision, "sensor.vitrocrossal_conseil_loi_d_eau")
    }

    fn status(decision: &CurveDecision) -> &SensorValue {
        sensor(decision, "sensor.statut_chauffage_global")
    }

    #[test]
    fn lot2_cold_outside_const_pins_minus_one() {
        // Slope gate: outside == 0.0 is warmer than COLD_OUTSIDE_C (-1.0), so
        // no slope step may be proposed even with every other condition met.
        let mut snap = snapshot();
        snap.outside_temperature = valid(0.0);
        snap.salon_temperature = valid(18.0);
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms("2026-01-15", "20:30:00"),
            Some(19.0),
            Some(true),
        );
        assert!(!decision.commands.iter().any(is_slope));
        assert_eq!(state.curve_last_slope_eval_date, None);

        // Advice action: outside == 0.5 is above COLD_OUTSIDE_C, so the
        // "check the slope" recommendation must not fire.
        let mut snap = snapshot();
        snap.outside_temperature = valid(0.5);
        snap.salon_temperature = valid(17.0);
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms("2026-01-15", "12:00:00"),
            Some(19.0),
            Some(true),
        );
        assert!(advice(&decision).value.contains("Réglage optimal"));
        assert!(attr(advice(&decision), "recommandation_action")
            .expect("action attribute")
            .contains("Aucun changement requis"));
    }

    #[test]
    fn lot2_non_finite_salon_target_makes_status_unavailable() {
        // finite_value must reject NaN: the status sensor falls back to
        // "unavailable" instead of comparing the salon temperature against NaN.
        let snap = snapshot();
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms("2026-01-15", "12:00:00"),
            Some(f64::NAN),
            Some(true),
        );
        assert_eq!(status(&decision).value, "unavailable");
    }

    #[test]
    fn lot2_desired_shift_none_when_autotuning_disabled() {
        for enabled in [valid(false), SensorReading::Unknown] {
            let mut snap = snapshot();
            snap.curve_autotuning_enabled = enabled;
            snap.curve_shift = valid(2.0);
            let mut state = EngineState::default();
            let decision = evaluate(
                &snap,
                &mut state,
                paris_ms("2026-01-15", "12:00:00"),
                Some(19.0),
                Some(true),
            );
            assert_eq!(decision.desired_shift, None);
            assert!(!decision.commands.iter().any(is_shift));
        }
    }

    #[test]
    fn lot2_slope_proposal_gates() {
        let now = paris_ms("2026-01-15", "20:30:00");
        // (a) nobody home: no slope step.
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(18.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert!(!decision.commands.iter().any(is_slope), "away");
        // (b) outside too warm: no slope step.
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert!(!decision.commands.iter().any(is_slope), "warm");
        // (c) heating inactive: no slope step.
        let mut snap = snapshot();
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(18.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(false));
        assert!(!decision.commands.iter().any(is_slope), "inactive");
        // (d) outside exactly at COLD_OUTSIDE_C (-1.0): the gate is strict,
        // so the step is proposed.
        let mut snap = snapshot();
        snap.outside_temperature = valid(-1.0);
        snap.salon_temperature = valid(18.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        let value = slope_value(&decision).expect("slope step at -1.0 outside");
        assert!((value - 1.3).abs() < 1e-9, "boundary outside");
        // (e) salon target exactly at MIN_SALON_TARGET_C (18.5): strict gate.
        let mut snap = snapshot();
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(17.5);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(18.5), Some(true));
        let value = slope_value(&decision).expect("slope step at 18.5 target");
        assert!((value - 1.3).abs() < 1e-9, "boundary target");
    }

    #[test]
    fn lot2_error_gates_and_decrease_step() {
        let now = paris_ms("2026-01-15", "20:30:00");
        // (a) |error| == 0.5 < MIN_SALON_ERROR_C: no slope step.
        let mut snap = snapshot();
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(18.5);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert!(!decision.commands.iter().any(is_slope), "small error");
        // (b) negative error: one decrease step 1.2 -> 1.1.
        let mut snap = snapshot();
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(20.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        let value = slope_value(&decision).expect("decrease step");
        assert!((value - 1.1).abs() < 1e-9, "decrease value");
        // (c) non-finite error (overflow to +inf): no slope step.
        let mut snap = snapshot();
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(-1e308);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(1e308), Some(true));
        assert!(!decision.commands.iter().any(is_slope), "infinite error");
    }

    #[test]
    fn lot2_slope_clamp_boundaries_emit_no_command() {
        let now = paris_ms("2026-01-15", "20:30:00");
        // (a) already at SLOPE_MAX with positive error: the clamped step would
        // not move, so no command is emitted.
        let mut snap = snapshot();
        snap.curve_slope = valid(1.3);
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(18.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert!(!decision.commands.iter().any(is_slope), "at max");
        // (b) already at SLOPE_MIN with negative error: no command.
        let mut snap = snapshot();
        snap.curve_slope = valid(1.1);
        snap.outside_temperature = valid(-2.0);
        snap.salon_temperature = valid(20.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert!(!decision.commands.iter().any(is_slope), "at min");
    }

    #[test]
    fn lot2_flow_formula_beyond_reference() {
        // outside == 10.0: dt == 10, the full formula applies.
        let mut snap = snapshot();
        snap.outside_temperature = valid(10.0);
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms("2026-01-15", "12:00:00"),
            Some(19.0),
            Some(true),
        );
        let dt = (20.0f64 - 10.0f64).max(0.0);
        let expected = 20.0 + 1.2 * (0.68 * dt + 0.007 * dt.powi(2)) + 4.0;
        let actual = decision.recommended_flow.expect("flow at 10C");
        assert!((actual - expected).abs() < 1e-9, "flow at 10C");

        // outside == 25.0: dt clamps to 0, flow == 20 + shift == 24.
        let mut snap = snapshot();
        snap.outside_temperature = valid(25.0);
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms("2026-01-15", "12:00:00"),
            Some(19.0),
            Some(true),
        );
        let actual = decision.recommended_flow.expect("flow at 25C");
        assert!((actual - 24.0).abs() < 1e-9, "flow at 25C");
    }

    #[test]
    fn lot2_bool_text_attributes() {
        let snap = snapshot();
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms("2026-01-15", "12:00:00"),
            Some(19.0),
            Some(true),
        );
        assert_eq!(
            attr(
                sensor(&decision, "sensor.regime_loi_d_eau"),
                "ballon_ecs_en_charge"
            ),
            Some("off")
        );
        assert_eq!(attr(status(&decision), "auto_tuning_actif"), Some("on"));

        let mut snap = snapshot();
        snap.dhw_charging = valid(true);
        let mut state = EngineState::default();
        let decision = evaluate(
            &snap,
            &mut state,
            paris_ms("2026-01-15", "12:00:00"),
            Some(19.0),
            Some(true),
        );
        assert_eq!(
            attr(
                sensor(&decision, "sensor.regime_loi_d_eau"),
                "ballon_ecs_en_charge"
            ),
            Some("on")
        );
    }

    #[test]
    fn lot2_status_value_branches() {
        let now = paris_ms("2026-01-15", "12:00:00");
        // (a) salon == target with heating active: condensation cruise.
        let snap = snapshot();
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert_eq!(status(&decision).value, "Croisière Condensation (+4)");
        // (b) salon below target: dynamic boost.
        let mut snap = snapshot();
        snap.salon_temperature = valid(18.0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert_eq!(status(&decision).value, "Relance Dynamique (+4)");
        // (c) nobody home: eco absence.
        let mut snap = snapshot();
        snap.zone_home = valid(0);
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
        assert_eq!(status(&decision).value, "Mode Absence (Éco)");
        // (d) heating inactive: sanitary standby.
        let snap = snapshot();
        let mut state = EngineState::default();
        let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(false));
        assert_eq!(status(&decision).value, "Veille Sanitaire (DHW)");
    }

    #[test]
    fn lot2_climate_zone_boundaries() {
        let now = paris_ms("2026-01-15", "12:00:00");
        for (outside, expected) in [
            (20.0, "Douceur (> 12°C)"),
            (12.0, "Douceur (> 12°C)"),
            (10.0, "Demi-saison (5°C à 12°C)"),
            (5.0, "Demi-saison (5°C à 12°C)"),
            (2.0, "Frais / Proche du gel (0°C à 5°C)"),
            (0.0, "Frais / Proche du gel (0°C à 5°C)"),
            (-2.0, "Gel (-5°C à 0°C)"),
            (-5.0, "Gel (-5°C à 0°C)"),
            (-6.0, "Grand froid (< -5°C)"),
        ] {
            let mut snap = snapshot();
            snap.outside_temperature = valid(outside);
            let mut state = EngineState::default();
            let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
            assert_eq!(
                attr(advice(&decision), "zone_climatique"),
                Some(expected),
                "outside {outside}"
            );
        }
    }

    #[test]
    fn lot2_advice_state_chain() {
        let now = paris_ms("2026-01-15", "12:00:00");
        let cases: [(f64, f64, f64, Option<bool>, &str); 9] = [
            // outside, salon, bedroom, heating_active, expected state keyword
            (0.0, 17.0, 19.0, Some(true), "Recommander Pente"),
            (0.0, 19.0, 15.0, Some(true), "Recommander Pente"),
            (0.0, 18.2, 19.0, Some(true), "Réglage optimal"),
            (0.0, 19.0, 16.2, Some(true), "Réglage optimal"),
            (5.0, 17.0, 19.0, Some(true), "Réglage optimal"),
            (0.0, 19.0, 19.0, Some(true), "Réglage optimal"),
            (0.0, 17.0, 19.0, Some(false), "Réglage optimal"),
            (-3.0, 19.0, 19.0, Some(true), "Réglage optimal"),
            (-4.0, 19.0, 19.0, Some(true), "Vigilance Grand Froid"),
        ];
        for (outside, salon, bedroom, active, keyword) in cases {
            let mut snap = snapshot();
            snap.outside_temperature = valid(outside);
            snap.salon_temperature = valid(salon);
            snap.bedroom_temperature = valid(bedroom);
            let mut state = EngineState::default();
            let decision = evaluate(&snap, &mut state, now, Some(19.0), active);
            assert!(
                advice(&decision).value.contains(keyword),
                "outside {outside} salon {salon} bedroom {bedroom} active {active:?}: {}",
                advice(&decision).value
            );
        }
    }

    #[test]
    fn lot2_advice_action_chain() {
        let now = paris_ms("2026-01-15", "12:00:00");
        let cases: [(f64, f64, f64, &str); 8] = [
            // outside, salon, bedroom, expected action keyword
            (-1.0, 17.0, 19.0, "Vérifier la pente ViCare"),
            (0.0, 17.0, 19.0, "Aucun changement requis"),
            (-2.0, 19.0, 19.0, "Aucun changement requis"),
            (5.0, 17.0, 19.0, "Aucun changement requis"),
            (6.0, 17.0, 19.0, "Plancher C5:48 actif"),
            (6.0, 19.0, 19.0, "Aucun changement requis"),
            (-3.0, 19.0, 19.0, "Aucun changement requis"),
            (-4.0, 19.0, 19.0, "Grand froid détecté"),
        ];
        for (outside, salon, bedroom, keyword) in cases {
            let mut snap = snapshot();
            snap.outside_temperature = valid(outside);
            snap.salon_temperature = valid(salon);
            snap.bedroom_temperature = valid(bedroom);
            let mut state = EngineState::default();
            let decision = evaluate(&snap, &mut state, now, Some(19.0), Some(true));
            let action = attr(advice(&decision), "recommandation_action").expect("action");
            assert!(
                action.contains(keyword),
                "outside {outside} salon {salon} bedroom {bedroom}: {action}"
            );
        }
    }
}
