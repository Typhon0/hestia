//! Strict, deterministic Home Assistant JSON decoding.
//!
//! Every reader preserves HA failure modes as [`SensorReading`] variants. In
//! particular, no missing, unavailable, null, or malformed value is converted
//! into a numeric or boolean default.

use std::collections::BTreeMap;

use crate::domain::model::WorldSnapshot;
use crate::domain::types::{GazparDay, SensorReading, VicareMode};
use chrono::{DateTime, Datelike, LocalResult, NaiveDate, NaiveDateTime, TimeZone};
use chrono_tz::Europe::Paris;
use serde_json::{Map, Value};

const VICARE_CLIMATE: &str = "climate.vitrocrossal_300_cu3a_heating";
const TRV_CLIMATE: &str = "climate.thermostat1";
const GAZPAR_CARD: &str = "sensor.gazpar_card";
const BEDROOM_TREND: &str = "binary_sensor.chute_temperature_chambre";
const GAZPAR_CONVERTER_KEY: &str = "converter_factor_kwh/m3";

const BLACKLISTED_DHW_CIRCULATION_PUMP: &str =
    "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump";
const BOOST_TIMER_NOT_AN_INPUT: &str = "timer.hot_water_boost";
const SECURITY_LOCK_CANONICAL: &str = "input_boolean.securite_vanne_chambre_bloquee";
const SECURITY_LOCK_LEGACY: &str = "input_boolean.security_valve_locked";

/// Entities this daemon publishes itself over MQTT/HA. Reacting to their own
/// `state_changed` echoes would re-trigger an evaluation for every publication
/// (feedback storm), so the event path drops them unless live shadow parity
/// with the legacy YAML automations explicitly requires them.
pub const SELF_PUBLISHED_ENTITIES: [&str; 6] = [
    "sensor.vitrocrossal_bruleur_temps_ecs_jour",
    "sensor.consigne_chauffage_salon",
    "sensor.consigne_chauffage_chambre",
    "sensor.gaz_kwh_hier",
    "sensor.gaz_kwh_avant_hier",
    "sensor.gaz_kwh_j_3",
];

/// One typed Home Assistant state object.
#[derive(Debug, Clone, PartialEq)]
pub struct HaState {
    pub entity_id: String,
    pub state: String,
    pub attributes: Map<String, Value>,
}

/// Optional entity IDs that enable optional snapshot inputs.
///
/// The humidity entity IDs are deliberately NOT hardcoded in
/// [`is_input_entity`]: only the configured IDs are accepted by
/// [`is_input_entity_with_options`], so an overridden
/// `HESTIA_CHAMBRE_HUMIDITY_ENTITY` / `HESTIA_SALON_HUMIDITY_ENTITY` is never
/// silently dropped by the WS event filter or the initial state resync.
/// `weather.*` entities already pass the static whitelist by prefix.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct OptionalEntities {
    pub weather_entity: Option<String>,
    pub chambre_humidity_entity: Option<String>,
    pub salon_humidity_entity: Option<String>,
}

impl OptionalEntities {
    /// True when `entity_id` is one of the configured optional humidity
    /// inputs (the IDs that must pass the event filter dynamically).
    pub fn configures_humidity_input(&self, entity_id: &str) -> bool {
        self.chambre_humidity_entity.as_deref() == Some(entity_id)
            || self.salon_humidity_entity.as_deref() == Some(entity_id)
    }
}

/// Decode one HA state, rejecting missing or wrongly typed required fields.
pub fn decode_state(value: &Value) -> Result<HaState, String> {
    let object = value
        .as_object()
        .ok_or_else(|| "HA state must be a JSON object".to_owned())?;
    let entity_id = required_string(object, "entity_id")?;
    if entity_id.trim().is_empty() {
        return Err("HA state entity_id must not be empty".to_owned());
    }
    let state = required_string(object, "state")?;
    let attributes = match object.get("attributes") {
        Some(Value::Object(attributes)) => attributes.clone(),
        Some(_) => return Err("HA state attributes must be a JSON object".to_owned()),
        None => return Err("HA state is missing attributes".to_owned()),
    };
    Ok(HaState {
        entity_id: entity_id.to_owned(),
        state: state.to_owned(),
        attributes,
    })
}

/// Decode an HA array of states without silently dropping malformed entries.
pub fn decode_states(value: &Value) -> Result<Vec<HaState>, String> {
    let values = value
        .as_array()
        .ok_or_else(|| "HA states response must be a JSON array".to_owned())?;
    values
        .iter()
        .enumerate()
        .map(|(index, value)| {
            decode_state(value)
                .map_err(|error| format!("invalid HA state at index {index}: {error}"))
        })
        .collect()
}

fn required_string<'a>(object: &'a Map<String, Value>, key: &str) -> Result<&'a str, String> {
    match object.get(key) {
        Some(Value::String(value)) => Ok(value),
        Some(_) => Err(format!("HA state `{key}` must be a string")),
        None => Err(format!("HA state is missing `{key}`")),
    }
}

#[derive(Debug)]
enum ReadingError {
    Unavailable,
    Unknown,
    NullAttribute,
    ParseError(String),
}

fn parse_error(message: impl Into<String>) -> ReadingError {
    ReadingError::ParseError(message.into())
}

fn into_reading<T>(result: Result<T, ReadingError>) -> SensorReading<T> {
    match result {
        Ok(value) => SensorReading::Valid(value),
        Err(ReadingError::Unavailable) => SensorReading::Unavailable,
        Err(ReadingError::Unknown) => SensorReading::Unknown,
        Err(ReadingError::NullAttribute) => SensorReading::NullAttribute,
        Err(ReadingError::ParseError(message)) => SensorReading::ParseError(message),
    }
}

fn state_status(raw: &str) -> Option<ReadingError> {
    let trimmed = raw.trim();
    if trimmed.eq_ignore_ascii_case("unavailable") {
        Some(ReadingError::Unavailable)
    } else if trimmed.eq_ignore_ascii_case("unknown") {
        Some(ReadingError::Unknown)
    } else {
        None
    }
}

fn valid_state(state: Option<&HaState>) -> Result<&HaState, ReadingError> {
    let state = state.ok_or(ReadingError::Unknown)?;
    if state.state.trim().is_empty() {
        return Err(parse_error(format!(
            "entity `{}` has an empty state",
            state.entity_id
        )));
    }
    if let Some(error) = state_status(&state.state) {
        return Err(error);
    }
    Ok(state)
}

fn valid_attribute<'a>(state: Option<&'a HaState>, key: &str) -> Result<&'a Value, ReadingError> {
    let state = valid_state(state)?;
    let value = state.attributes.get(key).ok_or_else(|| {
        parse_error(format!(
            "entity `{}` is missing attribute `{key}`",
            state.entity_id
        ))
    })?;
    if value.is_null() {
        return Err(ReadingError::NullAttribute);
    }
    if let Value::String(raw) = value {
        if let Some(error) = state_status(raw) {
            return Err(error);
        }
    }
    Ok(value)
}

fn parse_number(raw: &str) -> Result<f64, ReadingError> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(parse_error("numeric value is empty"));
    }
    let value = trimmed
        .parse::<f64>()
        .map_err(|_| parse_error("invalid numeric value"))?;
    if value.is_finite() {
        Ok(value)
    } else {
        Err(parse_error("numeric value must be finite"))
    }
}

fn parse_number_value(value: &Value) -> Result<f64, ReadingError> {
    match value {
        Value::Number(number) => {
            let value = number
                .as_f64()
                .ok_or_else(|| parse_error("invalid JSON number"))?;
            if value.is_finite() {
                Ok(value)
            } else {
                Err(parse_error("numeric value must be finite"))
            }
        }
        Value::String(raw) => parse_number(raw),
        _ => Err(parse_error("expected a number or numeric string")),
    }
}

fn parse_i64(raw: &str) -> Result<i64, ReadingError> {
    raw.trim()
        .parse::<i64>()
        .map_err(|_| parse_error("invalid signed integer"))
}

fn parse_i64_value(value: &Value) -> Result<i64, ReadingError> {
    match value {
        Value::Number(number) => number
            .as_i64()
            .ok_or_else(|| parse_error("expected a signed 64-bit integer")),
        Value::String(raw) => parse_i64(raw),
        _ => Err(parse_error("expected an integer or integer string")),
    }
}

fn parse_u64(raw: &str) -> Result<u64, ReadingError> {
    raw.trim()
        .parse::<u64>()
        .map_err(|_| parse_error("invalid unsigned integer"))
}

fn parse_u64_value(value: &Value) -> Result<u64, ReadingError> {
    match value {
        Value::Number(number) => number
            .as_u64()
            .ok_or_else(|| parse_error("expected an unsigned 64-bit integer")),
        Value::String(raw) => parse_u64(raw),
        _ => Err(parse_error(
            "expected an unsigned integer or integer string",
        )),
    }
}

fn parse_boolean(raw: &str) -> Result<bool, ReadingError> {
    if raw.trim().eq_ignore_ascii_case("on") {
        Ok(true)
    } else if raw.trim().eq_ignore_ascii_case("off") {
        Ok(false)
    } else {
        Err(parse_error("expected boolean state `on` or `off`"))
    }
}

fn parse_boolean_value(value: &Value) -> Result<bool, ReadingError> {
    match value {
        Value::Bool(value) => Ok(*value),
        Value::String(raw) => parse_boolean(raw),
        _ => Err(parse_error("expected a boolean or `on`/`off` string")),
    }
}

fn parse_text(raw: &str) -> Result<String, ReadingError> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        Err(parse_error("text value is empty"))
    } else {
        Ok(trimmed.to_owned())
    }
}

fn parse_text_value(value: &Value) -> Result<String, ReadingError> {
    match value {
        Value::String(raw) => parse_text(raw),
        _ => Err(parse_error("expected a text value")),
    }
}

fn parse_vicare_mode(raw: &str) -> Result<VicareMode, ReadingError> {
    raw.parse::<VicareMode>()
        .map_err(|error| parse_error(format!("invalid Vicare mode: {error}")))
}

fn parse_vicare_mode_value(value: &Value) -> Result<VicareMode, ReadingError> {
    match value {
        Value::String(raw) => parse_vicare_mode(raw),
        _ => Err(parse_error("expected a Vicare mode string")),
    }
}

/// Read a finite floating-point state value.
pub fn read_number(state: Option<&HaState>) -> SensorReading<f64> {
    into_reading(valid_state(state).and_then(|state| parse_number(&state.state)))
}

/// Read a signed 64-bit integer without accepting fractions or truncation.
pub fn read_integer(state: Option<&HaState>) -> SensorReading<i64> {
    into_reading(valid_state(state).and_then(|state| parse_i64(&state.state)))
}

/// Read an unsigned 64-bit integer without accepting signs or fractions.
pub fn read_unsigned(state: Option<&HaState>) -> SensorReading<u64> {
    into_reading(valid_state(state).and_then(|state| parse_u64(&state.state)))
}

/// Read the HA binary representation `on`/`off` (case-insensitive).
pub fn read_boolean(state: Option<&HaState>) -> SensorReading<bool> {
    into_reading(valid_state(state).and_then(|state| parse_boolean(&state.state)))
}

/// Read non-empty text, trimming surrounding whitespace.
pub fn read_text(state: Option<&HaState>) -> SensorReading<String> {
    into_reading(valid_state(state).and_then(|state| parse_text(&state.state)))
}

/// Read a typed ViCare mode using the domain's established parser.
pub fn read_vicare_mode(state: Option<&HaState>) -> SensorReading<VicareMode> {
    into_reading(valid_state(state).and_then(|state| parse_vicare_mode(&state.state)))
}

/// Read a raw attribute while preserving entity and attribute failure modes.
pub fn read_attribute(state: Option<&HaState>, key: &str) -> SensorReading<Value> {
    into_reading(valid_attribute(state, key).cloned())
}

/// Read a finite numeric attribute.
pub fn read_number_attribute(state: Option<&HaState>, key: &str) -> SensorReading<f64> {
    into_reading(valid_attribute(state, key).and_then(parse_number_value))
}

/// Read a signed integer attribute without truncation.
pub fn read_integer_attribute(state: Option<&HaState>, key: &str) -> SensorReading<i64> {
    into_reading(valid_attribute(state, key).and_then(parse_i64_value))
}

/// Read an unsigned integer attribute without truncation.
pub fn read_unsigned_attribute(state: Option<&HaState>, key: &str) -> SensorReading<u64> {
    into_reading(valid_attribute(state, key).and_then(parse_u64_value))
}

/// Read a boolean attribute (`on`/`off` strings or a native JSON boolean).
pub fn read_boolean_attribute(state: Option<&HaState>, key: &str) -> SensorReading<bool> {
    into_reading(valid_attribute(state, key).and_then(parse_boolean_value))
}

/// Read a text attribute.
pub fn read_text_attribute(state: Option<&HaState>, key: &str) -> SensorReading<String> {
    into_reading(valid_attribute(state, key).and_then(parse_text_value))
}

/// Read a Vicare mode attribute.
pub fn read_vicare_mode_attribute(state: Option<&HaState>, key: &str) -> SensorReading<VicareMode> {
    into_reading(valid_attribute(state, key).and_then(parse_vicare_mode_value))
}

fn parse_input_datetime(raw: &str) -> Result<i64, ReadingError> {
    let raw = raw.trim();
    if let Ok(datetime) = DateTime::parse_from_rfc3339(raw) {
        return Ok(datetime.timestamp_millis());
    }

    for format in ["%Y-%m-%d %H:%M:%S%.f", "%Y-%m-%dT%H:%M:%S%.f"] {
        if let Ok(naive) = NaiveDateTime::parse_from_str(raw, format) {
            return match Paris.from_local_datetime(&naive) {
                LocalResult::Single(datetime) => Ok(datetime.timestamp_millis()),
                LocalResult::Ambiguous(_, _) => Err(parse_error(
                    "input_datetime is ambiguous in Europe/Paris; an explicit offset is required",
                )),
                LocalResult::None => Err(parse_error(
                    "input_datetime falls in a nonexistent Europe/Paris DST gap",
                )),
            };
        }
    }
    Err(parse_error(
        "invalid input_datetime; expected `YYYY-MM-DD HH:MM:SS` in Europe/Paris or RFC3339",
    ))
}

/// Read an HA `input_datetime` as absolute Unix epoch milliseconds.
///
/// HA exposes an unambiguous numeric `timestamp` attribute (Unix epoch
/// seconds) on `input_datetime` entities; it is preferred over the local
/// wall-clock string so autumn DST overlap hours resolve deterministically.
/// Naive string values are interpreted in Europe/Paris and ambiguous or
/// nonexistent local times are rejected rather than assigned an arbitrary
/// instant; the string is only parsed when the attribute is absent.
pub fn read_input_datetime(state: Option<&HaState>) -> SensorReading<i64> {
    into_reading(
        valid_state(state).and_then(|state| match state.attributes.get("timestamp") {
            None | Some(Value::Null) => parse_input_datetime(&state.state),
            Some(value) => parse_number_value(value).and_then(|seconds| {
                let millis = seconds * 1000.0;
                if millis.is_finite() {
                    Ok(millis as i64)
                } else {
                    Err(parse_error(
                        "input_datetime timestamp is outside the supported range",
                    ))
                }
            }),
        }),
    )
}

fn format_gazpar_date(date: NaiveDate) -> Result<String, ReadingError> {
    if (0..=9999).contains(&date.year()) {
        Ok(date.format("%Y-%m-%d").to_string())
    } else {
        Err(parse_error(
            "Gazpar date is outside the exact YYYY-MM-DD range",
        ))
    }
}

fn normalize_gazpar_date(raw: &str) -> Result<String, ReadingError> {
    let raw = raw.trim();
    for format in ["%Y-%m-%d", "%d/%m/%Y"] {
        if let Ok(date) = NaiveDate::parse_from_str(raw, format) {
            return format_gazpar_date(date);
        }
    }
    if let Ok(datetime) = DateTime::parse_from_rfc3339(raw) {
        return format_gazpar_date(datetime.with_timezone(&Paris).date_naive());
    }
    for format in ["%Y-%m-%d %H:%M:%S%.f", "%Y-%m-%dT%H:%M:%S%.f"] {
        if let Ok(datetime) = NaiveDateTime::parse_from_str(raw, format) {
            return format_gazpar_date(datetime.date());
        }
    }
    Err(parse_error("invalid Gazpar time_period"))
}

fn gazpar_field<'a>(
    object: &'a Map<String, Value>,
    key: &str,
    index: usize,
) -> Result<&'a Value, ReadingError> {
    object.get(key).ok_or_else(|| {
        parse_error(format!(
            "Gazpar daily[{index}] is missing required field `{key}`"
        ))
    })
}

fn gazpar_number(
    object: &Map<String, Value>,
    key: &str,
    index: usize,
) -> Result<f64, ReadingError> {
    let value = gazpar_field(object, key, index)?;
    parse_number_value(value).map_err(|_| {
        parse_error(format!(
            "Gazpar daily[{index}] field `{key}` must be a finite number"
        ))
    })
}

fn parse_gazpar_day(value: &Value, index: usize) -> Result<GazparDay, ReadingError> {
    let object = value
        .as_object()
        .ok_or_else(|| parse_error(format!("Gazpar daily[{index}] must be a JSON object")))?;
    let raw_date = gazpar_field(object, "time_period", index)?
        .as_str()
        .ok_or_else(|| parse_error(format!("Gazpar daily[{index}].time_period must be text")))?;
    let paris_date = normalize_gazpar_date(raw_date).map_err(|_| {
        parse_error(format!(
            "Gazpar daily[{index}].time_period is not a supported date"
        ))
    })?;
    let energy_kwh = gazpar_number(object, "energy_kwh", index)?;
    let volume_m3 = gazpar_number(object, "volume_m3", index)?;
    let converter_factor = match object.get(GAZPAR_CONVERTER_KEY) {
        None | Some(Value::Null) => None,
        Some(value) => Some(parse_number_value(value).map_err(|_| {
            parse_error(format!(
                "Gazpar daily[{index}] field `{GAZPAR_CONVERTER_KEY}` must be a finite number"
            ))
        })?),
    };
    Ok(GazparDay {
        paris_date,
        energy_kwh,
        volume_m3,
        converter_factor,
    })
}

fn parse_gazpar_daily(value: &Value) -> Result<Vec<GazparDay>, ReadingError> {
    let entries = value
        .as_array()
        .ok_or_else(|| parse_error("Gazpar `daily` attribute must be an array"))?;
    entries
        .iter()
        .enumerate()
        .map(|(index, entry)| parse_gazpar_day(entry, index))
        .collect()
}

fn read_gazpar_daily(state: Option<&HaState>) -> SensorReading<Vec<GazparDay>> {
    into_reading(valid_attribute(state, "daily").and_then(parse_gazpar_daily))
}

fn read_u32(state: Option<&HaState>) -> SensorReading<u32> {
    match read_unsigned(state) {
        SensorReading::Valid(value) => match u32::try_from(value) {
            Ok(value) => SensorReading::Valid(value),
            Err(_) => SensorReading::ParseError("unsigned integer exceeds u32".to_owned()),
        },
        SensorReading::Unavailable => SensorReading::Unavailable,
        SensorReading::Unknown => SensorReading::Unknown,
        SensorReading::NullAttribute => SensorReading::NullAttribute,
        SensorReading::ParseError(message) => SensorReading::ParseError(message),
    }
}

/// Snapshot lookup blacklist: the unconnected DHW circulation relay and
/// `timer.hot_water_boost` are never snapshot inputs, on any lookup path.
fn snapshot_lookup_excluded(entity_id: &str) -> bool {
    entity_id == BLACKLISTED_DHW_CIRCULATION_PUMP || entity_id == BOOST_TIMER_NOT_AN_INPUT
}

fn read_security_lock<'a>(lookup: &impl Fn(&str) -> Option<&'a HaState>) -> SensorReading<bool> {
    let canonical = lookup(SECURITY_LOCK_CANONICAL);
    if canonical.is_some() {
        read_boolean(canonical)
    } else {
        read_boolean(lookup(SECURITY_LOCK_LEGACY))
    }
}

/// Exact whitelist of Home Assistant entities consumed by
/// [`snapshot_from_states`]. Self-published `hestia_*` / `hestia_shadow_*`
/// entities, the unconnected DHW circulation relay, `timer.hot_water_boost`,
/// and unrelated HA domains are excluded to prevent feedback storms and
/// broadcast lag on busy instances.
///
/// `sun.sun` and the `weather.*` domain are accepted as read-only inputs for
/// the thermal model: weather entities are low-volume and can never be
/// self-published by the daemon, so no feedback loop is possible. The
/// decoder only reads the single entity configured via
/// `HESTIA_WEATHER_ENTITY`; other weather entities are ignored at lookup.
pub fn is_input_entity(entity_id: &str) -> bool {
    if entity_id == BLACKLISTED_DHW_CIRCULATION_PUMP
        || entity_id == BOOST_TIMER_NOT_AN_INPUT
        || entity_id.starts_with("sensor.hestia_")
        || entity_id.starts_with("binary_sensor.hestia_")
    {
        return false;
    }
    if entity_id == "sun.sun" || entity_id.starts_with("weather.") {
        return true;
    }
    matches!(
        entity_id,
        VICARE_CLIMATE
            | TRV_CLIMATE
            | GAZPAR_CARD
            | BEDROOM_TREND
            | SECURITY_LOCK_CANONICAL
            | SECURITY_LOCK_LEGACY
            | "number.vitrocrossal_300_cu3a_dhw_temperature"
            | "number.vitrocrossal_300_cu3a_normal_temperature"
            | "number.vitrocrossal_300_cu3a_heating_curve_shift"
            | "number.vitrocrossal_300_cu3a_heating_curve_slope"
            | "sensor.vitrocrossal_300_cu3a_outside_temperature"
            | "sensor.vitrocrossal_300_cu3a_supply_temperature"
            | "sensor.vitrocrossal_300_cu3a_boiler_temperature"
            | "sensor.vitrocrossal_300_cu3a_burner_modulation"
            | "sensor.vitrocrossal_300_cu3a_dhw_storage_temperature"
            | "binary_sensor.vitrocrossal_300_cu3a_burner"
            | "binary_sensor.vitrocrossal_300_cu3a_dhw_charging"
            | "binary_sensor.vitrocrossal_300_cu3a_circulation_pump"
            | "binary_sensor.vitrocrossal_300_cu3a_frost_protection"
            | "sensor.thermo_1_temperature"
            | "sensor.thermo_2_temperature"
            | "sensor.thermo_1_battery"
            | "sensor.thermo_2_battery"
            | "sensor.thermostat1_voltage"
            | "sensor.thermostat1_battery"
            | "binary_sensor.thermostat1_calibrated"
            | "binary_sensor.thermostat1_valve_alarm"
            | "select.thermostat1_sensor"
            | "number.thermostat1_external_temperature_input"
            | "switch.thermostat1_window_detection"
            | "zone.home"
            | "schedule.schedule_chauffage_salon"
            | "schedule.schedule_chauffage_chambre"
            | "input_boolean.chauffage_mode_absence_forcee"
            | "input_boolean.ecs_coupure_weekend_absent"
            | "input_boolean.heating_curve_autotuning_enabled"
            | "input_boolean.hestia_degraded_mode"
            | "input_boolean.hestia_watchdog_active"
            | "input_boolean.ecs_rattrapage_legionelle"
            | "input_boolean.ecs_rattrapage_matinal_requis"
            | "input_datetime.chauffage_retour_prevu"
            | "input_datetime.house_empty_since"
            | "input_datetime.vicare_last_mode_change"
            | "input_datetime.thermostat1_last_set"
            | "input_datetime.heating_curve_last_shift_change"
            | "input_datetime.heating_curve_last_slope_change"
            | "input_number.heating_chambre_sleep"
            | "input_number.heating_chambre_eco"
            | "input_number.heating_chambre_away"
            | "input_number.heating_salon_day"
            | "input_number.heating_salon_evening"
            | "input_number.heating_salon_night"
            | "input_number.heating_salon_away"
            | "input_number.heating_salon_away_short"
            | "input_number.gaz_price_kwh"
            | "input_number.dju_base_temperature"
            | "input_number.gaz_converter_factor_kwh_m3"
            | "sensor.gazpar_temperature"
            | "sensor.gaz_kwh_jour"
            | "sensor.gaz_kwh_hier"
            | "sensor.gaz_kwh_avant_hier"
            | "sensor.gaz_kwh_j_3"
            | "sensor.gaz_kwh_mois"
            | "sensor.gaz_kwh_annee"
            | "sensor.vitrocrossal_bruleur_temps_ecs_jour"
            | "sensor.consigne_chauffage_salon"
            | "sensor.consigne_chauffage_chambre"
    )
}

/// Mode-aware variant of [`is_input_entity`] for the WS event path.
///
/// When `publish_shadow_prefix` is `true` the daemon deliberately mirrors its
/// own publications for live shadow parity with the legacy YAML automations,
/// so this behaves exactly like [`is_input_entity`]. When it is `false` the
/// six [`SELF_PUBLISHED_ENTITIES`] are excluded: their `state_changed` events
/// are only the daemon's own MQTT echo, and reacting to them would close an
/// evaluation feedback loop. Snapshot decoding is unaffected either way —
/// [`snapshot_from_states`] still reads these entities from full state dumps.
pub fn is_input_entity_for_mode(entity_id: &str, publish_shadow_prefix: bool) -> bool {
    is_input_entity_for_mode_with_options(
        entity_id,
        publish_shadow_prefix,
        &OptionalEntities::default(),
    )
}

/// [`is_input_entity_for_mode`] additionally accepting the configured
/// optional entities (dynamic humidity inputs).
pub fn is_input_entity_for_mode_with_options(
    entity_id: &str,
    publish_shadow_prefix: bool,
    options: &OptionalEntities,
) -> bool {
    if !publish_shadow_prefix && SELF_PUBLISHED_ENTITIES.contains(&entity_id) {
        return false;
    }
    is_input_entity_with_options(entity_id, options)
}

/// [`is_input_entity`] additionally accepting the configured optional
/// humidity entity IDs. The static whitelist itself never contains them.
pub fn is_input_entity_with_options(entity_id: &str, options: &OptionalEntities) -> bool {
    is_input_entity(entity_id) || options.configures_humidity_input(entity_id)
}

/// Build a complete typed snapshot from HA states.
///
/// The unconnected DHW circulation relay and `timer.hot_water_boost` are
/// explicitly excluded from lookup. The heating circulation pump remains a
/// separate, valid input. Every `WorldSnapshot` field is assigned explicitly.
pub fn snapshot_from_states(states: &[HaState]) -> WorldSnapshot {
    snapshot_from_states_with_options(states, &OptionalEntities::default())
}

/// [`snapshot_from_states`] with the configured weather entity id: its state
/// becomes `weather_condition` and its `cloud_coverage` attribute becomes
/// `weather_cloud_coverage`. `sun.sun` is always read when present.
pub fn snapshot_from_states_with_weather(
    states: &[HaState],
    weather_entity: Option<&str>,
) -> WorldSnapshot {
    snapshot_from_states_with_options(
        states,
        &OptionalEntities {
            weather_entity: weather_entity.map(str::to_owned),
            ..OptionalEntities::default()
        },
    )
}

/// [`snapshot_from_states`] with every configured optional entity: the
/// weather entity plus the chambre/salon humidity entity IDs. A humidity
/// input whose entity is not configured stays `SensorReading::Unknown`.
pub fn snapshot_from_states_with_options(
    states: &[HaState],
    options: &OptionalEntities,
) -> WorldSnapshot {
    snapshot_with_lookup(
        |entity_id| {
            if snapshot_lookup_excluded(entity_id) {
                None
            } else {
                states
                    .iter()
                    .find(|state| state.entity_id.as_str() == entity_id)
            }
        },
        options,
    )
}

/// Build the identical snapshot from the daemon's `BTreeMap` state cache.
///
/// Each lookup is `O(log N)` and no `HaState` is cloned, unlike the linear
/// slice scan in [`snapshot_from_states`]. Both paths delegate to
/// [`snapshot_with_lookup`], so their output can never drift apart.
pub fn snapshot_from_state_map(states: &BTreeMap<String, HaState>) -> WorldSnapshot {
    snapshot_from_state_map_with_options(states, &OptionalEntities::default())
}

/// [`snapshot_from_state_map`] with the configured weather entity id.
pub fn snapshot_from_state_map_with_weather(
    states: &BTreeMap<String, HaState>,
    weather_entity: Option<&str>,
) -> WorldSnapshot {
    snapshot_from_state_map_with_options(
        states,
        &OptionalEntities {
            weather_entity: weather_entity.map(str::to_owned),
            ..OptionalEntities::default()
        },
    )
}

/// [`snapshot_from_state_map`] with every configured optional entity.
pub fn snapshot_from_state_map_with_options(
    states: &BTreeMap<String, HaState>,
    options: &OptionalEntities,
) -> WorldSnapshot {
    snapshot_with_lookup(
        |entity_id| {
            if snapshot_lookup_excluded(entity_id) {
                None
            } else {
                states.get(entity_id)
            }
        },
        options,
    )
}

/// Shared decoding behind [`snapshot_from_states`] and
/// [`snapshot_from_state_map`]: one lookup closure drives every field, so
/// the slice and map paths cannot drift apart.
fn snapshot_with_lookup<'a>(
    lookup: impl Fn(&str) -> Option<&'a HaState>,
    options: &OptionalEntities,
) -> WorldSnapshot {
    WorldSnapshot {
        heating_state: read_text(lookup(VICARE_CLIMATE)),
        vicare_mode: read_vicare_mode_attribute(lookup(VICARE_CLIMATE), "active_vicare_mode"),
        vicare_temperature: read_number_attribute(lookup(VICARE_CLIMATE), "temperature"),
        dhw_target: read_number(lookup("number.vitrocrossal_300_cu3a_dhw_temperature")),
        normal_temperature: read_number(lookup("number.vitrocrossal_300_cu3a_normal_temperature")),
        curve_shift: read_number(lookup("number.vitrocrossal_300_cu3a_heating_curve_shift")),
        curve_slope: read_number(lookup("number.vitrocrossal_300_cu3a_heating_curve_slope")),
        outside_temperature: read_number(lookup(
            "sensor.vitrocrossal_300_cu3a_outside_temperature",
        )),
        supply_temperature: read_number(lookup("sensor.vitrocrossal_300_cu3a_supply_temperature")),
        boiler_temperature: read_number(lookup("sensor.vitrocrossal_300_cu3a_boiler_temperature")),
        burner_modulation: read_number(lookup("sensor.vitrocrossal_300_cu3a_burner_modulation")),
        dhw_storage_temperature: read_number(lookup(
            "sensor.vitrocrossal_300_cu3a_dhw_storage_temperature",
        )),
        burner: read_boolean(lookup("binary_sensor.vitrocrossal_300_cu3a_burner")),
        dhw_charging: read_boolean(lookup("binary_sensor.vitrocrossal_300_cu3a_dhw_charging")),
        circulation_pump: read_boolean(lookup(
            "binary_sensor.vitrocrossal_300_cu3a_circulation_pump",
        )),
        frost_protection: read_boolean(lookup(
            "binary_sensor.vitrocrossal_300_cu3a_frost_protection",
        )),
        bedroom_temperature: read_number(lookup("sensor.thermo_1_temperature")),
        salon_temperature: read_number(lookup("sensor.thermo_2_temperature")),
        bedroom_humidity: match &options.chambre_humidity_entity {
            Some(entity_id) => read_number(lookup(entity_id)),
            None => SensorReading::Unknown,
        },
        salon_humidity: match &options.salon_humidity_entity {
            Some(entity_id) => read_number(lookup(entity_id)),
            None => SensorReading::Unknown,
        },
        bedroom_battery: read_number(lookup("sensor.thermo_1_battery")),
        salon_battery: read_number(lookup("sensor.thermo_2_battery")),
        trv_temperature: read_number_attribute(lookup(TRV_CLIMATE), "temperature"),
        trv_current_temperature: read_number_attribute(lookup(TRV_CLIMATE), "current_temperature"),
        trv_hvac_state: read_text(lookup(TRV_CLIMATE)),
        trv_voltage: read_number(lookup("sensor.thermostat1_voltage")),
        trv_battery: read_number(lookup("sensor.thermostat1_battery")),
        trv_calibrated: read_boolean(lookup("binary_sensor.thermostat1_calibrated")),
        trv_valve_alarm: read_boolean(lookup("binary_sensor.thermostat1_valve_alarm")),
        trv_sensor: read_text(lookup("select.thermostat1_sensor")),
        trv_external_input: read_number(lookup("number.thermostat1_external_temperature_input")),
        window_detection: read_boolean(lookup("switch.thermostat1_window_detection")),
        zone_home: read_u32(lookup("zone.home")),
        schedule_salon: read_boolean(lookup("schedule.schedule_chauffage_salon")),
        schedule_bedroom: read_boolean(lookup("schedule.schedule_chauffage_chambre")),
        absence_forced: read_boolean(lookup("input_boolean.chauffage_mode_absence_forcee")),
        ecs_weekend_absent: read_boolean(lookup("input_boolean.ecs_coupure_weekend_absent")),
        curve_autotuning_enabled: read_boolean(lookup(
            "input_boolean.heating_curve_autotuning_enabled",
        )),
        degraded_mode: read_boolean(lookup("input_boolean.hestia_degraded_mode")),
        watchdog_active: read_boolean(lookup("input_boolean.hestia_watchdog_active")),
        security_valve_locked: read_security_lock(&lookup),
        ecs_rattrapage_legionelle: read_boolean(lookup("input_boolean.ecs_rattrapage_legionelle")),
        ecs_rattrapage_matinal_requis: read_boolean(lookup(
            "input_boolean.ecs_rattrapage_matinal_requis",
        )),
        return_expected_ms: read_input_datetime(lookup("input_datetime.chauffage_retour_prevu")),
        house_empty_since_ms: read_input_datetime(lookup("input_datetime.house_empty_since")),
        vicare_last_mode_change_ms: read_input_datetime(lookup(
            "input_datetime.vicare_last_mode_change",
        )),
        trv_last_set_ms: read_input_datetime(lookup("input_datetime.thermostat1_last_set")),
        curve_last_shift_change_ms: read_input_datetime(lookup(
            "input_datetime.heating_curve_last_shift_change",
        )),
        curve_last_slope_change_ms: read_input_datetime(lookup(
            "input_datetime.heating_curve_last_slope_change",
        )),
        heating_chambre_sleep: read_number(lookup("input_number.heating_chambre_sleep")),
        heating_chambre_eco: read_number(lookup("input_number.heating_chambre_eco")),
        heating_chambre_away: read_number(lookup("input_number.heating_chambre_away")),
        heating_salon_day: read_number(lookup("input_number.heating_salon_day")),
        heating_salon_evening: read_number(lookup("input_number.heating_salon_evening")),
        heating_salon_night: read_number(lookup("input_number.heating_salon_night")),
        heating_salon_away: read_number(lookup("input_number.heating_salon_away")),
        heating_salon_away_short: read_number(lookup("input_number.heating_salon_away_short")),
        gaz_price_kwh: read_number(lookup("input_number.gaz_price_kwh")),
        dju_base_temperature: read_number(lookup("input_number.dju_base_temperature")),
        gaz_converter_factor: read_number(lookup("input_number.gaz_converter_factor_kwh_m3")),
        gazpar_daily: read_gazpar_daily(lookup(GAZPAR_CARD)),
        gazpar_temperature: read_number(lookup("sensor.gazpar_temperature")),
        gaz_kwh_jour: read_number(lookup("sensor.gaz_kwh_jour")),
        gaz_kwh_hier: read_number(lookup("sensor.gaz_kwh_hier")),
        gaz_kwh_avant_hier: read_number(lookup("sensor.gaz_kwh_avant_hier")),
        gaz_kwh_j_3: read_number(lookup("sensor.gaz_kwh_j_3")),
        gaz_kwh_mois: read_number(lookup("sensor.gaz_kwh_mois")),
        gaz_kwh_annee: read_number(lookup("sensor.gaz_kwh_annee")),
        dhw_burner_h_today: read_number(lookup("sensor.vitrocrossal_bruleur_temps_ecs_jour")),
        ha_trend_sample_count: read_unsigned_attribute(lookup(BEDROOM_TREND), "sample_count"),
        salon_target_observed: read_number(lookup("sensor.consigne_chauffage_salon")),
        bedroom_target_observed: read_number(lookup("sensor.consigne_chauffage_chambre")),
        sun_elevation_deg: read_number_attribute(lookup("sun.sun"), "elevation"),
        weather_cloud_coverage: match &options.weather_entity {
            Some(entity_id) => read_number_attribute(lookup(entity_id), "cloud_coverage"),
            None => SensorReading::Unknown,
        },
        weather_condition: match &options.weather_entity {
            Some(entity_id) => read_text(lookup(entity_id)),
            None => SensorReading::Unknown,
        },
        // Injected by the runtime from the 30-minute forecast cache; the
        // decoder never reads it from entity states.
        hourly_forecast: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::model::WorldSnapshot;
    use crate::domain::types::{GazparDay, SensorReading, VicareMode};
    use chrono::{NaiveDateTime, TimeZone};
    use chrono_tz::Europe::Paris;
    use serde_json::{json, Value};

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn state(entity_id: &str, raw_state: &str) -> HaState {
        HaState {
            entity_id: entity_id.to_owned(),
            state: raw_state.to_owned(),
            attributes: serde_json::Map::new(),
        }
    }

    fn state_with_attributes(entity_id: &str, raw_state: &str, attributes: Value) -> HaState {
        HaState {
            entity_id: entity_id.to_owned(),
            state: raw_state.to_owned(),
            attributes: attributes
                .as_object()
                .cloned()
                .expect("test attributes must be an object"),
        }
    }

    fn assert_parse_error<T: std::fmt::Debug>(reading: SensorReading<T>) {
        match reading {
            SensorReading::ParseError(message) => assert!(!message.is_empty()),
            other => panic!("expected ParseError, got {other:?}"),
        }
    }

    fn paris_epoch_ms(raw: &str) -> i64 {
        let naive = NaiveDateTime::parse_from_str(raw, "%Y-%m-%d %H:%M:%S").unwrap();
        Paris
            .from_local_datetime(&naive)
            .single()
            .unwrap()
            .timestamp_millis()
    }

    #[test]
    fn decode_state_and_states_are_strictly_typed() {
        let value = json!({
            "entity_id": "sensor.example",
            "state": "12.5",
            "attributes": {"unit_of_measurement": "°C"},
            "last_changed": "ignored"
        });
        assert_eq!(
            decode_state(&value).unwrap(),
            state_with_attributes(
                "sensor.example",
                "12.5",
                json!({"unit_of_measurement": "°C"})
            )
        );

        let states = decode_states(&json!([
            {"entity_id": "sensor.one", "state": "1", "attributes": {}},
            {"entity_id": "binary_sensor.two", "state": "on", "attributes": {}}
        ]))
        .unwrap();
        assert_eq!(
            states,
            vec![state("sensor.one", "1"), state("binary_sensor.two", "on")]
        );

        for malformed in [
            json!(null),
            json!([]),
            json!({"state": "1", "attributes": {}}),
            json!({"entity_id": 7, "state": "1", "attributes": {}}),
            json!({"entity_id": "", "state": "1", "attributes": {}}),
            json!({"entity_id": "sensor.x", "attributes": {}}),
            json!({"entity_id": "sensor.x", "state": 1, "attributes": {}}),
            json!({"entity_id": "sensor.x", "state": "1"}),
            json!({"entity_id": "sensor.x", "state": "1", "attributes": null}),
            json!({"entity_id": "sensor.x", "state": "1", "attributes": []}),
        ] {
            assert!(
                decode_state(&malformed).is_err(),
                "malformed state accepted: {malformed}"
            );
        }
        assert!(decode_states(&json!({})).is_err());
        assert!(decode_states(&json!([
            {"entity_id": "sensor.good", "state": "1", "attributes": {}},
            {"entity_id": "sensor.bad", "state": "1"}
        ]))
        .is_err());
    }

    #[test]
    fn readers_preserve_every_non_numeric_failure_mode() {
        assert_eq!(read_number(None), SensorReading::Unknown);
        assert_eq!(read_text(None), SensorReading::Unknown);
        assert_eq!(read_input_datetime(None), SensorReading::Unknown);

        let unavailable =
            state_with_attributes("sensor.unavailable", "unavailable", json!({"value": 12.0}));
        assert_eq!(read_number(Some(&unavailable)), SensorReading::Unavailable);
        assert_eq!(
            read_number_attribute(Some(&unavailable), "value"),
            SensorReading::Unavailable
        );

        let unknown = state("sensor.unknown", "unknown");
        assert_eq!(read_text(Some(&unknown)), SensorReading::Unknown);
        assert_eq!(read_boolean(Some(&unknown)), SensorReading::Unknown);

        let null_attribute =
            state_with_attributes("climate.null", "heat", json!({"temperature": null}));
        assert_eq!(
            read_number_attribute(Some(&null_attribute), "temperature"),
            SensorReading::NullAttribute
        );
        assert_eq!(
            read_attribute(Some(&null_attribute), "temperature"),
            SensorReading::NullAttribute
        );

        let missing_attribute = state_with_attributes("climate.missing", "heat", json!({}));
        assert_parse_error(read_number_attribute(
            Some(&missing_attribute),
            "temperature",
        ));
        assert_parse_error(read_attribute(Some(&missing_attribute), "temperature"));
        assert_parse_error(read_number_attribute(
            Some(&state_with_attributes(
                "sensor.empty",
                "",
                json!({"value": 1}),
            )),
            "value",
        ));

        for malformed in ["not-a-number", "NaN", "inf", ""] {
            assert_parse_error(read_number(Some(&state("sensor.bad", malformed))));
        }
        assert_parse_error(read_number_attribute(
            Some(&state_with_attributes(
                "sensor.bad_attribute",
                "ok",
                json!({"value": {}}),
            )),
            "value",
        ));
        assert_eq!(
            read_text_attribute(
                Some(&state_with_attributes(
                    "sensor.unknown_attribute",
                    "ok",
                    json!({"value": "unknown"}),
                )),
                "value"
            ),
            SensorReading::Unknown
        );
    }

    #[test]
    fn number_integer_boolean_text_mode_and_attribute_readers_are_strict() {
        assert_eq!(
            read_number(Some(&state("sensor.n", " -12.5 "))),
            valid(-12.5)
        );
        assert_eq!(read_integer(Some(&state("sensor.i", "-2"))), valid(-2));
        assert_eq!(read_unsigned(Some(&state("sensor.u", "3"))), valid(3));
        assert_parse_error(read_integer(Some(&state("sensor.i", "3.0"))));
        assert_parse_error(read_integer(Some(&state("sensor.i", "3.5"))));
        assert_parse_error(read_unsigned(Some(&state("sensor.u", "-1"))));

        assert_eq!(
            read_boolean(Some(&state("binary_sensor.a", "on"))),
            valid(true)
        );
        assert_eq!(
            read_boolean(Some(&state("binary_sensor.b", " OFF "))),
            valid(false)
        );
        for malformed in ["true", "false", "1", "0", "yes", ""] {
            assert_parse_error(read_boolean(Some(&state("binary_sensor.bad", malformed))));
        }

        assert_eq!(
            read_text(Some(&state("climate.a", " heat "))),
            valid("heat".to_owned())
        );
        assert_eq!(
            read_vicare_mode(Some(&state("climate.a", "dhwAndHeating"))),
            valid(VicareMode::DhwAndHeating)
        );
        assert_parse_error(read_vicare_mode(Some(&state("climate.a", "automatic"))));

        let attributes = state_with_attributes(
            "climate.attributes",
            "heat",
            json!({
                "temperature": "20.5",
                "signed": -4,
                "count": 4,
                "enabled": false,
                "selection": "external",
                "active_vicare_mode": "forcedReduced"
            }),
        );
        assert_eq!(
            read_number_attribute(Some(&attributes), "temperature"),
            valid(20.5)
        );
        assert_eq!(
            read_integer_attribute(Some(&attributes), "signed"),
            valid(-4)
        );
        assert_eq!(
            read_unsigned_attribute(Some(&attributes), "count"),
            valid(4)
        );
        assert_eq!(
            read_boolean_attribute(Some(&attributes), "enabled"),
            valid(false)
        );
        assert_eq!(
            read_text_attribute(Some(&attributes), "selection"),
            valid("external".to_owned())
        );
        assert_eq!(
            read_vicare_mode_attribute(Some(&attributes), "active_vicare_mode"),
            valid(VicareMode::ForcedReduced)
        );
        assert_eq!(
            read_attribute(Some(&attributes), "selection"),
            valid(json!("external"))
        );
    }

    #[test]
    fn input_datetime_uses_paris_time_and_rejects_ambiguous_values() {
        assert_eq!(
            read_input_datetime(Some(&state("input_datetime.test", "2026-01-15 12:34:56"))),
            valid(1_768_476_896_000)
        );
        assert_eq!(
            read_input_datetime(Some(&state("input_datetime.test", "2026-01-15T12:34:56"))),
            valid(1_768_476_896_000)
        );
        assert_eq!(
            read_input_datetime(Some(&state(
                "input_datetime.test",
                "2026-07-01T12:00:00+02:00"
            ))),
            valid(1_782_900_000_000)
        );

        for malformed in [
            "2026-01-15",
            "12:34:56",
            "not-a-date",
            "2026-02-30 12:00:00",
            "2026-03-29 02:30:00",
            "2026-10-25 02:30:00",
        ] {
            assert_parse_error(read_input_datetime(Some(&state(
                "input_datetime.bad",
                malformed,
            ))));
        }
    }

    fn snapshot_with_gazpar_daily(daily: Value) -> WorldSnapshot {
        snapshot_from_states(&[state_with_attributes(
            "sensor.gazpar_card",
            "ok",
            json!({"daily": daily}),
        )])
    }

    #[test]
    fn gazpar_daily_normalizes_exact_dates_and_rejects_malformed_entries() {
        let snapshot = snapshot_with_gazpar_daily(json!([
            {
                "time_period": "14/01/2026",
                "energy_kwh": "50.5",
                "volume_m3": 4.5,
                "converter_factor_kwh/m3": "10.95"
            },
            {
                "time_period": "2026-01-13",
                "energy_kwh": 40,
                "volume_m3": "4.0",
                "converter_factor_kwh/m3": null
            },
            {
                "time_period": "2026-01-12T23:30:00+00:00",
                "energy_kwh": 30,
                "volume_m3": 3
            }
        ]));
        assert_eq!(
            snapshot.gazpar_daily,
            valid(vec![
                GazparDay {
                    paris_date: "2026-01-14".to_owned(),
                    energy_kwh: 50.5,
                    volume_m3: 4.5,
                    converter_factor: Some(10.95),
                },
                GazparDay {
                    paris_date: "2026-01-13".to_owned(),
                    energy_kwh: 40.0,
                    volume_m3: 4.0,
                    converter_factor: None,
                },
                GazparDay {
                    paris_date: "2026-01-13".to_owned(),
                    energy_kwh: 30.0,
                    volume_m3: 3.0,
                    converter_factor: None,
                },
            ])
        );

        let null_daily = snapshot_from_states(&[state_with_attributes(
            "sensor.gazpar_card",
            "ok",
            json!({"daily": null}),
        )]);
        assert_eq!(null_daily.gazpar_daily, SensorReading::NullAttribute);

        for malformed in [
            json!({}),
            json!([{"time_period": "2026-01-14", "energy_kwh": 1}]),
            json!([{"time_period": "01-14-2026", "energy_kwh": 1, "volume_m3": 1}]),
            json!([{"time_period": "2026-01-14", "energy_kwh": "bad", "volume_m3": 1}]),
            json!([{"time_period": "2026-01-14", "energy_kwh": "NaN", "volume_m3": 1}]),
            json!([{
                "time_period": "2026-01-14",
                "energy_kwh": 1,
                "volume_m3": 1,
                "converter_factor_kwh/m3": "bad"
            }]),
        ] {
            assert_parse_error(snapshot_with_gazpar_daily(malformed).gazpar_daily);
        }
    }

    #[test]
    fn input_entity_whitelist_accepts_only_typed_inputs() {
        for entity_id in [
            "sensor.thermo_1_temperature",
            "binary_sensor.vitrocrossal_300_cu3a_burner",
            "climate.vitrocrossal_300_cu3a_heating",
            "sensor.gaz_kwh_hier",
            "sensor.gaz_kwh_avant_hier",
            "sensor.gaz_kwh_j_3",
        ] {
            assert!(is_input_entity(entity_id), "missing input {entity_id}");
        }
        for entity_id in [
            "sensor.hestia_shadow_gaz_dju_jour",
            "sensor.hestia_mode",
            "binary_sensor.hestia_ecs_boost_active",
            "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump",
            "timer.hot_water_boost",
            "light.salon",
        ] {
            assert!(!is_input_entity(entity_id), "unexpected input {entity_id}");
        }
    }

    #[test]
    fn lot_b_input_entity_for_mode_drops_self_published_echoes_unless_shadow_parity() {
        // Without shadow parity the six self-published entities are dropped
        // from the event path, eliminating the HA state_changed echo loop.
        for entity_id in SELF_PUBLISHED_ENTITIES {
            assert!(
                is_input_entity(entity_id),
                "snapshot whitelist must keep {entity_id}"
            );
            assert!(
                !is_input_entity_for_mode(entity_id, false),
                "echo loop still open for {entity_id}"
            );
            assert!(
                is_input_entity_for_mode(entity_id, true),
                "live shadow parity lost for {entity_id}"
            );
        }
        // Every other input is unaffected by the mode flag.
        for entity_id in [
            "sensor.thermo_1_temperature",
            "climate.vitrocrossal_300_cu3a_heating",
            "input_boolean.securite_vanne_chambre_bloquee",
            "sensor.gaz_kwh_jour",
        ] {
            assert!(is_input_entity_for_mode(entity_id, false));
            assert!(is_input_entity_for_mode(entity_id, true));
        }
        for entity_id in ["sensor.hestia_mode", "light.salon", "timer.hot_water_boost"] {
            assert!(!is_input_entity_for_mode(entity_id, false));
            assert!(!is_input_entity_for_mode(entity_id, true));
        }
    }

    #[test]
    fn lot_b_input_datetime_prefers_numeric_timestamp_on_ambiguous_dst_hour() {
        // 2026-10-25 02:30:00 Europe/Paris is ambiguous (autumn DST overlap):
        // the naive string is rejected, but HA's numeric `timestamp` attribute
        // (Unix epoch seconds) resolves it unambiguously.
        let naive_ambiguous =
            NaiveDateTime::parse_from_str("2026-10-25 02:30:00", "%Y-%m-%d %H:%M:%S").unwrap();
        let (first, second) = match Paris.from_local_datetime(&naive_ambiguous) {
            LocalResult::Ambiguous(first, second) => (first, second),
            other => panic!("expected ambiguous local time, got {other:?}"),
        };
        for occurrence in [first, second] {
            let epoch_s = occurrence.timestamp();
            let with_timestamp = state_with_attributes(
                "input_datetime.test",
                "2026-10-25 02:30:00",
                json!({"timestamp": epoch_s}),
            );
            assert_eq!(
                read_input_datetime(Some(&with_timestamp)),
                valid(epoch_s * 1000),
                "numeric timestamp attribute must win over the ambiguous string"
            );
            // Float JSON numbers are accepted too.
            let with_float = state_with_attributes(
                "input_datetime.test",
                "2026-10-25 02:30:00",
                json!({"timestamp": epoch_s as f64}),
            );
            assert_eq!(
                read_input_datetime(Some(&with_float)),
                valid(epoch_s * 1000)
            );
        }

        // Without the attribute the ambiguous string is still rejected.
        assert_parse_error(read_input_datetime(Some(&state(
            "input_datetime.test",
            "2026-10-25 02:30:00",
        ))));
        // A null attribute falls back to the string as well.
        let null_timestamp = state_with_attributes(
            "input_datetime.test",
            "2026-01-15 12:34:56",
            json!({"timestamp": null}),
        );
        assert_eq!(
            read_input_datetime(Some(&null_timestamp)),
            valid(1_768_476_896_000)
        );
        // A present but malformed attribute is a strict parse error, never a
        // silent fallback to the wall-clock string.
        let malformed = state_with_attributes(
            "input_datetime.test",
            "2026-01-15 12:34:56",
            json!({"timestamp": "not-a-number"}),
        );
        assert_parse_error(read_input_datetime(Some(&malformed)));
        // Unambiguous strings keep working when the attribute is absent.
        assert_eq!(
            read_input_datetime(Some(&state("input_datetime.test", "2026-01-15 12:34:56"))),
            valid(1_768_476_896_000)
        );
    }

    #[test]
    fn snapshot_blacklists_dhw_circulation_relay_and_boost_timer() {
        let blacklisted = state(
            "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump",
            "on",
        );
        let timer = state("timer.hot_water_boost", "active");
        assert_eq!(
            snapshot_from_states(&[blacklisted.clone(), timer.clone()]),
            WorldSnapshot::default()
        );

        let snapshot = snapshot_from_states(&[
            blacklisted,
            timer,
            state(
                "binary_sensor.vitrocrossal_300_cu3a_circulation_pump",
                "off",
            ),
            state("binary_sensor.vitrocrossal_300_cu3a_dhw_charging", "off"),
            state("number.vitrocrossal_300_cu3a_dhw_temperature", "50"),
        ]);
        assert_eq!(snapshot.circulation_pump, valid(false));
        assert_eq!(snapshot.dhw_charging, valid(false));
        assert_eq!(snapshot.dhw_target, valid(50.0));
    }

    #[test]
    fn snapshot_ignores_own_burner_start_echo() {
        let echo = state("sensor.vitrocrossal_allumages_derniere_heure", "99");
        assert_eq!(
            snapshot_from_states(&[echo]),
            WorldSnapshot::default(),
            "telemetry internals, not a retained MQTT/HA echo, own this metric"
        );
    }

    #[test]
    fn french_security_lock_is_canonical_and_english_is_only_a_fallback() {
        let canonical_wins = snapshot_from_states(&[
            state("input_boolean.securite_vanne_chambre_bloquee", "on"),
            state("input_boolean.security_valve_locked", "off"),
        ]);
        assert_eq!(canonical_wins.security_valve_locked, valid(true));

        let english_fallback =
            snapshot_from_states(&[state("input_boolean.security_valve_locked", "on")]);
        assert_eq!(english_fallback.security_valve_locked, valid(true));

        let canonical_unavailable = snapshot_from_states(&[
            state(
                "input_boolean.securite_vanne_chambre_bloquee",
                "unavailable",
            ),
            state("input_boolean.security_valve_locked", "on"),
        ]);
        assert_eq!(
            canonical_unavailable.security_valve_locked,
            SensorReading::Unavailable
        );
    }

    #[test]
    fn snapshot_reads_hestia_degraded_and_watchdog_helpers() {
        let snapshot = snapshot_from_states(&[
            state("input_boolean.hestia_degraded_mode", "on"),
            state("input_boolean.hestia_watchdog_active", "off"),
        ]);
        assert_eq!(snapshot.degraded_mode, valid(true));
        assert_eq!(snapshot.watchdog_active, valid(false));
    }

    /// Representative full HA state dump shared by the snapshot tests.
    fn full_ha_state_set() -> Vec<HaState> {
        vec![
            state_with_attributes(
                "climate.vitrocrossal_300_cu3a_heating",
                "heat",
                json!({"active_vicare_mode": "forcedNormal", "temperature": 19.5}),
            ),
            state("number.vitrocrossal_300_cu3a_dhw_temperature", "50"),
            state("number.vitrocrossal_300_cu3a_normal_temperature", "20"),
            state("number.vitrocrossal_300_cu3a_heating_curve_shift", "4"),
            state("number.vitrocrossal_300_cu3a_heating_curve_slope", "1.2"),
            state("sensor.vitrocrossal_300_cu3a_outside_temperature", "5.5"),
            state("sensor.vitrocrossal_300_cu3a_supply_temperature", "45.5"),
            state("sensor.vitrocrossal_300_cu3a_boiler_temperature", "40.5"),
            state("sensor.vitrocrossal_300_cu3a_burner_modulation", "30.5"),
            state(
                "sensor.vitrocrossal_300_cu3a_dhw_storage_temperature",
                "49.5",
            ),
            state("binary_sensor.vitrocrossal_300_cu3a_burner", "on"),
            state("binary_sensor.vitrocrossal_300_cu3a_dhw_charging", "off"),
            state("binary_sensor.vitrocrossal_300_cu3a_circulation_pump", "on"),
            state(
                "binary_sensor.vitrocrossal_300_cu3a_frost_protection",
                "off",
            ),
            state("sensor.thermo_1_temperature", "18.5"),
            state("sensor.thermo_2_temperature", "19.5"),
            state("sensor.thermo_1_battery", "91"),
            state("sensor.thermo_2_battery", "92"),
            state_with_attributes(
                "climate.thermostat1",
                "heat",
                json!({"temperature": 25, "current_temperature": "18.25"}),
            ),
            state("sensor.thermostat1_voltage", "2900"),
            state("sensor.thermostat1_battery", "88"),
            state("binary_sensor.thermostat1_calibrated", "on"),
            state("binary_sensor.thermostat1_valve_alarm", "off"),
            state("select.thermostat1_sensor", "external"),
            state("number.thermostat1_external_temperature_input", "17"),
            state("switch.thermostat1_window_detection", "off"),
            state("zone.home", "2"),
            state("schedule.schedule_chauffage_salon", "on"),
            state("schedule.schedule_chauffage_chambre", "off"),
            state("input_boolean.chauffage_mode_absence_forcee", "off"),
            state("input_boolean.ecs_coupure_weekend_absent", "on"),
            state("input_boolean.heating_curve_autotuning_enabled", "off"),
            state("input_boolean.hestia_degraded_mode", "on"),
            state("input_boolean.hestia_watchdog_active", "off"),
            state("input_boolean.securite_vanne_chambre_bloquee", "on"),
            state("input_boolean.security_valve_locked", "off"),
            state("input_boolean.ecs_rattrapage_legionelle", "on"),
            state("input_boolean.ecs_rattrapage_matinal_requis", "off"),
            state(
                "input_datetime.chauffage_retour_prevu",
                "2026-01-20 08:00:00",
            ),
            state("input_datetime.house_empty_since", "2026-01-19 07:00:00"),
            state(
                "input_datetime.vicare_last_mode_change",
                "2026-01-18 06:00:00",
            ),
            state("input_datetime.thermostat1_last_set", "2026-01-17 05:00:00"),
            state(
                "input_datetime.heating_curve_last_shift_change",
                "2026-01-16 04:00:00",
            ),
            state(
                "input_datetime.heating_curve_last_slope_change",
                "2026-01-15 03:00:00",
            ),
            state("input_number.heating_chambre_sleep", "17"),
            state("input_number.heating_chambre_eco", "16"),
            state("input_number.heating_chambre_away", "14"),
            state("input_number.heating_salon_day", "19"),
            state("input_number.heating_salon_evening", "20"),
            state("input_number.heating_salon_night", "18"),
            state("input_number.heating_salon_away", "15"),
            state("input_number.heating_salon_away_short", "17.5"),
            state("input_number.gaz_price_kwh", "0.1013"),
            state("input_number.dju_base_temperature", "18"),
            state("input_number.gaz_converter_factor_kwh_m3", "10.95"),
            state_with_attributes(
                "sensor.gazpar_card",
                "ok",
                json!({"daily": [{
                    "time_period": "14/01/2026",
                    "energy_kwh": 50.5,
                    "volume_m3": 4.5,
                    "converter_factor_kwh/m3": 10.95
                }]}),
            ),
            state("sensor.gazpar_temperature", "4.5"),
            state("sensor.gaz_kwh_jour", "10.5"),
            state("sensor.gaz_kwh_hier", "11.5"),
            state("sensor.gaz_kwh_avant_hier", "12.5"),
            state("sensor.gaz_kwh_j_3", "13.5"),
            state("sensor.gaz_kwh_mois", "200.5"),
            state("sensor.gaz_kwh_annee", "1500.5"),
            state("sensor.vitrocrossal_allumages_derniere_heure", "7"),
            state("sensor.vitrocrossal_bruleur_temps_ecs_jour", "1.25"),
            state_with_attributes(
                "binary_sensor.chute_temperature_chambre",
                "off",
                json!({"sample_count": 6}),
            ),
            state("sensor.consigne_chauffage_salon", "19.25"),
            state("sensor.consigne_chauffage_chambre", "16.75"),
            state_with_attributes("sun.sun", "above_horizon", json!({"elevation": 12.5})),
            state_with_attributes(
                "weather.forecast_maison",
                "partlycloudy",
                json!({"cloud_coverage": 40.0}),
            ),
        ]
    }

    #[test]
    fn snapshot_maps_every_world_snapshot_field() {
        let states = full_ha_state_set();

        let expected = WorldSnapshot {
            heating_state: valid("heat".to_owned()),
            vicare_mode: valid(VicareMode::ForcedNormal),
            vicare_temperature: valid(19.5),
            dhw_target: valid(50.0),
            normal_temperature: valid(20.0),
            curve_shift: valid(4.0),
            curve_slope: valid(1.2),
            outside_temperature: valid(5.5),
            supply_temperature: valid(45.5),
            boiler_temperature: valid(40.5),
            burner_modulation: valid(30.5),
            dhw_storage_temperature: valid(49.5),
            burner: valid(true),
            dhw_charging: valid(false),
            circulation_pump: valid(true),
            frost_protection: valid(false),
            bedroom_temperature: valid(18.5),
            salon_temperature: valid(19.5),
            bedroom_humidity: SensorReading::Unknown,
            salon_humidity: SensorReading::Unknown,
            bedroom_battery: valid(91.0),
            salon_battery: valid(92.0),
            trv_temperature: valid(25.0),
            trv_current_temperature: valid(18.25),
            trv_hvac_state: valid("heat".to_owned()),
            trv_voltage: valid(2900.0),
            trv_battery: valid(88.0),
            trv_calibrated: valid(true),
            trv_valve_alarm: valid(false),
            trv_sensor: valid("external".to_owned()),
            trv_external_input: valid(17.0),
            window_detection: valid(false),
            zone_home: valid(2),
            schedule_salon: valid(true),
            schedule_bedroom: valid(false),
            absence_forced: valid(false),
            ecs_weekend_absent: valid(true),
            curve_autotuning_enabled: valid(false),
            degraded_mode: valid(true),
            watchdog_active: valid(false),
            security_valve_locked: valid(true),
            ecs_rattrapage_legionelle: valid(true),
            ecs_rattrapage_matinal_requis: valid(false),
            return_expected_ms: valid(paris_epoch_ms("2026-01-20 08:00:00")),
            house_empty_since_ms: valid(paris_epoch_ms("2026-01-19 07:00:00")),
            vicare_last_mode_change_ms: valid(paris_epoch_ms("2026-01-18 06:00:00")),
            trv_last_set_ms: valid(paris_epoch_ms("2026-01-17 05:00:00")),
            curve_last_shift_change_ms: valid(paris_epoch_ms("2026-01-16 04:00:00")),
            curve_last_slope_change_ms: valid(paris_epoch_ms("2026-01-15 03:00:00")),
            heating_chambre_sleep: valid(17.0),
            heating_chambre_eco: valid(16.0),
            heating_chambre_away: valid(14.0),
            heating_salon_day: valid(19.0),
            heating_salon_evening: valid(20.0),
            heating_salon_night: valid(18.0),
            heating_salon_away: valid(15.0),
            heating_salon_away_short: valid(17.5),
            gaz_price_kwh: valid(0.1013),
            dju_base_temperature: valid(18.0),
            gaz_converter_factor: valid(10.95),
            gazpar_daily: valid(vec![GazparDay {
                paris_date: "2026-01-14".to_owned(),
                energy_kwh: 50.5,
                volume_m3: 4.5,
                converter_factor: Some(10.95),
            }]),
            gazpar_temperature: valid(4.5),
            gaz_kwh_jour: valid(10.5),
            gaz_kwh_hier: valid(11.5),
            gaz_kwh_avant_hier: valid(12.5),
            gaz_kwh_j_3: valid(13.5),
            gaz_kwh_mois: valid(200.5),
            gaz_kwh_annee: valid(1500.5),
            dhw_burner_h_today: valid(1.25),
            ha_trend_sample_count: valid(6),
            salon_target_observed: valid(19.25),
            bedroom_target_observed: valid(16.75),
            sun_elevation_deg: valid(12.5),
            weather_cloud_coverage: valid(40.0),
            weather_condition: valid("partlycloudy".to_owned()),
            hourly_forecast: Vec::new(),
        };
        assert_eq!(
            snapshot_from_states_with_weather(&states, Some("weather.forecast_maison")),
            expected
        );
        // Without a configured weather entity the weather readings stay
        // Unknown while sun.sun is still decoded.
        let unconfigured = snapshot_from_states(&states);
        assert_eq!(unconfigured.sun_elevation_deg, valid(12.5));
        assert_eq!(unconfigured.weather_cloud_coverage, SensorReading::Unknown);
        assert_eq!(unconfigured.weather_condition, SensorReading::Unknown);
    }

    #[test]
    fn snapshot_from_state_map_matches_snapshot_from_states() {
        let mut states = full_ha_state_set();
        // Blacklisted and unrelated entities must be ignored identically on
        // both lookup paths.
        states.push(state(
            "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump",
            "on",
        ));
        states.push(state("timer.hot_water_boost", "active"));
        states.push(state("light.salon", "on"));

        let map: BTreeMap<String, HaState> = states
            .iter()
            .map(|state| (state.entity_id.clone(), state.clone()))
            .collect();

        assert_eq!(
            snapshot_from_state_map(&map),
            snapshot_from_states(&states),
            "map and slice lookups must decode the same snapshot"
        );
    }

    #[test]
    fn humidity_inputs_are_decoded_only_from_the_configured_entities() {
        let states = vec![
            state("sensor.thermo_1_humidity", "61.5"),
            state("sensor.custom_rh", "55.0"),
            state("sensor.thermo_2_humidity", "not-a-number"),
        ];
        let options = OptionalEntities {
            chambre_humidity_entity: Some("sensor.custom_rh".to_owned()),
            salon_humidity_entity: Some("sensor.thermo_2_humidity".to_owned()),
            ..OptionalEntities::default()
        };

        // Slice and map paths agree.
        let from_slice = snapshot_from_states_with_options(&states, &options);
        let map: BTreeMap<String, HaState> = states
            .iter()
            .map(|state| (state.entity_id.clone(), state.clone()))
            .collect();
        let from_map = snapshot_from_state_map_with_options(&map, &options);
        assert_eq!(from_slice, from_map);

        // The overridden chambre entity wins over the default id, which is
        // NOT read (it is not the configured entity).
        assert_eq!(from_slice.bedroom_humidity, valid(55.0));
        assert_parse_error(from_slice.salon_humidity);

        // Without configuration both inputs stay Unknown, even when the
        // default-named entities exist in the state dump.
        let unconfigured = snapshot_from_states(&states);
        assert_eq!(unconfigured.bedroom_humidity, SensorReading::Unknown);
        assert_eq!(unconfigured.salon_humidity, SensorReading::Unknown);

        // A configured but absent entity reads Unknown (never an error).
        let missing = snapshot_from_states_with_options(
            &[state("sensor.other", "1")],
            &OptionalEntities {
                chambre_humidity_entity: Some("sensor.absent_rh".to_owned()),
                ..OptionalEntities::default()
            },
        );
        assert_eq!(missing.bedroom_humidity, SensorReading::Unknown);
    }

    #[test]
    fn dynamic_filter_accepts_overridden_humidity_entities_without_hardcoding() {
        // The default humidity entity ids are NOT in the static whitelist:
        // they pass only through the configured options.
        assert!(!is_input_entity("sensor.thermo_1_humidity"));
        assert!(!is_input_entity("sensor.thermo_2_humidity"));
        assert!(!is_input_entity("sensor.custom_rh"));

        let options = OptionalEntities {
            chambre_humidity_entity: Some("sensor.custom_rh".to_owned()),
            salon_humidity_entity: Some("sensor.thermo_2_humidity".to_owned()),
            ..OptionalEntities::default()
        };
        assert!(is_input_entity_with_options("sensor.custom_rh", &options));
        assert!(is_input_entity_with_options(
            "sensor.thermo_2_humidity",
            &options
        ));
        // Any other entity stays dropped.
        assert!(!is_input_entity_with_options(
            "sensor.thermo_1_humidity",
            &options
        ));
        assert!(!is_input_entity_with_options("sensor.unrelated", &options));
        assert!(!is_input_entity_with_options("light.salon", &options));
        // Static inputs are unaffected by the options.
        assert!(is_input_entity_with_options(
            "sensor.thermo_1_temperature",
            &options
        ));

        // The mode-aware variant composes the same way.
        assert!(is_input_entity_for_mode_with_options(
            "sensor.custom_rh",
            false,
            &options
        ));
        assert!(!is_input_entity_for_mode_with_options(
            "sensor.gaz_kwh_hier",
            false,
            &options
        ));
        assert!(is_input_entity_for_mode_with_options(
            "sensor.gaz_kwh_hier",
            true,
            &options
        ));

        // Default options change nothing.
        let default_options = OptionalEntities::default();
        assert!(!is_input_entity_with_options(
            "sensor.custom_rh",
            &default_options
        ));
        assert!(is_input_entity_with_options(
            "sensor.thermo_1_temperature",
            &default_options
        ));
    }
}
