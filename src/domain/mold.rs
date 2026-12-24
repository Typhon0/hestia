//! Mold risk monitoring on cold wall surfaces (DIN 4108-2 / EN ISO 13788).
//!
//! Ported from the `mold.py` logic of Smart-Heating-Control. The daemon
//! continuously estimates the temperature and relative humidity of the cold
//! spot of a stone wall (chambre, salon) from the room temperature, the room
//! relative humidity and the instantaneous outdoor temperature:
//!
//! ```text
//! T_wall   = min(T_room, T_out + f_Rsi * (T_room - T_out))
//! p_sat(T) = 6.112 * exp(17.62 * T / (243.12 + T))          (Magnus)
//! RH_wall  = clamp(RH_room * p_sat(T_room) / p_sat(T_wall), 0, 100)
//! ```
//!
//! # Invariants
//!
//! * **Alert** when `RH_wall >= 80 %` continuously for **60 min** (`MOLD_DELAY_MS`),
//!   which rejects short peaks (shower, cooking).
//! * **Clear** when `RH_wall < 75 %` (5-point hysteresis). In the band
//!   `75..80 %` an already-active alert stays active, but the 60-minute timer
//!   restarts from zero (it requires continuous `>= 80 %`).
//! * **A data gap never fabricates continuity.** When no valid reading exists
//!   yet, the clock stepped backward, or the gap since the last valid reading
//!   exceeds `MOLD_MAX_GAP_MS` (20 min), `above_since_ms` is reset: a 55-minute
//!   outage followed by a return at 80.5 % never triggers an instant alert.
//! * **An outage never masks an active alert.** `active` is left unchanged on
//!   invalid readings (a temporary Zigbee drop cannot clear a real risk).
//! * **A dead probe never reads `off`.** While no trustworthy reading exists,
//!   `binary_sensor.hestia_<room>_mold_risk` publishes HA's `None` payload
//!   (see [`HA_PAYLOAD_NONE`]) instead of a reassuring `off`.
//! * **Zero effect on regulation.** This domain emits no command; alerts are
//!   `Severity::Warning` and follow the runtime's existing shadow routing.
//! * **Backward clock steps are safe.** A step `now_ms < last_alert_ms` counts
//!   as an elapsed cooldown (an NTP correction must not silence alerts
//!   forever), and every elapsed-time computation is saturating.

use serde::{Deserialize, Serialize};

use super::model::{DomainConfig, EngineState, WorldSnapshot};
use super::types::{Alert, RoomId, SensorValue, Severity};

/// Default surface thermal resistance factor `f_Rsi` (50 cm stone walls,
/// real-world range ~0.58-0.65 vs 0.70 for recent buildings).
pub const DEFAULT_F_RSI: f64 = 0.65;
/// Surface humidity at or above which mold risk is considered (DIN 4108-2).
const MOLD_SURFACE_RH_PCT: f64 = 80.0;
/// Surface humidity below which an active risk is cleared (hysteresis).
const MOLD_CLEAR_RH_PCT: f64 = 75.0;
/// Continuous time above the threshold before the risk activates (60 min).
const MOLD_DELAY_MS: i64 = 60 * 60 * 1_000;
/// Data gap beyond which the continuity of valid readings is broken (20 min).
const MOLD_MAX_GAP_MS: i64 = 20 * 60 * 1_000;
/// Anti-spam cooldown between two mold alerts (24 h).
const MOLD_ALERT_COOLDOWN_MS: i64 = 24 * 60 * 60 * 1_000;

/// HA-safe "unknown" payload for MQTT state topics.
///
/// Numeric MQTT sensors reject a non-numeric literal such as `unknown` when
/// a unit, device class or state class is configured. Binary sensors match
/// only `payload_on` / `payload_off` and drop other values. HA's `None`
/// sentinel (`PAYLOAD_NONE`) sets either entity type to `unknown` cleanly,
/// without a validation error or a stale previous state.
const HA_PAYLOAD_NONE: &str = "None";

/// Saturation vapor pressure (hPa) at `temp_c`, Magnus formula
/// `6.112 * exp(17.62 * T / (243.12 + T))`.
///
/// Returns `None` for non-finite input, for `T <= -243.12` (singular
/// denominator), or when the result overflows to a non-finite value.
pub fn saturation_pressure_hpa(temp_c: f64) -> Option<f64> {
    if !temp_c.is_finite() || 243.12 + temp_c <= 0.0 {
        return None;
    }
    let pressure = 6.112 * (17.62 * temp_c / (243.12 + temp_c)).exp();
    pressure.is_finite().then_some(pressure)
}

/// Dew point (°C) from the room temperature and relative humidity, inverse
/// Magnus formula: `alpha = ln(RH/100) + 17.62*T/(243.12+T)`,
/// `T_dew = 243.12 * alpha / (17.62 - alpha)`.
///
/// Returns `None` for non-finite input, `RH` outside `(0, 100]`,
/// `T <= -243.12`, or a degenerate denominator (`17.62 - alpha <= 0`).
pub fn dew_point_c(temp_c: f64, room_rh_pct: f64) -> Option<f64> {
    if !temp_c.is_finite()
        || !room_rh_pct.is_finite()
        || room_rh_pct <= 0.0
        || room_rh_pct > 100.0
        || 243.12 + temp_c <= 0.0
    {
        return None;
    }
    let alpha = (room_rh_pct / 100.0).ln() + 17.62 * temp_c / (243.12 + temp_c);
    if 17.62 - alpha <= 0.0 {
        return None;
    }
    let dew_point = 243.12 * alpha / (17.62 - alpha);
    dew_point.is_finite().then_some(dew_point)
}

/// Cold-spot wall temperature (°C): `min(T_room, T_out + f_Rsi * (T_room - T_out))`.
///
/// The wall is never warmer than the room, so when `T_out >= T_room` (summer)
/// the result is exactly `T_room`. Returns `None` for non-finite input or
/// `f_rsi` outside `(0, 1]`.
pub fn surface_temperature_c(room_c: f64, outdoor_c: f64, f_rsi: f64) -> Option<f64> {
    if !room_c.is_finite() || !outdoor_c.is_finite() || !f_rsi.is_finite() {
        return None;
    }
    if f_rsi <= 0.0 || f_rsi > 1.0 {
        return None;
    }
    Some(room_c.min(outdoor_c + f_rsi * (room_c - outdoor_c)))
}

/// Surface relative humidity (%) on the cold spot, clamped to `[0, 100]`.
///
/// Returns `None` on any invalid input: non-finite values, `room_rh_pct`
/// outside `[0, 100]`, `f_rsi` outside `(0, 1]`, or a temperature at or below
/// the Magnus singularity (`-243.12 °C`).
pub fn surface_humidity_pct(
    room_c: f64,
    room_rh_pct: f64,
    outdoor_c: f64,
    f_rsi: f64,
) -> Option<f64> {
    if !room_rh_pct.is_finite() || !(0.0..=100.0).contains(&room_rh_pct) {
        return None;
    }
    let wall_c = surface_temperature_c(room_c, outdoor_c, f_rsi)?;
    let room_pressure = saturation_pressure_hpa(room_c)?;
    let wall_pressure = saturation_pressure_hpa(wall_c)?;
    let humidity = room_rh_pct * room_pressure / wall_pressure;
    // `wall_pressure` can underflow to 0.0 near the Magnus singularity:
    // `0.0 / 0.0` is NaN (rejected), a positive overflow clamps to 100 %
    // (the conservative direction for a mold risk).
    if humidity.is_nan() {
        return None;
    }
    Some(humidity.clamp(0.0, 100.0))
}

/// Persistent per-room mold state. No `f64` is stored, so persisted
/// `engine_state` JSON stays finite by construction.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RoomMoldState {
    /// Start of the current continuous `>= 80 %` stretch, if any.
    pub above_since_ms: Option<i64>,
    /// Timestamp of the last valid (finite, in-range) reading.
    pub last_valid_ts_ms: Option<i64>,
    /// Whether the mold risk alert is currently active.
    pub active: bool,
    /// Timestamp of the last emitted alert (24 h anti-spam cooldown).
    pub last_alert_ms: Option<i64>,
}

/// Persistent mold state for both monitored rooms.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MoldState {
    #[serde(default)]
    pub chambre: RoomMoldState,
    #[serde(default)]
    pub salon: RoomMoldState,
}

/// Outcome of one mold evaluation. Deliberately no `commands` field: this
/// domain never acts on the regulation.
#[derive(Debug, Default)]
pub struct MoldDecision {
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

/// One room's raw inputs for a single evaluation. Each field is `None` when
/// the corresponding HA reading is missing, invalid or non-finite.
#[derive(Debug, Clone, Copy)]
struct RoomReading {
    room_c: Option<f64>,
    room_rh_pct: Option<f64>,
    outdoor_c: Option<f64>,
}

/// Evaluates the mold risk for both configured rooms.
///
/// Pure and deterministic: only `snapshot`, `state`, `now_ms` and `config`
/// are read. A room whose humidity entity is not configured
/// (`*_humidity_configured == false`) is skipped completely: no sensor, no
/// alert, no state mutation.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    config: &DomainConfig,
) -> MoldDecision {
    let mut decision = MoldDecision::default();
    let outdoor_c = snapshot.outside_temperature.finite();
    if config.chambre_humidity_configured {
        evaluate_room(
            RoomId::Chambre,
            RoomReading {
                room_c: snapshot.bedroom_temperature.finite(),
                room_rh_pct: snapshot.bedroom_humidity.finite(),
                outdoor_c,
            },
            config.chambre_mold_f_rsi,
            &mut state.mold.chambre,
            now_ms,
            &mut decision,
        );
    }
    if config.salon_humidity_configured {
        evaluate_room(
            RoomId::Salon,
            RoomReading {
                room_c: snapshot.salon_temperature.finite(),
                room_rh_pct: snapshot.salon_humidity.finite(),
                outdoor_c,
            },
            config.salon_mold_f_rsi,
            &mut state.mold.salon,
            now_ms,
            &mut decision,
        );
    }
    decision
}

/// True when the continuity of valid readings is broken: no valid reading
/// yet, a backward clock step, or a gap longer than [`MOLD_MAX_GAP_MS`].
fn continuity_broken(room_state: &RoomMoldState, now_ms: i64) -> bool {
    match room_state.last_valid_ts_ms {
        None => true,
        Some(previous_ms) => {
            now_ms < previous_ms || now_ms.saturating_sub(previous_ms) > MOLD_MAX_GAP_MS
        }
    }
}

/// 24 h anti-spam cooldown. A backward clock step (`now_ms < last`, i.e. a
/// negative elapsed time) counts as an elapsed cooldown: an NTP correction
/// must never silence alerts forever.
fn cooldown_elapsed(last_alert_ms: Option<i64>, now_ms: i64) -> bool {
    last_alert_ms.is_none_or(|last_ms| {
        now_ms
            .checked_sub(last_ms)
            .is_none_or(|elapsed_ms| !(0..MOLD_ALERT_COOLDOWN_MS).contains(&elapsed_ms))
    })
}

/// Evaluates one room and appends its sensors (and alert, on the activation
/// edge) to `decision`.
fn evaluate_room(
    room: RoomId,
    reading: RoomReading,
    f_rsi: f64,
    room_state: &mut RoomMoldState,
    now_ms: i64,
    decision: &mut MoldDecision,
) {
    let valid = match (reading.room_c, reading.room_rh_pct, reading.outdoor_c) {
        (Some(room_c), Some(room_rh_pct), Some(outdoor_c)) => {
            surface_humidity_pct(room_c, room_rh_pct, outdoor_c, f_rsi)
                .map(|surface_rh_pct| (room_c, room_rh_pct, outdoor_c, surface_rh_pct))
        }
        _ => None,
    };

    match valid {
        None => {
            // Missing, invalid or non-finite reading. `active` is kept
            // unchanged: an outage never masks an already-active alert.
            let broken = continuity_broken(room_state, now_ms);
            if broken {
                room_state.above_since_ms = None;
            }
            decision.sensors.push(surface_sensor(
                room, room_state, now_ms, reading, f_rsi, None,
            ));
            decision.sensors.push(mold_risk_sensor(
                room,
                mold_risk_value(room_state.active, broken),
            ));
        }
        Some((room_c, room_rh_pct, outdoor_c, surface_rh_pct)) => {
            if continuity_broken(room_state, now_ms) {
                room_state.above_since_ms = None;
            }
            room_state.last_valid_ts_ms = Some(now_ms);

            if surface_rh_pct >= MOLD_SURFACE_RH_PCT {
                let since_ms = *room_state.above_since_ms.get_or_insert(now_ms);
                if !room_state.active && now_ms.saturating_sub(since_ms) >= MOLD_DELAY_MS {
                    room_state.active = true;
                    if cooldown_elapsed(room_state.last_alert_ms, now_ms) {
                        room_state.last_alert_ms = Some(now_ms);
                        decision.alerts.push(mold_alert(
                            room,
                            surface_rh_pct,
                            surface_temperature_c(room_c, outdoor_c, f_rsi),
                            room_c,
                            f_rsi,
                        ));
                    }
                }
            } else if surface_rh_pct < MOLD_CLEAR_RH_PCT {
                room_state.above_since_ms = None;
                room_state.active = false;
            } else if !room_state.active {
                // Hysteresis band [75, 80): an active alert stays active,
                // otherwise the 60-minute timer restarts from zero.
                room_state.above_since_ms = None;
            }

            decision.sensors.push(surface_sensor(
                room,
                room_state,
                now_ms,
                RoomReading {
                    room_c: Some(room_c),
                    room_rh_pct: Some(room_rh_pct),
                    outdoor_c: Some(outdoor_c),
                },
                f_rsi,
                Some(surface_rh_pct),
            ));
            decision.sensors.push(mold_risk_sensor(
                room,
                if room_state.active { "on" } else { "off" },
            ));
        }
    }
}

/// HA-safe state for `binary_sensor.hestia_<room>_mold_risk` on an invalid
/// reading: `on` while the alert is active (an outage never masks it),
/// [`HA_PAYLOAD_NONE`] when no trustworthy reading exists (never a
/// reassuring `off` on a dead probe), `off` otherwise (short drop with a
/// recently valid, inactive reading).
fn mold_risk_value(active: bool, continuity_broken: bool) -> &'static str {
    if active {
        "on"
    } else if continuity_broken {
        HA_PAYLOAD_NONE
    } else {
        "off"
    }
}

/// Builds `sensor.hestia_<room>_surface_humidity`.
///
/// The state is the surface humidity with two decimals, or HA's `None`
/// payload (HA state `unknown`) when it cannot be computed. Every numeric
/// attribute is omitted when missing or non-finite — never emitted as JSON
/// `null`/`NaN`.
fn surface_sensor(
    room: RoomId,
    room_state: &RoomMoldState,
    now_ms: i64,
    reading: RoomReading,
    f_rsi: f64,
    surface_rh_pct: Option<f64>,
) -> SensorValue {
    let value = match surface_rh_pct {
        Some(value) if value.is_finite() => format!("{value:.2}"),
        _ => HA_PAYLOAD_NONE.to_owned(),
    };
    let mut sensor = SensorValue::new(surface_humidity_entity(room), value)
        .with_attribute("risk_active", room_state.active);
    sensor = with_optional_finite(sensor, "f_rsi", Some(f_rsi));
    sensor = with_optional_finite(sensor, "room_temp_c", reading.room_c);
    sensor = with_optional_finite(sensor, "room_rh_pct", reading.room_rh_pct);
    sensor = with_optional_finite(sensor, "outdoor_c", reading.outdoor_c);
    sensor = with_optional_finite(
        sensor,
        "wall_temp_c",
        match (reading.room_c, reading.outdoor_c) {
            (Some(room_c), Some(outdoor_c)) => surface_temperature_c(room_c, outdoor_c, f_rsi),
            _ => None,
        },
    );
    sensor = with_optional_finite(
        sensor,
        "dew_point_c",
        match (reading.room_c, reading.room_rh_pct) {
            (Some(room_c), Some(room_rh_pct)) => dew_point_c(room_c, room_rh_pct),
            _ => None,
        },
    );
    if let Some(since_ms) = room_state.above_since_ms {
        if now_ms >= since_ms {
            sensor = sensor.with_attribute("above_minutes", (now_ms - since_ms) / 60_000);
        }
    }
    sensor
}

/// Insert an optional float attribute only when present and finite — never
/// emit `NaN`, `inf`, or JSON `null` for optional numeric attributes.
fn with_optional_finite(sensor: SensorValue, key: &str, value: Option<f64>) -> SensorValue {
    match value {
        Some(value) if value.is_finite() => sensor.with_attribute(key, value),
        _ => sensor,
    }
}

/// Edge alert for a newly activated risk, mirroring the repo's French
/// notification style. Renewal while already active never re-alerts; the
/// 24 h cooldown additionally rate-limits re-activations.
fn mold_alert(
    room: RoomId,
    surface_rh_pct: f64,
    wall_c: Option<f64>,
    room_c: f64,
    f_rsi: f64,
) -> Alert {
    let wall_text = wall_c.map_or_else(|| "n/a".to_owned(), |value| format!("{value:.1}"));
    Alert::new(
        format!("mold_risk_{}", room.as_str()),
        Severity::Warning,
        format!("Risque de moisissure ({})", room_label(room)),
        format!(
            "Humidité de surface {:.1} % ≥ 80 % pendant 60 min (mur {} °C, pièce {:.1} °C, f_Rsi {:.2}) : condensation possible sur le mur froid (DIN 4108-2).",
            surface_rh_pct, wall_text, room_c, f_rsi
        ),
    )
}

fn room_label(room: RoomId) -> &'static str {
    match room {
        RoomId::Chambre => "Chambre",
        RoomId::Salon => "Salon",
    }
}

fn surface_humidity_entity(room: RoomId) -> String {
    format!("sensor.hestia_{}_surface_humidity", room.as_str())
}

fn mold_risk_sensor(room: RoomId, value: &'static str) -> SensorValue {
    SensorValue::new(
        format!("binary_sensor.hestia_{}_mold_risk", room.as_str()),
        value,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::SensorReading;

    const T0: i64 = 1_700_000_000_000;
    const MIN_MS: i64 = 60_000;

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn config(chambre: bool, salon: bool) -> DomainConfig {
        DomainConfig {
            chambre_humidity_configured: chambre,
            salon_humidity_configured: salon,
            chambre_mold_f_rsi: DEFAULT_F_RSI,
            salon_mold_f_rsi: DEFAULT_F_RSI,
            ..DomainConfig::default()
        }
    }

    /// Snapshot with both rooms at `room_c` / `room_rh_pct` and the given
    /// outdoor temperature. With `room_c = 16`, `outdoor_c = 0` and
    /// `f_rsi = 0.65`: RH 65 % → surface ≈ 93.65 % (risk), RH 54 % → ≈ 77.8 %
    /// (hysteresis band), RH 40 % → ≈ 57.6 % (clear).
    fn snapshot(room_c: f64, room_rh_pct: f64, outdoor_c: f64) -> WorldSnapshot {
        WorldSnapshot {
            bedroom_temperature: valid(room_c),
            bedroom_humidity: valid(room_rh_pct),
            salon_temperature: valid(room_c),
            salon_humidity: valid(room_rh_pct),
            outside_temperature: valid(outdoor_c),
            ..WorldSnapshot::default()
        }
    }

    /// Evaluates `snap` from `from_ms` (exclusive) to `to_ms` (inclusive) in
    /// steps of at most 15 min, returning the accumulated alert count. The
    /// spacing stays below the 20-minute continuity gap so the harness itself
    /// never resets the 60-minute timer.
    fn run_series(
        state: &mut EngineState,
        snap: &WorldSnapshot,
        cfg: &DomainConfig,
        from_ms: i64,
        to_ms: i64,
    ) -> usize {
        const STEP_MS: i64 = 15 * MIN_MS;
        let mut alerts = 0;
        let mut now_ms = from_ms;
        while now_ms < to_ms {
            now_ms = (now_ms + STEP_MS).min(to_ms);
            alerts += evaluate(snap, state, now_ms, cfg).alerts.len();
        }
        alerts
    }

    fn sensor<'a>(decision: &'a MoldDecision, entity_id: &str) -> &'a SensorValue {
        decision
            .sensors
            .iter()
            .find(|sensor| sensor.entity_id == entity_id)
            .unwrap_or_else(|| panic!("missing sensor {entity_id}"))
    }

    fn attr_f64(sensor: &SensorValue, key: &str) -> Option<f64> {
        sensor.attributes.get(key).and_then(|value| value.as_f64())
    }

    fn attr_i64(sensor: &SensorValue, key: &str) -> Option<i64> {
        sensor.attributes.get(key).and_then(|value| value.as_i64())
    }

    fn attr_bool(sensor: &SensorValue, key: &str) -> Option<bool> {
        sensor.attributes.get(key).and_then(|value| value.as_bool())
    }

    fn assert_close(actual: f64, expected: f64, tolerance: f64, context: &str) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "{context}: expected {expected}, got {actual}"
        );
    }

    // --- Pure physics -------------------------------------------------------

    #[test]
    fn din_4108_2_reference_values_at_16c_65pct_0c() {
        // T_room = 16 °C, RH = 65 %, T_out = 0 °C (plan reference case).
        let dew = dew_point_c(16.0, 65.0).expect("dew point must compute");
        assert_close(dew, 9.4195, 1e-3, "T_dew");

        for (f_rsi, expected_wall, expected_rh) in [
            (0.70, 11.20, 88.8021),
            (0.65, 10.40, 93.6498),
            (0.62, 9.92, 96.7002),
        ] {
            let wall = surface_temperature_c(16.0, 0.0, f_rsi).expect("wall temp must compute");
            assert_close(wall, expected_wall, 1e-9, "T_wall");
            let rh = surface_humidity_pct(16.0, 65.0, 0.0, f_rsi).expect("RH_wall must compute");
            assert_close(rh, expected_rh, 1e-3, "RH_wall");
        }
    }

    #[test]
    fn summer_cap_never_exceeds_room_temperature() {
        // T_out > T_room: the wall is capped at the room temperature and the
        // surface humidity equals the room humidity.
        let wall = surface_temperature_c(16.0, 30.0, 0.65).expect("wall temp must compute");
        assert_close(wall, 16.0, 1e-12, "summer T_wall");
        let rh = surface_humidity_pct(16.0, 65.0, 30.0, 0.65).expect("RH_wall must compute");
        assert_close(rh, 65.0, 1e-9, "summer RH_wall");
        // Equal temperatures behave identically.
        let rh = surface_humidity_pct(16.0, 65.0, 16.0, 0.65).expect("RH_wall must compute");
        assert_close(rh, 65.0, 1e-9, "isothermal RH_wall");
    }

    #[test]
    fn invalid_inputs_return_none_without_panicking() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(saturation_pressure_hpa(bad), None);
            assert_eq!(dew_point_c(bad, 65.0), None);
            assert_eq!(dew_point_c(16.0, bad), None);
            assert_eq!(surface_temperature_c(bad, 0.0, 0.65), None);
            assert_eq!(surface_temperature_c(16.0, bad, 0.65), None);
            assert_eq!(surface_temperature_c(16.0, 0.0, bad), None);
            assert_eq!(surface_humidity_pct(bad, 65.0, 0.0, 0.65), None);
            assert_eq!(surface_humidity_pct(16.0, bad, 0.0, 0.65), None);
            assert_eq!(surface_humidity_pct(16.0, 65.0, bad, 0.65), None);
            assert_eq!(surface_humidity_pct(16.0, 65.0, 0.0, bad), None);
        }
        // Magnus singularity.
        assert_eq!(saturation_pressure_hpa(-243.12), None);
        assert_eq!(saturation_pressure_hpa(-300.0), None);
        assert_eq!(dew_point_c(-243.12, 65.0), None);
        assert_eq!(surface_humidity_pct(-243.12, 65.0, 0.0, 0.65), None);
        // A wall temperature below the singularity (extreme outdoor cold with
        // a small f_Rsi) is rejected...
        assert_eq!(surface_humidity_pct(16.0, 65.0, -300.0, 0.01), None);
        // ...while an extreme but computable cold wall clamps to 100 % (the
        // conservative direction for a mold risk), never panics.
        assert_eq!(surface_humidity_pct(16.0, 65.0, -300.0, 0.65), Some(100.0));
        // Humidity out of range.
        assert_eq!(dew_point_c(16.0, 0.0), None);
        assert_eq!(dew_point_c(16.0, -5.0), None);
        assert_eq!(dew_point_c(16.0, 100.1), None);
        assert_eq!(surface_humidity_pct(16.0, -0.1, 0.0, 0.65), None);
        assert_eq!(surface_humidity_pct(16.0, 100.1, 0.0, 0.65), None);
        // f_Rsi out of (0, 1].
        for bad_f in [0.0, -0.5, 1.0001, 2.0] {
            assert_eq!(surface_temperature_c(16.0, 0.0, bad_f), None);
            assert_eq!(surface_humidity_pct(16.0, 65.0, 0.0, bad_f), None);
        }
        // Boundaries that must stay valid.
        assert!(surface_temperature_c(16.0, 0.0, 1.0).is_some());
        assert!(surface_humidity_pct(16.0, 0.0, 0.0, 0.65).is_some());
        assert!(surface_humidity_pct(16.0, 100.0, 0.0, 0.65).is_some());
        assert!(dew_point_c(16.0, 100.0).is_some());
        // Surface humidity is clamped to [0, 100].
        let clamped = surface_humidity_pct(16.0, 100.0, -50.0, 1.0).expect("must compute");
        assert!((0.0..=100.0).contains(&clamped));
    }

    #[test]
    fn saturation_pressure_matches_magnus_reference() {
        // p_sat(0 °C) = 6.112 hPa exactly (Magnus reference point).
        let p0 = saturation_pressure_hpa(0.0).expect("must compute");
        assert_close(p0, 6.112, 1e-12, "p_sat(0)");
        // p_sat(16 °C) ≈ 18.142 hPa.
        let p16 = saturation_pressure_hpa(16.0).expect("must compute");
        assert_close(p16, 18.1423, 1e-3, "p_sat(16)");
    }

    // --- State machine ------------------------------------------------------

    #[test]
    fn activation_requires_a_full_sixty_minutes() {
        let mut state = EngineState::default();
        let snap = snapshot(16.0, 65.0, 0.0);
        let cfg = config(true, false);

        // t = 0: first valid reading at ≈ 93.65 % starts the timer.
        let decision = evaluate(&snap, &mut state, T0, &cfg);
        assert!(decision.alerts.is_empty());
        assert!(!state.mold.chambre.active);
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0));
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            "off"
        );

        // t = 59 min: still no alert (15-min spacing keeps continuity).
        let alerts = run_series(&mut state, &snap, &cfg, T0, T0 + 59 * MIN_MS);
        assert_eq!(alerts, 0, "59 min must not alert");
        assert!(!state.mold.chambre.active);

        // t = 60 min: activation edge, exactly one Warning alert.
        let decision = evaluate(&snap, &mut state, T0 + 60 * MIN_MS, &cfg);
        assert!(state.mold.chambre.active);
        assert_eq!(decision.alerts.len(), 1);
        assert_eq!(decision.alerts[0].key, "mold_risk_chambre");
        assert_eq!(decision.alerts[0].severity, Severity::Warning);
        assert_eq!(state.mold.chambre.last_alert_ms, Some(T0 + 60 * MIN_MS));
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            "on"
        );

        // t = 61 min: already active, no re-alert.
        let decision = evaluate(&snap, &mut state, T0 + 61 * MIN_MS, &cfg);
        assert!(decision.alerts.is_empty(), "active risk must not re-alert");
        assert!(state.mold.chambre.active);
    }

    #[test]
    fn gap_beyond_twenty_minutes_resets_the_timer_but_preserves_active() {
        let mut state = EngineState::default();
        let snap = snapshot(16.0, 65.0, 0.0);
        let cfg = config(true, false);

        evaluate(&snap, &mut state, T0, &cfg);
        let alerts = run_series(&mut state, &snap, &cfg, T0, T0 + 60 * MIN_MS);
        assert_eq!(alerts, 1);
        assert!(state.mold.chambre.active);

        // Probe lost for 25 min (> 20 min gap): active is preserved, the
        // binary sensor stays `on`, the surface sensor reads `unknown`.
        let mut blind = snap.clone();
        blind.bedroom_humidity = SensorReading::Unavailable;
        let decision = evaluate(&blind, &mut state, T0 + 85 * MIN_MS, &cfg);
        assert!(
            state.mold.chambre.active,
            "outage must not mask an active alert"
        );
        assert_eq!(state.mold.chambre.above_since_ms, None);
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            "on"
        );
        assert_eq!(
            sensor(&decision, "sensor.hestia_chambre_surface_humidity").value,
            HA_PAYLOAD_NONE
        );

        // Valid reading back in the hysteresis band: active stays active.
        let band = snapshot(16.0, 54.0, 0.0);
        let decision = evaluate(&band, &mut state, T0 + 86 * MIN_MS, &cfg);
        assert!(state.mold.chambre.active, "75..80 % keeps an active alert");
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            "on"
        );

        // Below 75 %: the alert clears.
        let clear = snapshot(16.0, 40.0, 0.0);
        evaluate(&clear, &mut state, T0 + 87 * MIN_MS, &cfg);
        assert!(!state.mold.chambre.active);
        assert_eq!(state.mold.chambre.above_since_ms, None);
    }

    #[test]
    fn gap_resets_an_inactive_timer_so_return_never_alerts_instantly() {
        let mut state = EngineState::default();
        let snap = snapshot(16.0, 65.0, 0.0);
        let cfg = config(true, false);

        // 30 min above the threshold, then a 25 min outage.
        evaluate(&snap, &mut state, T0, &cfg);
        run_series(&mut state, &snap, &cfg, T0, T0 + 30 * MIN_MS);
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0));
        let mut blind = snap.clone();
        blind.bedroom_temperature = SensorReading::Unknown;
        evaluate(&blind, &mut state, T0 + 55 * MIN_MS, &cfg);
        assert_eq!(
            state.mold.chambre.above_since_ms, None,
            "gap > 20 min must reset the timer"
        );

        // Return at ≈ 93.65 %: the timer restarts from zero, no instant alert.
        let decision = evaluate(&snap, &mut state, T0 + 56 * MIN_MS, &cfg);
        assert!(decision.alerts.is_empty());
        assert!(!state.mold.chambre.active);
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0 + 56 * MIN_MS));
    }

    #[test]
    fn short_drop_preserves_the_timer() {
        let mut state = EngineState::default();
        let snap = snapshot(16.0, 65.0, 0.0);
        let cfg = config(true, false);

        evaluate(&snap, &mut state, T0, &cfg);
        // 5 min outage (< 20 min): the timer survives.
        let mut blind = snap.clone();
        blind.bedroom_humidity = SensorReading::Unavailable;
        let decision = evaluate(&blind, &mut state, T0 + 5 * MIN_MS, &cfg);
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0));
        // Short drop with a recently valid inactive reading reads `off`.
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            "off"
        );
        // Back above the threshold: the 60 min are counted from T0, not from
        // the return, so the alert fires exactly at T0 + 60 min.
        evaluate(&snap, &mut state, T0 + 6 * MIN_MS, &cfg);
        let alerts = run_series(&mut state, &snap, &cfg, T0 + 6 * MIN_MS, T0 + 59 * MIN_MS);
        assert_eq!(alerts, 0, "59 min must not alert");
        let decision = evaluate(&snap, &mut state, T0 + 60 * MIN_MS, &cfg);
        assert_eq!(decision.alerts.len(), 1);
    }

    #[test]
    fn never_received_probe_publishes_ha_safe_unknown_never_off() {
        let mut state = EngineState::default();
        // No reading has ever been valid: humidity entity absent from HA.
        let snap = WorldSnapshot {
            bedroom_temperature: valid(16.0),
            outside_temperature: valid(0.0),
            ..WorldSnapshot::default()
        };
        let cfg = config(true, false);

        let decision = evaluate(&snap, &mut state, T0, &cfg);

        assert_eq!(
            sensor(&decision, "sensor.hestia_chambre_surface_humidity").value,
            HA_PAYLOAD_NONE
        );
        let binary = sensor(&decision, "binary_sensor.hestia_chambre_mold_risk");
        assert_eq!(
            binary.value, HA_PAYLOAD_NONE,
            "a dead probe must publish HA's None payload, never off"
        );
        assert_ne!(binary.value, "off");
        assert_ne!(binary.value, "unknown");
        assert!(!state.mold.chambre.active);
    }

    #[test]
    fn hysteresis_band_and_clear_thresholds() {
        let mut state = EngineState::default();
        let cfg = config(true, false);

        // Activate the alert first.
        let risk = snapshot(16.0, 65.0, 0.0);
        evaluate(&risk, &mut state, T0, &cfg);
        run_series(&mut state, &risk, &cfg, T0, T0 + 60 * MIN_MS);
        assert!(state.mold.chambre.active);

        // 77.8 % (band 75..80): stays active, no new alert.
        let band = snapshot(16.0, 54.0, 0.0);
        let decision = evaluate(&band, &mut state, T0 + 61 * MIN_MS, &cfg);
        assert!(state.mold.chambre.active);
        assert!(decision.alerts.is_empty());

        // 57.6 % (< 75): clears.
        let clear = snapshot(16.0, 40.0, 0.0);
        evaluate(&clear, &mut state, T0 + 62 * MIN_MS, &cfg);
        assert!(!state.mold.chambre.active);

        // Band while inactive: the timer resets (no partial credit).
        let mut state = EngineState::default();
        evaluate(&risk, &mut state, T0, &cfg);
        run_series(&mut state, &risk, &cfg, T0, T0 + 30 * MIN_MS);
        let decision = evaluate(&band, &mut state, T0 + 31 * MIN_MS, &cfg);
        assert!(!state.mold.chambre.active);
        assert_eq!(
            state.mold.chambre.above_since_ms, None,
            "band while inactive must reset the 60-minute timer"
        );
        assert!(decision.alerts.is_empty());
        // Back above 80 %: the timer restarts from zero.
        evaluate(&risk, &mut state, T0 + 32 * MIN_MS, &cfg);
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0 + 32 * MIN_MS));
        let alerts = run_series(&mut state, &risk, &cfg, T0 + 32 * MIN_MS, T0 + 91 * MIN_MS);
        assert_eq!(alerts, 0, "only 59 min since the restart");
        let decision = evaluate(&risk, &mut state, T0 + 92 * MIN_MS, &cfg);
        assert_eq!(decision.alerts.len(), 1);
    }

    #[test]
    fn twenty_four_hour_cooldown_rate_limits_reactivation_alerts() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        let risk = snapshot(16.0, 65.0, 0.0);
        let clear = snapshot(16.0, 40.0, 0.0);

        // First activation at T0 + 60 min.
        evaluate(&risk, &mut state, T0, &cfg);
        let alerts = run_series(&mut state, &risk, &cfg, T0, T0 + 60 * MIN_MS);
        assert_eq!(alerts, 1);
        assert_eq!(state.mold.chambre.last_alert_ms, Some(T0 + 60 * MIN_MS));

        // Clear, then re-activate 2 h after the first alert: inside the 24 h
        // cooldown the state activates but no second alert is emitted.
        evaluate(&clear, &mut state, T0 + 61 * MIN_MS, &cfg);
        assert!(!state.mold.chambre.active);
        evaluate(&risk, &mut state, T0 + 62 * MIN_MS, &cfg);
        let alerts = run_series(&mut state, &risk, &cfg, T0 + 62 * MIN_MS, T0 + 122 * MIN_MS);
        assert!(state.mold.chambre.active);
        assert_eq!(alerts, 0, "reactivation inside 24 h must not re-alert");
        assert_eq!(
            state.mold.chambre.last_alert_ms,
            Some(T0 + 60 * MIN_MS),
            "a suppressed alert must not move the cooldown forward"
        );

        // Clear, wait out the cooldown, then re-activate after 24 h: the
        // alert fires again (last alert at T0+60 min, cooldown 24 h).
        evaluate(&clear, &mut state, T0 + 123 * MIN_MS, &cfg);
        evaluate(&risk, &mut state, T0 + 1450 * MIN_MS, &cfg);
        let alerts = run_series(
            &mut state,
            &risk,
            &cfg,
            T0 + 1450 * MIN_MS,
            T0 + 1510 * MIN_MS,
        );
        assert!(state.mold.chambre.active);
        assert_eq!(alerts, 1, "reactivation after 24 h must alert again");
    }

    #[test]
    fn backward_clock_step_on_last_alert_does_not_silence_alerts() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        let risk = snapshot(16.0, 65.0, 0.0);
        let clear = snapshot(16.0, 40.0, 0.0);

        // Alert at T0 + 60 min, then clear.
        evaluate(&risk, &mut state, T0, &cfg);
        run_series(&mut state, &risk, &cfg, T0, T0 + 60 * MIN_MS);
        assert_eq!(state.mold.chambre.last_alert_ms, Some(T0 + 60 * MIN_MS));
        evaluate(&clear, &mut state, T0 + 61 * MIN_MS, &cfg);
        assert!(!state.mold.chambre.active);

        // NTP steps the clock back by 2 h: now < last_alert_ms. The cooldown
        // must count as elapsed — otherwise the alert would stay muted until
        // the clock catches up with the stale timestamp.
        let stepped_back = T0 - 60 * MIN_MS;
        evaluate(&risk, &mut state, stepped_back, &cfg);
        let alerts = run_series(&mut state, &risk, &cfg, stepped_back, T0);
        assert!(
            state.mold.chambre.active,
            "risk must still activate after a backward step"
        );
        assert_eq!(
            alerts, 1,
            "a backward clock step must not silence the alert"
        );
        assert_eq!(state.mold.chambre.last_alert_ms, Some(T0));
    }

    #[test]
    fn backward_clock_step_on_last_valid_reading_resets_cleanly() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        let risk = snapshot(16.0, 65.0, 0.0);

        evaluate(&risk, &mut state, T0, &cfg);
        run_series(&mut state, &risk, &cfg, T0, T0 + 30 * MIN_MS);
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0));

        // Clock steps back below the last valid timestamp: the timer resets
        // instead of computing a negative elapsed time.
        let decision = evaluate(&risk, &mut state, T0 + 10 * MIN_MS, &cfg);
        assert!(decision.alerts.is_empty());
        assert!(!state.mold.chambre.active);
        assert_eq!(state.mold.chambre.last_valid_ts_ms, Some(T0 + 10 * MIN_MS));
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0 + 10 * MIN_MS));

        // Same backward step with an invalid reading: continuity is broken,
        // the binary sensor publishes the HA-safe unknown payload.
        let mut state = EngineState::default();
        evaluate(&risk, &mut state, T0, &cfg);
        let mut blind = risk.clone();
        blind.bedroom_humidity = SensorReading::Unavailable;
        let decision = evaluate(&blind, &mut state, T0 - 5 * MIN_MS, &cfg);
        assert_eq!(state.mold.chambre.above_since_ms, None);
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            HA_PAYLOAD_NONE
        );
    }

    #[test]
    fn disabled_room_emits_no_sensor_no_alert_and_no_state_mutation() {
        let mut state = EngineState::default();
        let snap = snapshot(16.0, 65.0, 0.0);

        // Both rooms disabled.
        let decision = evaluate(&snap, &mut state, T0, &config(false, false));
        assert!(decision.sensors.is_empty());
        assert!(decision.alerts.is_empty());
        assert_eq!(state.mold, MoldState::default());

        // Only the salon configured: chambre stays untouched even after 60 min.
        let cfg = config(false, true);
        evaluate(&snap, &mut state, T0, &cfg);
        let alerts = run_series(&mut state, &snap, &cfg, T0, T0 + 60 * MIN_MS);
        assert_eq!(state.mold.chambre, RoomMoldState::default());
        assert!(state.mold.salon.active);
        assert_eq!(alerts, 1);
        let decision = evaluate(&snap, &mut state, T0 + 61 * MIN_MS, &cfg);
        assert!(
            decision
                .sensors
                .iter()
                .all(|sensor| sensor.entity_id.contains("_salon_")),
            "no chambre entity may be emitted"
        );
        assert!(decision.alerts.is_empty(), "already active: no re-alert");
    }

    #[test]
    fn surface_sensor_carries_finite_attributes_and_omits_missing_ones() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        let snap = snapshot(16.0, 65.0, 0.0);

        let decision = evaluate(&snap, &mut state, T0, &cfg);
        let surface = sensor(&decision, "sensor.hestia_chambre_surface_humidity");
        assert_eq!(surface.value, "93.65");
        assert_close(
            attr_f64(surface, "wall_temp_c").unwrap(),
            10.40,
            1e-9,
            "wall_temp_c",
        );
        assert_close(
            attr_f64(surface, "dew_point_c").unwrap(),
            9.4195,
            1e-3,
            "dew_point_c",
        );
        assert_close(
            attr_f64(surface, "room_temp_c").unwrap(),
            16.0,
            1e-12,
            "room_temp_c",
        );
        assert_close(
            attr_f64(surface, "room_rh_pct").unwrap(),
            65.0,
            1e-12,
            "room_rh_pct",
        );
        assert_close(
            attr_f64(surface, "outdoor_c").unwrap(),
            0.0,
            1e-12,
            "outdoor_c",
        );
        assert_close(attr_f64(surface, "f_rsi").unwrap(), 0.65, 1e-12, "f_rsi");
        assert_eq!(attr_bool(surface, "risk_active"), Some(false));
        assert_eq!(attr_i64(surface, "above_minutes"), Some(0));

        // 30 min later the above_minutes attribute tracks the stretch.
        run_series(&mut state, &snap, &cfg, T0, T0 + 30 * MIN_MS);
        let decision = evaluate(&snap, &mut state, T0 + 30 * MIN_MS, &cfg);
        let surface = sensor(&decision, "sensor.hestia_chambre_surface_humidity");
        assert_eq!(attr_i64(surface, "above_minutes"), Some(30));
        assert_eq!(attr_bool(surface, "risk_active"), Some(false));

        // Invalid reading: computed attributes are omitted, never null/NaN.
        let mut blind = snap.clone();
        blind.bedroom_humidity = SensorReading::Unavailable;
        blind.outside_temperature = SensorReading::Valid(f64::NAN);
        let decision = evaluate(&blind, &mut state, T0 + 31 * MIN_MS, &cfg);
        let surface = sensor(&decision, "sensor.hestia_chambre_surface_humidity");
        assert_eq!(surface.value, HA_PAYLOAD_NONE);
        assert_eq!(attr_f64(surface, "wall_temp_c"), None);
        assert_eq!(attr_f64(surface, "dew_point_c"), None);
        assert_eq!(attr_f64(surface, "outdoor_c"), None);
        assert_eq!(attr_f64(surface, "room_rh_pct"), None);
        assert_close(
            attr_f64(surface, "room_temp_c").unwrap(),
            16.0,
            1e-12,
            "room_temp_c",
        );
        assert!(attr_f64(surface, "f_rsi").is_some());
        assert_eq!(attr_bool(surface, "risk_active"), Some(false));
        // No attribute may be JSON null.
        assert!(
            surface.attributes.values().all(|value| !value.is_null()),
            "attributes must never be null: {:?}",
            surface.attributes
        );
    }

    #[test]
    fn non_finite_readings_are_treated_as_invalid() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        let mut snap = snapshot(16.0, 65.0, 0.0);
        snap.bedroom_humidity = valid(f64::NAN);
        snap.outside_temperature = valid(f64::INFINITY);

        let decision = evaluate(&snap, &mut state, T0, &cfg);
        assert_eq!(
            sensor(&decision, "sensor.hestia_chambre_surface_humidity").value,
            HA_PAYLOAD_NONE
        );
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            HA_PAYLOAD_NONE
        );
        assert_eq!(state.mold.chambre.last_valid_ts_ms, None);
    }

    #[test]
    fn out_of_range_humidity_is_an_invalid_reading() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        let mut snap = snapshot(16.0, 65.0, 0.0);
        snap.bedroom_humidity = valid(120.0);

        let decision = evaluate(&snap, &mut state, T0, &cfg);
        assert_eq!(
            sensor(&decision, "sensor.hestia_chambre_surface_humidity").value,
            HA_PAYLOAD_NONE
        );
        assert_eq!(state.mold.chambre.last_valid_ts_ms, None);
    }

    #[test]
    fn per_room_f_rsi_overrides_are_independent() {
        let mut state = EngineState::default();
        let cfg = DomainConfig {
            chambre_humidity_configured: true,
            salon_humidity_configured: true,
            chambre_mold_f_rsi: 0.62,
            salon_mold_f_rsi: 0.70,
            ..DomainConfig::default()
        };
        let snap = snapshot(16.0, 65.0, 0.0);

        let decision = evaluate(&snap, &mut state, T0, &cfg);
        let chambre = sensor(&decision, "sensor.hestia_chambre_surface_humidity");
        let salon = sensor(&decision, "sensor.hestia_salon_surface_humidity");
        assert_eq!(chambre.value, "96.70");
        assert_eq!(salon.value, "88.80");
        assert_close(
            attr_f64(chambre, "f_rsi").unwrap(),
            0.62,
            1e-12,
            "chambre f_rsi",
        );
        assert_close(
            attr_f64(salon, "f_rsi").unwrap(),
            0.70,
            1e-12,
            "salon f_rsi",
        );
    }

    #[test]
    fn binary_sensor_payloads_are_always_ha_compatible() {
        // Zero HA payload mismatch: across every scenario, the mold risk
        // binary sensor only ever publishes `on` / `off` (the discovery
        // payload_on/payload_off) or HA's PAYLOAD_NONE sentinel (`None`),
        // which HA maps to the `unknown` state. The literal strings
        // `unknown`/`unavailable` would be dropped by HA with a
        // "No matching payload found" warning while keeping the stale state.
        let mut state = EngineState::default();
        let cfg = config(true, true);
        let risk = snapshot(16.0, 65.0, 0.0);
        let clear = snapshot(16.0, 40.0, 0.0);
        let mut blind = risk.clone();
        blind.bedroom_humidity = SensorReading::Unavailable;
        blind.salon_humidity = SensorReading::Unknown;

        let scenarios: Vec<(WorldSnapshot, i64)> = vec![
            (risk.clone(), T0),
            (risk.clone(), T0 + 60 * MIN_MS),
            (clear.clone(), T0 + 61 * MIN_MS),
            (blind.clone(), T0 + 62 * MIN_MS),
            (blind.clone(), T0 + 100 * MIN_MS),
            (risk.clone(), T0 + 101 * MIN_MS),
            // Backward clock step scenarios.
            (blind.clone(), T0 - 10 * MIN_MS),
            (risk.clone(), T0 - 9 * MIN_MS),
        ];

        for (snap, now_ms) in scenarios {
            let decision = evaluate(&snap, &mut state, now_ms, &cfg);
            for sensor in &decision.sensors {
                if sensor.entity_id.starts_with("binary_sensor.hestia_") {
                    assert!(
                        matches!(sensor.value.as_str(), "on" | "off" | HA_PAYLOAD_NONE),
                        "HA-incompatible binary payload {:?} on {} at {}",
                        sensor.value,
                        sensor.entity_id,
                        now_ms
                    );
                }
            }
        }
    }

    #[test]
    fn mold_state_serializes_without_floats_and_defaults_cleanly() {
        let state = MoldState {
            chambre: RoomMoldState {
                above_since_ms: Some(1000),
                last_valid_ts_ms: Some(2000),
                active: true,
                last_alert_ms: Some(3000),
            },
            salon: RoomMoldState::default(),
        };
        let json = serde_json::to_string(&state).unwrap();
        assert!(!json.contains("NaN"));
        let restored: MoldState = serde_json::from_str(&json).unwrap();
        assert_eq!(restored, state);
        // Legacy payloads without the mold keys deserialize to defaults.
        let legacy: MoldState = serde_json::from_str("{}").unwrap();
        assert_eq!(legacy, MoldState::default());
    }

    // --- Lot 2 batch 3 triage (pass 2) -------------------------------------

    #[test]
    fn lot2b_dew_point_extreme_temperatures_stay_computable() {
        // Hot room: the singularity guard `243.12 + t <= 0` must not trigger.
        assert!(dew_point_c(300.0, 65.0).is_some());
        // Cold room above the singularity: alpha < 0 but the denominator
        // `17.62 - alpha` stays positive, so the (negative) dew point computes.
        assert!(dew_point_c(-100.0, 65.0).is_some());
        assert!(dew_point_c(-200.0, 65.0).is_some());
        // Exactly at the singularity: rejected.
        assert_eq!(dew_point_c(-243.12, 65.0), None);
    }

    #[test]
    fn lot2b_continuity_gap_boundary_is_exactly_twenty_minutes() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        let risk = snapshot(16.0, 65.0, 0.0);
        evaluate(&risk, &mut state, T0, &cfg);
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0));
        // Invalid reading exactly 20 min later (1_200_000 ms, hard-coded so a
        // mutation of MOLD_MAX_GAP_MS cannot move the input and the threshold
        // together): the gap comparison is strict (>), so continuity still
        // holds and the timer is preserved.
        let mut blind = risk.clone();
        blind.bedroom_humidity = SensorReading::Unavailable;
        let decision = evaluate(&blind, &mut state, T0 + 1_200_000, &cfg);
        assert_eq!(
            state.mold.chambre.above_since_ms,
            Some(T0),
            "gap == 20 min must not break continuity"
        );
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            "off"
        );
        // One ms beyond the gap: continuity breaks and the timer resets.
        let decision = evaluate(&blind, &mut state, T0 + 1_200_001, &cfg);
        assert_eq!(state.mold.chambre.above_since_ms, None);
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            HA_PAYLOAD_NONE
        );
    }

    #[test]
    fn lot2b_hysteresis_clear_boundary_is_exactly_75_pct() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        // Isothermal room (T_room == T_out): the wall equals the room, so the
        // surface humidity equals the room humidity exactly.
        let risk = snapshot(0.0, 85.0, 0.0);
        evaluate(&risk, &mut state, T0, &cfg);
        let alerts = run_series(&mut state, &risk, &cfg, T0, T0 + 60 * MIN_MS);
        assert_eq!(alerts, 1);
        assert!(state.mold.chambre.active);
        // Exactly 75.0 %: the clear comparison is strict (<), so an active
        // alert stays active in the hysteresis band.
        let band = snapshot(0.0, 75.0, 0.0);
        let decision = evaluate(&band, &mut state, T0 + 61 * MIN_MS, &cfg);
        assert!(
            state.mold.chambre.active,
            "exactly 75 % must not clear an active alert"
        );
        assert_eq!(state.mold.chambre.above_since_ms, Some(T0));
        assert!(decision.alerts.is_empty());
        assert_eq!(
            sensor(&decision, "binary_sensor.hestia_chambre_mold_risk").value,
            "on"
        );
        // Just below 75 %: the alert clears.
        let clear = snapshot(0.0, 74.9, 0.0);
        evaluate(&clear, &mut state, T0 + 62 * MIN_MS, &cfg);
        assert!(!state.mold.chambre.active);
    }

    #[test]
    fn lot2b_non_finite_values_never_reach_sensor_payloads() {
        let room_state = RoomMoldState::default();
        let reading = RoomReading {
            room_c: Some(16.0),
            room_rh_pct: Some(65.0),
            outdoor_c: Some(0.0),
        };
        // A non-finite surface humidity must publish the HA None payload,
        // never a formatted NaN/inf state.
        let published = surface_sensor(
            RoomId::Chambre,
            &room_state,
            T0,
            reading,
            DEFAULT_F_RSI,
            Some(f64::NAN),
        );
        assert_eq!(published.value, HA_PAYLOAD_NONE);
        let published = surface_sensor(
            RoomId::Chambre,
            &room_state,
            T0,
            reading,
            DEFAULT_F_RSI,
            Some(f64::INFINITY),
        );
        assert_eq!(published.value, HA_PAYLOAD_NONE);
        // Optional numeric attributes omit non-finite values entirely.
        let base = SensorValue::new("sensor.test", "x");
        let published = with_optional_finite(base, "bad", Some(f64::NAN));
        assert!(!published.attributes.contains_key("bad"));
        let published = with_optional_finite(published, "bad", Some(f64::INFINITY));
        assert!(!published.attributes.contains_key("bad"));
        let published = with_optional_finite(published, "good", Some(1.5));
        assert_eq!(attr_f64(&published, "good"), Some(1.5));
    }

    #[test]
    fn lot2b_mold_alert_title_names_the_room() {
        let mut state = EngineState::default();
        let cfg = config(true, false);
        // Isothermal room at 85 %: surface humidity == 85 % >= 80 %.
        let risk = snapshot(0.0, 85.0, 0.0);
        evaluate(&risk, &mut state, T0, &cfg);
        run_series(&mut state, &risk, &cfg, T0, T0 + 59 * MIN_MS);
        let decision = evaluate(&risk, &mut state, T0 + 60 * MIN_MS, &cfg);
        assert_eq!(decision.alerts.len(), 1);
        let alert = &decision.alerts[0];
        assert_eq!(alert.key, "mold_risk_chambre");
        assert_eq!(alert.severity, Severity::Warning);
        assert!(
            alert.title.contains("Chambre"),
            "title must name the room: {}",
            alert.title
        );
    }
}
