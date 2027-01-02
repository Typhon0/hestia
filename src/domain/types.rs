use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fmt;
use std::str::FromStr;
use thiserror::Error;

/// A value read from Home Assistant, including every non-numeric failure mode.
///
/// In particular, `Unknown`, `Unavailable`, and `NullAttribute` never coerce to
/// zero or to a comfort temperature. Domain code must make an explicit safety
/// decision when one of these variants is present.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "status", content = "value")]
pub enum SensorReading<T> {
    Valid(T),
    Unavailable,
    #[default]
    Unknown,
    NullAttribute,
    ParseError(String),
}

impl<T> SensorReading<T> {
    pub fn valid(&self) -> Option<&T> {
        match self {
            Self::Valid(value) => Some(value),
            Self::Unavailable | Self::Unknown | Self::NullAttribute | Self::ParseError(_) => None,
        }
    }

    pub fn is_valid(&self) -> bool {
        matches!(self, Self::Valid(_))
    }

    pub fn as_ref(&self) -> SensorReading<&T> {
        match self {
            Self::Valid(value) => SensorReading::Valid(value),
            Self::Unavailable => SensorReading::Unavailable,
            Self::Unknown => SensorReading::Unknown,
            Self::NullAttribute => SensorReading::NullAttribute,
            Self::ParseError(error) => SensorReading::ParseError(error.clone()),
        }
    }

    pub fn map<U>(self, map: impl FnOnce(T) -> U) -> SensorReading<U> {
        match self {
            Self::Valid(value) => SensorReading::Valid(map(value)),
            Self::Unavailable => SensorReading::Unavailable,
            Self::Unknown => SensorReading::Unknown,
            Self::NullAttribute => SensorReading::NullAttribute,
            Self::ParseError(error) => SensorReading::ParseError(error),
        }
    }
}

impl<T: Copy> SensorReading<T> {
    pub fn ok(self) -> Option<T> {
        match self {
            Self::Valid(value) => Some(value),
            Self::Unavailable | Self::Unknown | Self::NullAttribute | Self::ParseError(_) => None,
        }
    }
}

impl SensorReading<f64> {
    /// Return a copied measurement only when it is both valid and finite.
    pub fn finite(&self) -> Option<f64> {
        match self {
            Self::Valid(value) if value.is_finite() => Some(*value),
            Self::Valid(_)
            | Self::Unavailable
            | Self::Unknown
            | Self::NullAttribute
            | Self::ParseError(_) => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControlDomain {
    GasFactor,
    Curve,
    Ecs,
    Aeration,
    Heating,
    Trv,
    Mirror,
}

impl ControlDomain {
    pub const ALL: [Self; 7] = [
        Self::GasFactor,
        Self::Curve,
        Self::Ecs,
        Self::Aeration,
        Self::Heating,
        Self::Trv,
        Self::Mirror,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::GasFactor => "gas_factor",
            Self::Curve => "curve",
            Self::Ecs => "ecs",
            Self::Aeration => "aeration",
            Self::Heating => "heating",
            Self::Trv => "trv",
            Self::Mirror => "mirror",
        }
    }

    pub fn parse_set(raw: &str) -> Result<BTreeSet<Self>, ParseControlDomainError> {
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("none") {
            return Ok(BTreeSet::new());
        }
        let mut domains = BTreeSet::new();
        for item in trimmed.split(',') {
            let domain = item.trim().parse()?;
            domains.insert(domain);
        }
        Ok(domains)
    }
}

impl fmt::Display for ControlDomain {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(self.as_str())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[error("unknown control domain `{0}`; expected gas_factor, curve, ecs, aeration, heating, trv, mirror, or none")]
pub struct ParseControlDomainError(pub String);

impl FromStr for ControlDomain {
    type Err = ParseControlDomainError;

    fn from_str(raw: &str) -> Result<Self, Self::Err> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "gas_factor" => Ok(Self::GasFactor),
            "curve" => Ok(Self::Curve),
            "ecs" => Ok(Self::Ecs),
            "aeration" => Ok(Self::Aeration),
            "heating" => Ok(Self::Heating),
            "trv" => Ok(Self::Trv),
            "mirror" => Ok(Self::Mirror),
            other => Err(ParseControlDomainError(other.to_owned())),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VicareMode {
    #[serde(rename = "forcedNormal")]
    ForcedNormal,
    #[serde(rename = "dhw")]
    Dhw,
    #[serde(rename = "dhwAndHeating")]
    DhwAndHeating,
    #[serde(rename = "forcedReduced")]
    ForcedReduced,
    #[serde(rename = "standby")]
    Standby,
}

impl VicareMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::ForcedNormal => "forcedNormal",
            Self::Dhw => "dhw",
            Self::DhwAndHeating => "dhwAndHeating",
            Self::ForcedReduced => "forcedReduced",
            Self::Standby => "standby",
        }
    }

    pub const fn is_heating(self) -> bool {
        matches!(self, Self::ForcedNormal | Self::DhwAndHeating)
    }
}

impl FromStr for VicareMode {
    type Err = ParseControlDomainError;

    fn from_str(raw: &str) -> Result<Self, Self::Err> {
        match raw.trim() {
            "forcedNormal" | "heat" => Ok(Self::ForcedNormal),
            "dhw" => Ok(Self::Dhw),
            "dhwAndHeating" => Ok(Self::DhwAndHeating),
            "forcedReduced" => Ok(Self::ForcedReduced),
            "standby" | "off" => Ok(Self::Standby),
            other => Err(ParseControlDomainError(other.to_owned())),
        }
    }
}

/// Temperature sensor source selected on the bedroom TRV
/// (`select.thermostat1_sensor`).
///
/// * `Internal`: the TRV regulates on its own probe, glued to the radiator.
/// * `External`: the TRV regulates on the value written to
///   `number.thermostat1_external_temperature_input` (driven from
///   `sensor.thermo_1_temperature` by `hestiad`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TrvSensor {
    Internal,
    External,
}

impl TrvSensor {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Internal => "internal",
            Self::External => "external",
        }
    }
}

/// Three-level thermal control mode (`HESTIA_THERMAL_CONTROL_MODE`).
///
/// * `Shadow` (default): learning, simulations, preheat tracking and MQTT
///   sensors only — zero change to boiler/TRV regulation.
/// * `Schedule`: additionally activates the Lot 2 adaptive preheat and
///   early-stop behaviour.
/// * `Full`: additionally activates the Lot 3 inertia regulation.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThermalControlMode {
    #[default]
    Shadow,
    Schedule,
    Full,
}

impl ThermalControlMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Shadow => "shadow",
            Self::Schedule => "schedule",
            Self::Full => "full",
        }
    }
}

impl fmt::Display for ThermalControlMode {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(self.as_str())
    }
}

impl FromStr for ThermalControlMode {
    type Err = ParseControlDomainError;

    fn from_str(raw: &str) -> Result<Self, Self::Err> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "shadow" => Ok(Self::Shadow),
            "schedule" => Ok(Self::Schedule),
            "full" => Ok(Self::Full),
            other => Err(ParseControlDomainError(other.to_owned())),
        }
    }
}

/// One hourly weather forecast point, refreshed outside the domain loop.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HourlyForecastPoint {
    pub ts_ms: i64,
    pub temp_c: Option<f64>,
    /// Raw HA `cloud_coverage` percent (`0..=100`), normalized at use by
    /// `thermal::cover_fraction`; `None` when the provider only supplies a
    /// condition.
    pub cloud_coverage: Option<f64>,
    pub condition: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AbsenceTier {
    Present,
    ShortOuting,
    MediumAway,
    LongAway,
    ForcedAway,
    PreheatingReturn,
}

impl AbsenceTier {
    pub const fn is_away(self) -> bool {
        matches!(self, Self::MediumAway | Self::LongAway | Self::ForcedAway)
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Present => "present",
            Self::ShortOuting => "short_outing",
            Self::MediumAway => "medium_away",
            Self::LongAway => "long_away",
            Self::ForcedAway => "forced_away",
            Self::PreheatingReturn => "preheating_return",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CycleHealth {
    Stopped,
    FirstCycleInProgress,
    Optimal,
    Moderate,
    ShortCycle,
}

/// Persistent safety state for the bedroom radiator valve.
///
/// `accumulated_hot_ms` counts effective hot-boiler-and-burner-on time (only
/// samples with boiler ≥ 32 °C AND burner on increment it), not wall-clock
/// time. `AutoRecovering` is intentionally non-blocking: the runtime schedules
/// a wake-up at the resume timestamp instead of blocking a worker for twenty
/// seconds.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum ValveLockState {
    #[default]
    Normal,
    Suspecting {
        anomaly_since_ms: i64,
        accumulated_hot_ms: i64,
        last_hot_boiler_ms: Option<i64>,
        last_recovery_ms: Option<i64>,
    },
    AutoRecovering {
        resume_at_ms: i64,
        accumulated_hot_ms: i64,
        last_hot_boiler_ms: i64,
    },
    Locked {
        locked_at_ms: i64,
        reason: String,
    },
}

impl ValveLockState {
    pub const fn is_locked(&self) -> bool {
        matches!(self, Self::Locked { .. })
    }

    pub fn accumulated_hot_ms(&self) -> i64 {
        match self {
            Self::Normal | Self::Locked { .. } => 0,
            Self::Suspecting {
                accumulated_hot_ms, ..
            }
            | Self::AutoRecovering {
                accumulated_hot_ms, ..
            } => *accumulated_hot_ms,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum EcsState {
    #[default]
    Off,
    EveningCharge {
        target_c: u8,
    },
    AntiLegionellaActive,
    BoostActive {
        ends_at_utc: i64,
        restore_c: u8,
    },
    LateReturnRecharge {
        ends_at_utc: i64,
        target_c: u8,
    },
    MorningCatchup {
        ends_at_utc: i64,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoomId {
    Chambre,
    Salon,
}

impl RoomId {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Chambre => "chambre",
            Self::Salon => "salon",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IntervalKind {
    Burner,
    DhwCharging,
}

impl IntervalKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Burner => "burner",
            Self::DhwCharging => "dhw_charging",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BinaryInterval {
    pub kind: IntervalKind,
    pub started_at_ms: i64,
    pub ended_at_ms: Option<i64>,
}

impl BinaryInterval {
    pub fn new(kind: IntervalKind, started_at_ms: i64) -> Self {
        Self {
            kind,
            started_at_ms,
            ended_at_ms: None,
        }
    }

    pub fn end(&mut self, ended_at_ms: i64) {
        if self.ended_at_ms.is_none() {
            self.ended_at_ms = Some(ended_at_ms.max(self.started_at_ms));
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TempSample {
    pub sensor_key: String,
    pub ts_ms: i64,
    pub temp_c: f64,
}

impl TempSample {
    pub fn new(sensor_key: impl Into<String>, ts_ms: i64, temp_c: f64) -> Self {
        Self {
            sensor_key: sensor_key.into(),
            ts_ms,
            temp_c,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GazparDay {
    /// Exact local date, normalized to `YYYY-MM-DD` by the decoder.
    pub paris_date: String,
    pub energy_kwh: f64,
    pub volume_m3: f64,
    pub converter_factor: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DailyEnergy {
    pub paris_date: String,
    pub burner_starts: u64,
    pub total_burner_s: f64,
    pub dhw_burner_s: f64,
    pub heat_burner_s: f64,
    pub estimated_kwh: f64,
    pub estimated_heat_kwh: f64,
    pub estimated_dhw_kwh: f64,
    pub avg_dju: Option<f64>,
    pub ref_kwh: Option<f64>,
    pub target_kwh: Option<f64>,
    pub gazpar_kwh: Option<f64>,
    pub gazpar_m3: Option<f64>,
    pub converter_factor: Option<f64>,
    pub finalized: bool,
    pub updated_at_ms: i64,
}

impl DailyEnergy {
    pub fn empty(paris_date: impl Into<String>, updated_at_ms: i64) -> Self {
        Self {
            paris_date: paris_date.into(),
            burner_starts: 0,
            total_burner_s: 0.0,
            dhw_burner_s: 0.0,
            heat_burner_s: 0.0,
            estimated_kwh: 0.0,
            estimated_heat_kwh: 0.0,
            estimated_dhw_kwh: 0.0,
            avg_dju: None,
            ref_kwh: None,
            target_kwh: None,
            gazpar_kwh: None,
            gazpar_m3: None,
            converter_factor: None,
            finalized: false,
            updated_at_ms,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    Info,
    Warning,
    Critical,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Alert {
    pub key: String,
    pub severity: Severity,
    pub title: String,
    pub message: String,
}

impl Alert {
    pub fn new(
        key: impl Into<String>,
        severity: Severity,
        title: impl Into<String>,
        message: impl Into<String>,
    ) -> Self {
        Self {
            key: key.into(),
            severity,
            title: title.into(),
            message: message.into(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum HelperValue {
    Bool(bool),
    Number(f64),
    Timestamp(i64),
    Text(String),
}

#[derive(Debug, Clone, PartialEq)]
pub enum CommandAction {
    SetVicareMode(VicareMode),
    SetVicareHeatingTarget(f64),
    SetDhwTarget(f64),
    SetCurveShift(f64),
    SetCurveSlope(f64),
    SetTrvTarget(f64),
    SetTrvHvacHeat,
    SetWindowDetectionOff,
    SetExternalTemperature(i64),
    /// Select the TRV temperature sensor (`select.thermostat1_sensor`).
    SetTrvSensor(TrvSensor),
    SetHelper {
        entity_id: String,
        value: HelperValue,
    },
    StartTimer {
        entity_id: String,
        duration_s: u64,
    },
    CancelTimer {
        entity_id: String,
    },
    Heartbeat,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Confirmation {
    /// Confirmed ViCare mode write, carrying the commanded mode so
    /// `EngineState::confirm` can detect commanded non-heating -> heating
    /// transitions (Lot 3 short-cycle brake).
    VicareMode(VicareMode),
    VicareTarget(f64),
    DhwTarget(f64),
    CurveShift,
    CurveSlope,
    TrvTarget(f64),
    ExternalTemperature(i64),
    /// Confirmed `select.thermostat1_sensor` write; advances the select-write
    /// cooldown (`trv_sensor_mgr.last_select_write_ms`).
    TrvSensor(TrvSensor),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Command {
    pub domain: ControlDomain,
    pub action: CommandAction,
    pub reason: String,
    pub frost_bypass: bool,
    pub confirmation: Option<Confirmation>,
}

impl Command {
    pub fn new(domain: ControlDomain, action: CommandAction, reason: impl Into<String>) -> Self {
        Self {
            domain,
            action,
            reason: reason.into(),
            frost_bypass: false,
            confirmation: None,
        }
    }

    pub fn with_confirmation(mut self, confirmation: Confirmation) -> Self {
        self.confirmation = Some(confirmation);
        self
    }

    pub fn with_frost_bypass(mut self) -> Self {
        self.frost_bypass = true;
        self
    }

    pub fn vicare_cost(&self) -> u32 {
        match &self.action {
            CommandAction::SetVicareMode(_)
            | CommandAction::SetVicareHeatingTarget(_)
            | CommandAction::SetDhwTarget(_)
            | CommandAction::SetCurveShift(_)
            | CommandAction::SetCurveSlope(_) => 1,
            CommandAction::SetTrvTarget(_)
            | CommandAction::SetTrvHvacHeat
            | CommandAction::SetWindowDetectionOff
            | CommandAction::SetExternalTemperature(_)
            | CommandAction::SetTrvSensor(_)
            | CommandAction::SetHelper { .. }
            | CommandAction::StartTimer { .. }
            | CommandAction::CancelTimer { .. }
            | CommandAction::Heartbeat => 0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DomainEvent {
    EcsBoost1h,
    EcsBoostCancel,
    RearmTrvLock,
    ResetThermalSalon,
    ResetThermalChambre,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SensorValue {
    pub entity_id: String,
    pub value: String,
    pub attributes: serde_json::Map<String, serde_json::Value>,
}

impl SensorValue {
    pub fn new(entity_id: impl Into<String>, value: impl Into<String>) -> Self {
        Self {
            entity_id: entity_id.into(),
            value: value.into(),
            attributes: serde_json::Map::new(),
        }
    }

    pub fn with_attribute(
        mut self,
        key: impl Into<String>,
        value: impl Into<serde_json::Value>,
    ) -> Self {
        self.attributes.insert(key.into(), value.into());
        self
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShadowDiff {
    pub subject: String,
    pub rust_value: Option<String>,
    pub ha_live_value: Option<String>,
    pub diverged: bool,
    pub reason: Option<String>,
}

#[cfg(test)]
mod tests {
    use super::SensorReading;

    #[test]
    fn lot3_finite_reading_rejects_every_non_finite_or_invalid_variant() {
        assert_eq!(SensorReading::Valid(1.25).finite(), Some(1.25));
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(SensorReading::Valid(value).finite(), None);
        }
        for reading in [
            SensorReading::Unavailable,
            SensorReading::Unknown,
            SensorReading::NullAttribute,
            SensorReading::ParseError("bad number".to_owned()),
        ] {
            assert_eq!(reading.finite(), None);
        }
    }

    #[test]
    fn lot2_map_applies_the_function_to_valid_values_only() {
        // Valid is mapped (kills the body-replaced-with-default mutant).
        assert_eq!(
            SensorReading::Valid(21.0).map(|value| value * 2.0),
            SensorReading::Valid(42.0)
        );
        // Every non-Valid variant passes through unchanged, without calling
        // the closure.
        assert_eq!(
            SensorReading::<f64>::Unavailable.map(|value| value * 2.0),
            SensorReading::Unavailable
        );
        assert_eq!(
            SensorReading::<f64>::Unknown.map(|value| value * 2.0),
            SensorReading::Unknown
        );
        assert_eq!(
            SensorReading::<f64>::NullAttribute.map(|value| value * 2.0),
            SensorReading::NullAttribute
        );
        assert_eq!(
            SensorReading::<f64>::ParseError("bad".to_owned()).map(|value| value * 2.0),
            SensorReading::ParseError("bad".to_owned())
        );
    }
}
