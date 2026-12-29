use super::mold;
use super::thermal::ThermalState;
use super::trv::{TrvExerciseState, TrvSensorManagerState};
use super::types::{
    BinaryInterval, Command, Confirmation, DailyEnergy, EcsState, GazparDay, HourlyForecastPoint,
    SensorReading, TempSample, ThermalControlMode, ValveLockState, VicareMode,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Sliding window for the Lot 3 short-cycle brake
/// (`heating_mode_start_times_ms`), milliseconds.
const HEATING_MODE_START_WINDOW_MS: i64 = 3_600_000;

/// Typed input snapshot from Home Assistant.
///
/// There is deliberately no field for
/// `binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump`: that relay is not
/// connected to a physical DHW loop and must never be read or used by the daemon.
/// `timer.hot_water_boost` is also not an input; boost state comes only from
/// SQLite and explicit command events.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct WorldSnapshot {
    pub heating_state: SensorReading<String>,
    pub vicare_mode: SensorReading<VicareMode>,
    pub vicare_temperature: SensorReading<f64>,
    pub dhw_target: SensorReading<f64>,
    pub normal_temperature: SensorReading<f64>,
    pub curve_shift: SensorReading<f64>,
    pub curve_slope: SensorReading<f64>,
    pub outside_temperature: SensorReading<f64>,
    pub supply_temperature: SensorReading<f64>,
    pub boiler_temperature: SensorReading<f64>,
    pub burner_modulation: SensorReading<f64>,
    pub dhw_storage_temperature: SensorReading<f64>,
    pub burner: SensorReading<bool>,
    pub dhw_charging: SensorReading<bool>,
    pub circulation_pump: SensorReading<bool>,
    pub frost_protection: SensorReading<bool>,

    pub bedroom_temperature: SensorReading<f64>,
    pub salon_temperature: SensorReading<f64>,
    pub bedroom_humidity: SensorReading<f64>,
    pub salon_humidity: SensorReading<f64>,
    pub bedroom_battery: SensorReading<f64>,
    pub salon_battery: SensorReading<f64>,
    pub trv_temperature: SensorReading<f64>,
    pub trv_current_temperature: SensorReading<f64>,
    pub trv_hvac_state: SensorReading<String>,
    pub trv_voltage: SensorReading<f64>,
    pub trv_battery: SensorReading<f64>,
    pub trv_calibrated: SensorReading<bool>,
    pub trv_valve_alarm: SensorReading<bool>,
    pub trv_sensor: SensorReading<String>,
    pub trv_external_input: SensorReading<f64>,
    pub window_detection: SensorReading<bool>,

    pub zone_home: SensorReading<u32>,
    pub schedule_salon: SensorReading<bool>,
    pub schedule_bedroom: SensorReading<bool>,
    pub absence_forced: SensorReading<bool>,
    pub ecs_weekend_absent: SensorReading<bool>,
    pub curve_autotuning_enabled: SensorReading<bool>,
    pub degraded_mode: SensorReading<bool>,
    pub watchdog_active: SensorReading<bool>,
    pub security_valve_locked: SensorReading<bool>,
    pub ecs_rattrapage_legionelle: SensorReading<bool>,
    pub ecs_rattrapage_matinal_requis: SensorReading<bool>,
    pub return_expected_ms: SensorReading<i64>,
    pub house_empty_since_ms: SensorReading<i64>,
    pub vicare_last_mode_change_ms: SensorReading<i64>,
    pub trv_last_set_ms: SensorReading<i64>,
    pub curve_last_shift_change_ms: SensorReading<i64>,
    pub curve_last_slope_change_ms: SensorReading<i64>,

    pub heating_chambre_sleep: SensorReading<f64>,
    pub heating_chambre_eco: SensorReading<f64>,
    pub heating_chambre_away: SensorReading<f64>,
    pub heating_salon_day: SensorReading<f64>,
    pub heating_salon_evening: SensorReading<f64>,
    pub heating_salon_night: SensorReading<f64>,
    pub heating_salon_away: SensorReading<f64>,
    pub heating_salon_away_short: SensorReading<f64>,

    pub gaz_price_kwh: SensorReading<f64>,
    pub dju_base_temperature: SensorReading<f64>,
    pub gaz_converter_factor: SensorReading<f64>,
    pub gazpar_daily: SensorReading<Vec<GazparDay>>,
    pub gazpar_temperature: SensorReading<f64>,
    pub gaz_kwh_jour: SensorReading<f64>,
    pub gaz_kwh_hier: SensorReading<f64>,
    pub gaz_kwh_avant_hier: SensorReading<f64>,
    pub gaz_kwh_j_3: SensorReading<f64>,
    pub gaz_kwh_mois: SensorReading<f64>,
    pub gaz_kwh_annee: SensorReading<f64>,
    pub dhw_burner_h_today: SensorReading<f64>,
    pub ha_trend_sample_count: SensorReading<u64>,
    pub salon_target_observed: SensorReading<f64>,
    pub bedroom_target_observed: SensorReading<f64>,

    /// `sun.sun` `elevation` attribute, degrees; `Unknown` when absent.
    pub sun_elevation_deg: SensorReading<f64>,
    /// Configured weather entity `cloud_coverage` attribute (raw HA percent
    /// `0..=100`; normalized at use by `thermal::cover_fraction`).
    pub weather_cloud_coverage: SensorReading<f64>,
    /// Configured weather entity state (condition string).
    pub weather_condition: SensorReading<String>,
    /// Hourly forecast cache, refreshed every 30 min outside the domain loop.
    pub hourly_forecast: Vec<HourlyForecastPoint>,
}

impl WorldSnapshot {
    /// Returns `None` when HA has not supplied a trustworthy heating mode.
    pub fn heating_active(&self) -> Option<bool> {
        if let Some(mode) = self.vicare_mode.valid() {
            return Some(mode.is_heating());
        }
        match self.heating_state.valid().map(String::as_str) {
            Some("heat") => Some(true),
            Some("off") | Some("standby") | Some("auto") => Some(false),
            Some(_) | None => None,
        }
    }

    pub fn home_count(&self) -> Option<u32> {
        self.zone_home.valid().copied()
    }

    pub fn someone_home(&self) -> Option<bool> {
        self.home_count().map(|count| count > 0)
    }

    pub fn both_room_sensors_lost(&self) -> bool {
        !self.bedroom_temperature.is_valid() && !self.salon_temperature.is_valid()
    }

    pub fn any_frost_risk(&self) -> bool {
        [
            self.bedroom_temperature.valid(),
            self.salon_temperature.valid(),
        ]
        .into_iter()
        .flatten()
        .any(|temperature| *temperature < 8.0)
    }
}

/// Configuration values that are properties of the installation, not silent
/// substitutes for missing HA measurements.
#[derive(Debug, Clone, PartialEq)]
pub struct DomainConfig {
    pub puits_normal_enabled: bool,
    pub corrected_metrics: bool,
    pub control_domains: BTreeSet<super::types::ControlDomain>,
    /// Three-level thermal control mode; Lot 1 always behaves as `Shadow`.
    pub thermal_control_mode: ThermalControlMode,
    /// Whether a weather entity is configured (drives the solar model and
    /// the daytime-outage disturbance rule).
    pub weather_entity_configured: bool,
    /// Optional chambre early-stop wall-clock time `(hour, minute)` (Lot 2).
    pub chambre_stop_time: Option<(u32, u32)>,
    /// Optional `(latitude, longitude)` for NOAA solar elevation in
    /// multi-hour simulations.
    pub location: Option<(f64, f64)>,
    /// Whether a chambre humidity entity is configured (drives the DIN 4108-2
    /// mold domain for that room; `false` skips it completely).
    pub chambre_humidity_configured: bool,
    /// Whether a salon humidity entity is configured.
    pub salon_humidity_configured: bool,
    /// Chambre surface thermal resistance factor `f_Rsi` for the mold model.
    pub chambre_mold_f_rsi: f64,
    /// Salon surface thermal resistance factor `f_Rsi` for the mold model.
    pub salon_mold_f_rsi: f64,
    /// Force the bedroom TRV onto the external temperature sensor
    /// (`HESTIA_TRV_FORCE_EXTERNAL`): the sensor manager may then write
    /// `select.thermostat1_sensor` (priming, fallback, recovery).
    pub trv_force_external: bool,
    /// Periodic refresh of `number.thermostat1_external_temperature_input`,
    /// in minutes (`HESTIA_TRV_EXTERNAL_REFRESH_MIN`); `0` disables it.
    pub trv_external_refresh_min: u32,
    /// Weekly TRV valve exercise (`HESTIA_TRV_EXERCISE_ENABLED`): Sunday
    /// 12:00-20:00 Europe/Paris, at most once per 7 days, non-blocking
    /// `5 °C → 20 s → 25 °C → 60 s → normal target` sequence.
    pub trv_exercise_enabled: bool,
    /// « Heating without effect » watch duration, hours
    /// (`HESTIA_NO_EFFECT_HOURS`); `0` disables the watch.
    pub no_effect_hours: u32,
}

impl Default for DomainConfig {
    fn default() -> Self {
        Self {
            puits_normal_enabled: false,
            corrected_metrics: true,
            control_domains: BTreeSet::new(),
            thermal_control_mode: ThermalControlMode::Shadow,
            weather_entity_configured: false,
            chambre_stop_time: None,
            location: None,
            chambre_humidity_configured: false,
            salon_humidity_configured: false,
            chambre_mold_f_rsi: mold::DEFAULT_F_RSI,
            salon_mold_f_rsi: mold::DEFAULT_F_RSI,
            trv_force_external: false,
            trv_external_refresh_min: 30,
            trv_exercise_enabled: false,
            no_effect_hours: 2,
        }
    }
}

/// Persistent state used by the pure evaluator.
///
/// Cooldown fields are updated from observed HA transitions by
/// `observe_ha_transitions`, or from `confirm` only after an executor reports a
/// successful write. A `shadow_noop` therefore cannot advance a cooldown.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EngineState {
    pub vicare_last_mode_change_ms: Option<i64>,
    pub vicare_last_target_c: Option<f64>,
    pub last_vicare_mode: Option<VicareMode>,
    pub heating_started_ms: Option<i64>,
    pub heating_stopped_ms: Option<i64>,
    pub salon_demand: bool,
    #[serde(default, alias = "bedroom_demand")]
    pub heating_bedroom_demand: bool,
    #[serde(default)]
    pub trv_open_demand: bool,
    pub house_empty_since_ms: Option<i64>,
    pub last_zone_home: Option<u32>,
    pub absence_forced_since_ms: Option<i64>,
    pub bedroom_sensor_loss_since_ms: Option<i64>,
    pub salon_sensor_loss_since_ms: Option<i64>,
    pub last_sensor_alert_ms: Option<i64>,

    pub trv_last_set_ms: Option<i64>,
    pub trv_last_target_c: Option<f64>,
    pub trv_last_external_sync_ms: Option<i64>,
    pub trv_last_external_value: Option<i64>,
    pub trv_last_eval_ms: Option<i64>,
    pub trv_last_recovery_ms: Option<i64>,
    /// Puits heat-dump emergency latch (anti-yoyo, incident 29/12): entered at
    /// `starts_last_hour >= 5`, exited only at `<= 3` after a 15 min minimum
    /// hold, cleared immediately when the puits gates stop being eligible.
    /// Bool/int only, so `validate_finite` needs no change; legacy payloads
    /// without these keys deserialize to defaults (zero SQLite migration).
    #[serde(default)]
    pub trv_puits_emergency_active: bool,
    #[serde(default)]
    pub trv_puits_emergency_since_ms: Option<i64>,
    #[serde(default)]
    pub last_trv_battery_pct: Option<f64>,
    pub valve_lock: ValveLockState,

    pub curve_last_shift_change_ms: Option<i64>,
    pub curve_last_slope_change_ms: Option<i64>,
    pub curve_last_slope_eval_date: Option<String>,

    pub ecs_state: EcsState,
    pub first_charge_done_date: Option<String>,
    pub ecs_rattrapage_legionelle: bool,
    pub ecs_rattrapage_matinal_requis: bool,
    pub ecs_last_charging: Option<bool>,
    pub ecs_last_charge_off_ms: Option<i64>,
    pub ecs_last_transition_ms: Option<i64>,
    pub ecs_fault_since_ms: Option<i64>,
    pub ecs_last_fault_alert_ms: Option<i64>,
    pub ecs_last_weekend_skip_date: Option<String>,
    pub last_zone_home_for_ecs: Option<u32>,

    pub aeration_chambre_until_ms: Option<i64>,
    pub aeration_salon_until_ms: Option<i64>,
    pub aeration_last_detection_ms: Option<i64>,
    /// In-memory sample cache, hydrated from SQLite at daemon startup and
    /// persisted row-by-row via `temp_insert`. Skipped in `kv_state` JSON:
    /// legacy payloads that still contain `temp_samples` deserialize cleanly
    /// (no `deny_unknown_fields`) and the field is never re-serialized.
    #[serde(skip)]
    pub temp_samples: Vec<TempSample>,
    /// Self-learned thermal models and preheat trackers (recursive/online).
    #[serde(default)]
    pub thermal: ThermalState,
    /// DIN 4108-2 mold risk monitoring state (no `f64` stored; legacy
    /// `kv_state` payloads without this key deserialize to defaults).
    #[serde(default)]
    pub mold: mold::MoldState,
    /// TRV external-sensor manager state (Lot 1: priming, fallback,
    /// recovery of `select.thermostat1_sensor`). Integers/bools only, so
    /// `validate_finite` needs no change; legacy payloads without this key
    /// deserialize to defaults.
    #[serde(default)]
    pub trv_sensor_mgr: TrvSensorManagerState,
    /// Lot 4 weekly valve exercise state (non-blocking `resume_at_ms`
    /// sequence `5 °C → 20 s → 25 °C → 60 s → normal target`). Integers and
    /// enums only, so `validate_finite` needs no change; legacy payloads
    /// without this key deserialize to defaults and a restart mid-sequence
    /// resumes at the persisted `resume_at_ms`.
    #[serde(default)]
    pub trv_exercise: TrvExerciseState,
    /// Commanded heating-mode start timestamps (Lot 3 short-cycle brake).
    /// Populated only on commanded `false -> true` transitions, never on
    /// `Unknown -> Valid(true)` at boot or HA reconnect.
    #[serde(default)]
    pub heating_mode_start_times_ms: Vec<i64>,
    /// Lot 2 anti-chatter latch: the `return_expected_ms` for which
    /// `PreheatingReturn` was entered, held until the return, a changed
    /// expectation, or the post-return grace expiry.
    #[serde(default)]
    pub preheat_latched_return_ms: Option<i64>,
    /// Lot 2 anti-chatter latch: the `return_expected_ms` for which the
    /// deferred bedroom TRV opening already fired.
    #[serde(default)]
    pub preheat_trv_latched_return_ms: Option<i64>,
    /// Lot 2 optimal stop (end-of-day early setback) engagement flags.
    #[serde(default)]
    pub salon_optimal_stop_active: bool,
    #[serde(default)]
    pub chambre_optimal_stop_active: bool,
    /// Lot 2 optimal stop safety cancellation, persisted until the setback
    /// time (`stop_ts_ms`) to forbid immediate re-engagement.
    #[serde(default)]
    pub salon_optimal_stop_cancelled_until_ms: Option<i64>,
    #[serde(default)]
    pub chambre_optimal_stop_cancelled_until_ms: Option<i64>,

    pub binary_intervals: Vec<BinaryInterval>,
    pub last_burner: Option<bool>,
    pub last_dhw_charging: Option<bool>,
    /// Last timestamp at which the burner level was observed `Valid`. Drives
    /// the outage-safe gap close in `telemetry::track_level`: a blind gap
    /// longer than `OBSERVATION_GAP_CLOSE_MS` closes any open interval at
    /// this timestamp instead of accruing phantom runtime. Integers only, so
    /// `validate_finite` needs no change; legacy payloads without this key
    /// deserialize to `None` (zero SQLite migration).
    #[serde(default)]
    pub last_burner_valid_ts_ms: Option<i64>,
    /// Same as `last_burner_valid_ts_ms` for the DHW charging level.
    #[serde(default)]
    pub last_dhw_valid_ts_ms: Option<i64>,
    pub short_cycle_since_ms: Option<i64>,
    pub last_short_cycle_alert_ms: Option<i64>,

    pub last_dju: Option<f64>,
    pub daily_energy: BTreeMap<String, DailyEnergy>,
    /// Paris date whose zero register is backed by seed history or a genuine
    /// cross-midnight observation, never by a same-day cold-boot default.
    pub zero_history_date: Option<String>,
    pub last_gas_evening_alert_date: Option<String>,
    pub last_gas_absence_alert_ms: Option<i64>,
    pub last_gas_converter_factor: Option<f64>,

    pub last_return_lock_reminder_ms: Option<i64>,
    pub calibration_loss_since_ms: Option<i64>,
    pub last_calibration_alert_ms: Option<i64>,
    pub last_low_voltage_alert_ms: Option<i64>,
    pub last_valve_alarm_alert_ms: Option<i64>,
    pub last_evaluation_ms: Option<i64>,
}

impl Default for EngineState {
    fn default() -> Self {
        Self {
            vicare_last_mode_change_ms: None,
            vicare_last_target_c: None,
            last_vicare_mode: None,
            heating_started_ms: None,
            heating_stopped_ms: None,
            salon_demand: false,
            heating_bedroom_demand: false,
            trv_open_demand: false,
            house_empty_since_ms: None,
            last_zone_home: None,
            absence_forced_since_ms: None,
            bedroom_sensor_loss_since_ms: None,
            salon_sensor_loss_since_ms: None,
            last_sensor_alert_ms: None,
            trv_last_set_ms: None,
            trv_last_target_c: None,
            trv_last_external_sync_ms: None,
            trv_last_external_value: None,
            trv_last_eval_ms: None,
            trv_last_recovery_ms: None,
            trv_puits_emergency_active: false,
            trv_puits_emergency_since_ms: None,
            last_trv_battery_pct: None,
            valve_lock: ValveLockState::Normal,
            curve_last_shift_change_ms: None,
            curve_last_slope_change_ms: None,
            curve_last_slope_eval_date: None,
            ecs_state: EcsState::Off,
            first_charge_done_date: None,
            ecs_rattrapage_legionelle: false,
            ecs_rattrapage_matinal_requis: false,
            ecs_last_charging: None,
            ecs_last_charge_off_ms: None,
            ecs_last_transition_ms: None,
            ecs_fault_since_ms: None,
            ecs_last_fault_alert_ms: None,
            ecs_last_weekend_skip_date: None,
            last_zone_home_for_ecs: None,
            aeration_chambre_until_ms: None,
            aeration_salon_until_ms: None,
            aeration_last_detection_ms: None,
            temp_samples: Vec::new(),
            thermal: ThermalState::default(),
            mold: mold::MoldState::default(),
            trv_sensor_mgr: TrvSensorManagerState::default(),
            trv_exercise: TrvExerciseState::default(),
            heating_mode_start_times_ms: Vec::new(),
            preheat_latched_return_ms: None,
            preheat_trv_latched_return_ms: None,
            salon_optimal_stop_active: false,
            chambre_optimal_stop_active: false,
            salon_optimal_stop_cancelled_until_ms: None,
            chambre_optimal_stop_cancelled_until_ms: None,
            binary_intervals: Vec::new(),
            last_burner: None,
            last_dhw_charging: None,
            last_burner_valid_ts_ms: None,
            last_dhw_valid_ts_ms: None,
            short_cycle_since_ms: None,
            last_short_cycle_alert_ms: None,
            last_dju: None,
            daily_energy: BTreeMap::new(),
            zero_history_date: None,
            last_gas_evening_alert_date: None,
            last_gas_absence_alert_ms: None,
            last_gas_converter_factor: None,
            last_return_lock_reminder_ms: None,
            calibration_loss_since_ms: None,
            last_calibration_alert_ms: None,
            last_low_voltage_alert_ms: None,
            last_valve_alarm_alert_ms: None,
            last_evaluation_ms: None,
        }
    }
}

impl EngineState {
    /// Import only transitions actually observed in HA. This is called on every
    /// resync and every shadow evaluation, never from a proposed command.
    pub fn observe_ha_transitions(&mut self, snapshot: &WorldSnapshot) {
        if let Some(value) = snapshot.vicare_last_mode_change_ms.valid() {
            observe_cooldown(&mut self.vicare_last_mode_change_ms, *value);
        }
        if let Some(value) = snapshot.trv_last_set_ms.valid() {
            observe_cooldown(&mut self.trv_last_set_ms, *value);
        }
        if let Some(value) = snapshot.curve_last_shift_change_ms.valid() {
            observe_cooldown(&mut self.curve_last_shift_change_ms, *value);
        }
        if let Some(value) = snapshot.curve_last_slope_change_ms.valid() {
            observe_cooldown(&mut self.curve_last_slope_change_ms, *value);
        }
        if self.house_empty_since_ms.is_none()
            && self.last_zone_home.is_none()
            && snapshot.zone_home.valid().is_some_and(|count| *count == 0)
        {
            if let Some(value) = snapshot.house_empty_since_ms.valid() {
                self.house_empty_since_ms = Some(*value);
            }
        }
        if let Some(value) = snapshot.vicare_temperature.valid() {
            self.vicare_last_target_c = Some(*value);
        }
        if let Some(value) = snapshot.trv_temperature.valid() {
            self.trv_last_target_c = Some(*value);
        }
        if let Some(value) = snapshot.vicare_mode.valid() {
            self.last_vicare_mode = Some(*value);
        }
        if let Some(value) = snapshot.trv_external_input.valid() {
            self.trv_last_external_value = Some(value.round() as i64);
        }
    }

    /// Import helper-owned values explicitly during the one-shot HA seed.
    /// Normal evaluations must not call this: SQLite is authoritative between
    /// seeds while HA catches up with Rust-originated helper writes.
    pub fn seed_helpers_from_snapshot(&mut self, snapshot: &WorldSnapshot) {
        if let Some(value) = snapshot.house_empty_since_ms.valid() {
            self.house_empty_since_ms = Some(*value);
        }
        if let Some(value) = snapshot.ecs_rattrapage_legionelle.valid() {
            self.ecs_rattrapage_legionelle = *value;
        }
        if let Some(value) = snapshot.ecs_rattrapage_matinal_requis.valid() {
            self.ecs_rattrapage_matinal_requis = *value;
        }
    }

    /// Apply a confirmation only after the executor's `ok` outcome.
    pub fn confirm(&mut self, command: &Command, now_ms: i64) {
        match command.confirmation {
            Some(Confirmation::VicareMode(new_mode)) => {
                self.vicare_last_mode_change_ms = Some(now_ms);
                // Lot 3 short-cycle brake: record only commanded
                // non-heating -> heating transitions. Never record when the
                // previous mode is unknown (`None` at cold boot or HA
                // reconnect): an `Unknown -> Valid(true)` observation is not
                // a commanded start.
                if let Some(previous) = self.last_vicare_mode {
                    if !previous.is_heating() && new_mode.is_heating() {
                        self.heating_mode_start_times_ms.push(now_ms);
                    }
                }
                self.last_vicare_mode = Some(new_mode);
                let cutoff_ms = now_ms.saturating_sub(HEATING_MODE_START_WINDOW_MS);
                self.heating_mode_start_times_ms
                    .retain(|ts| *ts >= cutoff_ms);
            }
            Some(Confirmation::VicareTarget(value)) => {
                self.vicare_last_target_c = Some(value);
            }
            Some(Confirmation::DhwTarget(_)) => {
                self.ecs_last_transition_ms = Some(now_ms);
            }
            Some(Confirmation::CurveShift) => {
                self.curve_last_shift_change_ms = Some(now_ms);
            }
            Some(Confirmation::CurveSlope) => {
                self.curve_last_slope_change_ms = Some(now_ms);
            }
            Some(Confirmation::TrvTarget(value)) => {
                self.trv_last_set_ms = Some(now_ms);
                self.trv_last_target_c = Some(value);
            }
            Some(Confirmation::ExternalTemperature(value)) => {
                self.trv_last_external_sync_ms = Some(now_ms);
                self.trv_last_external_value = Some(value);
            }
            Some(Confirmation::TrvSensor(_)) => {
                // Both directions (internal <-> external) share one anti-
                // chatter cooldown on select writes.
                self.trv_sensor_mgr.last_select_write_ms = Some(now_ms);
            }
            None => {}
        }
    }

    /// Reject non-finite floats before `serde_json` can serialize them as
    /// `null`. The same check is applied after loading persisted state.
    pub(crate) fn validate_finite(&self) -> Result<(), String> {
        self.thermal.validate_finite()?;
        for (field, value) in [
            ("vicare_last_target_c", self.vicare_last_target_c),
            ("trv_last_target_c", self.trv_last_target_c),
            ("last_trv_battery_pct", self.last_trv_battery_pct),
            ("last_dju", self.last_dju),
            ("last_gas_converter_factor", self.last_gas_converter_factor),
        ] {
            require_optional_finite(field, value)?;
        }
        for (index, sample) in self.temp_samples.iter().enumerate() {
            require_finite(&format!("temp_samples[{index}].temp_c"), sample.temp_c)?;
        }
        for (date, day) in &self.daily_energy {
            for (field, value) in [
                ("total_burner_s", day.total_burner_s),
                ("dhw_burner_s", day.dhw_burner_s),
                ("heat_burner_s", day.heat_burner_s),
                ("estimated_kwh", day.estimated_kwh),
                ("estimated_heat_kwh", day.estimated_heat_kwh),
                ("estimated_dhw_kwh", day.estimated_dhw_kwh),
            ] {
                require_finite(&format!("daily_energy[{date}].{field}"), value)?;
            }
            for (field, value) in [
                ("avg_dju", day.avg_dju),
                ("ref_kwh", day.ref_kwh),
                ("target_kwh", day.target_kwh),
                ("gazpar_kwh", day.gazpar_kwh),
                ("gazpar_m3", day.gazpar_m3),
                ("converter_factor", day.converter_factor),
            ] {
                require_optional_finite(&format!("daily_energy[{date}].{field}"), value)?;
            }
        }
        Ok(())
    }

    pub fn record_temp_sample(&mut self, sample: TempSample) {
        if let Some(existing) = self
            .temp_samples
            .iter_mut()
            .find(|item| item.sensor_key == sample.sensor_key && item.ts_ms == sample.ts_ms)
        {
            existing.temp_c = sample.temp_c;
            return;
        }
        self.temp_samples.push(sample);
        self.temp_samples.sort_by(|a, b| {
            a.sensor_key
                .cmp(&b.sensor_key)
                .then_with(|| a.ts_ms.cmp(&b.ts_ms))
        });
    }

    pub fn daily_mut(&mut self, paris_date: &str, now_ms: i64) -> &mut DailyEnergy {
        self.daily_energy
            .entry(paris_date.to_owned())
            .or_insert_with(|| DailyEnergy::empty(paris_date, now_ms))
    }

    /// Commanded heating-mode starts within the last hour (Lot 3 short-cycle
    /// brake). Counts only timestamps inside the sliding 60-minute window.
    pub fn heating_mode_starts_last_hour(&self, now_ms: i64) -> usize {
        let cutoff_ms = now_ms.saturating_sub(HEATING_MODE_START_WINDOW_MS);
        self.heating_mode_start_times_ms
            .iter()
            .filter(|ts| **ts >= cutoff_ms)
            .count()
    }
}

fn observe_cooldown(slot: &mut Option<i64>, observed_ms: i64) {
    *slot = Some(match *slot {
        Some(cached_ms) => cached_ms.max(observed_ms),
        None => observed_ms,
    });
}

fn require_finite(field: &str, value: f64) -> Result<(), String> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(format!("{field} must be finite"))
    }
}

fn require_optional_finite(field: &str, value: Option<f64>) -> Result<(), String> {
    match value {
        Some(value) => require_finite(field, value),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_engine_state_json_with_temp_samples_deserializes_cleanly() {
        // A pre-Lot-1 payload still carries the full temp_samples array.
        // With no `deny_unknown_fields` and `#[serde(skip)]` on the field,
        // it deserializes without error and the samples are dropped.
        let legacy = r#"{
            "salon_demand": true,
            "temp_samples": [
                {"sensor_key": "outside", "ts_ms": 1000, "temp_c": 5.0},
                {"sensor_key": "salon", "ts_ms": 1000, "temp_c": 19.0}
            ],
            "binary_intervals": []
        }"#;
        let state: EngineState = serde_json::from_str(legacy).expect("legacy JSON must load");
        assert!(state.salon_demand);
        assert!(
            state.temp_samples.is_empty(),
            "temp_samples is skipped on deserialize"
        );
        // The field is never re-serialized into kv_state.
        let serialized = serde_json::to_string(&state).unwrap();
        assert!(
            !serialized.contains("temp_samples"),
            "temp_samples must not be re-serialized: {serialized}"
        );
        // New fields default cleanly when absent from legacy payloads.
        assert_eq!(state.thermal, ThermalState::default());
        assert!(state.heating_mode_start_times_ms.is_empty());
    }

    #[test]
    fn legacy_engine_state_json_without_mold_deserializes_cleanly() {
        // A pre-mold payload has no `mold` key at all: the field defaults
        // instead of failing the whole `kv_state` load.
        let legacy = r#"{"salon_demand": true, "binary_intervals": []}"#;
        let state: EngineState = serde_json::from_str(legacy).expect("legacy JSON must load");
        assert!(state.salon_demand);
        assert_eq!(state.mold, mold::MoldState::default());
        // Roundtrip preserves a populated mold state.
        let mut state = EngineState::default();
        state.mold.chambre.active = true;
        state.mold.chambre.last_alert_ms = Some(1_700_000_000_000);
        let json = serde_json::to_string(&state).unwrap();
        let restored: EngineState = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.mold, state.mold);
    }

    #[test]
    fn legacy_engine_state_json_without_trv_sensor_mgr_deserializes_cleanly() {
        // A pre-Lot-1 payload has no `trv_sensor_mgr` key: the field defaults
        // instead of failing the whole `kv_state` load.
        let legacy = r#"{"salon_demand": true, "binary_intervals": []}"#;
        let state: EngineState = serde_json::from_str(legacy).expect("legacy JSON must load");
        assert_eq!(state.trv_sensor_mgr, TrvSensorManagerState::default());
        // Roundtrip preserves a populated manager state.
        let mut state = EngineState::default();
        state.trv_sensor_mgr.bedroom_valid_since_ms = Some(1_700_000_000_000);
        state.trv_sensor_mgr.fallback_active = true;
        state.trv_sensor_mgr.last_select_write_ms = Some(1_700_000_100_000);
        state.trv_sensor_mgr.last_fallback_alert_ms = Some(1_700_000_200_000);
        let json = serde_json::to_string(&state).unwrap();
        let restored: EngineState = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.trv_sensor_mgr, state.trv_sensor_mgr);
    }

    #[test]
    fn legacy_engine_state_json_without_trv_exercise_deserializes_cleanly() {
        // A pre-Lot-4 payload has no `trv_exercise` key: the field defaults
        // instead of failing the whole `kv_state` load.
        let legacy = r#"{"salon_demand": true, "binary_intervals": []}"#;
        let state: EngineState = serde_json::from_str(legacy).expect("legacy JSON must load");
        assert_eq!(state.trv_exercise, TrvExerciseState::default());
        assert!(!state.trv_exercise.active());
        // Roundtrip preserves a mid-sequence exercise state (restart
        // persistence: the persisted `resume_at_ms` drives the resume).
        let mut state = EngineState::default();
        state.trv_exercise.phase = crate::domain::trv::TrvExercisePhase::Closing {
            resume_at_ms: 1_700_000_020_000,
        };
        state.trv_exercise.last_done_ms = Some(1_700_000_000_000);
        let json = serde_json::to_string(&state).unwrap();
        let restored: EngineState = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.trv_exercise, state.trv_exercise);
        assert!(restored.trv_exercise.active());
    }

    #[test]
    fn legacy_engine_state_json_without_puits_emergency_deserializes_cleanly() {
        // A pre-anti-yoyo payload has no `trv_puits_emergency_*` keys: the
        // fields default instead of failing the whole `kv_state` load.
        let legacy = r#"{"salon_demand": true, "binary_intervals": []}"#;
        let state: EngineState = serde_json::from_str(legacy).expect("legacy JSON must load");
        assert!(!state.trv_puits_emergency_active);
        assert_eq!(state.trv_puits_emergency_since_ms, None);
        // Roundtrip preserves a populated emergency latch.
        let mut state = EngineState::default();
        state.trv_puits_emergency_active = true;
        state.trv_puits_emergency_since_ms = Some(1_700_000_000_000);
        let json = serde_json::to_string(&state).unwrap();
        let restored: EngineState = serde_json::from_str(&json).unwrap();
        assert!(restored.trv_puits_emergency_active);
        assert_eq!(
            restored.trv_puits_emergency_since_ms,
            Some(1_700_000_000_000)
        );
    }

    #[test]
    fn legacy_engine_state_json_without_valid_ts_defaults_to_none() {
        // A pre-outage-safety payload has no `last_*_valid_ts_ms` keys: the
        // fields default to `None` instead of failing the whole `kv_state`
        // load (zero SQLite migration).
        let legacy = r#"{"salon_demand": true, "binary_intervals": [], "last_burner": true}"#;
        let state: EngineState = serde_json::from_str(legacy).expect("legacy JSON must load");
        assert_eq!(state.last_burner, Some(true));
        assert_eq!(state.last_burner_valid_ts_ms, None);
        assert_eq!(state.last_dhw_valid_ts_ms, None);
        // Roundtrip preserves populated values.
        let mut state = EngineState::default();
        state.last_burner_valid_ts_ms = Some(1_700_000_000_000);
        state.last_dhw_valid_ts_ms = Some(1_700_000_060_000);
        let json = serde_json::to_string(&state).unwrap();
        let restored: EngineState = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.last_burner_valid_ts_ms, Some(1_700_000_000_000));
        assert_eq!(restored.last_dhw_valid_ts_ms, Some(1_700_000_060_000));
    }

    #[test]
    fn confirm_trv_sensor_updates_the_select_write_cooldown() {
        use crate::domain::types::{CommandAction, ControlDomain, TrvSensor};
        let now_ms = 1_700_000_000_000;
        let mut state = EngineState::default();
        let external = Command::new(
            ControlDomain::Trv,
            CommandAction::SetTrvSensor(TrvSensor::External),
            "test",
        )
        .with_confirmation(Confirmation::TrvSensor(TrvSensor::External));
        state.confirm(&external, now_ms);
        assert_eq!(state.trv_sensor_mgr.last_select_write_ms, Some(now_ms));
        // Both directions share the same anti-chatter cooldown.
        let internal = Command::new(
            ControlDomain::Trv,
            CommandAction::SetTrvSensor(TrvSensor::Internal),
            "test",
        )
        .with_confirmation(Confirmation::TrvSensor(TrvSensor::Internal));
        state.confirm(&internal, now_ms + 1_000);
        assert_eq!(
            state.trv_sensor_mgr.last_select_write_ms,
            Some(now_ms + 1_000)
        );
    }

    #[test]
    fn engine_state_roundtrip_preserves_thermal_state() {
        let mut state = EngineState::default();
        state.thermal.salon.heat_windows = 9.5;
        state.thermal.salon.fits[3].a11 = 1.25;
        state.thermal.preheat.trigger_room = crate::domain::thermal::TriggerRoom::Chambre;
        state.heating_mode_start_times_ms = vec![1000, 2000];
        state
            .temp_samples
            .push(TempSample::new("outside", 1000, 5.0));
        let json = serde_json::to_string(&state).unwrap();
        assert!(!json.contains("temp_samples"));
        let restored: EngineState = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.thermal.salon.heat_windows, 9.5);
        assert_eq!(restored.thermal.salon.fits[3].a11, 1.25);
        assert_eq!(
            restored.thermal.preheat.trigger_room,
            crate::domain::thermal::TriggerRoom::Chambre
        );
        assert_eq!(restored.heating_mode_start_times_ms, vec![1000, 2000]);
        // Skipped fields do not survive the roundtrip (hydrated from SQLite).
        assert!(restored.temp_samples.is_empty());
        // The persisted payload stays small: no sample array, no window buffer.
        assert!(
            json.len() < 100_000,
            "payload too large: {} bytes",
            json.len()
        );
    }

    #[test]
    fn validate_finite_rejects_non_finite_thermal_fields() {
        let mut state = EngineState::default();
        state.thermal.chambre.fits[0].b1 = f64::NAN;
        assert!(state.validate_finite().is_err());
    }

    fn vicare_mode_command(mode: VicareMode) -> Command {
        Command::new(
            crate::domain::types::ControlDomain::Heating,
            crate::domain::types::CommandAction::SetVicareMode(mode),
            "test",
        )
        .with_confirmation(Confirmation::VicareMode(mode))
    }

    #[test]
    fn confirm_records_commanded_non_heating_to_heating_transition() {
        let now_ms = 1_700_000_000_000;
        let mut state = EngineState {
            last_vicare_mode: Some(VicareMode::Dhw),
            ..EngineState::default()
        };
        state.confirm(&vicare_mode_command(VicareMode::ForcedNormal), now_ms);
        assert_eq!(state.heating_mode_start_times_ms, vec![now_ms]);
        assert_eq!(state.heating_mode_starts_last_hour(now_ms), 1);
        assert_eq!(state.last_vicare_mode, Some(VicareMode::ForcedNormal));
        // Heating -> heating and heating -> non-heating never record.
        state.confirm(
            &vicare_mode_command(VicareMode::DhwAndHeating),
            now_ms + 1_000,
        );
        state.confirm(&vicare_mode_command(VicareMode::Dhw), now_ms + 2_000);
        assert_eq!(state.heating_mode_start_times_ms, vec![now_ms]);
        // A new non-heating -> heating transition records again.
        state.confirm(
            &vicare_mode_command(VicareMode::ForcedNormal),
            now_ms + 3_000,
        );
        assert_eq!(
            state.heating_mode_start_times_ms,
            vec![now_ms, now_ms + 3_000]
        );
        assert_eq!(state.heating_mode_starts_last_hour(now_ms + 3_000), 2);
    }

    #[test]
    fn confirm_never_records_unknown_to_heating_at_boot_or_reconnect() {
        let now_ms = 1_700_000_000_000;
        let mut state = EngineState::default();
        assert_eq!(state.last_vicare_mode, None);
        state.confirm(&vicare_mode_command(VicareMode::ForcedNormal), now_ms);
        assert!(
            state.heating_mode_start_times_ms.is_empty(),
            "Unknown -> Valid(true) is not a commanded start"
        );
        assert_eq!(state.heating_mode_starts_last_hour(now_ms), 0);
    }

    #[test]
    fn confirm_prunes_starts_older_than_one_hour() {
        let now_ms = 1_700_000_000_000;
        let mut state = EngineState {
            last_vicare_mode: Some(VicareMode::Dhw),
            heating_mode_start_times_ms: vec![
                now_ms - 3_600_001,
                now_ms - 3_600_000,
                now_ms - 60_000,
            ],
            ..EngineState::default()
        };
        state.confirm(&vicare_mode_command(VicareMode::ForcedNormal), now_ms);
        // The timestamp exactly at the cutoff survives; older is pruned.
        assert_eq!(
            state.heating_mode_start_times_ms,
            vec![now_ms - 3_600_000, now_ms - 60_000, now_ms]
        );
        // The sliding-window helper ignores anything older than 60 min.
        assert_eq!(state.heating_mode_starts_last_hour(now_ms), 3);
        assert_eq!(state.heating_mode_starts_last_hour(now_ms + 60_001), 2);
        assert_eq!(state.heating_mode_starts_last_hour(now_ms + 3_600_001), 0);
    }

    #[test]
    fn both_room_sensors_lost_requires_both_rooms_invalid() {
        // Both valid -> false.
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(19.0),
            salon_temperature: SensorReading::Valid(18.0),
            ..WorldSnapshot::default()
        };
        assert!(!snapshot.both_room_sensors_lost());
        // Exactly one invalid -> false (kills `&&` -> `||` and each deleted `!`).
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Unknown,
            salon_temperature: SensorReading::Valid(18.0),
            ..WorldSnapshot::default()
        };
        assert!(!snapshot.both_room_sensors_lost());
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(19.0),
            salon_temperature: SensorReading::Unavailable,
            ..WorldSnapshot::default()
        };
        assert!(!snapshot.both_room_sensors_lost());
        // Both invalid -> true (kills the return-value swaps).
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Unknown,
            salon_temperature: SensorReading::ParseError("bad".to_owned()),
            ..WorldSnapshot::default()
        };
        assert!(snapshot.both_room_sensors_lost());
    }

    #[test]
    fn any_frost_risk_boundary_is_strictly_below_eight_degrees() {
        // Exactly 8.0 on either sensor is NOT a frost risk (`<` is strict).
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(8.0),
            ..WorldSnapshot::default()
        };
        assert!(!snapshot.any_frost_risk());
        let snapshot = WorldSnapshot {
            salon_temperature: SensorReading::Valid(8.0),
            ..WorldSnapshot::default()
        };
        assert!(!snapshot.any_frost_risk());
        // Just below 8.0 on either sensor -> true.
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(7.999),
            ..WorldSnapshot::default()
        };
        assert!(snapshot.any_frost_risk());
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(20.0),
            salon_temperature: SensorReading::Valid(0.0),
            ..WorldSnapshot::default()
        };
        assert!(snapshot.any_frost_risk());
        // No valid sensor at all -> false.
        assert!(!WorldSnapshot::default().any_frost_risk());
    }

    #[test]
    fn observe_ha_transitions_imports_every_observed_value() {
        let now_ms = 1_700_000_000_000;
        let mut state = EngineState::default();
        let snapshot = WorldSnapshot {
            vicare_last_mode_change_ms: SensorReading::Valid(now_ms - 5_000),
            trv_last_set_ms: SensorReading::Valid(now_ms - 4_000),
            curve_last_shift_change_ms: SensorReading::Valid(now_ms - 3_000),
            curve_last_slope_change_ms: SensorReading::Valid(now_ms - 2_000),
            vicare_temperature: SensorReading::Valid(19.5),
            trv_temperature: SensorReading::Valid(18.5),
            vicare_mode: SensorReading::Valid(VicareMode::Dhw),
            trv_external_input: SensorReading::Valid(17.6),
            ..WorldSnapshot::default()
        };
        state.observe_ha_transitions(&snapshot);
        assert_eq!(state.vicare_last_mode_change_ms, Some(now_ms - 5_000));
        assert_eq!(state.trv_last_set_ms, Some(now_ms - 4_000));
        assert_eq!(state.curve_last_shift_change_ms, Some(now_ms - 3_000));
        assert_eq!(state.curve_last_slope_change_ms, Some(now_ms - 2_000));
        assert_eq!(state.vicare_last_target_c, Some(19.5));
        assert_eq!(state.trv_last_target_c, Some(18.5));
        assert_eq!(state.last_vicare_mode, Some(VicareMode::Dhw));
        assert_eq!(state.trv_last_external_value, Some(18));
    }

    #[test]
    fn observe_ha_transitions_seeds_house_empty_only_on_zero_zone_home() {
        let now_ms = 1_700_000_000_000;
        // zone_home == 0 with no prior state: house_empty_since_ms is imported.
        let mut state = EngineState::default();
        let snapshot = WorldSnapshot {
            zone_home: SensorReading::Valid(0),
            house_empty_since_ms: SensorReading::Valid(now_ms - 60_000),
            ..WorldSnapshot::default()
        };
        state.observe_ha_transitions(&snapshot);
        assert_eq!(state.house_empty_since_ms, Some(now_ms - 60_000));
        // zone_home != 0: nothing is imported (kills `==` -> `!=`).
        let mut state = EngineState::default();
        let snapshot = WorldSnapshot {
            zone_home: SensorReading::Valid(2),
            house_empty_since_ms: SensorReading::Valid(now_ms - 60_000),
            ..WorldSnapshot::default()
        };
        state.observe_ha_transitions(&snapshot);
        assert_eq!(state.house_empty_since_ms, None);
        // Prior state blocks the import even at zone_home == 0.
        let mut state = EngineState {
            house_empty_since_ms: Some(now_ms - 120_000),
            ..EngineState::default()
        };
        let snapshot = WorldSnapshot {
            zone_home: SensorReading::Valid(0),
            house_empty_since_ms: SensorReading::Valid(now_ms - 60_000),
            ..WorldSnapshot::default()
        };
        state.observe_ha_transitions(&snapshot);
        assert_eq!(state.house_empty_since_ms, Some(now_ms - 120_000));
    }

    #[test]
    fn observe_cooldown_takes_the_max_of_cached_and_observed() {
        // Empty slot -> observed value.
        let mut slot = None;
        observe_cooldown(&mut slot, 1_000);
        assert_eq!(slot, Some(1_000));
        // Cached newer than observed: keeps the cached value.
        let mut slot = Some(5_000);
        observe_cooldown(&mut slot, 3_000);
        assert_eq!(slot, Some(5_000));
        // Observed newer than cached: takes the observed value.
        let mut slot = Some(3_000);
        observe_cooldown(&mut slot, 5_000);
        assert_eq!(slot, Some(5_000));
    }
}
