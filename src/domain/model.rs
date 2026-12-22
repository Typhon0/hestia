use super::types::{
    BinaryInterval, Command, Confirmation, DailyEnergy, EcsState, GazparDay, SensorReading,
    TempSample, ValveLockState, VicareMode,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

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
}

impl Default for DomainConfig {
    fn default() -> Self {
        Self {
            puits_normal_enabled: false,
            corrected_metrics: true,
            control_domains: BTreeSet::new(),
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
    pub temp_samples: Vec<TempSample>,

    pub binary_intervals: Vec<BinaryInterval>,
    pub last_burner: Option<bool>,
    pub last_dhw_charging: Option<bool>,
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
            binary_intervals: Vec::new(),
            last_burner: None,
            last_dhw_charging: None,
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
            Some(Confirmation::VicareMode) => {
                self.vicare_last_mode_change_ms = Some(now_ms);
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
            None => {}
        }
    }

    /// Reject non-finite floats before `serde_json` can serialize them as
    /// `null`. The same check is applied after loading persisted state.
    pub(crate) fn validate_finite(&self) -> Result<(), String> {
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
