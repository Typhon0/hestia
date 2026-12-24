#![allow(dead_code)]

use chrono::{DateTime, NaiveDate, NaiveDateTime, NaiveTime, TimeZone, Utc};
use chrono_tz::Europe::Paris;
use hestia::domain::engine::{evaluate, EngineOutput};
use hestia::domain::model::{DomainConfig, EngineState, WorldSnapshot};
use hestia::domain::types::{Command, CommandAction, DomainEvent, SensorReading, VicareMode};

pub fn valid<T>(value: T) -> SensorReading<T> {
    SensorReading::Valid(value)
}

pub fn utc_ms(value: &str) -> i64 {
    DateTime::parse_from_rfc3339(value)
        .unwrap()
        .with_timezone(&Utc)
        .timestamp_millis()
}

pub fn paris_ms(date: &str, time: &str) -> i64 {
    let date = NaiveDate::parse_from_str(date, "%Y-%m-%d").unwrap();
    let time = NaiveTime::parse_from_str(time, "%H:%M:%S").unwrap();
    let local = NaiveDateTime::new(date, time);
    Paris
        .from_local_datetime(&local)
        .single()
        .unwrap()
        .timestamp_millis()
}

pub fn base_snapshot() -> WorldSnapshot {
    WorldSnapshot {
        heating_state: valid("heat".to_owned()),
        vicare_mode: valid(VicareMode::ForcedNormal),
        vicare_temperature: valid(19.0),
        dhw_target: valid(10.0),
        normal_temperature: valid(19.0),
        curve_shift: valid(4.0),
        curve_slope: valid(1.2),
        outside_temperature: valid(5.0),
        supply_temperature: valid(45.0),
        boiler_temperature: valid(40.0),
        burner_modulation: valid(30.0),
        dhw_storage_temperature: valid(50.0),
        burner: valid(false),
        dhw_charging: valid(false),
        circulation_pump: valid(true),
        frost_protection: valid(false),
        bedroom_temperature: valid(19.0),
        salon_temperature: valid(19.0),
        bedroom_humidity: SensorReading::Unknown,
        salon_humidity: SensorReading::Unknown,
        bedroom_battery: valid(100.0),
        salon_battery: valid(100.0),
        trv_temperature: valid(25.0),
        trv_current_temperature: valid(25.0),
        trv_hvac_state: valid("heat".to_owned()),
        trv_voltage: valid(3000.0),
        trv_battery: valid(100.0),
        trv_calibrated: valid(true),
        trv_valve_alarm: valid(false),
        trv_sensor: valid("internal".to_owned()),
        trv_external_input: valid(0.0),
        window_detection: valid(false),
        zone_home: valid(1),
        schedule_salon: valid(true),
        schedule_bedroom: valid(true),
        absence_forced: valid(false),
        ecs_weekend_absent: valid(true),
        curve_autotuning_enabled: valid(true),
        degraded_mode: valid(false),
        watchdog_active: valid(false),
        security_valve_locked: valid(false),
        ecs_rattrapage_legionelle: valid(false),
        ecs_rattrapage_matinal_requis: valid(false),
        return_expected_ms: SensorReading::Unknown,
        house_empty_since_ms: SensorReading::Unknown,
        vicare_last_mode_change_ms: SensorReading::Unknown,
        trv_last_set_ms: SensorReading::Unknown,
        curve_last_shift_change_ms: SensorReading::Unknown,
        curve_last_slope_change_ms: SensorReading::Unknown,
        heating_chambre_sleep: valid(17.0),
        heating_chambre_eco: valid(16.0),
        heating_chambre_away: valid(14.0),
        heating_salon_day: valid(19.0),
        heating_salon_evening: valid(19.0),
        heating_salon_night: valid(17.0),
        heating_salon_away: valid(16.0),
        heating_salon_away_short: valid(18.0),
        gaz_price_kwh: valid(0.1013),
        dju_base_temperature: valid(18.0),
        gaz_converter_factor: valid(10.55),
        gazpar_daily: valid(Vec::new()),
        gazpar_temperature: valid(5.0),
        gaz_kwh_jour: valid(0.0),
        gaz_kwh_hier: SensorReading::Unknown,
        gaz_kwh_avant_hier: SensorReading::Unknown,
        gaz_kwh_j_3: SensorReading::Unknown,
        gaz_kwh_mois: valid(0.0),
        gaz_kwh_annee: valid(0.0),
        dhw_burner_h_today: valid(0.0),
        ha_trend_sample_count: valid(3),
        salon_target_observed: valid(19.0),
        bedroom_target_observed: valid(17.0),
        sun_elevation_deg: SensorReading::Unknown,
        weather_cloud_coverage: SensorReading::Unknown,
        weather_condition: SensorReading::Unknown,
        hourly_forecast: Vec::new(),
    }
}

pub fn evaluate_at(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    now_ms: i64,
    events: &[DomainEvent],
) -> EngineOutput {
    evaluate(snapshot, state, now_ms, &DomainConfig::default(), events)
}

pub fn actions(output: &EngineOutput) -> Vec<&CommandAction> {
    output
        .commands
        .iter()
        .map(|command| &command.action)
        .collect()
}

pub fn commands_for(
    output: &EngineOutput,
    domain: hestia::domain::types::ControlDomain,
) -> Vec<&Command> {
    output
        .commands
        .iter()
        .filter(|command| command.domain == domain)
        .collect()
}

pub fn has_action(output: &EngineOutput, predicate: impl Fn(&CommandAction) -> bool) -> bool {
    output
        .commands
        .iter()
        .any(|command| predicate(&command.action))
}

pub fn sensor<'a>(
    output: &'a EngineOutput,
    entity_id: &str,
) -> Option<&'a hestia::domain::types::SensorValue> {
    output
        .sensors
        .iter()
        .find(|sensor| sensor.entity_id == entity_id)
}
