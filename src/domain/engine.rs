use super::model::{DomainConfig, EngineState, WorldSnapshot};
use super::types::{
    Alert, Command, DomainEvent, SensorReading, SensorValue, ShadowDiff, TempSample,
};
use super::{aeration, curve, ecs, gas, heating, mold, telemetry, thermal, trv};
use std::collections::HashMap;

/// Result of one deterministic evaluation. No network, clock, or database is
/// accessed while producing this value.
#[derive(Debug, Clone)]
pub struct EngineOutput {
    pub state: EngineState,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
    pub shadow_diffs: Vec<ShadowDiff>,
    /// Inserted or updated samples since the input state, keyed exactly once.
    pub new_temp_samples: Vec<TempSample>,
}

pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    now_ms: i64,
    config: &DomainConfig,
    events: &[DomainEvent],
) -> EngineOutput {
    let mut next = state.clone();
    next.observe_ha_transitions(snapshot);

    let aeration = aeration::evaluate(snapshot, &mut next, now_ms);
    let telemetry =
        telemetry::evaluate_with_metrics(snapshot, &mut next, now_ms, config.corrected_metrics);
    // UI thermal resets are consumed before the Lot 2 context is built so
    // the same tick observes the clean state (the context reads the models
    // for the adaptive preheat plan).
    for event in events {
        match event {
            DomainEvent::ResetThermalSalon => next.thermal.reset_room(thermal::ThermalRoom::Salon),
            DomainEvent::ResetThermalChambre => {
                next.thermal.reset_room(thermal::ThermalRoom::Chambre)
            }
            _ => {}
        }
    }
    // Lot 2: pre-compute the coordinated thermal context (adaptive preheat
    // plan, models, simulation weather) before the heating pass consumes it.
    let thermal_context = thermal::build_context(snapshot, &next, now_ms, config);
    let previous_zone_home = next.last_zone_home;
    let heating = heating::evaluate_with_thermal(
        snapshot,
        &mut next,
        now_ms,
        aeration.chambre_active,
        aeration.salon_active,
        &thermal_context,
    );
    let heating_active = heating
        .desired_mode
        .map(|mode| mode.is_heating())
        .or_else(|| snapshot.heating_active());
    // Heating updates observed presence for its own decisions. Restore the
    // prior sample so TRV can still recognize a homecoming edge, then TRV
    // records the current sample itself.
    next.last_zone_home = previous_zone_home;
    let trv = trv::evaluate_with_config(
        snapshot,
        &mut next,
        now_ms,
        heating.bedroom_target,
        heating_active,
        aeration.chambre_active,
        telemetry.starts_last_hour,
        events,
        config,
    );
    let curve = curve::evaluate(
        snapshot,
        &mut next,
        now_ms,
        heating.salon_target,
        heating_active,
    );
    let ecs = ecs::evaluate(
        snapshot,
        &mut next,
        now_ms,
        events,
        telemetry.dhw_burner_h_today,
    );
    let gas = gas::evaluate_with_metrics(
        snapshot,
        &mut next,
        now_ms,
        &telemetry,
        heating.salon_target,
        heating.bedroom_target,
        config.corrected_metrics,
    );
    // Lot 1: shadow-only thermal learning. Runs after every regulating
    // domain and never alters their decisions. Lot 2: the same pass feeds
    // the trackers/sensors from the pre-computed context.
    let thermal = thermal::evaluate(
        snapshot,
        &mut next,
        now_ms,
        config,
        &heating,
        &aeration,
        &thermal_context,
    );
    // DIN 4108-2 mold risk monitoring: shadow-only, zero commands, runs
    // after every regulating domain and never alters their decisions.
    let mold = mold::evaluate(snapshot, &mut next, now_ms, config);

    let shadow_diffs = build_shadow_diffs(snapshot, &heating, &trv, &curve, &ecs);

    let mut commands = Vec::new();
    let mut alerts = Vec::new();
    let mut sensors = Vec::new();
    commands.extend(aeration.commands);
    commands.extend(telemetry.commands);
    commands.extend(heating.commands);
    commands.extend(trv.commands);
    commands.extend(curve.commands);
    commands.extend(ecs.commands);
    commands.extend(gas.commands);
    commands.extend(thermal.commands);
    alerts.extend(aeration.alerts);
    alerts.extend(telemetry.alerts);
    alerts.extend(heating.alerts);
    alerts.extend(trv.alerts);
    alerts.extend(curve.alerts);
    alerts.extend(ecs.alerts);
    alerts.extend(gas.alerts);
    alerts.extend(thermal.alerts);
    alerts.extend(mold.alerts);
    sensors.extend(aeration.sensors);
    sensors.extend(telemetry.sensors);
    sensors.extend(heating.sensors);
    sensors.extend(trv.sensors);
    sensors.extend(curve.sensors);
    sensors.extend(ecs.sensors);
    sensors.extend(gas.sensors);
    sensors.extend(thermal.sensors);
    sensors.extend(mold.sensors);

    let unique_sensors = dedup_sensors(sensors);
    let new_temp_samples = dirty_temp_samples(state, &next);
    next.last_evaluation_ms = Some(now_ms);

    EngineOutput {
        state: next,
        commands,
        alerts,
        sensors: unique_sensors,
        shadow_diffs,
        new_temp_samples,
    }
}

/// Return inserted and updated samples without comparing every pair of rows.
/// Duplicate keys collapse to their final value and deletions are not emitted.
fn dirty_temp_samples(previous: &EngineState, current: &EngineState) -> Vec<TempSample> {
    let previous: HashMap<(&str, i64), f64> = previous
        .temp_samples
        .iter()
        .map(|sample| ((sample.sensor_key.as_str(), sample.ts_ms), sample.temp_c))
        .collect();
    let mut indices = HashMap::new();
    let mut dirty = Vec::new();
    for sample in &current.temp_samples {
        let key = (sample.sensor_key.as_str(), sample.ts_ms);
        if previous.get(&key) == Some(&sample.temp_c) {
            continue;
        }
        if let Some(&index) = indices.get(&key) {
            dirty[index] = sample.clone();
        } else {
            indices.insert(key, dirty.len());
            dirty.push(sample.clone());
        }
    }
    dirty
}

/// Keep first-seen entity order, last value wins, and later attributes merge.
fn dedup_sensors(sensors: Vec<SensorValue>) -> Vec<SensorValue> {
    let mut unique: Vec<SensorValue> = Vec::with_capacity(sensors.len());
    let mut indices: HashMap<String, usize> = HashMap::with_capacity(sensors.len());
    for sensor in sensors {
        if let Some(&index) = indices.get(&sensor.entity_id) {
            let existing = &mut unique[index];
            existing.value = sensor.value;
            existing.attributes.extend(sensor.attributes);
        } else {
            indices.insert(sensor.entity_id.clone(), unique.len());
            unique.push(sensor);
        }
    }
    unique
}

fn build_shadow_diffs(
    snapshot: &WorldSnapshot,
    heating: &heating::HeatingDecision,
    trv: &trv::TrvDecision,
    curve: &curve::CurveDecision,
    ecs: &ecs::EcsDecision,
) -> Vec<ShadowDiff> {
    let mut diffs = Vec::new();
    let vicare_target_valid = snapshot.vicare_temperature.is_valid();
    if !vicare_target_valid {
        diffs.push(ShadowDiff {
            subject: "vicare_target".to_owned(),
            rust_value: heating.vicare_target.map(|value| value.to_string()),
            ha_live_value: None,
            diverged: false,
            reason: Some("ha_vicare_target_null_suppressed".to_owned()),
        });
    }
    let mut push = |subject: &str, rust: Option<f64>, ha: &SensorReading<f64>| {
        let ha_value = ha.valid().copied();
        let diverged = match (rust, ha_value) {
            (Some(left), Some(right)) => (left - right).abs() > 0.05,
            (Some(_), None) => true,
            (None, _) => false,
        };
        if diverged {
            diffs.push(ShadowDiff {
                subject: subject.to_owned(),
                rust_value: rust.map(|value| value.to_string()),
                ha_live_value: ha_value.map(|value| value.to_string()),
                diverged,
                reason: Some("shadow comparison".to_owned()),
            });
        }
    };
    if vicare_target_valid {
        push(
            "vicare_target",
            heating.vicare_target,
            &snapshot.vicare_temperature,
        );
    }
    push(
        "salon_target",
        heating.salon_target,
        &snapshot.salon_target_observed,
    );
    push(
        "bedroom_target",
        heating.bedroom_target,
        &snapshot.bedroom_target_observed,
    );
    push("trv_target", trv.desired_target, &snapshot.trv_temperature);
    push("curve_shift", curve.desired_shift, &snapshot.curve_shift);
    push("ecs_target", ecs.target_c, &snapshot.dhw_target);
    diffs
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::TempSample;

    #[test]
    fn lot3_dirty_temp_samples_emit_inserts_and_updates_exactly_once() {
        let now_ms = 1_700_000_000_000;
        let mut previous = EngineState::default();
        previous
            .temp_samples
            .push(TempSample::new("chambre", now_ms, 20.0));
        previous
            .temp_samples
            .push(TempSample::new("outside", now_ms, 1.0));
        previous
            .temp_samples
            .push(TempSample::new("salon", now_ms - 1_000, 18.0));
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(20.0),
            salon_temperature: SensorReading::Valid(19.0),
            outside_temperature: SensorReading::Valid(5.0),
            burner: SensorReading::Valid(false),
            dhw_charging: SensorReading::Valid(false),
            ..WorldSnapshot::default()
        };

        let output = evaluate(&snapshot, &previous, now_ms, &DomainConfig::default(), &[]);

        assert_eq!(output.new_temp_samples.len(), 2);
        assert!(output
            .new_temp_samples
            .iter()
            .all(|sample| sample.sensor_key != "chambre"));
        assert!(output.new_temp_samples.iter().any(|sample| {
            sample.sensor_key == "salon" && sample.ts_ms == now_ms && sample.temp_c == 19.0
        }));
        let outside: Vec<_> = output
            .new_temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == "outside")
            .collect();
        assert_eq!(outside.len(), 1, "aeration and gas both record outside");
        assert_eq!(outside[0].ts_ms, now_ms);
        assert_eq!(outside[0].temp_c, 5.0);

        let second = evaluate(
            &snapshot,
            &output.state,
            now_ms + 1_000,
            &DomainConfig::default(),
            &[],
        );
        assert_eq!(second.new_temp_samples.len(), 3);
        assert!(second
            .new_temp_samples
            .iter()
            .all(|sample| sample.ts_ms == now_ms + 1_000));
    }

    #[test]
    fn lot3_sensor_dedup_preserves_first_order_last_values_and_attribute_merges() {
        let sensors = vec![
            SensorValue::new("sensor.a", "first")
                .with_attribute("shared", "old")
                .with_attribute("a_only", 1),
            SensorValue::new("sensor.b", "first-b").with_attribute("b_key", 1),
            SensorValue::new("sensor.a", "last")
                .with_attribute("shared", "new")
                .with_attribute("a_later", 2),
            SensorValue::new("sensor.c", "only-c"),
            SensorValue::new("sensor.b", "last-b").with_attribute("b_key", 3),
        ];

        let unique = dedup_sensors(sensors);

        let ids: Vec<_> = unique
            .iter()
            .map(|sensor| sensor.entity_id.as_str())
            .collect();
        assert_eq!(ids, ["sensor.a", "sensor.b", "sensor.c"]);
        assert_eq!(unique[0].value, "last");
        assert_eq!(unique[1].value, "last-b");
        assert_eq!(unique[2].value, "only-c");
        assert_eq!(
            unique[0]
                .attributes
                .get("shared")
                .and_then(|value| value.as_str()),
            Some("new")
        );
        assert!(unique[0].attributes.contains_key("a_only"));
        assert!(unique[0].attributes.contains_key("a_later"));
        assert_eq!(
            unique[1]
                .attributes
                .get("b_key")
                .and_then(|value| value.as_u64()),
            Some(3)
        );
        assert!(dedup_sensors(Vec::new()).is_empty());
    }

    #[test]
    fn lot2_schedule_mode_matches_shadow_until_models_are_learned() {
        use crate::domain::types::{SensorReading, ThermalControlMode, VicareMode};

        fn valid<T>(value: T) -> SensorReading<T> {
            SensorReading::Valid(value)
        }

        let now_ms = 1_700_000_000_000;
        let snapshot = WorldSnapshot {
            heating_state: valid("off".to_owned()),
            vicare_mode: valid(VicareMode::Dhw),
            vicare_temperature: valid(19.0),
            bedroom_temperature: valid(18.0),
            salon_temperature: valid(18.0),
            outside_temperature: valid(5.0),
            zone_home: valid(0),
            house_empty_since_ms: valid(now_ms - 5 * 3_600_000),
            return_expected_ms: valid(now_ms + 2 * 3_600_000),
            schedule_salon: valid(true),
            schedule_bedroom: valid(true),
            heating_salon_day: valid(19.0),
            heating_salon_evening: valid(19.0),
            heating_salon_night: valid(17.0),
            heating_chambre_sleep: valid(17.0),
            heating_chambre_eco: valid(16.0),
            heating_chambre_away: valid(14.0),
            heating_salon_away: valid(16.0),
            heating_salon_away_short: valid(18.0),
            ..WorldSnapshot::default()
        };
        let state = EngineState {
            last_zone_home: Some(0),
            house_empty_since_ms: Some(now_ms - 5 * 3_600_000),
            ..EngineState::default()
        };
        let shadow_config = DomainConfig::default();
        let schedule_config = DomainConfig {
            thermal_control_mode: ThermalControlMode::Schedule,
            ..DomainConfig::default()
        };

        let shadow = evaluate(&snapshot, &state, now_ms, &shadow_config, &[]);
        let schedule = evaluate(&snapshot, &state, now_ms, &schedule_config, &[]);

        // Unlearned models: the coordinated window falls back to the fixed
        // 3 h, so regulation and published sensors are identical.
        assert_eq!(shadow.commands, schedule.commands);
        assert_eq!(shadow.sensors, schedule.sensors);
        // The only state difference: Schedule latches the preheat episode.
        assert_eq!(shadow.state.preheat_latched_return_ms, None);
        assert_eq!(
            schedule.state.preheat_latched_return_ms,
            Some(now_ms + 2 * 3_600_000)
        );
        assert!(!schedule.state.salon_optimal_stop_active);
        assert!(!schedule.state.chambre_optimal_stop_active);
    }

    /// Build an `EngineState` whose salon model is learned from a synthetic
    /// 52 h ground truth (h = 6, c = 0.03, k = 0.35, tau = 45, tau_off = 90),
    /// ending in a 5 h idle stretch so the selected candidate's `q_now` is
    /// near zero.
    fn learned_salon_state() -> EngineState {
        use crate::domain::thermal::{q_after, RoomObservation};

        let start_ms = 1_700_000_000_000_i64;
        let mut state = EngineState::default();
        let (mut t, mut q, mut thermo) = (18.0_f64, 0.0_f64, false);
        for minute in 0..52 * 60_i64 {
            let hour = (minute % 1440) as f64 / 60.0;
            let enabled = (5.0..9.0).contains(&hour) || (17.0..23.0).contains(&hour);
            let u = if !enabled {
                thermo = false;
                0.0
            } else if t < 18.8 {
                thermo = true;
                1.0
            } else if t > 19.2 {
                thermo = false;
                0.0
            } else if thermo {
                1.0
            } else {
                0.0
            };
            let t_out = 5.0 + 3.0 * (2.0 * std::f64::consts::PI * minute as f64 / 1440.0).sin();
            let (q_next, q_avg) = q_after(q, u, 1.0, 45.0, 90.0);
            t += ((6.0 - 0.03 * t_out) * q_avg - 0.35 * (t - t_out)) / 60.0;
            q = q_next;
            if minute % 5 == 0 {
                state.thermal.salon.observe(
                    start_ms + minute * 60_000,
                    RoomObservation {
                        temp_c: Some(t),
                        outdoor_c: Some(t_out),
                        sun: 0.0,
                        u: Some(u),
                        disturbed: false,
                    },
                );
            }
        }
        assert!(state.thermal.salon.learned(), "synthetic run must learn");
        assert!(
            state.thermal.salon.model().is_some(),
            "a candidate must be selected"
        );
        state
    }

    #[test]
    fn lot3_inertia_brake_uses_commanded_mode_starts_not_raw_burner_cycling() {
        use crate::domain::types::{BinaryInterval, IntervalKind, ThermalControlMode, VicareMode};

        fn valid<T>(value: T) -> SensorReading<T> {
            SensorReading::Valid(value)
        }

        // 2023-11-16T12:13:20Z = 13:13 Europe/Paris: day target applies,
        // well after the synthetic learning window.
        let start_ms = 1_700_000_000_000_i64;
        let now_ms = start_ms + 62 * 3_600_000;
        let config = DomainConfig {
            thermal_control_mode: ThermalControlMode::Full,
            ..DomainConfig::default()
        };
        // Present, salon idle inside the day band [18.6, 19.0), boiler off.
        let snapshot = WorldSnapshot {
            heating_state: valid("off".to_owned()),
            vicare_mode: valid(VicareMode::Dhw),
            vicare_temperature: valid(19.0),
            salon_temperature: valid(18.8),
            bedroom_temperature: valid(19.0),
            outside_temperature: valid(5.0),
            dhw_charging: valid(false),
            zone_home: valid(1),
            schedule_salon: valid(true),
            schedule_bedroom: valid(true),
            heating_salon_day: valid(19.0),
            heating_salon_evening: valid(19.0),
            heating_salon_night: valid(17.0),
            heating_chambre_sleep: valid(17.0),
            heating_chambre_eco: valid(16.0),
            heating_chambre_away: valid(14.0),
            heating_salon_away: valid(16.0),
            heating_salon_away_short: valid(18.0),
            ..WorldSnapshot::default()
        };
        let base_state = |mode_starts: Vec<i64>| {
            let mut state = learned_salon_state();
            state.last_zone_home = Some(1);
            state.heating_stopped_ms = Some(now_ms - 30 * 60_000);
            state.vicare_last_mode_change_ms = Some(now_ms - 30 * 60_000);
            state.heating_mode_start_times_ms = mode_starts;
            // Raw burner cycling: 8 ignitions in the last hour (production
            // median is 7/h) — none of them commanded mode starts.
            state.binary_intervals = (0..8)
                .map(|i| BinaryInterval::new(IntervalKind::Burner, now_ms - (50 - i * 5) * 60_000))
                .collect();
            state
        };
        let sensor_attr = |output: &EngineOutput, entity: &str, key: &str| {
            output
                .sensors
                .iter()
                .find(|sensor| sensor.entity_id == entity)
                .and_then(|sensor| sensor.attributes.get(key))
                .and_then(|value| value.as_str())
                .map(str::to_owned)
        };

        // 8 raw burner starts/h but 0 commanded mode starts: the inertia
        // start is NOT blocked (the brake never reads the burner count).
        let output = evaluate(&snapshot, &base_state(Vec::new()), now_ms, &config, &[]);
        assert!(output.sensors.iter().any(|sensor| sensor.entity_id
            == "sensor.vitrocrossal_allumages_derniere_heure"
            && sensor.value == "8"));
        assert!(output.state.salon_demand, "inertia start actuated in Full");
        assert_eq!(
            sensor_attr(
                &output,
                "sensor.hestia_preheat_estimate",
                "inertia_shadow_decision"
            ),
            Some("start".to_owned())
        );

        // 2 commanded mode starts in the hour: the same scenario is blocked
        // at the decision level, whatever the burner count says.
        let output = evaluate(
            &snapshot,
            &base_state(vec![now_ms - 10 * 60_000, now_ms - 20 * 60_000]),
            now_ms,
            &config,
            &[],
        );
        assert!(!output.state.salon_demand, "brake keeps the demand off");
        assert_eq!(
            sensor_attr(
                &output,
                "sensor.hestia_preheat_estimate",
                "inertia_shadow_decision"
            ),
            Some("inertia_blocked_short_cycle".to_owned())
        );
    }

    #[test]
    fn mold_domain_emits_zero_commands_and_only_configured_room_sensors() {
        let now_ms = 1_700_000_000_000;
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(16.0),
            bedroom_humidity: SensorReading::Valid(65.0),
            salon_temperature: SensorReading::Valid(16.0),
            salon_humidity: SensorReading::Valid(65.0),
            outside_temperature: SensorReading::Valid(0.0),
            ..WorldSnapshot::default()
        };

        // No humidity entity configured: no mold sensor at all.
        let unconfigured = evaluate(
            &snapshot,
            &EngineState::default(),
            now_ms,
            &DomainConfig::default(),
            &[],
        );
        assert!(
            unconfigured.sensors.iter().all(|sensor| {
                !sensor.entity_id.contains("mold_risk")
                    && !sensor.entity_id.contains("surface_humidity")
            }),
            "unconfigured rooms must emit no mold sensor"
        );

        // Both rooms configured: the four mold sensors appear, and the mold
        // domain adds zero command (identical command sets either way).
        let config = DomainConfig {
            chambre_humidity_configured: true,
            salon_humidity_configured: true,
            ..DomainConfig::default()
        };
        let configured = evaluate(&snapshot, &EngineState::default(), now_ms, &config, &[]);
        assert_eq!(
            unconfigured.commands, configured.commands,
            "the mold domain must never emit a command"
        );
        for entity_id in [
            "sensor.hestia_chambre_surface_humidity",
            "sensor.hestia_salon_surface_humidity",
            "binary_sensor.hestia_chambre_mold_risk",
            "binary_sensor.hestia_salon_mold_risk",
        ] {
            assert!(
                configured
                    .sensors
                    .iter()
                    .any(|sensor| sensor.entity_id == entity_id),
                "missing mold sensor {entity_id}"
            );
        }
    }

    /// Build the four decision structs with only `salon_target` set, and a
    /// snapshot whose only valid reading is `salon_target_observed`, so the
    /// shadow comparison exercises exactly one `(Some, Some)` pair.
    fn salon_shadow_diffs(rust_target: Option<f64>, ha_observed: f64) -> Vec<ShadowDiff> {
        let snapshot = WorldSnapshot {
            salon_target_observed: SensorReading::Valid(ha_observed),
            ..WorldSnapshot::default()
        };
        let heating = heating::HeatingDecision {
            salon_target: rust_target,
            bedroom_target: None,
            salon_demand: false,
            bedroom_demand: false,
            absence_tier: None,
            desired_mode: None,
            vicare_target: None,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
            inertia_decision: None,
            reason: heating::HeatingReason::Unknown,
            blocked_until_ms: None,
        };
        let trv = trv::TrvDecision {
            desired_target: None,
            anomaly_active: false,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
        };
        let curve = curve::CurveDecision {
            desired_shift: None,
            recommended_flow: None,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
        };
        let ecs = ecs::EcsDecision {
            target_c: None,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
        };
        build_shadow_diffs(&snapshot, &heating, &trv, &curve, &ecs)
            .into_iter()
            .filter(|diff| diff.subject == "salon_target")
            .collect()
    }

    #[test]
    fn lot2_shadow_diff_divergence_threshold_is_strictly_above_0_05() {
        // |rust - ha| exactly 0.05: NOT diverged (`>` is strict). Kills the
        // `>` -> `>=` and `>` -> `==` mutants at engine.rs:213.
        assert!(salon_shadow_diffs(Some(0.05), 0.0).is_empty());
        // Just below the threshold: NOT diverged. Kills `>` -> `<`.
        assert!(salon_shadow_diffs(Some(0.04), 0.0).is_empty());
        // Just above the threshold: diverged.
        let diffs = salon_shadow_diffs(Some(0.06), 0.0);
        assert_eq!(diffs.len(), 1);
        assert!(diffs[0].diverged);
        // Equal values: difference is exactly 0.0, NOT diverged. Kills the
        // `-` -> `+` (20.0) and `-` -> `/` (1.0) mutants at engine.rs:213.
        assert!(salon_shadow_diffs(Some(10.0), 10.0).is_empty());
        // Rust target present but HA reading invalid: always diverged.
        let snapshot = WorldSnapshot::default();
        let heating = heating::HeatingDecision {
            salon_target: Some(19.0),
            bedroom_target: None,
            salon_demand: false,
            bedroom_demand: false,
            absence_tier: None,
            desired_mode: None,
            vicare_target: None,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
            inertia_decision: None,
            reason: heating::HeatingReason::Unknown,
            blocked_until_ms: None,
        };
        let trv = trv::TrvDecision {
            desired_target: None,
            anomaly_active: false,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
        };
        let curve = curve::CurveDecision {
            desired_shift: None,
            recommended_flow: None,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
        };
        let ecs = ecs::EcsDecision {
            target_c: None,
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
        };
        let diffs: Vec<_> = build_shadow_diffs(&snapshot, &heating, &trv, &curve, &ecs)
            .into_iter()
            .filter(|diff| diff.subject == "salon_target")
            .collect();
        assert_eq!(diffs.len(), 1);
        assert!(diffs[0].diverged);
        assert_eq!(diffs[0].ha_live_value, None);
        // No rust target: never diverged, whatever HA says.
        assert!(salon_shadow_diffs(None, 19.0).is_empty());
    }

    #[test]
    fn lot5_reset_thermal_events_reset_the_targeted_room_only() {
        use crate::domain::types::DomainEvent;

        let now_ms = 1_700_000_000_000;
        let snapshot = WorldSnapshot {
            bedroom_temperature: SensorReading::Valid(20.0),
            salon_temperature: SensorReading::Valid(19.0),
            outside_temperature: SensorReading::Valid(5.0),
            burner: SensorReading::Valid(false),
            dhw_charging: SensorReading::Valid(false),
            ..WorldSnapshot::default()
        };
        let mut state = learned_salon_state();
        state.thermal.chambre.windows_ingested = 42;
        // `last_alert_ms` survives the not-watching clear, so it is the
        // observable marker of an untouched room across one engine tick.
        state.thermal.no_effect.salon.last_alert_ms = Some(7);
        state.thermal.no_effect.chambre.last_alert_ms = Some(8);

        // Salon reset: the salon learner, watch and tracker are cleaned
        // while the chambre is untouched.
        let output = evaluate(
            &snapshot,
            &state,
            now_ms,
            &DomainConfig::default(),
            &[DomainEvent::ResetThermalSalon],
        );
        assert_eq!(output.state.thermal.salon.windows_ingested, 0);
        assert_eq!(output.state.thermal.salon.selected, None);
        assert!(!output.state.thermal.salon.learned());
        assert_eq!(output.state.thermal.no_effect.salon.since_ms, None);
        assert_eq!(output.state.thermal.no_effect.salon.last_alert_ms, None);
        assert_eq!(output.state.thermal.chambre.windows_ingested, 42);
        assert_eq!(
            output.state.thermal.no_effect.chambre.last_alert_ms,
            Some(8)
        );
        // The reset is visible in the same tick's sensors: no solved salon
        // model means no `h` attribute on the salon model sensor.
        let salon_sensor = output
            .sensors
            .iter()
            .find(|sensor| sensor.entity_id == "sensor.hestia_salon_thermal_model")
            .expect("salon model sensor");
        assert!(!salon_sensor.attributes.contains_key("h"));

        // Chambre reset: symmetric, the learned salon survives.
        let output = evaluate(
            &snapshot,
            &state,
            now_ms,
            &DomainConfig::default(),
            &[DomainEvent::ResetThermalChambre],
        );
        assert_eq!(output.state.thermal.chambre.windows_ingested, 0);
        assert_eq!(output.state.thermal.no_effect.chambre.last_alert_ms, None);
        assert!(output.state.thermal.salon.learned());
        assert_eq!(output.state.thermal.no_effect.salon.last_alert_ms, Some(7));
    }
}
