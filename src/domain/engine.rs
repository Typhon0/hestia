use super::model::{DomainConfig, EngineState, WorldSnapshot};
use super::types::{
    Alert, Command, DomainEvent, SensorReading, SensorValue, ShadowDiff, TempSample,
};
use super::{aeration, curve, ecs, gas, heating, telemetry, trv};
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
    let previous_zone_home = next.last_zone_home;
    let heating = heating::evaluate(
        snapshot,
        &mut next,
        now_ms,
        aeration.chambre_active,
        aeration.salon_active,
    );
    let heating_active = heating
        .desired_mode
        .map(|mode| mode.is_heating())
        .or_else(|| snapshot.heating_active());
    // Heating updates observed presence for its own decisions. Restore the
    // prior sample so TRV can still recognize a homecoming edge, then TRV
    // records the current sample itself.
    next.last_zone_home = previous_zone_home;
    let trv = trv::evaluate_with_puits_normal(
        snapshot,
        &mut next,
        now_ms,
        heating.bedroom_target,
        heating_active,
        aeration.chambre_active,
        telemetry.starts_last_hour,
        events,
        config.puits_normal_enabled,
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
    alerts.extend(aeration.alerts);
    alerts.extend(telemetry.alerts);
    alerts.extend(heating.alerts);
    alerts.extend(trv.alerts);
    alerts.extend(curve.alerts);
    alerts.extend(ecs.alerts);
    alerts.extend(gas.alerts);
    sensors.extend(aeration.sensors);
    sensors.extend(telemetry.sensors);
    sensors.extend(heating.sensors);
    sensors.extend(trv.sensors);
    sensors.extend(curve.sensors);
    sensors.extend(ecs.sensors);
    sensors.extend(gas.sensors);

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
}
