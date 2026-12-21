use super::model::{DomainConfig, EngineState, WorldSnapshot};
use super::types::{Alert, Command, DomainEvent, SensorReading, SensorValue, ShadowDiff};
use super::{aeration, curve, ecs, gas, heating, telemetry, trv};

/// Result of one deterministic evaluation. No network, clock, or database is
/// accessed while producing this value.
#[derive(Debug, Clone)]
pub struct EngineOutput {
    pub state: EngineState,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
    pub shadow_diffs: Vec<ShadowDiff>,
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

    // Keep one value per entity while preserving the first-seen order. Domain
    // modules may contribute attributes to the same canonical sensor.
    let mut unique_sensors: Vec<SensorValue> = Vec::new();
    for sensor in sensors {
        if let Some(existing) = unique_sensors
            .iter_mut()
            .find(|item| item.entity_id == sensor.entity_id)
        {
            existing.value = sensor.value;
            existing.attributes.extend(sensor.attributes);
        } else {
            unique_sensors.push(sensor);
        }
    }

    next.last_evaluation_ms = Some(now_ms);

    EngineOutput {
        state: next,
        commands,
        alerts,
        sensors: unique_sensors,
        shadow_diffs,
    }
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
