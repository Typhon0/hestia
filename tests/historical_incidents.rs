mod support;

use hestia::domain::model::EngineState;
use hestia::domain::types::{
    Command, CommandAction, Confirmation, ControlDomain, DomainEvent, EcsState, SensorReading,
    Severity, TempSample, ValveLockState, VicareMode,
};
use hestia::domain::{aeration, curve, ecs, heating, telemetry, trv};
use hestia::ha::executor::{Executor, FakeTransport, Outcome};
use hestia::ha::publisher::{parse_command, republish_plan, FakePublisher, SensorDefinition};
use hestia::ha::{CommandTransport, TransportError};
use hestia::notify::{Notifier, NotifierConfig, RecordingNotifier};
use hestia::store::queries::{burner_dhw_split, split_at_paris_midnights, MsInterval};
use hestia::store::sqlite::SqliteStore;
use std::collections::BTreeSet;
use std::sync::Arc;
use std::time::Duration;
use support::{base_snapshot, evaluate_at, paris_ms, sensor, utc_ms, valid};

#[test]
fn t01_vicare_null_temperature_suppresses_target_but_not_safety_mode() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.vicare_mode = valid(VicareMode::Dhw);
    snapshot.heating_state = valid("off".to_owned());
    snapshot.vicare_temperature = hestia::domain::types::SensorReading::NullAttribute;
    snapshot.bedroom_temperature = valid(12.0);
    snapshot.salon_temperature = valid(12.0);
    let mut state = EngineState::default();

    let decision = heating::evaluate(&snapshot, &mut state, now, false, false);
    assert_eq!(
        decision
            .commands
            .iter()
            .filter(|command| matches!(
                &command.action,
                CommandAction::SetVicareMode(VicareMode::ForcedNormal)
            ))
            .count(),
        1
    );
    assert!(!decision
        .commands
        .iter()
        .any(|command| matches!(&command.action, CommandAction::SetVicareHeatingTarget(_))));

    snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
    snapshot.heating_state = valid("heat".to_owned());
    snapshot.vicare_temperature = valid(18.0);
    snapshot.vicare_last_mode_change_ms = valid(now - 10_000_000);
    let mut state = EngineState::default();
    let decision = heating::evaluate(&snapshot, &mut state, now, false, false);
    assert_eq!(
        decision
            .commands
            .iter()
            .filter(|command| matches!(&command.action, CommandAction::SetVicareHeatingTarget(_)))
            .count(),
        1
    );
}

#[test]
fn t01_null_temperature_still_allows_the_phase3_mirror() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
    snapshot.heating_state = valid("heat".to_owned());
    snapshot.vicare_temperature = hestia::domain::types::SensorReading::NullAttribute;
    snapshot.vicare_last_mode_change_ms = valid(now - 60_000);
    let mut state = EngineState {
        vicare_last_mode_change_ms: Some(now),
        ..EngineState::default()
    };

    let decision = heating::evaluate(&snapshot, &mut state, now, false, false);

    assert!(decision.commands.iter().any(|command| {
        command.domain == ControlDomain::Mirror
            && matches!(
                &command.action,
                CommandAction::SetHelper { entity_id, .. }
                    if entity_id == "input_datetime.vicare_last_mode_change"
            )
    }));
    assert!(!decision
        .commands
        .iter()
        .any(|command| matches!(&command.action, CommandAction::SetVicareHeatingTarget(_))));
}

#[test]
fn t13_invalid_vicare_target_is_a_suppressed_shadow_comparison() {
    let now = paris_ms("2026-12-21", "12:00:00");
    for reading in [
        SensorReading::NullAttribute,
        SensorReading::Unavailable,
        SensorReading::Unknown,
        SensorReading::ParseError("bad target".to_owned()),
    ] {
        let mut snapshot = base_snapshot();
        snapshot.vicare_temperature = reading;

        let output = evaluate_at(&snapshot, &EngineState::default(), now, &[]);
        let diff = output
            .shadow_diffs
            .iter()
            .find(|diff| diff.subject == "vicare_target")
            .unwrap();

        assert!(!diff.diverged);
        assert_eq!(diff.ha_live_value, None);
        assert_eq!(
            diff.reason.as_deref(),
            Some("ha_vicare_target_null_suppressed")
        );
    }
}

#[test]
fn t09_cold_start_guard_survives_repeated_engine_passes() {
    let now = paris_ms("2026-01-15", "23:00:00");
    let mut snapshot = base_snapshot();
    snapshot.gaz_kwh_jour = SensorReading::Unknown;
    let mut state = EngineState::default();

    for pass in 0..3 {
        let output = evaluate_at(&snapshot, &state, now + pass * 60_000, &[]);
        for entity_id in [
            "sensor.gaz_economie_jour_kwh",
            "sensor.gaz_economie_jour_pourcentage",
            "sensor.gaz_ecart_objectif_jour",
            "sensor.gaz_ratio_objectif_jour",
            "sensor.gaz_statut_economie",
        ] {
            assert_eq!(
                sensor(&output, entity_id).unwrap().value,
                "unavailable",
                "pass {pass}: {entity_id}"
            );
        }
        state = output.state;
    }
}

#[test]
fn t02_paris_midnight_and_dst_segments_keep_exact_dates() {
    let start = paris_ms("2026-03-28", "23:45:00");
    let end = paris_ms("2026-03-29", "00:20:00");
    let segments = split_at_paris_midnights(MsInterval::new(start, end)).unwrap();
    assert_eq!(segments.len(), 2);
    assert_eq!(segments[0].paris_date, "2026-03-28");
    assert_eq!(segments[1].paris_date, "2026-03-29");
    assert_eq!(
        segments
            .iter()
            .map(|segment| segment.interval.duration_ms())
            .sum::<i64>(),
        end - start
    );

    let spring_start = paris_ms("2026-03-29", "01:30:00");
    let spring_end = paris_ms("2026-03-29", "04:30:00");
    let spring = split_at_paris_midnights(MsInterval::new(spring_start, spring_end)).unwrap();
    assert_eq!(
        spring
            .iter()
            .map(|segment| segment.interval.duration_ms())
            .sum::<i64>(),
        spring_end - spring_start
    );
}

#[test]
fn t05_one_or_two_lost_room_sensors_follow_the_safety_contract() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.bedroom_temperature = hestia::domain::types::SensorReading::Unavailable;
    snapshot.salon_temperature = hestia::domain::types::SensorReading::Unavailable;
    let mut state = EngineState {
        bedroom_sensor_loss_since_ms: Some(now - 31 * 60_000),
        salon_sensor_loss_since_ms: Some(now - 31 * 60_000),
        ..EngineState::default()
    };
    let both = heating::evaluate(&snapshot, &mut state, now, false, false);
    assert_eq!(both.desired_mode, Some(VicareMode::ForcedNormal));
    assert_eq!(both.vicare_target, Some(17.0));
    assert!(!both.alerts.is_empty());

    snapshot.salon_temperature = valid(10.0);
    let mut state = EngineState {
        bedroom_sensor_loss_since_ms: Some(now - 31 * 60_000),
        ..EngineState::default()
    };
    let one = heating::evaluate(&snapshot, &mut state, now, false, false);
    assert_eq!(one.desired_mode, Some(VicareMode::ForcedNormal));
    assert_ne!(one.vicare_target, Some(17.0));
    assert!(!one.alerts.is_empty());
}

#[test]
fn t10_absence_tiers_preheat_and_frost_bypass_are_explicit() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.zone_home = valid(0);
    snapshot.absence_forced = valid(false);
    snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
    snapshot.vicare_last_mode_change_ms = valid(now - 10_000_000);

    for (elapsed_ms, expected_salon, expected_bedroom) in [
        (90 * 60_000, 19.0, 17.0),
        (3 * 60 * 60_000, 18.0, 16.0),
        (5 * 60 * 60_000, 16.0, 14.0),
    ] {
        snapshot.house_empty_since_ms = valid(now - elapsed_ms);
        let mut state = EngineState {
            house_empty_since_ms: Some(now - elapsed_ms),
            last_zone_home: Some(0),
            ..EngineState::default()
        };
        let decision = heating::evaluate(&snapshot, &mut state, now, false, false);
        assert_eq!(decision.salon_target, Some(expected_salon));
        assert_eq!(decision.bedroom_target, Some(expected_bedroom));
    }

    snapshot.absence_forced = valid(true);
    snapshot.return_expected_ms = valid(now + 175 * 60_000);
    let mut state = EngineState {
        last_zone_home: Some(0),
        ..EngineState::default()
    };
    let preheat = heating::evaluate(&snapshot, &mut state, now, false, false);
    assert_eq!(preheat.salon_target, Some(19.0));

    snapshot.return_expected_ms = hestia::domain::types::SensorReading::Unknown;
    snapshot.bedroom_temperature = valid(7.9);
    snapshot.vicare_mode = valid(VicareMode::Dhw);
    snapshot.vicare_last_mode_change_ms = valid(now);
    let mut state = EngineState::default();
    let frost = heating::evaluate(&snapshot, &mut state, now, false, false);
    assert_eq!(frost.desired_mode, Some(VicareMode::ForcedNormal));
    assert!(frost.commands.iter().any(|command| command.frost_bypass));
}

#[test]
fn t11_curve_uses_c5_48_fixed_shift_and_clamped_slope() {
    let now = paris_ms("2026-12-21", "20:30:00");
    let mut snapshot = base_snapshot();
    snapshot.curve_shift = valid(2.0);
    snapshot.curve_slope = valid(1.2);
    snapshot.curve_last_shift_change_ms = valid(now - 10_000_000);
    snapshot.curve_last_slope_change_ms = valid(now - 100_000_000);
    snapshot.outside_temperature = valid(-3.0);
    snapshot.salon_temperature = valid(18.0);
    snapshot.salon_target_observed = valid(19.0);
    let mut state = EngineState::default();
    let decision = curve::evaluate(&snapshot, &mut state, now, Some(19.0), Some(true));
    assert!(decision.commands.iter().any(
        |command| matches!(&command.action, CommandAction::SetCurveShift(value) if *value == 4.0)
    ));
    assert!(decision.commands.iter().any(|command| matches!(&command.action, CommandAction::SetCurveSlope(value) if (*value - 1.3).abs() < 0.001)));
    assert!(decision
        .sensors
        .iter()
        .any(|sensor| sensor.value.contains("C5:48")));
    assert!(decision.sensors.iter().any(|sensor| sensor.entity_id
        == "sensor.vitrocrossal_conseil_loi_d_eau"
        && sensor.attributes.contains_key("recommandation_action")
        && sensor.attributes.contains_key("zone_climatique")));
}

#[test]
fn t12_aeration_anchor_and_d5_guards_cover_stable_then_sudden_opening() {
    let now = paris_ms("2026-12-21", "10:00:00");
    let mut snapshot = base_snapshot();
    snapshot.schedule_bedroom = valid(false);
    snapshot.schedule_salon = valid(false);
    snapshot.bedroom_temperature = valid(18.0);
    let mut state = EngineState::default();
    for (offset_s, temperature) in [
        (-1_800, 20.0),
        (-360, 20.0),
        (-300, 20.0),
        (-240, 19.9),
        (-180, 19.5),
        (-120, 19.0),
        (-60, 18.5),
    ] {
        state.temp_samples.push(TempSample::new(
            "chambre",
            now + offset_s * 1000,
            temperature,
        ));
    }
    let decision = aeration::evaluate(&snapshot, &mut state, now);
    assert!(decision.chambre_active);
    assert!(
        !decision.salon_active,
        "salon schedule off must block both detection and pause"
    );

    let night = paris_ms("2026-12-21", "23:00:00");
    let mut night_state = state.clone();
    let night_decision = aeration::evaluate(&snapshot, &mut night_state, night);
    assert!(!night_decision.chambre_active);
}

#[test]
fn t16_dhw_intersection_never_makes_heating_time_negative() {
    let burner = MsInterval::new(
        paris_ms("2026-12-21", "19:00:00"),
        paris_ms("2026-12-21", "19:30:00"),
    );
    let dhw = MsInterval::new(
        paris_ms("2026-12-21", "19:00:00"),
        paris_ms("2026-12-21", "19:40:00"),
    );
    let split = burner_dhw_split(burner, &[dhw]);
    assert_eq!(
        split.dhw.iter().map(MsInterval::duration_ms).sum::<i64>(),
        1_800_000
    );
    assert_eq!(
        split.heat.iter().map(MsInterval::duration_ms).sum::<i64>(),
        0
    );
}

fn anomaly_snapshot(now: i64) -> hestia::domain::model::WorldSnapshot {
    let mut snapshot = base_snapshot();
    snapshot.vicare_mode = valid(VicareMode::ForcedNormal);
    snapshot.heating_state = valid("heat".to_owned());
    snapshot.dhw_charging = valid(false);
    snapshot.circulation_pump = valid(true);
    snapshot.trv_temperature = valid(25.0);
    snapshot.trv_current_temperature = valid(14.5);
    snapshot.bedroom_temperature = valid(13.4);
    snapshot.boiler_temperature = valid(40.0);
    snapshot.burner = valid(true);
    snapshot.zone_home = valid(1);
    snapshot.absence_forced = valid(false);
    snapshot.trv_battery = valid(100.0);
    let _ = now;
    snapshot
}

#[test]
fn t17_auto_recovery_is_nonblocking_and_hot_time_survives_short_cold_pauses() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let snapshot = anomaly_snapshot(now);
    let mut state = EngineState {
        valve_lock: ValveLockState::Suspecting {
            anomaly_since_ms: now - 2_100_000,
            accumulated_hot_ms: 2_099_000,
            last_hot_boiler_ms: Some(now - 1_000),
            last_recovery_ms: None,
        },
        trv_last_eval_ms: Some(now - 1_000),
        last_zone_home: Some(1),
        ..EngineState::default()
    };
    let first = trv::evaluate(
        &snapshot,
        &mut state,
        now,
        Some(16.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert!(first.commands.iter().any(
        |command| matches!(&command.action, CommandAction::SetTrvTarget(value) if *value == 5.0)
    ));
    assert!(
        matches!(state.valve_lock, ValveLockState::AutoRecovering { resume_at_ms, .. } if resume_at_ms == now + 20_000)
    );

    let recovering = state.clone();
    let mut during = recovering.clone();
    let ignored = trv::evaluate(
        &snapshot,
        &mut during,
        now + 5_000,
        Some(16.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert!(!ignored
        .commands
        .iter()
        .any(|command| matches!(&command.action, CommandAction::SetTrvTarget(_))));
    let mut resumed = recovering;
    let resumed_decision = trv::evaluate(
        &snapshot,
        &mut resumed,
        now + 20_000,
        Some(16.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert!(resumed_decision.commands.iter().any(
        |command| matches!(&command.action, CommandAction::SetTrvTarget(value) if *value == 25.0)
    ));

    let mut paused = EngineState {
        valve_lock: ValveLockState::Suspecting {
            anomaly_since_ms: now - 900_000,
            accumulated_hot_ms: 300_000,
            last_hot_boiler_ms: Some(now - 180_000),
            last_recovery_ms: None,
        },
        trv_last_eval_ms: Some(now - 1_000),
        ..EngineState::default()
    };
    let mut cold_snapshot = snapshot.clone();
    cold_snapshot.boiler_temperature = valid(30.0);
    cold_snapshot.burner = valid(false);
    let _ = trv::evaluate(
        &cold_snapshot,
        &mut paused,
        now,
        Some(16.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert_eq!(paused.valve_lock.accumulated_hot_ms(), 300_000);
    paused.trv_last_eval_ms = Some(now);
    if let ValveLockState::Suspecting {
        last_hot_boiler_ms, ..
    } = &mut paused.valve_lock
    {
        *last_hot_boiler_ms = Some(now - 960_000);
    }
    let _ = trv::evaluate(
        &cold_snapshot,
        &mut paused,
        now + 1_000,
        Some(16.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert_eq!(paused.valve_lock.accumulated_hot_ms(), 0);
}

#[test]
fn t18_legionella_hard_stop_and_post_first_charge_boost_restore() {
    let sunday = paris_ms("2026-12-20", "20:30:00");
    let mut snapshot = base_snapshot();
    snapshot.dhw_target = valid(60.0);
    snapshot.dhw_storage_temperature = valid(52.0);
    snapshot.dhw_charging = valid(true);
    let mut state = EngineState {
        ecs_state: EcsState::AntiLegionellaActive,
        ecs_last_charging: Some(true),
        ..EngineState::default()
    };
    let holding = ecs::evaluate(&snapshot, &mut state, sunday, &[], Some(0.0));
    assert_eq!(holding.target_c, Some(60.0));

    snapshot.dhw_storage_temperature = valid(55.0);
    let cut = ecs::evaluate(&snapshot, &mut state, sunday + 35 * 60_000, &[], Some(0.0));
    assert_eq!(cut.target_c, Some(10.0));

    let hard_stop = paris_ms("2026-12-20", "22:00:00");
    let mut state = EngineState {
        ecs_state: EcsState::AntiLegionellaActive,
        ecs_last_charging: Some(true),
        ..EngineState::default()
    };
    snapshot.dhw_storage_temperature = valid(51.0);
    let stopped = ecs::evaluate(&snapshot, &mut state, hard_stop, &[], Some(0.0));
    assert_eq!(stopped.target_c, Some(10.0));
    assert!(state.ecs_rattrapage_legionelle);
    assert!(stopped
        .alerts
        .iter()
        .any(|alert| alert.severity == Severity::Critical));

    let boost_end = paris_ms("2026-12-20", "20:50:00");
    let mut state = EngineState {
        ecs_state: EcsState::BoostActive {
            ends_at_utc: boost_end,
            restore_c: 50,
        },
        first_charge_done_date: Some("2026-12-20".to_owned()),
        ..EngineState::default()
    };
    snapshot.dhw_target = valid(50.0);
    let restored = ecs::evaluate(&snapshot, &mut state, boost_end, &[], Some(0.0));
    assert_eq!(restored.target_c, Some(10.0));
}

#[test]
fn seed_first_charge_done_date_latches_a_completed_evening_charge() {
    let now = paris_ms("2026-12-21", "20:58:00");
    let mut snapshot = base_snapshot();
    snapshot.dhw_target = valid(10.0);
    snapshot.dhw_charging = valid(false);
    let mut state = EngineState::default();

    assert!(hestia::runtime::latch_first_charge_done_date(
        &snapshot,
        &mut state,
        now,
        Some(0.25)
    ));
    assert_eq!(state.first_charge_done_date.as_deref(), Some("2026-12-21"));
    assert!(!hestia::runtime::latch_first_charge_done_date(
        &snapshot,
        &mut state,
        now,
        Some(0.25)
    ));

    let mut fallback_state = EngineState::default();
    snapshot.dhw_burner_h_today = valid(0.30);
    assert!(hestia::runtime::latch_first_charge_done_date(
        &snapshot,
        &mut fallback_state,
        now,
        None
    ));
}

#[test]
fn seed_first_charge_done_date_rejects_incomplete_evening_conditions() {
    let mut snapshot = base_snapshot();
    snapshot.dhw_target = valid(10.0);
    snapshot.dhw_charging = valid(false);

    for (time, target, charging, hours) in [
        ("22:00:00", 10.0, false, 0.5),
        ("19:04:59", 10.0, false, 0.5),
        ("20:00:00", 15.1, false, 0.5),
        ("20:00:00", 10.0, true, 0.5),
        ("20:00:00", 10.0, false, 0.24),
    ] {
        let mut state = EngineState::default();
        snapshot.dhw_target = valid(target);
        snapshot.dhw_charging = valid(charging);
        assert!(!hestia::runtime::latch_first_charge_done_date(
            &snapshot,
            &mut state,
            paris_ms("2026-12-21", time),
            Some(hours)
        ));
        assert_eq!(state.first_charge_done_date, None);
    }
}

#[test]
fn t03_engine_replay_is_deterministic_and_preserves_active_boost_state() {
    let now = paris_ms("2026-12-21", "19:30:00");
    let mut snapshot = base_snapshot();
    snapshot.ha_trend_sample_count = valid(1);
    let state = EngineState {
        ecs_state: EcsState::BoostActive {
            ends_at_utc: now + 60_000,
            restore_c: 10,
        },
        ..EngineState::default()
    };
    let first = evaluate_at(&snapshot, &state, now, &[]);
    let second = evaluate_at(&snapshot, &state, now, &[]);
    assert_eq!(first.state.ecs_state, state.ecs_state);
    assert_eq!(first.state.ecs_state, second.state.ecs_state);
}

#[test]
fn t09_invalid_weather_never_becomes_a_zero_dju_or_200_percent_spike() {
    let now = paris_ms("2026-12-21", "22:14:00");
    let mut snapshot = base_snapshot();
    snapshot.outside_temperature = hestia::domain::types::SensorReading::Unavailable;
    snapshot.gazpar_temperature = hestia::domain::types::SensorReading::Unavailable;
    let state = EngineState {
        last_dju: Some(12.0),
        ..EngineState::default()
    };
    let output = evaluate_at(&snapshot, &state, now, &[]);
    assert!(!output.sensors.iter().any(|sensor| sensor.entity_id
        == "sensor.gaz_ratio_objectif_jour"
        && sensor.value == "200"));
}

fn incident_command(action: CommandAction) -> Command {
    Command::new(ControlDomain::Heating, action, "historical incident")
}

fn all_domains() -> BTreeSet<ControlDomain> {
    BTreeSet::from(ControlDomain::ALL)
}

#[test]
fn t04_restart_recovers_open_interval_cooldowns_lock_and_ecs_flags() {
    let path = std::env::temp_dir().join(format!("hestia-t4-{}.db", std::process::id()));
    let _ = std::fs::remove_file(&path);
    let now = paris_ms("2026-12-21", "19:30:00");
    let state = EngineState {
        vicare_last_mode_change_ms: Some(now - 5 * 60_000),
        valve_lock: ValveLockState::Suspecting {
            anomaly_since_ms: now - 20 * 60_000,
            accumulated_hot_ms: 20 * 60_000,
            last_hot_boiler_ms: Some(now),
            last_recovery_ms: None,
        },
        ecs_rattrapage_legionelle: true,
        ecs_rattrapage_matinal_requis: true,
        ..EngineState::default()
    };
    {
        let store = SqliteStore::open(&path).unwrap();
        store
            .kv_set("engine_state", &serde_json::to_string(&state).unwrap(), now)
            .unwrap();
        store
            .safety_set("trv_blocked_lock", &state.valve_lock, now)
            .unwrap();
        store
            .interval_start(hestia::domain::types::IntervalKind::Burner, now - 60_000)
            .unwrap();
    }
    {
        let store = SqliteStore::open(&path).unwrap();
        let restored: EngineState =
            serde_json::from_str(&store.kv_get("engine_state").unwrap().unwrap()).unwrap();
        assert_eq!(
            restored.vicare_last_mode_change_ms,
            state.vicare_last_mode_change_ms
        );
        assert_eq!(restored.valve_lock.accumulated_hot_ms(), 20 * 60_000);
        assert!(restored.ecs_rattrapage_legionelle);
        assert!(restored.ecs_rattrapage_matinal_requis);
        assert!(store
            .open_interval(hestia::domain::types::IntervalKind::Burner)
            .unwrap()
            .is_some());
        assert_eq!(store.integrity_check().unwrap(), "ok");
    }
    let _ = std::fs::remove_file(&path);
}

#[test]
fn t06_stuck_radiator_locks_without_timed_rearm_and_rearms_on_physical_proof() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = anomaly_snapshot(now);
    snapshot.zone_home = valid(0);
    snapshot.absence_forced = valid(true);
    // Keep every physical rearm proof false while asserting that wall-clock
    // time alone cannot clear an away lock. The final step restores one proof.
    snapshot.trv_battery = valid(20.0);
    let mut state = EngineState {
        valve_lock: ValveLockState::Suspecting {
            anomaly_since_ms: now - 70 * 60_000,
            accumulated_hot_ms: 4_199_000,
            last_hot_boiler_ms: Some(now - 1_000),
            last_recovery_ms: Some(now - 3_600_000),
        },
        trv_last_eval_ms: Some(now - 1_000),
        last_zone_home: Some(0),
        ..EngineState::default()
    };
    let locked = trv::evaluate(
        &snapshot,
        &mut state,
        now,
        Some(14.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert!(state.valve_lock.is_locked());
    assert!(locked
        .alerts
        .iter()
        .any(|alert| alert.severity == Severity::Critical));

    let mut later = state.clone();
    let _ = trv::evaluate(
        &snapshot,
        &mut later,
        now + 2 * 3_600_000,
        Some(14.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert!(
        later.valve_lock.is_locked(),
        "away lock must never time out"
    );

    snapshot.trv_current_temperature = valid(18.5);
    let _ = trv::evaluate(
        &snapshot,
        &mut later,
        now + 2 * 3_600_000 + 1_000,
        Some(14.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert!(
        later.valve_lock.is_locked(),
        "physical rearm is blocked while away"
    );

    let _ = trv::evaluate(
        &snapshot,
        &mut later,
        now + 2 * 3_600_000 + 2_000,
        Some(14.0),
        Some(true),
        false,
        0,
        &[DomainEvent::RearmTrvLock],
    );
    assert!(
        !later.valve_lock.is_locked(),
        "an explicit manual rearm remains valid while away"
    );
}

#[test]
fn t07_dhw_charge_suppresses_short_cycle_and_post_ecs_hot_caps_target() {
    let now = paris_ms("2026-12-21", "19:15:00");
    let mut snapshot = base_snapshot();
    snapshot.dhw_charging = valid(true);
    snapshot.supply_temperature = valid(68.0);
    let mut state = EngineState::default();
    let charging = telemetry::evaluate(&snapshot, &mut state, now);
    assert!(!charging
        .alerts
        .iter()
        .any(|alert| alert.key.contains("short")));

    snapshot.dhw_charging = valid(false);
    // Exercise the post-charge cap while the salon is genuinely calling for
    // heat; without demand the legacy target is the night setback, not a boost.
    snapshot.salon_temperature = valid(16.0);
    let mut state = EngineState {
        ecs_last_charge_off_ms: Some(now),
        last_dhw_charging: Some(true),
        ..EngineState::default()
    };
    let heating_decision = heating::evaluate(&snapshot, &mut state, now + 5 * 60_000, false, false);
    assert_eq!(heating_decision.vicare_target, Some(19.0));
}

#[test]
fn t08_dummy_dhw_circulation_relay_has_no_snapshot_or_thermal_effect() {
    let pump = hestia::ha::HaState {
        entity_id: "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump".to_owned(),
        state: "on".to_owned(),
        attributes: serde_json::Map::new(),
    };
    let snapshot = hestia::ha::decoder::snapshot_from_states(&[pump]);
    assert_eq!(snapshot, hestia::domain::model::WorldSnapshot::default());
}

#[tokio::test]
async fn t13_shadow_mode_has_no_mutating_call_notification_or_cooldown_hallucination() {
    let ws = Arc::new(FakeTransport::new());
    let rest = Arc::new(FakeTransport::new());
    let recorder = Arc::new(RecordingNotifier::default());
    let notifier: Arc<dyn hestia::notify::Notify> = recorder.clone();
    let ws_transport: Arc<dyn CommandTransport> = ws.clone();
    let rest_transport: Arc<dyn CommandTransport> = rest.clone();
    let executor = Executor::new(
        BTreeSet::new(),
        Duration::from_secs(105),
        200,
        ws_transport,
        Some(rest_transport),
    )
    .with_notifier(notifier);
    let now = paris_ms("2026-12-21", "12:00:00");
    let command = incident_command(CommandAction::SetVicareHeatingTarget(21.0))
        .with_confirmation(Confirmation::VicareTarget(21.0));
    let mut state = EngineState::default();
    let outcome = executor
        .execute(command.clone(), &base_snapshot(), now)
        .await;
    assert_eq!(outcome, Outcome::ShadowNoop);
    if outcome == Outcome::Ok {
        state.confirm(&command, now);
    }
    assert_eq!(ws.call_count(), 0);
    assert_eq!(rest.call_count(), 0);
    assert_eq!(state.vicare_last_target_c, None);
    assert_eq!(recorder.sent().len(), 0);

    let notifier = Notifier::new(NotifierConfig::default());
    let route = notifier.routing_for(
        &hestia::domain::types::Alert::new("shadow", Severity::Critical, "title", "message"),
        true,
    );
    assert!(!route.ha);
    assert!(!route.telegram);
}

#[tokio::test]
async fn phase3_mirror_preserves_cooldown_and_costs_no_vicare_quota() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.vicare_last_mode_change_ms = valid(now - 60_000);
    let state = EngineState {
        vicare_last_mode_change_ms: Some(now),
        ..EngineState::default()
    };
    let config = hestia::domain::model::DomainConfig {
        control_domains: BTreeSet::from([ControlDomain::Mirror]),
        ..hestia::domain::model::DomainConfig::default()
    };

    let output = hestia::domain::engine::evaluate(&snapshot, &state, now, &config, &[]);
    assert_eq!(output.state.vicare_last_mode_change_ms, Some(now));
    let mirror = output
        .commands
        .iter()
        .find(|command| {
            command.domain == ControlDomain::Mirror
                && matches!(
                    &command.action,
                    CommandAction::SetHelper { entity_id, .. }
                        if entity_id == "input_datetime.vicare_last_mode_change"
                )
        })
        .expect("newer confirmed cooldown must be mirrored")
        .clone();
    assert_eq!(mirror.vicare_cost(), 0);
    assert!(matches!(
        &mirror.action,
        CommandAction::SetHelper {
            value: hestia::domain::types::HelperValue::Timestamp(timestamp),
            ..
        } if *timestamp == now
    ));

    let ws = Arc::new(FakeTransport::new());
    let ws_transport: Arc<dyn CommandTransport> = ws.clone();
    let executor = Executor::new(
        BTreeSet::from([ControlDomain::Mirror]),
        Duration::from_secs(105),
        200,
        ws_transport,
        None,
    );
    assert_eq!(
        executor.execute(mirror.clone(), &snapshot, now).await,
        Outcome::Ok
    );
    assert_eq!(executor.quota(), 0);
    let calls = ws.calls();
    assert_eq!(calls.len(), 1);
    assert_eq!(calls[0].domain, "input_datetime");
    assert_eq!(calls[0].service, "set_datetime");
    assert_eq!(calls[0].entity_id, "input_datetime.vicare_last_mode_change");

    let shadow_ws = Arc::new(FakeTransport::new());
    let shadow_transport: Arc<dyn CommandTransport> = shadow_ws.clone();
    let shadow = Executor::new(
        BTreeSet::new(),
        Duration::from_secs(105),
        200,
        shadow_transport,
        None,
    );
    assert_eq!(
        shadow.execute(mirror, &snapshot, now).await,
        Outcome::ShadowNoop
    );
    assert_eq!(shadow_ws.call_count(), 0);

    snapshot.vicare_last_mode_change_ms = valid(now);
    let converged = hestia::domain::engine::evaluate(&snapshot, &output.state, now, &config, &[]);
    assert!(!converged.commands.iter().any(|command| {
        command.domain == ControlDomain::Mirror
            && matches!(
                &command.action,
                CommandAction::SetHelper { entity_id, .. }
                    if entity_id == "input_datetime.vicare_last_mode_change"
            )
    }));
}

#[tokio::test]
async fn t14_watchdog_suspension_and_yaml_contract_are_anti_split_brain() {
    let ws = Arc::new(FakeTransport::new());
    let ws_transport: Arc<dyn CommandTransport> = ws.clone();
    let executor = Executor::new(
        all_domains(),
        Duration::from_secs(105),
        200,
        ws_transport,
        None,
    );
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.watchdog_active = valid(true);
    assert_eq!(
        executor
            .execute(
                incident_command(CommandAction::SetVicareHeatingTarget(20.0)),
                &snapshot,
                now
            )
            .await,
        Outcome::Ok,
        "arming the HA watchdog is not degraded mode"
    );
    snapshot.degraded_mode = valid(true);
    assert_eq!(
        executor
            .execute(
                incident_command(CommandAction::SetVicareHeatingTarget(21.0)),
                &snapshot,
                now
            )
            .await,
        Outcome::SuspendedWatchdog
    );

    snapshot.degraded_mode = hestia::domain::types::SensorReading::Unknown;
    let mirror = Command::new(
        ControlDomain::Mirror,
        CommandAction::SetHelper {
            entity_id: "input_datetime.vicare_last_mode_change".to_owned(),
            value: hestia::domain::types::HelperValue::Timestamp(now),
        },
        "watchdog unknown-state contract",
    );
    assert_eq!(
        executor.execute(mirror, &snapshot, now).await,
        Outcome::Ok,
        "only an explicit `on` suspends writes; unknown is not silently treated as degraded"
    );

    let yaml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/ha/hestia_watchdog.yaml"
    ))
    .unwrap();
    for required in [
        "input_datetime.hestia_heartbeat",
        "minutes: \"/15\"",
        ">= 840",
        "sensor.thermo_1_temperature",
        "sensor.thermo_2_temperature",
        "input_boolean.securite_vanne_chambre_bloquee",
        "wait_for_trigger",
    ] {
        assert!(yaml.contains(required), "watchdog YAML missing {required}");
    }
}

#[test]
fn watchdog_yaml_preserves_degraded_state_and_keeps_notify_optional() {
    let yaml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/ha/hestia_watchdog.yaml"
    ))
    .unwrap();
    let degraded = yaml
        .split("  hestia_degraded_mode:\n")
        .nth(1)
        .and_then(|rest| rest.split("\nautomation:").next())
        .unwrap();
    assert!(
        !degraded
            .lines()
            .any(|line| line.trim_start().starts_with("initial:")),
        "an HA restart must not clear degraded mode before two-heartbeat recovery"
    );

    let entry = yaml
        .split("# --- Étape 1")
        .nth(1)
        .and_then(|rest| rest.split("# --- Étape 2").next())
        .unwrap();
    assert!(
        entry.contains("continue_on_error: true"),
        "a notification failure must not abort the thermal fallback"
    );
}

#[test]
fn watchdog_yaml_partial_sensor_loss_never_opens_trv() {
    let yaml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/ha/hestia_watchdog.yaml"
    ))
    .unwrap();
    let thermal = yaml
        .split("# --- Étape 2 : repli thermique bi-pièce.")
        .nth(1)
        .and_then(|rest| rest.split("  # Rétablissement").next())
        .unwrap();
    let invalid = thermal
        .split("# (a) Au moins une sonde invalide")
        .nth(1)
        .and_then(|rest| rest.split("# (b) Hors-gel").next());
    let Some(invalid) = invalid else {
        panic!("invalid-sensor fallback must precede every numeric branch");
    };

    assert!(invalid.contains("t1 is none or t2 is none"));
    assert!(invalid.contains("value: 17"));
    assert!(invalid.contains("value: 18"));
    assert!(
        !invalid.contains("climate.set_temperature")
            && !invalid.contains("entity_id: climate.thermostat1"),
        "partial or total sensor loss must never open the bedroom TRV"
    );
}

#[tokio::test]
async fn t15_in_flight_timeout_and_quota_are_fail_closed() {
    let now = paris_ms("2026-12-21", "19:00:00");
    let ws = Arc::new(FakeTransport::new());
    let rest = Arc::new(FakeTransport::new());
    let ws_transport: Arc<dyn CommandTransport> = ws.clone();
    let rest_transport: Arc<dyn CommandTransport> = rest.clone();
    let executor = Executor::new(
        all_domains(),
        Duration::from_secs(105),
        200,
        ws_transport,
        Some(rest_transport),
    );
    for offset in [0, 15, 30, 45] {
        let outcome = executor
            .execute(
                incident_command(CommandAction::SetVicareHeatingTarget(21.0)),
                &base_snapshot(),
                now + offset * 1000,
            )
            .await;
        assert_eq!(
            outcome,
            if offset == 0 {
                Outcome::Ok
            } else {
                Outcome::InFlightSkipped
            }
        );
    }
    assert_eq!(ws.call_count(), 1);

    let timeout_ws = Arc::new(FakeTransport::new());
    let timeout_rest = Arc::new(FakeTransport::new());
    timeout_ws.fail_next(TransportError::Timeout("15s".to_owned()));
    let ws_transport: Arc<dyn CommandTransport> = timeout_ws.clone();
    let rest_transport: Arc<dyn CommandTransport> = timeout_rest.clone();
    let timeout_executor = Executor::new(
        all_domains(),
        Duration::from_secs(105),
        200,
        ws_transport,
        Some(rest_transport),
    );
    assert_eq!(
        timeout_executor
            .execute(
                incident_command(CommandAction::SetVicareHeatingTarget(22.0)),
                &base_snapshot(),
                now
            )
            .await,
        Outcome::Timeout
    );
    assert_eq!(timeout_rest.call_count(), 0);
    assert_eq!(timeout_executor.in_flight_len(), 1);

    let quota_ws = Arc::new(FakeTransport::new());
    let recorder = Arc::new(RecordingNotifier::default());
    let notifier: Arc<dyn hestia::notify::Notify> = recorder.clone();
    let ws_transport: Arc<dyn CommandTransport> = quota_ws.clone();
    let quota_executor = Executor::new(
        all_domains(),
        Duration::from_secs(105),
        1,
        ws_transport,
        None,
    )
    .with_notifier(notifier);
    assert_eq!(
        quota_executor
            .execute(
                incident_command(CommandAction::SetVicareHeatingTarget(20.0)),
                &base_snapshot(),
                now
            )
            .await,
        Outcome::Ok
    );
    assert_eq!(
        quota_executor
            .execute(
                incident_command(CommandAction::SetVicareHeatingTarget(21.0)),
                &base_snapshot(),
                now + 1000
            )
            .await,
        Outcome::SkippedQuota
    );
    assert!(recorder
        .sent()
        .iter()
        .any(|(alert, _)| alert.severity == Severity::Critical));
}

#[tokio::test]
async fn t19_mqtt_republish_retain_disconnect_and_external_sensor_hysteresis() {
    let definition = SensorDefinition::new("sensor.alpha", "stable-alpha", "Alpha");
    let value = hestia::domain::types::SensorValue::new("sensor.alpha", "42");
    let plan = republish_plan(std::slice::from_ref(&definition), &[value]);
    assert_eq!(plan[0].topic, "hestia/availability");
    assert_eq!(plan[0].payload, "online");
    assert!(plan[1].topic.ends_with("/config"));
    let discovery: serde_json::Value = serde_json::from_str(&plan[1].payload).unwrap();
    assert_eq!(discovery["unique_id"], "stable-alpha");
    assert_eq!(discovery["default_entity_id"], "sensor.alpha");
    assert!(plan.iter().all(|message| message.retain));

    assert!(parse_command("hestia/cmd/ecs_boost_1h", b"ecs_boost_1h", true).is_err());
    assert!(matches!(
        parse_command("hestia/cmd/ecs_boost_1h", b"ecs_boost_1h", false),
        Ok(Some(DomainEvent::EcsBoost1h))
    ));
    let publisher = FakePublisher::new();
    publisher.graceful_disconnect().await.unwrap();
    assert_eq!(publisher.disconnect_count(), 1);
    assert!(!publisher
        .messages()
        .iter()
        .any(|message| message.topic == "hestia/availability" && message.payload == "offline"));

    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.trv_sensor = valid("external".to_owned());
    snapshot.trv_external_input = valid(18.0);
    snapshot.bedroom_temperature = valid(18.49);
    let mut state = EngineState {
        trv_last_external_sync_ms: Some(now),
        trv_last_external_value: Some(18),
        ..EngineState::default()
    };
    let early = trv::evaluate(
        &snapshot,
        &mut state,
        now + 14 * 60_000,
        Some(17.0),
        Some(false),
        false,
        0,
        &[],
    );
    assert!(!early
        .commands
        .iter()
        .any(|command| matches!(&command.action, CommandAction::SetExternalTemperature(_))));
    snapshot.bedroom_temperature = valid(18.51);
    let deadband = trv::evaluate(
        &snapshot,
        &mut state,
        now + 15 * 60_000,
        Some(17.0),
        Some(false),
        false,
        0,
        &[],
    );
    assert!(!deadband
        .commands
        .iter()
        .any(|command| matches!(&command.action, CommandAction::SetExternalTemperature(_))));
    snapshot.bedroom_temperature = valid(19.0);
    let synced = trv::evaluate(
        &snapshot,
        &mut state,
        now + 16 * 60_000,
        Some(17.0),
        Some(false),
        false,
        0,
        &[],
    );
    assert!(synced
        .commands
        .iter()
        .any(|command| matches!(&command.action, CommandAction::SetExternalTemperature(19))));
}

fn lot1_locked_state(now_ms: i64, battery_pct: f64) -> EngineState {
    EngineState {
        valve_lock: ValveLockState::Locked {
            locked_at_ms: now_ms - 60_000,
            reason: "lot1 test lock".to_owned(),
        },
        last_trv_battery_pct: Some(battery_pct),
        last_zone_home: Some(1),
        ..EngineState::default()
    }
}

#[test]
fn lot1_locked_bedroom_demand_is_cut_except_for_frost() {
    let now = paris_ms("2026-12-21", "12:00:00");
    for helper_locked in [false, true] {
        let mut snapshot = base_snapshot();
        snapshot.vicare_mode = valid(VicareMode::Dhw);
        snapshot.heating_state = valid("off".to_owned());
        snapshot.salon_temperature = valid(19.0);
        snapshot.bedroom_temperature = valid(15.0);
        snapshot.security_valve_locked = valid(helper_locked);
        let mut state = EngineState {
            valve_lock: if helper_locked {
                ValveLockState::Normal
            } else {
                ValveLockState::Locked {
                    locked_at_ms: now - 60_000,
                    reason: "lot1 test lock".to_owned(),
                }
            },
            heating_bedroom_demand: true,
            ..EngineState::default()
        };

        let decision = heating::evaluate(&snapshot, &mut state, now, false, false);
        assert!(!decision.bedroom_demand, "helper_locked={helper_locked}");
        assert_eq!(decision.desired_mode, Some(VicareMode::Dhw));
        assert!(!decision.commands.iter().any(|command| matches!(
            &command.action,
            CommandAction::SetVicareMode(VicareMode::ForcedNormal)
        )));

        snapshot.bedroom_temperature = valid(7.9);
        let frost = heating::evaluate(&snapshot, &mut state, now + 1_000, false, false);
        assert!(frost.bedroom_demand, "helper_locked={helper_locked}");
        assert_eq!(frost.desired_mode, Some(VicareMode::ForcedNormal));
        assert!(frost.commands.iter().any(|command| matches!(
            &command.action,
            CommandAction::SetVicareMode(VicareMode::ForcedNormal)
        )));
    }
}

#[test]
fn lot1_healthy_battery_without_replacement_edge_stays_locked() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = anomaly_snapshot(now);
    snapshot.trv_battery = valid(80.0);
    let mut state = lot1_locked_state(now, 80.0);

    let _ = trv::evaluate(
        &snapshot,
        &mut state,
        now,
        Some(14.0),
        Some(true),
        false,
        0,
        &[],
    );

    assert!(state.valve_lock.is_locked());
    assert_eq!(state.last_trv_battery_pct, Some(80.0));
}

#[test]
fn lot1_battery_replacement_edge_rearms_only_when_not_away() {
    let now = paris_ms("2026-12-21", "12:00:00");
    for away in [false, true] {
        let mut snapshot = anomaly_snapshot(now);
        snapshot.trv_battery = valid(95.0);
        snapshot.zone_home = valid(if away { 0 } else { 1 });
        snapshot.absence_forced = valid(away);
        let mut state = lot1_locked_state(now, 25.0);
        state.last_zone_home = Some(if away { 0 } else { 1 });

        let _ = trv::evaluate(
            &snapshot,
            &mut state,
            now,
            Some(14.0),
            Some(true),
            false,
            0,
            &[],
        );

        assert_eq!(state.valve_lock.is_locked(), away, "away={away}");
        assert_eq!(state.last_trv_battery_pct, Some(95.0));
    }
}

#[test]
fn lot1_temperature_physical_rearm_is_blocked_while_away() {
    let now = paris_ms("2026-12-21", "12:00:00");
    for proof in ["current", "bedroom"] {
        for away in [false, true] {
            let mut snapshot = anomaly_snapshot(now);
            snapshot.trv_battery = valid(20.0);
            if proof == "current" {
                snapshot.trv_current_temperature = valid(18.5);
            } else {
                snapshot.bedroom_temperature = valid(17.0);
            }
            snapshot.zone_home = valid(if away { 0 } else { 1 });
            snapshot.absence_forced = valid(away);
            let mut state = lot1_locked_state(now, 20.0);
            state.last_zone_home = Some(if away { 0 } else { 1 });

            let _ = trv::evaluate(
                &snapshot,
                &mut state,
                now,
                Some(14.0),
                Some(true),
                false,
                0,
                &[],
            );

            assert_eq!(
                state.valve_lock.is_locked(),
                away,
                "proof={proof} away={away}"
            );
        }
    }
}

#[test]
fn lot1_null_vicare_temperature_allows_safety_modes_but_never_targets() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut frost = base_snapshot();
    frost.bedroom_temperature = valid(7.9);
    let mut both_lost = base_snapshot();
    both_lost.bedroom_temperature = SensorReading::Unavailable;
    both_lost.salon_temperature = SensorReading::Unknown;
    let mut demand = base_snapshot();
    demand.salon_temperature = valid(18.0);

    for (name, mut snapshot) in [
        ("frost", frost),
        ("both_lost", both_lost),
        ("demand", demand),
    ] {
        snapshot.vicare_mode = valid(VicareMode::Dhw);
        snapshot.heating_state = valid("off".to_owned());
        snapshot.vicare_temperature = SensorReading::NullAttribute;
        let mut state = EngineState::default();

        let decision = heating::evaluate(&snapshot, &mut state, now, false, false);

        assert_eq!(
            decision
                .commands
                .iter()
                .filter(|command| matches!(
                    &command.action,
                    CommandAction::SetVicareMode(VicareMode::ForcedNormal)
                ))
                .count(),
            1,
            "{name}"
        );
        assert!(
            !decision
                .commands
                .iter()
                .any(|command| matches!(&command.action, CommandAction::SetVicareHeatingTarget(_))),
            "{name}"
        );
    }
}

#[test]
fn lot1_forced_absence_overrides_evening_legionella_and_return_schedules() {
    let evening = paris_ms("2026-12-21", "19:30:00");
    let mut snapshot = base_snapshot();
    snapshot.absence_forced = valid(true);
    snapshot.ecs_weekend_absent = valid(false);
    snapshot.dhw_target = valid(50.0);
    let mut state = EngineState::default();
    let decision = ecs::evaluate(&snapshot, &mut state, evening, &[], Some(0.0));
    assert_eq!(decision.target_c, Some(10.0));
    assert!(matches!(state.ecs_state, EcsState::Off));

    let sunday = paris_ms("2026-12-20", "20:31:00");
    let mut snapshot = base_snapshot();
    snapshot.absence_forced = valid(true);
    snapshot.ecs_weekend_absent = valid(false);
    snapshot.dhw_target = valid(60.0);
    snapshot.dhw_storage_temperature = valid(55.0);
    let mut state = EngineState {
        ecs_state: EcsState::AntiLegionellaActive,
        ecs_rattrapage_legionelle: true,
        ecs_rattrapage_matinal_requis: true,
        ..EngineState::default()
    };
    let decision = ecs::evaluate(&snapshot, &mut state, sunday, &[], Some(0.0));
    assert_eq!(decision.target_c, Some(10.0));
    assert!(matches!(state.ecs_state, EcsState::Off));
    assert!(state.ecs_rattrapage_legionelle);
    assert!(state.ecs_rattrapage_matinal_requis);

    let returned = paris_ms("2026-12-21", "20:00:00");
    let mut snapshot = base_snapshot();
    snapshot.absence_forced = valid(true);
    snapshot.ecs_weekend_absent = valid(false);
    snapshot.dhw_target = valid(50.0);
    snapshot.dhw_storage_temperature = valid(44.0);
    let mut state = EngineState {
        last_zone_home_for_ecs: Some(0),
        ecs_rattrapage_matinal_requis: true,
        ..EngineState::default()
    };
    let decision = ecs::evaluate(&snapshot, &mut state, returned, &[], Some(0.0));
    assert_eq!(decision.target_c, Some(10.0));
    assert!(matches!(state.ecs_state, EcsState::Off));
    assert!(state.ecs_rattrapage_matinal_requis);
}

#[test]
fn lot1_forced_absence_cancels_active_boost_without_clearing_catchup_flags() {
    let now = paris_ms("2026-12-21", "20:00:00");
    let mut snapshot = base_snapshot();
    snapshot.absence_forced = valid(true);
    snapshot.ecs_weekend_absent = valid(false);
    snapshot.dhw_target = valid(50.0);
    let mut state = EngineState {
        ecs_state: EcsState::BoostActive {
            ends_at_utc: now + 60_000,
            restore_c: 50,
        },
        ecs_rattrapage_legionelle: true,
        ecs_rattrapage_matinal_requis: true,
        ..EngineState::default()
    };

    let decision = ecs::evaluate(&snapshot, &mut state, now, &[], Some(0.0));

    assert_eq!(decision.target_c, Some(10.0));
    assert!(matches!(state.ecs_state, EcsState::Off));
    assert!(state.ecs_rattrapage_legionelle);
    assert!(state.ecs_rattrapage_matinal_requis);
    assert!(decision.commands.iter().any(|command| matches!(
        &command.action,
        CommandAction::CancelTimer { entity_id } if entity_id == "timer.hot_water_boost"
    )));
}

#[test]
fn lot1_forced_absence_rejects_a_new_boost() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.absence_forced = valid(true);
    snapshot.dhw_target = valid(10.0);
    let mut state = EngineState {
        ecs_rattrapage_legionelle: true,
        ecs_rattrapage_matinal_requis: true,
        ..EngineState::default()
    };

    let decision = ecs::evaluate(
        &snapshot,
        &mut state,
        now,
        &[DomainEvent::EcsBoost1h],
        Some(0.0),
    );

    assert_eq!(decision.target_c, Some(10.0));
    assert!(matches!(state.ecs_state, EcsState::Off));
    assert!(state.ecs_rattrapage_legionelle);
    assert!(state.ecs_rattrapage_matinal_requis);
    assert!(!decision
        .commands
        .iter()
        .any(|command| matches!(&command.action, CommandAction::StartTimer { .. })));
}

#[test]
fn lot1_home_away_transition_uses_sqlite_time_and_mirrors_it() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.zone_home = valid(0);
    snapshot.house_empty_since_ms = valid(now - 3 * 60 * 60_000);
    let state = EngineState {
        last_zone_home: Some(1),
        ..EngineState::default()
    };

    let output = evaluate_at(&snapshot, &state, now, &[]);

    assert_eq!(output.state.house_empty_since_ms, Some(now));
    assert_eq!(
        sensor(&output, "sensor.consigne_chauffage_salon")
            .unwrap()
            .value,
        "19.0",
        "a new departure is a ShortOuting, not the stale three-hour MediumAway"
    );
    assert!(output.commands.iter().any(|command| {
        command.domain == ControlDomain::Mirror
            && matches!(
                &command.action,
                CommandAction::SetHelper {
                    entity_id,
                    value: hestia::domain::types::HelperValue::Timestamp(timestamp),
                } if entity_id == "input_datetime.house_empty_since" && *timestamp == now
            )
    }));

    let repeated = evaluate_at(&snapshot, &output.state, now + 60_000, &[]);
    assert_eq!(repeated.state.house_empty_since_ms, Some(now));
    let medium = evaluate_at(&snapshot, &output.state, now + 3 * 60 * 60_000, &[]);
    assert_eq!(medium.state.house_empty_since_ms, Some(now));
    assert_eq!(
        sensor(&medium, "sensor.consigne_chauffage_salon")
            .unwrap()
            .value,
        "18.0"
    );
}

#[test]
fn lot1_stale_ha_echo_does_not_overwrite_sqlite_presence_or_ecs_flags() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.zone_home = valid(0);
    snapshot.house_empty_since_ms = valid(now - 3 * 60 * 60_000);
    snapshot.ecs_rattrapage_legionelle = valid(false);
    snapshot.ecs_rattrapage_matinal_requis = valid(false);
    let mut state = EngineState {
        house_empty_since_ms: Some(now),
        last_zone_home: Some(0),
        ecs_rattrapage_legionelle: true,
        ecs_rattrapage_matinal_requis: true,
        ..EngineState::default()
    };

    state.observe_ha_transitions(&snapshot);

    assert_eq!(state.house_empty_since_ms, Some(now));
    assert!(state.ecs_rattrapage_legionelle);
    assert!(state.ecs_rattrapage_matinal_requis);
}

#[test]
fn lot1_seed_helpers_import_ha_values_once() {
    let mut snapshot = base_snapshot();
    snapshot.zone_home = SensorReading::Unknown;
    snapshot.house_empty_since_ms = valid(1_234);
    snapshot.ecs_rattrapage_legionelle = valid(true);
    snapshot.ecs_rattrapage_matinal_requis = valid(true);
    let mut state = EngineState::default();

    state.seed_helpers_from_snapshot(&snapshot);
    assert_eq!(state.house_empty_since_ms, Some(1_234));
    assert!(state.ecs_rattrapage_legionelle);
    assert!(state.ecs_rattrapage_matinal_requis);

    snapshot.house_empty_since_ms = valid(9_999);
    snapshot.ecs_rattrapage_legionelle = valid(false);
    snapshot.ecs_rattrapage_matinal_requis = valid(false);
    state.observe_ha_transitions(&snapshot);
    assert_eq!(state.house_empty_since_ms, Some(1_234));
    assert!(state.ecs_rattrapage_legionelle);
    assert!(state.ecs_rattrapage_matinal_requis);
}

#[test]
fn lot1_engine_state_json_without_battery_field_remains_compatible() {
    let mut json = serde_json::to_value(EngineState::default()).unwrap();
    json.as_object_mut().unwrap().remove("last_trv_battery_pct");

    let restored: EngineState = serde_json::from_value(json).unwrap();

    assert_eq!(restored.last_trv_battery_pct, None);
}

#[test]
fn lot2_heating_and_trv_demand_hysteresis_are_independent() {
    let now = paris_ms("2026-12-21", "12:00:00");
    let mut snapshot = base_snapshot();
    snapshot.salon_temperature = valid(19.0);
    snapshot.bedroom_temperature = valid(16.98);
    snapshot.boiler_temperature = valid(20.0);
    snapshot.circulation_pump = valid(false);
    snapshot.trv_temperature = valid(15.0);
    let mut state = EngineState {
        heating_bedroom_demand: true,
        trv_open_demand: true,
        ..EngineState::default()
    };

    let heating = heating::evaluate(&snapshot, &mut state, now, false, false);
    assert!(heating.bedroom_demand);
    assert!(state.heating_bedroom_demand);

    let _ = trv::evaluate(
        &snapshot,
        &mut state,
        now,
        Some(17.0),
        Some(true),
        false,
        0,
        &[],
    );
    assert!(!state.trv_open_demand);
    assert!(state.heating_bedroom_demand);

    let reheating = heating::evaluate(&snapshot, &mut state, now + 1_000, false, false);
    assert!(
        reheating.bedroom_demand,
        "TRV closing between target-0.05 and target must not cut boiler demand"
    );
}

#[test]
fn lot2_legacy_bedroom_demand_json_loads_into_heating_state() {
    let mut json = serde_json::to_value(EngineState::default()).unwrap();
    let object = json.as_object_mut().unwrap();
    object.insert("bedroom_demand".to_owned(), serde_json::Value::Bool(true));
    object.remove("heating_bedroom_demand");
    object.remove("trv_open_demand");

    let restored: EngineState = serde_json::from_value(json).unwrap();

    assert!(restored.heating_bedroom_demand);
    assert!(!restored.trv_open_demand);
}

#[test]
fn lot2_scheduled_wakeup_uses_paris_times_and_dst_calendar() {
    for (hour, minute) in [(0, 0), (3, 30), (6, 0), (19, 0), (20, 30), (22, 0)] {
        let expected = paris_ms("2026-01-15", &format!("{hour:02}:{minute:02}:00"));
        assert_eq!(
            hestia::runtime::next_scheduled_wakeup_ms(expected - 1, &ValveLockState::Normal),
            expected,
            "{hour:02}:{minute:02}"
        );
    }

    let at_nineteen = paris_ms("2026-01-15", "19:00:00");
    assert_eq!(
        hestia::runtime::next_scheduled_wakeup_ms(at_nineteen, &ValveLockState::Normal),
        paris_ms("2026-01-15", "20:30:00")
    );
    let at_twentytwo = paris_ms("2026-01-15", "22:00:00");
    assert_eq!(
        hestia::runtime::next_scheduled_wakeup_ms(at_twentytwo, &ValveLockState::Normal),
        paris_ms("2026-01-16", "00:00:00")
    );

    let spring = utc_ms("2026-03-29T00:30:00Z");
    assert_eq!(
        hestia::runtime::next_scheduled_wakeup_ms(spring, &ValveLockState::Normal),
        utc_ms("2026-03-29T01:30:00Z"),
        "03:30 CEST after the spring transition"
    );
    let autumn = utc_ms("2026-10-25T00:30:00Z");
    assert_eq!(
        hestia::runtime::next_scheduled_wakeup_ms(autumn, &ValveLockState::Normal),
        utc_ms("2026-10-25T02:30:00Z"),
        "03:30 CET after the autumn transition"
    );
}

#[test]
fn lot2_auto_recovering_wakeup_honors_resume_timestamp() {
    let now = paris_ms("2026-01-15", "12:00:00");
    let recovering = ValveLockState::AutoRecovering {
        resume_at_ms: now + 20_000,
        accumulated_hot_ms: 900_000,
        last_hot_boiler_ms: now,
    };
    assert_eq!(
        hestia::runtime::next_scheduled_wakeup_ms(now, &recovering),
        now + 20_000
    );

    let overdue = ValveLockState::AutoRecovering {
        resume_at_ms: now - 1_000,
        accumulated_hot_ms: 900_000,
        last_hot_boiler_ms: now,
    };
    assert_eq!(
        hestia::runtime::next_scheduled_wakeup_ms(now, &overdue),
        now,
        "an overdue recovery must wake immediately, not sleep until a past instant"
    );
}
