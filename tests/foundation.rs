use chrono::{TimeZone, Timelike, Utc};
use hestia::clock::{next_local_occurrence, paris_date, Clock, FakeClock};
use hestia::config::Config;
use hestia::domain::types::SensorReading;

#[test]
fn fake_clock_is_deterministic() {
    let clock = FakeClock::new(1_700_000_000_000);
    assert_eq!(clock.now_ms(), 1_700_000_000_000);
    clock.advance_ms(60_000);
    assert_eq!(clock.now_ms(), 1_700_000_060_000);
}

#[test]
fn paris_dates_and_dst_gap_are_calendar_based() {
    let before_gap = Utc.with_ymd_and_hms(2026, 3, 29, 0, 30, 0).unwrap();
    let next = next_local_occurrence(
        before_gap.timestamp_millis(),
        chrono::NaiveTime::from_hms_opt(2, 30, 0).unwrap(),
    )
    .unwrap();
    let local = chrono::DateTime::from_timestamp_millis(next)
        .unwrap()
        .with_timezone(&chrono_tz::Europe::Paris);
    assert_eq!(
        local.hour(),
        3,
        "a nonexistent 02:30 resolves to the gap end"
    );
    assert_eq!(paris_date(next), "2026-03-29");
}

#[test]
fn ambiguous_paris_time_uses_the_next_real_occurrence() {
    let first_occurrence = Utc.with_ymd_and_hms(2026, 10, 25, 0, 30, 0).unwrap();
    let next = next_local_occurrence(
        first_occurrence.timestamp_millis(),
        chrono::NaiveTime::from_hms_opt(2, 30, 0).unwrap(),
    )
    .unwrap();
    assert_eq!(
        next,
        Utc.with_ymd_and_hms(2026, 10, 25, 1, 30, 0)
            .unwrap()
            .timestamp_millis()
    );
}

#[test]
fn config_debug_redacts_every_secret() {
    let config = Config::from_lookup(|key| match key {
        "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
        "HA_TOKEN" => Some("dummy-token".to_owned()),
        "MQTT_HOST" => Some("127.0.0.1".to_owned()),
        "MQTT_PASS" => Some("dummy-mqtt-password".to_owned()),
        "DISCORD_WEBHOOK_URL" => Some("https://example.invalid/webhook".to_owned()),
        "TELEGRAM_BOT_TOKEN" => Some("dummy-telegram-token".to_owned()),
        "TELEGRAM_CHAT_ID" => Some("42".to_owned()),
        _ => None,
    })
    .unwrap();
    let debug = format!("{config:?}");
    assert!(!debug.contains("dummy-token"));
    assert!(!debug.contains("dummy-mqtt-password"));
    assert!(!debug.contains("dummy-telegram-token"));
    assert!(!debug.contains("example.invalid/webhook"));
}

#[test]
fn invalid_in_flight_ttl_is_rejected() {
    let result = Config::from_lookup(|key| match key {
        "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
        "HA_TOKEN" => Some("dummy".to_owned()),
        "MQTT_HOST" => Some("127.0.0.1".to_owned()),
        "HESTIA_IN_FLIGHT_TTL_S" => Some("89".to_owned()),
        _ => None,
    });
    assert!(result.is_err());
}

#[test]
fn sensor_reading_never_turns_missing_data_into_zero() {
    let reading: SensorReading<f64> = SensorReading::NullAttribute;
    assert_eq!(reading.ok(), None);
    assert_eq!(SensorReading::Valid(17.0).ok(), Some(17.0));
}

#[test]
fn locked_environment_names_and_safe_defaults_are_honored() {
    let config = Config::from_lookup(|key| match key {
        "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
        "HA_TOKEN" => Some("dummy".to_owned()),
        "MQTT_HOST" => Some("127.0.0.1".to_owned()),
        "HESTIA_PUBLISH_SHADOW_PREFIX" => Some("true".to_owned()),
        "HESTIA_MAX_VICARE_WRITES_PER_DAY" => Some("177".to_owned()),
        "HESTIA_PUITS_NORMAL_ENABLED" => Some("true".to_owned()),
        "HESTIA_NOTIFY_SERVICES" => Some("notify.one,notify.two".to_owned()),
        "HESTIA_SHADOW_DISCORD" => Some("true".to_owned()),
        _ => None,
    })
    .unwrap();
    assert!(config.publish_shadow_prefix);
    assert_eq!(config.max_vicare_writes_per_day(), 177);
    assert!(config.puits_normal_enabled);
    assert_eq!(config.notify_services, vec!["notify.one", "notify.two"]);
    assert!(config.shadow_discord);
    assert_eq!(config.vicare_target_service, "number");
}

#[test]
fn minimal_config_defaults_to_number_service_and_shadow_notifications_off() {
    let config = Config::from_lookup(|key| match key {
        "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
        "HA_TOKEN" => Some("dummy".to_owned()),
        "MQTT_HOST" => Some("127.0.0.1".to_owned()),
        _ => None,
    })
    .unwrap();
    assert_eq!(config.vicare_target_service, "number");
    assert!(!config.publish_shadow_prefix);
    assert!(!config.shadow_discord);
    assert_eq!(
        config.notify_services,
        vec!["notify.mobile_app_iphone_de_loic"]
    );
    assert_eq!(config.max_vicare_writes_per_day(), 200);
}
