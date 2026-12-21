//! Local-only integration tests for native InfluxDB backfill.
//!
//! The mock server binds an ephemeral loopback port. No live InfluxDB, Home
//! Assistant, MQTT broker, or secret file is contacted.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::time::Duration;

use chrono::{DateTime, NaiveDate, SecondsFormat, Utc};
use chrono_tz::Europe::Paris;
use hestia::config::Config;
use hestia::domain::model::EngineState;
use hestia::domain::types::DailyEnergy;
use hestia::influx::BackfillPlan;
use hestia::runtime::{self, BackfillOptions, InstanceLock};
use hestia::store::StoreActor;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::task::JoinHandle;

const ENTITIES: [&str; 7] = [
    "gaz_kwh_jour_effectif",
    "gaz_kwh_jour",
    "gaz_dju_jour",
    "vitrocrossal_300_cu3a_outside_temperature",
    "vitrocrossal_allumages_jour",
    "vitrocrossal_bruleur_temps_total_jour",
    "vitrocrossal_bruleur_temps_ecs_jour",
];

#[derive(Clone, Copy)]
struct MockDay {
    date: NaiveDate,
    values: [f64; 7],
}

#[derive(Debug, PartialEq)]
struct DbSnapshot {
    days: Vec<DailyEnergy>,
    engine_state: Option<String>,
    integrity: String,
}

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "hestia-influx-backfill-{}-{tag}-{}",
        std::process::id(),
        rand::random::<u64>()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn config(db: &Path, influx_url: &str) -> Config {
    let sqlite_path = db.to_string_lossy().into_owned();
    Config::from_lookup(|key| match key {
        "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
        "HA_TOKEN" => Some("dummy".to_owned()),
        "MQTT_HOST" => Some("127.0.0.1".to_owned()),
        "HESTIA_SQLITE_PATH" => Some(sqlite_path.clone()),
        "INFLUX_URL" => Some(influx_url.to_owned()),
        "INFLUX_TOKEN" => Some("integration-token".to_owned()),
        _ => None,
    })
    .unwrap()
}

fn options(since: NaiveDate, dry_run: bool) -> BackfillOptions {
    BackfillOptions {
        since: Some(since),
        dry_run,
        ..BackfillOptions::default()
    }
}

fn mock_days(today: NaiveDate) -> [MockDay; 3] {
    let yesterday = today.pred_opt().unwrap();
    let older = yesterday.pred_opt().unwrap();
    [
        MockDay {
            date: older,
            values: [40.0, 35.0, 10.0, 5.0, 3.0, 2.0, 0.5],
        },
        MockDay {
            date: yesterday,
            values: [999.0, 42.0, 8.0, 4.0, 10.0, 9.0, 1.0],
        },
        MockDay {
            date: today,
            values: [500.0, 60.0, 99.0, 1.0, 20.0, 5.0, 1.0],
        },
    ]
}

fn day_start_rfc3339(date: NaiveDate) -> String {
    let probe = date
        .and_hms_opt(12, 0, 0)
        .unwrap()
        .and_utc()
        .timestamp_millis();
    let start = hestia::clock::paris_day_start_ms(probe).unwrap();
    DateTime::<Utc>::from_timestamp_millis(start)
        .unwrap()
        .to_rfc3339_opts(SecondsFormat::Secs, true)
}

fn push_csv_table(output: &mut String, table: usize, days: &[MockDay], entity: usize) {
    writeln!(output, "#datatype,string,long,dateTime:RFC3339,double").unwrap();
    writeln!(output, "#group,false,false,false,false").unwrap();
    writeln!(output, "#default,,,").unwrap();
    writeln!(output, ",result,table,_time,_value").unwrap();
    for day in days {
        writeln!(
            output,
            ",,{table},{},{}",
            day_start_rfc3339(day.date),
            day.values[entity]
        )
        .unwrap();
    }
}

fn response_csv(days: &[MockDay; 3], entity: usize) -> String {
    let mut output = String::new();
    push_csv_table(&mut output, 0, &days[..1], entity);
    output.push('\n');
    push_csv_table(&mut output, 1, &days[1..], entity);
    output
}

async fn read_request(stream: &mut TcpStream) -> String {
    let mut bytes = Vec::new();
    let mut buffer = [0_u8; 1024];
    let header_end = loop {
        let read = stream.read(&mut buffer).await.unwrap();
        assert!(read > 0, "client closed before sending headers");
        bytes.extend_from_slice(&buffer[..read]);
        if let Some(position) = bytes.windows(4).position(|window| window == b"\r\n\r\n") {
            break position + 4;
        }
    };
    let headers = String::from_utf8_lossy(&bytes[..header_end]).into_owned();
    let content_length = headers
        .lines()
        .find_map(|line| {
            let (name, value) = line.split_once(':')?;
            name.eq_ignore_ascii_case("content-length")
                .then(|| value.trim().parse::<usize>().ok())?
        })
        .unwrap_or(0);
    let mut body = bytes.split_off(header_end);
    while body.len() < content_length {
        let read = stream.read(&mut buffer).await.unwrap();
        assert!(read > 0, "client closed before sending its body");
        body.extend_from_slice(&buffer[..read]);
    }
    body.truncate(content_length);
    format!("{headers}{}", String::from_utf8_lossy(&body))
}

fn spawn_influx_server(days: [MockDay; 3]) -> (String, JoinHandle<()>) {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    listener.set_nonblocking(true).unwrap();
    let address = listener.local_addr().unwrap();
    let listener = TcpListener::from_std(listener).unwrap();
    let task = tokio::spawn(async move {
        for _ in 0..ENTITIES.len() {
            let (mut stream, _) = listener.accept().await.unwrap();
            let request = read_request(&mut stream).await;
            let lowercase = request.to_ascii_lowercase();
            assert!(lowercase.contains("authorization: token integration-token\r\n"));
            assert!(lowercase.contains("content-type: application/vnd.flux\r\n"));
            assert!(lowercase.contains("accept: application/csv\r\n"));
            assert!(request.contains("Europe/Paris"));
            assert!(request.contains("from(bucket: \"heating\")"));
            let entity = ENTITIES
                .iter()
                .position(|entity| request.contains(&format!("r[\"entity_id\"] == \"{entity}\"")))
                .unwrap();
            let csv = response_csv(&days, entity);
            let response = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: text/csv\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{csv}",
                csv.len()
            );
            stream.write_all(response.as_bytes()).await.unwrap();
        }
    });
    (format!("http://{address}"), task)
}

async fn run_with_mock(
    mut config: Config,
    options: BackfillOptions,
    days: [MockDay; 3],
) -> anyhow::Result<BackfillPlan> {
    let (url, server) = spawn_influx_server(days);
    config.influx.as_mut().unwrap().url = url;
    let result = runtime::backfill_month(config, options).await;
    tokio::time::timeout(Duration::from_secs(5), server)
        .await
        .expect("mock InfluxDB did not receive seven queries")
        .expect("mock InfluxDB task failed");
    result
}

async fn seed_database(db: &Path, outside: NaiveDate, yesterday: NaiveDate) {
    let store = StoreActor::open(db).unwrap();
    let mut ha_day = DailyEnergy::empty(yesterday.format("%Y-%m-%d").to_string(), 123);
    ha_day.burner_starts = 7;
    ha_day.total_burner_s = 3_600.0;
    ha_day.dhw_burner_s = 600.0;
    ha_day.heat_burner_s = 3_000.0;
    ha_day.estimated_kwh = 50.0;
    ha_day.estimated_heat_kwh = 45.0;
    ha_day.estimated_dhw_kwh = 5.0;
    ha_day.target_kwh = Some(66.0);
    ha_day.gazpar_m3 = Some(4.2);
    ha_day.converter_factor = Some(11.1);
    ha_day.finalized = true;

    let mut outside_day = DailyEnergy::empty(outside.format("%Y-%m-%d").to_string(), 123);
    outside_day.estimated_kwh = 7.0;
    outside_day.avg_dju = Some(1.0);
    outside_day.ref_kwh = Some(2.0);
    outside_day.target_kwh = Some(3.0);
    outside_day.gazpar_kwh = Some(4.0);
    outside_day.finalized = true;

    let mut state = EngineState::default();
    state
        .daily_energy
        .insert(ha_day.paris_date.clone(), ha_day.clone());
    state
        .daily_energy
        .insert(outside_day.paris_date.clone(), outside_day.clone());
    store.daily_upsert(ha_day).await.unwrap();
    store.daily_upsert(outside_day).await.unwrap();
    store
        .kv_set("engine_state", &serde_json::to_string(&state).unwrap(), 123)
        .await
        .unwrap();
    store.shutdown().await.unwrap();
}

async fn snapshot(db: &Path) -> DbSnapshot {
    let store = StoreActor::open_read_only(db).unwrap();
    let days = store
        .daily_between("0000-01-01", "9999-12-31")
        .await
        .unwrap();
    let engine_state = store.kv_get("engine_state").await.unwrap();
    let integrity = store.integrity_check().await.unwrap();
    store.shutdown().await.unwrap();
    DbSnapshot {
        days,
        engine_state,
        integrity,
    }
}

fn day(snapshot: &DbSnapshot, date: NaiveDate) -> &DailyEnergy {
    let key = date.format("%Y-%m-%d").to_string();
    snapshot
        .days
        .iter()
        .find(|day| day.paris_date == key)
        .unwrap()
}

fn assert_close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
}

#[tokio::test]
async fn backfill_month_dry_run_apply_and_second_apply() {
    let dir = temp_dir("apply");
    let db = dir.join("hestia.db");
    let today = Utc::now().with_timezone(&Paris).date_naive();
    let yesterday = today.pred_opt().unwrap();
    let older = yesterday.pred_opt().unwrap();
    let outside = older.pred_opt().unwrap();
    let days = mock_days(today);
    seed_database(&db, outside, yesterday).await;
    let config = config(&db, "http://127.0.0.1:9");
    let before = snapshot(&db).await;

    let dry_plan = run_with_mock(config.clone(), options(older, true), days)
        .await
        .unwrap();
    assert_eq!(dry_plan.inserted, 1);
    assert_eq!(dry_plan.enriched, 1);
    assert_eq!(dry_plan.skipped, 0);
    assert_eq!(dry_plan.rows_to_upsert.len(), 2);
    assert_eq!(snapshot(&db).await, before, "dry-run changed SQLite");
    assert!(!PathBuf::from(format!("{}.lock", db.display())).exists());

    let apply_plan = run_with_mock(config.clone(), options(older, false), days)
        .await
        .unwrap();
    assert_eq!(apply_plan.inserted, 1);
    assert_eq!(apply_plan.enriched, 1);
    assert_close(apply_plan.sum_est_kwh, 90.0);
    assert_close(apply_plan.sum_gazpar_kwh, 77.0);
    assert_close(apply_plan.sum_ref_kwh, 160.5);

    let applied = snapshot(&db).await;
    assert_eq!(applied.integrity, "ok");
    let inserted = day(&applied, older);
    assert_eq!(inserted.burner_starts, 3);
    assert_close(inserted.total_burner_s, 7_200.0);
    assert_close(inserted.dhw_burner_s, 1_800.0);
    assert_close(inserted.estimated_kwh, 40.0);
    assert_close(inserted.estimated_heat_kwh, 29.75);
    assert_close(inserted.estimated_dhw_kwh, 10.25);
    assert_eq!(inserted.ref_kwh, Some(87.5));
    assert_eq!(inserted.gazpar_kwh, Some(35.0));

    let enriched = day(&applied, yesterday);
    assert_eq!(enriched.burner_starts, 7);
    assert_close(enriched.total_burner_s, 3_600.0);
    assert_close(enriched.dhw_burner_s, 600.0);
    assert_close(enriched.estimated_kwh, 50.0);
    assert_close(enriched.estimated_heat_kwh, 45.0);
    assert_close(enriched.estimated_dhw_kwh, 5.0);
    assert_eq!(enriched.avg_dju, Some(8.0));
    assert_eq!(enriched.ref_kwh, Some(73.0));
    assert_eq!(enriched.target_kwh, Some(66.0));
    assert_eq!(enriched.gazpar_kwh, Some(42.0));
    assert_eq!(enriched.gazpar_m3, Some(4.2));
    assert_eq!(enriched.converter_factor, Some(11.1));
    assert_eq!(day(&applied, outside), day(&before, outside));

    let state: EngineState =
        serde_json::from_str(applied.engine_state.as_deref().unwrap()).unwrap();
    for row in &applied.days {
        assert_eq!(state.daily_energy.get(&row.paris_date), Some(row));
    }

    let second = run_with_mock(config, options(older, false), days)
        .await
        .unwrap();
    assert_eq!(second.inserted, 0);
    assert_eq!(second.enriched, 0);
    assert_eq!(second.skipped, 2);
    assert!(second.rows_to_upsert.is_empty());
    assert_eq!(
        snapshot(&db).await,
        applied,
        "second apply was not idempotent"
    );
    std::fs::remove_dir_all(&dir).ok();
}

#[tokio::test]
async fn backfill_month_overwrite_replaces_influx_fields_through_sqlite() {
    let dir = temp_dir("overwrite");
    let db = dir.join("hestia.db");
    let today = Utc::now().with_timezone(&Paris).date_naive();
    let yesterday = today.pred_opt().unwrap();
    let older = yesterday.pred_opt().unwrap();
    let outside = older.pred_opt().unwrap();
    let days = mock_days(today);
    seed_database(&db, outside, yesterday).await;
    let config = config(&db, "http://127.0.0.1:9");
    let before = snapshot(&db).await;
    let mut options = options(older, false);
    options.overwrite_existing = true;

    let plan = run_with_mock(config, options, days).await.unwrap();

    assert_eq!(plan.inserted, 1);
    assert_eq!(plan.enriched, 1);
    let applied = snapshot(&db).await;
    let replaced = day(&applied, yesterday);
    assert_eq!(replaced.burner_starts, 10);
    assert_close(replaced.total_burner_s, 32_400.0);
    assert_close(replaced.dhw_burner_s, 3_600.0);
    assert_close(replaced.heat_burner_s, 28_800.0);
    assert_close(replaced.estimated_kwh, 999.0);
    assert_close(replaced.estimated_heat_kwh, 978.5);
    assert_close(replaced.estimated_dhw_kwh, 20.5);
    assert_eq!(replaced.avg_dju, Some(8.0));
    assert_eq!(replaced.ref_kwh, Some(73.0));
    assert_eq!(replaced.target_kwh, Some(61.6));
    assert_eq!(replaced.gazpar_kwh, Some(42.0));
    assert_eq!(replaced.gazpar_m3, Some(4.2));
    assert_eq!(replaced.converter_factor, Some(11.1));
    assert_eq!(day(&applied, outside), day(&before, outside));
    let state: EngineState =
        serde_json::from_str(applied.engine_state.as_deref().unwrap()).unwrap();
    for row in &applied.days {
        assert_eq!(state.daily_energy.get(&row.paris_date), Some(row));
    }
    std::fs::remove_dir_all(&dir).ok();
}

#[tokio::test]
async fn backfill_month_active_lock_blocks_apply_but_not_dry_run() {
    let dir = temp_dir("lock");
    let db = dir.join("hestia.db");
    let today = Utc::now().with_timezone(&Paris).date_naive();
    let yesterday = today.pred_opt().unwrap();
    let older = yesterday.pred_opt().unwrap();
    let outside = older.pred_opt().unwrap();
    let days = mock_days(today);
    seed_database(&db, outside, yesterday).await;
    let config = config(&db, "http://127.0.0.1:9");
    let before = snapshot(&db).await;
    let lock = InstanceLock::acquire(&db).unwrap();

    let error = runtime::backfill_month(config.clone(), options(older, false))
        .await
        .unwrap_err();
    let message = format!("{error:#}");
    assert!(message.contains("another hestiad process"), "{message}");
    assert!(message.contains("stop hestiad run"), "{message}");
    assert_eq!(snapshot(&db).await, before);

    let dry_plan = run_with_mock(config, options(older, true), days)
        .await
        .unwrap();
    assert_eq!(dry_plan.inserted, 1);
    assert_eq!(dry_plan.enriched, 1);
    assert_eq!(snapshot(&db).await, before);
    drop(lock);
    std::fs::remove_dir_all(&dir).ok();
}

#[tokio::test]
async fn backfill_month_requires_the_influx_credential_pair() {
    let dir = temp_dir("missing-config");
    let db = dir.join("hestia.db");
    let mut config = config(&db, "http://127.0.0.1:9");
    config.influx = None;

    let error = runtime::backfill_month(config, BackfillOptions::default())
        .await
        .unwrap_err();
    let message = format!("{error:#}");
    assert!(message.contains("INFLUX_URL"), "{message}");
    assert!(message.contains("INFLUX_TOKEN"), "{message}");
    assert!(!db.exists());
    std::fs::remove_dir_all(&dir).ok();
}
