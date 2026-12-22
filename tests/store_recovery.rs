//! Deterministic, local-only recovery tests for the SQLite store.
//!
//! No network, no Home Assistant, no MQTT: every test uses `:memory:` or a
//! throwaway directory under `std::env::temp_dir()`.

use chrono::{TimeZone, Utc};
use hestia::domain::types::{
    BinaryInterval, ControlDomain, DailyEnergy, IntervalKind, ShadowDiff, TempSample,
    ValveLockState,
};
use hestia::store::queries::{
    anchored_window_start, burner_dhw_split, intersect, linear_regression,
    samples_in_anchored_window, split_at_paris_midnights, step_average_24h, subtract, MsInterval,
    QueryError, DAY_MS, WINDOW_360S_MS,
};
use hestia::store::{NewActionLog, SqliteStore, StoreActor, StoreError};
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

const HOUR_MS: i64 = 3_600_000;

fn utc_ms(year: i32, month: u32, day: u32, hour: u32, minute: u32, second: u32) -> i64 {
    Utc.with_ymd_and_hms(year, month, day, hour, minute, second)
        .unwrap()
        .timestamp_millis()
}

fn temp_dir(tag: &str) -> PathBuf {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let unique = COUNTER.fetch_add(1, Ordering::SeqCst);
    let dir = std::env::temp_dir().join(format!(
        "hestia-store-recovery-{}-{tag}-{unique}",
        std::process::id()
    ));
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn shadow_diff(subject: &str) -> ShadowDiff {
    ShadowDiff {
        subject: subject.to_owned(),
        rust_value: Some("55".to_owned()),
        ha_live_value: Some("54".to_owned()),
        diverged: true,
        reason: Some("rounding".to_owned()),
    }
}

fn action(ts_ms: i64, domain: ControlDomain, service: &str, reason: &str) -> NewActionLog {
    NewActionLog {
        ts_ms,
        paris_date: hestia::clock::paris_date(ts_ms),
        domain_group: domain.as_str().to_owned(),
        domain: "number".to_owned(),
        service: service.to_owned(),
        entity_id: "number.hestia_test".to_owned(),
        payload_json: "{\"value\":1}".to_owned(),
        vicare_cost: 1,
        outcome: "ok".to_owned(),
        reason: reason.to_owned(),
    }
}

// ---------------------------------------------------------------------------
// Migrations
// ---------------------------------------------------------------------------

#[test]
fn migrations_create_all_tables_and_are_idempotent() {
    let dir = temp_dir("migrations");
    let db = dir.join("hestia.db");

    let store = SqliteStore::open(&db).unwrap();
    for table in [
        "schema_meta",
        "kv_state",
        "safety_locks",
        "binary_intervals",
        "daily_energy",
        "temp_samples",
        "action_log",
        "shadow_diff_log",
    ] {
        let count: i64 = store
            .connection()
            .query_row(
                "SELECT COUNT(*) FROM sqlite_master WHERE type = 'table' AND name = ?1",
                [table],
                |row| row.get(0),
            )
            .unwrap();
        assert_eq!(count, 1, "missing table {table}");
    }
    let version: i64 = store
        .connection()
        .query_row("SELECT MAX(version) FROM schema_meta", [], |row| row.get(0))
        .unwrap();
    assert_eq!(version, 1);

    // Reopening an already-migrated database is a no-op and keeps the data.
    store.kv_set("ecs_state", "off", 1_000).unwrap();
    drop(store);
    let reopened = SqliteStore::open(&db).unwrap();
    let version: i64 = reopened
        .connection()
        .query_row("SELECT MAX(version) FROM schema_meta", [], |row| row.get(0))
        .unwrap();
    assert_eq!(version, 1);
    assert_eq!(
        reopened.kv_get("ecs_state").unwrap(),
        Some("off".to_owned())
    );

    fs::remove_dir_all(&dir).ok();
}

#[test]
fn newer_schema_version_is_rejected() {
    let dir = temp_dir("schema-too-new");
    let db = dir.join("hestia.db");
    {
        let store = SqliteStore::open(&db).unwrap();
        store
            .connection()
            .execute("UPDATE schema_meta SET version = 99", [])
            .unwrap();
    }
    let result = SqliteStore::open(&db);
    assert!(
        matches!(
            result,
            Err(StoreError::SchemaTooNew {
                found: 99,
                supported: 1
            })
        ),
        "expected SchemaTooNew, got {result:?}"
    );
    fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// Pragmas: WAL, foreign keys, busy timeout, synchronous
// ---------------------------------------------------------------------------

#[test]
fn wal_foreign_keys_and_busy_timeout_on_file_database() {
    let dir = temp_dir("wal");
    let db = dir.join("hestia.db");
    let store = SqliteStore::open(&db).unwrap();

    let mode: String = store
        .connection()
        .query_row("PRAGMA journal_mode", [], |row| row.get(0))
        .unwrap();
    assert_eq!(mode, "wal");
    let foreign_keys: i64 = store
        .connection()
        .query_row("PRAGMA foreign_keys", [], |row| row.get(0))
        .unwrap();
    assert_eq!(foreign_keys, 1);
    let busy_timeout: i64 = store
        .connection()
        .query_row("PRAGMA busy_timeout", [], |row| row.get(0))
        .unwrap();
    assert_eq!(busy_timeout, 5_000);
    // Lot C (Q3): file-backed WAL databases run at synchronous=NORMAL (1).
    let synchronous: i64 = store
        .connection()
        .query_row("PRAGMA synchronous", [], |row| row.get(0))
        .unwrap();
    assert_eq!(
        synchronous, 1,
        "expected synchronous=NORMAL on a file-backed WAL database"
    );

    // A write in WAL mode creates the -wal sidecar next to the database.
    store.kv_set("k", "v", 1).unwrap();
    let wal_sidecar = PathBuf::from(format!("{}-wal", db.display()));
    assert!(
        wal_sidecar.exists(),
        "expected WAL sidecar at {wal_sidecar:?}"
    );

    fs::remove_dir_all(&dir).ok();
}

#[test]
fn lot_b_backup_raises_busy_timeout_to_thirty_seconds() {
    let dir = temp_dir("lotb-busy-timeout");
    let db = dir.join("hestia.db");
    let store = SqliteStore::open(&db).unwrap();
    let busy_timeout: i64 = store
        .connection()
        .query_row("PRAGMA busy_timeout", [], |row| row.get(0))
        .unwrap();
    assert_eq!(busy_timeout, 5_000, "default pragma must stay 5 s");

    // The backup operation raises the timeout so a concurrent live writer
    // cannot fail VACUUM INTO with SQLITE_BUSY.
    let destination = dir.join("backup.db");
    store.backup(&destination).unwrap();
    let busy_timeout: i64 = store
        .connection()
        .query_row("PRAGMA busy_timeout", [], |row| row.get(0))
        .unwrap();
    assert_eq!(busy_timeout, 30_000);
    assert!(destination.exists());

    // The helper is directly callable and exact.
    store.set_busy_timeout(7_500).unwrap();
    let busy_timeout: i64 = store
        .connection()
        .query_row("PRAGMA busy_timeout", [], |row| row.get(0))
        .unwrap();
    assert_eq!(busy_timeout, 7_500);

    fs::remove_dir_all(&dir).ok();
}

#[test]
fn in_memory_database_is_supported() {
    // Both the explicit constructor and the ":memory:" path work; WAL is not
    // applicable to in-memory databases but every other feature is.
    let store = SqliteStore::open_in_memory().unwrap();
    assert!(store.in_memory());
    let mode: String = store
        .connection()
        .query_row("PRAGMA journal_mode", [], |row| row.get(0))
        .unwrap();
    assert_eq!(mode, "memory");
    // synchronous=NORMAL is a file-backed WAL setting only; in-memory
    // databases keep the SQLite default (FULL = 2).
    let synchronous: i64 = store
        .connection()
        .query_row("PRAGMA synchronous", [], |row| row.get(0))
        .unwrap();
    assert_eq!(synchronous, 2);
    store.kv_set("k", "v", 1).unwrap();
    assert_eq!(store.kv_get("k").unwrap(), Some("v".to_owned()));

    let via_path = SqliteStore::open(":memory:").unwrap();
    assert!(via_path.in_memory());
    assert_eq!(via_path.path().to_str().unwrap(), ":memory:");
    via_path.kv_set("k", "v", 1).unwrap();
    assert_eq!(via_path.kv_get("k").unwrap(), Some("v".to_owned()));
}

// ---------------------------------------------------------------------------
// Retention / purge
// ---------------------------------------------------------------------------

#[test]
fn purge_respects_retention_windows_and_boundaries() {
    let store = SqliteStore::open_in_memory().unwrap();
    let now = 1_900_000_000_000i64;

    // temp_samples: 7 day retention, strict `<` cutoff.
    store
        .temp_insert(&TempSample::new("outside", now - 8 * DAY_MS, 5.0))
        .unwrap();
    store
        .temp_insert(&TempSample::new("outside", now - 7 * DAY_MS, 6.0))
        .unwrap();
    store
        .temp_insert(&TempSample::new("outside", now - 6 * DAY_MS, 7.0))
        .unwrap();

    // binary_intervals: 90 day retention for closed intervals only.
    let ancient = store
        .interval_start(IntervalKind::Burner, now - 92 * DAY_MS)
        .unwrap();
    store.interval_close(ancient, now - 91 * DAY_MS).unwrap();
    let boundary = store
        .interval_start(IntervalKind::Burner, now - 91 * DAY_MS)
        .unwrap();
    store.interval_close(boundary, now - 90 * DAY_MS).unwrap();
    let recent = store
        .interval_start(IntervalKind::Burner, now - 90 * DAY_MS)
        .unwrap();
    store.interval_close(recent, now - 89 * DAY_MS).unwrap();
    // An open interval is kept no matter how old it is.
    store
        .interval_start(IntervalKind::Burner, now - 200 * DAY_MS)
        .unwrap();

    // action_log: 90 day retention.
    store
        .action_log(&action(
            now - 91 * DAY_MS,
            ControlDomain::Heating,
            "set_mode",
            "old",
        ))
        .unwrap();
    store
        .action_log(&action(
            now - 90 * DAY_MS,
            ControlDomain::Heating,
            "set_mode",
            "boundary",
        ))
        .unwrap();
    store
        .action_log(&action(
            now - 89 * DAY_MS,
            ControlDomain::Heating,
            "set_mode",
            "recent",
        ))
        .unwrap();

    // shadow_diff_log: 30 day retention.
    store
        .shadow_log(now - 31 * DAY_MS, &shadow_diff("old"))
        .unwrap();
    store
        .shadow_log(now - 30 * DAY_MS, &shadow_diff("boundary"))
        .unwrap();
    store
        .shadow_log(now - 29 * DAY_MS, &shadow_diff("recent"))
        .unwrap();

    // daily_energy: retained unlimited.
    store
        .daily_upsert(&DailyEnergy::empty("2020-01-01", now - 1_000 * DAY_MS))
        .unwrap();

    let report = store.purge(now).unwrap();
    assert_eq!(
        report.temp_samples, 1,
        "only the 8-day-old sample is purged"
    );
    assert_eq!(
        report.binary_intervals, 1,
        "only the 91-day-old closed interval"
    );
    assert_eq!(report.action_log, 1);
    assert_eq!(report.shadow_diff_log, 1);
    assert_eq!(report.daily_energy, 0, "daily_energy is never purged");

    // Boundary rows (exactly at the cutoff) survive.
    let temps = store.temp_between("outside", 0, now).unwrap();
    let temp_ts: Vec<i64> = temps.iter().map(|sample| sample.ts_ms).collect();
    assert_eq!(temp_ts, vec![now - 7 * DAY_MS, now - 6 * DAY_MS]);

    let intervals = store.intervals_between(None, 0, now + DAY_MS).unwrap();
    assert_eq!(
        intervals.len(),
        3,
        "boundary + recent + still-open intervals"
    );
    let open = store.open_interval(IntervalKind::Burner).unwrap().unwrap();
    assert_eq!(open.started_at_ms, now - 200 * DAY_MS);
    assert_eq!(open.ended_at_ms, None);

    let actions = store.actions_between(0, now).unwrap();
    let action_reasons: Vec<&str> = actions.iter().map(|entry| entry.reason.as_str()).collect();
    assert_eq!(action_reasons, vec!["boundary", "recent"]);

    let shadows = store.shadow_between(0, now).unwrap();
    let subjects: Vec<&str> = shadows.iter().map(|entry| entry.subject.as_str()).collect();
    assert_eq!(subjects, vec!["boundary", "recent"]);

    assert!(store.daily_get("2020-01-01").unwrap().is_some());
}

// ---------------------------------------------------------------------------
// Backup + integrity
// ---------------------------------------------------------------------------

#[test]
fn backup_and_integrity_check() {
    let dir = temp_dir("backup");
    let db = dir.join("hestia.db");
    let store = SqliteStore::open(&db).unwrap();
    store.kv_set("alpha", "one", 100).unwrap();
    store
        .temp_insert(&TempSample::new("outside", 100, 4.5))
        .unwrap();
    assert_eq!(store.integrity_check().unwrap(), "ok");

    let backup_path = dir.join("backup.db");
    store.backup(&backup_path).unwrap();
    assert!(backup_path.exists());

    // The backup is a complete, consistent, independently readable database.
    let backup = SqliteStore::open(&backup_path).unwrap();
    assert_eq!(backup.integrity_check().unwrap(), "ok");
    assert_eq!(backup.kv_get("alpha").unwrap(), Some("one".to_owned()));
    assert_eq!(backup.temp_between("outside", 0, 200).unwrap().len(), 1);

    // The source database stays healthy after the backup.
    assert_eq!(store.integrity_check().unwrap(), "ok");

    fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// INTEGER timestamp ordering
// ---------------------------------------------------------------------------

#[test]
fn integer_timestamps_order_numerically_not_lexicographically() {
    let store = SqliteStore::open_in_memory().unwrap();
    // Lexicographic TEXT ordering would produce 1_000, 100_000, 25_000, ...
    for ts in [100_000i64, 9_000, 25_000, 1_000, 300_000] {
        store
            .temp_insert(&TempSample::new("salon", ts, 1.0))
            .unwrap();
    }
    let samples = store.temp_between("salon", 0, 1_000_000).unwrap();
    let ordered: Vec<i64> = samples.iter().map(|sample| sample.ts_ms).collect();
    assert_eq!(ordered, vec![1_000, 9_000, 25_000, 100_000, 300_000]);

    // The storage class really is INTEGER.
    let mut stmt = store
        .connection()
        .prepare("SELECT DISTINCT typeof(ts_ms) FROM temp_samples")
        .unwrap();
    let classes: Vec<String> = stmt
        .query_map([], |row| row.get(0))
        .unwrap()
        .collect::<Result<_, _>>()
        .unwrap();
    assert_eq!(classes, vec!["integer".to_owned()]);

    let started = store.interval_start(IntervalKind::Burner, 9_000).unwrap();
    store.interval_close(started, 100_000).unwrap();
    let mut stmt = store
        .connection()
        .prepare("SELECT DISTINCT typeof(started_at_ms) FROM binary_intervals")
        .unwrap();
    let classes: Vec<String> = stmt
        .query_map([], |row| row.get(0))
        .unwrap()
        .collect::<Result<_, _>>()
        .unwrap();
    assert_eq!(classes, vec!["integer".to_owned()]);
}

// ---------------------------------------------------------------------------
// Restart persistence / open intervals
// ---------------------------------------------------------------------------

#[test]
fn restart_preserves_open_intervals_and_state() {
    let dir = temp_dir("restart");
    let db = dir.join("hestia.db");

    {
        let store = SqliteStore::open(&db).unwrap();
        store
            .interval_start(IntervalKind::DhwCharging, 1_000)
            .unwrap();
        store.kv_set("ecs_state", "evening_charge", 1_000).unwrap();
    } // dropping the store simulates a daemon restart

    {
        let store = SqliteStore::open(&db).unwrap();
        let open = store
            .open_interval(IntervalKind::DhwCharging)
            .unwrap()
            .expect("open interval survives restart");
        assert_eq!(open.started_at_ms, 1_000);
        assert_eq!(open.ended_at_ms, None);
        assert_eq!(
            store.kv_get("ecs_state").unwrap(),
            Some("evening_charge".to_owned())
        );
        let closed = store
            .interval_close_open(IntervalKind::DhwCharging, 5_000)
            .unwrap();
        assert_eq!(closed, Some(open.id));
    }

    {
        let store = SqliteStore::open(&db).unwrap();
        assert!(store
            .open_interval(IntervalKind::DhwCharging)
            .unwrap()
            .is_none());
        let all = store
            .intervals_between(Some(IntervalKind::DhwCharging), 0, 10_000)
            .unwrap();
        assert_eq!(all.len(), 1);
        assert_eq!(all[0].started_at_ms, 1_000);
        assert_eq!(all[0].ended_at_ms, Some(5_000));
        let domain = all[0].to_domain();
        assert_eq!(domain.kind, IntervalKind::DhwCharging);
        assert_eq!(domain.ended_at_ms, Some(5_000));
    }

    fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// Safety locks: roundtrip + schema CHECK constraints
// ---------------------------------------------------------------------------

#[test]
fn safety_lock_roundtrip_and_check_constraints() {
    let store = SqliteStore::open_in_memory().unwrap();
    assert_eq!(store.safety_get("trv_chambre").unwrap(), None);

    store
        .safety_set("trv_chambre", &ValveLockState::Normal, 1)
        .unwrap();
    assert_eq!(
        store.safety_get("trv_chambre").unwrap(),
        Some(ValveLockState::Normal)
    );

    let suspecting = ValveLockState::Suspecting {
        anomaly_since_ms: 10,
        accumulated_hot_ms: 500,
        last_hot_boiler_ms: Some(9),
        last_recovery_ms: None,
    };
    store.safety_set("trv_chambre", &suspecting, 2).unwrap();
    assert_eq!(store.safety_get("trv_chambre").unwrap(), Some(suspecting));

    let recovering = ValveLockState::AutoRecovering {
        resume_at_ms: 100,
        accumulated_hot_ms: 500,
        last_hot_boiler_ms: 9,
    };
    store.safety_set("trv_chambre", &recovering, 3).unwrap();
    assert_eq!(store.safety_get("trv_chambre").unwrap(), Some(recovering));

    let locked = ValveLockState::Locked {
        locked_at_ms: 50,
        reason: "overheat".to_owned(),
    };
    store.safety_set("trv_chambre", &locked, 4).unwrap();
    assert_eq!(store.safety_get("trv_chambre").unwrap(), Some(locked));

    // CHECK constraints reject inconsistent lock rows.
    let locked_without_columns = store.connection().execute(
        "INSERT INTO safety_locks (lock_name, state, locked_at_ms, reason, updated_at_ms)
         VALUES ('bad', 'locked', NULL, NULL, 0)",
        [],
    );
    assert!(locked_without_columns.is_err());

    let normal_with_lock_column = store.connection().execute(
        "INSERT INTO safety_locks (lock_name, state, locked_at_ms, reason, updated_at_ms)
         VALUES ('bad2', 'normal', 5, 'x', 0)",
        [],
    );
    assert!(normal_with_lock_column.is_err());

    let unknown_state = store.connection().execute(
        "INSERT INTO safety_locks (lock_name, state, updated_at_ms) VALUES ('bad3', 'bogus', 0)",
        [],
    );
    assert!(unknown_state.is_err());

    // Interval CHECK: an interval cannot end before it starts.
    let backward = store.connection().execute(
        "INSERT INTO binary_intervals (kind, started_at_ms, ended_at_ms)
         VALUES ('burner', 100, 50)",
        [],
    );
    assert!(backward.is_err());

    // At most one open interval per kind.
    store.interval_start(IntervalKind::Burner, 1).unwrap();
    assert!(store.interval_start(IntervalKind::Burner, 2).is_err());
    assert!(store.interval_start(IntervalKind::DhwCharging, 2).is_ok());
}

// ---------------------------------------------------------------------------
// kv / daily / temp / action / shadow roundtrips
// ---------------------------------------------------------------------------

#[test]
fn kv_daily_temp_action_and_shadow_roundtrips() {
    let store = SqliteStore::open_in_memory().unwrap();

    // kv upsert overwrites the previous value.
    store.kv_set("ecs", "off", 1).unwrap();
    store.kv_set("ecs", "boost", 2).unwrap();
    assert_eq!(store.kv_get("ecs").unwrap(), Some("boost".to_owned()));
    assert_eq!(store.kv_get("missing").unwrap(), None);

    // daily_energy upsert + ISO-date TEXT range query.
    let mut day1 = DailyEnergy::empty("2026-01-01", 100);
    day1.burner_starts = 3;
    day1.total_burner_s = 60.0;
    day1.dhw_burner_s = 10.0;
    day1.heat_burner_s = 50.0;
    day1.finalized = true;
    day1.gazpar_kwh = Some(12.5);
    let day2 = DailyEnergy::empty("2026-01-02", 200);
    let day3 = DailyEnergy::empty("2026-01-10", 300);
    store.daily_upsert(&day1).unwrap();
    store.daily_upsert(&day2).unwrap();
    store.daily_upsert(&day3).unwrap();

    day1.total_burner_s = 90.0;
    store.daily_upsert(&day1).unwrap();
    let fetched = store.daily_get("2026-01-01").unwrap().unwrap();
    assert_eq!(fetched.total_burner_s, 90.0);
    assert_eq!(fetched.burner_starts, 3);
    assert_eq!(fetched.dhw_burner_s, 10.0);
    assert_eq!(fetched.heat_burner_s, 50.0);
    assert!(fetched.finalized);
    assert_eq!(fetched.gazpar_kwh, Some(12.5));
    assert_eq!(fetched.updated_at_ms, 100);

    let range = store.daily_between("2026-01-01", "2026-01-02").unwrap();
    let dates: Vec<&str> = range.iter().map(|day| day.paris_date.as_str()).collect();
    assert_eq!(dates, vec!["2026-01-01", "2026-01-02"]);

    // The paris_date CHECK enforces the YYYY-MM-DD shape.
    assert!(store
        .daily_upsert(&DailyEnergy::empty("01/01/2026", 0))
        .is_err());

    // temp samples: latest + last-at-or-before anchoring.
    store
        .temp_insert(&TempSample::new("outside", 100, 1.0))
        .unwrap();
    store
        .temp_insert(&TempSample::new("outside", 200, 2.0))
        .unwrap();
    store
        .temp_insert(&TempSample::new("outside", 300, 3.0))
        .unwrap();
    assert_eq!(store.temp_latest("outside").unwrap().unwrap().temp_c, 3.0);
    assert_eq!(
        store
            .temp_last_at_or_before("outside", 250)
            .unwrap()
            .unwrap()
            .ts_ms,
        200
    );
    assert!(store
        .temp_last_at_or_before("outside", 50)
        .unwrap()
        .is_none());

    // action log: exact Paris date, request metadata, outcome, and quota cost.
    let id = store
        .action_log(&action(
            100,
            ControlDomain::Ecs,
            "set_value",
            "evening charge",
        ))
        .unwrap();
    assert!(id > 0);
    let actions = store.actions_between(0, 200).unwrap();
    assert_eq!(actions.len(), 1);
    assert_eq!(actions[0].domain_group, "ecs");
    assert_eq!(actions[0].domain, "number");
    assert_eq!(actions[0].service, "set_value");
    assert_eq!(actions[0].entity_id, "number.hestia_test");
    assert_eq!(actions[0].payload_json, "{\"value\":1}");
    assert_eq!(actions[0].vicare_cost, 1);
    assert_eq!(actions[0].outcome, "ok");
    assert_eq!(actions[0].reason, "evening charge");
    assert_eq!(
        store
            .vicare_writes_for_date(&actions[0].paris_date)
            .unwrap(),
        1
    );
    assert!(store.actions_between(200, 300).unwrap().is_empty());

    // shadow diff log.
    store.shadow_log(100, &shadow_diff("ecs.target")).unwrap();
    let diffs = store.shadow_between(0, 200).unwrap();
    assert_eq!(diffs.len(), 1);
    assert_eq!(diffs[0].subject, "ecs.target");
    assert!(diffs[0].diverged);
    assert_eq!(diffs[0].rust_value.as_deref(), Some("55"));
    assert_eq!(diffs[0].ha_live_value.as_deref(), Some("54"));
    assert_eq!(diffs[0].reason.as_deref(), Some("rounding"));
}

// ---------------------------------------------------------------------------
// StoreActor: dedicated thread, async API, clean shutdown
// ---------------------------------------------------------------------------

#[tokio::test]
async fn actor_roundtrip_and_clean_shutdown() {
    let actor = StoreActor::open(":memory:").unwrap();

    actor.kv_set("k", "v", 42).await.unwrap();
    assert_eq!(actor.kv_get("k").await.unwrap(), Some("v".to_owned()));

    let locked = ValveLockState::Locked {
        locked_at_ms: 7,
        reason: "test".to_owned(),
    };
    actor
        .safety_set("trv_chambre", locked.clone(), 42)
        .await
        .unwrap();
    assert_eq!(actor.safety_get("trv_chambre").await.unwrap(), Some(locked));

    actor
        .interval_start(IntervalKind::Burner, 100)
        .await
        .unwrap();
    let open = actor
        .open_interval(IntervalKind::Burner)
        .await
        .unwrap()
        .expect("open interval via actor");
    assert_eq!(open.started_at_ms, 100);
    actor
        .interval_close_open(IntervalKind::Burner, 200)
        .await
        .unwrap();
    assert!(actor
        .open_interval(IntervalKind::Burner)
        .await
        .unwrap()
        .is_none());

    actor
        .temp_insert(TempSample::new("outside", 100, 3.5))
        .await
        .unwrap();
    assert_eq!(
        actor.temp_between("outside", 0, 200).await.unwrap().len(),
        1
    );

    actor
        .action_log(action(
            100,
            ControlDomain::Heating,
            "set_vicare_mode",
            "test",
        ))
        .await
        .unwrap();
    assert_eq!(actor.actions_between(0, 200).await.unwrap().len(), 1);

    actor.shadow_log(100, shadow_diff("s")).await.unwrap();
    assert_eq!(actor.shadow_between(0, 200).await.unwrap().len(), 1);

    actor
        .daily_upsert(DailyEnergy::empty("2026-01-01", 100))
        .await
        .unwrap();
    assert!(actor.daily_get("2026-01-01").await.unwrap().is_some());
    assert_eq!(
        actor
            .daily_between("2026-01-01", "2026-01-31")
            .await
            .unwrap()
            .len(),
        1
    );

    // Nothing is old enough to purge at now = 100.
    let report = actor.purge(100).await.unwrap();
    assert_eq!(report.temp_samples, 0);
    assert_eq!(report.binary_intervals, 0);

    assert_eq!(actor.integrity_check().await.unwrap(), "ok");

    // Clean shutdown: the actor acknowledges and its thread joins, well
    // within the timeout.
    tokio::time::timeout(Duration::from_secs(5), actor.shutdown())
        .await
        .expect("actor shutdown timed out")
        .unwrap();
}

#[tokio::test]
async fn actor_backup_then_shutdown_preserves_data() {
    let dir = temp_dir("actor-backup");
    let db = dir.join("hestia.db");
    let actor = StoreActor::open(&db).unwrap();
    actor.kv_set("k", "v", 1).await.unwrap();

    let dest = dir.join("backup.db");
    actor.backup(dest.clone()).await.unwrap();
    assert!(dest.exists());

    tokio::time::timeout(Duration::from_secs(5), actor.shutdown())
        .await
        .expect("actor shutdown timed out")
        .unwrap();

    // After a clean shutdown the database can be reopened and holds the data.
    let store = SqliteStore::open(&db).unwrap();
    assert_eq!(store.kv_get("k").unwrap(), Some("v".to_owned()));
    let backup = SqliteStore::open(&dest).unwrap();
    assert_eq!(backup.kv_get("k").unwrap(), Some("v".to_owned()));

    fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// Pure query geometry: burner / DHW intersection and subtraction
// ---------------------------------------------------------------------------

#[test]
fn dhw_outlasting_burner_splits_geometry() {
    // DHW charge starts before and ends after the burner interval: the burner
    // is fully inside DHW, and DHW outlasts the burner on both sides.
    let burner = MsInterval::new(1_000, 2_000);
    let dhw = MsInterval::new(0, 3_000);
    let split = burner_dhw_split(burner, &[dhw]);
    assert!(split.heat.is_empty(), "burner fully covered by DHW");
    assert_eq!(split.dhw, vec![MsInterval::new(1_000, 2_000)]);
    assert_eq!(
        subtract(dhw, burner),
        vec![MsInterval::new(0, 1_000), MsInterval::new(2_000, 3_000)],
        "DHW outlasts the burner on both sides"
    );

    // Partial overlap: DHW starts mid-burner and outlasts it.
    let split = burner_dhw_split(
        MsInterval::new(1_000, 2_000),
        &[MsInterval::new(1_500, 2_500)],
    );
    assert_eq!(split.heat, vec![MsInterval::new(1_000, 1_500)]);
    assert_eq!(split.dhw, vec![MsInterval::new(1_500, 2_000)]);

    // Disjoint intervals do not interact.
    let split = burner_dhw_split(
        MsInterval::new(1_000, 2_000),
        &[MsInterval::new(3_000, 4_000)],
    );
    assert_eq!(split.heat, vec![MsInterval::new(1_000, 2_000)]);
    assert!(split.dhw.is_empty());

    // Intersection of disjoint intervals is empty; touching intervals do not
    // overlap (half-open semantics).
    assert_eq!(
        intersect(MsInterval::new(0, 1_000), MsInterval::new(1_000, 2_000)),
        None
    );
    assert_eq!(
        intersect(MsInterval::new(0, 1_500), MsInterval::new(1_000, 2_000)),
        Some(MsInterval::new(1_000, 1_500))
    );

    // Multiple DHW cuts subtract one by one.
    let split = burner_dhw_split(
        MsInterval::new(0, 10_000),
        &[MsInterval::new(1_000, 2_000), MsInterval::new(5_000, 6_000)],
    );
    assert_eq!(
        split.heat,
        vec![
            MsInterval::new(0, 1_000),
            MsInterval::new(2_000, 5_000),
            MsInterval::new(6_000, 10_000)
        ]
    );
    assert_eq!(
        split.dhw,
        vec![MsInterval::new(1_000, 2_000), MsInterval::new(5_000, 6_000)]
    );
}

// ---------------------------------------------------------------------------
// Pure query geometry: Europe/Paris midnight splitting across DST
// ---------------------------------------------------------------------------

#[test]
fn dst_spring_forward_paris_day_has_23_hours() {
    // Europe/Paris on 2026-03-29: clocks jump 02:00 -> 03:00 at 01:00 UTC.
    let start = utc_ms(2026, 3, 28, 12, 0, 0);
    let end = utc_ms(2026, 3, 30, 12, 0, 0);
    let segments = split_at_paris_midnights(MsInterval::new(start, end)).unwrap();

    let dates: Vec<&str> = segments.iter().map(|seg| seg.paris_date.as_str()).collect();
    assert_eq!(dates, vec!["2026-03-28", "2026-03-29", "2026-03-30"]);

    let march_29 = &segments[1];
    assert_eq!(march_29.interval.duration_ms(), 23 * HOUR_MS);
    // 2026-03-29 00:00 local = 2026-03-28 23:00 UTC (CET, UTC+1).
    assert_eq!(march_29.interval.start_ms, utc_ms(2026, 3, 28, 23, 0, 0));
    // 2026-03-30 00:00 local = 2026-03-29 22:00 UTC (CEST, UTC+2).
    assert_eq!(march_29.interval.end_ms, utc_ms(2026, 3, 29, 22, 0, 0));

    // Segments tile the original interval without gaps or overlaps.
    assert_eq!(segments[0].interval.start_ms, start);
    assert_eq!(segments[2].interval.end_ms, end);
    for pair in segments.windows(2) {
        assert_eq!(pair[0].interval.end_ms, pair[1].interval.start_ms);
    }
}

#[test]
fn dst_fall_back_paris_day_has_25_hours() {
    // Europe/Paris on 2026-10-25: clocks fall back 03:00 -> 02:00 at 01:00 UTC.
    let start = utc_ms(2026, 10, 24, 12, 0, 0);
    let end = utc_ms(2026, 10, 26, 12, 0, 0);
    let segments = split_at_paris_midnights(MsInterval::new(start, end)).unwrap();

    let dates: Vec<&str> = segments.iter().map(|seg| seg.paris_date.as_str()).collect();
    assert_eq!(dates, vec!["2026-10-24", "2026-10-25", "2026-10-26"]);

    let october_25 = &segments[1];
    assert_eq!(october_25.interval.duration_ms(), 25 * HOUR_MS);
    // 2026-10-25 00:00 local = 2026-10-24 22:00 UTC (CEST, UTC+2).
    assert_eq!(october_25.interval.start_ms, utc_ms(2026, 10, 24, 22, 0, 0));
    // 2026-10-26 00:00 local = 2026-10-25 23:00 UTC (CET, UTC+1).
    assert_eq!(october_25.interval.end_ms, utc_ms(2026, 10, 25, 23, 0, 0));

    for pair in segments.windows(2) {
        assert_eq!(pair[0].interval.end_ms, pair[1].interval.start_ms);
    }
}

#[test]
fn split_at_paris_midnights_handles_empty_and_single_day() {
    // Empty interval -> no segments.
    assert!(split_at_paris_midnights(MsInterval::new(1_000, 1_000))
        .unwrap()
        .is_empty());

    // An interval inside a single Paris day is returned unchanged.
    let start = utc_ms(2026, 1, 15, 10, 0, 0);
    let end = utc_ms(2026, 1, 15, 12, 0, 0);
    let segments = split_at_paris_midnights(MsInterval::new(start, end)).unwrap();
    assert_eq!(segments.len(), 1);
    assert_eq!(segments[0].paris_date, "2026-01-15");
    assert_eq!(segments[0].interval, MsInterval::new(start, end));
}

// ---------------------------------------------------------------------------
// Pure queries: step integration, anchored window, linear regression
// ---------------------------------------------------------------------------

#[test]
fn step_average_24h_is_time_weighted_and_anchored() {
    let now = 1_900_000_000_000i64;

    // 10 C for 12 h then 20 C for 12 h -> 15 C.
    let samples = vec![(now - 24 * HOUR_MS, 10.0), (now - 12 * HOUR_MS, 20.0)];
    assert_eq!(step_average_24h(&samples, now), Some(15.0));

    // A sample before the window anchors the starting value:
    // 5 C for 18 h then 15 C for 6 h -> (5*18 + 15*6) / 24 = 7.5 C.
    let samples = vec![(now - 30 * HOUR_MS, 5.0), (now - 6 * HOUR_MS, 15.0)];
    assert_eq!(step_average_24h(&samples, now), Some(7.5));

    // No coverage at all -> None.
    assert_eq!(step_average_24h(&[], now), None);

    // An uncovered prefix is excluded from both integral and divisor.
    let samples = vec![(now - 12 * HOUR_MS, 20.0)];
    assert_eq!(step_average_24h(&samples, now), Some(20.0));
}

#[test]
fn anchored_360s_window_filters_samples() {
    let now = 1_900_000_000_000i64;
    let samples = vec![
        (now - 360_001, 1.0),
        (now - 360_000, 2.0),
        (now - 1_000, 3.0),
        (now, 4.0),
        (now + 1, 5.0),
    ];
    let windowed = samples_in_anchored_window(&samples, now, WINDOW_360S_MS);
    assert_eq!(
        windowed,
        vec![(now - 360_000, 2.0), (now - 1_000, 3.0), (now, 4.0)]
    );
    assert_eq!(anchored_window_start(now, WINDOW_360S_MS), now - 360_000);
}

#[test]
fn linear_regression_requires_at_least_three_points() {
    assert!(matches!(
        linear_regression(&[(1.0, 2.0), (2.0, 4.0)]),
        Err(QueryError::NotEnoughPoints {
            found: 2,
            required: 3
        })
    ));

    let fit = linear_regression(&[(0.0, 1.0), (1.0, 3.0), (2.0, 5.0), (3.0, 7.0)]).unwrap();
    assert!((fit.slope - 2.0).abs() < 1e-12);
    assert!((fit.intercept - 1.0).abs() < 1e-12);
    assert!((fit.predict(4.0) - 9.0).abs() < 1e-12);

    // All-identical x values are degenerate.
    assert!(matches!(
        linear_regression(&[(1.0, 2.0), (1.0, 3.0), (1.0, 4.0)]),
        Err(QueryError::DegenerateX)
    ));
}

#[test]
fn locked_schema_columns_and_temperature_keys_are_enforced() {
    let store = SqliteStore::open_in_memory().unwrap();
    let columns = |table: &str| {
        let mut statement = store
            .connection()
            .prepare(&format!("PRAGMA table_info({table})"))
            .unwrap();
        statement
            .query_map([], |row| row.get::<_, String>(1))
            .unwrap()
            .collect::<Result<Vec<_>, _>>()
            .unwrap()
    };
    assert_eq!(
        columns("kv_state"),
        vec!["key", "value_json", "updated_at_ms"]
    );
    assert_eq!(
        columns("action_log"),
        vec![
            "id",
            "ts_ms",
            "paris_date",
            "domain_group",
            "domain",
            "service",
            "entity_id",
            "payload_json",
            "vicare_cost",
            "outcome",
            "reason",
        ]
    );
    assert!(store
        .temp_insert(&TempSample::new("outside_temperature", 1, 4.0))
        .is_err());

    let interval = store.interval_start(IntervalKind::Burner, 10).unwrap();
    assert!(interval > 0);
    assert_eq!(
        store
            .open_interval(IntervalKind::Burner)
            .unwrap()
            .unwrap()
            .source,
        "ws"
    );
}

#[tokio::test]
async fn actor_interval_insert_preserves_history_provenance_and_open_state() {
    let actor = StoreActor::open(":memory:").unwrap();
    let closed = BinaryInterval {
        kind: IntervalKind::Burner,
        started_at_ms: 100,
        ended_at_ms: Some(200),
    };
    let open = BinaryInterval {
        kind: IntervalKind::DhwCharging,
        started_at_ms: 300,
        ended_at_ms: None,
    };

    actor.interval_insert(closed, "history").await.unwrap();
    actor.interval_insert(open, "history").await.unwrap();

    let intervals = actor.intervals_between(None, 0, 400).await.unwrap();
    assert_eq!(intervals.len(), 2);
    assert!(intervals
        .iter()
        .all(|interval| interval.source == "history"));
    assert_eq!(intervals[0].ended_at_ms, Some(200));
    assert_eq!(intervals[1].ended_at_ms, None);
    actor.shutdown().await.unwrap();
}

#[test]
fn quota_ledger_sums_only_billable_costs_by_exact_paris_date() {
    let store = SqliteStore::open_in_memory().unwrap();
    let mut accepted = action(100, ControlDomain::Heating, "set_value", "accepted");
    accepted.paris_date = "2026-01-01".to_owned();
    accepted.vicare_cost = 1;
    store.action_log(&accepted).unwrap();

    let mut shadow = action(101, ControlDomain::Heating, "set_value", "shadow");
    shadow.paris_date = "2026-01-01".to_owned();
    shadow.vicare_cost = 0;
    shadow.outcome = "shadow_noop".to_owned();
    store.action_log(&shadow).unwrap();

    let mut timeout = action(102, ControlDomain::Heating, "set_value", "timeout");
    timeout.paris_date = "2026-01-01".to_owned();
    timeout.vicare_cost = 1;
    timeout.outcome = "timeout".to_owned();
    store.action_log(&timeout).unwrap();

    let mut next_day = action(103, ControlDomain::Heating, "set_value", "next");
    next_day.paris_date = "2026-01-02".to_owned();
    next_day.vicare_cost = 1;
    store.action_log(&next_day).unwrap();

    assert_eq!(store.vicare_writes_for_date("2026-01-01").unwrap(), 2);
    assert_eq!(store.vicare_writes_for_date("2026-01-02").unwrap(), 1);
    assert_eq!(store.vicare_writes_for_date("2026-01-03").unwrap(), 0);
}

#[test]
fn read_only_open_never_creates_or_migrates_a_database() {
    let dir = temp_dir("read-only-no-create");
    let missing = dir.join("missing.db");

    let error = SqliteStore::open_read_only(&missing).unwrap_err();
    assert!(format!("{error}").contains("sqlite"), "unexpected: {error}");
    assert!(!missing.exists(), "read-only open created the database");

    let foreign = dir.join("foreign.db");
    let connection = rusqlite::Connection::open(&foreign).unwrap();
    connection
        .execute_batch(
            "CREATE TABLE unrelated (id INTEGER PRIMARY KEY); INSERT INTO unrelated VALUES (1);",
        )
        .unwrap();
    connection.close().unwrap();

    let error = SqliteStore::open_read_only(&foreign).unwrap_err();
    assert!(
        format!("{error}").contains("schema version"),
        "unexpected: {error}"
    );
    let connection = rusqlite::Connection::open(&foreign).unwrap();
    let hestia_tables: i64 = connection
        .query_row(
            "SELECT COUNT(*) FROM sqlite_master WHERE type = 'table' AND name = 'schema_meta'",
            [],
            |row| row.get(0),
        )
        .unwrap();
    assert_eq!(hestia_tables, 0, "read-only open ran migrations");
    connection.close().unwrap();
    fs::remove_dir_all(&dir).ok();
}

#[tokio::test]
async fn read_only_actor_reads_committed_wal_state_and_rejects_writes() {
    let dir = temp_dir("read-only-wal");
    let db = dir.join("hestia.db");
    let writer = SqliteStore::open(&db).unwrap();
    writer.kv_set("key", "committed-in-wal", 10).unwrap();

    let reader = StoreActor::open_read_only(&db).unwrap();
    assert_eq!(
        reader.kv_get("key").await.unwrap(),
        Some("committed-in-wal".to_owned())
    );
    let write = reader.kv_set("key", "must-not-land", 20).await;
    assert!(write.is_err(), "read-only actor accepted a write");
    assert_eq!(
        writer.kv_get("key").unwrap(),
        Some("committed-in-wal".to_owned())
    );

    reader.shutdown().await.unwrap();
    drop(writer);
    fs::remove_dir_all(&dir).ok();
}
