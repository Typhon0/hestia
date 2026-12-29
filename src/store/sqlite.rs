//! Synchronous SQLite storage built on `rusqlite`.
//!
//! [`SqliteStore`] owns one connection. It is `Send` but not `Sync`; the
//! [`StoreActor`](super::actor::StoreActor) confines it to a dedicated thread
//! for async callers. Every method that needs "now" takes it as a parameter so
//! callers (and tests) stay deterministic.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use chrono::Utc;
use rusqlite::{params, Connection, OpenFlags, OptionalExtension, Row};
use serde::{Deserialize, Serialize};

use crate::domain::types::{
    BinaryInterval, DailyEnergy, IntervalKind, ShadowDiff, TempSample, ValveLockState,
};

use super::{PurgeReport, StoreError};

/// Current schema version produced by the bundled migrations.
pub const SCHEMA_VERSION: i64 = 1;

/// Tables that distinguish a Hestia backup from an arbitrary SQLite database.
const HESTIA_TABLES: [&str; 8] = [
    "schema_meta",
    "kv_state",
    "safety_locks",
    "binary_intervals",
    "daily_energy",
    "temp_samples",
    "action_log",
    "shadow_diff_log",
];

/// Bundled migrations, applied in order. Version N is `MIGRATIONS[N-1]`.
const MIGRATIONS: &[(&str, &str)] =
    &[("0001_init", include_str!("../../migrations/0001_init.sql"))];

/// Retention windows applied by [`SqliteStore::purge`].
pub const TEMP_SAMPLES_RETENTION_MS: i64 = 7 * 24 * 60 * 60 * 1000;
pub const BINARY_INTERVALS_RETENTION_MS: i64 = 90 * 24 * 60 * 60 * 1000;
pub const ACTION_LOG_RETENTION_MS: i64 = 90 * 24 * 60 * 60 * 1000;
pub const SHADOW_DIFF_LOG_RETENTION_MS: i64 = 30 * 24 * 60 * 60 * 1000;

const DAILY_COLUMNS: &str =
    "paris_date, burner_starts, total_burner_s, dhw_burner_s, heat_burner_s, \
     estimated_kwh, estimated_heat_kwh, estimated_dhw_kwh, avg_dju, ref_kwh, target_kwh, \
     gazpar_kwh, gazpar_m3, converter_factor, finalized, updated_at_ms";

/// A `binary_intervals` row, including its database id.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StoredInterval {
    pub id: i64,
    pub kind: IntervalKind,
    pub started_at_ms: i64,
    /// `None` while the interval is still open.
    pub ended_at_ms: Option<i64>,
    /// Transport that observed the edge (`ws` by default).
    pub source: String,
}

impl StoredInterval {
    pub fn to_domain(&self) -> BinaryInterval {
        BinaryInterval {
            kind: self.kind,
            started_at_ms: self.started_at_ms,
            ended_at_ms: self.ended_at_ms,
        }
    }
}

/// A new auditable HA action. `domain_group` is the Hestia control domain;
/// `domain`/`service`/`entity_id` describe the actual HA request.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NewActionLog {
    pub ts_ms: i64,
    pub paris_date: String,
    pub domain_group: String,
    pub domain: String,
    pub service: String,
    pub entity_id: String,
    pub payload_json: String,
    pub vicare_cost: u32,
    pub outcome: String,
    pub reason: String,
}

/// An `action_log` row, including its database id.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActionLogEntry {
    pub id: i64,
    pub ts_ms: i64,
    pub paris_date: String,
    pub domain_group: String,
    pub domain: String,
    pub service: String,
    pub entity_id: String,
    pub payload_json: String,
    pub vicare_cost: u32,
    pub outcome: String,
    pub reason: String,
}

/// A `shadow_diff_log` row.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShadowDiffEntry {
    pub id: i64,
    pub ts_ms: i64,
    pub subject: String,
    pub rust_value: Option<String>,
    pub ha_live_value: Option<String>,
    pub diverged: bool,
    pub reason: Option<String>,
}

/// Complete rollback-oriented view of the persistent key/value and safety state.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StoreDump {
    pub safety_locks: BTreeMap<String, ValveLockState>,
    pub kv_state: BTreeMap<String, String>,
}

/// Synchronous SQLite store. Open with [`SqliteStore::open`] (file path or
/// `":memory:"`) or [`SqliteStore::open_in_memory`].
#[derive(Debug)]
pub struct SqliteStore {
    conn: Connection,
    path: PathBuf,
    in_memory: bool,
}

impl SqliteStore {
    /// Open (or create) a file database, or an in-memory database when
    /// `path` is exactly `":memory:"`. Applies the connection pragmas
    /// (`foreign_keys=ON`, `busy_timeout=5000`, `journal_mode=WAL` and
    /// `synchronous=NORMAL` for files) and runs pending migrations.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, StoreError> {
        let path = path.as_ref();
        if path == Path::new(":memory:") {
            return Self::open_in_memory();
        }
        let conn = Connection::open(path)?;
        Self::initialize(conn, path.to_path_buf(), false)
    }

    /// Open an existing file without creating, migrating, checkpointing, or
    /// changing its journal mode. `query_only` also blocks accidental writes
    /// through the regular store methods.
    pub fn open_read_only(path: impl AsRef<Path>) -> Result<Self, StoreError> {
        let path = path.as_ref();
        let conn = Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY)?;
        conn.execute_batch(
            "PRAGMA foreign_keys = ON; PRAGMA busy_timeout = 5000; PRAGMA query_only = ON;",
        )?;
        let store = Self {
            conn,
            path: path.to_path_buf(),
            in_memory: false,
        };
        store.check_schema_version()?;
        Ok(store)
    }

    /// Open an existing file for an online backup (`VACUUM INTO`) without
    /// creating, migrating, checkpointing, or changing its journal mode. The
    /// source connection is read-only, but unlike [`SqliteStore::open_read_only`]
    /// `query_only` stays off so `VACUUM INTO` can write the destination file.
    /// The busy timeout is raised to 30 s up front, matching [`SqliteStore::backup`].
    pub fn open_for_backup(path: impl AsRef<Path>) -> Result<Self, StoreError> {
        let path = path.as_ref();
        let conn = Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY)?;
        conn.execute_batch("PRAGMA foreign_keys = ON; PRAGMA busy_timeout = 30000;")?;
        let store = Self {
            conn,
            path: path.to_path_buf(),
            in_memory: false,
        };
        store.check_schema_version()?;
        Ok(store)
    }

    /// Open a private in-memory database. WAL does not apply to in-memory
    /// databases; every other feature behaves identically.
    pub fn open_in_memory() -> Result<Self, StoreError> {
        let conn = Connection::open_in_memory()?;
        Self::initialize(conn, PathBuf::from(":memory:"), true)
    }

    fn initialize(conn: Connection, path: PathBuf, in_memory: bool) -> Result<Self, StoreError> {
        conn.execute_batch("PRAGMA foreign_keys = ON; PRAGMA busy_timeout = 5000;")?;
        if !in_memory {
            let mode: String = conn.query_row("PRAGMA journal_mode = WAL", [], |row| row.get(0))?;
            if !mode.eq_ignore_ascii_case("wal") {
                return Err(StoreError::WalUnavailable(mode));
            }
            // Lot C (Q3): set after journal_mode=WAL, which resets
            // `synchronous` to FULL. WAL already keeps the database
            // consistent across a power loss; NORMAL only relaxes how soon
            // the last committed transactions reach the disk.
            conn.execute_batch("PRAGMA synchronous = NORMAL;")?;
        }
        let store = Self {
            conn,
            path,
            in_memory,
        };
        store.migrate()?;
        Ok(store)
    }

    /// The path this store was opened with (`":memory:"` for in-memory stores).
    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn in_memory(&self) -> bool {
        self.in_memory
    }

    /// Raw connection access for diagnostics and tests. Prefer the typed
    /// methods for all regular access.
    pub fn connection(&self) -> &Connection {
        &self.conn
    }

    // ------------------------------------------------------------------
    // Migrations
    // ------------------------------------------------------------------

    /// The applied schema version; 0 when the database has no `schema_meta`
    /// table yet (fresh database) or no version row.
    fn schema_version(&self) -> Result<i64, StoreError> {
        let table: Option<String> = self
            .conn
            .query_row(
                "SELECT name FROM sqlite_master WHERE type = 'table' AND name = 'schema_meta'",
                [],
                |row| row.get(0),
            )
            .optional()?;
        if table.is_none() {
            return Ok(0);
        }
        let version: Option<i64> =
            self.conn
                .query_row("SELECT MAX(version) FROM schema_meta", [], |row| row.get(0))?;
        Ok(version.unwrap_or(0))
    }

    /// Require the database schema version to match this binary exactly,
    /// without migrating. Shared by the read-only open variants.
    fn check_schema_version(&self) -> Result<(), StoreError> {
        let current = self.schema_version()?;
        if current > SCHEMA_VERSION {
            return Err(StoreError::SchemaTooNew {
                found: current,
                supported: SCHEMA_VERSION,
            });
        }
        if current < SCHEMA_VERSION {
            return Err(StoreError::SchemaTooOld {
                found: current,
                supported: SCHEMA_VERSION,
            });
        }
        Ok(())
    }

    fn migrate(&self) -> Result<(), StoreError> {
        let current = self.schema_version()?;
        if current > SCHEMA_VERSION {
            return Err(StoreError::SchemaTooNew {
                found: current,
                supported: SCHEMA_VERSION,
            });
        }
        if current == SCHEMA_VERSION {
            return Ok(());
        }
        let applied_at_ms = Utc::now().timestamp_millis();
        let tx = self.conn.unchecked_transaction()?;
        for (index, (name, sql)) in MIGRATIONS.iter().enumerate() {
            let version = index as i64 + 1;
            if version <= current {
                continue;
            }
            tx.execute_batch(sql)
                .map_err(|error| StoreError::Migration(format!("{name}: {error}")))?;
            tx.execute(
                "INSERT INTO schema_meta (version, applied_at_ms) VALUES (?1, ?2) \
                 ON CONFLICT(version) DO NOTHING",
                params![version, applied_at_ms],
            )?;
        }
        tx.commit()?;
        Ok(())
    }

    // ------------------------------------------------------------------
    // kv_state
    // ------------------------------------------------------------------

    pub fn kv_get(&self, key: &str) -> Result<Option<String>, StoreError> {
        let value = self
            .conn
            .query_row(
                "SELECT value_json FROM kv_state WHERE key = ?1",
                [key],
                |row| row.get(0),
            )
            .optional()?;
        Ok(value)
    }

    pub fn kv_set(&self, key: &str, value: &str, now_ms: i64) -> Result<(), StoreError> {
        self.conn.execute(
            "INSERT INTO kv_state (key, value_json, updated_at_ms) VALUES (?1, ?2, ?3) \
             ON CONFLICT(key) DO UPDATE SET value_json = excluded.value_json, \
             updated_at_ms = excluded.updated_at_ms",
            params![key, value, now_ms],
        )?;
        Ok(())
    }

    // ------------------------------------------------------------------
    // safety_locks
    // ------------------------------------------------------------------

    pub fn safety_get(&self, lock_key: &str) -> Result<Option<ValveLockState>, StoreError> {
        let row: Option<SafetyRow> = self
            .conn
            .query_row(
                "SELECT state, anomaly_since_ms, accumulated_hot_ms, last_hot_boiler_ms, \
                 last_auto_recovery_ms, recovery_resume_at_ms, locked_at_ms, reason \
                 FROM safety_locks WHERE lock_name = ?1",
                [lock_key],
                |row| {
                    Ok(SafetyRow {
                        state: row.get(0)?,
                        anomaly_since_ms: row.get(1)?,
                        accumulated_hot_ms: row.get(2)?,
                        last_hot_boiler_ms: row.get(3)?,
                        last_recovery_ms: row.get(4)?,
                        resume_at_ms: row.get(5)?,
                        locked_at_ms: row.get(6)?,
                        reason: row.get(7)?,
                    })
                },
            )
            .optional()?;
        match row {
            Some(row) => Ok(Some(row.to_state()?)),
            None => Ok(None),
        }
    }

    pub fn safety_set(
        &self,
        lock_key: &str,
        state: &ValveLockState,
        now_ms: i64,
    ) -> Result<(), StoreError> {
        let row = SafetyRow::from_state(state);
        self.conn.execute(
            "INSERT INTO safety_locks (lock_name, state, anomaly_since_ms, accumulated_hot_ms, \
             last_hot_boiler_ms, last_auto_recovery_ms, recovery_resume_at_ms, locked_at_ms, reason, updated_at_ms) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10) \
             ON CONFLICT(lock_name) DO UPDATE SET state = excluded.state, \
             anomaly_since_ms = excluded.anomaly_since_ms, \
             accumulated_hot_ms = excluded.accumulated_hot_ms, \
             last_hot_boiler_ms = excluded.last_hot_boiler_ms, \
             last_auto_recovery_ms = excluded.last_auto_recovery_ms, \
             recovery_resume_at_ms = excluded.recovery_resume_at_ms, \
             locked_at_ms = excluded.locked_at_ms, \
             reason = excluded.reason, \
             updated_at_ms = excluded.updated_at_ms",
            params![
                lock_key,
                row.state,
                row.anomaly_since_ms,
                row.accumulated_hot_ms,
                row.last_hot_boiler_ms,
                row.last_recovery_ms,
                row.resume_at_ms,
                row.locked_at_ms,
                row.reason,
                now_ms
            ],
        )?;
        Ok(())
    }

    // ------------------------------------------------------------------
    // binary_intervals
    // ------------------------------------------------------------------

    /// Open a new interval. Fails when the kind already has an open interval
    /// (enforced by a unique partial index).
    /// Insert one reconstructed interval directly, including its final state.
    pub fn interval_insert(
        &self,
        interval: &BinaryInterval,
        source: &str,
    ) -> Result<i64, StoreError> {
        self.conn.execute(
            "INSERT INTO binary_intervals (kind, started_at_ms, ended_at_ms, source) \
             VALUES (?1, ?2, ?3, ?4)",
            params![
                interval.kind.as_str(),
                interval.started_at_ms,
                interval.ended_at_ms,
                source
            ],
        )?;
        Ok(self.conn.last_insert_rowid())
    }

    pub fn interval_start(
        &self,
        kind: IntervalKind,
        started_at_ms: i64,
    ) -> Result<i64, StoreError> {
        self.conn.execute(
            "INSERT INTO binary_intervals (kind, started_at_ms) VALUES (?1, ?2)",
            params![kind.as_str(), started_at_ms],
        )?;
        Ok(self.conn.last_insert_rowid())
    }

    /// Close an open interval by id, or truncate an existing end to an earlier
    /// timestamp (boot auto-repair of outage-corrupted rows). Returns `false`
    /// when the interval does not exist or already ends at or before
    /// `ended_at_ms`. Fails the CHECK constraint when `ended_at_ms` precedes
    /// the start.
    pub fn interval_close(&self, id: i64, ended_at_ms: i64) -> Result<bool, StoreError> {
        let updated = self.conn.execute(
            "UPDATE binary_intervals SET ended_at_ms = ?2 \
             WHERE id = ?1 AND (ended_at_ms IS NULL OR ended_at_ms > ?2)",
            params![id, ended_at_ms],
        )?;
        Ok(updated > 0)
    }

    /// Close the currently open interval of `kind`, returning its id, or
    /// `None` when no interval is open.
    pub fn interval_close_open(
        &self,
        kind: IntervalKind,
        ended_at_ms: i64,
    ) -> Result<Option<i64>, StoreError> {
        let open_id: Option<i64> = self
            .conn
            .query_row(
                "SELECT id FROM binary_intervals WHERE kind = ?1 AND ended_at_ms IS NULL",
                [kind.as_str()],
                |row| row.get(0),
            )
            .optional()?;
        match open_id {
            Some(id) => {
                self.interval_close(id, ended_at_ms)?;
                Ok(Some(id))
            }
            None => Ok(None),
        }
    }

    pub fn open_interval(&self, kind: IntervalKind) -> Result<Option<StoredInterval>, StoreError> {
        let mut statement = self.conn.prepare(
            "SELECT id, kind, started_at_ms, ended_at_ms, source FROM binary_intervals \
             WHERE kind = ?1 AND ended_at_ms IS NULL",
        )?;
        let mut rows = statement.query([kind.as_str()])?;
        match rows.next()? {
            Some(row) => Ok(Some(row_to_stored_interval(row)?)),
            None => Ok(None),
        }
    }

    /// Intervals overlapping the half-open window `[start_ms, end_ms)`. Open
    /// intervals overlap any window that starts after their begin. `kind =
    /// None` matches both kinds.
    pub fn intervals_between(
        &self,
        kind: Option<IntervalKind>,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<StoredInterval>, StoreError> {
        let mut statement = self.conn.prepare(
            "SELECT id, kind, started_at_ms, ended_at_ms, source FROM binary_intervals \
             WHERE (?1 IS NULL OR kind = ?1) \
             AND started_at_ms < ?3 \
             AND (ended_at_ms IS NULL OR ended_at_ms > ?2) \
             ORDER BY started_at_ms, id",
        )?;
        let kind_str = kind.map(|value| value.as_str());
        let rows = statement.query_map(params![kind_str, start_ms, end_ms], |row| {
            Ok((
                row.get::<_, i64>(0)?,
                row.get::<_, String>(1)?,
                row.get::<_, i64>(2)?,
                row.get::<_, Option<i64>>(3)?,
                row.get::<_, String>(4)?,
            ))
        })?;
        let mut intervals = Vec::new();
        for row in rows {
            let (id, kind_raw, started_at_ms, ended_at_ms, source) = row?;
            intervals.push(StoredInterval {
                id,
                kind: parse_interval_kind(&kind_raw)?,
                started_at_ms,
                ended_at_ms,
                source,
            });
        }
        Ok(intervals)
    }

    // ------------------------------------------------------------------
    // temp_samples
    // ------------------------------------------------------------------

    /// Insert a sample; an existing `(sensor_key, ts_ms)` row is overwritten.
    pub fn temp_insert(&self, sample: &TempSample) -> Result<(), StoreError> {
        self.conn.execute(
            "INSERT INTO temp_samples (sensor_key, ts_ms, temp_c) VALUES (?1, ?2, ?3) \
             ON CONFLICT(sensor_key, ts_ms) DO UPDATE SET temp_c = excluded.temp_c",
            params![sample.sensor_key, sample.ts_ms, sample.temp_c],
        )?;
        Ok(())
    }

    /// Samples in the half-open window `[start_ms, end_ms)`, oldest first.
    pub fn temp_between(
        &self,
        sensor_key: &str,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<TempSample>, StoreError> {
        let mut statement = self.conn.prepare(
            "SELECT sensor_key, ts_ms, temp_c FROM temp_samples \
             WHERE sensor_key = ?1 AND ts_ms >= ?2 AND ts_ms < ?3 \
             ORDER BY ts_ms",
        )?;
        let rows =
            statement.query_map(params![sensor_key, start_ms, end_ms], row_to_temp_sample)?;
        let mut samples = Vec::new();
        for row in rows {
            samples.push(row?);
        }
        Ok(samples)
    }

    pub fn temp_latest(&self, sensor_key: &str) -> Result<Option<TempSample>, StoreError> {
        let sample = self
            .conn
            .query_row(
                "SELECT sensor_key, ts_ms, temp_c FROM temp_samples \
                 WHERE sensor_key = ?1 ORDER BY ts_ms DESC LIMIT 1",
                [sensor_key],
                row_to_temp_sample,
            )
            .optional()?;
        Ok(sample)
    }

    /// The most recent sample at or before `ts_ms`; used to anchor step
    /// integration at a window start.
    pub fn temp_last_at_or_before(
        &self,
        sensor_key: &str,
        ts_ms: i64,
    ) -> Result<Option<TempSample>, StoreError> {
        let sample = self
            .conn
            .query_row(
                "SELECT sensor_key, ts_ms, temp_c FROM temp_samples \
                 WHERE sensor_key = ?1 AND ts_ms <= ?2 \
                 ORDER BY ts_ms DESC LIMIT 1",
                params![sensor_key, ts_ms],
                row_to_temp_sample,
            )
            .optional()?;
        Ok(sample)
    }

    /// Samples at or after `cutoff_ms` plus the single anchor sample (the
    /// latest sample at or before the cutoff), oldest first. Used to hydrate
    /// the in-memory `temp_samples` cache at daemon startup: the anchor keeps
    /// step integrations (gas 24 h average, aeration 360 s gradient) exact
    /// across the cutoff. Runs on the covering `PRIMARY KEY (sensor_key,
    /// ts_ms)` index — no full scan.
    pub fn temp_samples_since_with_anchor(
        &self,
        sensor_key: &str,
        cutoff_ms: i64,
    ) -> Result<Vec<TempSample>, StoreError> {
        let mut statement = self.conn.prepare(
            "SELECT sensor_key, ts_ms, temp_c FROM temp_samples \
             WHERE sensor_key = ?1 AND ts_ms >= COALESCE( \
                 (SELECT MAX(ts_ms) FROM temp_samples \
                  WHERE sensor_key = ?1 AND ts_ms <= ?2), \
                 ?2) \
             ORDER BY ts_ms ASC",
        )?;
        let rows = statement.query_map(params![sensor_key, cutoff_ms], row_to_temp_sample)?;
        let mut samples = Vec::new();
        for row in rows {
            samples.push(row?);
        }
        Ok(samples)
    }

    // ------------------------------------------------------------------
    // action_log
    // ------------------------------------------------------------------

    pub fn action_log(&self, entry: &NewActionLog) -> Result<i64, StoreError> {
        let vicare_cost = i64::from(entry.vicare_cost);
        self.conn.execute(
            "INSERT INTO action_log (ts_ms, paris_date, domain_group, domain, service, \
             entity_id, payload_json, vicare_cost, outcome, reason) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10)",
            params![
                entry.ts_ms,
                entry.paris_date,
                entry.domain_group,
                entry.domain,
                entry.service,
                entry.entity_id,
                entry.payload_json,
                vicare_cost,
                entry.outcome,
                entry.reason
            ],
        )?;
        Ok(self.conn.last_insert_rowid())
    }

    pub fn actions_between(
        &self,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<ActionLogEntry>, StoreError> {
        let mut statement = self.conn.prepare(
            "SELECT id, ts_ms, paris_date, domain_group, domain, service, entity_id, \
             payload_json, vicare_cost, outcome, reason FROM action_log \
             WHERE ts_ms >= ?1 AND ts_ms < ?2 ORDER BY ts_ms, id",
        )?;
        let rows = statement.query_map(params![start_ms, end_ms], |row| {
            Ok((
                row.get::<_, i64>(0)?,
                row.get::<_, i64>(1)?,
                row.get::<_, String>(2)?,
                row.get::<_, String>(3)?,
                row.get::<_, String>(4)?,
                row.get::<_, String>(5)?,
                row.get::<_, String>(6)?,
                row.get::<_, String>(7)?,
                row.get::<_, i64>(8)?,
                row.get::<_, String>(9)?,
                row.get::<_, String>(10)?,
            ))
        })?;
        let mut entries = Vec::new();
        for row in rows {
            let (
                id,
                ts_ms,
                paris_date,
                domain_group,
                domain,
                service,
                entity_id,
                payload_json,
                vicare_cost,
                outcome,
                reason,
            ) = row?;
            let vicare_cost = u32::try_from(vicare_cost)
                .map_err(|_| StoreError::IntegerOutOfRange("vicare_cost"))?;
            entries.push(ActionLogEntry {
                id,
                ts_ms,
                paris_date,
                domain_group,
                domain,
                service,
                entity_id,
                payload_json,
                vicare_cost,
                outcome,
                reason,
            });
        }
        Ok(entries)
    }

    /// Sum billable ViCare requests for one exact Europe/Paris date. Costs are
    /// zero for shadow, deduplicated, suspended, and quota-rejected records.
    pub fn vicare_writes_for_date(&self, paris_date: &str) -> Result<u32, StoreError> {
        let raw: i64 = self.conn.query_row(
            "SELECT COALESCE(SUM(vicare_cost), 0) FROM action_log WHERE paris_date = ?1",
            [paris_date],
            |row| row.get(0),
        )?;
        u32::try_from(raw).map_err(|_| StoreError::IntegerOutOfRange("vicare_cost"))
    }

    // ------------------------------------------------------------------
    // shadow_diff_log
    // ------------------------------------------------------------------

    pub fn shadow_log(&self, ts_ms: i64, diff: &ShadowDiff) -> Result<i64, StoreError> {
        self.conn.execute(
            "INSERT INTO shadow_diff_log (ts_ms, subject, rust_value, ha_live_value, diverged, reason) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6)",
            params![
                ts_ms,
                diff.subject,
                diff.rust_value,
                diff.ha_live_value,
                diff.diverged,
                diff.reason
            ],
        )?;
        Ok(self.conn.last_insert_rowid())
    }

    pub fn shadow_between(
        &self,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<ShadowDiffEntry>, StoreError> {
        let mut statement = self.conn.prepare(
            "SELECT id, ts_ms, subject, rust_value, ha_live_value, diverged, reason \
             FROM shadow_diff_log WHERE ts_ms >= ?1 AND ts_ms < ?2 ORDER BY ts_ms, id",
        )?;
        let rows = statement.query_map(params![start_ms, end_ms], |row| {
            Ok(ShadowDiffEntry {
                id: row.get(0)?,
                ts_ms: row.get(1)?,
                subject: row.get(2)?,
                rust_value: row.get(3)?,
                ha_live_value: row.get(4)?,
                diverged: row.get(5)?,
                reason: row.get(6)?,
            })
        })?;
        let mut entries = Vec::new();
        for row in rows {
            entries.push(row?);
        }
        Ok(entries)
    }

    // ------------------------------------------------------------------
    // daily_energy
    // ------------------------------------------------------------------

    /// Insert or replace the whole row for `day.paris_date`.
    pub fn daily_upsert(&self, day: &DailyEnergy) -> Result<(), StoreError> {
        let burner_starts = i64::try_from(day.burner_starts)
            .map_err(|_| StoreError::IntegerOutOfRange("burner_starts"))?;
        self.conn.execute(
            "INSERT INTO daily_energy (paris_date, burner_starts, total_burner_s, dhw_burner_s, \
             heat_burner_s, estimated_kwh, estimated_heat_kwh, estimated_dhw_kwh, avg_dju, \
             ref_kwh, target_kwh, gazpar_kwh, gazpar_m3, converter_factor, finalized, updated_at_ms) \
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13, ?14, ?15, ?16) \
             ON CONFLICT(paris_date) DO UPDATE SET burner_starts = excluded.burner_starts, \
             total_burner_s = excluded.total_burner_s, dhw_burner_s = excluded.dhw_burner_s, \
             heat_burner_s = excluded.heat_burner_s, estimated_kwh = excluded.estimated_kwh, \
             estimated_heat_kwh = excluded.estimated_heat_kwh, \
             estimated_dhw_kwh = excluded.estimated_dhw_kwh, avg_dju = excluded.avg_dju, \
             ref_kwh = excluded.ref_kwh, target_kwh = excluded.target_kwh, \
             gazpar_kwh = excluded.gazpar_kwh, gazpar_m3 = excluded.gazpar_m3, \
             converter_factor = excluded.converter_factor, finalized = excluded.finalized, \
             updated_at_ms = excluded.updated_at_ms",
            params![
                day.paris_date,
                burner_starts,
                day.total_burner_s,
                day.dhw_burner_s,
                day.heat_burner_s,
                day.estimated_kwh,
                day.estimated_heat_kwh,
                day.estimated_dhw_kwh,
                day.avg_dju,
                day.ref_kwh,
                day.target_kwh,
                day.gazpar_kwh,
                day.gazpar_m3,
                day.converter_factor,
                day.finalized,
                day.updated_at_ms
            ],
        )?;
        Ok(())
    }

    pub fn daily_get(&self, paris_date: &str) -> Result<Option<DailyEnergy>, StoreError> {
        let sql = format!("SELECT {DAILY_COLUMNS} FROM daily_energy WHERE paris_date = ?1");
        let day = self
            .conn
            .query_row(&sql, [paris_date], row_to_daily_energy)
            .optional()?;
        Ok(day)
    }

    /// Inclusive range on the ISO `YYYY-MM-DD` text key, oldest first.
    pub fn daily_between(
        &self,
        start_date: &str,
        end_date: &str,
    ) -> Result<Vec<DailyEnergy>, StoreError> {
        let sql = format!(
            "SELECT {DAILY_COLUMNS} FROM daily_energy \
             WHERE paris_date >= ?1 AND paris_date <= ?2 ORDER BY paris_date"
        );
        let mut statement = self.conn.prepare(&sql)?;
        let rows = statement.query_map(params![start_date, end_date], row_to_daily_energy)?;
        let mut days = Vec::new();
        for row in rows {
            days.push(row?);
        }
        Ok(days)
    }

    // ------------------------------------------------------------------
    // Maintenance: purge, backup, integrity
    // ------------------------------------------------------------------

    /// Delete rows past their retention window, relative to the caller-provided
    /// `now_ms`. Open intervals and `daily_energy` rows are never purged.
    /// Rows exactly at the cutoff are kept (strict `<`).
    pub fn purge(&self, now_ms: i64) -> Result<PurgeReport, StoreError> {
        let tx = self.conn.unchecked_transaction()?;
        let temp_samples = tx.execute(
            "DELETE FROM temp_samples WHERE ts_ms < ?1",
            [now_ms - TEMP_SAMPLES_RETENTION_MS],
        )?;
        let binary_intervals = tx.execute(
            "DELETE FROM binary_intervals WHERE ended_at_ms IS NOT NULL AND ended_at_ms < ?1",
            [now_ms - BINARY_INTERVALS_RETENTION_MS],
        )?;
        let action_log = tx.execute(
            "DELETE FROM action_log WHERE ts_ms < ?1",
            [now_ms - ACTION_LOG_RETENTION_MS],
        )?;
        let shadow_diff_log = tx.execute(
            "DELETE FROM shadow_diff_log WHERE ts_ms < ?1",
            [now_ms - SHADOW_DIFF_LOG_RETENTION_MS],
        )?;
        tx.commit()?;
        Ok(PurgeReport {
            temp_samples,
            binary_intervals,
            action_log,
            shadow_diff_log,
            daily_energy: 0,
        })
    }

    /// Read every key/value and safety-lock row for a rollback dump.
    pub fn dump_state(&self) -> Result<StoreDump, StoreError> {
        let lock_keys = {
            let mut statement = self.conn.prepare("SELECT lock_name FROM safety_locks")?;
            let rows = statement.query_map([], |row| row.get::<_, String>(0))?;
            rows.collect::<Result<Vec<_>, _>>()?
        };
        let mut safety_locks = BTreeMap::new();
        for key in lock_keys {
            if let Some(state) = self.safety_get(&key)? {
                safety_locks.insert(key, state);
            }
        }

        let mut kv_state = BTreeMap::new();
        {
            let mut statement = self.conn.prepare("SELECT key, value_json FROM kv_state")?;
            let rows = statement.query_map([], |row| {
                Ok((row.get::<_, String>(0)?, row.get::<_, String>(1)?))
            })?;
            for row in rows {
                let (key, value) = row?;
                kv_state.insert(key, value);
            }
        }
        Ok(StoreDump {
            safety_locks,
            kv_state,
        })
    }

    /// Consistent online backup via `VACUUM INTO`. The destination must not
    /// exist yet.
    ///
    /// The busy timeout is raised to 30 s for this operation so a concurrent
    /// live-daemon writer holds the lock long enough to fail a backup with
    /// `SQLITE_BUSY` only in genuinely pathological cases.
    pub fn backup(&self, destination: impl AsRef<Path>) -> Result<(), StoreError> {
        let destination = destination.as_ref();
        let destination_str = destination.to_str().ok_or_else(|| {
            StoreError::Backup(format!(
                "destination path {} is not valid UTF-8",
                destination.display()
            ))
        })?;
        self.set_busy_timeout(30_000)?;
        self.conn.execute("VACUUM INTO ?1", [destination_str])?;
        Ok(())
    }

    /// Set the SQLite busy timeout (milliseconds) on this connection.
    ///
    /// Used to give lock-sensitive operations such as `VACUUM INTO` more
    /// headroom against a concurrent writer than the default 5 s.
    pub fn set_busy_timeout(&self, millis: u32) -> Result<(), StoreError> {
        // `millis` is a `u32`, so the interpolated pragma cannot inject SQL.
        self.conn
            .execute_batch(&format!("PRAGMA busy_timeout = {millis};"))?;
        Ok(())
    }

    /// `PRAGMA integrity_check`; returns `"ok"` for a healthy database.
    pub fn integrity_check(&self) -> Result<String, StoreError> {
        run_integrity_check(&self.conn)
    }
}

/// Verify a standalone backup without creating, migrating, or checkpointing it.
///
/// SQLite's `immutable=1` URI mode opens the main database file read-only and
/// deliberately ignores WAL sidecars. `VACUUM INTO` produces the standalone,
/// consistent artifact this check expects.
pub fn verify_backup(path: &Path) -> Result<(), StoreError> {
    let absolute = path
        .canonicalize()
        .map_err(|error| StoreError::Backup(format!("resolve {}: {error}", path.display())))?;
    let mut uri = url::Url::from_file_path(&absolute)
        .map_err(|_| StoreError::Backup(format!("represent {} as a file URI", path.display())))?;
    uri.set_query(Some("immutable=1"));
    let connection = Connection::open_with_flags(
        uri.as_str(),
        OpenFlags::SQLITE_OPEN_READ_ONLY | OpenFlags::SQLITE_OPEN_URI,
    )
    .map_err(|error| {
        StoreError::Backup(format!(
            "open {} as immutable read-only: {error}",
            path.display()
        ))
    })?;
    verify_backup_connection(&connection)
}

fn verify_backup_connection(connection: &Connection) -> Result<(), StoreError> {
    let integrity = run_integrity_check(connection)?;
    if integrity.trim() != "ok" {
        return Err(StoreError::Backup(format!(
            "integrity_check failed: {integrity}"
        )));
    }

    for table in HESTIA_TABLES {
        let present = connection
            .query_row(
                "SELECT name FROM sqlite_master WHERE type = 'table' AND name = ?1",
                [table],
                |row| row.get::<_, String>(0),
            )
            .optional()?;
        if present.is_none() {
            return Err(StoreError::Backup(format!(
                "missing required Hestia table `{table}`"
            )));
        }
    }

    let version: i64 = connection.query_row(
        "SELECT COALESCE(MAX(version), 0) FROM schema_meta",
        [],
        |row| row.get(0),
    )?;
    if version != SCHEMA_VERSION {
        return Err(StoreError::Backup(format!(
            "expected schema version {SCHEMA_VERSION}, found {version}"
        )));
    }
    Ok(())
}

fn run_integrity_check(connection: &Connection) -> Result<String, StoreError> {
    let mut statement = connection.prepare("PRAGMA integrity_check")?;
    let rows = statement.query_map([], |row| row.get::<_, String>(0))?;
    let mut messages = Vec::new();
    for row in rows {
        messages.push(row?);
    }
    Ok(messages.join("; "))
}

// ---------------------------------------------------------------------------
// Row mapping helpers
// ---------------------------------------------------------------------------

fn parse_interval_kind(raw: &str) -> Result<IntervalKind, StoreError> {
    match raw {
        "burner" => Ok(IntervalKind::Burner),
        "dhw_charging" => Ok(IntervalKind::DhwCharging),
        other => Err(StoreError::CorruptRow(format!(
            "unknown interval kind `{other}`"
        ))),
    }
}

fn row_to_stored_interval(row: &Row<'_>) -> Result<StoredInterval, StoreError> {
    let kind_raw: String = row.get(1)?;
    Ok(StoredInterval {
        id: row.get(0)?,
        kind: parse_interval_kind(&kind_raw)?,
        started_at_ms: row.get(2)?,
        ended_at_ms: row.get(3)?,
        source: row.get(4)?,
    })
}

fn row_to_temp_sample(row: &Row<'_>) -> rusqlite::Result<TempSample> {
    Ok(TempSample {
        sensor_key: row.get("sensor_key")?,
        ts_ms: row.get("ts_ms")?,
        temp_c: row.get("temp_c")?,
    })
}

fn row_to_daily_energy(row: &Row<'_>) -> rusqlite::Result<DailyEnergy> {
    let burner_starts_raw: i64 = row.get("burner_starts")?;
    let burner_starts = u64::try_from(burner_starts_raw).map_err(|error| {
        rusqlite::Error::FromSqlConversionFailure(
            1,
            rusqlite::types::Type::Integer,
            Box::new(error),
        )
    })?;
    Ok(DailyEnergy {
        paris_date: row.get("paris_date")?,
        burner_starts,
        total_burner_s: row.get("total_burner_s")?,
        dhw_burner_s: row.get("dhw_burner_s")?,
        heat_burner_s: row.get("heat_burner_s")?,
        estimated_kwh: row.get("estimated_kwh")?,
        estimated_heat_kwh: row.get("estimated_heat_kwh")?,
        estimated_dhw_kwh: row.get("estimated_dhw_kwh")?,
        avg_dju: row.get("avg_dju")?,
        ref_kwh: row.get("ref_kwh")?,
        target_kwh: row.get("target_kwh")?,
        gazpar_kwh: row.get("gazpar_kwh")?,
        gazpar_m3: row.get("gazpar_m3")?,
        converter_factor: row.get("converter_factor")?,
        finalized: row.get("finalized")?,
        updated_at_ms: row.get("updated_at_ms")?,
    })
}

/// Raw `safety_locks` columns, mapped to/from [`ValveLockState`].
struct SafetyRow {
    state: String,
    anomaly_since_ms: Option<i64>,
    accumulated_hot_ms: i64,
    last_hot_boiler_ms: Option<i64>,
    last_recovery_ms: Option<i64>,
    resume_at_ms: Option<i64>,
    locked_at_ms: Option<i64>,
    reason: Option<String>,
}

impl SafetyRow {
    fn from_state(state: &ValveLockState) -> Self {
        match state {
            ValveLockState::Normal => Self {
                state: "normal".to_owned(),
                anomaly_since_ms: None,
                accumulated_hot_ms: 0,
                last_hot_boiler_ms: None,
                last_recovery_ms: None,
                resume_at_ms: None,
                locked_at_ms: None,
                reason: None,
            },
            ValveLockState::Suspecting {
                anomaly_since_ms,
                accumulated_hot_ms,
                last_hot_boiler_ms,
                last_recovery_ms,
            } => Self {
                state: "suspecting".to_owned(),
                anomaly_since_ms: Some(*anomaly_since_ms),
                accumulated_hot_ms: *accumulated_hot_ms,
                last_hot_boiler_ms: *last_hot_boiler_ms,
                last_recovery_ms: *last_recovery_ms,
                resume_at_ms: None,
                locked_at_ms: None,
                reason: None,
            },
            ValveLockState::AutoRecovering {
                resume_at_ms,
                accumulated_hot_ms,
                last_hot_boiler_ms,
            } => Self {
                state: "auto_recovering".to_owned(),
                anomaly_since_ms: None,
                accumulated_hot_ms: *accumulated_hot_ms,
                last_hot_boiler_ms: Some(*last_hot_boiler_ms),
                last_recovery_ms: None,
                resume_at_ms: Some(*resume_at_ms),
                locked_at_ms: None,
                reason: None,
            },
            ValveLockState::Locked {
                locked_at_ms,
                reason,
            } => Self {
                state: "locked".to_owned(),
                anomaly_since_ms: None,
                accumulated_hot_ms: 0,
                last_hot_boiler_ms: None,
                last_recovery_ms: None,
                resume_at_ms: None,
                locked_at_ms: Some(*locked_at_ms),
                reason: Some(reason.clone()),
            },
        }
    }

    fn to_state(&self) -> Result<ValveLockState, StoreError> {
        match self.state.as_str() {
            "normal" => Ok(ValveLockState::Normal),
            "suspecting" => Ok(ValveLockState::Suspecting {
                anomaly_since_ms: self.anomaly_since_ms.ok_or_else(|| {
                    StoreError::CorruptRow("suspecting row without anomaly_since_ms".to_owned())
                })?,
                accumulated_hot_ms: self.accumulated_hot_ms,
                last_hot_boiler_ms: self.last_hot_boiler_ms,
                last_recovery_ms: self.last_recovery_ms,
            }),
            "auto_recovering" => Ok(ValveLockState::AutoRecovering {
                resume_at_ms: self.resume_at_ms.ok_or_else(|| {
                    StoreError::CorruptRow("auto_recovering row without resume_at_ms".to_owned())
                })?,
                accumulated_hot_ms: self.accumulated_hot_ms,
                last_hot_boiler_ms: self.last_hot_boiler_ms.ok_or_else(|| {
                    StoreError::CorruptRow(
                        "auto_recovering row without last_hot_boiler_ms".to_owned(),
                    )
                })?,
            }),
            "locked" => Ok(ValveLockState::Locked {
                locked_at_ms: self.locked_at_ms.ok_or_else(|| {
                    StoreError::CorruptRow("locked row without locked_at_ms".to_owned())
                })?,
                reason: self.reason.clone().ok_or_else(|| {
                    StoreError::CorruptRow("locked row without reason".to_owned())
                })?,
            }),
            other => Err(StoreError::CorruptRow(format!(
                "unknown safety lock state `{other}`"
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_db_path(tag: &str) -> PathBuf {
        std::env::temp_dir().join(format!(
            "hestia-sqlite-{tag}-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ))
    }

    fn cleanup(path: &Path) {
        for suffix in ["", "-wal", "-shm"] {
            std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
        }
    }

    #[test]
    fn temp_samples_since_with_anchor_preserves_the_anchor() {
        let store = SqliteStore::open_in_memory().unwrap();
        for (index, ts_min) in [0_i64, 10, 20, 30, 40].iter().enumerate() {
            store
                .temp_insert(&TempSample::new("outside", ts_min * 60_000, index as f64))
                .unwrap();
        }
        // Cutoff at 25 min: the anchor is the 20 min sample (latest at or
        // before the cutoff), plus everything after it.
        let samples = store
            .temp_samples_since_with_anchor("outside", 25 * 60_000)
            .unwrap();
        let timestamps: Vec<i64> = samples.iter().map(|sample| sample.ts_ms).collect();
        assert_eq!(timestamps, vec![20 * 60_000, 30 * 60_000, 40 * 60_000]);
        // Cutoff before every sample: the COALESCE falls back to the cutoff
        // itself, so all samples are returned.
        let samples = store
            .temp_samples_since_with_anchor("outside", -60_000)
            .unwrap();
        assert_eq!(samples.len(), 5);
        // Cutoff after every sample: only the anchor (the latest sample).
        let samples = store
            .temp_samples_since_with_anchor("outside", 100 * 60_000)
            .unwrap();
        assert_eq!(samples.len(), 1);
        assert_eq!(samples[0].ts_ms, 40 * 60_000);
        // Unknown key: empty, never an error.
        assert!(store
            .temp_samples_since_with_anchor("salon", 0)
            .unwrap()
            .is_empty());
        // Other keys are not mixed in.
        store
            .temp_insert(&TempSample::new("salon", 25 * 60_000, 19.0))
            .unwrap();
        let samples = store
            .temp_samples_since_with_anchor("outside", 25 * 60_000)
            .unwrap();
        assert!(samples.iter().all(|sample| sample.sensor_key == "outside"));
    }

    /// `VACUUM INTO` must work through `open_for_backup` while another live
    /// writer connection holds the WAL-mode database open.
    #[test]
    fn open_for_backup_vacuums_a_live_wal_database() {
        let source = temp_db_path("live-wal");
        let destination = temp_db_path("live-wal-backup");
        // The writer connection stays open for the whole test: the database
        // is in WAL mode with an active -wal/-shm pair.
        let writer = SqliteStore::open(&source).unwrap();
        writer.kv_set("key", "value", 1).unwrap();

        let backup = SqliteStore::open_for_backup(&source).unwrap();
        backup.backup(&destination).unwrap();

        let copy = SqliteStore::open_read_only(&destination).unwrap();
        assert_eq!(copy.kv_get("key").unwrap(), Some("value".to_owned()));
        assert_eq!(copy.integrity_check().unwrap(), "ok");
        drop(copy);
        drop(backup);

        // The live writer is unaffected by the backup.
        writer.kv_set("key", "value2", 2).unwrap();
        drop(writer);
        cleanup(&source);
        cleanup(&destination);
    }

    /// Unsupported schema versions are rejected without migrating or
    /// otherwise mutating the database file.
    #[test]
    fn open_for_backup_rejects_unsupported_schema_versions_without_migrating() {
        let path = temp_db_path("schema-version");
        let store = SqliteStore::open(&path).unwrap();
        store.kv_set("key", "value", 1).unwrap();
        drop(store);

        let connection = Connection::open(&path).unwrap();
        connection
            .execute("UPDATE schema_meta SET version = 99 WHERE version = 1", [])
            .unwrap();
        connection.close().unwrap();

        let before = std::fs::read(&path).unwrap();
        let error = SqliteStore::open_for_backup(&path).unwrap_err();
        assert!(
            matches!(error, StoreError::SchemaTooNew { found: 99, .. }),
            "unexpected error: {error}"
        );
        assert_eq!(std::fs::read(&path).unwrap(), before);

        let connection = Connection::open(&path).unwrap();
        connection
            .execute("UPDATE schema_meta SET version = 0 WHERE version = 99", [])
            .unwrap();
        connection.close().unwrap();

        let before = std::fs::read(&path).unwrap();
        let error = SqliteStore::open_for_backup(&path).unwrap_err();
        assert!(
            matches!(error, StoreError::SchemaTooOld { found: 0, .. }),
            "unexpected error: {error}"
        );
        assert_eq!(std::fs::read(&path).unwrap(), before);

        cleanup(&path);
    }
}
