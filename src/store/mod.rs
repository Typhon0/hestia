//! SQLite persistence and its dedicated blocking-thread actor.
//!
//! All UTC timestamps are INTEGER epoch milliseconds (Rust `i64`); local
//! calendar dates are TEXT `YYYY-MM-DD` in the Europe/Paris timezone. The
//! store layer is deliberately independent of the clock port: every method
//! that needs "now" takes it as a caller-provided parameter so tests stay
//! deterministic.

pub mod actor;
pub mod queries;
pub mod sqlite;

pub use actor::StoreActor;
pub use sqlite::{ActionLogEntry, NewActionLog, SqliteStore, StoreDump, StoredInterval};

use thiserror::Error;

/// Errors produced by the store layer and its actor.
#[derive(Debug, Error)]
pub enum StoreError {
    #[error("sqlite error: {0}")]
    Sqlite(#[from] rusqlite::Error),
    #[error("database schema version {found} is newer than this binary supports ({supported})")]
    SchemaTooNew { found: i64, supported: i64 },
    #[error("database schema version {found} is older than the required version {supported}; migrate the database before read-only use")]
    SchemaTooOld { found: i64, supported: i64 },
    #[error("migration failed: {0}")]
    Migration(String),
    #[error("WAL journal mode unavailable, got `{0}`")]
    WalUnavailable(String),
    #[error("corrupt row: {0}")]
    CorruptRow(String),
    #[error("integer out of range for column {0}")]
    IntegerOutOfRange(&'static str),
    #[error("backup failed: {0}")]
    Backup(String),
    #[error("store actor channel closed")]
    ActorSend,
    #[error("store actor dropped the reply channel")]
    ActorReply,
    #[error("store actor thread panicked")]
    ActorPanic,
}

/// Row counts removed by one [`SqliteStore::purge`] call.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PurgeReport {
    pub temp_samples: usize,
    pub binary_intervals: usize,
    pub action_log: usize,
    pub shadow_diff_log: usize,
    /// Always 0: `daily_energy` is retained unlimited.
    pub daily_energy: usize,
}
