//! Online SQLite backup with retention pruning, and the dump-state CLI report.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use chrono::{Duration as ChronoDuration, NaiveDate};

use crate::clock::{paris_datetime, Clock, SystemClock};
use crate::config::Config;
use crate::store::StoreActor;

/// Create a consistent online SQLite backup and verify its integrity and schema.
///
/// The backup is written to a unique temporary file next to the destination,
/// verified there, then atomically renamed over the destination. A same-day
/// retry therefore succeeds idempotently and readers never observe a partial
/// file. Daily `hestia-YYYY-MM-DD.db` files older than 30 days are pruned
/// afterwards; unrelated files are never touched.
pub async fn backup(config: Config, out: PathBuf) -> Result<()> {
    if let Some(parent) = out.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)
                .with_context(|| format!("create backup directory {}", parent.display()))?;
        }
    }
    let store = StoreActor::open_for_backup(&config.sqlite_path).context("open backup store")?;
    let result = async {
        let tmp = backup_tmp_path(&out);
        let written = async {
            store
                .backup(tmp.clone())
                .await
                .with_context(|| format!("VACUUM INTO {}", tmp.display()))?;
            verify_backup_destination(&tmp).await
        }
        .await;
        match written {
            Ok(()) => {
                std::fs::rename(&tmp, &out).with_context(|| {
                    format!("atomically rename {} to {}", tmp.display(), out.display())
                })?;
                Ok(())
            }
            Err(error) => {
                // Never leave a temp file behind on failure.
                if let Err(cleanup) = std::fs::remove_file(&tmp) {
                    if cleanup.kind() != std::io::ErrorKind::NotFound {
                        tracing::warn!(
                            path = %tmp.display(),
                            %cleanup,
                            "failed to remove incomplete backup temp file"
                        );
                    }
                }
                Err(error)
            }
        }
    }
    .await;
    let shutdown = store.shutdown().await;
    result?;
    shutdown.context("backup store shutdown")?;
    let now_ms = SystemClock.now_ms();
    if let Err(error) = prune_old_backups(&out, now_ms) {
        tracing::warn!(%error, "backup retention prune failed; continuing");
    }
    println!("backup written and verified: {}", out.display());
    Ok(())
}

/// Unique temp path next to the destination: same directory (so the final
/// `rename` is atomic on one filesystem), hidden dot-file name carrying the
/// pid and current time so concurrent or repeated runs never collide.
fn backup_tmp_path(out: &Path) -> PathBuf {
    let file_name = out
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "hestia-backup.db".to_owned());
    let now_ms = SystemClock.now_ms();
    let tmp_name = format!(".{file_name}.tmp.{}.{now_ms}", std::process::id());
    match out.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => parent.join(tmp_name),
        _ => PathBuf::from(tmp_name),
    }
}

/// Number of daily backup generations retained (Q1: 30 quotidiens).
pub const BACKUP_RETENTION_DAYS: i64 = 30;

/// Prune `hestia-YYYY-MM-DD.db` files strictly older than
/// [`BACKUP_RETENTION_DAYS`] days in the destination's directory. Only the
/// exact dated pattern is matched, so unrelated files are never touched.
/// Best-effort per file: a removal failure is logged and skipped.
fn prune_old_backups(out: &Path, now_ms: i64) -> Result<()> {
    let Some(parent) = out.parent() else {
        return Ok(());
    };
    if parent.as_os_str().is_empty() {
        return Ok(());
    }
    let today = paris_datetime(now_ms)
        .context("prune backup reference date")?
        .date_naive();
    let cutoff = today - ChronoDuration::days(BACKUP_RETENTION_DAYS);
    let entries = std::fs::read_dir(parent)
        .with_context(|| format!("read backup directory {}", parent.display()))?;
    for entry in entries {
        let entry = entry.with_context(|| format!("read backup directory {}", parent.display()))?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        let Some(date_str) = name
            .strip_prefix("hestia-")
            .and_then(|rest| rest.strip_suffix(".db"))
        else {
            continue;
        };
        if date_str.len() != 10 {
            continue;
        }
        let Ok(date) = NaiveDate::parse_from_str(date_str, "%Y-%m-%d") else {
            continue;
        };
        if date >= cutoff {
            continue;
        }
        let path = entry.path();
        match std::fs::remove_file(&path) {
            Ok(()) => {
                tracing::info!(path = %path.display(), "pruned expired daily backup");
            }
            Err(error) => {
                tracing::warn!(path = %path.display(), %error, "failed to prune expired backup");
            }
        }
    }
    Ok(())
}

async fn verify_backup_destination(path: &Path) -> Result<()> {
    let path = path.to_path_buf();
    tokio::task::spawn_blocking(move || crate::store::sqlite::verify_backup(&path))
        .await
        .context("backup destination verification task")?
        .context("backup destination verification")?;
    Ok(())
}

/// Dump every persistent key/value and safety lock as JSON for rollback.
pub async fn dump_state(config: Config) -> Result<()> {
    let store = StoreActor::open_read_only(&config.sqlite_path).context("open dump store")?;
    let dump = store.dump_state().await.context("dump persistent state")?;
    println!(
        "{}",
        serde_json::to_string_pretty(&dump).context("serialize state dump")?
    );
    store.shutdown().await.context("dump store shutdown")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn backup_cli_creates_an_independently_readable_destination() {
        let source = std::env::temp_dir().join(format!(
            "hestia-backup-source-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ));
        let destination = std::env::temp_dir().join(format!(
            "hestia-backup-destination-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ));
        let config = Config::from_lookup(|key| match key {
            "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
            "HA_TOKEN" => Some("dummy".to_owned()),
            "MQTT_HOST" => Some("127.0.0.1".to_owned()),
            "HESTIA_SQLITE_PATH" => Some(source.to_string_lossy().into_owned()),
            _ => None,
        })
        .unwrap();
        let store = StoreActor::open(&source).unwrap();
        store.kv_set("key", "value", 1).await.unwrap();
        store.shutdown().await.unwrap();

        backup(config, destination.clone()).await.unwrap();

        let backup = StoreActor::open(&destination).unwrap();
        assert_eq!(backup.integrity_check().await.unwrap(), "ok");
        assert_eq!(
            backup.kv_get("key").await.unwrap(),
            Some("value".to_owned())
        );
        backup.shutdown().await.unwrap();
        for path in [&source, &destination] {
            for suffix in ["", "-wal", "-shm"] {
                std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
            }
        }
    }

    fn sqlite_config(path: &Path) -> Config {
        Config::from_lookup(|key| match key {
            "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
            "HA_TOKEN" => Some("dummy".to_owned()),
            "MQTT_HOST" => Some("127.0.0.1".to_owned()),
            "HESTIA_SQLITE_PATH" => Some(path.to_string_lossy().into_owned()),
            _ => None,
        })
        .unwrap()
    }

    fn cleanup_db(path: &Path) {
        for suffix in ["", "-wal", "-shm"] {
            std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
        }
    }

    #[tokio::test]
    async fn dump_state_cli_reads_a_valid_database_without_mutating_it() {
        let source = backup_test_path("dump-source");
        let store = StoreActor::open(&source).unwrap();
        store.kv_set("key", "value", 1).await.unwrap();
        store.shutdown().await.unwrap();

        let before = std::fs::read(&source).unwrap();
        dump_state(sqlite_config(&source)).await.unwrap();
        assert_eq!(
            std::fs::read(&source).unwrap(),
            before,
            "dump_state mutated the database file"
        );
        cleanup_db(&source);
    }

    #[tokio::test]
    async fn backup_cli_copies_a_live_wal_database() {
        let source = backup_test_path("live-source");
        let destination = backup_test_path("live-destination");
        // The writer actor stays open for the whole test: the backup runs
        // against a live WAL-mode database with an active writer connection.
        let writer = StoreActor::open(&source).unwrap();
        writer.kv_set("key", "value", 1).await.unwrap();

        backup(sqlite_config(&source), destination.clone())
            .await
            .unwrap();

        let copy = StoreActor::open_read_only(&destination).unwrap();
        assert_eq!(copy.integrity_check().await.unwrap(), "ok");
        assert_eq!(copy.kv_get("key").await.unwrap(), Some("value".to_owned()));
        copy.shutdown().await.unwrap();

        // The live writer is unaffected by the backup.
        writer.kv_set("key", "value2", 2).await.unwrap();
        writer.shutdown().await.unwrap();
        cleanup_db(&source);
        cleanup_db(&destination);
    }

    #[tokio::test]
    async fn backup_cli_rejects_unsupported_schema_versions_without_migrating() {
        let source = backup_test_path("schema-source");
        let destination = backup_test_path("schema-destination");
        let store = StoreActor::open(&source).unwrap();
        store.kv_set("key", "value", 1).await.unwrap();
        store.shutdown().await.unwrap();

        for (version, expected) in [
            (99, "newer than this binary supports"),
            (0, "older than the required version"),
        ] {
            let connection = rusqlite::Connection::open(&source).unwrap();
            connection
                .execute("UPDATE schema_meta SET version = ?1", [version])
                .unwrap();
            connection.close().unwrap();

            let before = std::fs::read(&source).unwrap();
            let error = backup(sqlite_config(&source), destination.clone())
                .await
                .unwrap_err();
            let message = format!("{error:#}");
            assert!(
                message.contains(expected),
                "expected `{expected}` in `{message}`"
            );
            assert_eq!(
                std::fs::read(&source).unwrap(),
                before,
                "backup migrated the source database"
            );
            assert!(
                !destination.exists(),
                "backup left a destination behind on failure"
            );
        }
        cleanup_db(&source);
        cleanup_db(&destination);
    }

    fn backup_test_path(tag: &str) -> PathBuf {
        std::env::temp_dir().join(format!(
            "hestia-{tag}-backup-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ))
    }

    fn valid_backup(tag: &str) -> PathBuf {
        let path = backup_test_path(tag);
        let store = crate::store::SqliteStore::open_in_memory().unwrap();
        store.kv_set("key", "value", 1).unwrap();
        store.backup(&path).unwrap();
        path
    }

    async fn assert_backup_rejected_without_mutation(path: &Path, expected_error: &str) {
        let before = std::fs::read(path).unwrap();
        let result = verify_backup_destination(path).await;
        let after = std::fs::read(path).unwrap();
        let sidecars_exist = ["-wal", "-shm"]
            .iter()
            .any(|suffix| PathBuf::from(format!("{}{suffix}", path.display())).exists());
        for suffix in ["", "-wal", "-shm", "-journal"] {
            std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
        }

        let error = result.unwrap_err();
        let message = format!("{error:#}");
        assert!(
            message.contains(expected_error),
            "expected `{expected_error}` in `{message}`"
        );
        assert_eq!(after, before, "verification changed the destination bytes");
        assert!(!sidecars_exist, "verification created SQLite sidecars");
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_an_empty_file_without_mutating_it() {
        let path = backup_test_path("empty");
        std::fs::write(&path, b"").unwrap();
        assert_backup_rejected_without_mutation(
            &path,
            "missing required Hestia table `schema_meta`",
        )
        .await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_a_foreign_database_without_mutating_it() {
        let path = backup_test_path("foreign");
        let connection = rusqlite::Connection::open(&path).unwrap();
        connection
            .execute_batch("CREATE TABLE unrelated (id INTEGER PRIMARY KEY); INSERT INTO unrelated VALUES (1);")
            .unwrap();
        connection.close().unwrap();
        assert_backup_rejected_without_mutation(
            &path,
            "missing required Hestia table `schema_meta`",
        )
        .await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_a_non_database() {
        let path = backup_test_path("invalid");
        std::fs::write(&path, b"not a sqlite database").unwrap();
        assert_backup_rejected_without_mutation(&path, "backup destination").await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_a_wrong_schema_version() {
        let path = valid_backup("wrong-version");
        let connection = rusqlite::Connection::open(&path).unwrap();
        let updated = connection
            .execute("UPDATE schema_meta SET version = 99 WHERE version = 1", [])
            .unwrap();
        assert_eq!(updated, 1);
        connection.close().unwrap();

        assert_backup_rejected_without_mutation(&path, "expected schema version 1, found 99").await;
    }

    #[tokio::test]
    async fn backup_destination_verification_rejects_logical_corruption() {
        let path = valid_backup("corrupt");
        let connection = rusqlite::Connection::open(&path).unwrap();
        // Leave every Hestia table and the schema version readable, but orphan
        // the index b-tree so integrity_check returns a non-ok diagnostic.
        connection
            .execute_batch(
                "PRAGMA writable_schema = ON;
                 DELETE FROM sqlite_master
                 WHERE type = 'index' AND name = 'idx_action_log_ts';
                 PRAGMA schema_version = 42;",
            )
            .unwrap();
        connection.close().unwrap();

        assert_backup_rejected_without_mutation(&path, "integrity_check failed").await;
    }

    #[tokio::test]
    async fn lot_b_backup_is_atomic_idempotent_and_prunes_after_thirty_days() {
        let root = std::env::temp_dir().join(format!(
            "hestia-lotb-backup-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        let source = root.join("hestia.db");
        std::fs::create_dir_all(&root).unwrap();
        // Date the destination with the real current Paris date so the
        // backup's own retention prune (which uses the real clock) always
        // keeps it, whenever this test runs.
        let now_ms = SystemClock.now_ms();
        let today = paris_datetime(now_ms).unwrap().date_naive();
        let out = root
            .join("backups")
            .join(format!("hestia-{}.db", today.format("%Y-%m-%d")));
        let config = Config::from_lookup(|key| match key {
            "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
            "HA_TOKEN" => Some("dummy".to_owned()),
            "MQTT_HOST" => Some("127.0.0.1".to_owned()),
            "HESTIA_SQLITE_PATH" => Some(source.to_string_lossy().into_owned()),
            _ => None,
        })
        .unwrap();
        let store = StoreActor::open(&source).unwrap();
        store.kv_set("key", "value", 1).await.unwrap();
        store.shutdown().await.unwrap();

        // Same-day retry to the SAME path succeeds idempotently (atomic
        // temp-file + rename), where a plain VACUUM INTO would fail because
        // the destination already exists.
        backup(config.clone(), out.clone()).await.unwrap();
        backup(config.clone(), out.clone()).await.unwrap();
        let verify = StoreActor::open(&out).unwrap();
        assert_eq!(verify.integrity_check().await.unwrap(), "ok");
        assert_eq!(
            verify.kv_get("key").await.unwrap(),
            Some("value".to_owned())
        );
        verify.shutdown().await.unwrap();
        // No temp file was left behind.
        let leftovers: Vec<_> = std::fs::read_dir(out.parent().unwrap())
            .unwrap()
            .filter_map(|entry| entry.ok())
            .map(|entry| entry.file_name().to_string_lossy().into_owned())
            .filter(|name| name.contains(".tmp."))
            .collect();
        assert!(
            leftovers.is_empty(),
            "temp files left behind: {leftovers:?}"
        );

        // Retention: files strictly older than 30 days are pruned; newer
        // files and unrelated names are never touched.
        let dir = out.parent().unwrap();
        let dated = |days_ago: i64| {
            dir.join(format!(
                "hestia-{}.db",
                (today - ChronoDuration::days(days_ago)).format("%Y-%m-%d")
            ))
        };
        let old = dated(31);
        let edge = dated(30);
        let new = dated(1);
        let unrelated = dir.join("hestia-2020-01-10.db.bak");
        let bad_name = dir.join("hestia-not-a-date.db");
        let other = dir.join("random.txt");
        for path in [&old, &edge, &new, &unrelated, &bad_name, &other] {
            std::fs::write(path, b"x").unwrap();
        }
        prune_old_backups(&out, now_ms).unwrap();
        assert!(!old.exists(), "31-day-old backup must be pruned");
        assert!(edge.exists(), "exactly 30-day-old backup must be kept");
        assert!(new.exists(), "recent backup must be kept");
        assert!(unrelated.exists(), "unrelated suffix must never be touched");
        assert!(bad_name.exists(), "non-date name must never be touched");
        assert!(other.exists(), "unrelated file must never be touched");
        assert!(out.exists(), "the just-written backup must be kept");

        std::fs::remove_dir_all(&root).ok();
    }
}
