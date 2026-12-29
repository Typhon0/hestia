//! Async access to the store via a dedicated blocking thread.
//!
//! [`StoreActor`] owns the [`SqliteStore`] (and therefore the `rusqlite`
//! connection) on one dedicated `std::thread`. Async callers communicate with
//! that thread through a `tokio::sync::mpsc` channel of jobs; every job
//! replies through a `tokio::sync::oneshot` channel. `rusqlite` calls are
//! blocking, so they never run on the async executor.

use std::path::Path;
use std::thread::JoinHandle;

use tokio::sync::{mpsc, oneshot};

use crate::domain::types::{
    BinaryInterval, DailyEnergy, IntervalKind, ShadowDiff, TempSample, ValveLockState,
};

use super::sqlite::{
    ActionLogEntry, NewActionLog, ShadowDiffEntry, SqliteStore, StoreDump, StoredInterval,
};
use super::{PurgeReport, StoreError};

/// Number of jobs that may queue up before senders apply backpressure.
const CHANNEL_CAPACITY: usize = 32;

type Job = Box<dyn FnOnce(&SqliteStore) + Send + 'static>;

enum Message {
    Job(Job),
    Shutdown { reply: oneshot::Sender<()> },
}

/// Owns a [`SqliteStore`] on a dedicated thread and exposes async methods.
pub struct StoreActor {
    tx: mpsc::Sender<Message>,
    thread: Option<JoinHandle<()>>,
}

impl StoreActor {
    /// Move an opened store onto its dedicated thread.
    pub fn spawn(store: SqliteStore) -> Self {
        let (tx, rx) = mpsc::channel(CHANNEL_CAPACITY);
        let thread = std::thread::spawn(move || run_actor(&store, rx));
        Self {
            tx,
            thread: Some(thread),
        }
    }

    /// Open a database (file path or `":memory:"`) and spawn its actor.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, StoreError> {
        Ok(Self::spawn(SqliteStore::open(path)?))
    }

    /// Open an existing database read-only; unlike `open`, this never creates
    /// or migrates the database and is suitable for dry-run reporting.
    pub fn open_read_only(path: impl AsRef<Path>) -> Result<Self, StoreError> {
        Ok(Self::spawn(SqliteStore::open_read_only(path)?))
    }

    /// Open an existing database for an online backup (`VACUUM INTO`); unlike
    /// `open`, this never creates, migrates, or checkpoints the database and
    /// never changes its journal mode.
    pub fn open_for_backup(path: impl AsRef<Path>) -> Result<Self, StoreError> {
        Ok(Self::spawn(SqliteStore::open_for_backup(path)?))
    }

    /// Run one closure against the store on the actor thread and await its
    /// result.
    async fn run<T, F>(&self, job: F) -> Result<T, StoreError>
    where
        F: FnOnce(&SqliteStore) -> Result<T, StoreError> + Send + 'static,
        T: Send + 'static,
    {
        let (reply_tx, reply_rx) = oneshot::channel();
        let boxed: Job = Box::new(move |store: &SqliteStore| {
            let result = job(store);
            let _ = reply_tx.send(result);
        });
        self.tx
            .send(Message::Job(boxed))
            .await
            .map_err(|_| StoreError::ActorSend)?;
        reply_rx.await.map_err(|_| StoreError::ActorReply)?
    }

    pub async fn kv_get(&self, key: &str) -> Result<Option<String>, StoreError> {
        let key = key.to_owned();
        self.run(move |store| store.kv_get(&key)).await
    }

    pub async fn kv_set(&self, key: &str, value: &str, now_ms: i64) -> Result<(), StoreError> {
        let key = key.to_owned();
        let value = value.to_owned();
        self.run(move |store| store.kv_set(&key, &value, now_ms))
            .await
    }

    pub async fn safety_get(&self, lock_key: &str) -> Result<Option<ValveLockState>, StoreError> {
        let lock_key = lock_key.to_owned();
        self.run(move |store| store.safety_get(&lock_key)).await
    }

    pub async fn safety_set(
        &self,
        lock_key: &str,
        state: ValveLockState,
        now_ms: i64,
    ) -> Result<(), StoreError> {
        let lock_key = lock_key.to_owned();
        self.run(move |store| store.safety_set(&lock_key, &state, now_ms))
            .await
    }

    pub async fn interval_insert(
        &self,
        interval: BinaryInterval,
        source: &'static str,
    ) -> Result<i64, StoreError> {
        self.run(move |store| store.interval_insert(&interval, source))
            .await
    }

    pub async fn interval_start(
        &self,
        kind: IntervalKind,
        started_at_ms: i64,
    ) -> Result<i64, StoreError> {
        self.run(move |store| store.interval_start(kind, started_at_ms))
            .await
    }

    pub async fn interval_close_open(
        &self,
        kind: IntervalKind,
        ended_at_ms: i64,
    ) -> Result<Option<i64>, StoreError> {
        self.run(move |store| store.interval_close_open(kind, ended_at_ms))
            .await
    }

    /// Close an open interval row by id, or truncate an existing end to an
    /// earlier timestamp; see [`SqliteStore::interval_close`].
    pub async fn interval_close(&self, id: i64, ended_at_ms: i64) -> Result<bool, StoreError> {
        self.run(move |store| store.interval_close(id, ended_at_ms))
            .await
    }

    pub async fn open_interval(
        &self,
        kind: IntervalKind,
    ) -> Result<Option<StoredInterval>, StoreError> {
        self.run(move |store| store.open_interval(kind)).await
    }

    pub async fn intervals_between(
        &self,
        kind: Option<IntervalKind>,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<StoredInterval>, StoreError> {
        self.run(move |store| store.intervals_between(kind, start_ms, end_ms))
            .await
    }

    pub async fn temp_insert(&self, sample: TempSample) -> Result<(), StoreError> {
        self.run(move |store| store.temp_insert(&sample)).await
    }

    pub async fn temp_between(
        &self,
        sensor_key: &str,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<TempSample>, StoreError> {
        let sensor_key = sensor_key.to_owned();
        self.run(move |store| store.temp_between(&sensor_key, start_ms, end_ms))
            .await
    }

    /// Samples at or after `cutoff_ms` plus the single anchor sample at or
    /// before the cutoff; see
    /// [`SqliteStore::temp_samples_since_with_anchor`](super::sqlite::SqliteStore::temp_samples_since_with_anchor).
    pub async fn temp_samples_since_with_anchor(
        &self,
        sensor_key: &str,
        cutoff_ms: i64,
    ) -> Result<Vec<TempSample>, StoreError> {
        let sensor_key = sensor_key.to_owned();
        self.run(move |store| store.temp_samples_since_with_anchor(&sensor_key, cutoff_ms))
            .await
    }

    pub async fn action_log(&self, entry: NewActionLog) -> Result<i64, StoreError> {
        self.run(move |store| store.action_log(&entry)).await
    }

    pub async fn actions_between(
        &self,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<ActionLogEntry>, StoreError> {
        self.run(move |store| store.actions_between(start_ms, end_ms))
            .await
    }

    pub async fn vicare_writes_for_date(&self, paris_date: &str) -> Result<u32, StoreError> {
        let paris_date = paris_date.to_owned();
        self.run(move |store| store.vicare_writes_for_date(&paris_date))
            .await
    }

    pub async fn shadow_log(&self, ts_ms: i64, diff: ShadowDiff) -> Result<i64, StoreError> {
        self.run(move |store| store.shadow_log(ts_ms, &diff)).await
    }

    pub async fn shadow_between(
        &self,
        start_ms: i64,
        end_ms: i64,
    ) -> Result<Vec<ShadowDiffEntry>, StoreError> {
        self.run(move |store| store.shadow_between(start_ms, end_ms))
            .await
    }

    pub async fn daily_upsert(&self, day: DailyEnergy) -> Result<(), StoreError> {
        self.run(move |store| store.daily_upsert(&day)).await
    }

    pub async fn daily_get(&self, paris_date: &str) -> Result<Option<DailyEnergy>, StoreError> {
        let paris_date = paris_date.to_owned();
        self.run(move |store| store.daily_get(&paris_date)).await
    }

    pub async fn daily_between(
        &self,
        start_date: &str,
        end_date: &str,
    ) -> Result<Vec<DailyEnergy>, StoreError> {
        let start_date = start_date.to_owned();
        let end_date = end_date.to_owned();
        self.run(move |store| store.daily_between(&start_date, &end_date))
            .await
    }

    pub async fn purge(&self, now_ms: i64) -> Result<PurgeReport, StoreError> {
        self.run(move |store| store.purge(now_ms)).await
    }

    pub async fn backup(&self, destination: std::path::PathBuf) -> Result<(), StoreError> {
        self.run(move |store| store.backup(&destination)).await
    }

    pub async fn integrity_check(&self) -> Result<String, StoreError> {
        self.run(move |store| store.integrity_check()).await
    }

    /// Read all persistent key/value and safety-lock state on the actor thread.
    pub async fn dump_state(&self) -> Result<StoreDump, StoreError> {
        self.run(move |store| store.dump_state()).await
    }

    /// Clean shutdown: ask the actor thread to stop, wait for its
    /// acknowledgement, then join the thread. After this returns, the store
    /// connection is closed and the database can be reopened elsewhere.
    pub async fn shutdown(mut self) -> Result<(), StoreError> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.tx
            .send(Message::Shutdown { reply: reply_tx })
            .await
            .map_err(|_| StoreError::ActorSend)?;
        reply_rx.await.map_err(|_| StoreError::ActorReply)?;
        if let Some(thread) = self.thread.take() {
            tokio::task::spawn_blocking(move || thread.join())
                .await
                .map_err(|_| StoreError::ActorPanic)?
                .map_err(|_| StoreError::ActorPanic)?;
        }
        Ok(())
    }
}

impl Drop for StoreActor {
    /// Best-effort stop when the owner forgets [`StoreActor::shutdown`]: the
    /// message asks the thread to exit, and dropping the last sender would
    /// end the loop anyway.
    fn drop(&mut self) {
        if self.thread.is_some() {
            let (reply_tx, _reply_rx) = oneshot::channel();
            let _ = self.tx.try_send(Message::Shutdown { reply: reply_tx });
        }
    }
}

/// The actor thread body. Runs until a shutdown message arrives or every
/// sender has been dropped.
fn run_actor(store: &SqliteStore, mut rx: mpsc::Receiver<Message>) {
    while let Some(message) = rx.blocking_recv() {
        match message {
            Message::Job(job) => job(store),
            Message::Shutdown { reply } => {
                let _ = reply.send(());
                return;
            }
        }
    }
}
