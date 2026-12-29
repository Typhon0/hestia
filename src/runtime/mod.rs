//! Async runtime wiring for `hestiad`.
//!
//! The domain engine is pure. This module owns the network/event loop and the
//! actor-backed persistence boundary; a MQTT failure is logged and never
//! allowed to interrupt WS heating control or the WS heartbeat.

mod backfill;
mod maintenance;
mod seed;
mod shadow_report;
mod thermal_report;

pub use backfill::{backfill_month, BackfillOptions};
pub use maintenance::{backup, dump_state, BACKUP_RETENTION_DAYS};
pub use seed::{latch_first_charge_done_date, seed_from_ha};
pub use shadow_report::{
    classify_shadow_episodes, report_shadow, DivergenceClass, ShadowEpisode, SHADOW_TRANSIENT_MS,
};
pub use thermal_report::{report_thermal, reset_thermal, ThermalResetTarget};

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{anyhow, Context, Result};
use chrono::{DateTime, NaiveTime, SecondsFormat, Timelike, Utc};
use serde_json::json;
use tokio::sync::mpsc;
use tokio::task::JoinHandle;

use crate::clock::{next_local_occurrence, paris_date, paris_datetime, Clock, SystemClock};
use crate::config::Config;
use crate::domain::engine::{self, EngineOutput};
use crate::domain::model::{EngineState, WorldSnapshot};
use crate::domain::telemetry;
use crate::domain::types::{
    Alert, ControlDomain, DomainEvent, HourlyForecastPoint, IntervalKind, SensorValue,
    ValveLockState,
};
use crate::ha::decoder::{self, HaState};
use crate::ha::executor::{Executor, Outcome};
use crate::ha::publisher::{
    MqttDiscoveryPublisher, PublishError, SensorDefinition, StatePublisher,
};
use crate::ha::rest_client::RestClient;
use crate::ha::ws_client::{HaEvent, WsClient};
use crate::ha::{CommandTransport, ServiceRequest};
use crate::notify::Notifier;
use crate::store::{NewActionLog, StoreActor};

const ENGINE_STATE_KEY: &str = "engine_state";
const TRV_LOCK_KEY: &str = "trv_blocked_lock";
const HEARTBEAT_ENTITY: &str = "input_datetime.hestia_heartbeat";
const HEARTBEAT_SENSOR: &str = "sensor.hestia_heartbeat";

const TICK_S: u64 = 60;
const STATE_COALESCE: Duration = Duration::from_millis(150);
const SCHEDULED_WAKEUP_TIMES: [(u32, u32); 6] =
    [(0, 0), (3, 30), (6, 0), (19, 0), (20, 30), (22, 0)];

/// temp_samples hydration cutoffs at daemon startup: the gas 24 h average
/// needs 24 h + margin + anchor outside; the aeration 360 s gradient needs
/// its window + margin + anchor for the rooms. Matches `aeration::prune_samples`.
const HYDRATE_OUTSIDE_CUTOFF_MS: i64 = 26 * 3_600_000;
const HYDRATE_ROOM_CUTOFF_MS: i64 = 2 * 3_600_000;
/// Weather forecast refresh period.
const FORECAST_REFRESH_MS: i64 = 30 * 60_000;
/// Forecast cache lifetime after the last successful fetch; older data is
/// dropped so a stale forecast never drives simulations.
const FORECAST_CACHE_TTL_MS: i64 = 90 * 60_000;
/// Maximum forecast points kept per refresh.
const FORECAST_MAX_POINTS: usize = 24;

/// Next strict-future Paris wall-clock wakeup, or an immediate/past-due TRV
/// recovery resume. Calendar arithmetic stays in `clock.rs`; the one-tick
/// fallback is only for an unrepresentable timestamp.
pub fn next_scheduled_wakeup_ms(now_ms: i64, valve_lock: &ValveLockState) -> i64 {
    let next_paris_ms = SCHEDULED_WAKEUP_TIMES
        .into_iter()
        .filter_map(|(hour, minute)| {
            let time = NaiveTime::from_hms_opt(hour, minute, 0)?;
            next_local_occurrence(now_ms, time).ok()
        })
        .min()
        .unwrap_or_else(|| now_ms.saturating_add(60_000));
    match valve_lock {
        ValveLockState::AutoRecovering { resume_at_ms, .. } => {
            next_paris_ms.min((*resume_at_ms).max(now_ms))
        }
        ValveLockState::Normal
        | ValveLockState::Suspecting { .. }
        | ValveLockState::Locked { .. } => next_paris_ms,
    }
}

fn lock_path_for(sqlite_path: &Path) -> PathBuf {
    let mut lock_path = sqlite_path.as_os_str().to_os_string();
    lock_path.push(".lock");
    PathBuf::from(lock_path)
}

/// Exclusive per-database lifetime guard for the daemon and applying backfills.
/// The lock file remains on disk; the OS lock itself is released on drop.
#[derive(Debug)]
pub struct InstanceLock {
    file: std::fs::File,
    path: PathBuf,
}

impl InstanceLock {
    pub fn acquire(sqlite_path: impl AsRef<Path>) -> Result<Self> {
        let path = lock_path_for(sqlite_path.as_ref());
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).with_context(|| {
                    format!("create instance-lock directory {}", parent.display())
                })?;
            }
        }
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(&path)
            .with_context(|| format!("open instance lock {}", path.display()))?;
        match file.try_lock() {
            Ok(()) => Ok(Self { file, path }),
            Err(std::fs::TryLockError::WouldBlock) => Err(anyhow!(
                "another hestiad process holds {}; stop hestiad run before running backfill-month",
                path.display()
            )),
            Err(std::fs::TryLockError::Error(error)) => {
                Err(error).with_context(|| format!("lock instance file {}", path.display()))
            }
        }
    }
}

impl Drop for InstanceLock {
    fn drop(&mut self) {
        if let Err(error) = self.file.unlock() {
            tracing::warn!(path = %self.path.display(), %error, "failed to release instance lock");
        }
    }
}

/// Run the daemon until SIGINT or SIGTERM. No network is opened by config
/// validation or by any of the offline subcommands below.
pub async fn run(config: Config) -> Result<()> {
    let mut daemon = Daemon::new(config).await?;
    let publisher = daemon.publisher.clone();
    let mqtt_task = tokio::spawn(async move { publisher.run().await });
    let result = daemon.event_loop().await;
    let cleanup = daemon.shutdown(mqtt_task).await;
    match (result, cleanup) {
        (Err(error), _) => Err(error),
        (Ok(()), Err(error)) => Err(error),
        (Ok(()), Ok(())) => Ok(()),
    }
}

/// Publish only changed values and cache a value solely after broker acceptance.
/// Full discovery/state republish remains the MQTT publisher's responsibility.
async fn publish_changed_values(
    publisher: &dyn StatePublisher,
    definitions: &BTreeMap<String, SensorDefinition>,
    last_published: &mut HashMap<String, SensorValue>,
    values: &[SensorValue],
) {
    for value in values {
        if last_published.get(&value.entity_id) == Some(value) {
            continue;
        }
        let Some(definition) = definitions.get(&value.entity_id) else {
            tracing::warn!(
                entity_id = %value.entity_id,
                "skipping non-canonical sensor publication"
            );
            continue;
        };
        match publisher.publish_sensor(definition, value).await {
            Ok(()) => {
                last_published.insert(value.entity_id.clone(), value.clone());
            }
            Err(error) => {
                // MQTT is deliberately not in the heating safety path.
                tracing::warn!(%error, entity_id = %value.entity_id, "MQTT state publication failed");
            }
        }
    }
}

/// Return whether the WS heartbeat helper exists; log its absence only once.
fn should_send_ws_heartbeat(states: &BTreeMap<String, HaState>, missing_logged: &mut bool) -> bool {
    if states.contains_key(HEARTBEAT_ENTITY) {
        return true;
    }
    if !*missing_logged {
        tracing::info!(
            entity_id = HEARTBEAT_ENTITY,
            "heartbeat helper is absent; WS heartbeat paused until it is deployed"
        );
        *missing_logged = true;
    }
    false
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EventDisposition {
    Ignore,
    Coalesce,
    Immediate,
}

fn event_disposition(
    event: &HaEvent,
    publish_shadow_prefix: bool,
    entities: &decoder::OptionalEntities,
) -> EventDisposition {
    if event.command.is_some() || event.entity_id == HEARTBEAT_ENTITY {
        EventDisposition::Immediate
    } else if decoder::is_input_entity_for_mode_with_options(
        &event.entity_id,
        publish_shadow_prefix,
        entities,
    ) {
        EventDisposition::Coalesce
    } else {
        EventDisposition::Ignore
    }
}

/// Set the burst deadline once; later events never extend the latency cap.
fn arm_coalesce_deadline(
    current: Option<tokio::time::Instant>,
    now: tokio::time::Instant,
) -> Option<tokio::time::Instant> {
    match current {
        Some(deadline) => Some(deadline),
        None => Some(now + STATE_COALESCE),
    }
}

fn quota_sync_due(last_quota_date: Option<&str>, now_ms: i64) -> bool {
    let date = paris_date(now_ms);
    last_quota_date != Some(date.as_str())
}

/// Return `Some(paris_date)` once the local Europe/Paris wall clock has
/// reached 03:30 and no purge has been recorded for that calendar date yet.
/// Pure: no I/O, no mutation; the caller records the date only on success so
/// a transient store error retries on the next evaluation tick.
fn should_run_daily_purge(now_ms: i64, last_purge_date: Option<&str>) -> Option<String> {
    let local = paris_datetime(now_ms).ok()?;
    let hour = local.hour();
    let minute = local.minute();
    if hour < 3 || (hour == 3 && minute < 30) {
        return None;
    }
    let today = local.format("%Y-%m-%d").to_string();
    if last_purge_date == Some(today.as_str()) {
        return None;
    }
    Some(today)
}

/// Return true only for the first close notification so it is logged once.
fn mark_mqtt_commands_closed(mqtt_commands_open: &mut bool) -> bool {
    if !*mqtt_commands_open {
        return false;
    }
    *mqtt_commands_open = false;
    true
}

/// Map an engine alert key to the control domain that owns it, so a partial
/// cutover keeps the not-yet-migrated domains in shadow. Pure: no I/O, no
/// mutation. Keys are matched by their stable prefixes; `burner_short_cycles`
/// belongs to `gas_factor` (legacy `vitrocrossal_alerte_court_cycle`). Any
/// unmapped key returns `None`, which stays shadow — the safe default for a
/// future alert whose domain has not been classified yet.
fn alert_domain(alert: &Alert) -> Option<ControlDomain> {
    let key = alert.key.as_str();
    if key.starts_with("aeration_") {
        Some(ControlDomain::Aeration)
    } else if key.starts_with("ecs_") {
        Some(ControlDomain::Ecs)
    } else if key.starts_with("gas_") || key == "burner_short_cycles" {
        Some(ControlDomain::GasFactor)
    } else if key.starts_with("heating_") {
        Some(ControlDomain::Heating)
    } else if key.starts_with("trv_") {
        Some(ControlDomain::Trv)
    } else if key.starts_with("curve_") {
        Some(ControlDomain::Curve)
    } else if key == "thermal_no_effect_salon" {
        // Exact keys: the `thermal_` prefix is deliberately unmapped (the
        // thermal domain emits no regulation commands of its own), so the
        // no-effect alerts route explicitly to their owning domain.
        Some(ControlDomain::Heating)
    } else if key == "thermal_no_effect_chambre" {
        Some(ControlDomain::Trv)
    } else {
        None
    }
}

/// Per-alert shadow gating during partial cutover: an alert is live only when
/// its own domain is enabled. Enabling `gas_factor` alone must not un-shadow
/// `heating`, `trv`, `ecs`, `aeration`, or `curve` alerts.
fn alert_is_shadow(alert: &Alert, control_domains: &BTreeSet<ControlDomain>) -> bool {
    alert_domain(alert).is_none_or(|domain| !control_domains.contains(&domain))
}

struct Daemon {
    config: Config,
    clock: SystemClock,
    instance_lock: InstanceLock,
    store: StoreActor,
    ws: Arc<WsClient>,
    executor: Arc<Executor>,
    notifier: Arc<Notifier>,
    publisher: Arc<MqttDiscoveryPublisher>,
    definitions: BTreeMap<String, SensorDefinition>,
    /// Configured optional entity IDs (weather + humidity inputs) shared by
    /// the snapshot decoder, the WS event filter and the state resync.
    optional_entities: decoder::OptionalEntities,
    commands: mpsc::Receiver<DomainEvent>,
    states: BTreeMap<String, HaState>,
    state: EngineState,
    pending_events: Vec<DomainEvent>,
    started_at_ms: i64,
    last_published: HashMap<String, SensorValue>,
    last_quota_date: Option<String>,
    last_purge_date: Option<String>,
    heartbeat_entity_missing_logged: bool,
    forecast_cache: Vec<HourlyForecastPoint>,
    forecast_cache_ms: Option<i64>,
    last_forecast_attempt_ms: Option<i64>,
    forecast_in_flight: bool,
    forecast_tx: mpsc::Sender<Result<Vec<HourlyForecastPoint>, String>>,
    forecast_rx: mpsc::Receiver<Result<Vec<HourlyForecastPoint>, String>>,
}

impl Daemon {
    async fn new(config: Config) -> Result<Self> {
        let instance_lock =
            InstanceLock::acquire(&config.sqlite_path).context("acquire daemon instance lock")?;
        let store = StoreActor::open(&config.sqlite_path).context("open runtime store")?;
        let optional_entities = decoder::OptionalEntities {
            weather_entity: config.weather_entity.clone(),
            chambre_humidity_entity: config.chambre_humidity_entity.clone(),
            salon_humidity_entity: config.salon_humidity_entity.clone(),
        };
        let ws = Arc::new(
            WsClient::new(config.ha_ws_url.clone(), config.ha_token.clone())
                .with_optional_entities(optional_entities.clone()),
        );
        let rest = Arc::new(RestClient::new(
            config.ha_url.clone(),
            config.ha_token.clone(),
        ));
        let ws_transport: Arc<dyn CommandTransport> = ws.clone();
        let rest_transport: Arc<dyn CommandTransport> = rest.clone();
        let notifier = Arc::new(Notifier::from_config_with_transport(&config, ws.clone()));
        let executor = Arc::new(
            Executor::new(
                config.control_domains.clone(),
                Duration::from_secs(config.in_flight_ttl_s),
                config.max_vicare_writes_per_day(),
                ws_transport,
                Some(rest_transport),
            )
            .with_notifier(notifier.clone())
            .with_vicare_target_service(config.vicare_target_service.clone()),
        );
        let (command_tx, commands) = mpsc::channel(64);
        let definitions_vec = canonical_definitions(&config);
        let publisher = Arc::new(
            MqttDiscoveryPublisher::from_config(&config, definitions_vec.clone(), command_tx)
                .context("construct MQTT publisher")?,
        );
        let definitions = definitions_vec
            .into_iter()
            .map(|definition| (definition.canonical_entity_id(), definition))
            .collect();

        ws.connect()
            .await
            .context("initial HA websocket connection")?;
        let states = ws.get_states().await.context("initial HA resync")?;
        let states = state_map(states, &optional_entities);
        let now = SystemClock.now_ms();
        let mut state = load_state(&store, now).await?;
        // Hydrate the in-memory temp_samples cache directly from SQLite
        // BEFORE the evaluation loop starts: `dirty_temp_samples` compares
        // previous vs next inside one evaluation, so hydrating here emits no
        // spurious rewrites on the first tick.
        hydrate_temp_samples(&store, &mut state, now).await?;
        // Boot auto-repair: truncate outage-corrupted binary intervals (in
        // memory and in SQLite) before the first evaluation recomputes the
        // daily energy from them.
        repair_outage_intervals(&store, &mut state, now).await?;
        let (forecast_tx, forecast_rx) = mpsc::channel(1);
        Ok(Self {
            config,
            clock: SystemClock,
            instance_lock,
            store,
            ws,
            executor,
            notifier,
            publisher,
            definitions,
            optional_entities,
            commands,
            states,
            state,
            pending_events: Vec::new(),
            started_at_ms: now,
            last_published: HashMap::new(),
            last_quota_date: None,
            last_purge_date: None,
            heartbeat_entity_missing_logged: false,
            forecast_cache: Vec::new(),
            forecast_cache_ms: None,
            last_forecast_attempt_ms: None,
            forecast_in_flight: false,
            forecast_tx,
            forecast_rx,
        })
    }

    fn snapshot(&self) -> WorldSnapshot {
        // Zero-clone `O(log N)` lookups straight from the state cache.
        let mut snapshot =
            decoder::snapshot_from_state_map_with_options(&self.states, &self.optional_entities);
        // Inject the forecast cache only while it is fresh; expired data is
        // dropped so simulations fall back to current readings.
        if let Some(fetched_ms) = self.forecast_cache_ms {
            let now = self.clock.now_ms();
            if now.saturating_sub(fetched_ms) <= FORECAST_CACHE_TTL_MS {
                snapshot.hourly_forecast = self.forecast_cache.clone();
            }
        }
        snapshot
    }

    async fn event_loop(&mut self) -> Result<()> {
        let mut ticker = tokio::time::interval(Duration::from_secs(TICK_S));
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        // Evaluate the complete initial snapshot before any event-driven write.
        let now = self.clock.now_ms();
        self.sync_quota(now).await?;
        self.evaluate_once(now).await?;
        self.send_heartbeat(now).await?;

        let mut mqtt_commands_open = true;
        let mut coalesce_deadline: Option<tokio::time::Instant> = None;
        loop {
            let loop_start_ms = self.clock.now_ms();
            let scheduled_wakeup_ms =
                next_scheduled_wakeup_ms(loop_start_ms, &self.state.valve_lock);
            let scheduled_delay_ms =
                scheduled_wakeup_ms.saturating_sub(loop_start_ms).max(0) as u64;
            let scheduled_wakeup =
                tokio::time::Instant::now() + Duration::from_millis(scheduled_delay_ms);
            let coalesce_wakeup = coalesce_deadline.unwrap_or(scheduled_wakeup);
            tokio::select! {
                _ = tokio::time::sleep_until(coalesce_wakeup), if coalesce_deadline.is_some() => {
                    coalesce_deadline = None;
                    let now = self.clock.now_ms();
                    self.evaluate_once(now).await?;
                }
                _ = tokio::time::sleep_until(scheduled_wakeup) => {
                    coalesce_deadline = None;
                    let now = self.clock.now_ms();
                    self.evaluate_once(now).await?;
                }
                _ = ticker.tick() => {
                    coalesce_deadline = None;
                    let now = self.clock.now_ms();
                    self.evaluate_once(now).await?;
                    self.send_heartbeat(now).await?;
                }
                event = self.ws.next_event() => {
                    match event {
                        Ok(event) => {
                            let immediate = match event_disposition(
                                &event,
                                self.config.publish_shadow_prefix,
                                &self.optional_entities,
                            ) {
                                EventDisposition::Ignore => continue,
                                EventDisposition::Immediate => true,
                                EventDisposition::Coalesce => false,
                            };
                            let now = self.clock.now_ms();
                            self.apply_event(event, now);
                            if immediate {
                                coalesce_deadline = None;
                                self.evaluate_once(now).await?;
                            } else {
                                coalesce_deadline = arm_coalesce_deadline(
                                    coalesce_deadline,
                                    tokio::time::Instant::now(),
                                );
                            }
                        }
                        Err(error) => {
                            tracing::warn!(%error, "HA websocket lost; resync required");
                            match self.reconnect().await {
                                Ok(ReconnectOutcome::Connected) => {
                                    coalesce_deadline = None;
                                }
                                Ok(ReconnectOutcome::Shutdown) => break,
                                Err(reconnect_error) => {
                                    tracing::warn!(%reconnect_error, "HA reconnect failed");
                                    // Back off only on failure, and stay
                                    // responsive to shutdown during the wait.
                                    match race_shutdown(
                                        tokio::time::sleep(Duration::from_secs(1)),
                                        wait_for_shutdown(),
                                    )
                                    .await?
                                    {
                                        ShutdownRace::Completed(()) => {}
                                        ShutdownRace::Shutdown => break,
                                    }
                                }
                            }
                        }
                    }
                }
                command = self.commands.recv(), if mqtt_commands_open => {
                    match command {
                        Some(event) => {
                            self.pending_events.push(event);
                            coalesce_deadline = None;
                            let now = self.clock.now_ms();
                            self.evaluate_once(now).await?;
                        }
                        None => {
                            if mark_mqtt_commands_closed(&mut mqtt_commands_open) {
                                tracing::warn!(
                                    "MQTT command channel closed; continuing on HA WebSocket only"
                                );
                            }
                        }
                    }
                }
                shutdown = wait_for_shutdown() => {
                    shutdown?;
                    break;
                }
            }
        }
        Ok(())
    }

    fn apply_event(&mut self, event: HaEvent, now_ms: i64) {
        let HaEvent {
            entity_id,
            new_state,
            command,
            ..
        } = event;
        if let Some(command) = command {
            self.pending_events.push(command);
            return;
        }
        match new_state {
            Some(state) => {
                self.observe_state(&state, now_ms);
                self.states.insert(state.entity_id.clone(), state);
            }
            None => {
                self.states.remove(&entity_id);
            }
        }
    }

    fn observe_state(&self, state: &HaState, now_ms: i64) {
        self.executor
            .observe(&state.entity_id, &state.state, now_ms);
        // Climate and water-heater targets are attributes, while most number
        // and helper entities expose their value as the state itself.
        for key in ["temperature", "active_vicare_mode"] {
            if let Some(value) = state.attributes.get(key).and_then(json_scalar_string) {
                self.executor.observe(&state.entity_id, value, now_ms);
            }
        }
    }

    async fn reconnect(&mut self) -> Result<ReconnectOutcome> {
        let mut backoff_s = 1u64;
        for _attempt in 0..6 {
            match race_shutdown(self.ws.connect(), wait_for_shutdown()).await? {
                ShutdownRace::Completed(Ok(())) => {
                    let states = self.ws.get_states().await.context("reconnect resync")?;
                    self.states = state_map(states, &self.optional_entities);
                    let now = self.clock.now_ms();
                    for state in self.states.values() {
                        self.observe_state(state, now);
                    }
                    self.sync_quota(now).await?;
                    self.evaluate_once(now).await?;
                    return Ok(ReconnectOutcome::Connected);
                }
                ShutdownRace::Completed(Err(error)) => {
                    tracing::warn!(%error, backoff_s, "HA reconnect attempt failed");
                }
                ShutdownRace::Shutdown => return Ok(ReconnectOutcome::Shutdown),
            }
            match race_shutdown(
                tokio::time::sleep(Duration::from_secs(backoff_s)),
                wait_for_shutdown(),
            )
            .await?
            {
                ShutdownRace::Completed(()) => {}
                ShutdownRace::Shutdown => return Ok(ReconnectOutcome::Shutdown),
            }
            backoff_s = (backoff_s * 2).min(60);
        }
        Err(anyhow!("HA websocket did not recover after six attempts"))
    }

    async fn evaluate_once(&mut self, now_ms: i64) -> Result<()> {
        self.sync_quota_if_due(now_ms).await?;
        self.maybe_run_daily_purge(now_ms).await;
        self.maybe_refresh_forecast(now_ms);
        let snapshot = self.snapshot();
        let previous = self.state.clone();
        let events = std::mem::take(&mut self.pending_events);
        let output = engine::evaluate(
            &snapshot,
            &self.state,
            now_ms,
            &self.config.domain_config(),
            &events,
        );
        self.state = output.state.clone();

        for command in &output.commands {
            if command.vicare_cost() > 0 {
                self.sync_quota(now_ms).await?;
            }
            let record = self
                .executor
                .execute_record(command.clone(), &snapshot, now_ms)
                .await;
            if record.outcome == Outcome::Ok {
                self.state.confirm(command, now_ms);
            }
            self.record_action(&record).await?;
        }

        self.publish_values(&output, now_ms).await;
        self.notify_alerts(&output).await;
        self.persist_evaluation(&previous, &snapshot, &output, now_ms)
            .await?;
        Ok(())
    }

    /// Refresh the weather forecast cache when due. Applies completed
    /// fetches (non-blocking `try_recv`), then spawns a new fetch task when
    /// the 30-minute period elapsed and none is in flight. The fetch runs on
    /// a separate task so a slow or failing HA response never blocks the
    /// control loop; errors log a warning and let the cache expire.
    fn maybe_refresh_forecast(&mut self, now_ms: i64) {
        while let Ok(result) = self.forecast_rx.try_recv() {
            self.forecast_in_flight = false;
            match result {
                Ok(points) => {
                    self.forecast_cache = points;
                    self.forecast_cache_ms = Some(now_ms);
                }
                Err(error) => {
                    tracing::warn!(%error, "weather forecast fetch failed; cache will expire");
                }
            }
        }
        let Some(entity_id) = self.config.weather_entity.clone() else {
            return;
        };
        if self.forecast_in_flight {
            return;
        }
        let due = self
            .last_forecast_attempt_ms
            .is_none_or(|last| now_ms.saturating_sub(last) >= FORECAST_REFRESH_MS);
        if !due {
            return;
        }
        self.last_forecast_attempt_ms = Some(now_ms);
        self.forecast_in_flight = true;
        let tx = self.forecast_tx.clone();
        let ws = self.ws.clone();
        tokio::spawn(async move {
            let result = fetch_forecast(&ws, &entity_id).await;
            let _ = tx.send(result).await;
        });
    }

    async fn sync_quota_if_due(&mut self, now_ms: i64) -> Result<()> {
        if quota_sync_due(self.last_quota_date.as_deref(), now_ms) {
            self.sync_quota(now_ms).await?;
        }
        Ok(())
    }

    async fn sync_quota(&mut self, now_ms: i64) -> Result<()> {
        let date = paris_date(now_ms);
        let persisted = self
            .store
            .vicare_writes_for_date(&date)
            .await
            .context("read ViCare daily quota")?;
        self.executor
            .sync_quota_from_ledger_at(&date, persisted, now_ms);
        self.last_quota_date = Some(date);
        Ok(())
    }

    /// Run the daily SQLite retention purge once per Europe/Paris calendar
    /// date, at or after 03:30 local time. The date is recorded only on
    /// success so a transient store error retries on the next tick.
    async fn maybe_run_daily_purge(&mut self, now_ms: i64) {
        let Some(today) = should_run_daily_purge(now_ms, self.last_purge_date.as_deref()) else {
            return;
        };
        match self.store.purge(now_ms).await {
            Ok(report) => {
                tracing::info!(
                    date = %today,
                    temp_samples = report.temp_samples,
                    binary_intervals = report.binary_intervals,
                    action_log = report.action_log,
                    shadow_diff_log = report.shadow_diff_log,
                    "daily SQLite purge completed"
                );
                self.last_purge_date = Some(today);
            }
            Err(error) => {
                tracing::warn!(%error, date = %today, "daily SQLite purge failed; will retry");
            }
        }
    }

    async fn record_action(&self, record: &crate::ha::executor::ExecutionRecord) -> Result<()> {
        tracing::info!(
            outcome = record.outcome.as_str(),
            domain = %record.domain,
            action = %record.action,
            reason = %record.reason,
            "HA command outcome"
        );
        // Shadow and watchdog outcomes return before request construction in
        // the executor. Reconstruct the pure request mapping for the audit
        // record only; this performs no I/O and cannot mutate HA.
        let request = record.request.clone().or_else(|| {
            self.executor
                .request_for(&record.command, record.ts_ms)
                .ok()
        });
        let entry = match request {
            Some(request) => NewActionLog {
                ts_ms: record.ts_ms,
                paris_date: paris_date(record.ts_ms),
                domain_group: record.domain.as_str().to_owned(),
                domain: request.domain,
                service: request.service,
                entity_id: request.entity_id,
                payload_json: serde_json::to_string(&request.data)
                    .context("encode action_log payload")?,
                vicare_cost: record.vicare_cost,
                outcome: record.outcome.as_str().to_owned(),
                reason: record.reason.clone(),
            },
            None => NewActionLog {
                ts_ms: record.ts_ms,
                paris_date: paris_date(record.ts_ms),
                domain_group: record.domain.as_str().to_owned(),
                domain: "unknown".to_owned(),
                service: record.action.clone(),
                entity_id: String::new(),
                payload_json: "null".to_owned(),
                vicare_cost: record.vicare_cost,
                outcome: record.outcome.as_str().to_owned(),
                reason: record.reason.clone(),
            },
        };
        self.store
            .action_log(entry)
            .await
            .context("persist action_log")?;
        Ok(())
    }

    async fn publish_values(&mut self, output: &EngineOutput, now_ms: i64) {
        let mut values = output.sensors.clone();
        let mode = if self.config.control_domains.is_empty() {
            "shadow"
        } else {
            "active"
        };
        let domains = self
            .config
            .control_domains
            .iter()
            .map(|domain| domain.as_str())
            .collect::<Vec<_>>()
            .join(",");
        values.push(
            SensorValue::new("sensor.hestia_mode", mode)
                .with_attribute("control_domains", domains)
                .with_attribute("corrected_metrics", self.config.corrected_metrics),
        );
        let uptime_s = now_ms.saturating_sub(self.started_at_ms).max(0) / 1_000;
        values.push(SensorValue::new(
            "sensor.hestia_uptime_seconds",
            uptime_s.to_string(),
        ));
        values.push(
            SensorValue::new(
                "sensor.hestia_vicare_writes_today",
                self.executor
                    .quota_for_date(&paris_date(now_ms))
                    .to_string(),
            )
            .with_attribute("paris_date", paris_date(now_ms)),
        );
        let last_decision = self.executor.last_action().map_or_else(
            || "idle".to_owned(),
            |record| format!("{}:{}", record.action, record.outcome.as_str()),
        );
        values.push(
            SensorValue::new("sensor.hestia_last_decision", last_decision)
                .with_attribute("commands", output.commands.len() as u64)
                .with_attribute("alerts", output.alerts.len() as u64)
                .with_attribute("evaluation_ms", now_ms),
        );

        publish_changed_values(
            self.publisher.as_ref(),
            &self.definitions,
            &mut self.last_published,
            &values,
        )
        .await;
    }

    async fn notify_alerts(&self, output: &EngineOutput) {
        for alert in &output.alerts {
            let shadow = alert_is_shadow(alert, &self.config.control_domains);
            if let Err(error) = self.notifier.send(alert, shadow).await {
                tracing::warn!(%error, key = %alert.key, "notification failed");
            }
        }
    }

    async fn persist_evaluation(
        &self,
        previous: &EngineState,
        snapshot: &WorldSnapshot,
        output: &EngineOutput,
        now_ms: i64,
    ) -> Result<()> {
        persist_state(&self.store, &self.state, now_ms).await?;
        for sample in &output.new_temp_samples {
            self.store
                .temp_insert(sample.clone())
                .await
                .context("persist temp_sample")?;
        }
        for (date, day) in &self.state.daily_energy {
            if previous.daily_energy.get(date) != Some(day) {
                self.store
                    .daily_upsert(day.clone())
                    .await
                    .context("persist daily_energy")?;
            }
        }
        for diff in &output.shadow_diffs {
            self.store
                .shadow_log(now_ms, diff.clone())
                .await
                .context("persist shadow_diff_log")?;
        }
        self.sync_interval(
            IntervalKind::Burner,
            snapshot.burner.valid().copied(),
            now_ms,
        )
        .await?;
        self.sync_interval(
            IntervalKind::DhwCharging,
            snapshot.dhw_charging.valid().copied(),
            now_ms,
        )
        .await?;
        Ok(())
    }

    async fn sync_interval(
        &self,
        kind: IntervalKind,
        current: Option<bool>,
        now_ms: i64,
    ) -> Result<()> {
        sync_interval_store(&self.store, &self.state, kind, current, now_ms).await
    }

    async fn send_heartbeat(&mut self, now_ms: i64) -> Result<()> {
        let timestamp = format_timestamp(now_ms)?;
        // This is the independent safety channel, not a domain regulation
        // write. It remains on WS even when all ControlDomains are `none`,
        // but only once the Phase 3 heartbeat helper actually exists.
        if should_send_ws_heartbeat(&self.states, &mut self.heartbeat_entity_missing_logged) {
            let request = ServiceRequest::new(
                "input_datetime",
                "set_datetime",
                HEARTBEAT_ENTITY,
                json!({ "timestamp": now_ms.div_euclid(1_000) }),
            );
            if let Err(error) = self.ws.call_service(request).await {
                tracing::warn!(%error, "WS heartbeat failed");
            }
        }
        let Some(definition) = self.definitions.get(HEARTBEAT_SENSOR).cloned() else {
            tracing::warn!("canonical heartbeat definition missing; skipping MQTT heartbeat");
            return Ok(());
        };
        let value =
            SensorValue::new(HEARTBEAT_SENSOR, timestamp).with_attribute("channel", "websocket");
        if let Err(error) = self.publisher.publish_sensor(&definition, &value).await {
            tracing::warn!(%error, "MQTT heartbeat observability publication failed");
        }
        Ok(())
    }

    async fn shutdown(self, mqtt_task: JoinHandle<Result<(), PublishError>>) -> Result<()> {
        let Self {
            instance_lock,
            store,
            ws,
            publisher,
            ..
        } = self;
        let mut errors = Vec::new();
        if let Err(error) = publisher.graceful_disconnect().await {
            errors.push(format!("MQTT disconnect: {error}"));
        }
        match tokio::time::timeout(Duration::from_secs(5), mqtt_task).await {
            Ok(Ok(Ok(()))) => {}
            Ok(Ok(Err(error))) => errors.push(format!("MQTT event loop: {error}")),
            Ok(Err(error)) => errors.push(format!("MQTT task: {error}")),
            Err(_) => errors.push("MQTT task shutdown timed out".to_owned()),
        }
        if let Err(error) = ws.disconnect().await {
            errors.push(format!("WS disconnect: {error}"));
        }
        if let Err(error) = store.shutdown().await {
            errors.push(format!("store shutdown: {error}"));
        }
        drop(instance_lock);
        if errors.is_empty() {
            Ok(())
        } else {
            Err(anyhow!(errors.join("; ")))
        }
    }
}

/// Boot auto-repair of outage-corrupted binary intervals.
///
/// A power cut or a sustained telemetry outage can leave a `burner` /
/// `dhw_charging` interval spanning a blind gap (the Dec 29 2026 cut left
/// `15:02:14 → 21:38:45`, inflating the day by ~57 kWh). For every retained
/// interval (overlapping today/yesterday Paris) longer than
/// [`telemetry::OUTAGE_REPAIR_MIN_DURATION_MS`], the union of `temp_samples`
/// timestamps of the continuously-recorded sensors proves whether telemetry
/// stayed alive: a gap `> `[`telemetry::OBSERVATION_GAP_CLOSE_MS`] truncates
/// the interval (in memory and in SQLite) at the last sample before the gap.
///
/// Idempotent: truncation always cuts at the first gap, leaving a continuous
/// prefix, so a second run finds nothing to repair. A real continuous long
/// winter cycle keeps samples at least every minute and is never touched.
async fn repair_outage_intervals(
    store: &StoreActor,
    state: &mut EngineState,
    now_ms: i64,
) -> Result<usize> {
    let Some(cutoff) = telemetry::retention_cutoff_ms(now_ms) else {
        return Ok(0);
    };
    let candidates: Vec<(usize, IntervalKind, i64, i64)> = state
        .binary_intervals
        .iter()
        .enumerate()
        .filter_map(|(index, interval)| {
            let effective_end = interval.ended_at_ms.unwrap_or(now_ms);
            (effective_end > cutoff
                && effective_end.saturating_sub(interval.started_at_ms)
                    > telemetry::OUTAGE_REPAIR_MIN_DURATION_MS)
                .then_some((index, interval.kind, interval.started_at_ms, effective_end))
        })
        .collect();
    let mut repaired = 0;
    for (index, kind, started_at_ms, effective_end) in candidates {
        // Liveness proof: the union of the three continuously-recorded
        // sensors, so one sensor dropping briefly while the boiler/HA stayed
        // alive cannot fabricate a gap. `temp_between` is half-open, hence
        // `effective_end + 1` to include a sample exactly at the end.
        let mut sample_ts_ms: Vec<i64> = Vec::new();
        for key in ["salon", "chambre", "outside"] {
            let samples = store
                .temp_between(key, started_at_ms, effective_end.saturating_add(1))
                .await
                .with_context(|| format!("load temp_samples for {key}"))?;
            sample_ts_ms.extend(samples.iter().map(|sample| sample.ts_ms));
        }
        sample_ts_ms.sort_unstable();
        sample_ts_ms.dedup();
        let Some(new_end_ms) =
            telemetry::gap_truncated_end(started_at_ms, effective_end, &sample_ts_ms)
        else {
            continue;
        };
        let was_open = state.binary_intervals[index].ended_at_ms.is_none();
        state.binary_intervals[index].ended_at_ms = Some(new_end_ms);
        if was_open {
            // The interval was still open: the tracked level and its
            // last-valid timestamp referred to the corrupted span.
            match kind {
                IntervalKind::Burner => {
                    state.last_burner = None;
                    state.last_burner_valid_ts_ms = None;
                }
                IntervalKind::DhwCharging => {
                    state.last_dhw_charging = None;
                    state.last_dhw_valid_ts_ms = None;
                }
            }
        }
        // Matching SQLite row: `intervals_between` is half-open
        // `[start_ms, end_ms)`, so query `[started, started + 1)` and filter
        // on the exact start timestamp.
        let rows = store
            .intervals_between(Some(kind), started_at_ms, started_at_ms.saturating_add(1))
            .await
            .context("load matching binary interval row")?;
        for row in rows
            .iter()
            .filter(|row| row.kind == kind && row.started_at_ms == started_at_ms)
        {
            store
                .interval_close(row.id, new_end_ms)
                .await
                .context("repair binary interval row")?;
        }
        repaired += 1;
        tracing::info!(
            kind = ?kind,
            started_at_ms,
            old_end_ms = effective_end,
            new_end_ms,
            removed_min = (effective_end - new_end_ms) as f64 / 60_000.0,
            "repaired outage-corrupted binary interval"
        );
    }
    if repaired > 0 {
        // Persist immediately so the repair survives even an immediate
        // shutdown before the first regular evaluation.
        persist_state(store, state, now_ms).await?;
    }
    Ok(repaired)
}

async fn sync_interval_store(
    store: &StoreActor,
    state: &EngineState,
    kind: IntervalKind,
    current: Option<bool>,
    now_ms: i64,
) -> Result<()> {
    let open = store
        .open_interval(kind)
        .await
        .context("open interval read")?;
    // The in-memory geometry is authoritative for the exact closing
    // timestamp: an outage gap-close or a boot repair may have ended the
    // matching interval earlier than now_ms.
    let closed_end = open.as_ref().and_then(|open| {
        state
            .binary_intervals
            .iter()
            .rev()
            .find(|interval| {
                interval.kind == open.kind && interval.started_at_ms == open.started_at_ms
            })
            .and_then(|interval| interval.ended_at_ms)
    });
    match (current, open) {
        (Some(true), None) => {
            let started_at_ms = state
                .binary_intervals
                .iter()
                .rev()
                .find(|interval| interval.kind == kind && interval.ended_at_ms.is_none())
                .map(|interval| interval.started_at_ms);
            if let Some(started_at_ms) = started_at_ms {
                store
                    .interval_start(kind, started_at_ms)
                    .await
                    .context("start binary interval")?;
            }
        }
        (Some(false), Some(open)) => {
            store
                .interval_close(open.id, closed_end.unwrap_or(now_ms))
                .await
                .context("close binary interval")?;
        }
        (None, Some(open)) => {
            // A brief invalid blip (< OBSERVATION_GAP_CLOSE_MS) leaves the
            // interval open in memory: keep the SQLite row open too. Only a
            // confirmed in-memory close may close the row, at the exact
            // in-memory timestamp.
            if let Some(ended_at_ms) = closed_end {
                store
                    .interval_close(open.id, ended_at_ms)
                    .await
                    .context("close binary interval")?;
            }
        }
        (Some(true), Some(_)) | (Some(false), None) | (None, None) => {}
    }
    Ok(())
}

enum ReconnectOutcome {
    Connected,
    Shutdown,
}

enum ShutdownRace<T> {
    Completed(T),
    Shutdown,
}

async fn race_shutdown<F, S>(future: F, shutdown: S) -> Result<ShutdownRace<F::Output>>
where
    F: std::future::Future,
    S: std::future::Future<Output = Result<()>>,
{
    tokio::select! {
        output = future => Ok(ShutdownRace::Completed(output)),
        result = shutdown => {
            result?;
            Ok(ShutdownRace::Shutdown)
        }
    }
}

async fn wait_for_shutdown() -> Result<()> {
    #[cfg(unix)]
    {
        let mut terminate =
            tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
                .context("install SIGTERM handler")?;
        tokio::select! {
            result = tokio::signal::ctrl_c() => { result.context("SIGINT handler")?; }
            _ = terminate.recv() => {}
        }
    }
    #[cfg(not(unix))]
    {
        tokio::signal::ctrl_c().await.context("SIGINT handler")?;
    }
    Ok(())
}

fn json_scalar_string(value: &serde_json::Value) -> Option<String> {
    match value {
        serde_json::Value::String(value) => Some(value.clone()),
        serde_json::Value::Number(value) => Some(value.to_string()),
        serde_json::Value::Bool(value) => Some(value.to_string()),
        serde_json::Value::Null | serde_json::Value::Array(_) | serde_json::Value::Object(_) => {
            None
        }
    }
}

fn state_map(
    states: Vec<HaState>,
    entities: &decoder::OptionalEntities,
) -> BTreeMap<String, HaState> {
    states
        .into_iter()
        .filter(|state| {
            decoder::is_input_entity_with_options(&state.entity_id, entities)
                || state.entity_id == HEARTBEAT_ENTITY
        })
        .map(|state| (state.entity_id.clone(), state))
        .collect()
}

/// Fetch the hourly forecast for the configured weather entity over the WS
/// connection with `return_response: true`. Strictly no retry and no REST
/// fallback: a failure must never consume quota or block the control loop.
async fn fetch_forecast(
    ws: &WsClient,
    entity_id: &str,
) -> Result<Vec<HourlyForecastPoint>, String> {
    let request = ServiceRequest::new(
        "weather",
        "get_forecasts",
        entity_id,
        json!({ "type": "hourly" }),
    );
    let result = ws
        .call_service_with_response(request)
        .await
        .map_err(|error| error.to_string())?;
    parse_forecast_response(&result, entity_id)
}

/// Parse the `weather.get_forecasts` response envelope
/// `result["response"][entity_id]["forecast"]` (HA nests the payload under
/// `"response"` when `return_response: true`) into up to
/// [`FORECAST_MAX_POINTS`] valid points. Points carrying `NaN`/`inf` floats
/// are rejected; `cloud_coverage` may be missing when `condition` is present
/// (the solar model falls back to the condition cover table).
fn parse_forecast_response(
    value: &serde_json::Value,
    entity_id: &str,
) -> Result<Vec<HourlyForecastPoint>, String> {
    let forecast = value
        .get("response")
        .and_then(|response| response.get(entity_id))
        .and_then(|entry| entry.get("forecast"))
        .and_then(serde_json::Value::as_array)
        .ok_or_else(|| {
            format!("forecast response missing result.response[{entity_id}].forecast")
        })?;
    let mut points = Vec::new();
    for entry in forecast {
        if points.len() >= FORECAST_MAX_POINTS {
            break;
        }
        if let Some(point) = parse_forecast_point(entry) {
            points.push(point);
        }
    }
    Ok(points)
}

/// Parse one forecast entry; `None` when the timestamp is unparseable, a
/// float is non-finite, or the point carries no usable information at all.
fn parse_forecast_point(entry: &serde_json::Value) -> Option<HourlyForecastPoint> {
    let object = entry.as_object()?;
    let ts_ms = parse_forecast_datetime(object.get("datetime")?)?;
    let temp_c = match object.get("temperature") {
        None | Some(serde_json::Value::Null) => None,
        Some(value) => {
            let temp = value.as_f64()?;
            if !temp.is_finite() {
                return None;
            }
            Some(temp)
        }
    };
    let cloud_coverage = match object.get("cloud_coverage") {
        None | Some(serde_json::Value::Null) => None,
        Some(value) => {
            let cover = value.as_f64()?;
            if !cover.is_finite() {
                return None;
            }
            Some(cover)
        }
    };
    let condition = object
        .get("condition")
        .and_then(serde_json::Value::as_str)
        .map(str::to_owned);
    if temp_c.is_none() && cloud_coverage.is_none() && condition.is_none() {
        return None;
    }
    Some(HourlyForecastPoint {
        ts_ms,
        temp_c,
        cloud_coverage,
        condition,
    })
}

/// Forecast datetimes are RFC 3339 with an explicit offset; offset-less
/// formats are interpreted as UTC (HA convention).
fn parse_forecast_datetime(value: &serde_json::Value) -> Option<i64> {
    let raw = value.as_str()?;
    if let Ok(datetime) = DateTime::parse_from_rfc3339(raw) {
        return Some(datetime.timestamp_millis());
    }
    for format in ["%Y-%m-%d %H:%M:%S%.f", "%Y-%m-%dT%H:%M:%S%.f"] {
        if let Ok(naive) = chrono::NaiveDateTime::parse_from_str(raw, format) {
            return Some(naive.and_utc().timestamp_millis());
        }
    }
    None
}

fn format_timestamp(now_ms: i64) -> Result<String> {
    DateTime::<Utc>::from_timestamp_millis(now_ms)
        .map(|datetime| datetime.to_rfc3339_opts(SecondsFormat::Millis, true))
        .ok_or_else(|| anyhow!("timestamp {now_ms} is outside the representable range"))
}

async fn load_state(store: &StoreActor, now_ms: i64) -> Result<EngineState> {
    let mut state = match store
        .kv_get(ENGINE_STATE_KEY)
        .await
        .context("load engine_state")?
    {
        Some(json) => serde_json::from_str(&json).context("decode engine_state JSON")?,
        None => EngineState::default(),
    };
    state
        .validate_finite()
        .map_err(|error| anyhow!("invalid persisted engine_state: {error}"))?;
    // The dedicated safety_locks row is authoritative for an active valve
    // lock: if kv_state was reset (or written by an older build) while the
    // lock row still reports Locked, restore it instead of silently losing
    // the safety lock.
    if let Some(persisted_lock) = store
        .safety_get(TRV_LOCK_KEY)
        .await
        .context("load TRV safety lock")?
    {
        if matches!(persisted_lock, ValveLockState::Locked { .. }) && !state.valve_lock.is_locked()
        {
            tracing::warn!(
                persisted = ?persisted_lock,
                in_memory = ?state.valve_lock,
                "safety_locks reports a locked TRV while engine_state does not; restoring the lock"
            );
            state.valve_lock = persisted_lock;
        }
    }
    // An open DB interval is authoritative after a crash. Add it to the
    // in-memory geometry without inventing a second open interval.
    for kind in [IntervalKind::Burner, IntervalKind::DhwCharging] {
        if let Some(open) = store
            .open_interval(kind)
            .await
            .context("load open interval")?
        {
            let interval = open.to_domain();
            if !state.binary_intervals.contains(&interval) {
                state.binary_intervals.push(interval);
            }
        }
    }
    // Keep the clock argument explicit at this boundary; all persisted
    // timestamps remain absolute epoch ms and no local +86400s arithmetic is
    // used for recovery.
    let _ = now_ms;
    Ok(state)
}

/// Hydrate the in-memory `temp_samples` cache from SQLite at daemon startup,
/// before the evaluation loop starts. Each key loads every sample inside its
/// retention window plus the single anchor sample at or before the cutoff
/// (`temp_samples_since_with_anchor`), matching `aeration::prune_samples`
/// exactly so the first prune is a no-op and `dirty_temp_samples` emits no
/// spurious rewrites on the first tick.
async fn hydrate_temp_samples(
    store: &StoreActor,
    state: &mut EngineState,
    now_ms: i64,
) -> Result<()> {
    for (key, cutoff_ms) in [
        ("outside", now_ms.saturating_sub(HYDRATE_OUTSIDE_CUTOFF_MS)),
        ("chambre", now_ms.saturating_sub(HYDRATE_ROOM_CUTOFF_MS)),
        ("salon", now_ms.saturating_sub(HYDRATE_ROOM_CUTOFF_MS)),
    ] {
        let samples = store
            .temp_samples_since_with_anchor(key, cutoff_ms)
            .await
            .with_context(|| format!("hydrate temp_samples for {key}"))?;
        for sample in samples {
            state.record_temp_sample(sample);
        }
    }
    Ok(())
}

async fn persist_state(store: &StoreActor, state: &EngineState, now_ms: i64) -> Result<()> {
    state
        .validate_finite()
        .map_err(|error| anyhow!("invalid engine_state: {error}"))?;
    let json = serde_json::to_string(state).context("encode engine_state")?;
    store
        .kv_set(ENGINE_STATE_KEY, &json, now_ms)
        .await
        .context("persist engine_state")?;
    store
        .safety_set(TRV_LOCK_KEY, state.valve_lock.clone(), now_ms)
        .await
        .context("persist TRV safety lock")?;
    Ok(())
}

/// Canonical MQTT Discovery definitions. Existing legacy unique IDs are
/// explicit where dashboards/InfluxDB depend on them; new IDs are deterministic
/// and never random, so a broker move cannot create `*_2` entities.
///
/// The four DIN 4108-2 mold entities are registered ONLY for rooms whose
/// humidity entity is configured (`HESTIA_*_HUMIDITY_ENTITY` non-empty): a
/// disabled room pollutes neither HA nor the broker.
fn canonical_definitions(config: &Config) -> Vec<SensorDefinition> {
    let specs = [
        (
            "sensor.chauffage_statut",
            "chauffage_statut",
            None,
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.statut_chauffage_global",
            "heating_statut_global",
            None,
            None,
            None,
            "mdi:home-thermometer",
        ),
        (
            "sensor.regime_loi_d_eau",
            "heating_curve_regime",
            None,
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.consigne_chauffage_salon",
            "consigne_chauffage_salon",
            Some("°C"),
            None,
            None,
            "mdi:thermometer",
        ),
        (
            "sensor.consigne_chauffage_chambre",
            "consigne_chauffage_chambre",
            Some("°C"),
            None,
            None,
            "mdi:thermometer",
        ),
        (
            "sensor.chauffage_sante_globale",
            "chauffage_sante_globale",
            None,
            None,
            None,
            "mdi:heart-pulse",
        ),
        (
            "binary_sensor.vanne_chambre_anomalie_debit",
            "vanne_chambre_anomalie_debit",
            None,
            Some("problem"),
            None,
            "mdi:valve-closed",
        ),
        (
            "binary_sensor.securite_vanne_chambre_bloquee",
            "securite_vanne_chambre_bloquee",
            None,
            Some("problem"),
            None,
            "mdi:valve-closed",
        ),
        (
            "binary_sensor.chute_temperature_chambre",
            "chute_temperature_chambre",
            None,
            Some("opening"),
            None,
            "mdi:window-open",
        ),
        (
            "binary_sensor.chute_temperature_salon",
            "chute_temperature_salon",
            None,
            Some("opening"),
            None,
            "mdi:window-open",
        ),
        (
            "sensor.vitrocrossal_allumages_derniere_heure",
            "vitrocrossal_burner_starts_last_hour",
            None,
            None,
            Some("measurement"),
            "mdi:fire-circle",
        ),
        (
            "sensor.vitrocrossal_allumages_jour",
            "vitrocrossal_burner_starts_daily_history",
            None,
            None,
            Some("measurement"),
            "mdi:fire-circle",
        ),
        (
            "sensor.vitrocrossal_allumages_hier",
            "vitrocrossal_burner_starts_yesterday_history",
            None,
            None,
            Some("measurement"),
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_ecs_jour",
            "vitrocrossal_burner_time_dhw_daily",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:water-boiler",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_total_jour",
            "vitrocrossal_burner_time_total_daily",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:clock-outline",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_total_hier",
            "vitrocrossal_burner_time_total_yesterday",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_bruleur_temps_ecs_hier",
            "vitrocrossal_burner_time_dhw_yesterday",
            Some("h"),
            Some("duration"),
            Some("measurement"),
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_heures_bruleur_jour",
            "vitrocrossal_burner_hours_today_display",
            Some("h"),
            None,
            None,
            "mdi:clock-outline",
        ),
        (
            "sensor.vitrocrossal_heures_bruleur_hier",
            "vitrocrossal_burner_hours_yesterday_display",
            Some("h"),
            None,
            None,
            "mdi:history",
        ),
        (
            "sensor.vitrocrossal_duree_moyenne_cycle",
            "vitrocrossal_avg_cycle_duration",
            Some("min"),
            None,
            None,
            "mdi:timer-outline",
        ),
        (
            "sensor.vitrocrossal_statut_cycle",
            "vitrocrossal_cycle_status",
            None,
            None,
            None,
            "mdi:fire-circle",
        ),
        (
            "sensor.vitrocrossal_efficacite_condensation",
            "vitrocrossal_condensation_efficiency",
            None,
            None,
            None,
            "mdi:water-percent",
        ),
        (
            "sensor.vitrocrossal_depart_recommande_loi_d_eau",
            "vitrocrossal_flow_target_recommended",
            Some("°C"),
            Some("temperature"),
            None,
            "mdi:chart-bell-curve-cumulative",
        ),
        (
            "sensor.vitrocrossal_conseil_loi_d_eau",
            "vitrocrossal_heating_curve_advisor",
            None,
            None,
            None,
            "mdi:head-lightbulb-outline",
        ),
        (
            "sensor.vitrocrossal_puissance_bruleur_live",
            "vitrocrossal_burner_power_live",
            Some("kW"),
            Some("power"),
            None,
            "mdi:flash",
        ),
        (
            "sensor.temperature_exterieure_moyenne_24h",
            "outside_temp_mean_24h",
            Some("°C"),
            Some("temperature"),
            Some("measurement"),
            "mdi:thermometer",
        ),
        (
            "sensor.gaz_kwh_jour_effectif",
            "gaz_kwh_today_effective",
            Some("kWh"),
            Some("energy"),
            Some("total"),
            "mdi:fire",
        ),
        (
            "sensor.gaz_m3_jour_effectif",
            "gaz_m3_today_effective",
            Some("m³"),
            Some("gas"),
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_cout_jour",
            "gaz_cost_today",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_kwh_hier",
            "gaz_kwh_yesterday",
            Some("kWh"),
            Some("energy"),
            Some("total"),
            "mdi:history",
        ),
        (
            "sensor.gaz_kwh_avant_hier",
            "gaz_kwh_before_yesterday",
            Some("kWh"),
            Some("energy"),
            None,
            "mdi:history",
        ),
        (
            "sensor.gaz_kwh_j_3",
            "gaz_kwh_j_minus_3",
            Some("kWh"),
            Some("energy"),
            None,
            "mdi:history",
        ),
        (
            "sensor.gaz_cout_hier",
            "gaz_cost_yesterday",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_date",
            "gaz_official_last_day_date",
            None,
            None,
            None,
            "mdi:calendar-check",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_kwh",
            "gaz_official_last_day_kwh",
            Some("kWh"),
            Some("energy"),
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_m3",
            "gaz_official_last_day_m3",
            Some("m³"),
            Some("gas"),
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_officiel_dernier_jour_cout",
            "gaz_official_last_day_cost",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_officiel_recalage_date",
            "gaz_official_alignment_status",
            None,
            None,
            None,
            "mdi:calendar-sync",
        ),
        (
            "sensor.gaz_officiel_ecart_telemetrie",
            "gaz_official_telemetry_delta",
            Some("kWh"),
            None,
            None,
            "mdi:delta",
        ),
        (
            "sensor.gaz_cout_mois",
            "gaz_cost_month",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_cout_annee",
            "gaz_cost_year",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_projection_mois",
            "gaz_month_projection_kwh",
            Some("kWh"),
            None,
            None,
            "mdi:chart-line",
        ),
        (
            "sensor.gaz_projection_cout_mois",
            "gaz_month_projection_cost",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_reference_jour_kwh",
            "gaz_reference_daily_kwh_sensor",
            Some("kWh/j"),
            None,
            None,
            "mdi:fire",
        ),
        (
            "sensor.gaz_objectif_jour_kwh",
            "gaz_target_daily_kwh_sensor",
            Some("kWh/j"),
            None,
            None,
            "mdi:target",
        ),
        (
            "sensor.gaz_economie_jour_kwh",
            "gaz_daily_saving_kwh",
            Some("kWh"),
            None,
            None,
            "mdi:leaf",
        ),
        (
            "sensor.gaz_economie_jour_pourcentage",
            "gaz_daily_saving_percent",
            Some("%"),
            None,
            None,
            "mdi:percent",
        ),
        (
            "sensor.gaz_ecart_objectif_jour",
            "gaz_daily_target_delta",
            Some("kWh"),
            None,
            None,
            "mdi:target",
        ),
        (
            "sensor.gaz_ratio_objectif_jour",
            "gaz_daily_target_ratio",
            Some("%"),
            None,
            None,
            "mdi:gauge",
        ),
        (
            "sensor.gaz_economie_cumulee_mois_kwh",
            "gaz_monthly_cumulative_saving_kwh",
            Some("kWh"),
            None,
            None,
            "mdi:leaf-circle",
        ),
        (
            "sensor.gaz_economie_cumulee_mois_eur",
            "gaz_monthly_cumulative_saving_eur",
            Some("€"),
            None,
            None,
            "mdi:cash-multiple",
        ),
        (
            "sensor.gaz_conso_moyenne_journaliere_mois",
            "gaz_daily_avg_month",
            Some("kWh/j"),
            None,
            None,
            "mdi:calendar-today",
        ),
        (
            "sensor.gaz_statut_economie",
            "gaz_saving_status",
            None,
            None,
            None,
            "mdi:home-thermometer",
        ),
        (
            "sensor.gaz_dju_jour",
            "gaz_dju_day",
            Some("DJU"),
            None,
            None,
            "mdi:snowflake-thermometer",
        ),
        (
            "sensor.gaz_fraction_journee_ecoulee",
            "gaz_day_progress_fraction",
            None,
            None,
            None,
            "mdi:progress-clock",
        ),
        (
            "sensor.gaz_intensite_energetique",
            "gaz_energy_intensity",
            Some("kWh/DJU"),
            None,
            None,
            "mdi:chart-bell-curve",
        ),
        (
            "sensor.gaz_part_ecs_pourcentage",
            "gaz_share_dhw_percent",
            Some("%"),
            None,
            None,
            "mdi:water-boiler",
        ),
        (
            "sensor.gaz_part_chauffage_pourcentage",
            "gaz_share_heating_percent",
            Some("%"),
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.gaz_kwh_ecs_jour",
            "gaz_kwh_dhw_today",
            Some("kWh"),
            None,
            None,
            "mdi:water-boiler",
        ),
        (
            "sensor.gaz_kwh_chauffage_jour",
            "gaz_kwh_heating_today",
            Some("kWh"),
            None,
            None,
            "mdi:radiator",
        ),
        (
            "sensor.gaz_cout_ecs_jour",
            "gaz_cost_dhw_today",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_cout_chauffage_jour",
            "gaz_cost_heating_today",
            Some("€"),
            None,
            None,
            "mdi:currency-eur",
        ),
        (
            "sensor.gaz_statut_ecs",
            "gaz_ecs_status",
            None,
            None,
            None,
            "mdi:water-boiler-auto",
        ),
        (
            "sensor.heating_kwh_per_dj",
            "heating_kwh_per_dj",
            Some("kWh/DJU"),
            None,
            Some("measurement"),
            "mdi:fire-circle",
        ),
        (
            "sensor.gaz_total_kwh_per_dj",
            "gaz_total_kwh_per_dj",
            Some("kWh/DJU"),
            None,
            Some("measurement"),
            "mdi:gas-burner",
        ),
        (
            "sensor.heating_condensing_ratio",
            "heating_condensing_ratio",
            Some("%"),
            None,
            None,
            "mdi:water-percent",
        ),
        (
            "sensor.heating_short_cycles",
            "heating_short_cycles",
            Some("cycles/h"),
            None,
            Some("measurement"),
            "mdi:chart-timeline-variant",
        ),
        (
            "sensor.heating_setpoint_gap",
            "heating_setpoint_gap",
            Some("°C"),
            None,
            Some("measurement"),
            "mdi:thermometer-chevron-up",
        ),
        (
            "sensor.hestia_heartbeat",
            "hestia_heartbeat",
            None,
            None,
            None,
            "mdi:heart-pulse",
        ),
        (
            "sensor.hestia_mode",
            "hestia_mode",
            None,
            None,
            None,
            "mdi:shield-check",
        ),
        (
            "sensor.hestia_uptime_seconds",
            "hestia_uptime_seconds",
            Some("s"),
            None,
            Some("measurement"),
            "mdi:timer-outline",
        ),
        (
            "sensor.hestia_vicare_writes_today",
            "hestia_vicare_writes_today",
            Some("writes"),
            None,
            Some("measurement"),
            "mdi:counter",
        ),
        (
            "sensor.hestia_last_decision",
            "hestia_last_decision",
            None,
            None,
            None,
            "mdi:information-outline",
        ),
        (
            "sensor.hestia_heating_decision",
            "hestia_heating_decision",
            None,
            None,
            None,
            "mdi:head-question-outline",
        ),
        (
            "binary_sensor.hestia_ecs_boost_active",
            "hestia_ecs_boost_active",
            None,
            Some("running"),
            None,
            "mdi:water-boiler",
        ),
        (
            "sensor.hestia_salon_thermal_model",
            "hestia_salon_thermal_model",
            None,
            None,
            None,
            "mdi:chart-bell-curve",
        ),
        (
            "sensor.hestia_chambre_thermal_model",
            "hestia_chambre_thermal_model",
            None,
            None,
            None,
            "mdi:chart-bell-curve",
        ),
        (
            "sensor.hestia_preheat_estimate",
            "hestia_preheat_estimate",
            Some("min"),
            None,
            None,
            "mdi:timer-outline",
        ),
    ];
    specs
        .into_iter()
        .map(
            |(entity_id, unique_id, unit, device_class, state_class, icon)| {
                let mut definition = SensorDefinition::new(entity_id, unique_id, entity_id);
                if let Some(unit) = unit {
                    definition = definition.with_unit(unit);
                }
                if let Some(device_class) = device_class {
                    definition = definition.with_device_class(device_class);
                }
                if let Some(state_class) = state_class {
                    definition = definition.with_state_class(state_class);
                }
                definition.with_icon(icon)
            },
        )
        .chain(mold_definitions(config))
        .collect()
}

/// MQTT Discovery definitions for the DIN 4108-2 mold domain, one
/// `sensor.hestia_<room>_surface_humidity` + `binary_sensor.hestia_<room>_mold_risk`
/// pair per configured room. A room whose humidity entity is disabled
/// (`""`) registers nothing.
fn mold_definitions(config: &Config) -> Vec<SensorDefinition> {
    let mut definitions = Vec::new();
    for (room, configured) in [
        ("chambre", config.chambre_humidity_entity.is_some()),
        ("salon", config.salon_humidity_entity.is_some()),
    ] {
        if !configured {
            continue;
        }
        definitions.push(
            SensorDefinition::new(
                format!("sensor.hestia_{room}_surface_humidity"),
                format!("hestia_{room}_surface_humidity"),
                format!("sensor.hestia_{room}_surface_humidity"),
            )
            .with_unit("%")
            .with_device_class("humidity")
            .with_state_class("measurement")
            .with_icon("mdi:water-percent"),
        );
        definitions.push(
            SensorDefinition::new(
                format!("binary_sensor.hestia_{room}_mold_risk"),
                format!("hestia_{room}_mold_risk"),
                format!("binary_sensor.hestia_{room}_mold_risk"),
            )
            .with_device_class("moisture")
            .with_icon("mdi:mushroom-outline"),
        );
    }
    definitions
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::{BinaryInterval, DailyEnergy, TempSample};
    use crate::ha::publisher::FakePublisher;
    use chrono::{NaiveDate, NaiveTime, TimeZone};
    use chrono_tz::Europe::Paris;

    pub(super) fn paris_ms(date: &str, time: &str) -> i64 {
        let date = NaiveDate::parse_from_str(date, "%Y-%m-%d").unwrap();
        let time = NaiveTime::parse_from_str(time, "%H:%M:%S").unwrap();
        Paris
            .from_local_datetime(&chrono::NaiveDateTime::new(date, time))
            .single()
            .unwrap()
            .timestamp_millis()
    }

    #[test]
    fn instance_lock_rejects_double_acquire_and_releases_on_drop() {
        let root = std::env::temp_dir().join(format!(
            "hestia-instance-lock-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        let sqlite_path = root.join("nested").join("hestia.db");
        let lock_path = lock_path_for(&sqlite_path);
        assert_eq!(
            lock_path,
            PathBuf::from(format!("{}.lock", sqlite_path.display()))
        );

        let first = InstanceLock::acquire(&sqlite_path).unwrap();
        assert!(lock_path.exists(), "lock parent directory was not created");
        let error = InstanceLock::acquire(&sqlite_path).unwrap_err();
        let message = format!("{error:#}");
        assert!(message.contains("another hestiad process"), "{message}");
        assert!(message.contains("stop hestiad run"), "{message}");
        assert!(
            message.contains(&lock_path.display().to_string()),
            "{message}"
        );

        drop(first);
        let second = InstanceLock::acquire(&sqlite_path).unwrap();
        drop(second);
        std::fs::remove_dir_all(&root).ok();
    }

    #[tokio::test]
    async fn dropped_mqtt_command_sender_latches_branch_closed() {
        let (command_tx, mut command_rx) = mpsc::channel::<DomainEvent>(1);
        drop(command_tx);
        assert!(command_rx.recv().await.is_none());

        let mut mqtt_commands_open = true;
        assert!(mark_mqtt_commands_closed(&mut mqtt_commands_open));
        assert!(!mqtt_commands_open);
        assert!(!mark_mqtt_commands_closed(&mut mqtt_commands_open));
    }

    #[tokio::test]
    async fn shutdown_race_cancels_pending_connect_and_backoff() {
        let connect = tokio::time::timeout(
            Duration::from_millis(50),
            race_shutdown(std::future::pending::<()>(), async { Ok(()) }),
        )
        .await
        .expect("pending connect ignored shutdown")
        .unwrap();
        assert!(matches!(connect, ShutdownRace::Shutdown));

        let backoff = tokio::time::timeout(
            Duration::from_millis(50),
            race_shutdown(tokio::time::sleep(Duration::from_secs(60)), async {
                tokio::time::sleep(Duration::from_millis(5)).await;
                Ok(())
            }),
        )
        .await
        .expect("backoff sleep ignored shutdown")
        .unwrap();
        assert!(matches!(backoff, ShutdownRace::Shutdown));
    }

    #[tokio::test]
    async fn sync_interval_cold_boot_on_without_open_state_interval_is_noop() {
        let store = StoreActor::open(":memory:").unwrap();
        let state = EngineState::default();

        sync_interval_store(&store, &state, IntervalKind::Burner, Some(true), 1_000)
            .await
            .unwrap();

        assert!(store
            .open_interval(IntervalKind::Burner)
            .await
            .unwrap()
            .is_none());
        assert!(store
            .intervals_between(None, 0, 2_000)
            .await
            .unwrap()
            .is_empty());

        let mut observed = EngineState::default();
        observed
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, 500));
        sync_interval_store(&store, &observed, IntervalKind::Burner, Some(true), 1_000)
            .await
            .unwrap();
        let rows = store.intervals_between(None, 0, 2_000).await.unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].started_at_ms, 500);
        store.shutdown().await.unwrap();
    }

    #[tokio::test]
    async fn repair_outage_intervals_truncates_dec29_in_state_and_sqlite_idempotently() {
        let store = StoreActor::open(":memory:").unwrap();
        let start = paris_ms("2026-12-29", "15:02:14");
        let last_valid = paris_ms("2026-12-29", "15:04:54");
        let old_end = paris_ms("2026-12-29", "21:38:45");
        let now = paris_ms("2026-12-30", "12:00:00");

        // Corrupted closed interval in memory and in SQLite: the Dec 29 row
        // was closed at 21:38:45 when Valid(false) finally arrived.
        let mut corrupted = BinaryInterval::new(IntervalKind::Burner, start);
        corrupted.end(old_end);
        let mut state = EngineState::default();
        state.binary_intervals.push(corrupted.clone());
        store.interval_insert(corrupted, "test").await.unwrap();

        // Liveness samples: continuous up to 15:04:54, then 21:34:01.
        for ts in [start, start + 60_000, last_valid] {
            store
                .temp_insert(TempSample::new("salon", ts, 19.0))
                .await
                .unwrap();
        }
        store
            .temp_insert(TempSample::new(
                "salon",
                paris_ms("2026-12-29", "21:34:01"),
                19.0,
            ))
            .await
            .unwrap();

        let repaired = repair_outage_intervals(&store, &mut state, now)
            .await
            .unwrap();
        assert_eq!(repaired, 1);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(last_valid));

        let rows = store
            .intervals_between(Some(IntervalKind::Burner), start, start + 1)
            .await
            .unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].ended_at_ms, Some(last_valid));

        // The repaired state was persisted immediately.
        assert!(store.kv_get(ENGINE_STATE_KEY).await.unwrap().is_some());

        // Strictly idempotent: a second run is a no-op.
        let repaired = repair_outage_intervals(&store, &mut state, now)
            .await
            .unwrap();
        assert_eq!(repaired, 0);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(last_valid));
        let rows = store
            .intervals_between(Some(IntervalKind::Burner), start, start + 1)
            .await
            .unwrap();
        assert_eq!(rows[0].ended_at_ms, Some(last_valid));
        store.shutdown().await.unwrap();
    }

    #[tokio::test]
    async fn repair_outage_intervals_keeps_continuous_ninety_minute_cycle() {
        let store = StoreActor::open(":memory:").unwrap();
        let start = paris_ms("2026-12-30", "10:00:00");
        let end = paris_ms("2026-12-30", "11:30:00");
        let now = paris_ms("2026-12-30", "12:00:00");

        let mut interval = BinaryInterval::new(IntervalKind::Burner, start);
        interval.end(end);
        let mut state = EngineState::default();
        state.binary_intervals.push(interval.clone());
        store.interval_insert(interval, "test").await.unwrap();

        // Samples every 60 s across the whole cycle, on two sensors.
        let mut ts = start;
        while ts <= end {
            store
                .temp_insert(TempSample::new("salon", ts, 19.0))
                .await
                .unwrap();
            store
                .temp_insert(TempSample::new("outside", ts, 5.0))
                .await
                .unwrap();
            ts += 60_000;
        }

        let repaired = repair_outage_intervals(&store, &mut state, now)
            .await
            .unwrap();
        assert_eq!(repaired, 0);
        assert_eq!(state.binary_intervals[0].ended_at_ms, Some(end));
        let rows = store
            .intervals_between(Some(IntervalKind::Burner), start, start + 1)
            .await
            .unwrap();
        assert_eq!(rows[0].ended_at_ms, Some(end));
        store.shutdown().await.unwrap();
    }

    #[tokio::test]
    async fn sync_interval_store_closes_at_in_memory_end_when_current_unknown() {
        // Matching in-memory interval already closed at 700 (e.g. by an
        // outage gap-close): the open SQLite row must close at 700, not at
        // now_ms, even when the current reading is unknown.
        let store = StoreActor::open(":memory:").unwrap();
        let id = store
            .interval_start(IntervalKind::Burner, 500)
            .await
            .unwrap();
        let mut state = EngineState::default();
        let mut interval = BinaryInterval::new(IntervalKind::Burner, 500);
        interval.end(700);
        state.binary_intervals.push(interval);

        sync_interval_store(&store, &state, IntervalKind::Burner, None, 1_000)
            .await
            .unwrap();

        assert!(store
            .open_interval(IntervalKind::Burner)
            .await
            .unwrap()
            .is_none());
        let rows = store
            .intervals_between(Some(IntervalKind::Burner), 0, 2_000)
            .await
            .unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].id, id);
        assert_eq!(rows[0].ended_at_ms, Some(700));
        store.shutdown().await.unwrap();

        // Still-open in-memory interval (brief < 10 min blip): the row stays
        // open when the current reading is unknown.
        let store = StoreActor::open(":memory:").unwrap();
        store
            .interval_start(IntervalKind::Burner, 500)
            .await
            .unwrap();
        let mut state = EngineState::default();
        state
            .binary_intervals
            .push(BinaryInterval::new(IntervalKind::Burner, 500));

        sync_interval_store(&store, &state, IntervalKind::Burner, None, 1_000)
            .await
            .unwrap();

        assert!(store
            .open_interval(IntervalKind::Burner)
            .await
            .unwrap()
            .is_some());
        store.shutdown().await.unwrap();
    }

    #[tokio::test]
    async fn publish_changed_values_dedups_and_caches_only_successes() {
        let fake = FakePublisher::new();
        let publisher: &dyn StatePublisher = &fake;
        let definition = SensorDefinition::new("sensor.test", "hestia_test", "Test");
        let definitions = BTreeMap::from([("sensor.test".to_owned(), definition)]);
        let mut cache = std::collections::HashMap::new();
        let value = SensorValue::new("sensor.test", "19.0").with_attribute("code", "optimal");

        publish_changed_values(
            publisher,
            &definitions,
            &mut cache,
            std::slice::from_ref(&value),
        )
        .await;
        assert_eq!(cache.get("sensor.test"), Some(&value));
        let sent = fake.published_messages().len();
        assert!(sent > 0);

        publish_changed_values(
            publisher,
            &definitions,
            &mut cache,
            std::slice::from_ref(&value),
        )
        .await;
        assert_eq!(fake.published_messages().len(), sent);

        let changed = SensorValue::new("sensor.test", "20.0").with_attribute("code", "optimal");
        publish_changed_values(
            publisher,
            &definitions,
            &mut cache,
            std::slice::from_ref(&changed),
        )
        .await;
        assert!(fake.published_messages().len() > sent);
        assert_eq!(cache.get("sensor.test"), Some(&changed));

        let wrong_definition = SensorDefinition::new("sensor.other", "hestia_other", "Other");
        let invalid_definitions = BTreeMap::from([("sensor.test".to_owned(), wrong_definition)]);
        let mut failed_cache = std::collections::HashMap::new();
        publish_changed_values(
            publisher,
            &invalid_definitions,
            &mut failed_cache,
            std::slice::from_ref(&value),
        )
        .await;
        assert!(failed_cache.is_empty());
    }

    fn event(entity_id: &str, command: Option<DomainEvent>) -> HaEvent {
        HaEvent {
            entity_id: entity_id.to_owned(),
            old_state: None,
            new_state: None,
            command,
        }
    }

    fn no_entities() -> decoder::OptionalEntities {
        decoder::OptionalEntities::default()
    }

    #[test]
    fn lot3_event_disposition_separates_coalesced_and_immediate_evaluations() {
        assert_eq!(
            event_disposition(&event("light.salon", None), false, &no_entities()),
            EventDisposition::Ignore
        );
        assert_eq!(
            event_disposition(
                &event("sensor.thermo_1_temperature", None),
                false,
                &no_entities()
            ),
            EventDisposition::Coalesce
        );
        assert_eq!(
            event_disposition(&event(HEARTBEAT_ENTITY, None), false, &no_entities()),
            EventDisposition::Immediate
        );
        assert_eq!(
            event_disposition(
                &event("hestia_command", Some(DomainEvent::EcsBoost1h)),
                false,
                &no_entities()
            ),
            EventDisposition::Immediate
        );
    }

    #[test]
    fn lot_b_event_disposition_drops_self_published_echoes_unless_shadow_parity() {
        for entity_id in decoder::SELF_PUBLISHED_ENTITIES {
            assert_eq!(
                event_disposition(&event(entity_id, None), false, &no_entities()),
                EventDisposition::Ignore,
                "echo loop still open for {entity_id}"
            );
            assert_eq!(
                event_disposition(&event(entity_id, None), true, &no_entities()),
                EventDisposition::Coalesce,
                "live shadow parity lost for {entity_id}"
            );
        }
    }

    #[test]
    fn mold_event_disposition_accepts_configured_humidity_entities() {
        let entities = decoder::OptionalEntities {
            chambre_humidity_entity: Some("sensor.custom_rh".to_owned()),
            salon_humidity_entity: Some("sensor.thermo_2_humidity".to_owned()),
            ..decoder::OptionalEntities::default()
        };
        // Overridden ids coalesce an evaluation; unconfigured ids are ignored.
        assert_eq!(
            event_disposition(&event("sensor.custom_rh", None), false, &entities),
            EventDisposition::Coalesce
        );
        assert_eq!(
            event_disposition(&event("sensor.thermo_2_humidity", None), false, &entities),
            EventDisposition::Coalesce
        );
        assert_eq!(
            event_disposition(&event("sensor.thermo_1_humidity", None), false, &entities),
            EventDisposition::Ignore,
            "the default id is not configured here and must stay dropped"
        );
        assert_eq!(
            event_disposition(&event("sensor.custom_rh", None), false, &no_entities()),
            EventDisposition::Ignore
        );
    }

    fn test_config(extra: &[(&str, &str)]) -> Config {
        let mut pairs = vec![
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
        ];
        pairs.extend_from_slice(extra);
        Config::from_lookup(|key| {
            pairs
                .iter()
                .find(|(candidate, _)| *candidate == key)
                .map(|(_, value)| (*value).to_owned())
        })
        .unwrap()
    }

    #[test]
    fn mold_discovery_entities_are_registered_only_for_configured_rooms() {
        // Default configuration: both humidity entities enabled by default.
        let definitions = canonical_definitions(&test_config(&[]));
        let ids: BTreeSet<_> = definitions
            .iter()
            .map(|definition| definition.canonical_entity_id())
            .collect();
        for expected in [
            "sensor.hestia_chambre_surface_humidity",
            "sensor.hestia_salon_surface_humidity",
            "binary_sensor.hestia_chambre_mold_risk",
            "binary_sensor.hestia_salon_mold_risk",
        ] {
            assert!(ids.contains(expected), "missing {expected}");
        }
        // Metadata contract for the mold entities.
        let surface = definitions
            .iter()
            .find(|definition| {
                definition.canonical_entity_id() == "sensor.hestia_chambre_surface_humidity"
            })
            .unwrap();
        assert_eq!(surface.unique_id, "hestia_chambre_surface_humidity");
        assert_eq!(surface.unit.as_deref(), Some("%"));
        assert_eq!(surface.device_class.as_deref(), Some("humidity"));
        assert_eq!(surface.state_class.as_deref(), Some("measurement"));
        assert_eq!(surface.icon.as_deref(), Some("mdi:water-percent"));
        let risk = definitions
            .iter()
            .find(|definition| {
                definition.canonical_entity_id() == "binary_sensor.hestia_chambre_mold_risk"
            })
            .unwrap();
        assert_eq!(risk.unique_id, "hestia_chambre_mold_risk");
        assert_eq!(risk.device_class.as_deref(), Some("moisture"));
        assert_eq!(risk.icon.as_deref(), Some("mdi:mushroom-outline"));

        // Both rooms disabled ("") => zero mold entities registered.
        let definitions = canonical_definitions(&test_config(&[
            ("HESTIA_CHAMBRE_HUMIDITY_ENTITY", ""),
            ("HESTIA_SALON_HUMIDITY_ENTITY", ""),
        ]));
        assert!(
            definitions.iter().all(|definition| {
                !definition.canonical_entity_id().contains("mold_risk")
                    && !definition
                        .canonical_entity_id()
                        .contains("surface_humidity")
            }),
            "disabled rooms must register no mold entity"
        );

        // Only the salon configured => only the salon pair.
        let definitions =
            canonical_definitions(&test_config(&[("HESTIA_CHAMBRE_HUMIDITY_ENTITY", "")]));
        let ids: BTreeSet<_> = definitions
            .iter()
            .map(|definition| definition.canonical_entity_id())
            .collect();
        assert!(ids.contains("sensor.hestia_salon_surface_humidity"));
        assert!(ids.contains("binary_sensor.hestia_salon_mold_risk"));
        assert!(!ids.contains("sensor.hestia_chambre_surface_humidity"));
        assert!(!ids.contains("binary_sensor.hestia_chambre_mold_risk"));
    }

    #[test]
    fn state_map_retains_configured_humidity_entities() {
        let entities = decoder::OptionalEntities {
            chambre_humidity_entity: Some("sensor.custom_rh".to_owned()),
            ..decoder::OptionalEntities::default()
        };
        let states = [
            "sensor.custom_rh",
            "sensor.unrelated_rh",
            "sensor.thermo_1_temperature",
        ]
        .into_iter()
        .map(|entity_id| HaState {
            entity_id: entity_id.to_owned(),
            state: "55".to_owned(),
            attributes: Default::default(),
        })
        .collect();
        let mapped = state_map(states, &entities);
        let retained: BTreeSet<_> = mapped.keys().map(String::as_str).collect();
        assert_eq!(
            retained,
            BTreeSet::from(["sensor.custom_rh", "sensor.thermo_1_temperature"])
        );
    }

    #[test]
    fn lot3_coalesce_deadline_is_set_once_for_a_burst() {
        let start = tokio::time::Instant::now();
        let first = arm_coalesce_deadline(None, start);
        assert_eq!(first, Some(start + Duration::from_millis(150)));

        let later = arm_coalesce_deadline(first, start + Duration::from_millis(75));
        assert_eq!(later, first, "a burst must not extend the latency cap");
    }

    #[test]
    fn lot3_quota_sync_due_tracks_the_paris_date() {
        let before = paris_ms("2026-03-28", "23:30:00");
        let after = paris_ms("2026-03-29", "00:30:00");
        assert!(quota_sync_due(None, before));
        assert!(!quota_sync_due(Some("2026-03-28"), before));
        assert!(quota_sync_due(Some("2026-03-28"), after));
        assert!(!quota_sync_due(Some("2026-03-29"), after));
    }

    #[test]
    fn lot_a_daily_purge_triggers_at_0330_paris_at_most_once_per_date() {
        // Before 03:30 local: no purge.
        let before = paris_ms("2026-12-21", "03:29:00");
        assert_eq!(should_run_daily_purge(before, None), None);
        let at_0300 = paris_ms("2026-12-21", "03:00:00");
        assert_eq!(should_run_daily_purge(at_0300, None), None);
        let midnight = paris_ms("2026-12-21", "00:00:00");
        assert_eq!(should_run_daily_purge(midnight, None), None);

        // Exactly 03:30 local: triggers.
        let at_0330 = paris_ms("2026-12-21", "03:30:00");
        assert_eq!(
            should_run_daily_purge(at_0330, None),
            Some("2026-12-21".to_owned())
        );

        // After 03:30 local: still triggers (e.g. daemon started late).
        let at_noon = paris_ms("2026-12-21", "12:00:00");
        assert_eq!(
            should_run_daily_purge(at_noon, None),
            Some("2026-12-21".to_owned())
        );
        let at_2359 = paris_ms("2026-12-21", "23:59:00");
        assert_eq!(
            should_run_daily_purge(at_2359, None),
            Some("2026-12-21".to_owned())
        );

        // Already purged today: does not trigger again.
        assert_eq!(should_run_daily_purge(at_noon, Some("2026-12-21")), None);
        assert_eq!(should_run_daily_purge(at_2359, Some("2026-12-21")), None);

        // Next calendar date: triggers again.
        let next_day = paris_ms("2026-12-22", "03:30:00");
        assert_eq!(
            should_run_daily_purge(next_day, Some("2026-12-21")),
            Some("2026-12-22".to_owned())
        );

        // Summer time (UTC+2): 03:30 CEST = 01:30 UTC.
        let summer_0330 = paris_ms("2026-07-15", "03:30:00");
        assert_eq!(
            should_run_daily_purge(summer_0330, None),
            Some("2026-07-15".to_owned())
        );
        let summer_before = paris_ms("2026-07-15", "03:29:00");
        assert_eq!(should_run_daily_purge(summer_before, None), None);
    }

    #[test]
    fn lot3_state_map_keeps_only_inputs_and_the_heartbeat() {
        let entity_ids = [
            "sensor.thermo_1_temperature",
            "binary_sensor.vitrocrossal_300_cu3a_burner",
            "climate.vitrocrossal_300_cu3a_heating",
            HEARTBEAT_ENTITY,
            "light.salon",
            "sensor.hestia_mode",
            "timer.hot_water_boost",
            "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump",
        ];
        let states = entity_ids
            .into_iter()
            .map(|entity_id| HaState {
                entity_id: entity_id.to_owned(),
                state: "0".to_owned(),
                attributes: Default::default(),
            })
            .collect();

        let mapped = state_map(states, &no_entities());
        let retained: BTreeSet<_> = mapped.keys().map(String::as_str).collect();

        assert_eq!(
            retained,
            BTreeSet::from([
                "sensor.thermo_1_temperature",
                "binary_sensor.vitrocrossal_300_cu3a_burner",
                "climate.vitrocrossal_300_cu3a_heating",
                HEARTBEAT_ENTITY,
            ])
        );
    }

    #[test]
    fn heartbeat_gate_silences_a_missing_helper_until_it_appears() {
        let mut states = BTreeMap::new();
        let mut missing_logged = false;

        assert!(!should_send_ws_heartbeat(&states, &mut missing_logged));
        assert!(missing_logged);
        assert!(!should_send_ws_heartbeat(&states, &mut missing_logged));

        states.insert(
            HEARTBEAT_ENTITY.to_owned(),
            HaState {
                entity_id: HEARTBEAT_ENTITY.to_owned(),
                state: "2026-12-21 12:00:00".to_owned(),
                attributes: Default::default(),
            },
        );
        assert!(should_send_ws_heartbeat(&states, &mut missing_logged));
    }

    #[tokio::test]
    async fn persist_state_rejects_non_finite_values_before_writing() {
        let path = std::env::temp_dir().join(format!(
            "hestia-persist-{}-{}.db",
            std::process::id(),
            rand::random::<u64>()
        ));
        let store = StoreActor::open(&path).unwrap();

        let mut engine_float = EngineState::default();
        engine_float.last_dju = Some(f64::NAN);
        let mut daily_float = EngineState::default();
        let mut day = DailyEnergy::empty("2026-01-15", 0);
        day.total_burner_s = f64::INFINITY;
        daily_float.daily_energy.insert(day.paris_date.clone(), day);
        let mut sample_float = EngineState::default();
        sample_float
            .temp_samples
            .push(TempSample::new("outside", 1, f64::NEG_INFINITY));

        for (field, state) in [
            ("last_dju", engine_float),
            ("daily_energy[2026-01-15].total_burner_s", daily_float),
            ("temp_samples[0].temp_c", sample_float),
        ] {
            let error = persist_state(&store, &state, 1).await.unwrap_err();
            assert!(error.to_string().contains(field), "{error}");
            assert_eq!(store.kv_get(ENGINE_STATE_KEY).await.unwrap(), None);
        }

        store.shutdown().await.unwrap();
        for suffix in ["", "-wal", "-shm"] {
            std::fs::remove_file(format!("{}{suffix}", path.display())).ok();
        }
    }

    // --- Lot B regression tests ---

    #[tokio::test]
    async fn lot_b_load_state_restores_locked_valve_from_safety_locks() {
        let store = StoreActor::open(":memory:").unwrap();
        let locked = ValveLockState::Locked {
            locked_at_ms: 1_000,
            reason: "scripted lock".to_owned(),
        };
        // kv_state says Normal (or is missing entirely) while the dedicated
        // safety row still reports Locked: the lock must be restored.
        store
            .safety_set(TRV_LOCK_KEY, locked.clone(), 1_000)
            .await
            .unwrap();
        let state = load_state(&store, 2_000).await.unwrap();
        assert_eq!(
            state.valve_lock, locked,
            "safety_locks Locked must win over a reset kv_state"
        );

        // A kv_state that already agrees is left untouched.
        let mut agreeing = EngineState::default();
        agreeing.valve_lock = locked.clone();
        let json = serde_json::to_string(&agreeing).unwrap();
        store.kv_set(ENGINE_STATE_KEY, &json, 2_000).await.unwrap();
        let state = load_state(&store, 3_000).await.unwrap();
        assert_eq!(state.valve_lock, locked);

        // A non-locked safety row never overrides the kv_state.
        let store2 = StoreActor::open(":memory:").unwrap();
        store2
            .safety_set(TRV_LOCK_KEY, ValveLockState::Normal, 1_000)
            .await
            .unwrap();
        let mut suspecting = EngineState::default();
        suspecting.valve_lock = ValveLockState::Suspecting {
            anomaly_since_ms: 5,
            accumulated_hot_ms: 6,
            last_hot_boiler_ms: None,
            last_recovery_ms: None,
        };
        let json = serde_json::to_string(&suspecting).unwrap();
        store2.kv_set(ENGINE_STATE_KEY, &json, 2_000).await.unwrap();
        let state = load_state(&store2, 3_000).await.unwrap();
        assert_eq!(state.valve_lock, suspecting.valve_lock);

        store.shutdown().await.unwrap();
        store2.shutdown().await.unwrap();
    }

    #[test]
    fn lot_b_alert_domain_maps_every_engine_alert_key() {
        let cases: &[(&str, Option<ControlDomain>)] = &[
            ("aeration_chambre_detected", Some(ControlDomain::Aeration)),
            ("aeration_salon_detected", Some(ControlDomain::Aeration)),
            ("ecs_invalid_timestamp", Some(ControlDomain::Ecs)),
            ("ecs_legionella_hard_stop", Some(ControlDomain::Ecs)),
            ("ecs_heating_fault", Some(ControlDomain::Ecs)),
            (
                "gas_evening_overconsumption",
                Some(ControlDomain::GasFactor),
            ),
            (
                "gas_absence_overconsumption",
                Some(ControlDomain::GasFactor),
            ),
            ("burner_short_cycles", Some(ControlDomain::GasFactor)),
            ("heating_room_sensors_lost", Some(ControlDomain::Heating)),
            ("heating_room_sensor_lost", Some(ControlDomain::Heating)),
            ("trv_low_voltage", Some(ControlDomain::Trv)),
            ("trv_calibration", Some(ControlDomain::Trv)),
            ("trv_valve_alarm", Some(ControlDomain::Trv)),
            ("trv_valve_locked", Some(ControlDomain::Trv)),
            ("trv_return_lock_reminder", Some(ControlDomain::Trv)),
            ("trv_morning_reminder", Some(ControlDomain::Trv)),
            ("trv_sensor_fallback_internal", Some(ControlDomain::Trv)),
            ("curve_shift_drift", Some(ControlDomain::Curve)),
            ("thermal_no_effect_salon", Some(ControlDomain::Heating)),
            ("thermal_no_effect_chambre", Some(ControlDomain::Trv)),
            ("vicare_daily_quota_warning", None),
            ("some_future_unmapped_alert", None),
        ];
        for (key, expected) in cases {
            let alert = Alert::new(*key, crate::domain::types::Severity::Warning, "t", "m");
            assert_eq!(
                alert_domain(&alert),
                *expected,
                "wrong domain for alert key {key}"
            );
        }
    }

    #[test]
    fn lot_b_partial_cutover_keeps_other_domains_in_shadow() {
        let gas_only = BTreeSet::from([ControlDomain::GasFactor]);
        let gas_alert = Alert::new(
            "gas_evening_overconsumption",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );
        let heating_alert = Alert::new(
            "heating_room_sensor_lost",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );
        let trv_alert = Alert::new(
            "trv_valve_locked",
            crate::domain::types::Severity::Critical,
            "t",
            "m",
        );
        let unmapped = Alert::new(
            "vicare_daily_quota_warning",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );

        // Enabling gas_factor alone must not un-shadow heating/trv alerts.
        assert!(!alert_is_shadow(&gas_alert, &gas_only));
        assert!(alert_is_shadow(&heating_alert, &gas_only));
        assert!(alert_is_shadow(&trv_alert, &gas_only));
        assert!(alert_is_shadow(&unmapped, &gas_only));

        // Full shadow: everything is shadow.
        let none = BTreeSet::new();
        assert!(alert_is_shadow(&gas_alert, &none));
        assert!(alert_is_shadow(&heating_alert, &none));

        // Full cutover: every mapped domain is live; unmapped stays shadow.
        let all = BTreeSet::from(ControlDomain::ALL);
        assert!(!alert_is_shadow(&gas_alert, &all));
        assert!(!alert_is_shadow(&heating_alert, &all));
        assert!(!alert_is_shadow(&trv_alert, &all));
        assert!(alert_is_shadow(&unmapped, &all));
    }

    #[test]
    fn lot_b_no_effect_alerts_route_to_their_owning_domain() {
        let salon_alert = Alert::new(
            "thermal_no_effect_salon",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );
        let chambre_alert = Alert::new(
            "thermal_no_effect_chambre",
            crate::domain::types::Severity::Warning,
            "t",
            "m",
        );
        // Domain off: shadow (mute on iPhone/Telegram, Discord [SHADOW]).
        let none = BTreeSet::new();
        assert!(alert_is_shadow(&salon_alert, &none));
        assert!(alert_is_shadow(&chambre_alert, &none));
        // Salon alert lives only when `heating` is enabled; the chambre
        // alert only when `trv` is enabled — each domain gates its own key.
        let heating_only = BTreeSet::from([ControlDomain::Heating]);
        assert!(!alert_is_shadow(&salon_alert, &heating_only));
        assert!(alert_is_shadow(&chambre_alert, &heating_only));
        let trv_only = BTreeSet::from([ControlDomain::Trv]);
        assert!(alert_is_shadow(&salon_alert, &trv_only));
        assert!(!alert_is_shadow(&chambre_alert, &trv_only));
        // Full cutover: both live.
        let all = BTreeSet::from(ControlDomain::ALL);
        assert!(!alert_is_shadow(&salon_alert, &all));
        assert!(!alert_is_shadow(&chambre_alert, &all));
    }

    // --- Lot 1: thermal forecast + hydration -----------------------------------

    #[test]
    fn forecast_response_unwraps_the_response_envelope() {
        let value = json!({
            "response": {
                "weather.forecast_maison": {
                    "forecast": [
                        {
                            "datetime": "2026-01-15T13:00:00+00:00",
                            "temperature": 5.5,
                            "cloud_coverage": 40,
                            "condition": "partlycloudy"
                        },
                        {
                            "datetime": "2026-01-15T14:00:00+00:00",
                            "temperature": 6.0,
                            "condition": "sunny"
                        },
                        {
                            "datetime": "2026-01-15T15:00:00+00:00",
                            "temperature": null,
                            "cloud_coverage": null,
                            "condition": null
                        },
                        {
                            "datetime": "not-a-date",
                            "temperature": 1.0
                        }
                    ]
                }
            }
        });
        let points = parse_forecast_response(&value, "weather.forecast_maison").unwrap();
        // The all-null point and the bad datetime are dropped; the
        // condition-only point is kept (cloud cover falls back to the
        // condition table in the solar model).
        assert_eq!(points.len(), 2);
        assert_eq!(points[0].temp_c, Some(5.5));
        assert_eq!(points[0].cloud_coverage, Some(40.0));
        assert_eq!(points[0].condition.as_deref(), Some("partlycloudy"));
        assert_eq!(points[1].temp_c, Some(6.0));
        assert_eq!(points[1].cloud_coverage, None);
        assert_eq!(points[1].condition.as_deref(), Some("sunny"));
        assert_eq!(
            points[0].ts_ms,
            chrono::DateTime::parse_from_rfc3339("2026-01-15T13:00:00+00:00")
                .unwrap()
                .timestamp_millis()
        );
        // Missing envelope: error, never a panic.
        assert!(parse_forecast_response(&json!({}), "weather.forecast_maison").is_err());
        assert!(parse_forecast_response(
            &json!({"response": {"other.entity": {"forecast": []}}}),
            "weather.forecast_maison"
        )
        .is_err());
        // Empty forecast: empty cache, not an error.
        let empty = parse_forecast_response(
            &json!({"response": {"weather.forecast_maison": {"forecast": []}}}),
            "weather.forecast_maison",
        )
        .unwrap();
        assert!(empty.is_empty());
    }

    #[test]
    fn forecast_response_caps_at_24_points() {
        let forecast: Vec<serde_json::Value> = (0..30)
            .map(|hour| {
                json!({
                    "datetime": format!("2026-01-15T{:02}:00:00+00:00", hour % 24),
                    "temperature": hour as f64,
                })
            })
            .collect();
        let value = json!({
            "response": { "weather.x": { "forecast": forecast } }
        });
        let points = parse_forecast_response(&value, "weather.x").unwrap();
        assert_eq!(points.len(), FORECAST_MAX_POINTS);
    }

    #[tokio::test]
    async fn hydrate_temp_samples_loads_window_plus_anchor_without_dirty_rewrites() {
        let store = StoreActor::open(":memory:").unwrap();
        let now = 1_700_000_000_000_i64;
        // Outside: one sample older than the 26 h cutoff (becomes the
        // anchor) and one inside the window.
        store
            .temp_insert(TempSample::new("outside", now - 30 * 3_600_000, 3.0))
            .await
            .unwrap();
        store
            .temp_insert(TempSample::new("outside", now - 3_600_000, 4.0))
            .await
            .unwrap();
        // Salon: one sample older than the 2 h cutoff (anchor) and one
        // inside the window.
        store
            .temp_insert(TempSample::new("salon", now - 3 * 3_600_000, 19.0))
            .await
            .unwrap();
        store
            .temp_insert(TempSample::new("salon", now - 60_000, 19.5))
            .await
            .unwrap();

        let mut state = EngineState::default();
        hydrate_temp_samples(&store, &mut state, now).await.unwrap();

        let outside: Vec<&TempSample> = state
            .temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == "outside")
            .collect();
        assert_eq!(outside.len(), 2, "window sample + anchor");
        assert!(outside
            .iter()
            .any(|sample| sample.ts_ms == now - 30 * 3_600_000));
        let salon: Vec<&TempSample> = state
            .temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == "salon")
            .collect();
        assert_eq!(salon.len(), 2);
        assert!(salon
            .iter()
            .any(|sample| sample.ts_ms == now - 3 * 3_600_000));

        // The first evaluation with no new valid readings must not emit any
        // dirty sample for the hydrated rows (no spurious SQLite rewrites).
        let snapshot = WorldSnapshot::default();
        let output = engine::evaluate(
            &snapshot,
            &state,
            now,
            &crate::domain::model::DomainConfig::default(),
            &[],
        );
        assert!(
            output.new_temp_samples.is_empty(),
            "hydration must not produce spurious rewrites: {:?}",
            output.new_temp_samples
        );
        // The anchor survived the first prune.
        assert!(output
            .state
            .temp_samples
            .iter()
            .any(|sample| sample.sensor_key == "outside" && sample.ts_ms == now - 30 * 3_600_000));
        store.shutdown().await.unwrap();
    }
}
