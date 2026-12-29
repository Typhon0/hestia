//! Safety-first execution of domain commands against Home Assistant.
//!
//! The executor is the only place in this module that performs transport I/O.
//! All state transitions are driven by caller-supplied timestamps, which keeps
//! the fake-transport tests deterministic and avoids a hidden clock.

use crate::clock::paris_date;
use crate::domain::model::WorldSnapshot;
use crate::domain::types::{
    Alert, Command, CommandAction, ControlDomain, HelperValue, SensorReading, Severity, VicareMode,
};
use crate::ha::{CommandTransport, ConnectionState, ServiceRequest, TransportError};
use crate::notify::Notify;
use async_trait::async_trait;
use chrono::{DateTime, LocalResult, NaiveDateTime, SecondsFormat, TimeZone, Utc};
use chrono_tz::Europe::Paris;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

pub const DEFAULT_IN_FLIGHT_TTL_S: u64 = 105;
pub const IN_FLIGHT_TTL_MIN_S: u64 = 90;
pub const IN_FLIGHT_TTL_MAX_S: u64 = 120;
pub const QUOTA_WARNING_THRESHOLD: u32 = 100;
pub const QUOTA_CRITICAL_INTERVAL_MS: i64 = 3_600_000;
/// Maximum number of in-memory execution records retained for observability.
pub const MAX_ACTION_LOG_LEN: usize = 256;

pub const VICARE_TARGET_ENTITY: &str = "number.vitrocrossal_300_cu3a_normal_temperature";
pub const VICARE_CLIMATE_ENTITY: &str = "climate.vitrocrossal_300_cu3a_heating";
pub const VICARE_MODE_ENTITY: &str = VICARE_CLIMATE_ENTITY;
pub const DHW_TARGET_ENTITY: &str = "number.vitrocrossal_300_cu3a_dhw_temperature";
pub const DHW_WATER_HEATER_ENTITY: &str = "water_heater.vitrocrossal_300_cu3a_domestic_hot_water";
pub const CURVE_SHIFT_ENTITY: &str = "number.vitrocrossal_300_cu3a_heating_curve_shift";
pub const CURVE_SLOPE_ENTITY: &str = "number.vitrocrossal_300_cu3a_heating_curve_slope";
pub const TRV_ENTITY: &str = "climate.thermostat1";
pub const TRV_WINDOW_DETECTION_ENTITY: &str = "switch.thermostat1_window_detection";
pub const TRV_EXTERNAL_TEMPERATURE_ENTITY: &str = "number.thermostat1_external_temperature_input";
pub const TRV_SENSOR_ENTITY: &str = "select.thermostat1_sensor";
pub const HEARTBEAT_ENTITY: &str = "input_datetime.hestia_heartbeat";

/// The stable outcome vocabulary persisted by the runtime.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Outcome {
    Ok,
    ShadowNoop,
    InFlightSkipped,
    Error,
    Timeout,
    SkippedQuota,
    SuspendedWatchdog,
}

impl Outcome {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::ShadowNoop => "shadow_noop",
            Self::InFlightSkipped => "in_flight_skipped",
            Self::Error => "error",
            Self::Timeout => "timeout",
            Self::SkippedQuota => "skipped_quota",
            Self::SuspendedWatchdog => "suspended_watchdog",
        }
    }
}

impl fmt::Display for Outcome {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(self.as_str())
    }
}

/// One auditable execution decision.
///
/// The first five fields mirror the store's action-log columns. `command` and
/// `request` retain the typed information needed by adapters and tests.
#[derive(Debug, Clone, PartialEq)]
pub struct ExecutionRecord {
    pub ts_ms: i64,
    pub domain: ControlDomain,
    pub action: String,
    pub reason: String,
    pub frost_bypass: bool,
    pub outcome: Outcome,
    /// Billable ViCare cost persisted to `action_log`; zero when no dispatch
    /// was allowed (shadow, dedup, watchdog, or quota rejection) and zero for
    /// deterministic local errors whose frame never reached the boiler.
    pub vicare_cost: u32,
    pub command: Command,
    pub request: Option<ServiceRequest>,
    pub transport: Option<String>,
    pub error: Option<String>,
}

impl ExecutionRecord {
    pub const fn outcome(&self) -> Outcome {
        self.outcome
    }

    pub const fn now_ms(&self) -> i64 {
        self.ts_ms
    }

    pub fn request(&self) -> Option<&ServiceRequest> {
        self.request.as_ref()
    }
}

#[derive(Debug, Clone)]
struct ExpectedValue {
    numeric: Option<f64>,
    timestamp_ms: Option<i64>,
    texts: Vec<String>,
}

impl ExpectedValue {
    fn numeric(value: f64) -> Self {
        Self {
            numeric: Some(value),
            timestamp_ms: None,
            texts: vec![value.to_string()],
        }
    }

    fn text(value: impl Into<String>) -> Self {
        Self {
            numeric: None,
            timestamp_ms: None,
            texts: vec![value.into()],
        }
    }

    fn texts<I, S>(values: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        Self {
            numeric: None,
            timestamp_ms: None,
            texts: values.into_iter().map(Into::into).collect(),
        }
    }

    fn timestamp(value: i64) -> Self {
        let mut texts = vec![value.to_string()];
        if let Ok(formatted) = format_timestamp(value) {
            texts.push(formatted);
        }
        Self {
            numeric: None,
            timestamp_ms: Some(value),
            texts,
        }
    }

    fn matches(&self, observed: &str) -> bool {
        let observed = observed.trim().trim_matches('"');
        if let Some(expected) = self.numeric {
            if let Ok(actual) = observed.parse::<f64>() {
                if expected.is_finite() && actual.is_finite() && (expected - actual).abs() <= 0.051
                {
                    return true;
                }
            }
        }
        if let Some(expected_ms) = self.timestamp_ms {
            // Compare at 1-second granularity: `input_datetime.set_datetime`
            // now sends integer Unix epoch seconds, and HA echoes back either
            // numeric epoch seconds, RFC3339, or a naive Europe/Paris string.
            let expected_s = expected_ms.div_euclid(1_000);
            if let Ok(actual) = observed.parse::<i64>() {
                if actual == expected_s {
                    return true;
                }
            }
            if let Ok(actual) = DateTime::parse_from_rfc3339(observed) {
                if actual.timestamp() == expected_s {
                    return true;
                }
            }
            for format in ["%Y-%m-%d %H:%M:%S%.f", "%Y-%m-%dT%H:%M:%S%.f"] {
                let Ok(naive) = NaiveDateTime::parse_from_str(observed, format) else {
                    continue;
                };
                match Paris.from_local_datetime(&naive) {
                    LocalResult::Single(dt) => {
                        if dt.timestamp() == expected_s {
                            return true;
                        }
                    }
                    LocalResult::Ambiguous(first, second) => {
                        if first.timestamp() == expected_s || second.timestamp() == expected_s {
                            return true;
                        }
                    }
                    LocalResult::None => {}
                }
            }
        }
        self.texts.iter().any(|expected| {
            expected.trim().eq_ignore_ascii_case(observed)
                || expected
                    .trim()
                    .trim_matches('"')
                    .eq_ignore_ascii_case(observed)
        })
    }
}

#[derive(Debug, Clone)]
struct InFlight {
    generation: u64,
    started_ms: i64,
    entity_aliases: Vec<String>,
    expected: ExpectedValue,
}

#[derive(Debug, Clone, Default)]
struct QuotaState {
    date: String,
    used: u32,
    warning_sent: bool,
    last_critical_ms: Option<i64>,
}

impl QuotaState {
    fn reset_for(&mut self, date: &str) {
        if self.date != date {
            *self = Self {
                date: date.to_owned(),
                ..Self::default()
            };
        }
    }
}

#[derive(Debug, Default)]
struct ExecutorState {
    in_flight: BTreeMap<String, InFlight>,
    quota: QuotaState,
    next_generation: u64,
    last_now_ms: i64,
}

/// Executes commands with domain, watchdog, deduplication, and quota gates.
pub struct Executor {
    domains: BTreeSet<ControlDomain>,
    ttl: Duration,
    ttl_ms: i64,
    max_quota: u32,
    ws: Arc<dyn CommandTransport>,
    rest: Option<Arc<dyn CommandTransport>>,
    notifier: Option<Arc<dyn Notify>>,
    vicare_target_service: String,
    vicare_target_entity: Option<String>,
    state: Mutex<ExecutorState>,
    action_log: Mutex<VecDeque<ExecutionRecord>>,
}

impl fmt::Debug for Executor {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("Executor")
            .field("domains", &self.domains)
            .field("ttl", &self.ttl)
            .field("max_quota", &self.max_quota)
            .field("vicare_target_service", &self.vicare_target_service)
            .field("vicare_target_entity", &self.vicare_target_entity)
            .field("in_flight_len", &self.in_flight_len())
            .field("quota", &self.quota())
            .finish_non_exhaustive()
    }
}

impl Executor {
    pub fn new(
        domains: BTreeSet<ControlDomain>,
        ttl: Duration,
        max_quota: u32,
        ws: Arc<dyn CommandTransport>,
        rest: Option<Arc<dyn CommandTransport>>,
    ) -> Self {
        let ttl = normalize_ttl(ttl);
        let ttl_ms = duration_ms(ttl);
        Self {
            domains,
            ttl,
            ttl_ms,
            max_quota,
            ws,
            rest,
            notifier: None,
            vicare_target_service: "number".to_owned(),
            vicare_target_entity: None,
            state: Mutex::new(ExecutorState::default()),
            action_log: Mutex::new(VecDeque::new()),
        }
    }

    pub fn with_notifier(mut self, notifier: Arc<dyn Notify>) -> Self {
        self.notifier = Some(notifier);
        self
    }

    /// Select `number` (the safe default) or `entity`/climate target writes.
    /// Full `number.set_value` and `climate.set_temperature` IDs are accepted
    /// as well, which makes the builder convenient at configuration edges.
    pub fn with_vicare_target_service(mut self, service: impl Into<String>) -> Self {
        self.vicare_target_service = service.into();
        self
    }

    pub fn with_vicare_target_entity(mut self, entity: impl Into<String>) -> Self {
        self.vicare_target_entity = Some(entity.into());
        self
    }

    pub fn with_vicare_target_service_and_entity(
        mut self,
        service: impl Into<String>,
        entity: impl Into<String>,
    ) -> Self {
        self.vicare_target_service = service.into();
        self.vicare_target_entity = Some(entity.into());
        self
    }

    pub fn domains(&self) -> &BTreeSet<ControlDomain> {
        &self.domains
    }

    pub const fn ttl(&self) -> Duration {
        self.ttl
    }

    pub const fn max_quota(&self) -> u32 {
        self.max_quota
    }

    /// Execute a command and return its stable outcome.
    pub async fn execute(
        &self,
        command: Command,
        snapshot: &WorldSnapshot,
        now_ms: i64,
    ) -> Outcome {
        self.execute_record(command, snapshot, now_ms).await.outcome
    }

    /// Execute and return the complete audit record as well as storing it in
    /// the in-memory action log.
    pub async fn execute_record(
        &self,
        command: Command,
        snapshot: &WorldSnapshot,
        now_ms: i64,
    ) -> ExecutionRecord {
        // Watchdog suspension intentionally precedes every other gate,
        // including shadow/domain permission.
        if reading_true(&snapshot.degraded_mode) {
            return self.finish(ExecutionRecord::new(
                &command,
                Outcome::SuspendedWatchdog,
                now_ms,
                None,
                None,
                None,
            ));
        }

        if !self.domains.contains(&command.domain) {
            return self.finish(ExecutionRecord::new(
                &command,
                Outcome::ShadowNoop,
                now_ms,
                None,
                None,
                None,
            ));
        }

        let request = match self.request_for(&command, now_ms) {
            Ok(request) => request,
            Err(error) => {
                return self.finish(ExecutionRecord::new(
                    &command,
                    Outcome::Error,
                    now_ms,
                    None,
                    None,
                    Some(error),
                ));
            }
        };
        let key = request_key(&request);
        let cost = command.vicare_cost();
        let date = paris_date(now_ms);
        let mut alert_to_send: Option<Alert> = None;
        let mut early_outcome: Option<Outcome> = None;

        {
            let mut state = lock_mutex(&self.state);
            state.last_now_ms = now_ms;
            prune_in_flight(&mut state, now_ms, self.ttl_ms);
            state.quota.reset_for(&date);

            if state.in_flight.contains_key(&key) {
                early_outcome = Some(Outcome::InFlightSkipped);
            } else {
                let frost_bypass = command.frost_bypass && snapshot.any_frost_risk();
                let exceeds = cost > 0
                    && state.quota.used.saturating_add(cost) > self.max_quota
                    && !frost_bypass;
                if exceeds {
                    early_outcome = Some(Outcome::SkippedQuota);
                    if quota_critical_due(&state.quota, now_ms) {
                        state.quota.last_critical_ms = Some(now_ms);
                        alert_to_send =
                            Some(quota_critical_alert(state.quota.used, self.max_quota));
                    }
                } else {
                    // The ViCare quota is deliberately NOT charged here: it is
                    // charged after dispatch, and only when the write may
                    // actually have reached the boiler (Ok or ambiguous
                    // Timeout). A deterministic local error must never burn
                    // the daily circuit breaker.
                    let generation = state.next_generation.wrapping_add(1);
                    state.next_generation = generation;
                    state.in_flight.insert(
                        key.clone(),
                        InFlight {
                            generation,
                            started_ms: now_ms,
                            entity_aliases: observation_aliases(&command, &request),
                            expected: expected_value(&command, now_ms),
                        },
                    );
                }
            }
        }

        if let Some(alert) = alert_to_send {
            self.send_alert(&alert, self.domains.is_empty()).await;
        }

        if let Some(outcome) = early_outcome {
            return self.finish(ExecutionRecord::new(
                &command,
                outcome,
                now_ms,
                Some(request),
                None,
                None,
            ));
        }

        let generation = {
            let state = lock_mutex(&self.state);
            state.in_flight.get(&key).map(|entry| entry.generation)
        };
        let dispatch = self.dispatch(request.clone()).await;
        match dispatch {
            DispatchResult::Success { transport } => {
                let warning = self.charge_quota(cost);
                if let Some(alert) = warning {
                    self.send_alert(&alert, self.domains.is_empty()).await;
                }
                self.finish(ExecutionRecord::new(
                    &command,
                    Outcome::Ok,
                    now_ms,
                    Some(request),
                    Some(transport),
                    None,
                ))
            }
            DispatchResult::Failure {
                outcome,
                transport,
                error,
                retain,
            } => {
                if retain {
                    // Ambiguous timeout: the frame may have reached ViCare,
                    // so the quota is charged.
                    let warning = self.charge_quota(cost);
                    if let Some(alert) = warning {
                        self.send_alert(&alert, self.domains.is_empty()).await;
                    }
                } else {
                    // Deterministic local failure (HTTP 500, disconnected
                    // without REST fallback, QueueFull): the write never
                    // reached the boiler. Release the in-flight slot
                    // immediately and charge nothing.
                    let mut state = lock_mutex(&self.state);
                    if let Some(generation) = generation {
                        if state
                            .in_flight
                            .get(&key)
                            .is_some_and(|entry| entry.generation == generation)
                        {
                            state.in_flight.remove(&key);
                        }
                    }
                }
                self.finish(ExecutionRecord::new(
                    &command,
                    outcome,
                    now_ms,
                    Some(request),
                    transport,
                    Some(error),
                ))
            }
        }
    }

    /// Charge the in-memory ViCare quota for a dispatch that may have
    /// reached the boiler (`Outcome::Ok` or ambiguous `Outcome::Timeout`).
    /// Returns the threshold-crossing warning alert, if any. Deterministic
    /// local errors never call this, so a transient HA outage cannot trip
    /// the 200/day ViCare circuit breaker.
    fn charge_quota(&self, cost: u32) -> Option<Alert> {
        if cost == 0 {
            return None;
        }
        let mut state = lock_mutex(&self.state);
        let previous = state.quota.used;
        state.quota.used = state.quota.used.saturating_add(cost);
        if previous < QUOTA_WARNING_THRESHOLD
            && state.quota.used >= QUOTA_WARNING_THRESHOLD
            && !state.quota.warning_sent
        {
            state.quota.warning_sent = true;
            Some(quota_warning_alert(state.quota.used))
        } else {
            None
        }
    }

    /// Observe an HA value and clear matching in-flight writes only when the
    /// observed value has converged to the requested value.
    ///
    /// The generic value accepts strings, numbers, and booleans while keeping
    /// the call site independent of a particular HA decoder representation.
    pub fn observe(&self, entity: impl AsRef<str>, value: impl ToString, now_ms: i64) -> bool {
        let entity = entity.as_ref();
        let value = value.to_string();
        let mut state = lock_mutex(&self.state);
        state.last_now_ms = now_ms;
        prune_in_flight(&mut state, now_ms, self.ttl_ms);
        let converged: Vec<String> = state
            .in_flight
            .iter()
            .filter(|(_, entry)| {
                entry
                    .entity_aliases
                    .iter()
                    .any(|candidate| candidate == entity)
                    && entry.expected.matches(&value)
            })
            .map(|(key, _)| key.clone())
            .collect();
        for key in &converged {
            state.in_flight.remove(key);
        }
        !converged.is_empty()
    }

    pub fn in_flight_len(&self) -> usize {
        let mut state = lock_mutex(&self.state);
        let now_ms = state.last_now_ms;
        prune_in_flight(&mut state, now_ms, self.ttl_ms);
        state.in_flight.len()
    }

    /// Reconcile the in-memory quota with the durable Paris-date ledger.
    /// The maximum preserves commands already executed but not yet logged by
    /// the runtime, while a restarted executor inherits the persisted sum.
    pub fn sync_quota_from_ledger(&self, paris_date: &str, persisted_used: u32) {
        self.sync_quota_inner(paris_date, persisted_used, None);
    }

    /// Reconcile the ledger and stamp the evaluation time used by `quota()`.
    pub fn sync_quota_from_ledger_at(&self, paris_date: &str, persisted_used: u32, now_ms: i64) {
        self.sync_quota_inner(paris_date, persisted_used, Some(now_ms));
    }

    fn sync_quota_inner(&self, paris_date: &str, persisted_used: u32, now_ms: Option<i64>) {
        let mut state = lock_mutex(&self.state);
        if let Some(now_ms) = now_ms {
            state.last_now_ms = now_ms;
        }
        state.quota.reset_for(paris_date);
        state.quota.used = state.quota.used.max(persisted_used);
        if state.quota.used >= QUOTA_WARNING_THRESHOLD {
            state.quota.warning_sent = true;
        }
    }

    /// Pure read of the billable ViCare writes recorded for `paris_date`.
    /// Never mutates `state.quota` and never depends on `last_now_ms`, so it
    /// is safe to call before the first observation or command.
    pub fn quota_for_date(&self, paris_date: &str) -> u32 {
        let state = lock_mutex(&self.state);
        if state.quota.date == paris_date {
            state.quota.used
        } else {
            0
        }
    }

    /// Number of billable ViCare writes recorded for the current Paris date.
    pub fn quota(&self) -> u32 {
        let mut state = lock_mutex(&self.state);
        if state.last_now_ms == 0 {
            // No clock sample yet; never reset against the epoch date, which
            // would wipe a quota synced from the durable ledger.
            return state.quota.used;
        }
        let now_ms = state.last_now_ms;
        state.quota.reset_for(&paris_date(now_ms));
        state.quota.used
    }

    pub fn quota_remaining(&self) -> u32 {
        self.max_quota.saturating_sub(self.quota())
    }

    pub fn action_log(&self) -> Vec<ExecutionRecord> {
        lock_mutex(&self.action_log).iter().cloned().collect()
    }

    pub fn records(&self) -> Vec<ExecutionRecord> {
        self.action_log()
    }

    pub fn action_log_len(&self) -> usize {
        lock_mutex(&self.action_log).len()
    }

    pub fn last_action(&self) -> Option<ExecutionRecord> {
        lock_mutex(&self.action_log).back().cloned()
    }

    fn finish(&self, record: ExecutionRecord) -> ExecutionRecord {
        let mut log = lock_mutex(&self.action_log);
        if log.len() >= MAX_ACTION_LOG_LEN {
            log.pop_front();
        }
        log.push_back(record.clone());
        record
    }

    async fn send_alert(&self, alert: &Alert, shadow: bool) {
        let notifier = self.notifier.clone();
        if let Some(notifier) = notifier {
            if let Err(error) = notifier.send(alert, shadow).await {
                tracing::warn!(%error, alert.key = %alert.key, "notification delivery failed");
            }
        }
    }

    async fn dispatch(&self, request: ServiceRequest) -> DispatchResult {
        let ws_result = self.ws.call_service(request.clone()).await;
        match ws_result {
            Ok(()) => DispatchResult::Success {
                transport: "ws".to_owned(),
            },
            Err(error) => {
                if matches!(&error, TransportError::Timeout(_)) {
                    return DispatchResult::Failure {
                        outcome: Outcome::Timeout,
                        transport: Some("ws".to_owned()),
                        error: error.to_string(),
                        retain: true,
                    };
                }
                if matches!(&error, TransportError::QueueFull(_)) {
                    // The frame never left the process: no REST fallback (the
                    // socket itself may be healthy), no ViCare quota charge,
                    // and no 105 s in-flight hold for a write that never
                    // happened.
                    return DispatchResult::Failure {
                        outcome: Outcome::Error,
                        transport: Some("ws".to_owned()),
                        error: error.to_string(),
                        retain: false,
                    };
                }

                // The connection state, not merely the error variant, is the
                // authority for fallback. In particular, Connected + Network
                // must never silently switch transports.
                if self.ws.connection_state().can_use_rest_fallback() {
                    if let Some(rest) = &self.rest {
                        return match rest.call_service(request).await {
                            Ok(()) => DispatchResult::Success {
                                transport: "rest".to_owned(),
                            },
                            Err(rest_error) => {
                                let timeout = matches!(&rest_error, TransportError::Timeout(_));
                                DispatchResult::Failure {
                                    outcome: if timeout {
                                        Outcome::Timeout
                                    } else {
                                        Outcome::Error
                                    },
                                    transport: Some("rest".to_owned()),
                                    error: rest_error.to_string(),
                                    retain: timeout,
                                }
                            }
                        };
                    }
                }

                DispatchResult::Failure {
                    outcome: Outcome::Error,
                    transport: Some("ws".to_owned()),
                    error: error.to_string(),
                    retain: false,
                }
            }
        }
    }

    /// Map every domain action to exactly one HA service request.
    pub fn request_for(&self, command: &Command, now_ms: i64) -> Result<ServiceRequest, String> {
        match &command.action {
            CommandAction::SetVicareMode(mode) => Ok(ServiceRequest::new(
                "vicare",
                "set_vicare_mode",
                VICARE_MODE_ENTITY,
                json!({ "vicare_mode": mode.as_str() }),
            )),
            CommandAction::SetVicareHeatingTarget(value) => self.vicare_target_request(*value),
            CommandAction::SetDhwTarget(value) => {
                if self.target_mode()? == TargetMode::Entity {
                    Ok(ServiceRequest::new(
                        "water_heater",
                        "set_temperature",
                        DHW_WATER_HEATER_ENTITY,
                        json!({ "temperature": finite_number(*value)? }),
                    ))
                } else {
                    Ok(ServiceRequest::new(
                        "number",
                        "set_value",
                        DHW_TARGET_ENTITY,
                        json!({ "value": finite_number(*value)? }),
                    ))
                }
            }
            CommandAction::SetCurveShift(value) => Ok(ServiceRequest::new(
                "number",
                "set_value",
                CURVE_SHIFT_ENTITY,
                json!({ "value": finite_number(*value)? }),
            )),
            CommandAction::SetCurveSlope(value) => Ok(ServiceRequest::new(
                "number",
                "set_value",
                CURVE_SLOPE_ENTITY,
                json!({ "value": finite_number(*value)? }),
            )),
            CommandAction::SetTrvTarget(value) => Ok(ServiceRequest::new(
                "climate",
                "set_temperature",
                TRV_ENTITY,
                json!({ "temperature": finite_number(*value)? }),
            )),
            CommandAction::SetTrvHvacHeat => Ok(ServiceRequest::new(
                "climate",
                "set_hvac_mode",
                TRV_ENTITY,
                json!({ "hvac_mode": "heat" }),
            )),
            CommandAction::SetWindowDetectionOff => Ok(ServiceRequest::new(
                "switch",
                "turn_off",
                TRV_WINDOW_DETECTION_ENTITY,
                json!({}),
            )),
            CommandAction::SetExternalTemperature(value) => Ok(ServiceRequest::new(
                "number",
                "set_value",
                TRV_EXTERNAL_TEMPERATURE_ENTITY,
                json!({ "value": value }),
            )),
            CommandAction::SetTrvSensor(sensor) => Ok(ServiceRequest::new(
                "select",
                "select_option",
                TRV_SENSOR_ENTITY,
                json!({ "option": sensor.as_str() }),
            )),
            CommandAction::SetHelper { entity_id, value } => helper_request(entity_id, value),
            CommandAction::StartTimer {
                entity_id,
                duration_s,
            } => Ok(ServiceRequest::new(
                "timer",
                "start",
                entity_id.clone(),
                json!({ "duration": duration_s }),
            )),
            CommandAction::CancelTimer { entity_id } => Ok(ServiceRequest::new(
                "timer",
                "cancel",
                entity_id.clone(),
                json!({}),
            )),
            CommandAction::Heartbeat => Ok(ServiceRequest::new(
                "input_datetime",
                "set_datetime",
                HEARTBEAT_ENTITY,
                json!({ "timestamp": now_ms.div_euclid(1_000) }),
            )),
        }
    }

    fn vicare_target_request(&self, value: f64) -> Result<ServiceRequest, String> {
        let mode = self.target_mode()?;
        let (default_domain, default_service, default_entity, data_key) = match mode {
            TargetMode::Number => ("number", "set_value", VICARE_TARGET_ENTITY, "value"),
            TargetMode::Entity => (
                "climate",
                "set_temperature",
                VICARE_CLIMATE_ENTITY,
                "temperature",
            ),
        };
        let (domain, service) =
            split_configured_service(&self.vicare_target_service, default_domain, default_service)?;
        let entity = match &self.vicare_target_entity {
            Some(entity) => entity.clone(),
            None => default_entity.to_owned(),
        };
        let data = match data_key {
            "temperature" => json!({ "temperature": finite_number(value)? }),
            _ => json!({ "value": finite_number(value)? }),
        };
        Ok(ServiceRequest::new(domain, service, entity, data))
    }

    fn target_mode(&self) -> Result<TargetMode, String> {
        match self.vicare_target_service.trim() {
            "number" | "number.set_value" => Ok(TargetMode::Number),
            "entity" | "climate" | "climate.set_temperature" => Ok(TargetMode::Entity),
            other if other.starts_with("number.") => Ok(TargetMode::Number),
            other if other.starts_with("climate.") => Ok(TargetMode::Entity),
            other => Err(format!(
                "unsupported ViCare target service `{other}`; expected number or entity"
            )),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TargetMode {
    Number,
    Entity,
}

#[derive(Debug)]
enum DispatchResult {
    Success {
        transport: String,
    },
    Failure {
        outcome: Outcome,
        transport: Option<String>,
        error: String,
        retain: bool,
    },
}

impl ExecutionRecord {
    fn new(
        command: &Command,
        outcome: Outcome,
        now_ms: i64,
        request: Option<ServiceRequest>,
        transport: Option<String>,
        error: Option<String>,
    ) -> Self {
        let vicare_cost = if request.is_some() && matches!(outcome, Outcome::Ok | Outcome::Timeout)
        {
            // Only a confirmed write or an ambiguous timeout may have
            // consumed ViCare quota. Deterministic local errors (HTTP 500,
            // disconnected without REST, QueueFull) record zero so transient
            // HA outages cannot trip the daily circuit breaker.
            command.vicare_cost()
        } else {
            0
        };
        Self {
            ts_ms: now_ms,
            domain: command.domain,
            action: action_name(&command.action).to_owned(),
            reason: command.reason.clone(),
            frost_bypass: command.frost_bypass,
            outcome,
            vicare_cost,
            command: command.clone(),
            request,
            transport,
            error,
        }
    }
}

fn normalize_ttl(ttl: Duration) -> Duration {
    if ttl.is_zero() {
        return Duration::from_secs(DEFAULT_IN_FLIGHT_TTL_S);
    }
    let seconds = ttl
        .as_secs()
        .clamp(IN_FLIGHT_TTL_MIN_S, IN_FLIGHT_TTL_MAX_S);
    Duration::from_secs(seconds)
}

fn duration_ms(duration: Duration) -> i64 {
    let millis = duration.as_millis();
    if millis > i64::MAX as u128 {
        i64::MAX
    } else {
        millis as i64
    }
}

fn reading_true(reading: &SensorReading<bool>) -> bool {
    matches!(reading, SensorReading::Valid(true))
}

fn prune_in_flight(state: &mut ExecutorState, now_ms: i64, ttl_ms: i64) {
    let expired: Vec<String> = state
        .in_flight
        .iter()
        .filter(|(_, entry)| now_ms >= entry.started_ms.saturating_add(ttl_ms))
        .map(|(key, _)| key.clone())
        .collect();
    for key in expired {
        state.in_flight.remove(&key);
    }
}

fn quota_critical_due(quota: &QuotaState, now_ms: i64) -> bool {
    match quota.last_critical_ms {
        None => true,
        Some(last) => now_ms >= last && now_ms.saturating_sub(last) >= QUOTA_CRITICAL_INTERVAL_MS,
    }
}

fn quota_warning_alert(used: u32) -> Alert {
    Alert::new(
        "vicare_daily_quota_warning",
        Severity::Warning,
        "ViCare daily quota warning",
        format!("ViCare write quota reached {used} requests for the current Europe/Paris date"),
    )
}

fn quota_critical_alert(used: u32, max_quota: u32) -> Alert {
    Alert::new(
        "vicare_daily_quota_exhausted",
        Severity::Critical,
        "ViCare daily quota exhausted",
        format!("ViCare write skipped: {used} requests recorded, daily hard cap is {max_quota}"),
    )
}

fn request_key(request: &ServiceRequest) -> String {
    let data = match serde_json::to_string(&request.data) {
        Ok(data) => data,
        Err(_) => format!("{:?}", request.data),
    };
    format!(
        "{}\u{1f}{}\u{1f}{}\u{1f}{}",
        request.domain, request.service, request.entity_id, data
    )
}

fn observation_aliases(command: &Command, request: &ServiceRequest) -> Vec<String> {
    let mut aliases = vec![request.entity_id.clone()];
    match &command.action {
        CommandAction::SetVicareHeatingTarget(_) => {
            // Only the entity actually decoded into `snapshot.vicare_temperature`
            // (decoder.rs: `climate...heating.attributes.temperature`) may release
            // `in_flight`: an earlier `state_changed` echo on the written number
            // entity cleared it while the climate attribute still lagged, causing
            // a duplicate write on the next evaluation (17/17 pairs in prod).
            return vec![VICARE_CLIMATE_ENTITY.to_owned()];
        }
        CommandAction::SetDhwTarget(_) => {
            // Same single-entity rule: the decoder reads `snapshot.dhw_target`
            // from `number...dhw_temperature` only, so the water-heater echo
            // must not release `in_flight` either.
            return vec![DHW_TARGET_ENTITY.to_owned()];
        }
        CommandAction::SetVicareMode(_) => {
            aliases.push(VICARE_MODE_ENTITY.to_owned());
            aliases.push(VICARE_CLIMATE_ENTITY.to_owned());
        }
        CommandAction::SetTrvTarget(_) | CommandAction::SetTrvHvacHeat => {
            aliases.push(TRV_ENTITY.to_owned());
        }
        CommandAction::SetWindowDetectionOff => {
            aliases.push(TRV_WINDOW_DETECTION_ENTITY.to_owned());
        }
        CommandAction::SetExternalTemperature(_) => {
            aliases.push(TRV_EXTERNAL_TEMPERATURE_ENTITY.to_owned());
        }
        CommandAction::SetTrvSensor(_) => {
            aliases.push(TRV_SENSOR_ENTITY.to_owned());
        }
        CommandAction::Heartbeat => {
            aliases.push(HEARTBEAT_ENTITY.to_owned());
        }
        CommandAction::SetCurveShift(_)
        | CommandAction::SetCurveSlope(_)
        | CommandAction::SetHelper { .. }
        | CommandAction::StartTimer { .. }
        | CommandAction::CancelTimer { .. } => {}
    }
    aliases.sort();
    aliases.dedup();
    aliases
}

fn expected_value(command: &Command, now_ms: i64) -> ExpectedValue {
    match &command.action {
        CommandAction::SetVicareMode(mode) => {
            let mut values = vec![mode.as_str().to_owned()];
            match mode {
                VicareMode::ForcedNormal => {
                    values.extend(["heat".to_owned(), "normal".to_owned()]);
                }
                VicareMode::DhwAndHeating => values.push("heat".to_owned()),
                VicareMode::ForcedReduced => {
                    values.extend(["reduced".to_owned(), "off".to_owned()]);
                }
                VicareMode::Standby => values.push("off".to_owned()),
                VicareMode::Dhw => {}
            }
            ExpectedValue::texts(values)
        }
        CommandAction::SetVicareHeatingTarget(value)
        | CommandAction::SetDhwTarget(value)
        | CommandAction::SetCurveShift(value)
        | CommandAction::SetCurveSlope(value)
        | CommandAction::SetTrvTarget(value) => ExpectedValue::numeric(*value),
        CommandAction::SetTrvHvacHeat => ExpectedValue::text("heat"),
        CommandAction::SetWindowDetectionOff => {
            ExpectedValue::texts(["off", "false", "0", "inactive"])
        }
        CommandAction::SetExternalTemperature(value) => ExpectedValue::numeric(*value as f64),
        CommandAction::SetTrvSensor(sensor) => ExpectedValue::text(sensor.as_str()),
        CommandAction::SetHelper { value, .. } => match value {
            HelperValue::Bool(value) => ExpectedValue::texts(if *value {
                vec!["true", "on", "1", "open"]
            } else {
                vec!["false", "off", "0", "closed"]
            }),
            HelperValue::Number(value) => ExpectedValue::numeric(*value),
            HelperValue::Timestamp(value) => ExpectedValue::timestamp(*value),
            HelperValue::Text(value) => ExpectedValue::text(value.clone()),
        },
        CommandAction::StartTimer { .. } => {
            ExpectedValue::texts(["active", "running", "on", "true"])
        }
        CommandAction::CancelTimer { .. } => {
            ExpectedValue::texts(["idle", "inactive", "off", "false"])
        }
        CommandAction::Heartbeat => ExpectedValue::timestamp(now_ms),
    }
}

fn finite_number(value: f64) -> Result<Value, String> {
    serde_json::Number::from_f64(value)
        .map(Value::Number)
        .ok_or_else(|| format!("non-finite numeric command value `{value}` is not allowed"))
}

fn format_timestamp(value: i64) -> Result<String, String> {
    DateTime::<Utc>::from_timestamp_millis(value)
        .map(|datetime| datetime.to_rfc3339_opts(SecondsFormat::Millis, true))
        .ok_or_else(|| format!("timestamp {value} is outside the representable range"))
}

fn split_configured_service(
    configured: &str,
    default_domain: &str,
    default_service: &str,
) -> Result<(String, String), String> {
    let configured = configured.trim();
    if configured == "number" || configured == "entity" || configured == "climate" {
        return Ok((default_domain.to_owned(), default_service.to_owned()));
    }
    let (domain, service) = configured
        .split_once('.')
        .ok_or_else(|| format!("invalid HA service `{configured}`; expected domain.service"))?;
    if domain.is_empty() || service.is_empty() {
        return Err(format!("invalid HA service `{configured}`"));
    }
    Ok((domain.to_owned(), service.to_owned()))
}

fn helper_request(entity_id: &str, value: &HelperValue) -> Result<ServiceRequest, String> {
    match value {
        HelperValue::Bool(value) => {
            let (domain, service) = if entity_id.starts_with("switch.") {
                ("switch", if *value { "turn_on" } else { "turn_off" })
            } else {
                ("input_boolean", if *value { "turn_on" } else { "turn_off" })
            };
            Ok(ServiceRequest::new(domain, service, entity_id, json!({})))
        }
        HelperValue::Number(value) => {
            let domain = if entity_id.starts_with("number.") {
                "number"
            } else {
                "input_number"
            };
            Ok(ServiceRequest::new(
                domain,
                "set_value",
                entity_id,
                json!({ "value": finite_number(*value)? }),
            ))
        }
        HelperValue::Timestamp(value) => Ok(ServiceRequest::new(
            "input_datetime",
            "set_datetime",
            entity_id,
            json!({ "timestamp": value.div_euclid(1_000) }),
        )),
        HelperValue::Text(value) => Ok(ServiceRequest::new(
            "input_text",
            "set_value",
            entity_id,
            json!({ "value": value }),
        )),
    }
}

/// Stable action names for action-log persistence.
pub fn action_name(action: &CommandAction) -> &'static str {
    match action {
        CommandAction::SetVicareMode(_) => "set_vicare_mode",
        CommandAction::SetVicareHeatingTarget(_) => "set_vicare_heating_target",
        CommandAction::SetDhwTarget(_) => "set_dhw_target",
        CommandAction::SetCurveShift(_) => "set_curve_shift",
        CommandAction::SetCurveSlope(_) => "set_curve_slope",
        CommandAction::SetTrvTarget(_) => "set_trv_target",
        CommandAction::SetTrvHvacHeat => "set_trv_hvac_heat",
        CommandAction::SetWindowDetectionOff => "set_window_detection_off",
        CommandAction::SetExternalTemperature(_) => "set_external_temperature",
        CommandAction::SetTrvSensor(_) => "set_trv_sensor",
        CommandAction::SetHelper { .. } => "set_helper",
        CommandAction::StartTimer { .. } => "start_timer",
        CommandAction::CancelTimer { .. } => "cancel_timer",
        CommandAction::Heartbeat => "heartbeat",
    }
}

/// A recording `CommandTransport` with scriptable failures for offline tests.
/// Calls are recorded before the scripted result is returned.
#[derive(Debug)]
pub struct FakeTransport {
    pub calls: Mutex<Vec<ServiceRequest>>,
    pub errors: Mutex<VecDeque<TransportError>>,
    scripted: Mutex<VecDeque<Result<(), TransportError>>>,
    state: Mutex<ConnectionState>,
}

impl Default for FakeTransport {
    fn default() -> Self {
        Self::with_state(ConnectionState::Connected)
    }
}

impl FakeTransport {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_state(state: ConnectionState) -> Self {
        Self {
            calls: Mutex::new(Vec::new()),
            errors: Mutex::new(VecDeque::new()),
            scripted: Mutex::new(VecDeque::new()),
            state: Mutex::new(state),
        }
    }

    pub fn set_state(&self, state: ConnectionState) {
        *lock_mutex(&self.state) = state;
    }

    pub fn state(&self) -> ConnectionState {
        *lock_mutex(&self.state)
    }

    pub fn push_error(&self, error: TransportError) {
        lock_mutex(&self.errors).push_back(error);
    }

    pub fn script_error(&self, error: TransportError) {
        self.push_error(error);
    }

    pub fn fail_next(&self, error: TransportError) {
        self.push_error(error);
    }

    pub fn push_result(&self, result: Result<(), TransportError>) {
        lock_mutex(&self.scripted).push_back(result);
    }

    pub fn calls(&self) -> Vec<ServiceRequest> {
        lock_mutex(&self.calls).clone()
    }

    pub fn take_calls(&self) -> Vec<ServiceRequest> {
        std::mem::take(&mut *lock_mutex(&self.calls))
    }

    pub fn call_count(&self) -> usize {
        lock_mutex(&self.calls).len()
    }
}

#[async_trait]
impl CommandTransport for FakeTransport {
    async fn call_service(&self, request: ServiceRequest) -> Result<(), TransportError> {
        lock_mutex(&self.calls).push(request);
        let scripted = lock_mutex(&self.scripted).pop_front();
        if let Some(result) = scripted {
            return result;
        }
        match lock_mutex(&self.errors).pop_front() {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    fn connection_state(&self) -> ConnectionState {
        self.state()
    }
}

fn lock_mutex<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    match mutex.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::model::WorldSnapshot;
    use crate::domain::types::{
        Command, CommandAction, ControlDomain, HelperValue, SensorReading, Severity, VicareMode,
    };
    use crate::notify::RecordingNotifier;
    use std::collections::BTreeSet;
    use std::sync::Arc;
    use std::time::Duration;

    // Midday in Paris, so the one-hour quota assertion stays on one date.
    const NOW: i64 = 1_700_000_000_000 - 12 * 3_600_000;

    fn snapshot() -> WorldSnapshot {
        let mut snapshot = WorldSnapshot::default();
        snapshot.degraded_mode = SensorReading::Valid(false);
        snapshot.watchdog_active = SensorReading::Valid(false);
        snapshot.bedroom_temperature = SensorReading::Valid(20.0);
        snapshot.salon_temperature = SensorReading::Valid(20.0);
        snapshot
    }

    fn command(action: CommandAction) -> Command {
        Command::new(ControlDomain::Heating, action, "deterministic test")
    }

    fn target(value: f64) -> Command {
        command(CommandAction::SetVicareHeatingTarget(value))
    }

    fn all_domains() -> BTreeSet<ControlDomain> {
        BTreeSet::from(ControlDomain::ALL)
    }

    fn make_executor(
        domains: BTreeSet<ControlDomain>,
        quota: u32,
        ttl_s: u64,
        ws: &Arc<FakeTransport>,
        rest: Option<&Arc<FakeTransport>>,
    ) -> Executor {
        let ws_transport: Arc<dyn CommandTransport> = ws.clone();
        let rest_transport: Option<Arc<dyn CommandTransport>> =
            rest.map(|transport| transport.clone() as Arc<dyn CommandTransport>);
        Executor::new(
            domains,
            Duration::from_secs(ttl_s),
            quota,
            ws_transport,
            rest_transport,
        )
    }

    #[tokio::test]
    async fn disabled_domain_is_shadow_noop_with_no_side_effects() {
        let ws = Arc::new(FakeTransport::new());
        let rest = Arc::new(FakeTransport::new());
        let executor = make_executor(BTreeSet::new(), 200, 105, &ws, Some(&rest));

        let outcome = executor.execute(target(21.0), &snapshot(), NOW).await;
        assert_eq!(outcome, Outcome::ShadowNoop);
        assert_eq!(outcome.as_str(), "shadow_noop");
        assert_eq!(ws.call_count(), 0);
        assert_eq!(rest.call_count(), 0);
        assert_eq!(executor.in_flight_len(), 0);
        assert_eq!(executor.quota(), 0);
        assert_eq!(executor.action_log().len(), 1);
    }

    #[tokio::test]
    async fn action_cost_and_durable_quota_sync_are_explicit() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let record = executor
            .execute_record(target(21.0), &snapshot(), NOW)
            .await;
        assert_eq!(record.outcome, Outcome::Ok);
        assert_eq!(record.vicare_cost, 1);

        let date = crate::clock::paris_date(NOW);
        executor.sync_quota_from_ledger(&date, 41);
        assert_eq!(executor.quota(), 41);
        executor.sync_quota_from_ledger(&date, 2);
        assert_eq!(executor.quota(), 41, "unlogged newer work is not lost");

        let shadow = make_executor(BTreeSet::new(), 200, 105, &ws, None);
        let skipped = shadow.execute_record(target(21.0), &snapshot(), NOW).await;
        assert_eq!(skipped.outcome, Outcome::ShadowNoop);
        assert_eq!(skipped.vicare_cost, 0);
    }

    #[tokio::test]
    async fn lot3_timed_quota_sync_prevents_a_stale_date_reset() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let date = crate::clock::paris_date(NOW);
        executor.sync_quota_from_ledger_at(&date, 41, NOW);
        assert_eq!(executor.quota(), 41);

        let next = crate::clock::next_paris_midnight_ms(NOW).unwrap() + 1_000;
        let next_date = crate::clock::paris_date(next);
        assert_ne!(date, next_date);
        executor.sync_quota_from_ledger_at(&next_date, 7, next);

        assert_eq!(executor.quota(), 7);
    }

    #[tokio::test]
    async fn degraded_mode_suspends_every_command_before_any_write() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let mut degraded = snapshot();
        degraded.degraded_mode = SensorReading::Valid(true);
        let actions = vec![
            CommandAction::SetVicareMode(VicareMode::ForcedNormal),
            CommandAction::SetVicareHeatingTarget(21.0),
            CommandAction::SetDhwTarget(50.0),
            CommandAction::SetCurveShift(4.0),
            CommandAction::SetCurveSlope(1.2),
            CommandAction::SetTrvTarget(19.0),
            CommandAction::SetTrvHvacHeat,
            CommandAction::SetWindowDetectionOff,
            CommandAction::SetExternalTemperature(18),
            CommandAction::SetTrvSensor(crate::domain::types::TrvSensor::External),
            CommandAction::SetHelper {
                entity_id: "input_boolean.securite_vanne_chambre_bloquee".to_owned(),
                value: HelperValue::Bool(true),
            },
            CommandAction::StartTimer {
                entity_id: "timer.hot_water_boost".to_owned(),
                duration_s: 3600,
            },
            CommandAction::CancelTimer {
                entity_id: "timer.hot_water_boost".to_owned(),
            },
            CommandAction::Heartbeat,
        ];

        for action in actions {
            let outcome = executor.execute(command(action), &degraded, NOW).await;
            assert_eq!(outcome, Outcome::SuspendedWatchdog);
            assert_eq!(outcome.as_str(), "suspended_watchdog");
        }
        assert_eq!(ws.call_count(), 0);
        assert_eq!(executor.in_flight_len(), 0);
        assert_eq!(executor.quota(), 0);
    }

    #[tokio::test]
    async fn watchdog_arm_switch_alone_does_not_suspend_writes() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let mut armed = snapshot();
        armed.watchdog_active = SensorReading::Valid(true);
        armed.degraded_mode = SensorReading::Valid(false);

        assert_eq!(
            executor.execute(target(21.0), &armed, NOW).await,
            Outcome::Ok
        );
        assert_eq!(ws.call_count(), 1);
        assert_eq!(executor.in_flight_len(), 1);
    }

    #[tokio::test]
    async fn four_identical_events_over_45_seconds_produce_one_write() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let command = target(21.0);

        for offset_s in [0, 15, 30, 45] {
            let outcome = executor
                .execute(command.clone(), &snapshot(), NOW + offset_s * 1000)
                .await;
            if offset_s == 0 {
                assert_eq!(outcome, Outcome::Ok);
            } else {
                assert_eq!(outcome, Outcome::InFlightSkipped);
            }
        }
        assert_eq!(ws.call_count(), 1);
        assert_eq!(executor.quota(), 1);
        assert_eq!(executor.in_flight_len(), 1);
    }

    #[tokio::test]
    async fn observation_clears_only_converged_in_flight_writes() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        assert_eq!(
            executor.execute(target(21.0), &snapshot(), NOW).await,
            Outcome::Ok
        );

        // The written number entity is NOT a confirmation alias anymore: its
        // early echo must keep `in_flight` armed (it is not the entity the
        // decoder reads back into `snapshot.vicare_temperature`).
        assert!(!executor.observe(VICARE_TARGET_ENTITY, "20.9", NOW + 1000));
        assert!(!executor.observe(VICARE_TARGET_ENTITY, 21.0, NOW + 1500));
        assert_eq!(executor.in_flight_len(), 1);
        // Only the climate entity releases `in_flight`, and only once converged.
        assert!(!executor.observe(VICARE_CLIMATE_ENTITY, "20.9", NOW + 1750));
        assert_eq!(executor.in_flight_len(), 1);
        assert!(executor.observe(VICARE_CLIMATE_ENTITY, 21.0, NOW + 2000));
        assert_eq!(executor.in_flight_len(), 0);

        assert_eq!(
            executor
                .execute(target(21.0), &snapshot(), NOW + 3000)
                .await,
            Outcome::Ok
        );
        assert_eq!(ws.call_count(), 2);
    }

    #[tokio::test]
    async fn dhw_observation_clears_only_on_the_decoded_number_entity() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        assert_eq!(
            executor
                .execute(command(CommandAction::SetDhwTarget(52.0)), &snapshot(), NOW)
                .await,
            Outcome::Ok
        );

        // The water-heater entity is NOT a confirmation alias: its echo must
        // keep `in_flight` armed (the decoder reads `snapshot.dhw_target` from
        // the number entity only).
        assert!(!executor.observe(DHW_WATER_HEATER_ENTITY, 52.0, NOW + 1000));
        assert_eq!(executor.in_flight_len(), 1);
        // The decoded number entity releases `in_flight` only once converged.
        assert!(!executor.observe(DHW_TARGET_ENTITY, "51.5", NOW + 1500));
        assert_eq!(executor.in_flight_len(), 1);
        assert!(executor.observe(DHW_TARGET_ENTITY, 52.0, NOW + 2000));
        assert_eq!(executor.in_flight_len(), 0);
    }

    #[tokio::test]
    async fn timeout_never_falls_back_to_rest_and_retains_in_flight() {
        let ws = Arc::new(FakeTransport::with_state(ConnectionState::Disconnected));
        ws.push_error(TransportError::Timeout("scripted timeout".to_owned()));
        let rest = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, Some(&rest));

        assert_eq!(
            executor.execute(target(21.0), &snapshot(), NOW).await,
            Outcome::Timeout
        );
        assert_eq!(ws.call_count(), 1);
        assert_eq!(rest.call_count(), 0);
        assert_eq!(executor.in_flight_len(), 1);
        assert_eq!(
            executor
                .execute(target(21.0), &snapshot(), NOW + 1000)
                .await,
            Outcome::InFlightSkipped
        );
        assert_eq!(rest.call_count(), 0);
    }

    #[tokio::test]
    async fn rest_fallback_requires_disconnected_or_closed_ws_state() {
        let connected = Arc::new(FakeTransport::with_state(ConnectionState::Connected));
        connected.push_error(TransportError::Network("scripted".to_owned()));
        let connected_rest = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &connected, Some(&connected_rest));
        assert_eq!(
            executor.execute(target(21.0), &snapshot(), NOW).await,
            Outcome::Error
        );
        assert_eq!(connected_rest.call_count(), 0);
        assert_eq!(executor.in_flight_len(), 0);

        let disconnected = Arc::new(FakeTransport::with_state(ConnectionState::Disconnected));
        disconnected.push_error(TransportError::Network("scripted".to_owned()));
        let disconnected_rest = Arc::new(FakeTransport::new());
        let executor = make_executor(
            all_domains(),
            200,
            105,
            &disconnected,
            Some(&disconnected_rest),
        );
        assert_eq!(
            executor.execute(target(22.0), &snapshot(), NOW).await,
            Outcome::Ok
        );
        assert_eq!(disconnected_rest.call_count(), 1);
    }

    #[tokio::test]
    async fn quota_skip_emits_one_critical_alert_per_hour() {
        let ws = Arc::new(FakeTransport::new());
        let recorder = Arc::new(RecordingNotifier::default());
        let executor =
            make_executor(all_domains(), 1, 105, &ws, None).with_notifier(recorder.clone());

        assert_eq!(
            executor.execute(target(20.0), &snapshot(), NOW).await,
            Outcome::Ok
        );
        assert_eq!(
            executor
                .execute(target(21.0), &snapshot(), NOW + 1000)
                .await,
            Outcome::SkippedQuota
        );
        assert_eq!(
            executor
                .execute(target(22.0), &snapshot(), NOW + 2000)
                .await,
            Outcome::SkippedQuota
        );
        assert_eq!(executor.quota(), 1);
        assert_eq!(ws.call_count(), 1);
        let critical = recorder
            .sent()
            .into_iter()
            .filter(|(alert, _)| alert.severity == Severity::Critical)
            .collect::<Vec<_>>();
        assert_eq!(critical.len(), 1);

        assert_eq!(
            executor
                .execute(target(23.0), &snapshot(), NOW + 3_601_000)
                .await,
            Outcome::SkippedQuota
        );
        let critical = recorder
            .sent()
            .into_iter()
            .filter(|(alert, _)| alert.severity == Severity::Critical)
            .collect::<Vec<_>>();
        assert_eq!(critical.len(), 2);
    }

    #[tokio::test]
    async fn quota_warns_at_one_hundred_and_frost_bypass_is_narrow() {
        let ws = Arc::new(FakeTransport::new());
        let recorder = Arc::new(RecordingNotifier::default());
        let executor =
            make_executor(all_domains(), 200, 105, &ws, None).with_notifier(recorder.clone());
        for index in 0..100 {
            let outcome = executor
                .execute(target(20.0 + index as f64 * 0.01), &snapshot(), NOW + index)
                .await;
            assert_eq!(outcome, Outcome::Ok);
        }
        assert_eq!(executor.quota(), 100);
        assert_eq!(
            recorder
                .sent()
                .iter()
                .filter(|(alert, _)| alert.severity == Severity::Warning)
                .count(),
            1
        );

        let capped_ws = Arc::new(FakeTransport::new());
        let capped = make_executor(all_domains(), 1, 105, &capped_ws, None);
        assert_eq!(
            capped.execute(target(20.0), &snapshot(), NOW).await,
            Outcome::Ok
        );
        let mut frost = snapshot();
        frost.bedroom_temperature = SensorReading::Valid(7.9);
        assert_eq!(
            capped
                .execute(target(21.0).with_frost_bypass(), &frost, NOW + 1000)
                .await,
            Outcome::Ok
        );
        assert_eq!(
            capped
                .execute(target(22.0).with_frost_bypass(), &snapshot(), NOW + 2000)
                .await,
            Outcome::SkippedQuota
        );
    }

    #[tokio::test]
    async fn ttl_expiry_allows_a_new_identical_write() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 90, &ws, None);
        assert_eq!(
            executor.execute(target(21.0), &snapshot(), NOW).await,
            Outcome::Ok
        );
        assert_eq!(
            executor
                .execute(target(21.0), &snapshot(), NOW + 89_999)
                .await,
            Outcome::InFlightSkipped
        );
        assert_eq!(
            executor
                .execute(target(21.0), &snapshot(), NOW + 90_000)
                .await,
            Outcome::Ok
        );
        assert_eq!(ws.call_count(), 2);
    }

    #[tokio::test]
    async fn default_target_and_dhw_are_single_number_service_writes() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        assert_eq!(
            executor.execute(target(21.5), &snapshot(), NOW).await,
            Outcome::Ok
        );
        assert_eq!(
            executor
                .execute(
                    command(CommandAction::SetDhwTarget(52.0)),
                    &snapshot(),
                    NOW + 1
                )
                .await,
            Outcome::Ok
        );
        let calls = ws.calls();
        assert_eq!(calls.len(), 2);
        assert_eq!(calls[0].domain, "number");
        assert_eq!(calls[0].service, "set_value");
        assert_eq!(calls[0].entity_id, VICARE_TARGET_ENTITY);
        assert_eq!(calls[0].data, serde_json::json!({"value": 21.5}));
        assert_eq!(calls[1].domain, "number");
        assert_eq!(calls[1].service, "set_value");
        assert_eq!(calls[1].entity_id, DHW_TARGET_ENTITY);
        assert_eq!(calls[1].data, serde_json::json!({"value": 52.0}));
    }

    #[tokio::test]
    async fn entity_mode_uses_one_climate_target_and_one_water_heater_dhw_write() {
        let ws = Arc::new(FakeTransport::new());
        let executor =
            make_executor(all_domains(), 200, 105, &ws, None).with_vicare_target_service("entity");
        assert_eq!(
            executor.execute(target(21.5), &snapshot(), NOW).await,
            Outcome::Ok
        );
        assert_eq!(
            executor
                .execute(
                    command(CommandAction::SetDhwTarget(52.0)),
                    &snapshot(),
                    NOW + 1
                )
                .await,
            Outcome::Ok
        );
        let calls = ws.calls();
        assert_eq!(calls.len(), 2);
        assert_eq!(calls[0].domain, "climate");
        assert_eq!(calls[0].service, "set_temperature");
        assert_eq!(calls[0].entity_id, VICARE_CLIMATE_ENTITY);
        assert_eq!(calls[0].data, serde_json::json!({"temperature": 21.5}));
        assert_eq!(calls[1].domain, "water_heater");
        assert_eq!(calls[1].service, "set_temperature");
        assert_eq!(calls[1].entity_id, DHW_WATER_HEATER_ENTITY);
        assert_eq!(
            DHW_WATER_HEATER_ENTITY,
            "water_heater.vitrocrossal_300_cu3a_domestic_hot_water"
        );
    }

    #[tokio::test]
    async fn vicare_mode_uses_the_locked_service_entity_and_payload() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        assert_eq!(
            executor
                .execute(
                    command(CommandAction::SetVicareMode(VicareMode::DhwAndHeating)),
                    &snapshot(),
                    NOW,
                )
                .await,
            Outcome::Ok
        );
        let calls = ws.calls();
        assert_eq!(calls.len(), 1);
        assert_eq!(calls[0].domain, "vicare");
        assert_eq!(calls[0].service, "set_vicare_mode");
        assert_eq!(calls[0].entity_id, "climate.vitrocrossal_300_cu3a_heating");
        assert_eq!(
            calls[0].data,
            serde_json::json!({"vicare_mode": "dhwAndHeating"})
        );
    }

    #[tokio::test]
    async fn every_action_maps_to_a_service_request() {
        let actions = vec![
            (
                CommandAction::SetVicareMode(VicareMode::ForcedNormal),
                "vicare",
                "set_vicare_mode",
            ),
            (
                CommandAction::SetVicareHeatingTarget(21.0),
                "number",
                "set_value",
            ),
            (CommandAction::SetDhwTarget(50.0), "number", "set_value"),
            (CommandAction::SetCurveShift(4.0), "number", "set_value"),
            (CommandAction::SetCurveSlope(1.2), "number", "set_value"),
            (
                CommandAction::SetTrvTarget(19.0),
                "climate",
                "set_temperature",
            ),
            (CommandAction::SetTrvHvacHeat, "climate", "set_hvac_mode"),
            (CommandAction::SetWindowDetectionOff, "switch", "turn_off"),
            (
                CommandAction::SetExternalTemperature(18),
                "number",
                "set_value",
            ),
            (
                CommandAction::SetTrvSensor(crate::domain::types::TrvSensor::External),
                "select",
                "select_option",
            ),
            (
                CommandAction::SetHelper {
                    entity_id: "input_boolean.securite_vanne_chambre_bloquee".to_owned(),
                    value: HelperValue::Bool(true),
                },
                "input_boolean",
                "turn_on",
            ),
            (
                CommandAction::SetHelper {
                    entity_id: "input_number.gaz_converter_factor_kwh_m3".to_owned(),
                    value: HelperValue::Number(10.5),
                },
                "input_number",
                "set_value",
            ),
            (
                CommandAction::SetHelper {
                    entity_id: "input_datetime.test_timestamp".to_owned(),
                    value: HelperValue::Timestamp(NOW),
                },
                "input_datetime",
                "set_datetime",
            ),
            (
                CommandAction::SetHelper {
                    entity_id: "input_text.test_text".to_owned(),
                    value: HelperValue::Text("hello".to_owned()),
                },
                "input_text",
                "set_value",
            ),
            (
                CommandAction::StartTimer {
                    entity_id: "timer.hot_water_boost".to_owned(),
                    duration_s: 3600,
                },
                "timer",
                "start",
            ),
            (
                CommandAction::CancelTimer {
                    entity_id: "timer.hot_water_boost".to_owned(),
                },
                "timer",
                "cancel",
            ),
            (CommandAction::Heartbeat, "input_datetime", "set_datetime"),
        ];

        for (action, domain, service) in actions {
            let ws = Arc::new(FakeTransport::new());
            let executor = make_executor(all_domains(), 200, 105, &ws, None);
            let outcome = executor.execute(command(action), &snapshot(), NOW).await;
            assert_eq!(
                outcome,
                Outcome::Ok,
                "action did not map: {domain}.{service}"
            );
            let calls = ws.calls();
            assert_eq!(calls.len(), 1);
            assert_eq!(calls[0].domain, domain);
            assert_eq!(calls[0].service, service);
            if domain == "input_boolean" {
                assert_eq!(
                    calls[0].entity_id,
                    "input_boolean.securite_vanne_chambre_bloquee"
                );
            }
        }
    }

    #[tokio::test]
    async fn set_trv_sensor_maps_to_select_option_with_trv_gating_and_zero_cost() {
        use crate::domain::types::TrvSensor;
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let command = Command::new(
            ControlDomain::Trv,
            CommandAction::SetTrvSensor(TrvSensor::External),
            "deterministic test",
        )
        .with_confirmation(crate::domain::types::Confirmation::TrvSensor(
            TrvSensor::External,
        ));
        assert_eq!(command.vicare_cost(), 0);

        let record = executor
            .execute_record(command.clone(), &snapshot(), NOW)
            .await;
        assert_eq!(record.outcome, Outcome::Ok);
        assert_eq!(record.vicare_cost, 0, "a Zigbee select write is free");
        assert_eq!(record.domain, ControlDomain::Trv);
        assert_eq!(record.action, "set_trv_sensor");
        let calls = ws.calls();
        assert_eq!(calls.len(), 1);
        assert_eq!(calls[0].domain, "select");
        assert_eq!(calls[0].service, "select_option");
        assert_eq!(calls[0].entity_id, "select.thermostat1_sensor");
        assert_eq!(calls[0].data, serde_json::json!({ "option": "external" }));

        // In-flight dedup on the identical request, cleared by the observed
        // option converging (case-insensitive).
        assert_eq!(
            executor
                .execute(command.clone(), &snapshot(), NOW + 1000)
                .await,
            Outcome::InFlightSkipped
        );
        assert!(executor.observe(TRV_SENSOR_ENTITY, "External", NOW + 2000));
        assert_eq!(executor.in_flight_len(), 0);

        // Control-domain gating: `trv` off => shadow_noop, zero side effects.
        let trv_off = make_executor(
            BTreeSet::from([ControlDomain::Heating]),
            200,
            105,
            &ws,
            None,
        );
        let gated = trv_off
            .execute(command.clone(), &snapshot(), NOW + 3000)
            .await;
        assert_eq!(gated, Outcome::ShadowNoop);
        assert_eq!(gated.as_str(), "shadow_noop");
        assert_eq!(ws.call_count(), 1, "no write reached the transport");

        // Internal option payload.
        let internal = Command::new(
            ControlDomain::Trv,
            CommandAction::SetTrvSensor(TrvSensor::Internal),
            "deterministic test",
        );
        assert_eq!(
            executor.execute(internal, &snapshot(), NOW + 4000).await,
            Outcome::Ok
        );
        let calls = ws.calls();
        assert_eq!(calls.len(), 2);
        assert_eq!(calls[1].data, serde_json::json!({ "option": "internal" }));
    }

    #[test]
    fn outcome_strings_are_stable() {
        assert_eq!(Outcome::Ok.as_str(), "ok");
        assert_eq!(Outcome::ShadowNoop.as_str(), "shadow_noop");
        assert_eq!(Outcome::InFlightSkipped.as_str(), "in_flight_skipped");
        assert_eq!(Outcome::Error.as_str(), "error");
        assert_eq!(Outcome::Timeout.as_str(), "timeout");
        assert_eq!(Outcome::SkippedQuota.as_str(), "skipped_quota");
        assert_eq!(Outcome::SuspendedWatchdog.as_str(), "suspended_watchdog");
    }

    // --- Lot A regression tests ---

    #[tokio::test]
    async fn lot_a_heartbeat_and_helper_timestamp_use_unix_epoch_seconds() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let expected_s = NOW.div_euclid(1_000);

        assert_eq!(
            executor
                .execute(command(CommandAction::Heartbeat), &snapshot(), NOW)
                .await,
            Outcome::Ok
        );
        assert_eq!(
            executor
                .execute(
                    command(CommandAction::SetHelper {
                        entity_id: "input_datetime.vicare_last_mode_change".to_owned(),
                        value: HelperValue::Timestamp(NOW),
                    }),
                    &snapshot(),
                    NOW + 1,
                )
                .await,
            Outcome::Ok
        );

        let calls = ws.calls();
        assert_eq!(calls.len(), 2);
        for call in &calls {
            assert_eq!(call.domain, "input_datetime");
            assert_eq!(call.service, "set_datetime");
            assert_eq!(
                call.data,
                serde_json::json!({ "timestamp": expected_s }),
                "must send integer Unix epoch seconds, never a `datetime` string"
            );
            assert!(call.data.get("datetime").is_none());
        }
        assert_eq!(calls[0].entity_id, HEARTBEAT_ENTITY);
        assert_eq!(calls[1].entity_id, "input_datetime.vicare_last_mode_change");
    }

    #[test]
    fn lot_a_expected_value_matches_timestamps_at_one_second_granularity() {
        // 2026-01-15 12:00:00 Europe/Paris (winter, UTC+1) = 11:00:00 UTC.
        let winter_ms = Paris
            .from_local_datetime(
                &NaiveDateTime::parse_from_str("2026-01-15 12:00:00", "%Y-%m-%d %H:%M:%S").unwrap(),
            )
            .single()
            .unwrap()
            .timestamp_millis();
        let winter_s = winter_ms.div_euclid(1_000);
        let expected = ExpectedValue::timestamp(winter_ms);

        // Numeric epoch seconds (HA `timestamp` attribute).
        assert!(expected.matches(&winter_s.to_string()));
        // RFC3339 UTC.
        assert!(expected.matches("2026-01-15T11:00:00+00:00"));
        assert!(expected.matches("2026-01-15T11:00:00Z"));
        // Naive Europe/Paris winter (UTC+1), both separators.
        assert!(expected.matches("2026-01-15 12:00:00"));
        assert!(expected.matches("2026-01-15T12:00:00"));
        // Wrong second must not match.
        assert!(!expected.matches(&(winter_s + 1).to_string()));
        assert!(!expected.matches("2026-01-15 12:00:01"));

        // 2026-07-15 12:00:00 Europe/Paris (summer, UTC+2) = 10:00:00 UTC.
        let summer_ms = Paris
            .from_local_datetime(
                &NaiveDateTime::parse_from_str("2026-07-15 12:00:00", "%Y-%m-%d %H:%M:%S").unwrap(),
            )
            .single()
            .unwrap()
            .timestamp_millis();
        let summer_s = summer_ms.div_euclid(1_000);
        let summer_expected = ExpectedValue::timestamp(summer_ms);
        assert!(summer_expected.matches(&summer_s.to_string()));
        assert!(summer_expected.matches("2026-07-15T10:00:00Z"));
        assert!(summer_expected.matches("2026-07-15 12:00:00"));

        // 2026-10-25 02:30:00 Europe/Paris is ambiguous (autumn DST overlap):
        // it occurs at both 00:30 UTC (CEST) and 01:30 UTC (CET).
        let naive_ambiguous =
            NaiveDateTime::parse_from_str("2026-10-25 02:30:00", "%Y-%m-%d %H:%M:%S").unwrap();
        let (first, second) = match Paris.from_local_datetime(&naive_ambiguous) {
            LocalResult::Ambiguous(first, second) => (first, second),
            other => panic!("expected ambiguous local time, got {other:?}"),
        };
        // Either occurrence must match when compared at 1-second granularity.
        let first_expected = ExpectedValue::timestamp(first.timestamp_millis());
        assert!(first_expected.matches("2026-10-25 02:30:00"));
        let second_expected = ExpectedValue::timestamp(second.timestamp_millis());
        assert!(second_expected.matches("2026-10-25 02:30:00"));
        // Numeric epoch seconds for each occurrence also match.
        assert!(first_expected.matches(&first.timestamp().to_string()));
        assert!(second_expected.matches(&second.timestamp().to_string()));
    }

    #[tokio::test]
    async fn lot_a_action_log_stays_bounded_and_last_action_is_newest() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), u32::MAX, 105, &ws, None);
        let total = MAX_ACTION_LOG_LEN + 50;
        for index in 0..total {
            let outcome = executor
                .execute(
                    target(20.0 + index as f64 * 0.001),
                    &snapshot(),
                    NOW + index as i64 * 1_000,
                )
                .await;
            assert_eq!(outcome, Outcome::Ok);
        }
        assert_eq!(executor.action_log_len(), MAX_ACTION_LOG_LEN);
        assert_eq!(executor.action_log().len(), MAX_ACTION_LOG_LEN);
        let last = executor.last_action().expect("log is non-empty");
        let newest_ts = NOW + (total - 1) as i64 * 1_000;
        assert_eq!(
            last.ts_ms, newest_ts,
            "last_action must be the newest record"
        );
        // The oldest records were evicted.
        let oldest_retained = executor.action_log().first().unwrap().ts_ms;
        assert_eq!(oldest_retained, NOW + 50 * 1_000);
    }

    #[tokio::test]
    async fn lot_a_quota_for_date_is_pure_and_quota_never_wipes_to_epoch() {
        let ws = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let date = crate::clock::paris_date(NOW);

        // Sync from the durable ledger before any observe() or command, so
        // last_now_ms is still 0.
        executor.sync_quota_from_ledger(&date, 41);

        // quota_for_date is a pure read: no mutation, no clock dependency.
        assert_eq!(executor.quota_for_date(&date), 41);
        assert_eq!(executor.quota_for_date("1970-01-01"), 0);
        assert_eq!(executor.quota_for_date("2000-01-01"), 0);

        // quota() must NOT reset against paris_date(0) == "1970-01-01" and
        // wipe the synced value when last_now_ms == 0.
        assert_eq!(executor.quota(), 41);
        assert_eq!(
            executor.quota_for_date(&date),
            41,
            "quota() must not mutate"
        );
    }

    // --- Lot B regression tests ---

    #[tokio::test]
    async fn lot_b_queue_full_is_local_error_without_quota_or_in_flight_hold() {
        let ws = Arc::new(FakeTransport::new());
        ws.push_error(TransportError::QueueFull("scripted full queue".to_owned()));
        let rest = Arc::new(FakeTransport::new());
        let executor = make_executor(all_domains(), 200, 105, &ws, Some(&rest));

        let record = executor
            .execute_record(target(21.0), &snapshot(), NOW)
            .await;
        assert_eq!(record.outcome, Outcome::Error);
        assert_eq!(
            record.vicare_cost, 0,
            "a frame that never left the process must not burn ViCare quota"
        );
        assert_eq!(executor.quota(), 0);
        assert_eq!(
            executor.in_flight_len(),
            0,
            "QueueFull must not hold the in-flight slot for 105 s"
        );
        assert_eq!(
            rest.call_count(),
            0,
            "a full queue is not a disconnect: no REST fallback"
        );

        // The identical command can be retried immediately.
        let retry = executor
            .execute_record(target(21.0), &snapshot(), NOW + 1000)
            .await;
        assert_eq!(retry.outcome, Outcome::Ok);
        assert_eq!(retry.vicare_cost, 1);
        assert_eq!(executor.quota(), 1);
    }

    #[tokio::test]
    async fn lot_b_local_error_charges_zero_but_ambiguous_timeout_still_charges() {
        // Deterministic local error: WS disconnected, no REST configured.
        let ws = Arc::new(FakeTransport::with_state(ConnectionState::Disconnected));
        ws.push_error(TransportError::Network("scripted".to_owned()));
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        let record = executor
            .execute_record(target(21.0), &snapshot(), NOW)
            .await;
        assert_eq!(record.outcome, Outcome::Error);
        assert_eq!(record.vicare_cost, 0);
        assert_eq!(
            executor.quota(),
            0,
            "local errors must not burn daily quota"
        );
        assert_eq!(executor.in_flight_len(), 0);

        // Local HTTP 500 via REST fallback failure is also a local error.
        let ws500 = Arc::new(FakeTransport::with_state(ConnectionState::Disconnected));
        ws500.push_error(TransportError::Network("ws down".to_owned()));
        let rest500 = Arc::new(FakeTransport::new());
        rest500.push_error(TransportError::InvalidResponse("HTTP 500".to_owned()));
        let executor500 = make_executor(all_domains(), 200, 105, &ws500, Some(&rest500));
        let record500 = executor500
            .execute_record(target(21.0), &snapshot(), NOW)
            .await;
        assert_eq!(record500.outcome, Outcome::Error);
        assert_eq!(record500.vicare_cost, 0);
        assert_eq!(executor500.quota(), 0);

        // Ambiguous timeout: the frame may have reached ViCare, so it charges.
        let ws_timeout = Arc::new(FakeTransport::with_state(ConnectionState::Disconnected));
        ws_timeout.push_error(TransportError::Timeout("scripted timeout".to_owned()));
        let executor_timeout = make_executor(all_domains(), 200, 105, &ws_timeout, None);
        let record_timeout = executor_timeout
            .execute_record(target(21.0), &snapshot(), NOW)
            .await;
        assert_eq!(record_timeout.outcome, Outcome::Timeout);
        assert_eq!(record_timeout.vicare_cost, 1);
        assert_eq!(executor_timeout.quota(), 1);
        assert_eq!(
            executor_timeout.in_flight_len(),
            1,
            "an ambiguous timeout retains the in-flight slot"
        );
    }

    #[tokio::test]
    async fn lot_b_repeated_local_errors_never_trip_the_daily_breaker() {
        // 250 local errors must leave the quota untouched, while 200 real
        // writes still trip the 200/day circuit breaker exactly at the cap.
        let ws = Arc::new(FakeTransport::with_state(ConnectionState::Disconnected));
        let executor = make_executor(all_domains(), 200, 105, &ws, None);
        for index in 0..250 {
            ws.push_error(TransportError::Network("HA down".to_owned()));
            let record = executor
                .execute_record(
                    target(20.0 + index as f64 * 0.001),
                    &snapshot(),
                    NOW + index,
                )
                .await;
            assert_eq!(record.outcome, Outcome::Error);
            assert_eq!(record.vicare_cost, 0);
        }
        assert_eq!(executor.quota(), 0, "250 local errors burned quota");

        let ws_ok = Arc::new(FakeTransport::new());
        let executor_ok = make_executor(all_domains(), 200, 105, &ws_ok, None);
        for index in 0..200 {
            let outcome = executor_ok
                .execute(
                    target(20.0 + index as f64 * 0.001),
                    &snapshot(),
                    NOW + index,
                )
                .await;
            assert_eq!(outcome, Outcome::Ok);
        }
        assert_eq!(executor_ok.quota(), 200);
        let blocked = executor_ok
            .execute(target(99.0), &snapshot(), NOW + 1000)
            .await;
        assert_eq!(blocked, Outcome::SkippedQuota);
    }
}
