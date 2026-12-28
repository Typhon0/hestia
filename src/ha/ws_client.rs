//! Home Assistant websocket adapter.
//!
//! The socket is owned by one actor task after the handshake.  Requests and
//! incoming events therefore share a full-duplex connection without requiring
//! callers to hold a socket lock while waiting for a response.  This module
//! intentionally does not implement REST fallback policy.

use super::{CommandTransport, ConnectionState, HaClient, HaState, ServiceRequest, TransportError};
use crate::domain::types::DomainEvent;
use crate::ha::decoder::OptionalEntities;
use async_trait::async_trait;
use futures_util::{Sink, SinkExt, Stream, StreamExt};
use serde_json::{json, Map, Value};
use std::collections::HashMap;
use std::fmt;
use std::sync::atomic::{AtomicU64, AtomicU8, Ordering};
use std::sync::Arc;
use std::time::Duration;
use tokio::io::{AsyncRead, AsyncWrite};
use tokio::sync::{broadcast, mpsc, oneshot, Mutex};
use tokio::task::JoinHandle;
use tokio::time::{self, Instant, MissedTickBehavior};
use tokio_tungstenite::tungstenite::error::Error as WsError;
use tokio_tungstenite::tungstenite::Message;
use tokio_tungstenite::{connect_async, WebSocketStream};

/// Maximum time allowed for an application-level websocket request.
pub const APPLICATION_CALL_TIMEOUT: Duration = Duration::from_secs(15);
/// Application call timeout in seconds for users that need a numeric value.
pub const APPLICATION_CALL_TIMEOUT_S: u64 = 15;

const CONNECT_TIMEOUT: Duration = Duration::from_secs(15);
const HANDSHAKE_READ_TIMEOUT: Duration = Duration::from_secs(15);
const DISCONNECT_TIMEOUT: Duration = Duration::from_secs(5);
const PING_INTERVAL: Duration = Duration::from_secs(30);
const READ_TIMEOUT: Duration = Duration::from_secs(75);
const PENDING_SWEEP_INTERVAL: Duration = Duration::from_millis(250);
const COMMAND_CHANNEL_CAPACITY: usize = 64;
const EVENT_CHANNEL_CAPACITY: usize = 2048;
const MAX_HANDSHAKE_EVENTS: usize = 256;

const STATE_CONNECTED: u8 = 1;
const STATE_DISCONNECTED: u8 = 2;
const STATE_CLOSED: u8 = 3;

/// A decoded Home Assistant `state_changed` event.
///
/// HA uses `null` when an entity is removed or when no previous state exists;
/// both cases are represented by `None`, never by a fabricated default state.
#[derive(Debug, Clone, PartialEq)]
pub struct HaEvent {
    pub entity_id: String,
    pub old_state: Option<HaState>,
    pub new_state: Option<HaState>,
    /// Set only for the custom `hestia_command` event subscription.
    pub command: Option<DomainEvent>,
}

impl HaEvent {
    /// The entity whose state changed.
    pub fn entity_id(&self) -> &str {
        &self.entity_id
    }

    /// The new state, or `None` when HA supplied `null`.
    pub fn new_state(&self) -> Option<&HaState> {
        self.new_state.as_ref()
    }

    /// The previous state, or `None` when HA supplied `null`.
    pub fn old_state(&self) -> Option<&HaState> {
        self.old_state.as_ref()
    }
}

type EventEnvelope = Result<HaEvent, TransportError>;
type ResponseSender = oneshot::Sender<Result<Value, TransportError>>;

struct Pending {
    response: ResponseSender,
    operation: &'static str,
    deadline: Instant,
}

impl Pending {
    fn new(response: ResponseSender, operation: &'static str) -> Self {
        Self {
            response,
            operation,
            deadline: Instant::now() + APPLICATION_CALL_TIMEOUT,
        }
    }
}

enum ActorCommand {
    Request {
        id: u64,
        payload: Value,
        pending: Pending,
    },
    Cancel {
        id: u64,
    },
    Disconnect {
        acknowledgement: oneshot::Sender<Result<(), TransportError>>,
    },
}

#[derive(Default)]
struct Slot {
    sender: Option<mpsc::Sender<ActorCommand>>,
    task: Option<JoinHandle<()>>,
}

struct Inner {
    state: Arc<AtomicU8>,
    next_id: AtomicU64,
    slot: Mutex<Slot>,
    events: broadcast::Sender<EventEnvelope>,
    event_receiver: Mutex<broadcast::Receiver<EventEnvelope>>,
}

/// A cloneable handle to one Home Assistant websocket connection.
///
/// Clones share connection state, request IDs, and the event stream.  The token
/// is never included in `Debug` output.
#[derive(Clone)]
pub struct WsClient {
    ha_ws_url: Arc<str>,
    ha_token: Arc<str>,
    /// Configured optional entity IDs (humidity inputs) that must pass the
    /// `state_changed` event filter dynamically.
    optional_entities: Arc<OptionalEntities>,
    inner: Arc<Inner>,
}

impl fmt::Debug for WsClient {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("WsClient")
            .field("ha_ws_url", &self.ha_ws_url.as_ref())
            .field("ha_token", &"<redacted>")
            .field("connection_state", &self.connection_state())
            .finish()
    }
}

impl WsClient {
    /// Construct a disconnected client.  No network I/O occurs until
    /// [`WsClient::connect`] is awaited.
    pub fn new(ha_ws_url: String, ha_token: String) -> Self {
        let (events, event_receiver) = broadcast::channel(EVENT_CHANNEL_CAPACITY);
        Self {
            ha_ws_url: Arc::from(ha_ws_url),
            ha_token: Arc::from(ha_token),
            optional_entities: Arc::new(OptionalEntities::default()),
            inner: Arc::new(Inner {
                state: Arc::new(AtomicU8::new(STATE_DISCONNECTED)),
                next_id: AtomicU64::new(1),
                slot: Mutex::new(Slot::default()),
                events,
                event_receiver: Mutex::new(event_receiver),
            }),
        }
    }

    /// Configure the optional entity IDs (e.g. overridden humidity inputs)
    /// that the `state_changed` event filter must accept dynamically, in
    /// addition to the static whitelist. Must be called before `connect`.
    pub fn with_optional_entities(mut self, entities: OptionalEntities) -> Self {
        self.optional_entities = Arc::new(entities);
        self
    }

    /// Return the explicit connection state.
    pub fn connection_state(&self) -> ConnectionState {
        decode_state(self.inner.state.load(Ordering::Acquire))
    }

    /// Connect, authenticate, and subscribe to `state_changed` events.
    ///
    /// The subscription result is required before this method returns
    /// `Connected`; an authentication or subscription failure is returned to
    /// the caller and never reported as a successful connection.
    pub async fn connect(&self) -> Result<(), TransportError> {
        let mut slot = self.inner.slot.lock().await;
        if self.connection_state() == ConnectionState::Connected && slot.sender.is_some() {
            return Ok(());
        }

        if let Some(task) = slot.task.take() {
            task.abort();
            let _ = task.await;
        }
        slot.sender.take();
        self.set_state(ConnectionState::Disconnected);
        self.drain_events_now();

        // Allocation order mirrors the send order: the quiet `hestia_command`
        // subscription is established first.
        let command_subscribe_id = self.allocate_id()?;
        let subscribe_id = self.allocate_id()?;
        let handshake = async {
            let connected =
                time::timeout(CONNECT_TIMEOUT, connect_async(self.ha_ws_url.as_ref())).await;
            let mut socket = match connected {
                Ok(Ok((socket, _))) => socket,
                Ok(Err(error)) => return Err(map_ws_error(error)),
                Err(_) => {
                    return Err(TransportError::Timeout(
                        "websocket connect exceeded 15s".to_owned(),
                    ))
                }
            };

            let hello = read_json_message(&mut socket).await?;
            if message_type(&hello) != Some("auth_required") {
                return Err(TransportError::InvalidResponse(
                    "expected Home Assistant auth_required".to_owned(),
                ));
            }

            send_json_message(&mut socket, auth_message(self.ha_token.as_ref())).await?;
            let auth = read_json_message(&mut socket).await?;
            match message_type(&auth) {
                Some("auth_ok") => {}
                Some("auth_invalid") => {
                    return Err(TransportError::Disconnected(
                        "Home Assistant rejected websocket authentication".to_owned(),
                    ))
                }
                _ => {
                    return Err(TransportError::InvalidResponse(
                        "expected Home Assistant auth_ok".to_owned(),
                    ))
                }
            }

            // Subscribe to the low-volume `hestia_command` event FIRST, then
            // to `state_changed`: on a busy instance the state_changed
            // subscription result can sit behind a long event burst, and
            // ordering the quiet subscription first reduces the chance of
            // hitting MAX_HANDSHAKE_EVENTS before either result arrives.
            let mut queued_events = Vec::new();
            send_json_message(&mut socket, command_subscribe_message(command_subscribe_id)).await?;
            await_subscription_result(
                &mut socket,
                command_subscribe_id,
                &mut queued_events,
                "hestia_command",
            )
            .await?;
            send_json_message(&mut socket, subscribe_message(subscribe_id)).await?;
            await_subscription_result(
                &mut socket,
                subscribe_id,
                &mut queued_events,
                "state_changed",
            )
            .await?;
            Ok((socket, queued_events))
        }
        .await;

        let (socket, queued_events) = match handshake {
            Ok(established) => established,
            Err(error) => {
                self.set_state(state_after_error(&error));
                return Err(error);
            }
        };

        let (writer, reader) = socket.split();
        let (sender, receiver) = mpsc::channel(COMMAND_CHANNEL_CAPACITY);
        let task = tokio::spawn(run_connection(
            writer,
            reader,
            receiver,
            self.inner.events.clone(),
            self.inner.state.clone(),
            self.optional_entities.clone(),
        ));
        for event in queued_events {
            dispatch_event(&self.inner.events, &event, &self.optional_entities);
        }
        slot.sender = Some(sender);
        slot.task = Some(task);
        self.set_state(ConnectionState::Connected);
        Ok(())
    }

    /// Close the websocket and wake pending callers with an explicit error.
    /// Disconnecting an already disconnected client is idempotent.
    pub async fn disconnect(&self) -> Result<(), TransportError> {
        let (sender, task) = {
            let mut slot = self.inner.slot.lock().await;
            (slot.sender.take(), slot.task.take())
        };
        self.set_state(ConnectionState::Disconnected);

        let mut result = Ok(());
        if let Some(sender) = sender {
            let (acknowledgement, acknowledged) = oneshot::channel();
            if sender
                .send(ActorCommand::Disconnect { acknowledgement })
                .await
                .is_err()
            {
                result = Err(TransportError::Disconnected(
                    "websocket command channel is closed".to_owned(),
                ));
            } else {
                match time::timeout(DISCONNECT_TIMEOUT, acknowledged).await {
                    Ok(Ok(acknowledged_result)) => result = acknowledged_result,
                    Ok(Err(_)) => {
                        result = Err(TransportError::Disconnected(
                            "websocket actor stopped before acknowledging disconnect".to_owned(),
                        ))
                    }
                    Err(_) => {
                        result = Err(TransportError::Timeout(
                            "websocket disconnect exceeded 5s".to_owned(),
                        ))
                    }
                }
            }
        }

        if let Some(task) = task {
            if !task.is_finished() {
                task.abort();
            }
            let _ = task.await;
        }
        self.set_state(ConnectionState::Disconnected);
        result
    }

    /// Receive the next decoded event for the runtime.
    ///
    /// A disconnected client returns immediately.  Once connected, terminal
    /// actor errors are delivered through the same stream as events, so a
    /// runtime waiting in this method is not left asleep after a socket close.
    pub async fn next_event(&self) -> Result<HaEvent, TransportError> {
        if self.connection_state() != ConnectionState::Connected {
            return Err(state_error(self.connection_state()));
        }
        let received = {
            let mut receiver = self.inner.event_receiver.lock().await;
            receiver.recv().await
        };
        match received {
            Ok(envelope) => envelope,
            Err(broadcast::error::RecvError::Lagged(skipped)) => {
                Err(TransportError::InvalidResponse(format!(
                    "websocket event receiver lagged by {skipped} messages"
                )))
            }
            Err(broadcast::error::RecvError::Closed) => Err(state_error(self.connection_state())),
        }
    }

    /// Fetch states over the authenticated websocket connection.
    pub async fn get_states(&self) -> Result<Vec<HaState>, TransportError> {
        self.get_states_inner().await
    }

    /// Call a Home Assistant service over the websocket connection.
    pub async fn call_service(&self, request: ServiceRequest) -> Result<(), TransportError> {
        self.call_service_inner(request).await
    }

    /// Call a Home Assistant service with `return_response: true` and return
    /// the raw `result` payload (for `weather.get_forecasts` this is the
    /// `{"response": {entity_id: {"forecast": [...]}}}` envelope).
    ///
    /// Strictly no retry and no REST fallback: a failed forecast fetch must
    /// never consume ViCare quota or block the control loop — the caller logs
    /// a warning and lets the cache expire.
    pub async fn call_service_with_response(
        &self,
        request: ServiceRequest,
    ) -> Result<Value, TransportError> {
        if self.connection_state() != ConnectionState::Connected {
            return Err(state_error(self.connection_state()));
        }
        let id = self.allocate_id()?;
        let payload = call_service_message_with_response(id, &request)?;
        self.send_request(id, payload, "call_service").await
    }

    async fn get_states_inner(&self) -> Result<Vec<HaState>, TransportError> {
        if self.connection_state() != ConnectionState::Connected {
            return Err(state_error(self.connection_state()));
        }
        let id = self.allocate_id()?;
        let result = self
            .send_request(id, get_states_message(id), "get_states")
            .await?;
        parse_states_result(&result)
    }

    async fn call_service_inner(&self, request: ServiceRequest) -> Result<(), TransportError> {
        if self.connection_state() != ConnectionState::Connected {
            return Err(state_error(self.connection_state()));
        }
        let id = self.allocate_id()?;
        let payload = call_service_message(id, &request)?;
        let _ = self.send_request(id, payload, "call_service").await?;
        Ok(())
    }

    async fn send_request(
        &self,
        id: u64,
        payload: Value,
        operation: &'static str,
    ) -> Result<Value, TransportError> {
        if self.connection_state() != ConnectionState::Connected {
            return Err(state_error(self.connection_state()));
        }
        let sender = {
            let slot = self.inner.slot.lock().await;
            match slot.sender.clone() {
                Some(sender) => sender,
                None => {
                    return Err(TransportError::Disconnected(
                        "websocket is not connected".to_owned(),
                    ))
                }
            }
        };
        let (response, receiver) = oneshot::channel();
        let command = ActorCommand::Request {
            id,
            payload,
            pending: Pending::new(response, operation),
        };
        if let Err(error) = sender.try_send(command) {
            return Err(match error {
                // The frame never left the process: report QueueFull, not
                // Timeout, so the executor neither charges ViCare quota nor
                // holds the in-flight slot for a write that never happened.
                mpsc::error::TrySendError::Full(_) => command_queue_full_error(operation),
                mpsc::error::TrySendError::Closed(_) => {
                    self.set_state(ConnectionState::Disconnected);
                    TransportError::Disconnected("websocket actor is not running".to_owned())
                }
            });
        }

        match time::timeout(APPLICATION_CALL_TIMEOUT, receiver).await {
            Ok(Ok(result)) => result,
            Ok(Err(_)) => Err(state_error(self.connection_state())),
            Err(_) => {
                let _ = sender.try_send(ActorCommand::Cancel { id });
                Err(TransportError::Timeout(operation.to_owned()))
            }
        }
    }

    fn allocate_id(&self) -> Result<u64, TransportError> {
        let mut current = self.inner.next_id.load(Ordering::Relaxed);
        loop {
            let next = match current.checked_add(1) {
                Some(next) => next,
                None => {
                    return Err(TransportError::Network(
                        "websocket request ID space exhausted".to_owned(),
                    ))
                }
            };
            match self.inner.next_id.compare_exchange_weak(
                current,
                next,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => return Ok(current),
                Err(actual) => current = actual,
            }
        }
    }

    fn set_state(&self, state: ConnectionState) {
        self.inner
            .state
            .store(encode_state(state), Ordering::Release);
    }

    fn drain_events_now(&self) {
        // Do not wait for a runtime task that may be blocked in next_event.
        if let Ok(mut receiver) = self.inner.event_receiver.try_lock() {
            loop {
                match receiver.try_recv() {
                    Ok(_) => {}
                    Err(broadcast::error::TryRecvError::Lagged(_)) => continue,
                    Err(broadcast::error::TryRecvError::Empty)
                    | Err(broadcast::error::TryRecvError::Closed) => break,
                }
            }
        }
    }
}

#[async_trait]
impl CommandTransport for WsClient {
    async fn call_service(&self, request: ServiceRequest) -> Result<(), TransportError> {
        self.call_service_inner(request).await
    }

    fn connection_state(&self) -> ConnectionState {
        WsClient::connection_state(self)
    }
}

#[async_trait]
impl HaClient for WsClient {
    async fn get_states(&self) -> Result<Vec<HaState>, TransportError> {
        self.get_states_inner().await
    }
}

fn auth_message(token: &str) -> Value {
    json!({"type": "auth", "access_token": token})
}

/// Error returned when the websocket command queue is full. Deliberately
/// `QueueFull`, never `Timeout`: the frame never left the process, so no
/// ViCare quota was consumed and no in-flight hold is justified.
fn command_queue_full_error(operation: &'static str) -> TransportError {
    TransportError::QueueFull(format!(
        "{operation} exceeded the websocket command queue capacity"
    ))
}

fn subscribe_message(id: u64) -> Value {
    json!({
        "id": id,
        "type": "subscribe_events",
        "event_type": "state_changed"
    })
}

fn command_subscribe_message(id: u64) -> Value {
    json!({
        "id": id,
        "type": "subscribe_events",
        "event_type": "hestia_command"
    })
}

fn get_states_message(id: u64) -> Value {
    json!({"id": id, "type": "get_states"})
}

fn call_service_message(id: u64, request: &ServiceRequest) -> Result<Value, TransportError> {
    Ok(json!({
        "id": id,
        "type": "call_service",
        "domain": request.domain,
        "service": request.service,
        "service_data": service_data(request)?
    }))
}

/// `call_service` frame with `"return_response": true`, used by
/// [`WsClient::call_service_with_response`].
fn call_service_message_with_response(
    id: u64,
    request: &ServiceRequest,
) -> Result<Value, TransportError> {
    Ok(json!({
        "id": id,
        "type": "call_service",
        "domain": request.domain,
        "service": request.service,
        "service_data": service_data(request)?,
        "return_response": true
    }))
}

fn service_data(request: &ServiceRequest) -> Result<Value, TransportError> {
    let mut object = match &request.data {
        Value::Object(object) => object.clone(),
        Value::Null => Map::new(),
        _ => {
            return Err(TransportError::InvalidResponse(
                "service data must be a JSON object or null".to_owned(),
            ))
        }
    };
    if !request.entity_id.is_empty() {
        object.insert(
            "entity_id".to_owned(),
            Value::String(request.entity_id.clone()),
        );
    }
    Ok(Value::Object(object))
}

fn parse_states_result(value: &Value) -> Result<Vec<HaState>, TransportError> {
    super::decoder::decode_states(value).map_err(|error| {
        TransportError::InvalidResponse(format!("invalid get_states result: {error}"))
    })
}

/// Extract the entity id and data object of a `state_changed` event, before
/// any state decoding happens.
fn state_event_data(value: &Value) -> Result<(&str, &Map<String, Value>), TransportError> {
    let event = match value.get("event") {
        Some(event) => event,
        None => value,
    };
    if event.get("event_type").and_then(Value::as_str) != Some("state_changed") {
        return Err(TransportError::InvalidResponse(
            "expected a state_changed event".to_owned(),
        ));
    }
    let data = match event.get("data").and_then(Value::as_object) {
        Some(data) => data,
        None => {
            return Err(TransportError::InvalidResponse(
                "state_changed event has no data object".to_owned(),
            ))
        }
    };
    let entity_id = match data.get("entity_id").and_then(Value::as_str) {
        Some(entity_id) if !entity_id.is_empty() => entity_id,
        _ => {
            return Err(TransportError::InvalidResponse(
                "state_changed event has no entity_id".to_owned(),
            ))
        }
    };
    Ok((entity_id, data))
}

/// Parse a `state_changed` event, dropping non-Hestia entities BEFORE
/// `decode_state` runs.
///
/// The whitelist check happens on the raw `entity_id` string, so the >95% of
/// Home Assistant entities the daemon never consumes cost one string
/// comparison each: no `HaState` allocation, no attribute JSON clones.
/// Protocol errors (wrong event type, missing entity id) still surface.
/// Configured optional entities (overridden humidity inputs) pass the
/// filter dynamically via `entities`.
fn parse_state_event(
    value: &Value,
    entities: &OptionalEntities,
) -> Result<Option<HaEvent>, TransportError> {
    let (entity_id, data) = state_event_data(value)?;
    if !crate::ha::decoder::is_input_entity_with_options(entity_id, entities)
        && entity_id != super::executor::HEARTBEAT_ENTITY
    {
        return Ok(None);
    }
    decode_state_event(entity_id, data).map(Some)
}

/// Unfiltered variant kept for the decoder-strictness unit tests.
#[cfg(test)]
fn parse_state_event_unfiltered(value: &Value) -> Result<HaEvent, TransportError> {
    let (entity_id, data) = state_event_data(value)?;
    decode_state_event(entity_id, data)
}

fn decode_state_event(
    entity_id: &str,
    data: &Map<String, Value>,
) -> Result<HaEvent, TransportError> {
    let old_state = parse_optional_state(data.get("old_state"))?;
    let new_state = parse_optional_state(data.get("new_state"))?;
    Ok(HaEvent {
        entity_id: entity_id.to_owned(),
        old_state,
        new_state,
        command: None,
    })
}

fn parse_command_event(value: &Value) -> Result<HaEvent, TransportError> {
    let event = value.get("event").unwrap_or(value);
    if event.get("event_type").and_then(Value::as_str) != Some("hestia_command") {
        return Err(TransportError::InvalidResponse(
            "expected a hestia_command event".to_owned(),
        ));
    }
    let data = event
        .get("data")
        .and_then(Value::as_object)
        .ok_or_else(|| {
            TransportError::InvalidResponse("hestia_command event has no data object".to_owned())
        })?;
    let action = data.get("action").and_then(Value::as_str).ok_or_else(|| {
        TransportError::InvalidResponse("hestia_command event has no action".to_owned())
    })?;
    let command = match action {
        "ecs_boost_1h" => DomainEvent::EcsBoost1h,
        "ecs_boost_cancel" => DomainEvent::EcsBoostCancel,
        "rearm_trv_lock" => DomainEvent::RearmTrvLock,
        "reset_thermal_salon" => DomainEvent::ResetThermalSalon,
        "reset_thermal_chambre" => DomainEvent::ResetThermalChambre,
        other => {
            return Err(TransportError::InvalidResponse(format!(
                "unknown hestia_command action `{other}`"
            )))
        }
    };
    Ok(HaEvent {
        entity_id: "hestia_command".to_owned(),
        old_state: None,
        new_state: None,
        command: Some(command),
    })
}

fn parse_event(
    value: &Value,
    entities: &OptionalEntities,
) -> Result<Option<HaEvent>, TransportError> {
    let event = value.get("event").unwrap_or(value);
    match event.get("event_type").and_then(Value::as_str) {
        Some("state_changed") => parse_state_event(value, entities),
        Some("hestia_command") => parse_command_event(value).map(Some),
        _ => Err(TransportError::InvalidResponse(
            "unsupported Home Assistant event type".to_owned(),
        )),
    }
}

fn parse_optional_state(value: Option<&Value>) -> Result<Option<HaState>, TransportError> {
    match value {
        None => Err(TransportError::InvalidResponse(
            "state_changed event is missing old_state or new_state".to_owned(),
        )),
        Some(value) if value.is_null() => Ok(None),
        Some(value) => super::decoder::decode_state(value)
            .map(Some)
            .map_err(|error| {
                TransportError::InvalidResponse(format!(
                    "invalid state in state_changed event: {error}"
                ))
            }),
    }
}

fn message_type(value: &Value) -> Option<&str> {
    value.get("type")?.as_str()
}

fn result_id(value: &Value) -> Option<u64> {
    if message_type(value) != Some("result") {
        return None;
    }
    value.get("id")?.as_u64()
}

fn decode_result(value: &Value) -> Result<Value, TransportError> {
    match value.get("success").and_then(Value::as_bool) {
        Some(true) => Ok(match value.get("result") {
            Some(result) => result.clone(),
            None => Value::Null,
        }),
        Some(false) => {
            let message = value
                .get("error")
                .and_then(|error| error.get("message"))
                .and_then(Value::as_str);
            match message {
                Some(message) => Err(TransportError::InvalidResponse(message.to_owned())),
                None => Err(TransportError::InvalidResponse(
                    "Home Assistant returned an unsuccessful result".to_owned(),
                )),
            }
        }
        None => Err(TransportError::InvalidResponse(
            "Home Assistant result has no boolean success field".to_owned(),
        )),
    }
}

/// Whether a decoded event may enter the broadcast channel.
///
/// Non-Hestia `state_changed` events are dropped even earlier, inside
/// [`parse_state_event`] before `decode_state` runs; this check keeps the
/// whitelist explicit at the broadcast boundary so a busy HA instance can
/// never fill the 2,048-slot broadcast channel with entities the daemon does
/// not consume. `hestia_command` events and the WS heartbeat helper always
/// pass. Filtering of the daemon's own published entities is mode-specific
/// and happens in the runtime (see
/// [`crate::ha::decoder::is_input_entity_for_mode`]); the reader keeps the
/// plain whitelist so live shadow parity still works.
fn event_is_relevant(event: &HaEvent, entities: &OptionalEntities) -> bool {
    event.command.is_some()
        || event.entity_id == super::executor::HEARTBEAT_ENTITY
        || crate::ha::decoder::is_input_entity_with_options(&event.entity_id, entities)
}

fn dispatch_event(
    events: &broadcast::Sender<EventEnvelope>,
    value: &Value,
    entities: &OptionalEntities,
) {
    match parse_event(value, entities) {
        Ok(Some(event)) => {
            if event_is_relevant(&event, entities) {
                let _ = events.send(Ok(event));
            }
        }
        // Non-Hestia entities were already dropped before decode_state ran.
        Ok(None) => {}
        // Parse failures still reach the runtime: a malformed frame from HA
        // indicates a protocol problem, not an irrelevant entity.
        Err(error) => {
            let _ = events.send(Err(error));
        }
    }
}

fn process_value(
    value: Value,
    pending: &mut HashMap<u64, Pending>,
    events: &broadcast::Sender<EventEnvelope>,
    entities: &OptionalEntities,
) -> Option<TransportError> {
    if let Some(id) = result_id(&value) {
        if let Some(request) = pending.remove(&id) {
            let _ = request.response.send(decode_result(&value));
        }
        return None;
    }
    match message_type(&value) {
        Some("event") => {
            dispatch_event(events, &value, entities);
            None
        }
        Some("auth_invalid") => Some(TransportError::Disconnected(
            "Home Assistant rejected the websocket session".to_owned(),
        )),
        _ => None,
    }
}

fn expire_pending(pending: &mut HashMap<u64, Pending>) {
    let now = Instant::now();
    let expired: Vec<u64> = pending
        .iter()
        .filter(|(_, request)| request.deadline <= now)
        .map(|(id, _)| *id)
        .collect();
    for id in expired {
        if let Some(request) = pending.remove(&id) {
            let Pending {
                response,
                operation,
                ..
            } = request;
            let _ = response.send(Err(TransportError::Timeout(operation.to_owned())));
        }
    }
}

fn fail_pending(pending: &mut HashMap<u64, Pending>, error: TransportError) {
    for (_, request) in pending.drain() {
        let _ = request.response.send(Err(error.clone()));
    }
}

struct ActorLifecycle {
    state: Arc<AtomicU8>,
    events: broadcast::Sender<EventEnvelope>,
    terminal: Option<TransportError>,
}

impl ActorLifecycle {
    fn new(state: Arc<AtomicU8>, events: broadcast::Sender<EventEnvelope>) -> Self {
        Self {
            state,
            events,
            terminal: None,
        }
    }
}

impl Drop for ActorLifecycle {
    fn drop(&mut self) {
        let error = match self.terminal.take() {
            Some(error) => error,
            None => TransportError::Closed("websocket actor stopped".to_owned()),
        };
        let state = if matches!(&error, TransportError::Closed(_)) {
            STATE_CLOSED
        } else {
            STATE_DISCONNECTED
        };
        self.state.store(state, Ordering::Release);
        let _ = self.events.send(Err(error));
    }
}

async fn run_connection<W, R>(
    writer: W,
    reader: R,
    mut commands: mpsc::Receiver<ActorCommand>,
    events: broadcast::Sender<EventEnvelope>,
    state: Arc<AtomicU8>,
    entities: Arc<OptionalEntities>,
) where
    W: Sink<Message, Error = WsError> + Unpin + Send + 'static,
    R: Stream<Item = Result<Message, WsError>> + Unpin + Send + 'static,
{
    let mut writer = writer;
    let mut reader = reader;
    let mut pending: HashMap<u64, Pending> = HashMap::new();
    let mut lifecycle = ActorLifecycle::new(state, events);
    let mut ping_timer = time::interval_at(Instant::now() + PING_INTERVAL, PING_INTERVAL);
    let mut sweep_timer = time::interval(PENDING_SWEEP_INTERVAL);
    // One pinned sleep for the whole connection instead of recreating a
    // `time::timeout` around every `reader.next()`: it is reset to
    // `now + READ_TIMEOUT` whenever a frame arrives, which keeps the exact
    // same deadline semantics without a fresh timer per loop iteration.
    let read_timeout = time::sleep(READ_TIMEOUT);
    tokio::pin!(read_timeout);
    ping_timer.set_missed_tick_behavior(MissedTickBehavior::Delay);
    sweep_timer.set_missed_tick_behavior(MissedTickBehavior::Delay);

    'connection: loop {
        tokio::select! {
            command = commands.recv() => {
                match command {
                    Some(ActorCommand::Request { id, payload, pending: request }) => {
                        if let Some(previous) = pending.insert(id, request) {
                            let _ = previous.response.send(Err(TransportError::InvalidResponse(
                                "duplicate websocket request ID".to_owned(),
                            )));
                        }
                        if let Err(error) = writer.send(Message::Text(payload.to_string())).await {
                            let error = map_ws_error(error);
                            if let Some(request) = pending.remove(&id) {
                                let _ = request.response.send(Err(error.clone()));
                            }
                            lifecycle.terminal = Some(error);
                            break 'connection;
                        }
                    }
                    Some(ActorCommand::Cancel { id }) => {
                        if let Some(request) = pending.remove(&id) {
                            let Pending { response, operation, .. } = request;
                            let _ = response.send(Err(TransportError::Timeout(operation.to_owned())));
                        }
                    }
                    Some(ActorCommand::Disconnect { acknowledgement }) => {
                        let close_result = match writer.send(Message::Close(None)).await {
                            Ok(()) => Ok(()),
                            Err(error) => Err(map_ws_error(error)),
                        };
                        lifecycle.terminal = Some(match &close_result {
                            Ok(()) => TransportError::Disconnected("disconnect requested".to_owned()),
                            Err(error) => error.clone(),
                        });
                        let _ = acknowledgement.send(close_result);
                        break 'connection;
                    }
                    None => {
                        lifecycle.terminal = Some(TransportError::Disconnected(
                            "websocket command channel closed".to_owned(),
                        ));
                        break 'connection;
                    }
                }
            }
            _ = &mut read_timeout => {
                lifecycle.terminal = Some(TransportError::Timeout(
                    "websocket read exceeded 75s".to_owned(),
                ));
                break 'connection;
            }
            incoming = reader.next() => {
                match incoming {
                    Some(Ok(message)) => {
                        // Any inbound frame proves the link is alive: push the
                        // read deadline out by a full READ_TIMEOUT.
                        read_timeout.as_mut().reset(Instant::now() + READ_TIMEOUT);
                        match message {
                            Message::Text(text) => {
                                match parse_json_text(&text) {
                                    Ok(value) => {
                                        if let Some(error) = process_value(value, &mut pending, &lifecycle.events, &entities) {
                                            lifecycle.terminal = Some(error);
                                            break 'connection;
                                        }
                                    }
                                    Err(error) => {
                                        let _ = lifecycle.events.send(Err(error));
                                    }
                                }
                            }
                            Message::Binary(bytes) => {
                                match parse_json_bytes(&bytes) {
                                    Ok(value) => {
                                        if let Some(error) = process_value(value, &mut pending, &lifecycle.events, &entities) {
                                            lifecycle.terminal = Some(error);
                                            break 'connection;
                                        }
                                    }
                                    Err(error) => {
                                        let _ = lifecycle.events.send(Err(error));
                                    }
                                }
                            }
                            Message::Ping(payload) => {
                                if let Err(error) = writer.send(Message::Pong(payload)).await {
                                    lifecycle.terminal = Some(map_ws_error(error));
                                    break 'connection;
                                }
                            }
                            Message::Pong(_) | Message::Frame(_) => {}
                            Message::Close(_) => {
                                lifecycle.terminal = Some(TransportError::Closed(
                                    "Home Assistant closed the websocket".to_owned(),
                                ));
                                break 'connection;
                            }
                        }
                    }
                    Some(Err(error)) => {
                        lifecycle.terminal = Some(map_ws_error(error));
                        break 'connection;
                    }
                    None => {
                        lifecycle.terminal = Some(TransportError::Closed(
                            "websocket stream ended".to_owned(),
                        ));
                        break 'connection;
                    }
                }
            }
            _ = ping_timer.tick() => {
                if let Err(error) = writer.send(Message::Ping(Vec::new())).await {
                    lifecycle.terminal = Some(map_ws_error(error));
                    break 'connection;
                }
            }
            // Only poll the sweep timer while requests are in flight: an idle
            // connection must not wake up every 250 ms just to find an empty
            // pending map.
            _ = sweep_timer.tick(), if !pending.is_empty() => {
                expire_pending(&mut pending);
            }
        }
    }

    let terminal = match &lifecycle.terminal {
        Some(error) => error.clone(),
        None => TransportError::Closed("websocket actor stopped".to_owned()),
    };
    fail_pending(&mut pending, terminal);
}

/// Read messages until the result of one `subscribe_events` request arrives,
/// queueing any events that race ahead of it (bounded by
/// MAX_HANDSHAKE_EVENTS) and ignoring pongs.
async fn await_subscription_result<S>(
    socket: &mut WebSocketStream<S>,
    subscribe_id: u64,
    queued_events: &mut Vec<Value>,
    subscription_name: &'static str,
) -> Result<(), TransportError>
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    loop {
        let message = read_json_message(socket).await?;
        if result_id(&message) == Some(subscribe_id) {
            let _ = decode_result(&message)?;
            return Ok(());
        }
        if message_type(&message) == Some("event") {
            if queued_events.len() >= MAX_HANDSHAKE_EVENTS {
                return Err(TransportError::InvalidResponse(format!(
                    "too many events arrived before the {subscription_name} subscription result"
                )));
            }
            queued_events.push(message);
            continue;
        }
        if message_type(&message) == Some("pong") {
            continue;
        }
        return Err(TransportError::InvalidResponse(format!(
            "unexpected message while subscribing to {subscription_name}"
        )));
    }
}

async fn read_json_message<S>(socket: &mut WebSocketStream<S>) -> Result<Value, TransportError>
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    loop {
        let incoming = time::timeout(HANDSHAKE_READ_TIMEOUT, socket.next()).await;
        let message = match incoming {
            Ok(Some(Ok(message))) => message,
            Ok(Some(Err(error))) => return Err(map_ws_error(error)),
            Ok(None) => {
                return Err(TransportError::Closed(
                    "websocket closed during handshake".to_owned(),
                ))
            }
            Err(_) => {
                return Err(TransportError::Timeout(
                    "websocket handshake read exceeded 15s".to_owned(),
                ))
            }
        };
        match message {
            Message::Text(text) => return parse_json_text(&text),
            Message::Binary(bytes) => return parse_json_bytes(&bytes),
            Message::Ping(payload) => {
                socket
                    .send(Message::Pong(payload))
                    .await
                    .map_err(map_ws_error)?;
            }
            Message::Pong(_) | Message::Frame(_) => {}
            Message::Close(_) => {
                return Err(TransportError::Closed(
                    "Home Assistant closed the websocket during handshake".to_owned(),
                ))
            }
        }
    }
}

async fn send_json_message<S>(
    socket: &mut WebSocketStream<S>,
    payload: Value,
) -> Result<(), TransportError>
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    socket
        .send(Message::Text(payload.to_string()))
        .await
        .map_err(map_ws_error)
}

fn parse_json_text(text: &str) -> Result<Value, TransportError> {
    serde_json::from_str(text).map_err(|error| {
        TransportError::InvalidResponse(format!("invalid websocket JSON: {error}"))
    })
}

fn parse_json_bytes(bytes: &[u8]) -> Result<Value, TransportError> {
    serde_json::from_slice(bytes).map_err(|error| {
        TransportError::InvalidResponse(format!("invalid websocket JSON: {error}"))
    })
}

fn map_ws_error(error: WsError) -> TransportError {
    match error {
        WsError::ConnectionClosed | WsError::AlreadyClosed => {
            TransportError::Closed("websocket connection is closed".to_owned())
        }
        other => TransportError::Network(format!("websocket I/O failed: {other}")),
    }
}

fn encode_state(state: ConnectionState) -> u8 {
    match state {
        ConnectionState::Connected => STATE_CONNECTED,
        ConnectionState::Disconnected => STATE_DISCONNECTED,
        ConnectionState::Closed => STATE_CLOSED,
    }
}

fn decode_state(raw: u8) -> ConnectionState {
    match raw {
        STATE_CONNECTED => ConnectionState::Connected,
        STATE_CLOSED => ConnectionState::Closed,
        _ => ConnectionState::Disconnected,
    }
}

fn state_after_error(error: &TransportError) -> ConnectionState {
    match error {
        TransportError::Closed(_) => ConnectionState::Closed,
        _ => ConnectionState::Disconnected,
    }
}

fn state_error(state: ConnectionState) -> TransportError {
    match state {
        ConnectionState::Connected => {
            TransportError::Network("websocket request channel is unavailable".to_owned())
        }
        ConnectionState::Disconnected => {
            TransportError::Disconnected("websocket is disconnected".to_owned())
        }
        ConnectionState::Closed => TransportError::Closed("websocket is closed".to_owned()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    // Test-local wrappers keeping the pre-options call shape for the existing
    // filter tests (they do not exercise the dynamic filter). These explicit
    // items shadow the glob-imported parent functions; tests that exercise
    // the dynamic filter call `super::parse_event` & co. with explicit
    // `OptionalEntities`.
    fn parse_event(value: &Value) -> Result<Option<HaEvent>, TransportError> {
        super::parse_event(value, &OptionalEntities::default())
    }

    fn parse_state_event(value: &Value) -> Result<Option<HaEvent>, TransportError> {
        super::parse_state_event(value, &OptionalEntities::default())
    }

    fn event_is_relevant(event: &HaEvent) -> bool {
        super::event_is_relevant(event, &OptionalEntities::default())
    }

    fn dispatch_event(events: &broadcast::Sender<EventEnvelope>, value: &Value) {
        super::dispatch_event(events, value, &OptionalEntities::default())
    }

    #[test]
    fn auth_and_subscription_messages_follow_the_ha_protocol() {
        assert_eq!(
            auth_message("dummy-token"),
            json!({"type": "auth", "access_token": "dummy-token"})
        );
        assert_eq!(
            subscribe_message(7),
            json!({"id": 7, "type": "subscribe_events", "event_type": "state_changed"})
        );
        assert_eq!(
            command_subscribe_message(8),
            json!({"id": 8, "type": "subscribe_events", "event_type": "hestia_command"})
        );
    }

    #[test]
    fn custom_command_events_map_to_domain_events() {
        for (action, expected) in [
            ("ecs_boost_1h", DomainEvent::EcsBoost1h),
            ("ecs_boost_cancel", DomainEvent::EcsBoostCancel),
            ("rearm_trv_lock", DomainEvent::RearmTrvLock),
            ("reset_thermal_salon", DomainEvent::ResetThermalSalon),
            ("reset_thermal_chambre", DomainEvent::ResetThermalChambre),
        ] {
            let event = parse_event(&json!({
                "type": "event",
                "event": {
                    "event_type": "hestia_command",
                    "data": {"action": action}
                }
            }))
            .unwrap()
            .expect("hestia_command events always parse to an event");
            assert_eq!(event.command, Some(expected));
            assert!(event.new_state.is_none());
        }
        assert!(parse_event(&json!({
            "type": "event",
            "event": {"event_type": "hestia_command", "data": {"action": "unknown"}}
        }))
        .is_err());
    }

    #[test]
    fn service_message_merges_entity_id_and_data() {
        let request = ServiceRequest::new(
            "climate",
            "set_temperature",
            "climate.boiler",
            json!({"temperature": 19}),
        );
        let message = call_service_message(9, &request).unwrap();
        assert_eq!(message["id"], 9);
        assert_eq!(message["type"], "call_service");
        assert_eq!(message["domain"], "climate");
        assert_eq!(message["service"], "set_temperature");
        assert_eq!(
            message["service_data"],
            json!({"entity_id": "climate.boiler", "temperature": 19})
        );
    }

    #[test]
    fn empty_entity_id_is_omitted_for_targetless_services() {
        let request = ServiceRequest::new(
            "notify",
            "mobile_app",
            "",
            json!({"title": "title", "message": "message"}),
        );
        let message = call_service_message(10, &request).unwrap();
        assert_eq!(
            message["service_data"],
            json!({"title": "title", "message": "message"})
        );
    }

    #[test]
    fn call_service_with_response_frame_sets_return_response() {
        let request = ServiceRequest::new(
            "weather",
            "get_forecasts",
            "weather.forecast_maison",
            json!({"type": "hourly"}),
        );
        let message = call_service_message_with_response(11, &request).unwrap();
        assert_eq!(message["id"], 11);
        assert_eq!(message["type"], "call_service");
        assert_eq!(message["domain"], "weather");
        assert_eq!(message["service"], "get_forecasts");
        assert_eq!(message["return_response"], json!(true));
        assert_eq!(
            message["service_data"],
            json!({"entity_id": "weather.forecast_maison", "type": "hourly"})
        );
        // The plain fire-and-forget frame must NOT carry the flag.
        let plain = call_service_message(11, &request).unwrap();
        assert!(plain.get("return_response").is_none());
    }

    #[test]
    fn read_timeout_matches_the_ha_contract() {
        assert_eq!(READ_TIMEOUT, Duration::from_secs(75));
        assert_eq!(PING_INTERVAL, Duration::from_secs(30));
    }

    #[test]
    fn event_parser_accepts_null_states_and_rejects_missing_entity() {
        let event = parse_state_event_unfiltered(&json!({
            "id": 7,
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {
                    "entity_id": "sensor.outside",
                    "old_state": null,
                    "new_state": null
                }
            }
        }))
        .unwrap();
        assert_eq!(event.entity_id, "sensor.outside");
        assert!(event.old_state.is_none());
        assert!(event.new_state.is_none());

        assert!(parse_state_event_unfiltered(&json!({
            "type": "event",
            "event": {"event_type": "state_changed", "data": {}}
        }))
        .is_err());
    }

    #[test]
    fn event_parser_uses_strict_state_decoding() {
        let valid = json!({
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {
                    "entity_id": "sensor.outside",
                    "old_state": null,
                    "new_state": {
                        "entity_id": "sensor.outside",
                        "state": "12.5",
                        "attributes": {}
                    }
                }
            }
        });
        let event = parse_state_event_unfiltered(&valid).unwrap();
        assert_eq!(event.new_state.unwrap().state, "12.5");

        let malformed = json!({
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {
                    "entity_id": "sensor.outside",
                    "old_state": null,
                    "new_state": {"entity_id": "sensor.outside", "state": "12.5"}
                }
            }
        });
        assert!(parse_state_event_unfiltered(&malformed).is_err());

        let missing_old_state = json!({
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {"entity_id": "sensor.outside", "new_state": null}
            }
        });
        assert!(parse_state_event_unfiltered(&missing_old_state).is_err());
    }

    #[test]
    fn result_decoder_returns_ha_errors_instead_of_success() {
        assert!(decode_result(&json!({
            "id": 3,
            "type": "result",
            "success": false,
            "error": {"code": "unknown_error", "message": "no such service"}
        }))
        .is_err());
        assert_eq!(
            decode_result(&json!({
                "id": 3,
                "type": "result",
                "success": true,
                "result": []
            }))
            .unwrap(),
            json!([])
        );
    }

    #[tokio::test]
    async fn disconnected_client_does_not_wait_for_an_event() {
        let client = WsClient::new(
            "ws://example.invalid/api/websocket".to_owned(),
            "dummy-token".to_owned(),
        );
        assert_eq!(client.connection_state(), ConnectionState::Disconnected);
        assert!(matches!(
            client.next_event().await,
            Err(TransportError::Disconnected(_))
        ));
    }

    #[test]
    fn ids_are_positive_and_monotonic() {
        let client = WsClient::new(
            "ws://example.invalid/api/websocket".to_owned(),
            "dummy-token".to_owned(),
        );
        assert_eq!(client.allocate_id().unwrap(), 1);
        assert_eq!(client.allocate_id().unwrap(), 2);
    }

    #[test]
    fn debug_redacts_the_token() {
        let client = WsClient::new(
            "ws://example.invalid/api/websocket".to_owned(),
            "dummy-token".to_owned(),
        );
        let debug = format!("{client:?}");
        assert!(!debug.contains("dummy-token"));
        assert!(debug.contains("<redacted>"));
    }

    // --- Lot B ---

    #[test]
    fn lot_b_full_command_queue_is_queue_full_not_timeout() {
        let error = command_queue_full_error("call_service");
        assert!(
            matches!(error, TransportError::QueueFull(_)),
            "full queue must be QueueFull, got {error:?}"
        );
        assert!(
            !matches!(error, TransportError::Timeout(_)),
            "full queue must never masquerade as a ViCare timeout"
        );
        assert!(error.to_string().contains("call_service"));
    }

    #[test]
    fn lot_b_reader_filter_drops_non_hestia_events_but_keeps_inputs() {
        let state_changed = |entity_id: &str| {
            json!({
                "type": "event",
                "event": {
                    "event_type": "state_changed",
                    "data": {
                        "entity_id": entity_id,
                        "old_state": null,
                        "new_state": null
                    }
                }
            })
        };
        for relevant in [
            "sensor.thermo_1_temperature",
            "climate.vitrocrossal_300_cu3a_heating",
            "input_datetime.hestia_heartbeat",
            // Self-published entities stay allowed at the reader; the
            // mode-specific drop happens in the runtime.
            "sensor.gaz_kwh_hier",
            "sensor.consigne_chauffage_salon",
        ] {
            let event = parse_event(&state_changed(relevant))
                .unwrap()
                .unwrap_or_else(|| panic!("reader must keep {relevant}"));
            assert!(event_is_relevant(&event), "reader must keep {relevant}");
        }
        for irrelevant in ["light.salon", "sensor.unrelated", "media_player.tv"] {
            // Dropped at parse time, before decode_state runs (Lot C).
            assert!(
                parse_event(&state_changed(irrelevant)).unwrap().is_none(),
                "reader must drop {irrelevant} before the broadcast channel"
            );
            // The broadcast-boundary whitelist agrees.
            let event = HaEvent {
                entity_id: irrelevant.to_owned(),
                old_state: None,
                new_state: None,
                command: None,
            };
            assert!(!event_is_relevant(&event));
        }
        // hestia_command events always pass.
        let command = parse_event(&json!({
            "type": "event",
            "event": {"event_type": "hestia_command", "data": {"action": "ecs_boost_1h"}}
        }))
        .unwrap()
        .expect("hestia_command events always parse to an event");
        assert!(event_is_relevant(&command));
    }

    #[test]
    fn lot_b_dispatch_event_filters_irrelevant_entities_from_the_channel() {
        let (sender, mut receiver) = broadcast::channel(8);
        let irrelevant = json!({
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {"entity_id": "light.salon", "old_state": null, "new_state": null}
            }
        });
        dispatch_event(&sender, &irrelevant);
        assert!(
            receiver.try_recv().is_err(),
            "irrelevant entity reached the broadcast channel"
        );

        let relevant = json!({
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {
                    "entity_id": "sensor.thermo_1_temperature",
                    "old_state": null,
                    "new_state": null
                }
            }
        });
        dispatch_event(&sender, &relevant);
        assert!(receiver.try_recv().is_ok());

        // Parse failures still reach the runtime as errors.
        dispatch_event(
            &sender,
            &json!({"type": "event", "event": {"event_type": "state_changed", "data": {}}}),
        );
        match receiver.try_recv() {
            Ok(Err(_)) => {}
            other => panic!("expected a parse error envelope, got {other:?}"),
        }
    }

    // --- Lot C ---

    #[test]
    fn lot_c_state_changed_is_dropped_before_state_decoding() {
        // A malformed state payload would fail decode_state; an irrelevant
        // entity must be dropped before that decode ever runs.
        let malformed_irrelevant = json!({
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {
                    "entity_id": "light.salon",
                    "old_state": null,
                    "new_state": {"entity_id": "light.salon", "state": "on"}
                }
            }
        });
        assert!(
            matches!(parse_state_event(&malformed_irrelevant), Ok(None)),
            "irrelevant entity must be dropped before decode_state"
        );

        // The same malformed payload on a Hestia input still fails loudly.
        let malformed_relevant = json!({
            "type": "event",
            "event": {
                "event_type": "state_changed",
                "data": {
                    "entity_id": "sensor.thermo_1_temperature",
                    "old_state": null,
                    "new_state": {"entity_id": "sensor.thermo_1_temperature", "state": "18.5"}
                }
            }
        });
        assert!(parse_state_event(&malformed_relevant).is_err());

        // Relevant input entities and the WS heartbeat helper still decode.
        for entity_id in [
            "sensor.thermo_1_temperature",
            "input_datetime.hestia_heartbeat",
        ] {
            let event = parse_state_event(&json!({
                "type": "event",
                "event": {
                    "event_type": "state_changed",
                    "data": {
                        "entity_id": entity_id,
                        "old_state": null,
                        "new_state": {
                            "entity_id": entity_id,
                            "state": "18.5",
                            "attributes": {}
                        }
                    }
                }
            }))
            .unwrap()
            .unwrap_or_else(|| panic!("{entity_id} must pass the reader filter"));
            assert_eq!(event.entity_id, entity_id);
            assert_eq!(event.new_state.unwrap().state, "18.5");
        }

        // Blacklisted entities are not inputs either.
        assert!(matches!(
            parse_state_event(&json!({
                "type": "event",
                "event": {
                    "event_type": "state_changed",
                    "data": {
                        "entity_id": "binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump",
                        "old_state": null,
                        "new_state": null
                    }
                }
            })),
            Ok(None)
        ));

        // Protocol errors survive the early drop.
        assert!(parse_state_event(&json!({
            "type": "event",
            "event": {"event_type": "state_changed", "data": {}}
        }))
        .is_err());
    }

    #[test]
    fn dynamic_filter_accepts_configured_humidity_entities() {
        // An overridden HESTIA_CHAMBRE_HUMIDITY_ENTITY must pass the reader
        // filter even though it is not in the static whitelist.
        let entities = OptionalEntities {
            chambre_humidity_entity: Some("sensor.custom_rh".to_owned()),
            salon_humidity_entity: Some("sensor.thermo_2_humidity".to_owned()),
            ..OptionalEntities::default()
        };
        let state_changed = |entity_id: &str| {
            json!({
                "type": "event",
                "event": {
                    "event_type": "state_changed",
                    "data": {
                        "entity_id": entity_id,
                        "old_state": null,
                        "new_state": {
                            "entity_id": entity_id,
                            "state": "55.5",
                            "attributes": {}
                        }
                    }
                }
            })
        };

        // Without configuration the custom entity is dropped before decode.
        assert!(super::parse_state_event(
            &state_changed("sensor.custom_rh"),
            &OptionalEntities::default()
        )
        .unwrap()
        .is_none());

        // With the overridden id configured, the event decodes and reaches
        // the broadcast channel.
        let event = super::parse_state_event(&state_changed("sensor.custom_rh"), &entities)
            .unwrap()
            .expect("configured humidity entity must pass the reader filter");
        assert_eq!(event.entity_id, "sensor.custom_rh");
        assert_eq!(event.new_state.as_ref().unwrap().state, "55.5");
        assert!(super::event_is_relevant(&event, &entities));

        let (sender, mut receiver) = broadcast::channel(8);
        super::dispatch_event(&sender, &state_changed("sensor.custom_rh"), &entities);
        assert!(receiver.try_recv().is_ok());
        super::dispatch_event(
            &sender,
            &state_changed("sensor.thermo_2_humidity"),
            &entities,
        );
        assert!(receiver.try_recv().is_ok());

        // Unconfigured entities stay dropped even with options present.
        super::dispatch_event(&sender, &state_changed("sensor.unrelated_rh"), &entities);
        assert!(receiver.try_recv().is_err());
        assert!(
            super::parse_state_event(&state_changed("light.salon"), &entities)
                .unwrap()
                .is_none()
        );
    }

    #[tokio::test]
    async fn lot_b_handshake_subscribes_hestia_command_before_state_changed() {
        // In-process HA websocket stub: verifies the real subscription order
        // on the wire, not just the message constructors.
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let listener = tokio::net::TcpListener::from_std(listener).unwrap();

        let server = tokio::spawn(async move {
            let (stream, _) = listener.accept().await.unwrap();
            let mut socket = tokio_tungstenite::accept_async(stream).await.unwrap();
            socket
                .send(Message::Text(r#"{"type":"auth_required"}"#.into()))
                .await
                .unwrap();
            let auth = socket.next().await.unwrap().unwrap();
            let auth: Value =
                serde_json::from_str(&auth.into_text().unwrap()).expect("auth frame is JSON");
            assert_eq!(auth["type"], "auth");
            socket
                .send(Message::Text(r#"{"type":"auth_ok"}"#.into()))
                .await
                .unwrap();

            let first = socket.next().await.unwrap().unwrap();
            let first: Value =
                serde_json::from_str(&first.into_text().unwrap()).expect("subscribe frame is JSON");
            assert_eq!(first["type"], "subscribe_events");
            assert_eq!(
                first["event_type"], "hestia_command",
                "the quiet hestia_command subscription must be sent FIRST"
            );
            let first_id = first["id"].as_u64().unwrap();
            socket
                .send(Message::Text(
                    json!({"id": first_id, "type": "result", "success": true, "result": null})
                        .to_string(),
                ))
                .await
                .unwrap();

            let second = socket.next().await.unwrap().unwrap();
            let second: Value = serde_json::from_str(&second.into_text().unwrap())
                .expect("subscribe frame is JSON");
            assert_eq!(
                second["event_type"], "state_changed",
                "state_changed must be subscribed SECOND"
            );
            let second_id = second["id"].as_u64().unwrap();
            socket
                .send(Message::Text(
                    json!({"id": second_id, "type": "result", "success": true, "result": null})
                        .to_string(),
                ))
                .await
                .unwrap();
            // Hold the socket open briefly so connect() completes cleanly.
            tokio::time::sleep(Duration::from_millis(50)).await;
        });

        let client = WsClient::new(
            format!("ws://{address}/api/websocket"),
            "dummy-token".to_owned(),
        );
        client.connect().await.expect("handshake must succeed");
        assert_eq!(client.connection_state(), ConnectionState::Connected);
        server.await.unwrap();
        client.disconnect().await.ok();
    }
}
