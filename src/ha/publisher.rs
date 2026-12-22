//! MQTT discovery and state publication for the Hestia daemon.
//!
//! The pure planning and command-parsing functions in this module do not perform
//! I/O.  [`MqttDiscoveryPublisher`] deliberately leaves polling its
//! [`rumqttc::EventLoop`] to the caller, which keeps construction and tests away
//! from a broker.

use async_trait::async_trait;
use rumqttc::{
    AsyncClient, Event, EventLoop, LastWill, MqttOptions, Outgoing, Packet, Publish, QoS, Transport,
};
use serde_json::{Map, Value};
use std::fmt;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;
use thiserror::Error;
use tokio::sync::mpsc;

use crate::config::Config;
use crate::domain::types::{DomainEvent, SensorValue};

pub const AVAILABILITY_TOPIC: &str = "hestia/availability";
pub const COMMAND_FILTER: &str = "hestia/cmd/#";
pub const COMMAND_TOPIC_PREFIX: &str = "hestia/cmd";
pub const DEFAULT_DISCOVERY_PREFIX: &str = "homeassistant";
pub const DEFAULT_BASE_TOPIC: &str = "hestia";
pub const DEFAULT_SHADOW_PREFIX: &str = "hestia_shadow_";
pub const DEVICE_ID: &str = "hestia_daemon";
pub const DEVICE_NAME: &str = "Hestia Daemon";

/// The canonical Home Assistant entity and its MQTT discovery metadata.
///
/// `entity_id` is the canonical `<domain>.<object_id>` identifier.  The
/// domain and object ID are retained separately because they are used in
/// discovery and state topics.  `unique_id` is never generated randomly; when
/// it is omitted, [`stable_unique_id`] derives a deterministic namespaced ID.
/// `attributes` contains default attributes merged into each JSON attributes
/// publication, with the latest [`SensorValue`] attributes taking precedence.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorDefinition {
    pub entity_id: String,
    pub unique_id: String,
    pub domain: String,
    pub object_id: String,
    pub name: String,
    pub unit: Option<String>,
    pub device_class: Option<String>,
    pub state_class: Option<String>,
    pub icon: Option<String>,
    pub attributes: Map<String, Value>,
}

impl Default for SensorDefinition {
    fn default() -> Self {
        Self {
            entity_id: String::new(),
            unique_id: String::new(),
            domain: "sensor".to_owned(),
            object_id: String::new(),
            name: String::new(),
            unit: None,
            device_class: None,
            state_class: None,
            icon: None,
            attributes: Map::new(),
        }
    }
}

impl SensorDefinition {
    /// Build a definition from a canonical entity ID and an explicit stable
    /// unique ID.  Use [`SensorDefinition::try_new`] when invalid input must be
    /// reported instead of retained for later validation.
    pub fn new(
        entity_id: impl Into<String>,
        unique_id: impl Into<String>,
        name: impl Into<String>,
    ) -> Self {
        let definition = Self {
            entity_id: entity_id.into(),
            unique_id: unique_id.into(),
            name: name.into(),
            ..Self::default()
        };
        definition.normalized()
    }

    /// Build a definition with a deterministic unique ID derived from the
    /// canonical entity ID.
    pub fn from_entity_id(entity_id: impl Into<String>, name: impl Into<String>) -> Self {
        let entity_id = entity_id.into();
        let unique_id = stable_unique_id(&entity_id);
        Self::new(entity_id, unique_id, name)
    }

    /// Fallible counterpart to [`SensorDefinition::new`].
    pub fn try_new(
        entity_id: impl Into<String>,
        unique_id: impl Into<String>,
        name: impl Into<String>,
    ) -> Result<Self, PublishError> {
        let definition = Self::new(entity_id, unique_id, name);
        validate_definition(&definition)?;
        Ok(definition)
    }

    pub fn with_unique_id(mut self, unique_id: impl Into<String>) -> Self {
        self.unique_id = unique_id.into();
        self.normalized()
    }

    pub fn with_unit(mut self, unit: impl Into<String>) -> Self {
        self.unit = Some(unit.into());
        self
    }

    /// Home Assistant calls this field `unit_of_measurement` in discovery
    /// JSON; this alias makes that terminology available to callers too.
    pub fn with_unit_of_measurement(self, unit: impl Into<String>) -> Self {
        self.with_unit(unit)
    }

    pub fn with_device_class(mut self, device_class: impl Into<String>) -> Self {
        self.device_class = Some(device_class.into());
        self
    }

    pub fn with_state_class(mut self, state_class: impl Into<String>) -> Self {
        self.state_class = Some(state_class.into());
        self
    }

    pub fn with_icon(mut self, icon: impl Into<String>) -> Self {
        self.icon = Some(icon.into());
        self
    }

    pub fn with_attribute(mut self, key: impl Into<String>, value: impl Into<Value>) -> Self {
        self.attributes.insert(key.into(), value.into());
        self
    }

    pub fn with_attributes(mut self, attributes: Map<String, Value>) -> Self {
        self.attributes = attributes;
        self
    }

    /// Return a copy with the object ID prefixed for a shadow helper.  The
    /// unique ID is derived from the shadow object ID with the Hestia
    /// namespace, so it is deterministic across republishes and distinct from
    /// the canonical entity's derived identity.  Applying the same prefix twice
    /// is idempotent.
    pub fn with_shadow_prefix(self, prefix: &str) -> Self {
        let mut definition = self.normalized();
        if prefix.is_empty() || definition.object_id.starts_with(prefix) {
            return definition;
        }
        let canonical_object_id = definition.object_id.clone();
        definition.object_id = format!("{prefix}{canonical_object_id}");
        definition.entity_id = format!("{}.{}", definition.domain, definition.object_id);
        definition.unique_id = if prefix.starts_with("hestia_") {
            format!("{prefix}{canonical_object_id}")
        } else {
            format!("hestia_{prefix}{canonical_object_id}")
        };
        definition
    }

    /// Apply the optional publication shadow policy without changing the
    /// cached canonical definition used to match latest sensor values.
    pub fn for_publish(&self, config: &MqttConfig) -> Self {
        let definition = self.normalized();
        match &config.shadow_prefix {
            Some(prefix) if !prefix.is_empty() => definition.with_shadow_prefix(prefix),
            _ => definition,
        }
    }

    /// The full canonical entity ID, including its domain.
    pub fn canonical_entity_id(&self) -> String {
        if let Some((domain, object_id)) = entity_parts(&self.entity_id) {
            return format!("{domain}.{object_id}");
        }
        if !self.domain.is_empty() && !self.object_id.is_empty() {
            return format!("{}.{}", self.domain, self.object_id);
        }
        self.entity_id.clone()
    }

    /// Home Assistant's `default_entity_id` must be the full entity ID, not
    /// just the object ID.
    pub fn default_entity_id(&self) -> String {
        self.canonical_entity_id()
    }

    fn normalized(&self) -> Self {
        let mut definition = self.clone();
        if let Some((domain, object_id)) = entity_parts(&definition.entity_id) {
            definition.domain = domain.to_owned();
            definition.object_id = object_id.to_owned();
        } else if !definition.domain.is_empty() && !definition.object_id.is_empty() {
            definition.entity_id = format!("{}.{}", definition.domain, definition.object_id);
        }
        if definition.unique_id.is_empty() {
            definition.unique_id = stable_unique_id(&definition.entity_id);
        }
        definition
    }
}

/// Derive the contract's stable `hestia_<object_id>` unique ID without using
/// randomness or wall-clock state.  The domain is deliberately not included.
pub fn stable_unique_id(entity_id: &str) -> String {
    let object_id = match entity_parts(entity_id) {
        Some((_, object_id)) => object_id.to_owned(),
        None => entity_id.replace('.', "_"),
    };
    if object_id.is_empty() {
        "hestia".to_owned()
    } else {
        format!("hestia_{object_id}")
    }
}

fn entity_parts(entity_id: &str) -> Option<(&str, &str)> {
    let (domain, object_id) = entity_id.split_once('.')?;
    if domain.is_empty()
        || object_id.is_empty()
        || object_id.contains('.')
        || domain.chars().any(char::is_whitespace)
        || object_id.chars().any(char::is_whitespace)
        || domain.contains(['/', '#', '+'])
        || object_id.contains(['/', '#', '+'])
    {
        return None;
    }
    Some((domain, object_id))
}

fn validate_definition(definition: &SensorDefinition) -> Result<SensorDefinition, PublishError> {
    let normalized = definition.normalized();
    let Some((domain, object_id)) = entity_parts(&normalized.entity_id) else {
        return Err(PublishError::InvalidEntityId(normalized.entity_id.clone()));
    };
    if normalized.domain != domain || normalized.object_id != object_id {
        return Err(PublishError::InvalidEntityId(normalized.entity_id.clone()));
    }
    if normalized.unique_id.is_empty() {
        return Err(PublishError::InvalidEntityId(normalized.entity_id.clone()));
    }
    Ok(normalized)
}

/// A single ordered MQTT publication.  Payloads are UTF-8 strings because
/// states, discovery documents, availability, and JSON attributes are all
/// textual in the Hestia protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PublishedMessage {
    pub topic: String,
    pub payload: String,
    pub retain: bool,
}

impl PublishedMessage {
    pub fn new(topic: impl Into<String>, payload: impl Into<String>, retain: bool) -> Self {
        Self {
            topic: topic.into(),
            payload: payload.into(),
            retain,
        }
    }
}

#[derive(Debug, Error)]
pub enum PublishError {
    #[error("MQTT client error: {0}")]
    Client(Box<rumqttc::ClientError>),
    #[error("MQTT connection error: {0}")]
    Connection(Box<rumqttc::ConnectionError>),
    #[error("could not serialize MQTT payload: {0}")]
    Serialization(#[from] serde_json::Error),
    #[error("invalid canonical entity_id `{0}`")]
    InvalidEntityId(String),
    #[error("duplicate unique_id `{0}` across canonical entities")]
    DuplicateUniqueId(String),
    #[error("unique_id for canonical entity `{0}` changed between publications")]
    UniqueIdChanged(String),
    #[error("retained command rejected on `{0}`")]
    RetainedCommand(String),
    #[error("unknown Hestia command `{0}`")]
    UnknownCommand(String),
    #[error("invalid Hestia command payload: {0}")]
    InvalidCommand(String),
    #[error("the domain event channel is closed")]
    EventChannelClosed,
    #[error("the MQTT event loop is unavailable or already running")]
    EventLoopUnavailable,
    #[error("rustls support is not enabled in this build")]
    TlsUnavailable,
    #[error("the MQTT publisher is disconnected")]
    Disconnected,
}

impl From<rumqttc::ClientError> for PublishError {
    fn from(error: rumqttc::ClientError) -> Self {
        Self::Client(Box::new(error))
    }
}

impl From<rumqttc::ConnectionError> for PublishError {
    fn from(error: rumqttc::ConnectionError) -> Self {
        Self::Connection(Box::new(error))
    }
}

/// The publishing boundary used by the runtime and by deterministic tests.
#[async_trait]
pub trait StatePublisher: Send + Sync {
    async fn publish_sensor(
        &self,
        definition: &SensorDefinition,
        value: &SensorValue,
    ) -> Result<(), PublishError>;
    async fn republish_all(&self) -> Result<(), PublishError>;
    async fn set_availability(&self, online: bool) -> Result<(), PublishError>;
    async fn graceful_disconnect(&self) -> Result<(), PublishError>;
}

/// MQTT and discovery-topic configuration.  No connection is opened by this
/// value or by [`mqtt_options`].
#[derive(Clone, PartialEq, Eq)]
pub struct MqttConfig {
    pub host: String,
    pub port: u16,
    pub client_id: String,
    pub username: Option<String>,
    pub password: Option<String>,
    pub discovery_prefix: String,
    pub base_topic: String,
    pub shadow_prefix: Option<String>,
    pub use_tls: bool,
}

impl fmt::Debug for MqttConfig {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("MqttConfig")
            .field("host", &self.host)
            .field("port", &self.port)
            .field("client_id", &self.client_id)
            .field("username", &self.username.as_ref().map(|_| "<redacted>"))
            .field("password", &self.password.as_ref().map(|_| "<redacted>"))
            .field("discovery_prefix", &self.discovery_prefix)
            .field("base_topic", &self.base_topic)
            .field("shadow_prefix", &self.shadow_prefix)
            .field("use_tls", &self.use_tls)
            .finish()
    }
}

impl Default for MqttConfig {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_owned(),
            port: 1883,
            client_id: "hestiad".to_owned(),
            username: None,
            password: None,
            discovery_prefix: DEFAULT_DISCOVERY_PREFIX.to_owned(),
            base_topic: DEFAULT_BASE_TOPIC.to_owned(),
            shadow_prefix: None,
            use_tls: false,
        }
    }
}

impl MqttConfig {
    pub fn new(host: impl Into<String>, port: u16) -> Self {
        Self {
            host: host.into(),
            port,
            ..Self::default()
        }
    }

    pub fn with_credentials(
        mut self,
        username: impl Into<String>,
        password: impl Into<String>,
    ) -> Self {
        self.username = Some(username.into());
        self.password = Some(password.into());
        self
    }

    pub fn with_client_id(mut self, client_id: impl Into<String>) -> Self {
        self.client_id = client_id.into();
        self
    }

    pub fn with_discovery_prefix(mut self, prefix: impl Into<String>) -> Self {
        self.discovery_prefix = prefix.into();
        self
    }

    pub fn with_base_topic(mut self, prefix: impl Into<String>) -> Self {
        self.base_topic = prefix.into();
        self
    }

    pub fn with_shadow_prefix(mut self, prefix: impl Into<String>) -> Self {
        self.shadow_prefix = Some(prefix.into());
        self
    }

    pub fn without_shadow_prefix(mut self) -> Self {
        self.shadow_prefix = None;
        self
    }

    pub fn with_tls(mut self, use_tls: bool) -> Self {
        self.use_tls = use_tls;
        self
    }

    pub fn with_rustls(self) -> Self {
        self.with_tls(true)
    }
}

impl From<&Config> for MqttConfig {
    fn from(config: &Config) -> Self {
        Self {
            host: config.mqtt_host.clone(),
            port: config.mqtt_port,
            username: config.mqtt_username.clone(),
            password: config.mqtt_password.clone(),
            shadow_prefix: if config.publish_shadow_prefix && !config.shadow_prefix.is_empty() {
                Some(config.shadow_prefix.clone())
            } else {
                None
            },
            use_tls: config.mqtt_tls,
            ..Self::default()
        }
    }
}

/// Build rumqttc options without polling the event loop or opening a socket.
/// The LWT is retained so an unexpected disconnect is visible to Home
/// Assistant.  TLS uses rumqttc's rustls platform-root configuration when the
/// crate feature is enabled; unsupported TLS is an error, never a silent TCP
/// fallback.
pub fn mqtt_options(config: &MqttConfig) -> Result<MqttOptions, PublishError> {
    let mut options = MqttOptions::new(config.client_id.clone(), config.host.clone(), config.port);
    options.set_keep_alive(Duration::from_secs(30));
    options.set_clean_session(true);
    options.set_max_packet_size(1024 * 1024, 1024 * 1024);
    options.set_last_will(LastWill::new(
        AVAILABILITY_TOPIC,
        b"offline".to_vec(),
        QoS::AtLeastOnce,
        true,
    ));

    match (&config.username, &config.password) {
        (Some(username), Some(password)) => {
            options.set_credentials(username.clone(), password.clone());
        }
        (Some(username), None) => {
            options.set_credentials(username.clone(), "");
        }
        (None, Some(password)) => {
            options.set_credentials("", password.clone());
        }
        (None, None) => {}
    }

    if config.use_tls {
        #[cfg(feature = "mqtt-rustls")]
        options.set_transport(Transport::tls_with_default_config());
        #[cfg(not(feature = "mqtt-rustls"))]
        return Err(PublishError::TlsUnavailable);
    } else {
        options.set_transport(Transport::Tcp);
    }
    Ok(options)
}

fn trimmed_prefix(prefix: &str) -> &str {
    prefix.trim_matches('/')
}

fn join_topic(prefix: &str, suffix: &str) -> String {
    let prefix = trimmed_prefix(prefix);
    let suffix = suffix.trim_matches('/');
    match (prefix.is_empty(), suffix.is_empty()) {
        (true, true) => String::new(),
        (true, false) => suffix.to_owned(),
        (false, true) => prefix.to_owned(),
        (false, false) => format!("{prefix}/{suffix}"),
    }
}

pub fn discovery_topic(definition: &SensorDefinition, config: &MqttConfig) -> String {
    let definition = definition.for_publish(config);
    join_topic(
        &config.discovery_prefix,
        &format!("{}/{}/config", definition.domain, definition.object_id),
    )
}

pub fn state_topic(definition: &SensorDefinition, config: &MqttConfig) -> String {
    let definition = definition.for_publish(config);
    join_topic(
        &config.base_topic,
        &format!("state/{}", definition.object_id),
    )
}

pub fn attributes_topic(definition: &SensorDefinition, config: &MqttConfig) -> String {
    let definition = definition.for_publish(config);
    join_topic(
        &config.base_topic,
        &format!("attributes/{}", definition.object_id),
    )
}

pub fn availability_message(online: bool) -> PublishedMessage {
    PublishedMessage::new(
        AVAILABILITY_TOPIC,
        if online { "online" } else { "offline" },
        true,
    )
}

fn device_payload() -> Value {
    serde_json::json!({
        "identifiers": [DEVICE_ID],
        "name": DEVICE_NAME,
    })
}

/// Build the retained Home Assistant discovery document for one sensor.
pub fn discovery_message_with_config(
    definition: &SensorDefinition,
    config: &MqttConfig,
) -> PublishedMessage {
    let definition = definition.for_publish(config);
    let state_topic = state_topic(&definition, config);
    let attributes_topic = attributes_topic(&definition, config);
    let mut payload = Map::new();
    payload.insert("name".to_owned(), Value::String(definition.name.clone()));
    payload.insert(
        "unique_id".to_owned(),
        Value::String(definition.unique_id.clone()),
    );
    payload.insert(
        "object_id".to_owned(),
        Value::String(definition.object_id.clone()),
    );
    payload.insert(
        "default_entity_id".to_owned(),
        Value::String(definition.default_entity_id()),
    );
    payload.insert("state_topic".to_owned(), Value::String(state_topic));
    payload.insert(
        "json_attributes_topic".to_owned(),
        Value::String(attributes_topic),
    );
    payload.insert(
        "availability_topic".to_owned(),
        Value::String(AVAILABILITY_TOPIC.to_owned()),
    );
    payload.insert(
        "payload_available".to_owned(),
        Value::String("online".to_owned()),
    );
    payload.insert(
        "payload_not_available".to_owned(),
        Value::String("offline".to_owned()),
    );
    if definition.domain == "binary_sensor" {
        payload.insert("payload_on".to_owned(), Value::String("on".to_owned()));
        payload.insert("payload_off".to_owned(), Value::String("off".to_owned()));
    }
    payload.insert("device".to_owned(), device_payload());
    if let Some(unit) = &definition.unit {
        payload.insert(
            "unit_of_measurement".to_owned(),
            Value::String(unit.clone()),
        );
    }
    if let Some(device_class) = &definition.device_class {
        payload.insert(
            "device_class".to_owned(),
            Value::String(device_class.clone()),
        );
    }
    if let Some(state_class) = &definition.state_class {
        payload.insert("state_class".to_owned(), Value::String(state_class.clone()));
    }
    if let Some(icon) = &definition.icon {
        payload.insert("icon".to_owned(), Value::String(icon.clone()));
    }
    PublishedMessage::new(
        discovery_topic(&definition, config),
        Value::Object(payload).to_string(),
        true,
    )
}

pub fn discovery_message(definition: &SensorDefinition) -> PublishedMessage {
    discovery_message_with_config(definition, &MqttConfig::default())
}

fn state_messages_with_config(
    definition: &SensorDefinition,
    value: &SensorValue,
    config: &MqttConfig,
) -> Vec<PublishedMessage> {
    let definition = definition.for_publish(config);
    let mut attributes = definition.attributes.clone();
    for (key, value) in &value.attributes {
        attributes.insert(key.clone(), value.clone());
    }
    let state = if definition.domain == "binary_sensor" {
        normalize_binary_state(&value.value)
    } else {
        value.value.clone()
    };
    vec![
        PublishedMessage::new(state_topic(&definition, config), state, true),
        PublishedMessage::new(
            attributes_topic(&definition, config),
            Value::Object(attributes).to_string(),
            true,
        ),
    ]
}

fn normalize_binary_state(value: &str) -> String {
    match value.trim().to_ascii_lowercase().as_str() {
        "1" | "true" | "on" | "open" | "active" => "on".to_owned(),
        "0" | "false" | "off" | "closed" | "inactive" => "off".to_owned(),
        _ => value.to_owned(),
    }
}

/// Produce the complete startup/ConnAck republication plan without I/O.
///
/// The order is contractual: retained `online`, every retained discovery
/// document in definition order, then each latest state followed by its JSON
/// attributes.  If a value occurs more than once, its last value wins.
pub fn republish_plan_with_config(
    definitions: &[SensorDefinition],
    latest: &[SensorValue],
    config: &MqttConfig,
) -> Vec<PublishedMessage> {
    let definitions: Vec<SensorDefinition> = definitions
        .iter()
        .map(SensorDefinition::normalized)
        .collect();
    let mut plan = Vec::new();
    plan.push(availability_message(true));
    for definition in &definitions {
        plan.push(discovery_message_with_config(definition, config));
    }
    for definition in &definitions {
        let canonical = definition.canonical_entity_id();
        if let Some(value) = latest
            .iter()
            .rev()
            .find(|value| value.entity_id == canonical || value.entity_id == definition.entity_id)
        {
            plan.extend(state_messages_with_config(definition, value, config));
        }
    }
    plan
}

/// Pure default-topic republication plan, exposed for deterministic tests.
pub fn republish_plan(
    definitions: &[SensorDefinition],
    latest: &[SensorValue],
) -> Vec<PublishedMessage> {
    republish_plan_with_config(definitions, latest, &MqttConfig::default())
}

#[derive(Debug, Default)]
struct CoreState {
    definitions: Vec<SensorDefinition>,
    latest: Vec<SensorValue>,
}

impl CoreState {
    fn upsert_definition(
        &mut self,
        definition: SensorDefinition,
        config: &MqttConfig,
    ) -> Result<(), PublishError> {
        let canonical = definition.canonical_entity_id();
        let published = definition.for_publish(config);
        let published_canonical = published.canonical_entity_id();
        for existing in &self.definitions {
            let existing_canonical = existing.canonical_entity_id();
            if existing_canonical == canonical && existing.unique_id != definition.unique_id {
                return Err(PublishError::UniqueIdChanged(canonical));
            }
            let existing_published = existing.for_publish(config);
            if existing_published.unique_id == published.unique_id
                && existing_published.canonical_entity_id() != published_canonical
            {
                return Err(PublishError::DuplicateUniqueId(published.unique_id));
            }
        }
        if let Some(existing) = self
            .definitions
            .iter_mut()
            .find(|existing| existing.canonical_entity_id() == canonical)
        {
            *existing = definition;
        } else {
            self.definitions.push(definition);
        }
        Ok(())
    }

    fn upsert_value(&mut self, value: SensorValue) {
        if let Some(existing) = self
            .latest
            .iter_mut()
            .find(|existing| existing.entity_id == value.entity_id)
        {
            *existing = value;
        } else {
            self.latest.push(value);
        }
    }

    fn plan(&self, config: &MqttConfig) -> Vec<PublishedMessage> {
        republish_plan_with_config(&self.definitions, &self.latest, config)
    }
}

fn lock_unpoisoned<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    match mutex.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    }
}

/// Queue every message without blocking the caller. `try_publish` never
/// awaits channel capacity; a full or closed request queue must not stall the
/// daemon's event loop. Every message is still attempted and each failure is
/// logged; the first failure is returned so callers do not treat dropped
/// states as published (the next ConnAck republishes the latest cached state).
fn send_messages(client: &AsyncClient, messages: &[PublishedMessage]) -> Result<(), PublishError> {
    let mut first_error = None;
    for message in messages {
        if let Err(error) = client.try_publish(
            message.topic.clone(),
            QoS::AtLeastOnce,
            message.retain,
            message.payload.as_bytes().to_vec(),
        ) {
            tracing::warn!(
                %error,
                topic = %message.topic,
                "MQTT publish dropped (request queue full or closed)"
            );
            if first_error.is_none() {
                first_error = Some(error);
            }
        }
    }
    match first_error {
        Some(error) => Err(error.into()),
        None => Ok(()),
    }
}

/// An in-memory publisher that records every publication in call order and
/// counts graceful disconnects.  Clones share the same recording and cache.
pub struct FakePublisher {
    config: MqttConfig,
    core: Arc<Mutex<CoreState>>,
    messages: Arc<Mutex<Vec<PublishedMessage>>>,
    disconnects: Arc<AtomicUsize>,
    disconnect_requested: Arc<AtomicBool>,
}

impl Clone for FakePublisher {
    fn clone(&self) -> Self {
        Self {
            config: self.config.clone(),
            core: Arc::clone(&self.core),
            messages: Arc::clone(&self.messages),
            disconnects: Arc::clone(&self.disconnects),
            disconnect_requested: Arc::clone(&self.disconnect_requested),
        }
    }
}

impl fmt::Debug for FakePublisher {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("FakePublisher")
            .field("messages", &self.messages())
            .field("disconnects", &self.disconnect_count())
            .finish()
    }
}

impl Default for FakePublisher {
    fn default() -> Self {
        Self::with_config(MqttConfig::default())
    }
}

impl FakePublisher {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_config(config: MqttConfig) -> Self {
        Self {
            config,
            core: Arc::new(Mutex::new(CoreState::default())),
            messages: Arc::new(Mutex::new(Vec::new())),
            disconnects: Arc::new(AtomicUsize::new(0)),
            disconnect_requested: Arc::new(AtomicBool::new(false)),
        }
    }

    pub fn messages(&self) -> Vec<PublishedMessage> {
        lock_unpoisoned(&self.messages).clone()
    }

    pub fn published_messages(&self) -> Vec<PublishedMessage> {
        self.messages()
    }

    pub fn take_messages(&self) -> Vec<PublishedMessage> {
        std::mem::take(&mut *lock_unpoisoned(&self.messages))
    }

    pub fn disconnect_count(&self) -> usize {
        self.disconnects.load(Ordering::SeqCst)
    }

    pub fn disconnects(&self) -> usize {
        self.disconnect_count()
    }

    pub fn disconnect_requested(&self) -> bool {
        self.disconnect_requested.load(Ordering::SeqCst)
    }

    pub fn republish_plan(&self) -> Vec<PublishedMessage> {
        lock_unpoisoned(&self.core).plan(&self.config)
    }

    pub async fn publish_sensor(
        &self,
        definition: &SensorDefinition,
        value: &SensorValue,
    ) -> Result<(), PublishError> {
        let definition = validate_definition(definition)?;
        if value.entity_id != definition.canonical_entity_id() {
            return Err(PublishError::InvalidEntityId(value.entity_id.clone()));
        }
        let messages = state_messages_with_config(&definition, value, &self.config);
        {
            let mut core = lock_unpoisoned(&self.core);
            core.upsert_definition(definition, &self.config)?;
            core.upsert_value(value.clone());
        }
        lock_unpoisoned(&self.messages).extend(messages);
        Ok(())
    }

    pub async fn republish_all(&self) -> Result<(), PublishError> {
        let plan = self.republish_plan();
        lock_unpoisoned(&self.messages).extend(plan);
        Ok(())
    }

    pub async fn set_availability(&self, online: bool) -> Result<(), PublishError> {
        lock_unpoisoned(&self.messages).push(availability_message(online));
        Ok(())
    }

    pub async fn graceful_disconnect(&self) -> Result<(), PublishError> {
        if !self.disconnect_requested.swap(true, Ordering::SeqCst) {
            self.disconnects.fetch_add(1, Ordering::SeqCst);
        }
        // Deliberately do not publish offline: MQTT graceful DISCONNECT
        // suppresses the LWT, and publishing offline here would be a second,
        // different shutdown signal.
        Ok(())
    }
}

#[async_trait]
impl StatePublisher for FakePublisher {
    async fn publish_sensor(
        &self,
        definition: &SensorDefinition,
        value: &SensorValue,
    ) -> Result<(), PublishError> {
        FakePublisher::publish_sensor(self, definition, value).await
    }

    async fn republish_all(&self) -> Result<(), PublishError> {
        FakePublisher::republish_all(self).await
    }

    async fn set_availability(&self, online: bool) -> Result<(), PublishError> {
        FakePublisher::set_availability(self, online).await
    }

    async fn graceful_disconnect(&self) -> Result<(), PublishError> {
        FakePublisher::graceful_disconnect(self).await
    }
}

/// Return whether a topic belongs to the command subscription.
pub fn is_command_topic(topic: &str) -> bool {
    topic == COMMAND_TOPIC_PREFIX
        || topic
            .strip_prefix(COMMAND_TOPIC_PREFIX)
            .is_some_and(|rest| rest.starts_with('/'))
}

/// Parse and validate one incoming command without performing I/O.
///
/// Retained commands are rejected before their payload is interpreted.  This
/// prevents a retained command from being executed again after a broker or
/// Home Assistant restart.
pub fn parse_command(
    topic: &str,
    payload: &[u8],
    retain: bool,
) -> Result<Option<DomainEvent>, PublishError> {
    if !is_command_topic(topic) {
        return Ok(None);
    }
    if retain {
        tracing::warn!(topic = %topic, "rejecting retained Hestia command");
        return Err(PublishError::RetainedCommand(topic.to_owned()));
    }
    let payload = std::str::from_utf8(payload)
        .map_err(|error| PublishError::InvalidCommand(error.to_string()))?
        .trim();
    // The UI contract permits either a textual payload or an empty payload
    // with the command as the final topic segment.  Non-empty payloads remain
    // authoritative and are never inferred from the topic.
    let command = if payload.is_empty() {
        match topic
            .strip_prefix(COMMAND_TOPIC_PREFIX)
            .and_then(|rest| rest.strip_prefix('/'))
        {
            Some(command) => command,
            None => payload,
        }
    } else {
        payload
    };
    let event = match command {
        "ecs_boost_1h" => DomainEvent::EcsBoost1h,
        "ecs_boost_cancel" => DomainEvent::EcsBoostCancel,
        "rearm_trv_lock" => DomainEvent::RearmTrvLock,
        other => {
            tracing::warn!(topic = %topic, "rejecting unknown Hestia command");
            return Err(PublishError::UnknownCommand(other.to_owned()));
        }
    };
    Ok(Some(event))
}

/// Dispatch a valid command to the domain event channel.  The return value is
/// `false` for unrelated topics and `true` after an accepted event is queued.
pub async fn dispatch_command(
    sender: &mpsc::Sender<DomainEvent>,
    topic: &str,
    payload: &[u8],
    retain: bool,
) -> Result<bool, PublishError> {
    match parse_command(topic, payload, retain)? {
        Some(event) => {
            sender
                .send(event)
                .await
                .map_err(|_| PublishError::EventChannelClosed)?;
            Ok(true)
        }
        None => Ok(false),
    }
}

/// MQTT Home Assistant discovery publisher.
///
/// `new` only creates rumqttc's client and event loop.  Call [`run`](Self::run)
/// in a task, or take the event loop with [`new_with_eventloop`](Self::new_with_eventloop)
/// and call [`run_with_eventloop`](Self::run_with_eventloop).  No constructor or
/// test in this module polls a real broker implicitly.
pub struct MqttDiscoveryPublisher {
    client: AsyncClient,
    config: MqttConfig,
    core: Arc<Mutex<CoreState>>,
    command_tx: mpsc::Sender<DomainEvent>,
    eventloop: Arc<Mutex<Option<EventLoop>>>,
    disconnect_requested: Arc<AtomicBool>,
    connected: Arc<AtomicBool>,
    republishing: Arc<AtomicBool>,
    republish_needed: Arc<AtomicBool>,
    publish_lock: Arc<tokio::sync::Mutex<()>>,
}

impl Clone for MqttDiscoveryPublisher {
    fn clone(&self) -> Self {
        Self {
            client: self.client.clone(),
            config: self.config.clone(),
            core: Arc::clone(&self.core),
            command_tx: self.command_tx.clone(),
            eventloop: Arc::clone(&self.eventloop),
            disconnect_requested: Arc::clone(&self.disconnect_requested),
            connected: Arc::clone(&self.connected),
            republishing: Arc::clone(&self.republishing),
            republish_needed: Arc::clone(&self.republish_needed),
            publish_lock: Arc::clone(&self.publish_lock),
        }
    }
}

impl fmt::Debug for MqttDiscoveryPublisher {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("MqttDiscoveryPublisher")
            .field("config", &self.config)
            .field("disconnect_requested", &self.disconnect_requested())
            .finish()
    }
}

impl MqttDiscoveryPublisher {
    pub fn new(
        config: MqttConfig,
        definitions: Vec<SensorDefinition>,
        command_tx: mpsc::Sender<DomainEvent>,
    ) -> Result<Self, PublishError> {
        let options = mqtt_options(&config)?;
        let (client, eventloop) = AsyncClient::new(options, 1024);
        Self::from_parts(client, eventloop, config, definitions, command_tx)
    }

    /// Construct around caller-supplied rumqttc parts.  This is useful for
    /// embedders that configure the client themselves; it still does not poll
    /// the supplied event loop.
    pub fn from_parts(
        client: AsyncClient,
        eventloop: EventLoop,
        config: MqttConfig,
        definitions: Vec<SensorDefinition>,
        command_tx: mpsc::Sender<DomainEvent>,
    ) -> Result<Self, PublishError> {
        let mut core = CoreState::default();
        for definition in &definitions {
            core.upsert_definition(validate_definition(definition)?, &config)?;
        }
        Ok(Self {
            client,
            config,
            core: Arc::new(Mutex::new(core)),
            command_tx,
            eventloop: Arc::new(Mutex::new(Some(eventloop))),
            disconnect_requested: Arc::new(AtomicBool::new(false)),
            connected: Arc::new(AtomicBool::new(false)),
            republishing: Arc::new(AtomicBool::new(false)),
            republish_needed: Arc::new(AtomicBool::new(false)),
            publish_lock: Arc::new(tokio::sync::Mutex::new(())),
        })
    }

    pub fn from_config(
        config: &Config,
        definitions: Vec<SensorDefinition>,
        command_tx: mpsc::Sender<DomainEvent>,
    ) -> Result<Self, PublishError> {
        Self::new(MqttConfig::from(config), definitions, command_tx)
    }

    /// Construct a publisher and hand its event loop to the caller explicitly.
    pub fn new_with_eventloop(
        config: MqttConfig,
        definitions: Vec<SensorDefinition>,
        command_tx: mpsc::Sender<DomainEvent>,
    ) -> Result<(Self, EventLoop), PublishError> {
        let publisher = Self::new(config, definitions, command_tx)?;
        let eventloop = publisher
            .take_eventloop()
            .ok_or(PublishError::EventLoopUnavailable)?;
        Ok((publisher, eventloop))
    }

    pub fn config(&self) -> &MqttConfig {
        &self.config
    }

    pub fn client(&self) -> AsyncClient {
        self.client.clone()
    }

    pub fn disconnect_requested(&self) -> bool {
        self.disconnect_requested.load(Ordering::SeqCst)
    }

    /// Whether the broker has acknowledged a connection and no disconnect or
    /// transport error has been seen since.
    pub fn is_connected(&self) -> bool {
        self.connected.load(Ordering::Acquire)
    }

    pub fn take_eventloop(&self) -> Option<EventLoop> {
        lock_unpoisoned(&self.eventloop).take()
    }

    pub fn republish_plan(&self) -> Vec<PublishedMessage> {
        lock_unpoisoned(&self.core).plan(&self.config)
    }

    pub async fn publish_sensor(
        &self,
        definition: &SensorDefinition,
        value: &SensorValue,
    ) -> Result<(), PublishError> {
        let definition = validate_definition(definition)?;
        if value.entity_id != definition.canonical_entity_id() {
            return Err(PublishError::InvalidEntityId(value.entity_id.clone()));
        }
        // Always cache the latest definition and value so the next ConnAck
        // republishes fresh state, even while the broker connection is down.
        {
            let mut core = lock_unpoisoned(&self.core);
            core.upsert_definition(definition.clone(), &self.config)?;
            core.upsert_value(value.clone());
        }
        if !self.connected.load(Ordering::Acquire) {
            // Not connected: CoreState caches the value for the next ConnAck.
            return Ok(());
        }
        let messages = state_messages_with_config(&definition, value, &self.config);
        let _guard = self.publish_lock.lock().await;
        send_messages(&self.client, &messages)
    }

    pub async fn republish_all(&self) -> Result<(), PublishError> {
        let _guard = self.publish_lock.lock().await;
        let plan = self.republish_plan();
        send_messages(&self.client, &plan)
    }

    pub async fn set_availability(&self, online: bool) -> Result<(), PublishError> {
        let _guard = self.publish_lock.lock().await;
        send_messages(&self.client, &[availability_message(online)])
    }

    pub async fn graceful_disconnect(&self) -> Result<(), PublishError> {
        if self.disconnect_requested.swap(true, Ordering::SeqCst) {
            return Ok(());
        }
        self.connected.store(false, Ordering::Release);
        // Only queue rumqttc's DISCONNECT request.  In particular, do not call
        // set_availability(false), since a graceful MQTT disconnect suppresses
        // the LWT and must not emit an additional offline publication.
        if let Err(error) = self.client.disconnect().await {
            self.disconnect_requested.store(false, Ordering::SeqCst);
            return Err(error.into());
        }
        Ok(())
    }

    pub async fn handle_command(
        &self,
        topic: &str,
        payload: &[u8],
        retain: bool,
    ) -> Result<bool, PublishError> {
        dispatch_command(&self.command_tx, topic, payload, retain).await
    }

    pub async fn handle_incoming_publish(&self, publish: &Publish) -> Result<bool, PublishError> {
        self.handle_command(&publish.topic, publish.payload.as_ref(), publish.retain)
            .await
    }

    /// Spawn a detached task that republishes the full discovery/state plan
    /// and restores the command subscription. This is deliberately NOT
    /// awaited from the event loop: awaiting `republish_all()` inside
    /// `handle_event` self-deadlocks because the republish queues requests
    /// onto the same event loop that is blocked waiting for it.
    fn spawn_republish(&self) {
        // Record the need BEFORE claiming the running flag so a ConnAck
        // arriving while a previous republish is finishing is never lost.
        self.republish_needed.store(true, Ordering::Release);
        if self.republishing.swap(true, Ordering::AcqRel) {
            // A previous republish is still running; its loop picks up the
            // pending need, so piling on a duplicate task is unnecessary.
            return;
        }
        let publisher = self.clone();
        tokio::spawn(async move {
            loop {
                while publisher.republish_needed.swap(false, Ordering::AcqRel) {
                    if let Err(error) = publisher.republish_and_subscribe().await {
                        tracing::warn!(%error, "MQTT republish after ConnAck failed");
                    }
                }
                publisher.republishing.store(false, Ordering::Release);
                // Boundary re-check: a ConnAck that landed between the last
                // `republish_needed` swap and clearing `republishing` set the
                // flag again but saw the running flag held, so no new task
                // was spawned. Re-acquire the flag and loop to cover that
                // request (never losing try_subscribe on a clean session);
                // if another task claimed it first, that task handles it.
                if !publisher.republish_needed.load(Ordering::Acquire) {
                    break;
                }
                if publisher.republishing.swap(true, Ordering::AcqRel) {
                    break;
                }
            }
        });
    }

    /// Acquire the publish lock, emit the full republish plan, and restore
    /// the command subscription for the new clean session.
    async fn republish_and_subscribe(&self) -> Result<(), PublishError> {
        let _guard = self.publish_lock.lock().await;
        let plan = self.republish_plan();
        send_messages(&self.client, &plan)?;
        self.client
            .try_subscribe(COMMAND_FILTER, QoS::AtLeastOnce)?;
        Ok(())
    }

    /// Handle one rumqttc event without polling the network.  The first
    /// ConnAck is the startup trigger; every ConnAck spawns exactly one
    /// detached republish task and restores the command subscription for the
    /// new clean session.
    async fn handle_event(&self, event: Event) -> Result<bool, PublishError> {
        match event {
            Event::Incoming(Packet::ConnAck(_)) => {
                self.connected.store(true, Ordering::Release);
                if !self.disconnect_requested() {
                    self.spawn_republish();
                }
            }
            Event::Incoming(Packet::Publish(publish)) => {
                if is_command_topic(&publish.topic) {
                    if let Err(error) = self.handle_incoming_publish(&publish).await {
                        tracing::warn!(%error, "Hestia command rejected");
                    }
                }
            }
            Event::Outgoing(Outgoing::Disconnect) => {
                self.connected.store(false, Ordering::Release);
                return Ok(false);
            }
            _ => {}
        }
        Ok(true)
    }

    /// Poll the internally held event loop until graceful disconnect or until
    /// rumqttc's request channel closes.  The first ConnAck is startup; there
    /// is deliberately no publication before that acknowledgement.
    pub async fn run(&self) -> Result<(), PublishError> {
        let eventloop = self
            .take_eventloop()
            .ok_or(PublishError::EventLoopUnavailable)?;
        self.run_with_eventloop(eventloop).await
    }

    /// Poll a caller-supplied event loop.  Connection errors are logged and
    /// retried by rumqttc; command rejection never terminates the loop.
    pub async fn run_with_eventloop(&self, mut eventloop: EventLoop) -> Result<(), PublishError> {
        if self.disconnect_requested() {
            return Ok(());
        }
        loop {
            match eventloop.poll().await {
                Ok(event) => {
                    if !self.handle_event(event).await? {
                        break;
                    }
                }
                Err(rumqttc::ConnectionError::RequestsDone) => break,
                Err(error) => {
                    self.connected.store(false, Ordering::Release);
                    if self.disconnect_requested() {
                        break;
                    }
                    tracing::warn!(%error, "MQTT event loop error; rumqttc will reconnect");
                    tokio::time::sleep(Duration::from_millis(100)).await;
                }
            }
        }
        Ok(())
    }
}

#[async_trait]
impl StatePublisher for MqttDiscoveryPublisher {
    async fn publish_sensor(
        &self,
        definition: &SensorDefinition,
        value: &SensorValue,
    ) -> Result<(), PublishError> {
        MqttDiscoveryPublisher::publish_sensor(self, definition, value).await
    }

    async fn republish_all(&self) -> Result<(), PublishError> {
        MqttDiscoveryPublisher::republish_all(self).await
    }

    async fn set_availability(&self, online: bool) -> Result<(), PublishError> {
        MqttDiscoveryPublisher::set_availability(self, online).await
    }

    async fn graceful_disconnect(&self) -> Result<(), PublishError> {
        MqttDiscoveryPublisher::graceful_disconnect(self).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::{DomainEvent, SensorValue};
    use serde_json::Value;
    use tokio::sync::mpsc;

    fn definition(entity_id: &str, unique_id: &str) -> SensorDefinition {
        SensorDefinition::new(entity_id, unique_id, "Test sensor")
    }

    fn payload_json(message: &PublishedMessage) -> Value {
        serde_json::from_str(&message.payload).unwrap()
    }

    fn drain_requests(eventloop: &mut EventLoop) -> Vec<rumqttc::Request> {
        // clean() only moves queued requests into the public pending queue; it
        // does not connect or poll the network.
        eventloop.clean();
        eventloop.pending.drain(..).collect()
    }

    fn publish_topics(requests: &[rumqttc::Request]) -> Vec<&str> {
        requests
            .iter()
            .filter_map(|request| match request {
                rumqttc::Request::Publish(publish) => Some(publish.topic.as_str()),
                _ => None,
            })
            .collect()
    }

    fn config_with_flags(mqtt_tls: &str, publish_shadow_prefix: &str) -> Config {
        Config::from_lookup(|key| match key {
            "HA_URL" => Some("http://127.0.0.1:8123".to_owned()),
            "HA_TOKEN" => Some("dummy-token".to_owned()),
            "MQTT_HOST" => Some("127.0.0.1".to_owned()),
            "MQTT_TLS" => Some(mqtt_tls.to_owned()),
            "HESTIA_PUBLISH_SHADOW_PREFIX" => Some(publish_shadow_prefix.to_owned()),
            _ => None,
        })
        .unwrap()
    }

    #[test]
    fn republish_plan_orders_availability_discovery_then_latest_states() {
        let definitions = vec![
            definition("sensor.alpha", "hestia_alpha"),
            definition("binary_sensor.beta", "hestia_beta"),
        ];
        let latest = vec![
            SensorValue::new("sensor.alpha", "21.5").with_attribute("source", "test"),
            SensorValue::new("binary_sensor.beta", "off"),
        ];

        let plan = republish_plan(&definitions, &latest);
        let topics: Vec<&str> = plan.iter().map(|message| message.topic.as_str()).collect();
        assert_eq!(
            topics,
            vec![
                "hestia/availability",
                "homeassistant/sensor/alpha/config",
                "homeassistant/binary_sensor/beta/config",
                "hestia/state/alpha",
                "hestia/attributes/alpha",
                "hestia/state/beta",
                "hestia/attributes/beta",
            ]
        );
        assert!(plan.iter().all(|message| message.retain));
        assert_eq!(plan[0].payload, "online");
        assert_eq!(plan[3].payload, "21.5");
        assert_eq!(payload_json(&plan[4])["source"], "test");
        assert_eq!(payload_json(&plan[6]), serde_json::json!({}));
    }

    #[test]
    fn discovery_uses_stable_unique_id_and_full_default_entity_id() {
        let definitions = vec![definition("sensor.alpha", "stable-alpha-id")];
        let plan = republish_plan(&definitions, &[]);
        let discovery = payload_json(&plan[1]);

        assert_eq!(discovery["unique_id"], "stable-alpha-id");
        assert_eq!(discovery["default_entity_id"], "sensor.alpha");
        assert_eq!(discovery["name"], "Test sensor");
        assert_eq!(discovery["device"]["name"], "Hestia Daemon");
        assert_eq!(discovery["availability_topic"], "hestia/availability");
        assert!(discovery["json_attributes_topic"].is_string());

        let again = republish_plan(&definitions, &[]);
        assert_eq!(plan[1], again[1]);
    }

    #[test]
    fn binary_discovery_and_states_use_explicit_on_off_payloads() {
        let definition = definition("binary_sensor.beta", "hestia_beta");
        let latest = vec![SensorValue::new("binary_sensor.beta", "true")];
        let plan = republish_plan(&[definition], &latest);
        let discovery = payload_json(&plan[1]);
        assert_eq!(discovery["payload_on"], "on");
        assert_eq!(discovery["payload_off"], "off");
        assert_eq!(plan[2].payload, "on");
    }

    #[test]
    fn shadow_names_keep_the_full_shadow_entity_id() {
        let shadow = definition("sensor.hestia_shadow_alpha", "hestia_shadow_alpha");
        let plan = republish_plan(&[shadow], &[]);
        let discovery = payload_json(&plan[1]);

        assert_eq!(
            plan[1].topic,
            "homeassistant/sensor/hestia_shadow_alpha/config"
        );
        assert_eq!(discovery["default_entity_id"], "sensor.hestia_shadow_alpha");
        assert_eq!(discovery["unique_id"], "hestia_shadow_alpha");
    }

    #[test]
    fn retained_commands_are_rejected_and_accepted_payloads_map_to_events() {
        assert!(matches!(
            parse_command("hestia/cmd/ecs", b"ecs_boost_1h", true),
            Err(PublishError::RetainedCommand(_))
        ));
        assert_eq!(
            parse_command("hestia/cmd/ecs", b"ecs_boost_1h", false).unwrap(),
            Some(DomainEvent::EcsBoost1h)
        );
        assert_eq!(
            parse_command("hestia/cmd/ecs", b"ecs_boost_cancel", false).unwrap(),
            Some(DomainEvent::EcsBoostCancel)
        );
        assert_eq!(
            parse_command("hestia/cmd/trv", b"rearm_trv_lock", false).unwrap(),
            Some(DomainEvent::RearmTrvLock)
        );
        assert_eq!(
            parse_command("other/topic", b"ecs_boost_1h", false).unwrap(),
            None
        );
        assert!(parse_command("hestia/cmd/ecs", b"not_a_command", false).is_err());
    }

    #[tokio::test]
    async fn command_dispatch_sends_only_accepted_non_retained_events() {
        let (sender, mut receiver) = mpsc::channel(4);
        assert!(
            dispatch_command(&sender, "hestia/cmd/ecs", b"ecs_boost_1h", false)
                .await
                .unwrap()
        );
        assert!(
            dispatch_command(&sender, "hestia/cmd/ecs", b"ecs_boost_cancel", true)
                .await
                .is_err()
        );
        assert_eq!(receiver.recv().await.unwrap(), DomainEvent::EcsBoost1h);
        assert!(receiver.try_recv().is_err());
    }

    #[tokio::test]
    async fn fake_graceful_disconnect_records_no_offline_publication() {
        let fake = FakePublisher::default();
        fake.set_availability(true).await.unwrap();
        fake.graceful_disconnect().await.unwrap();

        assert_eq!(fake.disconnect_count(), 1);
        assert!(fake
            .messages()
            .iter()
            .all(|message| message.payload != "offline"));
    }

    #[test]
    fn mqtt_options_have_a_retained_offline_lwt_and_tcp_default() {
        let options = mqtt_options(&MqttConfig::new("127.0.0.1", 1883)).unwrap();
        let will = options.last_will().unwrap();
        assert_eq!(will.topic, "hestia/availability");
        assert_eq!(will.message.as_ref(), b"offline");
        assert!(will.retain);
        assert!(matches!(options.transport(), rumqttc::Transport::Tcp));
    }

    #[test]
    fn contract_topics_and_derived_unique_id_are_locked() {
        let definition = SensorDefinition::from_entity_id("sensor.alpha", "Alpha");
        assert_eq!(definition.unique_id, "hestia_alpha");
        let plan = republish_plan(&[definition], &[SensorValue::new("sensor.alpha", "42")]);
        let discovery = payload_json(&plan[1]);
        assert_eq!(discovery["state_topic"], "hestia/state/alpha");
        assert_eq!(
            discovery["json_attributes_topic"],
            "hestia/attributes/alpha"
        );
        assert_eq!(plan[2].topic, "hestia/state/alpha");
        assert_eq!(plan[3].topic, "hestia/attributes/alpha");
    }

    #[test]
    fn documented_command_topic_accepts_an_empty_payload() {
        assert_eq!(
            parse_command("hestia/cmd/ecs_boost_1h", b"", false).unwrap(),
            Some(DomainEvent::EcsBoost1h)
        );
        assert!(matches!(
            parse_command("hestia/cmd/ecs_boost_1h", b"", true),
            Err(PublishError::RetainedCommand(_))
        ));
        assert_eq!(
            parse_command("hestia/cmd/ecs_boost_1h", b"rearm_trv_lock", false).unwrap(),
            Some(DomainEvent::RearmTrvLock)
        );
    }

    #[test]
    fn discovery_supports_optional_metadata_and_merged_attributes() {
        let definition = definition("sensor.alpha", "hestia_sensor_alpha")
            .with_unit("°C")
            .with_device_class("temperature")
            .with_state_class("measurement")
            .with_icon("mdi:thermometer")
            .with_attribute("static", "default");
        let value = SensorValue::new("sensor.alpha", "21.5")
            .with_attribute("static", "override")
            .with_attribute("dynamic", 42);
        let plan = republish_plan(&[definition], &[value]);
        let discovery = payload_json(&plan[1]);

        assert_eq!(discovery["unit_of_measurement"], "°C");
        assert_eq!(discovery["device_class"], "temperature");
        assert_eq!(discovery["state_class"], "measurement");
        assert_eq!(discovery["icon"], "mdi:thermometer");
        assert_eq!(
            discovery["json_attributes_topic"],
            "hestia/attributes/alpha"
        );
        let attributes = payload_json(&plan[3]);
        assert_eq!(attributes["static"], "override");
        assert_eq!(attributes["dynamic"], 42);
    }

    #[test]
    fn config_mapping_honors_tls_and_shadow_publication_flags() {
        let disabled = MqttConfig::from(&config_with_flags("false", "false"));
        assert!(!disabled.use_tls);
        assert_eq!(disabled.shadow_prefix, None);

        let enabled = MqttConfig::from(&config_with_flags("true", "true"));
        assert!(enabled.use_tls);
        assert_eq!(enabled.shadow_prefix.as_deref(), Some("hestia_shadow_"));
    }

    #[test]
    fn shadow_publication_has_stable_distinct_identity_and_full_entity_id() {
        let canonical = definition("sensor.alpha", "hestia_sensor_alpha");
        let shadow = canonical.clone().with_shadow_prefix(DEFAULT_SHADOW_PREFIX);
        assert_eq!(shadow.entity_id, "sensor.hestia_shadow_alpha");
        assert_eq!(shadow.unique_id, "hestia_shadow_alpha");
        assert_ne!(shadow.unique_id, canonical.unique_id);

        let coexisting = republish_plan(&[canonical.clone(), shadow.clone()], &[]);
        let coexisting_again = republish_plan(&[canonical.clone(), shadow.clone()], &[]);
        assert_eq!(coexisting, coexisting_again);
        assert_ne!(
            payload_json(&coexisting[1])["unique_id"],
            payload_json(&coexisting[2])["unique_id"]
        );

        let config = MqttConfig::default().with_shadow_prefix(DEFAULT_SHADOW_PREFIX);
        let latest = [SensorValue::new("sensor.alpha", "42")];
        let first = republish_plan_with_config(std::slice::from_ref(&canonical), &latest, &config);
        let second = republish_plan_with_config(&[canonical], &latest, &config);
        assert_eq!(first, second);
        let discovery = payload_json(&first[1]);
        assert_eq!(discovery["default_entity_id"], "sensor.hestia_shadow_alpha");
        assert_eq!(discovery["unique_id"], Value::String(shadow.unique_id));
        assert_eq!(
            first[1].topic,
            "homeassistant/sensor/hestia_shadow_alpha/config"
        );
        assert_eq!(first[2].topic, "hestia/state/hestia_shadow_alpha");
        assert_eq!(first[3].topic, "hestia/attributes/hestia_shadow_alpha");
    }

    /// Yield until the detached republish task spawned by `handle_event`
    /// has queued its requests onto the event loop, then drain them.
    async fn drain_after_spawn(eventloop: &mut EventLoop) -> Vec<rumqttc::Request> {
        for _ in 0..100 {
            tokio::task::yield_now().await;
            let requests = drain_requests(eventloop);
            if !requests.is_empty() {
                return requests;
            }
        }
        drain_requests(eventloop)
    }

    #[tokio::test]
    async fn connack_is_the_only_startup_republish_trigger() {
        let (sender, _receiver) = mpsc::channel(4);
        let definition = definition("sensor.alpha", "hestia_sensor_alpha");
        let publisher = MqttDiscoveryPublisher::new(
            MqttConfig::new("127.0.0.1", 1883),
            vec![definition.clone()],
            sender,
        )
        .unwrap();
        let mut eventloop = publisher.take_eventloop().unwrap();

        // While disconnected, publish_sensor only caches the latest value;
        // nothing is queued onto the event loop before the first ConnAck.
        assert!(!publisher.is_connected());
        publisher
            .publish_sensor(
                &definition,
                &SensorValue::new("sensor.alpha", "21.5").with_attribute("source", "test"),
            )
            .await
            .unwrap();
        assert!(drain_requests(&mut eventloop).is_empty());

        let connack = Event::Incoming(Packet::ConnAck(rumqttc::ConnAck::new(
            rumqttc::ConnectReturnCode::Success,
            false,
        )));
        publisher.handle_event(connack.clone()).await.unwrap();
        assert!(publisher.is_connected());
        let first = drain_after_spawn(&mut eventloop).await;
        assert_eq!(
            publish_topics(&first),
            vec![
                "hestia/availability",
                "homeassistant/sensor/alpha/config",
                "hestia/state/alpha",
                "hestia/attributes/alpha",
            ]
        );

        publisher.handle_event(connack).await.unwrap();
        let second = drain_after_spawn(&mut eventloop).await;
        assert_eq!(first, second);
    }

    #[tokio::test]
    async fn publish_sensor_offline_caches_latest_value_for_reconnect() {
        let (sender, _receiver) = mpsc::channel(4);
        let definition = definition("sensor.alpha", "hestia_sensor_alpha");
        let (publisher, eventloop) = MqttDiscoveryPublisher::new_with_eventloop(
            MqttConfig::new("127.0.0.1", 1883),
            vec![definition.clone()],
            sender,
        )
        .unwrap();
        drop(eventloop);

        // Disconnected: returns Ok without blocking, but still caches the
        // latest value so the next ConnAck republishes it.
        assert!(!publisher.is_connected());
        let result = publisher
            .publish_sensor(&definition, &SensorValue::new("sensor.alpha", "21.5"))
            .await;
        assert!(result.is_ok());
        assert!(publisher
            .republish_plan()
            .iter()
            .any(|message| message.topic == "hestia/state/alpha" && message.payload == "21.5"));
    }

    #[tokio::test]
    async fn try_publish_backpressure_does_not_block() {
        let (sender, _receiver) = mpsc::channel(4);
        let definition = definition("sensor.alpha", "hestia_sensor_alpha");
        // Channel capacity of 1 forces the queue-full path immediately.
        let options = mqtt_options(&MqttConfig::new("127.0.0.1", 1883)).unwrap();
        let (client, eventloop) = AsyncClient::new(options, 1);
        let publisher = MqttDiscoveryPublisher::from_parts(
            client,
            eventloop,
            MqttConfig::new("127.0.0.1", 1883),
            vec![definition.clone()],
            sender,
        )
        .unwrap();
        let mut eventloop = publisher.take_eventloop().unwrap();

        // Simulate a ConnAck so the publisher considers itself connected.
        let connack = Event::Incoming(Packet::ConnAck(rumqttc::ConnAck::new(
            rumqttc::ConnectReturnCode::Success,
            false,
        )));
        publisher.handle_event(connack).await.unwrap();
        // Let the spawned republish drain what it can into the capacity-1
        // queue; the rest are dropped by try_publish without blocking.
        let _ = drain_after_spawn(&mut eventloop).await;

        // Even with a full queue, publish_sensor returns promptly; the
        // dropped publish is reported as Err so the runtime does not cache
        // the state as published.
        let result = tokio::time::timeout(
            Duration::from_secs(2),
            publisher.publish_sensor(&definition, &SensorValue::new("sensor.alpha", "22.0")),
        )
        .await
        .expect("publish_sensor blocked on a full queue");
        assert!(result.is_err());
    }

    #[tokio::test]
    async fn second_connack_during_active_republish_triggers_follow_up() {
        let (sender, _receiver) = mpsc::channel(4);
        let definition = definition("sensor.alpha", "hestia_sensor_alpha");
        let publisher = MqttDiscoveryPublisher::new(
            MqttConfig::new("127.0.0.1", 1883),
            vec![definition.clone()],
            sender,
        )
        .unwrap();
        let mut eventloop = publisher.take_eventloop().unwrap();

        // Hold the publish lock so the first republish task stays active.
        let guard = publisher.publish_lock.lock().await;
        let connack = Event::Incoming(Packet::ConnAck(rumqttc::ConnAck::new(
            rumqttc::ConnectReturnCode::Success,
            false,
        )));
        publisher.handle_event(connack.clone()).await.unwrap();
        // Let the spawned task start, consume the first need, and block on
        // the held publish lock mid-republish.
        for _ in 0..10 {
            tokio::task::yield_now().await;
        }
        assert!(publisher.republishing.load(Ordering::Acquire));
        assert!(!publisher.republish_needed.load(Ordering::Acquire));

        // A second ConnAck during the active republish must set
        // republish_needed so the running task loops once more instead of
        // dropping the request.
        publisher.handle_event(connack).await.unwrap();
        assert!(publisher.republish_needed.load(Ordering::Acquire));
        drop(guard);

        // Collect requests until both republish rounds have queued their
        // plan and command subscription.
        let mut requests = Vec::new();
        for _ in 0..200 {
            tokio::task::yield_now().await;
            requests.extend(drain_requests(&mut eventloop));
            let subscribes = requests
                .iter()
                .filter(|request| matches!(request, rumqttc::Request::Subscribe(_)))
                .count();
            if subscribes >= 2 && !publisher.republishing.load(Ordering::Acquire) {
                break;
            }
        }

        let subscribes = requests
            .iter()
            .filter(|request| matches!(request, rumqttc::Request::Subscribe(_)))
            .count();
        let availability = publish_topics(&requests)
            .iter()
            .filter(|topic| **topic == AVAILABILITY_TOPIC)
            .count();
        assert_eq!(
            subscribes, 2,
            "each ConnAck must restore the command subscription"
        );
        assert_eq!(
            availability, 2,
            "each ConnAck must trigger a full republish"
        );
    }

    #[test]
    fn colliding_canonical_and_shadow_unique_ids_are_rejected() {
        let canonical = definition("sensor.alpha", "shared-id");
        let shadow = definition("sensor.hestia_shadow_alpha", "shared-id");
        let (sender, _receiver) = mpsc::channel(1);
        let result = MqttDiscoveryPublisher::new(
            MqttConfig::new("127.0.0.1", 1883),
            vec![canonical, shadow],
            sender,
        );
        assert!(matches!(
            result,
            Err(PublishError::DuplicateUniqueId(id)) if id == "shared-id"
        ));
    }

    #[tokio::test]
    async fn mqtt_graceful_disconnect_queues_disconnect_without_offline() {
        let (sender, _receiver) = mpsc::channel(4);
        let publisher =
            MqttDiscoveryPublisher::new(MqttConfig::new("127.0.0.1", 1883), vec![], sender)
                .unwrap();
        publisher.graceful_disconnect().await.unwrap();
        let mut eventloop = publisher.take_eventloop().unwrap();
        let requests = drain_requests(&mut eventloop);

        assert!(requests
            .iter()
            .any(|request| matches!(request, rumqttc::Request::Disconnect(_))));
        assert!(!requests.iter().any(|request| matches!(
            request,
            rumqttc::Request::Publish(publish)
                if publish.topic == AVAILABILITY_TOPIC && publish.payload.as_ref() == b"offline"
        )));
    }
}
