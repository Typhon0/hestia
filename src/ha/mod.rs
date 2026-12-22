//! Home Assistant and MQTT adapters.

use async_trait::async_trait;
use serde_json::Value;
use thiserror::Error;

pub mod decoder;
pub mod executor;
pub mod publisher;
pub mod rest_client;
pub mod ws_client;

pub use decoder::HaState;

#[derive(Debug, Clone, PartialEq)]
pub struct ServiceRequest {
    pub domain: String,
    pub service: String,
    pub entity_id: String,
    pub data: Value,
}

impl ServiceRequest {
    pub fn new(
        domain: impl Into<String>,
        service: impl Into<String>,
        entity_id: impl Into<String>,
        data: Value,
    ) -> Self {
        Self {
            domain: domain.into(),
            service: service.into(),
            entity_id: entity_id.into(),
            data,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnectionState {
    Connected,
    Disconnected,
    Closed,
}

impl ConnectionState {
    pub const fn can_use_rest_fallback(self) -> bool {
        matches!(self, Self::Disconnected | Self::Closed)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum TransportError {
    #[error("application-level service timeout: {0}")]
    Timeout(String),
    /// The frame never left the process: the websocket command queue was
    /// full. Distinct from [`TransportError::Timeout`] because no ViCare
    /// quota was consumed and no in-flight hold is justified.
    #[error("websocket command queue full: {0}")]
    QueueFull(String),
    #[error("websocket disconnected: {0}")]
    Disconnected(String),
    #[error("websocket closed: {0}")]
    Closed(String),
    #[error("transport error: {0}")]
    Network(String),
    #[error("invalid Home Assistant response: {0}")]
    InvalidResponse(String),
}

#[async_trait]
pub trait CommandTransport: Send + Sync {
    async fn call_service(&self, request: ServiceRequest) -> Result<(), TransportError>;
    fn connection_state(&self) -> ConnectionState;
}

#[async_trait]
pub trait HaClient: CommandTransport {
    async fn get_states(&self) -> Result<Vec<HaState>, TransportError>;
}
