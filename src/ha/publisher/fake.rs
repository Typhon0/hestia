//! In-memory recording StatePublisher used by deterministic tests.

use std::fmt;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use async_trait::async_trait;

use super::{
    availability_message, lock_unpoisoned, state_messages_with_config, validate_definition,
    CoreState, MqttConfig, PublishError, PublishedMessage, SensorDefinition, StatePublisher,
};
use crate::domain::types::SensorValue;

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

#[cfg(test)]
mod tests {
    use super::*;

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
}
