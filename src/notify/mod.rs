//! Multi-channel notifications.
//!
//! Routing is deliberately separate from delivery.  In particular, shadow
//! evaluations can never reach a phone or Telegram, even when those channels
//! are configured for normal operation.  Tests use [`RecordingNotifier`] and
//! the pure routing inspection methods; no test needs a live service.

use crate::ha::{CommandTransport, ServiceRequest};
use async_trait::async_trait;
use serde_json::{json, Value};
use std::fmt;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;
use thiserror::Error;
use tokio::sync::mpsc;

pub use crate::config::TelegramConfig;
use crate::domain::types::Alert;
pub use crate::domain::types::Severity;

/// The default Home Assistant mobile notification service.
pub const DEFAULT_NOTIFY_SERVICE: &str = "notify.mobile_app_iphone_de_loic";
/// Alias kept explicit for callers that refer to the channel rather than the
/// Home Assistant service name.
pub const DEFAULT_HA_MOBILE_SERVICE: &str = DEFAULT_NOTIFY_SERVICE;

/// Timeout applied to every external HTTP notification request (Discord,
/// Telegram, HA REST fallback) so a hung webhook can never block forever.
pub const EXTERNAL_HTTP_TIMEOUT: Duration = Duration::from_secs(10);
/// Bounded queue capacity for external HTTP notification dispatch. When the
/// queue is full the notification is dropped with a warning rather than
/// blocking the caller.
pub const EXTERNAL_QUEUE_CAPACITY: usize = 64;

/// Delivery configuration for [`Notifier`].
///
/// `notify_services` contains complete HA service IDs, for example
/// `notify.mobile_app_iphone_de_loic`.  Discord and Telegram are optional.
/// `shadow_discord` is an independent opt-in: a configured Discord webhook is
/// not sufficient to send shadow evaluations to Discord.
#[derive(Clone, PartialEq, Eq)]
pub struct NotifierConfig {
    pub notify_services: Vec<String>,
    pub shadow_discord: bool,
    pub discord_webhook_url: Option<String>,
    pub telegram: Option<TelegramConfig>,
}

impl fmt::Debug for NotifierConfig {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("NotifierConfig")
            .field("notify_services", &self.notify_services)
            .field("shadow_discord", &self.shadow_discord)
            .field(
                "discord_webhook_url",
                &self.discord_webhook_url.as_ref().map(|_| "<redacted>"),
            )
            .field("telegram", &self.telegram)
            .finish()
    }
}

impl Default for NotifierConfig {
    fn default() -> Self {
        Self {
            notify_services: vec![DEFAULT_NOTIFY_SERVICE.to_owned()],
            shadow_discord: false,
            discord_webhook_url: None,
            telegram: None,
        }
    }
}

impl NotifierConfig {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_notify_services<I, S>(mut self, services: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        self.notify_services = services.into_iter().map(Into::into).collect();
        self
    }

    pub fn with_shadow_discord(mut self, enabled: bool) -> Self {
        self.shadow_discord = enabled;
        self
    }

    pub fn with_discord_webhook(mut self, url: impl Into<String>) -> Self {
        self.discord_webhook_url = Some(url.into());
        self
    }

    pub fn with_telegram(
        mut self,
        bot_token: impl Into<String>,
        chat_id: impl Into<String>,
    ) -> Self {
        self.telegram = Some(TelegramConfig {
            bot_token: bot_token.into(),
            chat_id: chat_id.into(),
        });
        self
    }

    /// Whether at least one HA mobile service is configured.
    pub fn has_ha_services(&self) -> bool {
        !self.notify_services.is_empty()
    }

    /// Whether the Discord channel is configured.
    pub fn has_discord(&self) -> bool {
        self.discord_webhook_url
            .as_ref()
            .is_some_and(|url| !url.trim().is_empty())
    }

    /// Whether both Telegram credentials are present.
    pub fn has_telegram(&self) -> bool {
        self.telegram
            .as_ref()
            .is_some_and(|telegram| !telegram.bot_token.is_empty() && !telegram.chat_id.is_empty())
    }
}

impl From<&crate::config::Config> for NotifierConfig {
    fn from(config: &crate::config::Config) -> Self {
        Self {
            notify_services: config.notify_services.clone(),
            shadow_discord: config.shadow_discord,
            discord_webhook_url: config.discord_webhook_url.clone(),
            telegram: config.telegram.clone(),
        }
    }
}

/// An error from one notification channel.
///
/// Errors intentionally contain channel and status information only.  URLs and
/// tokens are never included, since Discord URLs and Telegram tokens are
/// secrets.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[error("{0}")]
pub struct NotifyError(pub String);

impl NotifyError {
    pub fn new(message: impl Into<String>) -> Self {
        Self(message.into())
    }
}

/// Best-effort notification port used by the executor and runtime.
#[async_trait]
pub trait Notify: Send + Sync {
    async fn send(&self, alert: &Alert, shadow: bool) -> Result<(), NotifyError>;
}

/// The channels selected for one alert.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Routing {
    pub ha: bool,
    pub discord: bool,
    pub telegram: bool,
    pub log: bool,
}

impl Routing {
    pub const fn any(self) -> bool {
        self.ha || self.discord || self.telegram || self.log
    }
}

/// Select channels without performing I/O.
///
/// Critical and Warning use every configured HA service, Discord, and
/// Telegram. Info uses Discord plus the structured log. Every shadow alert is
/// log-only except for the explicit, prefixed Discord opt-in.
pub fn route_for(config: &NotifierConfig, severity: Severity, shadow: bool) -> Routing {
    if shadow {
        return Routing {
            ha: false,
            discord: config.shadow_discord && config.has_discord(),
            telegram: false,
            log: true,
        };
    }

    match severity {
        Severity::Critical | Severity::Warning => Routing {
            ha: config.has_ha_services(),
            discord: config.has_discord(),
            telegram: config.has_telegram(),
            log: false,
        },
        Severity::Info => Routing {
            ha: false,
            discord: config.has_discord(),
            telegram: false,
            log: true,
        },
    }
}

#[derive(Clone)]
struct HaHttpConfig {
    base_url: String,
    token: String,
}

/// One external HTTP notification handed to the bounded worker. The URL may
/// embed a secret (Telegram bot token) and is therefore never logged; only
/// the static `channel` label appears in diagnostics.
struct ExternalRequest {
    channel: &'static str,
    url: String,
    bearer_token: Option<String>,
    body: Value,
}

/// Real multi-channel notifier.
///
/// HA delivery can use the same [`CommandTransport`] as the executor, or an
/// explicitly configured HTTP base URL/token. Discord, Telegram, and the HA
/// REST fallback are dispatched through a bounded async worker so a hung
/// external webhook never blocks the daemon's event loop or WS heartbeats;
/// constructing this type never performs a request.
pub struct Notifier {
    config: NotifierConfig,
    ha_transport: Option<Arc<dyn CommandTransport>>,
    ha_http: Option<HaHttpConfig>,
    client: Option<reqwest::Client>,
    external_tx: Mutex<Option<mpsc::Sender<ExternalRequest>>>,
}

impl fmt::Debug for Notifier {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("Notifier")
            .field("config", &self.config)
            .field(
                "ha_transport",
                &self.ha_transport.as_ref().map(|_| "configured"),
            )
            .field("ha_http", &self.ha_http.as_ref().map(|_| "<redacted>"))
            .finish_non_exhaustive()
    }
}

impl Notifier {
    /// Construct a notifier without opening a connection.
    pub fn new(config: NotifierConfig) -> Self {
        Self {
            config,
            ha_transport: None,
            ha_http: None,
            client: reqwest::Client::builder()
                .timeout(EXTERNAL_HTTP_TIMEOUT)
                .use_rustls_tls()
                .redirect(reqwest::redirect::Policy::none())
                .build()
                .ok(),
            external_tx: Mutex::new(None),
        }
    }

    /// Construct a notifier using a HA command transport for mobile services.
    pub fn new_with_transport(
        config: NotifierConfig,
        transport: Arc<dyn CommandTransport>,
    ) -> Self {
        Self::new(config).with_transport(transport)
    }

    /// Build from the daemon's validated configuration.
    pub fn from_config(config: &crate::config::Config) -> Self {
        Self::new(NotifierConfig::from(config))
    }

    pub fn from_config_with_transport(
        config: &crate::config::Config,
        transport: Arc<dyn CommandTransport>,
    ) -> Self {
        Self::new_with_transport(NotifierConfig::from(config), transport)
    }

    pub fn with_transport(mut self, transport: Arc<dyn CommandTransport>) -> Self {
        self.ha_transport = Some(transport);
        self
    }

    pub fn with_ha_transport(self, transport: Arc<dyn CommandTransport>) -> Self {
        self.with_transport(transport)
    }

    /// Configure direct HA REST delivery for mobile notifications.
    pub fn with_ha_http(mut self, base_url: impl Into<String>, token: impl Into<String>) -> Self {
        self.ha_http = Some(HaHttpConfig {
            base_url: base_url.into(),
            token: token.into(),
        });
        self
    }

    pub fn config(&self) -> &NotifierConfig {
        &self.config
    }

    /// Inspect the route without delivering anything.
    pub fn routing_for(&self, alert: &Alert, shadow: bool) -> Routing {
        route_for(&self.config, alert.severity, shadow)
    }

    /// Format the Discord body, including the mandatory shadow marker.
    pub fn discord_text(&self, alert: &Alert, shadow: bool) -> String {
        let prefix = if shadow { "[SHADOW] " } else { "" };
        format!("{prefix}{}\n{}", alert.title, alert.message)
    }

    /// Format the Telegram body. Shadow alerts never call this delivery path.
    pub fn telegram_text(&self, alert: &Alert) -> String {
        format!("{}\n{}", alert.title, alert.message)
    }

    /// Inherent delivery method so callers need not import the trait solely
    /// for method syntax.
    pub async fn send(&self, alert: &Alert, shadow: bool) -> Result<(), NotifyError> {
        self.send_inner(alert, shadow).await
    }

    async fn send_inner(&self, alert: &Alert, shadow: bool) -> Result<(), NotifyError> {
        let routing = self.routing_for(alert, shadow);
        if routing.log {
            tracing::info!(
                alert.key = %alert.key,
                alert.severity = ?alert.severity,
                alert.title = %alert.title,
                alert.message = %alert.message,
                shadow,
                "notification"
            );
        }

        let mut first_error: Option<NotifyError> = None;
        if routing.ha {
            for service in &self.config.notify_services {
                if let Err(error) = self.send_ha(service, alert).await {
                    if first_error.is_none() {
                        first_error = Some(error);
                    }
                }
            }
        }
        if routing.discord {
            if let Err(error) = self.send_discord(alert, shadow) {
                if first_error.is_none() {
                    first_error = Some(error);
                }
            }
        }
        if routing.telegram {
            if let Err(error) = self.send_telegram(alert) {
                if first_error.is_none() {
                    first_error = Some(error);
                }
            }
        }

        match first_error {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    /// Return the worker sender, spawning the bounded external-HTTP worker on
    /// first use. Returns `None` when no HTTP client or no Tokio runtime is
    /// available; the caller turns that into a clean error.
    fn external_sender(&self) -> Option<mpsc::Sender<ExternalRequest>> {
        let client = self.client.clone()?;
        let mut guard = lock_mutex(&self.external_tx);
        if let Some(sender) = guard.as_ref() {
            return Some(sender.clone());
        }
        let handle = tokio::runtime::Handle::try_current().ok()?;
        let (sender, receiver) = mpsc::channel(EXTERNAL_QUEUE_CAPACITY);
        handle.spawn(run_external_worker(receiver, client));
        *guard = Some(sender.clone());
        Some(sender)
    }

    /// Enqueue one external HTTP notification without ever blocking. A full
    /// queue drops the notification with a warning and returns cleanly; a
    /// hung webhook therefore cannot stall the daemon's event loop.
    fn enqueue_external(&self, job: ExternalRequest) -> Result<(), NotifyError> {
        let Some(sender) = self.external_sender() else {
            return Err(NotifyError::new(
                "external notification HTTP worker is unavailable",
            ));
        };
        try_enqueue(&sender, job)
    }

    async fn send_ha(&self, service_id: &str, alert: &Alert) -> Result<(), NotifyError> {
        let (domain, service) = service_id
            .split_once('.')
            .ok_or_else(|| NotifyError::new(format!("invalid HA notify service `{service_id}`")))?;
        if domain.is_empty() || service.is_empty() {
            return Err(NotifyError::new(format!(
                "invalid HA notify service `{service_id}`"
            )));
        }
        let data = json!({
            "title": alert.title,
            "message": alert.message,
        });

        if let Some(transport) = &self.ha_transport {
            return transport
                .call_service(ServiceRequest::new(domain, service, "", data))
                .await
                .map_err(|error| NotifyError::new(format!("HA notification failed: {error}")));
        }

        let Some(http) = &self.ha_http else {
            return Err(NotifyError::new(
                "HA notification transport is not configured",
            ));
        };
        // HA REST fallback: external HTTP, dispatched through the bounded
        // worker like Discord and Telegram.
        let url = format!(
            "{}/api/services/{domain}/{service}",
            http.base_url.trim_end_matches('/')
        );
        self.enqueue_external(ExternalRequest {
            channel: "HA",
            url,
            bearer_token: Some(http.token.clone()),
            body: data,
        })
    }

    fn send_discord(&self, alert: &Alert, shadow: bool) -> Result<(), NotifyError> {
        let Some(url) = &self.config.discord_webhook_url else {
            return Ok(());
        };
        self.enqueue_external(ExternalRequest {
            channel: "Discord",
            url: url.clone(),
            bearer_token: None,
            body: json!({ "content": self.discord_text(alert, shadow) }),
        })
    }

    fn send_telegram(&self, alert: &Alert) -> Result<(), NotifyError> {
        let Some(telegram) = &self.config.telegram else {
            return Ok(());
        };
        // The token is necessarily part of Telegram's API URL. Never include
        // the URL or reqwest's URL-bearing error text in logs or errors.
        let url = format!(
            "https://api.telegram.org/bot{}/sendMessage",
            telegram.bot_token
        );
        self.enqueue_external(ExternalRequest {
            channel: "Telegram",
            url,
            bearer_token: None,
            body: json!({
                "chat_id": telegram.chat_id,
                "text": self.telegram_text(alert),
            }),
        })
    }
}

/// Non-blocking enqueue used by [`Notifier::enqueue_external`]. On a full
/// queue the notification is dropped with a `tracing::warn!` and `Ok(())` is
/// returned so the caller never hangs; a closed worker is a real error.
fn try_enqueue(
    sender: &mpsc::Sender<ExternalRequest>,
    job: ExternalRequest,
) -> Result<(), NotifyError> {
    match sender.try_send(job) {
        Ok(()) => Ok(()),
        Err(mpsc::error::TrySendError::Full(job)) => {
            tracing::warn!(
                channel = job.channel,
                "external notification queue full; dropping notification"
            );
            Ok(())
        }
        Err(mpsc::error::TrySendError::Closed(_)) => {
            Err(NotifyError::new("external notification worker is closed"))
        }
    }
}

/// Bounded external-HTTP worker: sequentially delivers queued Discord,
/// Telegram, and HA REST notifications with the client's 10 s timeout, so one
/// hung webhook delays only later notifications, never the caller. Delivery
/// errors are logged here; URLs and tokens are never included.
async fn run_external_worker(
    mut receiver: mpsc::Receiver<ExternalRequest>,
    client: reqwest::Client,
) {
    while let Some(job) = receiver.recv().await {
        let mut request = client.post(&job.url).json(&job.body);
        if let Some(token) = &job.bearer_token {
            request = request.bearer_auth(token);
        }
        let result = match request.send().await {
            Ok(response) if response.status().is_success() => Ok(()),
            Ok(response) => Err(NotifyError::new(format!(
                "{} notification returned HTTP {}",
                job.channel,
                response.status()
            ))),
            Err(error) => Err(http_error(job.channel, error)),
        };
        if let Err(error) = result {
            tracing::warn!(%error, channel = job.channel, "external notification delivery failed");
        }
    }
}

#[async_trait]
impl Notify for Notifier {
    async fn send(&self, alert: &Alert, shadow: bool) -> Result<(), NotifyError> {
        self.send_inner(alert, shadow).await
    }
}

fn http_error(channel: &str, error: reqwest::Error) -> NotifyError {
    match error.status() {
        Some(status) => NotifyError::new(format!("{channel} notification returned HTTP {status}")),
        None => NotifyError::new(format!("{channel} notification transport failed")),
    }
}

/// A cloneable, in-memory `Notify` implementation for deterministic tests.
/// Clones share the same recording buffer.
#[derive(Debug, Clone, Default)]
pub struct RecordingNotifier {
    pub sent: Arc<Mutex<Vec<(Alert, bool)>>>,
}

impl RecordingNotifier {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn sent(&self) -> Vec<(Alert, bool)> {
        lock_mutex(&self.sent).clone()
    }

    pub fn records(&self) -> Vec<(Alert, bool)> {
        self.sent()
    }

    pub fn len(&self) -> usize {
        lock_mutex(&self.sent).len()
    }

    pub fn is_empty(&self) -> bool {
        lock_mutex(&self.sent).is_empty()
    }

    pub fn clear(&self) {
        lock_mutex(&self.sent).clear();
    }

    pub async fn send(&self, alert: &Alert, shadow: bool) -> Result<(), NotifyError> {
        lock_mutex(&self.sent).push((alert.clone(), shadow));
        Ok(())
    }
}

#[async_trait]
impl Notify for RecordingNotifier {
    async fn send(&self, alert: &Alert, shadow: bool) -> Result<(), NotifyError> {
        RecordingNotifier::send(self, alert, shadow).await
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
    use crate::domain::types::Alert;

    fn alert(severity: Severity) -> Alert {
        Alert::new("test_alert", severity, "Test title", "Test message")
    }

    fn configured() -> NotifierConfig {
        NotifierConfig {
            notify_services: vec![
                "notify.mobile_app_iphone_de_loic".to_owned(),
                "notify.mobile_app_second_phone".to_owned(),
            ],
            shadow_discord: true,
            discord_webhook_url: Some("https://example.invalid/discord".to_owned()),
            telegram: Some(TelegramConfig {
                bot_token: "test-token".to_owned(),
                chat_id: "42".to_owned(),
            }),
        }
    }

    #[test]
    fn routes_critical_warning_info_and_shadow_without_network() {
        let notifier = Notifier::new(configured());

        let critical = notifier.routing_for(&alert(Severity::Critical), false);
        assert!(critical.ha);
        assert!(critical.discord);
        assert!(critical.telegram);
        assert!(!critical.log);

        let warning = notifier.routing_for(&alert(Severity::Warning), false);
        assert!(warning.ha);
        assert!(warning.discord);
        assert!(warning.telegram);
        assert!(!warning.log);

        let info = notifier.routing_for(&alert(Severity::Info), false);
        assert!(!info.ha);
        assert!(info.discord);
        assert!(!info.telegram);
        assert!(info.log);

        let shadow = notifier.routing_for(&alert(Severity::Critical), true);
        assert!(!shadow.ha);
        assert!(shadow.discord);
        assert!(!shadow.telegram);
        assert!(shadow.log);
        assert!(notifier
            .discord_text(&alert(Severity::Critical), true)
            .starts_with("[SHADOW]"));
    }

    #[test]
    fn shadow_never_routes_to_iphone_or_telegram_even_when_discord_is_disabled() {
        let mut config = configured();
        config.shadow_discord = false;
        let notifier = Notifier::new(config);
        for severity in [Severity::Info, Severity::Warning, Severity::Critical] {
            let route = notifier.routing_for(&alert(severity), true);
            assert!(!route.ha);
            assert!(!route.discord);
            assert!(!route.telegram);
            assert!(route.log);
        }
    }

    #[tokio::test]
    async fn recording_notifier_captures_alerts_and_shadow_flags() {
        let recorder = RecordingNotifier::default();
        recorder
            .send(&alert(Severity::Warning), false)
            .await
            .unwrap();
        recorder.send(&alert(Severity::Info), true).await.unwrap();

        let sent = recorder.sent();
        assert_eq!(sent.len(), 2);
        assert_eq!(sent[0].0.severity, Severity::Warning);
        assert!(!sent[0].1);
        assert_eq!(sent[1].0.severity, Severity::Info);
        assert!(sent[1].1);
    }

    // --- Lot B: bounded external HTTP worker ---

    fn external_job(channel: &'static str) -> ExternalRequest {
        ExternalRequest {
            channel,
            url: "https://example.invalid/hook".to_owned(),
            bearer_token: None,
            body: json!({"content": "test"}),
        }
    }

    #[test]
    fn lot_b_client_uses_ten_second_timeout_and_bounded_queue() {
        assert_eq!(EXTERNAL_HTTP_TIMEOUT, Duration::from_secs(10));
        assert_eq!(EXTERNAL_QUEUE_CAPACITY, 64);
        let notifier = Notifier::new(configured());
        assert!(
            notifier.client.is_some(),
            "reqwest client with rustls + timeout must build"
        );
    }

    #[tokio::test]
    async fn lot_b_enqueue_does_not_block_when_queue_is_full() {
        // Capacity 1, receiver held but never drained: the second enqueue
        // hits TrySendError::Full and must return cleanly and immediately.
        let (sender, receiver) = mpsc::channel::<ExternalRequest>(1);
        try_enqueue(&sender, external_job("Discord")).unwrap();
        let result = tokio::time::timeout(Duration::from_millis(50), async {
            try_enqueue(&sender, external_job("Discord"))
        })
        .await
        .expect("enqueue blocked on a full queue");
        assert!(result.is_ok(), "full queue must drop cleanly, not error");

        // A closed worker is a real error, still without blocking.
        drop(receiver);
        let closed = try_enqueue(&sender, external_job("Telegram"));
        assert!(closed.is_err());
    }

    #[tokio::test]
    async fn lot_b_hung_external_webhook_never_blocks_send() {
        // A listener that completes the TCP handshake but never answers HTTP.
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let config = NotifierConfig {
            notify_services: Vec::new(),
            shadow_discord: false,
            discord_webhook_url: Some(format!("http://{address}/hook")),
            telegram: None,
        };
        let notifier = Notifier::new(config);

        // send() only enqueues; the worker hangs on the silent server until
        // its own 10 s timeout. The caller must return immediately.
        let result = tokio::time::timeout(
            Duration::from_secs(2),
            notifier.send(&alert(Severity::Critical), false),
        )
        .await
        .expect("send blocked on a hung external webhook");
        assert!(result.is_ok(), "enqueue must succeed: {result:?}");
        drop(listener);
    }

    #[tokio::test]
    async fn lot_b_worker_delivers_queued_notification_to_local_server() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let listener = tokio::net::TcpListener::from_std(listener).unwrap();
        let (received_tx, received_rx) = tokio::sync::oneshot::channel::<String>();
        let server = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            let mut buffer = vec![0u8; 4096];
            let mut raw = Vec::new();
            loop {
                let read = stream.read(&mut buffer).await.unwrap();
                if read == 0 {
                    break;
                }
                raw.extend_from_slice(&buffer[..read]);
                if raw.windows(4).any(|window| window == b"\r\n\r\n") {
                    break;
                }
            }
            let request = String::from_utf8_lossy(&raw).into_owned();
            let body = r#"{"ok":true}"#;
            let response = format!(
                "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                body.len(),
                body
            );
            stream.write_all(response.as_bytes()).await.unwrap();
            let _ = received_tx.send(request);
        });

        let config = NotifierConfig {
            notify_services: Vec::new(),
            shadow_discord: false,
            discord_webhook_url: Some(format!("http://{address}/hook")),
            telegram: None,
        };
        let notifier = Notifier::new(config);
        notifier
            .send(&alert(Severity::Critical), false)
            .await
            .unwrap();

        let request = tokio::time::timeout(Duration::from_secs(5), received_rx)
            .await
            .expect("worker did not deliver the queued notification")
            .unwrap();
        assert!(
            request.contains("POST /hook"),
            "unexpected request: {request}"
        );
        assert!(
            !request.contains("[SHADOW]"),
            "live alert leaked shadow marker"
        );
        server.abort();
    }

    #[tokio::test]
    async fn lot_b_worker_does_not_follow_redirects_on_external_webhooks() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        // Redirect target: any connection here means the worker followed the
        // 302, which the disabled redirect policy must prevent.
        let target = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        target.set_nonblocking(true).unwrap();
        let target_address = target.local_addr().unwrap();
        let target = tokio::net::TcpListener::from_std(target).unwrap();

        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let listener = tokio::net::TcpListener::from_std(listener).unwrap();
        let (answered_tx, answered_rx) = tokio::sync::oneshot::channel::<()>();
        let server = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            let mut buffer = vec![0u8; 4096];
            let mut raw = Vec::new();
            loop {
                let read = stream.read(&mut buffer).await.unwrap();
                if read == 0 {
                    break;
                }
                raw.extend_from_slice(&buffer[..read]);
                if raw.windows(4).any(|window| window == b"\r\n\r\n") {
                    break;
                }
            }
            let request = String::from_utf8_lossy(&raw).into_owned();
            assert!(request.contains("POST /hook"), "unexpected: {request}");
            let response = format!(
                "HTTP/1.1 302 Found\r\n\
                 Location: http://{target_address}/redirected\r\n\
                 Content-Length: 0\r\n\
                 Connection: close\r\n\r\n"
            );
            stream.write_all(response.as_bytes()).await.unwrap();
            let _ = answered_tx.send(());
        });

        let config = NotifierConfig {
            notify_services: Vec::new(),
            shadow_discord: false,
            discord_webhook_url: Some(format!("http://{address}/hook")),
            telegram: None,
        };
        let notifier = Notifier::new(config);
        notifier
            .send(&alert(Severity::Critical), false)
            .await
            .unwrap();

        tokio::time::timeout(Duration::from_secs(5), answered_rx)
            .await
            .expect("worker did not deliver the queued notification")
            .unwrap();
        server.await.unwrap();

        let followed = tokio::time::timeout(Duration::from_millis(300), target.accept()).await;
        assert!(followed.is_err(), "worker followed the 302 redirect");
    }
}
