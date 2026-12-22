//! Minimal Home Assistant REST adapter.
//!
//! This type deliberately contains no websocket or fallback orchestration.  It
//! only performs the REST operations exposed by [`HaClient`],
//! [`CommandTransport`], and the read-only history API.  Constructing a client
//! does not perform I/O.

use super::{CommandTransport, ConnectionState, HaClient, HaState, ServiceRequest, TransportError};
use async_trait::async_trait;
use chrono::DateTime;
use reqwest::Client;
use serde_json::{Map, Value};
use std::fmt;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::Arc;
use std::time::Duration;
use url::Url;

/// Timeout applied by reqwest to the complete REST exchange.
pub const REST_TIMEOUT: Duration = Duration::from_secs(10);
/// Timeout in seconds, kept public for configuration and diagnostics users.
pub const REST_TIMEOUT_S: u64 = 10;
/// History requests have their own explicit 15 s total timeout.
const HISTORY_TIMEOUT: Duration = Duration::from_secs(15);

const STATE_CONNECTED: u8 = 1;
const STATE_DISCONNECTED: u8 = 2;
const STATE_CLOSED: u8 = 3;

/// One strictly parsed point from HA's history API.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HaStateHistoryPoint {
    pub entity_id: String,
    pub state: String,
    pub last_changed_ms: i64,
}

/// A small, stateless Home Assistant REST client.
///
/// `new` cannot return a `Result` without changing the requested interface, so
/// URL and TLS-client construction failures are retained and returned by the
/// first operation that needs them.  No request is made by the constructor.
#[derive(Clone)]
pub struct RestClient {
    ha_token: Arc<str>,
    base_url: Result<Url, String>,
    client: Result<Client, String>,
    state: Arc<AtomicU8>,
}

impl fmt::Debug for RestClient {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let url = match &self.base_url {
            Ok(url) => url.as_str(),
            Err(_) => "<invalid>",
        };
        formatter
            .debug_struct("RestClient")
            .field("ha_url", &url)
            .field("ha_token", &"<redacted>")
            .field("connection_state", &self.connection_state())
            .finish()
    }
}

impl RestClient {
    /// Build a REST client without opening a socket.
    pub fn new(ha_url: String, ha_token: String) -> Self {
        let base_url = parse_base_url(&ha_url);
        let client = Client::builder()
            .use_rustls_tls()
            .timeout(REST_TIMEOUT)
            .redirect(reqwest::redirect::Policy::none())
            .build()
            .map_err(|error| error.to_string());
        Self {
            ha_token: Arc::from(ha_token),
            base_url,
            client,
            state: Arc::new(AtomicU8::new(STATE_DISCONNECTED)),
        }
    }

    /// Return the current adapter state.  REST has no persistent session, so
    /// `Connected` means the most recent operation completed successfully.
    pub fn connection_state(&self) -> ConnectionState {
        decode_state(self.state.load(Ordering::Acquire))
    }

    /// Fetch and decode `GET /api/states`.
    pub async fn get_states(&self) -> Result<Vec<HaState>, TransportError> {
        self.get_states_inner().await
    }

    /// Fetch read-only history with HA's compact `minimal_response` encoding.
    pub async fn get_history_period(
        &self,
        start_iso_utc: &str,
        end_iso_utc: &str,
        entity_ids: &[&str],
    ) -> Result<Vec<Vec<HaStateHistoryPoint>>, TransportError> {
        let result = async {
            let url = self.history_url(start_iso_utc, end_iso_utc, entity_ids)?;
            let client = self.http_client()?;
            let response = client
                .get(url)
                .bearer_auth(self.ha_token.as_ref())
                .timeout(HISTORY_TIMEOUT)
                .send()
                .await
                .map_err(map_history_reqwest_error)?;
            let status = response.status();
            if !status.is_success() {
                return Err(http_status_error(status));
            }
            let bytes = response.bytes().await.map_err(map_history_reqwest_error)?;
            let payload: Value = serde_json::from_slice(&bytes).map_err(|error| {
                TransportError::InvalidResponse(format!(
                    "invalid JSON from GET /api/history/period: {error}"
                ))
            })?;
            parse_history_payload(&payload)
        }
        .await;
        self.record_result(&result);
        result
    }

    /// Call `POST /api/services/<domain>/<service>`.
    pub async fn call_service(&self, request: ServiceRequest) -> Result<(), TransportError> {
        self.call_service_inner(request).await
    }

    async fn get_states_inner(&self) -> Result<Vec<HaState>, TransportError> {
        let result = async {
            let url = self.states_url()?;
            let client = self.http_client()?;
            let response = client
                .get(url)
                .bearer_auth(self.ha_token.as_ref())
                .send()
                .await
                .map_err(map_reqwest_error)?;
            let status = response.status();
            if !status.is_success() {
                return Err(http_status_error(status));
            }
            let bytes = response.bytes().await.map_err(map_reqwest_error)?;
            let payload: Value = serde_json::from_slice(&bytes).map_err(|error| {
                TransportError::InvalidResponse(format!(
                    "invalid JSON from GET /api/states: {error}"
                ))
            })?;
            parse_states_payload(&payload)
        }
        .await;

        self.record_result(&result);
        result
    }

    async fn call_service_inner(&self, request: ServiceRequest) -> Result<(), TransportError> {
        let result = async {
            let url = self.service_url(&request.domain, &request.service)?;
            let body = service_body(&request)?;
            let client = self.http_client()?;
            let response = client
                .post(url)
                .bearer_auth(self.ha_token.as_ref())
                .json(&body)
                .send()
                .await
                .map_err(map_reqwest_error)?;
            let status = response.status();
            if !status.is_success() {
                return Err(http_status_error(status));
            }
            Ok(())
        }
        .await;

        self.record_result(&result);
        result
    }

    fn record_result<T>(&self, result: &Result<T, TransportError>) {
        let next = match result {
            Ok(_) => STATE_CONNECTED,
            Err(_) => STATE_DISCONNECTED,
        };
        self.state.store(next, Ordering::Release);
    }

    fn http_client(&self) -> Result<&Client, TransportError> {
        match &self.client {
            Ok(client) => Ok(client),
            Err(error) => Err(TransportError::Network(format!(
                "could not construct the rustls HTTP client: {error}"
            ))),
        }
    }

    fn states_url(&self) -> Result<Url, TransportError> {
        self.api_url(&["api", "states"])
    }

    fn history_url(
        &self,
        start_iso_utc: &str,
        end_iso_utc: &str,
        entity_ids: &[&str],
    ) -> Result<Url, TransportError> {
        let mut url = self.api_url(&["api", "history", "period", start_iso_utc])?;
        url.query_pairs_mut()
            .append_pair("end_time", end_iso_utc)
            .append_pair("filter_entity_id", &entity_ids.join(","))
            .append_pair("minimal_response", "true")
            .append_pair("no_attributes", "true");
        Ok(url)
    }

    fn service_url(&self, domain: &str, service: &str) -> Result<Url, TransportError> {
        self.api_url(&["api", "services", domain, service])
    }

    fn api_url(&self, segments: &[&str]) -> Result<Url, TransportError> {
        let base = match &self.base_url {
            Ok(url) => url,
            Err(error) => {
                return Err(TransportError::InvalidResponse(format!(
                    "invalid Home Assistant REST URL: {error}"
                )))
            }
        };
        let mut url = base.clone();
        url.set_query(None);
        url.set_fragment(None);
        {
            let mut path = url.path_segments_mut().map_err(|_| {
                TransportError::InvalidResponse(
                    "Home Assistant REST URL cannot contain path segments".to_owned(),
                )
            })?;
            path.pop_if_empty();
            for segment in segments {
                path.push(segment);
            }
        }
        Ok(url)
    }
}

#[async_trait]
impl CommandTransport for RestClient {
    async fn call_service(&self, request: ServiceRequest) -> Result<(), TransportError> {
        self.call_service_inner(request).await
    }

    fn connection_state(&self) -> ConnectionState {
        RestClient::connection_state(self)
    }
}

#[async_trait]
impl HaClient for RestClient {
    async fn get_states(&self) -> Result<Vec<HaState>, TransportError> {
        self.get_states_inner().await
    }
}

fn parse_base_url(raw: &str) -> Result<Url, String> {
    let url = Url::parse(raw.trim()).map_err(|error| error.to_string())?;
    match url.scheme() {
        "http" | "https" => {}
        scheme => return Err(format!("unsupported URL scheme `{scheme}`")),
    }
    if url.host_str().is_none() {
        return Err("missing URL host".to_owned());
    }
    if !url.username().is_empty() || url.password().is_some() {
        return Err("embedded URL credentials are not allowed".to_owned());
    }
    Ok(url)
}

fn service_body(request: &ServiceRequest) -> Result<Value, TransportError> {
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

fn parse_history_payload(payload: &Value) -> Result<Vec<Vec<HaStateHistoryPoint>>, TransportError> {
    let groups = payload.as_array().ok_or_else(|| {
        TransportError::InvalidResponse("HA history response must be an array".to_owned())
    })?;
    let mut parsed = Vec::with_capacity(groups.len());
    for (group_index, group) in groups.iter().enumerate() {
        let Some(points) = group.as_array() else {
            tracing::warn!(group_index, "skipping malformed HA history group");
            continue;
        };
        let mut entity_id: Option<String> = None;
        let mut parsed_points = Vec::with_capacity(points.len());
        for (point_index, value) in points.iter().enumerate() {
            match parse_history_point(value, entity_id.as_deref()) {
                Ok(point) => {
                    if entity_id.is_none() {
                        entity_id = Some(point.entity_id.clone());
                    }
                    parsed_points.push(point);
                }
                Err(error) => {
                    tracing::warn!(
                        group_index,
                        point_index,
                        %error,
                        "skipping malformed HA history point"
                    );
                }
            }
        }
        parsed.push(parsed_points);
    }
    Ok(parsed)
}

fn parse_history_point(
    value: &Value,
    inherited_entity_id: Option<&str>,
) -> Result<HaStateHistoryPoint, String> {
    let object = value
        .as_object()
        .ok_or_else(|| "history point must be an object".to_owned())?;
    let explicit_entity_id = match object.get("entity_id") {
        Some(Value::String(entity_id)) if !entity_id.trim().is_empty() => Some(entity_id.as_str()),
        Some(_) => return Err("history entity_id must be a non-empty string".to_owned()),
        None => None,
    };
    let entity_id = match (inherited_entity_id, explicit_entity_id) {
        (Some(inherited), Some(explicit)) if inherited != explicit => {
            return Err("history entity_id changed inside one inner array".to_owned());
        }
        (Some(inherited), _) => inherited,
        (None, Some(explicit)) => explicit,
        (None, None) => return Err("history point has no entity_id to inherit".to_owned()),
    };
    let state = match object.get("state") {
        Some(Value::String(state)) if !state.is_empty() => state.clone(),
        _ => return Err("history state must be a non-empty string".to_owned()),
    };
    let timestamp = object
        .get("last_changed")
        .or_else(|| object.get("last_updated"))
        .and_then(Value::as_str)
        .ok_or_else(|| "history point needs last_changed or last_updated".to_owned())?;
    let last_changed_ms = DateTime::parse_from_rfc3339(timestamp)
        .map_err(|error| format!("invalid history timestamp `{timestamp}`: {error}"))?
        .timestamp_millis();
    Ok(HaStateHistoryPoint {
        entity_id: entity_id.to_owned(),
        state,
        last_changed_ms,
    })
}

fn parse_states_payload(payload: &Value) -> Result<Vec<HaState>, TransportError> {
    super::decoder::decode_states(payload).map_err(|error| {
        TransportError::InvalidResponse(format!("invalid Home Assistant states array: {error}"))
    })
}

fn map_reqwest_error(error: reqwest::Error) -> TransportError {
    if error.is_timeout() {
        TransportError::Timeout("Home Assistant REST request exceeded 10s".to_owned())
    } else {
        TransportError::Network(format!("Home Assistant REST request failed: {error}"))
    }
}

fn map_history_reqwest_error(error: reqwest::Error) -> TransportError {
    if error.is_timeout() {
        TransportError::Timeout("Home Assistant history request exceeded 15s".to_owned())
    } else {
        map_reqwest_error(error)
    }
}

fn http_status_error(status: reqwest::StatusCode) -> TransportError {
    TransportError::Network(format!("Home Assistant REST returned HTTP {status}"))
}

fn decode_state(raw: u8) -> ConnectionState {
    match raw {
        STATE_CONNECTED => ConnectionState::Connected,
        STATE_CLOSED => ConnectionState::Closed,
        _ => ConnectionState::Disconnected,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use chrono::DateTime;
    use serde_json::json;

    #[test]
    fn urls_keep_a_base_path_and_encode_service_segments() {
        let client = RestClient::new(
            "http://127.0.0.1:8123/root/".to_owned(),
            "dummy-token".to_owned(),
        );
        assert_eq!(
            client.states_url().unwrap().as_str(),
            "http://127.0.0.1:8123/root/api/states"
        );
        assert_eq!(
            client
                .service_url("climate", "set/temperature")
                .unwrap()
                .as_str(),
            "http://127.0.0.1:8123/root/api/services/climate/set%2Ftemperature"
        );
    }

    #[test]
    fn service_body_contains_entity_id_and_data() {
        let request = ServiceRequest::new(
            "climate",
            "set_temperature",
            "climate.boiler",
            json!({"temperature": 19}),
        );
        assert_eq!(
            service_body(&request).unwrap(),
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
        assert_eq!(
            service_body(&request).unwrap(),
            json!({"title": "title", "message": "message"})
        );
    }

    #[test]
    fn empty_states_payload_is_valid_and_debug_redacts_the_token() {
        let client = RestClient::new("http://127.0.0.1:8123".to_owned(), "dummy-token".to_owned());
        assert!(parse_states_payload(&json!([])).unwrap().is_empty());
        let debug = format!("{client:?}");
        assert!(!debug.contains("dummy-token"));
        assert!(debug.contains("<redacted>"));
    }

    #[test]
    fn states_payload_uses_strict_state_decoding() {
        assert!(parse_states_payload(&json!([{
            "entity_id": "sensor.outside",
            "state": "12.5"
        }]))
        .is_err());
    }

    #[test]
    fn history_payload_propagates_entity_id_and_skips_invalid_points() {
        let payload = json!([
            [
                {
                    "entity_id": "sensor.outside",
                    "state": "5.5",
                    "last_changed": "2026-12-19T10:00:00+00:00"
                },
                {"state": "6.0", "last_changed": "2026-12-19T11:00:00+00:00"},
                {"state": "7.0", "last_changed": "not-a-date"},
                {"state": 8.0, "last_changed": "2026-12-19T12:00:00+00:00"},
                {"state": "9.0"},
                null
            ],
            42,
            [
                {
                    "entity_id": "binary_sensor.burner",
                    "state": "off",
                    "last_updated": "2026-12-19T12:30:00+00:00"
                }
            ]
        ]);

        let groups = parse_history_payload(&payload).unwrap();

        assert_eq!(groups.len(), 2);
        assert_eq!(groups[0].len(), 2);
        assert_eq!(groups[0][0].entity_id, "sensor.outside");
        assert_eq!(groups[0][1].entity_id, "sensor.outside");
        assert_eq!(groups[0][0].state, "5.5");
        assert_eq!(groups[0][1].state, "6.0");
        assert_eq!(
            groups[0][0].last_changed_ms,
            DateTime::parse_from_rfc3339("2026-12-19T10:00:00+00:00")
                .unwrap()
                .timestamp_millis()
        );
        assert_eq!(groups[1][0].entity_id, "binary_sensor.burner");
        assert_eq!(groups[1][0].state, "off");
        assert!(parse_history_payload(&json!({})).is_err());
    }

    #[test]
    fn history_url_contains_period_filters_and_fifteen_second_timeout() {
        let client = RestClient::new(
            "http://127.0.0.1:8123/root/".to_owned(),
            "dummy-token".to_owned(),
        );
        let start = "2026-12-19T10:00:00+00:00";
        let end = "2026-12-20T10:00:00+00:00";

        let url = client
            .history_url(start, end, &["sensor.outside", "binary_sensor.burner"])
            .unwrap();
        let params: std::collections::BTreeMap<String, String> =
            url.query_pairs().into_owned().collect();

        assert!(url.path().contains("/root/api/history/period/"));
        assert!(url.as_str().contains("2026-12-19"));
        assert_eq!(params.get("end_time").map(String::as_str), Some(end));
        assert_eq!(
            params.get("filter_entity_id").map(String::as_str),
            Some("sensor.outside,binary_sensor.burner")
        );
        assert_eq!(
            params.get("minimal_response").map(String::as_str),
            Some("true")
        );
        assert_eq!(
            params.get("no_attributes").map(String::as_str),
            Some("true")
        );
        assert_eq!(HISTORY_TIMEOUT, Duration::from_secs(15));
    }

    #[test]
    fn invalid_urls_and_non_object_service_data_are_explicit_errors() {
        let client = RestClient::new("ftp://example.invalid".to_owned(), "token".to_owned());
        assert!(client.states_url().is_err());
        let request = ServiceRequest::new("light", "turn_on", "light.one", json!(true));
        assert!(service_body(&request).is_err());
    }

    #[tokio::test]
    async fn get_states_fails_on_a_redirect_without_following_it() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        // Redirect target: any connection here means the client followed the
        // 302, which the disabled redirect policy must prevent.
        let target = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        target.set_nonblocking(true).unwrap();
        let target_address = target.local_addr().unwrap();
        let target = tokio::net::TcpListener::from_std(target).unwrap();

        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let listener = tokio::net::TcpListener::from_std(listener).unwrap();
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
            assert!(request.contains("GET /api/states"), "unexpected: {request}");
            let response = format!(
                "HTTP/1.1 302 Found\r\n\
                 Location: http://{target_address}/redirected\r\n\
                 Content-Length: 0\r\n\
                 Connection: close\r\n\r\n"
            );
            stream.write_all(response.as_bytes()).await.unwrap();
        });

        let client = RestClient::new(format!("http://{address}"), "dummy-token".to_owned());
        let error = client.get_states().await.unwrap_err();
        server.await.unwrap();
        assert!(
            error.to_string().contains("302"),
            "the 302 must surface as an error, got: {error}"
        );

        let followed = tokio::time::timeout(Duration::from_millis(300), target.accept()).await;
        assert!(followed.is_err(), "client followed the 302 redirect");
    }
}
