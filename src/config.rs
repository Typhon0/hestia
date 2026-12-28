//! Environment-driven configuration for the `hestiad` daemon.
//!
//! [`Config::from_env`] reads the process environment; [`Config::from_lookup`]
//! reads through a caller-supplied lookup so tests stay hermetic. Every value
//! is validated at construction, and every secret is redacted from the
//! `Debug` implementation.
//!
//! Recognized keys:
//!
//! | Key | Meaning | Default |
//! | --- | --- | --- |
//! | `HA_URL` | Home Assistant base URL (http/https, required) | — |
//! | `HA_WS_URL` | Home Assistant websocket URL (ws/wss) | derived from `HA_URL` |
//! | `HA_TOKEN` | Home Assistant long-lived token (required, secret) | — |
//! | `MQTT_HOST` | MQTT broker host (required) | — |
//! | `MQTT_PORT` | MQTT broker port | 1883 |
//! | `MQTT_USER` | MQTT username (secret) | unset |
//! | `MQTT_PASS` (or `MQTT_PASSWORD`) | MQTT password (secret) | unset |
//! | `MQTT_TLS` | enable rustls for MQTT | false |
//! | `HESTIA_SQLITE_PATH` | SQLite database path | `hestia.db` |
//! | `HESTIA_CONTROL_DOMAINS` | comma-separated control domains, or `none` | none |
//! | `HESTIA_PUBLISH_SHADOW_PREFIX` | boolean enabling the `hestia_shadow_` namespace | false |
//! | `HESTIA_IN_FLIGHT_TTL_S` | in-flight command TTL, 90..=120 seconds | 105 |
//! | `HESTIA_VICARE_TARGET_SERVICE` | HA service setting the ViCare target | `number` |
//! | `HESTIA_MAX_VICARE_WRITES_PER_DAY` | daily ViCare request quota | 200 |
//! | `DISCORD_WEBHOOK_URL` | Discord webhook URL (secret) | unset |
//! | `TELEGRAM_BOT_TOKEN` + `TELEGRAM_CHAT_ID` | Telegram notifier pair (token secret) | unset |
//! | `INFLUX_URL` + `INFLUX_TOKEN` | optional InfluxDB v2 backfill pair (token secret) | unset |
//! | `INFLUX_ORG` | InfluxDB organization | `homeassistant` |
//! | `INFLUX_BUCKET` | InfluxDB bucket | `heating` |
//! | `HESTIA_PUITS_NORMAL_ENABLED` | enable the "puits normal" installation mode | false |
//! | `HESTIA_CORRECTED_METRICS` | use corrected metrics | true |
//! | `HESTIA_CHAMBRE_HUMIDITY_ENTITY` | chambre humidity entity (`""` = disabled) | `sensor.thermo_1_humidity` |
//! | `HESTIA_SALON_HUMIDITY_ENTITY` | salon humidity entity (`""` = disabled) | `sensor.thermo_2_humidity` |
//! | `HESTIA_MOLD_F_RSI` | global mold `f_Rsi` factor, finite in `(0, 1]` | 0.65 |
//! | `HESTIA_CHAMBRE_MOLD_F_RSI` | per-room `f_Rsi` override | `HESTIA_MOLD_F_RSI` |
//! | `HESTIA_SALON_MOLD_F_RSI` | per-room `f_Rsi` override | `HESTIA_MOLD_F_RSI` |
//! | `HESTIA_TRV_FORCE_EXTERNAL` | let the TRV sensor manager drive `select.thermostat1_sensor` | false |
//! | `HESTIA_TRV_EXTERNAL_REFRESH_MIN` | external value refresh period, minutes (`0` = disabled) | 30 |
//! | `HESTIA_TRV_EXERCISE_ENABLED` | weekly TRV valve exercise (Sunday 12:00-20:00 Paris, ≥ 7 days apart) | false |
//! | `HESTIA_NO_EFFECT_HOURS` | « heating without effect » watch duration, hours (`0` = disabled) | 2 |

use crate::domain::model::DomainConfig;
use crate::domain::types::{ControlDomain, ParseControlDomainError, ThermalControlMode};
use std::collections::BTreeSet;
use std::env;
use std::fmt;
use thiserror::Error;
use url::Url;

const KEY_HA_URL: &str = "HA_URL";
const KEY_HA_WS_URL: &str = "HA_WS_URL";
const KEY_HA_TOKEN: &str = "HA_TOKEN";
const KEY_MQTT_HOST: &str = "MQTT_HOST";
const KEY_MQTT_PORT: &str = "MQTT_PORT";
const KEY_MQTT_USER: &str = "MQTT_USER";
const KEY_MQTT_PASS: &str = "MQTT_PASS";
const KEY_MQTT_PASSWORD_ALIAS: &str = "MQTT_PASSWORD";
const KEY_MQTT_TLS: &str = "MQTT_TLS";
const KEY_SQLITE_PATH: &str = "HESTIA_SQLITE_PATH";
const KEY_CONTROL_DOMAINS: &str = "HESTIA_CONTROL_DOMAINS";
const KEY_SHADOW_PREFIX: &str = "HESTIA_PUBLISH_SHADOW_PREFIX";
const KEY_IN_FLIGHT_TTL_S: &str = "HESTIA_IN_FLIGHT_TTL_S";
const KEY_VICARE_TARGET_SERVICE: &str = "HESTIA_VICARE_TARGET_SERVICE";
const KEY_DAILY_QUOTA: &str = "HESTIA_MAX_VICARE_WRITES_PER_DAY";
const KEY_NOTIFY_SERVICES: &str = "HESTIA_NOTIFY_SERVICES";
const KEY_SHADOW_DISCORD: &str = "HESTIA_SHADOW_DISCORD";
const KEY_DISCORD_WEBHOOK_URL: &str = "DISCORD_WEBHOOK_URL";
const KEY_TELEGRAM_BOT_TOKEN: &str = "TELEGRAM_BOT_TOKEN";
const KEY_TELEGRAM_CHAT_ID: &str = "TELEGRAM_CHAT_ID";
const KEY_INFLUX_URL: &str = "INFLUX_URL";
const KEY_INFLUX_TOKEN: &str = "INFLUX_TOKEN";
const KEY_INFLUX_ORG: &str = "INFLUX_ORG";
const KEY_INFLUX_BUCKET: &str = "INFLUX_BUCKET";
const KEY_PUITS_NORMAL: &str = "HESTIA_PUITS_NORMAL_ENABLED";
const KEY_CORRECTED_METRICS: &str = "HESTIA_CORRECTED_METRICS";
const KEY_TIMEZONE: &str = "HESTIA_TZ";
const KEY_THERMAL_CONTROL_MODE: &str = "HESTIA_THERMAL_CONTROL_MODE";
const KEY_WEATHER_ENTITY: &str = "HESTIA_WEATHER_ENTITY";
const KEY_LATITUDE: &str = "HESTIA_LATITUDE";
const KEY_LONGITUDE: &str = "HESTIA_LONGITUDE";
const KEY_CHAMBRE_STOP_TIME: &str = "HESTIA_CHAMBRE_STOP_TIME";
const KEY_CHAMBRE_HUMIDITY_ENTITY: &str = "HESTIA_CHAMBRE_HUMIDITY_ENTITY";
const KEY_SALON_HUMIDITY_ENTITY: &str = "HESTIA_SALON_HUMIDITY_ENTITY";
const KEY_MOLD_F_RSI: &str = "HESTIA_MOLD_F_RSI";
const KEY_CHAMBRE_MOLD_F_RSI: &str = "HESTIA_CHAMBRE_MOLD_F_RSI";
const KEY_SALON_MOLD_F_RSI: &str = "HESTIA_SALON_MOLD_F_RSI";
const KEY_TRV_FORCE_EXTERNAL: &str = "HESTIA_TRV_FORCE_EXTERNAL";
const KEY_TRV_EXTERNAL_REFRESH_MIN: &str = "HESTIA_TRV_EXTERNAL_REFRESH_MIN";
const KEY_TRV_EXERCISE_ENABLED: &str = "HESTIA_TRV_EXERCISE_ENABLED";
const KEY_NO_EFFECT_HOURS: &str = "HESTIA_NO_EFFECT_HOURS";

pub const DEFAULT_MQTT_PORT: u16 = 1883;
pub const DEFAULT_IN_FLIGHT_TTL_S: u64 = 105;
pub const IN_FLIGHT_TTL_MIN_S: u64 = 90;
pub const IN_FLIGHT_TTL_MAX_S: u64 = 120;
pub const DEFAULT_DAILY_QUOTA: u32 = 200;
pub const DEFAULT_SQLITE_PATH: &str = "hestia.db";
pub const DEFAULT_SHADOW_PREFIX: &str = "hestia_shadow_";
pub const DEFAULT_VICARE_TARGET_SERVICE: &str = "number";
pub const DEFAULT_NOTIFY_SERVICE: &str = "notify.mobile_app_iphone_de_loic";
pub const DEFAULT_TIMEZONE: &str = "Europe/Paris";
pub const DEFAULT_INFLUX_ORG: &str = "homeassistant";
pub const DEFAULT_INFLUX_BUCKET: &str = "heating";
/// Default HA entity IDs for the DIN 4108-2 mold domain humidity inputs.
/// An absent `HESTIA_*_HUMIDITY_ENTITY` variable enables the room with these
/// defaults; a present-but-empty value explicitly disables the room.
pub const DEFAULT_CHAMBRE_HUMIDITY_ENTITY: &str = "sensor.thermo_1_humidity";
pub const DEFAULT_SALON_HUMIDITY_ENTITY: &str = "sensor.thermo_2_humidity";
/// Default refresh period of the TRV external temperature input, minutes.
pub const DEFAULT_TRV_EXTERNAL_REFRESH_MIN: u32 = 30;
/// Default « heating without effect » watch duration, hours.
pub const DEFAULT_NO_EFFECT_HOURS: u32 = 2;

/// Marker printed in place of every secret in `Debug` output.
const REDACTED: &str = "<redacted>";

/// Telegram notifier credentials. The bot token is always redacted in `Debug`.
#[derive(Clone, PartialEq, Eq)]
pub struct TelegramConfig {
    pub bot_token: String,
    pub chat_id: String,
}

impl fmt::Debug for TelegramConfig {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("TelegramConfig")
            .field("bot_token", &REDACTED)
            .field("chat_id", &self.chat_id)
            .finish()
    }
}

/// InfluxDB v2 backfill credentials. The token is always redacted in `Debug`.
#[derive(Clone, PartialEq, Eq)]
pub struct InfluxConfig {
    pub url: String,
    pub org: String,
    pub bucket: String,
    pub token: String,
}

impl fmt::Debug for InfluxConfig {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("InfluxConfig")
            .field("url", &self.url)
            .field("org", &self.org)
            .field("bucket", &self.bucket)
            .field("token", &REDACTED)
            .finish()
    }
}

/// Fully validated daemon configuration.
///
/// URL fields hold the trimmed, validated value; secret fields hold the raw
/// value verbatim. `Debug` never prints a secret.
#[derive(Clone, PartialEq)]
pub struct Config {
    pub ha_url: String,
    pub ha_ws_url: String,
    pub ha_token: String,
    pub mqtt_host: String,
    pub mqtt_port: u16,
    pub mqtt_username: Option<String>,
    pub mqtt_password: Option<String>,
    pub mqtt_tls: bool,
    pub sqlite_path: String,
    pub timezone: String,
    pub control_domains: BTreeSet<ControlDomain>,
    pub shadow_prefix: String,
    pub publish_shadow_prefix: bool,
    pub in_flight_ttl_s: u64,
    pub vicare_target_service: String,
    pub daily_quota: u32,
    pub notify_services: Vec<String>,
    pub shadow_discord: bool,
    pub discord_webhook_url: Option<String>,
    pub telegram: Option<TelegramConfig>,
    pub influx: Option<InfluxConfig>,
    pub puits_normal_enabled: bool,
    pub corrected_metrics: bool,
    pub thermal_control_mode: ThermalControlMode,
    pub weather_entity: Option<String>,
    pub location: Option<(f64, f64)>,
    pub chambre_stop_time: Option<(u32, u32)>,
    pub chambre_humidity_entity: Option<String>,
    pub salon_humidity_entity: Option<String>,
    pub mold_f_rsi: f64,
    pub chambre_mold_f_rsi: f64,
    pub salon_mold_f_rsi: f64,
    pub trv_force_external: bool,
    pub trv_external_refresh_min: u32,
    pub trv_exercise_enabled: bool,
    pub no_effect_hours: u32,
}

impl fmt::Debug for Config {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("Config")
            .field("ha_url", &self.ha_url)
            .field("ha_ws_url", &self.ha_ws_url)
            .field("ha_token", &REDACTED)
            .field("mqtt_host", &self.mqtt_host)
            .field("mqtt_port", &self.mqtt_port)
            .field("mqtt_tls", &self.mqtt_tls)
            .field(
                "mqtt_username",
                &self.mqtt_username.as_ref().map(|_| REDACTED),
            )
            .field(
                "mqtt_password",
                &self.mqtt_password.as_ref().map(|_| REDACTED),
            )
            .field("sqlite_path", &self.sqlite_path)
            .field("timezone", &self.timezone)
            .field("control_domains", &self.control_domains)
            .field("shadow_prefix", &self.shadow_prefix)
            .field("publish_shadow_prefix", &self.publish_shadow_prefix)
            .field("in_flight_ttl_s", &self.in_flight_ttl_s)
            .field("vicare_target_service", &self.vicare_target_service)
            .field("daily_quota", &self.daily_quota)
            .field("notify_services", &self.notify_services)
            .field("shadow_discord", &self.shadow_discord)
            .field(
                "discord_webhook_url",
                &self.discord_webhook_url.as_ref().map(|_| REDACTED),
            )
            .field("telegram", &self.telegram)
            .field("influx", &self.influx)
            .field("puits_normal_enabled", &self.puits_normal_enabled)
            .field("corrected_metrics", &self.corrected_metrics)
            .field("thermal_control_mode", &self.thermal_control_mode)
            .field("weather_entity", &self.weather_entity)
            .field("location", &self.location)
            .field("chambre_stop_time", &self.chambre_stop_time)
            .field("chambre_humidity_entity", &self.chambre_humidity_entity)
            .field("salon_humidity_entity", &self.salon_humidity_entity)
            .field("mold_f_rsi", &self.mold_f_rsi)
            .field("chambre_mold_f_rsi", &self.chambre_mold_f_rsi)
            .field("salon_mold_f_rsi", &self.salon_mold_f_rsi)
            .field("trv_force_external", &self.trv_force_external)
            .field("trv_external_refresh_min", &self.trv_external_refresh_min)
            .field("trv_exercise_enabled", &self.trv_exercise_enabled)
            .field("no_effect_hours", &self.no_effect_hours)
            .finish()
    }
}

/// A configuration error. Every variant names the offending key.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum ConfigError {
    #[error("missing required environment variable {0}")]
    Missing(&'static str),
    #[error("environment variable {0} must not be empty")]
    Empty(&'static str),
    #[error("invalid value for {0}: {1}")]
    InvalidValue(&'static str, String),
    #[error("invalid URL in {0}: {1}")]
    InvalidUrl(&'static str, String),
    #[error("{0} and {1} must be set together")]
    IncompletePair(&'static str, &'static str),
    #[error("invalid control domains: {0}")]
    ControlDomains(#[from] ParseControlDomainError),
}

impl Config {
    /// Load configuration from the process environment.
    pub fn from_env() -> Result<Self, ConfigError> {
        Self::from_lookup(|key| env::var(key).ok())
    }

    /// Load configuration through a lookup called once per recognized key.
    pub fn from_lookup(get: impl Fn(&str) -> Option<String>) -> Result<Self, ConfigError> {
        let ha_url_raw = required(&get, KEY_HA_URL)?;
        let ha_url_parsed = parse_url(KEY_HA_URL, &ha_url_raw, &["http", "https"])?;
        let ha_url = ha_url_raw.trim().to_owned();
        let ha_ws_url = match optional(&get, KEY_HA_WS_URL) {
            Some(raw) => {
                parse_url(KEY_HA_WS_URL, &raw, &["ws", "wss"])?;
                raw
            }
            None => derive_ws_url(&ha_url_parsed)?,
        };
        let ha_token = required(&get, KEY_HA_TOKEN)?;

        let mqtt_host = required(&get, KEY_MQTT_HOST)?.trim().to_owned();
        let mqtt_port = parse_mqtt_port(&get)?;
        let mqtt_username = optional_secret(&get, KEY_MQTT_USER);
        let mqtt_password = optional_secret(&get, KEY_MQTT_PASS)
            .or_else(|| optional_secret(&get, KEY_MQTT_PASSWORD_ALIAS));
        let mqtt_tls = parse_bool(&get, KEY_MQTT_TLS, false)?;

        let sqlite_path =
            optional(&get, KEY_SQLITE_PATH).unwrap_or_else(|| DEFAULT_SQLITE_PATH.to_owned());
        let timezone = optional(&get, KEY_TIMEZONE).unwrap_or_else(|| DEFAULT_TIMEZONE.to_owned());
        if timezone != DEFAULT_TIMEZONE {
            return Err(ConfigError::InvalidValue(
                KEY_TIMEZONE,
                format!("only {DEFAULT_TIMEZONE} is supported"),
            ));
        }
        let control_domains = match optional(&get, KEY_CONTROL_DOMAINS) {
            Some(raw) => ControlDomain::parse_set(&raw)?,
            None => BTreeSet::new(),
        };
        let shadow_prefix = DEFAULT_SHADOW_PREFIX.to_owned();
        let publish_shadow_prefix = parse_bool(&get, KEY_SHADOW_PREFIX, false)?;
        let in_flight_ttl_s = parse_in_flight_ttl(&get)?;
        let vicare_target_service = parse_vicare_target_service(&get)?;
        let daily_quota = parse_daily_quota(&get)?;
        let notify_services = parse_notify_services(&get);
        let shadow_discord = parse_bool(&get, KEY_SHADOW_DISCORD, false)?;

        let discord_webhook_url = match optional(&get, KEY_DISCORD_WEBHOOK_URL) {
            Some(raw) => {
                parse_url(KEY_DISCORD_WEBHOOK_URL, &raw, &["http", "https"])?;
                Some(raw)
            }
            None => None,
        };
        let telegram = parse_telegram(&get)?;
        let influx = parse_influx(&get)?;

        let puits_normal_enabled = parse_bool(&get, KEY_PUITS_NORMAL, false)?;
        let corrected_metrics = parse_bool(&get, KEY_CORRECTED_METRICS, true)?;
        let thermal_control_mode = parse_thermal_control_mode(&get)?;
        let weather_entity = optional(&get, KEY_WEATHER_ENTITY);
        let location = parse_location(&get)?;
        let chambre_stop_time = parse_chambre_stop_time(&get)?;
        let chambre_humidity_entity = optional_entity_with_default(
            &get,
            KEY_CHAMBRE_HUMIDITY_ENTITY,
            DEFAULT_CHAMBRE_HUMIDITY_ENTITY,
        );
        let salon_humidity_entity = optional_entity_with_default(
            &get,
            KEY_SALON_HUMIDITY_ENTITY,
            DEFAULT_SALON_HUMIDITY_ENTITY,
        );
        let mold_f_rsi = parse_f_rsi(&get, KEY_MOLD_F_RSI, crate::domain::mold::DEFAULT_F_RSI)?;
        let chambre_mold_f_rsi = parse_f_rsi(&get, KEY_CHAMBRE_MOLD_F_RSI, mold_f_rsi)?;
        let salon_mold_f_rsi = parse_f_rsi(&get, KEY_SALON_MOLD_F_RSI, mold_f_rsi)?;
        let trv_force_external = parse_bool(&get, KEY_TRV_FORCE_EXTERNAL, false)?;
        let trv_external_refresh_min = parse_trv_external_refresh_min(&get)?;
        let trv_exercise_enabled = parse_bool(&get, KEY_TRV_EXERCISE_ENABLED, false)?;
        let no_effect_hours = parse_no_effect_hours(&get)?;

        Ok(Self {
            ha_url,
            ha_ws_url,
            ha_token,
            mqtt_host,
            mqtt_port,
            mqtt_username,
            mqtt_password,
            mqtt_tls,
            sqlite_path,
            timezone,
            control_domains,
            shadow_prefix,
            publish_shadow_prefix,
            in_flight_ttl_s,
            vicare_target_service,
            daily_quota,
            notify_services,
            shadow_discord,
            discord_webhook_url,
            telegram,
            influx,
            puits_normal_enabled,
            corrected_metrics,
            thermal_control_mode,
            weather_entity,
            location,
            chambre_stop_time,
            chambre_humidity_entity,
            salon_humidity_entity,
            mold_f_rsi,
            chambre_mold_f_rsi,
            salon_mold_f_rsi,
            trv_force_external,
            trv_external_refresh_min,
            trv_exercise_enabled,
            no_effect_hours,
        })
    }

    /// Maximum number of billable ViCare writes allowed per Paris calendar day.
    pub const fn max_vicare_writes_per_day(&self) -> u32 {
        self.daily_quota
    }

    /// The installation-property subset consumed by the pure domain engine.
    pub fn domain_config(&self) -> DomainConfig {
        DomainConfig {
            puits_normal_enabled: self.puits_normal_enabled,
            corrected_metrics: self.corrected_metrics,
            control_domains: self.control_domains.clone(),
            thermal_control_mode: self.thermal_control_mode,
            weather_entity_configured: self.weather_entity.is_some(),
            chambre_stop_time: self.chambre_stop_time,
            location: self.location,
            chambre_humidity_configured: self.chambre_humidity_entity.is_some(),
            salon_humidity_configured: self.salon_humidity_entity.is_some(),
            chambre_mold_f_rsi: self.chambre_mold_f_rsi,
            salon_mold_f_rsi: self.salon_mold_f_rsi,
            trv_force_external: self.trv_force_external,
            trv_external_refresh_min: self.trv_external_refresh_min,
            trv_exercise_enabled: self.trv_exercise_enabled,
            no_effect_hours: self.no_effect_hours,
        }
    }
}

/// Required value, kept verbatim (secrets must not be altered); rejected when
/// missing or whitespace-only.
fn required(
    get: &impl Fn(&str) -> Option<String>,
    key: &'static str,
) -> Result<String, ConfigError> {
    match get(key) {
        None => Err(ConfigError::Missing(key)),
        Some(value) if value.trim().is_empty() => Err(ConfigError::Empty(key)),
        Some(value) => Ok(value),
    }
}

/// Optional non-secret value: trimmed, whitespace-only treated as unset.
fn optional(get: &impl Fn(&str) -> Option<String>, key: &'static str) -> Option<String> {
    match get(key) {
        Some(value) if !value.trim().is_empty() => Some(value.trim().to_owned()),
        _ => None,
    }
}

/// Optional secret value: kept verbatim, whitespace-only treated as unset.
fn optional_secret(get: &impl Fn(&str) -> Option<String>, key: &'static str) -> Option<String> {
    match get(key) {
        Some(value) if !value.trim().is_empty() => Some(value),
        _ => None,
    }
}

/// Optional entity id with an enabled-by-default semantic, deliberately
/// distinct from [`optional`]: an ABSENT variable falls back to `default`
/// (the feature is enabled out of the box), while a present-but-blank value
/// (`""` or whitespace-only) explicitly DISABLES the feature and returns
/// `None` — it must never silently fall back to the default entity id.
fn optional_entity_with_default(
    get: &impl Fn(&str) -> Option<String>,
    key: &'static str,
    default: &str,
) -> Option<String> {
    match get(key) {
        None => Some(default.to_owned()),
        Some(value) if value.trim().is_empty() => None,
        Some(value) => Some(value.trim().to_owned()),
    }
}

/// Parse an `f_Rsi` factor: absent or blank falls back to `default`, any
/// other value must be a finite float in `(0.0, 1.0]`.
fn parse_f_rsi(
    get: &impl Fn(&str) -> Option<String>,
    key: &'static str,
    default: f64,
) -> Result<f64, ConfigError> {
    match optional(get, key) {
        None => Ok(default),
        Some(raw) => {
            let value = raw
                .parse::<f64>()
                .map_err(|_| ConfigError::InvalidValue(key, format!("`{raw}` is not a float")))?;
            if !value.is_finite() || value <= 0.0 || value > 1.0 {
                return Err(ConfigError::InvalidValue(
                    key,
                    format!("must be finite within (0.0, 1.0], got {raw}"),
                ));
            }
            Ok(value)
        }
    }
}

/// Parse and validate a URL against an allow-list of schemes. URLs embedding
/// credentials are rejected so secrets never leak into logs or `Debug` output.
fn parse_url(key: &'static str, raw: &str, schemes: &[&str]) -> Result<Url, ConfigError> {
    let url =
        Url::parse(raw.trim()).map_err(|error| ConfigError::InvalidUrl(key, error.to_string()))?;
    if !schemes.contains(&url.scheme()) {
        return Err(ConfigError::InvalidUrl(
            key,
            format!("scheme `{}` is not allowed", url.scheme()),
        ));
    }
    if url.host_str().is_none() {
        return Err(ConfigError::InvalidUrl(key, "missing host".to_owned()));
    }
    if !url.username().is_empty() || url.password().is_some() {
        return Err(ConfigError::InvalidUrl(
            key,
            "embedded credentials are not allowed; use the dedicated secret variables".to_owned(),
        ));
    }
    Ok(url)
}

/// Validate and normalize the optional InfluxDB base URL for config and client use.
pub(crate) fn normalize_influx_url(raw: &str) -> Result<String, ConfigError> {
    parse_url(KEY_INFLUX_URL, raw, &["http", "https"])?;
    Ok(raw.trim().trim_end_matches('/').to_owned())
}

/// Derive the Home Assistant websocket URL (`/api/websocket`) from the base
/// URL, mapping http -> ws and https -> wss.
fn derive_ws_url(ha_url: &Url) -> Result<String, ConfigError> {
    let scheme = match ha_url.scheme() {
        "http" => "ws",
        "https" => "wss",
        other => {
            return Err(ConfigError::InvalidUrl(
                KEY_HA_URL,
                format!("cannot derive a websocket URL from scheme `{other}`"),
            ))
        }
    };
    let mut ws_url = ha_url.clone();
    ws_url.set_scheme(scheme).map_err(|_| {
        ConfigError::InvalidUrl(KEY_HA_URL, "cannot derive a websocket URL".to_owned())
    })?;
    let base_path = ha_url.path().trim_end_matches('/');
    ws_url.set_path(&format!("{base_path}/api/websocket"));
    ws_url.set_query(None);
    ws_url.set_fragment(None);
    Ok(ws_url.to_string())
}

fn parse_mqtt_port(get: &impl Fn(&str) -> Option<String>) -> Result<u16, ConfigError> {
    match optional(get, KEY_MQTT_PORT) {
        None => Ok(DEFAULT_MQTT_PORT),
        Some(raw) => {
            let port = raw.parse::<u16>().map_err(|_| {
                ConfigError::InvalidValue(KEY_MQTT_PORT, format!("`{raw}` is not a valid TCP port"))
            })?;
            if port == 0 {
                return Err(ConfigError::InvalidValue(
                    KEY_MQTT_PORT,
                    "port 0 is not connectable".to_owned(),
                ));
            }
            Ok(port)
        }
    }
}

fn parse_in_flight_ttl(get: &impl Fn(&str) -> Option<String>) -> Result<u64, ConfigError> {
    match optional(get, KEY_IN_FLIGHT_TTL_S) {
        None => Ok(DEFAULT_IN_FLIGHT_TTL_S),
        Some(raw) => {
            let ttl = raw.parse::<u64>().map_err(|_| {
                ConfigError::InvalidValue(
                    KEY_IN_FLIGHT_TTL_S,
                    format!("`{raw}` is not an integer number of seconds"),
                )
            })?;
            if !(IN_FLIGHT_TTL_MIN_S..=IN_FLIGHT_TTL_MAX_S).contains(&ttl) {
                return Err(ConfigError::InvalidValue(
                    KEY_IN_FLIGHT_TTL_S,
                    format!(
                        "must be within {IN_FLIGHT_TTL_MIN_S}..={IN_FLIGHT_TTL_MAX_S}, got {ttl}"
                    ),
                ));
            }
            Ok(ttl)
        }
    }
}

fn parse_vicare_target_service(
    get: &impl Fn(&str) -> Option<String>,
) -> Result<String, ConfigError> {
    match optional(get, KEY_VICARE_TARGET_SERVICE) {
        None => Ok(DEFAULT_VICARE_TARGET_SERVICE.to_owned()),
        Some(raw) if raw == "number" || raw == "entity" => Ok(raw),
        Some(raw) => Err(ConfigError::InvalidValue(
            KEY_VICARE_TARGET_SERVICE,
            format!("expected `number` or `entity`, got `{raw}`"),
        )),
    }
}

fn parse_notify_services(get: &impl Fn(&str) -> Option<String>) -> Vec<String> {
    match optional(get, KEY_NOTIFY_SERVICES) {
        None => vec![DEFAULT_NOTIFY_SERVICE.to_owned()],
        Some(raw) => {
            let services: Vec<String> = raw
                .split(',')
                .map(str::trim)
                .filter(|service| !service.is_empty())
                .map(str::to_owned)
                .collect();
            if services.is_empty() {
                vec![DEFAULT_NOTIFY_SERVICE.to_owned()]
            } else {
                services
            }
        }
    }
}

fn parse_daily_quota(get: &impl Fn(&str) -> Option<String>) -> Result<u32, ConfigError> {
    match optional(get, KEY_DAILY_QUOTA) {
        None => Ok(DEFAULT_DAILY_QUOTA),
        Some(raw) => {
            let quota = raw.parse::<u32>().map_err(|_| {
                ConfigError::InvalidValue(KEY_DAILY_QUOTA, format!("`{raw}` is not an integer"))
            })?;
            if quota == 0 {
                return Err(ConfigError::InvalidValue(
                    KEY_DAILY_QUOTA,
                    "quota must be greater than zero".to_owned(),
                ));
            }
            Ok(quota)
        }
    }
}

fn parse_bool(
    get: &impl Fn(&str) -> Option<String>,
    key: &'static str,
    default: bool,
) -> Result<bool, ConfigError> {
    match optional(get, key) {
        None => Ok(default),
        Some(raw) => match raw.to_ascii_lowercase().as_str() {
            "1" | "true" | "yes" | "on" => Ok(true),
            "0" | "false" | "no" | "off" => Ok(false),
            _ => Err(ConfigError::InvalidValue(
                key,
                format!("`{raw}` is not a boolean"),
            )),
        },
    }
}

fn parse_telegram(
    get: &impl Fn(&str) -> Option<String>,
) -> Result<Option<TelegramConfig>, ConfigError> {
    let bot_token = optional_secret(get, KEY_TELEGRAM_BOT_TOKEN);
    let chat_id = optional(get, KEY_TELEGRAM_CHAT_ID);
    match (bot_token, chat_id) {
        (None, None) => Ok(None),
        (Some(bot_token), Some(chat_id)) => Ok(Some(TelegramConfig { bot_token, chat_id })),
        _ => Err(ConfigError::IncompletePair(
            KEY_TELEGRAM_BOT_TOKEN,
            KEY_TELEGRAM_CHAT_ID,
        )),
    }
}

fn parse_influx(
    get: &impl Fn(&str) -> Option<String>,
) -> Result<Option<InfluxConfig>, ConfigError> {
    let url = optional(get, KEY_INFLUX_URL);
    let token = optional_secret(get, KEY_INFLUX_TOKEN);
    let (url, token) = match (url, token) {
        (None, None) => return Ok(None),
        (Some(url), Some(token)) => (url, token),
        _ => {
            return Err(ConfigError::IncompletePair(
                KEY_INFLUX_URL,
                KEY_INFLUX_TOKEN,
            ))
        }
    };
    Ok(Some(InfluxConfig {
        url: normalize_influx_url(&url)?,
        org: optional(get, KEY_INFLUX_ORG).unwrap_or_else(|| DEFAULT_INFLUX_ORG.to_owned()),
        bucket: optional(get, KEY_INFLUX_BUCKET)
            .unwrap_or_else(|| DEFAULT_INFLUX_BUCKET.to_owned()),
        token,
    }))
}

fn parse_thermal_control_mode(
    get: &impl Fn(&str) -> Option<String>,
) -> Result<ThermalControlMode, ConfigError> {
    match optional(get, KEY_THERMAL_CONTROL_MODE) {
        None => Ok(ThermalControlMode::Shadow),
        Some(raw) => raw.parse::<ThermalControlMode>().map_err(|_| {
            ConfigError::InvalidValue(
                KEY_THERMAL_CONTROL_MODE,
                format!("expected `shadow`, `schedule` or `full`, got `{raw}`"),
            )
        }),
    }
}

/// Optional `(latitude, longitude)` pair: both set or both unset, finite and
/// within `[-90, 90]` / `[-180, 180]`.
fn parse_location(
    get: &impl Fn(&str) -> Option<String>,
) -> Result<Option<(f64, f64)>, ConfigError> {
    let latitude = optional(get, KEY_LATITUDE);
    let longitude = optional(get, KEY_LONGITUDE);
    let (latitude, longitude) = match (latitude, longitude) {
        (None, None) => return Ok(None),
        (Some(lat), Some(lon)) => (lat, lon),
        _ => {
            return Err(ConfigError::IncompletePair(KEY_LATITUDE, KEY_LONGITUDE));
        }
    };
    let lat = latitude.parse::<f64>().map_err(|_| {
        ConfigError::InvalidValue(KEY_LATITUDE, format!("`{latitude}` is not a float"))
    })?;
    let lon = longitude.parse::<f64>().map_err(|_| {
        ConfigError::InvalidValue(KEY_LONGITUDE, format!("`{longitude}` is not a float"))
    })?;
    if !lat.is_finite() || !(-90.0..=90.0).contains(&lat) {
        return Err(ConfigError::InvalidValue(
            KEY_LATITUDE,
            format!("must be finite within [-90, 90], got {lat}"),
        ));
    }
    if !lon.is_finite() || !(-180.0..=180.0).contains(&lon) {
        return Err(ConfigError::InvalidValue(
            KEY_LONGITUDE,
            format!("must be finite within [-180, 180], got {lon}"),
        ));
    }
    Ok(Some((lat, lon)))
}

/// Optional `HH:MM` wall-clock time (00..=23, 00..=59) for the Lot 2 chambre
/// early stop.
fn parse_chambre_stop_time(
    get: &impl Fn(&str) -> Option<String>,
) -> Result<Option<(u32, u32)>, ConfigError> {
    let Some(raw) = optional(get, KEY_CHAMBRE_STOP_TIME) else {
        return Ok(None);
    };
    let invalid = || {
        ConfigError::InvalidValue(
            KEY_CHAMBRE_STOP_TIME,
            format!("expected `HH:MM` with hour 00..=23 and minute 00..=59, got `{raw}`"),
        )
    };
    let (hour, minute) = raw.split_once(':').ok_or_else(invalid)?;
    let hour = hour.parse::<u32>().map_err(|_| invalid())?;
    let minute = minute.parse::<u32>().map_err(|_| invalid())?;
    if hour > 23 || minute > 59 {
        return Err(invalid());
    }
    Ok(Some((hour, minute)))
}

/// Parse the TRV external-value refresh period: absent or blank falls back
/// to [`DEFAULT_TRV_EXTERNAL_REFRESH_MIN`], any other value must be an
/// integer number of minutes `>= 0` (`0` disables the refresh). Negative or
/// non-numeric values are rejected.
fn parse_trv_external_refresh_min(
    get: &impl Fn(&str) -> Option<String>,
) -> Result<u32, ConfigError> {
    match optional(get, KEY_TRV_EXTERNAL_REFRESH_MIN) {
        None => Ok(DEFAULT_TRV_EXTERNAL_REFRESH_MIN),
        Some(raw) => raw.parse::<u32>().map_err(|_| {
            ConfigError::InvalidValue(
                KEY_TRV_EXTERNAL_REFRESH_MIN,
                format!("`{raw}` is not an integer number of minutes >= 0"),
            )
        }),
    }
}

/// Parse the « heating without effect » watch duration: absent or blank
/// falls back to [`DEFAULT_NO_EFFECT_HOURS`], any other value must be an
/// integer number of hours `>= 0` (`0` disables the watch). Negative or
/// non-numeric values are rejected.
fn parse_no_effect_hours(get: &impl Fn(&str) -> Option<String>) -> Result<u32, ConfigError> {
    match optional(get, KEY_NO_EFFECT_HOURS) {
        None => Ok(DEFAULT_NO_EFFECT_HOURS),
        Some(raw) => raw.parse::<u32>().map_err(|_| {
            ConfigError::InvalidValue(
                KEY_NO_EFFECT_HOURS,
                format!("`{raw}` is not an integer number of hours >= 0"),
            )
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lookup<'a>(pairs: &'a [(&'a str, &'a str)]) -> impl Fn(&str) -> Option<String> + 'a {
        move |key| {
            pairs
                .iter()
                .find(|(candidate, _)| *candidate == key)
                .map(|(_, value)| (*value).to_owned())
        }
    }

    const MINIMAL: &[(&str, &str)] = &[
        ("HA_URL", "http://127.0.0.1:8123"),
        ("HA_TOKEN", "token"),
        ("MQTT_HOST", "127.0.0.1"),
    ];

    #[test]
    fn minimal_config_uses_documented_defaults() {
        let config = Config::from_lookup(lookup(MINIMAL)).unwrap();
        assert_eq!(config.ha_url, "http://127.0.0.1:8123");
        assert_eq!(config.ha_ws_url, "ws://127.0.0.1:8123/api/websocket");
        assert_eq!(config.ha_token, "token");
        assert_eq!(config.mqtt_host, "127.0.0.1");
        assert_eq!(config.mqtt_port, DEFAULT_MQTT_PORT);
        assert_eq!(config.mqtt_username, None);
        assert_eq!(config.mqtt_password, None);
        assert_eq!(config.sqlite_path, DEFAULT_SQLITE_PATH);
        assert!(config.control_domains.is_empty());
        assert_eq!(config.shadow_prefix, DEFAULT_SHADOW_PREFIX);
        assert_eq!(config.in_flight_ttl_s, 105);
        assert_eq!(config.vicare_target_service, DEFAULT_VICARE_TARGET_SERVICE);
        assert_eq!(config.daily_quota, 200);
        assert_eq!(config.discord_webhook_url, None);
        assert_eq!(config.telegram, None);
        assert_eq!(config.influx, None);
        assert!(!config.puits_normal_enabled);
        assert!(config.corrected_metrics);
    }

    #[test]
    fn https_base_url_derives_a_wss_websocket_url() {
        let pairs = [
            ("HA_URL", "https://ha.example.com"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(config.ha_ws_url, "wss://ha.example.com/api/websocket");
    }

    #[test]
    fn explicit_ws_url_is_validated_and_kept() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_WS_URL", "wss://ws.example.com/api/websocket"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(config.ha_ws_url, "wss://ws.example.com/api/websocket");

        let bad = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_WS_URL", "http://ws.example.com/api/websocket"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
        ];
        assert!(matches!(
            Config::from_lookup(lookup(&bad)),
            Err(ConfigError::InvalidUrl(KEY_HA_WS_URL, _))
        ));
    }

    #[test]
    fn missing_or_empty_required_values_are_rejected() {
        assert_eq!(
            Config::from_lookup(lookup(&[])),
            Err(ConfigError::Missing(KEY_HA_URL))
        );
        let no_token = [("HA_URL", "http://127.0.0.1:8123"), ("MQTT_HOST", "broker")];
        assert_eq!(
            Config::from_lookup(lookup(&no_token)),
            Err(ConfigError::Missing(KEY_HA_TOKEN))
        );
        let blank_token = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "   "),
            ("MQTT_HOST", "broker"),
        ];
        assert_eq!(
            Config::from_lookup(lookup(&blank_token)),
            Err(ConfigError::Empty(KEY_HA_TOKEN))
        );
        let no_host = [("HA_URL", "http://127.0.0.1:8123"), ("HA_TOKEN", "token")];
        assert_eq!(
            Config::from_lookup(lookup(&no_host)),
            Err(ConfigError::Missing(KEY_MQTT_HOST))
        );
    }

    #[test]
    fn invalid_urls_are_rejected() {
        for bad_url in [
            "not-a-url",
            "ftp://127.0.0.1:8123",
            "http://user:pass@127.0.0.1:8123",
            "http://",
        ] {
            let pairs = [
                ("HA_URL", bad_url),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidUrl(KEY_HA_URL, _))
                ),
                "expected {bad_url} to be rejected"
            );
        }
    }

    #[test]
    fn in_flight_ttl_bounds_are_enforced() {
        for (raw, expected) in [("90", 90), ("105", 105), ("120", 120)] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_IN_FLIGHT_TTL_S", raw),
            ];
            let config = Config::from_lookup(lookup(&pairs)).unwrap();
            assert_eq!(config.in_flight_ttl_s, expected);
        }
        for raw in ["89", "121", "0", "abc", "10.5"] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_IN_FLIGHT_TTL_S", raw),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidValue(KEY_IN_FLIGHT_TTL_S, _))
                ),
                "expected TTL {raw} to be rejected"
            );
        }
    }

    #[test]
    fn control_domains_are_parsed_and_validated() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_CONTROL_DOMAINS", "heating, trv"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(
            config.control_domains,
            BTreeSet::from([ControlDomain::Heating, ControlDomain::Trv])
        );

        let none = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_CONTROL_DOMAINS", "none"),
        ];
        assert!(Config::from_lookup(lookup(&none))
            .unwrap()
            .control_domains
            .is_empty());

        let bogus = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_CONTROL_DOMAINS", "heating,bogus"),
        ];
        assert!(matches!(
            Config::from_lookup(lookup(&bogus)),
            Err(ConfigError::ControlDomains(_))
        ));
    }

    #[test]
    fn telegram_pair_must_be_complete() {
        let token_only = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("TELEGRAM_BOT_TOKEN", "telegram-token"),
        ];
        assert_eq!(
            Config::from_lookup(lookup(&token_only)),
            Err(ConfigError::IncompletePair(
                KEY_TELEGRAM_BOT_TOKEN,
                KEY_TELEGRAM_CHAT_ID
            ))
        );
        let chat_only = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("TELEGRAM_CHAT_ID", "42"),
        ];
        assert_eq!(
            Config::from_lookup(lookup(&chat_only)),
            Err(ConfigError::IncompletePair(
                KEY_TELEGRAM_BOT_TOKEN,
                KEY_TELEGRAM_CHAT_ID
            ))
        );
        let both = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("TELEGRAM_BOT_TOKEN", "telegram-token"),
            ("TELEGRAM_CHAT_ID", "42"),
        ];
        let config = Config::from_lookup(lookup(&both)).unwrap();
        assert_eq!(
            config.telegram,
            Some(TelegramConfig {
                bot_token: "telegram-token".to_owned(),
                chat_id: "42".to_owned(),
            })
        );
    }

    #[test]
    fn mqtt_port_and_booleans_are_validated() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("MQTT_PORT", "8883"),
            ("HESTIA_PUITS_NORMAL_ENABLED", "yes"),
            ("HESTIA_CORRECTED_METRICS", "0"),
            ("HESTIA_MAX_VICARE_WRITES_PER_DAY", "450"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(config.mqtt_port, 8883);
        assert!(config.puits_normal_enabled);
        assert!(!config.corrected_metrics);
        assert_eq!(config.daily_quota, 450);

        for (key, raw) in [
            (KEY_MQTT_PORT, "0"),
            (KEY_MQTT_PORT, "70000"),
            (KEY_MQTT_PORT, "abc"),
            (KEY_PUITS_NORMAL, "maybe"),
            (KEY_CORRECTED_METRICS, "2"),
            (KEY_DAILY_QUOTA, "-1"),
        ] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                (key, raw),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidValue(_, _))
                ),
                "expected {key}={raw} to be rejected"
            );
        }
    }

    #[test]
    fn debug_redacts_every_secret() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "ha-token-value"),
            ("MQTT_HOST", "broker"),
            ("MQTT_USER", "mqtt-user-value"),
            ("MQTT_PASS", "mqtt-pass-value"),
            (
                "DISCORD_WEBHOOK_URL",
                "https://example.invalid/webhook/secret",
            ),
            ("TELEGRAM_BOT_TOKEN", "telegram-token-value"),
            ("TELEGRAM_CHAT_ID", "42"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        let debug = format!("{config:?}");
        for secret in [
            "ha-token-value",
            "mqtt-user-value",
            "mqtt-pass-value",
            "example.invalid/webhook",
            "telegram-token-value",
        ] {
            assert!(!debug.contains(secret), "debug leaked {secret}: {debug}");
        }
        assert!(debug.contains(REDACTED));
        // Non-secret fields remain visible for operators.
        assert!(debug.contains("http://127.0.0.1:8123"));
        assert!(debug.contains("broker"));
        assert!(debug.contains("42"));
    }

    #[test]
    fn influx_partial_pair_is_rejected() {
        for pairs in [
            vec![
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("INFLUX_URL", "http://127.0.0.1:8086"),
            ],
            vec![
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("INFLUX_TOKEN", "influx-secret"),
            ],
        ] {
            assert_eq!(
                Config::from_lookup(lookup(&pairs)),
                Err(ConfigError::IncompletePair(
                    KEY_INFLUX_URL,
                    KEY_INFLUX_TOKEN
                ))
            );
        }
    }

    #[test]
    fn influx_complete_pair_uses_defaults_and_trims_trailing_slashes() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("INFLUX_URL", "http://127.0.0.1:8086///"),
            ("INFLUX_TOKEN", "influx-secret"),
        ];

        let config = Config::from_lookup(lookup(&pairs)).unwrap();

        assert_eq!(
            config.influx,
            Some(InfluxConfig {
                url: "http://127.0.0.1:8086".to_owned(),
                org: "homeassistant".to_owned(),
                bucket: "heating".to_owned(),
                token: "influx-secret".to_owned(),
            })
        );
    }

    #[test]
    fn influx_custom_org_and_bucket_are_preserved() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("INFLUX_URL", "https://influx.example.com/root/"),
            ("INFLUX_TOKEN", "influx-secret"),
            ("INFLUX_ORG", "custom-org"),
            ("INFLUX_BUCKET", "custom-bucket"),
        ];

        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        let influx = config.influx.unwrap();

        assert_eq!(influx.url, "https://influx.example.com/root");
        assert_eq!(influx.org, "custom-org");
        assert_eq!(influx.bucket, "custom-bucket");
    }

    #[test]
    fn influx_rejects_a_non_http_scheme() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("INFLUX_URL", "ftp://127.0.0.1:8086"),
            ("INFLUX_TOKEN", "influx-secret"),
        ];

        assert!(matches!(
            Config::from_lookup(lookup(&pairs)),
            Err(ConfigError::InvalidUrl(KEY_INFLUX_URL, _))
        ));
    }

    #[test]
    fn influx_debug_redacts_the_token() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("INFLUX_URL", "http://127.0.0.1:8086"),
            ("INFLUX_TOKEN", "influx-token-value"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        let influx = config.influx.as_ref().unwrap();

        let direct = format!("{influx:?}");
        let nested = format!("{config:?}");

        for debug in [&direct, &nested] {
            assert!(!debug.contains("influx-token-value"), "leaked: {debug}");
            assert!(debug.contains(REDACTED));
        }
        assert!(direct.contains("homeassistant"));
        assert!(direct.contains("heating"));
    }

    #[test]
    fn domain_config_mirrors_the_installation_properties() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_CONTROL_DOMAINS", "ecs"),
            ("HESTIA_PUITS_NORMAL_ENABLED", "true"),
            ("HESTIA_CORRECTED_METRICS", "false"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        let domain = config.domain_config();
        assert!(domain.puits_normal_enabled);
        assert!(!domain.corrected_metrics);
        assert_eq!(domain.control_domains, BTreeSet::from([ControlDomain::Ecs]));
    }

    #[test]
    fn thermal_defaults_are_shadow_and_unconfigured() {
        let config = Config::from_lookup(lookup(MINIMAL)).unwrap();
        assert_eq!(config.thermal_control_mode, ThermalControlMode::Shadow);
        assert_eq!(config.weather_entity, None);
        assert_eq!(config.location, None);
        assert_eq!(config.chambre_stop_time, None);
        let domain = config.domain_config();
        assert_eq!(domain.thermal_control_mode, ThermalControlMode::Shadow);
        assert!(!domain.weather_entity_configured);
        assert_eq!(domain.location, None);
        assert_eq!(domain.chambre_stop_time, None);
    }

    #[test]
    fn thermal_control_mode_is_parsed_and_validated() {
        for (raw, expected) in [
            ("shadow", ThermalControlMode::Shadow),
            ("schedule", ThermalControlMode::Schedule),
            ("full", ThermalControlMode::Full),
            ("Full", ThermalControlMode::Full),
        ] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_THERMAL_CONTROL_MODE", raw),
            ];
            let config = Config::from_lookup(lookup(&pairs)).unwrap();
            assert_eq!(config.thermal_control_mode, expected, "{raw}");
        }
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_THERMAL_CONTROL_MODE", "turbo"),
        ];
        assert!(matches!(
            Config::from_lookup(lookup(&pairs)),
            Err(ConfigError::InvalidValue(KEY_THERMAL_CONTROL_MODE, _))
        ));
    }

    #[test]
    fn location_requires_a_complete_valid_pair() {
        // Both set: accepted and passed to the domain config.
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_LATITUDE", "49.12"),
            ("HESTIA_LONGITUDE", "6.17"),
            ("HESTIA_WEATHER_ENTITY", "weather.forecast_maison"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(config.location, Some((49.12, 6.17)));
        assert_eq!(
            config.weather_entity.as_deref(),
            Some("weather.forecast_maison")
        );
        let domain = config.domain_config();
        assert_eq!(domain.location, Some((49.12, 6.17)));
        assert!(domain.weather_entity_configured);
        // Half pair: rejected.
        for pairs in [
            vec![
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_LATITUDE", "49.12"),
            ],
            vec![
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_LONGITUDE", "6.17"),
            ],
        ] {
            assert_eq!(
                Config::from_lookup(lookup(&pairs)),
                Err(ConfigError::IncompletePair(KEY_LATITUDE, KEY_LONGITUDE))
            );
        }
        // Out of range or non-finite: rejected.
        for (key, raw) in [
            (KEY_LATITUDE, "91.0"),
            (KEY_LATITUDE, "-90.1"),
            (KEY_LATITUDE, "abc"),
            (KEY_LATITUDE, "NaN"),
            (KEY_LONGITUDE, "180.5"),
            (KEY_LONGITUDE, "inf"),
        ] {
            let (lat, lon) = if key == KEY_LATITUDE {
                (raw, "6.0")
            } else {
                ("49.0", raw)
            };
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                (KEY_LATITUDE, lat),
                (KEY_LONGITUDE, lon),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidValue(_, _))
                ),
                "expected {key}={raw} to be rejected"
            );
        }
    }

    #[test]
    fn chambre_stop_time_is_validated() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_CHAMBRE_STOP_TIME", "21:30"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(config.chambre_stop_time, Some((21, 30)));
        assert_eq!(config.domain_config().chambre_stop_time, Some((21, 30)));
        for raw in ["24:00", "21:60", "9:5:00", "abc", "21h30", "-1:30"] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_CHAMBRE_STOP_TIME", raw),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidValue(KEY_CHAMBRE_STOP_TIME, _))
                ),
                "expected `{raw}` to be rejected"
            );
        }
    }

    #[test]
    fn debug_prints_the_new_non_secret_fields() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_THERMAL_CONTROL_MODE", "schedule"),
            ("HESTIA_WEATHER_ENTITY", "weather.forecast_maison"),
            ("HESTIA_LATITUDE", "49.12"),
            ("HESTIA_LONGITUDE", "6.17"),
            ("HESTIA_CHAMBRE_STOP_TIME", "21:30"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        let debug = format!("{config:?}");
        assert!(debug.contains("Schedule"), "{debug}");
        assert!(debug.contains("weather.forecast_maison"), "{debug}");
        assert!(debug.contains("49.12"), "{debug}");
        assert!(debug.contains("(21, 30)"), "{debug}");
    }

    #[test]
    fn humidity_entity_absent_defaults_to_enabled_empty_disables() {
        // Absent variable (EnvVarError::NotPresent) => default entity, enabled.
        let config = Config::from_lookup(lookup(MINIMAL)).unwrap();
        assert_eq!(
            config.chambre_humidity_entity.as_deref(),
            Some("sensor.thermo_1_humidity")
        );
        assert_eq!(
            config.salon_humidity_entity.as_deref(),
            Some("sensor.thermo_2_humidity")
        );
        assert!(config.domain_config().chambre_humidity_configured);
        assert!(config.domain_config().salon_humidity_configured);

        // Present but empty ("") => explicitly DISABLED, no default fallback.
        for blank in ["", "   "] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_CHAMBRE_HUMIDITY_ENTITY", blank),
                ("HESTIA_SALON_HUMIDITY_ENTITY", blank),
            ];
            let config = Config::from_lookup(lookup(&pairs)).unwrap();
            assert_eq!(config.chambre_humidity_entity, None, "blank {blank:?}");
            assert_eq!(config.salon_humidity_entity, None, "blank {blank:?}");
            assert!(!config.domain_config().chambre_humidity_configured);
            assert!(!config.domain_config().salon_humidity_configured);
        }

        // Custom value => trimmed and kept.
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_CHAMBRE_HUMIDITY_ENTITY", "  sensor.custom_rh  "),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(
            config.chambre_humidity_entity.as_deref(),
            Some("sensor.custom_rh")
        );
        // The salon keeps its default when only the chambre is overridden.
        assert_eq!(
            config.salon_humidity_entity.as_deref(),
            Some("sensor.thermo_2_humidity")
        );
    }

    #[test]
    fn mold_f_rsi_defaults_validation_and_per_room_fallback() {
        // Absent => 0.65 everywhere.
        let config = Config::from_lookup(lookup(MINIMAL)).unwrap();
        assert_eq!(config.mold_f_rsi, 0.65);
        assert_eq!(config.chambre_mold_f_rsi, 0.65);
        assert_eq!(config.salon_mold_f_rsi, 0.65);
        let domain = config.domain_config();
        assert_eq!(domain.chambre_mold_f_rsi, 0.65);
        assert_eq!(domain.salon_mold_f_rsi, 0.65);

        // Global override propagates to both rooms; per-room overrides win.
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_MOLD_F_RSI", "0.7"),
            ("HESTIA_CHAMBRE_MOLD_F_RSI", "0.62"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(config.mold_f_rsi, 0.7);
        assert_eq!(config.chambre_mold_f_rsi, 0.62);
        assert_eq!(config.salon_mold_f_rsi, 0.7, "salon falls back to global");

        // Empty per-room override falls back to the global value too.
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_MOLD_F_RSI", "0.7"),
            ("HESTIA_SALON_MOLD_F_RSI", ""),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        assert_eq!(config.salon_mold_f_rsi, 0.7);

        // Boundary value 1.0 is accepted; everything outside (0, 1] or
        // non-finite is rejected, on the global key and the per-room keys.
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_MOLD_F_RSI", "1.0"),
        ];
        assert_eq!(Config::from_lookup(lookup(&pairs)).unwrap().mold_f_rsi, 1.0);
        for (key, raw) in [
            (KEY_MOLD_F_RSI, "0"),
            (KEY_MOLD_F_RSI, "-0.5"),
            (KEY_MOLD_F_RSI, "1.5"),
            (KEY_MOLD_F_RSI, "NaN"),
            (KEY_MOLD_F_RSI, "inf"),
            (KEY_MOLD_F_RSI, "abc"),
            (KEY_CHAMBRE_MOLD_F_RSI, "0"),
            (KEY_CHAMBRE_MOLD_F_RSI, "2"),
            (KEY_SALON_MOLD_F_RSI, "-1"),
            (KEY_SALON_MOLD_F_RSI, "NaN"),
        ] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                (key, raw),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidValue(_, _))
                ),
                "expected {key}={raw} to be rejected"
            );
        }
    }

    #[test]
    fn debug_prints_the_mold_fields() {
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_CHAMBRE_HUMIDITY_ENTITY", "sensor.custom_rh"),
            ("HESTIA_MOLD_F_RSI", "0.7"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        let debug = format!("{config:?}");
        assert!(debug.contains("sensor.custom_rh"), "{debug}");
        assert!(debug.contains("0.7"), "{debug}");
    }

    #[test]
    fn trv_external_defaults_are_off_and_thirty_minutes() {
        let config = Config::from_lookup(lookup(MINIMAL)).unwrap();
        assert!(!config.trv_force_external);
        assert_eq!(
            config.trv_external_refresh_min,
            DEFAULT_TRV_EXTERNAL_REFRESH_MIN
        );
        assert_eq!(config.trv_external_refresh_min, 30);
        let domain = config.domain_config();
        assert!(!domain.trv_force_external);
        assert_eq!(domain.trv_external_refresh_min, 30);
        // Both fields are visible in Debug (they are not secrets).
        let debug = format!("{config:?}");
        assert!(debug.contains("trv_force_external: false"), "{debug}");
        assert!(debug.contains("trv_external_refresh_min: 30"), "{debug}");
    }

    #[test]
    fn trv_force_external_parses_like_the_other_bool_flags() {
        for (raw, expected) in [
            ("true", true),
            ("1", true),
            ("yes", true),
            ("on", true),
            ("false", false),
            ("0", false),
            ("no", false),
            ("off", false),
        ] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_TRV_FORCE_EXTERNAL", raw),
            ];
            let config = Config::from_lookup(lookup(&pairs)).unwrap();
            assert_eq!(config.trv_force_external, expected, "{raw}");
            assert_eq!(config.domain_config().trv_force_external, expected, "{raw}");
        }
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_TRV_FORCE_EXTERNAL", "maybe"),
        ];
        assert!(matches!(
            Config::from_lookup(lookup(&pairs)),
            Err(ConfigError::InvalidValue(KEY_TRV_FORCE_EXTERNAL, _))
        ));
    }

    #[test]
    fn trv_exercise_defaults_off_and_parses_like_the_other_bool_flags() {
        // Absent => false everywhere (Config, DomainConfig, Debug output).
        let config = Config::from_lookup(lookup(MINIMAL)).unwrap();
        assert!(!config.trv_exercise_enabled);
        assert!(!config.domain_config().trv_exercise_enabled);
        let debug = format!("{config:?}");
        assert!(debug.contains("trv_exercise_enabled: false"), "{debug}");

        for (raw, expected) in [
            ("true", true),
            ("1", true),
            ("yes", true),
            ("on", true),
            ("false", false),
            ("0", false),
            ("no", false),
            ("off", false),
        ] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_TRV_EXERCISE_ENABLED", raw),
            ];
            let config = Config::from_lookup(lookup(&pairs)).unwrap();
            assert_eq!(config.trv_exercise_enabled, expected, "{raw}");
            assert_eq!(
                config.domain_config().trv_exercise_enabled,
                expected,
                "{raw}"
            );
        }
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_TRV_EXERCISE_ENABLED", "maybe"),
        ];
        assert!(matches!(
            Config::from_lookup(lookup(&pairs)),
            Err(ConfigError::InvalidValue(KEY_TRV_EXERCISE_ENABLED, _))
        ));
        // The field is visible in Debug when enabled (not a secret).
        let pairs = [
            ("HA_URL", "http://127.0.0.1:8123"),
            ("HA_TOKEN", "token"),
            ("MQTT_HOST", "broker"),
            ("HESTIA_TRV_EXERCISE_ENABLED", "true"),
        ];
        let config = Config::from_lookup(lookup(&pairs)).unwrap();
        let debug = format!("{config:?}");
        assert!(debug.contains("trv_exercise_enabled: true"), "{debug}");
    }

    #[test]
    fn trv_external_refresh_min_accepts_zero_and_rejects_negative_or_non_numeric() {
        for (raw, expected) in [("0", 0), ("30", 30), ("15", 15), ("1440", 1440)] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_TRV_EXTERNAL_REFRESH_MIN", raw),
            ];
            let config = Config::from_lookup(lookup(&pairs)).unwrap();
            assert_eq!(config.trv_external_refresh_min, expected, "{raw}");
            assert_eq!(
                config.domain_config().trv_external_refresh_min,
                expected,
                "{raw}"
            );
        }
        for raw in ["-1", "abc", "10.5", "1e3", " 12x"] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_TRV_EXTERNAL_REFRESH_MIN", raw),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidValue(KEY_TRV_EXTERNAL_REFRESH_MIN, _))
                ),
                "expected refresh {raw} to be rejected"
            );
        }
    }

    #[test]
    fn no_effect_hours_defaults_to_two_and_validates() {
        // Absent: default 2, wired into the domain config and Debug.
        let config = Config::from_lookup(lookup(MINIMAL)).unwrap();
        assert_eq!(config.no_effect_hours, DEFAULT_NO_EFFECT_HOURS);
        assert_eq!(config.no_effect_hours, 2);
        assert_eq!(config.domain_config().no_effect_hours, 2);
        let debug = format!("{config:?}");
        assert!(debug.contains("no_effect_hours: 2"), "{debug}");
        // Explicit values, including 0 (disabled).
        for (raw, expected) in [("0", 0), ("1", 1), ("2", 2), ("24", 24)] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_NO_EFFECT_HOURS", raw),
            ];
            let config = Config::from_lookup(lookup(&pairs)).unwrap();
            assert_eq!(config.no_effect_hours, expected, "{raw}");
            assert_eq!(config.domain_config().no_effect_hours, expected, "{raw}");
        }
        // Negative, non-numeric or float values are rejected.
        for raw in ["-1", "abc", "1.5", "1e3", " 2x"] {
            let pairs = [
                ("HA_URL", "http://127.0.0.1:8123"),
                ("HA_TOKEN", "token"),
                ("MQTT_HOST", "broker"),
                ("HESTIA_NO_EFFECT_HOURS", raw),
            ];
            assert!(
                matches!(
                    Config::from_lookup(lookup(&pairs)),
                    Err(ConfigError::InvalidValue(KEY_NO_EFFECT_HOURS, _))
                ),
                "expected no_effect_hours {raw} to be rejected"
            );
        }
    }
}
