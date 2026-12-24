//! Gas domain: weather-normalised targets, daily energy registers, Gazpar
//! reconciliation and gas analytics sensors.
//!
//! The module is a pure function of the supplied [`WorldSnapshot`], the
//! persisted [`EngineState`] and the caller-provided `now_ms`; it never reads
//! a clock, a network service, a secret, or a live Home Assistant/MQTT
//! connection. Shared calendar arithmetic comes from [`crate::clock`] and
//! shared interval/integration geometry from [`crate::store::queries`].
//!
//! Load-bearing invariants:
//!
//! * No silent zeros. An invalid HA reading never becomes `0.0`; unavailable
//!   values are published as the explicit state `unknown`, and the resilient
//!   DJU retains its last valid persisted value instead of dropping to zero.
//! * Exact Europe/Paris calendar days. Daily energy registers are keyed by
//!   the exact `YYYY-MM-DD` local date and burner intervals are intersected
//!   with the local day window, so a register never shifts into its
//!   neighbour at midnight and no false 200 % ratio spike can appear.
//! * Proposed commands never confirm themselves: only observed HA values
//!   advance the tracked converter factor.
//! * Ratios and alerts are computed only from valid inputs; invalid data
//!   yields `None` (published `unknown`), never a fabricated number.
//! * Register ownership is respected: the telemetry domain creates the daily
//!   registers and owns the burner/estimated fields; this module writes only
//!   the gas-owned fields (`avg_dju`, `ref_kwh`, `target_kwh`, `gazpar_*`,
//!   `converter_factor`) and never creates or rewrites a register.

use super::model::{EngineState, WorldSnapshot};
use super::telemetry::{legacy_condensation_point_pct, TelemetryDecision};
use super::types::{
    Alert, BinaryInterval, Command, CommandAction, ControlDomain, DailyEnergy, HelperValue,
    IntervalKind, SensorReading, SensorValue, Severity, TempSample,
};
use crate::clock::{paris_date, paris_datetime, paris_day_start_ms};
use crate::store::queries::{
    burner_dhw_split, intersect, step_average_24h, MsInterval, WINDOW_24H_MS,
};
use chrono::{DateTime, Datelike, Duration, NaiveDate, Timelike};
use chrono_tz::Tz;

/// Explicit HA states published when a value cannot be computed from valid data.
const UNKNOWN: &str = "unknown";
const UNAVAILABLE: &str = "unavailable";

/// `TempSample.sensor_key` of the outside-temperature feed integrated here.
const OUTSIDE_SAMPLE_KEY: &str = "outside";

/// Cumulative diurnal consumption profile (25 hourly points, 00:00..24:00)
/// calibrated on real days; drives `sensor.gaz_fraction_journee_ecoulee`.
const DIURNAL_POINTS: [f64; 25] = [
    0.000, 0.035, 0.045, 0.059, 0.088, 0.112, 0.135, 0.170, 0.198, 0.235, 0.290, 0.345, 0.400,
    0.451, 0.492, 0.538, 0.586, 0.639, 0.688, 0.741, 0.867, 0.923, 0.972, 0.981, 1.000,
];
const FRACTION_MIN: f64 = 0.05;
const FRACTION_MAX: f64 = 1.0;

/// Reference (pre-optimisation) consumption model: `15 + 7.25 * DJU` kWh/day.
pub const REF_BASE_KWH: f64 = 15.0;
pub const REF_SLOPE: f64 = 7.25;
/// Optimised target model: `12 + 6.20 * DJU` kWh/day.
pub const TARGET_BASE_KWH: f64 = 12.0;
pub const TARGET_SLOPE: f64 = 6.20;

/// GRDF-calibrated estimator (15/12/2026): 8.0 kW heating cruise,
/// 0.10 kWh per burner start, 20.5 kW DHW charging.
pub const HEAT_KW: f64 = 8.0;
pub const START_KWH: f64 = 0.10;
pub const DHW_KW: f64 = 20.5;

/// Evening alert: local wall-clock threshold (22:15) and trigger thresholds.
const EVENING_ALERT_HM: (u32, u32) = (22, 15);
const EVENING_RATIO_THRESHOLD: f64 = 130.0;
const EVENING_DHW_H_THRESHOLD: f64 = 1.4;

/// Absence alert: energy threshold, minimum empty duration, and the legacy
/// wall-clock re-check moments (numeric crossing + 18:00 + 22:15).
const ABSENCE_KWH_THRESHOLD: f64 = 20.0;
const ABSENCE_EMPTY_MIN_MS: i64 = 12 * 60 * 60 * 1_000;
const ABSENCE_CHECK_HM: [(u32, u32); 2] = [(18, 0), (22, 15)];

/// Gazpar reconciliation window: J-1..J-3; older data (> 72 h) is unavailable.
const GAZPAR_MAX_AGE_DAYS: i64 = 3;

/// A cross-midnight zero register is trusted only when the daemon was alive
/// within five 60 s ticks before midnight; longer downtime is a cold boot.
const CROSS_MIDNIGHT_OBSERVATION_WINDOW_MS: i64 = 5 * 60 * 1_000;

/// Converter factor sync: only factors strictly above 9.0 kWh/m³ are written.
const CONVERTER_FACTOR_MIN: f64 = 9.0;
const CONVERTER_FACTOR_EPSILON: f64 = 0.001;
const CONVERTER_ENTITY_ID: &str = "input_number.gaz_converter_factor_kwh_m3";

const SENSOR_OUTSIDE_MEAN_24H: &str = "sensor.temperature_exterieure_moyenne_24h";
const SENSOR_DJU: &str = "sensor.gaz_dju_jour";
const SENSOR_FRACTION: &str = "sensor.gaz_fraction_journee_ecoulee";
const SENSOR_REFERENCE: &str = "sensor.gaz_reference_jour_kwh";
const SENSOR_TARGET: &str = "sensor.gaz_objectif_jour_kwh";
const SENSOR_KWH_TODAY: &str = "sensor.gaz_kwh_jour_effectif";
const SENSOR_RATIO: &str = "sensor.gaz_ratio_objectif_jour";
const SENSOR_TARGET_DELTA: &str = "sensor.gaz_ecart_objectif_jour";
const SENSOR_SAVING_TODAY: &str = "sensor.gaz_economie_jour_kwh";
const SENSOR_SAVING_TODAY_PCT: &str = "sensor.gaz_economie_jour_pourcentage";
const SENSOR_SAVING_MONTH: &str = "sensor.gaz_economie_cumulee_mois_kwh";
const SENSOR_SAVING_MONTH_EUR: &str = "sensor.gaz_economie_cumulee_mois_eur";
const SENSOR_MONTH_AVG: &str = "sensor.gaz_conso_moyenne_journaliere_mois";
const SENSOR_GAZPAR_DELTA: &str = "sensor.gaz_officiel_ecart_telemetrie";
const SENSOR_GAZPAR_DATE: &str = "sensor.gaz_officiel_dernier_jour_date";
const SENSOR_GAZPAR_KWH: &str = "sensor.gaz_officiel_dernier_jour_kwh";
const SENSOR_KWH_HEAT: &str = "sensor.gaz_kwh_chauffage_jour";
const SENSOR_KWH_DHW: &str = "sensor.gaz_kwh_ecs_jour";
const SENSOR_SHARE_DHW: &str = "sensor.gaz_part_ecs_pourcentage";
const SENSOR_INTENSITY: &str = "sensor.gaz_intensite_energetique";
const SENSOR_KWH_PER_DJ_HEAT: &str = "sensor.heating_kwh_per_dj";
const SENSOR_KWH_PER_DJ_TOTAL: &str = "sensor.gaz_total_kwh_per_dj";
const SENSOR_SHORT_CYCLES: &str = "sensor.heating_short_cycles";
const SENSOR_SETPOINT_GAP: &str = "sensor.heating_setpoint_gap";
const SENSOR_M3_TODAY: &str = "sensor.gaz_m3_jour_effectif";
const SENSOR_COST_TODAY: &str = "sensor.gaz_cout_jour";
const SENSOR_KWH_YESTERDAY: &str = "sensor.gaz_kwh_hier";
const SENSOR_KWH_BEFORE_YESTERDAY: &str = "sensor.gaz_kwh_avant_hier";
const SENSOR_KWH_J3: &str = "sensor.gaz_kwh_j_3";
const SENSOR_COST_YESTERDAY: &str = "sensor.gaz_cout_hier";
const SENSOR_GAZPAR_M3: &str = "sensor.gaz_officiel_dernier_jour_m3";
const SENSOR_GAZPAR_COST: &str = "sensor.gaz_officiel_dernier_jour_cout";
const SENSOR_GAZPAR_ALIGNMENT: &str = "sensor.gaz_officiel_recalage_date";
const SENSOR_COST_MONTH: &str = "sensor.gaz_cout_mois";
const SENSOR_COST_YEAR: &str = "sensor.gaz_cout_annee";
const SENSOR_PROJECTION_MONTH: &str = "sensor.gaz_projection_mois";
const SENSOR_PROJECTION_COST: &str = "sensor.gaz_projection_cout_mois";
const SENSOR_SAVING_STATUS: &str = "sensor.gaz_statut_economie";
const SENSOR_SHARE_HEATING: &str = "sensor.gaz_part_chauffage_pourcentage";
const SENSOR_COST_DHW: &str = "sensor.gaz_cout_ecs_jour";
const SENSOR_COST_HEATING: &str = "sensor.gaz_cout_chauffage_jour";
const SENSOR_ECS_STATUS: &str = "sensor.gaz_statut_ecs";
const SENSOR_CONDENSING_RATIO: &str = "sensor.heating_condensing_ratio";

/// Every gas-owned publication, also emitted as `unknown` when the local
/// clock is invalid so a retained broker state can never remain stale.
const CANONICAL_SENSOR_IDS: [&str; 43] = [
    SENSOR_OUTSIDE_MEAN_24H,
    SENSOR_DJU,
    SENSOR_FRACTION,
    SENSOR_REFERENCE,
    SENSOR_TARGET,
    SENSOR_KWH_TODAY,
    SENSOR_RATIO,
    SENSOR_TARGET_DELTA,
    SENSOR_SAVING_TODAY,
    SENSOR_SAVING_TODAY_PCT,
    SENSOR_SAVING_MONTH,
    SENSOR_SAVING_MONTH_EUR,
    SENSOR_MONTH_AVG,
    SENSOR_GAZPAR_DELTA,
    SENSOR_GAZPAR_DATE,
    SENSOR_GAZPAR_KWH,
    SENSOR_KWH_HEAT,
    SENSOR_KWH_DHW,
    SENSOR_SHARE_DHW,
    SENSOR_INTENSITY,
    SENSOR_KWH_PER_DJ_HEAT,
    SENSOR_KWH_PER_DJ_TOTAL,
    SENSOR_SHORT_CYCLES,
    SENSOR_SETPOINT_GAP,
    SENSOR_M3_TODAY,
    SENSOR_COST_TODAY,
    SENSOR_KWH_YESTERDAY,
    SENSOR_KWH_BEFORE_YESTERDAY,
    SENSOR_KWH_J3,
    SENSOR_COST_YESTERDAY,
    SENSOR_GAZPAR_M3,
    SENSOR_GAZPAR_COST,
    SENSOR_GAZPAR_ALIGNMENT,
    SENSOR_COST_MONTH,
    SENSOR_COST_YEAR,
    SENSOR_PROJECTION_MONTH,
    SENSOR_PROJECTION_COST,
    SENSOR_SAVING_STATUS,
    SENSOR_SHARE_HEATING,
    SENSOR_COST_DHW,
    SENSOR_COST_HEATING,
    SENSOR_ECS_STATUS,
    SENSOR_CONDENSING_RATIO,
];

/// The pure gas result consumed by the engine and by adapters.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct GasDecision {
    pub ratio: Option<f64>,
    pub dju: Option<f64>,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

/// Origin of a resilient DJU value (published as a sensor attribute).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DjuSource {
    Mean24h,
    Instantaneous,
    Persisted,
    Gazpar,
}

impl DjuSource {
    const fn as_str(self) -> &'static str {
        match self {
            Self::Mean24h => "mean_24h",
            Self::Instantaneous => "instantaneous",
            Self::Persisted => "persisted",
            Self::Gazpar => "gazpar",
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct DjuReading {
    value: f64,
    source: DjuSource,
}

/// Absolute setpoint gaps per room, computed only from valid pairs.
struct SetpointGaps {
    mean: Option<f64>,
    chambre: Option<f64>,
    salon: Option<f64>,
}

/// Reconciliation of one Gazpar day against its exact-date register.
struct GazparReconciliation {
    date: String,
    age_days: i64,
    gazpar_kwh: f64,
    telemetry_kwh: Option<f64>,
    delta_kwh: Option<f64>,
}

/// Summary of the latest Gazpar publication for the canonical sensors.
#[derive(Default)]
struct GazparStatus {
    latest_date: Option<String>,
    latest_kwh: Option<f64>,
    latest_m3: Option<f64>,
    latest_converter_factor: Option<f64>,
    reconciliation: Option<GazparReconciliation>,
    stale: bool,
}

/// Computed facts about the current Paris day, shared by the alert and
/// sensor builders so each of them stays a small function.
struct DayFacts {
    now_local: DateTime<Tz>,
    today_str: String,
    fraction: f64,
    mean24h: Option<f64>,
    mean_sample_count: usize,
    dju: Option<DjuReading>,
    ref_kwh: Option<f64>,
    target_kwh: Option<f64>,
    energy_valid: bool,
    has_telemetry_daily: bool,
    register: Option<DailyEnergy>,
    today_kwh: Option<f64>,
    day_start_ms: Option<i64>,
    ratio: Option<f64>,
    prorated_target: Option<f64>,
    prorated_ref: Option<f64>,
    target_delta: Option<f64>,
    saving_today: Option<f64>,
    saving_today_pct: Option<f64>,
    dhw_h: Option<f64>,
    /// First-ever zero register with neither history nor an official today value.
    cold_start_guard: bool,
}

/// Evaluate one gas pass without accessing a clock, network, or database.
///
/// Invariant: proposing the converter-sync command never advances
/// `last_gas_converter_factor`; only an observed HA value does, so a shadow
/// evaluation stays side-effect free.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    telemetry: &TelemetryDecision,
    salon_target: Option<f64>,
    bedroom_target: Option<f64>,
) -> GasDecision {
    evaluate_with_metrics(
        snapshot,
        state,
        now_ms,
        telemetry,
        salon_target,
        bedroom_target,
        true,
    )
}

fn invalid_timestamp_decision() -> GasDecision {
    GasDecision {
        sensors: CANONICAL_SENSOR_IDS
            .iter()
            .map(|entity_id| SensorValue::new(*entity_id, UNKNOWN))
            .collect(),
        ..GasDecision::default()
    }
}

/// Evaluate with an explicit corrected-metrics policy. `false` is the raw
/// shadow-parity mode; the safe default remains the corrected model.
pub fn evaluate_with_metrics(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    telemetry: &TelemetryDecision,
    salon_target: Option<f64>,
    bedroom_target: Option<f64>,
    corrected_metrics: bool,
) -> GasDecision {
    let now_local = match paris_datetime(now_ms) {
        Ok(local) => local,
        // Out-of-range clock: no time-based decision is safe. Degrade to an
        // explicitly empty decision without touching the persisted state.
        Err(_) => return invalid_timestamp_decision(),
    };
    let today = now_local.date_naive();
    let today_str = today.format("%Y-%m-%d").to_string();

    // Outside-temperature feed: record the current valid sample, then
    // integrate the trailing 24 h with the shared zero-order-hold helper
    // (window anchored at `now_ms - 24h`).
    record_outside_sample(state, snapshot, now_ms);
    let samples = outside_samples(state);
    let mean24h = step_average_24h(&samples, now_ms);
    let window_start_ms = now_ms - WINDOW_24H_MS;
    let mean_sample_count = samples
        .iter()
        .filter(|(ts, _)| *ts > window_start_ms && *ts <= now_ms)
        .count();

    // Resilient DJU and the weather-normalised reference/target models.
    let dju = resilient_dju(snapshot, state, mean24h);
    let dju_value = dju.map(|reading| reading.value);
    let ref_kwh = dju_value.map(|value| round_to(REF_BASE_KWH + REF_SLOPE * value, 1));
    let target_kwh = dju_value.map(|value| round_to(TARGET_BASE_KWH + TARGET_SLOPE * value, 1));
    let fraction = diurnal_fraction(&now_local);

    // Daily energy registers are written by the telemetry domain earlier in
    // the engine pass (it owns register creation and the burner/estimated
    // fields); gas only enriches the gas-owned fields of the current day's
    // existing register and reads the register back for ratios and alerts.
    let energy_valid = snapshot.burner.is_valid() && snapshot.dhw_charging.is_valid();
    let day_start_ms = paris_day_start_ms(now_ms).ok();
    let yesterday = today
        .pred_opt()
        .map(|date| date.format("%Y-%m-%d").to_string());
    mark_cross_midnight_history(state, &today_str, yesterday.as_deref(), day_start_ms);
    update_gas_fields(state, &today_str, dju_value);

    // Gazpar reconciliation updates the gas-owned fields of persisted
    // registers by exact date.
    let gazpar = reconcile_gazpar(state, snapshot, today);

    let register = state.daily_energy.get(&today_str).cloned();
    let official_today = snapshot.gaz_kwh_jour.finite();
    let today_history =
        has_today_history(state, register.as_ref(), &today_str, day_start_ms, now_ms);
    // A stale feed never publishes as fresh energy. On a first-ever zero
    // register, only an official today reading can back the value; otherwise
    // the savings metrics stay unavailable instead of claiming a false 100 %.
    let today_kwh = match (energy_valid, &register) {
        (true, Some(register)) if today_history => Some(register.estimated_kwh),
        (true, _) => official_today,
        _ => None,
    };

    let prorated_target = target_kwh.map(|target| target * fraction);
    let prorated_ref = ref_kwh.map(|reference| reference * fraction);
    let cold_start_guard =
        energy_valid && today_kwh.is_none() && prorated_target.is_some() && prorated_ref.is_some();
    let ratio = match (today_kwh, prorated_target) {
        (Some(kwh), Some(target)) if target > 0.0 => Some(round_to(kwh / target * 100.0, 1)),
        _ => None,
    };
    let target_delta = match (today_kwh, prorated_target) {
        (Some(kwh), Some(target)) => Some(round_to(kwh - target, 1)),
        _ => None,
    };
    let saving_today = match (today_kwh, prorated_ref) {
        (Some(kwh), Some(reference)) => Some(round_to(reference - kwh, 1)),
        _ => None,
    };
    let saving_today_pct = match (today_kwh, prorated_ref) {
        (Some(kwh), Some(reference)) if reference > 0.0 => {
            Some(round_to((reference - kwh) / reference * 100.0, 1))
        }
        _ => None,
    };

    let dhw_h = telemetry
        .dhw_burner_h_today
        .or_else(|| snapshot.dhw_burner_h_today.valid().copied());

    let facts = DayFacts {
        now_local,
        today_str,
        fraction,
        mean24h,
        mean_sample_count,
        dju,
        ref_kwh,
        target_kwh,
        energy_valid,
        has_telemetry_daily: telemetry.daily.is_some(),
        register,
        today_kwh,
        day_start_ms,
        ratio,
        prorated_target,
        prorated_ref,
        target_delta,
        saving_today,
        saving_today_pct,
        dhw_h,
        cold_start_guard,
    };

    let mut commands = Vec::new();
    if let Some(command) = converter_sync_command(snapshot, state) {
        commands.push(command);
    }

    let mut alerts = Vec::new();
    if let Some(alert) = evening_alert(snapshot, state, &facts) {
        alerts.push(alert);
    }
    if let Some(alert) = absence_alert(snapshot, state, &facts, now_ms) {
        alerts.push(alert);
    }

    let month_prefix = facts.today_str.get(..7).unwrap_or(facts.today_str.as_str());
    let month_actual = monthly_actual_kwh(state, month_prefix);
    let month_saving = if corrected_metrics {
        monthly_saving_kwh(state, month_prefix, now_ms)
    } else {
        legacy_monthly_saving_kwh(facts.ref_kwh, month_actual, facts.now_local.day())
    };
    let price = snapshot.gaz_price_kwh.finite();
    let starts_last_hour = Some(telemetry.starts_last_hour);

    let mut sensors = Vec::new();
    sensors.extend(climate_sensors(&facts));
    sensors.extend(target_sensors(&facts));
    sensors.extend(energy_sensors(&facts));
    sensors.extend(gazpar_sensors(&gazpar));
    sensors.extend(month_sensors(&facts, month_saving, month_actual, price));
    sensors.extend(analytics_sensors(
        snapshot,
        salon_target,
        bedroom_target,
        starts_last_hour,
    ));
    sensors.extend(compatibility_sensors(
        snapshot,
        state,
        &facts,
        &gazpar,
        month_actual,
        price,
        corrected_metrics,
    ));

    GasDecision {
        ratio,
        dju: dju_value,
        commands,
        alerts,
        sensors,
    }
}

/// Mark a new Paris day only when the daemon was observably alive just before
/// midnight and left a previous-day register. Longer downtime is a cold boot.
fn mark_cross_midnight_history(
    state: &mut EngineState,
    today: &str,
    yesterday: Option<&str>,
    day_start_ms: Option<i64>,
) {
    let (Some(yesterday), Some(day_start_ms)) = (yesterday, day_start_ms) else {
        return;
    };
    if state.zero_history_date.as_deref() == Some(today) {
        return;
    }
    let Some(previous) = state.last_evaluation_ms else {
        return;
    };
    let recent = previous < day_start_ms
        && day_start_ms.saturating_sub(previous) <= CROSS_MIDNIGHT_OBSERVATION_WINDOW_MS;
    if !recent || paris_date(previous).as_str() != yesterday {
        return;
    }
    if state.daily_energy.contains_key(yesterday) {
        state.zero_history_date = Some(today.to_owned());
    }
}

/// True when today's zero register is backed by a prior observation, seeded
/// history, or burner activity rather than by the current cold-boot sample.
fn has_today_history(
    state: &EngineState,
    register: Option<&DailyEnergy>,
    today: &str,
    day_start_ms: Option<i64>,
    now_ms: i64,
) -> bool {
    if state.zero_history_date.as_deref() == Some(today) {
        return true;
    }
    if let Some(day_start_ms) = day_start_ms {
        if state.binary_intervals.iter().any(|interval| {
            interval.kind == IntervalKind::Burner
                && interval.started_at_ms <= now_ms
                && interval.ended_at_ms.unwrap_or(now_ms) > day_start_ms
        }) {
            return true;
        }
    }
    register.is_some_and(|day| {
        (day.total_burner_s.is_finite() && day.total_burner_s > 0.0)
            || day.burner_starts > 0
            || (day.estimated_kwh.is_finite() && day.estimated_kwh != 0.0)
            || (day.updated_at_ms > 0 && day.updated_at_ms < now_ms)
    })
}

/// Record the current outside temperature when — and only when — the reading
/// is valid and finite; invalid readings never enter the integration feed.
fn record_outside_sample(state: &mut EngineState, snapshot: &WorldSnapshot, now_ms: i64) {
    if let Some(value) = snapshot.outside_temperature.finite() {
        state.record_temp_sample(TempSample::new(OUTSIDE_SAMPLE_KEY, now_ms, value));
    }
}

/// The outside-temperature feed as `(ts_ms, temp_c)` pairs for the shared
/// integration helper; non-finite samples are excluded.
fn outside_samples(state: &EngineState) -> Vec<(i64, f64)> {
    state
        .temp_samples
        .iter()
        .filter(|sample| sample.sensor_key == OUTSIDE_SAMPLE_KEY && sample.temp_c.is_finite())
        .map(|sample| (sample.ts_ms, sample.temp_c))
        .collect()
}

/// Cumulative diurnal fraction at `local`, linearly interpolated between the
/// hourly calibration points and clamped to `[0.05, 1.000]`.
///
/// Invariant: the fraction is a pure function of the local wall clock; it
/// never depends on consumption data, so midnight cannot spike it.
pub(crate) fn diurnal_fraction(local: &DateTime<Tz>) -> f64 {
    let hour = local.hour() as usize;
    let position = f64::from(local.minute()) / 60.0 + f64::from(local.second()) / 3600.0;
    let lower = DIURNAL_POINTS.get(hour).copied().unwrap_or(FRACTION_MIN);
    let upper = DIURNAL_POINTS
        .get(hour + 1)
        .copied()
        .unwrap_or(FRACTION_MAX);
    let raw = lower + position * (upper - lower);
    raw.clamp(FRACTION_MIN, FRACTION_MAX)
}

/// Round half away from zero at `decimals` decimal places, without panicking.
pub(crate) fn round_to(value: f64, decimals: i32) -> f64 {
    let factor = 10f64.powi(decimals);
    (value * factor).round() / factor
}

/// Resilient DJU (degrés-jours unifiés) against the configured base helper.
///
/// Chain: 24 h mean → instantaneous outside temperature → last valid
/// persisted value → Gazpar temperature → explicitly unavailable (`None`).
///
/// Invariants:
/// * computed sources require a valid base helper; there is no silent default
///   base temperature;
/// * a dropout never produces a silent `0.0` DJU — the last valid persisted
///   value is retained instead;
/// * every freshly computed value is persisted to `state.last_dju`.
fn resilient_dju(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    mean24h: Option<f64>,
) -> Option<DjuReading> {
    let base = snapshot.dju_base_temperature.finite();
    let computed = |temperature: f64, source: DjuSource| -> Option<DjuReading> {
        base.map(|base| DjuReading {
            value: round_to((base - temperature).max(0.0), 1),
            source,
        })
    };
    let reading = mean24h
        .and_then(|mean| computed(mean, DjuSource::Mean24h))
        .or_else(|| {
            snapshot
                .outside_temperature
                .valid()
                .copied()
                .filter(|value| value.is_finite())
                .and_then(|outside| computed(outside, DjuSource::Instantaneous))
        })
        .or_else(|| {
            state.last_dju.map(|last| DjuReading {
                value: last,
                source: DjuSource::Persisted,
            })
        })
        .or_else(|| {
            snapshot
                .gazpar_temperature
                .valid()
                .copied()
                .filter(|value| value.is_finite())
                .and_then(|gazpar| computed(gazpar, DjuSource::Gazpar))
        })?;
    if reading.source != DjuSource::Persisted {
        state.last_dju = Some(reading.value);
    }
    Some(reading)
}

/// Effective half-open interval of a persisted binary interval; an open
/// interval runs until `now_ms`.
fn effective_interval(interval: &BinaryInterval, now_ms: i64) -> MsInterval {
    MsInterval::new(
        interval.started_at_ms,
        interval.ended_at_ms.unwrap_or(now_ms),
    )
}

/// Enrich the current day's existing register with the gas-owned fields.
///
/// Ownership invariant (shared with the telemetry domain, which creates
/// registers and owns the burner/estimated/finalized fields): gas writes ONLY
/// `avg_dju`, `ref_kwh` and `target_kwh`, only on the current Paris date, and
/// never creates a register. A day whose DJU was never valid keeps `None`
/// and is skipped by the monthly saving.
fn update_gas_fields(state: &mut EngineState, today_str: &str, dju: Option<f64>) {
    if let Some(register) = state.daily_energy.get_mut(today_str) {
        register.avg_dju = dju;
        register.ref_kwh = dju.map(|value| round_to(REF_BASE_KWH + REF_SLOPE * value, 1));
        register.target_kwh = dju.map(|value| round_to(TARGET_BASE_KWH + TARGET_SLOPE * value, 1));
    }
}

/// Estimated energy accumulated in `[from_ms, now_ms]`, with the same
/// calibrated estimator and geometric burner/DHW split as the telemetry
/// domain.
///
/// The telemetry domain rewrites the daily register every pass, so the
/// previous evaluation's value is not stored; the absence alert reconstructs
/// it as `today_kwh - energy_between(previous_eval, now)` to detect the
/// 20 kWh crossing. DHW burner time is the geometric overlap of burner and
/// DHW-charging intervals, never the raw DHW duration.
fn energy_between(state: &EngineState, from_ms: i64, now_ms: i64) -> f64 {
    let slice = MsInterval::new(from_ms, now_ms);
    let dhw_intervals: Vec<MsInterval> = state
        .binary_intervals
        .iter()
        .filter(|interval| interval.kind == IntervalKind::DhwCharging)
        .map(|interval| effective_interval(interval, now_ms))
        .collect();
    let mut heat_ms: i64 = 0;
    let mut dhw_ms: i64 = 0;
    let mut starts: u64 = 0;
    for interval in &state.binary_intervals {
        match interval.kind {
            IntervalKind::DhwCharging => {}
            IntervalKind::Burner => {
                let split = burner_dhw_split(effective_interval(interval, now_ms), &dhw_intervals);
                heat_ms += split
                    .heat
                    .iter()
                    .filter_map(|piece| intersect(*piece, slice))
                    .map(|overlap| overlap.duration_ms())
                    .sum::<i64>();
                dhw_ms += split
                    .dhw
                    .iter()
                    .filter_map(|piece| intersect(*piece, slice))
                    .map(|overlap| overlap.duration_ms())
                    .sum::<i64>();
                if from_ms < interval.started_at_ms && interval.started_at_ms <= now_ms {
                    starts += 1;
                }
            }
        }
    }
    (heat_ms as f64 / 3_600_000.0) * HEAT_KW
        + starts as f64 * START_KWH
        + (dhw_ms as f64 / 3_600_000.0) * DHW_KW
}

/// Reconcile Gazpar official readings with the persisted registers by exact
/// Paris date and summarise the latest publication for the sensors.
///
/// Invariants:
/// * matching is by exact `YYYY-MM-DD` date, never by list position, so a
///   delayed GRDF publication can never be compared against the wrong day;
/// * reconciliation is available only for J-1..J-3; older data (> 72 h) is
///   explicitly unavailable rather than compared against a shifted register.
fn reconcile_gazpar(
    state: &mut EngineState,
    snapshot: &WorldSnapshot,
    today: NaiveDate,
) -> GazparStatus {
    let days = match snapshot.gazpar_daily.valid() {
        Some(days) => days,
        None => return GazparStatus::default(),
    };
    for day in days.iter() {
        if let Some(register) = state.daily_energy.get_mut(&day.paris_date) {
            // Gas-owned fields only; the telemetry-owned fields (including
            // `updated_at_ms`) are never touched here.
            register.gazpar_kwh = Some(day.energy_kwh);
            register.gazpar_m3 = Some(day.volume_m3);
            register.converter_factor = day.converter_factor;
        }
    }
    let latest = match days.iter().max_by(|a, b| a.paris_date.cmp(&b.paris_date)) {
        Some(latest) => latest,
        None => return GazparStatus::default(),
    };
    let mut status = GazparStatus {
        latest_date: Some(latest.paris_date.clone()),
        latest_kwh: Some(latest.energy_kwh),
        latest_m3: Some(latest.volume_m3),
        latest_converter_factor: latest.converter_factor,
        ..GazparStatus::default()
    };
    let date = match NaiveDate::parse_from_str(&latest.paris_date, "%Y-%m-%d") {
        Ok(date) => date,
        // Unparseable date: no reconciliation, and never a panic.
        Err(_) => return status,
    };
    let age_days = (today - date).num_days();
    if !(1..=GAZPAR_MAX_AGE_DAYS).contains(&age_days) {
        status.stale = age_days > GAZPAR_MAX_AGE_DAYS;
        return status;
    }
    let telemetry_kwh = state
        .daily_energy
        .get(&latest.paris_date)
        .map(|register| register.estimated_kwh);
    status.reconciliation = Some(GazparReconciliation {
        date: latest.paris_date.clone(),
        age_days,
        gazpar_kwh: latest.energy_kwh,
        telemetry_kwh,
        delta_kwh: telemetry_kwh.map(|kwh| round_to(kwh - latest.energy_kwh, 1)),
    });
    status
}

/// Build the Gazpar converter-factor sync command when the newest `paris_date`
/// factor is strictly above 9.0 kWh/m³ and differs from the observed helper.
///
/// Invariant: `state.last_gas_converter_factor` tracks only OBSERVED HA
/// values; a proposed command never advances it.
fn converter_sync_command(snapshot: &WorldSnapshot, state: &mut EngineState) -> Option<Command> {
    if let Some(observed) = snapshot.gaz_converter_factor.finite() {
        state.last_gas_converter_factor = Some(observed);
    }
    let days = snapshot.gazpar_daily.valid()?;
    let latest = days
        .iter()
        .max_by(|left, right| left.paris_date.cmp(&right.paris_date))?;
    let factor = latest.converter_factor?;
    if !factor.is_finite() || factor <= CONVERTER_FACTOR_MIN {
        return None;
    }
    let target = round_to(factor, 2);
    let observed = snapshot
        .gaz_converter_factor
        .valid()
        .copied()
        .or(state.last_gas_converter_factor);
    let needs_sync = match observed {
        Some(current) => (current - target).abs() > CONVERTER_FACTOR_EPSILON,
        None => true,
    };
    if !needs_sync {
        return None;
    }
    Some(Command::new(
        ControlDomain::GasFactor,
        CommandAction::SetHelper {
            entity_id: CONVERTER_ENTITY_ID.to_owned(),
            value: HelperValue::Number(target),
        },
        format!(
            "Gazpar newest converter factor {target:.2} kWh/m3 above 9.0; syncing {CONVERTER_ENTITY_ID}"
        ),
    ))
}

/// Corrected monthly cumulative saving: the sum of each day's own `ref_kwh`
/// minus that day's best actual consumption (Gazpar official when present,
/// else the calibrated estimate).
///
/// Invariant: this is a sum of daily references, NEVER `ref_today * day` —
/// the legacy formula that ignored weather variation within the month. Past
/// days keep their full reference; today uses the current diurnal fraction.
/// Days without a reference contribute nothing; `None` when no day has one.
///
/// The engine selects this corrected formula when `HESTIA_CORRECTED_METRICS`
/// is true (the default). Raw shadow parity uses the legacy formula below.
fn monthly_saving_kwh(state: &EngineState, month_prefix: &str, now_ms: i64) -> Option<f64> {
    let now_local = paris_datetime(now_ms).ok()?;
    let today = now_local.date_naive().format("%Y-%m-%d").to_string();
    let fraction = diurnal_fraction(&now_local);
    let mut saving = 0.0;
    let mut contributing = 0usize;
    for (date, register) in &state.daily_energy {
        if !date.starts_with(month_prefix) {
            continue;
        }
        if let Some(ref_kwh) = register.ref_kwh {
            let reference = if date == &today {
                ref_kwh * fraction
            } else {
                ref_kwh
            };
            let actual = register.gazpar_kwh.unwrap_or(register.estimated_kwh);
            saving += reference - actual;
            contributing += 1;
        }
    }
    if contributing == 0 {
        None
    } else {
        Some(round_to(saving, 1))
    }
}

/// Legacy shadow-parity formula: today's reference multiplied by the day of
/// the month minus month-to-date actual consumption. It is deliberately not
/// used for active corrected metrics because it ignores weather history.
fn legacy_monthly_saving_kwh(
    reference_today: Option<f64>,
    month_actual: Option<f64>,
    day_of_month: u32,
) -> Option<f64> {
    match (reference_today, month_actual) {
        (Some(reference), Some(actual)) if day_of_month > 0 => {
            Some(round_to(reference * f64::from(day_of_month) - actual, 1))
        }
        _ => None,
    }
}

/// Month-to-date actual consumption, best available source per day.
fn monthly_actual_kwh(state: &EngineState, month_prefix: &str) -> Option<f64> {
    let mut total = 0.0;
    let mut contributing = 0usize;
    for (date, register) in &state.daily_energy {
        if !date.starts_with(month_prefix) {
            continue;
        }
        total += register.gazpar_kwh.unwrap_or(register.estimated_kwh);
        contributing += 1;
    }
    if contributing == 0 {
        None
    } else {
        Some(total)
    }
}

/// Absolute setpoint gaps per room, computed ONLY from valid pairs.
///
/// Invariant: a room contributes only when both its temperature reading and
/// its target are valid; with no valid pair the gap is explicitly unavailable
/// (`None`), never a fabricated `0.0`.
fn setpoint_gaps(
    snapshot: &WorldSnapshot,
    salon_target: Option<f64>,
    bedroom_target: Option<f64>,
) -> SetpointGaps {
    let chambre = match (
        snapshot.bedroom_temperature.valid().copied(),
        bedroom_target,
    ) {
        (Some(temperature), Some(target)) if temperature.is_finite() && target.is_finite() => {
            Some((temperature - target).abs())
        }
        _ => None,
    };
    let salon = match (snapshot.salon_temperature.valid().copied(), salon_target) {
        (Some(temperature), Some(target)) if temperature.is_finite() && target.is_finite() => {
            Some((temperature - target).abs())
        }
        _ => None,
    };
    let mean = match (chambre, salon) {
        (Some(a), Some(b)) => Some((a + b) / 2.0),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    };
    SetpointGaps {
        mean,
        chambre,
        salon,
    }
}

/// Whether the local wall-clock time `hour:minute` was crossed between the
/// previous evaluation and `now_ms`.
///
/// Invariant: the first evaluation after a (re)start reports no crossing —
/// legacy time triggers do not refire on restart — while downtime spanning
/// the moment still counts as a crossing (the alert fires late, not never).
fn crossed_local_hm(previous_ms: Option<i64>, now_ms: i64, hour: u32, minute: u32) -> bool {
    let now = match paris_datetime(now_ms) {
        Ok(local) => local,
        Err(_) => return false,
    };
    if (now.hour(), now.minute()) < (hour, minute) {
        return false;
    }
    let previous = match previous_ms.and_then(|ms| paris_datetime(ms).ok()) {
        Some(previous) => previous,
        None => return false,
    };
    let now_date = now.date_naive();
    let previous_date = previous.date_naive();
    if now_date > previous_date {
        true
    } else if now_date == previous_date {
        (previous.hour(), previous.minute()) < (hour, minute)
    } else {
        false // clock skew: the previous evaluation is in the future
    }
}

/// Evening overconsumption alert (legacy 22:15 check).
///
/// Fires at the first evaluation at or after 22:15 local, at most once per
/// Paris date, when the house is not in forced absence and either the day
/// ratio exceeds 130 % or DHW burner time exceeds 1.4 h.
///
/// Invariant: an invalid `absence_forced` reading suppresses the alert (the
/// legacy condition required the explicit `off` state); it never counts as
/// "not forced".
fn evening_alert(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    facts: &DayFacts,
) -> Option<Alert> {
    if (facts.now_local.hour(), facts.now_local.minute()) < EVENING_ALERT_HM {
        return None;
    }
    if state.last_gas_evening_alert_date.as_deref() == Some(facts.today_str.as_str()) {
        return None;
    }
    let not_forced = match &snapshot.absence_forced {
        SensorReading::Valid(forced) => !forced,
        SensorReading::Unavailable
        | SensorReading::Unknown
        | SensorReading::NullAttribute
        | SensorReading::ParseError(_) => false,
    };
    if !not_forced {
        return None;
    }
    let ratio_high = facts
        .ratio
        .is_some_and(|ratio| ratio > EVENING_RATIO_THRESHOLD);
    let dhw_high = facts
        .dhw_h
        .is_some_and(|hours| hours > EVENING_DHW_H_THRESHOLD);
    if !ratio_high && !dhw_high {
        return None;
    }
    state.last_gas_evening_alert_date = Some(facts.today_str.clone());
    let starts = facts
        .register
        .as_ref()
        .map_or(0, |register| register.burner_starts);
    let message = format!(
        "Today {} kWh ({} % of the weather target {} kWh, {} DJU). DHW: {} min • Starts: {}.",
        format_opt(facts.today_kwh, 1),
        format_opt(facts.ratio, 1),
        format_opt(facts.target_kwh, 1),
        format_opt(facts.dju.map(|reading| reading.value), 1),
        format_opt(facts.dhw_h.map(|hours| hours * 60.0), 0),
        starts,
    );
    Some(Alert::new(
        "gas_evening_overconsumption",
        Severity::Warning,
        "Gas evening overconsumption",
        message,
    ))
}

/// Absence overconsumption alert (legacy numeric trigger + 18:00 + 22:15).
///
/// Fires when today's energy exceeds 20 kWh while the house is in forced
/// absence or has been empty for at least 12 h, at one of the legacy trigger
/// moments: the > 20 kWh crossing itself, or the 18:00 / 22:15 wall-clock
/// crossings since the previous evaluation.
///
/// Invariants: a stale burner feed suppresses the alert; each trigger moment
/// fires at most once (tracked via `last_gas_absence_alert_ms`).
fn absence_alert(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    facts: &DayFacts,
    now_ms: i64,
) -> Option<Alert> {
    if !facts.energy_valid {
        return None;
    }
    let kwh = facts.today_kwh?;
    if kwh <= ABSENCE_KWH_THRESHOLD {
        return None;
    }
    let forced = match &snapshot.absence_forced {
        SensorReading::Valid(forced) => *forced,
        SensorReading::Unavailable
        | SensorReading::Unknown
        | SensorReading::NullAttribute
        | SensorReading::ParseError(_) => false,
    };
    let empty_since = state
        .house_empty_since_ms
        .or_else(|| snapshot.house_empty_since_ms.valid().copied());
    let empty_long_enough = match (snapshot.zone_home.valid().copied(), empty_since) {
        (Some(0), Some(since)) => since > 0 && now_ms - since >= ABSENCE_EMPTY_MIN_MS,
        _ => false,
    };
    if !forced && !empty_long_enough {
        return None;
    }
    // Reconstruct the previous evaluation's register value: the telemetry
    // domain rewrites the register every pass, so the > 20 kWh crossing is
    // detected from the energy accumulated since then (clamped to today).
    let kwh_crossing = match facts.day_start_ms {
        Some(day_start_ms) => {
            let from_ms = state
                .last_evaluation_ms
                .map_or(day_start_ms, |previous| previous.max(day_start_ms));
            let previous_kwh = (kwh - energy_between(state, from_ms, now_ms)).max(0.0);
            previous_kwh <= ABSENCE_KWH_THRESHOLD && kwh > ABSENCE_KWH_THRESHOLD
        }
        None => false,
    };
    let previous_eval_ms = state.last_evaluation_ms;
    let time_crossing = ABSENCE_CHECK_HM
        .iter()
        .any(|(hour, minute)| crossed_local_hm(previous_eval_ms, now_ms, *hour, *minute));
    if !kwh_crossing && !time_crossing {
        return None;
    }
    if let Some(last_alert_ms) = state.last_gas_absence_alert_ms {
        if now_ms <= last_alert_ms {
            return None;
        }
    }
    state.last_gas_absence_alert_ms = Some(now_ms);
    let starts = facts
        .register
        .as_ref()
        .map_or(0, |register| register.burner_starts);
    let message = format!(
        "{} kWh consumed today (> {} kWh) while the house is empty. Starts: {} • Bedroom: {} °C • Living room: {} °C.",
        format_opt(Some(kwh), 1),
        format_opt(Some(ABSENCE_KWH_THRESHOLD), 0),
        starts,
        format_opt(snapshot.bedroom_temperature.valid().copied(), 1),
        format_opt(snapshot.salon_temperature.valid().copied(), 1),
    );
    Some(Alert::new(
        "gas_absence_overconsumption",
        Severity::Critical,
        "Gas overconsumption while away",
        message,
    ))
}

/// A numeric sensor, or the explicit `unknown` state when the value is
/// missing or non-finite. No silent zeros.
fn numeric_sensor(entity_id: &'static str, value: Option<f64>, decimals: usize) -> SensorValue {
    let text = match value {
        Some(value) if value.is_finite() => format!("{value:.decimals$}"),
        _ => UNKNOWN.to_owned(),
    };
    SensorValue::new(entity_id, text)
}

/// Format an optional number for alert messages (`n/a` when unavailable).
fn format_opt(value: Option<f64>, decimals: usize) -> String {
    match value {
        Some(value) if value.is_finite() => format!("{value:.decimals$}"),
        _ => "n/a".to_owned(),
    }
}

fn finite_format(value: Option<f64>, decimals: usize) -> Option<String> {
    match value {
        Some(value) if value.is_finite() => Some(format!("{value:.decimals$}")),
        Some(_) | None => None,
    }
}

fn with_finite_attribute(
    mut sensor: SensorValue,
    key: &str,
    value: Option<f64>,
    decimals: usize,
) -> SensorValue {
    if let Some(text) = finite_format(value, decimals) {
        sensor = sensor.with_attribute(key, text);
    }
    sensor
}

fn climate_sensors(facts: &DayFacts) -> Vec<SensorValue> {
    let mean = numeric_sensor(SENSOR_OUTSIDE_MEAN_24H, facts.mean24h, 2)
        .with_attribute("window_hours", 24)
        .with_attribute("samples", facts.mean_sample_count as u64);
    let dju = match facts.dju {
        Some(reading) => numeric_sensor(SENSOR_DJU, Some(reading.value), 1)
            .with_attribute("source", reading.source.as_str()),
        None => numeric_sensor(SENSOR_DJU, None, 1),
    };
    let fraction = numeric_sensor(SENSOR_FRACTION, Some(facts.fraction), 3)
        .with_attribute("modele", "Courbe diurne calibrée (01–10/12/2026)");
    vec![mean, dju, fraction]
}

fn day_metric_sensor(
    facts: &DayFacts,
    entity_id: &'static str,
    value: Option<f64>,
    decimals: usize,
) -> SensorValue {
    if facts.cold_start_guard {
        SensorValue::new(entity_id, UNAVAILABLE)
    } else {
        numeric_sensor(entity_id, value, decimals)
    }
}

fn target_sensors(facts: &DayFacts) -> Vec<SensorValue> {
    let mut reference = numeric_sensor(SENSOR_REFERENCE, facts.ref_kwh, 1)
        .with_attribute("modele", "Dynamique météo (15.0 + 7.25 × DJU)");
    reference = with_finite_attribute(reference, "objectif_optimise_kwh", facts.target_kwh, 1);
    let target = numeric_sensor(SENSOR_TARGET, facts.target_kwh, 1)
        .with_attribute("modele", "Dynamique météo (12.0 + 6.20 × DJU)");
    let ratio = day_metric_sensor(facts, SENSOR_RATIO, facts.ratio, 1);
    let delta = with_finite_attribute(
        day_metric_sensor(facts, SENSOR_TARGET_DELTA, facts.target_delta, 1),
        "objectif_prorata_kwh",
        facts.prorated_target,
        1,
    );
    let saving = with_finite_attribute(
        day_metric_sensor(facts, SENSOR_SAVING_TODAY, facts.saving_today, 1),
        "reference_prorata_kwh",
        facts.prorated_ref,
        1,
    );
    let saving_pct = day_metric_sensor(facts, SENSOR_SAVING_TODAY_PCT, facts.saving_today_pct, 1);
    vec![reference, target, ratio, delta, saving, saving_pct]
}

/// Publish the former telemetry/gas merge from one owner. Each attribute is
/// gated by the same contribution that previously supplied it.
fn today_energy_sensor(facts: &DayFacts) -> SensorValue {
    let Some(register) = facts.register.as_ref() else {
        return numeric_sensor(SENSOR_KWH_TODAY, facts.today_kwh, 1);
    };
    if !facts.energy_valid && !facts.has_telemetry_daily {
        return numeric_sensor(SENSOR_KWH_TODAY, facts.today_kwh, 1);
    }

    let sensor = numeric_sensor(SENSOR_KWH_TODAY, facts.today_kwh, 1);
    let sensor = with_finite_attribute(
        sensor,
        "heures_bruleur_total",
        Some(register.total_burner_s / 3600.0),
        2,
    );
    let sensor = with_finite_attribute(
        sensor,
        "heures_bruleur_chauffage",
        Some(register.heat_burner_s / 3600.0),
        2,
    );
    let sensor = with_finite_attribute(
        sensor,
        "heures_bruleur_ecs",
        Some(register.dhw_burner_s / 3600.0),
        2,
    );
    let sensor = if facts.energy_valid {
        sensor.with_attribute("allumages", register.burner_starts)
    } else {
        sensor
    };
    if facts.has_telemetry_daily {
        sensor.with_attribute("burner_starts", register.burner_starts)
    } else {
        sensor
    }
}

fn energy_sensors(facts: &DayFacts) -> Vec<SensorValue> {
    // Gate every energy value on feed validity: stale data stays explicit.
    let gated = |value: Option<f64>| if facts.energy_valid { value } else { None };
    let today = today_energy_sensor(facts);
    let heat_kwh = facts
        .register
        .as_ref()
        .map(|register| register.estimated_heat_kwh);
    let dhw_kwh = facts
        .register
        .as_ref()
        .map(|register| register.estimated_dhw_kwh);
    let heat = numeric_sensor(SENSOR_KWH_HEAT, gated(heat_kwh), 2);
    let dhw = numeric_sensor(SENSOR_KWH_DHW, gated(dhw_kwh), 2);
    let share = match (facts.energy_valid, heat_kwh, dhw_kwh) {
        (true, Some(heat), Some(dhw)) if heat + dhw > 0.0 => {
            Some(round_to(dhw / (heat + dhw) * 100.0, 1))
        }
        _ => None,
    };
    let intensity = match (facts.today_kwh, facts.dju) {
        (Some(kwh), Some(reading)) if reading.value > 0.0 => Some(round_to(kwh / reading.value, 2)),
        _ => None,
    };
    let per_dj_heat = match (gated(heat_kwh), facts.dju) {
        (Some(kwh), Some(reading)) if reading.value > 0.0 => Some(round_to(kwh / reading.value, 2)),
        _ => None,
    };
    vec![
        today,
        heat,
        dhw,
        numeric_sensor(SENSOR_SHARE_DHW, share, 1),
        numeric_sensor(SENSOR_INTENSITY, intensity, 2),
        numeric_sensor(SENSOR_KWH_PER_DJ_HEAT, per_dj_heat, 2),
        numeric_sensor(SENSOR_KWH_PER_DJ_TOTAL, intensity, 2),
    ]
}

fn gazpar_date_sensor(latest_date: Option<&str>) -> SensorValue {
    let date = latest_date.and_then(|raw| NaiveDate::parse_from_str(raw, "%Y-%m-%d").ok());
    match date {
        Some(date) => {
            let iso_date = date.format("%Y-%m-%d").to_string();
            SensorValue::new(SENSOR_GAZPAR_DATE, date.format("%d/%m/%Y").to_string())
                .with_attribute("iso_date", iso_date)
        }
        None => SensorValue::new(SENSOR_GAZPAR_DATE, UNKNOWN),
    }
}

fn gazpar_sensors(gazpar: &GazparStatus) -> Vec<SensorValue> {
    let date = gazpar_date_sensor(gazpar.latest_date.as_deref());
    let kwh = numeric_sensor(SENSOR_GAZPAR_KWH, gazpar.latest_kwh, 1);
    let delta = match &gazpar.reconciliation {
        Some(reconciliation) => {
            let sensor = numeric_sensor(SENSOR_GAZPAR_DELTA, reconciliation.delta_kwh, 1)
                .with_attribute("date_officielle", reconciliation.date.clone())
                .with_attribute(
                    "statut_reconciliation",
                    format!("J-{}", reconciliation.age_days),
                );
            let sensor =
                with_finite_attribute(sensor, "kwh_gazpar", Some(reconciliation.gazpar_kwh), 1);
            let mut sensor =
                with_finite_attribute(sensor, "kwh_telemetrie", reconciliation.telemetry_kwh, 1);
            if let Some(telemetry) = reconciliation.telemetry_kwh {
                if telemetry > 0.0 && reconciliation.gazpar_kwh > 0.0 {
                    let percent =
                        (telemetry - reconciliation.gazpar_kwh) / reconciliation.gazpar_kwh * 100.0;
                    if let Some(text) = finite_format(Some(percent), 1) {
                        sensor = sensor.with_attribute("ecart_pourcentage", format!("{text} %"));
                    }
                }
            }
            sensor
        }
        None => {
            let sensor = numeric_sensor(SENSOR_GAZPAR_DELTA, None, 1);
            match (&gazpar.latest_date, gazpar.stale) {
                (Some(date), true) => sensor
                    .with_attribute("date_officielle", date.clone())
                    .with_attribute("statut_reconciliation", "beyond_72h"),
                (Some(date), false) => sensor.with_attribute("date_officielle", date.clone()),
                (None, _) => sensor,
            }
        }
    };
    vec![date, kwh, delta]
}

fn month_sensors(
    facts: &DayFacts,
    month_saving: Option<f64>,
    month_actual: Option<f64>,
    price: Option<f64>,
) -> Vec<SensorValue> {
    let saving_kwh = numeric_sensor(SENSOR_SAVING_MONTH, month_saving, 1);
    let saving_eur = match (month_saving, price) {
        (Some(saving), Some(price)) => {
            numeric_sensor(SENSOR_SAVING_MONTH_EUR, Some(saving * price), 2)
        }
        _ => numeric_sensor(SENSOR_SAVING_MONTH_EUR, None, 2),
    };
    let average = match (month_actual, facts.now_local.day()) {
        (Some(actual), day) if day > 0 => Some(round_to(actual / f64::from(day), 1)),
        _ => None,
    };
    vec![
        saving_kwh,
        saving_eur,
        numeric_sensor(SENSOR_MONTH_AVG, average, 1),
    ]
}

fn analytics_sensors(
    snapshot: &WorldSnapshot,
    salon_target: Option<f64>,
    bedroom_target: Option<f64>,
    starts_last_hour: Option<u64>,
) -> Vec<SensorValue> {
    // The legacy `seuil_alerte` attribute is intentionally omitted: the
    // alerting threshold belongs to the telemetry domain (ECS-excluded), not
    // to this raw counter sensor.
    let short_cycles = match starts_last_hour {
        Some(starts) => SensorValue::new(SENSOR_SHORT_CYCLES, format!("{starts}.0"))
            .with_attribute("description", "Burner starts over the last hour"),
        None => SensorValue::new(SENSOR_SHORT_CYCLES, UNKNOWN),
    };
    let gaps = setpoint_gaps(snapshot, salon_target, bedroom_target);
    let gap = match gaps.mean {
        Some(mean) => {
            let mut sensor = numeric_sensor(SENSOR_SETPOINT_GAP, Some(round_to(mean, 2)), 2);
            if let Some(value) = gaps.chambre {
                sensor = sensor.with_attribute("ecart_chambre", round_to(value, 2));
            }
            if let Some(value) = gaps.salon {
                sensor = sensor.with_attribute("ecart_salon", round_to(value, 2));
            }
            sensor
        }
        None => numeric_sensor(SENSOR_SETPOINT_GAP, None, 2),
    };
    vec![short_cycles, gap]
}

fn saving_status_code(saving_pct: Option<f64>, target_delta: Option<f64>) -> Option<&'static str> {
    match (saving_pct, target_delta) {
        (Some(saving), Some(_)) if saving >= 18.0 => Some("very_good"),
        (Some(saving), Some(delta)) if saving >= 8.0 || delta <= 0.0 => Some("good"),
        (Some(saving), Some(_)) if saving >= 0.0 => Some("slight_gain"),
        (Some(_), Some(delta)) if delta <= 8.0 => Some("ok"),
        (Some(_), Some(_)) => Some("too_high"),
        _ => None,
    }
}

fn saving_status_label_fr(code: &str) -> Option<&'static str> {
    match code {
        "very_good" => Some("🟢 Très bon"),
        "good" => Some("🟢 Bon"),
        "slight_gain" => Some("🟡 Léger gain"),
        "ok" => Some("🟡 Correct"),
        "too_high" => Some("🔴 Trop haut"),
        _ => None,
    }
}

fn ecs_status_code(hours: Option<f64>) -> Option<&'static str> {
    match hours {
        Some(hours) if hours <= 0.90 => Some("optimal"),
        Some(hours) if hours <= 1.35 => Some("loaded"),
        Some(_) => Some("drift"),
        None => None,
    }
}

fn ecs_status_label_fr(code: &str) -> Option<&'static str> {
    match code {
        "optimal" => Some("🟢 Optimal"),
        "loaded" => Some("🟡 Chargé (douches)"),
        "drift" => Some("🔴 Dérive ECS"),
        _ => None,
    }
}

fn coded_status_sensor(
    entity_id: &'static str,
    code: Option<&'static str>,
    label_fr: fn(&str) -> Option<&'static str>,
) -> SensorValue {
    let Some(code) = code else {
        return SensorValue::new(entity_id, UNKNOWN);
    };
    match label_fr(code) {
        Some(label) => SensorValue::new(entity_id, label).with_attribute("code", code),
        None => SensorValue::new(entity_id, UNKNOWN),
    }
}

/// Emit the remaining legacy compatibility registers from exact-date state.
/// Every optional input stays optional: no legacy `float(0)`/`float(10.55)`
/// fallback is reproduced here.
fn compatibility_sensors(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    facts: &DayFacts,
    gazpar: &GazparStatus,
    month_actual: Option<f64>,
    price: Option<f64>,
    corrected_metrics: bool,
) -> Vec<SensorValue> {
    let today = facts.now_local.date_naive();
    let yesterday = daily_at_offset(state, today, 1);
    let before_yesterday = daily_at_offset(state, today, 2);
    let j3 = daily_at_offset(state, today, 3);
    let yesterday_kwh = yesterday.as_ref().map(|day| day.estimated_kwh);
    let month_for_cost = snapshot
        .gaz_kwh_mois
        .valid()
        .copied()
        .filter(|value| value.is_finite())
        .or(month_actual);
    let year_for_cost = snapshot
        .gaz_kwh_annee
        .valid()
        .copied()
        .filter(|value| value.is_finite())
        .or_else(|| yearly_actual_kwh(state, &facts.today_str));
    let factor = effective_converter_factor(snapshot, state, gazpar);
    let m3_today = match (facts.today_kwh, factor) {
        (Some(kwh), Some(factor)) if factor > 8.0 => Some(kwh / factor),
        _ => None,
    };
    let heat_kwh = if facts.energy_valid {
        facts.register.as_ref().map(|day| day.estimated_heat_kwh)
    } else {
        None
    };
    let dhw_kwh = if facts.energy_valid {
        facts.register.as_ref().map(|day| day.estimated_dhw_kwh)
    } else {
        None
    };
    let share_dhw = match (heat_kwh, dhw_kwh) {
        (Some(heat), Some(dhw)) if heat + dhw > 0.0 => Some(dhw / (heat + dhw) * 100.0),
        _ => None,
    };
    let share_heating = share_dhw.map(|share| 100.0 - share);
    let projection = month_for_cost.map(|kwh| kwh / f64::from(facts.now_local.day()) * 30.44);
    let saving_code = saving_status_code(facts.saving_today_pct, facts.target_delta);
    let saving_status = if facts.cold_start_guard {
        SensorValue::new(SENSOR_SAVING_STATUS, UNAVAILABLE)
    } else {
        coded_status_sensor(SENSOR_SAVING_STATUS, saving_code, saving_status_label_fr)
    };
    let ecs_status = coded_status_sensor(
        SENSOR_ECS_STATUS,
        ecs_status_code(facts.dhw_h),
        ecs_status_label_fr,
    );
    let alignment = match (&gazpar.latest_date, &gazpar.reconciliation) {
        (None, _) => UNKNOWN.to_owned(),
        (Some(date), Some(reconciliation)) => match reconciliation.age_days {
            1 => "J-1 (Hier)".to_owned(),
            2 => "J-2 (Avant-hier)".to_owned(),
            3 => "J-3 (Délai GRDF normal)".to_owned(),
            _ => format!("Décalage {date}"),
        },
        (Some(date), None) => format!("Décalage {date}"),
    };
    let condensing = condensing_ratio(snapshot, corrected_metrics);
    let mut condensing_sensor = numeric_sensor(SENSOR_CONDENSING_RATIO, condensing, 1)
        .with_attribute(
            "model",
            if corrected_metrics {
                "unified_54_60"
            } else {
                "legacy_45_50_55"
            },
        );
    if let Some(supply) = snapshot.supply_temperature.finite() {
        condensing_sensor = condensing_sensor.with_attribute("temperature_depart", supply);
    }

    let alignment_sensor = SensorValue::new(SENSOR_GAZPAR_ALIGNMENT, alignment);
    let alignment_sensor = match &gazpar.latest_date {
        Some(date) => alignment_sensor.with_attribute("date_officielle", date.clone()),
        None => alignment_sensor,
    };

    vec![
        numeric_sensor(SENSOR_M3_TODAY, m3_today, 2),
        numeric_sensor(SENSOR_COST_TODAY, product(facts.today_kwh, price), 2),
        historical_energy_sensor(SENSOR_KWH_YESTERDAY, yesterday.as_ref()),
        historical_energy_sensor(SENSOR_KWH_BEFORE_YESTERDAY, before_yesterday.as_ref()),
        historical_energy_sensor(SENSOR_KWH_J3, j3.as_ref()),
        numeric_sensor(SENSOR_COST_YESTERDAY, product(yesterday_kwh, price), 2),
        numeric_sensor(SENSOR_GAZPAR_M3, gazpar.latest_m3, 2),
        numeric_sensor(SENSOR_GAZPAR_COST, product(gazpar.latest_kwh, price), 2),
        alignment_sensor,
        numeric_sensor(SENSOR_COST_MONTH, product(month_for_cost, price), 2),
        numeric_sensor(SENSOR_COST_YEAR, product(year_for_cost, price), 2),
        numeric_sensor(SENSOR_PROJECTION_MONTH, projection, 1),
        numeric_sensor(SENSOR_PROJECTION_COST, product(projection, price), 2),
        saving_status,
        numeric_sensor(SENSOR_SHARE_HEATING, share_heating, 1),
        numeric_sensor(SENSOR_COST_DHW, product(dhw_kwh, price), 2),
        numeric_sensor(SENSOR_COST_HEATING, product(heat_kwh, price), 2),
        ecs_status,
        condensing_sensor,
    ]
}

fn daily_at_offset(state: &EngineState, today: NaiveDate, offset: i64) -> Option<DailyEnergy> {
    let date = today.checked_add_signed(Duration::days(-offset))?;
    let key = date.format("%Y-%m-%d").to_string();
    state.daily_energy.get(&key).cloned()
}

fn yearly_actual_kwh(state: &EngineState, today: &str) -> Option<f64> {
    let prefix = today.get(..4)?;
    let mut total = 0.0;
    let mut found = false;
    for (date, day) in &state.daily_energy {
        if date.starts_with(prefix) {
            total += day.gazpar_kwh.unwrap_or(day.estimated_kwh);
            found = true;
        }
    }
    if found {
        Some(total)
    } else {
        None
    }
}

fn effective_converter_factor(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    gazpar: &GazparStatus,
) -> Option<f64> {
    snapshot
        .gaz_converter_factor
        .valid()
        .copied()
        .filter(|value| value.is_finite() && *value > 8.0)
        .or_else(|| {
            gazpar
                .latest_converter_factor
                .filter(|value| value.is_finite() && *value > 8.0)
        })
        .or_else(|| {
            state
                .last_gas_converter_factor
                .filter(|value| value.is_finite() && *value > 8.0)
        })
}

fn product(left: Option<f64>, right: Option<f64>) -> Option<f64> {
    match (left, right) {
        (Some(left), Some(right)) if left.is_finite() && right.is_finite() => Some(left * right),
        _ => None,
    }
}

fn historical_energy_sensor(entity_id: &'static str, day: Option<&DailyEnergy>) -> SensorValue {
    match day {
        Some(day) => numeric_sensor(entity_id, Some(day.estimated_kwh), 1)
            .with_attribute("date", day.paris_date.clone())
            .with_attribute("source", "exact_paris_date_register"),
        None => numeric_sensor(entity_id, None, 1),
    }
}

/// Numeric condensing ratio for the analytics compatibility sensor. Corrected
/// mode uses the unified 54/60 °C scale; raw shadow mode retains the legacy
/// 45/50/55 °C scale. Unknown burner/DHW/probe data never becomes zero.
fn condensing_ratio(snapshot: &WorldSnapshot, corrected_metrics: bool) -> Option<f64> {
    let burner = snapshot.burner.valid().copied()?;
    if !burner {
        return Some(100.0);
    }
    let dhw = snapshot.dhw_charging.valid().copied()?;
    if dhw {
        return Some(85.0);
    }
    let supply = snapshot
        .supply_temperature
        .valid()
        .copied()
        .or_else(|| snapshot.boiler_temperature.valid().copied())?;
    if !supply.is_finite() {
        return None;
    }
    if corrected_metrics {
        Some(if supply <= 54.0 {
            98.0
        } else if supply <= 60.0 {
            92.0
        } else {
            88.0
        })
    } else {
        legacy_condensation_point_pct(supply)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::GazparDay;
    use chrono::{NaiveDateTime, NaiveTime, TimeZone};
    use chrono_tz::Europe::Paris;
    use serde_json::Value;

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn paris_ms(date: &str, time: &str) -> i64 {
        let parsed_date = NaiveDate::parse_from_str(date, "%Y-%m-%d");
        let parsed_time = NaiveTime::parse_from_str(time, "%H:%M:%S");
        match (parsed_date, parsed_time) {
            (Ok(date), Ok(time)) => {
                let local = NaiveDateTime::new(date, time);
                match Paris.from_local_datetime(&local).single() {
                    Some(value) => value.timestamp_millis(),
                    None => panic!("invalid local test fixture"),
                }
            }
            _ => panic!("invalid test fixture"),
        }
    }

    fn local(date: &str, time: &str) -> DateTime<Tz> {
        match paris_datetime(paris_ms(date, time)) {
            Ok(value) => value,
            Err(_) => panic!("invalid test fixture"),
        }
    }

    fn base_snapshot() -> WorldSnapshot {
        WorldSnapshot {
            outside_temperature: valid(5.0),
            dju_base_temperature: valid(18.0),
            gaz_price_kwh: valid(0.1013),
            burner: valid(false),
            dhw_charging: valid(false),
            zone_home: valid(1),
            absence_forced: valid(false),
            ..WorldSnapshot::default()
        }
    }

    /// The real `TelemetryDecision` has no `Default` derive; build it field by
    /// field exactly like the telemetry domain would.
    fn telemetry_with(dhw_h: Option<f64>) -> TelemetryDecision {
        TelemetryDecision {
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
            starts_last_hour: 0,
            dhw_burner_h_today: dhw_h,
            daily: None,
            cycle_health: None,
            burner_power_kw: None,
        }
    }

    fn run(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        date: &str,
        time: &str,
    ) -> GasDecision {
        evaluate(
            snapshot,
            state,
            paris_ms(date, time),
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        )
    }

    fn run_with_telemetry_daily(
        snapshot: &WorldSnapshot,
        state: &mut EngineState,
        date: &str,
        time: &str,
        include_daily: bool,
    ) -> GasDecision {
        let daily = if include_daily {
            state.daily_energy.get(date).cloned()
        } else {
            None
        };
        let telemetry = TelemetryDecision {
            daily,
            ..telemetry_with(None)
        };
        evaluate(
            snapshot,
            state,
            paris_ms(date, time),
            &telemetry,
            Some(19.0),
            Some(17.0),
        )
    }

    fn sensor<'a>(decision: &'a GasDecision, entity_id: &str) -> &'a SensorValue {
        match decision.sensors.iter().find(|s| s.entity_id == entity_id) {
            Some(sensor) => sensor,
            None => panic!("missing sensor {entity_id}"),
        }
    }

    fn sensor_value(decision: &GasDecision, entity_id: &str) -> String {
        sensor(decision, entity_id).value.clone()
    }

    fn assert_approx(actual: f64, expected: f64, epsilon: f64, context: &str) {
        assert!(
            (actual - expected).abs() <= epsilon,
            "{context}: expected {expected}, got {actual}"
        );
    }

    /// Seed a constant outside-temperature feed: one anchor sample before the
    /// trailing 24 h window, so the zero-order-hold mean equals `value`.
    fn seed_constant_outside(state: &mut EngineState, now_ms: i64, value: f64) {
        state.record_temp_sample(TempSample::new(
            OUTSIDE_SAMPLE_KEY,
            now_ms - WINDOW_24H_MS - 3_600_000,
            value,
        ));
    }

    fn burner_interval(start_ms: i64, end_ms: Option<i64>) -> BinaryInterval {
        BinaryInterval {
            kind: IntervalKind::Burner,
            started_at_ms: start_ms,
            ended_at_ms: end_ms,
        }
    }

    fn dhw_interval(start_ms: i64, end_ms: Option<i64>) -> BinaryInterval {
        BinaryInterval {
            kind: IntervalKind::DhwCharging,
            started_at_ms: start_ms,
            ended_at_ms: end_ms,
        }
    }

    /// Seed a daily register exactly like the telemetry domain leaves it after
    /// its pass (telemetry-owned fields filled, gas-owned fields empty).
    fn seed_register(state: &mut EngineState, date: &str, estimated_kwh: f64) {
        let mut register = DailyEnergy::empty(date, 0);
        register.estimated_kwh = estimated_kwh;
        register.estimated_heat_kwh = estimated_kwh;
        state.daily_energy.insert(date.to_owned(), register);
        // Simulate a register whose zero value is backed by prior observation.
        state.zero_history_date = Some(date.to_owned());
        if state.last_evaluation_ms.is_none() {
            state.last_evaluation_ms = Some(paris_ms(date, "00:00:00"));
        }
    }

    #[test]
    fn diurnal_fraction_interpolates_and_clamps() {
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "00:00:00")),
            0.05,
            1e-9,
            "midnight clamps to the floor",
        );
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "12:00:00")),
            0.400,
            1e-9,
            "noon hits point 12",
        );
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "12:30:00")),
            0.4255,
            1e-9,
            "half-hour interpolation",
        );
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "19:30:00")),
            0.804,
            1e-9,
            "ECS peak interpolation",
        );
        let late = diurnal_fraction(&local("2026-01-15", "23:59:00"));
        assert!(
            late > 0.999 && late <= 1.0,
            "late evening approaches 1.0, got {late}"
        );
    }

    #[test]
    fn outside_mean_is_time_weighted_and_anchored_at_now_minus_24h() {
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        // Anchor before the window (0 °C) then a step to 10 °C at local midnight.
        state.record_temp_sample(TempSample::new(
            OUTSIDE_SAMPLE_KEY,
            paris_ms("2026-01-14", "11:00:00"),
            0.0,
        ));
        state.record_temp_sample(TempSample::new(
            OUTSIDE_SAMPLE_KEY,
            paris_ms("2026-01-15", "00:00:00"),
            10.0,
        ));
        let snapshot = base_snapshot();
        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );
        // 12 h at 0 °C + 12 h at 10 °C over the full 24 h window → 5 °C.
        assert_eq!(sensor_value(&decision, SENSOR_OUTSIDE_MEAN_24H), "5.00");
        // DJU follows the mean: 18 - 5 = 13, persisted for the next dropout.
        assert_eq!(decision.dju, Some(13.0));
        assert_eq!(state.last_dju, Some(13.0));
        assert_eq!(
            sensor(&decision, SENSOR_DJU).attributes.get("source"),
            Some(&Value::String("mean_24h".to_owned()))
        );
    }

    #[test]
    fn outside_mean_is_unknown_without_any_sample() {
        let mut state = EngineState::default();
        let snapshot = base_snapshot();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_OUTSIDE_MEAN_24H), UNKNOWN);
    }

    #[test]
    fn dju_falls_back_through_the_chain_and_never_silently_zero() {
        // Instantaneous fallback when no 24 h mean exists.
        let mut state = EngineState::default();
        let snapshot = base_snapshot();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, Some(13.0)); // 18 - 5
        assert_eq!(
            sensor(&decision, SENSOR_DJU).attributes.get("source"),
            Some(&Value::String("instantaneous".to_owned()))
        );

        // Dropout with no recent sample in the window: the persisted value is
        // retained, not zeroed.
        let mut persisted_state = EngineState::default();
        persisted_state.last_dju = Some(13.0);
        let mut dropout = base_snapshot();
        dropout.outside_temperature = SensorReading::Unavailable;
        let decision = run(&dropout, &mut persisted_state, "2026-01-15", "12:05:00");
        assert_eq!(decision.dju, Some(13.0));
        assert_eq!(
            sensor(&decision, SENSOR_DJU).attributes.get("source"),
            Some(&Value::String("persisted".to_owned()))
        );

        // Gazpar temperature fallback on a fresh state.
        let mut fresh = EngineState::default();
        let mut gazpar_snapshot = base_snapshot();
        gazpar_snapshot.outside_temperature = SensorReading::Unavailable;
        gazpar_snapshot.gazpar_temperature = valid(4.0);
        let decision = run(&gazpar_snapshot, &mut fresh, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, Some(14.0)); // 18 - 4
        assert_eq!(
            sensor(&decision, SENSOR_DJU).attributes.get("source"),
            Some(&Value::String("gazpar".to_owned()))
        );

        // Everything invalid: explicitly unavailable, never a silent 0.0.
        let mut empty = EngineState::default();
        let mut blind = base_snapshot();
        blind.outside_temperature = SensorReading::Unknown;
        blind.gazpar_temperature = SensorReading::Unavailable;
        let decision = run(&blind, &mut empty, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, None);
        assert_eq!(sensor_value(&decision, SENSOR_DJU), UNKNOWN);
        assert_eq!(empty.last_dju, None);
    }

    #[test]
    fn dju_requires_a_valid_base_helper() {
        // No silent default base: invalid helper + valid temperature → None.
        let mut state = EngineState::default();
        let mut snapshot = base_snapshot();
        snapshot.dju_base_temperature = SensorReading::Unavailable;
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, None);
        assert_eq!(sensor_value(&decision, SENSOR_DJU), UNKNOWN);

        // ... but a persisted DJU still survives an invalid base helper.
        let mut state = EngineState::default();
        state.last_dju = Some(7.5);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, Some(7.5));
    }

    #[test]
    fn gas_enriches_only_gas_owned_fields_of_the_current_register() {
        let mut state = EngineState::default();
        let mut today = DailyEnergy::empty("2026-01-15", 123_456);
        today.burner_starts = 5;
        today.total_burner_s = 3600.0;
        today.dhw_burner_s = 600.0;
        today.heat_burner_s = 3000.0;
        today.estimated_kwh = 8.1;
        today.estimated_heat_kwh = 8.1;
        today.estimated_dhw_kwh = 0.0;
        today.finalized = false;
        state.daily_energy.insert(today.paris_date.clone(), today);
        let mut yesterday = DailyEnergy::empty("2026-01-14", 999);
        yesterday.estimated_kwh = 50.0;
        yesterday.finalized = true;
        state
            .daily_energy
            .insert(yesterday.paris_date.clone(), yesterday);

        let snapshot = base_snapshot(); // outside 5 °C → DJU 13 instantaneous
        let _ = run(&snapshot, &mut state, "2026-01-15", "12:00:00");

        let today = state
            .daily_energy
            .get("2026-01-15")
            .expect("today register");
        // Gas-owned fields are enriched from the current DJU (18 - 5 = 13).
        assert_eq!(today.avg_dju, Some(13.0));
        assert_approx(today.ref_kwh.unwrap_or(0.0), 109.3, 1e-9, "15 + 7.25*13");
        assert_approx(today.target_kwh.unwrap_or(0.0), 92.6, 1e-9, "12 + 6.20*13");
        // Telemetry-owned fields are never touched.
        assert_eq!(today.burner_starts, 5);
        assert_approx(today.total_burner_s, 3600.0, 1e-9, "total untouched");
        assert_approx(today.dhw_burner_s, 600.0, 1e-9, "dhw untouched");
        assert_approx(today.heat_burner_s, 3000.0, 1e-9, "heat untouched");
        assert_approx(today.estimated_kwh, 8.1, 1e-9, "estimated untouched");
        assert!(!today.finalized);
        assert_eq!(today.updated_at_ms, 123_456);

        // Past registers are never rewritten, and no register is created.
        let yesterday = state
            .daily_energy
            .get("2026-01-14")
            .expect("yesterday register");
        assert_eq!(yesterday.avg_dju, None);
        assert_eq!(yesterday.ref_kwh, None);
        assert_approx(
            yesterday.estimated_kwh,
            50.0,
            1e-9,
            "past register untouched",
        );
        assert!(yesterday.finalized);
        assert_eq!(yesterday.updated_at_ms, 999);
        assert_eq!(state.daily_energy.len(), 2, "gas never creates registers");
    }

    #[test]
    fn gas_never_creates_a_register_on_its_own() {
        let mut state = EngineState::default();
        let snapshot = base_snapshot();
        let _ = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert!(state.daily_energy.is_empty());
    }

    #[test]
    fn energy_between_uses_the_calibrated_estimator_and_geometric_dhw_split() {
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "10:00:00"),
            Some(paris_ms("2026-01-15", "12:00:00")),
        ));
        state.binary_intervals.push(dhw_interval(
            paris_ms("2026-01-15", "10:30:00"),
            Some(paris_ms("2026-01-15", "11:00:00")),
        ));
        // 1.5 h heat * 8.0 + 1 start * 0.10 + 0.5 h DHW * 20.5 = 22.35 kWh.
        let delta = energy_between(
            &state,
            paris_ms("2026-01-15", "09:00:00"),
            paris_ms("2026-01-15", "12:00:00"),
        );
        assert_approx(delta, 22.35, 1e-6, "1.5*8 + 0.1 + 0.5*20.5");
    }

    #[test]
    fn energy_between_counts_only_the_dhw_overlap() {
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "10:00:00"),
            Some(paris_ms("2026-01-15", "12:00:00")),
        ));
        state.binary_intervals.push(dhw_interval(
            paris_ms("2026-01-15", "09:00:00"),
            Some(paris_ms("2026-01-15", "13:00:00")),
        ));
        // DHW outlasts the burner: only the 2 h overlap counts as DHW burner
        // time → 0 heat + 1 start + 2 h * 20.5 = 41.1 kWh.
        let delta = energy_between(
            &state,
            paris_ms("2026-01-15", "09:00:00"),
            paris_ms("2026-01-15", "12:00:00"),
        );
        assert_approx(delta, 41.1, 1e-6, "0.1 + 2*20.5");
    }

    #[test]
    fn ratio_reference_and_target_follow_the_dju_models() {
        let now_ms = paris_ms("2026-01-15", "12:30:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0); // mean 6 → DJU 12
        seed_register(&mut state, "2026-01-15", 34.66); // telemetry-written value
        let snapshot = base_snapshot();
        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );
        assert_eq!(decision.dju, Some(12.0));
        assert_eq!(sensor_value(&decision, SENSOR_REFERENCE), "102.0"); // 15 + 7.25*12
        assert_eq!(sensor_value(&decision, SENSOR_TARGET), "86.4"); // 12 + 6.20*12
                                                                    // prorated target = 86.4 * 0.4255 (12:30 fraction)
        let ratio = decision.ratio.expect("ratio");
        assert_approx(ratio, 94.3, 0.05, "34.66 / (86.4*0.4255) * 100");
        let register = state.daily_energy.get("2026-01-15").expect("register");
        assert_eq!(register.avg_dju, Some(12.0));
        assert_eq!(register.ref_kwh, Some(102.0));
        assert_eq!(register.target_kwh, Some(86.4));
    }

    #[test]
    fn ratio_is_unavailable_not_spiked_when_data_is_invalid() {
        let mut state = EngineState::default();
        let mut snapshot = base_snapshot();
        snapshot.outside_temperature = SensorReading::Unavailable;
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, None);
        assert_eq!(decision.ratio, None);
        assert_eq!(sensor_value(&decision, SENSOR_RATIO), UNKNOWN);
        assert_ne!(sensor_value(&decision, SENSOR_RATIO), "200.0");
    }

    #[test]
    fn ratio_near_midnight_is_zero_not_a_false_spike() {
        let now_ms = paris_ms("2026-01-15", "00:01:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 0.0); // live counter, no ignition yet
        let snapshot = base_snapshot();
        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );
        assert_eq!(decision.dju, Some(12.0));
        assert_eq!(decision.ratio, Some(0.0), "fresh register reads 0 kWh");
        assert_eq!(sensor_value(&decision, SENSOR_RATIO), "0.0");
    }

    #[test]
    fn converter_sync_emits_a_gas_factor_command_only_when_needed() {
        let mut snapshot = base_snapshot();
        snapshot.gaz_converter_factor = valid(10.55);
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "2026-01-14".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: Some(10.95),
        }]);
        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.commands.len(), 1);
        let command = &decision.commands[0];
        assert_eq!(command.domain, ControlDomain::GasFactor);
        match &command.action {
            CommandAction::SetHelper { entity_id, value } => {
                assert_eq!(entity_id, CONVERTER_ENTITY_ID);
                match value {
                    HelperValue::Number(number) => assert_approx(*number, 10.95, 1e-9, "factor"),
                    _ => panic!("expected a numeric helper value"),
                }
            }
            _ => panic!("expected SetHelper"),
        }
        // The proposal never confirms itself: only the observed value is tracked.
        assert_eq!(state.last_gas_converter_factor, Some(10.55));

        // Once HA reflects the target, no further command is proposed.
        snapshot.gaz_converter_factor = valid(10.95);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:05:00");
        assert!(decision.commands.is_empty());
    }

    #[test]
    fn lot2_converter_sync_uses_newest_paris_date_regardless_of_order() {
        let older = GazparDay {
            paris_date: "2026-01-13".to_owned(),
            energy_kwh: 40.0,
            volume_m3: 4.0,
            converter_factor: Some(10.10),
        };
        let newer = GazparDay {
            paris_date: "2026-01-14".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: Some(10.95),
        };
        for days in [
            vec![older.clone(), newer.clone()],
            vec![newer.clone(), older.clone()],
        ] {
            let mut snapshot = base_snapshot();
            snapshot.gaz_converter_factor = valid(10.55);
            snapshot.gazpar_daily = valid(days);
            let mut state = EngineState::default();

            let command = converter_sync_command(&snapshot, &mut state)
                .expect("newest factor should require synchronization");
            match &command.action {
                CommandAction::SetHelper {
                    value: HelperValue::Number(value),
                    ..
                } => assert_approx(*value, 10.95, 1e-9, "newest Paris date"),
                _ => panic!("expected numeric converter helper"),
            }
        }
    }

    #[test]
    fn converter_sync_ignores_factors_at_or_below_nine() {
        for factor in [Some(9.0), Some(8.5), None] {
            let mut snapshot = base_snapshot();
            snapshot.gazpar_daily = valid(vec![GazparDay {
                paris_date: "2026-01-14".to_owned(),
                energy_kwh: 50.0,
                volume_m3: 4.5,
                converter_factor: factor,
            }]);
            let mut state = EngineState::default();
            let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
            assert!(
                decision.commands.is_empty(),
                "factor {factor:?} must not sync"
            );
        }
    }

    #[test]
    fn evening_alert_fires_once_after_2215_when_ratio_exceeds_130() {
        let now_ms = paris_ms("2026-01-15", "22:15:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0); // DJU 12 → target 86.4
        seed_register(&mut state, "2026-01-15", 112.1); // ratio ≈ 133 at 22:15
        let snapshot = base_snapshot();
        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );
        let ratio = decision.ratio.expect("ratio");
        assert!(ratio > 130.0, "test setup must exceed 130 %, got {ratio}");
        assert!(decision
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_evening_overconsumption"
                && alert.severity == Severity::Warning));
        assert_eq!(
            state.last_gas_evening_alert_date.as_deref(),
            Some("2026-01-15")
        );

        // Same day, later evaluation: no duplicate.
        let repeated = evaluate(
            &snapshot,
            &mut state,
            paris_ms("2026-01-15", "22:30:00"),
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );
        assert!(!repeated
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_evening_overconsumption"));
    }

    #[test]
    fn evening_alert_respects_forced_absence_time_and_thresholds() {
        fn setup(state: &mut EngineState) {
            let now_ms = paris_ms("2026-01-15", "22:15:00");
            seed_constant_outside(state, now_ms, 6.0);
            seed_register(state, "2026-01-15", 112.1);
        }
        fn has_alert(decision: &GasDecision) -> bool {
            decision
                .alerts
                .iter()
                .any(|alert| alert.key == "gas_evening_overconsumption")
        }
        fn at(state: &mut EngineState, snapshot: &WorldSnapshot, time: &str) -> GasDecision {
            evaluate(
                snapshot,
                state,
                paris_ms("2026-01-15", time),
                &telemetry_with(None),
                Some(19.0),
                Some(17.0),
            )
        }

        // Forced absence suppresses the alert.
        let mut state = EngineState::default();
        setup(&mut state);
        let mut forced = base_snapshot();
        forced.absence_forced = valid(true);
        assert!(!has_alert(&at(&mut state, &forced, "22:15:00")));

        // An invalid absence flag also suppresses (legacy required explicit off).
        let mut state = EngineState::default();
        setup(&mut state);
        let mut unknown = base_snapshot();
        unknown.absence_forced = SensorReading::Unavailable;
        assert!(!has_alert(&at(&mut state, &unknown, "22:15:00")));

        // Before 22:15 nothing fires, even with a high ratio.
        let mut state = EngineState::default();
        setup(&mut state);
        let snapshot = base_snapshot();
        assert!(!has_alert(&at(&mut state, &snapshot, "21:59:00")));

        // Low ratio and low DHW: no alert.
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, paris_ms("2026-01-15", "22:15:00"), 6.0);
        seed_register(&mut state, "2026-01-15", 0.0);
        assert!(!has_alert(&at(&mut state, &snapshot, "22:15:00")));

        // DHW drift alone (1.5 h > 1.4 h) triggers the alert.
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, paris_ms("2026-01-15", "22:15:00"), 6.0);
        seed_register(&mut state, "2026-01-15", 0.0);
        let decision = evaluate(
            &snapshot,
            &mut state,
            paris_ms("2026-01-15", "22:15:00"),
            &telemetry_with(Some(1.5)),
            Some(19.0),
            Some(17.0),
        );
        assert!(has_alert(&decision));
    }

    #[test]
    fn absence_alert_fires_on_the_kwh_crossing_when_forced() {
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "00:00:00"),
            Some(paris_ms("2026-01-15", "03:00:00")),
        ));
        let mut snapshot = base_snapshot();
        snapshot.absence_forced = valid(true);
        // First evaluation of the day: the reconstructed previous value is ~0,
        // so the > 20 kWh crossing is detected.
        let decision = run(&snapshot, &mut state, "2026-01-15", "11:00:00");
        assert!(decision
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_absence_overconsumption"
                && alert.severity == Severity::Critical));
        assert_eq!(
            state.last_gas_absence_alert_ms,
            Some(paris_ms("2026-01-15", "11:00:00"))
        );

        // No second alert without a new trigger moment: the reconstructed
        // previous value (24.1 - 0) is already above 20 and no wall-clock
        // moment was crossed.
        state.last_evaluation_ms = Some(paris_ms("2026-01-15", "11:00:00"));
        let repeated = run(&snapshot, &mut state, "2026-01-15", "11:05:00");
        assert!(!repeated
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_absence_overconsumption"));
    }

    #[test]
    fn absence_alert_fires_at_the_1800_crossing_when_empty_twelve_hours() {
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "00:00:00"),
            Some(paris_ms("2026-01-15", "03:00:00")),
        ));
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = valid(paris_ms("2026-01-15", "06:05:00"));

        // 17:55: empty for 11 h 50 min → condition not yet met, no alert.
        let early = run(&snapshot, &mut state, "2026-01-15", "17:55:00");
        assert!(!early
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_absence_overconsumption"));

        // 18:05: empty for exactly 12 h and the 18:00 wall clock was crossed.
        state.last_evaluation_ms = Some(paris_ms("2026-01-15", "17:55:00"));
        let fired = run(&snapshot, &mut state, "2026-01-15", "18:05:00");
        assert!(fired
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_absence_overconsumption"));
    }

    #[test]
    fn absence_alert_requires_energy_absence_and_a_trigger() {
        fn has_alert(decision: &GasDecision) -> bool {
            decision
                .alerts
                .iter()
                .any(|alert| alert.key == "gas_absence_overconsumption")
        }

        // Empty for only 11 h at the 18:00 crossing → no alert.
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = valid(paris_ms("2026-01-15", "07:05:00"));
        state.last_evaluation_ms = Some(paris_ms("2026-01-15", "17:55:00"));
        let decision = run(&snapshot, &mut state, "2026-01-15", "18:05:00");
        assert!(!has_alert(&decision));

        // Someone is home and no forced absence → no alert.
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        let snapshot = base_snapshot();
        let decision = run(&snapshot, &mut state, "2026-01-15", "11:00:00");
        assert!(!has_alert(&decision));

        // Below 20 kWh → no alert even when forced.
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 8.1);
        let mut forced = base_snapshot();
        forced.absence_forced = valid(true);
        let decision = run(&forced, &mut state, "2026-01-15", "11:00:00");
        assert!(!has_alert(&decision));

        // Stale burner feed → explicitly no alert and no energy sensor value.
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        let mut stale = base_snapshot();
        stale.absence_forced = valid(true);
        stale.burner = SensorReading::Unavailable;
        let decision = run(&stale, &mut state, "2026-01-15", "11:00:00");
        assert!(!has_alert(&decision));
        assert_eq!(sensor_value(&decision, SENSOR_KWH_TODAY), UNKNOWN);
    }

    #[test]
    fn lot2_official_date_attribute_is_omitted_only_when_missing() {
        let snapshot = base_snapshot();
        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert!(!sensor(&decision, SENSOR_GAZPAR_ALIGNMENT)
            .attributes
            .contains_key("date_officielle"));

        let mut snapshot = base_snapshot();
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "2026-01-14".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: Some(10.55),
        }]);
        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(
            sensor(&decision, SENSOR_GAZPAR_ALIGNMENT)
                .attributes
                .get("date_officielle")
                .and_then(|value| value.as_str()),
            Some("2026-01-14")
        );
    }

    #[test]
    fn lot2_monthly_saving_prorates_today_without_a_midnight_ref_jump() {
        let mut state = EngineState::default();
        let mut day = DailyEnergy::empty("2026-12-02", 0);
        day.ref_kwh = Some(60.0);
        day.estimated_kwh = 50.0;
        day.finalized = true;
        state.daily_energy.insert(day.paris_date.clone(), day);

        let before = monthly_saving_kwh(&state, "2026-12", paris_ms("2026-12-02", "23:59:00"));
        assert_eq!(before, Some(10.0));

        state.daily_mut("2026-12-03", 0).ref_kwh = Some(60.0);
        let after = monthly_saving_kwh(&state, "2026-12", paris_ms("2026-12-03", "00:00:00"));
        assert_eq!(
            after,
            Some(13.0),
            "only the new day's 5% reference fraction is added, not another full 60 kWh"
        );
    }

    #[test]
    fn monthly_saving_sums_daily_references_not_reference_times_day() {
        let mut state = EngineState::default();
        let mut day1 = DailyEnergy::empty("2026-12-01", 0);
        day1.ref_kwh = Some(100.0);
        day1.estimated_kwh = 80.0;
        let mut day2 = DailyEnergy::empty("2026-12-02", 0);
        day2.ref_kwh = Some(60.0);
        day2.estimated_kwh = 50.0;
        day2.gazpar_kwh = Some(55.0); // official value wins over the estimate
        let mut other_month = DailyEnergy::empty("2026-11-30", 0);
        other_month.ref_kwh = Some(999.0);
        other_month.estimated_kwh = 1.0;
        state.daily_energy.insert(day1.paris_date.clone(), day1);
        state.daily_energy.insert(day2.paris_date.clone(), day2);
        state
            .daily_energy
            .insert(other_month.paris_date.clone(), other_month);

        // (100 - 80) + (60 - 55) = 25; NOT ref_today * day_of_month.
        let now = paris_ms("2026-12-03", "00:00:00");
        assert_eq!(monthly_saving_kwh(&state, "2026-12", now), Some(25.0));
        assert_eq!(monthly_actual_kwh(&state, "2026-12"), Some(135.0));
        assert_eq!(monthly_saving_kwh(&state, "2026-10", now), None);
        assert_eq!(
            legacy_monthly_saving_kwh(Some(60.0), Some(135.0), 2),
            Some(-15.0)
        );
    }

    #[test]
    fn corrected_metrics_flag_selects_the_condensing_scale() {
        let mut snapshot = base_snapshot();
        snapshot.burner = valid(true);
        snapshot.dhw_charging = valid(false);
        snapshot.supply_temperature = valid(50.0);
        assert_eq!(condensing_ratio(&snapshot, true), Some(98.0));
        assert_eq!(condensing_ratio(&snapshot, false), Some(94.0));
    }

    #[test]
    fn setpoint_gap_uses_only_valid_readings() {
        let mut snapshot = base_snapshot();
        snapshot.bedroom_temperature = valid(18.0);
        snapshot.salon_temperature = valid(20.0);
        let gaps = setpoint_gaps(&snapshot, Some(19.0), Some(17.0));
        assert_eq!(gaps.mean, Some(1.0));
        assert_eq!(gaps.chambre, Some(1.0));
        assert_eq!(gaps.salon, Some(1.0));

        // One invalid reading: the other room still contributes.
        snapshot.bedroom_temperature = SensorReading::Unavailable;
        let gaps = setpoint_gaps(&snapshot, Some(19.0), Some(17.0));
        assert_eq!(gaps.mean, Some(1.0));
        assert_eq!(gaps.chambre, None);

        // No valid pair: explicitly unavailable, never 0.0.
        snapshot.salon_temperature = SensorReading::Unknown;
        let gaps = setpoint_gaps(&snapshot, Some(19.0), Some(17.0));
        assert_eq!(gaps.mean, None);

        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_SETPOINT_GAP), UNKNOWN);
    }

    #[test]
    fn setpoint_gap_sensor_publishes_valid_pairs_only() {
        let mut snapshot = base_snapshot();
        snapshot.bedroom_temperature = SensorReading::Unavailable;
        snapshot.salon_temperature = valid(20.0);
        let mut state = EngineState::default();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        let gap = sensor(&decision, SENSOR_SETPOINT_GAP);
        assert_eq!(gap.value, "1.00"); // salon |20 - 19| only
        assert!(gap.attributes.get("ecart_salon").is_some());
        assert!(gap.attributes.get("ecart_chambre").is_none());
    }

    #[test]
    fn all_gas_status_labels_and_thresholds_have_stable_codes() {
        for (code, label) in [
            ("very_good", "🟢 Très bon"),
            ("good", "🟢 Bon"),
            ("slight_gain", "🟡 Léger gain"),
            ("ok", "🟡 Correct"),
            ("too_high", "🔴 Trop haut"),
        ] {
            assert_eq!(saving_status_label_fr(code), Some(label));
        }
        for (code, label) in [
            ("optimal", "🟢 Optimal"),
            ("loaded", "🟡 Chargé (douches)"),
            ("drift", "🔴 Dérive ECS"),
        ] {
            assert_eq!(ecs_status_label_fr(code), Some(label));
        }

        assert_eq!(
            saving_status_code(Some(18.0), Some(100.0)),
            Some("very_good")
        );
        assert_eq!(saving_status_code(Some(8.0), Some(100.0)), Some("good"));
        assert_eq!(saving_status_code(Some(-5.0), Some(0.0)), Some("good"));
        assert_eq!(
            saving_status_code(Some(0.0), Some(100.0)),
            Some("slight_gain")
        );
        assert_eq!(saving_status_code(Some(-1.0), Some(8.0)), Some("ok"));
        assert_eq!(saving_status_code(Some(-1.0), Some(8.1)), Some("too_high"));
        assert_eq!(saving_status_code(None, None), None);

        assert_eq!(ecs_status_code(Some(0.90)), Some("optimal"));
        assert_eq!(ecs_status_code(Some(0.91)), Some("loaded"));
        assert_eq!(ecs_status_code(Some(1.35)), Some("loaded"));
        assert_eq!(ecs_status_code(Some(1.36)), Some("drift"));
        assert_eq!(ecs_status_code(None), None);
    }

    #[test]
    fn french_gas_statuses_keep_machine_codes() {
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 0.0);
        let snapshot = base_snapshot();
        let mut telemetry = telemetry_with(Some(0.0));
        telemetry.daily = state.daily_energy.get("2026-01-15").cloned();

        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry,
            Some(19.0),
            Some(17.0),
        );

        let saving = sensor(&decision, SENSOR_SAVING_STATUS);
        assert_eq!(saving.value, "🟢 Très bon");
        assert_eq!(
            saving
                .attributes
                .get("code")
                .and_then(|value| value.as_str()),
            Some("very_good")
        );
        let ecs = sensor(&decision, SENSOR_ECS_STATUS);
        assert_eq!(ecs.value, "🟢 Optimal");
        assert_eq!(
            ecs.attributes.get("code").and_then(|value| value.as_str()),
            Some("optimal")
        );
    }

    #[test]
    fn cold_start_without_history_or_official_today_never_publishes_fake_savings() {
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 0.0);
        state.last_evaluation_ms = None;
        state.zero_history_date = None;
        let snapshot = base_snapshot();

        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );

        for entity_id in [
            SENSOR_SAVING_TODAY,
            SENSOR_SAVING_TODAY_PCT,
            SENSOR_TARGET_DELTA,
            SENSOR_RATIO,
            SENSOR_SAVING_STATUS,
        ] {
            assert_eq!(
                sensor_value(&decision, entity_id),
                "unavailable",
                "{entity_id}"
            );
        }
    }

    #[test]
    fn cross_midnight_observation_backs_a_zero_register() {
        let now_ms = paris_ms("2026-01-15", "00:01:00");
        let mut state = EngineState::default();
        let previous = DailyEnergy::empty("2026-01-14", paris_ms("2026-01-14", "23:59:00"));
        state
            .daily_energy
            .insert(previous.paris_date.clone(), previous);
        state.last_evaluation_ms = Some(paris_ms("2026-01-14", "23:59:00"));
        let current = DailyEnergy::empty("2026-01-15", now_ms);
        state
            .daily_energy
            .insert(current.paris_date.clone(), current);
        let snapshot = base_snapshot();

        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );

        assert_eq!(sensor_value(&decision, SENSOR_RATIO), "0.0");
        assert_ne!(sensor_value(&decision, SENSOR_SAVING_STATUS), "unavailable");
    }

    #[test]
    fn down_across_midnight_does_not_back_an_unobserved_zero_register() {
        let now_ms = paris_ms("2026-01-15", "08:30:00");
        let mut state = EngineState::default();
        let previous = DailyEnergy::empty("2026-01-14", paris_ms("2026-01-14", "22:00:00"));
        state
            .daily_energy
            .insert(previous.paris_date.clone(), previous);
        state.last_evaluation_ms = Some(paris_ms("2026-01-14", "22:00:00"));
        let current = DailyEnergy::empty("2026-01-15", now_ms);
        state
            .daily_energy
            .insert(current.paris_date.clone(), current);
        let snapshot = base_snapshot();

        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );

        assert_eq!(sensor_value(&decision, SENSOR_RATIO), "unavailable");
        assert_eq!(sensor_value(&decision, SENSOR_SAVING_STATUS), "unavailable");
    }

    #[test]
    fn official_today_reading_backs_energy_when_burner_history_is_empty() {
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 0.0);
        state.last_evaluation_ms = None;
        state.zero_history_date = None;
        let mut snapshot = base_snapshot();
        snapshot.gaz_kwh_jour = valid(83.0);

        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );

        assert_eq!(sensor_value(&decision, SENSOR_KWH_TODAY), "83.0");
        assert_ne!(
            sensor_value(&decision, SENSOR_SAVING_TODAY_PCT),
            "unavailable"
        );
        assert_ne!(sensor_value(&decision, SENSOR_SAVING_STATUS), "🟢 Très bon");
    }

    #[test]
    fn short_cycles_uses_internal_count_without_echo_or_seuil_alerte() {
        let snapshot = base_snapshot();
        let mut telemetry = telemetry_with(None);
        telemetry.starts_last_hour = 7;
        let mut state = EngineState::default();
        let decision = evaluate(
            &snapshot,
            &mut state,
            paris_ms("2026-01-15", "12:00:00"),
            &telemetry,
            Some(19.0),
            Some(17.0),
        );
        let cycles = sensor(&decision, SENSOR_SHORT_CYCLES);
        assert_eq!(cycles.value, "7.0");
        assert!(cycles.attributes.get("seuil_alerte").is_none());
    }

    #[test]
    fn gazpar_reconciliation_matches_the_exact_date() {
        let mut state = EngineState::default();
        let mut register = DailyEnergy::empty("2026-01-14", 777);
        register.estimated_kwh = 55.0;
        state
            .daily_energy
            .insert(register.paris_date.clone(), register);
        let mut snapshot = base_snapshot();
        snapshot.gaz_converter_factor = valid(10.95); // keep the sync quiet
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "2026-01-14".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: Some(10.95),
        }]);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");

        let register = state.daily_energy.get("2026-01-14").expect("register");
        assert_eq!(register.gazpar_kwh, Some(50.0));
        assert_eq!(register.gazpar_m3, Some(4.5));
        assert_eq!(register.converter_factor, Some(10.95));
        // Telemetry-owned fields are never touched by the reconciliation.
        assert_eq!(register.updated_at_ms, 777);
        assert_approx(register.estimated_kwh, 55.0, 1e-9, "estimated untouched");

        let official_date = sensor(&decision, SENSOR_GAZPAR_DATE);
        assert_eq!(official_date.value, "14/01/2026");
        assert_eq!(
            official_date
                .attributes
                .get("iso_date")
                .and_then(|value| value.as_str()),
            Some("2026-01-14")
        );
        assert_eq!(sensor_value(&decision, SENSOR_GAZPAR_KWH), "50.0");
        let delta = sensor(&decision, SENSOR_GAZPAR_DELTA);
        assert_eq!(delta.value, "5.0"); // telemetry 55 - gazpar 50
        assert_eq!(
            delta.attributes.get("statut_reconciliation"),
            Some(&Value::String("J-1".to_owned()))
        );
        assert_eq!(
            delta.attributes.get("kwh_telemetrie"),
            Some(&Value::String("55.0".to_owned()))
        );
    }

    #[test]
    fn gazpar_reconciliation_is_unavailable_beyond_72h() {
        let mut state = EngineState::default();
        let mut snapshot = base_snapshot();
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "2026-01-11".to_owned(), // 4 days old at the evaluation
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: None,
        }]);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        let delta = sensor(&decision, SENSOR_GAZPAR_DELTA);
        assert_eq!(delta.value, UNKNOWN);
        assert_eq!(
            delta.attributes.get("statut_reconciliation"),
            Some(&Value::String("beyond_72h".to_owned()))
        );
    }

    #[test]
    fn gazpar_reconciliation_survives_unparseable_and_missing_data() {
        // Unparseable date: no panic, explicitly unavailable reconciliation.
        let mut state = EngineState::default();
        let mut snapshot = base_snapshot();
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "14/01/2026".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: None,
        }]);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_GAZPAR_DELTA), UNKNOWN);

        // Missing Gazpar reading: every Gazpar sensor is explicitly unknown.
        let mut state = EngineState::default();
        let mut blind = base_snapshot();
        blind.gazpar_daily = SensorReading::Unavailable;
        let decision = run(&blind, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_GAZPAR_DATE), UNKNOWN);
        assert_eq!(sensor_value(&decision, SENSOR_GAZPAR_KWH), UNKNOWN);
        assert_eq!(sensor_value(&decision, SENSOR_GAZPAR_DELTA), UNKNOWN);
    }

    #[test]
    fn non_finite_registers_never_reach_published_states_or_attributes() {
        let mut register = DailyEnergy::empty("2026-01-15", 0);
        register.total_burner_s = f64::NAN;
        register.heat_burner_s = f64::INFINITY;
        register.dhw_burner_s = f64::NEG_INFINITY;
        register.estimated_kwh = f64::NAN;
        register.estimated_heat_kwh = f64::INFINITY;
        register.estimated_dhw_kwh = f64::NAN;
        let mut state = EngineState::default();
        state
            .daily_energy
            .insert(register.paris_date.clone(), register);
        let mut snapshot = base_snapshot();
        snapshot.supply_temperature = valid(f64::NAN);

        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");

        for sensor in &decision.sensors {
            assert!(!sensor.value.contains("NaN") && !sensor.value.contains("inf"));
            for value in sensor.attributes.values() {
                if let Some(text) = value.as_str() {
                    assert!(!text.contains("NaN") && !text.contains("inf"));
                }
            }
        }
        let condensing = sensor(&decision, SENSOR_CONDENSING_RATIO);
        assert!(!condensing.attributes.contains_key("temperature_depart"));
    }

    #[test]
    fn lot3_gas_condensing_ratio_preserves_primary_probe_fallback_contract() {
        let mut snapshot = base_snapshot();
        snapshot.burner = valid(true);
        snapshot.dhw_charging = valid(false);
        snapshot.boiler_temperature = valid(45.0);
        snapshot.supply_temperature = valid(f64::NAN);
        assert_eq!(condensing_ratio(&snapshot, true), None);

        snapshot.supply_temperature = SensorReading::Unknown;
        assert_eq!(condensing_ratio(&snapshot, true), Some(98.0));
    }

    fn lot3_energy_state() -> EngineState {
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 12.5);
        let register = state.daily_energy.get_mut("2026-01-15").unwrap();
        register.burner_starts = 7;
        register.total_burner_s = 3_600.0;
        register.heat_burner_s = 2_400.0;
        register.dhw_burner_s = 1_200.0;
        state
    }

    #[test]
    fn lot3_gas_energy_sensor_preserves_all_start_and_runtime_attributes() {
        let mut state = lot3_energy_state();
        let decision =
            run_with_telemetry_daily(&base_snapshot(), &mut state, "2026-01-15", "12:00:00", true);
        let energy = sensor(&decision, SENSOR_KWH_TODAY);

        assert_eq!(
            decision
                .sensors
                .iter()
                .filter(|sensor| sensor.entity_id == SENSOR_KWH_TODAY)
                .count(),
            1
        );
        assert_eq!(energy.value, "12.5");
        assert_eq!(
            energy.attributes.get("allumages").and_then(Value::as_u64),
            Some(7)
        );
        assert_eq!(
            energy
                .attributes
                .get("burner_starts")
                .and_then(Value::as_u64),
            Some(7),
            "legacy merged attribute must remain available from the single owner"
        );
        assert_eq!(
            energy
                .attributes
                .get("heures_bruleur_total")
                .and_then(Value::as_str),
            Some("1.00")
        );
        assert_eq!(
            energy
                .attributes
                .get("heures_bruleur_chauffage")
                .and_then(Value::as_str),
            Some("0.67")
        );
        assert_eq!(
            energy
                .attributes
                .get("heures_bruleur_ecs")
                .and_then(Value::as_str),
            Some("0.33")
        );
    }

    #[test]
    fn lot3_energy_attributes_survive_an_invalid_live_feed_with_telemetry_daily() {
        let mut state = lot3_energy_state();
        let mut snapshot = base_snapshot();
        snapshot.burner = SensorReading::Unknown;

        let decision =
            run_with_telemetry_daily(&snapshot, &mut state, "2026-01-15", "12:00:00", true);
        let energy = sensor(&decision, SENSOR_KWH_TODAY);

        assert_eq!(energy.value, UNKNOWN);
        assert_eq!(
            energy
                .attributes
                .get("burner_starts")
                .and_then(Value::as_u64),
            Some(7)
        );
        assert_eq!(
            energy
                .attributes
                .get("heures_bruleur_total")
                .and_then(Value::as_str),
            Some("1.00")
        );
        assert!(!energy.attributes.contains_key("allumages"));
    }

    #[test]
    fn lot3_energy_alias_requires_the_telemetry_daily_contribution() {
        let mut state = lot3_energy_state();
        let decision = run_with_telemetry_daily(
            &base_snapshot(),
            &mut state,
            "2026-01-15",
            "12:00:00",
            false,
        );
        let energy = sensor(&decision, SENSOR_KWH_TODAY);

        assert_eq!(
            energy.attributes.get("allumages").and_then(Value::as_u64),
            Some(7)
        );
        assert!(!energy.attributes.contains_key("burner_starts"));
    }

    #[test]
    fn invalid_timestamp_degrades_without_side_effects() {
        let snapshot = base_snapshot();
        let mut state = EngineState::default();
        let decision = evaluate(
            &snapshot,
            &mut state,
            i64::MAX,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );
        assert_eq!(decision.ratio, None);
        assert_eq!(decision.dju, None);
        assert!(decision.commands.is_empty());
        assert!(decision.alerts.is_empty());
        assert_eq!(decision.sensors.len(), CANONICAL_SENSOR_IDS.len());
        assert!(decision
            .sensors
            .iter()
            .all(|sensor| sensor.value == UNKNOWN));
        assert_eq!(state.last_dju, None);
        assert!(state.daily_energy.is_empty());
        assert!(state.temp_samples.is_empty());
    }

    #[test]
    fn evaluate_publishes_the_canonical_sensor_set() {
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 0.0);
        let snapshot = base_snapshot();
        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(None),
            Some(19.0),
            Some(17.0),
        );
        for entity_id in CANONICAL_SENSOR_IDS {
            assert!(
                decision.sensors.iter().any(|s| s.entity_id == entity_id),
                "missing canonical sensor {entity_id}"
            );
        }
        assert_eq!(decision.sensors.len(), CANONICAL_SENSOR_IDS.len());
        assert_eq!(decision.dju, Some(12.0));
        assert_eq!(decision.ratio, Some(0.0));
    }

    // ---- Lot 2 mutation triage (gas.rs) ----

    fn find_sensor<'a>(sensors: &'a [SensorValue], entity_id: &str) -> &'a SensorValue {
        match sensors.iter().find(|s| s.entity_id == entity_id) {
            Some(sensor) => sensor,
            None => panic!("missing sensor {entity_id}"),
        }
    }

    fn insert_register(state: &mut EngineState, date: &str, estimated_kwh: f64) {
        let mut register = DailyEnergy::empty(date, 0);
        register.estimated_kwh = estimated_kwh;
        state.daily_energy.insert(date.to_owned(), register);
    }

    fn day_facts_fixture() -> DayFacts {
        DayFacts {
            now_local: local("2026-01-15", "12:00:00"),
            today_str: "2026-01-15".to_owned(),
            fraction: 0.4,
            mean24h: None,
            mean_sample_count: 0,
            dju: None,
            ref_kwh: None,
            target_kwh: None,
            energy_valid: true,
            has_telemetry_daily: false,
            register: None,
            today_kwh: None,
            day_start_ms: None,
            ratio: None,
            prorated_target: None,
            prorated_ref: None,
            target_delta: None,
            saving_today: None,
            saving_today_pct: None,
            dhw_h: None,
            cold_start_guard: false,
        }
    }

    fn has_evening_alert(decision: &GasDecision) -> bool {
        decision
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_evening_overconsumption")
    }

    fn has_absence_alert(decision: &GasDecision) -> bool {
        decision
            .alerts
            .iter()
            .any(|alert| alert.key == "gas_absence_overconsumption")
    }

    #[test]
    fn lot2_window_sample_count_boundaries() {
        // Hard literals: 24 h = 86_400_000 ms. A sample exactly at the window
        // start is excluded from the count, one exactly at now is included.
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        state.record_temp_sample(TempSample::new("outside", now_ms - 86_400_000, 7.0));
        state.record_temp_sample(TempSample::new("outside", now_ms - 43_200_000, 8.0));
        let snapshot = base_snapshot(); // valid outside 5.0 records a sample at now
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        let mean = sensor(&decision, SENSOR_OUTSIDE_MEAN_24H);
        assert_eq!(
            mean.attributes.get("window_hours").and_then(Value::as_u64),
            Some(24)
        );
        assert_eq!(
            mean.attributes.get("samples").and_then(Value::as_u64),
            Some(2)
        );
    }

    #[test]
    fn lot2_ratio_delta_and_saving_values_are_pinned() {
        // DJU 12 (mean 6 °C), 12:00 -> fraction 0.4, target 86.4, reference 102.0.
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 34.66);
        let snapshot = base_snapshot();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, Some(12.0));
        assert_eq!(decision.ratio, Some(100.3));
        assert_eq!(sensor_value(&decision, SENSOR_RATIO), "100.3");
        assert_eq!(sensor_value(&decision, SENSOR_TARGET_DELTA), "0.1");
        assert_eq!(sensor_value(&decision, SENSOR_SAVING_TODAY), "6.1");
        assert_eq!(sensor_value(&decision, SENSOR_SAVING_TODAY_PCT), "15.0");
    }

    #[test]
    fn lot2_energy_and_compatibility_sensor_values_are_pinned() {
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0); // DJU 12
        seed_register(&mut state, "2026-01-15", 8.0);
        {
            let register = state
                .daily_energy
                .get_mut("2026-01-15")
                .expect("today register");
            register.estimated_heat_kwh = 6.0;
            register.estimated_dhw_kwh = 2.0;
        }
        insert_register(&mut state, "2026-01-14", 50.0);
        insert_register(&mut state, "2026-01-13", 40.0);
        insert_register(&mut state, "2026-01-12", 30.0);
        insert_register(&mut state, "2026-01-10", 100.0);
        let mut official = DailyEnergy::empty("2026-01-11", 0);
        official.estimated_kwh = 50.0;
        official.gazpar_kwh = Some(60.0);
        state.daily_energy.insert("2026-01-11".to_owned(), official);

        let mut snapshot = base_snapshot();
        snapshot.gaz_converter_factor = valid(10.0);
        snapshot.gaz_kwh_mois = valid(150.0);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");

        assert_eq!(sensor_value(&decision, SENSOR_KWH_HEAT), "6.00");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_DHW), "2.00");
        assert_eq!(sensor_value(&decision, SENSOR_SHARE_DHW), "25.0");
        assert_eq!(sensor_value(&decision, SENSOR_INTENSITY), "0.67");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_PER_DJ_HEAT), "0.50");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_PER_DJ_TOTAL), "0.67");
        assert_eq!(sensor_value(&decision, SENSOR_M3_TODAY), "0.80");
        assert_eq!(sensor_value(&decision, SENSOR_COST_TODAY), "0.81");
        assert_eq!(sensor_value(&decision, SENSOR_COST_DHW), "0.20");
        assert_eq!(sensor_value(&decision, SENSOR_COST_HEATING), "0.61");
        assert_eq!(sensor_value(&decision, SENSOR_SHARE_HEATING), "75.0");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_YESTERDAY), "50.0");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_BEFORE_YESTERDAY), "40.0");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_J3), "30.0");
        assert_eq!(sensor_value(&decision, SENSOR_COST_YESTERDAY), "5.07");
        // year actual = 8 + 50 + 40 + 30 + 100 + 60 (gazpar wins) = 288 kWh.
        assert_eq!(sensor_value(&decision, SENSOR_COST_YEAR), "29.17");
        assert_eq!(sensor_value(&decision, SENSOR_PROJECTION_MONTH), "304.4");
        assert_eq!(sensor_value(&decision, SENSOR_PROJECTION_COST), "30.84");
        let yesterday = sensor(&decision, SENSOR_KWH_YESTERDAY);
        assert_eq!(
            yesterday.attributes.get("date").and_then(Value::as_str),
            Some("2026-01-14")
        );
        assert_eq!(
            yesterday.attributes.get("source").and_then(Value::as_str),
            Some("exact_paris_date_register")
        );
    }

    #[test]
    fn lot2_negative_persisted_dju_never_publishes_ratio_or_intensity() {
        // Defensive contract: EngineState is a serde-persisted external
        // boundary. A corrupted negative last_dju must not open the ratio
        // guard (12 + 6.20 * -1.93 rounds to exactly +0.0) nor publish a
        // finite intensity (division by a negative DJU).
        let mut state = EngineState::default();
        state.last_dju = Some(-1.93);
        seed_register(&mut state, "2026-01-15", 8.0);
        {
            let register = state
                .daily_energy
                .get_mut("2026-01-15")
                .expect("today register");
            register.estimated_heat_kwh = 6.0;
            register.estimated_dhw_kwh = 2.0;
        }
        let mut snapshot = base_snapshot();
        snapshot.outside_temperature = SensorReading::Unavailable;
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, Some(-1.93));
        assert_eq!(decision.ratio, None);
        assert_eq!(sensor_value(&decision, SENSOR_RATIO), "unknown");
        assert_eq!(sensor_value(&decision, SENSOR_INTENSITY), "unknown");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_PER_DJ_HEAT), "unknown");
        assert_eq!(sensor_value(&decision, SENSOR_KWH_PER_DJ_TOTAL), "unknown");
    }

    #[test]
    fn lot2_non_positive_reference_never_publishes_saving_pct_or_status() {
        // 15 + 7.25 * -2.07 rounds to exactly -0.0: the saving-percent guard
        // must stay closed and the status must remain unknown.
        let mut state = EngineState::default();
        state.last_dju = Some(-2.07);
        seed_register(&mut state, "2026-01-15", 10.0);
        let mut snapshot = base_snapshot();
        snapshot.outside_temperature = SensorReading::Unavailable;
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(decision.dju, Some(-2.07));
        assert_eq!(decision.ratio, None);
        assert_eq!(sensor_value(&decision, SENSOR_SAVING_TODAY_PCT), "unknown");
        assert_eq!(sensor_value(&decision, SENSOR_SAVING_STATUS), "unknown");
    }

    #[test]
    fn lot2_evening_alert_ratio_and_dhw_thresholds_are_strict() {
        let now_ms = paris_ms("2026-01-15", "22:15:00");
        let snapshot = base_snapshot();
        // Ratio exactly 130.0 % must not fire (strict >), 130.1 % must.
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0); // DJU 12 -> target 86.4
        seed_register(&mut state, "2026-01-15", 109.42776); // ratio exactly 130.0
        let decision = run(&snapshot, &mut state, "2026-01-15", "22:15:00");
        assert_eq!(decision.ratio, Some(130.0));
        assert!(!has_evening_alert(&decision), "ratio 130.0 must not fire");

        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 109.5); // ratio 130.1
        let decision = run(&snapshot, &mut state, "2026-01-15", "22:15:00");
        assert_eq!(decision.ratio, Some(130.1));
        assert!(has_evening_alert(&decision), "ratio 130.1 must fire");

        // DHW exactly 1.4 h must not fire, 1.41 h must (ratio kept at 0).
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 0.0);
        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(Some(1.4)),
            Some(19.0),
            Some(17.0),
        );
        assert!(!has_evening_alert(&decision), "dhw 1.4 h must not fire");

        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 0.0);
        let decision = evaluate(
            &snapshot,
            &mut state,
            now_ms,
            &telemetry_with(Some(1.41)),
            Some(19.0),
            Some(17.0),
        );
        assert!(has_evening_alert(&decision), "dhw 1.41 h must fire");
    }

    #[test]
    fn lot2_absence_alert_guards_and_crossing_arithmetic() {
        // since == 0 must not count as empty long enough (strict since > 0).
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "00:00:00"),
            Some(paris_ms("2026-01-15", "03:00:00")),
        ));
        state.last_evaluation_ms = Some(paris_ms("2026-01-15", "17:55:00"));
        let mut snapshot = base_snapshot();
        snapshot.zone_home = valid(0);
        snapshot.house_empty_since_ms = valid(0);
        let decision = run(&snapshot, &mut state, "2026-01-15", "18:05:00");
        assert!(!has_absence_alert(&decision), "since == 0 must not fire");
        assert_eq!(state.last_gas_absence_alert_ms, None);

        // previous_kwh = kwh - energy = 22.0 > 20 -> no crossing; a division
        // mutant would give 11.5 <= 20 and fire.
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "10:00:00"),
            Some(paris_ms("2026-01-15", "10:15:00")),
        ));
        state.last_evaluation_ms = Some(paris_ms("2026-01-15", "09:00:00"));
        let mut forced = base_snapshot();
        forced.absence_forced = valid(true);
        let decision = run(&forced, &mut state, "2026-01-15", "11:00:00");
        assert!(
            !has_absence_alert(&decision),
            "previous 22.0 kWh must not cross"
        );

        // an alert timestamp equal to now suppresses re-firing (now <= last).
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 24.1);
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "00:00:00"),
            Some(paris_ms("2026-01-15", "03:00:00")),
        ));
        state.last_gas_absence_alert_ms = Some(paris_ms("2026-01-15", "11:00:00"));
        let decision = run(&forced, &mut state, "2026-01-15", "11:00:00");
        assert!(
            !has_absence_alert(&decision),
            "now == last alert must suppress"
        );
    }

    #[test]
    fn lot2_crossed_local_hm_branch_boundaries() {
        let d = "2026-01-15";
        // now exactly at the threshold still counts as crossed.
        assert!(crossed_local_hm(
            Some(paris_ms(d, "17:00:00")),
            paris_ms(d, "18:00:00"),
            18,
            0
        ));
        // previous day -> crossed (downtime spanning the moment counts).
        assert!(crossed_local_hm(
            Some(paris_ms("2026-01-14", "23:00:00")),
            paris_ms(d, "12:00:00"),
            11,
            0
        ));
        // same day, previous already past the threshold -> not crossed again.
        assert!(!crossed_local_hm(
            Some(paris_ms(d, "19:00:00")),
            paris_ms(d, "20:00:00"),
            18,
            0
        ));
        // previous exactly at the threshold -> not crossed.
        assert!(!crossed_local_hm(
            Some(paris_ms(d, "18:00:00")),
            paris_ms(d, "19:00:00"),
            18,
            0
        ));
        // first evaluation after a restart -> no crossing.
        assert!(!crossed_local_hm(None, paris_ms(d, "19:00:00"), 18, 0));
        // now before the threshold -> no crossing.
        assert!(!crossed_local_hm(
            Some(paris_ms(d, "17:00:00")),
            paris_ms(d, "17:59:00"),
            18,
            0
        ));
        // clock skew: previous evaluation in the future -> no crossing.
        assert!(!crossed_local_hm(
            Some(paris_ms("2026-01-16", "09:00:00")),
            paris_ms(d, "19:00:00"),
            18,
            0
        ));
        // unparseable timestamps -> no crossing, no panic.
        assert!(!crossed_local_hm(
            Some(i64::MAX),
            paris_ms(d, "19:00:00"),
            18,
            0
        ));
        assert!(!crossed_local_hm(
            Some(paris_ms(d, "17:00:00")),
            i64::MAX,
            18,
            0
        ));
    }

    #[test]
    fn lot2_has_today_history_condition_boundaries() {
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let day_start_ms = paris_ms("2026-01-15", "00:00:00");
        let today = "2026-01-15";

        // zero_history_date backs the register.
        let mut state = EngineState::default();
        state.zero_history_date = Some(today.to_owned());
        assert!(has_today_history(
            &state,
            None,
            today,
            Some(day_start_ms),
            now_ms
        ));

        // a burner interval overlapping the day start backs it; a DHW
        // interval does not.
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-14", "23:00:00"),
            Some(paris_ms("2026-01-15", "01:00:00")),
        ));
        assert!(has_today_history(
            &state,
            None,
            today,
            Some(day_start_ms),
            now_ms
        ));
        let mut state = EngineState::default();
        state.binary_intervals.push(dhw_interval(
            paris_ms("2026-01-14", "23:00:00"),
            Some(paris_ms("2026-01-15", "01:00:00")),
        ));
        assert!(!has_today_history(
            &state,
            None,
            today,
            Some(day_start_ms),
            now_ms
        ));

        // interval started after now -> no history.
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "13:00:00"),
            Some(paris_ms("2026-01-15", "14:00:00")),
        ));
        assert!(!has_today_history(
            &state,
            None,
            today,
            Some(day_start_ms),
            now_ms
        ));

        // interval ended before, or exactly at, the day start -> no history.
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-14", "22:00:00"),
            Some(paris_ms("2026-01-14", "23:00:00")),
        ));
        assert!(!has_today_history(
            &state,
            None,
            today,
            Some(day_start_ms),
            now_ms
        ));
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-14", "23:00:00"),
            Some(day_start_ms),
        ));
        assert!(!has_today_history(
            &state,
            None,
            today,
            Some(day_start_ms),
            now_ms
        ));

        // open interval started exactly at now -> history (end defaults to now).
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(now_ms, None));
        assert!(has_today_history(
            &state,
            None,
            today,
            Some(day_start_ms),
            now_ms
        ));

        // each register condition alone backs the zero register.
        let state = EngineState::default();
        let mut day = DailyEnergy::empty(today, 0);
        day.total_burner_s = 5.0;
        assert!(has_today_history(
            &state,
            Some(&day),
            today,
            Some(day_start_ms),
            now_ms
        ));
        let mut day = DailyEnergy::empty(today, 0);
        day.burner_starts = 1;
        assert!(has_today_history(
            &state,
            Some(&day),
            today,
            Some(day_start_ms),
            now_ms
        ));
        let mut day = DailyEnergy::empty(today, 0);
        day.estimated_kwh = 5.0;
        assert!(has_today_history(
            &state,
            Some(&day),
            today,
            Some(day_start_ms),
            now_ms
        ));
        let day = DailyEnergy::empty(today, now_ms - 1_000);
        assert!(has_today_history(
            &state,
            Some(&day),
            today,
            Some(day_start_ms),
            now_ms
        ));

        // boundaries reject: all-zero register, future or current updated_at.
        let day = DailyEnergy::empty(today, 0);
        assert!(!has_today_history(
            &state,
            Some(&day),
            today,
            Some(day_start_ms),
            now_ms
        ));
        let day = DailyEnergy::empty(today, now_ms + 1_000);
        assert!(!has_today_history(
            &state,
            Some(&day),
            today,
            Some(day_start_ms),
            now_ms
        ));
        let day = DailyEnergy::empty(today, now_ms);
        assert!(!has_today_history(
            &state,
            Some(&day),
            today,
            Some(day_start_ms),
            now_ms
        ));
    }

    #[test]
    fn lot2_cross_midnight_observation_window_boundaries() {
        // Hard literals: the observation window is 5 min = 300_000 ms.
        let day_start_ms = paris_ms("2026-01-15", "00:00:00");
        let today = "2026-01-15";
        let yesterday = "2026-01-14";

        // previous evaluation exactly 5 min before midnight -> marked.
        let mut state = EngineState::default();
        insert_register(&mut state, yesterday, 1.0);
        state.last_evaluation_ms = Some(day_start_ms - 300_000);
        mark_cross_midnight_history(&mut state, today, Some(yesterday), Some(day_start_ms));
        assert_eq!(state.zero_history_date.as_deref(), Some(today));

        // 5 min + 1 ms before midnight -> cold boot, not marked.
        let mut state = EngineState::default();
        insert_register(&mut state, yesterday, 1.0);
        state.last_evaluation_ms = Some(day_start_ms - 300_001);
        mark_cross_midnight_history(&mut state, today, Some(yesterday), Some(day_start_ms));
        assert_eq!(state.zero_history_date, None);

        // no previous-day register -> not marked.
        let mut state = EngineState::default();
        state.last_evaluation_ms = Some(day_start_ms - 300_000);
        mark_cross_midnight_history(&mut state, today, Some(yesterday), Some(day_start_ms));
        assert_eq!(state.zero_history_date, None);

        // missing yesterday / day_start -> no-op, no panic.
        let mut state = EngineState::default();
        state.last_evaluation_ms = Some(day_start_ms - 300_000);
        mark_cross_midnight_history(&mut state, today, None, Some(day_start_ms));
        mark_cross_midnight_history(&mut state, today, Some(yesterday), None);
        assert_eq!(state.zero_history_date, None);
    }

    #[test]
    fn lot2_energy_between_start_counting_boundaries() {
        // a start exactly at from_ms is NOT counted (strict from < started).
        let mut state = EngineState::default();
        let from_ms = paris_ms("2026-01-15", "10:00:00");
        state.binary_intervals.push(burner_interval(
            from_ms,
            Some(paris_ms("2026-01-15", "11:00:00")),
        ));
        let delta = energy_between(&state, from_ms, paris_ms("2026-01-15", "12:00:00"));
        assert_approx(delta, 8.0, 1e-9, "1 h heat, no start counted");

        // a start after now is not counted.
        let mut state = EngineState::default();
        state.binary_intervals.push(burner_interval(
            paris_ms("2026-01-15", "13:00:00"),
            Some(paris_ms("2026-01-15", "14:00:00")),
        ));
        let delta = energy_between(
            &state,
            paris_ms("2026-01-15", "09:00:00"),
            paris_ms("2026-01-15", "12:00:00"),
        );
        assert_approx(delta, 0.0, 1e-9, "no overlap, no start");

        // an open burner interval runs until now: 2 h heat + 1 start.
        let mut state = EngineState::default();
        state
            .binary_intervals
            .push(burner_interval(paris_ms("2026-01-15", "10:00:00"), None));
        let delta = energy_between(
            &state,
            paris_ms("2026-01-15", "09:00:00"),
            paris_ms("2026-01-15", "12:00:00"),
        );
        assert_approx(delta, 16.1, 1e-9, "2 h heat + 1 start");

        // DHW-only intervals contribute nothing on their own.
        let mut state = EngineState::default();
        state.binary_intervals.push(dhw_interval(
            paris_ms("2026-01-15", "10:00:00"),
            Some(paris_ms("2026-01-15", "11:00:00")),
        ));
        let delta = energy_between(
            &state,
            paris_ms("2026-01-15", "09:00:00"),
            paris_ms("2026-01-15", "12:00:00"),
        );
        assert_approx(delta, 0.0, 1e-9, "dhw-only intervals are not burner time");
    }

    #[test]
    fn lot2_outside_sample_recording_and_filtering() {
        // the evaluate pass records the current valid outside sample...
        let mut state = EngineState::default();
        let snapshot = base_snapshot();
        let _ = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(state.temp_samples.len(), 1);
        assert_eq!(state.temp_samples[0].temp_c, 5.0);

        // ...and a later pass integrates it even when the live feed drops.
        let mut dropout = base_snapshot();
        dropout.outside_temperature = SensorReading::Unavailable;
        let decision = run(&dropout, &mut state, "2026-01-15", "12:05:00");
        assert_eq!(decision.dju, Some(13.0));
        assert_eq!(
            sensor(&decision, SENSOR_DJU)
                .attributes
                .get("source")
                .and_then(Value::as_str),
            Some("mean_24h")
        );

        // invalid or non-finite readings never enter the feed.
        let mut state = EngineState::default();
        let mut blind = base_snapshot();
        blind.outside_temperature = SensorReading::Unavailable;
        let _ = run(&blind, &mut state, "2026-01-15", "12:00:00");
        assert!(state.temp_samples.is_empty());
        let mut nan = base_snapshot();
        nan.outside_temperature = valid(f64::NAN);
        let _ = run(&nan, &mut state, "2026-01-15", "12:05:00");
        assert!(state.temp_samples.is_empty());

        // outside_samples keeps only finite samples of the outside key.
        let mut state = EngineState::default();
        state.record_temp_sample(TempSample::new("outside", 1_000, 3.0));
        state.record_temp_sample(TempSample::new("other", 2_000, 5.0));
        state.record_temp_sample(TempSample::new("outside", 3_000, f64::NAN));
        assert_eq!(outside_samples(&state), vec![(1_000, 3.0)]);
    }

    #[test]
    fn lot2_diurnal_fraction_seconds_and_clamp_boundaries() {
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "12:00:30")),
            0.400425,
            1e-9,
            "seconds term",
        );
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "02:30:00")),
            0.052,
            1e-9,
            "early morning interpolation",
        );
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "01:00:00")),
            0.05,
            1e-9,
            "floor clamp",
        );
        assert_approx(
            diurnal_fraction(&local("2026-01-15", "22:15:00")),
            0.97425,
            1e-9,
            "evening point",
        );
    }

    #[test]
    fn lot2_format_opt_and_product_guard_boundaries() {
        assert_eq!(format_opt(Some(1.5), 1), "1.5");
        assert_eq!(format_opt(Some(f64::NAN), 1), "n/a");
        assert_eq!(format_opt(Some(f64::INFINITY), 2), "n/a");
        assert_eq!(format_opt(None, 1), "n/a");

        assert_eq!(product(Some(2.0), Some(3.0)), Some(6.0));
        assert_eq!(product(Some(f64::NAN), Some(3.0)), None);
        assert_eq!(product(Some(2.0), Some(f64::INFINITY)), None);
        assert_eq!(product(None, Some(3.0)), None);
        assert_eq!(product(Some(2.0), None), None);
    }

    #[test]
    fn lot2_legacy_monthly_saving_requires_positive_day() {
        assert_eq!(legacy_monthly_saving_kwh(Some(60.0), Some(135.0), 0), None);
        assert_eq!(legacy_monthly_saving_kwh(None, Some(135.0), 2), None);
        assert_eq!(legacy_monthly_saving_kwh(Some(60.0), None, 2), None);
        assert_eq!(
            legacy_monthly_saving_kwh(Some(60.0), Some(135.0), 2),
            Some(-15.0)
        );
    }

    #[test]
    fn lot2_setpoint_gaps_reject_non_finite_pairs() {
        let mut snapshot = base_snapshot();
        snapshot.bedroom_temperature = valid(f64::NAN);
        snapshot.salon_temperature = valid(20.0);
        let gaps = setpoint_gaps(&snapshot, Some(19.0), Some(17.0));
        assert_eq!(gaps.chambre, None);
        assert_eq!(gaps.salon, Some(1.0));
        assert_eq!(gaps.mean, Some(1.0));

        snapshot.bedroom_temperature = valid(18.0);
        snapshot.salon_temperature = valid(f64::NAN);
        let gaps = setpoint_gaps(&snapshot, Some(19.0), Some(17.0));
        assert_eq!(gaps.chambre, Some(1.0));
        assert_eq!(gaps.salon, None);
        assert_eq!(gaps.mean, Some(1.0));

        // a non-finite target also rejects the pair.
        snapshot.salon_temperature = valid(20.0);
        let gaps = setpoint_gaps(&snapshot, Some(f64::NAN), Some(17.0));
        assert_eq!(gaps.salon, None);
        assert_eq!(gaps.chambre, Some(1.0));
    }

    #[test]
    fn lot2_effective_converter_factor_chain_and_boundaries() {
        let mut snapshot = base_snapshot();
        let state = EngineState::default();
        let gazpar = GazparStatus::default();

        snapshot.gaz_converter_factor = valid(10.0);
        assert_eq!(
            effective_converter_factor(&snapshot, &state, &gazpar),
            Some(10.0)
        );
        // the 8.0 kWh/m3 floor is strict on every source.
        snapshot.gaz_converter_factor = valid(8.0);
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        snapshot.gaz_converter_factor = valid(7.0);
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        snapshot.gaz_converter_factor = valid(f64::INFINITY);
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        snapshot.gaz_converter_factor = valid(f64::NAN);
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);

        // gazpar source.
        snapshot.gaz_converter_factor = SensorReading::Unknown;
        let gazpar = GazparStatus {
            latest_converter_factor: Some(10.9),
            ..GazparStatus::default()
        };
        assert_eq!(
            effective_converter_factor(&snapshot, &state, &gazpar),
            Some(10.9)
        );
        let gazpar = GazparStatus {
            latest_converter_factor: Some(8.0),
            ..GazparStatus::default()
        };
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        let gazpar = GazparStatus {
            latest_converter_factor: Some(7.0),
            ..GazparStatus::default()
        };
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        let gazpar = GazparStatus {
            latest_converter_factor: Some(f64::INFINITY),
            ..GazparStatus::default()
        };
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);

        // persisted state source.
        let gazpar = GazparStatus::default();
        let mut state = EngineState::default();
        state.last_gas_converter_factor = Some(10.7);
        assert_eq!(
            effective_converter_factor(&snapshot, &state, &gazpar),
            Some(10.7)
        );
        state.last_gas_converter_factor = Some(8.0);
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        state.last_gas_converter_factor = Some(7.0);
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        state.last_gas_converter_factor = Some(f64::INFINITY);
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
        state.last_gas_converter_factor = None;
        assert_eq!(effective_converter_factor(&snapshot, &state, &gazpar), None);
    }

    #[test]
    fn lot2_condensing_ratio_scale_boundaries() {
        let mut snapshot = base_snapshot();
        snapshot.burner = valid(true);
        snapshot.dhw_charging = valid(false);
        snapshot.supply_temperature = valid(60.0);
        assert_eq!(condensing_ratio(&snapshot, true), Some(92.0));
        snapshot.supply_temperature = valid(54.0);
        assert_eq!(condensing_ratio(&snapshot, true), Some(98.0));
        snapshot.supply_temperature = valid(54.1);
        assert_eq!(condensing_ratio(&snapshot, true), Some(92.0));
        snapshot.supply_temperature = valid(60.1);
        assert_eq!(condensing_ratio(&snapshot, true), Some(88.0));
        // boiler probe fallback when the supply probe is unavailable.
        snapshot.supply_temperature = SensorReading::Unknown;
        snapshot.boiler_temperature = valid(55.0);
        assert_eq!(condensing_ratio(&snapshot, true), Some(92.0));
        snapshot.burner = valid(false);
        assert_eq!(condensing_ratio(&snapshot, true), Some(100.0));
        snapshot.burner = valid(true);
        snapshot.dhw_charging = valid(true);
        assert_eq!(condensing_ratio(&snapshot, true), Some(85.0));
        snapshot.burner = SensorReading::Unavailable;
        assert_eq!(condensing_ratio(&snapshot, true), None);
        // legacy 45/50/55 scale in raw shadow mode.
        snapshot.burner = valid(true);
        snapshot.dhw_charging = valid(false);
        snapshot.supply_temperature = valid(50.0);
        assert_eq!(condensing_ratio(&snapshot, false), Some(94.0));
    }

    #[test]
    fn lot2_month_sensors_values_and_guards() {
        let facts = day_facts_fixture();
        let sensors = month_sensors(&facts, Some(25.0), Some(135.0), Some(0.1013));
        assert_eq!(find_sensor(&sensors, SENSOR_SAVING_MONTH).value, "25.0");
        assert_eq!(find_sensor(&sensors, SENSOR_SAVING_MONTH_EUR).value, "2.53");
        assert_eq!(find_sensor(&sensors, SENSOR_MONTH_AVG).value, "9.0");

        let sensors = month_sensors(&facts, None, None, None);
        assert_eq!(find_sensor(&sensors, SENSOR_SAVING_MONTH).value, "unknown");
        assert_eq!(
            find_sensor(&sensors, SENSOR_SAVING_MONTH_EUR).value,
            "unknown"
        );
        assert_eq!(find_sensor(&sensors, SENSOR_MONTH_AVG).value, "unknown");
    }

    #[test]
    fn lot2_gazpar_reconciliation_attributes_and_alignment() {
        // full attribute set on the delta sensor + m3 sensor + J-1 alignment.
        let mut state = EngineState::default();
        insert_register(&mut state, "2026-01-14", 55.0);
        let mut snapshot = base_snapshot();
        snapshot.gaz_converter_factor = valid(10.95);
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "2026-01-14".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: Some(10.95),
        }]);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_GAZPAR_M3), "4.50");
        let delta = sensor(&decision, SENSOR_GAZPAR_DELTA);
        assert_eq!(delta.value, "5.0");
        assert_eq!(
            delta
                .attributes
                .get("date_officielle")
                .and_then(Value::as_str),
            Some("2026-01-14")
        );
        assert_eq!(
            delta
                .attributes
                .get("statut_reconciliation")
                .and_then(Value::as_str),
            Some("J-1")
        );
        assert_eq!(
            delta.attributes.get("kwh_gazpar").and_then(Value::as_str),
            Some("50.0")
        );
        assert_eq!(
            delta
                .attributes
                .get("kwh_telemetrie")
                .and_then(Value::as_str),
            Some("55.0")
        );
        assert_eq!(
            delta
                .attributes
                .get("ecart_pourcentage")
                .and_then(Value::as_str),
            Some("10.0 %")
        );
        assert_eq!(
            sensor_value(&decision, SENSOR_GAZPAR_ALIGNMENT),
            "J-1 (Hier)"
        );

        // zero telemetry kWh: no ecart_pourcentage attribute (strict > 0).
        let mut state = EngineState::default();
        insert_register(&mut state, "2026-01-14", 0.0);
        let mut snapshot = base_snapshot();
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "2026-01-14".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: None,
        }]);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        let delta = sensor(&decision, SENSOR_GAZPAR_DELTA);
        assert_eq!(delta.value, "-50.0");
        assert_eq!(
            delta
                .attributes
                .get("kwh_telemetrie")
                .and_then(Value::as_str),
            Some("0.0")
        );
        assert!(!delta.attributes.contains_key("ecart_pourcentage"));

        // the gazpar converter factor feeds m3 today when HA has no value.
        let mut state = EngineState::default();
        seed_register(&mut state, "2026-01-15", 8.0);
        let mut snapshot = base_snapshot();
        snapshot.gaz_converter_factor = SensorReading::Unavailable;
        snapshot.gazpar_daily = valid(vec![GazparDay {
            paris_date: "2026-01-14".to_owned(),
            energy_kwh: 50.0,
            volume_m3: 4.5,
            converter_factor: Some(10.9),
        }]);
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_M3_TODAY), "0.73");

        // J-2 / J-3 alignment labels.
        for (date, expected) in [
            ("2026-01-13", "J-2 (Avant-hier)"),
            ("2026-01-12", "J-3 (Délai GRDF normal)"),
        ] {
            let mut state = EngineState::default();
            let mut snapshot = base_snapshot();
            snapshot.gazpar_daily = valid(vec![GazparDay {
                paris_date: date.to_owned(),
                energy_kwh: 50.0,
                volume_m3: 4.5,
                converter_factor: None,
            }]);
            let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
            assert_eq!(sensor_value(&decision, SENSOR_GAZPAR_ALIGNMENT), expected);
        }
    }

    #[test]
    fn lot2_share_guards_stay_closed_for_non_positive_totals() {
        // Defensive contract on persisted registers: a non-positive heat+dhw
        // total must not publish a share (both guards are strict > 0).
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 8.0);
        {
            let register = state
                .daily_energy
                .get_mut("2026-01-15")
                .expect("today register");
            register.estimated_heat_kwh = 1.0;
            register.estimated_dhw_kwh = -2.0;
        }
        let snapshot = base_snapshot();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_SHARE_DHW), "unknown");
        assert_eq!(sensor_value(&decision, SENSOR_SHARE_HEATING), "unknown");
    }

    #[test]
    fn lot2_share_guards_use_the_sum_not_the_product() {
        // heat + dhw > 0 while heat * dhw < 0: both share guards must see the
        // sum. A `+` -> `*` mutant in either guard would close it and publish
        // `unknown` instead of the computed shares.
        let now_ms = paris_ms("2026-01-15", "12:00:00");
        let mut state = EngineState::default();
        seed_constant_outside(&mut state, now_ms, 6.0);
        seed_register(&mut state, "2026-01-15", 8.0);
        {
            let register = state
                .daily_energy
                .get_mut("2026-01-15")
                .expect("today register");
            register.estimated_heat_kwh = 6.0;
            register.estimated_dhw_kwh = -2.0;
        }
        let snapshot = base_snapshot();
        let decision = run(&snapshot, &mut state, "2026-01-15", "12:00:00");
        assert_eq!(sensor_value(&decision, SENSOR_SHARE_DHW), "-50.0");
        assert_eq!(sensor_value(&decision, SENSOR_SHARE_HEATING), "150.0");
    }
}
