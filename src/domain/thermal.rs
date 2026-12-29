//! Self-learned 4x4 thermal model, solar gain model, preheat tracking and
//! inertia decisions (Lot 1: shadow observation; Lot 3: unified pure helper
//! shared with `heating.rs` Full-mode actuation).
//!
//! Ported from Smart-Heating-Control (`learning.py`, `sun.py`, `preheat.py`)
//! to a pure, deterministic, zero-I/O domain module. All state is recursive /
//! online: [`ThermalFit`] stores only normal-equation sums, never a window
//! replay buffer, so the persisted `EngineState` stays small.
//!
//! # Model
//!
//! ```text
//! dT/dt = (h - c * T_out) * q - k * (T - T_out) + s * S
//! dq/dt = (u - q) / tau        (tau when u >= q, tau_off when u < q)
//! ```
//!
//! # Invariants
//!
//! * **Forgetting is per valid window, never per calendar time.** `FORGET`
//!   is applied only inside [`ThermalFit::add`] when a valid window is
//!   ingested; a 10-day vacation or a disturbed stretch forgets nothing.
//! * **Disturbed windows are dropped, never integrated.** Aeration, DHW
//!   charging, unknown `u`, invalid readings, TRV partial modulation, valve
//!   lock, daytime weather outage (when a weather entity is configured) and
//!   observation gaps `> MAX_GAP_MINUTES` all drop the in-progress window and
//!   re-anchor `q` to the current command.
//! * **Candidate ranking never uses Huber weights.** `select_err` /
//!   `select_w` accumulate the unweighted capped absolute residual so a bad
//!   `tau` cannot mask its transition errors by down-weighting them.
//! * **Lot 1 is shadow-only.** This module emits sensors and shadow
//!   decisions; it never emits commands and never mutates heating/TRV
//!   regulation state.

use serde::{Deserialize, Serialize};

use super::aeration::AerationDecision;
use super::heating::HeatingDecision;
use super::model::{DomainConfig, EngineState, WorldSnapshot};
use super::types::{
    AbsenceTier, Alert, Command, RoomId, SensorValue, Severity, ThermalControlMode, ValveLockState,
};
use chrono::{Datelike, Timelike};

// ---------------------------------------------------------------------------
// Constants (locked by docs/domain-rules.md section 8)
// ---------------------------------------------------------------------------

/// Length of one learning window, minutes.
pub const WINDOW_MINUTES: f64 = 30.0;
/// Maximum observation gap integrated across, minutes.
pub const MAX_GAP_MINUTES: f64 = 20.0;
/// Half-life of the per-window forgetting factor, days.
pub const HALF_LIFE_DAYS: f64 = 14.0;
/// Decayed window counts required before a room model is `learned`.
pub const LEARNED_WINDOWS: f64 = 8.0;
/// Window mean `q` at or above which the window counts as a heat window.
pub const HEAT_WINDOW_Q: f64 = 0.5;
/// Window mean `q` at or below which the window counts as an idle window.
pub const IDLE_WINDOW_Q: f64 = 0.2;
/// Prior heating rate, °C/h (ridge prior on `h`).
pub const DEFAULT_RATE_C_PER_H: f64 = 1.0;
/// Huber residual limit, °C/h.
pub const ROBUST_LIMIT: f64 = 2.5;
/// Windows required before Huber down-weighting activates.
pub const ROBUST_MIN_WINDOWS: u64 = 10;
/// Cap on the absolute residual used for candidate ranking, °C/h.
pub const SELECT_ERR_CAP_C_PER_H: f64 = 1.0;
/// Ridge factor added to the normal-equation diagonal at solve time.
pub const RIDGE: f64 = 0.01;
/// Ridge prior mean for `[h, c, k, s]`.
pub const PRIOR: [f64; 4] = [DEFAULT_RATE_C_PER_H, 0.0, 0.0, 0.0];
/// Minimum outdoor-temperature spread required to keep the `c` parameter.
pub const CURVE_MIN_SPREAD_C: f64 = 1.0;
/// Outdoor temperatures at which `h - c * T_out` must stay positive.
pub const CURVE_CHECK: [f64; 2] = [-20.0, 20.0];
/// Minimum accumulated `sum(w * S^2)` required to keep the `s` parameter.
pub const SUN_MIN: f64 = 1.0;
/// Minimum t-statistic required to keep the `s` parameter.
pub const SUN_T_MIN: f64 = 5.0;
/// Minimum adaptive preheat, minutes.
pub const PREHEAT_MIN_MINUTES: u32 = 30;
/// Maximum adaptive preheat, minutes.
pub const PREHEAT_MAX_MINUTES: u32 = 360;
/// Safety margin added to the raw simulated preheat, minutes.
pub const PREHEAT_SAFETY_MARGIN_MIN: u32 = 15;
/// Fixed preheat fallback while no room model is learned, minutes.
pub const FIXED_PREHEAT_MINUTES: u32 = 180;
/// Maximum stored preheat results per room tracker.
pub const PREHEAT_HISTORY_LIMIT: usize = 20;
/// Maximum simulation horizon, minutes.
pub const MAX_SIM_MINUTES: u32 = 24 * 60;
/// Horizon cap for the stop (u = 0) inertia simulation, minutes.
pub const INERTIA_STOP_HORIZON_MAX_MIN: f64 = 60.0;
/// Horizon cap for the start (u = 1) inertia simulation, minutes.
pub const INERTIA_START_HORIZON_MAX_MIN: f64 = 90.0;
/// Lot 3 reduced minimum heat time before an inertia stop, milliseconds
/// (vs the standard 15 min `MINIMUM_HEAT_MS` in `heating.rs`).
pub const INERTIA_MIN_HEAT_MS: i64 = 10 * 60 * 1_000;
/// Lot 3 reduced daytime off cooldown before a start, milliseconds
/// (vs the standard 45 min `DAY_OFF_COOLDOWN_MS` in `heating.rs`).
pub const INERTIA_DAY_OFF_COOLDOWN_MS: i64 = 20 * 60 * 1_000;
/// Lot 3 reduced nighttime off cooldown before a start, milliseconds
/// (vs the standard 25 min `NIGHT_OFF_COOLDOWN_MS` in `heating.rs`).
pub const INERTIA_NIGHT_OFF_COOLDOWN_MS: i64 = 15 * 60 * 1_000;
/// Lot 3 hard anti-short-cycle brake: maximum commanded heating-mode
/// starts per sliding hour (`heating_mode_starts_last_hour`, never the
/// raw burner cycling count). Protects the ViCare write quota.
pub const INERTIA_MAX_MODE_STARTS_PER_HOUR: usize = 2;
/// Frost threshold mirrored from `heating.rs` (8.0 °C): inertia never
/// overrides frost protection.
pub const FROST_THRESHOLD_C: f64 = 8.0;
/// Temperature reversal that ends an `extreme_ahead` simulation, °C.
pub const TURN_MARGIN_C: f64 = 0.05;
/// Hysteresis band half-width mirrored from `heating.rs` (0.4 °C).
pub const HYSTERESIS_C: f64 = 0.4;
/// TRV target at or above which the valve is considered calling for heat.
pub const TRV_CALLING_TARGET_C: f64 = 24.0;
/// Measured-temperature margin below the TRV target that means full heat.
pub const TRV_FULL_HEAT_MARGIN_C: f64 = 0.5;

/// Maximum observation gap integrated across by the no-effect watch, ms.
const MAX_GAP_MS: i64 = 20 * 60_000;
/// Room deficit below the target that starts the no-effect watch, °C.
const NO_EFFECT_BELOW_C: f64 = 0.5;
/// Room deficit below the target that keeps a watch alive (hysteresis), °C.
const NO_EFFECT_CLEAR_C: f64 = 0.3;
/// Minimum simulated rise making a no-effect alert meaningful, °C.
const NO_EFFECT_MIN_RISE_C: f64 = 0.3;
/// Minimum share of the simulated rise the room must actually gain.
const NO_EFFECT_SHARE: f64 = 1.0 / 3.0;
/// Anti-spam cooldown between two no-effect alerts, ms (24 h).
const NO_EFFECT_ALERT_COOLDOWN_MS: i64 = 24 * 60 * 60 * 1_000;

/// Single-time-constant candidates (tau = tau_off), minutes.
pub const TAU_GRID: [f64; 14] = [
    0.0, 10.0, 20.0, 30.0, 45.0, 60.0, 90.0, 120.0, 180.0, 240.0, 300.0, 360.0, 480.0, 720.0,
];
/// Asymmetric (tau, tau_off) candidates, minutes.
pub const TAU_PAIRS: [(f64, f64); 8] = [
    (10.0, 30.0),
    (10.0, 60.0),
    (15.0, 45.0),
    (20.0, 60.0),
    (30.0, 90.0),
    (60.0, 180.0),
    (120.0, 360.0),
    (180.0, 540.0),
];

/// Total number of `tau` candidates per room (14 grid + 8 pairs).
pub const TAU_CANDIDATE_COUNT: usize = TAU_GRID.len() + TAU_PAIRS.len();

/// Per-valid-window forgetting factor: `0.5^(1 / windows_per_half_life)`.
///
/// Not a `const` because `powf` is not const-stable; computed on demand.
pub fn forget_factor() -> f64 {
    let windows_per_half_life = HALF_LIFE_DAYS * 24.0 * 60.0 / WINDOW_MINUTES;
    0.5_f64.powf(1.0 / windows_per_half_life)
}

// ---------------------------------------------------------------------------
// Solar model (ported from SHC sun.py)
// ---------------------------------------------------------------------------

/// Cloud-cover fraction implied by a HA weather condition string.
pub fn condition_cover(condition: &str) -> Option<f64> {
    match condition.trim().to_ascii_lowercase().as_str() {
        "sunny" | "clear-night" => Some(0.1),
        "partlycloudy" | "windy" => Some(0.5),
        "windy-variant" => Some(0.7),
        "cloudy" => Some(0.9),
        "fog" | "rainy" | "pouring" | "snowy" | "snowy-rainy" | "hail" | "lightning"
        | "lightning-rainy" | "exceptional" => Some(1.0),
        _ => None,
    }
}

/// Normalize a raw HA `cloud_coverage` reading to a `[0, 1]` fraction.
///
/// Home Assistant weather providers always report `cloud_coverage` as a
/// percentage `0..=100`: `1.0` means 1 % cloud cover (nearly clear sky),
/// not 100 % overcast. Values are therefore always divided by 100 and
/// clamped into `[0.0, 1.0]`.
pub fn cover_fraction(raw: f64) -> f64 {
    (raw / 100.0).clamp(0.0, 1.0)
}

/// Solar cloud attenuation factor: `1 - 0.75 * cover^3.4`.
pub fn cloud_factor(cover: f64) -> f64 {
    1.0 - 0.75 * cover.clamp(0.0, 1.0).powf(3.4)
}

/// Solar gain signal `S` in `[0.0, 1.0]`.
///
/// Returns `Some(0.0)` at night (`elevation_deg <= 0.0`) regardless of cloud
/// cover, `None` when the elevation is non-finite or no cover information is
/// available during the day.
pub fn sun_signal(
    elevation_deg: f64,
    cloud_coverage: Option<f64>,
    condition: Option<&str>,
) -> Option<f64> {
    if !elevation_deg.is_finite() {
        return None;
    }
    if elevation_deg <= 0.0 {
        return Some(0.0);
    }
    let cover = cloud_coverage
        .filter(|value| value.is_finite())
        .map(cover_fraction)
        .or_else(|| condition.and_then(condition_cover))?;
    Some(elevation_deg.to_radians().sin().max(0.0) * cloud_factor(cover))
}

/// NOAA solar elevation, degrees, for an absolute timestamp and location.
///
/// Standard NOAA equation-of-time + declination formulas (fractional-year
/// approximation, 365-day year). Returns `NaN` for unrepresentable
/// timestamps; callers treat non-finite output as "elevation unknown".
pub fn noaa_elevation_deg(ts_ms: i64, lat_deg: f64, lon_deg: f64) -> f64 {
    let Some(dt) = chrono::DateTime::from_timestamp_millis(ts_ms) else {
        return f64::NAN;
    };
    let day_of_year = dt.ordinal() as f64;
    let hour_utc =
        dt.hour() as f64 + f64::from(dt.minute()) / 60.0 + f64::from(dt.second()) / 3600.0;
    let gamma = 2.0 * std::f64::consts::PI / 365.0 * (day_of_year - 1.0 + (hour_utc - 12.0) / 24.0);
    let eq_time = 229.18
        * (0.000075 + 0.001868 * gamma.cos()
            - 0.032077 * gamma.sin()
            - 0.014615 * (2.0 * gamma).cos()
            - 0.040849 * (2.0 * gamma).sin());
    let decl = 0.006918 - 0.399912 * gamma.cos() + 0.070257 * gamma.sin()
        - 0.006758 * (2.0 * gamma).cos()
        + 0.000907 * (2.0 * gamma).sin()
        - 0.002697 * (3.0 * gamma).cos()
        + 0.00148 * (3.0 * gamma).sin();
    // True solar time in minutes, UTC-based (longitude positive east).
    let time_offset = eq_time + 4.0 * lon_deg;
    let true_solar_minutes = (hour_utc * 60.0 + time_offset).rem_euclid(1440.0);
    let hour_angle = (true_solar_minutes / 4.0 - 180.0).to_radians();
    let lat = lat_deg.to_radians();
    let cos_zenith = lat.sin() * decl.sin() + lat.cos() * decl.cos() * hour_angle.cos();
    let zenith = cos_zenith.clamp(-1.0, 1.0).acos();
    90.0 - zenith.to_degrees()
}

/// Solar signal and weather-disturbance flag for one evaluation.
///
/// * Weather entity not configured: `S = 0.0`, never disturbed (the `a44`
///   sum stays below [`SUN_MIN`] so `s` is dropped and stays `0.0`).
/// * Configured + elevation unknown: disturbed (day vs night unknowable).
/// * Configured + night (`elevation <= 0`): `S = 0.0`, not disturbed.
/// * Configured + day + weather invalid/unavailable: disturbed (a weather
///   outage in full sun must not inject a free solar gain into the fit).
fn solar_signal(snapshot: &WorldSnapshot, config: &DomainConfig) -> (f64, bool) {
    if !config.weather_entity_configured {
        return (0.0, false);
    }
    let Some(elevation) = snapshot.sun_elevation_deg.finite() else {
        return (0.0, true);
    };
    if elevation <= 0.0 {
        return (0.0, false);
    }
    let cover = snapshot.weather_cloud_coverage.finite();
    let condition = snapshot.weather_condition.valid().map(String::as_str);
    if cover.is_none() && condition.is_none() {
        return (0.0, true);
    }
    match sun_signal(elevation, cover, condition) {
        Some(signal) => (signal, false),
        None => (0.0, true),
    }
}

// ---------------------------------------------------------------------------
// Heater output inertia
// ---------------------------------------------------------------------------

/// Advance the heater output fraction `q` over `minutes` with command `u`.
///
/// Uses `tau` when `u >= q` (output rising) and `tau_off` when `u < q`
/// (output decaying). Returns `(q_end, q_average_over_interval)`. When the
/// selected time constant is `<= 0.0` the output follows the command
/// instantly and `(u, u)` is returned — never a division by zero.
pub fn q_after(q: f64, u: f64, minutes: f64, tau: f64, tau_off: f64) -> (f64, f64) {
    if minutes.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
        || !q.is_finite()
        || !u.is_finite()
    {
        return (q, q);
    }
    let selected = if u >= q { tau } else { tau_off };
    if selected.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return (u, u);
    }
    let decay = (-minutes / selected).exp();
    let q_end = u + (q - u) * decay;
    let q_avg = u + (q - u) * (selected / minutes) * (1.0 - decay);
    (q_end, q_avg)
}

// ---------------------------------------------------------------------------
// ThermalFit: one (tau, tau_off) candidate, purely recursive
// ---------------------------------------------------------------------------

/// One `(tau, tau_off)` candidate's recursive weighted-least-squares state.
///
/// Stores only normal-equation sums — no window replay buffer. All sums are
/// decayed by [`forget_factor`] inside [`ThermalFit::add`], i.e. only when a
/// valid window is ingested, never on calendar time.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ThermalFit {
    /// Candidate time constant for rising output, minutes.
    pub tau_min: f64,
    /// Candidate time constant for decaying output, minutes.
    pub tau_off_min: f64,
    // Normal-equation sums (symmetric 4x4 matrix, upper triangle).
    pub a11: f64,
    pub a12: f64,
    pub a13: f64,
    pub a14: f64,
    pub a22: f64,
    pub a23: f64,
    pub a24: f64,
    pub a33: f64,
    pub a34: f64,
    pub a44: f64,
    pub b1: f64,
    pub b2: f64,
    pub b3: f64,
    pub b4: f64,
    /// Decayed sum of Huber-weighted absolute residuals, °C/h.
    pub error: f64,
    /// Decayed sum of Huber weights.
    pub weight: f64,
    /// Decayed count of "usual" windows (Huber weight exactly 1.0).
    pub usual: f64,
    /// Decayed unweighted capped absolute residual sum (candidate ranking).
    pub select_err: f64,
    /// Decayed count of ranked windows.
    pub select_w: f64,
    /// Total valid windows ingested (not decayed).
    pub windows: u64,
    /// Current heater output fraction estimate.
    pub q: f64,
    /// Accumulated `∫q dt` over the in-progress window, min.
    pub q_area: f64,
    /// Accumulated `∫T_out*q dt` over the in-progress window, °C·min.
    pub q_out_area: f64,
}

impl Default for ThermalFit {
    fn default() -> Self {
        Self {
            tau_min: 0.0,
            tau_off_min: 0.0,
            a11: 0.0,
            a12: 0.0,
            a13: 0.0,
            a14: 0.0,
            a22: 0.0,
            a23: 0.0,
            a24: 0.0,
            a33: 0.0,
            a34: 0.0,
            a44: 0.0,
            b1: 0.0,
            b2: 0.0,
            b3: 0.0,
            b4: 0.0,
            error: 0.0,
            weight: 0.0,
            usual: 0.0,
            select_err: 0.0,
            select_w: 0.0,
            windows: 0,
            q: 0.0,
            q_area: 0.0,
            q_out_area: 0.0,
        }
    }
}

impl ThermalFit {
    fn new(tau_min: f64, tau_off_min: f64) -> Self {
        Self {
            tau_min,
            tau_off_min,
            ..Self::default()
        }
    }

    /// Integrate the output state over one clean interval (ZOH command `u`).
    fn integrate_q(&mut self, u: f64, minutes: f64, outdoor_c: f64) {
        let (q_end, q_avg) = q_after(self.q, u, minutes, self.tau_min, self.tau_off_min);
        self.q_area += q_avg * minutes;
        self.q_out_area += outdoor_c * q_avg * minutes;
        self.q = q_end;
    }

    /// Re-anchor the output state after a discontinuity (gap, disturbance,
    /// clock step). The interrupted window is dropped, never integrated
    /// across the blind stretch.
    fn reanchor_q(&mut self, u: f64) {
        self.q = u;
        self.q_area = 0.0;
        self.q_out_area = 0.0;
    }

    /// Ingest one valid window. Applies [`forget_factor`] to every decayed
    /// sum first — this is the only place forgetting happens.
    fn add(&mut self, features: [f64; 4], y: f64, huber_weight: f64, residual: f64) {
        let f = forget_factor();
        self.a11 *= f;
        self.a12 *= f;
        self.a13 *= f;
        self.a14 *= f;
        self.a22 *= f;
        self.a23 *= f;
        self.a24 *= f;
        self.a33 *= f;
        self.a34 *= f;
        self.a44 *= f;
        self.b1 *= f;
        self.b2 *= f;
        self.b3 *= f;
        self.b4 *= f;
        self.error *= f;
        self.weight *= f;
        self.usual *= f;
        self.select_err *= f;
        self.select_w *= f;

        let w = huber_weight;
        let x = features;
        self.a11 += w * x[0] * x[0];
        self.a12 += w * x[0] * x[1];
        self.a13 += w * x[0] * x[2];
        self.a14 += w * x[0] * x[3];
        self.a22 += w * x[1] * x[1];
        self.a23 += w * x[1] * x[2];
        self.a24 += w * x[1] * x[3];
        self.a33 += w * x[2] * x[2];
        self.a34 += w * x[2] * x[3];
        self.a44 += w * x[3] * x[3];
        self.b1 += w * x[0] * y;
        self.b2 += w * x[1] * y;
        self.b3 += w * x[2] * y;
        self.b4 += w * x[3] * y;
        self.error += w * residual.abs();
        self.weight += w;
        if w >= 1.0 {
            self.usual += 1.0;
        }
        // Candidate ranking: unweighted, capped absolute residual. Huber
        // weights must never influence the tau ranking.
        self.select_err += residual.abs().min(SELECT_ERR_CAP_C_PER_H);
        self.select_w += 1.0;
        self.windows += 1;
    }

    /// Huber weight for a residual: 1.0 within [`ROBUST_LIMIT`], otherwise
    /// `ROBUST_LIMIT / |r|`.
    fn huber_weight(residual: f64) -> f64 {
        let abs = residual.abs();
        if abs <= ROBUST_LIMIT || abs == 0.0 {
            1.0
        } else {
            ROBUST_LIMIT / abs
        }
    }

    fn matrix(&self) -> ([[f64; 4]; 4], [f64; 4]) {
        (
            [
                [self.a11, self.a12, self.a13, self.a14],
                [self.a12, self.a22, self.a23, self.a24],
                [self.a13, self.a23, self.a33, self.a34],
                [self.a14, self.a24, self.a34, self.a44],
            ],
            [self.b1, self.b2, self.b3, self.b4],
        )
    }

    /// Solve the guarded 4x4 system for `[h, c, k, s]`.
    ///
    /// Gaussian elimination with partial pivoting on the ridge-augmented
    /// normal equations. Guards, applied iteratively with re-solves:
    /// `h > 0` and all finite (otherwise `None`); drop `k` if `< 0`; drop `c`
    /// if the outdoor spread is below [`CURVE_MIN_SPREAD_C`] or
    /// `h - c*T <= 0` on [`CURVE_CHECK`]; drop `s` if `a44 < SUN_MIN`,
    /// `s <= 0`, or `s < SUN_T_MIN * sqrt(variance)`.
    fn solve(&self, outdoor_spread_c: f64) -> Option<[f64; 4]> {
        let (mut a, mut b) = self.matrix();
        for (index, item) in a.iter_mut().enumerate() {
            item[index] += RIDGE;
        }
        for index in 0..4 {
            b[index] += RIDGE * PRIOR[index];
        }
        let mut dropped = [false; 4];
        for _ in 0..4 {
            let theta = gauss_solve(&a, &b)?;
            if !theta.iter().all(|value| value.is_finite()) || theta[0] <= 0.0 {
                return None;
            }
            if !dropped[2] && theta[2] < 0.0 {
                drop_parameter(&mut a, &mut b, 2);
                dropped[2] = true;
                continue;
            }
            if !dropped[1]
                && (outdoor_spread_c < CURVE_MIN_SPREAD_C
                    || CURVE_CHECK.iter().any(|t| theta[0] - theta[1] * t <= 0.0))
            {
                drop_parameter(&mut a, &mut b, 1);
                dropped[1] = true;
                continue;
            }
            if !dropped[3] {
                if self.a44 < SUN_MIN || theta[3] <= 0.0 {
                    drop_parameter(&mut a, &mut b, 3);
                    dropped[3] = true;
                    continue;
                }
                // t-statistic on s: var(s) = sigma^2 * (A^-1)[3][3], with the
                // Huber-weighted MAE (error/weight) as the residual scale.
                let sigma = if self.weight > 0.0 {
                    self.error / self.weight
                } else {
                    0.0
                };
                let unit = [0.0, 0.0, 0.0, 1.0];
                let column = gauss_solve(&a, &unit)?;
                let variance = sigma * sigma * column[3];
                if variance > 0.0 && theta[3] < SUN_T_MIN * variance.sqrt() {
                    drop_parameter(&mut a, &mut b, 3);
                    dropped[3] = true;
                    continue;
                }
            }
            return Some(theta);
        }
        None
    }

    fn validate_finite(&self, room: &str, index: usize) -> Result<(), String> {
        let fields = [
            ("tau_min", self.tau_min),
            ("tau_off_min", self.tau_off_min),
            ("a11", self.a11),
            ("a12", self.a12),
            ("a13", self.a13),
            ("a14", self.a14),
            ("a22", self.a22),
            ("a23", self.a23),
            ("a24", self.a24),
            ("a33", self.a33),
            ("a34", self.a34),
            ("a44", self.a44),
            ("b1", self.b1),
            ("b2", self.b2),
            ("b3", self.b3),
            ("b4", self.b4),
            ("error", self.error),
            ("weight", self.weight),
            ("usual", self.usual),
            ("select_err", self.select_err),
            ("select_w", self.select_w),
            ("q", self.q),
            ("q_area", self.q_area),
            ("q_out_area", self.q_out_area),
        ];
        for (field, value) in fields {
            if !value.is_finite() {
                return Err(format!(
                    "thermal.{room}.fits[{index}].{field} must be finite"
                ));
            }
        }
        Ok(())
    }
}

/// Fix parameter `index` to zero and re-solve: identity row/column, zero rhs.
fn drop_parameter(a: &mut [[f64; 4]; 4], b: &mut [f64; 4], index: usize) {
    for item in a.iter_mut() {
        item[index] = 0.0;
    }
    for item in a[index].iter_mut() {
        *item = 0.0;
    }
    a[index][index] = 1.0;
    b[index] = 0.0;
}

/// 4x4 Gaussian elimination with partial pivoting. `None` when singular.
fn gauss_solve(a: &[[f64; 4]; 4], b: &[f64; 4]) -> Option<[f64; 4]> {
    let mut m = *a;
    let mut v = *b;
    for col in 0..4 {
        let mut pivot = col;
        for row in (col + 1)..4 {
            if m[row][col].abs() > m[pivot][col].abs() {
                pivot = row;
            }
        }
        if m[pivot][col].abs() < 1e-12 {
            return None;
        }
        if pivot != col {
            m.swap(pivot, col);
            v.swap(pivot, col);
        }
        for row in (col + 1)..4 {
            let factor = m[row][col] / m[col][col];
            let col_row = m[col];
            for (k, cell) in m[row].iter_mut().enumerate().skip(col) {
                *cell -= factor * col_row[k];
            }
            v[row] -= factor * v[col];
        }
    }
    let mut x = [0.0; 4];
    for col in (0..4).rev() {
        let mut sum = v[col];
        for k in (col + 1)..4 {
            sum -= m[col][k] * x[k];
        }
        x[col] = sum / m[col][col];
    }
    Some(x)
}

// ---------------------------------------------------------------------------
// RoomThermalLearner: one room, 22 candidates, online windows
// ---------------------------------------------------------------------------

/// One observation fed to [`RoomThermalLearner::observe`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RoomObservation {
    /// Room temperature, °C; `None` when the reading is missing/invalid.
    pub temp_c: Option<f64>,
    /// Outdoor temperature, °C; `None` when missing/invalid.
    pub outdoor_c: Option<f64>,
    /// Solar gain signal `S` in `[0.0, 1.0]` (0.0 when unconfigured/night).
    pub sun: f64,
    /// Heating command signal `u`; `None` when unknown.
    pub u: Option<f64>,
    /// External disturbance (aeration, DHW, weather outage, valve lock, TRV
    /// partial modulation, unknown signals).
    pub disturbed: bool,
}

impl RoomObservation {
    fn is_clean(&self) -> bool {
        !self.disturbed
            && self.u.is_some()
            && self.temp_c.is_some_and(f64::is_finite)
            && self.outdoor_c.is_some_and(f64::is_finite)
            && self.sun.is_finite()
    }
}

/// Last observation, persisted so a daemon restart detects blind gaps.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LastObservation {
    pub ts_ms: i64,
    pub temp_c: Option<f64>,
    pub outdoor_c: Option<f64>,
    pub sun: f64,
    pub u: Option<f64>,
    pub clean: bool,
}

/// In-progress window accumulation (areas are trapezoid integrals, min-based).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WindowAccumulator {
    /// Window start; `None` while no clean window is in progress.
    pub start_ms: Option<i64>,
    pub start_temp_c: f64,
    pub duration_min: f64,
    pub t_area: f64,
    pub t_out_area: f64,
    pub s_area: f64,
}

impl Default for WindowAccumulator {
    fn default() -> Self {
        Self {
            start_ms: None,
            start_temp_c: 0.0,
            duration_min: 0.0,
            t_area: 0.0,
            t_out_area: 0.0,
            s_area: 0.0,
        }
    }
}

/// Solved thermal model of one room, used for simulations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalModel {
    pub h: f64,
    pub c: f64,
    pub k: f64,
    pub s: f64,
    pub tau_min: f64,
    pub tau_off_min: f64,
    pub q_now: f64,
}

impl ThermalModel {
    /// One 1-minute Euler step under constant command `u`: advance the
    /// heater output with [`q_after`], then the temperature with the model
    /// equation. Returns `(t_next, q_next)`. Shared by every simulation so
    /// the model math is never duplicated.
    fn euler_step(&self, t: f64, q: f64, u: f64, t_out: f64, sun: f64) -> (f64, f64) {
        let (q_next, q_avg) = q_after(q, u, 1.0, self.tau_min, self.tau_off_min);
        let delta =
            ((self.h - self.c * t_out) * q_avg - self.k * (t - t_out) + self.s * sun) / 60.0;
        (t + delta, q_next)
    }

    /// Simulated room temperature after `minutes` of constant command `u`,
    /// starting from `current_t` with heater output `q_start`, under a
    /// constant outdoor temperature `outdoor_c` and the solar signal
    /// `sun_fn` sampled at `start_ms + minute * 60_000`. Reuses the same
    /// 1-minute Euler integration as [`ThermalModel::predict_minutes`].
    /// `None` when any input is non-finite.
    #[allow(clippy::too_many_arguments)]
    pub fn simulate_temp(
        &self,
        current_t: f64,
        outdoor_c: f64,
        q_start: f64,
        u: f64,
        minutes: f64,
        sun_fn: &dyn Fn(i64) -> f64,
        start_ms: i64,
    ) -> Option<f64> {
        if !current_t.is_finite()
            || !outdoor_c.is_finite()
            || !q_start.is_finite()
            || !u.is_finite()
            || minutes.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
        {
            return None;
        }
        let steps = (minutes.floor() as i64).min(i64::from(MAX_SIM_MINUTES));
        let mut t = current_t;
        let mut q = q_start;
        for minute in 1..=steps {
            let sun = sun_fn(start_ms + minute * 60_000);
            if !sun.is_finite() {
                return None;
            }
            let (t_next, q_next) = self.euler_step(t, q, u, outdoor_c, sun);
            t = t_next;
            q = q_next;
        }
        Some(t)
    }

    /// Minutes to reach `target_t` from `current_t` with `u = 1.0`,
    /// 1-minute Euler steps, linear interpolation on the final minute.
    /// `None` when the target is not reached within `max_minutes` or any
    /// input is non-finite.
    #[allow(clippy::too_many_arguments)]
    pub fn predict_minutes(
        &self,
        current_t: f64,
        target_t: f64,
        outdoor_fn: &dyn Fn(i64) -> f64,
        sun_fn: &dyn Fn(i64) -> f64,
        start_ms: i64,
        max_minutes: f64,
    ) -> Option<f64> {
        self.simulate_minutes(
            current_t,
            target_t,
            1.0,
            true,
            outdoor_fn,
            sun_fn,
            start_ms,
            max_minutes,
        )
    }

    /// Minutes to cool down to `comfort_floor_t` with `u = 0.0`.
    #[allow(clippy::too_many_arguments)]
    pub fn predict_cooling_minutes(
        &self,
        current_t: f64,
        comfort_floor_t: f64,
        outdoor_fn: &dyn Fn(i64) -> f64,
        sun_fn: &dyn Fn(i64) -> f64,
        start_ms: i64,
        max_minutes: f64,
    ) -> Option<f64> {
        self.simulate_minutes(
            current_t,
            comfort_floor_t,
            0.0,
            false,
            outdoor_fn,
            sun_fn,
            start_ms,
            max_minutes,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn simulate_minutes(
        &self,
        current_t: f64,
        target_t: f64,
        u: f64,
        heating: bool,
        outdoor_fn: &dyn Fn(i64) -> f64,
        sun_fn: &dyn Fn(i64) -> f64,
        start_ms: i64,
        max_minutes: f64,
    ) -> Option<f64> {
        if !current_t.is_finite()
            || !target_t.is_finite()
            || max_minutes.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
        {
            return None;
        }
        let steps = (max_minutes.floor() as i64).min(i64::from(MAX_SIM_MINUTES));
        let mut t = current_t;
        let mut q = self.q_now;
        for minute in 1..=steps {
            let ts_ms = start_ms + minute * 60_000;
            let t_out = outdoor_fn(ts_ms);
            let sun = sun_fn(ts_ms);
            if !t_out.is_finite() || !sun.is_finite() {
                return None;
            }
            let (t_next, q_next) = self.euler_step(t, q, u, t_out, sun);
            let reached = if heating {
                t_next >= target_t
            } else {
                t_next <= target_t
            };
            if reached {
                let span = t_next - t;
                let fraction = if span.abs() > 1e-12 {
                    ((target_t - t) / span).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                return Some((minute - 1) as f64 + fraction);
            }
            t = t_next;
            q = q_next;
        }
        None
    }

    /// Extreme temperature reached after switching the command to
    /// `u_if_switched`, stopping when the trajectory turns by
    /// [`TURN_MARGIN_C`]. The horizon is capped to
    /// `min(2*tau_off, INERTIA_STOP_HORIZON_MAX_MIN)` for `u = 0` and
    /// `min(2*tau, INERTIA_START_HORIZON_MAX_MIN)` for `u = 1`.
    pub fn extreme_ahead(
        &self,
        current_t: f64,
        u_if_switched: f64,
        outdoor_fn: &dyn Fn(i64) -> f64,
        sun_fn: &dyn Fn(i64) -> f64,
        start_ms: i64,
        max_minutes: f64,
    ) -> f64 {
        if !current_t.is_finite() {
            return f64::NAN;
        }
        let heating = u_if_switched >= 0.5;
        let cap = if heating {
            (2.0 * self.tau_min).min(INERTIA_START_HORIZON_MAX_MIN)
        } else {
            (2.0 * self.tau_off_min).min(INERTIA_STOP_HORIZON_MAX_MIN)
        };
        let horizon = max_minutes.min(cap).max(0.0);
        let steps = (horizon.floor() as i64).min(i64::from(MAX_SIM_MINUTES));
        let mut t = current_t;
        let mut q = self.q_now;
        let mut extreme = current_t;
        for minute in 1..=steps {
            let ts_ms = start_ms + minute * 60_000;
            let t_out = outdoor_fn(ts_ms);
            let sun = sun_fn(ts_ms);
            if !t_out.is_finite() || !sun.is_finite() {
                break;
            }
            let (t_next, q_next) = self.euler_step(t, q, u_if_switched, t_out, sun);
            if heating {
                // Expect a rise: track the minimum, stop once recovered.
                if t_next <= extreme {
                    extreme = t_next;
                } else if t_next - extreme >= TURN_MARGIN_C {
                    break;
                }
            } else {
                // Expect a fall: track the maximum, stop once turned down.
                if t_next >= extreme {
                    extreme = t_next;
                } else if extreme - t_next >= TURN_MARGIN_C {
                    break;
                }
            }
            t = t_next;
            q = q_next;
        }
        extreme
    }
}

/// Summary of one room's learned model for sensors and reports.
#[derive(Debug, Clone, PartialEq)]
pub struct RoomModelSummary {
    pub learned: bool,
    pub h: Option<f64>,
    pub c: Option<f64>,
    pub k: Option<f64>,
    pub s: Option<f64>,
    pub tau_min: Option<f64>,
    pub tau_off_min: Option<f64>,
    pub mae_c_h: Option<f64>,
    pub select_mae_c_h: Option<f64>,
    pub heat_windows: f64,
    pub idle_windows: f64,
    pub q_now: Option<f64>,
    pub outdoor_mean_c: Option<f64>,
    /// Observed outdoor spread (`max - min` over ingested windows), °C.
    pub outdoor_spread_c: f64,
    /// `q²`-weighted outdoor std-dev during heating, °C (`None` when no
    /// heating weight has been seen yet).
    pub outdoor_spread_q2_c: Option<f64>,
    /// Accumulated solar evidence `sum(w * S²)` of the selected fit.
    pub sun_seen: f64,
    pub windows_ingested: u64,
    pub model: Option<ThermalModel>,
}

/// Online 4x4 thermal learner for one room (22 `tau` candidates).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RoomThermalLearner {
    pub fits: Vec<ThermalFit>,
    /// Index of the selected candidate, `None` until one is rankable.
    pub selected: Option<usize>,
    /// Decayed heat-window count (`q_mean >= HEAT_WINDOW_Q`).
    pub heat_windows: f64,
    /// Decayed idle-window count (`q_mean <= IDLE_WINDOW_Q`).
    pub idle_windows: f64,
    /// Decayed outdoor-temperature sum over ingested windows.
    pub outdoor_sum: f64,
    /// Decayed outdoor-window count.
    pub outdoor_weight: f64,
    /// Decayed outdoor minimum, °C.
    pub outdoor_min_c: f64,
    /// Decayed outdoor maximum, °C.
    pub outdoor_max_c: f64,
    /// Total valid windows ingested (not decayed).
    pub windows_ingested: u64,
    pub last_obs: Option<LastObservation>,
    pub window: WindowAccumulator,
}

impl Default for RoomThermalLearner {
    fn default() -> Self {
        let fits = TAU_GRID
            .iter()
            .map(|tau| ThermalFit::new(*tau, *tau))
            .chain(
                TAU_PAIRS
                    .iter()
                    .map(|(tau, tau_off)| ThermalFit::new(*tau, *tau_off)),
            )
            .collect();
        Self {
            fits,
            selected: None,
            heat_windows: 0.0,
            idle_windows: 0.0,
            outdoor_sum: 0.0,
            outdoor_weight: 0.0,
            outdoor_min_c: 0.0,
            outdoor_max_c: 0.0,
            windows_ingested: 0,
            last_obs: None,
            window: WindowAccumulator::default(),
        }
    }
}

impl RoomThermalLearner {
    /// Number of `tau` candidates; always [`TAU_CANDIDATE_COUNT`].
    pub fn candidate_count(&self) -> usize {
        self.fits.len()
    }

    /// Whether the room model is learned (enough decayed heat and idle
    /// windows).
    pub fn learned(&self) -> bool {
        self.heat_windows >= LEARNED_WINDOWS && self.idle_windows >= LEARNED_WINDOWS
    }

    pub fn outdoor_mean_c(&self) -> Option<f64> {
        if self.outdoor_weight > 0.0 {
            Some(self.outdoor_sum / self.outdoor_weight)
        } else {
            None
        }
    }

    /// Observed outdoor-temperature spread (`max - min` over ingested
    /// windows), °C. Guards the `c` parameter retention
    /// ([`CURVE_MIN_SPREAD_C`]).
    pub fn outdoor_spread_c(&self) -> f64 {
        (self.outdoor_max_c - self.outdoor_min_c).max(0.0)
    }

    /// Weighted-by-`q²` std-dev of the outdoor temperature during heating,
    /// derived from the selected fit's normal equations (fit 0 when none is
    /// selected): `sqrt(a22/a11 - (a12/a11)²)`. `None` when `a11 <= 0.0`
    /// (no heating weight seen yet — NaN included) or the result is
    /// non-finite.
    pub fn outdoor_spread_q2_c(&self) -> Option<f64> {
        let fit = self.fits.get(self.selected.unwrap_or(0))?;
        if fit.a11 > 0.0 {
            let value = (fit.a22 / fit.a11 - (fit.a12 / fit.a11).powi(2))
                .max(0.0)
                .sqrt();
            value.is_finite().then_some(value)
        } else {
            None
        }
    }

    /// Accumulated `sum(w * S²)` of the selected fit (fit 0 when none is
    /// selected): the solar evidence seen so far, to compare against
    /// [`SUN_MIN`].
    pub fn sun_seen(&self) -> f64 {
        self.fits
            .get(self.selected.unwrap_or(0))
            .map(|fit| fit.a44)
            .unwrap_or(0.0)
    }

    /// Observed outdoor mean or a caller-provided fallback.
    pub fn outdoor_or(&self, fallback: f64) -> f64 {
        self.outdoor_mean_c().unwrap_or(fallback)
    }

    /// Feed one observation. Pure and deterministic.
    ///
    /// State machine: an unclean observation (disturbed, unknown `u`,
    /// invalid readings) drops the in-progress window and re-anchors every
    /// candidate's `q` to the current command. A clean observation integrates
    /// the interval from the previous clean observation when the gap is
    /// `0 < dt <= MAX_GAP_MINUTES`; any other discontinuity (first
    /// observation, blind gap, clock step backward) starts a fresh window
    /// with `q` re-anchored. A window closing at [`WINDOW_MINUTES`] is
    /// ingested into all candidates.
    pub fn observe(&mut self, now_ms: i64, obs: RoomObservation) {
        let clean = obs.is_clean();
        match self.last_obs {
            None => {
                self.start_fresh(now_ms, &obs);
            }
            Some(prev) => {
                let dt_min = (now_ms - prev.ts_ms) as f64 / 60_000.0;
                if dt_min < 0.0 {
                    // Clock step backward: reset cleanly, never mutate the
                    // normal equations across the discontinuity.
                    self.start_fresh(now_ms, &obs);
                    return;
                }
                if !clean || !prev.clean || dt_min > MAX_GAP_MINUTES {
                    // Disturbed interval or blind gap: drop the window and
                    // re-anchor q; never integrate across the stretch.
                    self.start_fresh(now_ms, &obs);
                    return;
                }
                if dt_min == 0.0 {
                    self.last_obs = Some(LastObservation {
                        ts_ms: now_ms,
                        temp_c: obs.temp_c,
                        outdoor_c: obs.outdoor_c,
                        sun: obs.sun,
                        u: obs.u,
                        clean,
                    });
                    return;
                }
                self.integrate_interval(&prev, &obs, dt_min);
                self.last_obs = Some(LastObservation {
                    ts_ms: now_ms,
                    temp_c: obs.temp_c,
                    outdoor_c: obs.outdoor_c,
                    sun: obs.sun,
                    u: obs.u,
                    clean,
                });
                if self.window.duration_min >= WINDOW_MINUTES {
                    self.close_window(now_ms, &obs);
                }
            }
        }
    }

    /// Drop any in-progress window, re-anchor `q`, and start a fresh window
    /// when the observation is clean.
    fn start_fresh(&mut self, now_ms: i64, obs: &RoomObservation) {
        let u = obs.u.unwrap_or(0.0);
        for fit in &mut self.fits {
            fit.reanchor_q(u);
        }
        self.window = WindowAccumulator::default();
        if obs.is_clean() {
            self.window.start_ms = Some(now_ms);
            self.window.start_temp_c = obs.temp_c.unwrap_or(0.0);
        }
        self.last_obs = Some(LastObservation {
            ts_ms: now_ms,
            temp_c: obs.temp_c,
            outdoor_c: obs.outdoor_c,
            sun: obs.sun,
            u: obs.u,
            clean: obs.is_clean(),
        });
    }

    /// Integrate one clean interval `[prev, obs]` into the window areas and
    /// every candidate's `q` state (ZOH command from `prev.u`).
    fn integrate_interval(&mut self, prev: &LastObservation, obs: &RoomObservation, dt_min: f64) {
        let u = prev.u.unwrap_or(0.0);
        let prev_t = prev.temp_c.unwrap_or(0.0);
        let prev_out = prev.outdoor_c.unwrap_or(0.0);
        let cur_t = obs.temp_c.unwrap_or(0.0);
        let cur_out = obs.outdoor_c.unwrap_or(0.0);
        let t_avg = 0.5 * (prev_t + cur_t);
        let out_avg = 0.5 * (prev_out + cur_out);
        let sun_avg = 0.5 * (prev.sun + obs.sun);
        for fit in &mut self.fits {
            fit.integrate_q(u, dt_min, out_avg);
        }
        self.window.duration_min += dt_min;
        self.window.t_area += t_avg * dt_min;
        self.window.t_out_area += out_avg * dt_min;
        self.window.s_area += sun_avg * dt_min;
    }

    /// Close and ingest the in-progress window, then start the next one.
    fn close_window(&mut self, now_ms: i64, obs: &RoomObservation) {
        let duration_min = self.window.duration_min;
        if duration_min <= 0.0 {
            self.window = WindowAccumulator::default();
            return;
        }
        let duration_h = duration_min / 60.0;
        let temp_now = obs.temp_c.unwrap_or(self.window.start_temp_c);
        let y = (temp_now - self.window.start_temp_c) / duration_h;
        let t_mean = self.window.t_area / duration_min;
        let t_out_mean = self.window.t_out_area / duration_min;
        let s_mean = self.window.s_area / duration_min;
        let spread = self.outdoor_spread_c();

        // Per-candidate features and ingestion. The residual is prequential:
        // computed against the fit *before* this window is added.
        for fit in &mut self.fits {
            let features = [
                fit.q_area / duration_min,
                -(fit.q_out_area / duration_min),
                -(t_mean - t_out_mean),
                s_mean,
            ];
            let theta = fit.solve(spread).unwrap_or(PRIOR);
            let residual = y - features
                .iter()
                .zip(theta.iter())
                .map(|(f, t)| f * t)
                .sum::<f64>();
            let huber = if fit.windows >= ROBUST_MIN_WINDOWS {
                ThermalFit::huber_weight(residual)
            } else {
                1.0
            };
            fit.add(features, y, huber, residual);
        }
        self.reselect();

        // Heat/idle classification uses the selected candidate's window mean
        // q (candidate 0, tau = 0, when nothing is selected yet).
        let class_index = self.selected.unwrap_or(0);
        let q_mean = self.fits[class_index].q_area / duration_min;
        let f = forget_factor();
        self.heat_windows *= f;
        self.idle_windows *= f;
        if q_mean >= HEAT_WINDOW_Q {
            self.heat_windows += 1.0;
        } else if q_mean <= IDLE_WINDOW_Q {
            self.idle_windows += 1.0;
        }

        // Outdoor statistics forget only on valid window ingestion.
        self.outdoor_sum *= f;
        self.outdoor_weight *= f;
        self.outdoor_sum += t_out_mean;
        self.outdoor_weight += 1.0;
        if self.windows_ingested == 0 {
            self.outdoor_min_c = t_out_mean;
            self.outdoor_max_c = t_out_mean;
        } else {
            let pull = 1.0 - f;
            self.outdoor_min_c += (t_out_mean - self.outdoor_min_c) * pull;
            self.outdoor_min_c = self.outdoor_min_c.min(t_out_mean);
            self.outdoor_max_c += (t_out_mean - self.outdoor_max_c) * pull;
            self.outdoor_max_c = self.outdoor_max_c.max(t_out_mean);
        }
        self.windows_ingested += 1;

        // Start the next window at this observation; q state persists.
        for fit in &mut self.fits {
            fit.q_area = 0.0;
            fit.q_out_area = 0.0;
        }
        self.window = WindowAccumulator {
            start_ms: Some(now_ms),
            start_temp_c: temp_now,
            ..WindowAccumulator::default()
        };
    }

    /// Select the candidate with the lowest unweighted capped MAE among
    /// candidates with a valid solve and the maximal window count.
    fn reselect(&mut self) {
        let max_windows = self.fits.iter().map(|fit| fit.windows).max().unwrap_or(0);
        if max_windows == 0 {
            self.selected = None;
            return;
        }
        let spread = self.outdoor_spread_c();
        let mut best: Option<(usize, f64)> = None;
        for (index, fit) in self.fits.iter().enumerate() {
            if fit.windows != max_windows || fit.select_w <= 0.0 {
                continue;
            }
            if fit.solve(spread).is_none() {
                continue;
            }
            let err = fit.select_err / fit.select_w;
            if best.is_none_or(|(_, best_err)| err < best_err) {
                best = Some((index, err));
            }
        }
        self.selected = best.map(|(index, _)| index);
    }

    /// Solved model of the selected candidate, when one exists.
    pub fn model(&self) -> Option<ThermalModel> {
        let index = self.selected?;
        let fit = &self.fits[index];
        let theta = fit.solve(self.outdoor_spread_c())?;
        Some(ThermalModel {
            h: theta[0],
            c: theta[1],
            k: theta[2],
            s: theta[3],
            tau_min: fit.tau_min,
            tau_off_min: fit.tau_off_min,
            q_now: fit.q,
        })
    }

    /// Full summary for sensors and the offline report.
    pub fn summary(&self) -> RoomModelSummary {
        let model = self.model();
        let selected = self.selected.map(|index| &self.fits[index]);
        let (h, c, k, s, tau_min, tau_off_min, mae_c_h, select_mae_c_h, q_now) = match selected {
            Some(fit) => {
                let theta = fit.solve(self.outdoor_spread_c());
                (
                    theta.map(|t| t[0]),
                    theta.map(|t| t[1]),
                    theta.map(|t| t[2]),
                    theta.map(|t| t[3]),
                    Some(fit.tau_min),
                    Some(fit.tau_off_min),
                    (fit.weight > 0.0).then(|| fit.error / fit.weight),
                    (fit.select_w > 0.0).then(|| fit.select_err / fit.select_w),
                    Some(fit.q),
                )
            }
            None => (None, None, None, None, None, None, None, None, None),
        };
        RoomModelSummary {
            learned: self.learned(),
            h,
            c,
            k,
            s,
            tau_min,
            tau_off_min,
            mae_c_h,
            select_mae_c_h,
            heat_windows: self.heat_windows,
            idle_windows: self.idle_windows,
            q_now,
            outdoor_mean_c: self.outdoor_mean_c(),
            outdoor_spread_c: self.outdoor_spread_c(),
            outdoor_spread_q2_c: self.outdoor_spread_q2_c(),
            sun_seen: self.sun_seen(),
            windows_ingested: self.windows_ingested,
            model,
        }
    }

    /// Adaptive preheat estimate: `None` when not learned or the simulation
    /// does not reach the target, else `clamp(ceil(raw) + 15, 30, 360)`.
    pub fn recommended_preheat_minutes(
        &self,
        current_t: f64,
        target_t: f64,
        outdoor_fn: &dyn Fn(i64) -> f64,
        sun_fn: &dyn Fn(i64) -> f64,
        start_ms: i64,
    ) -> Option<u32> {
        if !self.learned() {
            return None;
        }
        let model = self.model()?;
        let raw = model.predict_minutes(
            current_t,
            target_t,
            outdoor_fn,
            sun_fn,
            start_ms,
            f64::from(MAX_SIM_MINUTES),
        )?;
        Some(
            (raw.ceil() as u32)
                .saturating_add(PREHEAT_SAFETY_MARGIN_MIN)
                .clamp(PREHEAT_MIN_MINUTES, PREHEAT_MAX_MINUTES),
        )
    }

    fn validate_finite(&self, room: &str) -> Result<(), String> {
        for (index, fit) in self.fits.iter().enumerate() {
            fit.validate_finite(room, index)?;
        }
        for (field, value) in [
            ("heat_windows", self.heat_windows),
            ("idle_windows", self.idle_windows),
            ("outdoor_sum", self.outdoor_sum),
            ("outdoor_weight", self.outdoor_weight),
            ("outdoor_min_c", self.outdoor_min_c),
            ("outdoor_max_c", self.outdoor_max_c),
            ("window.start_temp_c", self.window.start_temp_c),
            ("window.duration_min", self.window.duration_min),
            ("window.t_area", self.window.t_area),
            ("window.t_out_area", self.window.t_out_area),
            ("window.s_area", self.window.s_area),
        ] {
            if !value.is_finite() {
                return Err(format!("thermal.{room}.{field} must be finite"));
            }
        }
        if let Some(last) = &self.last_obs {
            for (field, value) in [
                ("last_obs.temp_c", last.temp_c),
                ("last_obs.outdoor_c", last.outdoor_c),
                ("last_obs.u", last.u),
            ] {
                if let Some(value) = value {
                    if !value.is_finite() {
                        return Err(format!("thermal.{room}.{field} must be finite"));
                    }
                }
            }
            if !last.sun.is_finite() {
                return Err(format!("thermal.{room}.last_obs.sun must be finite"));
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Weather interpolation for simulations
// ---------------------------------------------------------------------------

/// Simulation weather closure: outdoor temperature or solar signal at an
/// absolute timestamp.
pub type WeatherFn = Box<dyn Fn(i64) -> f64>;

/// Build `(outdoor_fn, sun_fn)` closures for multi-hour simulations.
///
/// * `outdoor_fn` linearly interpolates `snapshot.hourly_forecast`
///   temperature points and falls back to `fallback_outdoor_c` (constant)
///   outside the forecast range or when no forecast exists.
/// * `sun_fn` returns `0.0` when no weather entity is configured. Otherwise
///   it interpolates the forecast cloud cover (raw HA percent, falling back
///   to the current weather reading) and combines it with the NOAA elevation
///   when `location` is configured, or with the current `sun.sun` elevation
///   frozen otherwise. Cover values stay raw percents here so `sun_signal`
///   normalizes them exactly once via [`cover_fraction`].
pub fn build_weather_fns(
    snapshot: &WorldSnapshot,
    location: Option<(f64, f64)>,
    weather_configured: bool,
    fallback_outdoor_c: f64,
) -> (WeatherFn, WeatherFn) {
    let temp_points: Vec<(i64, f64)> = snapshot
        .hourly_forecast
        .iter()
        .filter_map(|point| {
            point
                .temp_c
                .filter(|t| t.is_finite())
                .map(|t| (point.ts_ms, t))
        })
        .collect();
    let outdoor_fn = move |ts_ms: i64| interpolate(&temp_points, ts_ms, fallback_outdoor_c);

    // Raw HA percent values (0..=100); `sun_signal` applies `cover_fraction`.
    let cover_points: Vec<(i64, f64)> = snapshot
        .hourly_forecast
        .iter()
        .filter_map(|point| {
            let cover = point.cloud_coverage.filter(|c| c.is_finite()).or_else(|| {
                point
                    .condition
                    .as_deref()
                    .and_then(condition_cover)
                    .map(|fraction| fraction * 100.0)
            })?;
            Some((point.ts_ms, cover))
        })
        .collect();
    let current_cover = snapshot.weather_cloud_coverage.finite().or_else(|| {
        snapshot
            .weather_condition
            .valid()
            .and_then(|condition| condition_cover(condition))
            .map(|fraction| fraction * 100.0)
    });
    let current_elevation = snapshot.sun_elevation_deg.finite();
    let sun_fn = move |ts_ms: i64| {
        if !weather_configured {
            return 0.0;
        }
        let cover = if cover_points.is_empty() {
            current_cover
        } else {
            Some(interpolate(
                &cover_points,
                ts_ms,
                current_cover.unwrap_or(100.0),
            ))
        };
        let elevation = match location {
            Some((lat, lon)) => noaa_elevation_deg(ts_ms, lat, lon),
            None => current_elevation.unwrap_or(0.0),
        };
        match cover {
            Some(cover) => sun_signal(elevation, Some(cover), None).unwrap_or(0.0),
            None => sun_signal(elevation, None, None).unwrap_or(0.0),
        }
    };
    (Box::new(outdoor_fn), Box::new(sun_fn))
}

/// Piecewise-linear interpolation over sorted `(ts_ms, value)` points,
/// clamped to the nearest point outside the range, `fallback` when empty.
fn interpolate(points: &[(i64, f64)], ts_ms: i64, fallback: f64) -> f64 {
    let Some(&(first_ts, first_value)) = points.first() else {
        return fallback;
    };
    if ts_ms <= first_ts {
        return first_value;
    }
    let Some(&(last_ts, last_value)) = points.last() else {
        return fallback;
    };
    if ts_ms >= last_ts {
        return last_value;
    }
    for window in points.windows(2) {
        let (t0, v0) = window[0];
        let (t1, v1) = window[1];
        if ts_ms >= t0 && ts_ms <= t1 {
            if t1 == t0 {
                return v0;
            }
            let ratio = (ts_ms - t0) as f64 / (t1 - t0) as f64;
            return v0 + (v1 - v0) * ratio;
        }
    }
    fallback
}

// ---------------------------------------------------------------------------
// Preheat tracking (ported from SHC preheat.py)
// ---------------------------------------------------------------------------

/// Which room's adaptive preheat drives the boiler start.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TriggerRoom {
    Salon,
    Chambre,
    #[default]
    Both,
}

impl TriggerRoom {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Salon => "salon",
            Self::Chambre => "chambre",
            Self::Both => "both",
        }
    }
}

/// One recorded preheat episode.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PreheatResult {
    pub return_at_ms: i64,
    pub started_at_ms: i64,
    pub target_c: f64,
    pub reached_at_ms: Option<i64>,
    /// `(reached_at_ms - return_at_ms) / 60_000`: negative = early,
    /// positive = late, `None` = never reached.
    pub offset_min: Option<f64>,
    pub trigger_room: TriggerRoom,
}

/// An in-progress preheat episode.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActivePreheat {
    pub return_at_ms: i64,
    pub started_at_ms: i64,
    pub target_c: f64,
    pub trigger_room: TriggerRoom,
    pub reached_at_ms: Option<i64>,
}

/// Preheat tracker for one room.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RoomPreheatTracker {
    pub active: Option<ActivePreheat>,
    pub late: bool,
    pub results: Vec<PreheatResult>,
}

impl RoomPreheatTracker {
    /// Whether a recorded result counts toward this room's statistics: a
    /// chambre-triggered start must not poison the salon stats with false
    /// `early` results (the salon heats first, without a TRV), and
    /// symmetrically for the chambre.
    fn counts_for(result: &PreheatResult, room: TriggerRoom) -> bool {
        match room {
            TriggerRoom::Salon => result.trigger_room != TriggerRoom::Chambre,
            TriggerRoom::Chambre => result.trigger_room != TriggerRoom::Salon,
            TriggerRoom::Both => true,
        }
    }

    fn counted_results(&self, room: TriggerRoom) -> Vec<&PreheatResult> {
        self.results
            .iter()
            .filter(|result| Self::counts_for(result, room))
            .collect()
    }

    /// Percentage of counted results reached at or before the return.
    pub fn hit_rate_pct(&self, room: TriggerRoom) -> Option<f64> {
        let counted = self.counted_results(room);
        if counted.is_empty() {
            return None;
        }
        let hits = counted
            .iter()
            .filter(|result| result.offset_min.is_some_and(|offset| offset <= 0.0))
            .count();
        Some(100.0 * hits as f64 / counted.len() as f64)
    }

    /// Mean offset of counted results that were reached.
    pub fn avg_offset_min(&self, room: TriggerRoom) -> Option<f64> {
        let offsets: Vec<f64> = self
            .counted_results(room)
            .iter()
            .filter_map(|result| result.offset_min)
            .collect();
        if offsets.is_empty() {
            return None;
        }
        Some(offsets.iter().sum::<f64>() / offsets.len() as f64)
    }

    /// Offset of the most recent counted result.
    pub fn last_offset_min(&self, room: TriggerRoom) -> Option<f64> {
        self.counted_results(room)
            .last()
            .and_then(|result| result.offset_min)
    }

    /// `idle | warming | early | late | reached_late`.
    pub fn status(&self, now_ms: i64) -> &'static str {
        let Some(active) = &self.active else {
            return "idle";
        };
        match active.reached_at_ms {
            Some(reached_at_ms) => {
                if reached_at_ms <= active.return_at_ms {
                    "early"
                } else {
                    "reached_late"
                }
            }
            None => {
                if now_ms > active.return_at_ms {
                    "late"
                } else {
                    "warming"
                }
            }
        }
    }

    fn update(
        &mut self,
        now_ms: i64,
        episode: Option<(i64, f64, TriggerRoom)>,
        temp_c: Option<f64>,
    ) {
        match episode {
            Some((return_at_ms, target_c, trigger_room)) => {
                let continue_same = self
                    .active
                    .as_ref()
                    .is_some_and(|active| active.return_at_ms == return_at_ms);
                if !continue_same {
                    self.active = Some(ActivePreheat {
                        return_at_ms,
                        started_at_ms: now_ms,
                        target_c,
                        trigger_room,
                        reached_at_ms: None,
                    });
                    self.late = false;
                }
                let Some(active) = self.active.as_mut() else {
                    return;
                };
                if active.reached_at_ms.is_none()
                    && temp_c.is_some_and(|temp| temp.is_finite() && temp >= active.target_c)
                {
                    active.reached_at_ms = Some(now_ms);
                    let result = PreheatResult {
                        return_at_ms: active.return_at_ms,
                        started_at_ms: active.started_at_ms,
                        target_c: active.target_c,
                        reached_at_ms: Some(now_ms),
                        offset_min: Some((now_ms - active.return_at_ms) as f64 / 60_000.0),
                        trigger_room: active.trigger_room,
                    };
                    self.push_result(result);
                }
                if now_ms > return_at_ms {
                    self.late = true;
                }
            }
            None => {
                // Episode ended. Interrupted before the return: drop without
                // recording. Past the return without reaching: record a
                // `not_reached` result (offset `None`).
                if let Some(active) = self.active.take() {
                    if active.reached_at_ms.is_none() && now_ms >= active.return_at_ms {
                        self.push_result(PreheatResult {
                            return_at_ms: active.return_at_ms,
                            started_at_ms: active.started_at_ms,
                            target_c: active.target_c,
                            reached_at_ms: None,
                            offset_min: None,
                            trigger_room: active.trigger_room,
                        });
                    }
                }
                self.late = false;
            }
        }
    }

    fn push_result(&mut self, result: PreheatResult) {
        self.results.push(result);
        if self.results.len() > PREHEAT_HISTORY_LIMIT {
            let excess = self.results.len() - PREHEAT_HISTORY_LIMIT;
            self.results.drain(0..excess);
        }
    }

    fn validate_finite(&self, room: &str) -> Result<(), String> {
        if let Some(active) = &self.active {
            if !active.target_c.is_finite() {
                return Err(format!(
                    "thermal.preheat.{room}.active.target_c must be finite"
                ));
            }
        }
        for (index, result) in self.results.iter().enumerate() {
            if !result.target_c.is_finite() {
                return Err(format!(
                    "thermal.preheat.{room}.results[{index}].target_c must be finite"
                ));
            }
            if let Some(offset) = result.offset_min {
                if !offset.is_finite() {
                    return Err(format!(
                        "thermal.preheat.{room}.results[{index}].offset_min must be finite"
                    ));
                }
            }
        }
        Ok(())
    }
}

/// Separate salon/chambre preheat trackers plus the current trigger room.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PreheatTracker {
    pub salon: RoomPreheatTracker,
    pub chambre: RoomPreheatTracker,
    pub trigger_room: TriggerRoom,
}

impl PreheatTracker {
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        now_ms: i64,
        absence_tier: Option<AbsenceTier>,
        return_expected_ms: Option<i64>,
        salon_temp_c: Option<f64>,
        salon_target_c: Option<f64>,
        chambre_temp_c: Option<f64>,
        chambre_target_c: Option<f64>,
        trigger_room: TriggerRoom,
    ) {
        self.trigger_room = trigger_room;
        let preheating = matches!(absence_tier, Some(AbsenceTier::PreheatingReturn));
        let salon_episode = match (preheating, return_expected_ms, salon_target_c) {
            (true, Some(return_at_ms), Some(target_c)) if target_c.is_finite() => {
                Some((return_at_ms, target_c, trigger_room))
            }
            _ => None,
        };
        let chambre_episode = match (preheating, return_expected_ms, chambre_target_c) {
            (true, Some(return_at_ms), Some(target_c)) if target_c.is_finite() => {
                Some((return_at_ms, target_c, trigger_room))
            }
            _ => None,
        };
        self.salon.update(now_ms, salon_episode, salon_temp_c);
        self.chambre.update(now_ms, chambre_episode, chambre_temp_c);
    }

    fn validate_finite(&self) -> Result<(), String> {
        self.salon.validate_finite("salon")?;
        self.chambre.validate_finite("chambre")?;
        Ok(())
    }
}

/// Determine which room's adaptive preheat drives the boiler start (Lot 2
/// coordinated rules): `both` when the chambre preheat is within ±1 min of
/// the salon's, `chambre` when it is longer, else `salon`. Without any
/// learned model (fixed fallback) the trigger is `both`.
fn plan_trigger_room(
    salon_preheat_ms: i64,
    salon_adaptive: bool,
    chambre_preheat_ms: Option<i64>,
) -> TriggerRoom {
    match chambre_preheat_ms {
        None if !salon_adaptive => TriggerRoom::Both,
        None => TriggerRoom::Salon,
        Some(chambre_ms) if (chambre_ms - salon_preheat_ms).abs() <= 60_000 => TriggerRoom::Both,
        Some(chambre_ms) if chambre_ms > salon_preheat_ms => TriggerRoom::Chambre,
        Some(_) => TriggerRoom::Salon,
    }
}

// ---------------------------------------------------------------------------
// Lot 2 control context shared with `heating::evaluate_with_thermal`
// ---------------------------------------------------------------------------

/// Pre-computed Lot 2 thermal context, built once per engine pass before
/// `heating::evaluate_with_thermal` runs.
///
/// In `Shadow` mode `heating` ignores every field (Lot 1 behaviour is
/// preserved exactly); the context still feeds the trackers and sensors.
pub struct ThermalContext {
    /// Three-level control mode; Lot 2 activates on `Schedule | Full`.
    pub mode: ThermalControlMode,
    /// Optional chambre early-stop wall-clock time `(hour, minute)` Paris.
    pub chambre_stop_time: Option<(u32, u32)>,
    /// Boiler preheat lead time: `max(salon, chambre)` clamped to
    /// `[30 min ; 6 h]` (fixed 3 h fallback while unlearned).
    pub boiler_preheat_before_ms: i64,
    /// Adaptative chambre preheat lead time; `None` when the chambre model
    /// is not learned or its simulation is impossible (no TRV deferral).
    pub chambre_preheat_ms: Option<i64>,
    /// Which room drives the boiler start (tracker + sensor attribute).
    pub trigger_room: TriggerRoom,
    /// Solved salon/chambre models (`None` until a candidate is selected).
    pub salon_model: Option<ThermalModel>,
    pub chambre_model: Option<ThermalModel>,
    /// Comfort (schedule) targets at `now_ms`, used for the preheat
    /// simulations and as the tracker episode targets so a deferred TRV hold
    /// cannot poison the chambre statistics with the away target.
    pub salon_target_c: Option<f64>,
    pub chambre_target_c: Option<f64>,
    /// Simulation weather closures (forecast interpolation + NOAA sun).
    pub outdoor_fn: WeatherFn,
    pub sun_fn: WeatherFn,
}

impl ThermalContext {
    /// Shadow default for backward-compatible `heating::evaluate` callers:
    /// Lot 2 behaviour is disabled and every thermal input is inert.
    pub fn shadow() -> Self {
        Self {
            mode: ThermalControlMode::Shadow,
            chambre_stop_time: None,
            boiler_preheat_before_ms: i64::from(FIXED_PREHEAT_MINUTES) * 60_000,
            chambre_preheat_ms: None,
            trigger_room: TriggerRoom::Both,
            salon_model: None,
            chambre_model: None,
            salon_target_c: None,
            chambre_target_c: None,
            outdoor_fn: Box::new(|_| 0.0),
            sun_fn: Box::new(|_| 0.0),
        }
    }
}

/// Build the Lot 2 context: simulate the adaptive preheat durations from the
/// learned models toward the comfort targets, derive the coordinated boiler
/// lead time and the trigger room, and prepare the simulation weather fns.
pub fn build_context(
    snapshot: &WorldSnapshot,
    state: &EngineState,
    now_ms: i64,
    config: &DomainConfig,
) -> ThermalContext {
    let fallback_outdoor = snapshot
        .outside_temperature
        .finite()
        .unwrap_or_else(|| state.thermal.salon.outdoor_or(0.0));
    let (outdoor_fn, sun_fn) = build_weather_fns(
        snapshot,
        config.location,
        config.weather_entity_configured,
        fallback_outdoor,
    );
    let targets = super::heating::normal_targets(snapshot, now_ms);
    let salon_adaptive_min = snapshot.salon_temperature.finite().and_then(|temp| {
        targets.salon.and_then(|target| {
            state.thermal.salon.recommended_preheat_minutes(
                temp,
                target,
                &*outdoor_fn,
                &*sun_fn,
                now_ms,
            )
        })
    });
    let chambre_adaptive_min = snapshot.bedroom_temperature.finite().and_then(|temp| {
        targets.bedroom.and_then(|target| {
            state.thermal.chambre.recommended_preheat_minutes(
                temp,
                target,
                &*outdoor_fn,
                &*sun_fn,
                now_ms,
            )
        })
    });
    let salon_preheat_ms = salon_adaptive_min
        .map(|minutes| i64::from(minutes) * 60_000)
        .unwrap_or(i64::from(FIXED_PREHEAT_MINUTES) * 60_000);
    let chambre_preheat_ms = chambre_adaptive_min.map(|minutes| i64::from(minutes) * 60_000);
    let boiler_preheat_before_ms = salon_preheat_ms.max(chambre_preheat_ms.unwrap_or(0)).clamp(
        i64::from(PREHEAT_MIN_MINUTES) * 60_000,
        i64::from(PREHEAT_MAX_MINUTES) * 60_000,
    );
    let trigger_room = plan_trigger_room(
        salon_preheat_ms,
        salon_adaptive_min.is_some(),
        chambre_preheat_ms,
    );
    ThermalContext {
        mode: config.thermal_control_mode,
        chambre_stop_time: config.chambre_stop_time,
        boiler_preheat_before_ms,
        chambre_preheat_ms,
        trigger_room,
        salon_model: state.thermal.salon.model(),
        chambre_model: state.thermal.chambre.model(),
        salon_target_c: targets.salon,
        chambre_target_c: targets.bedroom,
        outdoor_fn,
        sun_fn,
    }
}

// ---------------------------------------------------------------------------
// Persisted thermal state
// ---------------------------------------------------------------------------

/// Per-room « heating without effect » watch state (persisted).
///
/// The watch accumulates a time-weighted outdoor temperature over a
/// full-heat stretch below the target; when the stretch lasts longer than
/// `no_effect_hours` without the simulated rise materializing, a Warning
/// alert fires (24 h anti-spam cooldown, backward-clock safe).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RoomNoEffectState {
    /// Watch session start; `None` while not watching.
    pub since_ms: Option<i64>,
    /// Room temperature at the session start, °C.
    pub start_temp_c: Option<f64>,
    /// Heater output estimate at the session start.
    pub q_start: f64,
    /// Time-weighted outdoor sum over the session, °C·h.
    pub outdoor_sum: f64,
    /// Accumulated session duration, h.
    pub outdoor_weight: f64,
    /// Last observation timestamp integrated into the session.
    pub last_ts_ms: Option<i64>,
    /// Whether the session already emitted its alert.
    pub alerted: bool,
    /// Last alert timestamp (kept across sessions for the anti-spam
    /// cooldown).
    pub last_alert_ms: Option<i64>,
}

impl RoomNoEffectState {
    fn validate_finite(&self, room: &str) -> Result<(), String> {
        if let Some(start_temp_c) = self.start_temp_c {
            if !start_temp_c.is_finite() {
                return Err(format!(
                    "thermal.no_effect.{room}.start_temp_c must be finite"
                ));
            }
        }
        for (field, value) in [
            ("q_start", self.q_start),
            ("outdoor_sum", self.outdoor_sum),
            ("outdoor_weight", self.outdoor_weight),
        ] {
            if !value.is_finite() {
                return Err(format!("thermal.no_effect.{room}.{field} must be finite"));
            }
        }
        Ok(())
    }
}

/// Salon + chambre no-effect watch states.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct NoEffectState {
    pub salon: RoomNoEffectState,
    pub chambre: RoomNoEffectState,
}

/// Which room a thermal reset targets (CLI `reset-thermal` and the
/// `reset_thermal_*` UI events).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalRoom {
    Salon,
    Chambre,
}

/// Persistent thermal state stored in `EngineState` (recursive/online, no
/// window replay buffer).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ThermalState {
    pub salon: RoomThermalLearner,
    pub chambre: RoomThermalLearner,
    pub preheat: PreheatTracker,
    pub no_effect: NoEffectState,
}

impl ThermalState {
    /// Reset one room's learner, no-effect watch and preheat tracker,
    /// leaving every other state untouched. Shared by the `reset-thermal`
    /// CLI and the `reset_thermal_*` UI events so both paths behave
    /// identically.
    pub fn reset_room(&mut self, room: ThermalRoom) {
        match room {
            ThermalRoom::Salon => {
                self.salon = RoomThermalLearner::default();
                self.no_effect.salon = RoomNoEffectState::default();
                self.preheat.salon = RoomPreheatTracker::default();
            }
            ThermalRoom::Chambre => {
                self.chambre = RoomThermalLearner::default();
                self.no_effect.chambre = RoomNoEffectState::default();
                self.preheat.chambre = RoomPreheatTracker::default();
            }
        }
    }

    pub fn validate_finite(&self) -> Result<(), String> {
        self.salon.validate_finite("salon")?;
        self.chambre.validate_finite("chambre")?;
        self.preheat.validate_finite()?;
        self.no_effect.salon.validate_finite("salon")?;
        self.no_effect.chambre.validate_finite("chambre")?;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Evaluation (Lot 1: shadow only — no commands, no alerts)
// ---------------------------------------------------------------------------

/// Outcome of one thermal evaluation. Lot 1 emits sensors only.
#[derive(Debug, Default)]
pub struct ThermalDecision {
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

/// Salon heating signal `u` and disturbance flag.
fn salon_signal(snapshot: &WorldSnapshot, aeration_salon_active: bool) -> (Option<f64>, bool) {
    let heating_active = snapshot.heating_active();
    let dhw = snapshot.dhw_charging.valid().copied();
    let (Some(active), Some(dhw)) = (heating_active, dhw) else {
        return (None, true);
    };
    if dhw || aeration_salon_active {
        return (None, true);
    }
    (Some(if active { 1.0 } else { 0.0 }), false)
}

/// Chambre heating signal `u` and disturbance flag, including the TRV logic.
///
/// * Missing `heating_active`/`dhw`, DHW charging, aeration, a valve lock
///   state other than `Normal`, or an active Lot 4 weekly valve exercise
///   → disturbed.
/// * Missing TRV target or HVAC state → disturbed.
/// * `trv_temp < 24.0` or HVAC state `off` → valve closed, `u = 0.0`.
/// * TRV calling: measured temperature (bedroom sensor in `external` mode,
///   otherwise the TRV's own current temperature) below `trv_temp - 0.5`
///   → `u = 1.0` when the boiler is heating, else `0.0`; otherwise the Aqara
///   E1 is in partial proportional modulation → disturbed.
fn chambre_signal(
    snapshot: &WorldSnapshot,
    valve_lock: &ValveLockState,
    aeration_chambre_active: bool,
    trv_exercising: bool,
) -> (Option<f64>, bool) {
    let heating_active = snapshot.heating_active();
    let dhw = snapshot.dhw_charging.valid().copied();
    let (Some(active), Some(dhw)) = (heating_active, dhw) else {
        return (None, true);
    };
    if dhw
        || aeration_chambre_active
        || trv_exercising
        || !matches!(valve_lock, ValveLockState::Normal)
    {
        return (None, true);
    }
    let (Some(trv_temp), Some(trv_state)) = (
        snapshot.trv_temperature.finite(),
        snapshot.trv_hvac_state.valid(),
    ) else {
        return (None, true);
    };
    if trv_temp < TRV_CALLING_TARGET_C || trv_state == "off" {
        return (Some(0.0), false);
    }
    let measured = if snapshot.trv_sensor.valid().map(String::as_str) == Some("external") {
        snapshot.bedroom_temperature.finite()
    } else {
        snapshot.trv_current_temperature.finite()
    };
    let Some(measured) = measured else {
        return (None, true);
    };
    if measured < trv_temp - TRV_FULL_HEAT_MARGIN_C {
        (Some(if active { 1.0 } else { 0.0 }), false)
    } else {
        // Partial proportional modulation: residual heat would bias `k`.
        (None, true)
    }
}

/// Inputs for the unified Lot 3 inertia decision ([`inertia_decision`]).
///
/// Single source of truth for both the shadow publication
/// (`inertia_shadow_decision` on `sensor.hestia_preheat_estimate`) and the
/// `Full`-mode actuation in `heating.rs`: both read the exact same inputs
/// within one engine pass, so the published string can never drift from
/// the live actuation.
pub struct InertiaInput<'a> {
    /// Salon temperature, °C (`None` when missing/invalid).
    pub salon_temp_c: Option<f64>,
    /// Salon target actually used by `room_demand` this pass, °C.
    pub salon_target_c: Option<f64>,
    /// Salon demand of the previous pass (`state.salon_demand`): inside the
    /// hysteresis band the standard regulation keeps it unchanged, which is
    /// exactly where inertia anticipation acts.
    pub previous_salon_demand: bool,
    /// Whether the salon model is learned (`RoomThermalLearner::learned`).
    pub salon_learned: bool,
    /// Solved salon model (`None` until a candidate is selected).
    pub salon_model: Option<&'a ThermalModel>,
    /// Salon aeration active: standard regulation forces the demand off.
    pub aeration_salon_active: bool,
    /// Both room sensors lost: the 17 °C fallback stays authoritative.
    pub both_lost: bool,
    /// Commanded heating-mode starts in the sliding 60 min window
    /// (`EngineState::heating_mode_starts_last_hour`) — never the raw
    /// burner cycling count (`telemetry.starts_last_hour`, median 7/h).
    pub mode_starts_last_hour: usize,
    /// Dynamic simulation weather (hourly forecast + NOAA sun).
    pub outdoor_fn: &'a dyn Fn(i64) -> f64,
    pub sun_fn: &'a dyn Fn(i64) -> f64,
    pub now_ms: i64,
}

/// Unified Lot 3 inertia decision for the salon.
///
/// Returns one of `"not_learned" | "none" | "outside_band" | "stop" |
/// "start" | "inertia_blocked_short_cycle"`. Pure: no clock, I/O, or
/// state mutation. Called once per engine pass by
/// `heating::evaluate_with_thermal` (which publishes the string through
/// `HeatingDecision::inertia_decision` and, in `Full` mode only, acts on
/// it); `thermal::evaluate` republishes that exact string as
/// `inertia_shadow_decision`.
///
/// Band check (salon only): valid finite temp/target, not frost
/// (`>= 8.0 °C`), no salon aeration, not both-lost, and the temperature
/// strictly inside `[target - HYSTERESIS_C, target)` — the band where
/// `room_demand` keeps `previous_demand` unchanged.
pub fn inertia_decision(input: &InertiaInput<'_>) -> &'static str {
    // Model readiness first: without a learned, solved model no simulation
    // can run, whatever the band position.
    let Some(model) = input.salon_model.filter(|_| input.salon_learned) else {
        return "not_learned";
    };
    let (Some(temp), Some(target)) = (input.salon_temp_c, input.salon_target_c) else {
        return "none";
    };
    if !temp.is_finite() || !target.is_finite() {
        return "none";
    }
    // Band preconditions: frost, aeration, lost sensors, or any position
    // outside the hysteresis band leave the standard regulation in charge.
    let in_band = temp >= target - HYSTERESIS_C && temp < target;
    if input.both_lost || input.aeration_salon_active || temp < FROST_THRESHOLD_C || !in_band {
        return "outside_band";
    }
    if input.previous_salon_demand {
        // Salon currently calling for heat: project the overshoot after a
        // stop. Horizon capped at `min(2 * tau_off, 60 min)` — radiators
        // overshoot by at most ~0.2 °C, never project `2 * 540 = 1080 min`.
        let horizon_min = (2.0 * model.tau_off_min).min(INERTIA_STOP_HORIZON_MAX_MIN);
        let peak = model.extreme_ahead(
            temp,
            0.0,
            input.outdoor_fn,
            input.sun_fn,
            input.now_ms,
            horizon_min,
        );
        if peak.is_finite() && peak >= target {
            return "stop";
        }
    } else {
        // Salon idle: project the trough after a start, horizon capped at
        // `min(2 * tau, 90 min)`, with dynamic weather (never a frozen
        // noon sun).
        let horizon_min = (2.0 * model.tau_min).min(INERTIA_START_HORIZON_MAX_MIN);
        let trough = model.extreme_ahead(
            temp,
            1.0,
            input.outdoor_fn,
            input.sun_fn,
            input.now_ms,
            horizon_min,
        );
        if trough.is_finite() && trough <= target - HYSTERESIS_C {
            // Hard anti-short-cycle brake on commanded mode starts.
            if input.mode_starts_last_hour < INERTIA_MAX_MODE_STARTS_PER_HOUR {
                return "start";
            }
            return "inertia_blocked_short_cycle";
        }
    }
    "none"
}

/// Insert an optional float attribute only when present and finite — never
/// emit `NaN`, `inf`, or JSON `null` for optional numeric attributes.
fn with_optional_finite(sensor: SensorValue, key: &str, value: Option<f64>) -> SensorValue {
    match value {
        Some(value) if value.is_finite() => sensor.with_attribute(key, value),
        _ => sensor,
    }
}

/// Build the `sensor.hestia_{salon,chambre}_thermal_model` sensor value.
fn room_model_sensor(
    room: RoomId,
    summary: &RoomModelSummary,
    no_effect: &RoomNoEffectState,
    current_temp_c: Option<f64>,
    outdoor_c: Option<f64>,
    now_ms: i64,
) -> SensorValue {
    let entity_id = format!("sensor.hestia_{}_thermal_model", room.as_str());
    let available = current_temp_c.is_some() && outdoor_c.is_some();
    let state = if !available {
        "unavailable"
    } else if summary.learned {
        "ready"
    } else {
        "learning"
    };
    let mut sensor = SensorValue::new(entity_id, state)
        .with_attribute("heat_windows", summary.heat_windows)
        .with_attribute("idle_windows", summary.idle_windows)
        .with_attribute("windows_ingested", summary.windows_ingested);
    sensor = with_optional_finite(sensor, "h", summary.h);
    sensor = with_optional_finite(sensor, "k", summary.k);
    sensor = with_optional_finite(sensor, "c", summary.c);
    sensor = with_optional_finite(sensor, "s", summary.s);
    sensor = with_optional_finite(sensor, "tau_min", summary.tau_min);
    sensor = with_optional_finite(sensor, "tau_off_min", summary.tau_off_min);
    sensor = with_optional_finite(sensor, "mae_c_h", summary.mae_c_h);
    sensor = with_optional_finite(sensor, "select_mae_c_h", summary.select_mae_c_h);
    sensor = with_optional_finite(sensor, "q_now", summary.q_now);
    sensor = with_optional_finite(sensor, "outdoor_mean_c", summary.outdoor_mean_c);
    // Diagnostics: progression toward the `c`/`s` retention thresholds.
    sensor = with_optional_finite(sensor, "outdoor_spread_c", Some(summary.outdoor_spread_c));
    sensor = with_optional_finite(sensor, "outdoor_spread_q2_c", summary.outdoor_spread_q2_c);
    sensor = sensor.with_attribute("curve_min_spread_c", CURVE_MIN_SPREAD_C);
    sensor = with_optional_finite(sensor, "sun_seen", Some(summary.sun_seen));
    sensor = sensor.with_attribute("sun_min", SUN_MIN);
    sensor = sensor.with_attribute("no_effect_active", no_effect.since_ms.is_some());
    if let Some(since_ms) = no_effect.since_ms {
        if now_ms >= since_ms {
            sensor = sensor.with_attribute("no_effect_minutes", (now_ms - since_ms) / 60_000);
        }
    }
    // Minutes per degree at reference outdoor temperatures (shadow info).
    if let (Some(model), Some(temp)) = (summary.model, current_temp_c) {
        for (key, outdoor) in [
            ("min_per_deg_0c", 0.0),
            ("min_per_deg_5c", 5.0),
            ("min_per_deg_10c", 10.0),
        ] {
            let outdoor_fn = move |_ts: i64| outdoor;
            let sun_fn = |_ts: i64| 0.0;
            let minutes = model.predict_minutes(
                temp,
                temp + 1.0,
                &outdoor_fn,
                &sun_fn,
                now_ms,
                f64::from(MAX_SIM_MINUTES),
            );
            sensor = with_optional_finite(sensor, key, minutes);
        }
    }
    sensor
}

/// Build the `sensor.hestia_preheat_estimate` sensor value.
#[allow(clippy::too_many_arguments)]
fn preheat_sensor(
    snapshot: &WorldSnapshot,
    config: &DomainConfig,
    heating: &HeatingDecision,
    tracker: &PreheatTracker,
    salon_summary: &RoomModelSummary,
    salon_adaptive_min: Option<u32>,
    chambre_adaptive_min: Option<u32>,
    trigger_room: TriggerRoom,
    inertia_decision: &str,
    salon_optimal_stop_active: bool,
    chambre_optimal_stop_active: bool,
    outdoor_c: Option<f64>,
    now_ms: i64,
) -> SensorValue {
    let boiler_preheat_min = match (salon_adaptive_min, chambre_adaptive_min) {
        (Some(salon), Some(chambre)) => salon.max(chambre),
        (Some(salon), None) => salon,
        (None, Some(chambre)) => chambre,
        (None, None) => FIXED_PREHEAT_MINUTES,
    };
    let adaptive = salon_adaptive_min.is_some() || chambre_adaptive_min.is_some();
    let mode = if adaptive {
        config.thermal_control_mode.as_str()
    } else {
        "fixed_fallback"
    };
    let estimable = heating.salon_target.is_some() && snapshot.salon_temperature.finite().is_some();
    let state = if estimable {
        boiler_preheat_min.to_string()
    } else {
        "unknown".to_owned()
    };
    let mut sensor = SensorValue::new("sensor.hestia_preheat_estimate", state)
        .with_attribute("mode", mode)
        .with_attribute("boiler_preheat_min", boiler_preheat_min)
        .with_attribute("fixed_min", FIXED_PREHEAT_MINUTES)
        .with_attribute("safety_margin_min", PREHEAT_SAFETY_MARGIN_MIN)
        .with_attribute("tracker_state", tracker.salon.status(now_ms))
        .with_attribute("trigger_room", trigger_room.as_str())
        .with_attribute("samples_count", salon_summary.windows_ingested)
        .with_attribute("salon_optimal_stop_active", salon_optimal_stop_active)
        .with_attribute("chambre_optimal_stop_active", chambre_optimal_stop_active)
        .with_attribute("inertia_shadow_decision", inertia_decision);
    sensor = with_optional_finite(
        sensor,
        "salon_adaptive_min",
        salon_adaptive_min.map(f64::from),
    );
    sensor = with_optional_finite(
        sensor,
        "chambre_adaptive_min",
        chambre_adaptive_min.map(f64::from),
    );
    sensor = with_optional_finite(
        sensor,
        "target_c",
        heating.salon_target.filter(|t| t.is_finite()),
    );
    sensor = with_optional_finite(sensor, "outdoor_c", outdoor_c);
    sensor = with_optional_finite(
        sensor,
        "last_offset_min",
        tracker.salon.last_offset_min(TriggerRoom::Salon),
    );
    sensor = with_optional_finite(
        sensor,
        "hit_rate_pct",
        tracker.salon.hit_rate_pct(TriggerRoom::Salon),
    );
    let recent: Vec<serde_json::Value> = tracker
        .salon
        .results
        .iter()
        .rev()
        .take(5)
        .map(|result| {
            let offset = result
                .offset_min
                .map(|offset| format!("{offset:.1}"))
                .unwrap_or_else(|| "missed".to_owned());
            serde_json::Value::String(format!("{offset}:{}", result.trigger_room.as_str()))
        })
        .collect();
    sensor.with_attribute("recent_results", recent)
}

/// French label of a room for alert titles.
fn room_label_fr(room: RoomId) -> &'static str {
    match room {
        RoomId::Chambre => "Chambre",
        RoomId::Salon => "Salon",
    }
}

/// Whether a watched stretch is alert-worthy: the simulated rise is finite
/// and meaningful (`>= NO_EFFECT_MIN_RISE_C`) and the actual rise stays
/// strictly below the `NO_EFFECT_SHARE` fraction of it. Pure and directly
/// unit-tested at the exact boundaries. `actual_rise` is finite by
/// construction in [`update_no_effect`] (clean observation minus a
/// validated stored start temperature).
fn no_effect_alert_due(expected_rise: f64, actual_rise: f64) -> bool {
    expected_rise.is_finite()
        && expected_rise >= NO_EFFECT_MIN_RISE_C
        && actual_rise < expected_rise * NO_EFFECT_SHARE
}

/// Advance one room's « heating without effect » watch and return the alert
/// to emit when the watched stretch ends without the expected rise.
///
/// Watching requires an enabled `no_effect_hours`, a learned and solved
/// model, a clean full-heat observation (`u == Some(1.0)` — which already
/// excludes aeration, DHW charging, valve lock, TRV exercise, partial TRV
/// modulation and daytime weather outage), a room temperature above the
/// frost threshold, a valid target, and a room temperature below the target
/// hysteresis band (`NO_EFFECT_BELOW_C` to start, `NO_EFFECT_CLEAR_C` to
/// keep an existing watch alive). Any interruption clears the session but
/// keeps `last_alert_ms` for the anti-spam cooldown. Active even in
/// `shadow` mode: the alert routing decides where it is delivered.
#[allow(clippy::too_many_arguments)]
fn update_no_effect(
    watch: &mut RoomNoEffectState,
    learner: &RoomThermalLearner,
    obs: &RoomObservation,
    target_c: Option<f64>,
    no_effect_hours: u32,
    sun_fn: &dyn Fn(i64) -> f64,
    now_ms: i64,
    room: RoomId,
    puits_salon_context: bool,
) -> Option<Alert> {
    // --- Watching conditions ---------------------------------------------
    let model = if learner.learned() {
        learner.model()
    } else {
        None
    };
    let target = target_c.filter(|value| value.is_finite());
    let margin = if watch.since_ms.is_some() {
        NO_EFFECT_CLEAR_C
    } else {
        NO_EFFECT_BELOW_C
    };
    let below_target = match (obs.temp_c, target) {
        (Some(temp), Some(target)) => temp < target - margin,
        _ => false,
    };
    let watching = no_effect_hours > 0
        && model.is_some()
        && obs.is_clean()
        && obs.u == Some(1.0)
        && obs.temp_c.is_some_and(|temp| temp >= FROST_THRESHOLD_C)
        && below_target;
    if !watching {
        // Clear the session; keep `last_alert_ms` for the anti-spam cooldown.
        watch.since_ms = None;
        watch.start_temp_c = None;
        watch.q_start = 0.0;
        watch.outdoor_sum = 0.0;
        watch.outdoor_weight = 0.0;
        watch.last_ts_ms = None;
        watch.alerted = false;
        return None;
    }
    let model = model?;
    let room_temp = obs.temp_c?;
    let outdoor = obs.outdoor_c?;
    let target = target?;

    // --- Session (re)start on the first watch tick or after a blind gap --
    let gap = match watch.last_ts_ms {
        Some(prev) => now_ms < prev || now_ms.saturating_sub(prev) > MAX_GAP_MS,
        None => true,
    };
    if gap {
        watch.since_ms = Some(now_ms);
        watch.start_temp_c = Some(room_temp);
        watch.q_start = model.q_now;
        watch.outdoor_sum = 0.0;
        watch.outdoor_weight = 0.0;
        watch.last_ts_ms = Some(now_ms);
        watch.alerted = false;
        return None;
    }

    // --- Time-weighted outdoor accumulation -------------------------------
    // `now_ms >= prev` is guaranteed here: a backward step or a gap larger
    // than MAX_GAP_MS reset the session above and returned early. A
    // zero-length interval adds exactly 0.0, so no guard is needed.
    if let Some(prev) = watch.last_ts_ms {
        let dt_h = now_ms.saturating_sub(prev) as f64 / 3_600_000.0;
        watch.outdoor_sum += outdoor * dt_h;
        watch.outdoor_weight += dt_h;
    }
    watch.last_ts_ms = Some(now_ms);

    // --- Alert evaluation --------------------------------------------------
    if watch.alerted {
        return None;
    }
    let since_ms = watch.since_ms?;
    let start_temp_c = watch.start_temp_c?;
    let elapsed_ms = now_ms.saturating_sub(since_ms);
    if elapsed_ms < i64::from(no_effect_hours) * 3_600_000 {
        return None;
    }
    let mean_out = if watch.outdoor_weight > 0.0 {
        watch.outdoor_sum / watch.outdoor_weight
    } else {
        outdoor
    };
    let elapsed_min = elapsed_ms as f64 / 60_000.0;
    let expected_rise = model
        .simulate_temp(
            start_temp_c,
            mean_out,
            watch.q_start,
            1.0,
            elapsed_min,
            sun_fn,
            since_ms,
        )
        .map(|end_temp| end_temp - start_temp_c)
        .unwrap_or(f64::NAN);
    let actual_rise = room_temp - start_temp_c;
    if !no_effect_alert_due(expected_rise, actual_rise) {
        return None;
    }
    // 24 h anti-spam cooldown, safe against a backward clock step: a
    // negative elapsed (clock went back) or an elapsed beyond the cooldown
    // both allow a new alert.
    let cooldown_ok = watch.last_alert_ms.is_none_or(|last| {
        now_ms
            .checked_sub(last)
            .is_none_or(|elapsed| !(0..NO_EFFECT_ALERT_COOLDOWN_MS).contains(&elapsed))
    });
    if !cooldown_ok {
        return None;
    }
    watch.alerted = true;
    watch.last_alert_ms = Some(now_ms);
    // Contextual suffix (incident 29/12): while the chambre puits heat dump
    // emergency latch is engaged it diverts heat to the bedroom and can starve
    // the salon — appended factually, with no threshold or trigger change.
    // Only ever passed `true` for the salon watch.
    let puits_suffix = if puits_salon_context {
        " (délestage puits chambre actif)"
    } else {
        ""
    };
    Some(Alert::new(
        format!("thermal_no_effect_{}", room.as_str()),
        Severity::Warning,
        format!("Chauffage sans effet ({})", room_label_fr(room)),
        format!(
            "La chauffe tourne à pleine puissance depuis {:.0} min sans effet : pièce {:.1} °C (cible {:.1} °C), hausse réelle {:.2} °C contre {:.2} °C attendus (extérieur moyen {:.1} °C). Vérifier l'hydraulique (purge, circulateur, vanne).{}",
            elapsed_min, room_temp, target, actual_rise, expected_rise, mean_out, puits_suffix
        ),
    ))
}

/// Evaluate the thermal domain: observe both rooms, update the preheat
/// trackers, and publish the three shadow sensors. Lot 1 never emits
/// commands and never alters heating/TRV/curve/ecs/gas decisions; the Lot 2
/// context only feeds the trackers and sensors here (heating consumed it
/// earlier in the engine pass).
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    config: &DomainConfig,
    heating: &HeatingDecision,
    aeration: &AerationDecision,
    context: &ThermalContext,
) -> ThermalDecision {
    let (sun, weather_disturbed) = solar_signal(snapshot, config);
    let outdoor_c = snapshot.outside_temperature.finite();

    // --- Observe both rooms -------------------------------------------------
    let (salon_u, salon_disturbed) = salon_signal(snapshot, aeration.salon_active);
    let salon_obs = RoomObservation {
        temp_c: snapshot.salon_temperature.finite(),
        outdoor_c,
        sun,
        u: salon_u,
        disturbed: salon_disturbed || weather_disturbed,
    };
    state.thermal.salon.observe(now_ms, salon_obs);
    // Lot 4: while the weekly valve exercise drives the chambre TRV, the
    // heating signal is not the regulation signal — mark the observation
    // disturbed so the 5 °C / 25 °C steps never pollute the learned
    // `u_chambre` (the trv pass runs earlier in the engine pass, so the
    // phase is already up to date for this tick).
    let trv_exercising = state.trv_exercise.active();
    let (chambre_u, chambre_disturbed) = chambre_signal(
        snapshot,
        &state.valve_lock,
        aeration.chambre_active,
        trv_exercising,
    );
    let chambre_obs = RoomObservation {
        temp_c: snapshot.bedroom_temperature.finite(),
        outdoor_c,
        sun,
        u: chambre_u,
        disturbed: chambre_disturbed || weather_disturbed,
    };
    state.thermal.chambre.observe(now_ms, chambre_obs);

    // --- « Heating without effect » watch (active even in shadow) ----------
    // Independent of the TRV regulation: the salon watch is the first
    // hydraulic protection, the chambre watch the future Lot 5 base.
    // The trv pass runs earlier in the engine pass, so the puits emergency
    // latch is already up to date for this tick: when engaged it diverts heat
    // to the chambre and the salon alert says so (suffix only, no threshold
    // change). Never passed for the chambre watch.
    let puits_salon_context = state.trv_puits_emergency_active;
    let no_effect_alerts = [
        update_no_effect(
            &mut state.thermal.no_effect.salon,
            &state.thermal.salon,
            &salon_obs,
            heating.salon_target,
            config.no_effect_hours,
            &*context.sun_fn,
            now_ms,
            RoomId::Salon,
            puits_salon_context,
        ),
        update_no_effect(
            &mut state.thermal.no_effect.chambre,
            &state.thermal.chambre,
            &chambre_obs,
            heating.bedroom_target,
            config.no_effect_hours,
            &*context.sun_fn,
            now_ms,
            RoomId::Chambre,
            false,
        ),
    ];

    // --- Simulations --------------------------------------------------------
    // Reuse the engine-pass weather fns (identical inputs to a local build).
    let (outdoor_fn, sun_fn) = (&*context.outdoor_fn, &*context.sun_fn);
    let salon_temp = snapshot.salon_temperature.finite();
    let chambre_temp = snapshot.bedroom_temperature.finite();
    let salon_adaptive_min = salon_temp.and_then(|temp| {
        heating.salon_target.and_then(|target| {
            state
                .thermal
                .salon
                .recommended_preheat_minutes(temp, target, outdoor_fn, sun_fn, now_ms)
        })
    });
    let chambre_adaptive_min = chambre_temp.and_then(|temp| {
        heating.bedroom_target.and_then(|target| {
            state
                .thermal
                .chambre
                .recommended_preheat_minutes(temp, target, outdoor_fn, sun_fn, now_ms)
        })
    });
    let trigger_room = context.trigger_room;

    // --- Preheat tracking ---------------------------------------------------
    // Episode targets come from the context's comfort targets: during a
    // deferred bedroom TRV hold `heating.bedroom_target` is the away target,
    // which must not be tracked as the chambre preheat goal.
    state.thermal.preheat.update(
        now_ms,
        heating.absence_tier,
        snapshot.return_expected_ms.valid().copied(),
        salon_temp,
        context.salon_target_c,
        chambre_temp,
        context.chambre_target_c,
        trigger_room,
    );

    // --- Unified inertia decision (Lot 3) -----------------------------------
    // Computed once by `heating::evaluate_with_thermal` from the same
    // inputs (shadow publication and Full-mode actuation can never drift);
    // this pass only republishes the exact string.
    let inertia_decision = heating.inertia_decision.unwrap_or("none");

    // --- Sensors ------------------------------------------------------------
    let salon_summary = state.thermal.salon.summary();
    let chambre_summary = state.thermal.chambre.summary();
    let sensors = vec![
        room_model_sensor(
            RoomId::Salon,
            &salon_summary,
            &state.thermal.no_effect.salon,
            salon_temp,
            outdoor_c,
            now_ms,
        ),
        room_model_sensor(
            RoomId::Chambre,
            &chambre_summary,
            &state.thermal.no_effect.chambre,
            chambre_temp,
            outdoor_c,
            now_ms,
        ),
        preheat_sensor(
            snapshot,
            config,
            heating,
            &state.thermal.preheat,
            &salon_summary,
            salon_adaptive_min,
            chambre_adaptive_min,
            trigger_room,
            inertia_decision,
            state.salon_optimal_stop_active,
            state.chambre_optimal_stop_active,
            outdoor_c,
            now_ms,
        ),
    ];

    ThermalDecision {
        commands: Vec::new(),
        alerts: no_effect_alerts.into_iter().flatten().collect(),
        sensors,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::SensorReading;

    const START_MS: i64 = 1_700_000_000_000;
    const PI: f64 = std::f64::consts::PI;

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    fn clean_obs(temp_c: f64, outdoor_c: f64, sun: f64, u: f64) -> RoomObservation {
        RoomObservation {
            temp_c: Some(temp_c),
            outdoor_c: Some(outdoor_c),
            sun,
            u: Some(u),
            disturbed: false,
        }
    }

    // --- Solar model --------------------------------------------------------

    #[test]
    fn condition_cover_maps_every_ha_weather_condition() {
        for (condition, expected) in [
            ("sunny", 0.1),
            ("clear-night", 0.1),
            ("partlycloudy", 0.5),
            ("windy", 0.5),
            ("windy-variant", 0.7),
            ("cloudy", 0.9),
            ("fog", 1.0),
            ("rainy", 1.0),
            ("pouring", 1.0),
            ("snowy", 1.0),
            ("snowy-rainy", 1.0),
            ("hail", 1.0),
            ("lightning", 1.0),
            ("lightning-rainy", 1.0),
            ("exceptional", 1.0),
        ] {
            assert_eq!(condition_cover(condition), Some(expected), "{condition}");
        }
        assert_eq!(condition_cover("Sunny"), Some(0.1), "case-insensitive");
        assert_eq!(condition_cover("unknown-condition"), None);
        assert_eq!(condition_cover(""), None);
    }

    #[test]
    fn cloud_factor_is_bounded_and_monotonic() {
        assert!((cloud_factor(0.0) - 1.0).abs() < 1e-12);
        assert!((cloud_factor(1.0) - 0.25).abs() < 1e-12);
        assert!((cloud_factor(0.5) - (1.0 - 0.75 * 0.5_f64.powf(3.4))).abs() < 1e-12);
        // Out-of-range covers clamp instead of exploding.
        assert!((cloud_factor(-3.0) - 1.0).abs() < 1e-12);
        assert!((cloud_factor(42.0) - 0.25).abs() < 1e-12);
        let mut previous = 1.0_f64;
        for step in 0..=10 {
            let factor = cloud_factor(step as f64 / 10.0);
            assert!(factor <= previous, "monotonic decreasing");
            previous = factor;
        }
    }

    #[test]
    fn cover_fraction_always_divides_ha_percent_by_100() {
        // HA `cloud_coverage` is always a percentage 0..=100: 1.0 means 1 %
        // cloud cover (nearly clear sky), NOT 100 % overcast.
        assert!((cover_fraction(1.0) - 0.01).abs() < 1e-12);
        assert!((cover_fraction(50.0) - 0.50).abs() < 1e-12);
        assert!((cover_fraction(100.0) - 1.0).abs() < 1e-12);
        assert!((cover_fraction(0.0) - 0.0).abs() < 1e-12);
        assert!((cover_fraction(40.0) - 0.4).abs() < 1e-12);
        // Out-of-range values clamp instead of exploding.
        assert!((cover_fraction(-5.0) - 0.0).abs() < 1e-12);
        assert!((cover_fraction(250.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn sun_signal_handles_night_day_and_missing_cover() {
        // Night: always Some(0.0), regardless of cover information.
        assert_eq!(sun_signal(-5.0, None, None), Some(0.0));
        assert_eq!(sun_signal(0.0, Some(90.0), Some("cloudy")), Some(0.0));
        // Non-finite elevation: None.
        assert_eq!(sun_signal(f64::NAN, Some(50.0), None), None);
        assert_eq!(sun_signal(f64::INFINITY, Some(50.0), None), None);
        // Day with cover: sin(elevation) * cloud_factor(cover). Cover inputs
        // are raw HA percents.
        let signal = sun_signal(30.0, Some(50.0), None).unwrap();
        assert!((signal - 0.5 * cloud_factor(0.5)).abs() < 1e-12);
        // 1 % cloud cover is nearly clear sky, not overcast.
        let nearly_clear = sun_signal(30.0, Some(1.0), None).unwrap();
        assert!((nearly_clear - 0.5 * cloud_factor(0.01)).abs() < 1e-12);
        // Day with condition only: cover from the condition table.
        let by_condition = sun_signal(30.0, None, Some("cloudy")).unwrap();
        assert!((by_condition - 0.5 * cloud_factor(0.9)).abs() < 1e-12);
        // Day without any cover information: None.
        assert_eq!(sun_signal(30.0, None, None), None);
        assert_eq!(sun_signal(30.0, None, Some("strange")), None);
    }

    #[test]
    fn noaa_elevation_matches_known_solar_geometry() {
        // Equinox, equator, solar noon (12:00 UTC, lon 0): sun overhead.
        let equinox_noon = chrono::DateTime::parse_from_rfc3339("2026-03-20T12:00:00Z")
            .unwrap()
            .timestamp_millis();
        let elevation = noaa_elevation_deg(equinox_noon, 0.0, 0.0);
        assert!(elevation > 80.0, "equator equinox noon: {elevation}");
        // Same instant at the north pole: sun near the horizon.
        let pole = noaa_elevation_deg(equinox_noon, 89.0, 0.0);
        assert!(pole.abs() < 15.0, "pole equinox noon: {pole}");
        // Winter noon at latitude 49 (Lorraine): low sun (~17 °C max).
        let winter_noon = chrono::DateTime::parse_from_rfc3339("2026-01-15T11:00:00Z")
            .unwrap()
            .timestamp_millis();
        let winter = noaa_elevation_deg(winter_noon, 49.0, 6.0);
        assert!(
            (5.0..30.0).contains(&winter),
            "winter noon lat 49: {winter}"
        );
        // Midnight: sun below the horizon.
        let midnight = chrono::DateTime::parse_from_rfc3339("2026-01-15T00:00:00Z")
            .unwrap()
            .timestamp_millis();
        assert!(noaa_elevation_deg(midnight, 49.0, 6.0) < 0.0);
        // Unrepresentable timestamp: NaN, never a panic.
        assert!(noaa_elevation_deg(i64::MAX, 49.0, 6.0).is_nan());
    }

    // --- q_after inertia guard ----------------------------------------------

    #[test]
    fn q_after_zero_tau_returns_command_instantly_without_division_by_zero() {
        assert_eq!(q_after(0.3, 1.0, 5.0, 0.0, 0.0), (1.0, 1.0));
        assert_eq!(q_after(0.3, 0.0, 5.0, 0.0, 0.0), (0.0, 0.0));
        // Negative tau is treated the same way.
        assert_eq!(q_after(0.3, 1.0, 5.0, -2.0, -2.0), (1.0, 1.0));
        for (q_end, q_avg) in [
            q_after(0.0, 1.0, 5.0, 0.0, 0.0),
            q_after(1.0, 0.0, 5.0, 0.0, 0.0),
        ] {
            assert!(q_end.is_finite() && q_avg.is_finite());
        }
    }

    #[test]
    fn q_after_uses_tau_when_rising_and_tau_off_when_falling() {
        // Rising: u >= q selects tau.
        let (rising_end, _) = q_after(0.0, 1.0, 10.0, 30.0, 90.0);
        let expected_rising = 1.0 - (-10.0_f64 / 30.0).exp();
        assert!((rising_end - expected_rising).abs() < 1e-12);
        // Falling: u < q selects tau_off.
        let (falling_end, _) = q_after(1.0, 0.0, 10.0, 30.0, 90.0);
        let expected_falling = (-10.0_f64 / 90.0).exp();
        assert!((falling_end - expected_falling).abs() < 1e-12);
        // Zero-length interval: no change.
        assert_eq!(q_after(0.4, 1.0, 0.0, 30.0, 90.0), (0.4, 0.4));
        // The interval average lies between start and end.
        let (q_end, q_avg) = q_after(0.0, 1.0, 10.0, 30.0, 90.0);
        assert!(q_avg > 0.0 && q_avg < q_end);
    }

    #[test]
    fn all_22_tau_candidates_are_present() {
        let learner = RoomThermalLearner::default();
        assert_eq!(learner.candidate_count(), TAU_CANDIDATE_COUNT);
        assert_eq!(TAU_CANDIDATE_COUNT, 22);
        assert_eq!(learner.fits.len(), 22);
        // 14 grid candidates with tau == tau_off, then 8 asymmetric pairs.
        for (index, tau) in TAU_GRID.iter().enumerate() {
            assert_eq!(learner.fits[index].tau_min, *tau);
            assert_eq!(learner.fits[index].tau_off_min, *tau);
        }
        for (offset, (tau, tau_off)) in TAU_PAIRS.iter().enumerate() {
            let fit = &learner.fits[TAU_GRID.len() + offset];
            assert_eq!(fit.tau_min, *tau);
            assert_eq!(fit.tau_off_min, *tau_off);
        }
    }

    // --- Synthetic 4x4 parameter recovery ------------------------------------

    /// Ground-truth room parameters used by the recovery tests.
    struct Sim {
        h: f64,
        c: f64,
        k: f64,
        s: f64,
        tau: f64,
        tau_off: f64,
    }

    fn outdoor_at(minute: i64) -> f64 {
        // Multi-day swing plus a strong diurnal cycle (warmest ~15:00,
        // coldest ~03:00) so the outdoor feature decorrelates from the
        // daily heating cycle.
        5.0 + 3.5 * (2.0 * PI * minute as f64 / (3.0 * 24.0 * 60.0)).sin()
            + 3.0 * (2.0 * PI * (minute - 9 * 60) as f64 / (24.0 * 60.0)).sin()
    }

    fn sun_at(minute: i64) -> f64 {
        let hour = (minute % 1440) as f64 / 60.0;
        if (6.0..18.0).contains(&hour) {
            0.8 * (PI * (hour - 6.0) / 12.0).sin()
        } else {
            0.0
        }
    }

    /// Thermostat-style command with hysteresis, enabled during morning and
    /// evening periods: realistic on/off cycling that identifies `tau`.
    fn thermostat_u(minute: i64, temp_c: f64, state: &mut bool) -> f64 {
        let hour = (minute % 1440) as f64 / 60.0;
        let enabled = (5.0..9.0).contains(&hour) || (17.0..23.0).contains(&hour);
        if !enabled {
            *state = false;
            return 0.0;
        }
        if temp_c < 18.8 {
            *state = true;
        } else if temp_c > 19.2 {
            *state = false;
        }
        if *state {
            1.0
        } else {
            0.0
        }
    }

    /// Advance the ground truth from `start_minute` for `minutes` 1-minute
    /// steps, feeding the learner an observation every `obs_every_min`.
    #[allow(clippy::too_many_arguments)]
    fn run_simulation(
        sim: &Sim,
        learner: &mut RoomThermalLearner,
        start_minute: i64,
        minutes: i64,
        obs_every_min: i64,
        t_start: f64,
        q_start: f64,
        spike_at: Option<i64>,
    ) -> (f64, f64) {
        let mut t = t_start;
        let mut q = q_start;
        let mut thermo = false;
        let u0 = thermostat_u(start_minute, t, &mut thermo);
        learner.observe(
            START_MS + start_minute * 60_000,
            clean_obs(t, outdoor_at(start_minute), sun_at(start_minute), u0),
        );
        for offset in 1..=minutes {
            let minute = start_minute + offset;
            let u = thermostat_u(minute, t, &mut thermo);
            let t_out = outdoor_at(minute);
            let sun = sun_at(minute);
            let (q_next, q_avg) = q_after(q, u, 1.0, sim.tau, sim.tau_off);
            let delta =
                ((sim.h - sim.c * t_out) * q_avg - sim.k * (t - t_out) + sim.s * sun) / 60.0;
            t += delta;
            q = q_next;
            if minute % obs_every_min == 0 {
                let observed_t = if spike_at == Some(minute) { t + 5.0 } else { t };
                learner.observe(
                    START_MS + minute * 60_000,
                    clean_obs(observed_t, t_out, sun, u),
                );
            }
        }
        (t, q)
    }

    fn default_sim() -> Sim {
        Sim {
            h: 6.0,
            c: 0.03,
            k: 0.35,
            s: 1.0,
            tau: 45.0,
            tau_off: 90.0,
        }
    }

    #[test]
    fn synthetic_72h_recovers_parameters_and_selects_true_tau() {
        let sim = default_sim();
        let mut learner = RoomThermalLearner::default();
        run_simulation(&sim, &mut learner, 0, 72 * 60, 5, 18.0, 0.0, None);

        assert!(learner.learned(), "72 h must exceed LEARNED_WINDOWS");
        assert!(learner.windows_ingested >= 100);
        let summary = learner.summary();
        let model = summary.model.expect("a candidate must be selected");
        assert!(
            (model.h - sim.h).abs() < 1.2,
            "h: got {:.3} want {:.3}",
            model.h,
            sim.h
        );
        assert!(
            (model.k - sim.k).abs() < 0.12,
            "k: got {:.3} want {:.3}",
            model.k,
            sim.k
        );
        assert!(
            model.c >= 0.0 && (model.c - sim.c).abs() < 0.03,
            "c: got {:.4} want {:.4}",
            model.c,
            sim.c
        );
        assert!(
            (model.s - sim.s).abs() < 0.35,
            "s: got {:.3} want {:.3}",
            model.s,
            sim.s
        );
        // The selected time constants must be near the true (45, 90).
        assert!(
            model.tau_min >= 20.0 && model.tau_min <= 90.0,
            "tau_min: {}",
            model.tau_min
        );
        assert!(
            model.tau_off_min >= 45.0 && model.tau_off_min <= 180.0,
            "tau_off_min: {}",
            model.tau_off_min
        );
        // The selected candidate has the best capped MAE.
        let selected = &learner.fits[learner.selected.unwrap()];
        let best_err = learner
            .fits
            .iter()
            .filter(|fit| fit.select_w > 0.0)
            .map(|fit| fit.select_err / fit.select_w)
            .fold(f64::INFINITY, f64::min);
        assert!((selected.select_err / selected.select_w - best_err).abs() < 1e-12);
    }

    #[test]
    fn huber_robustness_limits_a_plus_5_degree_outlier() {
        let sim = default_sim();
        // Clean reference: two continuous legs, same structure as the spiked
        // run so only the spike differs.
        let mut clean = RoomThermalLearner::default();
        let (t_mid, q_mid) = run_simulation(&sim, &mut clean, 0, 24 * 60, 5, 18.0, 0.0, None);
        run_simulation(&sim, &mut clean, 24 * 60, 24 * 60, 5, t_mid, q_mid, None);
        let clean_h = clean.summary().model.map(|m| m.h).unwrap_or(f64::NAN);

        // Same run with a single +5 °C sensor spike mid-way through leg 2.
        let mut spiked = RoomThermalLearner::default();
        let (t_mid, q_mid) = run_simulation(&sim, &mut spiked, 0, 24 * 60, 5, 18.0, 0.0, None);
        run_simulation(
            &sim,
            &mut spiked,
            24 * 60,
            24 * 60,
            5,
            t_mid,
            q_mid,
            Some(30 * 60),
        );
        let spiked_h = spiked.summary().model.map(|m| m.h).unwrap_or(f64::NAN);

        // Huber down-weighting (active after ROBUST_MIN_WINDOWS) must keep
        // the spike from destroying the fit.
        assert!(
            (spiked_h - sim.h).abs() < 1.5,
            "spiked h {spiked_h} drifted too far from {}",
            sim.h
        );
        assert!(
            (spiked_h - clean_h).abs() < 1.5,
            "spiked h {spiked_h} vs clean h {clean_h}"
        );
        // At least one window was down-weighted (usual < windows).
        let fit = &spiked.fits[spiked.selected.unwrap_or(0)];
        assert!(
            fit.usual < fit.windows as f64,
            "usual {} should be below windows {}",
            fit.usual,
            fit.windows
        );
    }

    #[test]
    fn select_err_is_capped_and_never_huber_weighted() {
        let mut fit = ThermalFit::new(30.0, 30.0);
        for _ in 0..ROBUST_MIN_WINDOWS {
            fit.add([1.0, 0.0, 0.0, 0.0], 1.0, 1.0, 0.5);
        }
        let f = forget_factor();
        let select_before = fit.select_err;
        let select_w_before = fit.select_w;
        let error_before = fit.error;
        let weight_before = fit.weight;
        // Outlier residual 10 °C/h: Huber weight 0.25, select cap 1.0.
        let huber = ThermalFit::huber_weight(10.0);
        assert!((huber - ROBUST_LIMIT / 10.0).abs() < 1e-12);
        fit.add([1.0, 0.0, 0.0, 0.0], 1.0, huber, 10.0);
        // select_err: decayed once, then + min(10, 1.0) — unweighted.
        assert!(
            (fit.select_err - (select_before * f + SELECT_ERR_CAP_C_PER_H)).abs() < 1e-9,
            "select_err must accumulate the capped unweighted residual"
        );
        assert!(
            (fit.select_w - (select_w_before * f + 1.0)).abs() < 1e-9,
            "select_w decays once then counts the window unweighted"
        );
        // error: decayed once, then + huber * |r| = 0.25 * 10.
        assert!(
            (fit.error - (error_before * f + huber * 10.0)).abs() < 1e-9,
            "error must accumulate the Huber-weighted residual"
        );
        assert!((fit.weight - (weight_before * f + huber)).abs() < 1e-9);
        // Small residuals keep weight 1.0.
        assert_eq!(ThermalFit::huber_weight(0.5), 1.0);
        assert_eq!(ThermalFit::huber_weight(0.0), 1.0);
        assert_eq!(ThermalFit::huber_weight(ROBUST_LIMIT), 1.0);
    }

    // --- Forgetting semantics -------------------------------------------------

    /// Feed `windows` clean 30-minute windows of constant conditions.
    fn feed_constant_windows(
        learner: &mut RoomThermalLearner,
        start_minute: i64,
        windows: i64,
        temp_c: f64,
        outdoor_c: f64,
        u: f64,
    ) -> i64 {
        let mut minute = start_minute;
        learner.observe(
            START_MS + minute * 60_000,
            clean_obs(temp_c, outdoor_c, 0.0, u),
        );
        for _ in 0..windows {
            for step in 1..=30 {
                minute += 1;
                // Slight temperature drift so y is non-degenerate.
                let t = temp_c + 0.01 * step as f64;
                learner.observe(START_MS + minute * 60_000, clean_obs(t, outdoor_c, 0.0, u));
            }
        }
        minute
    }

    #[test]
    fn forgetting_happens_only_per_valid_window_never_on_calendar_time() {
        let mut learner = RoomThermalLearner::default();
        let minute = feed_constant_windows(&mut learner, 0, 20, 19.0, 5.0, 1.0);
        assert_eq!(learner.windows_ingested, 20);
        let a11_before = learner.fits[0].a11;
        let heat_before = learner.heat_windows;
        let windows_before = learner.fits[0].windows;

        // 10-day "vacation": disturbed observations only (aeration/DHW/
        // unknown signals). No valid window is ingested, so nothing forgets.
        let mut vacation_minute = minute;
        for _ in 0..480 {
            vacation_minute += 30;
            learner.observe(
                START_MS + vacation_minute * 60_000,
                RoomObservation {
                    temp_c: Some(16.0),
                    outdoor_c: Some(5.0),
                    sun: 0.0,
                    u: None,
                    disturbed: true,
                },
            );
        }
        assert_eq!(
            learner.fits[0].a11, a11_before,
            "no forgetting on calendar time"
        );
        assert_eq!(learner.heat_windows, heat_before);
        assert_eq!(learner.fits[0].windows, windows_before);
        assert_eq!(learner.windows_ingested, 20);

        // One valid heat window after the vacation: exactly one FORGET
        // application on the decayed counters.
        feed_constant_windows(&mut learner, vacation_minute, 1, 19.0, 5.0, 1.0);
        assert_eq!(learner.windows_ingested, 21);
        let f = forget_factor();
        assert!(
            (learner.heat_windows - (heat_before * f + 1.0)).abs() < 1e-9,
            "heat_windows must decay exactly once per valid window"
        );
        assert!(
            learner.fits[0].a11 < a11_before + 1.0,
            "normal equations decayed once then re-accumulated"
        );
    }

    // --- Restart / gap / clock-step handling -----------------------------------

    #[test]
    fn restart_with_gap_over_20_min_drops_the_interrupted_window() {
        let mut learner = RoomThermalLearner::default();
        // 10 clean minutes: a window is in progress but not yet closed.
        for step in 0..10 {
            learner.observe(START_MS + step * 60_000, clean_obs(19.0, 5.0, 0.0, 1.0));
        }
        assert_eq!(learner.windows_ingested, 0);
        assert!(learner.window.start_ms.is_some());

        // Daemon restart: state round-trips through JSON.
        let json = serde_json::to_string(&learner).unwrap();
        let mut restored: RoomThermalLearner = serde_json::from_str(&json).unwrap();
        assert_eq!(restored.last_obs.unwrap().ts_ms, START_MS + 9 * 60_000);

        // First observation after restart, 25 min after the last one: the
        // gap exceeds MAX_GAP_MINUTES, so the interrupted window is dropped
        // and never integrated across the blind stretch.
        restored.observe(START_MS + 34 * 60_000, clean_obs(19.0, 5.0, 0.0, 1.0));
        assert_eq!(restored.windows_ingested, 0);
        assert_eq!(restored.fits[0].windows, 0);
        assert_eq!(restored.fits[0].a11, 0.0, "normal equations untouched");
        // A fresh window started at the new observation.
        assert_eq!(restored.window.start_ms, Some(START_MS + 34 * 60_000));
        // q was re-anchored to the current command.
        assert_eq!(restored.fits[0].q, 1.0);
    }

    #[test]
    fn clock_step_backward_resets_cleanly_without_mutating_normal_equations() {
        let mut learner = RoomThermalLearner::default();
        let minute = feed_constant_windows(&mut learner, 0, 2, 19.0, 5.0, 1.0);
        let a11_before = learner.fits[0].a11;
        let windows_before = learner.windows_ingested;
        // Clock steps backward mid-window.
        learner.observe(
            START_MS + (minute - 10) * 60_000,
            clean_obs(19.0, 5.0, 0.0, 1.0),
        );
        assert_eq!(learner.windows_ingested, windows_before);
        assert_eq!(learner.fits[0].a11, a11_before);
        // Collection resumes cleanly from the backward timestamp.
        learner.observe(
            START_MS + (minute - 9) * 60_000,
            clean_obs(19.0, 5.0, 0.0, 1.0),
        );
        assert_eq!(learner.windows_ingested, windows_before);
    }

    #[test]
    fn disturbed_observations_never_ingest_windows() {
        let mut learner = RoomThermalLearner::default();
        for step in 0..120 {
            learner.observe(
                START_MS + step * 60_000,
                RoomObservation {
                    temp_c: Some(19.0),
                    outdoor_c: Some(5.0),
                    sun: 0.0,
                    u: Some(1.0),
                    disturbed: true,
                },
            );
        }
        assert_eq!(learner.windows_ingested, 0);
        assert_eq!(learner.fits[0].windows, 0);
        // Missing room temperature is equally disturbed.
        for step in 120..240 {
            learner.observe(
                START_MS + step * 60_000,
                RoomObservation {
                    temp_c: None,
                    outdoor_c: Some(5.0),
                    sun: 0.0,
                    u: Some(1.0),
                    disturbed: false,
                },
            );
        }
        assert_eq!(learner.windows_ingested, 0);
    }

    // --- Signal u(t) and disturbance rules ------------------------------------

    fn base_snapshot() -> WorldSnapshot {
        WorldSnapshot {
            vicare_mode: valid(crate::domain::types::VicareMode::ForcedNormal),
            dhw_charging: valid(false),
            salon_temperature: valid(19.0),
            bedroom_temperature: valid(18.0),
            outside_temperature: valid(5.0),
            trv_temperature: valid(25.0),
            trv_current_temperature: valid(18.0),
            trv_hvac_state: valid("heat".to_owned()),
            trv_sensor: valid("internal".to_owned()),
            ..WorldSnapshot::default()
        }
    }

    #[test]
    fn salon_signal_follows_heating_active_unless_disturbed() {
        let snap = base_snapshot();
        assert_eq!(salon_signal(&snap, false), (Some(1.0), false));
        // DHW charging disturbs.
        let mut snap = base_snapshot();
        snap.dhw_charging = valid(true);
        assert_eq!(salon_signal(&snap, false), (None, true));
        // Aeration disturbs.
        let snap = base_snapshot();
        assert_eq!(salon_signal(&snap, true), (None, true));
        // Unknown heating mode disturbs.
        let mut snap = base_snapshot();
        snap.vicare_mode = SensorReading::Unknown;
        snap.heating_state = SensorReading::Unknown;
        assert_eq!(salon_signal(&snap, false), (None, true));
        // Unknown DHW reading disturbs.
        let mut snap = base_snapshot();
        snap.dhw_charging = SensorReading::Unknown;
        assert_eq!(salon_signal(&snap, false), (None, true));
        // Boiler off: u = 0, not disturbed.
        let mut snap = base_snapshot();
        snap.vicare_mode = valid(crate::domain::types::VicareMode::ForcedReduced);
        assert_eq!(salon_signal(&snap, false), (Some(0.0), false));
    }

    #[test]
    fn chambre_trv_signal_covers_closed_calling_and_partial_modulation() {
        // TRV target below 24 °C: valve closed, u = 0.
        let mut snap = base_snapshot();
        snap.trv_temperature = valid(20.0);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(0.0), false)
        );
        // HVAC state off: valve closed even with a high target.
        let mut snap = base_snapshot();
        snap.trv_hvac_state = valid("off".to_owned());
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(0.0), false)
        );
        // Calling and measured well below target: u = 1 while heating.
        let snap = base_snapshot();
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(1.0), false)
        );
        // Calling but the boiler is off: u = 0.
        let mut snap = base_snapshot();
        snap.vicare_mode = valid(crate::domain::types::VicareMode::ForcedReduced);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(0.0), false)
        );
        // Partial proportional modulation (measured within 0.5 °C of the
        // target): disturbed, never a silent u = 1.
        let mut snap = base_snapshot();
        snap.trv_current_temperature = valid(24.8);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (None, true)
        );
        // Missing TRV data: disturbed.
        let mut snap = base_snapshot();
        snap.trv_temperature = SensorReading::Unknown;
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (None, true)
        );
        let mut snap = base_snapshot();
        snap.trv_hvac_state = SensorReading::Unknown;
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (None, true)
        );
        // Missing measured temperature: disturbed.
        let mut snap = base_snapshot();
        snap.trv_current_temperature = SensorReading::Unknown;
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (None, true)
        );
        // External sensor mode reads the bedroom temperature instead.
        let mut snap = base_snapshot();
        snap.trv_sensor = valid("external".to_owned());
        snap.bedroom_temperature = valid(23.0);
        snap.trv_current_temperature = SensorReading::Unknown;
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(1.0), false)
        );
        // Valve lock other than Normal: disturbed.
        let snap = base_snapshot();
        let locked = ValveLockState::Locked {
            locked_at_ms: 1,
            reason: "test".to_owned(),
        };
        assert_eq!(chambre_signal(&snap, &locked, false, false), (None, true));
        // Aeration: disturbed.
        let snap = base_snapshot();
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, true, false),
            (None, true)
        );
    }

    #[test]
    fn chambre_signal_marks_the_weekly_valve_exercise_disturbed() {
        // Unit level: an active Lot 4 exercise disturbs the signal whatever
        // the TRV readings say — the valve is driven by the exercise
        // sequence, not by the heating demand.
        let snap = base_snapshot();
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, true),
            (None, true)
        );
        // Same snapshot without the exercise stays clean.
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(1.0), false)
        );
        // The exercise disturb flag is independent from the valve lock:
        // exercising with a non-Normal lock is disturbed too (pins the
        // `trv_exercising` disjunct of the disturbed condition).
        let locked = ValveLockState::Locked {
            locked_at_ms: 1,
            reason: "test".to_owned(),
        };
        assert_eq!(chambre_signal(&snap, &locked, false, true), (None, true));

        // Evaluate level: while `trv_exercise.phase != Idle`, the chambre
        // observation is recorded as not clean, so the in-progress window is
        // dropped and never ingested into the learned model.
        let config = DomainConfig::default();
        let heating = heating_decision();
        let aeration = AerationDecision {
            chambre_active: false,
            salon_active: false,
            ..AerationDecision::default()
        };
        let mut state = EngineState::default();
        state.trv_exercise.phase = crate::domain::trv::TrvExercisePhase::Opening {
            resume_at_ms: START_MS + 60_000,
        };
        let snap = base_snapshot();
        let context = build_context(&snap, &state, START_MS, &config);
        let _ = evaluate(
            &snap, &mut state, START_MS, &config, &heating, &aeration, &context,
        );
        let last = state
            .thermal
            .chambre
            .last_obs
            .expect("the chambre observation must be recorded");
        assert!(!last.clean, "exercise active => disturbed observation");
        assert_eq!(last.u, None, "exercise active => unknown u signal");
        assert!(
            state.thermal.chambre.window.start_ms.is_none(),
            "a disturbed observation never starts a learning window"
        );

        // Back to Idle: the same snapshot is clean again.
        state.trv_exercise.phase = crate::domain::trv::TrvExercisePhase::Idle;
        let context = build_context(&snap, &state, START_MS + 60_000, &config);
        let _ = evaluate(
            &snap,
            &mut state,
            START_MS + 60_000,
            &config,
            &heating,
            &aeration,
            &context,
        );
        let last = state
            .thermal
            .chambre
            .last_obs
            .expect("the chambre observation must be recorded");
        assert!(last.clean, "exercise idle => clean observation");
    }

    // --- Weather missing vs temporary outage -----------------------------------

    fn weather_config() -> DomainConfig {
        DomainConfig {
            weather_entity_configured: true,
            ..DomainConfig::default()
        }
    }

    #[test]
    fn solar_signal_policy_separates_unconfigured_outage_and_night() {
        // Unconfigured: S = 0, never disturbed, even during the day.
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(30.0);
        assert_eq!(solar_signal(&snap, &DomainConfig::default()), (0.0, false));

        // Configured + daytime + weather unavailable: disturbed.
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(30.0);
        snap.weather_condition = SensorReading::Unavailable;
        snap.weather_cloud_coverage = SensorReading::Unavailable;
        assert_eq!(solar_signal(&snap, &weather_config()), (0.0, true));

        // Configured + night + weather unavailable: S = 0, NOT disturbed.
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(-10.0);
        snap.weather_condition = SensorReading::Unavailable;
        assert_eq!(solar_signal(&snap, &weather_config()), (0.0, false));

        // Configured + elevation unknown: disturbed (day vs night unknowable).
        let snap = base_snapshot();
        assert_eq!(solar_signal(&snap, &weather_config()), (0.0, true));

        // Configured + day + valid weather: signal computed, not disturbed.
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(30.0);
        snap.weather_condition = valid("partlycloudy".to_owned());
        let (signal, disturbed) = solar_signal(&snap, &weather_config());
        assert!(!disturbed);
        assert!((signal - 0.5 * cloud_factor(0.5)).abs() < 1e-12);

        // Configured + day + cloud_coverage percent: normalized.
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(30.0);
        snap.weather_cloud_coverage = valid(50.0);
        let (signal, disturbed) = solar_signal(&snap, &weather_config());
        assert!(!disturbed);
        assert!((signal - 0.5 * cloud_factor(0.5)).abs() < 1e-12);
    }

    // --- validate_finite --------------------------------------------------------

    #[test]
    fn validate_finite_rejects_nan_and_infinite_thermal_state() {
        let mut state = ThermalState::default();
        assert!(state.validate_finite().is_ok());
        state.salon.fits[0].a11 = f64::NAN;
        assert!(state.validate_finite().is_err());
        let mut state = ThermalState::default();
        state.chambre.heat_windows = f64::INFINITY;
        assert!(state.validate_finite().is_err());
        let mut state = ThermalState::default();
        state.salon.last_obs = Some(LastObservation {
            ts_ms: 0,
            temp_c: Some(f64::NEG_INFINITY),
            outdoor_c: None,
            sun: 0.0,
            u: None,
            clean: false,
        });
        assert!(state.validate_finite().is_err());
        let mut state = ThermalState::default();
        state.preheat.salon.results.push(PreheatResult {
            return_at_ms: 0,
            started_at_ms: 0,
            target_c: f64::NAN,
            reached_at_ms: None,
            offset_min: None,
            trigger_room: TriggerRoom::Both,
        });
        assert!(state.validate_finite().is_err());
    }

    // --- PreheatTracker ----------------------------------------------------------

    const MIN: i64 = 60_000;

    #[test]
    fn preheat_tracker_records_early_late_and_reached_late() {
        let mut tracker = PreheatTracker::default();
        let return_at = START_MS + 180 * MIN;
        // Episode starts 3 h before the return, target 19 °C.
        tracker.update(
            START_MS,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(17.0),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert_eq!(tracker.salon.status(START_MS), "warming");
        // Salon reaches the target 30 min before the return: early.
        tracker.update(
            return_at - 30 * MIN,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(19.2),
            Some(19.0),
            Some(16.5),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert_eq!(tracker.salon.status(return_at - 30 * MIN), "early");
        assert_eq!(tracker.salon.results.len(), 1);
        assert_eq!(tracker.salon.results[0].offset_min, Some(-30.0));
        assert_eq!(tracker.salon.hit_rate_pct(TriggerRoom::Salon), Some(100.0));

        // Chambre never reaches: late after the return, recorded as missed
        // when the episode ends past the return.
        tracker.update(
            return_at + 10 * MIN,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(19.2),
            Some(19.0),
            Some(16.5),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert_eq!(tracker.chambre.status(return_at + 10 * MIN), "late");
        tracker.update(
            return_at + 20 * MIN,
            Some(AbsenceTier::Present),
            None,
            Some(19.2),
            Some(19.0),
            Some(16.5),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert_eq!(tracker.chambre.results.len(), 1);
        assert_eq!(tracker.chambre.results[0].offset_min, None);
        assert_eq!(
            tracker.chambre.hit_rate_pct(TriggerRoom::Chambre),
            Some(0.0)
        );

        // A second episode reached after the return: reached_late.
        let return_at2 = START_MS + 600 * MIN;
        tracker.update(
            return_at2 - 60 * MIN,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at2),
            Some(17.0),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Salon,
        );
        tracker.update(
            return_at2 + 15 * MIN,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at2),
            Some(19.1),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Salon,
        );
        assert_eq!(tracker.salon.status(return_at2 + 15 * MIN), "reached_late");
        assert_eq!(tracker.salon.results.len(), 2);
        assert_eq!(tracker.salon.results[1].offset_min, Some(15.0));
        // Hit rate over both counted salon results: 1 of 2.
        assert_eq!(tracker.salon.hit_rate_pct(TriggerRoom::Salon), Some(50.0));
    }

    #[test]
    fn preheat_interrupted_before_return_records_nothing() {
        let mut tracker = PreheatTracker::default();
        let return_at = START_MS + 180 * MIN;
        tracker.update(
            START_MS,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(17.0),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Both,
        );
        // Someone comes home early: the episode ends before the return.
        tracker.update(
            START_MS + 60 * MIN,
            Some(AbsenceTier::Present),
            None,
            Some(18.0),
            Some(19.0),
            Some(16.5),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert!(tracker.salon.results.is_empty());
        assert!(tracker.chambre.results.is_empty());
        assert!(tracker.salon.active.is_none());
        assert_eq!(tracker.salon.status(START_MS + 60 * MIN), "idle");
    }

    #[test]
    fn preheat_results_are_capped_at_20() {
        let mut tracker = RoomPreheatTracker::default();
        for index in 0..25 {
            tracker.push_result(PreheatResult {
                return_at_ms: index * 1000,
                started_at_ms: 0,
                target_c: 19.0,
                reached_at_ms: Some(index * 1000),
                offset_min: Some(0.0),
                trigger_room: TriggerRoom::Both,
            });
        }
        assert_eq!(tracker.results.len(), PREHEAT_HISTORY_LIMIT);
        assert_eq!(tracker.results[0].return_at_ms, 5 * 1000, "oldest dropped");
    }

    #[test]
    fn chambre_triggered_start_does_not_poison_salon_stats() {
        let mut tracker = PreheatTracker::default();
        let return_at = START_MS + 180 * MIN;
        // Chambre-triggered episode: the salon reaches its target very early
        // (it heats first, without a TRV).
        tracker.update(
            START_MS,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(17.0),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Chambre,
        );
        tracker.update(
            return_at - 150 * MIN,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(19.5),
            Some(19.0),
            Some(16.5),
            Some(17.0),
            TriggerRoom::Chambre,
        );
        // The result is recorded with its trigger room...
        assert_eq!(tracker.salon.results.len(), 1);
        assert_eq!(tracker.salon.results[0].trigger_room, TriggerRoom::Chambre);
        // ...but excluded from the salon statistics.
        assert_eq!(tracker.salon.hit_rate_pct(TriggerRoom::Salon), None);
        assert_eq!(tracker.salon.avg_offset_min(TriggerRoom::Salon), None);
        assert_eq!(tracker.salon.last_offset_min(TriggerRoom::Salon), None);
        // A salon-triggered result counts normally.
        tracker.update(
            START_MS + 400 * MIN,
            Some(AbsenceTier::PreheatingReturn),
            Some(START_MS + 500 * MIN),
            Some(17.0),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Salon,
        );
        tracker.update(
            START_MS + 490 * MIN,
            Some(AbsenceTier::PreheatingReturn),
            Some(START_MS + 500 * MIN),
            Some(19.5),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Salon,
        );
        assert_eq!(tracker.salon.hit_rate_pct(TriggerRoom::Salon), Some(100.0));
        assert_eq!(
            tracker.salon.last_offset_min(TriggerRoom::Salon),
            Some(-10.0)
        );
    }

    #[test]
    fn plan_trigger_room_follows_the_coordinated_lot2_rules() {
        let minute_ms = 60_000;
        // Full fallback without learned models: both.
        assert_eq!(
            plan_trigger_room(180 * minute_ms, false, None),
            TriggerRoom::Both
        );
        // Salon adaptive only: salon.
        assert_eq!(
            plan_trigger_room(60 * minute_ms, true, None),
            TriggerRoom::Salon
        );
        // Chambre longer by more than 1 min: chambre.
        assert_eq!(
            plan_trigger_room(60 * minute_ms, true, Some(90 * minute_ms)),
            TriggerRoom::Chambre
        );
        // Chambre shorter: salon.
        assert_eq!(
            plan_trigger_room(120 * minute_ms, true, Some(90 * minute_ms)),
            TriggerRoom::Salon
        );
        // Within ±1 min: both (equal and ±1 min boundary included).
        assert_eq!(
            plan_trigger_room(90 * minute_ms, true, Some(90 * minute_ms)),
            TriggerRoom::Both
        );
        assert_eq!(
            plan_trigger_room(90 * minute_ms, true, Some(91 * minute_ms)),
            TriggerRoom::Both
        );
        assert_eq!(
            plan_trigger_room(90 * minute_ms, true, Some(89 * minute_ms)),
            TriggerRoom::Both
        );
        // Just outside the ±1 min band: the longer room wins.
        assert_eq!(
            plan_trigger_room(90 * minute_ms, true, Some(92 * minute_ms)),
            TriggerRoom::Chambre
        );
        assert_eq!(
            plan_trigger_room(90 * minute_ms, true, Some(88 * minute_ms)),
            TriggerRoom::Salon
        );
    }

    // --- Simulations -------------------------------------------------------------

    fn test_model() -> ThermalModel {
        // Physically consistent: at q = 1 and T_out = 5 °C the equilibrium
        // is 5 + (10 - 0.1) / 0.4 = 29.75 °C, so 19 °C is reachable; at
        // T_out = -5 °C the equilibrium is 20.25 °C, still reachable but
        // slower.
        ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.4,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        }
    }

    #[test]
    fn predict_minutes_heats_toward_target_and_interpolates() {
        let model = test_model();
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        let minutes = model
            .predict_minutes(16.0, 19.0, &outdoor, &sun, START_MS, 24.0 * 60.0)
            .expect("3 K must be reachable");
        assert!(minutes > 0.0 && minutes < 24.0 * 60.0);
        // Colder outside means slower heating.
        let cold = |_ts: i64| -5.0;
        let cold_minutes = model
            .predict_minutes(16.0, 19.0, &cold, &sun, START_MS, 24.0 * 60.0)
            .expect("reachable");
        assert!(cold_minutes > minutes);
        // Unreachable target within the horizon: None.
        assert_eq!(
            model.predict_minutes(16.0, 40.0, &outdoor, &sun, START_MS, 60.0),
            None
        );
        // Non-finite inputs: None, never NaN.
        assert_eq!(
            model.predict_minutes(f64::NAN, 19.0, &outdoor, &sun, START_MS, 60.0),
            None
        );
    }

    #[test]
    fn predict_cooling_minutes_cools_toward_the_floor() {
        let model = ThermalModel {
            q_now: 1.0,
            ..test_model()
        };
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        let minutes = model
            .predict_cooling_minutes(21.0, 19.0, &outdoor, &sun, START_MS, 24.0 * 60.0)
            .expect("2 K cooldown must be reachable");
        assert!(minutes > 0.0);
    }

    #[test]
    fn extreme_ahead_caps_horizon_and_stops_on_turn() {
        let model = test_model();
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        // u = 0 with q_now = 1: residual heat keeps raising T briefly, then
        // it turns down; the extreme is above the current temperature.
        let hot = ThermalModel {
            q_now: 1.0,
            ..test_model()
        };
        let extreme = hot.extreme_ahead(19.0, 0.0, &outdoor, &sun, START_MS, 600.0);
        assert!(extreme.is_finite());
        assert!(extreme >= 19.0);
        assert!(extreme < 25.0, "overshoot stays physical: {extreme}");
        // u = 1 from cold: the extreme (minimum) is at or below current T.
        let extreme_start = model.extreme_ahead(19.0, 1.0, &outdoor, &sun, START_MS, 600.0);
        assert!(extreme_start.is_finite() && extreme_start <= 19.0 + 1e-9);
        // Non-finite input: NaN out, never a panic.
        assert!(model
            .extreme_ahead(f64::NAN, 1.0, &outdoor, &sun, START_MS, 60.0)
            .is_nan());
    }

    // --- Lot 3 unified inertia decision ---------------------------------------

    /// Stop-scenario model: strong residual heat (`q_now = 1`) overshoots
    /// within minutes after a stop; from cold (`q_now = 0`) the room only
    /// cools. Weak `k` keeps the overshoot monotonic inside the horizon.
    fn inertia_stop_model(q_now: f64) -> ThermalModel {
        ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.02,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now,
        }
    }

    /// Start-scenario model: from cold with a slow `tau` and strong `k`,
    /// the room keeps cooling for about an hour after a start command
    /// before the heat ramp catches up.
    fn inertia_start_model() -> ThermalModel {
        ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.5,
            s: 0.0,
            tau_min: 90.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        }
    }

    /// Call the unified helper with learned model, no aeration, no loss.
    #[allow(clippy::too_many_arguments)]
    fn decide(
        model: &ThermalModel,
        temp: Option<f64>,
        target: Option<f64>,
        previous_demand: bool,
        starts_last_hour: usize,
        outdoor: &dyn Fn(i64) -> f64,
        sun: &dyn Fn(i64) -> f64,
    ) -> &'static str {
        inertia_decision(&InertiaInput {
            salon_temp_c: temp,
            salon_target_c: target,
            previous_salon_demand: previous_demand,
            salon_learned: true,
            salon_model: Some(model),
            aeration_salon_active: false,
            both_lost: false,
            mode_starts_last_hour: starts_last_hour,
            outdoor_fn: outdoor,
            sun_fn: sun,
            now_ms: START_MS,
        })
    }

    #[test]
    fn inertia_decision_requires_a_learned_solved_model() {
        let model = inertia_stop_model(1.0);
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        let base = InertiaInput {
            salon_temp_c: Some(18.8),
            salon_target_c: Some(19.0),
            previous_salon_demand: true,
            salon_learned: true,
            salon_model: Some(&model),
            aeration_salon_active: false,
            both_lost: false,
            mode_starts_last_hour: 0,
            outdoor_fn: &outdoor,
            sun_fn: &sun,
            now_ms: START_MS,
        };
        // Unlearned: never simulate, whatever the band position.
        assert_eq!(
            inertia_decision(&InertiaInput {
                salon_learned: false,
                ..base
            }),
            "not_learned"
        );
        // Learned but no solved candidate yet: still not simulable.
        assert_eq!(
            inertia_decision(&InertiaInput {
                salon_model: None,
                ..base
            }),
            "not_learned"
        );
    }

    #[test]
    fn inertia_decision_band_check_and_safety_gates() {
        let model = inertia_stop_model(0.0);
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        // At or above the target: outside the [target - 0.4, target) band.
        assert_eq!(
            decide(&model, Some(19.0), Some(19.0), true, 0, &outdoor, &sun),
            "outside_band"
        );
        // Below the band floor: standard hysteresis already demands heat.
        assert_eq!(
            decide(&model, Some(18.5), Some(19.0), false, 0, &outdoor, &sun),
            "outside_band"
        );
        // Band floor is inclusive: 18.6 is inside [18.6, 19.0).
        assert_eq!(
            decide(&model, Some(18.6), Some(19.0), true, 0, &outdoor, &sun),
            "none"
        );
        // Frost gate isolated: 7.9 °C is inside [7.8, 8.2) but below 8.0 °C.
        assert_eq!(
            decide(&model, Some(7.9), Some(8.2), true, 0, &outdoor, &sun),
            "outside_band"
        );
        // Aeration gate: inside the band but the window is open.
        assert_eq!(
            inertia_decision(&InertiaInput {
                aeration_salon_active: true,
                ..InertiaInput {
                    salon_temp_c: Some(18.8),
                    salon_target_c: Some(19.0),
                    previous_salon_demand: true,
                    salon_learned: true,
                    salon_model: Some(&model),
                    aeration_salon_active: false,
                    both_lost: false,
                    mode_starts_last_hour: 0,
                    outdoor_fn: &outdoor,
                    sun_fn: &sun,
                    now_ms: START_MS,
                }
            }),
            "outside_band"
        );
        // Both-lost gate: the 17 °C fallback stays authoritative.
        assert_eq!(
            inertia_decision(&InertiaInput {
                both_lost: true,
                ..InertiaInput {
                    salon_temp_c: Some(18.8),
                    salon_target_c: Some(19.0),
                    previous_salon_demand: true,
                    salon_learned: true,
                    salon_model: Some(&model),
                    aeration_salon_active: false,
                    both_lost: false,
                    mode_starts_last_hour: 0,
                    outdoor_fn: &outdoor,
                    sun_fn: &sun,
                    now_ms: START_MS,
                }
            }),
            "outside_band"
        );
        // Missing or non-finite readings: no decision, never a simulation.
        assert_eq!(
            decide(&model, None, Some(19.0), true, 0, &outdoor, &sun),
            "none"
        );
        assert_eq!(
            decide(&model, Some(18.8), None, true, 0, &outdoor, &sun),
            "none"
        );
        assert_eq!(
            decide(&model, Some(f64::NAN), Some(19.0), true, 0, &outdoor, &sun),
            "none"
        );
    }

    #[test]
    fn inertia_stop_projects_overshoot_and_start_projects_trough() {
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        // Residual heat overshoots the target within minutes -> stop.
        assert_eq!(
            decide(
                &inertia_stop_model(1.0),
                Some(18.8),
                Some(19.0),
                true,
                0,
                &outdoor,
                &sun
            ),
            "stop"
        );
        // No residual heat: the room only cools -> no stop.
        assert_eq!(
            decide(
                &inertia_stop_model(0.0),
                Some(18.8),
                Some(19.0),
                true,
                0,
                &outdoor,
                &sun
            ),
            "none"
        );
        // Idle salon, slow ramp, strong losses: the trough crosses the band
        // floor -> start (brake open).
        assert_eq!(
            decide(
                &inertia_start_model(),
                Some(18.8),
                Some(19.0),
                false,
                0,
                &outdoor,
                &sun
            ),
            "start"
        );
        assert_eq!(
            decide(
                &inertia_start_model(),
                Some(18.8),
                Some(19.0),
                false,
                1,
                &outdoor,
                &sun
            ),
            "start"
        );
        // Idle salon but already at full heat output: the temperature rises
        // immediately, the trough is the current temperature -> no start.
        assert_eq!(
            decide(
                &inertia_stop_model(1.0),
                Some(18.8),
                Some(19.0),
                false,
                0,
                &outdoor,
                &sun
            ),
            "none"
        );
    }

    #[test]
    fn inertia_start_brake_uses_commanded_mode_starts_only() {
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        let model = inertia_start_model();
        // 2 commanded mode starts in the sliding hour: hard brake.
        assert_eq!(
            decide(&model, Some(18.8), Some(19.0), false, 2, &outdoor, &sun),
            "inertia_blocked_short_cycle"
        );
        // Raw burner cycling counts (median 7/h in production) never reach
        // this helper: only the commanded mode-start counter does.
        assert_eq!(
            decide(&model, Some(18.8), Some(19.0), false, 8, &outdoor, &sun),
            "inertia_blocked_short_cycle"
        );
        // Below the brake the same trough yields a start.
        assert_eq!(
            decide(&model, Some(18.8), Some(19.0), false, 1, &outdoor, &sun),
            "start"
        );
    }

    #[test]
    fn inertia_horizon_caps_prevent_phantom_eighteen_hour_projection() {
        // tau = tau_off = 540 min: the raw 2*tau_off horizon would be
        // 1080 min (18 h). A frozen noon sun would then accumulate a
        // phantom overshoot and trigger a premature stop.
        let model = ThermalModel {
            h: 1.0,
            c: 0.0,
            k: 0.1,
            s: 1.55,
            tau_min: 540.0,
            tau_off_min: 540.0,
            q_now: 0.0,
        };
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 1.0;
        // extreme_ahead caps internally: u = 0 at min(2*540, 60) = 60 min,
        // u = 1 at min(2*540, 90) = 90 min — a 600 min request is clamped.
        let capped_stop = model.extreme_ahead(19.3, 0.0, &outdoor, &sun, START_MS, 60.0);
        assert_eq!(
            model.extreme_ahead(19.3, 0.0, &outdoor, &sun, START_MS, 600.0),
            capped_stop
        );
        let capped_start = model.extreme_ahead(19.3, 1.0, &outdoor, &sun, START_MS, 90.0);
        assert_eq!(
            model.extreme_ahead(19.3, 1.0, &outdoor, &sun, START_MS, 600.0),
            capped_start
        );
        // The trajectories are still moving at the cap (otherwise the
        // equality above would prove nothing).
        assert!(model.extreme_ahead(19.3, 0.0, &outdoor, &sun, START_MS, 60.0) > 19.3);
        // Helper level: salon calling for heat, 19.3 °C inside [19.1, 19.5).
        // The 60 min capped peak stays below the 19.5 °C target -> no stop.
        assert_eq!(
            decide(&model, Some(19.3), Some(19.5), true, 0, &outdoor, &sun),
            "none"
        );
        // Proof that the uncapped 18 h projection WOULD have stopped:
        // integrate the same equation manually for 1080 minutes.
        let mut t = 19.3_f64;
        for _ in 0..1080 {
            t += (-model.k * (t - 5.0) + model.s * 1.0) / 60.0;
        }
        assert!(
            t >= 19.5,
            "18 h projection reaches {t:.2} °C and would trigger a premature stop"
        );
    }

    #[test]
    fn inertia_decision_uses_dynamic_weather_not_a_frozen_noon_sun() {
        // Solar-driven model: with the sun held at noon strength the room
        // overshoots the target within the hour; with the sun dropping the
        // overshoot never materialises.
        let model = ThermalModel {
            h: 1.0,
            c: 0.0,
            k: 0.1,
            s: 3.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        };
        let outdoor = |_ts: i64| 5.0;
        let frozen_sun = |_ts: i64| 1.0;
        let setting_sun = |ts: i64| {
            if ts < START_MS + 5 * 60_000 {
                1.0
            } else {
                0.0
            }
        };
        // Frozen noon sun: phantom overshoot -> stop.
        assert_eq!(
            decide(
                &model,
                Some(19.3),
                Some(19.5),
                true,
                0,
                &outdoor,
                &frozen_sun
            ),
            "stop"
        );
        // Sun dropping to 0 after 5 min: no overshoot -> no stop.
        assert_eq!(
            decide(
                &model,
                Some(19.3),
                Some(19.5),
                true,
                0,
                &outdoor,
                &setting_sun
            ),
            "none"
        );
        // Dynamic outdoor temperature is consulted per simulated minute:
        // a cold front lowers the projected peak versus a constant outdoor.
        let constant_outdoor = |_ts: i64| 5.0;
        let cold_front = |ts: i64| 5.0 - 2.0 * (ts - START_MS) as f64 / 60_000.0;
        let sun = |_ts: i64| 1.0;
        let peak_constant = model.extreme_ahead(19.3, 0.0, &constant_outdoor, &sun, START_MS, 60.0);
        let peak_front = model.extreme_ahead(19.3, 0.0, &cold_front, &sun, START_MS, 60.0);
        assert!(
            peak_front < peak_constant,
            "cold front peak {peak_front:.3} must stay below constant peak {peak_constant:.3}"
        );
    }

    #[test]
    fn recommended_preheat_minutes_clamps_and_requires_learning() {
        let mut learner = RoomThermalLearner::default();
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        // Not learned: None.
        assert_eq!(
            learner.recommended_preheat_minutes(16.0, 19.0, &outdoor, &sun, START_MS),
            None
        );
        // Learned via synthetic run: estimate within [30, 360].
        let sim = default_sim();
        run_simulation(&sim, &mut learner, 0, 72 * 60, 5, 18.0, 0.0, None);
        assert!(learner.learned());
        let estimate = learner.recommended_preheat_minutes(16.0, 19.0, &outdoor, &sun, START_MS);
        assert!(estimate.is_some());
        let estimate = estimate.unwrap();
        assert!((PREHEAT_MIN_MINUTES..=PREHEAT_MAX_MINUTES).contains(&estimate));
    }

    // --- Weather function building ------------------------------------------------

    #[test]
    fn build_weather_fns_interpolates_forecast_and_defaults_sun_to_zero() {
        let mut snap = base_snapshot();
        snap.hourly_forecast = vec![
            crate::domain::types::HourlyForecastPoint {
                ts_ms: START_MS,
                temp_c: Some(0.0),
                cloud_coverage: Some(0.0),
                condition: None,
            },
            crate::domain::types::HourlyForecastPoint {
                ts_ms: START_MS + 3_600_000,
                temp_c: Some(10.0),
                cloud_coverage: Some(100.0),
                condition: None,
            },
        ];
        let (outdoor_fn, _sun_fn) = build_weather_fns(&snap, None, true, 5.0);
        // Midpoint interpolation.
        assert!((outdoor_fn(START_MS + 1_800_000) - 5.0).abs() < 1e-9);
        // Clamped outside the range.
        assert!((outdoor_fn(START_MS - 3_600_000) - 0.0).abs() < 1e-9);
        assert!((outdoor_fn(START_MS + 10 * 3_600_000) - 10.0).abs() < 1e-9);
        // Sun uses the frozen current elevation (no location configured) and
        // normalizes the raw percent cover exactly once (no double /100).
        snap.sun_elevation_deg = valid(30.0);
        let (_, sun_fn) = build_weather_fns(&snap, None, true, 5.0);
        // At the first forecast point: 0 % cover -> full sun factor.
        let clear = sun_fn(START_MS);
        assert!((clear - 0.5 * cloud_factor(0.0)).abs() < 1e-9);
        // At the last forecast point: 100 % cover -> overcast factor.
        let overcast = sun_fn(START_MS + 3_600_000);
        assert!((overcast - 0.5 * cloud_factor(1.0)).abs() < 1e-9);
        // Midpoint: 50 % cover interpolated in percent space.
        let signal = sun_fn(START_MS + 1_800_000);
        assert!((signal - 0.5 * cloud_factor(0.5)).abs() < 1e-9);
        // Weather unconfigured: sun is always 0.
        let (_, sun_fn) = build_weather_fns(&snap, None, false, 5.0);
        assert_eq!(sun_fn(START_MS), 0.0);
        // No forecast: outdoor falls back to the constant.
        let mut snap = base_snapshot();
        snap.hourly_forecast = Vec::new();
        let (outdoor_fn, _) = build_weather_fns(&snap, None, true, 7.5);
        assert!((outdoor_fn(START_MS) - 7.5).abs() < 1e-12);
    }

    #[test]
    fn build_weather_fns_uses_noaa_elevation_when_location_configured() {
        let mut snap = base_snapshot();
        snap.weather_condition = valid("sunny".to_owned());
        let (outdoor_fn, sun_fn) = build_weather_fns(&snap, Some((49.0, 6.0)), true, 5.0);
        assert!((outdoor_fn(START_MS) - 5.0).abs() < 1e-12);
        // Night timestamp: sun signal is 0 even with a sunny condition.
        let night = chrono::DateTime::parse_from_rfc3339("2026-01-15T00:00:00Z")
            .unwrap()
            .timestamp_millis();
        assert_eq!(sun_fn(night), 0.0);
        // Day timestamp: positive signal.
        let day = chrono::DateTime::parse_from_rfc3339("2026-01-15T11:00:00Z")
            .unwrap()
            .timestamp_millis();
        assert!(sun_fn(day) > 0.0);
    }

    // --- evaluate() sensors --------------------------------------------------------

    fn heating_decision() -> HeatingDecision {
        HeatingDecision {
            salon_target: Some(19.0),
            bedroom_target: Some(17.0),
            salon_demand: true,
            bedroom_demand: false,
            absence_tier: Some(AbsenceTier::Present),
            desired_mode: None,
            vicare_target: Some(19.0),
            commands: Vec::new(),
            alerts: Vec::new(),
            sensors: Vec::new(),
            // Fresh unlearned state: the heating pass would compute this.
            inertia_decision: Some("not_learned"),
            reason: crate::domain::heating::HeatingReason::Unknown,
            blocked_until_ms: None,
        }
    }

    #[test]
    fn evaluate_emits_three_finite_guarded_sensors_and_no_commands() {
        let snap = base_snapshot();
        let mut state = EngineState::default();
        let config = DomainConfig::default();
        let heating = heating_decision();
        let aeration = AerationDecision {
            chambre_active: false,
            salon_active: false,
            ..AerationDecision::default()
        };
        let context = build_context(&snap, &state, START_MS, &config);
        let decision = evaluate(
            &snap, &mut state, START_MS, &config, &heating, &aeration, &context,
        );
        assert!(decision.commands.is_empty());
        assert!(decision.alerts.is_empty());
        assert_eq!(decision.sensors.len(), 3);
        let ids: Vec<&str> = decision
            .sensors
            .iter()
            .map(|sensor| sensor.entity_id.as_str())
            .collect();
        assert_eq!(
            ids,
            [
                "sensor.hestia_salon_thermal_model",
                "sensor.hestia_chambre_thermal_model",
                "sensor.hestia_preheat_estimate"
            ]
        );
        // Fresh state: models are learning, preheat falls back to fixed.
        assert_eq!(decision.sensors[0].value, "learning");
        assert_eq!(decision.sensors[2].value, "180");
        assert_eq!(
            decision.sensors[2]
                .attributes
                .get("mode")
                .and_then(|v| v.as_str()),
            Some("fixed_fallback")
        );
        assert_eq!(
            decision.sensors[2]
                .attributes
                .get("inertia_shadow_decision")
                .and_then(|v| v.as_str()),
            Some("not_learned")
        );
        // Finite guard: no attribute may be NaN/inf/null.
        for sensor in &decision.sensors {
            for (key, value) in &sensor.attributes {
                assert!(!value.is_null(), "{key} must not be JSON null");
                if let Some(number) = value.as_f64() {
                    assert!(number.is_finite(), "{key} must be finite");
                }
            }
        }
        // Missing room sensors: model sensors become unavailable.
        let mut snap = base_snapshot();
        snap.salon_temperature = SensorReading::Unknown;
        snap.bedroom_temperature = SensorReading::Unknown;
        let mut state = EngineState::default();
        let context = build_context(&snap, &state, START_MS, &config);
        let decision = evaluate(
            &snap, &mut state, START_MS, &config, &heating, &aeration, &context,
        );
        assert_eq!(decision.sensors[0].value, "unavailable");
        assert_eq!(decision.sensors[1].value, "unavailable");
        assert_eq!(decision.sensors[2].value, "unknown");
    }

    #[test]
    fn evaluate_learns_over_repeated_ticks() {
        let sim = default_sim();
        let mut state = EngineState::default();
        let config = DomainConfig::default();
        let heating = heating_decision();
        let aeration = AerationDecision {
            chambre_active: false,
            salon_active: false,
            ..AerationDecision::default()
        };
        // Drive the engine-level evaluate over a synthetic 48 h at 5-min ticks.
        let mut t = 18.0_f64;
        let mut q = 0.0_f64;
        let mut thermo = false;
        for minute in (0..48 * 60).step_by(5) {
            let mut u = 0.0;
            let mut t_out = outdoor_at(minute);
            for step in 0..5 {
                let current_minute = minute + step;
                u = thermostat_u(current_minute, t, &mut thermo);
                t_out = outdoor_at(current_minute);
                let sun = sun_at(current_minute);
                let (q_next, q_avg) = q_after(q, u, 1.0, sim.tau, sim.tau_off);
                let delta =
                    ((sim.h - sim.c * t_out) * q_avg - sim.k * (t - t_out) + sim.s * sun) / 60.0;
                t += delta;
                q = q_next;
            }
            let mut snap = base_snapshot();
            snap.salon_temperature = valid(t);
            snap.outside_temperature = valid(t_out);
            snap.vicare_mode = if u > 0.5 {
                valid(crate::domain::types::VicareMode::ForcedNormal)
            } else {
                valid(crate::domain::types::VicareMode::ForcedReduced)
            };
            // Weather unconfigured: S = 0 in the engine path; the synthetic
            // sun exists only in the ground truth, so s stays 0 by design.
            let now_ms = START_MS + minute * 60_000;
            let context = build_context(&snap, &state, now_ms, &config);
            let _ = evaluate(
                &snap, &mut state, now_ms, &config, &heating, &aeration, &context,
            );
        }
        assert!(state.thermal.salon.windows_ingested > 50);
        let summary = state.thermal.salon.summary();
        assert!(summary.model.is_some());
        // h and k are recovered even without solar (s stays dropped at 0).
        let model = summary.model.unwrap();
        assert!((model.h - sim.h).abs() < 2.0, "h: {}", model.h);
        assert!((model.k - sim.k).abs() < 0.2, "k: {}", model.k);
        assert_eq!(model.s, 0.0, "no weather entity: s must stay dropped");
    }

    // --- Lot 2 build_context ------------------------------------------------------

    /// Snapshot with valid schedule targets at any hour (START_MS is late
    /// evening Paris time, so the night target applies).
    fn context_snapshot() -> WorldSnapshot {
        let mut snap = base_snapshot();
        snap.schedule_salon = valid(true);
        snap.schedule_bedroom = valid(true);
        snap.heating_salon_day = valid(19.0);
        snap.heating_salon_evening = valid(19.0);
        snap.heating_salon_night = valid(19.0);
        snap.heating_chambre_sleep = valid(17.0);
        snap.heating_chambre_eco = valid(16.0);
        snap.heating_chambre_away = valid(14.0);
        snap
    }

    #[test]
    fn build_context_falls_back_to_fixed_three_hours_when_unlearned() {
        let snap = context_snapshot();
        let state = EngineState::default();
        let config = DomainConfig::default();
        let context = build_context(&snap, &state, START_MS, &config);
        assert_eq!(context.boiler_preheat_before_ms, 180 * 60_000);
        assert_eq!(context.chambre_preheat_ms, None);
        assert_eq!(context.trigger_room, TriggerRoom::Both);
        assert!(context.salon_model.is_none());
        assert!(context.chambre_model.is_none());
        assert_eq!(context.salon_target_c, Some(19.0));
        assert_eq!(context.chambre_target_c, Some(17.0));
    }

    #[test]
    fn build_context_coordinates_learned_rooms() {
        let sim = default_sim();
        let mut state = EngineState::default();
        run_simulation(
            &sim,
            &mut state.thermal.salon,
            0,
            72 * 60,
            5,
            18.0,
            0.0,
            None,
        );
        run_simulation(
            &sim,
            &mut state.thermal.chambre,
            0,
            72 * 60,
            5,
            18.0,
            0.0,
            None,
        );
        assert!(state.thermal.salon.learned());
        assert!(state.thermal.chambre.learned());

        // Salon nearly at target (short preheat), chambre far below (long).
        let mut snap = context_snapshot();
        snap.salon_temperature = valid(18.5);
        snap.bedroom_temperature = valid(10.0);
        let config = DomainConfig::default();
        let context = build_context(&snap, &state, START_MS, &config);

        // Recompute the expected adaptive values with the same public
        // functions to validate the wiring (targets, temps, max, clamp).
        let (outdoor_fn, sun_fn) = build_weather_fns(&snap, None, false, 5.0);
        let salon_min = state
            .thermal
            .salon
            .recommended_preheat_minutes(18.5, 19.0, &*outdoor_fn, &*sun_fn, START_MS)
            .expect("learned salon must simulate");
        let chambre_min = state
            .thermal
            .chambre
            .recommended_preheat_minutes(10.0, 17.0, &*outdoor_fn, &*sun_fn, START_MS)
            .expect("learned chambre must simulate");
        let salon_ms = i64::from(salon_min) * 60_000;
        let chambre_ms = i64::from(chambre_min) * 60_000;
        // A 7 K chambre gap always needs more than a 0.5 K salon gap.
        assert!(chambre_ms > salon_ms + 60_000);

        assert_eq!(context.chambre_preheat_ms, Some(chambre_ms));
        assert_eq!(
            context.boiler_preheat_before_ms,
            salon_ms.max(chambre_ms).clamp(30 * 60_000, 360 * 60_000)
        );
        assert!((30 * 60_000..=360 * 60_000).contains(&context.boiler_preheat_before_ms));
        assert_eq!(
            context.trigger_room,
            plan_trigger_room(salon_ms, true, Some(chambre_ms))
        );
        assert_eq!(context.trigger_room, TriggerRoom::Chambre);
        assert!(context.salon_model.is_some());
        assert!(context.chambre_model.is_some());

        // Only the salon learned: no chambre lead time, salon triggers.
        let mut state = EngineState::default();
        run_simulation(
            &sim,
            &mut state.thermal.salon,
            0,
            72 * 60,
            5,
            18.0,
            0.0,
            None,
        );
        let context = build_context(&snap, &state, START_MS, &config);
        assert_eq!(context.chambre_preheat_ms, None);
        assert_eq!(context.trigger_room, TriggerRoom::Salon);
        assert_eq!(context.boiler_preheat_before_ms, salon_ms);
    }

    #[test]
    fn evaluate_uses_context_trigger_room_and_publishes_optimal_stop_flags() {
        let snap = base_snapshot();
        let mut state = EngineState::default();
        state.salon_optimal_stop_active = true;
        let config = DomainConfig::default();
        let heating = heating_decision();
        let aeration = AerationDecision {
            chambre_active: false,
            salon_active: false,
            ..AerationDecision::default()
        };
        let mut context = ThermalContext::shadow();
        context.trigger_room = TriggerRoom::Chambre;
        let decision = evaluate(
            &snap, &mut state, START_MS, &config, &heating, &aeration, &context,
        );
        // The real trigger room reaches the tracker and the sensor.
        assert_eq!(state.thermal.preheat.trigger_room, TriggerRoom::Chambre);
        let preheat = decision
            .sensors
            .iter()
            .find(|sensor| sensor.entity_id == "sensor.hestia_preheat_estimate")
            .expect("preheat sensor");
        assert_eq!(
            preheat
                .attributes
                .get("trigger_room")
                .and_then(|v| v.as_str()),
            Some("chambre")
        );
        // The optimal-stop flags reflect the actual state (false in Shadow
        // regulation, real values otherwise).
        assert_eq!(
            preheat
                .attributes
                .get("salon_optimal_stop_active")
                .and_then(|v| v.as_bool()),
            Some(true)
        );
        assert_eq!(
            preheat
                .attributes
                .get("chambre_optimal_stop_active")
                .and_then(|v| v.as_bool()),
            Some(false)
        );
    }
    // PART 1 — blocks A-D: solar pins, q_after, ThermalFit direct, integrate_q/reanchor_q

    // --- Lot 2 triage (batch 5): targeted pins for surviving mutants --------

    /// Absolute/relative tolerance assert for pinned f64 values.
    fn assert_close(got: f64, expected: f64) {
        assert!(
            (got - expected).abs() <= 1e-12 * expected.abs().max(1.0),
            "got {got:e} expected {expected:e}"
        );
    }

    /// Hard-coded forgetting factor (0.5^(1/672)); NOT the private constant.
    const F_LITERAL: f64 = 0.9989690627626235;

    #[test]
    fn forget_factor_matches_the_locked_half_life_math() {
        // 14 days * 24 h * 60 min / 30 min = 672 windows per half-life.
        assert_close(forget_factor(), F_LITERAL);
        assert_close(1.0 - forget_factor(), 0.0010309372373764614);
    }

    #[test]
    fn condition_cover_trims_and_folds_case() {
        assert_eq!(condition_cover(" sunny "), Some(0.1));
        assert_eq!(condition_cover("\tCloudy\n"), Some(0.9));
        assert_eq!(condition_cover("PARTLYCLOUDY"), Some(0.5));
        assert_eq!(condition_cover("  "), None);
    }

    #[test]
    fn sun_signal_boundaries_and_exact_pins() {
        // Elevation exactly 0 is night even with no cover information.
        assert_eq!(sun_signal(0.0, None, None), Some(0.0));
        assert_eq!(sun_signal(0.0, Some(f64::NAN), None), Some(0.0));
        // A non-finite cloud coverage falls back to the condition table.
        assert_eq!(
            sun_signal(30.0, Some(f64::NAN), Some("cloudy")),
            Some(0.23790677194631024)
        );
        // sin is clamped at 0 for elevations past 180 degrees.
        assert_eq!(sun_signal(200.0, Some(50.0), None), Some(0.0));
        // Exact pins (kill arithmetic mutants inside the formula).
        assert_close(
            sun_signal(30.0, Some(50.0), None).unwrap(),
            0.46447539297241247,
        );
        assert_close(
            sun_signal(45.0, Some(0.0), None).unwrap(),
            0.7071067811865475,
        );
        assert_close(
            sun_signal(10.0, Some(20.0), None).unwrap(),
            0.17310086754673884,
        );
        assert_close(
            sun_signal(30.0, None, Some("cloudy")).unwrap(),
            0.23790677194631024,
        );
    }

    #[test]
    fn cloud_factor_and_cover_fraction_exact_pins() {
        assert_close(cloud_factor(0.5), 0.928950785944825);
        assert_close(cloud_factor(0.3), 0.9874895327760099);
        assert_close(cloud_factor(0.9), 0.47581354389262054);
        assert_close(cover_fraction(37.0), 0.37);
    }

    #[test]
    fn noaa_elevation_exact_pins() {
        let t1 = chrono::DateTime::parse_from_rfc3339("2026-03-20T12:00:00Z")
            .unwrap()
            .timestamp_millis();
        let t2 = chrono::DateTime::parse_from_rfc3339("2026-01-15T11:00:00Z")
            .unwrap()
            .timestamp_millis();
        let t3 = chrono::DateTime::parse_from_rfc3339("2026-07-15T12:00:00Z")
            .unwrap()
            .timestamp_millis();
        assert_close(noaa_elevation_deg(t1, 0.0, 0.0), 87.90757572643605);
        assert_close(noaa_elevation_deg(t1, 49.0, 6.0), 40.42104502456184);
        assert_close(noaa_elevation_deg(t2, 49.0, 6.0), 19.01862226164714);
        assert_close(noaa_elevation_deg(t3, 49.0, 6.0), 62.424628804789826);
        assert_close(noaa_elevation_deg(t2, -33.9, 151.2), -19.59029259678435);
    }

    #[test]
    fn solar_signal_elevation_zero_is_night_not_outage() {
        // Elevation exactly 0.0: night branch, never disturbed, even when the
        // weather reading is unavailable (a `<` mutant would fall through to
        // the outage branch and report disturbed).
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(0.0);
        snap.weather_condition = SensorReading::Unavailable;
        snap.weather_cloud_coverage = SensorReading::Unavailable;
        assert_eq!(solar_signal(&snap, &weather_config()), (0.0, false));
    }

    #[test]
    fn q_after_exact_pins_and_guards() {
        // Exact pins kill formula mutants (q_avg was previously only bounded).
        let (e, a) = q_after(0.0, 1.0, 10.0, 30.0, 90.0);
        assert_close(e, 0.28346868942621073);
        assert_close(a, 0.1495939317213678);
        let (e, a) = q_after(1.0, 0.0, 10.0, 30.0, 90.0);
        assert_close(e, 0.8948393168143698);
        assert_close(a, 0.9464461486706719);
        let (e, a) = q_after(0.2, 0.8, 7.0, 45.0, 90.0);
        assert_close(e, 0.2864362859526408);
        assert_close(a, 0.24433816173302292);
        // Guard mutants: non-positive or NaN minutes return (q, q) unchanged.
        assert_eq!(q_after(0.3, 1.0, -5.0, 30.0, 90.0), (0.3, 0.3));
        assert_eq!(q_after(0.3, 1.0, f64::NAN, 30.0, 90.0), (0.3, 0.3));
        // NaN command: guarded, never NaN propagation.
        assert_eq!(q_after(0.3, f64::NAN, 5.0, 30.0, 90.0), (0.3, 0.3));
        // NaN time constant: instant follow, never NaN.
        assert_eq!(q_after(0.3, 1.0, 5.0, f64::NAN, 90.0), (1.0, 1.0));
        assert_eq!(q_after(0.3, 0.0, 5.0, 30.0, f64::NAN), (0.0, 0.0));
    }

    #[test]
    fn huber_weight_exact_pins() {
        assert_close(ThermalFit::huber_weight(10.0), 0.25);
        assert_close(ThermalFit::huber_weight(-10.0), 0.25);
        assert_close(ThermalFit::huber_weight(5.0), 0.5);
        assert_eq!(ThermalFit::huber_weight(2.5), 1.0);
        assert_eq!(ThermalFit::huber_weight(0.0), 1.0);
        assert!(ThermalFit::huber_weight(f64::NAN).is_nan());
    }

    #[test]
    fn thermal_fit_add_accumulates_and_decays_exactly() {
        let mut fit = ThermalFit::new(30.0, 30.0);
        // First ingestion on a fresh fit: the decay is a no-op.
        fit.add([1.0, 2.0, 3.0, 4.0], 5.0, 0.5, 2.0);
        assert_eq!(fit.a11, 0.5);
        assert_eq!(fit.a12, 1.0);
        assert_eq!(fit.a13, 1.5);
        assert_eq!(fit.a14, 2.0);
        assert_eq!(fit.a22, 2.0);
        assert_eq!(fit.a23, 3.0);
        assert_eq!(fit.a24, 4.0);
        assert_eq!(fit.a33, 4.5);
        assert_eq!(fit.a34, 6.0);
        assert_eq!(fit.a44, 8.0);
        assert_eq!(fit.b1, 2.5);
        assert_eq!(fit.b2, 5.0);
        assert_eq!(fit.b3, 7.5);
        assert_eq!(fit.b4, 10.0);
        assert_eq!(fit.error, 1.0); // 0.5 * |2.0|
        assert_eq!(fit.weight, 0.5);
        assert_eq!(fit.usual, 0.0); // w = 0.5 < 1.0
        assert_eq!(fit.select_err, 1.0); // min(2.0, cap 1.0), unweighted
        assert_eq!(fit.select_w, 1.0);
        assert_eq!(fit.windows, 1);

        // Second ingestion: every decayed sum is multiplied by f first.
        fit.add([1.0, 0.0, 0.0, 0.0], 1.0, 1.0, 0.5);
        assert_close(fit.a11, 0.5 * F_LITERAL + 1.0);
        assert_close(fit.a12, 1.0 * F_LITERAL);
        assert_close(fit.a22, 2.0 * F_LITERAL);
        assert_close(fit.b1, 2.5 * F_LITERAL + 1.0);
        assert_close(fit.b2, 5.0 * F_LITERAL);
        assert_close(fit.error, 1.0 * F_LITERAL + 0.5);
        assert_close(fit.weight, 0.5 * F_LITERAL + 1.0);
        assert_close(fit.usual, 1.0); // w = 1.0 >= 1.0 exactly
        assert_close(fit.select_err, 1.0 * F_LITERAL + 0.5); // min(0.5, 1.0)
        assert_close(fit.select_w, 1.0 * F_LITERAL + 1.0);
        assert_eq!(fit.windows, 2);
    }

    #[test]
    fn thermal_fit_matrix_assembles_the_symmetric_normal_equations() {
        let mut fit = ThermalFit::default();
        fit.a11 = 1.0;
        fit.a12 = 2.0;
        fit.a13 = 3.0;
        fit.a14 = 4.0;
        fit.a22 = 5.0;
        fit.a23 = 6.0;
        fit.a24 = 7.0;
        fit.a33 = 8.0;
        fit.a34 = 9.0;
        fit.a44 = 10.0;
        fit.b1 = 11.0;
        fit.b2 = 12.0;
        fit.b3 = 13.0;
        fit.b4 = 14.0;
        let (a, b) = fit.matrix();
        assert_eq!(
            a,
            [
                [1.0, 2.0, 3.0, 4.0],
                [2.0, 5.0, 6.0, 7.0],
                [3.0, 6.0, 8.0, 9.0],
                [4.0, 7.0, 9.0, 10.0]
            ]
        );
        assert_eq!(b, [11.0, 12.0, 13.0, 14.0]);
    }

    #[test]
    fn drop_parameter_fixates_one_parameter_to_zero() {
        let mut a = [
            [1.0, 2.0, 3.0, 4.0],
            [5.0, 6.0, 7.0, 8.0],
            [9.0, 10.0, 11.0, 12.0],
            [13.0, 14.0, 15.0, 16.0],
        ];
        let mut b = [1.0, 2.0, 3.0, 4.0];
        drop_parameter(&mut a, &mut b, 2);
        assert_eq!(
            a,
            [
                [1.0, 2.0, 0.0, 4.0],
                [5.0, 6.0, 0.0, 8.0],
                [0.0, 0.0, 1.0, 0.0],
                [13.0, 14.0, 0.0, 16.0]
            ]
        );
        assert_eq!(b, [1.0, 2.0, 0.0, 4.0]);
    }

    #[test]
    fn gauss_solve_pins_pivoting_singularity_and_the_epsilon_boundary() {
        // Diagonal system: exact solution.
        let a = [
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 4.0, 0.0, 0.0],
            [0.0, 0.0, 5.0, 0.0],
            [0.0, 0.0, 0.0, 10.0],
        ];
        assert_eq!(
            gauss_solve(&a, &[2.0, 8.0, 15.0, 30.0]),
            Some([1.0, 2.0, 3.0, 3.0])
        );
        // Partial pivoting must swap rows to avoid a zero pivot.
        let a = [
            [0.0, 1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 2.0, 0.0],
            [0.0, 0.0, 0.0, 3.0],
        ];
        assert_eq!(
            gauss_solve(&a, &[1.0, 2.0, 4.0, 9.0]),
            Some([2.0, 1.0, 2.0, 3.0])
        );
        // Dense system with a known solution (kills elimination-loop mutants).
        let a = [
            [2.0, 1.0, 0.0, 0.0],
            [1.0, 2.0, 1.0, 0.0],
            [0.0, 1.0, 2.0, 1.0],
            [0.0, 0.0, 1.0, 2.0],
        ];
        let x = gauss_solve(&a, &[4.0, 8.0, 12.0, 11.0]).expect("non-singular");
        for (got, want) in x.iter().zip([1.0, 2.0, 3.0, 4.0]) {
            assert_close(*got, want);
        }
        // Singular matrix: None, never a panic or inf.
        let a = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        assert_eq!(gauss_solve(&a, &[1.0, 0.0, 1.0, 1.0]), None);
        // Pivot exactly at the 1e-12 epsilon is accepted (strict <).
        let a = [
            [1e-12, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        assert_eq!(
            gauss_solve(&a, &[1e-12, 1.0, 1.0, 1.0]),
            Some([1.0, 1.0, 1.0, 1.0])
        );
    }

    /// Craft a fit whose ridge-augmented solve returns `theta` (diagonal
    /// normal equations: 0.99 + RIDGE 0.01 = 1.0 exactly; a44 = 1.99 -> 2.0
    /// so `s` survives the SUN_MIN guard when theta[3] > 0).
    fn crafted_fit(theta: [f64; 4], tau_min: f64, tau_off_min: f64, q: f64) -> ThermalFit {
        let mut fit = ThermalFit::new(tau_min, tau_off_min);
        fit.a11 = 0.99;
        fit.a22 = 0.99;
        fit.a33 = 0.99;
        fit.a44 = 1.99;
        fit.b1 = theta[0] - 0.01; // RIDGE * PRIOR[0] = 0.01 * 1.0
        fit.b2 = theta[1];
        fit.b3 = theta[2];
        fit.b4 = 2.0 * theta[3];
        fit.q = q;
        fit.error = 0.0;
        fit.weight = 1.0; // sigma = 0 -> t-stat variance 0 -> s kept
        fit
    }

    #[test]
    fn solve_guards_drop_parameters_at_their_exact_boundaries() {
        // Happy path: all four parameters kept.
        let fit = crafted_fit([2.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(2.0).expect("solvable");
        for (got, want) in theta.iter().zip([2.0, 0.05, 0.3, 0.5]) {
            assert_close(*got, want);
        }
        // h == 0.0 exactly: rejected (a `<` mutant would accept it).
        let fit = crafted_fit([0.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        assert_eq!(fit.solve(2.0), None);
        // h < 0: rejected.
        let fit = crafted_fit([-1.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        assert_eq!(fit.solve(2.0), None);
        // k < 0: k is dropped and fixed to 0, the rest is kept.
        let fit = crafted_fit([2.0, 0.05, -0.3, 0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(2.0).expect("solvable after dropping k");
        assert_close(theta[0], 2.0);
        assert_close(theta[1], 0.05);
        assert_eq!(theta[2], 0.0);
        assert_close(theta[3], 0.5);
        // Outdoor spread below 1.0: c dropped.
        let fit = crafted_fit([2.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(0.5).expect("solvable after dropping c");
        assert_eq!(theta[1], 0.0);
        assert_close(theta[0], 2.0);
        // Spread exactly 1.0: c kept (a `<=` mutant would drop it).
        let fit = crafted_fit([2.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(1.0).expect("solvable");
        assert_close(theta[1], 0.05);
        // h - c * 20 == 0.0 exactly at the curve check: c dropped (strict
        // `<=`; a `<` mutant would keep c).
        let fit = crafted_fit([10.0, 0.5, 0.3, 0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(2.0).expect("solvable after dropping c");
        assert_eq!(theta[1], 0.0);
        assert_close(theta[0], 10.0);
        // h - c * t > 0 on both curve checks: c kept.
        let fit = crafted_fit([10.0, 0.02, 0.3, 0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(2.0).expect("solvable");
        assert_close(theta[1], 0.02);
        // a44 below SUN_MIN (stored value, pre-ridge): s dropped.
        let mut fit = crafted_fit([2.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        fit.a44 = 0.5;
        fit.b4 = 0.5;
        let theta = fit.solve(2.0).expect("solvable after dropping s");
        assert_eq!(theta[3], 0.0);
        // a44 exactly at SUN_MIN (1.0 stored): s kept (a `<=` mutant drops).
        let mut fit = crafted_fit([2.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        fit.a44 = 1.0;
        fit.b4 = 1.01 * 0.5;
        let theta = fit.solve(2.0).expect("solvable");
        assert_close(theta[3], 0.5);
        // theta[3] < 0: s dropped and fixed to 0.
        let fit = crafted_fit([2.0, 0.05, 0.3, -0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(2.0).expect("solvable after dropping s");
        assert_eq!(theta[3], 0.0);
        // t-statistic: large residual scale drops s ...
        let mut fit = crafted_fit([2.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        fit.error = 10.0;
        fit.weight = 1.0; // sigma = 10 -> 5 * sqrt(100 * 0.5) ~ 35 > 0.5
        let theta = fit.solve(2.0).expect("solvable after dropping s");
        assert_eq!(theta[3], 0.0);
        // ... while a large s survives it (SUN_T_MIN mutant killer).
        let mut fit = crafted_fit([2.0, 0.05, 0.3, 40.0], 45.0, 90.0, 0.0);
        fit.error = 10.0;
        fit.weight = 1.0;
        let theta = fit.solve(2.0).expect("solvable");
        assert_close(theta[3], 40.0);
        // All three drops needed: the re-solve loop must run 4 iterations.
        let fit = crafted_fit([2.0, 0.15, -0.3, -0.5], 45.0, 90.0, 0.0);
        let theta = fit.solve(2.0).expect("solvable after three drops");
        assert_close(theta[0], 2.0);
        assert_eq!(theta[1], 0.0);
        assert_eq!(theta[2], 0.0);
        assert_eq!(theta[3], 0.0);
    }

    #[test]
    fn integrate_q_and_reanchor_q_pin_the_output_state() {
        let mut fit = ThermalFit::new(10.0, 20.0);
        fit.q = 1.0;
        fit.integrate_q(0.0, 10.0, 5.0);
        // q_after(1, 0, 10, 10, 20) = (0.6065306597126334, 0.7869386805747332)
        assert_close(fit.q, 0.6065306597126334);
        assert_close(fit.q_area, 0.7869386805747332 * 10.0);
        assert_close(fit.q_out_area, 5.0 * 0.7869386805747332 * 10.0);
        // Re-anchor after a discontinuity: q follows the command, areas reset.
        fit.reanchor_q(0.25);
        assert_eq!(fit.q, 0.25);
        assert_eq!(fit.q_area, 0.0);
        assert_eq!(fit.q_out_area, 0.0);
    }

    #[test]
    fn solve_keeps_s_when_the_residual_weight_is_exactly_zero() {
        // `self.weight > 0.0` is false at weight == 0.0, so sigma falls back
        // to 0.0 and the t-stat variance is 0: s is kept. A `>=` mutant would
        // compute sigma = error / 0.0 = inf, get an infinite variance and
        // drop s.
        let mut fit = crafted_fit([2.0, 0.05, 0.3, 0.5], 45.0, 90.0, 0.0);
        fit.error = 10.0;
        fit.weight = 0.0;
        let theta = fit.solve(2.0).expect("solvable");
        assert_close(theta[3], 0.5);
    }
    // PART 2 (revised) — blocks E-H: is_clean, observe flow, close_window, reselect, accessors

    #[test]
    fn is_clean_requires_every_conjunct() {
        let clean = RoomObservation {
            temp_c: Some(19.0),
            outdoor_c: Some(5.0),
            sun: 0.0,
            u: Some(1.0),
            disturbed: false,
        };
        assert!(clean.is_clean());
        // Each conjunct violated alone must make the observation unclean.
        assert!(!RoomObservation {
            disturbed: true,
            ..clean
        }
        .is_clean());
        assert!(!RoomObservation { u: None, ..clean }.is_clean());
        assert!(!RoomObservation {
            temp_c: None,
            ..clean
        }
        .is_clean());
        assert!(!RoomObservation {
            temp_c: Some(f64::NAN),
            ..clean
        }
        .is_clean());
        assert!(!RoomObservation {
            temp_c: Some(f64::INFINITY),
            ..clean
        }
        .is_clean());
        assert!(!RoomObservation {
            outdoor_c: None,
            ..clean
        }
        .is_clean());
        assert!(!RoomObservation {
            outdoor_c: Some(f64::NAN),
            ..clean
        }
        .is_clean());
        assert!(!RoomObservation {
            sun: f64::NAN,
            ..clean
        }
        .is_clean());
        assert!(!RoomObservation {
            sun: f64::INFINITY,
            ..clean
        }
        .is_clean());
    }

    #[test]
    fn start_fresh_reanchors_q_to_zero_when_the_command_is_unknown() {
        let mut learner = RoomThermalLearner::default();
        learner.observe(
            START_MS,
            RoomObservation {
                temp_c: Some(19.0),
                outdoor_c: Some(5.0),
                sun: 0.0,
                u: None,
                disturbed: true,
            },
        );
        // unwrap_or(0.0): an unknown command re-anchors q to 0.0, not 1.0.
        assert_eq!(learner.fits[0].q, 0.0);
        assert_eq!(learner.fits[21].q, 0.0);
        assert_eq!(learner.window.start_ms, None);
        assert!(!learner.last_obs.unwrap().clean);
        // A clean observation starts a window anchored at its temperature.
        learner.observe(START_MS + 60_000, clean_obs(19.5, 5.0, 0.0, 1.0));
        assert_eq!(learner.window.start_ms, Some(START_MS + 60_000));
        assert_eq!(learner.window.start_temp_c, 19.5);
        assert_eq!(learner.fits[0].q, 1.0);
    }

    #[test]
    fn integrate_interval_uses_trapezoid_areas_and_the_previous_command() {
        let mut learner = RoomThermalLearner::default();
        learner.observe(START_MS, clean_obs(19.0, 5.0, 0.25, 1.0));
        // The command drops to 0 at the second observation, but the interval
        // integrates the ZOH command of the PREVIOUS observation (u = 1.0).
        learner.observe(START_MS + 10 * 60_000, clean_obs(21.0, 7.0, 0.75, 0.0));
        assert_eq!(learner.window.duration_min, 10.0);
        assert_eq!(learner.window.t_area, 0.5 * (19.0 + 21.0) * 10.0);
        assert_eq!(learner.window.t_out_area, 0.5 * (5.0 + 7.0) * 10.0);
        assert_eq!(learner.window.s_area, 0.5 * (0.25 + 0.75) * 10.0);
        // Candidate 0 (tau = 0) follows the command instantly: q_avg = 1.0.
        assert_eq!(learner.fits[0].q_area, 1.0 * 10.0);
        assert_eq!(learner.fits[0].q_out_area, 6.0 * 1.0 * 10.0);
        assert_eq!(learner.fits[0].q, 1.0);
    }

    #[test]
    fn observe_integrates_a_gap_of_exactly_twenty_minutes() {
        let mut learner = RoomThermalLearner::default();
        learner.observe(START_MS, clean_obs(19.0, 5.0, 0.0, 1.0));
        // dt == MAX_GAP_MINUTES (20.0) exactly: integrated, not dropped.
        learner.observe(START_MS + 20 * 60_000, clean_obs(19.0, 5.0, 0.0, 1.0));
        assert_eq!(learner.window.duration_min, 20.0);
        assert!(learner.fits[0].q_area > 0.0);
        // dt just above 20 minutes: the window is dropped and re-anchored.
        let mut learner = RoomThermalLearner::default();
        learner.observe(START_MS, clean_obs(19.0, 5.0, 0.0, 1.0));
        learner.observe(START_MS + 20 * 60_000 + 1, clean_obs(19.0, 5.0, 0.0, 1.0));
        assert_eq!(learner.window.duration_min, 0.0);
        assert_eq!(learner.fits[0].q_area, 0.0);
    }

    /// Craft an in-progress 30-minute window and close it directly. Every
    /// candidate gets the same `q_area` so the heat/idle classification (which
    /// reads the *selected* candidate) is deterministic, and `q_out_area` is
    /// zeroed so feature 1 is exactly 0.
    fn close_crafted_window(learner: &mut RoomThermalLearner, q_area: f64, temp_now: f64) {
        close_crafted_window_full(learner, q_area, 0.0, 570.0, 150.0, temp_now);
    }

    #[allow(clippy::too_many_arguments)]
    fn close_crafted_window_full(
        learner: &mut RoomThermalLearner,
        q_area: f64,
        q_out_area: f64,
        t_area: f64,
        t_out_area: f64,
        temp_now: f64,
    ) {
        learner.window = WindowAccumulator {
            start_ms: Some(START_MS),
            start_temp_c: 19.0,
            duration_min: 30.0,
            t_area,
            t_out_area,
            s_area: 0.0,
        };
        for fit in &mut learner.fits {
            fit.q_area = q_area;
            fit.q_out_area = q_out_area;
        }
        let obs = clean_obs(temp_now, 5.0, 0.0, 0.0);
        learner.close_window(START_MS + 30 * 60_000, &obs);
    }

    #[test]
    fn close_window_classifies_heat_and_idle_at_the_exact_boundaries() {
        // q_mean == 0.5 exactly: heat window (>= boundary).
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 15.0, 19.0);
        assert_eq!(learner.heat_windows, 1.0);
        assert_eq!(learner.idle_windows, 0.0);
        // q_mean == 0.2 exactly: idle window (<= boundary).
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 6.0, 19.0);
        assert_eq!(learner.heat_windows, 0.0);
        assert_eq!(learner.idle_windows, 1.0);
        // Between the thresholds: neither (0.3, 0.45, 0.25).
        for q_area in [9.0, 13.5, 7.5] {
            let mut learner = RoomThermalLearner::default();
            close_crafted_window(&mut learner, q_area, 19.0);
            assert_eq!(learner.heat_windows, 0.0, "q_area {q_area}");
            assert_eq!(learner.idle_windows, 0.0, "q_area {q_area}");
        }
        // Outside the thresholds on both sides (constant mutant killers).
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 16.5, 19.0); // 0.55
        assert_eq!(learner.heat_windows, 1.0);
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 4.5, 19.0); // 0.15
        assert_eq!(learner.idle_windows, 1.0);
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 3.0, 19.0); // 0.1
        assert_eq!(learner.idle_windows, 1.0);
    }

    #[test]
    fn close_window_decays_counters_once_per_ingested_window() {
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 15.0, 19.0);
        close_crafted_window(&mut learner, 15.0, 19.0);
        // heat = (1.0 * f) + 1.0 after the second ingestion.
        assert_close(learner.heat_windows, F_LITERAL + 1.0);
        assert_eq!(learner.windows_ingested, 2);
    }

    #[test]
    fn close_window_outdoor_statistics_pin_the_pull_and_the_first_window() {
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 15.0, 19.0);
        // First ingested window initializes min/max directly.
        assert_eq!(learner.outdoor_min_c, 5.0);
        assert_eq!(learner.outdoor_max_c, 5.0);
        assert_eq!(learner.outdoor_sum, 5.0);
        assert_eq!(learner.outdoor_weight, 1.0);
        // Second window at outdoor mean 9.0 (t_out_area 270 / 30 min).
        close_crafted_window_full(&mut learner, 15.0, 0.0, 570.0, 270.0, 19.0);
        let pull = 1.0 - F_LITERAL;
        assert_close(learner.outdoor_sum, 5.0 * F_LITERAL + 9.0);
        assert_close(learner.outdoor_weight, F_LITERAL + 1.0);
        assert_close(learner.outdoor_min_c, 5.0 + (9.0 - 5.0) * pull);
        assert_eq!(learner.outdoor_max_c, 9.0);
    }

    #[test]
    fn close_window_with_zero_duration_ingests_nothing() {
        let mut learner = RoomThermalLearner::default();
        learner.window = WindowAccumulator {
            start_ms: Some(START_MS),
            start_temp_c: 19.0,
            duration_min: 0.0,
            t_area: 0.0,
            t_out_area: 0.0,
            s_area: 0.0,
        };
        let obs = clean_obs(19.0, 5.0, 0.0, 0.0);
        learner.close_window(START_MS, &obs);
        assert_eq!(learner.windows_ingested, 0);
        assert_eq!(learner.fits[0].windows, 0);
        assert_eq!(learner.window.start_ms, None);
    }

    #[test]
    fn close_window_applies_huber_only_from_ten_windows_on() {
        // residual = y - features·theta = 20.0 - 0.0 = 20.0 (> ROBUST_LIMIT).
        // fits[0].windows == 10 == ROBUST_MIN_WINDOWS: Huber applies, weight
        // 0.125 < 1.0, so `usual` is NOT incremented.
        let mut learner = RoomThermalLearner::default();
        learner.fits[0].windows = 10;
        close_crafted_window(&mut learner, 0.0, 29.0);
        assert_eq!(learner.fits[0].usual, 0.0);
        assert_close(learner.fits[0].weight, 0.125);
        // fits[0].windows == 9: no Huber yet, weight 1.0, usual incremented.
        let mut learner = RoomThermalLearner::default();
        learner.fits[0].windows = 9;
        close_crafted_window(&mut learner, 0.0, 29.0);
        assert_eq!(learner.fits[0].usual, 1.0);
        assert_close(learner.fits[0].weight, 1.0);
    }

    #[test]
    fn close_window_ingests_features_residual_and_counts_exactly() {
        // Constant 30-minute window: temp 19 -> 19 (y = 0), outdoor 5.
        // Every candidate: q_area = 30 (q_mean = 1.0), q_out_area = 150.
        let mut learner = RoomThermalLearner::default();
        close_crafted_window_full(&mut learner, 30.0, 150.0, 570.0, 150.0, 19.0);
        let fit = &learner.fits[0];
        // features = [1.0, -5.0, -14.0, 0.0]; theta = PRIOR [1,0,0,0] (fresh
        // sums, spread 0 -> c and s dropped); residual = 0 - 1.0 = -1.0.
        assert_eq!(fit.windows, 1);
        assert_close(fit.a11, 1.0);
        assert_close(fit.a12, -5.0);
        assert_close(fit.a13, -14.0);
        assert_close(fit.a14, 0.0);
        assert_close(fit.a22, 25.0);
        assert_close(fit.a23, 70.0);
        assert_close(fit.a33, 196.0);
        assert_close(fit.a44, 0.0);
        assert_close(fit.b1, 0.0);
        assert_close(fit.error, 1.0); // |residual| * weight 1.0
        assert_close(fit.weight, 1.0);
        assert_close(fit.usual, 1.0);
        assert_close(fit.select_err, 1.0); // min(1.0, cap 1.0)
        assert_close(fit.select_w, 1.0);
        // The window restarts at the closing observation.
        assert_eq!(learner.window.start_ms, Some(START_MS + 30 * 60_000));
        assert_eq!(learner.window.start_temp_c, 19.0);
        assert_eq!(learner.window.duration_min, 0.0);
        assert_eq!(learner.fits[0].q_area, 0.0);
        // Heat classification: q_mean = 30/30 = 1.0 >= 0.5.
        assert_eq!(learner.heat_windows, 1.0);
    }

    #[test]
    fn close_window_computes_y_from_the_temperature_rise() {
        // Temp rises 19 -> 20 over 30 minutes: y = 1.0 / 0.5 h = 2.0 °C/h.
        let mut learner = RoomThermalLearner::default();
        close_crafted_window_full(&mut learner, 30.0, 150.0, 585.0, 150.0, 20.0);
        let fit = &learner.fits[0];
        // features = [1.0, -5.0, -14.5, 0.0]; residual = 2.0 - 1.0 = 1.0.
        assert_close(fit.b1, 2.0); // w * x0 * y = 1 * 1 * 2
        assert_close(fit.b2, -10.0); // 1 * -5 * 2
        assert_close(fit.b3, -29.0); // 1 * -14.5 * 2
        assert_close(fit.error, 1.0);
        assert_close(fit.select_err, 1.0);
    }

    #[test]
    fn reselect_picks_the_lowest_capped_mae_with_stable_ties() {
        // Tie between candidates 2 and 5: the first (lowest index) wins.
        let mut learner = RoomThermalLearner::default();
        for index in [2usize, 5] {
            learner.fits[index].windows = 3;
            learner.fits[index].select_w = 3.0;
            learner.fits[index].select_err = 0.9;
        }
        learner.reselect();
        assert_eq!(learner.selected, Some(2));
        // A strictly better error wins regardless of index order.
        let mut learner = RoomThermalLearner::default();
        learner.fits[2].windows = 3;
        learner.fits[2].select_w = 3.0;
        learner.fits[2].select_err = 0.9;
        learner.fits[5].windows = 3;
        learner.fits[5].select_w = 3.0;
        learner.fits[5].select_err = 0.6;
        learner.reselect();
        assert_eq!(learner.selected, Some(5));
        // Candidates with fewer windows than the maximum are skipped.
        let mut learner = RoomThermalLearner::default();
        learner.fits[2].windows = 3;
        learner.fits[2].select_w = 3.0;
        learner.fits[2].select_err = 0.9;
        learner.fits[5].windows = 2;
        learner.fits[5].select_w = 2.0;
        learner.fits[5].select_err = 0.02;
        learner.reselect();
        assert_eq!(learner.selected, Some(2));
        // select_w <= 0 is skipped even with a winning (negative) error.
        let mut learner = RoomThermalLearner::default();
        learner.fits[2].windows = 3;
        learner.fits[2].select_w = 3.0;
        learner.fits[2].select_err = 0.9;
        learner.fits[5].windows = 3;
        learner.fits[5].select_w = 0.0;
        learner.fits[5].select_err = -100.0;
        learner.reselect();
        assert_eq!(learner.selected, Some(2));
        // An unsolvable candidate (h <= 0) is skipped.
        let mut learner = RoomThermalLearner::default();
        learner.fits[2].windows = 3;
        learner.fits[2].select_w = 3.0;
        learner.fits[2].select_err = 0.9;
        learner.fits[5].windows = 3;
        learner.fits[5].select_w = 3.0;
        learner.fits[5].select_err = 0.1;
        learner.fits[5].b1 = -100.0;
        learner.reselect();
        assert_eq!(learner.selected, Some(2));
        // No windows at all: nothing is selected.
        let mut learner = RoomThermalLearner::default();
        learner.reselect();
        assert_eq!(learner.selected, None);
    }

    #[test]
    fn learned_and_outdoor_accessors_pin_their_boundaries() {
        let mut learner = RoomThermalLearner::default();
        assert!(!learner.learned());
        learner.heat_windows = 8.0;
        learner.idle_windows = 8.0;
        assert!(learner.learned(), ">= 8.0 on both counts");
        learner.heat_windows = 7.999;
        assert!(!learner.learned());
        learner.heat_windows = 8.5;
        learner.idle_windows = 7.5;
        assert!(!learner.learned());
        learner.idle_windows = 8.5;
        assert!(learner.learned());

        // outdoor_mean_c: None while the weight is exactly 0 (a >= mutant
        // would divide 0.0 / 0.0 and return Some(NaN)).
        let mut learner = RoomThermalLearner::default();
        assert_eq!(learner.outdoor_mean_c(), None);
        learner.outdoor_sum = 10.0;
        learner.outdoor_weight = 2.0;
        assert_eq!(learner.outdoor_mean_c(), Some(5.0));
        // outdoor_or falls back only when there is no statistic.
        let mut learner = RoomThermalLearner::default();
        assert_eq!(learner.outdoor_or(7.5), 7.5);
        learner.outdoor_sum = 10.0;
        learner.outdoor_weight = 2.0;
        assert_eq!(learner.outdoor_or(7.5), 5.0);
        // outdoor_spread_c clamps at 0 when min > max.
        let mut learner = RoomThermalLearner::default();
        learner.outdoor_min_c = 9.0;
        learner.outdoor_max_c = 5.0;
        assert_eq!(learner.outdoor_spread_c(), 0.0);
        learner.outdoor_min_c = 5.0;
        learner.outdoor_max_c = 9.0;
        assert_eq!(learner.outdoor_spread_c(), 4.0);
    }

    /// Craft a learner whose selected fit solves to `theta`.
    fn crafted_learner(
        theta: [f64; 4],
        tau_min: f64,
        tau_off_min: f64,
        q: f64,
        heat: f64,
        idle: f64,
    ) -> RoomThermalLearner {
        let mut learner = RoomThermalLearner::default();
        learner.fits[0] = crafted_fit(theta, tau_min, tau_off_min, q);
        learner.selected = Some(0);
        learner.heat_windows = heat;
        learner.idle_windows = idle;
        learner.outdoor_min_c = 0.0;
        learner.outdoor_max_c = 5.0; // spread 5.0 keeps c
        learner
    }

    #[test]
    fn model_maps_the_solved_parameters_and_fit_state() {
        let learner = RoomThermalLearner::default();
        assert_eq!(learner.model(), None, "nothing selected");
        let mut learner = crafted_learner([10.0, 0.02, 0.4, 0.0], 45.0, 90.0, 0.33, 8.0, 8.0);
        let model = learner.model().expect("solvable selected fit");
        assert_close(model.h, 10.0);
        assert_close(model.c, 0.02);
        assert_close(model.k, 0.4);
        assert_eq!(model.s, 0.0);
        assert_eq!(model.tau_min, 45.0);
        assert_eq!(model.tau_off_min, 90.0);
        assert_eq!(model.q_now, 0.33);
        // An unsolvable selected fit yields no model.
        learner.fits[0].b1 = -100.0;
        assert_eq!(learner.model(), None);
    }

    #[test]
    fn summary_pins_every_field_and_its_guards() {
        // Nothing selected: every optional field is None.
        let mut learner = RoomThermalLearner::default();
        learner.heat_windows = 3.0;
        learner.idle_windows = 4.0;
        learner.windows_ingested = 7;
        let summary = learner.summary();
        assert!(!summary.learned);
        assert_eq!(summary.h, None);
        assert_eq!(summary.mae_c_h, None);
        assert_eq!(summary.q_now, None);
        assert_eq!(summary.model, None);
        assert_eq!(summary.heat_windows, 3.0);
        assert_eq!(summary.idle_windows, 4.0);
        assert_eq!(summary.windows_ingested, 7);

        // Selected and solvable: all fields mapped from the fit.
        let mut learner = crafted_learner([10.0, 0.02, 0.4, 0.0], 45.0, 90.0, 0.33, 8.0, 8.0);
        learner.fits[0].error = 3.0;
        learner.fits[0].weight = 2.0;
        learner.fits[0].select_err = 1.0;
        learner.fits[0].select_w = 4.0;
        let summary = learner.summary();
        assert!(summary.learned);
        assert_close(summary.h.unwrap(), 10.0);
        assert_close(summary.c.unwrap(), 0.02);
        assert_close(summary.k.unwrap(), 0.4);
        assert_eq!(summary.s, Some(0.0));
        assert_eq!(summary.tau_min, Some(45.0));
        assert_eq!(summary.tau_off_min, Some(90.0));
        assert_close(summary.mae_c_h.unwrap(), 1.5); // 3.0 / 2.0
        assert_close(summary.select_mae_c_h.unwrap(), 0.25); // 1.0 / 4.0
        assert_eq!(summary.q_now, Some(0.33));
        assert!(summary.model.is_some());

        // weight == 0.0 exactly: mae is None (a >= mutant yields Some(NaN)).
        let mut learner = crafted_learner([10.0, 0.02, 0.4, 0.0], 45.0, 90.0, 0.33, 8.0, 8.0);
        learner.fits[0].error = 3.0;
        learner.fits[0].weight = 0.0;
        learner.fits[0].select_err = 1.0;
        learner.fits[0].select_w = 0.0;
        let summary = learner.summary();
        assert_eq!(summary.mae_c_h, None);
        assert_eq!(summary.select_mae_c_h, None);

        // Unsolvable selected fit: solved fields None, fit state still mapped.
        let mut learner = crafted_learner([10.0, 0.02, 0.4, 0.0], 45.0, 90.0, 0.33, 8.0, 8.0);
        learner.fits[0].b1 = -100.0;
        let summary = learner.summary();
        assert_eq!(summary.h, None);
        assert_eq!(summary.k, None);
        assert_eq!(summary.tau_min, Some(45.0));
        assert_eq!(summary.q_now, Some(0.33));
        assert_eq!(summary.model, None);
    }
    // PART 3 — blocks I-N: recommended_preheat_minutes, simulate/extreme pins,
    // weather fns, TriggerRoom/shadow, RoomPreheatTracker/PreheatTracker

    #[test]
    fn recommended_preheat_minutes_pins_clamps_and_simulation_caps() {
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        // Not learned -> None.
        let learner = RoomThermalLearner::default();
        assert_eq!(
            learner.recommended_preheat_minutes(16.0, 19.0, &outdoor, &sun, START_MS),
            None
        );
        // Learned but no selected model -> None.
        let mut learner = crafted_learner([10.0, 0.02, 0.4, 0.0], 45.0, 90.0, 0.0, 8.0, 8.0);
        learner.selected = None;
        assert_eq!(
            learner.recommended_preheat_minutes(16.0, 19.0, &outdoor, &sun, START_MS),
            None
        );
        // Interior: raw 110.34 min -> ceil 111 + margin 15 = 126.
        let learner = crafted_learner([10.0, 0.02, 0.4, 0.0], 45.0, 90.0, 0.0, 8.0, 8.0);
        assert_eq!(
            learner.recommended_preheat_minutes(16.0, 19.0, &outdoor, &sun, START_MS),
            Some(126)
        );
        // Floor: raw 0.10 min -> ceil 1 + 15 = 16 -> clamped to 30.
        let learner = crafted_learner([60.0, 0.0, 0.01, 0.0], 0.0, 0.0, 1.0, 8.0, 8.0);
        assert_eq!(
            learner.recommended_preheat_minutes(18.9, 19.0, &outdoor, &sun, START_MS),
            Some(30)
        );
        // Ceiling: raw 408.8 min -> 409 + 15 = 424 -> clamped to 360.
        let learner = crafted_learner([2.0, 0.0, 0.05, 0.0], 45.0, 90.0, 0.0, 8.0, 8.0);
        assert_eq!(
            learner.recommended_preheat_minutes(10.0, 19.0, &outdoor, &sun, START_MS),
            Some(360)
        );
        // Simulation horizon down-mutant killer: raw 1269.7 min < 1440 cap ->
        // Some(360); a 1000-minute cap would return None instead.
        let learner = crafted_learner([0.85, 0.0, 0.04, 0.0], 45.0, 90.0, 0.0, 8.0, 8.0);
        assert_eq!(
            learner.recommended_preheat_minutes(10.0, 19.0, &outdoor, &sun, START_MS),
            Some(360)
        );
        // Horizon up-mutant killer: true reach ~1473 min > 1440 cap -> None;
        // a 2000-minute cap would reach it and return Some(360).
        let learner = crafted_learner([0.79, 0.0, 0.04, 0.0], 45.0, 90.0, 0.0, 8.0, 8.0);
        assert_eq!(
            learner.recommended_preheat_minutes(10.0, 19.0, &outdoor, &sun, START_MS),
            None
        );
    }

    #[test]
    fn predict_minutes_pins_steps_interpolation_and_weather_wiring() {
        let model = test_model();
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        assert_close(
            model
                .predict_minutes(16.0, 19.0, &outdoor, &sun, START_MS, 1440.0)
                .unwrap(),
            110.34237881135306,
        );
        assert_close(
            model
                .predict_minutes(18.5, 19.0, &outdoor, &sun, START_MS, 1440.0)
                .unwrap(),
            85.96122914649139,
        );
        // Fractional horizon: floor(85.5) = 85 steps cannot reach 85.96 min;
        // a ceil mutant would take 86 steps and reach it.
        assert_eq!(
            model.predict_minutes(18.5, 19.0, &outdoor, &sun, START_MS, 85.5),
            None
        );
        assert_close(
            model
                .predict_minutes(18.5, 19.0, &outdoor, &sun, START_MS, 86.5)
                .unwrap(),
            85.96122914649139,
        );
        // Step cap: 2000 requested minutes clamp to 1440 steps, so a model
        // reaching at ~1473 min returns None (a min->max mutant reaches it).
        let slow = ThermalModel {
            h: 0.79,
            c: 0.0,
            k: 0.04,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        };
        assert_eq!(
            slow.predict_minutes(10.0, 19.0, &outdoor, &sun, START_MS, 2000.0),
            None
        );
        // Time-varying weather is sampled at start_ms + minute * 60_000.
        let ramp = |ts: i64| 5.0 + (ts - START_MS) as f64 / 60_000.0 * 0.1;
        assert_close(
            model
                .predict_minutes(16.0, 19.0, &ramp, &sun, START_MS, 1440.0)
                .unwrap(),
            79.77662611716596,
        );
        // Cooling path pin.
        let hot = ThermalModel {
            q_now: 1.0,
            ..test_model()
        };
        assert_close(
            hot.predict_cooling_minutes(21.0, 19.0, &outdoor, &sun, START_MS, 1440.0)
                .unwrap(),
            121.5473956184827,
        );
    }

    #[test]
    fn extreme_ahead_pins_horizons_turns_and_the_switch_boundary() {
        let outdoor = |_ts: i64| 5.0;
        let sun0 = |_ts: i64| 0.0;
        let sun1 = |_ts: i64| 1.0;
        // Stop horizon: tau_off = 20 -> cap min(2*20, 60) = 40 minutes.
        let stop20 = ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.02,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 20.0,
            q_now: 1.0,
        };
        assert_close(
            stop20.extreme_ahead(19.0, 0.0, &outdoor, &sun0, START_MS, 600.0),
            21.643555444845372,
        );
        assert_close(
            stop20.extreme_ahead(19.0, 0.0, &outdoor, &sun0, START_MS, 40.0),
            21.643555444845372,
        );
        assert!(
            stop20.extreme_ahead(19.0, 0.0, &outdoor, &sun0, START_MS, 600.0)
                != stop20.extreme_ahead(19.0, 0.0, &outdoor, &sun0, START_MS, 39.0)
        );
        // Start horizon: tau_min = 30 -> cap min(60, 90) = 60; still falling.
        let start30 = ThermalModel {
            h: 6.0,
            c: 0.0,
            k: 0.5,
            s: 0.0,
            tau_min: 30.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        };
        assert_close(
            start30.extreme_ahead(19.0, 1.0, &outdoor, &sun0, START_MS, 600.0),
            16.320258686023077,
        );
        assert_close(
            start30.extreme_ahead(19.0, 1.0, &outdoor, &sun0, START_MS, 60.0),
            16.320258686023077,
        );
        assert!(
            start30.extreme_ahead(19.0, 1.0, &outdoor, &sun0, START_MS, 600.0)
                != start30.extreme_ahead(19.0, 1.0, &outdoor, &sun0, START_MS, 59.0)
        );
        // Hard caps: tau = 540 -> stop capped at 60 min, start at 90 min.
        let big = ThermalModel {
            h: 1.0,
            c: 0.0,
            k: 0.1,
            s: 1.55,
            tau_min: 540.0,
            tau_off_min: 540.0,
            q_now: 0.0,
        };
        assert_close(
            big.extreme_ahead(19.3, 0.0, &outdoor, &sun1, START_MS, 600.0),
            19.414285678983532,
        );
        assert_close(
            big.extreme_ahead(19.3, 0.0, &outdoor, &sun1, START_MS, 60.0),
            19.414285678983532,
        );
        assert!(
            big.extreme_ahead(19.3, 0.0, &outdoor, &sun1, START_MS, 600.0)
                != big.extreme_ahead(19.3, 0.0, &outdoor, &sun1, START_MS, 55.0)
        );
        assert_close(
            big.extreme_ahead(19.3, 1.0, &outdoor, &sun0, START_MS, 600.0),
            17.419230456463403,
        );
        assert_close(
            big.extreme_ahead(19.3, 1.0, &outdoor, &sun0, START_MS, 90.0),
            17.419230456463403,
        );
        assert!(
            big.extreme_ahead(19.3, 1.0, &outdoor, &sun0, START_MS, 600.0)
                != big.extreme_ahead(19.3, 1.0, &outdoor, &sun0, START_MS, 85.0)
        );
        // u == 0.5 exactly is a heating switch (>= boundary): the trajectory
        // rises immediately, the tracked minimum stays at the start value.
        let half = ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.02,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 1.0,
        };
        assert_eq!(
            half.extreme_ahead(19.0, 0.5, &outdoor, &sun0, START_MS, 600.0),
            19.0
        );
        // Turn margin: a one-minute dip (~0.026 < 0.05) does not stop the
        // tracking; the temperature recovers to a new maximum.
        let turn = ThermalModel {
            h: 0.0,
            c: 0.0,
            k: 0.1,
            s: 6.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        };
        let dip1 = |ts: i64| {
            let minute = (ts - START_MS) / 60_000;
            if (1..=10).contains(&minute) || (12..=40).contains(&minute) {
                1.0
            } else {
                0.0
            }
        };
        assert_close(
            turn.extreme_ahead(20.0, 0.0, &outdoor, &dip1, START_MS, 60.0),
            22.809249206861274,
        );
        // A two-minute dip (~0.052 >= 0.05) stops at the previous maximum.
        let dip2 = |ts: i64| {
            let minute = (ts - START_MS) / 60_000;
            if (1..=10).contains(&minute) || (13..=40).contains(&minute) {
                1.0
            } else {
                0.0
            }
        };
        assert_close(
            turn.extreme_ahead(20.0, 0.0, &outdoor, &dip2, START_MS, 60.0),
            20.74439992722896,
        );
    }

    #[test]
    fn build_weather_fns_pins_condition_cover_fallbacks_and_filters() {
        use crate::domain::types::HourlyForecastPoint;
        // Condition-only forecast cover (raw percent derived from condition).
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(30.0);
        snap.hourly_forecast = vec![
            HourlyForecastPoint {
                ts_ms: START_MS,
                temp_c: Some(5.0),
                cloud_coverage: None,
                condition: Some("cloudy".to_owned()),
            },
            HourlyForecastPoint {
                ts_ms: START_MS + 3_600_000,
                temp_c: Some(7.0),
                cloud_coverage: None,
                condition: Some("sunny".to_owned()),
            },
        ];
        let (_outdoor_fn, sun_fn) = build_weather_fns(&snap, None, true, 5.0);
        assert_close(sun_fn(START_MS), 0.23790677194631024); // cloudy -> 90 %
        assert_close(sun_fn(START_MS + 3_600_000), 0.4998507098110424); // sunny -> 10 %
        assert_close(sun_fn(START_MS + 1_800_000), 0.46447539297241247); // 50 %
                                                                         // No location and unknown current elevation: the sun signal is 0.
        let mut snap = base_snapshot();
        snap.weather_condition = valid("sunny".to_owned());
        let (_outdoor_fn, sun_fn) = build_weather_fns(&snap, None, true, 5.0);
        assert_eq!(sun_fn(START_MS), 0.0);
        // Location configured but unrepresentable timestamp: NOAA NaN -> 0.
        let (_outdoor_fn, sun_fn) = build_weather_fns(&snap, Some((49.0, 6.0)), true, 5.0);
        assert_eq!(sun_fn(i64::MAX), 0.0);
        // Non-finite forecast temperatures are filtered out of the interpolation.
        let mut snap = base_snapshot();
        snap.hourly_forecast = vec![
            HourlyForecastPoint {
                ts_ms: START_MS,
                temp_c: Some(5.0),
                cloud_coverage: Some(0.0),
                condition: None,
            },
            HourlyForecastPoint {
                ts_ms: START_MS + 3_600_000,
                temp_c: Some(f64::NAN),
                cloud_coverage: Some(0.0),
                condition: None,
            },
            HourlyForecastPoint {
                ts_ms: START_MS + 7_200_000,
                temp_c: Some(9.0),
                cloud_coverage: Some(0.0),
                condition: None,
            },
        ];
        let (outdoor_fn, _sun_fn) = build_weather_fns(&snap, None, true, 5.0);
        assert_close(outdoor_fn(START_MS + 3_600_000), 7.0);
        assert_close(outdoor_fn(START_MS), 5.0);
    }

    #[test]
    fn interpolate_pins_clamping_and_the_exact_last_timestamp() {
        // Empty: fallback.
        assert_eq!(interpolate(&[], 100, 7.5), 7.5);
        // Single point: that value everywhere.
        assert_eq!(interpolate(&[(100, 3.0)], 50, 7.5), 3.0);
        assert_eq!(interpolate(&[(100, 3.0)], 200, 7.5), 3.0);
        // Two points: clamped outside, linear inside.
        let points = [(100, 0.0), (200, 10.0)];
        assert_eq!(interpolate(&points, 50, 7.5), 0.0);
        assert_eq!(interpolate(&points, 250, 7.5), 10.0);
        assert_close(interpolate(&points, 150, 7.5), 5.0);
        // Exactly at the last timestamp the stored value is returned
        // verbatim; falling through the loop would compute
        // 0.7 + (0.1 - 0.7) * 1.0 = 0.09999999999999998, not 0.1.
        let points = [(100, 0.7), (200, 0.1)];
        assert_eq!(interpolate(&points, 200, 7.5), 0.1);
        assert_eq!(interpolate(&points, 100, 7.5), 0.7);
    }

    #[test]
    fn trigger_room_as_str_and_shadow_context_are_pinned() {
        assert_eq!(TriggerRoom::Salon.as_str(), "salon");
        assert_eq!(TriggerRoom::Chambre.as_str(), "chambre");
        assert_eq!(TriggerRoom::Both.as_str(), "both");
        // ThermalContext::shadow(): every field inert, fixed 3 h fallback.
        let context = ThermalContext::shadow();
        assert_eq!(context.mode, ThermalControlMode::Shadow);
        assert_eq!(context.chambre_stop_time, None);
        assert_eq!(context.boiler_preheat_before_ms, 180 * 60_000);
        assert_eq!(context.chambre_preheat_ms, None);
        assert_eq!(context.trigger_room, TriggerRoom::Both);
        assert!(context.salon_model.is_none());
        assert!(context.chambre_model.is_none());
        assert_eq!(context.salon_target_c, None);
        assert_eq!(context.chambre_target_c, None);
        assert_eq!((context.outdoor_fn)(START_MS), 0.0);
        assert_eq!((context.sun_fn)(START_MS), 0.0);
    }

    /// Tracker with one active episode (not yet reached).
    fn active_tracker(return_at_ms: i64, target_c: f64) -> RoomPreheatTracker {
        let mut tracker = RoomPreheatTracker::default();
        tracker.active = Some(ActivePreheat {
            return_at_ms,
            started_at_ms: return_at_ms - 180 * 60_000,
            target_c,
            trigger_room: TriggerRoom::Both,
            reached_at_ms: None,
        });
        tracker
    }

    #[test]
    fn preheat_status_pins_the_reached_and_late_boundaries() {
        let return_at = START_MS + 180 * 60_000;
        // No active episode: idle.
        assert_eq!(RoomPreheatTracker::default().status(START_MS), "idle");
        // Reached exactly at the return: early (<= boundary).
        let mut tracker = active_tracker(return_at, 19.0);
        tracker.active.as_mut().unwrap().reached_at_ms = Some(return_at);
        assert_eq!(tracker.status(return_at), "early");
        // Reached after the return: reached_late.
        let mut tracker = active_tracker(return_at, 19.0);
        tracker.active.as_mut().unwrap().reached_at_ms = Some(return_at + 1);
        assert_eq!(tracker.status(return_at + 1), "reached_late");
        // Not reached, now exactly at the return: still warming (> boundary).
        let tracker = active_tracker(return_at, 19.0);
        assert_eq!(tracker.status(return_at), "warming");
        // Not reached, now past the return: late.
        let tracker = active_tracker(return_at, 19.0);
        assert_eq!(tracker.status(return_at + 1), "late");
    }

    #[test]
    fn preheat_update_pins_continue_reach_and_late_boundaries() {
        let return_at = START_MS + 180 * 60_000;
        let episode = Some((return_at, 19.0, TriggerRoom::Both));
        // Same return timestamp: the episode continues (started_at kept).
        let mut tracker = RoomPreheatTracker::default();
        tracker.update(START_MS, episode, Some(17.0));
        tracker.update(START_MS + 60_000, episode, Some(17.5));
        let active = tracker.active.as_ref().unwrap();
        assert_eq!(active.started_at_ms, START_MS);
        assert_eq!(active.target_c, 19.0);
        // A different return timestamp restarts the episode.
        tracker.update(
            START_MS + 120_000,
            Some((return_at + 60_000, 20.0, TriggerRoom::Salon)),
            Some(17.5),
        );
        let active = tracker.active.as_ref().unwrap();
        assert_eq!(active.started_at_ms, START_MS + 120_000);
        assert_eq!(active.target_c, 20.0);
        assert_eq!(active.trigger_room, TriggerRoom::Salon);
        // Temperature exactly at the target: reached (>= boundary).
        let mut tracker = RoomPreheatTracker::default();
        tracker.update(START_MS, episode, Some(19.0));
        assert_eq!(
            tracker.active.as_ref().unwrap().reached_at_ms,
            Some(START_MS)
        );
        assert_eq!(tracker.results.len(), 1);
        assert_eq!(
            tracker.results[0].offset_min,
            Some((START_MS - return_at) as f64 / 60_000.0)
        );
        // Non-finite temperature never reaches (is_finite guard).
        let mut tracker = RoomPreheatTracker::default();
        tracker.update(START_MS, episode, Some(f64::INFINITY));
        assert_eq!(tracker.active.as_ref().unwrap().reached_at_ms, None);
        assert!(tracker.results.is_empty());
        // late flag: now exactly at the return stays false (> boundary).
        let mut tracker = RoomPreheatTracker::default();
        tracker.update(START_MS, episode, Some(17.0));
        tracker.update(return_at, episode, Some(17.0));
        assert!(!tracker.late);
        tracker.update(return_at + 1, episode, Some(17.0));
        assert!(tracker.late);
        // Episode end exactly at the return without reaching: recorded missed
        // (>= boundary); one millisecond earlier: interrupted, nothing recorded.
        let mut tracker = RoomPreheatTracker::default();
        tracker.update(START_MS, episode, Some(17.0));
        tracker.update(return_at, None, Some(17.0));
        assert_eq!(tracker.results.len(), 1);
        assert_eq!(tracker.results[0].offset_min, None);
        assert_eq!(tracker.results[0].reached_at_ms, None);
        let mut tracker = RoomPreheatTracker::default();
        tracker.update(START_MS, episode, Some(17.0));
        tracker.update(return_at - 1, None, Some(17.0));
        assert!(tracker.results.is_empty());
        assert!(tracker.active.is_none());
        assert!(!tracker.late);
    }

    // PART 3 FIX — corrected preheat_statistics test (replaces the wrong one)

    #[test]
    fn preheat_statistics_pin_hits_averages_and_counted_results() {
        let result = |offset_min: Option<f64>, trigger_room: TriggerRoom| PreheatResult {
            return_at_ms: 0,
            started_at_ms: 0,
            target_c: 19.0,
            reached_at_ms: offset_min.map(|_| 0),
            offset_min,
            trigger_room,
        };
        // Offset exactly 0.0 counts as a hit (<= boundary); the missed result
        // counts in the denominator but not in the hits.
        let mut tracker = RoomPreheatTracker::default();
        tracker.results = vec![
            result(None, TriggerRoom::Both),
            result(Some(-5.0), TriggerRoom::Both),
            result(Some(0.0), TriggerRoom::Both),
            result(Some(3.0), TriggerRoom::Both),
        ];
        assert_eq!(tracker.hit_rate_pct(TriggerRoom::Both), Some(50.0)); // 2/4
                                                                         // Average over reached results only: (-5 + 0 + 3) / 3.
        assert_close(
            tracker.avg_offset_min(TriggerRoom::Both).unwrap(),
            -2.0 / 3.0,
        );
        // Last offset: the most recent counted result (Some(3.0) here).
        assert_eq!(tracker.last_offset_min(TriggerRoom::Both), Some(3.0));
        // When the most recent counted result was missed, the offset is None.
        let mut tracker = RoomPreheatTracker::default();
        tracker.results = vec![
            result(Some(3.0), TriggerRoom::Both),
            result(None, TriggerRoom::Both),
        ];
        assert_eq!(tracker.last_offset_min(TriggerRoom::Both), None);
        // Empty statistics: None.
        let tracker = RoomPreheatTracker::default();
        assert_eq!(tracker.hit_rate_pct(TriggerRoom::Both), None);
        assert_eq!(tracker.avg_offset_min(TriggerRoom::Both), None);
        assert_eq!(tracker.last_offset_min(TriggerRoom::Both), None);
        // Counted results: a chambre-triggered start is excluded from the
        // salon stats and symmetrically a salon-triggered one from chambre.
        let mut tracker = RoomPreheatTracker::default();
        tracker.results = vec![
            result(Some(-5.0), TriggerRoom::Salon),
            result(Some(3.0), TriggerRoom::Chambre),
            result(Some(2.0), TriggerRoom::Salon),
        ];
        assert_eq!(tracker.hit_rate_pct(TriggerRoom::Salon), Some(50.0)); // 1/2
        assert_eq!(tracker.hit_rate_pct(TriggerRoom::Chambre), Some(0.0)); // 0/1
        assert_close(
            tracker.hit_rate_pct(TriggerRoom::Both).unwrap(),
            100.0 / 3.0,
        ); // 1/3
        assert_eq!(tracker.last_offset_min(TriggerRoom::Salon), Some(2.0));
        assert_eq!(tracker.last_offset_min(TriggerRoom::Chambre), Some(3.0));
        // push_result caps the history at 20, dropping the oldest.
        let mut tracker = RoomPreheatTracker::default();
        for index in 0..21 {
            tracker.push_result(PreheatResult {
                return_at_ms: index as i64,
                ..result(Some(0.0), TriggerRoom::Both)
            });
        }
        assert_eq!(tracker.results.len(), 20);
        assert_eq!(tracker.results[0].return_at_ms, 1);
    }
    #[test]
    fn preheat_tracker_update_gates_the_episode_inputs() {
        let return_at = START_MS + 180 * 60_000;
        // Not preheating: no episode even with a return and a target.
        let mut tracker = PreheatTracker::default();
        tracker.update(
            START_MS,
            Some(AbsenceTier::Present),
            Some(return_at),
            Some(17.0),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert!(tracker.salon.active.is_none());
        assert!(tracker.chambre.active.is_none());
        // Preheating but no return timestamp: no episode.
        let mut tracker = PreheatTracker::default();
        tracker.update(
            START_MS,
            Some(AbsenceTier::PreheatingReturn),
            None,
            Some(17.0),
            Some(19.0),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert!(tracker.salon.active.is_none());
        // Preheating with a non-finite target: no episode (is_finite guard).
        let mut tracker = PreheatTracker::default();
        tracker.update(
            START_MS,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(17.0),
            Some(f64::NAN),
            Some(16.0),
            Some(17.0),
            TriggerRoom::Both,
        );
        assert!(tracker.salon.active.is_none());
        assert!(tracker.chambre.active.is_some());
        // Salon and chambre episodes are independent; trigger room passes through.
        let mut tracker = PreheatTracker::default();
        tracker.update(
            START_MS,
            Some(AbsenceTier::PreheatingReturn),
            Some(return_at),
            Some(17.0),
            None,
            Some(16.0),
            Some(17.0),
            TriggerRoom::Chambre,
        );
        assert!(tracker.salon.active.is_none());
        let active = tracker.chambre.active.as_ref().unwrap();
        assert_eq!(active.target_c, 17.0);
        assert_eq!(active.trigger_room, TriggerRoom::Chambre);
        assert_eq!(tracker.trigger_room, TriggerRoom::Chambre);
    }
    // PART 4 — blocks O-W: signals, inertia, sensors, evaluate/build_context, validate_finite

    #[test]
    fn chambre_signal_pins_the_calling_and_full_heat_boundaries() {
        // TRV target exactly 24.0 is NOT closed (< boundary): calling.
        let mut snap = base_snapshot();
        snap.trv_temperature = valid(24.0);
        snap.trv_current_temperature = valid(18.0);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(1.0), false)
        );
        // Just below 24.0: closed.
        let mut snap = base_snapshot();
        snap.trv_temperature = valid(23.5);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(0.0), false)
        );
        // Just above 24.0 with the boiler off: calling but u = 0.
        let mut snap = base_snapshot();
        snap.trv_temperature = valid(24.5);
        snap.vicare_mode = valid(crate::domain::types::VicareMode::ForcedReduced);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(0.0), false)
        );
        // Measured exactly at target - 0.5: partial modulation (not full heat).
        let mut snap = base_snapshot();
        snap.trv_temperature = valid(25.0);
        snap.trv_current_temperature = valid(24.5);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (None, true)
        );
        // Just below the margin: full heat.
        let mut snap = base_snapshot();
        snap.trv_temperature = valid(25.0);
        snap.trv_current_temperature = valid(24.45);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(1.0), false)
        );
        // Just above the margin: partial modulation.
        let mut snap = base_snapshot();
        snap.trv_temperature = valid(25.0);
        snap.trv_current_temperature = valid(24.55);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (None, true)
        );
        // Unknown sensor selector reads the TRV's own temperature (internal),
        // not the bedroom sensor.
        let mut snap = base_snapshot();
        snap.trv_sensor = SensorReading::Unknown;
        snap.bedroom_temperature = valid(24.8);
        snap.trv_current_temperature = valid(18.0);
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (Some(1.0), false)
        );
        // External mode with a missing bedroom temperature: disturbed.
        let mut snap = base_snapshot();
        snap.trv_sensor = valid("external".to_owned());
        snap.bedroom_temperature = SensorReading::Unknown;
        assert_eq!(
            chambre_signal(&snap, &ValveLockState::Normal, false, false),
            (None, true)
        );
        // Non-Normal valve lock states other than Locked also disturb.
        let snap = base_snapshot();
        let suspecting = ValveLockState::Suspecting {
            anomaly_since_ms: 1,
            accumulated_hot_ms: 2,
            last_hot_boiler_ms: None,
            last_recovery_ms: None,
        };
        assert_eq!(
            chambre_signal(&snap, &suspecting, false, false),
            (None, true)
        );
        let recovering = ValveLockState::AutoRecovering {
            resume_at_ms: 1,
            accumulated_hot_ms: 2,
            last_hot_boiler_ms: 3,
        };
        assert_eq!(
            chambre_signal(&snap, &recovering, false, false),
            (None, true)
        );
    }

    #[test]
    fn inertia_decision_pins_the_frost_threshold_boundaries() {
        let model = inertia_stop_model(0.0);
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        // Exactly 8.0 °C is not frost (< boundary): inside the band [8.0, 8.4).
        assert_eq!(
            decide(&model, Some(8.0), Some(8.4), true, 0, &outdoor, &sun),
            "none"
        );
        // Just above 8.0 with a raised threshold mutant (8.1) would block.
        assert_eq!(
            decide(&model, Some(8.05), Some(8.45), true, 0, &outdoor, &sun),
            "none"
        );
        // Just below 8.0: frost, outside the band.
        assert_eq!(
            decide(&model, Some(7.95), Some(8.35), true, 0, &outdoor, &sun),
            "outside_band"
        );
    }

    #[test]
    fn with_optional_finite_emits_only_present_finite_values() {
        let sensor = SensorValue::new("sensor.test", "ok");
        let with = with_optional_finite(sensor.clone(), "k", Some(1.5));
        assert_eq!(with.attributes.get("k").and_then(|v| v.as_f64()), Some(1.5));
        // Non-finite and absent values emit no attribute at all.
        for value in [
            Some(f64::NAN),
            Some(f64::INFINITY),
            Some(f64::NEG_INFINITY),
            None,
        ] {
            let sensor = with_optional_finite(sensor.clone(), "k", value);
            assert!(!sensor.attributes.contains_key("k"), "value {value:?}");
        }
    }

    /// Summary with every field populated, for sensor pins.
    fn full_summary() -> RoomModelSummary {
        RoomModelSummary {
            learned: true,
            h: Some(1.5),
            c: Some(0.02),
            k: Some(0.3),
            s: Some(0.7),
            tau_min: Some(45.0),
            tau_off_min: Some(90.0),
            mae_c_h: Some(0.11),
            select_mae_c_h: Some(0.22),
            heat_windows: 9.0,
            idle_windows: 8.5,
            q_now: Some(0.4),
            outdoor_mean_c: Some(6.5),
            outdoor_spread_c: 12.0,
            outdoor_spread_q2_c: Some(3.5),
            sun_seen: 2.5,
            windows_ingested: 42,
            model: Some(test_model()),
        }
    }

    #[test]
    fn room_model_sensor_pins_states_attributes_and_min_per_deg() {
        // Available + learned -> ready, with every attribute mapped.
        let sensor = room_model_sensor(
            RoomId::Salon,
            &full_summary(),
            &RoomNoEffectState::default(),
            Some(16.0),
            Some(5.0),
            START_MS,
        );
        assert_eq!(sensor.entity_id, "sensor.hestia_salon_thermal_model");
        assert_eq!(sensor.value, "ready");
        assert_eq!(
            sensor
                .attributes
                .get("heat_windows")
                .and_then(|v| v.as_f64()),
            Some(9.0)
        );
        assert_eq!(
            sensor
                .attributes
                .get("idle_windows")
                .and_then(|v| v.as_f64()),
            Some(8.5)
        );
        assert_eq!(
            sensor
                .attributes
                .get("windows_ingested")
                .and_then(|v| v.as_u64()),
            Some(42)
        );
        assert_eq!(
            sensor.attributes.get("h").and_then(|v| v.as_f64()),
            Some(1.5)
        );
        assert_eq!(
            sensor.attributes.get("c").and_then(|v| v.as_f64()),
            Some(0.02)
        );
        assert_eq!(
            sensor.attributes.get("k").and_then(|v| v.as_f64()),
            Some(0.3)
        );
        assert_eq!(
            sensor.attributes.get("s").and_then(|v| v.as_f64()),
            Some(0.7)
        );
        assert_eq!(
            sensor.attributes.get("tau_min").and_then(|v| v.as_f64()),
            Some(45.0)
        );
        assert_eq!(
            sensor
                .attributes
                .get("tau_off_min")
                .and_then(|v| v.as_f64()),
            Some(90.0)
        );
        assert_eq!(
            sensor.attributes.get("mae_c_h").and_then(|v| v.as_f64()),
            Some(0.11)
        );
        assert_eq!(
            sensor
                .attributes
                .get("select_mae_c_h")
                .and_then(|v| v.as_f64()),
            Some(0.22)
        );
        assert_eq!(
            sensor.attributes.get("q_now").and_then(|v| v.as_f64()),
            Some(0.4)
        );
        assert_eq!(
            sensor
                .attributes
                .get("outdoor_mean_c")
                .and_then(|v| v.as_f64()),
            Some(6.5)
        );
        // Diagnostics toward the `c`/`s` retention thresholds.
        assert_eq!(
            sensor
                .attributes
                .get("outdoor_spread_c")
                .and_then(|v| v.as_f64()),
            Some(12.0)
        );
        assert_eq!(
            sensor
                .attributes
                .get("outdoor_spread_q2_c")
                .and_then(|v| v.as_f64()),
            Some(3.5)
        );
        assert_eq!(
            sensor
                .attributes
                .get("curve_min_spread_c")
                .and_then(|v| v.as_f64()),
            Some(CURVE_MIN_SPREAD_C)
        );
        assert_eq!(
            sensor.attributes.get("sun_seen").and_then(|v| v.as_f64()),
            Some(2.5)
        );
        assert_eq!(
            sensor.attributes.get("sun_min").and_then(|v| v.as_f64()),
            Some(SUN_MIN)
        );
        assert_eq!(
            sensor
                .attributes
                .get("no_effect_active")
                .and_then(|v| v.as_bool()),
            Some(false)
        );
        assert!(!sensor.attributes.contains_key("no_effect_minutes"));
        // Minutes per degree at the three reference outdoor temperatures.
        assert_close(
            sensor
                .attributes
                .get("min_per_deg_0c")
                .and_then(|v| v.as_f64())
                .unwrap(),
            122.57198889128956,
        );
        assert_close(
            sensor
                .attributes
                .get("min_per_deg_5c")
                .and_then(|v| v.as_f64())
                .unwrap(),
            75.30274846003321,
        );
        assert_close(
            sensor
                .attributes
                .get("min_per_deg_10c")
                .and_then(|v| v.as_f64())
                .unwrap(),
            47.020288802570285,
        );
        // Available + not learned -> learning.
        let mut summary = full_summary();
        summary.learned = false;
        let sensor = room_model_sensor(
            RoomId::Chambre,
            &summary,
            &RoomNoEffectState::default(),
            Some(16.0),
            Some(5.0),
            START_MS,
        );
        assert_eq!(sensor.entity_id, "sensor.hestia_chambre_thermal_model");
        assert_eq!(sensor.value, "learning");
        // Missing room temperature or outdoor reading -> unavailable.
        let sensor = room_model_sensor(
            RoomId::Salon,
            &full_summary(),
            &RoomNoEffectState::default(),
            None,
            Some(5.0),
            START_MS,
        );
        assert_eq!(sensor.value, "unavailable");
        let sensor = room_model_sensor(
            RoomId::Salon,
            &full_summary(),
            &RoomNoEffectState::default(),
            Some(16.0),
            None,
            START_MS,
        );
        assert_eq!(sensor.value, "unavailable");
        // No solved model: no min_per_deg attributes.
        let mut summary = full_summary();
        summary.model = None;
        let sensor = room_model_sensor(
            RoomId::Salon,
            &summary,
            &RoomNoEffectState::default(),
            Some(16.0),
            Some(5.0),
            START_MS,
        );
        assert!(!sensor.attributes.contains_key("min_per_deg_0c"));
        // Non-finite optional values are omitted, never emitted as NaN.
        let mut summary = full_summary();
        summary.h = Some(f64::NAN);
        summary.mae_c_h = Some(f64::INFINITY);
        let sensor = room_model_sensor(
            RoomId::Salon,
            &summary,
            &RoomNoEffectState::default(),
            Some(16.0),
            Some(5.0),
            START_MS,
        );
        assert!(!sensor.attributes.contains_key("h"));
        assert!(!sensor.attributes.contains_key("mae_c_h"));
    }

    #[test]
    fn preheat_sensor_pins_all_arms_attributes_and_recent_results() {
        let snap = base_snapshot();
        let mut config = DomainConfig::default();
        config.thermal_control_mode = ThermalControlMode::Full;
        let heating = heating_decision();
        let mut tracker = PreheatTracker::default();
        tracker.salon.results = vec![
            PreheatResult {
                return_at_ms: 0,
                started_at_ms: 0,
                target_c: 19.0,
                reached_at_ms: Some(0),
                offset_min: Some(-30.0),
                trigger_room: TriggerRoom::Both,
            },
            PreheatResult {
                return_at_ms: 0,
                started_at_ms: 0,
                target_c: 19.0,
                reached_at_ms: None,
                offset_min: None,
                trigger_room: TriggerRoom::Salon,
            },
        ];
        let summary = full_summary();
        // Both adaptive: the boiler lead is the max, mode is the config mode.
        let sensor = preheat_sensor(
            &snap,
            &config,
            &heating,
            &tracker,
            &summary,
            Some(60),
            Some(90),
            TriggerRoom::Chambre,
            "stop",
            true,
            false,
            Some(5.0),
            START_MS,
        );
        assert_eq!(sensor.entity_id, "sensor.hestia_preheat_estimate");
        assert_eq!(sensor.value, "90");
        assert_eq!(
            sensor.attributes.get("mode").and_then(|v| v.as_str()),
            Some("full")
        );
        assert_eq!(
            sensor
                .attributes
                .get("boiler_preheat_min")
                .and_then(|v| v.as_u64()),
            Some(90)
        );
        assert_eq!(
            sensor.attributes.get("fixed_min").and_then(|v| v.as_u64()),
            Some(180)
        );
        assert_eq!(
            sensor
                .attributes
                .get("safety_margin_min")
                .and_then(|v| v.as_u64()),
            Some(15)
        );
        assert_eq!(
            sensor
                .attributes
                .get("tracker_state")
                .and_then(|v| v.as_str()),
            Some("idle")
        );
        assert_eq!(
            sensor
                .attributes
                .get("trigger_room")
                .and_then(|v| v.as_str()),
            Some("chambre")
        );
        assert_eq!(
            sensor
                .attributes
                .get("samples_count")
                .and_then(|v| v.as_u64()),
            Some(42)
        );
        assert_eq!(
            sensor
                .attributes
                .get("salon_optimal_stop_active")
                .and_then(|v| v.as_bool()),
            Some(true)
        );
        assert_eq!(
            sensor
                .attributes
                .get("chambre_optimal_stop_active")
                .and_then(|v| v.as_bool()),
            Some(false)
        );
        assert_eq!(
            sensor
                .attributes
                .get("inertia_shadow_decision")
                .and_then(|v| v.as_str()),
            Some("stop")
        );
        assert_eq!(
            sensor
                .attributes
                .get("salon_adaptive_min")
                .and_then(|v| v.as_f64()),
            Some(60.0)
        );
        assert_eq!(
            sensor
                .attributes
                .get("chambre_adaptive_min")
                .and_then(|v| v.as_f64()),
            Some(90.0)
        );
        assert_eq!(
            sensor.attributes.get("target_c").and_then(|v| v.as_f64()),
            Some(19.0)
        );
        assert_eq!(
            sensor.attributes.get("outdoor_c").and_then(|v| v.as_f64()),
            Some(5.0)
        );
        // Salon statistics over counted results (the salon-triggered missed
        // result counts; hit rate 0/1... both results count for TriggerRoom::Salon:
        // trigger != Chambre -> both count; hits: -30 <= 0 yes, None no -> 1/2).
        assert_eq!(
            sensor
                .attributes
                .get("hit_rate_pct")
                .and_then(|v| v.as_f64()),
            Some(50.0)
        );
        assert_eq!(
            sensor
                .attributes
                .get("last_offset_min")
                .and_then(|v| v.as_f64()),
            None
        );
        // recent_results: most recent first, "offset:room" or "missed:room".
        let recent = sensor
            .attributes
            .get("recent_results")
            .and_then(|v| v.as_array())
            .unwrap();
        assert_eq!(recent.len(), 2);
        assert_eq!(recent[0].as_str(), Some("missed:salon"));
        assert_eq!(recent[1].as_str(), Some("-30.0:both"));
        // Salon only adaptive: the salon value drives the boiler lead.
        let sensor = preheat_sensor(
            &snap,
            &config,
            &heating,
            &tracker,
            &summary,
            Some(60),
            None,
            TriggerRoom::Salon,
            "none",
            false,
            false,
            None,
            START_MS,
        );
        assert_eq!(sensor.value, "60");
        assert!(!sensor.attributes.contains_key("chambre_adaptive_min"));
        assert!(!sensor.attributes.contains_key("outdoor_c"));
        // Chambre only adaptive.
        let sensor = preheat_sensor(
            &snap,
            &config,
            &heating,
            &tracker,
            &summary,
            None,
            Some(90),
            TriggerRoom::Both,
            "none",
            false,
            false,
            None,
            START_MS,
        );
        assert_eq!(sensor.value, "90");
        assert!(!sensor.attributes.contains_key("salon_adaptive_min"));
        // Neither adaptive: fixed fallback, mode fixed_fallback.
        let sensor = preheat_sensor(
            &snap,
            &config,
            &heating,
            &tracker,
            &summary,
            None,
            None,
            TriggerRoom::Both,
            "none",
            false,
            false,
            None,
            START_MS,
        );
        assert_eq!(sensor.value, "180");
        assert_eq!(
            sensor.attributes.get("mode").and_then(|v| v.as_str()),
            Some("fixed_fallback")
        );
        // Not estimable (no salon target): state unknown.
        let mut heating = heating_decision();
        heating.salon_target = None;
        let sensor = preheat_sensor(
            &snap,
            &config,
            &heating,
            &tracker,
            &summary,
            Some(60),
            Some(90),
            TriggerRoom::Both,
            "none",
            false,
            false,
            None,
            START_MS,
        );
        assert_eq!(sensor.value, "unknown");
        assert!(!sensor.attributes.contains_key("target_c"));
        // Not estimable (salon temperature missing): state unknown.
        let mut snap = base_snapshot();
        snap.salon_temperature = SensorReading::Unknown;
        let sensor = preheat_sensor(
            &snap,
            &config,
            &heating_decision(),
            &tracker,
            &summary,
            Some(60),
            Some(90),
            TriggerRoom::Both,
            "none",
            false,
            false,
            None,
            START_MS,
        );
        assert_eq!(sensor.value, "unknown");
        // A non-finite salon target is filtered out of the attributes.
        let mut heating = heating_decision();
        heating.salon_target = Some(f64::NAN);
        let sensor = preheat_sensor(
            &salon_valid_snapshot(),
            &config,
            &heating,
            &tracker,
            &summary,
            Some(60),
            Some(90),
            TriggerRoom::Both,
            "none",
            false,
            false,
            None,
            START_MS,
        );
        assert!(!sensor.attributes.contains_key("target_c"));
        // recent_results keeps only the 5 most recent, most recent first.
        let mut tracker = PreheatTracker::default();
        for index in 0..7 {
            tracker.salon.results.push(PreheatResult {
                return_at_ms: index,
                started_at_ms: 0,
                target_c: 19.0,
                reached_at_ms: Some(0),
                offset_min: Some(index as f64),
                trigger_room: TriggerRoom::Both,
            });
        }
        let sensor = preheat_sensor(
            &salon_valid_snapshot(),
            &config,
            &heating_decision(),
            &tracker,
            &summary,
            None,
            None,
            TriggerRoom::Both,
            "none",
            false,
            false,
            None,
            START_MS,
        );
        let recent = sensor
            .attributes
            .get("recent_results")
            .and_then(|v| v.as_array())
            .unwrap();
        assert_eq!(recent.len(), 5);
        assert_eq!(recent[0].as_str(), Some("6.0:both"));
        assert_eq!(recent[4].as_str(), Some("2.0:both"));
    }

    /// Snapshot with a valid salon temperature (helper for the sensor tests).
    fn salon_valid_snapshot() -> WorldSnapshot {
        base_snapshot()
    }

    #[test]
    fn evaluate_wires_context_targets_observations_and_inertia() {
        let config = DomainConfig::default();
        let aeration = AerationDecision {
            chambre_active: false,
            salon_active: false,
            ..AerationDecision::default()
        };
        // Episode targets come from the context, not from the heating decision.
        let mut snap = base_snapshot();
        snap.return_expected_ms = valid(START_MS + 180 * 60_000);
        let mut state = EngineState::default();
        let mut heating = heating_decision();
        heating.absence_tier = Some(AbsenceTier::PreheatingReturn);
        heating.salon_target = Some(25.0);
        heating.bedroom_target = Some(26.0);
        let mut context = ThermalContext::shadow();
        context.salon_target_c = Some(19.0);
        context.chambre_target_c = Some(17.0);
        let _ = evaluate(
            &snap, &mut state, START_MS, &config, &heating, &aeration, &context,
        );
        assert_eq!(
            state
                .thermal
                .preheat
                .salon
                .active
                .as_ref()
                .unwrap()
                .target_c,
            19.0
        );
        assert_eq!(
            state
                .thermal
                .preheat
                .chambre
                .active
                .as_ref()
                .unwrap()
                .target_c,
            17.0
        );
        // Observations are wired to the right room temperatures.
        assert_eq!(state.thermal.salon.last_obs.unwrap().temp_c, Some(19.0));
        assert_eq!(state.thermal.chambre.last_obs.unwrap().temp_c, Some(18.0));
        // An unknown return expectation starts no episode.
        let mut snap = base_snapshot();
        snap.return_expected_ms = SensorReading::Unknown;
        let mut state = EngineState::default();
        let _ = evaluate(
            &snap, &mut state, START_MS, &config, &heating, &aeration, &context,
        );
        assert!(state.thermal.preheat.salon.active.is_none());
        // A missing inertia decision republishes as "none".
        let mut heating = heating_decision();
        heating.inertia_decision = None;
        let mut state = EngineState::default();
        let snap = base_snapshot();
        let decision = evaluate(
            &snap, &mut state, START_MS, &config, &heating, &aeration, &context,
        );
        let preheat = decision
            .sensors
            .iter()
            .find(|s| s.entity_id == "sensor.hestia_preheat_estimate")
            .unwrap();
        assert_eq!(
            preheat
                .attributes
                .get("inertia_shadow_decision")
                .and_then(|v| v.as_str()),
            Some("none")
        );
        // A daytime weather outage disturbs both rooms (|| not &&).
        let mut config = DomainConfig::default();
        config.weather_entity_configured = true;
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(30.0);
        snap.weather_condition = SensorReading::Unavailable;
        snap.weather_cloud_coverage = SensorReading::Unavailable;
        let mut state = EngineState::default();
        let context = ThermalContext::shadow();
        let _ = evaluate(
            &snap,
            &mut state,
            START_MS,
            &config,
            &heating_decision(),
            &aeration,
            &context,
        );
        assert!(!state.thermal.salon.last_obs.unwrap().clean);
        assert!(!state.thermal.chambre.last_obs.unwrap().clean);
    }

    #[test]
    fn build_context_pins_fallbacks_passthrough_and_the_boiler_ceiling() {
        // Fallback outdoor: the salon's learned outdoor mean when the snapshot
        // reading is missing.
        let mut snap = context_snapshot();
        snap.outside_temperature = SensorReading::Unknown;
        snap.hourly_forecast = Vec::new();
        let mut state = EngineState::default();
        state.thermal.salon.outdoor_sum = 15.0;
        state.thermal.salon.outdoor_weight = 2.0; // mean 7.5
        let config = DomainConfig::default();
        let context = build_context(&snap, &state, START_MS, &config);
        assert_close((context.outdoor_fn)(START_MS), 7.5);
        // Fresh learner: the literal 0.0 fallback.
        let state = EngineState::default();
        let context = build_context(&snap, &state, START_MS, &config);
        assert_close((context.outdoor_fn)(START_MS), 0.0);
        // Valid snapshot reading wins over the learner statistic.
        let mut snap = context_snapshot();
        snap.outside_temperature = valid(3.0);
        snap.hourly_forecast = Vec::new();
        let mut state = EngineState::default();
        state.thermal.salon.outdoor_sum = 15.0;
        state.thermal.salon.outdoor_weight = 2.0;
        let context = build_context(&snap, &state, START_MS, &config);
        assert_close((context.outdoor_fn)(START_MS), 3.0);
        // Mode and chambre stop time pass through from the config.
        let mut config = DomainConfig::default();
        config.thermal_control_mode = ThermalControlMode::Schedule;
        config.chambre_stop_time = Some((22, 30));
        let snap = context_snapshot();
        let state = EngineState::default();
        let context = build_context(&snap, &state, START_MS, &config);
        assert_eq!(context.mode, ThermalControlMode::Schedule);
        assert_eq!(context.chambre_stop_time, Some((22, 30)));
        // Boiler ceiling: a learned slow salon clamps the lead to 360 min.
        let mut snap = context_snapshot();
        snap.salon_temperature = valid(10.0);
        let mut state = EngineState::default();
        state.thermal.salon = crafted_learner([2.0, 0.0, 0.05, 0.0], 45.0, 90.0, 0.0, 8.0, 8.0);
        let config = DomainConfig::default();
        let context = build_context(&snap, &state, START_MS, &config);
        assert_eq!(context.boiler_preheat_before_ms, 360 * 60_000);
        assert_eq!(context.chambre_preheat_ms, None);
        assert_eq!(context.trigger_room, TriggerRoom::Salon);
    }

    /// ThermalFit with one field set to NaN.
    fn fit_with_nan(set: impl Fn(&mut ThermalFit)) -> ThermalFit {
        let mut fit = ThermalFit::default();
        set(&mut fit);
        fit
    }

    #[test]
    fn validate_finite_rejects_each_non_finite_fit_field() {
        assert!(ThermalFit::default().validate_finite("salon", 0).is_ok());
        let cases: [fn(&mut ThermalFit); 22] = [
            |f| f.tau_min = f64::NAN,
            |f| f.tau_off_min = f64::NAN,
            |f| f.a11 = f64::NAN,
            |f| f.a12 = f64::NAN,
            |f| f.a13 = f64::NAN,
            |f| f.a14 = f64::NAN,
            |f| f.a22 = f64::NAN,
            |f| f.a23 = f64::NAN,
            |f| f.a24 = f64::NAN,
            |f| f.a33 = f64::NAN,
            |f| f.a34 = f64::NAN,
            |f| f.a44 = f64::NAN,
            |f| f.b1 = f64::NAN,
            |f| f.b2 = f64::NAN,
            |f| f.b3 = f64::NAN,
            |f| f.b4 = f64::NAN,
            |f| f.error = f64::NAN,
            |f| f.weight = f64::NAN,
            |f| f.usual = f64::NAN,
            |f| f.select_err = f64::NAN,
            |f| f.select_w = f64::NAN,
            |f| f.q = f64::NAN,
        ];
        for (index, set) in cases.iter().enumerate() {
            assert!(
                fit_with_nan(set).validate_finite("salon", 0).is_err(),
                "case {index}"
            );
        }
        // Infinite values are rejected too, and the message names the field.
        assert!(fit_with_nan(|f| f.q_area = f64::INFINITY)
            .validate_finite("salon", 0)
            .is_err());
        assert!(fit_with_nan(|f| f.q_out_area = f64::NAN)
            .validate_finite("salon", 0)
            .is_err());
        assert_eq!(
            fit_with_nan(|f| f.a11 = f64::NAN)
                .validate_finite("salon", 3)
                .unwrap_err(),
            "thermal.salon.fits[3].a11 must be finite"
        );
    }

    #[test]
    fn validate_finite_rejects_each_non_finite_learner_field() {
        let learner = RoomThermalLearner::default();
        assert!(learner.validate_finite("salon").is_ok());
        // Each scalar field alone.
        let scalars: [fn(&mut RoomThermalLearner); 11] = [
            |l| l.heat_windows = f64::NAN,
            |l| l.idle_windows = f64::NAN,
            |l| l.outdoor_sum = f64::NAN,
            |l| l.outdoor_weight = f64::NAN,
            |l| l.outdoor_min_c = f64::NAN,
            |l| l.outdoor_max_c = f64::NAN,
            |l| l.window.start_temp_c = f64::NAN,
            |l| l.window.duration_min = f64::NAN,
            |l| l.window.t_area = f64::NAN,
            |l| l.window.t_out_area = f64::NAN,
            |l| l.window.s_area = f64::NAN,
        ];
        for (index, set) in scalars.iter().enumerate() {
            let mut learner = RoomThermalLearner::default();
            set(&mut learner);
            assert!(learner.validate_finite("salon").is_err(), "scalar {index}");
        }
        // A non-finite value inside any candidate fit is rejected.
        let mut learner = RoomThermalLearner::default();
        learner.fits[2].b4 = f64::NAN;
        assert_eq!(
            learner.validate_finite("salon").unwrap_err(),
            "thermal.salon.fits[2].b4 must be finite"
        );
        // last_obs optional fields and sun.
        for set in [
            (|l: &mut RoomThermalLearner| {
                l.last_obs = Some(LastObservation {
                    ts_ms: 0,
                    temp_c: Some(f64::NAN),
                    outdoor_c: None,
                    sun: 0.0,
                    u: None,
                    clean: false,
                })
            }) as fn(&mut RoomThermalLearner),
            |l| {
                l.last_obs = Some(LastObservation {
                    ts_ms: 0,
                    temp_c: None,
                    outdoor_c: Some(f64::NAN),
                    sun: 0.0,
                    u: None,
                    clean: false,
                })
            },
            |l| {
                l.last_obs = Some(LastObservation {
                    ts_ms: 0,
                    temp_c: None,
                    outdoor_c: None,
                    sun: 0.0,
                    u: Some(f64::NAN),
                    clean: false,
                })
            },
            |l| {
                l.last_obs = Some(LastObservation {
                    ts_ms: 0,
                    temp_c: None,
                    outdoor_c: None,
                    sun: f64::NAN,
                    u: None,
                    clean: false,
                })
            },
        ] {
            let mut learner = RoomThermalLearner::default();
            set(&mut learner);
            assert!(learner.validate_finite("salon").is_err());
        }
        // Finite last_obs passes.
        let mut learner = RoomThermalLearner::default();
        learner.last_obs = Some(LastObservation {
            ts_ms: 0,
            temp_c: Some(19.0),
            outdoor_c: Some(5.0),
            sun: 0.0,
            u: Some(1.0),
            clean: true,
        });
        assert!(learner.validate_finite("salon").is_ok());
    }

    #[test]
    fn validate_finite_rejects_non_finite_preheat_fields() {
        // Active episode target.
        let mut tracker = RoomPreheatTracker::default();
        tracker.active = Some(ActivePreheat {
            return_at_ms: 0,
            started_at_ms: 0,
            target_c: f64::NAN,
            trigger_room: TriggerRoom::Both,
            reached_at_ms: None,
        });
        assert_eq!(
            tracker.validate_finite("salon").unwrap_err(),
            "thermal.preheat.salon.active.target_c must be finite"
        );
        // Recorded result target and offset.
        let mut tracker = RoomPreheatTracker::default();
        tracker.results.push(PreheatResult {
            return_at_ms: 0,
            started_at_ms: 0,
            target_c: 19.0,
            reached_at_ms: None,
            offset_min: None,
            trigger_room: TriggerRoom::Both,
        });
        tracker.results.push(PreheatResult {
            return_at_ms: 0,
            started_at_ms: 0,
            target_c: f64::NAN,
            reached_at_ms: None,
            offset_min: None,
            trigger_room: TriggerRoom::Both,
        });
        assert_eq!(
            tracker.validate_finite("chambre").unwrap_err(),
            "thermal.preheat.chambre.results[1].target_c must be finite"
        );
        let mut tracker = RoomPreheatTracker::default();
        tracker.results.push(PreheatResult {
            return_at_ms: 0,
            started_at_ms: 0,
            target_c: 19.0,
            reached_at_ms: Some(0),
            offset_min: Some(f64::INFINITY),
            trigger_room: TriggerRoom::Both,
        });
        assert!(tracker.validate_finite("salon").is_err());
        // Finite state passes; the tracker delegates both rooms.
        let tracker = PreheatTracker::default();
        assert!(tracker.validate_finite().is_ok());
        let mut tracker = PreheatTracker::default();
        tracker.chambre.active = Some(ActivePreheat {
            return_at_ms: 0,
            started_at_ms: 0,
            target_c: f64::NAN,
            trigger_room: TriggerRoom::Both,
            reached_at_ms: None,
        });
        assert_eq!(
            tracker.validate_finite().unwrap_err(),
            "thermal.preheat.chambre.active.target_c must be finite"
        );
        // ThermalState delegates to both learners and the preheat tracker.
        let state = ThermalState::default();
        assert!(state.validate_finite().is_ok());
        let mut state = ThermalState::default();
        state.chambre.heat_windows = f64::NAN;
        assert!(state.validate_finite().is_err());
    }
    // PART 5 — gap-covering tests identified from the pass-1 survivor analysis

    #[test]
    fn build_weather_fns_pins_the_current_condition_cover_path() {
        // No forecast points: the current condition drives the cover
        // (condition_cover("cloudy") = 0.9 -> raw 90 %), with a valid frozen
        // elevation of 30 degrees.
        let mut snap = base_snapshot();
        snap.sun_elevation_deg = valid(30.0);
        snap.weather_condition = valid("cloudy".to_owned());
        snap.hourly_forecast = Vec::new();
        let (_outdoor_fn, sun_fn) = build_weather_fns(&snap, None, true, 5.0);
        // sin(30°) * cloud_factor(0.9) — a `* 100.0` mutant on the condition
        // path changes the cover and therefore the signal.
        assert_close(sun_fn(START_MS), 0.23790677194631024);
        assert_close(sun_fn(START_MS + 3_600_000), 0.23790677194631024);
    }

    #[test]
    fn interpolate_pins_a_later_window_with_non_collinear_points() {
        // Three non-collinear points: only the second window contains 250.
        // A `&&` -> `||` mutant matches the first window and returns 15.0.
        let points = [(100, 0.0), (200, 10.0), (300, 50.0)];
        assert_eq!(interpolate(&points, 250, 7.5), 30.0);
        assert_eq!(interpolate(&points, 150, 7.5), 5.0);
        assert_eq!(interpolate(&points, 50, 7.5), 0.0);
        assert_eq!(interpolate(&points, 350, 7.5), 50.0);
    }

    #[test]
    fn observe_pins_the_zero_dt_and_backward_step_branches() {
        // A repeated timestamp updates the last observation but does NOT
        // re-anchor q or reset the window (a `<` -> `==`/`<=` mutant on the
        // backward-clock guard would call start_fresh instead).
        let mut learner = RoomThermalLearner::default();
        learner.observe(START_MS, clean_obs(19.0, 5.0, 0.0, 1.0));
        learner.observe(START_MS + 60_000, clean_obs(19.0, 5.0, 0.0, 1.0));
        assert_eq!(learner.window.duration_min, 1.0);
        assert_eq!(learner.fits[0].q_area, 1.0);
        learner.observe(START_MS + 60_000, clean_obs(19.0, 5.0, 0.0, 0.0));
        assert_eq!(learner.window.duration_min, 1.0, "dt == 0 keeps the window");
        assert_eq!(learner.fits[0].q_area, 1.0, "dt == 0 does not re-anchor");
        assert_eq!(learner.fits[0].q, 1.0);
        assert_eq!(learner.last_obs.unwrap().u, Some(0.0), "last_obs updated");
        // A backward step resets cleanly: no negative integration (a `==`
        // mutant on `dt_min < 0.0` would integrate a negative interval).
        let mut learner = RoomThermalLearner::default();
        learner.observe(START_MS, clean_obs(19.0, 5.0, 0.0, 1.0));
        learner.observe(START_MS + 60_000, clean_obs(19.0, 5.0, 0.0, 1.0));
        learner.observe(START_MS, clean_obs(19.0, 5.0, 0.0, 1.0));
        assert_eq!(learner.window.duration_min, 0.0, "backward step resets");
        assert_eq!(learner.fits[0].q_area, 0.0);
        assert_eq!(learner.windows_ingested, 0);
    }

    #[test]
    fn observe_pins_the_disturbed_interval_guard() {
        // Clean observation after a disturbed one: the interval is dropped
        // (a `||` -> `&&` mutant on `!clean || !prev.clean || dt > MAX_GAP`
        // would integrate across the disturbed stretch).
        let mut learner = RoomThermalLearner::default();
        learner.observe(
            START_MS,
            RoomObservation {
                temp_c: Some(19.0),
                outdoor_c: Some(5.0),
                sun: 0.0,
                u: Some(1.0),
                disturbed: true,
            },
        );
        learner.observe(START_MS + 60_000, clean_obs(19.0, 5.0, 0.0, 1.0));
        assert_eq!(learner.window.duration_min, 0.0);
        assert_eq!(learner.window.start_ms, Some(START_MS + 60_000));
        assert_eq!(learner.fits[0].q_area, 0.0);
        // Disturbed observation after a clean one: same drop.
        let mut learner = RoomThermalLearner::default();
        learner.observe(START_MS, clean_obs(19.0, 5.0, 0.0, 1.0));
        learner.observe(
            START_MS + 60_000,
            RoomObservation {
                temp_c: Some(19.0),
                outdoor_c: Some(5.0),
                sun: 0.0,
                u: Some(1.0),
                disturbed: true,
            },
        );
        assert_eq!(learner.window.duration_min, 0.0);
        assert_eq!(learner.window.start_ms, None);
        assert_eq!(learner.fits[0].q_area, 0.0);
    }

    #[test]
    fn close_window_outdoor_max_tracks_a_colder_third_window() {
        // Third window colder than the running max: the max decays toward it
        // (pins the max-line pull mutants that the warmer second window
        // masks behind the .max() clamp).
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 15.0, 19.0); // outdoor mean 5.0
        close_crafted_window_full(&mut learner, 15.0, 0.0, 570.0, 270.0, 19.0); // 9.0
        close_crafted_window_full(&mut learner, 15.0, 0.0, 570.0, 90.0, 19.0); // 3.0
        let pull = 1.0 - F_LITERAL;
        // min clamps to the new mean 3.0; max decays: 9.0 + (3.0 - 9.0) * pull.
        assert_eq!(learner.outdoor_min_c, 3.0);
        assert_close(learner.outdoor_max_c, 9.0 + (3.0 - 9.0) * pull);
        let sum_w2 = 5.0 * F_LITERAL + 9.0;
        assert_close(learner.outdoor_sum, sum_w2 * F_LITERAL + 3.0);
        assert_close(learner.outdoor_weight, (F_LITERAL + 1.0) * F_LITERAL + 1.0);
    }

    #[test]
    fn reselect_pins_the_error_division_with_distinct_weights() {
        // err = select_err / select_w: a `%` mutant flips the ordering here
        // (7.0/3.0 = 2.33 vs 5.0/3.0 = 1.67, but 7.0%3.0 = 1.0 < 5.0%3.0 = 2.0).
        let mut learner = RoomThermalLearner::default();
        learner.fits[2].windows = 3;
        learner.fits[2].select_w = 3.0;
        learner.fits[2].select_err = 7.0;
        learner.fits[5].windows = 3;
        learner.fits[5].select_w = 3.0;
        learner.fits[5].select_err = 5.0;
        learner.reselect();
        assert_eq!(learner.selected, Some(5));
        // A `*` mutant flips this ordering (1.0/10.0 = 0.1 vs 2.0/3.0 = 0.67,
        // but 1.0*10.0 = 10.0 > 2.0*3.0 = 6.0).
        let mut learner = RoomThermalLearner::default();
        learner.fits[2].windows = 3;
        learner.fits[2].select_w = 10.0;
        learner.fits[2].select_err = 1.0;
        learner.fits[5].windows = 3;
        learner.fits[5].select_w = 3.0;
        learner.fits[5].select_err = 2.0;
        learner.reselect();
        assert_eq!(learner.selected, Some(2));
    }

    #[test]
    fn push_result_drains_the_excess_when_state_is_overflowed() {
        // Pre-populated overflow (e.g. deserialized state): one push must
        // drain down to the limit (a `-` -> `/` mutant on the excess
        // computation would drain only len/20 instead of len-20).
        let mut tracker = RoomPreheatTracker::default();
        for index in 0..25 {
            tracker.results.push(PreheatResult {
                return_at_ms: index as i64,
                started_at_ms: 0,
                target_c: 19.0,
                reached_at_ms: Some(0),
                offset_min: Some(0.0),
                trigger_room: TriggerRoom::Both,
            });
        }
        tracker.push_result(PreheatResult {
            return_at_ms: 25,
            started_at_ms: 0,
            target_c: 19.0,
            reached_at_ms: Some(0),
            offset_min: Some(0.0),
            trigger_room: TriggerRoom::Both,
        });
        assert_eq!(tracker.results.len(), 20);
        assert_eq!(tracker.results[0].return_at_ms, 6);
        assert_eq!(tracker.results[19].return_at_ms, 25);
    }

    #[test]
    fn inertia_decision_pins_the_projection_horizons_at_decision_level() {
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.0;
        // Stop horizon: tau_off = 25 -> min(2*25, 60) = 50 min. The peak at
        // 50 min (19.1072) crosses the 19.09 target while the peak at the
        // mutated horizon min(2+25, 60) = 27 min (19.0829) does not.
        let stop_model = ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.02,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 25.0,
            q_now: 0.15,
        };
        assert_eq!(
            decide(
                &stop_model,
                Some(18.8),
                Some(19.09),
                true,
                0,
                &outdoor,
                &sun
            ),
            "stop"
        );
        // Start horizon: tau_min = 40 -> min(2*40, 90) = 80 min. The trough at
        // 80 min (18.58773) crosses target - 0.4 = 18.588 while the trough at
        // the mutated horizon min(2+40, 90) = 42 min (18.58856) does not.
        let start_model = ThermalModel {
            h: 1.0,
            c: 0.0,
            k: 0.05,
            s: 0.0,
            tau_min: 40.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        };
        assert_eq!(
            decide(
                &start_model,
                Some(18.8),
                Some(18.988),
                false,
                0,
                &outdoor,
                &sun
            ),
            "start"
        );
    }

    #[test]
    fn extreme_ahead_pins_the_heating_branch_turn() {
        // u = 1 (heating branch tracks the minimum): the temperature falls,
        // recovers by only ~0.025 (< TURN_MARGIN 0.05) at minute 11, then
        // falls again — the tracking must continue to the horizon cap.
        let model = ThermalModel {
            h: 0.0,
            c: 0.0,
            k: 0.1,
            s: 6.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 1.0,
        };
        let outdoor = |_ts: i64| 5.0;
        let pulse = |ts: i64| {
            let minute = (ts - START_MS) / 60_000;
            if minute == 11 {
                0.5
            } else {
                0.0
            }
        };
        // Original: no break at the sub-margin recovery, extreme = t at the
        // 90-minute cap. A `<` mutant on the turn guard breaks at minute 11
        // and returns the first minimum (19.7519) instead.
        assert_close(
            model.extreme_ahead(20.0, 1.0, &outdoor, &pulse, START_MS, 600.0),
            17.9528309680975,
        );
        assert_close(
            model.extreme_ahead(20.0, 1.0, &outdoor, &pulse, START_MS, 90.0),
            17.9528309680975,
        );
    }

    // --- Lot 2 pass 3: targeted kills for the remaining pass-2 survivors -----

    #[test]
    fn noaa_elevation_pins_sub_hour_timestamps() {
        // The minute/second terms of `hour_utc` are invisible to whole-hour
        // pins: every operator mutant on that line moves the result by >= 4e-2
        // degrees here, far outside the assert_close tolerance.
        let t1 = chrono::DateTime::parse_from_rfc3339("2026-03-20T12:30:30Z")
            .unwrap()
            .timestamp_millis();
        let t2 = chrono::DateTime::parse_from_rfc3339("2026-07-15T08:45:15Z")
            .unwrap()
            .timestamp_millis();
        assert_close(noaa_elevation_deg(t1, 49.0, 6.0), 39.546913317238804);
        assert_close(noaa_elevation_deg(t2, -33.9, 151.2), -20.74397211474438);
    }

    #[test]
    fn thermal_fit_add_decays_solar_and_outdoor_sums_exactly() {
        // a44/b3/b4 stayed 0 in every pre-existing scenario, so their decay
        // was unpinned. Two ingestions with nonzero x[2], x[3] and y.
        let mut fit = ThermalFit::new(30.0, 30.0);
        fit.add([1.0, 2.0, 3.0, 4.0], 5.0, 0.5, 2.0);
        fit.add([0.0, 0.0, 1.0, 1.0], 2.0, 1.0, 0.25);
        assert_close(fit.a44, 8.0 * F_LITERAL + 1.0);
        assert_close(fit.b3, 7.5 * F_LITERAL + 2.0);
        assert_close(fit.b4, 10.0 * F_LITERAL + 2.0);
    }

    #[test]
    fn solve_drops_the_curve_parameter_when_the_check_fails_at_minus_twenty() {
        // h = 2, c = -2: h - c*(-20) = -38 <= 0 drops c, while the symmetric
        // [20, 20] check produced by deleting CURVE_CHECK's minus sign keeps
        // it. Diagonal normal equations: 0.99 + RIDGE = 1.0 and
        // 1.99 + RIDGE = 2.0 exactly, b1 + RIDGE*PRIOR[0] = 2.0 exactly.
        let fit = ThermalFit {
            a11: 0.99,
            a22: 0.99,
            a33: 0.99,
            a44: 1.99,
            b1: 1.99,
            b2: -2.0,
            b3: 0.5,
            b4: 4.0,
            error: 0.0,
            weight: 1.0,
            ..Default::default()
        };
        assert_eq!(fit.solve(5.0), Some([2.0, 0.0, 0.5, 2.0]));
    }

    #[test]
    fn solve_keeps_k_at_exactly_zero_without_dropping_it() {
        // theta[2] == +0.0 exactly with column 2 coupled to column 3
        // (a34 = 0.3): `< 0.0` keeps k, while a `<= 0.0` mutant drops it and
        // the re-solve shifts theta[3] by one ulp (2.5000000000000004 -> 2.5).
        let fit = ThermalFit {
            a11: 0.99,
            a22: 0.99,
            a33: 0.99,
            a34: 0.3,
            a44: 1.99,
            b1: 1.99,
            b2: 0.0,
            b3: 0.7500000000000001,
            b4: 5.0,
            error: 0.0,
            weight: 1.0,
            ..Default::default()
        };
        assert_eq!(fit.solve(5.0), Some([2.0, 0.0, 0.0, 2.5000000000000004]));
    }

    #[test]
    fn solve_keeps_s_at_the_exact_t_statistic_boundary() {
        // theta[3] == SUN_T_MIN * sqrt(variance) exactly (variance > 0):
        // `<` keeps s, a `<=` mutant drops it and re-solves theta[3] to 0.
        // sqrt is IEEE correctly rounded, so the pin is platform-stable.
        let fit = ThermalFit {
            a11: 0.99,
            a22: 0.99,
            a33: 0.99,
            a44: 1.99,
            b1: 1.99,
            b2: 0.0,
            b3: 0.5,
            b4: 0.35355339059327134,
            error: 0.049999999999999656,
            weight: 1.0,
            ..Default::default()
        };
        assert_eq!(fit.solve(5.0), Some([2.0, 0.0, 0.5, 0.17677669529663567]));
    }

    #[test]
    fn gauss_solve_keeps_the_first_row_on_an_exact_pivot_tie() {
        // |m[1][0]| == |m[0][0]| exactly: strict `>` keeps row 0 as pivot,
        // while `>=` swaps in row 1 and the elimination path shifts x[0] by
        // one ulp (9.999999999999986 -> 9.999999999999984).
        let a = [
            [0.1, 0.2, 0.0, 0.0],
            [0.1, 0.3, 0.1, 0.0],
            [0.0, 0.1, 0.2, 0.1],
            [0.0, 0.0, 0.1, 0.3],
        ];
        assert_eq!(
            gauss_solve(&a, &[1.0, 2.0, 3.0, 4.0]),
            Some([
                9.999999999999986,
                6.661338147750939e-15,
                9.999999999999995,
                10.000000000000002
            ])
        );
    }

    #[test]
    fn simulate_minutes_rejects_invalid_entries_before_consulting_weather() {
        use std::cell::Cell;
        let model = test_model();
        let outdoor_calls = Cell::new(0);
        let sun_calls = Cell::new(0);
        let outdoor = |_ts: i64| {
            outdoor_calls.set(outdoor_calls.get() + 1);
            5.0
        };
        let sun = |_ts: i64| {
            sun_calls.set(sun_calls.get() + 1);
            0.0
        };
        // Non-finite current temperature: early None, weather never sampled
        // (a `&&` mutant on the first disjunct proceeds and samples).
        assert_eq!(
            model.predict_minutes(f64::NAN, 19.0, &outdoor, &sun, START_MS, 10.0),
            None
        );
        assert_eq!(outdoor_calls.get(), 0);
        assert_eq!(sun_calls.get(), 0);
        // Non-finite target: same early abort (kills both `||`->`&&` mutants).
        assert_eq!(
            model.predict_minutes(16.0, f64::NAN, &outdoor, &sun, START_MS, 10.0),
            None
        );
        assert_eq!(outdoor_calls.get(), 0);
        assert_eq!(sun_calls.get(), 0);
        // Non-positive horizon: same early abort.
        assert_eq!(
            model.predict_minutes(16.0, 19.0, &outdoor, &sun, START_MS, 0.0),
            None
        );
        assert_eq!(outdoor_calls.get(), 0);
        assert_eq!(sun_calls.get(), 0);
    }

    #[test]
    fn simulate_minutes_aborts_on_the_first_non_finite_weather_sample() {
        use std::cell::Cell;
        let model = test_model();
        // Sun non-finite: original returns None after exactly one sample of
        // each weather fn; a `&&` mutant keeps simulating NaN deltas for all
        // 10 steps (0.0 * NaN is still NaN, so the result stays None).
        let outdoor_calls = Cell::new(0);
        let sun_calls = Cell::new(0);
        let outdoor = |_ts: i64| {
            outdoor_calls.set(outdoor_calls.get() + 1);
            5.0
        };
        let sun_nan = |_ts: i64| {
            sun_calls.set(sun_calls.get() + 1);
            f64::NAN
        };
        assert_eq!(
            model.predict_minutes(16.0, 19.0, &outdoor, &sun_nan, START_MS, 10.0),
            None
        );
        assert_eq!(outdoor_calls.get(), 1);
        assert_eq!(sun_calls.get(), 1);
        // Outdoor non-finite, sun finite: same early abort.
        let outdoor_calls = Cell::new(0);
        let sun_calls = Cell::new(0);
        let outdoor_nan = |_ts: i64| {
            outdoor_calls.set(outdoor_calls.get() + 1);
            f64::NAN
        };
        let sun = |_ts: i64| {
            sun_calls.set(sun_calls.get() + 1);
            0.0
        };
        assert_eq!(
            model.predict_minutes(16.0, 19.0, &outdoor_nan, &sun, START_MS, 10.0),
            None
        );
        assert_eq!(outdoor_calls.get(), 1);
        assert_eq!(sun_calls.get(), 1);
    }

    #[test]
    fn predict_minutes_pins_the_solar_gain_term() {
        // s != 0 and sun != 0 make the `+ self.s * sun` delta term observable:
        // `+`->`-` and `*`->`+` mutants both move the result by minutes.
        let model = ThermalModel {
            h: 10.0,
            c: 0.02,
            k: 0.4,
            s: 2.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        };
        let outdoor = |_ts: i64| 5.0;
        let sun = |_ts: i64| 0.5;
        assert_close(
            model
                .predict_minutes(16.0, 19.0, &outdoor, &sun, START_MS, 1440.0)
                .unwrap(),
            90.68243604291884,
        );
    }

    #[test]
    fn simulate_minutes_treats_an_epsilon_span_as_instant_reach() {
        // delta == fl(1e-12) exactly at minute 1 (h = 6e-11, q_avg = 1 because
        // q == u, then /60): span.abs() == 1e-12 is not > 1e-12, so the
        // interpolation branch is skipped and the reach counts as a full
        // minute; a `>=` mutant interpolates the half-minute fraction instead.
        // q_after's exp() is multiplied by (q - u) == 0, so the pin is exact.
        let model = ThermalModel {
            h: 6e-11,
            c: 0.0,
            k: 0.0,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 1.0,
        };
        let zero = |_ts: i64| 0.0;
        assert_eq!(
            model.predict_minutes(0.0, 5e-13, &zero, &zero, START_MS, 10.0),
            Some(1.0)
        );
    }

    #[test]
    fn extreme_ahead_stops_sampling_weather_at_the_first_non_finite_value() {
        use std::cell::Cell;
        // Slow model (per-minute move << TURN_MARGIN): no turn break before
        // minute 3. Sun turns non-finite at minute 3 — the original breaks
        // there after 3 samples of each weather fn; a `&&` mutant keeps
        // simulating NaN deltas to the 60-minute horizon cap. q == u == 0 makes
        // q_after's exp() irrelevant, so the extreme pin is exact.
        let model = ThermalModel {
            h: 0.5,
            c: 0.0,
            k: 0.01,
            s: 0.0,
            tau_min: 45.0,
            tau_off_min: 90.0,
            q_now: 0.0,
        };
        let outdoor_calls = Cell::new(0);
        let sun_calls = Cell::new(0);
        let outdoor = |_ts: i64| {
            outdoor_calls.set(outdoor_calls.get() + 1);
            5.0
        };
        let sun = |ts: i64| {
            sun_calls.set(sun_calls.get() + 1);
            if (ts - START_MS) / 60_000 >= 3 {
                f64::NAN
            } else {
                0.0
            }
        };
        assert_eq!(
            model.extreme_ahead(21.0, 0.0, &outdoor, &sun, START_MS, 600.0),
            21.0
        );
        assert_eq!(outdoor_calls.get(), 3);
        assert_eq!(sun_calls.get(), 3);
    }

    #[test]
    fn close_window_decays_idle_counters_once_per_ingested_window() {
        // Idle twin of close_window_decays_counters_once_per_ingested_window:
        // q_mean == 0.2 == IDLE_WINDOW_Q exactly, ingested twice, so
        // idle_windows = 1.0 * f + 1.0 (a `/=` mutant gives 1.0 / f + 1.0).
        let mut learner = RoomThermalLearner::default();
        close_crafted_window(&mut learner, 6.0, 19.0);
        close_crafted_window(&mut learner, 6.0, 19.0);
        assert_close(learner.idle_windows, F_LITERAL + 1.0);
        assert_eq!(learner.heat_windows, 0.0);
        assert_eq!(learner.windows_ingested, 2);
    }

    // --- Lot 5: diagnostics, no-effect watch, reset -------------------------

    const HOUR_MS: i64 = 3_600_000;

    fn no_sun(_ts: i64) -> f64 {
        0.0
    }

    /// A genuinely learned learner (72 h synthetic ground truth).
    fn learned_learner() -> RoomThermalLearner {
        let sim = default_sim();
        let mut learner = RoomThermalLearner::default();
        run_simulation(&sim, &mut learner, 0, 72 * 60, 5, 18.0, 0.0, None);
        assert!(learner.learned(), "synthetic run must learn");
        assert!(learner.model().is_some(), "a candidate must be selected");
        learner
    }

    fn full_heat_obs(temp_c: f64, outdoor_c: f64) -> RoomObservation {
        RoomObservation {
            temp_c: Some(temp_c),
            outdoor_c: Some(outdoor_c),
            sun: 0.0,
            u: Some(1.0),
            disturbed: false,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn drive_watch(
        watch: &mut RoomNoEffectState,
        learner: &RoomThermalLearner,
        start_ms: i64,
        ticks: usize,
        temp_c: f64,
        outdoor_c: f64,
        target_c: Option<f64>,
        hours: u32,
        room: RoomId,
    ) -> Vec<Option<Alert>> {
        (0..=ticks)
            .map(|k| {
                update_no_effect(
                    watch,
                    learner,
                    &full_heat_obs(temp_c, outdoor_c),
                    target_c,
                    hours,
                    &no_sun,
                    start_ms + k as i64 * 10 * 60_000,
                    room,
                    false,
                )
            })
            .collect()
    }

    #[test]
    fn outdoor_spread_diagnostics_are_exact_on_crafted_fits() {
        // Cold learner: no heating weight, no solar evidence.
        let cold = RoomThermalLearner::default();
        assert_eq!(cold.outdoor_spread_c(), 0.0);
        assert_eq!(cold.outdoor_spread_q2_c(), None);
        assert_eq!(cold.sun_seen(), 0.0);

        // Crafted fit 0 (used when nothing is selected):
        // variance = a22/a11 - (a12/a11)^2 = 8/4 - (2/4)^2 = 1.75.
        let mut learner = RoomThermalLearner::default();
        learner.fits[0].a11 = 4.0;
        learner.fits[0].a12 = 2.0;
        learner.fits[0].a22 = 8.0;
        learner.fits[0].a44 = 3.0;
        assert_eq!(learner.outdoor_spread_q2_c(), Some(1.75_f64.sqrt()));
        assert_eq!(learner.sun_seen(), 3.0);

        // The selected fit wins over fit 0.
        learner.fits[1].a11 = 1.0;
        learner.fits[1].a12 = 0.0;
        learner.fits[1].a22 = 9.0;
        learner.fits[1].a44 = 7.0;
        learner.selected = Some(1);
        assert_eq!(learner.outdoor_spread_q2_c(), Some(3.0));
        assert_eq!(learner.sun_seen(), 7.0);

        // a11 == 0 or negative: no heating weight seen yet -> None.
        learner.fits[1].a11 = 0.0;
        assert_eq!(learner.outdoor_spread_q2_c(), None);
        learner.fits[1].a11 = -2.0;
        assert_eq!(learner.outdoor_spread_q2_c(), None);
        // NaN a11 compares false under `> 0.0` -> None, never Some(NaN).
        learner.fits[1].a11 = f64::NAN;
        assert_eq!(learner.outdoor_spread_q2_c(), None);

        // Negative variance clamps to 0.0 (still Some, finite).
        learner.fits[1].a11 = 1.0;
        learner.fits[1].a12 = 2.0;
        learner.fits[1].a22 = 1.0; // 1 - 4 = -3 -> max(0) -> 0
        assert_eq!(learner.outdoor_spread_q2_c(), Some(0.0));

        // Non-finite result -> None (infinite a22).
        learner.fits[1].a12 = 0.0;
        learner.fits[1].a22 = f64::INFINITY;
        assert_eq!(learner.outdoor_spread_q2_c(), None);

        // Defensive: an empty fits vector (corrupt payload) -> None / 0.0.
        let mut empty = RoomThermalLearner::default();
        empty.fits.clear();
        assert_eq!(empty.outdoor_spread_q2_c(), None);
        assert_eq!(empty.sun_seen(), 0.0);
    }

    #[test]
    fn learned_learner_exposes_positive_spread_and_sun_diagnostics() {
        let learner = learned_learner();
        assert!(learner.outdoor_spread_c() > 0.0);
        let q2 = learner
            .outdoor_spread_q2_c()
            .expect("a learned fit has a11 > 0");
        assert!(q2 > 0.0 && q2.is_finite(), "q2 spread: {q2}");
        assert!(learner.sun_seen() > 0.0, "daytime windows see sun");
        // The summary carries the same diagnostics to sensors and reports.
        let summary = learner.summary();
        assert_eq!(summary.outdoor_spread_c, learner.outdoor_spread_c());
        assert_eq!(summary.outdoor_spread_q2_c, learner.outdoor_spread_q2_c());
        assert_eq!(summary.sun_seen, learner.sun_seen());
    }

    #[test]
    fn simulate_temp_reuses_the_euler_integration_and_guards_inputs() {
        let model = test_model();
        // 60 min at u = 1 from 16 °C, outdoor 5 °C, no sun: the trajectory
        // must match predict_minutes exactly (same euler steps, same start).
        let t60 = model
            .simulate_temp(16.0, 5.0, 0.0, 1.0, 60.0, &no_sun, START_MS)
            .expect("finite inputs simulate");
        assert!(t60 > 16.0, "full heat must raise the temperature");
        let outdoor5 = |_ts: i64| 5.0;
        let minutes = model
            .predict_minutes(16.0, t60, &outdoor5, &no_sun, START_MS, 120.0)
            .expect("t60 is reachable");
        assert!((minutes - 60.0).abs() < 1e-9, "minutes: {minutes}");
        // u = 0 cools toward the outdoor temperature.
        let cooled = model
            .simulate_temp(16.0, 5.0, 0.0, 0.0, 60.0, &no_sun, START_MS)
            .expect("finite inputs simulate");
        assert!(cooled < 16.0 && cooled > 5.0, "cooled: {cooled}");
        // Solar gain heats more than no sun.
        let sunny = |_ts: i64| 1.0;
        let model_s = ThermalModel {
            s: 2.0,
            ..test_model()
        };
        let with_sun = model_s
            .simulate_temp(16.0, 5.0, 0.0, 1.0, 60.0, &sunny, START_MS)
            .unwrap();
        let without_sun = model_s
            .simulate_temp(16.0, 5.0, 0.0, 1.0, 60.0, &no_sun, START_MS)
            .unwrap();
        assert!(with_sun > without_sun);
        // Non-finite or degenerate inputs: None, never NaN.
        for result in [
            model.simulate_temp(f64::NAN, 5.0, 0.0, 1.0, 60.0, &no_sun, START_MS),
            model.simulate_temp(16.0, f64::NAN, 0.0, 1.0, 60.0, &no_sun, START_MS),
            model.simulate_temp(16.0, 5.0, f64::NAN, 1.0, 60.0, &no_sun, START_MS),
            model.simulate_temp(16.0, 5.0, 0.0, f64::NAN, 60.0, &no_sun, START_MS),
            model.simulate_temp(16.0, 5.0, 0.0, 1.0, 0.0, &no_sun, START_MS),
            model.simulate_temp(16.0, 5.0, 0.0, 1.0, -5.0, &no_sun, START_MS),
            model.simulate_temp(16.0, 5.0, 0.0, 1.0, 60.0, &|_ts| f64::NAN, START_MS),
        ] {
            assert_eq!(result, None);
        }
        // The horizon is capped at MAX_SIM_MINUTES.
        let capped = model
            .simulate_temp(16.0, 5.0, 0.0, 1.0, 100_000.0, &no_sun, START_MS)
            .unwrap();
        let exact = model
            .simulate_temp(
                16.0,
                5.0,
                0.0,
                1.0,
                f64::from(MAX_SIM_MINUTES),
                &no_sun,
                START_MS,
            )
            .unwrap();
        assert_eq!(capped, exact);
    }

    #[test]
    fn no_effect_watch_starts_accumulates_and_alerts_at_the_hour_threshold() {
        let learner = learned_learner();
        let model = learner.model().unwrap();
        let mut watch = RoomNoEffectState::default();
        let t0 = START_MS;
        // Flat 16 °C room, target 19 °C, constant 5 °C outdoor, 10-min ticks.
        let alerts = drive_watch(
            &mut watch,
            &learner,
            t0,
            13,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Salon,
        );
        // Tick 0 starts the session without alerting.
        assert_eq!(alerts[0], None);
        assert_eq!(watch.since_ms, Some(t0));
        assert_eq!(watch.start_temp_c, Some(16.0));
        assert_eq!(watch.q_start, model.q_now);
        assert_eq!(watch.last_ts_ms, Some(t0 + 13 * 10 * 60_000));
        // Ticks 1..12 accumulate without alerting before the 2 h threshold.
        for (k, alert) in alerts.iter().enumerate().take(12).skip(1) {
            assert_eq!(*alert, None, "tick {k} must not alert yet");
        }
        assert!(watch.outdoor_weight > 0.0);
        assert_close(watch.outdoor_sum / watch.outdoor_weight, 5.0);
        // Tick 12 is exactly 2 h after the start: the alert fires.
        let alert = alerts[12].clone().expect("alert at exactly 2 h");
        assert_eq!(alert.key, "thermal_no_effect_salon");
        assert_eq!(alert.severity, Severity::Warning);
        assert!(alert.message.contains("extérieur moyen 5.0"));
        // The message carries the exact simulated rise (a `-` → `/` mutant
        // on `end_temp - start_temp_c` would change it).
        let expected = model
            .simulate_temp(16.0, 5.0, model.q_now, 1.0, 120.0, &no_sun, t0)
            .map(|end| end - 16.0)
            .unwrap();
        assert!(
            alert
                .message
                .contains(&format!("contre {expected:.2} °C attendus")),
            "{}",
            alert.message
        );
        assert!(watch.alerted);
        assert_eq!(watch.last_alert_ms, Some(t0 + 2 * HOUR_MS));
        // Tick 13: already alerted, no repeat.
        assert_eq!(alerts[13], None);
    }

    #[test]
    fn no_effect_watch_stays_silent_when_the_room_rises_as_expected() {
        let learner = learned_learner();
        let model = learner.model().unwrap();
        let t0 = START_MS;
        // Precondition: the learned model expects a meaningful rise over 2 h.
        let expected = model
            .simulate_temp(16.0, 5.0, model.q_now, 1.0, 120.0, &no_sun, t0)
            .map(|end| end - 16.0)
            .unwrap();
        assert!(
            expected >= NO_EFFECT_MIN_RISE_C,
            "precondition: expected rise {expected}"
        );
        // Actual rise at 50 % of the expected one (>= the 1/3 share): silent.
        let mut watch = RoomNoEffectState::default();
        let mut alerts = drive_watch(
            &mut watch,
            &learner,
            t0,
            11,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Salon,
        );
        let final_temp = 16.0 + expected * 0.5;
        alerts.push(update_no_effect(
            &mut watch,
            &learner,
            &full_heat_obs(final_temp, 5.0),
            Some(19.0),
            2,
            &no_sun,
            t0 + 12 * 10 * 60_000,
            RoomId::Salon,
            false,
        ));
        assert_eq!(alerts[12], None, "half the expected rise is enough");
        assert!(!watch.alerted);
        // Actual rise at 10 % of the expected one (< the 1/3 share): alert.
        let mut watch = RoomNoEffectState::default();
        let mut alerts = drive_watch(
            &mut watch,
            &learner,
            t0,
            11,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Salon,
        );
        let final_temp = 16.0 + expected * 0.1;
        alerts.push(update_no_effect(
            &mut watch,
            &learner,
            &full_heat_obs(final_temp, 5.0),
            Some(19.0),
            2,
            &no_sun,
            t0 + 12 * 10 * 60_000,
            RoomId::Salon,
            false,
        ));
        assert!(alerts[12].is_some(), "a tenth of the expected rise alerts");
    }

    #[test]
    fn no_effect_watch_requirement_gates() {
        let learner = learned_learner();
        let t0 = START_MS;
        let mut watch = RoomNoEffectState::default();
        let tick = |watch: &mut RoomNoEffectState,
                    obs: RoomObservation,
                    target: Option<f64>,
                    hours: u32| {
            update_no_effect(
                watch,
                &learner,
                &obs,
                target,
                hours,
                &no_sun,
                t0,
                RoomId::Salon,
                false,
            )
        };
        // Disabled config: never watches.
        assert_eq!(
            tick(&mut watch, full_heat_obs(16.0, 5.0), Some(19.0), 0),
            None
        );
        assert_eq!(watch.since_ms, None);
        // Unlearned learner: never watches.
        let unlearned = RoomThermalLearner::default();
        assert_eq!(
            update_no_effect(
                &mut watch,
                &unlearned,
                &full_heat_obs(16.0, 5.0),
                Some(19.0),
                2,
                &no_sun,
                t0,
                RoomId::Salon,
                false,
            ),
            None
        );
        assert_eq!(watch.since_ms, None);
        // Not full heat: u = 0, partial, or unknown never watch.
        for u in [Some(0.0), Some(0.5), None] {
            let mut obs = full_heat_obs(16.0, 5.0);
            obs.u = u;
            assert_eq!(tick(&mut watch, obs, Some(19.0), 2), None, "u = {u:?}");
            assert_eq!(watch.since_ms, None);
        }
        // Disturbed observation (aeration, DHW, valve lock, TRV exercise...).
        let mut obs = full_heat_obs(16.0, 5.0);
        obs.disturbed = true;
        assert_eq!(tick(&mut watch, obs, Some(19.0), 2), None);
        assert_eq!(watch.since_ms, None);
        // Missing readings.
        let mut obs = full_heat_obs(16.0, 5.0);
        obs.temp_c = None;
        assert_eq!(tick(&mut watch, obs, Some(19.0), 2), None);
        let mut obs = full_heat_obs(16.0, 5.0);
        obs.outdoor_c = None;
        assert_eq!(tick(&mut watch, obs, Some(19.0), 2), None);
        assert_eq!(watch.since_ms, None);
        // Frost protection: below 8 °C never watches; exactly 8 °C does.
        assert_eq!(
            tick(&mut watch, full_heat_obs(7.9, 5.0), Some(19.0), 2),
            None
        );
        assert_eq!(watch.since_ms, None);
        assert_eq!(
            tick(&mut watch, full_heat_obs(8.0, 5.0), Some(19.0), 2),
            None
        );
        assert_eq!(watch.since_ms, Some(t0), "8.0 °C is not frost");
        // Missing or non-finite target: never watches.
        watch = RoomNoEffectState::default();
        assert_eq!(tick(&mut watch, full_heat_obs(16.0, 5.0), None, 2), None);
        assert_eq!(
            tick(&mut watch, full_heat_obs(16.0, 5.0), Some(f64::NAN), 2),
            None
        );
        assert_eq!(watch.since_ms, None);
        // Target reached within the start band: exactly target - 0.5 does
        // not start a watch; just below does.
        assert_eq!(
            tick(&mut watch, full_heat_obs(18.5, 5.0), Some(19.0), 2),
            None
        );
        assert_eq!(watch.since_ms, None, "18.5 == 19.0 - 0.5 must not watch");
        assert_eq!(
            tick(&mut watch, full_heat_obs(18.49, 5.0), Some(19.0), 2),
            None
        );
        assert_eq!(watch.since_ms, Some(t0));
    }

    #[test]
    fn no_effect_hysteresis_keeps_the_watch_alive_in_the_band() {
        let learner = learned_learner();
        let t0 = START_MS;
        let mut watch = RoomNoEffectState::default();
        // Start the watch at 16 °C (target 19 °C).
        assert_eq!(
            update_no_effect(
                &mut watch,
                &learner,
                &full_heat_obs(16.0, 5.0),
                Some(19.0),
                2,
                &no_sun,
                t0,
                RoomId::Salon,
                false,
            ),
            None
        );
        assert_eq!(watch.since_ms, Some(t0));
        // Once watching, the clear margin is 0.3 °C: 18.6 °C keeps watching.
        assert_eq!(
            update_no_effect(
                &mut watch,
                &learner,
                &full_heat_obs(18.6, 5.0),
                Some(19.0),
                2,
                &no_sun,
                t0 + 10 * 60_000,
                RoomId::Salon,
                false,
            ),
            None
        );
        assert_eq!(watch.since_ms, Some(t0), "18.6 < 19.0 - 0.3 keeps watching");
        assert!(watch.outdoor_weight > 0.0, "the session kept accumulating");
        // Exactly 18.7 == 19.0 - 0.3 clears the watch.
        assert_eq!(
            update_no_effect(
                &mut watch,
                &learner,
                &full_heat_obs(18.7, 5.0),
                Some(19.0),
                2,
                &no_sun,
                t0 + 20 * 60_000,
                RoomId::Salon,
                false,
            ),
            None
        );
        assert_eq!(watch.since_ms, None);
        assert_eq!(watch.start_temp_c, None);
        assert_eq!(watch.last_ts_ms, None);
        assert!(!watch.alerted);
        // A fresh watch at 18.6 °C does NOT start (start margin is 0.5 °C).
        assert_eq!(
            update_no_effect(
                &mut watch,
                &learner,
                &full_heat_obs(18.6, 5.0),
                Some(19.0),
                2,
                &no_sun,
                t0 + 30 * 60_000,
                RoomId::Salon,
                false,
            ),
            None
        );
        assert_eq!(watch.since_ms, None, "18.6 > 19.0 - 0.5 must not start");
    }

    #[test]
    fn no_effect_gap_or_backward_clock_resets_the_session() {
        let learner = learned_learner();
        let t0 = START_MS;
        let mut watch = RoomNoEffectState {
            last_alert_ms: Some(123),
            ..RoomNoEffectState::default()
        };
        let tick = |watch: &mut RoomNoEffectState, now_ms: i64| {
            update_no_effect(
                watch,
                &learner,
                &full_heat_obs(16.0, 5.0),
                Some(19.0),
                2,
                &no_sun,
                now_ms,
                RoomId::Salon,
                false,
            )
        };
        // Start, accumulate one interval, then a 21-minute gap: reset.
        assert_eq!(tick(&mut watch, t0), None);
        assert_eq!(tick(&mut watch, t0 + 10 * 60_000), None);
        assert!(watch.outdoor_weight > 0.0);
        assert_eq!(tick(&mut watch, t0 + 31 * 60_000), None);
        assert_eq!(watch.since_ms, Some(t0 + 31 * 60_000), "gap reset");
        assert_eq!(watch.start_temp_c, Some(16.0));
        assert_eq!(watch.outdoor_sum, 0.0);
        assert_eq!(watch.outdoor_weight, 0.0);
        assert_eq!(watch.last_ts_ms, Some(t0 + 31 * 60_000));
        assert!(!watch.alerted);
        // The anti-spam timestamp survives the reset.
        assert_eq!(watch.last_alert_ms, Some(123));
        // A gap of exactly MAX_GAP_MS does NOT reset.
        assert_eq!(tick(&mut watch, t0 + 51 * 60_000), None);
        assert_eq!(
            watch.since_ms,
            Some(t0 + 31 * 60_000),
            "exactly 20 min is still integrated"
        );
        assert!(watch.outdoor_weight > 0.0);
        // A backward clock step resets the session.
        assert_eq!(tick(&mut watch, t0 + 40 * 60_000), None);
        assert_eq!(watch.since_ms, Some(t0 + 40 * 60_000), "backward reset");
        assert_eq!(watch.outdoor_weight, 0.0);
        assert_eq!(watch.last_alert_ms, Some(123));
    }

    #[test]
    fn no_effect_alert_cooldown_is_24h_and_backward_clock_safe() {
        let learner = learned_learner();
        let t0 = START_MS;
        let mut watch = RoomNoEffectState::default();
        // Session A: alert at T = t0 + 2 h.
        let alerts = drive_watch(
            &mut watch,
            &learner,
            t0,
            12,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Salon,
        );
        assert!(alerts[12].is_some());
        let alert_at = t0 + 2 * HOUR_MS;
        assert_eq!(watch.last_alert_ms, Some(alert_at));
        // Break the watch (heating off), then re-watch: the session clears
        // but the anti-spam timestamp survives.
        let mut obs = full_heat_obs(16.0, 5.0);
        obs.u = Some(0.0);
        assert_eq!(
            update_no_effect(
                &mut watch,
                &learner,
                &obs,
                Some(19.0),
                2,
                &no_sun,
                alert_at + 10 * 60_000,
                RoomId::Salon,
                false,
            ),
            None
        );
        assert_eq!(watch.since_ms, None);
        assert_eq!(watch.last_alert_ms, Some(alert_at));
        // Session B starts 30 min after the alert; at its own 2 h threshold
        // the 24 h cooldown still blocks (2.5 h elapsed).
        let b_start = alert_at + 30 * 60_000;
        let alerts = drive_watch(
            &mut watch,
            &learner,
            b_start,
            12,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Salon,
        );
        assert_eq!(watch.since_ms, Some(b_start));
        assert_eq!(alerts[12], None, "cooldown blocks the re-alert");
        assert!(!watch.alerted);
        // Keep watching: the alert fires exactly 24 h after the first one.
        let mut fired_at = None;
        for k in 13..=200 {
            let now_ms = b_start + k as i64 * 10 * 60_000;
            let alert = update_no_effect(
                &mut watch,
                &learner,
                &full_heat_obs(16.0, 5.0),
                Some(19.0),
                2,
                &no_sun,
                now_ms,
                RoomId::Salon,
                false,
            );
            if alert.is_some() {
                fired_at = Some(now_ms);
                break;
            }
        }
        assert_eq!(
            fired_at,
            Some(alert_at + 24 * HOUR_MS),
            "re-alert exactly at the 24 h cooldown boundary"
        );
        // Backward clock: a last_alert_ms in the future never blocks.
        let mut watch = RoomNoEffectState {
            last_alert_ms: Some(t0 + 100 * HOUR_MS),
            ..RoomNoEffectState::default()
        };
        let alerts = drive_watch(
            &mut watch,
            &learner,
            t0,
            12,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Salon,
        );
        assert!(
            alerts[12].is_some(),
            "a backward clock step must not mute the alert"
        );
    }

    #[test]
    fn no_effect_alert_due_pins_the_thresholds_at_the_exact_boundaries() {
        // Finite, meaningful expected rise with no actual rise: due.
        assert!(no_effect_alert_due(1.0, 0.0));
        // Expected rise exactly at the minimum: still due (`>=` inclusive).
        assert!(no_effect_alert_due(NO_EFFECT_MIN_RISE_C, 0.0));
        // Just below the minimum: not due.
        assert!(!no_effect_alert_due(0.29, 0.0));
        // Actual rise exactly at the share boundary: not due (strict `<`).
        let boundary = NO_EFFECT_MIN_RISE_C * NO_EFFECT_SHARE;
        assert!(!no_effect_alert_due(NO_EFFECT_MIN_RISE_C, boundary));
        // Just below the boundary: due.
        assert!(no_effect_alert_due(NO_EFFECT_MIN_RISE_C, boundary * 0.5));
        // Actual rise above the share: not due.
        assert!(!no_effect_alert_due(1.0, 0.5));
        // Non-finite expected rise: never due.
        assert!(!no_effect_alert_due(f64::NAN, 0.0));
        assert!(!no_effect_alert_due(f64::INFINITY, 0.0));
        assert!(!no_effect_alert_due(f64::NEG_INFINITY, 0.0));
    }

    #[test]
    fn simulate_temp_samples_the_sun_fn_at_exact_minute_timestamps() {
        use std::cell::Cell;
        let model = test_model();
        // The sun closure asserts the exact timestamp of every call:
        // `start_ms + minute * 60_000` for minute = 1..=steps.
        let next_ts = Cell::new(START_MS + 60_000);
        let sun = |ts: i64| {
            assert_eq!(ts, next_ts.get(), "sun sampled at the wrong instant");
            next_ts.set(next_ts.get() + 60_000);
            0.0
        };
        let end = model.simulate_temp(16.0, 5.0, 0.0, 1.0, 5.0, &sun, START_MS);
        assert!(end.is_some());
        assert_eq!(next_ts.get(), START_MS + 6 * 60_000, "5 calls expected");
        // A non-finite sun at minute 3 stops the simulation after exactly
        // 3 samples.
        let calls = Cell::new(0);
        let flaky = |_ts: i64| {
            calls.set(calls.get() + 1);
            if calls.get() >= 3 {
                f64::NAN
            } else {
                0.0
            }
        };
        assert_eq!(
            model.simulate_temp(16.0, 5.0, 0.0, 1.0, 60.0, &flaky, START_MS),
            None
        );
        assert_eq!(calls.get(), 3);
    }

    #[test]
    fn no_effect_same_timestamp_tick_does_not_reset_the_session() {
        let learner = learned_learner();
        let t0 = START_MS;
        let mut watch = RoomNoEffectState::default();
        let tick = |watch: &mut RoomNoEffectState, now_ms: i64| {
            update_no_effect(
                watch,
                &learner,
                &full_heat_obs(16.0, 5.0),
                Some(19.0),
                2,
                &no_sun,
                now_ms,
                RoomId::Salon,
                false,
            )
        };
        assert_eq!(tick(&mut watch, t0), None);
        assert_eq!(tick(&mut watch, t0 + 10 * 60_000), None);
        let since = watch.since_ms;
        let weight = watch.outdoor_weight;
        // A tick at the exact same timestamp as the previous one: no gap,
        // no reset (a `now_ms <= prev` mutant would reset the session here).
        assert_eq!(tick(&mut watch, t0 + 10 * 60_000), None);
        assert_eq!(watch.since_ms, since, "same-ts tick must not reset");
        assert_eq!(watch.outdoor_weight, weight, "zero-length interval");
    }

    #[test]
    fn no_effect_accumulates_exact_time_weighted_outdoor_values() {
        let learner = learned_learner();
        let t0 = START_MS;
        let mut watch = RoomNoEffectState::default();
        let tick = |watch: &mut RoomNoEffectState, now_ms: i64, outdoor: f64| {
            update_no_effect(
                watch,
                &learner,
                &full_heat_obs(16.0, outdoor),
                Some(19.0),
                2,
                &no_sun,
                now_ms,
                RoomId::Salon,
                false,
            )
        };
        assert_eq!(tick(&mut watch, t0, 5.0), None);
        assert_eq!(tick(&mut watch, t0 + 10 * 60_000, 5.0), None);
        // One 10-minute interval at 5 °C: exact time-weighted values (a
        // `/` → `%` or `*` mutant on `dt_h` changes these).
        let dt_h = 600_000.0 / 3_600_000.0;
        assert_eq!(watch.outdoor_weight, dt_h);
        assert_eq!(watch.outdoor_sum, 5.0 * dt_h);
        assert_eq!(tick(&mut watch, t0 + 20 * 60_000, 15.0), None);
        assert_eq!(watch.outdoor_weight, dt_h + dt_h);
        assert_eq!(watch.outdoor_sum, 5.0 * dt_h + 15.0 * dt_h);
    }

    #[test]
    fn no_effect_zero_weight_session_falls_back_to_current_outdoor() {
        let learner = learned_learner();
        let model = learner.model().unwrap();
        let t0 = START_MS;
        let now = t0 + 2 * HOUR_MS;
        // Hand-crafted defensive state: a 2 h old session whose last tick
        // is exactly now (zero-length interval) and whose accumulated
        // weight is still zero. The mean outdoor falls back to the current
        // reading; a `> 0.0` → `>= 0.0` or `== 0.0` mutant on the guard
        // divides 0/0 = NaN and mutes the alert.
        let mut watch = RoomNoEffectState {
            since_ms: Some(t0),
            start_temp_c: Some(16.0),
            q_start: model.q_now,
            outdoor_sum: 0.0,
            outdoor_weight: 0.0,
            last_ts_ms: Some(now),
            alerted: false,
            last_alert_ms: None,
        };
        let alert = update_no_effect(
            &mut watch,
            &learner,
            &full_heat_obs(16.0, 5.0),
            Some(19.0),
            2,
            &no_sun,
            now,
            RoomId::Salon,
            false,
        );
        assert!(
            alert.is_some(),
            "zero-weight session must fall back to the current outdoor"
        );
    }

    #[test]
    fn no_effect_mean_outdoor_uses_the_time_weighted_average() {
        let learner = learned_learner();
        let t0 = START_MS;
        let mut watch = RoomNoEffectState::default();
        // First hour at 0 °C, second hour at 10 °C: time-weighted mean
        // 5 °C while the current reading is 10 °C. A `<`/`==` mutant on
        // the `outdoor_weight > 0.0` guard would use the current reading.
        for k in 0..=12_i64 {
            let outdoor = if k <= 6 { 0.0 } else { 10.0 };
            let alert = update_no_effect(
                &mut watch,
                &learner,
                &full_heat_obs(16.0, outdoor),
                Some(19.0),
                2,
                &no_sun,
                t0 + k * 10 * 60_000,
                RoomId::Salon,
                false,
            );
            if k < 12 {
                assert_eq!(alert, None, "tick {k}");
            } else {
                let alert = alert.expect("alert at 2 h");
                assert!(
                    alert.message.contains("extérieur moyen 5.0"),
                    "mean must be time-weighted: {}",
                    alert.message
                );
            }
        }
    }

    #[test]
    fn no_effect_chambre_alert_uses_its_own_key() {
        let learner = learned_learner();
        let mut watch = RoomNoEffectState::default();
        let alerts = drive_watch(
            &mut watch,
            &learner,
            START_MS,
            12,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Chambre,
        );
        let alert = alerts[12].clone().expect("chambre alert at 2 h");
        assert_eq!(alert.key, "thermal_no_effect_chambre");
        assert_eq!(alert.severity, Severity::Warning);
        assert!(alert.title.contains("Chambre"));
    }

    /// The salon no-effect alert carries the contextual suffix while the
    /// chambre puits heat dump emergency latch is engaged (incident 29/12:
    /// the dump diverted heat to the bedroom and the salon stagnated).
    #[test]
    fn no_effect_salon_alert_carries_the_puits_context_suffix() {
        let learner = learned_learner();
        let mut watch = RoomNoEffectState::default();
        let alerts = drive_watch(
            &mut watch,
            &learner,
            START_MS,
            11,
            16.0,
            5.0,
            Some(19.0),
            2,
            RoomId::Salon,
        );
        assert!(alerts.iter().all(Option::is_none));
        let alert = update_no_effect(
            &mut watch,
            &learner,
            &full_heat_obs(16.0, 5.0),
            Some(19.0),
            2,
            &no_sun,
            START_MS + 12 * 10 * 60_000,
            RoomId::Salon,
            true,
        )
        .expect("the salon no-effect alert fires at 2 h");
        assert_eq!(alert.key, "thermal_no_effect_salon");
        assert!(
            alert.message.contains(" (délestage puits chambre actif)"),
            "suffix missing: {}",
            alert.message
        );
    }

    /// Without the puits latch the message keeps its exact historical shape:
    /// no suffix on either room.
    #[test]
    fn no_effect_alert_without_puits_context_has_no_suffix() {
        let learner = learned_learner();
        for (room, key) in [
            (RoomId::Salon, "thermal_no_effect_salon"),
            (RoomId::Chambre, "thermal_no_effect_chambre"),
        ] {
            let mut watch = RoomNoEffectState::default();
            let alerts = drive_watch(
                &mut watch,
                &learner,
                START_MS,
                11,
                16.0,
                5.0,
                Some(19.0),
                2,
                room,
            );
            assert!(alerts.iter().all(Option::is_none));
            let alert = update_no_effect(
                &mut watch,
                &learner,
                &full_heat_obs(16.0, 5.0),
                Some(19.0),
                2,
                &no_sun,
                START_MS + 12 * 10 * 60_000,
                room,
                false,
            )
            .expect("the no-effect alert fires at 2 h");
            assert_eq!(alert.key, key);
            assert!(
                !alert.message.contains("délestage puits chambre actif"),
                "unexpected suffix: {}",
                alert.message
            );
        }
    }

    /// Integration through `evaluate`: with the puits emergency latch
    /// engaged (the trv pass runs earlier in the engine pass), the salon
    /// alert carries the suffix and the chambre alert never does — the
    /// call site passes `false` for the chambre watch.
    #[test]
    fn evaluate_suffixes_only_the_salon_alert_when_puits_emergency_is_active() {
        let mut state = EngineState {
            thermal: ThermalState {
                salon: learned_learner(),
                chambre: learned_learner(),
                ..ThermalState::default()
            },
            trv_puits_emergency_active: true,
            ..EngineState::default()
        };
        let mut snap = base_snapshot();
        snap.salon_temperature = valid(16.0);
        snap.bedroom_temperature = valid(16.0);
        snap.outside_temperature = valid(5.0);
        let config = DomainConfig::default();
        let heating = heating_decision();
        let aeration = AerationDecision::default();
        let mut last = None;
        for k in 0..=12 {
            let now_ms = START_MS + k * 10 * 60_000;
            let context = build_context(&snap, &state, now_ms, &config);
            last = Some(evaluate(
                &snap, &mut state, now_ms, &config, &heating, &aeration, &context,
            ));
        }
        let decision = last.expect("at least one tick ran");
        let salon_alert = decision
            .alerts
            .iter()
            .find(|alert| alert.key == "thermal_no_effect_salon")
            .expect("the salon no-effect alert fires at 2 h");
        assert!(
            salon_alert
                .message
                .contains(" (délestage puits chambre actif)"),
            "salon suffix missing: {}",
            salon_alert.message
        );
        let chambre_alert = decision
            .alerts
            .iter()
            .find(|alert| alert.key == "thermal_no_effect_chambre")
            .expect("the chambre no-effect alert fires at 2 h");
        assert!(
            !chambre_alert
                .message
                .contains("délestage puits chambre actif"),
            "chambre must never carry the suffix: {}",
            chambre_alert.message
        );
    }

    #[test]
    fn no_effect_validate_finite_rejects_non_finite_fields() {
        let mut state = ThermalState::default();
        assert!(state.validate_finite().is_ok());
        state.no_effect.salon.start_temp_c = Some(f64::NAN);
        assert!(state.validate_finite().is_err());
        state.no_effect.salon.start_temp_c = Some(16.0);
        assert!(state.validate_finite().is_ok());
        state.no_effect.salon.q_start = f64::INFINITY;
        assert!(state.validate_finite().is_err());
        state.no_effect.salon.q_start = 0.0;
        state.no_effect.chambre.outdoor_sum = f64::NAN;
        assert!(state.validate_finite().is_err());
        state.no_effect.chambre.outdoor_sum = 0.0;
        state.no_effect.chambre.outdoor_weight = f64::NEG_INFINITY;
        assert!(state.validate_finite().is_err());
    }

    #[test]
    fn thermal_state_deserializes_legacy_json_without_no_effect() {
        // Pre-no-effect payloads (and empty ones) decode to defaults.
        let state: ThermalState =
            serde_json::from_value(serde_json::json!({})).expect("empty JSON decodes");
        assert_eq!(state, ThermalState::default());
        let legacy: ThermalState = serde_json::from_value(serde_json::json!({
            "salon": { "windows_ingested": 7 },
            "chambre": { "windows_ingested": 3 },
            "preheat": { "trigger_room": "chambre" }
        }))
        .expect("legacy JSON decodes");
        assert_eq!(legacy.salon.windows_ingested, 7);
        assert_eq!(legacy.chambre.windows_ingested, 3);
        assert_eq!(legacy.no_effect, NoEffectState::default());
        // Roundtrip keeps the no-effect watch state.
        let mut state = ThermalState::default();
        state.no_effect.salon.since_ms = Some(42);
        state.no_effect.salon.start_temp_c = Some(16.5);
        state.no_effect.salon.q_start = 0.25;
        state.no_effect.salon.outdoor_sum = 12.5;
        state.no_effect.salon.outdoor_weight = 2.0;
        state.no_effect.salon.last_ts_ms = Some(43);
        state.no_effect.salon.alerted = true;
        state.no_effect.salon.last_alert_ms = Some(44);
        let json = serde_json::to_string(&state).unwrap();
        let decoded: ThermalState = serde_json::from_str(&json).unwrap();
        assert_eq!(decoded, state);
    }

    #[test]
    fn reset_room_resets_only_the_targeted_room() {
        let mut state = ThermalState {
            salon: learned_learner(),
            chambre: learned_learner(),
            ..ThermalState::default()
        };
        state.preheat.salon.results.push(PreheatResult {
            return_at_ms: 1,
            started_at_ms: 0,
            target_c: 19.0,
            reached_at_ms: Some(2),
            offset_min: Some(0.5),
            trigger_room: TriggerRoom::Salon,
        });
        state.preheat.chambre.results.push(PreheatResult {
            return_at_ms: 1,
            started_at_ms: 0,
            target_c: 17.0,
            reached_at_ms: None,
            offset_min: None,
            trigger_room: TriggerRoom::Chambre,
        });
        state.preheat.trigger_room = TriggerRoom::Chambre;
        state.no_effect.salon.since_ms = Some(1);
        state.no_effect.chambre.since_ms = Some(2);

        state.reset_room(ThermalRoom::Salon);
        assert_eq!(state.salon, RoomThermalLearner::default());
        assert_eq!(state.no_effect.salon, RoomNoEffectState::default());
        assert_eq!(state.preheat.salon, RoomPreheatTracker::default());
        // Everything chambre-side and the shared trigger are untouched.
        assert!(state.chambre.learned());
        assert_eq!(state.no_effect.chambre.since_ms, Some(2));
        assert_eq!(state.preheat.chambre.results.len(), 1);
        assert_eq!(state.preheat.trigger_room, TriggerRoom::Chambre);

        state.reset_room(ThermalRoom::Chambre);
        assert_eq!(state.chambre, RoomThermalLearner::default());
        assert_eq!(state.no_effect.chambre, RoomNoEffectState::default());
        assert_eq!(state.preheat.chambre, RoomPreheatTracker::default());
        assert_eq!(state.preheat.trigger_room, TriggerRoom::Chambre);
    }

    #[test]
    fn room_model_sensor_emits_no_effect_attributes_at_the_boundaries() {
        let summary = full_summary();
        // Not watching: active = false, no minutes.
        let sensor = room_model_sensor(
            RoomId::Salon,
            &summary,
            &RoomNoEffectState::default(),
            Some(16.0),
            Some(5.0),
            START_MS,
        );
        assert_eq!(
            sensor
                .attributes
                .get("no_effect_active")
                .and_then(|v| v.as_bool()),
            Some(false)
        );
        assert!(!sensor.attributes.contains_key("no_effect_minutes"));
        // Watching, exactly at the start: 0 minutes emitted.
        let watch = RoomNoEffectState {
            since_ms: Some(START_MS),
            ..RoomNoEffectState::default()
        };
        let sensor = room_model_sensor(
            RoomId::Salon,
            &summary,
            &watch,
            Some(16.0),
            Some(5.0),
            START_MS,
        );
        assert_eq!(
            sensor
                .attributes
                .get("no_effect_active")
                .and_then(|v| v.as_bool()),
            Some(true)
        );
        assert_eq!(
            sensor
                .attributes
                .get("no_effect_minutes")
                .and_then(|v| v.as_i64()),
            Some(0)
        );
        // 90 minutes in.
        let sensor = room_model_sensor(
            RoomId::Salon,
            &summary,
            &watch,
            Some(16.0),
            Some(5.0),
            START_MS + 90 * 60_000,
        );
        assert_eq!(
            sensor
                .attributes
                .get("no_effect_minutes")
                .and_then(|v| v.as_i64()),
            Some(90)
        );
        // Backward clock (now < since): active but minutes omitted.
        let sensor = room_model_sensor(
            RoomId::Salon,
            &summary,
            &watch,
            Some(16.0),
            Some(5.0),
            START_MS - 60_000,
        );
        assert_eq!(
            sensor
                .attributes
                .get("no_effect_active")
                .and_then(|v| v.as_bool()),
            Some(true)
        );
        assert!(!sensor.attributes.contains_key("no_effect_minutes"));
    }

    #[test]
    fn evaluate_emits_the_no_effect_alert_and_sensor_attributes() {
        let mut state = EngineState {
            thermal: ThermalState {
                salon: learned_learner(),
                ..ThermalState::default()
            },
            ..EngineState::default()
        };
        let mut snap = base_snapshot();
        snap.salon_temperature = valid(16.0);
        snap.outside_temperature = valid(5.0);
        let config = DomainConfig::default();
        assert_eq!(config.no_effect_hours, 2);
        let heating = heating_decision();
        let aeration = AerationDecision::default();
        let t0 = START_MS;
        let mut last = None;
        for k in 0..=12 {
            let now_ms = t0 + k * 10 * 60_000;
            let context = build_context(&snap, &state, now_ms, &config);
            last = Some(evaluate(
                &snap, &mut state, now_ms, &config, &heating, &aeration, &context,
            ));
        }
        let decision = last.expect("at least one tick ran");
        assert!(decision.commands.is_empty(), "thermal never commands");
        let alert = decision
            .alerts
            .iter()
            .find(|alert| alert.key == "thermal_no_effect_salon")
            .expect("the salon no-effect alert fires at 2 h");
        assert_eq!(alert.severity, Severity::Warning);
        // The chambre (18 °C, target 17 °C) is above its target: silent.
        assert!(!decision
            .alerts
            .iter()
            .any(|alert| alert.key == "thermal_no_effect_chambre"));
        let salon_sensor = decision
            .sensors
            .iter()
            .find(|sensor| sensor.entity_id == "sensor.hestia_salon_thermal_model")
            .expect("salon model sensor");
        assert_eq!(
            salon_sensor
                .attributes
                .get("no_effect_active")
                .and_then(|v| v.as_bool()),
            Some(true)
        );
        assert_eq!(
            salon_sensor
                .attributes
                .get("no_effect_minutes")
                .and_then(|v| v.as_i64()),
            Some(120)
        );
        assert!(salon_sensor.attributes.contains_key("outdoor_spread_c"));
        assert!(salon_sensor.attributes.contains_key("sun_seen"));
        assert!(salon_sensor.attributes.contains_key("curve_min_spread_c"));
        assert!(salon_sensor.attributes.contains_key("sun_min"));
    }
}
