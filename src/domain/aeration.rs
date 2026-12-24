//! Aeration (open-window) detection domain.
//!
//! Replaces the legacy HA `trend` binary sensors and the two
//! `detection_aeration_*` automations with a deterministic, restart-persistent
//! evaluation.
//!
//! # Invariants
//!
//! * **Anchored 360 s window.** The gradient window is anchored at the *last*
//!   sample at or before `now - 360 s`, plus every later sample. Anchoring on the
//!   most recent pre-window sample keeps the window tight (~6-7 min at the 60 s
//!   runtime tick): a room that was stable for 30 min and then suddenly opened is
//!   still detected, because the regression is not diluted over the whole stable
//!   period. Anchoring on the *oldest* pre-window sample instead would dilute the
//!   slope and miss the opening.
//! * **No anchor, no gradient.** Until a sample at or before `now - 360 s` exists
//!   (cold boot, first ticks), no gradient is computed and nothing can be
//!   detected: a boot with a single sample can never false-positive (the legacy
//!   `trend` sensor published `gradient: 0.0` while `on` after a restart).
//! * **Stale anchor = no anchor.** An anchor older than `WINDOW_MS + 15 min`
//!   (`ANCHOR_MAX_AGE_MS`) relative to `now` is treated as absent: after a long
//!   data outage, a pre-outage sample must not be integrated into a gradient
//!   against fresh post-outage samples (diluted slope, false positive risk).
//! * **n >= 3.** Fewer than three samples in the anchored window means no
//!   detection, mirroring the legacy `sample_count >= 3` guard.
//! * **Identical guards for detection and active pause (D5 fix).** Both use
//!   [`guards_hold`]: `[08:00, 21:00)` Europe/Paris plus the room schedule
//!   condition (chambre: bedroom schedule OFF; salon: salon schedule ON). The
//!   legacy `aeration_salon_active` template checked only the timer; here the
//!   pause itself is guard-gated, so a pause can never stay active at night or
//!   against the schedule. An invalid schedule reading fails the guard (safe
//!   direction).
//! * **900 s pause persisted in `EngineState`.** Detection (re)arms
//!   `aeration_*_until_ms = now + 900 s`; the pause survives restarts because the
//!   state is persisted. While the chute persists, each evaluation re-arms the
//!   pause; the alert fires only on the inactive-to-active edge.
//! * **Missing data is never a temperature.** Only `Valid` readings are recorded
//!   as samples; invalid readings record nothing and cannot create a gradient.

use super::model::{EngineState, WorldSnapshot};
use super::types::{Alert, Command, RoomId, SensorValue, Severity, TempSample};
use chrono::Timelike;

/// Trend window length: legacy `sample_duration: 360` (seconds).
const WINDOW_MS: i64 = 360_000;
/// Maximum age of the anchor sample relative to `now`: `WINDOW_MS + 15 min`.
/// An anchor older than this is treated as ABSENT (no window, no gradient,
/// `sample_count = 0`) — a stale pre-outage sample must not be integrated
/// into a gradient against fresh post-outage samples.
const ANCHOR_MAX_AGE_MS: i64 = WINDOW_MS + 15 * 60_000;
/// Minimum samples in the anchored window (legacy `sample_count >= 3` guard).
const MIN_SAMPLES: usize = 3;
/// Aeration pause duration: legacy `timer.aeration_*` duration `00:15:00`.
const PAUSE_MS: i64 = 900_000;
/// Chambre chute threshold, °C/s (legacy `min_gradient: -0.0050`, ≈ -1.8 °C / 6 min).
const CHAMBRE_MIN_GRADIENT: f64 = -0.0050;
/// Salon chute threshold, °C/s (legacy `min_gradient: -0.0017`).
const SALON_MIN_GRADIENT: f64 = -0.0017;
/// Guard window `[08:00, 21:00)` Europe/Paris (hour-granular, as legacy).
const DAY_START_HOUR: u32 = 8;
const DAY_END_HOUR: u32 = 21;
/// Sample history retention per sensor key. Each retention keeps every sample
/// inside the window plus the single anchor sample at or before the cutoff
/// (the latest one), so step integrations and the anchored 360 s gradient
/// stay exact across the cutoff while the persisted cache stays bounded:
///
/// * `outside`: 26 h — covers the gas 24 h weighted average with margin.
/// * `chambre` / `salon`: 2 h — covers the 360 s trend window with margin.
const OUTSIDE_RETENTION_MS: i64 = 26 * 3_600_000;
const ROOM_RETENTION_MS: i64 = 2 * 3_600_000;

/// `TempSample.sensor_key` for the bedroom wall sensor (legacy `sensor.thermo_1_temperature`).
const KEY_BEDROOM: &str = "chambre";
/// `TempSample.sensor_key` for the salon wall sensor (legacy `sensor.thermo_2_temperature`).
const KEY_SALON: &str = "salon";
/// `TempSample.sensor_key` for the outside probe (recorded for other domains).
const KEY_OUTSIDE: &str = "outside";

/// Outcome of one aeration evaluation.
#[derive(Debug, Default)]
pub struct AerationDecision {
    pub chambre_active: bool,
    pub salon_active: bool,
    pub commands: Vec<Command>,
    pub alerts: Vec<Alert>,
    pub sensors: Vec<SensorValue>,
}

/// Result of the trend analysis for one room.
struct RoomEvaluation {
    /// Guarded chute detection holds right now (drives the published binary sensor).
    detected: bool,
    /// Guard-gated pause is running (consumed by the heating and TRV domains).
    active: bool,
    /// Regression gradient of the anchored window, °C/s, when computable.
    gradient: Option<f64>,
    /// Number of samples in the anchored window (0 when no anchor exists).
    sample_count: usize,
    /// Persisted pause deadline after this evaluation.
    pause_until_ms: Option<i64>,
    /// True only on the inactive-to-active edge (alert anti-spam).
    new_pause: bool,
}

/// Anchored trend window for one sensor key.
struct TrendWindow {
    gradient: Option<f64>,
    sample_count: usize,
}

/// Evaluates aeration detection for both rooms.
///
/// Pure and deterministic: only `snapshot`, `state` and `now_ms` are read. The
/// runtime calls this every 60 s; each call records one sample per
/// valid room/outside reading, which fills the 360 s window after ~7 ticks.
pub fn evaluate(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
) -> AerationDecision {
    record_samples(snapshot, state, now_ms);
    prune_samples(state, now_ms);

    let chambre = evaluate_room(snapshot, state, now_ms, RoomId::Chambre);
    let salon = evaluate_room(snapshot, state, now_ms, RoomId::Salon);

    let mut alerts = Vec::new();
    for (room, evaluation) in [(RoomId::Chambre, &chambre), (RoomId::Salon, &salon)] {
        if evaluation.new_pause {
            if let Some(gradient) = evaluation.gradient {
                alerts.push(detection_alert(room, gradient));
            }
        }
    }

    AerationDecision {
        chambre_active: chambre.active,
        salon_active: salon.active,
        // The 900 s pause is persisted in `EngineState` (`aeration_*_until_ms`);
        // no HA-side actuator command is required from this domain.
        commands: Vec::new(),
        alerts,
        sensors: vec![
            room_sensor(RoomId::Chambre, &chambre),
            room_sensor(RoomId::Salon, &salon),
        ],
    }
}

/// Records one sample per valid room/outside reading at `now_ms`.
///
/// Invalid readings record nothing: missing data is never coerced to a
/// temperature, so it can never create or steepen a gradient.
fn record_samples(snapshot: &WorldSnapshot, state: &mut EngineState, now_ms: i64) {
    let readings = [
        (KEY_BEDROOM, &snapshot.bedroom_temperature),
        (KEY_SALON, &snapshot.salon_temperature),
        (KEY_OUTSIDE, &snapshot.outside_temperature),
    ];
    for (key, reading) in readings {
        if let Some(temp_c) = reading.finite() {
            state.record_temp_sample(TempSample::new(key, now_ms, temp_c));
        }
    }
}

/// Bounds the in-memory sample history, preserving one anchor per key.
///
/// Retention is per sensor key (26 h outside, 2 h rooms — orders of
/// magnitude above the 360 s trend window, so pruning can never hide a
/// detection). The anchor — the latest sample at or before the cutoff — is
/// always kept: it is what the anchored trend window and the gas 24 h step
/// average integrate from, and it matches the startup hydration query
/// `temp_samples_since_with_anchor` exactly.
fn prune_samples(state: &mut EngineState, now_ms: i64) {
    for (key, retention_ms) in [
        (KEY_OUTSIDE, OUTSIDE_RETENTION_MS),
        (KEY_BEDROOM, ROOM_RETENTION_MS),
        (KEY_SALON, ROOM_RETENTION_MS),
    ] {
        let cutoff = now_ms - retention_ms;
        let pairs: Vec<(i64, f64)> = state
            .temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == key)
            .map(|sample| (sample.ts_ms, sample.temp_c))
            .collect();
        let anchor = crate::store::queries::anchor_ts_ms(&pairs, cutoff);
        state.temp_samples.retain(|sample| {
            sample.sensor_key != key || sample.ts_ms >= cutoff || Some(sample.ts_ms) == anchor
        });
    }
}

/// Evaluates one room: trend window, guards, detection, pause arming.
fn evaluate_room(
    snapshot: &WorldSnapshot,
    state: &mut EngineState,
    now_ms: i64,
    room: RoomId,
) -> RoomEvaluation {
    let guards = guards_hold(snapshot, now_ms, room);
    let window = trend_window(state, sample_key(room), now_ms);
    let detected = guards
        && window.sample_count >= MIN_SAMPLES
        && matches!(window.gradient, Some(gradient) if gradient < min_gradient(room));

    let pause_running = matches!(pause_until(state, room), Some(until) if until > now_ms);

    if detected {
        // Re-arm while the chute persists; persisted so restarts keep the pause.
        set_pause_until(state, room, Some(now_ms + PAUSE_MS));
        state.aeration_last_detection_ms = Some(now_ms);
    }

    let until = pause_until(state, room);
    // D5 fix: the active pause enforces exactly the same guards as detection.
    let active = guards && matches!(until, Some(deadline) if deadline > now_ms);

    RoomEvaluation {
        detected,
        active,
        gradient: window.gradient,
        sample_count: window.sample_count,
        pause_until_ms: until,
        new_pause: detected && !pause_running,
    }
}

/// Detection guards, shared by detection and the active pause (D5 fix):
/// `[08:00, 21:00)` Europe/Paris AND the room schedule condition. An invalid
/// schedule reading fails the guard (safe direction: no aeration action on
/// unknown data).
fn guards_hold(snapshot: &WorldSnapshot, now_ms: i64, room: RoomId) -> bool {
    in_day_window(now_ms) && schedule_guard(snapshot, room)
}

/// Room schedule condition: chambre requires the bedroom schedule OFF (no
/// aeration cutoff during the sleep schedule), salon requires the salon
/// schedule ON (legacy automation conditions).
fn schedule_guard(snapshot: &WorldSnapshot, room: RoomId) -> bool {
    match room {
        RoomId::Chambre => matches!(snapshot.schedule_bedroom.valid(), Some(false)),
        RoomId::Salon => matches!(snapshot.schedule_salon.valid(), Some(true)),
    }
}

/// `[08:00, 21:00)` Europe/Paris, hour-granular like the legacy
/// `now().hour >= 8 and now().hour < 21`. Unconvertible timestamps fail closed.
fn in_day_window(now_ms: i64) -> bool {
    match crate::clock::paris_datetime(now_ms) {
        Ok(dt) => dt.hour() >= DAY_START_HOUR && dt.hour() < DAY_END_HOUR,
        Err(_) => false,
    }
}

/// Builds the anchored 360 s trend window for one sensor key.
///
/// The window is the *last* sample at or before `now - 360 s` (the anchor) plus
/// every later sample up to `now`. Without an anchor there is no window and no
/// gradient (boot safety). Samples after `now` are ignored defensively.
/// An anchor older than [`ANCHOR_MAX_AGE_MS`] relative to `now` is treated as
/// absent (same "no anchor, no gradient" rule): a sample from before a long
/// data outage must not be integrated into a gradient against fresh samples.
fn trend_window(state: &EngineState, key: &str, now_ms: i64) -> TrendWindow {
    let mut samples: Vec<&TempSample> = state
        .temp_samples
        .iter()
        .filter(|sample| sample.sensor_key == key && sample.ts_ms <= now_ms)
        .collect();
    samples.sort_by_key(|sample| sample.ts_ms);

    let anchor = samples
        .iter()
        .rposition(|sample| sample.ts_ms <= now_ms - WINDOW_MS);
    let Some(anchor_idx) = anchor else {
        return TrendWindow {
            gradient: None,
            sample_count: 0,
        };
    };
    if now_ms.saturating_sub(samples[anchor_idx].ts_ms) > ANCHOR_MAX_AGE_MS {
        return TrendWindow {
            gradient: None,
            sample_count: 0,
        };
    }

    let window = &samples[anchor_idx..];
    let gradient = if window.len() >= MIN_SAMPLES {
        regression_gradient(window)
    } else {
        None
    };
    TrendWindow {
        gradient,
        sample_count: window.len(),
    }
}

/// Least-squares linear regression gradient, °C/s, over the window samples.
///
/// Times are taken relative to the first sample (seconds) for numerical
/// stability. Returns `None` for degenerate windows (fewer than two points or
/// zero time variance), which can never produce a detection.
fn regression_gradient(samples: &[&TempSample]) -> Option<f64> {
    if samples.len() < 2 {
        return None;
    }
    let t0 = samples[0].ts_ms as f64;
    let count = samples.len() as f64;
    let mut sum_t = 0.0;
    let mut sum_y = 0.0;
    for sample in samples {
        sum_t += (sample.ts_ms as f64 - t0) / 1000.0;
        sum_y += sample.temp_c;
    }
    let mean_t = sum_t / count;
    let mean_y = sum_y / count;
    let mut numerator = 0.0;
    let mut denominator = 0.0;
    for sample in samples {
        let dt = (sample.ts_ms as f64 - t0) / 1000.0 - mean_t;
        numerator += dt * (sample.temp_c - mean_y);
        denominator += dt * dt;
    }
    if denominator <= 0.0 {
        return None;
    }
    Some(numerator / denominator)
}

/// Publishes the canonical `binary_sensor.chute_temperature_{chambre,salon}`.
///
/// The state is `on` exactly when the guarded chute detection holds now (the
/// same guards as the pause, D5). Attributes carry the raw trend diagnostics
/// (`gradient`, `sample_count`, `min_gradient`) and the pause state
/// (`pause_active`, `pause_until_ms`) so dashboards can distinguish "chute in
/// progress" from "pause still running". Absent or non-finite optional numbers
/// are omitted rather than emitted as JSON `null`.
fn room_sensor(room: RoomId, evaluation: &RoomEvaluation) -> SensorValue {
    let mut sensor = SensorValue::new(
        binary_sensor_entity(room),
        if evaluation.detected { "on" } else { "off" },
    )
    .with_attribute("sample_count", evaluation.sample_count as u64)
    .with_attribute("min_gradient", min_gradient(room))
    .with_attribute("pause_active", evaluation.active);
    if let Some(gradient) = evaluation.gradient.filter(|value| value.is_finite()) {
        sensor = sensor.with_attribute("gradient", gradient);
    }
    if let Some(pause_until_ms) = evaluation.pause_until_ms {
        sensor = sensor.with_attribute("pause_until_ms", pause_until_ms);
    }
    sensor
}

/// Edge alert for a newly armed pause, mirroring the legacy
/// "Aeration detectee" notification without its repeat spam: renewals of an
/// already-running pause do not re-alert.
fn detection_alert(room: RoomId, gradient: f64) -> Alert {
    Alert::new(
        format!("aeration_{}_detected", room.as_str()),
        Severity::Warning,
        format!("Aération détectée ({})", room_label(room)),
        format!(
            "Chute de température de {:.4} °C/s ({}) : chauffage suspendu {} min.",
            gradient,
            room_label(room).to_lowercase(),
            PAUSE_MS / 60_000
        ),
    )
}

/// `TempSample.sensor_key` recorded for the room.
fn sample_key(room: RoomId) -> &'static str {
    match room {
        RoomId::Chambre => KEY_BEDROOM,
        RoomId::Salon => KEY_SALON,
    }
}

/// Chute detection threshold, °C/s, for the room.
fn min_gradient(room: RoomId) -> f64 {
    match room {
        RoomId::Chambre => CHAMBRE_MIN_GRADIENT,
        RoomId::Salon => SALON_MIN_GRADIENT,
    }
}

/// Persisted pause deadline for the room.
fn pause_until(state: &EngineState, room: RoomId) -> Option<i64> {
    match room {
        RoomId::Chambre => state.aeration_chambre_until_ms,
        RoomId::Salon => state.aeration_salon_until_ms,
    }
}

/// Persists the pause deadline for the room.
fn set_pause_until(state: &mut EngineState, room: RoomId, until: Option<i64>) {
    match room {
        RoomId::Chambre => state.aeration_chambre_until_ms = until,
        RoomId::Salon => state.aeration_salon_until_ms = until,
    }
}

/// Human-readable room name for alert texts.
fn room_label(room: RoomId) -> &'static str {
    match room {
        RoomId::Chambre => "Chambre",
        RoomId::Salon => "Salon",
    }
}

/// Canonical binary sensor entity id for the room.
fn binary_sensor_entity(room: RoomId) -> String {
    format!("binary_sensor.chute_temperature_{}", room.as_str())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::types::SensorReading;
    use chrono::TimeZone;
    use chrono_tz::Europe::Paris;

    const DAY: (i32, u32, u32) = (2026, 1, 15);

    /// Paris local timestamp for tests; panics on an invalid local time.
    fn paris_ms(hour: u32, minute: u32, second: u32) -> i64 {
        match Paris
            .with_ymd_and_hms(DAY.0, DAY.1, DAY.2, hour, minute, second)
            .single()
        {
            Some(dt) => dt.timestamp_millis(),
            None => panic!("invalid test timestamp"),
        }
    }

    fn valid<T>(value: T) -> SensorReading<T> {
        SensorReading::Valid(value)
    }

    /// Snapshot with only the aeration-relevant inputs set.
    fn snapshot(
        bedroom_c: f64,
        salon_c: f64,
        schedule_bedroom: bool,
        schedule_salon: bool,
    ) -> WorldSnapshot {
        WorldSnapshot {
            bedroom_temperature: valid(bedroom_c),
            salon_temperature: valid(salon_c),
            outside_temperature: valid(5.0),
            schedule_bedroom: valid(schedule_bedroom),
            schedule_salon: valid(schedule_salon),
            ..WorldSnapshot::default()
        }
    }

    fn sensor<'a>(decision: &'a AerationDecision, entity_id: &str) -> &'a SensorValue {
        match decision.sensors.iter().find(|s| s.entity_id == entity_id) {
            Some(sensor) => sensor,
            None => panic!("missing sensor {entity_id}"),
        }
    }

    fn attr_f64(sensor: &SensorValue, key: &str) -> Option<f64> {
        sensor.attributes.get(key).and_then(|value| value.as_f64())
    }

    fn attr_u64(sensor: &SensorValue, key: &str) -> Option<u64> {
        sensor.attributes.get(key).and_then(|value| value.as_u64())
    }

    fn attr_bool(sensor: &SensorValue, key: &str) -> Option<bool> {
        sensor.attributes.get(key).and_then(|value| value.as_bool())
    }

    /// Seeds `count` samples spaced `step_ms` apart, ending at `last_ts_ms`.
    fn seed_samples(state: &mut EngineState, key: &str, temps: &[(i64, f64)]) {
        for (ts_ms, temp_c) in temps {
            state
                .temp_samples
                .push(TempSample::new(key, *ts_ms, *temp_c));
        }
    }

    #[test]
    fn boot_single_sample_never_false_positives() {
        let now = paris_ms(10, 0, 0);
        let snap = snapshot(19.0, 19.0, false, true);
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now);

        assert!(!decision.chambre_active);
        assert!(!decision.salon_active);
        assert!(decision.alerts.is_empty());
        // All three valid readings were recorded at `now`.
        assert_eq!(state.temp_samples.len(), 3);
        let chambre_sensor = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(chambre_sensor.value, "off");
        assert_eq!(attr_u64(chambre_sensor, "sample_count"), Some(0));
        assert_eq!(attr_f64(chambre_sensor, "gradient"), None);
    }

    #[test]
    fn samples_inside_window_without_anchor_do_not_detect() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // Three steeply dropping samples, all inside the last 360 s: no anchor.
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 180_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);

        let decision = evaluate(&snap, &mut state, now);

        assert!(!decision.chambre_active);
        assert!(decision.alerts.is_empty());
        let chambre_sensor = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(chambre_sensor.value, "off");
        assert_eq!(attr_u64(chambre_sensor, "sample_count"), Some(0));
    }

    #[test]
    fn stable_30_min_then_sudden_opening_is_detected() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // 30 min of stable 19 °C at 60 s spacing, then a sudden drop.
        let mut temps: Vec<(i64, f64)> = Vec::new();
        for index in 0..30 {
            let ts = now - 1_800_000 + index * 60_000;
            let temp = match index {
                0..=27 => 19.0,
                28 => 18.0,
                _ => 17.0,
            };
            temps.push((ts, temp));
        }
        seed_samples(&mut state, KEY_BEDROOM, &temps);
        // Salon stays stable: only the chambre may detect.
        let mut salon_temps: Vec<(i64, f64)> = Vec::new();
        for index in 0..30 {
            salon_temps.push((now - 1_800_000 + index * 60_000, 19.0));
        }
        seed_samples(&mut state, KEY_SALON, &salon_temps);

        let snap = snapshot(16.0, 19.0, false, true);
        let decision = evaluate(&snap, &mut state, now);

        assert!(decision.chambre_active, "sudden opening must not be missed");
        assert!(!decision.salon_active);
        assert_eq!(state.aeration_chambre_until_ms, Some(now + PAUSE_MS));
        assert_eq!(state.aeration_last_detection_ms, Some(now));
        assert_eq!(decision.alerts.len(), 1);
        assert_eq!(decision.alerts[0].key, "aeration_chambre_detected");

        let chambre_sensor = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(chambre_sensor.value, "on");
        assert_eq!(attr_u64(chambre_sensor, "sample_count"), Some(7));
        // Exact regression over the 7 anchored points: -840 / 100800 = -1/120 °C/s.
        let gradient = attr_f64(chambre_sensor, "gradient");
        assert!(matches!(gradient, Some(g) if (g - (-1.0 / 120.0)).abs() < 1e-12));
        assert_eq!(attr_bool(chambre_sensor, "pause_active"), Some(true));

        let salon_sensor = sensor(&decision, "binary_sensor.chute_temperature_salon");
        assert_eq!(salon_sensor.value, "off");
    }

    #[test]
    fn night_window_blocks_detection() {
        let now = paris_ms(22, 0, 0);
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 360_000, 19.0),
                (now - 240_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);

        let decision = evaluate(&snap, &mut state, now);

        assert!(!decision.chambre_active);
        assert!(decision.alerts.is_empty());
        assert_eq!(state.aeration_chambre_until_ms, None);
        assert_eq!(
            sensor(&decision, "binary_sensor.chute_temperature_chambre").value,
            "off"
        );
    }

    #[test]
    fn day_window_boundaries_are_08_00_inclusive_and_21_00_exclusive() {
        assert!(!in_day_window(paris_ms(7, 59, 59)));
        assert!(in_day_window(paris_ms(8, 0, 0)));
        assert!(in_day_window(paris_ms(20, 59, 59)));
        assert!(!in_day_window(paris_ms(21, 0, 0)));
    }

    #[test]
    fn schedule_guards_block_detection() {
        let now = paris_ms(10, 0, 0);
        // Chambre requires schedule_bedroom OFF: with it ON, no detection.
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 360_000, 19.0),
                (now - 240_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, true, true);
        let decision = evaluate(&snap, &mut state, now);
        assert!(!decision.chambre_active);
        assert!(decision.alerts.is_empty());

        // Salon requires schedule_salon ON: with it OFF, no detection.
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_SALON,
            &[
                (now - 360_000, 19.0),
                (now - 240_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let snap = snapshot(19.0, 16.0, false, false);
        let decision = evaluate(&snap, &mut state, now);
        assert!(!decision.salon_active);
        assert!(decision.alerts.is_empty());

        // Invalid schedule readings fail the guard (safe direction).
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 360_000, 19.0),
                (now - 240_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let mut snap = snapshot(16.0, 19.0, false, true);
        snap.schedule_bedroom = SensorReading::Unknown;
        let decision = evaluate(&snap, &mut state, now);
        assert!(!decision.chambre_active);
    }

    #[test]
    fn salon_detection_uses_its_own_threshold() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // Gentle salon drop: -0.6 °C over 360 s = -0.00167 °C/s, above the salon
        // threshold -0.0017? No: -0.00167 > -0.0017, so no detection.
        seed_samples(
            &mut state,
            KEY_SALON,
            &[
                (now - 360_000, 19.0),
                (now - 240_000, 18.8),
                (now - 120_000, 18.6),
                (now - 60_000, 18.5),
            ],
        );
        let snap = snapshot(19.0, 18.4, false, true);
        let decision = evaluate(&snap, &mut state, now);
        assert!(!decision.salon_active);

        // Steeper salon drop: -1.2 °C over 360 s = -0.00333 °C/s < -0.0017.
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_SALON,
            &[
                (now - 360_000, 19.0),
                (now - 240_000, 18.6),
                (now - 120_000, 18.2),
                (now - 60_000, 18.0),
            ],
        );
        let snap = snapshot(19.0, 17.8, false, true);
        let decision = evaluate(&snap, &mut state, now);
        assert!(decision.salon_active);
        assert_eq!(state.aeration_salon_until_ms, Some(now + PAUSE_MS));
        assert_eq!(decision.alerts.len(), 1);
        assert_eq!(decision.alerts[0].key, "aeration_salon_detected");
    }

    #[test]
    fn d5_active_pause_enforces_identical_guards() {
        let detect_at = paris_ms(20, 50, 0);
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (detect_at - 360_000, 19.0),
                (detect_at - 240_000, 19.0),
                (detect_at - 120_000, 18.0),
                (detect_at - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);
        let decision = evaluate(&snap, &mut state, detect_at);
        assert!(decision.chambre_active);
        assert_eq!(state.aeration_chambre_until_ms, Some(detect_at + PAUSE_MS));

        // 21:02: pause deadline (21:05) not yet reached, but the hour guard fails.
        let later = paris_ms(21, 2, 0);
        let snap = snapshot(17.0, 19.0, false, true);
        let decision = evaluate(&snap, &mut state, later);
        assert!(
            !decision.chambre_active,
            "D5: active pause must enforce the hour guard"
        );
        assert_eq!(
            sensor(&decision, "binary_sensor.chute_temperature_chambre").value,
            "off"
        );

        // Schedule flip while the pause deadline is still in the future.
        let detect_at = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (detect_at - 360_000, 19.0),
                (detect_at - 240_000, 19.0),
                (detect_at - 120_000, 18.0),
                (detect_at - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);
        let decision = evaluate(&snap, &mut state, detect_at);
        assert!(decision.chambre_active);

        let later = detect_at + 300_000; // 10:05, deadline 10:15 still running
        let snap = snapshot(17.0, 19.0, true, true); // schedule_bedroom flipped ON
        let decision = evaluate(&snap, &mut state, later);
        assert!(
            !decision.chambre_active,
            "D5: active pause must enforce the schedule guard"
        );

        // Positive control: same instant, schedule still OFF, chute recovered.
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (detect_at - 360_000, 19.0),
                (detect_at - 240_000, 19.0),
                (detect_at - 120_000, 18.0),
                (detect_at - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);
        evaluate(&snap, &mut state, detect_at);
        let snap = snapshot(17.0, 19.0, false, true);
        let decision = evaluate(&snap, &mut state, later);
        assert!(decision.chambre_active, "pause runs while guards hold");
        let chambre_sensor = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(chambre_sensor.value, "off", "chute itself has recovered");
        assert_eq!(attr_bool(chambre_sensor, "pause_active"), Some(true));
    }

    #[test]
    fn pause_renews_while_chute_persists_and_alerts_only_on_edge() {
        let start = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (start - 360_000, 19.0),
                (start - 240_000, 19.0),
                (start - 120_000, 18.0),
                (start - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);
        let first = evaluate(&snap, &mut state, start);
        assert_eq!(first.alerts.len(), 1);
        assert_eq!(state.aeration_chambre_until_ms, Some(start + PAUSE_MS));

        // One minute later the chute is still steep: pause re-arms, no new alert.
        let later = start + 60_000;
        let snap = snapshot(15.0, 19.0, false, true);
        let second = evaluate(&snap, &mut state, later);
        assert!(second.chambre_active);
        assert!(second.alerts.is_empty(), "renewal must not re-alert");
        assert_eq!(state.aeration_chambre_until_ms, Some(later + PAUSE_MS));

        // After the deadline, with a recovered temperature, the pause is over.
        let expired = later + PAUSE_MS + 60_000;
        let snap = snapshot(17.0, 19.0, false, true);
        let third = evaluate(&snap, &mut state, expired);
        assert!(!third.chambre_active);
    }

    #[test]
    fn fewer_than_three_samples_never_detects() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // Anchor plus a single later sample: n = 2 < 3 despite a huge drop.
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[(now - 360_000, 19.0), (now - 60_000, 10.0)],
        );
        let mut snap = snapshot(9.0, 19.0, false, true);
        // Invalid reading at eval time: no third sample is recorded, so the
        // window stays at n = 2 and no gradient can be computed.
        snap.bedroom_temperature = SensorReading::Unknown;

        let decision = evaluate(&snap, &mut state, now);

        assert!(!decision.chambre_active);
        assert!(decision.alerts.is_empty());
        let chambre_sensor = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(attr_u64(chambre_sensor, "sample_count"), Some(2));
        assert_eq!(attr_f64(chambre_sensor, "gradient"), None);
        assert_eq!(chambre_sensor.value, "off");
    }

    #[test]
    fn invalid_readings_record_nothing() {
        let now = paris_ms(10, 0, 0);
        let mut snap = snapshot(19.0, 19.0, false, true);
        snap.bedroom_temperature = SensorReading::Unknown;
        snap.outside_temperature = SensorReading::Unavailable;
        let mut state = EngineState::default();

        let decision = evaluate(&snap, &mut state, now);

        assert!(!decision.chambre_active);
        // Only the salon reading was valid and recordable.
        assert_eq!(state.temp_samples.len(), 1);
        assert_eq!(state.temp_samples[0].sensor_key, KEY_SALON);
    }

    #[test]
    fn non_finite_valid_readings_record_nothing() {
        let now = paris_ms(10, 0, 0);
        let mut snap = snapshot(19.0, 19.0, false, true);
        snap.bedroom_temperature = valid(f64::NAN);
        snap.salon_temperature = valid(f64::INFINITY);
        snap.outside_temperature = valid(f64::NEG_INFINITY);
        let mut state = EngineState::default();

        evaluate(&snap, &mut state, now);

        assert!(
            state.temp_samples.is_empty(),
            "NaN and infinity are invalid measurements, not temperatures"
        );
    }

    #[test]
    fn room_sensor_omits_absent_and_non_finite_optional_numbers() {
        for gradient in [None, Some(f64::NAN), Some(f64::INFINITY)] {
            let evaluation = RoomEvaluation {
                detected: false,
                active: false,
                gradient,
                sample_count: 0,
                pause_until_ms: None,
                new_pause: false,
            };

            let published = room_sensor(RoomId::Chambre, &evaluation);

            assert!(!published.attributes.contains_key("gradient"));
            assert!(!published.attributes.contains_key("pause_until_ms"));
        }
    }

    #[test]
    fn regression_gradient_computes_least_squares_slope_per_second() {
        let samples = [
            TempSample::new(KEY_BEDROOM, 0, 20.0),
            TempSample::new(KEY_BEDROOM, 60_000, 19.0),
            TempSample::new(KEY_BEDROOM, 120_000, 18.0),
        ];
        let refs: Vec<&TempSample> = samples.iter().collect();
        // Perfectly linear: -1 °C per 60 s = -1/60 °C/s.
        let gradient = regression_gradient(&refs);
        assert!(matches!(gradient, Some(g) if (g - (-1.0 / 60.0)).abs() < 1e-12));

        let empty: Vec<&TempSample> = Vec::new();
        assert_eq!(regression_gradient(&empty), None);
        let single = vec![&samples[0]];
        assert_eq!(regression_gradient(&single), None);
    }

    #[test]
    fn old_samples_are_pruned_beyond_retention_but_anchor_is_kept() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // Chambre (2 h retention): the 49 h sample is pruned, the 3 h sample
        // is the anchor (latest at or before the cutoff) and is kept.
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 49 * 3_600_000, 19.0),
                (now - 3 * 3_600_000, 18.0),
                (now - 3_600_000, 17.0),
            ],
        );
        // Outside (26 h retention): the 50 h sample is pruned, the 30 h
        // sample is the anchor (latest at or before the cutoff) and is kept,
        // the 25 h sample is inside the window.
        seed_samples(
            &mut state,
            KEY_OUTSIDE,
            &[
                (now - 50 * 3_600_000, 6.0),
                (now - 30 * 3_600_000, 5.0),
                (now - 25 * 3_600_000, 4.0),
            ],
        );
        let snap = snapshot(19.0, 19.0, false, true);

        evaluate(&snap, &mut state, now);

        let chambre: Vec<i64> = state
            .temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == KEY_BEDROOM)
            .map(|sample| sample.ts_ms)
            .collect();
        assert!(
            !chambre.contains(&(now - 49 * 3_600_000)),
            "49 h sample pruned"
        );
        assert!(
            chambre.contains(&(now - 3 * 3_600_000)),
            "anchor sample at or before the cutoff must be kept"
        );
        assert!(chambre.contains(&(now - 3_600_000)));
        let outside: Vec<i64> = state
            .temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == KEY_OUTSIDE)
            .map(|sample| sample.ts_ms)
            .collect();
        assert!(!outside.contains(&(now - 50 * 3_600_000)));
        assert!(
            outside.contains(&(now - 30 * 3_600_000)),
            "outside anchor sample must be kept"
        );
        assert!(outside.contains(&(now - 25 * 3_600_000)));
    }

    #[test]
    fn prune_keeps_exactly_one_anchor_per_key() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // Several samples before the 2 h cutoff: only the latest is the anchor.
        seed_samples(
            &mut state,
            KEY_SALON,
            &[
                (now - 10 * 3_600_000, 19.0),
                (now - 5 * 3_600_000, 19.0),
                (now - 3 * 3_600_000, 19.0),
                (now - 60_000, 19.0),
            ],
        );
        let snap = snapshot(19.0, 19.0, false, true);

        evaluate(&snap, &mut state, now);

        let salon: Vec<i64> = state
            .temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == KEY_SALON)
            .map(|sample| sample.ts_ms)
            .collect();
        assert_eq!(
            salon,
            vec![now - 3 * 3_600_000, now - 60_000, now],
            "only the latest pre-cutoff sample survives as anchor, plus in-window samples and the freshly recorded one"
        );
    }

    #[test]
    fn anchor_older_than_max_age_is_treated_as_absent() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // Anchor candidate 3 h old (the latest sample at or before
        // now - 360 s), then a steep drop inside the window: the stale anchor
        // must NOT be integrated into a gradient against fresh samples.
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 3 * 3_600_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);

        let decision = evaluate(&snap, &mut state, now);

        assert!(!decision.chambre_active, "stale anchor => no detection");
        assert!(decision.alerts.is_empty());
        let chambre_sensor = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(chambre_sensor.value, "off");
        assert_eq!(attr_u64(chambre_sensor, "sample_count"), Some(0));
        assert_eq!(attr_f64(chambre_sensor, "gradient"), None);
    }

    #[test]
    fn anchor_seven_minutes_old_keeps_the_existing_behaviour() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // Anchor at now - 420 s: 7 min old, well under ANCHOR_MAX_AGE_MS
        // (21 min), so the window and the detection are unchanged.
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 420_000, 19.0),
                (now - 240_000, 18.0),
                (now - 120_000, 17.5),
                (now - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);

        let decision = evaluate(&snap, &mut state, now);

        assert!(decision.chambre_active, "7-min anchor still detects");
        let chambre_sensor = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(chambre_sensor.value, "on");
        assert_eq!(attr_u64(chambre_sensor, "sample_count"), Some(5));
        assert!(attr_f64(chambre_sensor, "gradient").is_some());
    }

    // --- Lot 2 batch 3 triage (pass 2) -------------------------------------

    #[test]
    fn lot2b_anchor_age_boundary_is_exactly_max_age() {
        let now = paris_ms(10, 0, 0);
        let snap = snapshot(16.0, 19.0, false, true);
        // Anchor exactly 21 min old (360 s window + 15 min = 1_260_000 ms,
        // hard-coded so a mutation of ANCHOR_MAX_AGE_MS cannot move the input
        // and the threshold together): still a valid anchor, so the window
        // exists and a gradient is computed.
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 1_260_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let decision = evaluate(&snap, &mut state, now);
        let chambre = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        // Window = anchor + 2 seeded samples + the fresh sample = 4.
        assert_eq!(attr_u64(chambre, "sample_count"), Some(4));
        assert!(attr_f64(chambre, "gradient").is_some());
        // One ms older than the max age: treated as absent.
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 1_260_001, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let decision = evaluate(&snap, &mut state, now);
        let chambre = sensor(&decision, "binary_sensor.chute_temperature_chambre");
        assert_eq!(attr_u64(chambre, "sample_count"), Some(0));
        assert_eq!(attr_f64(chambre, "gradient"), None);
    }

    #[test]
    fn lot2b_room_retention_keeps_samples_up_to_two_hours() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        // 90 and 80 min old: inside the 2 h room retention, both must survive.
        // Under a ~1 h retention the 90 min sample would be pruned: it is not
        // the latest pre-cutoff sample, so it cannot survive as the anchor.
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 90 * 60_000, 19.0),
                (now - 80 * 60_000, 19.0),
                (now - 30 * 60_000, 19.0),
            ],
        );
        let snap = snapshot(19.0, 19.0, false, true);
        evaluate(&snap, &mut state, now);
        let chambre: Vec<i64> = state
            .temp_samples
            .iter()
            .filter(|sample| sample.sensor_key == KEY_BEDROOM)
            .map(|sample| sample.ts_ms)
            .collect();
        assert!(
            chambre.contains(&(now - 90 * 60_000)),
            "90 min sample must be kept: {chambre:?}"
        );
        assert!(chambre.contains(&(now - 80 * 60_000)));
        assert!(chambre.contains(&(now - 30 * 60_000)));
    }

    #[test]
    fn lot2b_regression_gradient_accepts_exactly_two_samples() {
        let samples = [
            TempSample::new(KEY_BEDROOM, 0, 20.0),
            TempSample::new(KEY_BEDROOM, 60_000, 19.0),
        ];
        let refs: Vec<&TempSample> = samples.iter().collect();
        // Two points: slope = -1 °C / 60 s.
        assert_eq!(regression_gradient(&refs), Some(-1.0 / 60.0));
    }

    #[test]
    fn lot2b_regression_gradient_exact_quotient_pin() {
        // t = 0, 0.1, 0.2 s is inexact in f64, so sum(dt) != 0 exactly. The
        // least-squares numerator is invariant to mean_y in exact arithmetic
        // (sum of dt == 0), but the f64 rounding residual makes every
        // mean_y-dependent mutation (sum_y +=/-=/*=, mean_y division,
        // temp_c - mean_y) produce a different bit pattern than the pinned
        // quotient below.
        let samples = [
            TempSample::new(KEY_BEDROOM, 0, 20.0),
            TempSample::new(KEY_BEDROOM, 100, 19.0),
            TempSample::new(KEY_BEDROOM, 200, 18.0),
        ];
        let refs: Vec<&TempSample> = samples.iter().collect();
        assert_eq!(regression_gradient(&refs), Some(-9.999999999999998));
    }

    #[test]
    fn lot2b_detection_alert_carries_room_label_and_pause() {
        let now = paris_ms(10, 0, 0);
        let mut state = EngineState::default();
        seed_samples(
            &mut state,
            KEY_BEDROOM,
            &[
                (now - 360_000, 19.0),
                (now - 240_000, 19.0),
                (now - 120_000, 18.0),
                (now - 60_000, 17.0),
            ],
        );
        let snap = snapshot(16.0, 19.0, false, true);
        let decision = evaluate(&snap, &mut state, now);
        assert_eq!(decision.alerts.len(), 1);
        let alert = &decision.alerts[0];
        assert_eq!(alert.key, "aeration_chambre_detected");
        assert_eq!(alert.severity, Severity::Warning);
        assert!(
            alert.title.contains("Chambre"),
            "title must name the room: {}",
            alert.title
        );
        assert!(
            alert.message.contains("chambre"),
            "message must name the room lowercase: {}",
            alert.message
        );
        assert!(
            alert.message.contains("15 min"),
            "message must state the pause duration: {}",
            alert.message
        );
    }
}
