//! Offline `report-thermal` CLI: inspect the persisted thermal models, or
//! replay SQLite history through the online learner with a merged-burner
//! proxy for the salon heating signal.
//!
//! Both modes open the database read-only and never contact HA or MQTT.

use anyhow::{anyhow, Context, Result};

use crate::clock::{Clock, SystemClock};
use crate::config::Config;
use crate::domain::model::EngineState;
use crate::domain::thermal::{
    RoomNoEffectState, RoomObservation, RoomThermalLearner, ThermalRoom, CURVE_MIN_SPREAD_C,
    MAX_SIM_MINUTES, SUN_MIN,
};
use crate::domain::types::{IntervalKind, TempSample};
use crate::store::queries::{subtract_many, MsInterval};
use crate::store::StoreActor;

use super::{InstanceLock, ENGINE_STATE_KEY};

/// Burner intervals separated by at most this gap are merged into one
/// heating episode for the replay proxy (empirical p90 of the burner
/// off-time in `hestia-shadow.db` is 6 min).
const MERGE_GAP_MS: i64 = 8 * 60_000;
/// Post-stop overshoot observation window.
const OVERSHOOT_WINDOW_MS: i64 = 60 * 60_000;

/// Print the persisted thermal state, or replay history when `replay`.
pub async fn report_thermal(config: Config, replay: bool) -> Result<()> {
    let store = StoreActor::open_read_only(&config.sqlite_path).context("open store read-only")?;
    if replay {
        replay_report(&store).await?;
    } else {
        state_report(&store).await?;
    }
    store.shutdown().await.context("store shutdown")?;
    Ok(())
}

/// Default mode: print both room models and both preheat trackers from the
/// persisted `engine_state`.
async fn state_report(store: &StoreActor) -> Result<()> {
    let json = store
        .kv_get(ENGINE_STATE_KEY)
        .await
        .context("load engine_state")?;
    let Some(json) = json else {
        println!("no engine_state persisted yet; run the daemon first");
        return Ok(());
    };
    let state: EngineState = serde_json::from_str(&json).context("decode engine_state JSON")?;
    for (room, learner, no_effect) in [
        (
            "salon",
            &state.thermal.salon,
            &state.thermal.no_effect.salon,
        ),
        (
            "chambre",
            &state.thermal.chambre,
            &state.thermal.no_effect.chambre,
        ),
    ] {
        print_room_model(room, learner, no_effect);
    }
    for (room, tracker) in [
        ("salon", &state.thermal.preheat.salon),
        ("chambre", &state.thermal.preheat.chambre),
    ] {
        println!("\npreheat tracker {room}:");
        println!(
            "  status={} late={} results={}",
            tracker.status(0),
            tracker.late,
            tracker.results.len()
        );
        if let Some(active) = &tracker.active {
            println!(
                "  active: return_at_ms={} started_at_ms={} target_c={:.1} trigger={} reached_at_ms={:?}",
                active.return_at_ms,
                active.started_at_ms,
                active.target_c,
                active.trigger_room.as_str(),
                active.reached_at_ms
            );
        }
        for result in tracker.results.iter().rev().take(10) {
            println!(
                "  result: return_at_ms={} target_c={:.1} offset_min={} trigger={}",
                result.return_at_ms,
                result.target_c,
                result
                    .offset_min
                    .map(|offset| format!("{offset:.1}"))
                    .unwrap_or_else(|| "missed".to_owned()),
                result.trigger_room.as_str()
            );
        }
    }
    println!(
        "\ntrigger_room={}",
        state.thermal.preheat.trigger_room.as_str()
    );
    Ok(())
}

fn print_room_model(room: &str, learner: &RoomThermalLearner, no_effect: &RoomNoEffectState) {
    let summary = learner.summary();
    println!("thermal model {room}:");
    println!(
        "  learned={} heat_windows={:.2} idle_windows={:.2} windows_ingested={}",
        summary.learned, summary.heat_windows, summary.idle_windows, summary.windows_ingested
    );
    match summary.model {
        Some(model) => {
            println!(
                "  h={:.4} k={:.4} c={:.4} s={:.4} tau_min={:.1} tau_off_min={:.1} q_now={:.3}",
                model.h, model.k, model.c, model.s, model.tau_min, model.tau_off_min, model.q_now
            );
        }
        None => println!("  no selected candidate yet"),
    }
    println!(
        "  mae_c_h={} select_mae_c_h={} outdoor_mean_c={}",
        summary
            .mae_c_h
            .map(|value| format!("{value:.4}"))
            .unwrap_or_else(|| "n/a".to_owned()),
        summary
            .select_mae_c_h
            .map(|value| format!("{value:.4}"))
            .unwrap_or_else(|| "n/a".to_owned()),
        summary
            .outdoor_mean_c
            .map(|value| format!("{value:.2}"))
            .unwrap_or_else(|| "n/a".to_owned()),
    );
    println!(
        "  outdoor_spread_c={:.2} outdoor_spread_q2_c={} (min {:.2}) sun_seen={:.2} (min {:.2}) no_effect={}",
        summary.outdoor_spread_c,
        summary
            .outdoor_spread_q2_c
            .map(|value| format!("{value:.2}"))
            .unwrap_or_else(|| "n/a".to_owned()),
        CURVE_MIN_SPREAD_C,
        summary.sun_seen,
        SUN_MIN,
        if no_effect.since_ms.is_some() {
            "active"
        } else {
            "idle"
        },
    );
    if let Some(since_ms) = no_effect.since_ms {
        println!(
            "  no_effect detail: since_ms={since_ms} start_temp_c={} q_start={:.3} outdoor_weight_h={:.2} alerted={} last_alert_ms={:?}",
            no_effect
                .start_temp_c
                .map(|value| format!("{value:.2}"))
                .unwrap_or_else(|| "n/a".to_owned()),
            no_effect.q_start,
            no_effect.outdoor_weight,
            no_effect.alerted,
            no_effect.last_alert_ms,
        );
    }
}

/// Which room(s) the `reset-thermal` CLI targets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalResetTarget {
    Salon,
    Chambre,
    All,
}

impl ThermalResetTarget {
    fn label(self) -> &'static str {
        match self {
            Self::Salon => "salon",
            Self::Chambre => "chambre",
            Self::All => "all",
        }
    }
}

/// One-shot `reset-thermal`: reset the persisted thermal state (learner,
/// no-effect watch, preheat tracker) of the targeted room(s), leaving every
/// other `EngineState` field untouched. Acquires the instance lock first,
/// so it fails fast while the daemon is running — stop
/// `hestiad-user.service` before running it.
pub async fn reset_thermal(config: Config, target: ThermalResetTarget) -> Result<()> {
    // Hold the guard through store shutdown; contention fails before any I/O.
    let _instance_lock = InstanceLock::acquire(&config.sqlite_path)
        .context("acquire reset-thermal instance lock")?;
    let store = StoreActor::open(&config.sqlite_path).context("open reset-thermal store")?;
    let json = store
        .kv_get(ENGINE_STATE_KEY)
        .await
        .context("load engine_state")?;
    let Some(json) = json else {
        println!("reset-thermal: no engine_state persisted yet; nothing to reset");
        store.shutdown().await.context("store shutdown")?;
        return Ok(());
    };
    let mut state: EngineState = serde_json::from_str(&json).context("decode engine_state JSON")?;
    match target {
        ThermalResetTarget::Salon => state.thermal.reset_room(ThermalRoom::Salon),
        ThermalResetTarget::Chambre => state.thermal.reset_room(ThermalRoom::Chambre),
        ThermalResetTarget::All => {
            state.thermal.reset_room(ThermalRoom::Salon);
            state.thermal.reset_room(ThermalRoom::Chambre);
        }
    }
    state
        .validate_finite()
        .map_err(|error| anyhow!("invalid engine_state after reset: {error}"))?;
    let json = serde_json::to_string(&state).context("encode engine_state")?;
    let now_ms = SystemClock.now_ms();
    store
        .kv_set(ENGINE_STATE_KEY, &json, now_ms)
        .await
        .context("persist engine_state")?;
    store.shutdown().await.context("store shutdown")?;
    println!(
        "reset-thermal: {} thermal state reset (learner, no_effect watch, preheat tracker)",
        target.label()
    );
    Ok(())
}

/// Replay mode: rebuild a salon `heating_active` proxy by merging burner
/// intervals separated by `<= 8 min` (minus DHW charging), drive a fresh
/// online learner over the recorded samples, and print the resulting model,
/// duty cycle, observed post-stop overshoot and a simulated preheat table.
///
/// This is an **offline proxy approximation**: the merged-burner signal is
/// not the real `heating_active` mode signal, and no solar gain is modeled.
async fn replay_report(store: &StoreActor) -> Result<()> {
    println!("offline replay (proxy approximation: merged burner intervals, no solar model)");
    println!("merge_gap_min={}", MERGE_GAP_MS / 60_000);

    let mut salon_samples = load_samples(store, "salon").await?;
    let outside_samples = load_samples(store, "outside").await?;
    salon_samples.sort_by_key(|sample| sample.ts_ms);
    let Some(&first_ts) = salon_samples.first().map(|sample| &sample.ts_ms) else {
        println!("no salon samples recorded; nothing to replay");
        return Ok(());
    };
    let last_ts = salon_samples
        .last()
        .map(|sample| sample.ts_ms)
        .unwrap_or(first_ts);
    let intervals = store
        .intervals_between(None, 0, i64::MAX)
        .await
        .context("load binary_intervals")?;
    // Open intervals are clamped to the last recorded sample: the proxy
    // cannot know what happened after the data ends.
    let burner: Vec<MsInterval> = intervals
        .iter()
        .filter(|interval| interval.kind == IntervalKind::Burner)
        .map(|interval| {
            MsInterval::new(
                interval.started_at_ms,
                interval.ended_at_ms.unwrap_or(last_ts),
            )
        })
        .collect();
    let dhw: Vec<MsInterval> = intervals
        .iter()
        .filter(|interval| interval.kind == IntervalKind::DhwCharging)
        .map(|interval| {
            MsInterval::new(
                interval.started_at_ms,
                interval.ended_at_ms.unwrap_or(last_ts),
            )
        })
        .collect();

    let episodes = merge_intervals(burner, MERGE_GAP_MS);
    // Clamp episodes to the salon sample span: the burner history can be
    // longer than the temperature history, and durations outside the span
    // would inflate the duty ratio past 100 %.
    let heat_episodes: Vec<MsInterval> = episodes
        .iter()
        .flat_map(|episode| subtract_many(*episode, &dhw))
        .map(|interval| {
            MsInterval::new(
                interval.start_ms.max(first_ts),
                interval.end_ms.min(last_ts),
            )
        })
        .filter(|interval| !interval.is_empty())
        .collect();
    println!("merged_episodes={}", heat_episodes.len());

    let span_ms = (last_ts - first_ts).max(1);
    let heat_ms: i64 = heat_episodes
        .iter()
        .map(|interval| interval.duration_ms())
        .sum();
    println!(
        "avg_duty_pct={:.2}",
        100.0 * heat_ms as f64 / span_ms as f64
    );

    // Drive a fresh online learner over the recorded salon samples.
    let mut learner = RoomThermalLearner::default();
    let mut outside_cursor = 0usize;
    let mut current_outside: Option<f64> = None;
    for sample in &salon_samples {
        while outside_cursor < outside_samples.len()
            && outside_samples[outside_cursor].ts_ms <= sample.ts_ms
        {
            current_outside = Some(outside_samples[outside_cursor].temp_c);
            outside_cursor += 1;
        }
        let u = if inside_any(&heat_episodes, sample.ts_ms) {
            1.0
        } else {
            0.0
        };
        learner.observe(
            sample.ts_ms,
            RoomObservation {
                temp_c: Some(sample.temp_c),
                outdoor_c: current_outside,
                sun: 0.0,
                u: Some(u),
                disturbed: false,
            },
        );
    }
    print_room_model("salon(replay)", &learner, &RoomNoEffectState::default());
    match learner.model() {
        Some(model) => println!(
            "winning tau_min={:.1} tau_off_min={:.1}",
            model.tau_min, model.tau_off_min
        ),
        None => println!("winning tau: none (not enough clean windows)"),
    }

    // Observed post-stop overshoot across merged episodes.
    let mut overshoots: Vec<f64> = Vec::new();
    for episode in &heat_episodes {
        let end_ms = episode.end_ms;
        let temp_at_end = latest_temp_at_or_before(&salon_samples, end_ms);
        let Some(temp_at_end) = temp_at_end else {
            continue;
        };
        let peak = salon_samples
            .iter()
            .filter(|sample| sample.ts_ms > end_ms && sample.ts_ms <= end_ms + OVERSHOOT_WINDOW_MS)
            .map(|sample| sample.temp_c)
            .fold(temp_at_end, f64::max);
        overshoots.push(peak - temp_at_end);
    }
    if overshoots.is_empty() {
        println!("post-stop overshoot: no closed episodes with samples");
    } else {
        overshoots.sort_by(f64::total_cmp);
        let median = overshoots[overshoots.len() / 2];
        let max = overshoots[overshoots.len() - 1];
        println!(
            "post-stop overshoot: median={median:.2} max={max:.2} count={}",
            overshoots.len()
        );
    }

    // Simulated 16 -> 19 °C preheat table at reference outdoor temperatures.
    println!("\nsimulated preheat 16 -> 19 °C (u=1, no sun):");
    println!("T_ext_C\tminutes");
    if let Some(model) = learner.model() {
        for outdoor in [-5.0, 0.0, 5.0, 10.0] {
            let outdoor_fn = move |_ts: i64| outdoor;
            let sun_fn = |_ts: i64| 0.0;
            let minutes = model.predict_minutes(
                16.0,
                19.0,
                &outdoor_fn,
                &sun_fn,
                0,
                f64::from(MAX_SIM_MINUTES),
            );
            match minutes {
                Some(minutes) => println!("{outdoor:.0}\t{minutes:.1}"),
                None => println!("{outdoor:.0}\tunreachable within {} min", MAX_SIM_MINUTES),
            }
        }
    } else {
        println!("n/a\tno learned model");
    }
    Ok(())
}

async fn load_samples(store: &StoreActor, key: &str) -> Result<Vec<TempSample>> {
    let mut samples = store
        .temp_between(key, 0, i64::MAX)
        .await
        .with_context(|| format!("load temp_samples for {key}"))?;
    samples.sort_by_key(|sample| sample.ts_ms);
    Ok(samples)
}

/// Merge sorted intervals separated by at most `gap_ms` into episodes.
fn merge_intervals(mut intervals: Vec<MsInterval>, gap_ms: i64) -> Vec<MsInterval> {
    intervals.sort_by_key(|interval| interval.start_ms);
    let mut merged: Vec<MsInterval> = Vec::new();
    for interval in intervals {
        match merged.last_mut() {
            Some(last) if interval.start_ms <= last.end_ms + gap_ms => {
                last.end_ms = last.end_ms.max(interval.end_ms);
            }
            _ => merged.push(interval),
        }
    }
    merged
}

fn inside_any(intervals: &[MsInterval], ts_ms: i64) -> bool {
    intervals
        .iter()
        .any(|interval| interval.start_ms <= ts_ms && ts_ms < interval.end_ms)
}

fn latest_temp_at_or_before(samples: &[TempSample], ts_ms: i64) -> Option<f64> {
    samples
        .iter()
        .rev()
        .find(|sample| sample.ts_ms <= ts_ms)
        .map(|sample| sample.temp_c)
}
