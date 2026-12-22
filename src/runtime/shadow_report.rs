//! Shadow-mode divergence episode classification and the report-shadow CLI.

use std::collections::BTreeMap;

use anyhow::{Context, Result};

use crate::clock::{Clock, SystemClock};
use crate::config::Config;
use crate::store::sqlite::ShadowDiffEntry;
use crate::store::StoreActor;

pub const SHADOW_TRANSIENT_MS: i64 = 150_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DivergenceClass {
    Transient,
    Persistent,
}

impl DivergenceClass {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Transient => "transient",
            Self::Persistent => "persistent",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShadowEpisode {
    pub subject: String,
    pub class: DivergenceClass,
    pub rust_value: String,
    pub start_ms: i64,
    pub end_ms: i64,
    pub span_s: f64,
    pub count: usize,
}

#[derive(Debug)]
struct OpenShadowEpisode {
    rust_value: Option<String>,
    start_ms: i64,
    end_ms: i64,
    count: usize,
}

impl OpenShadowEpisode {
    fn new(row: &ShadowDiffEntry) -> Self {
        Self {
            rust_value: row.rust_value.clone(),
            start_ms: row.ts_ms,
            end_ms: row.ts_ms,
            count: 1,
        }
    }
}

fn finish_shadow_episode(
    subject: String,
    open: OpenShadowEpisode,
    now_ms: i64,
    transient_threshold_ms: i64,
) -> ShadowEpisode {
    let duration_ms = open.end_ms.saturating_sub(open.start_ms);
    let aged_ms = now_ms.saturating_sub(open.end_ms);
    let class = if duration_ms < transient_threshold_ms && aged_ms > transient_threshold_ms {
        DivergenceClass::Transient
    } else {
        DivergenceClass::Persistent
    };
    ShadowEpisode {
        subject,
        class,
        rust_value: open.rust_value.unwrap_or_default(),
        start_ms: open.start_ms,
        end_ms: open.end_ms,
        span_s: duration_ms as f64 / 1_000.0,
        count: open.count,
    }
}

/// Group diverged rows into per-subject episodes. Interleaved subjects stay
/// independent; a fresh burst remains persistent until it has aged past the
/// transient threshold, even when its own duration is short.
pub fn classify_shadow_episodes(
    rows: &[ShadowDiffEntry],
    now_ms: i64,
    transient_threshold_ms: i64,
) -> Vec<ShadowEpisode> {
    let mut ordered = rows.to_vec();
    ordered.sort_by(|left, right| {
        left.ts_ms
            .cmp(&right.ts_ms)
            .then_with(|| left.id.cmp(&right.id))
    });

    let mut open = BTreeMap::<String, OpenShadowEpisode>::new();
    let mut episodes = Vec::new();
    for row in &ordered {
        if !row.diverged {
            if let Some(previous) = open.remove(&row.subject) {
                episodes.push(finish_shadow_episode(
                    row.subject.clone(),
                    previous,
                    now_ms,
                    transient_threshold_ms,
                ));
            }
            continue;
        }

        let gap_exceeds = open.get(&row.subject).is_some_and(|previous| {
            row.ts_ms.saturating_sub(previous.end_ms) > transient_threshold_ms
        });
        match open.remove(&row.subject) {
            Some(previous) if previous.rust_value != row.rust_value || gap_exceeds => {
                episodes.push(finish_shadow_episode(
                    row.subject.clone(),
                    previous,
                    now_ms,
                    transient_threshold_ms,
                ));
                open.insert(row.subject.clone(), OpenShadowEpisode::new(row));
            }
            Some(mut previous) => {
                previous.end_ms = row.ts_ms;
                previous.count += 1;
                open.insert(row.subject.clone(), previous);
            }
            None => {
                open.insert(row.subject.clone(), OpenShadowEpisode::new(row));
            }
        }
    }
    for (subject, previous) in open {
        episodes.push(finish_shadow_episode(
            subject,
            previous,
            now_ms,
            transient_threshold_ms,
        ));
    }
    episodes.sort_by(|left, right| {
        left.start_ms
            .cmp(&right.start_ms)
            .then_with(|| left.subject.cmp(&right.subject))
            .then_with(|| left.end_ms.cmp(&right.end_ms))
    });
    episodes
}

fn shadow_episode_counts(episodes: &[ShadowEpisode]) -> (usize, usize) {
    let mut counts = (0, 0);
    for episode in episodes {
        match episode.class {
            DivergenceClass::Transient => counts.0 += 1,
            DivergenceClass::Persistent => counts.1 += 1,
        }
    }
    counts
}

#[derive(Debug, PartialEq, Eq)]
struct ShadowSubjectSummary {
    subject: String,
    total: usize,
    diverged: usize,
    last_rust: String,
    last_ha: String,
}

/// Summarize chronological store rows; the last row supplies the live values.
fn summarize_shadow_rows(rows: &[ShadowDiffEntry]) -> Vec<ShadowSubjectSummary> {
    let mut grouped: BTreeMap<String, ShadowSubjectSummary> = BTreeMap::new();
    for row in rows {
        let summary = grouped
            .entry(row.subject.clone())
            .or_insert_with(|| ShadowSubjectSummary {
                subject: row.subject.clone(),
                total: 0,
                diverged: 0,
                last_rust: String::new(),
                last_ha: String::new(),
            });
        summary.total += 1;
        summary.diverged += usize::from(row.diverged);
        summary.last_rust = row.rust_value.clone().unwrap_or_default();
        summary.last_ha = row.ha_live_value.clone().unwrap_or_default();
    }
    grouped.into_values().collect()
}

/// Print the recorded shadow comparison rows without contacting HA or MQTT.
pub async fn report_shadow(config: Config) -> Result<()> {
    let store =
        StoreActor::open_read_only(&config.sqlite_path).context("open shadow store read-only")?;
    let rows = store
        .shadow_between(0, i64::MAX)
        .await
        .context("read shadow_diff_log")?;
    let episodes = classify_shadow_episodes(&rows, SystemClock.now_ms(), SHADOW_TRANSIENT_MS);
    println!("subject\ttotal\tdiverged\tlast_rust\tlast_ha");
    for summary in summarize_shadow_rows(&rows) {
        println!(
            "{}\t{}\t{}\t{}\t{}",
            summary.subject, summary.total, summary.diverged, summary.last_rust, summary.last_ha
        );
    }

    println!(
        "\ndivergence episodes (threshold={}s):",
        SHADOW_TRANSIENT_MS / 1_000
    );
    println!("subject\tclass\trust\tspan_s\tcount\tstart_ms\tend_ms");
    for episode in &episodes {
        println!(
            "{}\t{}\t{}\t{:.3}\t{}\t{}\t{}",
            episode.subject,
            episode.class.as_str(),
            episode.rust_value,
            episode.span_s,
            episode.count,
            episode.start_ms,
            episode.end_ms
        );
    }

    println!("\nrecent divergences:");
    println!("subject\tdiverged\trust\tHA live\treason");
    let mut diverged = 0usize;
    for row in rows.iter().filter(|row| row.diverged) {
        diverged += 1;
        println!(
            "{}\t{}\t{}\t{}\t{}",
            row.subject,
            row.diverged,
            row.rust_value.as_deref().unwrap_or(""),
            row.ha_live_value.as_deref().unwrap_or(""),
            row.reason.as_deref().unwrap_or("")
        );
    }
    let (transient, persistent) = shadow_episode_counts(&episodes);
    println!(
        "{} rows, {} divergences, {} transient episodes, {} persistent episodes",
        rows.len(),
        diverged,
        transient,
        persistent
    );
    store.shutdown().await.context("shadow store shutdown")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shadow_entry(
        id: i64,
        subject: &str,
        rust_value: Option<&str>,
        ha_live_value: Option<&str>,
        diverged: bool,
    ) -> ShadowDiffEntry {
        ShadowDiffEntry {
            id,
            ts_ms: id,
            subject: subject.to_owned(),
            rust_value: rust_value.map(str::to_owned),
            ha_live_value: ha_live_value.map(str::to_owned),
            diverged,
            reason: None,
        }
    }

    #[test]
    fn shadow_summary_groups_subjects_and_keeps_the_latest_values() {
        let rows = vec![
            shadow_entry(1, "vicare_target", Some("19"), Some("18"), true),
            shadow_entry(2, "ecs_target", Some("50"), Some("10"), true),
            shadow_entry(3, "vicare_target", Some("20"), None, false),
        ];

        let summary = summarize_shadow_rows(&rows);

        assert_eq!(summary.len(), 2);
        assert_eq!(summary[0].subject, "ecs_target");
        assert_eq!(summary[0].total, 1);
        assert_eq!(summary[0].diverged, 1);
        assert_eq!(summary[1].subject, "vicare_target");
        assert_eq!(summary[1].total, 2);
        assert_eq!(summary[1].diverged, 1);
        assert_eq!(summary[1].last_rust, "20");
        assert_eq!(summary[1].last_ha, "");
    }

    fn timed_shadow_row(
        id: i64,
        ts_ms: i64,
        subject: &str,
        rust_value: Option<&str>,
        diverged: bool,
    ) -> ShadowDiffEntry {
        ShadowDiffEntry {
            id,
            ts_ms,
            subject: subject.to_owned(),
            rust_value: rust_value.map(str::to_owned),
            ha_live_value: None,
            diverged,
            reason: None,
        }
    }

    #[test]
    fn shadow_episodes_classifies_an_aged_zigbee_burst_as_transient() {
        let rows = vec![
            timed_shadow_row(3, 2_000, "trv", Some("25"), true),
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 1_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 1_000_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        let episode = &episodes[0];
        assert_eq!(episode.class, DivergenceClass::Transient);
        assert_eq!(episode.subject, "trv");
        assert_eq!(episode.rust_value, "25");
        assert_eq!(episode.start_ms, 0);
        assert_eq!(episode.end_ms, 2_000);
        assert_eq!(episode.span_s, 2.0);
        assert_eq!(episode.count, 3);
    }

    #[test]
    fn shadow_episodes_classifies_an_aged_vicare_burst_as_transient() {
        let rows = vec![
            timed_shadow_row(1, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(2, 107_000, "vicare_target", Some("19"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        assert_eq!(episodes[0].class, DivergenceClass::Transient);
        assert_eq!(episodes[0].span_s, 107.0);
        assert_eq!(episodes[0].count, 2);
    }

    #[test]
    fn shadow_episodes_keeps_a_sustained_burst_persistent() {
        let rows = vec![
            timed_shadow_row(1, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(2, 90_000, "vicare_target", Some("19"), true),
            timed_shadow_row(3, 180_000, "vicare_target", Some("19"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        assert_eq!(episodes[0].class, DivergenceClass::Persistent);
        assert_eq!(episodes[0].span_s, 180.0);
    }

    #[test]
    fn shadow_episodes_keeps_a_recent_open_burst_persistent() {
        let rows = vec![
            timed_shadow_row(1, 1_000, "trv", Some("25"), true),
            timed_shadow_row(2, 2_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 100_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 1);
        assert_eq!(episodes[0].class, DivergenceClass::Persistent);
        assert_eq!(episodes[0].span_s, 1.0);
    }

    #[test]
    fn shadow_episodes_splits_on_a_matching_non_diverged_row() {
        let rows = vec![
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 1_000, "trv", Some("25"), false),
            timed_shadow_row(3, 2_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 2);
        assert_eq!(episodes[0].start_ms, 0);
        assert_eq!(episodes[1].start_ms, 2_000);
        assert!(episodes
            .iter()
            .all(|episode| episode.class == DivergenceClass::Transient));
    }

    #[test]
    fn shadow_episodes_splits_when_the_rust_value_changes() {
        let rows = vec![
            timed_shadow_row(1, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(2, 1_000, "vicare_target", Some("20"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 2);
        assert_eq!(episodes[0].rust_value, "19");
        assert_eq!(episodes[1].rust_value, "20");
    }

    #[test]
    fn shadow_episodes_splits_when_the_gap_exceeds_the_threshold() {
        let rows = vec![
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 1_000, "trv", Some("25"), true),
            timed_shadow_row(3, 152_000, "trv", Some("25"), true),
        ];

        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(episodes.len(), 2);
        assert_eq!(episodes[0].count, 2);
        assert_eq!(episodes[0].end_ms, 1_000);
        assert_eq!(episodes[1].count, 1);
        assert_eq!(episodes[1].start_ms, 152_000);
    }

    #[test]
    fn shadow_episodes_returns_empty_for_empty_or_non_diverged_input() {
        assert!(classify_shadow_episodes(&[], 500_000, SHADOW_TRANSIENT_MS).is_empty());
        let rows = vec![timed_shadow_row(1, 0, "trv", Some("25"), false)];
        assert!(classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS).is_empty());
    }

    #[test]
    fn shadow_episode_counts_separates_transient_and_persistent() {
        let rows = vec![
            timed_shadow_row(1, 0, "trv", Some("25"), true),
            timed_shadow_row(2, 0, "vicare_target", Some("19"), true),
            timed_shadow_row(3, 90_000, "vicare_target", Some("19"), true),
            timed_shadow_row(4, 180_000, "vicare_target", Some("19"), true),
        ];
        let episodes = classify_shadow_episodes(&rows, 500_000, SHADOW_TRANSIENT_MS);

        assert_eq!(shadow_episode_counts(&episodes), (1, 1));
    }
}
