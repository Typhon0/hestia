//! Pure, deterministic query helpers over epoch-millisecond data.
//!
//! Everything here is free of I/O and of the clock port: callers pass explicit
//! timestamps, so tests are fully deterministic. Interval geometry uses
//! half-open `[start_ms, end_ms)` semantics throughout.
//!
//! Europe/Paris calendar arithmetic is done directly with `chrono-tz` (rather
//! than via the clock port) to keep the store layer self-contained; local
//! midnight always exists and is unambiguous in Europe/Paris because DST
//! transitions happen at 01:00 UTC.

use chrono::{DateTime, LocalResult, NaiveDate, NaiveTime, TimeZone};
use chrono_tz::Europe::Paris;
use thiserror::Error;

/// One day in milliseconds. Used for retention math, not for local days:
/// a Europe/Paris day can be 23 or 25 hours across DST transitions.
pub const DAY_MS: i64 = 24 * 60 * 60 * 1000;
/// The trailing 24-hour integration window, anchored at `now_ms - DAY_MS`.
pub const WINDOW_24H_MS: i64 = DAY_MS;
/// The trailing 360-second window used by rolling evaluations.
pub const WINDOW_360S_MS: i64 = 360 * 1000;

/// A half-open interval `[start_ms, end_ms)` on the UTC epoch-ms timeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsInterval {
    pub start_ms: i64,
    pub end_ms: i64,
}

impl MsInterval {
    pub const fn new(start_ms: i64, end_ms: i64) -> Self {
        Self { start_ms, end_ms }
    }

    pub fn duration_ms(&self) -> i64 {
        (self.end_ms - self.start_ms).max(0)
    }

    pub fn is_empty(&self) -> bool {
        self.end_ms <= self.start_ms
    }
}

/// One piece of an interval after splitting at Europe/Paris midnights.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DaySegment {
    /// `YYYY-MM-DD` Europe/Paris calendar date containing the segment.
    pub paris_date: String,
    pub interval: MsInterval,
}

/// Result of splitting one burner interval against DHW-charging intervals.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BurnerDhwSplit {
    /// Burner time not covered by any DHW interval (heating).
    pub heat: Vec<MsInterval>,
    /// Burner time covered by DHW intervals (domestic hot water).
    pub dhw: Vec<MsInterval>,
}

/// Ordinary-least-squares fit `y = slope * x + intercept`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinearFit {
    pub slope: f64,
    pub intercept: f64,
}

impl LinearFit {
    pub fn predict(&self, x: f64) -> f64 {
        self.slope * x + self.intercept
    }
}

/// Errors produced by the pure query helpers.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum QueryError {
    #[error("linear regression needs at least {required} points, got {found}")]
    NotEnoughPoints { found: usize, required: usize },
    #[error("linear regression requires at least two distinct x values")]
    DegenerateX,
    #[error("local time {0} does not exist in Europe/Paris")]
    NonexistentLocalTime(String),
    #[error("timestamp {0} is outside the representable range")]
    TimestampOutOfRange(i64),
}

/// Geometric intersection of two half-open intervals; `None` when disjoint or
/// merely touching.
pub fn intersect(a: MsInterval, b: MsInterval) -> Option<MsInterval> {
    let start_ms = a.start_ms.max(b.start_ms);
    let end_ms = a.end_ms.min(b.end_ms);
    if start_ms < end_ms {
        Some(MsInterval::new(start_ms, end_ms))
    } else {
        None
    }
}

/// `base` minus `cut`: zero, one, or two remaining pieces.
pub fn subtract(base: MsInterval, cut: MsInterval) -> Vec<MsInterval> {
    match intersect(base, cut) {
        None => vec![base],
        Some(overlap) => {
            let mut pieces = Vec::with_capacity(2);
            if base.start_ms < overlap.start_ms {
                pieces.push(MsInterval::new(base.start_ms, overlap.start_ms));
            }
            if overlap.end_ms < base.end_ms {
                pieces.push(MsInterval::new(overlap.end_ms, base.end_ms));
            }
            pieces
        }
    }
}

/// `base` minus every cut, applied left to right.
pub fn subtract_many(base: MsInterval, cuts: &[MsInterval]) -> Vec<MsInterval> {
    let mut segments = vec![base];
    for cut in cuts {
        segments = segments
            .into_iter()
            .flat_map(|segment| subtract(segment, *cut))
            .collect();
    }
    segments
}

/// Intersection of `base` with each cut, in cut order; empty pieces dropped.
pub fn intersect_many(base: MsInterval, cuts: &[MsInterval]) -> Vec<MsInterval> {
    cuts.iter()
        .filter_map(|cut| intersect(base, *cut))
        .collect()
}

/// Split one burner interval into heating time and DHW time given the DHW
/// intervals. DHW intervals may outlast the burner on either side; only the
/// overlap counts as DHW burner time.
pub fn burner_dhw_split(burner: MsInterval, dhw_intervals: &[MsInterval]) -> BurnerDhwSplit {
    BurnerDhwSplit {
        heat: subtract_many(burner, dhw_intervals),
        dhw: intersect_many(burner, dhw_intervals),
    }
}

/// The Europe/Paris calendar date (`YYYY-MM-DD`) containing `ts_ms`.
pub fn paris_date_at(ts_ms: i64) -> Result<String, QueryError> {
    let utc =
        DateTime::from_timestamp_millis(ts_ms).ok_or(QueryError::TimestampOutOfRange(ts_ms))?;
    Ok(utc.with_timezone(&Paris).format("%Y-%m-%d").to_string())
}

/// The UTC instant of local midnight (00:00 Europe/Paris) starting `date`.
fn paris_midnight_ms(date: NaiveDate) -> Result<i64, QueryError> {
    let local = date.and_time(NaiveTime::MIN);
    match Paris.from_local_datetime(&local) {
        LocalResult::Single(dt) => Ok(dt.timestamp_millis()),
        LocalResult::Ambiguous(first, _) => Ok(first.timestamp_millis()),
        LocalResult::None => Err(QueryError::NonexistentLocalTime(local.to_string())),
    }
}

/// Split an interval at Europe/Paris midnights. Each returned segment lies
/// inside a single local calendar day and carries that day's `YYYY-MM-DD`
/// date; segments tile the original interval without gaps. Across DST
/// transitions a local day is 23 or 25 hours long, which falls out of the
/// midnight arithmetic naturally.
pub fn split_at_paris_midnights(interval: MsInterval) -> Result<Vec<DaySegment>, QueryError> {
    if interval.is_empty() {
        return Ok(Vec::new());
    }
    let mut segments = Vec::new();
    let mut cursor = interval.start_ms;
    while cursor < interval.end_ms {
        let utc = DateTime::from_timestamp_millis(cursor)
            .ok_or(QueryError::TimestampOutOfRange(cursor))?;
        let local = utc.with_timezone(&Paris);
        let date = local.date_naive();
        let next_date = date
            .succ_opt()
            .ok_or(QueryError::TimestampOutOfRange(cursor))?;
        let midnight_ms = paris_midnight_ms(next_date)?;
        let segment_end = midnight_ms.min(interval.end_ms);
        if segment_end <= cursor {
            // Defensive: a non-advancing midnight would loop forever.
            return Err(QueryError::NonexistentLocalTime(format!(
                "non-advancing Paris midnight after {cursor}"
            )));
        }
        segments.push(DaySegment {
            paris_date: date.format("%Y-%m-%d").to_string(),
            interval: MsInterval::new(cursor, segment_end),
        });
        cursor = segment_end;
    }
    Ok(segments)
}

/// Time-weighted (zero-order-hold) average of `samples` over the half-open
/// window `[start_ms, end_ms)`.
///
/// The value at any instant is the most recent sample at or before that
/// instant, so a sample before the window anchors the starting value. Time
/// before the first covering sample is excluded from both the integral and
/// the divisor. Returns `None` when no sample covers any part of the window.
pub fn step_average(samples: &[(i64, f64)], start_ms: i64, end_ms: i64) -> Option<f64> {
    if end_ms <= start_ms {
        return None;
    }
    let anchor = samples
        .iter()
        .filter(|(ts, _)| *ts <= start_ms)
        .max_by_key(|(ts, _)| *ts);
    let mut cursor = start_ms;
    let mut current_value = anchor.map(|(_, value)| *value);
    if current_value.is_none() {
        let first_inside = samples
            .iter()
            .filter(|(ts, _)| *ts > start_ms && *ts < end_ms)
            .min_by_key(|(ts, _)| *ts);
        match first_inside {
            Some((ts, value)) => {
                cursor = *ts;
                current_value = Some(*value);
            }
            None => return None,
        }
    }
    let mut inside: Vec<(i64, f64)> = samples
        .iter()
        .filter(|(ts, _)| *ts > cursor && *ts < end_ms)
        .copied()
        .collect();
    inside.sort_by_key(|(ts, _)| *ts);

    let mut integral: f64 = 0.0;
    let mut covered_ms: i64 = 0;
    for (ts, value) in inside {
        if let Some(current) = current_value {
            integral += current * (ts - cursor) as f64;
            covered_ms += ts - cursor;
        }
        cursor = ts;
        current_value = Some(value);
    }
    if let Some(current) = current_value {
        integral += current * (end_ms - cursor) as f64;
        covered_ms += end_ms - cursor;
    }
    if covered_ms <= 0 {
        None
    } else {
        Some(integral / covered_ms as f64)
    }
}

/// [`step_average`] over the trailing 24 hours `[now_ms - 24h, now_ms)`.
pub fn step_average_24h(samples: &[(i64, f64)], now_ms: i64) -> Option<f64> {
    step_average(samples, now_ms - WINDOW_24H_MS, now_ms)
}

/// Start of the trailing window of `window_ms` anchored at `now_ms`.
pub const fn anchored_window_start(now_ms: i64, window_ms: i64) -> i64 {
    now_ms - window_ms
}

/// Samples inside the trailing window `[now_ms - window_ms, now_ms]`
/// (both bounds inclusive), preserving input order.
pub fn samples_in_anchored_window(
    samples: &[(i64, f64)],
    now_ms: i64,
    window_ms: i64,
) -> Vec<(i64, f64)> {
    let start_ms = anchored_window_start(now_ms, window_ms);
    samples
        .iter()
        .copied()
        .filter(|(ts, _)| *ts >= start_ms && *ts <= now_ms)
        .collect()
}

/// Timestamp of the anchor sample for a cutoff: the latest sample at or
/// before `cutoff_ms`. Mirrors the `COALESCE((SELECT MAX(ts_ms) ...), cutoff)`
/// subquery of `SqliteStore::temp_samples_since_with_anchor` and the
/// anchor-preserving retention in `aeration::prune_samples`. Returns `None`
/// when no sample exists at or before the cutoff.
pub fn anchor_ts_ms(samples: &[(i64, f64)], cutoff_ms: i64) -> Option<i64> {
    samples
        .iter()
        .filter(|(ts, _)| *ts <= cutoff_ms)
        .map(|(ts, _)| *ts)
        .max()
}

/// Ordinary-least-squares linear regression over `(x, y)` points.
///
/// At least three points are required so a fit is never a trivial two-point
/// line; all-identical x values are rejected as degenerate.
pub fn linear_regression(points: &[(f64, f64)]) -> Result<LinearFit, QueryError> {
    const REQUIRED: usize = 3;
    if points.len() < REQUIRED {
        return Err(QueryError::NotEnoughPoints {
            found: points.len(),
            required: REQUIRED,
        });
    }
    let count = points.len() as f64;
    let mean_x = points.iter().map(|(x, _)| *x).sum::<f64>() / count;
    let mean_y = points.iter().map(|(_, y)| *y).sum::<f64>() / count;
    let mut sxx: f64 = 0.0;
    let mut sxy: f64 = 0.0;
    for (x, y) in points {
        let dx = x - mean_x;
        sxx += dx * dx;
        sxy += dx * (y - mean_y);
    }
    if sxx == 0.0 {
        return Err(QueryError::DegenerateX);
    }
    let slope = sxy / sxx;
    let intercept = mean_y - slope * mean_x;
    Ok(LinearFit { slope, intercept })
}
