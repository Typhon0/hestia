//! Clock abstractions and Europe/Paris calendar arithmetic.
//!
//! Every timestamp in the daemon is an absolute count of milliseconds since
//! the Unix epoch. Local wall-clock behaviour (daily schedules, DST gaps and
//! overlaps) is derived in this module only, so ambiguous and nonexistent
//! local times are handled in one audited place.

use chrono::{DateTime, Duration, LocalResult, NaiveDateTime, NaiveTime, Offset, TimeZone, Utc};
use chrono_tz::Europe::Paris;
use chrono_tz::Tz;
use std::sync::atomic::{AtomicI64, Ordering};
use std::sync::Arc;
use thiserror::Error;

/// How many local days (including today) are searched for the next occurrence
/// of a daily wall-clock time. Two days always suffice; three adds margin.
const OCCURRENCE_SEARCH_DAYS: u32 = 3;

/// A source of absolute time, in milliseconds since the Unix epoch.
pub trait Clock: Send + Sync {
    fn now_ms(&self) -> i64;
}

/// Production clock backed by the system UTC clock.
#[derive(Debug, Clone, Copy, Default)]
pub struct SystemClock;

impl Clock for SystemClock {
    fn now_ms(&self) -> i64 {
        Utc::now().timestamp_millis()
    }
}

/// A deterministic clock for tests.
///
/// Clones share the same underlying instant, so a `FakeClock` can be handed to
/// several tasks and driven from the test thread.
#[derive(Debug, Clone)]
pub struct FakeClock {
    ms: Arc<AtomicI64>,
}

impl FakeClock {
    pub fn new(ms: i64) -> Self {
        Self {
            ms: Arc::new(AtomicI64::new(ms)),
        }
    }

    pub fn set_ms(&self, ms: i64) {
        self.ms.store(ms, Ordering::SeqCst);
    }

    pub fn advance_ms(&self, delta_ms: i64) {
        self.ms.fetch_add(delta_ms, Ordering::SeqCst);
    }
}

impl Clock for FakeClock {
    fn now_ms(&self) -> i64 {
        self.ms.load(Ordering::SeqCst)
    }
}

/// Errors produced by calendar arithmetic.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum ClockError {
    #[error("timestamp {0} ms is outside the representable range")]
    OutOfRange(i64),
    #[error("local time {0} cannot be resolved around a DST transition")]
    UnresolvableLocalTime(String),
    #[error("no occurrence of local time {0} within {1} days")]
    NoOccurrence(String, u32),
}

/// Convert an absolute timestamp to a Europe/Paris date-time.
pub fn paris_datetime(ms: i64) -> Result<DateTime<Tz>, ClockError> {
    DateTime::<Utc>::from_timestamp_millis(ms)
        .map(|utc| utc.with_timezone(&Paris))
        .ok_or(ClockError::OutOfRange(ms))
}

/// The Europe/Paris calendar date (`YYYY-MM-DD`) containing `ms`.
///
/// Returns an empty string when `ms` is outside the representable range; every
/// timestamp the daemon handles is representable. Call [`paris_datetime`]
/// directly when the error itself matters.
pub fn paris_date(ms: i64) -> String {
    match paris_datetime(ms) {
        Ok(local) => local.format("%Y-%m-%d").to_string(),
        Err(_) => String::new(),
    }
}

/// The instant of local midnight (00:00 Europe/Paris) that starts the local
/// day containing `ms`.
pub fn paris_day_start_ms(ms: i64) -> Result<i64, ClockError> {
    let local = paris_datetime(ms)?;
    let midnight = local.date_naive().and_time(NaiveTime::MIN);
    local_occurrences(midnight)?
        .into_iter()
        .min()
        .ok_or_else(|| ClockError::NoOccurrence(midnight.to_string(), 1))
}

/// The instant of the first local midnight strictly after `ms`.
pub fn next_paris_midnight_ms(ms: i64) -> Result<i64, ClockError> {
    let local = paris_datetime(ms)?;
    let tomorrow = local
        .date_naive()
        .checked_add_signed(Duration::days(1))
        .ok_or(ClockError::OutOfRange(ms))?;
    let midnight = tomorrow.and_time(NaiveTime::MIN);
    local_occurrences(midnight)?
        .into_iter()
        .filter(|candidate| *candidate > ms)
        .min()
        .ok_or_else(|| ClockError::NoOccurrence(midnight.to_string(), 1))
}

/// Whether the local wall-clock time of `ms` lies in `[start, end)`.
///
/// A window whose `end` is earlier than its `start` wraps past midnight (for
/// example 22:00-06:00). Equal bounds describe an empty window.
pub fn in_local_window(ms: i64, start: NaiveTime, end: NaiveTime) -> Result<bool, ClockError> {
    let local = paris_datetime(ms)?;
    let time = local.time();
    Ok(if start <= end {
        time >= start && time < end
    } else {
        time >= start || time < end
    })
}

/// The next instant strictly after `now_ms` at which the Europe/Paris wall
/// clock reads `time`.
///
/// Calendar arithmetic is used throughout:
///
/// * a nonexistent local time (spring-forward gap) resolves to the first valid
///   instant at the end of the gap;
/// * an ambiguous local time (autumn overlap) keeps every real occurrence and
///   the earliest one strictly after `now_ms` wins;
/// * when today's occurrence has passed, the search continues on the following
///   local days.
pub fn next_local_occurrence(now_ms: i64, time: NaiveTime) -> Result<i64, ClockError> {
    let now_local = paris_datetime(now_ms)?;
    let today = now_local.date_naive();

    let mut best: Option<i64> = None;
    for day_offset in 0..OCCURRENCE_SEARCH_DAYS {
        let Some(date) = today.checked_add_signed(Duration::days(i64::from(day_offset))) else {
            break;
        };
        let naive = date.and_time(time);
        for candidate in local_occurrences(naive)? {
            if candidate > now_ms && best.is_none_or(|current| candidate < current) {
                best = Some(candidate);
            }
        }
    }
    best.ok_or_else(|| ClockError::NoOccurrence(time.to_string(), OCCURRENCE_SEARCH_DAYS))
}

/// Every real instant at which the local wall clock reads `naive`, in
/// ascending order. A nonexistent wall time yields the gap-end resolution.
fn local_occurrences(naive: NaiveDateTime) -> Result<Vec<i64>, ClockError> {
    match Paris.from_local_datetime(&naive) {
        LocalResult::Single(dt) => Ok(vec![dt.timestamp_millis()]),
        LocalResult::Ambiguous(first, second) => {
            let mut instants = vec![first.timestamp_millis(), second.timestamp_millis()];
            instants.sort_unstable();
            instants.dedup();
            Ok(instants)
        }
        LocalResult::None => Ok(vec![gap_end_ms(naive)?]),
    }
}

/// Resolve a nonexistent local time (spring-forward gap) to the first valid
/// instant at the end of the gap.
///
/// The gap ends at the UTC transition instant itself: the first millisecond
/// whose UTC offset is the post-transition one. That instant is found by
/// binary search between two probes that straddle the transition.
fn gap_end_ms(naive: NaiveDateTime) -> Result<i64, ClockError> {
    // The nonexistent wall time is treated as if it were UTC only to place the
    // probes; Europe/Paris transitions happen at 01:00 UTC and gaps are one
    // hour wide, so +/-6 h always straddles exactly one transition.
    let probe_before = naive
        .checked_sub_signed(Duration::hours(6))
        .ok_or_else(|| ClockError::UnresolvableLocalTime(naive.to_string()))?;
    let probe_after = naive
        .checked_add_signed(Duration::hours(6))
        .ok_or_else(|| ClockError::UnresolvableLocalTime(naive.to_string()))?;
    let offset_before = Paris.offset_from_utc_datetime(&probe_before).fix();
    let offset_after = Paris.offset_from_utc_datetime(&probe_after).fix();
    if offset_before == offset_after {
        return Err(ClockError::UnresolvableLocalTime(naive.to_string()));
    }

    let mut lo = probe_before.and_utc().timestamp_millis();
    let mut hi = probe_after.and_utc().timestamp_millis();
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        let mid_utc = DateTime::<Utc>::from_timestamp_millis(mid)
            .ok_or(ClockError::OutOfRange(mid))?
            .naive_utc();
        if Paris.offset_from_utc_datetime(&mid_utc).fix() == offset_before {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Ok(hi)
}

#[cfg(test)]
mod tests {
    use super::*;
    use chrono::Timelike;

    fn utc_ms(year: i32, month: u32, day: u32, hour: u32, minute: u32, second: u32) -> i64 {
        Utc.with_ymd_and_hms(year, month, day, hour, minute, second)
            .unwrap()
            .timestamp_millis()
    }

    fn hms(hour: u32, minute: u32, second: u32) -> NaiveTime {
        NaiveTime::from_hms_opt(hour, minute, second).unwrap()
    }

    #[test]
    fn fake_clock_is_deterministic_and_shared_between_clones() {
        let clock = FakeClock::new(1_700_000_000_000);
        let clone = clock.clone();
        assert_eq!(clock.now_ms(), 1_700_000_000_000);
        clock.advance_ms(60_000);
        assert_eq!(clone.now_ms(), 1_700_000_060_000);
        clone.set_ms(42);
        assert_eq!(clock.now_ms(), 42);
        clock.advance_ms(-2);
        assert_eq!(clock.now_ms(), 40);
    }

    #[test]
    fn system_clock_tracks_utc_now() {
        let before = Utc::now().timestamp_millis();
        let now = SystemClock.now_ms();
        let after = Utc::now().timestamp_millis();
        assert!(now >= before && now <= after);
    }

    #[test]
    fn paris_date_uses_the_local_calendar_date() {
        // 23:30 UTC is already the next local day in Paris (UTC+1 in March).
        assert_eq!(paris_date(utc_ms(2026, 3, 28, 23, 30, 0)), "2026-03-29");
        assert_eq!(paris_date(utc_ms(2026, 3, 29, 0, 30, 0)), "2026-03-29");
        // Summer time is UTC+2.
        assert_eq!(paris_date(utc_ms(2026, 7, 1, 22, 30, 0)), "2026-07-02");
        assert_eq!(paris_date(utc_ms(2026, 1, 15, 12, 0, 0)), "2026-01-15");
    }

    #[test]
    fn unrepresentable_timestamps_are_errors_not_panics() {
        assert_eq!(
            paris_datetime(i64::MAX),
            Err(ClockError::OutOfRange(i64::MAX))
        );
        assert_eq!(paris_date(i64::MAX), "");
        assert!(next_local_occurrence(i64::MAX, hms(2, 30, 0)).is_err());
        assert!(paris_day_start_ms(i64::MIN).is_err());
        assert!(next_paris_midnight_ms(i64::MIN).is_err());
        assert!(in_local_window(i64::MIN, hms(0, 0, 0), hms(1, 0, 0)).is_err());
    }

    #[test]
    fn spring_gap_resolves_to_the_first_valid_instant_at_gap_end() {
        // 2026-03-29: 02:00-02:59 local time does not exist (CET -> CEST).
        let now = utc_ms(2026, 3, 29, 0, 30, 0); // 01:30 local
        let next = next_local_occurrence(now, hms(2, 30, 0)).unwrap();
        assert_eq!(next, utc_ms(2026, 3, 29, 1, 0, 0), "gap end is 03:00 local");
        let local = paris_datetime(next).unwrap();
        assert_eq!(local.hour(), 3);
        assert_eq!(local.minute(), 0);
        assert_eq!(paris_date(next), "2026-03-29");
    }

    #[test]
    fn spring_gap_resolution_later_than_now_still_wins_over_tomorrow() {
        // Just before the gap: the resolved gap end (03:00 local) is next.
        let now = utc_ms(2026, 3, 29, 0, 59, 0); // 01:59 local
        let next = next_local_occurrence(now, hms(2, 15, 0)).unwrap();
        assert_eq!(next, utc_ms(2026, 3, 29, 1, 0, 0));
    }

    #[test]
    fn spring_gap_that_has_passed_rolls_to_the_next_day() {
        // 04:00 local is after the gap end; today's resolved occurrence (03:00)
        // is in the past, so tomorrow 02:30 CEST applies.
        let now = utc_ms(2026, 3, 29, 2, 0, 0); // 04:00 local
        let next = next_local_occurrence(now, hms(2, 30, 0)).unwrap();
        assert_eq!(next, utc_ms(2026, 3, 30, 0, 30, 0));
    }

    #[test]
    fn ambiguous_time_prefers_the_next_real_occurrence_strictly_after_now() {
        // 2026-10-25: 02:30 local happens twice (00:30 UTC and 01:30 UTC).
        let first = utc_ms(2026, 10, 25, 0, 30, 0);
        let second = utc_ms(2026, 10, 25, 1, 30, 0);

        // Before both occurrences: the first one is next.
        let now = utc_ms(2026, 10, 25, 0, 0, 0);
        assert_eq!(next_local_occurrence(now, hms(2, 30, 0)).unwrap(), first);

        // Exactly at the first occurrence: strictly after means the second.
        assert_eq!(next_local_occurrence(first, hms(2, 30, 0)).unwrap(), second);

        // Between the two: the second is next.
        let now = utc_ms(2026, 10, 25, 0, 45, 0);
        assert_eq!(next_local_occurrence(now, hms(2, 30, 0)).unwrap(), second);

        // After both: tomorrow's single occurrence (02:30 CET = 01:30 UTC).
        let now = utc_ms(2026, 10, 25, 2, 0, 0);
        assert_eq!(
            next_local_occurrence(now, hms(2, 30, 0)).unwrap(),
            utc_ms(2026, 10, 26, 1, 30, 0)
        );
    }

    #[test]
    fn plain_times_use_today_then_tomorrow() {
        // Winter: Paris is UTC+1.
        let now = utc_ms(2026, 1, 15, 12, 0, 0); // 13:00 local
        assert_eq!(
            next_local_occurrence(now, hms(18, 30, 0)).unwrap(),
            utc_ms(2026, 1, 15, 17, 30, 0)
        );
        // 06:00 has passed today, so tomorrow 06:00 local (05:00 UTC).
        assert_eq!(
            next_local_occurrence(now, hms(6, 0, 0)).unwrap(),
            utc_ms(2026, 1, 16, 5, 0, 0)
        );
        // Exactly at today's occurrence: strictly after means tomorrow.
        let at_occurrence = utc_ms(2026, 1, 15, 17, 30, 0);
        assert_eq!(
            next_local_occurrence(at_occurrence, hms(18, 30, 0)).unwrap(),
            utc_ms(2026, 1, 16, 17, 30, 0)
        );
    }

    #[test]
    fn midnight_helpers_are_calendar_based() {
        let now = utc_ms(2026, 3, 29, 12, 0, 0); // 14:00 local, DST gap day
                                                 // Local midnight of 2026-03-29 was still CET (UTC+1).
        assert_eq!(
            paris_day_start_ms(now).unwrap(),
            utc_ms(2026, 3, 28, 23, 0, 0)
        );
        // The next midnight (2026-03-30 00:00) is already CEST (UTC+2).
        assert_eq!(
            next_paris_midnight_ms(now).unwrap(),
            utc_ms(2026, 3, 29, 22, 0, 0)
        );
        // The day start is never after the instant itself.
        assert!(paris_day_start_ms(now).unwrap() <= now);
        assert!(next_paris_midnight_ms(now).unwrap() > now);
    }

    #[test]
    fn local_windows_support_overnight_ranges() {
        let midday = utc_ms(2026, 1, 15, 12, 0, 0); // 13:00 local
        assert!(in_local_window(midday, hms(9, 0, 0), hms(17, 0, 0)).unwrap());
        assert!(!in_local_window(midday, hms(14, 0, 0), hms(18, 0, 0)).unwrap());
        assert!(!in_local_window(midday, hms(22, 0, 0), hms(6, 0, 0)).unwrap());
        // Equal bounds are an empty window.
        assert!(!in_local_window(midday, hms(10, 0, 0), hms(10, 0, 0)).unwrap());

        let late_evening = utc_ms(2026, 1, 15, 22, 0, 0); // 23:00 local
        assert!(in_local_window(late_evening, hms(22, 0, 0), hms(6, 0, 0)).unwrap());
        let early_morning = utc_ms(2026, 1, 15, 4, 0, 0); // 05:00 local
        assert!(in_local_window(early_morning, hms(22, 0, 0), hms(6, 0, 0)).unwrap());
        // Start bound is inclusive, end bound exclusive.
        let at_start = utc_ms(2026, 1, 15, 21, 0, 0); // 22:00 local
        assert!(in_local_window(at_start, hms(22, 0, 0), hms(6, 0, 0)).unwrap());
        let at_end = utc_ms(2026, 1, 15, 5, 0, 0); // 06:00 local
        assert!(!in_local_window(at_end, hms(22, 0, 0), hms(6, 0, 0)).unwrap());
    }
}
