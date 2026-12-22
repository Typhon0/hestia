//! Native InfluxDB v2 historical daily-energy backfill (backfill-month).

use std::collections::BTreeMap;

use anyhow::{anyhow, Context, Result};
use chrono::{Datelike, Duration as ChronoDuration, NaiveDate};

use crate::clock::{paris_datetime, Clock, SystemClock};
use crate::config::Config;
use crate::domain::model::EngineState;
use crate::domain::types::DailyEnergy;
use crate::influx::{build_backfill_rows, BackfillPlan, InfluxClient};
use crate::store::StoreActor;

use super::{load_state, persist_state, InstanceLock};

/// Options for one native InfluxDB historical backfill.
#[derive(Clone, Debug, PartialEq)]
pub struct BackfillOptions {
    pub since: Option<NaiveDate>,
    pub days: Option<u32>,
    pub dry_run: bool,
    pub overwrite_existing: bool,
    pub dju_base: f64,
}

impl Default for BackfillOptions {
    fn default() -> Self {
        Self {
            since: None,
            days: None,
            dry_run: false,
            overwrite_existing: false,
            dju_base: 18.0,
        }
    }
}

/// Validate options and resolve the inclusive start date. `None` means the
/// default month-to-date range is empty because today is the first of the month.
fn backfill_start(options: &BackfillOptions, today: NaiveDate) -> Result<Option<NaiveDate>> {
    if !options.dju_base.is_finite() {
        return Err(anyhow!("--dju-base must be finite"));
    }
    match (options.since, options.days) {
        (Some(_), Some(_)) => Err(anyhow!("--since and --days are mutually exclusive")),
        (Some(since), None) => {
            if since >= today {
                Err(anyhow!("--since {since} must be before today {today}"))
            } else {
                Ok(Some(since))
            }
        }
        (None, Some(days)) => {
            if days == 0 {
                return Err(anyhow!("--days must be greater than zero"));
            }
            let duration = ChronoDuration::try_days(i64::from(days))
                .context("--days is outside the supported range")?;
            let start = today
                .checked_sub_signed(duration)
                .context("--days is outside the supported calendar range")?;
            Ok(Some(start))
        }
        (None, None) => {
            let start = NaiveDate::from_ymd_opt(today.year(), today.month(), 1)
                .context("construct the current Paris month start")?;
            if start == today {
                Ok(None)
            } else {
                Ok(Some(start))
            }
        }
    }
}

/// Load persisted state, then make the relational daily rows authoritative so
/// applying a range can never drop unrelated rows from `kv_state`.
async fn load_backfill_state(
    store: &StoreActor,
    now_ms: i64,
) -> Result<(EngineState, Vec<DailyEnergy>)> {
    let mut state = load_state(store, now_ms).await?;
    let days = store
        .daily_between("0000-01-01", "9999-12-31")
        .await
        .context("load daily_energy for backfill")?;
    for day in &days {
        state
            .daily_energy
            .insert(day.paris_date.clone(), day.clone());
    }
    Ok((state, days))
}

fn existing_backfill_days(
    days: &[DailyEnergy],
    start: NaiveDate,
    today: NaiveDate,
) -> Result<BTreeMap<String, DailyEnergy>> {
    let mut existing = BTreeMap::new();
    for day in days {
        let date = NaiveDate::parse_from_str(&day.paris_date, "%Y-%m-%d")
            .with_context(|| format!("invalid daily_energy date {}", day.paris_date))?;
        if date >= start && date < today {
            existing.insert(day.paris_date.clone(), day.clone());
        }
    }
    Ok(existing)
}

async fn apply_backfill_plan(
    store: &StoreActor,
    state: &mut EngineState,
    rows: &[DailyEnergy],
    now_ms: i64,
) -> Result<()> {
    if rows.is_empty() {
        return Ok(());
    }
    for row in rows {
        store
            .daily_upsert(row.clone())
            .await
            .with_context(|| format!("upsert backfill row {}", row.paris_date))?;
        state
            .daily_energy
            .insert(row.paris_date.clone(), row.clone());
    }
    persist_state(store, state, now_ms).await
}

fn print_backfill_summary(
    options: &BackfillOptions,
    start: NaiveDate,
    today: NaiveDate,
    plan: &BackfillPlan,
) {
    let mode = if options.dry_run { "dry-run" } else { "apply" };
    let suffix = if options.dry_run {
        " (dry-run: SQLite unchanged)"
    } else {
        ""
    };
    println!(
        "backfill-month: mode={mode} range={start}..{today} inserted={} enriched={} skipped={} sum_est={:.1} sum_gazpar={:.1} sum_ref={:.1}{suffix}",
        plan.inserted,
        plan.enriched,
        plan.skipped,
        plan.sum_est_kwh,
        plan.sum_gazpar_kwh,
        plan.sum_ref_kwh
    );
}

/// Backfill historical daily energy from InfluxDB v2. Dry-run uses a read-only
/// store and no instance lock; apply holds the lock through store shutdown.
pub async fn backfill_month(config: Config, options: BackfillOptions) -> Result<BackfillPlan> {
    let influx = config.influx.clone().ok_or_else(|| {
        anyhow!("backfill-month requires INFLUX_URL and INFLUX_TOKEN to be configured")
    })?;
    let now_ms = SystemClock.now_ms();
    let today = paris_datetime(now_ms)
        .context("resolve today for backfill-month")?
        .date_naive();
    let Some(start) = backfill_start(&options, today)? else {
        println!("backfill-month: nothing to backfill before today {today}");
        return Ok(BackfillPlan::default());
    };

    let instance_lock = if options.dry_run {
        None
    } else {
        Some(InstanceLock::acquire(&config.sqlite_path).context("acquire backfill instance lock")?)
    };
    let store = if options.dry_run {
        StoreActor::open_read_only(&config.sqlite_path).context("open read-only backfill store")?
    } else {
        StoreActor::open(&config.sqlite_path).context("open backfill store")?
    };

    let result: Result<BackfillPlan> = async {
        let (mut state, days) = load_backfill_state(&store, now_ms).await?;
        let existing = existing_backfill_days(&days, start, today)?;
        let client = InfluxClient::new(influx).context("construct InfluxDB client")?;
        let series = client
            .fetch_backfill_series(start)
            .await
            .with_context(|| format!("fetch InfluxDB backfill series from {start}"))?;
        let plan = build_backfill_rows(
            &series,
            &existing,
            today,
            options.dju_base,
            options.overwrite_existing,
            now_ms,
        );
        if !options.dry_run {
            apply_backfill_plan(&store, &mut state, &plan.rows_to_upsert, now_ms).await?;
        }
        Ok(plan)
    }
    .await;

    let shutdown = store.shutdown().await;
    drop(instance_lock);
    let plan = result?;
    shutdown.context("backfill store shutdown")?;
    print_backfill_summary(&options, start, today, &plan);
    Ok(plan)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn backfill_start_resolves_explicit_days_and_paris_month_defaults() {
        let today = NaiveDate::from_ymd_opt(2026, 12, 20).unwrap();
        let options = BackfillOptions::default();
        assert_eq!(
            backfill_start(&options, today).unwrap(),
            NaiveDate::from_ymd_opt(2026, 12, 1)
        );

        let options = BackfillOptions {
            since: Some(NaiveDate::from_ymd_opt(2026, 11, 1).unwrap()),
            ..BackfillOptions::default()
        };
        assert_eq!(
            backfill_start(&options, today).unwrap(),
            NaiveDate::from_ymd_opt(2026, 11, 1)
        );

        let options = BackfillOptions {
            days: Some(2),
            ..BackfillOptions::default()
        };
        assert_eq!(
            backfill_start(&options, today).unwrap(),
            NaiveDate::from_ymd_opt(2026, 12, 18)
        );

        let first = NaiveDate::from_ymd_opt(2026, 12, 1).unwrap();
        assert_eq!(
            backfill_start(&BackfillOptions::default(), first).unwrap(),
            None
        );
    }

    #[test]
    fn backfill_start_rejects_invalid_ranges_and_dju_base() {
        let today = NaiveDate::from_ymd_opt(2026, 12, 20).unwrap();
        let cases = [
            BackfillOptions {
                since: Some(today),
                ..BackfillOptions::default()
            },
            BackfillOptions {
                days: Some(0),
                ..BackfillOptions::default()
            },
            BackfillOptions {
                since: Some(today.pred_opt().unwrap()),
                days: Some(2),
                ..BackfillOptions::default()
            },
            BackfillOptions {
                dju_base: f64::NAN,
                ..BackfillOptions::default()
            },
        ];
        for options in cases {
            assert!(backfill_start(&options, today).is_err(), "{options:?}");
        }
    }
}
