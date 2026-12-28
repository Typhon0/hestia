use std::path::PathBuf;

use anyhow::{Context, Result};
use chrono::NaiveDate;
use clap::{Parser, Subcommand, ValueEnum};
use hestia::config::Config;
use hestia::runtime;
use tracing_subscriber::EnvFilter;

#[derive(Debug, Parser)]
#[command(name = "hestiad", about = "Safety-first Home Assistant heating daemon")]
struct Cli {
    /// Validate environment and configuration without opening any network connection.
    #[arg(long, global = true)]
    check_config: bool,

    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Run the daemon (the default when no subcommand is supplied).
    Run,
    /// One-shot import of existing HA helpers and optional outside-temperature history.
    SeedFromHa,
    /// Print a summary of recorded shadow-mode divergences.
    ReportShadow,
    /// Print the learned thermal models and preheat trackers; with --replay,
    /// replay SQLite history through the online learner (offline proxy).
    ReportThermal {
        /// Replay temp_samples + binary_intervals with a merged-burner proxy.
        #[arg(long)]
        replay: bool,
    },
    /// Backfill historical daily energy rows from InfluxDB v2 into SQLite.
    BackfillMonth {
        /// Start date in Europe/Paris (YYYY-MM-DD). Mutually exclusive with --days.
        #[arg(long, conflicts_with = "days")]
        since: Option<NaiveDate>,
        /// Number of past days to backfill. Defaults to the current Paris month.
        #[arg(long, conflicts_with = "since")]
        days: Option<u32>,
        /// Compute and print the plan without locking or modifying SQLite.
        #[arg(long)]
        dry_run: bool,
        /// Overwrite existing burner/energy values from InfluxDB series.
        #[arg(long)]
        overwrite_existing: bool,
        /// DJU base temperature fallback when gaz_dju_jour is absent.
        #[arg(long, default_value_t = 18.0)]
        dju_base: f64,
    },
    /// Create a consistent SQLite backup using VACUUM INTO.
    Backup {
        #[arg(long)]
        out: PathBuf,
    },
    /// Dump safety locks and key/value state as JSON for rollback.
    DumpState,
    /// Reset the persisted thermal state (learner, no-effect watch, preheat
    /// tracker) of one or both rooms. The daemon must be stopped first
    /// (the instance lock fails fast otherwise).
    ResetThermal {
        /// Room to reset.
        #[arg(value_enum)]
        target: ThermalResetArg,
    },
}

/// Room target of the `reset-thermal` subcommand.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum ThermalResetArg {
    Salon,
    Chambre,
    All,
}

#[tokio::main]
async fn main() -> Result<()> {
    let subscriber = tracing_subscriber::fmt()
        .json()
        .with_env_filter(
            EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")),
        )
        .finish();
    let _ = tracing::subscriber::set_global_default(subscriber);

    let cli = Cli::parse();
    let config = Config::from_env().context("invalid hestiad configuration")?;
    if cli.check_config {
        println!("configuration valid: {config:?}");
        return Ok(());
    }

    match cli.command.unwrap_or(Command::Run) {
        Command::Run => runtime::run(config).await,
        Command::SeedFromHa => runtime::seed_from_ha(config).await,
        Command::ReportShadow => runtime::report_shadow(config).await,
        Command::ReportThermal { replay } => runtime::report_thermal(config, replay).await,
        Command::BackfillMonth {
            since,
            days,
            dry_run,
            overwrite_existing,
            dju_base,
        } => runtime::backfill_month(
            config,
            runtime::BackfillOptions {
                since,
                days,
                dry_run,
                overwrite_existing,
                dju_base,
            },
        )
        .await
        .map(|_| ()),
        Command::Backup { out } => runtime::backup(config, out).await,
        Command::DumpState => runtime::dump_state(config).await,
        Command::ResetThermal { target } => {
            let target = match target {
                ThermalResetArg::Salon => runtime::ThermalResetTarget::Salon,
                ThermalResetArg::Chambre => runtime::ThermalResetTarget::Chambre,
                ThermalResetArg::All => runtime::ThermalResetTarget::All,
            };
            runtime::reset_thermal(config, target).await
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn backfill_month_parses_all_options_and_defaults() {
        let cli = Cli::try_parse_from([
            "hestiad",
            "backfill-month",
            "--since",
            "2026-12-01",
            "--dry-run",
            "--overwrite-existing",
            "--dju-base",
            "17.5",
        ])
        .unwrap();
        match cli.command {
            Some(Command::BackfillMonth {
                since,
                days,
                dry_run,
                overwrite_existing,
                dju_base,
            }) => {
                assert_eq!(since, NaiveDate::from_ymd_opt(2026, 12, 1));
                assert_eq!(days, None);
                assert!(dry_run);
                assert!(overwrite_existing);
                assert_eq!(dju_base, 17.5);
            }
            other => panic!("unexpected command: {other:?}"),
        }

        let cli = Cli::try_parse_from(["hestiad", "backfill-month"]).unwrap();
        match cli.command {
            Some(Command::BackfillMonth {
                since,
                days,
                dry_run,
                overwrite_existing,
                dju_base,
            }) => {
                assert_eq!(since, None);
                assert_eq!(days, None);
                assert!(!dry_run);
                assert!(!overwrite_existing);
                assert_eq!(dju_base, 18.0);
            }
            other => panic!("unexpected command: {other:?}"),
        }
    }

    #[test]
    fn backfill_month_rejects_since_and_days_together() {
        let result = Cli::try_parse_from([
            "hestiad",
            "backfill-month",
            "--since",
            "2026-12-01",
            "--days",
            "60",
        ]);
        assert!(result.is_err());
    }

    #[test]
    fn reset_thermal_parses_each_target_and_rejects_unknown_ones() {
        for (arg, expected) in [
            ("salon", ThermalResetArg::Salon),
            ("chambre", ThermalResetArg::Chambre),
            ("all", ThermalResetArg::All),
        ] {
            let cli = Cli::try_parse_from(["hestiad", "reset-thermal", arg]).unwrap();
            match cli.command {
                Some(Command::ResetThermal { target }) => {
                    assert_eq!(target, expected, "target {arg}");
                }
                other => panic!("unexpected command: {other:?}"),
            }
        }
        assert!(Cli::try_parse_from(["hestiad", "reset-thermal"]).is_err());
        assert!(Cli::try_parse_from(["hestiad", "reset-thermal", "bogus"]).is_err());
    }
}
