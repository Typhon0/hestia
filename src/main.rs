use std::path::PathBuf;

use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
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
    /// Backfill current-month reference energy when an InfluxDB source is configured.
    BackfillMonth,
    /// Create a consistent SQLite backup using VACUUM INTO.
    Backup {
        #[arg(long)]
        out: PathBuf,
    },
    /// Dump safety locks and key/value state as JSON for rollback.
    DumpState,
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
        Command::BackfillMonth => runtime::backfill_month(config).await,
        Command::Backup { out } => runtime::backup(config, out).await,
        Command::DumpState => runtime::dump_state(config).await,
    }
}
