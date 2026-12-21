-- Hestia Phase 0/1 initial schema.
-- Every UTC timestamp is an INTEGER epoch milliseconds (Rust i64). Local
-- calendar dates are TEXT YYYY-MM-DD in Europe/Paris.

CREATE TABLE IF NOT EXISTS schema_meta (
    version INTEGER PRIMARY KEY,
    applied_at_ms INTEGER NOT NULL
);

CREATE TABLE IF NOT EXISTS kv_state (
    key TEXT PRIMARY KEY,
    value_json TEXT NOT NULL,
    updated_at_ms INTEGER NOT NULL
);

CREATE TABLE IF NOT EXISTS safety_locks (
    lock_name TEXT PRIMARY KEY,
    state TEXT NOT NULL CHECK (state IN ('normal', 'suspecting', 'auto_recovering', 'locked')),
    locked_at_ms INTEGER,
    reason TEXT,
    anomaly_since_ms INTEGER,
    accumulated_hot_ms INTEGER NOT NULL DEFAULT 0 CHECK (accumulated_hot_ms >= 0),
    last_hot_boiler_ms INTEGER,
    recovery_resume_at_ms INTEGER,
    last_auto_recovery_ms INTEGER,
    updated_at_ms INTEGER NOT NULL,
    CHECK ((state = 'locked') = (locked_at_ms IS NOT NULL)),
    CHECK ((state = 'locked') = (reason IS NOT NULL)),
    CHECK (state <> 'suspecting' OR anomaly_since_ms IS NOT NULL),
    CHECK (state <> 'auto_recovering' OR (recovery_resume_at_ms IS NOT NULL AND last_hot_boiler_ms IS NOT NULL)),
    CHECK (state <> 'normal' OR (anomaly_since_ms IS NULL AND recovery_resume_at_ms IS NULL AND last_hot_boiler_ms IS NULL AND last_auto_recovery_ms IS NULL))
);

CREATE TABLE IF NOT EXISTS binary_intervals (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    kind TEXT NOT NULL CHECK (kind IN ('burner', 'dhw_charging')),
    started_at_ms INTEGER NOT NULL,
    ended_at_ms INTEGER,
    source TEXT NOT NULL DEFAULT 'ws',
    CHECK (ended_at_ms IS NULL OR ended_at_ms >= started_at_ms)
);
CREATE INDEX IF NOT EXISTS idx_binary_intervals_kind_start
    ON binary_intervals(kind, started_at_ms);
CREATE UNIQUE INDEX IF NOT EXISTS idx_binary_intervals_open
    ON binary_intervals(kind) WHERE ended_at_ms IS NULL;

CREATE TABLE IF NOT EXISTS daily_energy (
    paris_date TEXT PRIMARY KEY CHECK (paris_date GLOB '[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]'),
    burner_starts INTEGER NOT NULL DEFAULT 0 CHECK (burner_starts >= 0),
    total_burner_s REAL NOT NULL DEFAULT 0 CHECK (total_burner_s >= 0),
    dhw_burner_s REAL NOT NULL DEFAULT 0 CHECK (dhw_burner_s >= 0),
    heat_burner_s REAL NOT NULL DEFAULT 0 CHECK (heat_burner_s >= 0),
    estimated_kwh REAL NOT NULL DEFAULT 0 CHECK (estimated_kwh >= 0),
    estimated_heat_kwh REAL NOT NULL DEFAULT 0 CHECK (estimated_heat_kwh >= 0),
    estimated_dhw_kwh REAL NOT NULL DEFAULT 0 CHECK (estimated_dhw_kwh >= 0),
    avg_dju REAL,
    ref_kwh REAL,
    target_kwh REAL,
    gazpar_kwh REAL,
    gazpar_m3 REAL,
    converter_factor REAL,
    finalized INTEGER NOT NULL DEFAULT 0 CHECK (finalized IN (0, 1)),
    updated_at_ms INTEGER NOT NULL
);

CREATE TABLE IF NOT EXISTS temp_samples (
    sensor_key TEXT NOT NULL CHECK (sensor_key IN ('chambre', 'salon', 'outside')),
    ts_ms INTEGER NOT NULL,
    temp_c REAL NOT NULL,
    PRIMARY KEY (sensor_key, ts_ms)
);

CREATE TABLE IF NOT EXISTS action_log (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    ts_ms INTEGER NOT NULL,
    paris_date TEXT NOT NULL,
    domain_group TEXT NOT NULL CHECK (domain_group IN ('gas_factor', 'curve', 'ecs', 'aeration', 'heating', 'trv', 'mirror', 'notify')),
    domain TEXT NOT NULL,
    service TEXT NOT NULL,
    entity_id TEXT NOT NULL,
    payload_json TEXT NOT NULL,
    vicare_cost INTEGER NOT NULL DEFAULT 0 CHECK (vicare_cost >= 0),
    outcome TEXT NOT NULL CHECK (outcome IN ('shadow_noop', 'ok', 'in_flight_skipped', 'error', 'timeout', 'skipped_quota', 'suspended_watchdog')),
    reason TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_action_log_date_vicare
    ON action_log(paris_date, vicare_cost);
CREATE INDEX IF NOT EXISTS idx_action_log_ts ON action_log(ts_ms);

CREATE TABLE IF NOT EXISTS shadow_diff_log (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    ts_ms INTEGER NOT NULL,
    subject TEXT NOT NULL,
    rust_value TEXT,
    ha_live_value TEXT,
    diverged INTEGER NOT NULL CHECK (diverged IN (0, 1)),
    reason TEXT
);
CREATE INDEX IF NOT EXISTS idx_shadow_diff_ts
    ON shadow_diff_log(ts_ms, diverged);
