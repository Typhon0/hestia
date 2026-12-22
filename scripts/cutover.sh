#!/usr/bin/env bash
# Local-only operator cutover/rollback helper. HA writes require explicit --apply.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
export HESTIA_REPO_ROOT="${REPO_ROOT}"

exec python3 - "$@" <<'PY'
import argparse
import json
import os
from pathlib import Path
import re
import sqlite3
import subprocess
import sys
import urllib.error
import urllib.parse
import urllib.request

DOMAINS = {
    "gas_factor": (
        "automation.gazpar_memorisation_facteur_conversion_pcs",
        "automation.gaz_alerte_surconsommation_en_absence_20_kwh",
        "automation.gaz_alerte_surconsommation_ou_derive_ecs",
        "automation.vitrocrossal_alerte_court_cycle",
    ),
    "curve": (
        "automation.loi_d_eau_auto_tuning_dynamique",
        "automation.loi_d_eau_auto_calibration_pente_grand_froid",
    ),
    "ecs": (
        "automation.ecs_activation_plage_soir_19h",
        "automation.ecs_extinction_plage_nuit_jour_23h",
        "automation.ecs_rattrapage_matinal_de_secours",
        "automation.ecs_retablissement_au_retour_domicile",
        "automation.ecs_synchronisation_consigne_au_demarrage",
        "automation.ecs_alerte_defaut_de_chauffe",
        "automation.cycle_anti_legionelle_hebdomadaire_ecs",
        "automation.hot_water_boost_end",
    ),
    "aeration": (
        "automation.detection_aeration_chambre",
        "automation.detection_aeration_salon",
    ),
    "heating": (
        "automation.gestion_chauffage_intelligente_vicare",
        "automation.chauffage_activation_absence_prolongee_forcee",
        "automation.chauffage_fin_absence_prolongee_forcee",
        "automation.chauffage_enregistrement_heure_depart",
        "automation.chauffage_enregistrement_heure_retour",
        "automation.chauffage_prechauffage_anticipe_avant_retour",
        "automation.chauffage_alerte_sondes_d_ambiance_indisponibles",
    ),
    "trv": (
        "automation.synchronisation_sonde_externe_vanne_chambre",
        "automation.alerte_batterie_et_anomalie_vanne_chambre",
        "automation.securite_detection_radiateur_chambre_bloque",
        "automation.securite_auto_rattrapage_vanne_chambre_cycle_5_25degc",
        "automation.securite_rearmement_radiateur_chambre",
    ),
    "mirror": (),
}
HESTIA_HELPERS = (
    "input_datetime.hestia_heartbeat",
    "input_boolean.hestia_watchdog_active",
    "input_boolean.hestia_degraded_mode",
    "input_boolean.hestia_takeover_active",
    "script.hot_water_boost_cancel",
    "script.rearm_trv_lock",
)
STATUS_SCRIPTS = (
    "script.hot_water_boost_1h",
    "script.boost_eau_chaude_2_douches",
)
KNOWN_ORPHANS = (
    "sensor.vitrocrossal_heures_bruleur_jour_2",
    "sensor.gaz_kwh_bruleur_live_jour",
    "sensor.vitrocrossal_energie_gaz_cumulee",
)
DEGRADED_ENTITY = "input_boolean.hestia_degraded_mode"
SHADOW_MARKER = "hestia_shadow_"
HESTIA_DUPLICATE_PREFIXES = (
    "hestia_",
    "hestia_shadow_",
    "vitrocrossal_",
    "gaz_",
    "heating_",
    "chauffage_",
    "consigne_chauffage_",
    "chute_temperature_",
    "vanne_chambre_",
    "securite_vanne_",
    "regime_loi_d_eau",
    "statut_chauffage_",
    "temperature_exterieure_",
    "hot_water_boost",
)
MIN_SHADOW_SPAN_MS = 72 * 60 * 60 * 1000
HTTP_TIMEOUT_S = 15
LOCAL_TIMEOUT_S = 30
EPISODE_SUMMARY = re.compile(
    r"(?m)^(\d+) rows, (\d+) divergences, (\d+) transient episodes, (\d+) persistent episodes$"
)

if sum(len(entities) for entities in DOMAINS.values()) != 28:
    raise RuntimeError("invalid cutover automation map")


class CutoverError(Exception):
    """An operator-safe error whose message never contains credential values."""


def read_env_file(path):
    values = {}
    if not path.is_file():
        return values
    for line_number, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[len("export "):].lstrip()
        if "=" not in line:
            raise CutoverError(f"invalid .env syntax at line {line_number}")
        key, value = line.split("=", 1)
        key = key.strip()
        if not key or not all(character.isalnum() or character == "_" for character in key):
            raise CutoverError(f"invalid .env key at line {line_number}")
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in {"'", '"'}:
            value = value[1:-1]
        values[key] = value
    return values


def load_environment(repo_root):
    file_values = read_env_file(repo_root / ".env")
    # Match run_local.sh: values sourced from .env override the process env.
    merged = dict(os.environ)
    merged.update(file_values)
    return merged, file_values


def child_environment(file_values, sqlite_path):
    child = os.environ.copy()
    child.update(file_values)
    child["HESTIA_SQLITE_PATH"] = str(sqlite_path)
    return child


def shadow_db_path(environment, repo_root):
    local = environment.get("HESTIA_LOCAL_DB", "").strip()
    if local:
        return Path(local)
    # Preflight always evaluates the same local shadow DB as run_local.sh;
    # HESTIA_SQLITE_PATH is set only for the child process after selection.
    return repo_root / "hestia-shadow.db"


class HaClient:
    def __init__(self, base_url, token):
        parsed = urllib.parse.urlsplit(base_url)
        if (
            parsed.scheme not in {"http", "https"}
            or not parsed.netloc
            or parsed.username is not None
            or parsed.password is not None
        ):
            raise CutoverError("HA_URL must be an http(s) URL without embedded credentials")
        if not token:
            raise CutoverError("HA_TOKEN must be set")
        self.base_url = base_url.rstrip("/")
        self.token = token

    def request(self, method, path, payload=None):
        body = None if payload is None else json.dumps(payload).encode("utf-8")
        request = urllib.request.Request(
            f"{self.base_url}{path}",
            data=body,
            method=method,
            headers={
                "Authorization": f"Bearer {self.token}",
                "Accept": "application/json",
                "Content-Type": "application/json",
            },
        )
        try:
            with urllib.request.urlopen(request, timeout=HTTP_TIMEOUT_S) as response:
                raw = response.read()
        except urllib.error.HTTPError as error:
            raise CutoverError(f"HA HTTP {error.code} for {method} {path}") from None
        except (urllib.error.URLError, TimeoutError, OSError):
            raise CutoverError(f"HA connection failure for {method} {path}") from None
        if not raw:
            return None
        try:
            return json.loads(raw)
        except (json.JSONDecodeError, UnicodeDecodeError):
            raise CutoverError(f"HA returned invalid JSON for {method} {path}") from None

    def get_states(self):
        payload = self.request("GET", "/api/states")
        if not isinstance(payload, list):
            raise CutoverError("HA returned an invalid state list")
        states = {}
        for item in payload:
            if not isinstance(item, dict):
                raise CutoverError("HA returned an invalid state entry")
            entity_id = item.get("entity_id")
            state = item.get("state")
            if not isinstance(entity_id, str) or not isinstance(state, str):
                raise CutoverError("HA returned an invalid state entry")
            if entity_id in states:
                raise CutoverError("HA returned duplicate entity IDs")
            states[entity_id] = state
        return states

    def set_automation(self, entity_id, target_state):
        service = "turn_off" if target_state == "off" else "turn_on"
        self.request(
            "POST",
            f"/api/services/automation/{service}",
            {"entity_id": entity_id},
        )


def client_from_environment(environment):
    return HaClient(environment.get("HA_URL", ""), environment.get("HA_TOKEN", ""))


def shadow_collisions(states):
    collisions = []
    for shadow in sorted(states):
        if SHADOW_MARKER not in shadow:
            continue
        canonical = shadow.replace(SHADOW_MARKER, "", 1)
        if canonical != shadow and canonical in states:
            collisions.append((shadow, canonical))
    return collisions


def unexpected_duplicate_entities(states):
    shadow_canonicals = {
        entity.replace(SHADOW_MARKER, "", 1)
        for entity in states
        if entity.split(".", 1)[-1].startswith(SHADOW_MARKER)
    }
    return sorted(
        entity
        for entity in states
        if entity.endswith("_2")
        and entity not in KNOWN_ORPHANS
        and (
            entity.split(".", 1)[-1].startswith(HESTIA_DUPLICATE_PREFIXES)
            or entity[:-2] in shadow_canonicals
        )
    )


def collision_count(states):
    pairs = shadow_collisions(states)
    paired_entities = {entity for pair in pairs for entity in pair}
    orphans = sum(
        entity in states and entity not in paired_entities
        for entity in KNOWN_ORPHANS
    )
    unexpected = set(unexpected_duplicate_entities(states)) - paired_entities
    return len(pairs) + orphans + len(unexpected)


def state_text(states, entity_id):
    if entity_id not in states:
        return "missing"
    return f"state={states[entity_id]}"


def command_status(client, environment):
    states = client.get_states()
    for domain, entities in DOMAINS.items():
        print(f"\n[{domain}]")
        if not entities:
            print("no automations")
        for entity_id in entities:
            print(f"{entity_id}: {state_text(states, entity_id)}")
    print("\n[helpers]")
    for entity_id in HESTIA_HELPERS + STATUS_SCRIPTS:
        print(f"{entity_id}: {state_text(states, entity_id)}")
    discord = "set" if environment.get("DISCORD_WEBHOOK_URL", "").strip() else "unset"
    print(f"DISCORD_WEBHOOK_URL: {discord}")
    print(f"*_2 entities: {sum(entity.endswith('_2') for entity in states)}")
    print(f"unexpected Hestia *_2 entities: {len(unexpected_duplicate_entities(states))}")
    print(f"collision count: {collision_count(states)}")
    return 0


def command_collisions(client):
    states = client.get_states()
    for shadow, canonical in shadow_collisions(states):
        print(f"{shadow} -> {canonical}")
    for entity_id in KNOWN_ORPHANS:
        presence = "present" if entity_id in states else "absent"
        print(f"orphan/legacy: {entity_id} ({presence})")
    for entity_id in unexpected_duplicate_entities(states):
        print(f"unexpected Hestia *_2: {entity_id}")
    print(f"collision count: {collision_count(states)}")
    return 0


def select_automations(raw_domains):
    raw_domains = raw_domains.strip()
    if raw_domains == "all":
        requested = set(DOMAINS)
    else:
        requested = {domain.strip() for domain in raw_domains.split(",") if domain.strip()}
    unknown = sorted(requested - set(DOMAINS))
    if unknown or not requested:
        raise CutoverError(f"unknown control domain(s): {', '.join(unknown) or '(empty)'}")
    return [
        (domain, entity_id)
        for domain, entities in DOMAINS.items()
        if domain in requested
        for entity_id in entities
    ]


def print_change_plan(selected, target_state, apply):
    service = "turn_off" if target_state == "off" else "turn_on"
    mode = "APPLY" if apply else "DRY-RUN"
    print(f"{mode}: automation/{service} ({len(selected)} automations)")
    for domain, entity_id in selected:
        print(f"{domain}: {entity_id}")


def command_change(client, selected, target_state, apply, force=False):
    if not selected:
        print_change_plan(selected, target_state, apply)
        if apply:
            print(f"confirmed {target_state}: 0")
        return 0
    if not apply:
        print_change_plan(selected, target_state, False)
        return 0

    if target_state == "on":
        degraded = client.get_states().get(DEGRADED_ENTITY, "missing")
        if degraded == "on" and not force:
            raise CutoverError(
                "refusing enable while input_boolean.hestia_degraded_mode == on; use --force"
            )
        if degraded == "on":
            print("warning: degraded_mode=on; --force overrides the enable guardrail")

    print_change_plan(selected, target_state, True)
    for _domain, entity_id in selected:
        client.set_automation(entity_id, target_state)
    states = client.get_states()
    failed = [
        entity_id
        for _domain, entity_id in selected
        if states.get(entity_id) != target_state
    ]
    if failed:
        raise CutoverError(f"confirmation failed for: {', '.join(failed)}")
    print(f"confirmed {target_state}: {len(selected)}")
    return 0


def execute_local(command, environment):
    try:
        return subprocess.run(
            command,
            env=environment,
            capture_output=True,
            text=True,
            timeout=LOCAL_TIMEOUT_S,
            check=False,
        )
    except subprocess.TimeoutExpired:
        raise CutoverError("local command timed out") from None
    except OSError:
        raise CutoverError("local command could not be executed") from None


def record_check(results, passed, label):
    results.append(passed)
    print(f"[{'PASS' if passed else 'FAIL'}] {label}")


def shadow_span_ms(database):
    """Soak span across every populated history table.

    A clean 72 h shadow soak with ZERO divergences writes no shadow_diff_log
    row, so the span must come from real activity: temp_samples primarily,
    combined with action_log and shadow_diff_log via MIN/MAX across whichever
    tables are populated. Read-only SQLite URI (?mode=ro) throughout.
    """
    if not database.is_file():
        raise CutoverError("shadow DB is missing")
    try:
        connection = sqlite3.connect(f"{database.resolve().as_uri()}?mode=ro", uri=True)
        try:
            tables = {
                row[0]
                for row in connection.execute(
                    "SELECT name FROM sqlite_master WHERE type = 'table'"
                )
            }
            bounds = []
            for table in ("temp_samples", "action_log", "shadow_diff_log"):
                if table not in tables:
                    continue
                row = connection.execute(
                    f"SELECT MIN(ts_ms), MAX(ts_ms) FROM {table}"
                ).fetchone()
                if row is not None and row[0] is not None and row[1] is not None:
                    bounds.append((row[0], row[1]))
        finally:
            connection.close()
    except sqlite3.Error:
        raise CutoverError("shadow DB or history tables are unreadable") from None
    if not bounds:
        raise CutoverError("shadow DB has no history")
    return max(high for _, high in bounds) - min(low for low, _ in bounds)


def persistent_episode_count(binary, environment):
    result = execute_local([str(binary), "report-shadow"], environment)
    if result.returncode != 0:
        raise CutoverError(f"report-shadow exited {result.returncode}")
    matches = list(EPISODE_SUMMARY.finditer(result.stdout))
    if not matches:
        raise CutoverError("report-shadow episode summary is missing")
    return int(matches[-1].group(4))


def command_preflight(repo_root, environment, file_values):
    results = []
    database = shadow_db_path(environment, repo_root)
    child_env = child_environment(file_values, database)
    binary = repo_root / "target/release/hestiad"

    if not binary.is_file() or not os.access(binary, os.X_OK):
        record_check(results, False, "1. target/release/hestiad exists and is executable")
    else:
        try:
            result = execute_local([str(binary), "--check-config"], child_env)
            record_check(
                results,
                result.returncode == 0,
                f"1. target/release/hestiad --check-config (exit {result.returncode})",
            )
        except CutoverError as error:
            record_check(results, False, f"1. target/release/hestiad --check-config ({error})")

    discord_set = bool(environment.get("DISCORD_WEBHOOK_URL", "").strip())
    record_check(results, discord_set, "2. DISCORD_WEBHOOK_URL is non-empty")

    states = None
    states_error = ""
    try:
        states = client_from_environment(environment).get_states()
    except CutoverError as error:
        states_error = str(error)

    if states is None:
        record_check(results, False, f"3. all 6 Hestia helpers/scripts exist ({states_error})")
        record_check(results, False, f"4. {DEGRADED_ENTITY} == off ({states_error})")
    else:
        missing = [entity for entity in HESTIA_HELPERS if entity not in states]
        suffix = f" missing: {', '.join(missing)}" if missing else ""
        record_check(results, not missing, f"3. all 6 Hestia helpers/scripts exist{suffix}")
        degraded = states.get(DEGRADED_ENTITY, "missing")
        record_check(
            results,
            degraded == "off",
            f"4. {DEGRADED_ENTITY} == off (actual: {degraded})",
        )

    try:
        span_ms = shadow_span_ms(database)
        span_h = span_ms / 3_600_000
        record_check(
            results,
            span_ms >= MIN_SHADOW_SPAN_MS,
            f"5. shadow DB spans >= 72 h (actual: {span_h:.1f} h; {database})",
        )
    except CutoverError as error:
        record_check(results, False, f"5. shadow DB spans >= 72 h ({error})")

    if not database.is_file():
        record_check(results, False, "6. hestiad report-shadow reports 0 persistent episodes (DB missing)")
    else:
        try:
            persistent = persistent_episode_count(binary, child_env)
            record_check(
                results,
                persistent == 0,
                f"6. hestiad report-shadow reports 0 persistent episodes (actual: {persistent})",
            )
        except CutoverError as error:
            record_check(results, False, f"6. hestiad report-shadow reports 0 persistent episodes ({error})")

    if states is None:
        record_check(results, False, f"7. no unexpected Hestia *_2 entities ({states_error})")
        print("note: collision count: unavailable")
    else:
        unexpected = unexpected_duplicate_entities(states)
        suffix = f" found: {', '.join(unexpected)}" if unexpected else ""
        record_check(results, not unexpected, f"7. no unexpected Hestia *_2 entities{suffix}")
        prefix = environment.get("HESTIA_PUBLISH_SHADOW_PREFIX", "").strip().lower() == "true"
        print(f"note: collision count: {collision_count(states)} (HESTIA_PUBLISH_SHADOW_PREFIX={str(prefix).lower()})")

    return 0 if all(results) else 1


def build_parser():
    parser = argparse.ArgumentParser(prog="cutover.sh")
    subcommands = parser.add_subparsers(dest="command", required=True)
    subcommands.add_parser("status")
    subcommands.add_parser("collisions")
    subcommands.add_parser("preflight")
    for command in ("disable", "enable"):
        subparser = subcommands.add_parser(command)
        subparser.add_argument("--domains", required=True)
        subparser.add_argument("--apply", action="store_true")
        if command == "enable":
            subparser.add_argument("--force", action="store_true")
    return parser


def main():
    args = build_parser().parse_args()
    raw_root = os.environ.get("HESTIA_REPO_ROOT", "")
    if not raw_root:
        raise CutoverError("repository root is unavailable")
    repo_root = Path(raw_root).resolve()
    if not repo_root.is_dir():
        raise CutoverError("repository root is unavailable")
    environment, file_values = load_environment(repo_root)

    if args.command == "preflight":
        return command_preflight(repo_root, environment, file_values)
    if args.command in {"disable", "enable"}:
        selected = select_automations(args.domains)
        target_state = "off" if args.command == "disable" else "on"
        force = args.command == "enable" and args.force
        if not args.apply:
            return command_change(None, selected, target_state, False, force)
        client = client_from_environment(environment)
        return command_change(client, selected, target_state, True, force)

    client = client_from_environment(environment)
    if args.command == "status":
        return command_status(client, environment)
    if args.command == "collisions":
        return command_collisions(client)
    raise CutoverError("unsupported command")


try:
    sys.exit(main())
except CutoverError as error:
    print(f"error: {error}", file=sys.stderr)
    sys.exit(2)
except KeyboardInterrupt:
    print("error: interrupted", file=sys.stderr)
    sys.exit(130)
except Exception as error:
    print(f"error: unexpected {type(error).__name__}", file=sys.stderr)
    sys.exit(2)
PY
