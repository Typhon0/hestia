#!/usr/bin/env bash
# Local shadow/soak or production launcher; never prints environment values.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

if [[ ! -f "${REPO_ROOT}/.env" ]]; then
    printf 'error: missing environment file: %s\n' "${REPO_ROOT}/.env" >&2
    exit 1
fi

set -a
# shellcheck disable=SC1091
source "${REPO_ROOT}/.env"
set +a

# Local runs must never inherit the system service's /var/lib path.
if [[ -n "${HESTIA_LOCAL_DB:-}" ]]; then
    export HESTIA_SQLITE_PATH="${HESTIA_LOCAL_DB}"
else
    export HESTIA_SQLITE_PATH="${REPO_ROOT}/hestia-shadow.db"
fi

"${REPO_ROOT}/target/release/hestiad" --check-config
exec "${REPO_ROOT}/target/release/hestiad" run
