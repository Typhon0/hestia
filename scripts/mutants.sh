#!/usr/bin/env bash
# Mutation-testing helper around cargo-mutants (Lot 2).
# Docs: docs/operations.md (usage), docs/mutation-baseline.md (score, ratchet).
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

CONFIG="${REPO_ROOT}/.cargo/mutants.toml"
SAFETY_FILES=(
    src/domain/heating.rs
    src/domain/trv.rs
    src/domain/ecs.rs
    src/domain/curve.rs
)

usage() {
    cat <<'EOF'
Mutation-testing helper (cargo-mutants) — Lot 2.

Usage (paths are relative to the repo root):
  scripts/mutants.sh list                       List mutants per file + total (no build)
  scripts/mutants.sh file <path.rs>             Mutate one file (-j 1), results in mutants.out/
  scripts/mutants.sh safety                     Mutate heating/trv/ecs/curve (-j 1)
  scripts/mutants.sh diff [base]                Mutate only lines changed vs base
                                                (default origin/main, fallback HEAD)
  scripts/mutants.sh score [out_dir] [min_pct]  Score results; out_dir may be a glob
                                                (default mutants.out); exit 1 if the
                                                global score is below min_pct

Notes:
  - Local runs are pinned to -j 1: each cargo-mutants worker copies the tree and
    builds its own target/ and this disk has < 10 GB free. CI uses -j 2 per shard.
  - Results land in mutants.out/ (the previous run is rotated to mutants.out.old/);
    mutants.out*/ is gitignored.
  - cargo-mutants exit codes 2 (missed mutants) and 3 (timeouts) are normal during
    triage: they are reported as notes, not script failures. Any other non-zero
    exit code (usage, baseline failure, bad diff, internal error) is propagated.
  - Score formula: (caught + timeout) / (caught + timeout + missed); unviable
    mutants are excluded. Target and ratchet: docs/mutation-baseline.md.
EOF
}

# Print the path of a temporary config that scopes mutation to the given files.
#
# cargo-mutants builds its examine set as the UNION of CLI --file globs and the
# config's examine_globs (cargo-mutants 27.1.0, src/options.rs: build_glob_set
# chains args.file with config.examine_globs), so `-f <path>` cannot narrow the
# scope while .cargo/mutants.toml sets examine_globs. File-scoped runs therefore
# rewrite examine_globs in a temporary copy of the config and pass it via
# --config (which replaces .cargo/mutants.toml entirely). All other settings
# (test args, timeouts, exclude_re) stay sourced from .cargo/mutants.toml.
# Depends on the examine_globs line being a single line in .cargo/mutants.toml.
config_for_files() {
    local tmp globs="" f
    tmp="$(mktemp "${TMPDIR:-/tmp}/hestia-mutants.XXXXXX.toml")"
    for f in "$@"; do
        globs="${globs}${globs:+, }\"${f}\""
    done
    sed "s|^examine_globs = .*|examine_globs = [${globs}]|" "${CONFIG}" > "${tmp}"
    if ! grep -qF "examine_globs = [${globs}]" "${tmp}"; then
        printf 'error: could not rewrite examine_globs in %s (single-line format expected)\n' \
            "${CONFIG}" >&2
        rm -f "${tmp}"
        return 1
    fi
    printf '%s\n' "${tmp}"
}

# Run cargo-mutants, tolerating the exit codes that are normal during triage:
#   0 all caught, 2 missed mutants, 3 timeouts.
# Anything else (1 usage, 4 baseline failed, 5/6 bad diff, 70 internal) propagates.
run_mutants() {
    local rc=0
    cargo mutants "$@" || rc=$?
    case "${rc}" in
        0) ;;
        2) printf 'note: cargo-mutants exit 2 — mutants survived (expected during triage); see mutants.out/missed.txt\n' >&2 ;;
        3) printf 'note: cargo-mutants exit 3 — some mutants timed out (counted as killed); see mutants.out/timeout.txt\n' >&2 ;;
        *) printf 'error: cargo-mutants failed with exit code %d\n' "${rc}" >&2; return "${rc}" ;;
    esac
}

# Run a file-scoped mutation pass over the given files (temporary config rewrite).
run_scoped() {
    local cfg rc=0
    cfg="$(config_for_files "$@")"
    run_mutants --config "${cfg}" -j 1 --no-shuffle || rc=$?
    rm -f "${cfg}"
    return "${rc}"
}

cmd_list() {
    local tmp total
    tmp="$(mktemp "${TMPDIR:-/tmp}/hestia-mutants-list.XXXXXX")"
    cargo mutants --list > "${tmp}"
    printf 'Mutants per file (scope: examine_globs in .cargo/mutants.toml):\n\n'
    # Mutant lines look like: path:line:col: description — count only those.
    awk -F: 'NF >= 3 && $2 ~ /^[0-9]+$/ && $3 ~ /^[0-9]+$/ { count[$1]++ }
             END { for (f in count) printf "%5d  %s\n", count[f], f }' "${tmp}" | sort -k2
    total="$(awk -F: 'NF >= 3 && $2 ~ /^[0-9]+$/ && $3 ~ /^[0-9]+$/ { n++ } END { print n + 0 }' "${tmp}")"
    printf '\n%5d  TOTAL\n' "${total}"
    rm -f "${tmp}"
}

cmd_file() {
    local path="${1:-}"
    if [[ -z "${path}" || ! -f "${path}" ]]; then
        printf 'usage: scripts/mutants.sh file <path.rs>  (file must exist, relative to repo root)\n' >&2
        return 2
    fi
    printf 'Scope: %s\n' "${path}" >&2
    run_scoped "${path}"
}

cmd_safety() {
    printf 'Scope: %s\n' "${SAFETY_FILES[*]}" >&2
    run_scoped "${SAFETY_FILES[@]}"
}

cmd_diff() {
    local base="${1:-origin/main}"
    if ! git rev-parse --verify --quiet "${base}^{commit}" > /dev/null 2>&1; then
        printf 'note: %s not found — falling back to HEAD (uncommitted changes only)\n' "${base}" >&2
        base="HEAD"
    fi
    local patch rc=0
    patch="$(mktemp "${TMPDIR:-/tmp}/hestia-mutants-diff.XXXXXX.patch")"
    # Diff the working tree against the base so the patch new text always matches
    # the source tree (cargo-mutants --in-diff validates this).
    git diff --find-renames "${base}" -- '*.rs' > "${patch}"
    if [[ ! -s "${patch}" ]]; then
        printf 'error: no Rust changes vs %s — nothing to mutate\n' "${base}" >&2
        rm -f "${patch}"
        return 1
    fi
    printf 'Scope: lines changed vs %s\n' "${base}" >&2
    run_mutants -j 1 --no-shuffle --in-diff "${patch}" || rc=$?
    rm -f "${patch}"
    return "${rc}"
}

cmd_score() {
    local out_spec="${1:-mutants.out}"
    local min_pct="${2:-}"

    if [[ -n "${min_pct}" && ! "${min_pct}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        printf 'error: min_pct must be a number, got: %s\n' "${min_pct}" >&2
        return 2
    fi

    # Resolve result directories; out_spec may be a glob (e.g. 'mutants.out-*')
    # to merge several runs or CI shards.
    local dirs=() d
    for d in ${out_spec}; do # shellcheck disable=SC2086 (intentional glob expansion)
        [[ -d "${d}" ]] || continue
        # `cargo mutants --output DIR` writes results into DIR/mutants.out/;
        # accept both that layout and a flat results directory.
        if [[ ! -f "${d}/caught.txt" && -d "${d}/mutants.out" ]]; then
            d="${d}/mutants.out"
        fi
        dirs+=("${d}")
    done
    if [[ ${#dirs[@]} -eq 0 ]]; then
        printf 'error: no results directory matches: %s\n' "${out_spec}" >&2
        return 2
    fi

    local categories=(caught missed timeout unviable)
    declare -A counts=()
    local c line file key
    local total=0
    for d in "${dirs[@]}"; do
        for c in "${categories[@]}"; do
            [[ -f "${d}/${c}.txt" ]] || continue
            while IFS= read -r line || [[ -n "${line}" ]]; do
                [[ -n "${line}" ]] || continue
                file="${line%%:*}"
                key="${file},${c}"
                counts["${key}"]=$(( ${counts["${key}"]:-0} + 1 ))
                total=$(( total + 1 ))
            done < "${d}/${c}.txt"
        done
    done

    if [[ ${total} -eq 0 ]]; then
        printf 'error: no mutant outcomes found in: %s\n' "${dirs[*]}" >&2
        return 2
    fi

    declare -A seen=()
    local files=()
    for key in "${!counts[@]}"; do
        file="${key%,*}"
        if [[ -z "${seen["${file}"]:-}" ]]; then
            seen["${file}"]=1
            files+=("${file}")
        fi
    done

    printf 'Mutation score — results:'
    printf ' %s' "${dirs[@]}"
    printf '\n\n'
    printf '| file | caught | missed | timeout | unviable | killed | viable | score |\n'
    printf '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n'

    local g_caught=0 g_missed=0 g_timeout=0 g_unviable=0
    local fc fm ft fu fkilled fviable fscore
    while IFS= read -r file; do
        [[ -n "${file}" ]] || continue
        fc=${counts["${file},caught"]:-0}
        fm=${counts["${file},missed"]:-0}
        ft=${counts["${file},timeout"]:-0}
        fu=${counts["${file},unviable"]:-0}
        fkilled=$(( fc + ft ))
        fviable=$(( fkilled + fm ))
        if [[ ${fviable} -gt 0 ]]; then
            fscore="$(awk -v k="${fkilled}" -v v="${fviable}" 'BEGIN { printf "%.1f%%", 100 * k / v }')"
        else
            fscore='n/a'
        fi
        printf '| %s | %d | %d | %d | %d | %d | %d | %s |\n' \
            "${file}" "${fc}" "${fm}" "${ft}" "${fu}" "${fkilled}" "${fviable}" "${fscore}"
        g_caught=$(( g_caught + fc ))
        g_missed=$(( g_missed + fm ))
        g_timeout=$(( g_timeout + ft ))
        g_unviable=$(( g_unviable + fu ))
    done < <(printf '%s\n' "${files[@]}" | sort)

    local g_killed=$(( g_caught + g_timeout ))
    local g_viable=$(( g_killed + g_missed ))
    local g_score='n/a'
    if [[ ${g_viable} -gt 0 ]]; then
        g_score="$(awk -v k="${g_killed}" -v v="${g_viable}" 'BEGIN { printf "%.1f%%", 100 * k / v }')"
    fi
    printf '| **GLOBAL** | %d | %d | %d | %d | %d | %d | %s |\n' \
        "${g_caught}" "${g_missed}" "${g_timeout}" "${g_unviable}" "${g_killed}" "${g_viable}" "${g_score}"
    printf '\nFormula: score = (caught + timeout) / (caught + timeout + missed); unviable excluded.\n'
    printf 'Totals: %d mutant outcomes read, %d unviable excluded from scoring.\n' "${total}" "${g_unviable}"

    if [[ ${g_viable} -eq 0 ]]; then
        printf 'error: no viable mutants found — nothing to score\n' >&2
        return 2
    fi

    if [[ -n "${min_pct}" ]]; then
        local g_score_num
        g_score_num="$(awk -v k="${g_killed}" -v v="${g_viable}" 'BEGIN { printf "%.4f", 100 * k / v }')"
        if awk -v s="${g_score_num}" -v min="${min_pct}" 'BEGIN { exit !(s < min) }'; then
            printf 'FAIL: global score %s%% is below the minimum %s%%\n' "${g_score_num}" "${min_pct}"
            return 1
        fi
        printf 'PASS: global score %s%% >= minimum %s%%\n' "${g_score_num}" "${min_pct}"
    fi
}

main() {
    local cmd="${1:-}"
    case "${cmd}" in
        list)        cmd_list ;;
        file)        cmd_file "${2:-}" ;;
        safety)      cmd_safety ;;
        diff)        cmd_diff "${2:-}" ;;
        score)       cmd_score "${2:-}" "${3:-}" ;;
        -h|--help|help) usage ;;
        '')
            usage >&2
            return 2
            ;;
        *)
            printf 'error: unknown command: %s\n\n' "${cmd}" >&2
            usage >&2
            return 2
            ;;
    esac
}
main "$@"
