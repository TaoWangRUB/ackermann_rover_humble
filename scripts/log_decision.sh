#!/usr/bin/env bash
# Append one row to a task's decision log (CLAUDE.md "Long runs").
#
# Usage:
#   ./scripts/log_decision.sh TASK PHASE DECISION WHY EVIDENCE RESULT
#   ./scripts/log_decision.sh agent-autonomy build "split lint lists" \
#       "clean dirs gate, the rest advises" artifacts/ai/agent-autonomy/lint_measure.txt done
#
# Appends one tab-separated row
#   ts  phase  decision  why  evidence  result
# (ts = date -Is) to artifacts/ai/<TASK>/decisions.tsv under the root of the
# MAIN checkout, also when called from a git worktree (the folder is not in
# git; every worktree writes to the same log). Creates the folder and the
# header row when the file is missing. Tabs and newlines inside a field
# become single spaces. Rows are only ever appended: a wrong call gets a new
# row, the old one stays.
#
# TASK must match ^[a-z0-9][a-z0-9_-]*$. Exit code: 0 appended, 2 wrong
# arguments, 1 when the repository root cannot be found.
set -euo pipefail

case "${1:-}" in
    -h|--help) sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
esac
if [[ $# -ne 6 ]]; then
    echo "ERROR: 6 arguments needed: TASK PHASE DECISION WHY EVIDENCE RESULT (got $#; see --help)" >&2
    exit 2
fi
TASK="$1"
if [[ ! "${TASK}" =~ ^[a-z0-9][a-z0-9_-]*$ ]]; then
    echo "ERROR: task name '${TASK}' must match ^[a-z0-9][a-z0-9_-]*\$ (lower case, digits, _ and -)" >&2
    exit 2
fi

# The main checkout: the parent of the common .git directory (in a worktree,
# --git-common-dir points to the main checkout's .git).
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COMMON_DIR="$(git -C "${SCRIPT_DIR}" rev-parse --path-format=absolute --git-common-dir 2>/dev/null)" \
    || { echo "ERROR: ${SCRIPT_DIR} is not inside a git repository" >&2; exit 1; }
ROOT="$(dirname "${COMMON_DIR}")"
DIR="${ROOT}/artifacts/ai/${TASK}"
LOG="${DIR}/decisions.tsv"

# One field: tabs, CR and LF become single spaces.
clean() {
    local v="$1"
    v="${v//$'\t'/ }"
    v="${v//$'\r'/ }"
    v="${v//$'\n'/ }"
    printf '%s' "${v}"
}

mkdir -p "${DIR}"
if [[ ! -s "${LOG}" ]]; then
    printf 'ts\tphase\tdecision\twhy\tevidence\tresult\n' >> "${LOG}"
fi
printf '%s\t%s\t%s\t%s\t%s\t%s\n' "$(date -Is)" "$(clean "$2")" "$(clean "$3")" "$(clean "$4")" \
    "$(clean "$5")" "$(clean "$6")" >> "${LOG}"
echo "${LOG}"
