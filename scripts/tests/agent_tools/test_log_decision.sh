#!/usr/bin/env bash
# Test scripts/log_decision.sh in a temporary git repository with a worktree:
# the header is written once, rows are appended (from the main checkout and
# from the worktree, into the main checkout's log), tabs and newlines inside
# a field become spaces, existing rows are never rewritten, and a bad task
# name or argument count exits 2.
#
# Usage: bash scripts/tests/agent_tools/test_log_decision.sh   (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
SRC="${REPO_DIR}/scripts/log_decision.sh"

T="$(mktemp -d)"
trap 'rm -rf "${T}"' EXIT

# A repository with the script in it, and a worktree of it.
git init -q "${T}/repo"
mkdir -p "${T}/repo/scripts"
cp "${SRC}" "${T}/repo/scripts/log_decision.sh"
git -C "${T}/repo" add scripts
git -C "${T}/repo" -c user.name=t -c user.email=t@t commit -qm init
git -C "${T}/repo" worktree add -q "${T}/repo/.worktrees/wt" -b wt
MAIN="${T}/repo/scripts/log_decision.sh"
WT="${T}/repo/.worktrees/wt/scripts/log_decision.sh"
LOG="${T}/repo/artifacts/ai/task-1/decisions.tsv"

PASSED=0; FAILED=0
ok()  { PASSED=$((PASSED + 1)); echo "  ok:   $*"; }
bad() { FAILED=$((FAILED + 1)); echo "  FAIL: $*"; }
eq()  { if [[ "$2" == "$3" ]]; then ok "$1"; else bad "$1: got '$2', expected '$3'"; fi; }   # eq DESC ACTUAL EXPECTED
row() { sed -n "$1p" "${LOG}"; }
nf()  { row "$1" | awk -F'\t' '{ print NF }'; }

echo "== first row creates the folder and the header"
out="$(bash "${MAIN}" task-1 build "first decision" "because" "a/b.txt" PASS)"
eq "prints the log path" "${out}" "${LOG}"
eq "header row" "$(row 1)" "$(printf 'ts\tphase\tdecision\twhy\tevidence\tresult')"
eq "2 lines" "$(wc -l < "${LOG}")" 2
eq "6 tab-separated fields" "$(nf 2)" 6
ts="$(row 2 | cut -f1)"
if [[ "${ts}" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}[+-][0-9]{2}:[0-9]{2}$ ]]; then ok "ts is date -Is (${ts})"; else bad "ts '${ts}'"; fi
eq "fields in order" "$(row 2 | cut -f2-)" "$(printf 'build\tfirst decision\tbecause\ta/b.txt\tPASS')"
first_row="$(row 2)"

echo "== second row from the worktree goes to the main checkout's log, header not repeated"
out="$(cd "${T}/repo/.worktrees/wt" && bash "${WT}" task-1 test "second" "why 2" "-" FAIL)"
eq "same log path" "${out}" "${LOG}"
eq "no log in the worktree" "$(ls -d "${T}/repo/.worktrees/wt/artifacts" 2>/dev/null || true)" ""
eq "3 lines" "$(wc -l < "${LOG}")" 3
eq "header once" "$(grep -c '^ts' "${LOG}")" 1
eq "first row unchanged" "$(row 2)" "${first_row}"
eq "second row" "$(row 3 | cut -f2-)" "$(printf 'test\tsecond\twhy 2\t-\tFAIL')"

echo "== a field with a tab and a newline becomes one line with spaces"
bash "${MAIN}" task-1 review "$(printf 'a\tb')" "$(printf 'line one\nline two')" "$(printf 'x\r\ny')" ok > /dev/null
eq "4 lines" "$(wc -l < "${LOG}")" 4
eq "still 6 fields" "$(nf 4)" 6
eq "spaces in place of tab and newline" "$(row 4 | cut -f2-)" "$(printf 'review\ta b\tline one line two\tx  y\tok')"
eq "earlier rows unchanged" "$(row 2)" "${first_row}"

echo "== bad task names and argument counts exit 2 and write nothing"
before="$(cat "${LOG}")"
for name in "Task" "../x" "-x" "a b" "" "a/b" "_x"; do
    rc=0; bash "${MAIN}" "${name}" p d w e r > /dev/null 2>&1 || rc=$?
    eq "task name '${name}' -> exit 2" "${rc}" 2
done
rc=0; bash "${MAIN}" task-1 p d w e > /dev/null 2>&1 || rc=$?
eq "5 arguments -> exit 2" "${rc}" 2
rc=0; bash "${MAIN}" task-1 p d w e r extra > /dev/null 2>&1 || rc=$?
eq "7 arguments -> exit 2" "${rc}" 2
eq "log unchanged" "$(cat "${LOG}")" "${before}"
eq "no folder for a bad name" "$(ls "${T}/repo/artifacts/ai")" task-1

echo "== -h prints the header"
eq "help" "$(bash "${MAIN}" -h | head -1)" "Append one row to a task's decision log (CLAUDE.md \"Long runs\")."

echo
echo "test_log_decision: ${PASSED} passed, ${FAILED} failed"
(( FAILED == 0 ))
