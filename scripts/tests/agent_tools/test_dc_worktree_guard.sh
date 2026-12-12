#!/usr/bin/env bash
# Test the worktree guard of scripts/lib/dc.sh: a temporary git repository
# with a linked worktree, each holding a copy of dc.sh, and a fake docker
# first on PATH that logs every call (no real compose command runs).
#   - main checkout: `dcomp up -d ackermann_slam` reaches docker
#   - worktree: `dcomp up`, `create`, `run` and `xdcomp up` do not, return 1
#     and name the main checkout on stderr; `exec`, `ps`, `stop`, `build`
#     reach docker
#   - DC_ALLOW_WORKTREE=1 lets `up` through from the worktree
#   - a directory that is no git repository, and a machine without git, are
#     not guarded
# Every call sources dc.sh in a fresh bash under set -euo pipefail, as the
# scripts under scripts/ do; sourcing twice stays a no-op.
#
# Usage: bash scripts/tests/agent_tools/test_dc_worktree_guard.sh   (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
DC_SRC="${REPO_DIR}/scripts/lib/dc.sh"

T="$(mktemp -d)"
trap 'rm -rf "${T}"' EXIT
mkdir -p "${T}/bin"
cat > "${T}/bin/docker" <<'EOF'
#!/usr/bin/env bash
[[ "$1 $2" == "compose version" ]] && { echo "Docker Compose version v2.fake"; exit 0; }
echo "docker $*" >> "${FAKE_LOG}"
exit 0
EOF
chmod +x "${T}/bin/docker"

# A tree with scripts/lib/dc.sh and docker/docker-compose.yml.
make_tree() {
    mkdir -p "$1/scripts/lib" "$1/docker"
    cp "${DC_SRC}" "$1/scripts/lib/dc.sh"
    : > "$1/docker/docker-compose.yml"
}
MAIN="${T}/repo"
make_tree "${MAIN}"
git init -q "${MAIN}"
git -C "${MAIN}" add scripts docker
git -C "${MAIN}" -c user.name=t -c user.email=t@t commit -qm init
git -C "${MAIN}" worktree add -q "${MAIN}/.worktrees/wt" -b wt
WT="${MAIN}/.worktrees/wt"
PLAIN="${T}/plain"          # no git repository
make_tree "${PLAIN}"

PASSED=0; FAILED=0
ok()  { PASSED=$((PASSED + 1)); echo "  ok:   $*"; }
bad() { FAILED=$((FAILED + 1)); echo "  FAIL: $*"; }
OUT=""; RC=0
# call TREE "dcomp ARGS..." [ENV=VALUE...]: source the tree's dc.sh (twice) under
# set -euo pipefail and run the command; OUT = stderr+stdout, RC = exit code.
call() {
    local tree="$1" cmd="$2"; shift 2
    : > "${T}/fake.log"
    RC=0
    OUT="$(cd "${tree}" && env PATH="${T}/bin:${PATH}" FAKE_LOG="${T}/fake.log" ROS_DDS_MODE=local "$@" \
        bash -c 'set -euo pipefail; source scripts/lib/dc.sh; source scripts/lib/dc.sh; '"${cmd}"'; echo "after: still running"' 2>&1)" || RC=$?
}
reached()     { if grep -q -- "$1" "${T}/fake.log"; then ok "docker got: $1"; else bad "docker did not get: $1 (log: $(cat "${T}/fake.log"))"; fi; }
not_reached() { if [[ -s "${T}/fake.log" ]]; then bad "docker was called: $(cat "${T}/fake.log")"; else ok "docker not called"; fi; }
expect_rc()   { if [[ "${RC}" == "$1" ]]; then ok "exit ${RC}"; else bad "exit ${RC}, expected $1 (output: ${OUT})"; fi; }
expect_out()  { if grep -Eq -- "$1" <<< "${OUT}"; then ok "output /$1/"; else bad "no output /$1/ in: ${OUT}"; fi; }

echo "== main checkout: up reaches docker"
call "${MAIN}" "dcomp up -d ackermann_slam"
expect_rc 0
reached "compose -f ${MAIN}/docker/docker-compose.yml up -d ackermann_slam"
expect_out '^after: still running$'

echo "== worktree: up, create, run refused with the main checkout named"
for verb in "up -d ackermann_slam" "create ackermann_slam" "run --rm ackermann_slam true"; do
    call "${WT}" "dcomp ${verb}"
    expect_rc 1
    not_reached
    expect_out "^dc.sh: refusing 'compose ${verb%% *}' from the git worktree ${WT}: .*Run it from the main checkout ${MAIN} \\(DC_ALLOW_WORKTREE=1 overrides\\)\\.$"
done
call "${WT}" "xdcomp up -d ackermann_slam"
expect_rc 1
not_reached
expect_out "refusing 'compose up'"

echo "== worktree: a caller that handles the refusal keeps running (set -e callers)"
call "${WT}" "dcomp up -d ackermann_slam || echo handled"
expect_rc 0
expect_out '^handled$'

echo "== worktree: exec, ps, stop, build reach docker"
for verb in "exec -T ackermann_slam true" "ps --services" "stop ackermann_slam" "build ackermann_slam"; do
    call "${WT}" "dcomp ${verb}"
    expect_rc 0
    reached "compose -f ${WT}/docker/docker-compose.yml ${verb}"
done

echo "== worktree: DC_ALLOW_WORKTREE=1 lets up through"
call "${WT}" "dcomp up -d ackermann_slam" DC_ALLOW_WORKTREE=1
expect_rc 0
reached "compose -f ${WT}/docker/docker-compose.yml up -d ackermann_slam"

echo "== worktree: compose global options before up/run do not hide the subcommand"
for args in "--ansi never up -d x" "--profile p up -d x" "-p proj up" "--env-file f run x" "--dry-run up" "--profile=p up -d x"; do
    call "${WT}" "dcomp ${args}"
    expect_rc 1
    not_reached
done
for args in "--ansi never exec x true" "--profile up exec x true"; do
    call "${WT}" "dcomp ${args}"
    expect_rc 0
    reached "compose -f ${WT}/docker/docker-compose.yml ${args}"
done
call "${MAIN}" "dcomp --ansi never up -d x"
expect_rc 0
reached "compose -f ${MAIN}/docker/docker-compose.yml --ansi never up -d x"
call "${WT}" "dcomp --profile p up -d x" DC_ALLOW_WORKTREE=1
expect_rc 0
reached "compose -f ${WT}/docker/docker-compose.yml --profile p up -d x"

echo "== no git repository: not guarded"
call "${PLAIN}" "dcomp up -d ackermann_slam"
expect_rc 0
reached "compose -f ${PLAIN}/docker/docker-compose.yml up -d ackermann_slam"

echo "== no git on PATH (the worktree's dc.sh): not guarded"
mkdir -p "${T}/nogit"
for tool in bash env dirname cat mkdir uname id ip awk; do
    p="$(command -v "${tool}" || true)"; [[ -z "${p}" ]] || ln -sf "${p}" "${T}/nogit/${tool}"
done
: > "${T}/fake.log"; RC=0
OUT="$(cd "${WT}" && env PATH="${T}/bin:${T}/nogit" FAKE_LOG="${T}/fake.log" ROS_DDS_MODE=local \
    bash -c 'set -euo pipefail; source scripts/lib/dc.sh; dcomp up -d ackermann_slam' 2>&1)" || RC=$?
expect_rc 0
reached "compose -f ${WT}/docker/docker-compose.yml up -d ackermann_slam"

echo
echo "test_dc_worktree_guard: ${PASSED} passed, ${FAILED} failed"
(( FAILED == 0 ))
