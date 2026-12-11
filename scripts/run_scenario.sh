#!/usr/bin/env bash
# Run driving scenarios (package driving_scenarios) in a simulator session.
#
# Usage (from host, dev container running):
#   ./scripts/run_scenario.sh lane_keep_lap               # a scenario of the package
#   ./scripts/run_scenario.sh path/to/my_scenario.yaml    # a scenario file in this repository
#   ./scripts/run_scenario.sh --all                       # every scenario of the package
#   ./scripts/run_scenario.sh stop_for_box --fresh --stop-after
#
# Options:
#   --fresh        a session that does not fit the scenario, or that is not
#                  ready, is stopped and one that fits is started (default:
#                  say what is wrong and run nothing). A ready session that
#                  fits is used as it is.
#   --stop-after   stop the session at the end (scripts/stop_sim_session.sh)
#   --all          every scenario of the package in name order, with one line
#                  per scenario at the end
#   --domain N     ROS domain of the session (default 78)
#
# Per scenario:
#   1. What it needs from a session (course, init place, lane controller,
#      markers, speed profile, lane borrow): run_scenario --describe in the
#      container.
#   2. The session on the domain, from the session.env that
#      start_sim_session.sh writes once the session is ready:
#      - none runs: start one that fits: start_sim_session.sh --course C
#        --start P --course-start place:P --course-markers off (on when the
#        scenario asks for markers) [--lane-controller as asked]
#        [--rover-speed when the scenario's speed profile is rover; the
#        simulator's profile, the start script's default, for sim and any]
#        [--lane-borrow when the scenario's lane_borrow is true; the start
#        script's default, no lane borrowing, for false and any],
#        where P is the scenario's init place (the course's start place when
#        the init names none);
#      - one that does not fit the scenario's session: block: say what
#        differs and run nothing (with --fresh: restart it);
#      - one that is not ready (its start has not finished or failed, or its
#        simulation has ended): say so and run nothing (with --fresh:
#        restart it).
#   3. The runner in the container, in the session's ROS domain and Gazebo
#      partition. Ctrl-C or SIGTERM goes on to the runner: it cancels the
#      goal, disarms, waits for PX4 to report disarmed and writes its
#      result. No further scenario starts after that.
#      The session's PX4 drive mode (DRIVE_MODE in session.env; start_sim_session.sh
#      --drive-mode, default speed_rate) is not a fit criterion: the run takes the
#      session's, and its result names it (result.json drive_mode).
#   4. The result (result.json, samples.csv) is copied from the container's
#      /tmp/driving_scenarios/ to
#      ${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/scenarios/ (kept when a
#      session starts again).
#   5. With --all, a scenario PX4 could not run (result.json px4_failure: a
#      health failure while armed, a drive that did not respond, arming
#      refused) would leave the rest to fail the same way: the first time the
#      session is restarted as --fresh does; the second time the run stops
#      (exit 3) and the session stays up for a look, unless --stop-after.
#   6. After a run a PX4 watch stopped, when the runner could not take PX4's
#      thread backtrace itself (the kernel refuses ptrace to the container's
#      user), gdb takes it as the container's root into the result folder
#      (px4_threads_bt_root.txt), before any restart of the session.
#
# Exit code: the worst verdict: 0 PASS, 1 FAIL, 2 ABORTED, 3 NOT RUN (also
# for wrong arguments, when no fitting session could be used or started, and
# after a second PX4 failure in --all). The runner refuses to run without
# Gazebo's pose feed: it runs in the simulator only.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/dc.sh"

NOT_RUN=3
FRESH=false
STOP_AFTER=false
ALL=false
DOMAIN="78"
TARGET=""

usage() { echo "ERROR: $*" >&2; exit "${NOT_RUN}"; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --fresh)      FRESH=true; shift ;;
        --stop-after) STOP_AFTER=true; shift ;;
        --all)        ALL=true; shift ;;
        --domain)     [[ $# -ge 2 && -n "$2" ]] || usage "--domain needs a value"
                      DOMAIN="$2"; shift 2 ;;
        --domain=*)   DOMAIN="${1#--domain=}"; shift ;;
        -h|--help)    sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        -*)           usage "unknown option $1 (see --help)" ;;
        *)            [[ -z "${TARGET}" ]] || usage "one scenario at a time, or --all"
                      TARGET="$1"; shift ;;
    esac
done
[[ "${DOMAIN}" =~ ^[0-9]+$ && "${DOMAIN}" -le 232 ]] || usage "--domain must be 0..232"
[[ "${DOMAIN}" != "0" ]] || usage "domain 0 is the real rover's; pick another"
if ${ALL}; then
    [[ -z "${TARGET}" ]] || usage "--all runs every scenario of the package: give no name"
else
    [[ -n "${TARGET}" ]] || usage "give a scenario name or file, or --all (see --help)"
fi

NAME="sim_session_${DOMAIN}"
STATE_DIR="${XDG_RUNTIME_DIR:-/tmp}/${NAME}"
SESSION_ENV_FILE="${STATE_DIR}/session.env"
CT_SESSION_ENV_FILE="/tmp/${NAME}/session.env"   # the container's copy
CT_RESULTS="/tmp/driving_scenarios"                # in the container
# Exec only, as in start_sim_session.sh: compose `up` is never called here.
export ROS_DDS_MODE=local
DC_EXEC_ENV=""
ROS_PREFIX='source /opt/ros/${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash;'

log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
# A command in the container without the session's environment (no ROS traffic).
in_ct() {
    dcomp exec -T ackermann_slam bash -c "${ROS_PREFIX} $1"
}
# PIDs of the session's processes (environment marker; the container shares
# the host's process list), as stop_sim_session.sh finds them.
session_pids() {
    # grep exits 2 for the environ files of other users' processes: not an error here.
    { grep -lsz -x "SIM_SESSION=${NAME}" /proc/[0-9]*/environ 2>/dev/null || true; } \
        | sed -n 's|^/proc/\([0-9]*\)/environ$|\1|p' | sort -n
}

# ── the scenario ───────────────────────────────────────────────────────
SCENARIO_KEYS="SCENARIO_NAME SCENARIO_COURSE SCENARIO_INIT_PLACE SCENARIO_START_PLACE"
SCENARIO_KEYS+=" SCENARIO_LANE_CONTROLLER SCENARIO_COURSE_MARKERS SCENARIO_SPEED_PROFILE"
SCENARIO_KEYS+=" SCENARIO_LANE_BORROW"
# What the scenario needs from a session (the SCENARIO_* variables, from the
# runner's --describe) and its name or file as the container sees it
# (CT_TARGET).
describe_scenario() {
    local target="$1" out key value host_path
    for key in ${SCENARIO_KEYS}; do printf -v "${key}" '%s' ""; done
    if [[ "${target}" == */* || -f "${target}" ]]; then
        host_path="$(realpath -e "${target}" 2>/dev/null)" || { log "no scenario file ${target}"; return 1; }
        if [[ "${host_path}" != "${PROJECT_DIR}/"* ]]; then
            log "the scenario file must be inside ${PROJECT_DIR} (the container sees only that)"
            return 1
        fi
        CT_TARGET="/workspace/${host_path#"${PROJECT_DIR}/"}"
    else
        CT_TARGET="${target}"
    fi
    if ! out="$(in_ct "python3 -m driving_scenarios.cli --describe $(printf '%q' "${CT_TARGET}")")"; then
        log "scenario ${target}: cannot be read (the runner's message is above)"
        return 1
    fi
    while IFS='=' read -r key value; do
        [[ " ${SCENARIO_KEYS} " == *" ${key} "* ]] || continue
        # Python's shlex.quote: plain words as they are, anything else in single quotes.
        if [[ "${value}" =~ ^\'(.*)\'$ ]]; then value="${BASH_REMATCH[1]}"; fi
        printf -v "${key}" '%s' "${value}"
    done <<< "${out}"
    if [[ -z "${SCENARIO_NAME}" || -z "${SCENARIO_COURSE}" ]]; then
        log "scenario ${target}: --describe gave no name or course"
        return 1
    fi
    log "scenario ${SCENARIO_NAME}: course ${SCENARIO_COURSE}, init place ${SCENARIO_INIT_PLACE:-none}," \
        "lane controller ${SCENARIO_LANE_CONTROLLER}, markers ${SCENARIO_COURSE_MARKERS}," \
        "speed profile ${SCENARIO_SPEED_PROFILE:-any}, lane borrow ${SCENARIO_LANE_BORROW:-any}"
}

# ── the session ────────────────────────────────────────────────────────
# The session's options as SESS_<KEY> (start_sim_session.sh writes the values
# shell-quoted).
read_session_env() {
    local line
    while IFS= read -r line; do
        [[ "${line}" =~ ^([A-Z][A-Z0-9_]*)=(.*)$ ]] || continue
        eval "SESS_${BASH_REMATCH[1]}=${BASH_REMATCH[2]}"
    done < "${SESSION_ENV_FILE}"
}
# SESSION_STATE: ready; none; unready (its processes or its tmux session run
# but there is no session.env: the start has not finished, or it failed); or
# ended (session.env names a simulation that runs no more while other parts
# still run). SESSION_WHY says it in words.
# shellcheck disable=SC2154  # SESS_* come from session.env
find_session() {
    local running=false
    unset "${!SESS_@}"
    SESSION_WHY=""
    if [[ -n "$(session_pids)" ]] || tmux has-session -t "${NAME}" 2>/dev/null; then
        running=true
    fi
    if [[ -f "${SESSION_ENV_FILE}" ]]; then
        read_session_env
        if [[ "${SESS_LAUNCH_PID:-}" =~ ^[0-9]+$ ]] \
                && grep -qsz -x "SIM_SESSION=${NAME}" "/proc/${SESS_LAUNCH_PID}/environ"; then
            SESSION_STATE=ready
            return 0
        fi
        if ${running}; then
            SESSION_STATE=ended
            SESSION_WHY="its simulation (launch pid ${SESS_LAUNCH_PID:-?}) has ended while other parts still run"
            return 0
        fi
        unset "${!SESS_@}"   # left over from a session that is gone
    fi
    if ${running}; then
        SESSION_STATE=unready
        SESSION_WHY="it runs but has no ${SESSION_ENV_FILE}: its start has not finished, or it failed"
    else
        SESSION_STATE=none
    fi
}
# ── session fit and start (test_lane_borrow.py runs this block on its own)
# What differs between the scenario's needs and the session, one line each
# (the runner checks the same again before it drives).
# shellcheck disable=SC2154  # SESS_* come from session.env
session_misfits() {
    if [[ "${SESS_COURSE_NAME:-}" != "${SCENARIO_COURSE}" ]]; then
        echo "course: the scenario needs ${SCENARIO_COURSE}, the session runs ${SESS_COURSE_NAME:-none}"
    fi
    if [[ "${SCENARIO_LANE_CONTROLLER}" != "any" \
            && "${SESS_LANE_CONTROLLER:-}" != "${SCENARIO_LANE_CONTROLLER}" ]]; then
        echo "lane controller: the scenario needs ${SCENARIO_LANE_CONTROLLER}," \
             "the session runs ${SESS_LANE_CONTROLLER:-?}"
    fi
    if [[ "${SCENARIO_COURSE_MARKERS}" != "any" \
            && "${SESS_COURSE_MARKERS:-}" != "${SCENARIO_COURSE_MARKERS}" ]]; then
        echo "course markers: the scenario needs ${SCENARIO_COURSE_MARKERS}," \
             "the session has ${SESS_COURSE_MARKERS:-?}"
    fi
    if [[ "${SCENARIO_SPEED_PROFILE:-any}" != "any" \
            && "${SESS_SPEED_PROFILE:-}" != "${SCENARIO_SPEED_PROFILE}" ]]; then
        echo "speed profile: the scenario needs ${SCENARIO_SPEED_PROFILE}," \
             "the session runs ${SESS_SPEED_PROFILE:-?}"
    fi
    # A session.env without LANE_BORROW (written before the option existed) fits
    # only a scenario that does not care.
    if [[ "${SCENARIO_LANE_BORROW:-any}" != "any" \
            && "${SESS_LANE_BORROW:-}" != "${SCENARIO_LANE_BORROW}" ]]; then
        echo "lane borrow: the scenario needs ${SCENARIO_LANE_BORROW}," \
             "the session runs ${SESS_LANE_BORROW:-?}"
    fi
}
START_FAILED=false
start_session() {
    local place="${SCENARIO_START_PLACE}" markers="off" args
    if [[ -z "${place}" ]]; then
        log "cannot start a session for ${SCENARIO_NAME}: its init names no place and course" \
            "${SCENARIO_COURSE} has no start place (sim.start)"
        START_FAILED=true
        return 1
    fi
    [[ "${SCENARIO_COURSE_MARKERS}" != "on" ]] || markers="on"
    args=(--domain "${DOMAIN}" --course "${SCENARIO_COURSE}" --start "${place}"
          --course-start "place:${place}" --course-markers "${markers}")
    [[ "${SCENARIO_LANE_CONTROLLER}" == "any" ]] || args+=(--lane-controller "${SCENARIO_LANE_CONTROLLER}")
    # The speed profile: rover = the real rover's speeds; sim and any = the start
    # script's default, the simulator's profile.
    case "${SCENARIO_SPEED_PROFILE:-any}" in
        rover)   args+=(--rover-speed) ;;
        sim|any) ;;
        *)
            log "cannot start a session for ${SCENARIO_NAME}: unknown speed profile ${SCENARIO_SPEED_PROFILE}"
            START_FAILED=true
            return 1 ;;
    esac
    # Lane borrowing: true = --lane-borrow; false and any = the start script's
    # default (FollowLane keeps to its lane).
    case "${SCENARIO_LANE_BORROW:-any}" in
        true)      args+=(--lane-borrow) ;;
        false|any) ;;
        *)
            log "cannot start a session for ${SCENARIO_NAME}: unknown lane borrow ${SCENARIO_LANE_BORROW}"
            START_FAILED=true
            return 1 ;;
    esac
    log "starting a session for ${SCENARIO_NAME}: ./scripts/start_sim_session.sh ${args[*]}"
    if ! "${SCRIPT_DIR}/start_sim_session.sh" "${args[@]}"; then
        START_FAILED=true
        return 1
    fi
}
# ── end of session fit and start ───────────────────────────────────────
stop_session() {
    log "stopping session ${NAME}"
    "${SCRIPT_DIR}/stop_sim_session.sh" --domain "${DOMAIN}"
}
# A ready session that fits the scenario, started or restarted as the options
# allow. Returns 1, having said why, when there is none.
ensure_session() {
    local misfits
    find_session
    case "${SESSION_STATE}" in
        none)
            start_session || return 1 ;;
        ready)
            misfits="$(session_misfits)"
            [[ -n "${misfits}" ]] || return 0
            log "session ${NAME} does not fit ${SCENARIO_NAME}:"
            echo "    ${misfits//$'\n'/$'\n'    }"
            if ! ${FRESH}; then
                log "nothing run (--fresh restarts the session for the scenario)"
                return 1
            fi
            stop_session || return 1
            start_session || return 1 ;;
        *)
            log "session ${NAME} is not ready: ${SESSION_WHY}"
            if ! ${FRESH}; then
                log "nothing run: stop it (./scripts/stop_sim_session.sh --domain ${DOMAIN}) or use --fresh"
                return 1
            fi
            stop_session || return 1
            start_session || return 1 ;;
    esac
    find_session
    if [[ "${SESSION_STATE}" != "ready" ]]; then
        log "the session that was started is not ready: ${SESSION_WHY:-no running session}"
        START_FAILED=true
        return 1
    fi
    misfits="$(session_misfits)"
    if [[ -n "${misfits}" ]]; then
        log "the session that was started does not fit ${SCENARIO_NAME}:"
        echo "    ${misfits//$'\n'/$'\n'    }"
        START_FAILED=true
        return 1
    fi
}

# ── the run ────────────────────────────────────────────────────────────
RUN_TAG=""
INTERRUPTED=""
# Ctrl-C or SIGTERM: on to the runner (found by the marker of this run in its
# environment), which stops the rover and writes its result.
# shellcheck disable=SC2317  # called through trap
on_signal() {
    local sig="$1" pids
    INTERRUPTED="${sig}"
    [[ -n "${RUN_TAG}" ]] || return 0
    pids="$({ grep -lsz -x "DRIVING_SCENARIO_RUN=${RUN_TAG}" /proc/[0-9]*/environ 2>/dev/null || true; } \
            | sed -n 's|^/proc/\([0-9]*\)/environ$|\1|p')"
    [[ -n "${pids}" ]] || return 0
    log "SIG${sig}: passed on to the scenario runner (pid ${pids//$'\n'/ }); it stops the rover and writes its result"
    # shellcheck disable=SC2086  # one pid per word
    kill -s "${sig}" ${pids} 2>/dev/null || true
}
trap 'on_signal INT' INT
trap 'on_signal TERM' TERM

# The runner in the container, its output shown as it comes. Sets
# RESULT_NAME; returns the runner's exit code.
# shellcheck disable=SC2154  # SESS_* come from session.env; _dc_args and DC_CMD from dc.sh
run_runner() {
    local stamp env cmd bg code
    stamp="$(date +%Y%m%d_%H%M%S)"
    RESULT_NAME="${SCENARIO_NAME}_${stamp}"
    RUN_TAG="${NAME}_$$_${stamp}"
    # The session's environment (SIM_SESSION too: stop_sim_session.sh then
    # stops a runner with the session) and the marker of this run.
    env="SIM_SESSION=${NAME} ROS_DOMAIN_ID=${SESS_DOMAIN:-${DOMAIN}} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
    env+=" ROS_STATIC_PEERS= GZ_PARTITION=${SESS_GZ_PARTITION:-${NAME}} GZ_IP=${SESS_GZ_IP:-127.0.0.1}"
    env+=" DRIVING_SCENARIO_RUN=${RUN_TAG}"
    cmd="${ROS_PREFIX} exec python3 -u -m driving_scenarios.cli $(printf '%q' "${CT_TARGET}")"
    cmd+=" --result-dir $(printf '%q' "${CT_RESULTS}/${RESULT_NAME}")"
    cmd+=" --session-env $(printf '%q' "${CT_SESSION_ENV_FILE}")"
    DC_EXEC_ENV="${env}"
    dc_exec_args exec -T ackermann_slam bash -c "${cmd}"
    DC_EXEC_ENV=""
    # The compose client runs in a session of its own: Ctrl-C in the terminal
    # reaches this script (which passes it on to the runner) but not the
    # client, which keeps showing the runner's output until the runner ends.
    setsid -w "${DC_CMD[@]}" -f "${COMPOSE_FILE}" "${_dc_args[@]}" &
    bg=$!
    while :; do
        code=0
        wait "${bg}" || code=$?
        # A signal ends `wait` early (code above 128) while the runner still cleans up.
        if (( code > 128 )) && kill -0 "${bg}" 2>/dev/null; then
            continue
        fi
        break
    done
    RUN_TAG=""
    return "${code}"
}
# Copy the run's result folder from the container to ${STATE_DIR}/scenarios/.
copy_result() {
    mkdir -p "${STATE_DIR}/scenarios"
    dcomp exec -T ackermann_slam tar -C "${CT_RESULTS}" -cf - "${RESULT_NAME}" 2>/dev/null \
        | tar -C "${STATE_DIR}/scenarios" -xf - 2>/dev/null
}
verdict_of() {
    python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["verdict"])' "$1" 2>/dev/null
}
# The kind of PX4 failure the runner recorded (health, drive, arming), empty if none.
px4_failure_of() {
    python3 -c 'import json, sys; print((json.load(open(sys.argv[1])).get("px4_failure") or {}).get("kind", ""))' \
        "$1" 2>/dev/null
}

# ── PX4 failure policy (test_cli.py runs this block on its own) ─────────
PX4_FAILURES=0
PX4_STOP=false
# A scenario PX4 could not run, in --all ($1: the kind, $2: the scenario,
# $3: true when more scenarios follow). The first time the session is
# restarted as --fresh does; the second time no further scenario starts.
after_px4_failure() {
    PX4_FAILURES=$((PX4_FAILURES + 1))
    if (( PX4_FAILURES > 1 )); then
        log "a second PX4 failure (${1}, ${2}) in this run: no further scenario; the session stays up for a look"
        PX4_STOP=true
        return 0
    fi
    if [[ "${3}" != "true" ]]; then
        log "PX4 failure (${1}) in ${2}: no scenario follows; the session stays as it is for a look"
        return 0
    fi
    log "PX4 failure (${1}) in ${2}: restarting the session"
    if stop_session && start_session; then
        log "PX4 failure: session restarted"
    else
        log "PX4 failure: the session could not be restarted"
        START_FAILED=true
    fi
}
# The PX4 failure kind when a PX4 watch stopped the run and the runner's
# evidence has no thread backtrace ($1: result.json), empty otherwise.
backtrace_missing_of() {
    python3 -c '
import json, sys
r = json.load(open(sys.argv[1]))
kind = (r.get("px4_failure") or {}).get("kind", "")
bt = (r.get("px4_evidence") or {}).get("backtrace") or {}
print(kind if kind in ("health", "drive") and (bt.get("error") or not bt) else "")' "$1" 2>/dev/null
}
# The thread backtrace as the container's root ($1: the result folder on the
# host), when the runner's own attempt was refused: with
# kernel.yama.ptrace_scope 1 only root may attach to a process that is not
# gdb's own child. gdb only reads: PX4 halts while it reads and goes on
# afterwards. Runs before a restart of the session, which would end the PX4
# the evidence is about.
root_backtrace() {
    local dir="$1" kind pid out
    kind="$(backtrace_missing_of "${dir}/result.json")" || kind=""
    [[ -n "${kind}" ]] || return 0
    pid="$(session_px4_pid)" || pid=""
    if [[ -z "${pid}" ]]; then
        log "PX4 evidence: no px4 process of session ${NAME}: no thread backtrace"
        return 0
    fi
    out="${dir}/px4_threads_bt_root.txt"
    root_gdb_bt "${pid}" > "${out}" 2>&1 || true
    if grep -q '^Thread [0-9]' "${out}"; then
        log "PX4 evidence: thread backtrace taken as the container's root: ${out}"
    else
        log "PX4 evidence: the thread backtrace as the container's root failed too: ${out}"
    fi
}
# ── end of the PX4 failure policy ──────────────────────────────────────
# PID of the session's PX4: the process named px4 with the session's marker.
session_px4_pid() {
    local p
    for p in $(session_pids); do
        if [[ "$(cat "/proc/${p}/comm" 2>/dev/null)" == "px4" ]]; then
            echo "${p}"
            return 0
        fi
    done
    return 0
}
# gdb's backtrace of every thread of process $1, as the container's root.
root_gdb_bt() {
    dc_exec_args exec -T -u root ackermann_slam gdb -p "$1" -batch -ex 'thread apply all bt'
    timeout 120 "${DC_CMD[@]}" -f "${COMPOSE_FILE}" "${_dc_args[@]}"
}
code_of() {
    case "$1" in
        PASS) echo 0 ;; FAIL) echo 1 ;; ABORTED) echo 2 ;; *) echo 3 ;;
    esac
}

# ── main ───────────────────────────────────────────────────────────────
if ! dcomp ps --services --filter status=running 2>/dev/null | grep -qx ackermann_slam; then
    usage "the dev container (compose service ackermann_slam) is not running: start it first"
fi

TARGETS=()
if ${ALL}; then
    while IFS= read -r line; do
        [[ -z "${line}" ]] || TARGETS+=("${line}")
    done < <(in_ct "python3 -m driving_scenarios.cli --list" || true)
    (( ${#TARGETS[@]} )) \
        || usage "no scenarios found (is driving_scenarios built in the container's /workspace/install?)"
    log "scenarios: ${TARGETS[*]}"
else
    TARGETS=("${TARGET}")
fi

WORST=0
SUMMARY=()
done_count=0
for target in "${TARGETS[@]}"; do
    done_count=$((done_count + 1))
    name="${target}"
    verdict="NOT RUN"
    where=""
    if [[ -n "${INTERRUPTED}" ]]; then
        where="(not started: interrupted)"
    elif ${PX4_STOP}; then
        where="(not started: second PX4 failure)"
    elif ${START_FAILED}; then
        where="(not started: no session)"
    elif describe_scenario "${target}"; then
        name="${SCENARIO_NAME}"
        if ensure_session; then
            echo ""
            # The PX4 drive mode the session runs (start_sim_session.sh --drive-mode); a
            # session.env without DRIVE_MODE (written before the option existed) ran RoverManual.
            log "running ${SCENARIO_NAME} in session ${NAME} (drive mode ${SESS_DRIVE_MODE:-manual})"
            code=0
            run_runner || code=$?
            if copy_result; then
                where="${STATE_DIR}/scenarios/${RESULT_NAME}"
                verdict="$(verdict_of "${where}/result.json")" || verdict=""
            fi
            if [[ -z "${verdict}" ]]; then
                log "no result.json came back (runner exit code ${code}); counted as NOT RUN"
                verdict="NOT RUN"
            fi
            log "${SCENARIO_NAME}: ${verdict}; result: ${where:-not copied (container: ${CT_RESULTS}/${RESULT_NAME})}"
            [[ -z "${where}" ]] || root_backtrace "${where}"
            if ${ALL} && [[ -z "${INTERRUPTED}" && -n "${where}" ]]; then
                px4_kind="$(px4_failure_of "${where}/result.json")"
                more=false
                (( done_count >= ${#TARGETS[@]} )) || more=true
                [[ -z "${px4_kind}" ]] || after_px4_failure "${px4_kind}" "${SCENARIO_NAME}" "${more}"
            fi
        fi
    fi
    c="$(code_of "${verdict}")"
    (( c <= WORST )) || WORST="${c}"
    SUMMARY+=("$(printf '%-28s %-8s %s' "${name}" "${verdict}" "${where}")")
done

if ${ALL}; then
    echo ""
    echo "Scenarios in session ${NAME}:"
    printf '  %s\n' "${SUMMARY[@]}"
fi
if ${STOP_AFTER}; then
    stop_session || true
fi
if ${PX4_STOP}; then
    exit 3
fi
exit "${WORST}"
