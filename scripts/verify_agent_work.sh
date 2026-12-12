#!/usr/bin/env bash
# verify_agent_work.sh: the verification gate an agent runs before it reports
# a task as done (AGENTS.md checklist: build, unit tests, the simulator stack,
# lint).
#
# Usage (from host, any directory):
#   bash scripts/verify_agent_work.sh
#
# Exit code: 0 only when every gating step passed (VERDICT: PASS); 1 when a
# gating step failed; 3 when none failed but a gating step could not run
# (inconclusive, not a pass). Advisory steps never change the exit code; the
# table at the end shows them.
#
# Steps (each recorded as PASS, FAIL, NOT RUN with the reason, or for
# advisory steps "FAIL (advisory)"; a failed step does not stop the steps
# that do not depend on it, the ones that do are NOT RUN):
#   preflight   if a simulator session runs on this machine (a process with
#               SIM_SESSION= in its environment, px4, or a Gazebo simulator:
#               a gz sim command line, direct or through ruby, server or GUI,
#               such as check_course_sim.sh's), nothing is built or
#               launched: patches, build, tests and simulator are NOT RUN
#               (the build would change the install the session runs from);
#               lint still runs if the dev container is already up. Exit 3.
#               The same when a colcon process (build, test, ...) runs with
#               its working directory at the container's /workspace (seen
#               from the host as /workspace) or this checkout: it shares
#               build/ and install/ (a build in /workspace/.worktrees/<name>
#               does not count).
#   patches     scripts/apply_vins_fusion_patch.sh, apply_px4_ros2_patch.sh
#   container   the dev container (compose service ackermann_slam). Started
#               (in local DDS mode) only when it is not running, then waited
#               for until `exec true` answers (60 s); stopped again at exit
#               (also on failure or Ctrl-C) only when this script started it.
#               Never `compose down`. From a git worktree a stopped container
#               is not started (NOT RUN: dc.sh refuses `up` there, it would
#               recreate the shared container). Its /workspace must be this checkout,
#               else every container step is NOT RUN (from a git worktree
#               the running container usually mounts the main checkout).
#   build       colcon build in the container: px4_msgs + px4_ros2_cpp, then
#               --packages-up-to BUILD_PACKAGES (below), which brings in what
#               start_sim_session.sh runs (course_map, frenet_pursuit_controller,
#               vins_fusion_bringup come in as dependencies).
#   unit tests  colcon test --packages-select TEST_PACKAGES (below) +
#               colcon test-result --verbose. Needs the build. Runs with
#               ROS_DOMAIN_ID=75, LOCALHOST discovery and no static peers (a
#               test that sets its own domain in CMake keeps it).
#   simulator   ./scripts/start_sim_session.sh --domain 76 (0 only when all
#               seven stages are ready, each gated on data), then
#               ./scripts/sim_doctor.sh --domain 76, then
#               ./scripts/stop_sim_session.sh --domain 76, which runs in every
#               case in which the start was attempted. PASS only when all
#               three return 0. Needs the build. The old cuVSLAM launch
#               variant is dropped: the session script has no cuVSLAM option,
#               and the old `timeout ... ros2 launch ... || true` could never
#               fail.
#   lint        ament_lint_cmake, ament_flake8, ament_cpplint in the
#               container, each in two calls: the directories that were clean
#               when measured (2026-12-12) are gating, those with violations
#               then are advisory (counts in the lists below).
#
# Packages tested: ackermann_nav2_bringup course_map driving_scenarios
# frenet_pursuit_controller px4_bringup realsense_camera_bringup robot_bringup
# rover_monitor. (ackermann_control, safety and cuvslam_bringup are built but
# register no test; the vendor trees VINS-Fusion, cuVSLAM,
# px4-ros2-interface-lib, px4_msgs are not tested.)
#
# For tests of this script (scripts/tests/agent_tools/test_verify_agent_work.sh):
# VERIFY_SCRIPTS_DIR (default: this script's directory) is where the patch
# scripts and the three simulator scripts are taken from; VERIFY_PROC (default
# /proc) is the process table of the preflight; docker (compose) comes from
# PATH. CI=true keeps the GitHub CI branches of the old script (placeholder
# PX4/RealSense directories, no GPU runtime, no xhost).
set -euo pipefail

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"
    exit 0
fi
if [[ $# -gt 0 ]]; then
    echo "Unknown argument: $1 (see --help)" >&2
    exit 2
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPTS="${VERIFY_SCRIPTS_DIR:-${SCRIPT_DIR}}"
PROC="${VERIFY_PROC:-/proc}"
SIM_DOMAIN=76

# In CI, PX4 and RealSense repos are not checked out: placeholder dirs.
if [[ "${CI:-}" == "true" ]]; then
    PX4_DIR="$(mktemp -d)"; export PX4_DIR
    REALSENSE_ROS_DIR="$(mktemp -d)"; export REALSENSE_ROS_DIR
fi
source "${SCRIPT_DIR}/lib/dc.sh"
# Set after sourcing, because dc.sh loads .env and .env.local, and the
# laptop's .env.local may select Tailscale DDS with the rover as static peer:
# local DDS, so that ps and exec do not depend on tailscale0, and a container
# this script starts (start_container) has local DDS and no static peers.
export ROS_DDS_MODE=local
cd "${PROJECT_DIR}"

log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }

# ── step accounting ────────────────────────────────────────────────────
STEP_NAMES=(); STEP_KINDS=(); STEP_RESULTS=(); STEP_NOTES=()
record() {  # record NAME KIND RESULT NOTE
    STEP_NAMES+=("$1"); STEP_KINDS+=("$2"); STEP_RESULTS+=("$3"); STEP_NOTES+=("$4")
}
# run_step NAME gating|advisory COMMAND...: runs the command, records PASS,
# FAIL or "FAIL (advisory)", returns the command's exit code.
run_step() {
    local name="$1" kind="$2" rc=0
    shift 2
    echo ""
    log "=== ${name} (${kind})"
    "$@" || rc=$?
    if (( rc == 0 )); then
        record "${name}" "${kind}" "PASS" ""
    elif [[ "${kind}" == gating ]]; then
        record "${name}" "${kind}" "FAIL" "exit ${rc}"
    else
        record "${name}" "${kind}" "FAIL (advisory)" "exit ${rc}"
    fi
    log "=== ${name}: ${STEP_RESULTS[-1]}"
    return "${rc}"
}
not_run() {  # not_run NAME gating|advisory REASON
    echo ""
    log "=== ${1} (${2}): NOT RUN: ${3}"
    record "$1" "$2" "NOT RUN" "$3"
}
summary() {
    local i failed=() not_run=() rc
    echo ""
    echo "Summary:"
    printf '  %-34s %-9s %-16s %s\n' STEP KIND RESULT NOTE
    for i in "${!STEP_NAMES[@]}"; do
        printf '  %-34s %-9s %-16s %s\n' "${STEP_NAMES[i]}" "${STEP_KINDS[i]}" "${STEP_RESULTS[i]}" "${STEP_NOTES[i]}"
        [[ "${STEP_KINDS[i]}" == gating ]] || continue
        case "${STEP_RESULTS[i]}" in
            FAIL)      failed+=("${STEP_NAMES[i]}") ;;
            "NOT RUN") not_run+=("${STEP_NAMES[i]}") ;;
        esac
    done
    echo ""
    if (( ${#failed[@]} > 0 )); then
        echo "VERDICT: FAIL: gating step(s) failed: $(printf '%s, ' "${failed[@]}" | sed 's/, $//'). The work is not verified."
        rc=1
    elif (( ${#not_run[@]} > 0 )); then
        echo "VERDICT: NOT VERIFIED (inconclusive, not a pass): gating step(s) not run: $(printf '%s, ' "${not_run[@]}" | sed 's/, $//'). Run again when the reason above is gone."
        rc=3
    elif (( ${#STEP_NAMES[@]} == 0 )); then
        echo "VERDICT: NOT VERIFIED: no step ran."
        rc=3
    else
        echo "VERDICT: PASS: every gating step passed. The codebase meets the verification baseline."
        rc=0
    fi
    return "${rc}"
}

# ── container handling ─────────────────────────────────────────────────
STARTED_CONTAINER=false
SIM_STARTED=false
SIM_STOPPED=false
container_running() {
    dcomp ps --services --filter status=running 2>/dev/null | grep -qx ackermann_slam
}
start_container() {
    if [[ "${CI:-}" == "true" ]]; then
        log "CI: removing the GPU runtime requirement for the headless build"
        sed -i '/runtime: nvidia/d' docker/docker-compose.yml
    else
        # X11 access for GUI apps in the container (not needed by the headless simulator).
        if command -v xhost >/dev/null 2>&1; then xhost +local: >/dev/null 2>&1 || true; fi
    fi
    log "starting the dev container (local DDS mode); it is stopped again at the end"
    STARTED_CONTAINER=true
    ROS_DDS_MODE=local ROS_STATIC_PEERS='' dcomp up -d ackermann_slam || return 1
    local deadline=$((SECONDS + 60))
    until dcomp exec -T ackermann_slam true >/dev/null 2>&1; do
        if (( SECONDS >= deadline )); then
            log "the container does not answer exec within 60 s"
            return 1
        fi
        sleep 1
    done
}
workspace_mount() {
    local id
    id="$(dcomp ps -q ackermann_slam 2>/dev/null | head -1)"
    [[ -n "${id}" ]] || return 0
    docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "${id}" 2>/dev/null || true
}
in_ct() {
    dcomp exec -T ackermann_slam bash -c "$1"
}
stop_sim() {
    SIM_STOPPED=true
    "${SCRIPTS}/stop_sim_session.sh" --domain "${SIM_DOMAIN}"
}
on_exit() {
    local rc=$?
    if ${SIM_STARTED} && ! ${SIM_STOPPED}; then
        log "stopping the simulator session on domain ${SIM_DOMAIN} (interrupted)"
        stop_sim || log "WARNING: stop_sim_session.sh --domain ${SIM_DOMAIN} failed: stop it by hand"
    fi
    if ${STARTED_CONTAINER}; then
        log "stopping the dev container this script started"
        dcomp stop ackermann_slam || log "WARNING: could not stop the dev container"
    fi
    exit "${rc}"
}
trap on_exit EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# ── step bodies ────────────────────────────────────────────────────────
COLCON_SKIP_ARGS="--packages-ignore-regex '^example_.*' --packages-ignore px4_ros2_py"
BUILD_PACKAGES="ackermann_control safety px4_bringup robot_bringup ackermann_nav2_bringup rtabmap_bringup cuvslam_bringup description_robot realsense_camera_bringup rover_monitor driving_scenarios"
TEST_PACKAGES="ackermann_nav2_bringup course_map driving_scenarios frenet_pursuit_controller px4_bringup realsense_camera_bringup robot_bringup rover_monitor"
# shellcheck disable=SC2016  # expanded in the container
ROS_SETUP='source /opt/ros/${ROS_DISTRO}/setup.bash'

do_patches() {
    "${SCRIPTS}/apply_vins_fusion_patch.sh" && "${SCRIPTS}/apply_px4_ros2_patch.sh"
}
do_build() {
    # Stage 1: px4_msgs then px4_ros2_cpp (px4_ros2_cpp needs px4_msgs at configure time).
    in_ct "${ROS_SETUP} && cd /workspace && colcon build --symlink-install ${COLCON_SKIP_ARGS} --packages-up-to px4_ros2_cpp" \
        && in_ct "${ROS_SETUP} && cd /workspace && source install/setup.bash && colcon build --symlink-install ${COLCON_SKIP_ARGS} --packages-up-to ${BUILD_PACKAGES}"
}
do_tests() {
    # Stale result XMLs of earlier, broader runs would be counted too.
    in_ct "${ROS_SETUP} && cd /workspace && colcon test-result --test-result-base build --delete-yes >/dev/null" || true
    # Off the rover's domain 0: tests that start nodes without a domain of their own.
    DC_EXEC_ENV="ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=" \
        in_ct "${ROS_SETUP} && cd /workspace && source install/setup.bash && colcon test --event-handlers console_direct+ --return-code-on-test-failure --packages-select ${TEST_PACKAGES} && colcon test-result --verbose"
}
do_simulator() {
    local rc=0
    SIM_STARTED=true
    "${SCRIPTS}/start_sim_session.sh" --domain "${SIM_DOMAIN}" || rc=$?
    if (( rc != 0 )); then
        log "start_sim_session.sh failed (exit ${rc}); stopping what it started"
        stop_sim || log "WARNING: stop_sim_session.sh --domain ${SIM_DOMAIN} failed too"
        return "${rc}"
    fi
    "${SCRIPTS}/sim_doctor.sh" --domain "${SIM_DOMAIN}" || rc=$?
    (( rc == 0 )) || log "sim_doctor.sh found a FAIL (exit ${rc})"
    local stop_rc=0
    stop_sim || stop_rc=$?
    (( stop_rc == 0 )) || log "stop_sim_session.sh failed (exit ${stop_rc})"
    (( rc != 0 )) && return "${rc}"
    return "${stop_rc}"
}
lint() {  # lint TOOL DIR...
    local tool="$1"; shift
    in_ct "${ROS_SETUP} && cd /workspace && ${tool} $*"
}

# Lint directory lists, split by a measurement on 2026-12-12 (main checkout,
# artifacts/ai/agent-autonomy/lint_measure.txt): clean then = gating; with
# violations then = advisory, with the count measured then.
LINT_CMAKE_GATING=(src/ackermann_control src/safety src/description_robot src/rtabmap_bringup
    src/ackermann_nav2_bringup src/robot_bringup src/vins_fusion_bringup src/cuvslam_bringup src/px4_bringup)
LINT_CMAKE_ADVISORY=(
    src/realsense_camera_bringup    # 1
)
FLAKE8_GATING=(src/cuvslam_bringup)
FLAKE8_ADVISORY=(
    scripts                         # 1633 (216 of them in files untracked in the main checkout then)
    tools                           # 178
    src/description_robot           # 57
    src/realsense_camera_bringup    # 4
    src/rtabmap_bringup             # 66
    src/robot_bringup               # 90
    src/vins_fusion_bringup         # 1
    src/px4_bringup                 # 244
)
CPPLINT_GATING=(src/ackermann_control src/safety)
CPPLINT_ADVISORY=(
    src/description_robot           # 0, but no C++ files: ament_cpplint exits 1 ("No files found")
    src/cuvslam_bringup             # 35
    src/px4_bringup                 # 69
)

# ── run ────────────────────────────────────────────────────────────────
log "verify_agent_work.sh in ${PROJECT_DIR}"

# Preflight: one simulator at a time; a build under a running session
# changes the install it runs from. busy_reason sets SIM_BUSY (what runs) and
# BUSY_REASON (why this run must not build), both empty when nothing does.
busy_reason() {
    local markers f d argv cwd verb part
    SIM_BUSY=""; BUSY_REASON=""
    markers="$({ grep -hsaoz '^SIM_SESSION=[^[:cntrl:]]*' "${PROC}"/[0-9]*/environ 2>/dev/null || true; } \
        | tr '\0' '\n' | sed -n 's/^SIM_SESSION=//p' | sort -u | paste -sd ' ')"
    if [[ -n "${markers}" ]]; then
        SIM_BUSY="simulator session ${markers} is running"
    else
        for f in "${PROC}"/[0-9]*/comm; do
            if [[ "$(cat "${f}" 2>/dev/null)" == px4 ]]; then
                SIM_BUSY="a PX4 SITL (px4, pid $(basename "$(dirname "${f}")")) is running"
                break
            fi
        done
    fi
    # A Gazebo simulator without a session marker, e.g. check_course_sim.sh's:
    # a gz sim command line, direct or through ruby, server or GUI.
    if [[ -z "${SIM_BUSY}" ]]; then
        for d in "${PROC}"/[0-9]*; do
            argv="$(tr '\0' ' ' 2>/dev/null < "${d}/cmdline")" || continue
            [[ "${argv}" =~ ^(([^\ ]*/)?ruby[0-9.]*\ +)?([^\ ]*/)?gz\ +sim(\ |$) ]] || continue
            if part="$(tr '\0' '\n' 2>/dev/null < "${d}/environ")"; then
                part="$(sed -n 's/^GZ_PARTITION=//p' <<< "${part}" | head -1)"
                part="${part:+, GZ_PARTITION=${part}}"
            else
                part=", environment not readable"
            fi
            SIM_BUSY="a Gazebo simulator (gz sim, pid ${d##*/}${part}) is running"
            break
        done
    fi
    if [[ -n "${SIM_BUSY}" ]]; then
        BUSY_REASON="${SIM_BUSY}: the build would change the install it runs from; run again when it is stopped"
        return 0
    fi
    # Another colcon run in the same tree: its working directory reads /workspace
    # from the host for a process in the container (measured 2026-12-12), or this
    # checkout for one on the host. The command line is matched, not comm.
    for d in "${PROC}"/[0-9]*; do
        argv="$(tr '\0' ' ' 2>/dev/null < "${d}/cmdline")" || continue
        [[ "${argv}" =~ ^([^\ ]*/)?(python3[.0-9]*\ +([^\ ]*/)?)?colcon(\ |$) ]] || continue
        cwd="$(readlink "${d}/cwd" 2>/dev/null)" || continue
        [[ "${cwd}" == /workspace || "${cwd}" == "${PROJECT_DIR}" ]] || continue
        verb="$(tr ' ' '\n' <<< "${argv#*colcon }" | grep -m1 -xE 'build|test|test-result|list|graph|info|metadata|mixin' || echo '?')"
        SIM_BUSY="colcon ${verb} (pid ${d##*/}) runs in ${cwd}"
        BUSY_REASON="${SIM_BUSY}: it shares build/ and install/ with this run; run again when it has ended"
        return 0
    done
    return 1
}
SIM_BUSY=""; BUSY_REASON=""
busy_reason || true
if [[ -n "${BUSY_REASON}" ]]; then
    log "preflight: ${BUSY_REASON}"
else
    log "preflight: no simulator session, no px4, no gz sim and no colcon in this tree running"
fi

# Container: needed by build, tests, simulator and lint.
CT_OK=false
CT_REASON=""
if container_running; then
    log "the dev container is already running (it is left running)"
    record "dev container" gating PASS "was running; left running"
    CT_OK=true
elif [[ -n "${BUSY_REASON}" ]]; then
    CT_REASON="the dev container is not running and is not started while ${SIM_BUSY}"
elif [[ "${DC_ALLOW_WORKTREE:-}" != 1 && -n "$(dc_worktree_main)" ]]; then
    # dc.sh refuses `up` here (see its header): not a failure of the work.
    CT_REASON="the dev container is not running, and ${PROJECT_DIR} is a git worktree: starting it here would recreate the shared container with the worktree at /workspace; run from the main checkout $(dc_worktree_main)"
    not_run "dev container" gating "${CT_REASON}"
else
    if run_step "dev container" gating start_container; then
        CT_OK=true
    else
        CT_REASON="the dev container could not be started"
    fi
fi
if ${CT_OK}; then
    mount="$(workspace_mount)"
    if [[ "${mount}" != "${PROJECT_DIR}" ]]; then
        CT_OK=false
        CT_REASON="the dev container has ${mount:-nothing} at /workspace, not this checkout ${PROJECT_DIR}: its build and lint would check the other tree"
    fi
fi

# Patches, build, tests, simulator.
if [[ -n "${BUSY_REASON}" ]]; then
    for s in patches build "unit tests" simulator; do not_run "${s}" gating "${BUSY_REASON}"; done
else
    PATCHES_OK=false
    run_step patches gating do_patches && PATCHES_OK=true
    BUILD_WHY=""   # why there is no build to test, empty when the build passed
    if ! ${CT_OK}; then
        BUILD_WHY="${CT_REASON}"
        not_run build gating "${BUILD_WHY}"
    elif ! ${PATCHES_OK}; then
        BUILD_WHY="the submodule patches did not apply"
        not_run build gating "${BUILD_WHY}"
    elif ! run_step build gating do_build; then
        BUILD_WHY="the build failed"
    fi
    if [[ -z "${BUILD_WHY}" ]]; then
        run_step "unit tests" gating do_tests || true
        run_step simulator gating do_simulator || true
    else
        not_run "unit tests" gating "needs the build: ${BUILD_WHY}"
        not_run simulator gating "needs the build: ${BUILD_WHY}"
    fi
fi

# Lint (independent of build and tests).
lint_step() {  # lint_step NAME gating|advisory TOOL DIR...
    local name="$1" kind="$2"; shift 2
    if ${CT_OK}; then
        run_step "${name}" "${kind}" lint "$@" || true
    else
        not_run "${name}" "${kind}" "${CT_REASON}"
    fi
}
lint_step "lint lint_cmake (gating)"   gating   ament_lint_cmake "${LINT_CMAKE_GATING[@]}"
lint_step "lint lint_cmake (advisory)" advisory ament_lint_cmake "${LINT_CMAKE_ADVISORY[@]}"
lint_step "lint flake8 (gating)"       gating   ament_flake8     "${FLAKE8_GATING[@]}"
lint_step "lint flake8 (advisory)"     advisory ament_flake8     "${FLAKE8_ADVISORY[@]}"
lint_step "lint cpplint (gating)"      gating   ament_cpplint    "${CPPLINT_GATING[@]}"
lint_step "lint cpplint (advisory)"    advisory ament_cpplint    "${CPPLINT_ADVISORY[@]}"

summary
