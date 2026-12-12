#!/usr/bin/env bash
# Start a driving simulator session: the simulated rover with the real motion
# chain (PX4 SITL), viewed and driven from the Control Center web page.
#
# Usage (from host, dev container running):
#   ./scripts/start_sim_session.sh                       # hall course, headless
#   ./scripts/start_sim_session.sh --start goal_bays     # another place of the course
#   ./scripts/start_sim_session.sh --course none         # plain warehouse world
#   ./scripts/start_sim_session.sh --course src/course_map/config/courses/hall.yaml
#   ./scripts/start_sim_session.sh --lane-markings false # course position from markers only
#   ./scripts/start_sim_session.sh --gui                 # with the Gazebo window
#   ./scripts/start_sim_session.sh --rover-speed         # the real rover's speeds
#   ./scripts/start_sim_session.sh --drive-mode manual   # RoverManual, the rover's open-loop mode
#   ./scripts/start_sim_session.sh --lane-borrow         # pass a blocked lane through the oncoming one
#   ./scripts/start_sim_session.sh --domain 79           # another ROS domain
#   ./scripts/stop_sim_session.sh [--domain N]           # stops it again
#
# Options:
#   --course NAME|PATH  course of course_map (name in course_map/config/courses
#                       or a file inside this repository); none = the plain
#                       warehouse world without course. Default: hall.
#   --start PLACE       place of the course the rover starts at (default: the
#                       course's sim.start). Ignored with --course none.
#   --lane-markings true|false
#                       with a course that has painted lines: correct the
#                       course position with the lines the camera sees
#                       (robot_bringup lane_markings, default true); false =
#                       from the markers alone. Ignored with --course none.
#   --marker-survey-error SIGMA[,SEED]
#                       TEST SETTING: the localiser gets every known marker
#                       position shifted by a normal error of SIGMA m per axis
#                       (fixed by SEED) while the world keeps the true markers
#                       (robot_bringup course_marker_survey_error). Default off.
#   --markers-first-only
#                       TEST SETTING (with lane markings): only the first
#                       marker fit counts; after it odometry and painted lines
#                       alone carry the course position (robot_bringup
#                       course_markers_first_only). Default off.
#   --sim-odom-drift SCALE,YAW_DEG_PER_M
#                       TEST SETTING: the simulated T265 odometry drifts like
#                       a VIO, too long by SCALE along the path and turning
#                       YAW_DEG_PER_M more per metre driven, for TF, Nav2,
#                       RTAB-Map and PX4 alike (robot_bringup sim_odom_drift).
#                       Default off (exact odometry).
#   --lane-controller frenet|mppi
#                       controller of the lane goals (robot_bringup
#                       lane_controller): frenet (default; FollowLane: Frenet
#                       planner + pure pursuit, with a tight goal checker) or
#                       mppi (MPPI as for free space). Free-space goals keep
#                       MPPI. Ignored with --course none (no lanes).
#   --lane-borrow       the frenet lane controller may pass a box that blocks
#                       its lane through the oncoming lane, only as far as
#                       needed, where the course allows it (robot_bringup
#                       lane_borrow:=true; not in junction zones, not on a
#                       path's last metre). Default off: it stops before the
#                       box. Needs a course and --lane-controller frenet.
#   --course-start markers|place:NAME|pose:X,Y,YAW_DEG|remembered|auto
#                       where the first course position comes from
#                       (robot_bringup course_start, default markers): a
#                       place or pose is unconfirmed until the painted lines
#                       back it; remembered = the pose file of the last run.
#   --course-markers on|off
#                       off: no marker detection at all, the lines alone
#                       (robot_bringup course_markers:=false). Default on.
#   --course-pose-file PATH
#                       remembered position, a path in the container
#                       (robot_bringup course_pose_file; default with
#                       remembered/auto: ~/.ros/course_map/<course>.pose.yaml).
#   --start-pose-error ALONG,ACROSS,YAW_DEG
#                       TEST SETTING: the start position is off by this, as
#                       for a rover put down carelessly (robot_bringup
#                       course_start_error). Default off.
#   --lane-frame-dump PATH
#                       DIAGNOSIS: lane_marking_localizer appends every frame
#                       (points, prior, uncertainty, result) to PATH in the
#                       container (robot_bringup lane_frame_dump). Default off.
#   --gui               Gazebo with its window (default: headless, the
#                       Control Center is the view).
#   --rover-speed       the real rover's speeds instead of the simulator's
#                       speed profile (see Speed below).
#   --drive-mode speed_rate|manual
#                       PX4 drive mode (px4_bringup mode_type; see Drive mode
#                       below). speed_rate (default): PX4's Rover Speed Rate,
#                       the stack sends a body speed and a yaw rate and PX4
#                       closes both loops. manual: RoverManual, the rover's
#                       boot mode, open loop (throttle and a steering angle).
#   --domain N          ROS domain of the session (default 78).
#   --timeout S         longest wait per stage in seconds (default 300).
#
# Stages, each started only when the one before is ready (it waits for data,
# not for a fixed time), with the wall time of each printed at the end:
#   1. MicroXRCE-DDS agent (scripts/start_microxrce_agent.sh, UDP 8888)
#   2. Simulation: robot_bringup with Gazebo (headless unless --gui), the
#      course, RTAB-Map and Nav2. Ready when the rover's IMU in Gazebo
#      carries data and Gazebo answers a service call.
#   3. rover_monitor with telemetry to the MQTT broker on this machine, so
#      the Control Center shows the rover while the rest comes up. Ready when
#      /monitor/health carries data and the page's /api/status is fresh.
#   4. PX4 SITL (scripts/start_px4_sitl.sh --reversible-drive, and
#      --fast-wheels unless --rover-speed), attached to
#      the running Gazebo. Ready when PX4's vehicle status reaches ROS.
#   5. px4_bringup: the drive mode (--drive-mode) + VO bridge. Ready when the
#      mode is announced, odometry reaches PX4 and the Control Center shows
#      PX4 connected.
#   6. Nav2 active (bt_navigator), RTAB-Map publishing.
#   7. The nodes a drive needs are in the ROS graph. A node whose process
#      runs but which is not in the graph is named with its pid; the start
#      then fails (restart the session; nothing restarts by itself).
#
# The ROS waits of a stage run as one call of scripts/lib/session_wait.py in
# the container: one ROS node for all of them, not a ros2 command line call
# per check. Once ready, the start writes the options it was started with
# (SPEED_PROFILE=sim or rover, LANE_BORROW=true or false and DRIVE_MODE=speed_rate
# or manual among them) to
# ${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/session.env on the host and
# /tmp/sim_session_<domain>/session.env in the container (run_scenario.sh and
# the scenario runner read it; stop_sim_session.sh removes the host's).
# Who started the session (claude:$CLAUDE_CODE_SESSION_ID or user) is written
# to the state directory's file owner before stage 1, and to session.env as
# STARTED_BY (scripts/sim_doctor.sh reports it).
#
# Drive mode (--drive-mode; user's rule of 2026-12-11: tuning and scenario
# validation run in PX4's speed and rate mode):
#   speed_rate (default): px4_bringup mode_type:=speed_rate, PX4's Rover Speed
#     Rate. /cmd_vel linear.x is the body speed and angular.z the yaw rate; PX4
#     closes the speed loop (feed-forward through RO_MAX_THR_SPEED + PID on its
#     own speed estimate) and the yaw-rate loop (feed-forward
#     atan(yaw rate x wheel base / speed) x RO_YAW_RATE_CORR + PID). Nav2 gets
#     drive_mode:=speed_rate (robot_bringup -> ackermann_nav2_bringup): FollowLane
#     sends a yaw rate and the collision monitor, without the steering adapter,
#     keeps the commanded curvature when it slows; rover_monitor follows the
#     mode "Rover Speed Rate" and reads angular.z as a yaw rate.
#   manual: px4_bringup mode_type:=manual, RoverManual, what the rover boots
#     into (scripts/systemd/units): open loop, throttle = speed / full-throttle
#     speed and a steering angle per unit of angular.z whatever the speed; Nav2,
#     the monitor and the steering adapter as on the rover.
# Both: reversible ESC (reversible_drive:=true: Nav2 may reverse, prefers
# forward), the drive mode selects itself while disarmed in Hold
# (auto_activate:=true), never arms.
#
# Speed: the simulator drives the lanes at up to 2.0 m/s (0.30 m/s at least
# while moving, 3.0 m/s^2 speeding up and braking, 1.0 m/s^2 across):
# robot_bringup nav2_speed_params:=ackermann_nav2_bringup
# config/nav2_params_sim_speed.yaml, start_px4_sitl.sh --fast-wheels (3.85 m/s
# at full throttle, which PX4's RO_MAX_THR_SPEED follows) and, in manual
# mode only, px4_bringup drive_calibration:=config/sim_drive_calibration.yaml
# (RoverManual's own full-throttle speed). --rover-speed leaves them out: the
# real rover's values (lanes at 0.30 m/s, 1.155 m/s at full throttle), as
# before. Free-space goals (MPPI) keep 0.5 m/s either way.
#
# Isolation: every process runs with ROS_DOMAIN_ID=<domain>,
# ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST and no ROS_STATIC_PEERS (the laptop
# normally peers with the real rover), Gazebo and PX4 in their own gz
# partition (sim_session_<domain>) bound to the loopback address
# (GZ_IP=127.0.0.1, so a Wi-Fi roam cannot cut Gazebo's transport). Each
# process carries SIM_SESSION=sim_session_<domain> in its environment;
# stop_sim_session.sh stops exactly those. The RTAB-Map database is a
# throwaway file in the container (/tmp/sim_session_<domain>/rtabmap.db,
# new each start); .rtabmap/rover.db is not used.
#
# The panes run in the tmux session sim_session_<domain> (tmux attach -t
# sim_session_78; PX4's pxh> shell is in window px4). Logs and stage times:
# ${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/ on the host, new each start
# except its scenarios/ folder (results of run_scenario.sh, kept).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/dc.sh"

COURSE="hall"
START_PLACE=""
LANE_MARKINGS="true"
SURVEY_ERROR=""
ODOM_DRIFT=""
LANE_CONTROLLER="frenet"
# Speed profile (see Speed in the header): "sim" = the simulator's (default), "rover" = the
# real rover's (--rover-speed). Written to session.env so that a scenario can say which speed
# its limits are for.
SPEED_PROFILE="sim"
# Lane borrowing of the frenet lane controller (--lane-borrow): "false" (default) or "true".
# Written to session.env so that a scenario can say whether it needs it.
LANE_BORROW="false"
# PX4 drive mode (--drive-mode, see Drive mode in the header): "speed_rate" (default) or "manual".
# Written to session.env so that every scenario result names it.
DRIVE_MODE="speed_rate"
MARKERS_FIRST_ONLY="false"
COURSE_START=""
COURSE_MARKERS="on"
COURSE_POSE_FILE=""
START_POSE_ERROR=""
LANE_FRAME_DUMP=""
GUI="false"
DOMAIN="78"
STAGE_TIMEOUT="300"

need_value() { [[ $# -ge 2 && -n "$2" ]] || { echo "ERROR: $1 needs a value" >&2; exit 2; }; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --course)    need_value "$@"; COURSE="$2"; shift 2 ;;
        --course=*)  COURSE="${1#--course=}"; shift ;;
        --start)     need_value "$@"; START_PLACE="$2"; shift 2 ;;
        --start=*)   START_PLACE="${1#--start=}"; shift ;;
        --lane-markings)   need_value "$@"; LANE_MARKINGS="$2"; shift 2 ;;
        --lane-markings=*) LANE_MARKINGS="${1#--lane-markings=}"; shift ;;
        --marker-survey-error)   need_value "$@"; SURVEY_ERROR="$2"; shift 2 ;;
        --marker-survey-error=*) SURVEY_ERROR="${1#--marker-survey-error=}"; shift ;;
        --markers-first-only) MARKERS_FIRST_ONLY="true"; shift ;;
        --sim-odom-drift)   need_value "$@"; ODOM_DRIFT="$2"; shift 2 ;;
        --sim-odom-drift=*) ODOM_DRIFT="${1#--sim-odom-drift=}"; shift ;;
        --lane-controller)   need_value "$@"; LANE_CONTROLLER="$2"; shift 2 ;;
        --lane-controller=*) LANE_CONTROLLER="${1#--lane-controller=}"; shift ;;
        --course-start)   need_value "$@"; COURSE_START="$2"; shift 2 ;;
        --course-start=*) COURSE_START="${1#--course-start=}"; shift ;;
        --course-markers)   need_value "$@"; COURSE_MARKERS="$2"; shift 2 ;;
        --course-markers=*) COURSE_MARKERS="${1#--course-markers=}"; shift ;;
        --course-pose-file)   need_value "$@"; COURSE_POSE_FILE="$2"; shift 2 ;;
        --course-pose-file=*) COURSE_POSE_FILE="${1#--course-pose-file=}"; shift ;;
        --start-pose-error)   need_value "$@"; START_POSE_ERROR="$2"; shift 2 ;;
        --start-pose-error=*) START_POSE_ERROR="${1#--start-pose-error=}"; shift ;;
        --lane-frame-dump)   need_value "$@"; LANE_FRAME_DUMP="$2"; shift 2 ;;
        --lane-frame-dump=*) LANE_FRAME_DUMP="${1#--lane-frame-dump=}"; shift ;;
        --gui)       GUI="true"; shift ;;
        --rover-speed) SPEED_PROFILE="rover"; shift ;;
        --lane-borrow) LANE_BORROW="true"; shift ;;
        --drive-mode)   need_value "$@"; DRIVE_MODE="$2"; shift 2 ;;
        --drive-mode=*) DRIVE_MODE="${1#--drive-mode=}"; shift ;;
        --domain)    need_value "$@"; DOMAIN="$2"; shift 2 ;;
        --domain=*)  DOMAIN="${1#--domain=}"; shift ;;
        --timeout)   need_value "$@"; STAGE_TIMEOUT="$2"; shift 2 ;;
        --timeout=*) STAGE_TIMEOUT="${1#--timeout=}"; shift ;;
        -h|--help)   sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1 (see --help)" >&2; exit 2 ;;
    esac
done
[[ "${DOMAIN}" =~ ^[0-9]+$ && "${DOMAIN}" -le 232 ]] || { echo "ERROR: --domain must be 0..232" >&2; exit 2; }
[[ "${DOMAIN}" != "0" ]] || { echo "ERROR: domain 0 is the real rover's; pick another" >&2; exit 2; }
[[ "${STAGE_TIMEOUT}" =~ ^[0-9]+$ ]] || { echo "ERROR: --timeout must be seconds" >&2; exit 2; }
[[ "${LANE_MARKINGS}" == "true" || "${LANE_MARKINGS}" == "false" ]] \
    || { echo "ERROR: --lane-markings must be true or false" >&2; exit 2; }
[[ -z "${SURVEY_ERROR}" || "${SURVEY_ERROR}" =~ ^[0-9]*\.?[0-9]+(,[0-9]+)?$ ]] \
    || { echo "ERROR: --marker-survey-error must be SIGMA[,SEED], e.g. 0.03,7" >&2; exit 2; }
[[ -z "${ODOM_DRIFT}" || "${ODOM_DRIFT}" =~ ^[0-9]*\.?[0-9]+,-?[0-9]*\.?[0-9]+$ ]] \
    || { echo "ERROR: --sim-odom-drift must be SCALE,YAW_DEG_PER_M, e.g. 1.02,0.3" >&2; exit 2; }
[[ "${LANE_CONTROLLER}" == "mppi" || "${LANE_CONTROLLER}" == "frenet" ]] \
    || { echo "ERROR: --lane-controller must be mppi or frenet" >&2; exit 2; }
NUM='-?[0-9]*\.?[0-9]+'
[[ -z "${COURSE_START}" || "${COURSE_START}" =~ ^(markers|remembered|auto|place:[A-Za-z0-9_]+|pose:${NUM},${NUM},${NUM})$ ]] \
    || { echo "ERROR: --course-start must be markers, place:NAME, pose:X,Y,YAW_DEG, remembered or auto" >&2; exit 2; }
[[ "${COURSE_MARKERS}" == "on" || "${COURSE_MARKERS}" == "off" ]] \
    || { echo "ERROR: --course-markers must be on or off" >&2; exit 2; }
[[ "${DRIVE_MODE}" == "speed_rate" || "${DRIVE_MODE}" == "manual" ]] \
    || { echo "ERROR: --drive-mode must be speed_rate or manual" >&2; exit 2; }
if [[ "${LANE_BORROW}" == "true" ]]; then
    [[ "${COURSE}" != "none" && -n "${COURSE}" ]] \
        || { echo "ERROR: --lane-borrow needs a course with lanes; not with --course none" >&2; exit 2; }
    [[ "${LANE_CONTROLLER}" == "frenet" ]] \
        || { echo "ERROR: --lane-borrow is a mode of the frenet lane controller; not with --lane-controller ${LANE_CONTROLLER}" >&2; exit 2; }
fi
[[ -z "${START_POSE_ERROR}" || "${START_POSE_ERROR}" =~ ^${NUM},${NUM},${NUM}$ ]] \
    || { echo "ERROR: --start-pose-error must be ALONG,ACROSS,YAW_DEG, e.g. 0.10,0.08,8" >&2; exit 2; }

NAME="sim_session_${DOMAIN}"
STATE_DIR="${XDG_RUNTIME_DIR:-/tmp}/${NAME}"
CT_DIR="/tmp/${NAME}"                 # in the container: RTAB-Map DB + params
CC_URL="${CC_URL:-http://localhost:8080}"
WORLD="warehouse"                     # Gazebo world name (the hall keeps it too)
IMU_TOPIC="/world/${WORLD}/model/ackermann/link/base_link/sensor/imu_sensor/imu"
AGENT_PORT=8888

# Exec only: compose `up` is never called here, so the host-side Tailscale
# resolution of dc.sh (which needs tailscale0 up) is not needed.
export ROS_DDS_MODE=local

# Environment of every process of the session (dc.sh passes it to each
# `dcomp exec`, including those of the start_*.sh scripts).
SESSION_ENV="SIM_SESSION=${NAME} ROS_DOMAIN_ID=${DOMAIN} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= GZ_PARTITION=${NAME} GZ_IP=127.0.0.1"
if [[ "${GUI}" == "true" ]]; then
    SESSION_ENV+=" DISPLAY=${DISPLAY:-:0}"
fi
export DC_EXEC_ENV="${SESSION_ENV}"

ROS_PREFIX='export CUDA_HOME=/usr/local/cuda CUDA_PATH=/usr/local/cuda; source /opt/ros/${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash;'

# ── helpers ────────────────────────────────────────────────────────────
T0=$(date +%s)
STAGE_T0=${T0}
STAGE_LINES=()
log()  { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
fail() {
    log "FAILED: $*"
    # Show the end of the log the message names, if any.
    local f
    f=$(grep -o "${STATE_DIR}/[a-z_0-9]*\.log" <<< "$*" | head -1) || true
    if [[ -n "${f}" && -f "${f}" ]]; then
        echo "--- last lines of ${f}:"
        sed 's/\x1b\[[0-9;]*m//g' "${f}" | tail -15
    fi
    echo ""
    echo "The session is left as it is for a look (tmux attach -t ${NAME}; logs in ${STATE_DIR})."
    echo "Stop it with: ./scripts/stop_sim_session.sh --domain ${DOMAIN}"
    exit 1
}
stage_done() {
    local now; now=$(date +%s)
    local line
    line=$(printf '%-34s %4ds (at +%ds)' "$1" "$((now - STAGE_T0))" "$((now - T0))")
    STAGE_LINES+=("${line}")
    echo "${line}" >> "${STATE_DIR}/stages.txt"
    log "READY: $1 ($((now - STAGE_T0)) s)"
    STAGE_T0=${now}
}
# Run a command in the container with the session environment.
in_ct() {
    dcomp exec -T ackermann_slam bash -c "${ROS_PREFIX} $1" 2>>"${STATE_DIR}/checks.log"
}
# Start a tmux window running a stage. $1 window name, then either
# `--script <repo script> [args]` (run with the session environment) or
# `--ct '<command in the container>'`. The pane's output goes to a log too.
new_window() {
    local win="$1" kind="$2"; shift 2
    local script="${STATE_DIR}/${win}.sh"
    {
        echo '#!/usr/bin/env bash'
        echo "cd $(printf '%q' "${PROJECT_DIR}")"
        echo "export DC_EXEC_ENV=$(printf '%q' "${SESSION_ENV}")"
        if [[ "${kind}" == "--script" ]]; then
            printf '%q ' "$@"; echo
        else
            echo 'source scripts/lib/dc.sh'
            echo 'export ROS_DDS_MODE=local'
            echo "dcomp exec ackermann_slam bash -c $(printf '%q' "${ROS_PREFIX} $1")"
        fi
        echo "echo; echo '[${win} exited]'; sleep infinity"
    } > "${script}"
    chmod +x "${script}"
    tmux new-window -d -t "${NAME}:" -n "${win}" "${script}"
    tmux pipe-pane -t "${NAME}:${win}" -o "cat >> '${STATE_DIR}/${win}.log'"
}
# Wait for parts of the session with scripts/lib/session_wait.py: one ROS
# node in the container does all waits of a stage (a ros2 command line call
# per check would be a DDS participant joining and leaving each time).
# $1 timeout in seconds for all steps together, then one triple per step:
#   STEP     a session_wait.py step (topic:, lifecycle:, text:, tf:, nodes:)
#   LABEL    logged as "waiting for LABEL ..." when the step starts (empty:
#            no line)
#   FAILURE  the failure text if the step does not pass; the helper's FAIL,
#            MISSING and NODES lines are logged first. Empty: not fatal,
#            return 1 (the helper's lines are in checks.log only).
# Leaves the text steps' matches in ROS_WAIT_MATCH and the nodes a nodes:
# step did not find in ROS_WAIT_MISSING.
ROS_WAIT_MATCH=()
ROS_WAIT_MISSING=""
ros_wait() {
    local timeout="$1"; shift
    local steps=() labels=() failures=() said=() cmd line i=0
    while (( $# >= 3 )); do
        steps+=("$1"); labels+=("$2"); failures+=("$3"); shift 3
    done
    cmd="python3 -u /workspace/scripts/lib/session_wait.py --timeout ${timeout}"
    for line in "${steps[@]}"; do cmd+=" $(printf '%q' "${line}")"; done
    ROS_WAIT_MATCH=()
    ROS_WAIT_MISSING=""
    [[ -z "${labels[0]}" ]] || log "waiting for ${labels[0]} ..."
    while IFS= read -r line; do
        echo "${line}" >> "${STATE_DIR}/checks.log"
        case "${line}" in
            "OK "*)
                i=$((i + 1))
                if (( i < ${#steps[@]} )) && [[ -n "${labels[i]}" ]]; then
                    log "waiting for ${labels[i]} ..."
                fi ;;
            "MATCH "*)   ROS_WAIT_MATCH+=("${line#MATCH }") ;;
            "MISSING "*) ROS_WAIT_MISSING="${line#MISSING }"; said+=("${line}") ;;
            "FAIL "*|"NODES "*) said+=("${line}") ;;
        esac
    done < <(in_ct "${cmd}")
    (( i < ${#steps[@]} )) || return 0
    [[ -n "${failures[i]}" ]] || return 1
    if (( ${#said[@]} )); then
        for line in "${said[@]}"; do log "  ${line}"; done
    else
        log "  session_wait.py gave no answer (see ${STATE_DIR}/checks.log)"
    fi
    fail "${failures[i]}"
}
# PIDs of the session's processes (environment marker; the container shares
# the host's process list), as stop_sim_session.sh finds them.
session_pids() {
    # grep exits 2 for the environ files of other users' processes: not an error here.
    { grep -lsz -x "SIM_SESSION=${NAME}" /proc/[0-9]*/environ 2>/dev/null || true; } \
        | sed -n 's|^/proc/\([0-9]*\)/environ$|\1|p' | sort -n
}
# PID of the session's simulation launch (ros2 launch robot_bringup); its
# course files are in the container's /tmp/course_map-<uid>/<pid>-*/.
launch_pid() {
    local pid
    for pid in $(session_pids); do
        if tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null \
                | grep -Eq '^[^ ]*python3 [^ ]*/ros2 launch robot_bringup '; then
            echo "${pid}"
            return 0
        fi
    done
    return 1
}
# For each node name: "NODE PID" with the pid of the session's process that
# runs it, or "NODE -" when none runs. launch_ros starts a named node with
# __node:=<name>; others are found by their program; the costmaps run in the
# controller and planner servers, telemetry_publisher in monitor_container.
node_pids() {
    python3 - "${NAME}" "$@" <<'EOF'
import os
import sys

session, nodes = sys.argv[1], sys.argv[2:]
HOSTED_BY = {'local_costmap': 'controller_server', 'global_costmap': 'planner_server',
             'telemetry_publisher': 'monitor_container'}
PROGRAM = {'ros_gz_bridge': 'parameter_bridge'}
marker = ('SIM_SESSION=' + session).encode()
procs = []
for p in sorted((d for d in os.listdir('/proc') if d.isdigit()), key=int):
    try:
        with open(f'/proc/{p}/environ', 'rb') as f:
            if marker not in f.read().split(b'\0'):
                continue
        with open(f'/proc/{p}/stat', 'rb') as f:
            if f.read().rsplit(b')', 1)[1].split()[0] in (b'Z', b'X'):
                continue
        with open(f'/proc/{p}/cmdline', 'rb') as f:
            argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
    except (OSError, IndexError):
        continue
    procs.append((p, argv))
for node in nodes:
    carrier = HOSTED_BY.get(node.rsplit('/', 1)[-1], node.rsplit('/', 1)[-1])
    program = PROGRAM.get(carrier, carrier)
    pid = next((p for p, argv in procs if f'__node:={carrier}' in argv), None) or \
        next((p for p, argv in procs if any(os.path.basename(a) == program for a in argv[:2])), None)
    print(node, pid or '-')
EOF
}

# ── preconditions ──────────────────────────────────────────────────────
if ! dcomp ps --services --filter status=running 2>/dev/null | grep -qx ackermann_slam; then
    echo "ERROR: the dev container (compose service ackermann_slam) is not running." >&2
    echo "       Start it first (ROS_DDS_MODE=local is enough for the simulation)." >&2
    exit 1
fi
if tmux has-session -t "${NAME}" 2>/dev/null; then
    echo "ERROR: tmux session ${NAME} exists: a session on domain ${DOMAIN} is running." >&2
    echo "       Stop it first: ./scripts/stop_sim_session.sh --domain ${DOMAIN}" >&2
    exit 1
fi
# grep exits 2 for the environ files of other users' processes even when it
# found matches, so its output is tested, not its status.
if [[ -n "$(grep -lsz -x "SIM_SESSION=${NAME}" /proc/[0-9]*/environ 2>/dev/null || true)" ]]; then
    echo "ERROR: processes of ${NAME} are still running. Stop them first:" >&2
    echo "       ./scripts/stop_sim_session.sh --domain ${DOMAIN}" >&2
    exit 1
fi
if ss -Hlun "sport = :${AGENT_PORT}" | grep -q .; then
    echo "ERROR: UDP port ${AGENT_PORT} is taken (another MicroXRCE agent?). PX4 SITL needs it." >&2
    exit 1
fi
if pgrep -x px4 >/dev/null; then
    echo "ERROR: a PX4 SITL (px4) is already running on this machine; one at a time." >&2
    exit 1
fi

# Course argument: a name, a file inside the repository, or none.
COURSE_ARGS=""
COURSE_LABEL="none (plain ${WORLD} world)"
if [[ "${COURSE}" != "none" && -n "${COURSE}" ]]; then
    if [[ "${COURSE}" == */* || -f "${COURSE}" ]]; then
        host_path="$(realpath -e "${COURSE}" 2>/dev/null)" \
            || { echo "ERROR: course file ${COURSE} not found" >&2; exit 2; }
        [[ "${host_path}" == "${PROJECT_DIR}/"* ]] \
            || { echo "ERROR: the course file must be inside ${PROJECT_DIR} (the container sees only that)" >&2; exit 2; }
        COURSE_ARG="/workspace/${host_path#"${PROJECT_DIR}/"}"
    else
        COURSE_ARG="${COURSE}"
    fi
    COURSE_ARGS="course:=${COURSE_ARG} lane_markings:=${LANE_MARKINGS}"
    COURSE_LABEL="${COURSE_ARG}"
    if [[ -n "${START_PLACE}" ]]; then
        COURSE_ARGS+=" start:=${START_PLACE}"
        COURSE_LABEL+=" (start: ${START_PLACE})"
    else
        COURSE_LABEL+=" (start: the course's own)"
    fi
    COURSE_LABEL+=", lane markings ${LANE_MARKINGS}"
    if [[ -n "${SURVEY_ERROR}" ]]; then
        COURSE_ARGS+=" course_marker_survey_error:=${SURVEY_ERROR}"
        COURSE_LABEL+=", TEST SETTING marker survey error ${SURVEY_ERROR}"
    fi
    if [[ "${MARKERS_FIRST_ONLY}" == "true" ]]; then
        COURSE_ARGS+=" course_markers_first_only:=true"
        COURSE_LABEL+=", TEST SETTING markers: first fit only"
    fi
    if [[ -n "${COURSE_START}" ]]; then
        COURSE_ARGS+=" course_start:=${COURSE_START}"
        COURSE_LABEL+=", course start ${COURSE_START}"
    fi
    if [[ "${COURSE_MARKERS}" == "off" ]]; then
        COURSE_ARGS+=" course_markers:=false"
        COURSE_LABEL+=", markers off"
    fi
    if [[ -n "${COURSE_POSE_FILE}" ]]; then
        COURSE_ARGS+=" course_pose_file:=${COURSE_POSE_FILE}"
        COURSE_LABEL+=", pose file ${COURSE_POSE_FILE}"
    fi
    if [[ -n "${START_POSE_ERROR}" ]]; then
        COURSE_ARGS+=" course_start_error:=${START_POSE_ERROR}"
        COURSE_LABEL+=", TEST SETTING start pose error ${START_POSE_ERROR}"
    fi
    if [[ -n "${LANE_FRAME_DUMP}" ]]; then
        COURSE_ARGS+=" lane_frame_dump:=${LANE_FRAME_DUMP}"
        COURSE_LABEL+=", DIAGNOSIS lane frame dump ${LANE_FRAME_DUMP}"
    fi
fi

GZ_WORLD_FILE="/workspace/install/description_robot/share/description_robot/worlds/${WORLD}.sdf"

# Speed profile (see the header).
NAV2_SPEED_FILE="/workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/config/nav2_params_sim_speed.yaml"
DRIVE_CALIBRATION_FILE="/workspace/install/px4_bringup/share/px4_bringup/config/sim_drive_calibration.yaml"
PX4_SITL_SPEED_ARGS=()
if [[ "${SPEED_PROFILE}" == "sim" ]]; then
    PX4_SITL_SPEED_ARGS=(--fast-wheels)
    SPEED_LABEL="simulator profile: lanes up to 2.0 m/s (0.30 m/s at least), 3.85 m/s at full throttle"
else
    SPEED_LABEL="rover profile (--rover-speed): lanes 0.30 m/s, 1.155 m/s at full throttle"
fi
# Drive mode (see the header): the px4_bringup node that runs, the name it registers with PX4
# (and reports on /px4_modes/drive_mode_status, which rover_monitor's verdict follows).
if [[ "${DRIVE_MODE}" == "speed_rate" ]]; then
    MODE_NODE="/rover_speed_rate_mode"
    MODE_NAME="Rover Speed Rate"
    DRIVE_LABEL="Rover Speed Rate (--drive-mode speed_rate): speed and yaw rate, closed by PX4"
else
    MODE_NODE="/rover_manual_mode"
    MODE_NAME="RoverManual"
    DRIVE_LABEL="RoverManual (--drive-mode manual): open-loop throttle and steering, as the rover boots"
fi
if [[ "${GUI}" == "true" ]]; then
    GAZEBO_ARGS="-r ${GZ_WORLD_FILE}"
else
    GAZEBO_ARGS="-s -r ${GZ_WORLD_FILE}"
fi

# A fresh state directory; results of earlier scenario runs stay.
if [[ -d "${STATE_DIR}" ]]; then
    find "${STATE_DIR}" -mindepth 1 -maxdepth 1 ! -name scenarios -exec rm -rf {} +
fi
mkdir -p "${STATE_DIR}"
# Who started the session: a Claude session (its id) or a person.
STARTED_BY="user"
[[ -z "${CLAUDE_CODE_SESSION_ID:-}" ]] || STARTED_BY="claude:${CLAUDE_CODE_SESSION_ID}"
echo "${STARTED_BY}" > "${STATE_DIR}/owner"

# A wrong course or place would only show as a launch error in the sim pane
# and a stage timeout: check both first (same lookup as robot_bringup). The
# check also prints what session.env and stage 7 need: the course's name (its
# file name), file and start place, and its roads and painted lines (they
# decide which course nodes run).
COURSE_NAME=""
COURSE_FILE=""
COURSE_SIM_START=""
COURSE_ROADS=0
COURSE_LINES=0
if [[ -n "${COURSE_ARGS}" ]]; then
    check=$(in_ct "python3 - '${COURSE_ARG}' '${START_PLACE}' <<'EOF'
import os, sys
from ament_index_python.packages import get_package_share_directory
from course_map.course import load_course
value, place = sys.argv[1], sys.argv[2]
path = value
if not os.path.isfile(path):
    name = value if value.endswith('.yaml') else value + '.yaml'
    path = os.path.join(get_package_share_directory('course_map'), 'config', 'courses', name)
if not os.path.isfile(path):
    print('no course file or course named ' + value); sys.exit(1)
course = load_course(path)
names = sorted(p.name for p in course.places)
if place and place != 'none' and place not in names:
    print('course %s has no place %s (places: %s)' % (course.name, place, ', '.join(names))); sys.exit(1)
lines = 0
if course.roads:
    from course_map import geometry
    lines = len(geometry.build(course).paint)
print('COURSE_NAME=' + os.path.splitext(os.path.basename(path))[0])
print('COURSE_FILE=' + os.path.realpath(path))
print('COURSE_SIM_START=' + (course.sim_start or ''))
print('COURSE_ROADS=%d' % len(course.roads))
print('COURSE_LINES=%d' % lines)
EOF
") || { echo "ERROR: ${check:-course check failed}" >&2; exit 2; }
    while IFS='=' read -r key value; do
        case "${key}" in
            COURSE_NAME|COURSE_FILE|COURSE_SIM_START|COURSE_ROADS|COURSE_LINES)
                printf -v "${key}" '%s' "${value}" ;;
        esac
    done <<< "${check}"
fi
if [[ "${LANE_BORROW}" == "true" ]] && (( COURSE_ROADS == 0 )); then
    echo "ERROR: --lane-borrow needs a course with lanes; ${COURSE} has no roads" >&2
    exit 2
fi
# The speed profile's files come from the install space: a build that
# predates them fails here instead of in a launch pane. The drive calibration
# is RoverManual's (manual mode only).
if [[ "${SPEED_PROFILE}" == "sim" ]]; then
    NEEDED_FILES="test -f '${NAV2_SPEED_FILE}'"
    [[ "${DRIVE_MODE}" != "manual" ]] || NEEDED_FILES+=" && test -f '${DRIVE_CALIBRATION_FILE}'"
    in_ct "${NEEDED_FILES}" \
        || { echo "ERROR: ${NAV2_SPEED_FILE} or ${DRIVE_CALIBRATION_FILE} is not installed (build ackermann_nav2_bringup and px4_bringup, or use --rover-speed)" >&2; exit 2; }
fi
# A build that predates the drive_mode launch argument would refuse it in a launch pane.
in_ct "grep -q \"'drive_mode'\" /workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/launch/nav2_bringup.launch.py && grep -q \"'drive_mode'\" /workspace/install/rover_monitor/share/rover_monitor/launch/monitor.launch.py && grep -q \"'drive_mode'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py" \
    || { echo "ERROR: the installed robot_bringup, ackermann_nav2_bringup or rover_monitor has no drive_mode launch argument (build them)" >&2; exit 2; }
: > "${STATE_DIR}/stages.txt"

echo "Simulator session ${NAME}"
echo "  Course:        ${COURSE_LABEL}"
echo "  Gazebo:        $([[ "${GUI}" == "true" ]] && echo "with window (DISPLAY ${DISPLAY:-:0})" || echo headless)"
echo "  ROS domain:    ${DOMAIN} (localhost discovery, no static peers)"
echo "  gz partition:  ${NAME} (GZ_IP=127.0.0.1)"
echo "  Drive mode:    ${DRIVE_LABEL}"
echo "  Drive:         reversible ESC, mode selects itself while disarmed"
echo "  Speed:         ${SPEED_LABEL}"
if [[ -n "${COURSE_ARGS}" ]]; then
    echo "  Sim odometry:  starts at zero where the rover is placed; PX4 gets it through the VO bridge only"
else
    echo "  Sim odometry:  Gazebo world pose; PX4 gets it through the VO bridge only"
fi
[[ -z "${ODOM_DRIFT}" ]] || echo "  TEST SETTING:  sim odometry drifts (scale, deg per metre) ${ODOM_DRIFT}"
if [[ -z "${COURSE_ARGS}" ]]; then
    echo "  Goals:         MPPI (no course, no lanes)"
elif [[ "${LANE_CONTROLLER}" == "frenet" ]]; then
    echo "  Lane goals:    frenet controller (FollowLane); free space MPPI"
    if [[ "${LANE_BORROW}" == "true" ]]; then
        echo "  Lane borrow:   on (--lane-borrow): passes a blocked lane through the oncoming lane where allowed"
    else
        echo "  Lane borrow:   off: stops before a box in its lane"
    fi
else
    echo "  Lane goals:    MPPI (FollowPath), as free space"
fi
echo "  RTAB-Map DB:   container:${CT_DIR}/rtabmap.db (new each start)"
echo "  tmux session:  ${NAME}    logs: ${STATE_DIR}"
echo ""

# Throwaway RTAB-Map database and the parameter file that points to it.
in_ct "rm -rf '${CT_DIR}' && mkdir -p '${CT_DIR}' && printf '%s\n' '/**:' '  ros__parameters:' '    database_path: \"${CT_DIR}/rtabmap.db\"' > '${CT_DIR}/rtabmap_db.yaml'" \
    || fail "could not prepare ${CT_DIR} in the container"

tmux new-session -d -s "${NAME}" -n info \
    "echo 'Simulator session ${NAME}: windows agent, sim, px4 (pxh> shell), px4_bringup, monitor.'; echo 'Stop: ./scripts/stop_sim_session.sh --domain ${DOMAIN}'; sleep infinity"

# Control Center check: fresh health (and PX4 connected when $1 = px4).
cc_health_ok() {
    curl -sf -m 3 "${CC_URL}/api/status" | python3 -c '
import json, sys
d = json.load(sys.stdin).get("health") or {}
h = d.get("data") or {}
fresh = h and not d.get("stale", True)
px4 = (h.get("px4") or {}).get("connected") if h else False
sys.exit(0 if fresh and (sys.argv[1] != "px4" or px4) else 1)
' "$1" 2>/dev/null
}
wait_cc() {
    local what="$1" label="$2" deadline=$((SECONDS + 60))
    log "waiting for the Control Center (${CC_URL}) to show ${label} ..."
    while (( SECONDS < deadline )); do
        cc_health_ok "${what}" && return 0
        sleep 1
    done
    log "WARNING: the Control Center at ${CC_URL} does not show ${label} (is it running?)"
    return 1
}

# ── 1. MicroXRCE-DDS agent ─────────────────────────────────────────────
log "Stage 1: MicroXRCE-DDS agent (UDP ${AGENT_PORT})"
new_window agent --script ./scripts/start_microxrce_agent.sh "${AGENT_PORT}"
log "waiting for the agent to listen on UDP ${AGENT_PORT} ..."
deadline=$((SECONDS + 60))
until ss -Hlun "sport = :${AGENT_PORT}" | grep -q .; do
    (( SECONDS < deadline )) || fail "MicroXRCE agent does not listen on UDP ${AGENT_PORT} (log ${STATE_DIR}/agent.log)"
    sleep 0.5
done
stage_done "1 MicroXRCE agent"

# ── 2. Simulation: Gazebo, course, RTAB-Map, Nav2 ─────────────────────
log "Stage 2: simulation (robot_bringup)"
SIM_CMD="ros2 launch robot_bringup robot_bringup.launch.py"
SIM_CMD+=" use_gazebo:=true use_sim_time:=true enable_px4_sitl:=true"
SIM_CMD+=" depth_camera:=d435i rtabmap:=true localization:=false delete_db_on_start:=false"
SIM_CMD+=" extra_rtabmap_params_file:=${CT_DIR}/rtabmap_db.yaml"
SIM_CMD+=" rtabmap_vis_estimation_type:=1 rtabmap_vis_max_depth:=4.0 rtabmap_vis_min_inliers:=10 rtabmap_kp_detector_strategy:=6"
SIM_CMD+=" nav2:=true nav2_controller:=mppi reversible_drive:=true rviz:=false"
# The odometry origin is robot_bringup's default: with a course the T265
# odometry starts at zero where the rover is placed, as the real T265 does at
# boot. PX4 gets it only through the VO bridge (the rover model keeps
# Gazebo's own odometry away from PX4's gz_bridge), as on the rover.
SIM_CMD+=" ${COURSE_ARGS}"
SIM_CMD+=" lane_controller:=${LANE_CONTROLLER} drive_mode:=${DRIVE_MODE}"
[[ "${LANE_BORROW}" != "true" ]] || SIM_CMD+=" lane_borrow:=true"
[[ "${SPEED_PROFILE}" != "sim" ]] || SIM_CMD+=" nav2_speed_params:=${NAV2_SPEED_FILE}"
[[ -z "${ODOM_DRIFT}" ]] || SIM_CMD+=" sim_odom_drift:=${ODOM_DRIFT}"
SIM_CMD+=" 'gazebo_args:=${GAZEBO_ARGS}'"
new_window sim --ct "${SIM_CMD}"
log "waiting for the rover's IMU in Gazebo (${IMU_TOPIC}) ..."
in_ct "deadline=\$((SECONDS + ${STAGE_TIMEOUT}));
    until timeout 10 gz topic -e -n 1 -t '${IMU_TOPIC}' 2>/dev/null | grep -q angular_velocity; do
        (( SECONDS < deadline )) || exit 1; sleep 1
    done" || fail "no IMU data from Gazebo within ${STAGE_TIMEOUT} s (log ${STATE_DIR}/sim.log)"
log "checking that Gazebo answers a service call (/gazebo/worlds) ..."
worlds=$(in_ct "gz service -s /gazebo/worlds --reqtype gz.msgs.Empty --reptype gz.msgs.StringMsg_V --timeout 5000 --req ''") \
    || fail "Gazebo does not answer /gazebo/worlds"
grep -q "\"${WORLD}\"" <<< "${worlds}" || fail "Gazebo world is not '${WORLD}': ${worlds}"
stage_done "2 Gazebo + rover IMU"

# ── 3. rover_monitor → Control Center (the page shows the rover now) ───
log "Stage 3: rover_monitor with telemetry to the local MQTT broker"
MON_CMD="ros2 launch rover_monitor monitor.launch.py use_sim_time:=true use_gazebo:=true"
MON_CMD+=" depth_camera:=d435i tracking_expect_stream:=false enable_telemetry:=true bench_mode:=false"
MON_CMD+=" publisher_config_file:=/workspace/src/rover_monitor/config/publisher.localhost.yaml"
MON_CMD+=" drive_mode:=${DRIVE_MODE}"
new_window monitor --ct "${MON_CMD}"
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/monitor/health$' "rover health (/monitor/health)" "no /monitor/health (log ${STATE_DIR}/monitor.log)"
if wait_cc any "fresh rover health"; then
    stage_done "3 rover_monitor + Control Center"
else
    stage_done "3 rover_monitor (CC not confirmed)"
fi

# ── 4. PX4 SITL ────────────────────────────────────────────────────────
log "Stage 4: PX4 SITL (reversible ESC, as the rover; 0 = stop, as PX4's speed modes assume)"
new_window px4 --script ./scripts/start_px4_sitl.sh --reversible-drive "${PX4_SITL_SPEED_ARGS[@]+"${PX4_SITL_SPEED_ARGS[@]}"}"
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/fmu/out/vehicle_status(_v[0-9]+)?$' "PX4 vehicle status on ROS" \
    "no PX4 vehicle status within ${STAGE_TIMEOUT} s (log ${STATE_DIR}/px4.log)"
grep -aq "gz_bridge.*world: ${WORLD}" "${STATE_DIR}/px4.log" \
    || log "WARNING: PX4's log does not show its Gazebo bridge on world ${WORLD} yet"
stage_done "4 PX4 SITL"

# ── 5. px4_bringup: the drive mode + VO bridge ─────────────────────────
log "Stage 5: px4_bringup (${MODE_NAME} + VO bridge)"
PX4B_CMD="ros2 launch px4_bringup px4_bringup.launch.py enable_mode_node:=true mode_type:=${DRIVE_MODE}"
PX4B_CMD+=" enable_vo_bridge:=true odom_topic:=/t265/odom_base enable_vehicle_odometry:=true"
PX4B_CMD+=" reversible_drive:=true auto_activate:=true use_sim_time:=true"
# RoverManual's own full-throttle speed; Rover Speed Rate takes PX4's RO_MAX_THR_SPEED.
if [[ "${SPEED_PROFILE}" == "sim" && "${DRIVE_MODE}" == "manual" ]]; then
    PX4B_CMD+=" drive_calibration:=${DRIVE_CALIBRATION_FILE}"
fi
new_window px4_bringup --ct "${PX4B_CMD}"
# The announcement is latched (transient local): session_wait.py takes the
# QoS from its publisher.
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/px4_modes/announce$' "the drive mode's announcement (/px4_modes/announce)" \
    "${MODE_NAME} did not announce itself (log ${STATE_DIR}/px4_bringup.log)" \
    'topic:^/fmu/in/vehicle_visual_odometry$' "odometry to PX4 (/fmu/in/vehicle_visual_odometry)" \
    "no odometry reaches PX4 (log ${STATE_DIR}/px4_bringup.log)"
wait_cc px4 "PX4 connected" || true
stage_done "5 px4_bringup"

# ── 6. Nav2 and RTAB-Map ───────────────────────────────────────────────
log "Stage 6: Nav2 active, RTAB-Map publishing"
# RTAB-Map's info topic is /info in this launch (not /rtabmap/info).
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/(rtabmap/)?info$' "RTAB-Map (/info)" "RTAB-Map publishes nothing (log ${STATE_DIR}/sim.log)" \
    'lifecycle:/bt_navigator=active' "Nav2's bt_navigator to be active" \
    "Nav2 did not become active (log ${STATE_DIR}/sim.log)"
stage_done "6 Nav2 active"

# ── 7. The nodes a drive needs, in the ROS graph ──────────────────────
log "Stage 7: the nodes a drive needs in the ROS graph"
# Taken from healthy sessions. Which course nodes run depends on the course:
# the course localizer with any course, the route server and its relay with
# roads (lanes), the lane marking localizer with painted lines and lane
# markings on. Lane controller and markers on/off do not change the set.
DRIVE_NODES="/robot_state_publisher,/ros_gz_bridge,/sim_t265_odom_relay,/rgbd_sync,/rtabmap,/rgbd_to_scan"
DRIVE_NODES+=",/controller_server,/planner_server,/behavior_server,/bt_navigator,/velocity_smoother"
DRIVE_NODES+=",/collision_monitor,/lifecycle_manager_navigation,/local_costmap/local_costmap"
DRIVE_NODES+=",/global_costmap/global_costmap,${MODE_NODE},/px4_vision_odom,/px4_vehicle_odometry"
DRIVE_NODES+=",/telemetry_publisher"
if [[ -n "${COURSE_ARGS}" ]]; then
    DRIVE_NODES+=",/course_localizer"
    (( COURSE_ROADS == 0 )) || DRIVE_NODES+=",/route_server,/route_plan_relay"
    [[ "${LANE_MARKINGS}" != "true" ]] || (( COURSE_LINES == 0 )) || DRIVE_NODES+=",/lane_marking_localizer"
fi
# Everything was up by stage 6, so a node still missing after a minute will
# not come: Fast DDS in this image has a discovery fault that leaves a node
# running at 0 % CPU but gone from the graph, and only a restart clears it.
NODES_TIMEOUT=$(( STAGE_TIMEOUT < 60 ? STAGE_TIMEOUT : 60 ))
if ! ros_wait "${NODES_TIMEOUT}" "nodes:${DRIVE_NODES}" "the nodes a drive needs in the ROS graph" ""; then
    if [[ -z "${ROS_WAIT_MISSING}" ]]; then
        fail "the ROS graph could not be read (see ${STATE_DIR}/checks.log)"
    fi
    # shellcheck disable=SC2086  # one argument per node name
    while read -r node pid; do
        if [[ "${pid}" == "-" ]]; then
            log "${node}: not in the ROS graph and its process is not running (logs in ${STATE_DIR})"
        else
            log "${node} (pid ${pid}): alive but not in the ROS graph: restart the session"
        fi
    done < <(node_pids ${ROS_WAIT_MISSING})
    fail "not every node a drive needs is in the ROS graph (missing: ${ROS_WAIT_MISSING})"
fi
# TEST ONLY, from the environment (not an option): SIM_SESSION_TEST_STEP holds one
# more session_wait.py step for stage 7, e.g. 'topic:^/no_such_topic$', to show
# how a wait that does not pass is reported.
if [[ -n "${SIM_SESSION_TEST_STEP:-}" ]]; then
    log "TEST SETTING: SIM_SESSION_TEST_STEP ${SIM_SESSION_TEST_STEP}"
    ros_wait 20 "${SIM_SESSION_TEST_STEP}" "the test step ${SIM_SESSION_TEST_STEP}" \
        "the test step ${SIM_SESSION_TEST_STEP} did not pass (SIM_SESSION_TEST_STEP)"
fi
stage_done "7 drive nodes in the ROS graph"

if [[ "${COURSE}" != "none" && -n "${COURSE}" ]]; then
    # With a start position other than the markers the localizer's status
    # says what is true (course -> map is published from the start, before
    # the lane lines back it); with markers only, course -> map means two
    # markers were seen.
    COURSE_POS=""
    if [[ "${COURSE_MARKERS}" == "off" || ( -n "${COURSE_START}" && "${COURSE_START}" != "markers" ) ]]; then
        if ros_wait 15 'text:/course_localizer/status:position=[a-z]*;source=[a-z_]*' "" ""; then
            COURSE_POS="${ROS_WAIT_MATCH[0]:-}"
        fi
    fi
    if [[ -n "${COURSE_POS}" ]]; then
        pos="${COURSE_POS%%;*}"; pos="${pos#position=}"
        src="${COURSE_POS##*source=}"
        case "${pos}" in
            confirmed)   if [[ "${src}" == "markers" ]]; then
                             log "course position confirmed by a marker fit"
                         else
                             log "course position confirmed by the lane lines (start: ${src:-none})"
                         fi ;;
            unconfirmed) log "course position from the start (${src:-none}), not yet confirmed by the lane lines" ;;
            *)           log "WARNING: course position unknown (start: ${src:-none}): see /course_localizer/status" ;;
        esac
    elif ros_wait 15 'tf:course>map' "" ""; then
        log "course -> map is known (two markers seen)"
    else
        log "course -> map not known yet: it comes once two markers are seen"
    fi
fi
# The rover's own arming verdict as the page shows it (PX4 needs some
# seconds after the VO bridge starts before its position checks pass). The
# verdict follows the drive mode rover_monitor was started for (drive_mode).
curl -sf -m 3 "${CC_URL}/api/status" | python3 -c '
import json, sys
h = (json.load(sys.stdin).get("health") or {}).get("data") or {}
r = h.get("readiness") or {}
print("[readiness] %s, ready to arm: %s, drive mode %s (%s)" % (r.get("state"), bool(r.get("readyToArm")),
      r.get("driveMode"), r.get("driveModeState")))
for i in r.get("items", []):
    print("    %s %s: %s" % (i.get("severity"), i.get("part"), i.get("message")))
if r.get("driveMode") != sys.argv[1]:
    print("    WARNING: the verdict names drive mode %r, the session runs %r" % (r.get("driveMode"), sys.argv[1]))
' "${MODE_NAME}" 2>/dev/null || log "Control Center not reachable for the readiness verdict"

# The options the session runs with, for run_scenario.sh (host) and the
# scenario runner (container). LAUNCH_PID tells a running session from an
# ended one; LANE_MAP is the lane map this launch generated.
LAUNCH_PID="$(launch_pid)" || LAUNCH_PID=""
[[ -n "${LAUNCH_PID}" ]] \
    || log "WARNING: the simulation's launch process was not found; session.env names no LAUNCH_PID"
LANE_MAP=""
if [[ -n "${LAUNCH_PID}" ]] && (( COURSE_ROADS > 0 )); then
    LANE_MAP="$(in_ct "ls -d /tmp/course_map-\$(id -u)/${LAUNCH_PID}-*/lane_map.json 2>/dev/null | head -1")" \
        || LANE_MAP=""
fi
EFFECTIVE_COURSE_START=""
[[ -z "${COURSE_ARGS}" ]] || EFFECTIVE_COURSE_START="${COURSE_START:-markers}"
SESSION_ENV_TEXT="$(
    echo "# Options of the simulator session ${NAME}, written by start_sim_session.sh once"
    echo "# the session was ready. Values are shell-quoted. Read by run_scenario.sh and the"
    echo "# scenario runner; stop_sim_session.sh removes the host's copy."
    for kv in \
        "SESSION_NAME=${NAME}" \
        "SESSION_STARTED=$(date -d "@${T0}" -Iseconds)" \
        "SESSION_READY=$(date -Iseconds)" \
        "LAUNCH_PID=${LAUNCH_PID}" \
        "STARTED_BY=${STARTED_BY}" \
        "DOMAIN=${DOMAIN}" \
        "GZ_PARTITION=${NAME}" \
        "GZ_IP=127.0.0.1" \
        "WORLD=${WORLD}" \
        "COURSE=${COURSE}" \
        "COURSE_NAME=${COURSE_NAME}" \
        "COURSE_FILE=${COURSE_FILE}" \
        "START_PLACE=${START_PLACE:-${COURSE_SIM_START}}" \
        "LANE_MAP=${LANE_MAP}" \
        "LANE_CONTROLLER=${LANE_CONTROLLER}" \
        "SPEED_PROFILE=${SPEED_PROFILE}" \
        "LANE_BORROW=${LANE_BORROW}" \
        "DRIVE_MODE=${DRIVE_MODE}" \
        "LANE_MARKINGS=${LANE_MARKINGS}" \
        "COURSE_MARKERS=${COURSE_MARKERS}" \
        "COURSE_START=${EFFECTIVE_COURSE_START}" \
        "COURSE_POSE_FILE=${COURSE_POSE_FILE}" \
        "MARKER_SURVEY_ERROR=${SURVEY_ERROR}" \
        "MARKERS_FIRST_ONLY=${MARKERS_FIRST_ONLY}" \
        "SIM_ODOM_DRIFT=${ODOM_DRIFT}" \
        "START_POSE_ERROR=${START_POSE_ERROR}" \
        "LANE_FRAME_DUMP=${LANE_FRAME_DUMP}" \
        "GUI=${GUI}"; do
        printf '%s=%q\n' "${kv%%=*}" "${kv#*=}"
    done
)"
printf '%s\n' "${SESSION_ENV_TEXT}" > "${STATE_DIR}/session.env"
in_ct "printf '%s\n' $(printf '%q' "${SESSION_ENV_TEXT}") > '${CT_DIR}/session.env'" \
    || fail "could not write ${CT_DIR}/session.env in the container"

echo ""
echo "Stage times:"
printf '  %s\n' "${STAGE_LINES[@]}"
echo "  total                              $(( $(date +%s) - T0 ))s"
echo ""
echo "Session ${NAME} is up. Control Center: ${CC_URL}"
echo "  Drive mode ${MODE_NAME} (${DRIVE_MODE}) selects itself while disarmed; arm, then drive or send a goal."
echo "  Panes: tmux attach -t ${NAME}    Logs: ${STATE_DIR}"
echo "  Options: ${STATE_DIR}/session.env (container: ${CT_DIR}/session.env)"
echo "  Driving scenarios: ./scripts/run_scenario.sh NAME --domain ${DOMAIN}"
echo "  ROS on the host side: ROS_DOMAIN_ID=${DOMAIN} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS="
echo "  Stop: ./scripts/stop_sim_session.sh --domain ${DOMAIN}"
