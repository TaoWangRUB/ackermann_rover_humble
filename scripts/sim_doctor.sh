#!/usr/bin/env bash
# Is the simulator session healthy, and may I use it? Read-only: it starts,
# stops and builds nothing.
#
# Usage (from host):
#   ./scripts/sim_doctor.sh                # the session on domain 78
#   ./scripts/sim_doctor.sh --domain 77    # another session
#   ./scripts/sim_doctor.sh --preflight    # before a session is started: is the laptop free?
#
# One line per check:  PASS|WARN|FAIL|SKIP  <check>: <what was measured> (<limit>)
# then a line with the counts. Exit code: 0 no FAIL, 1 any FAIL, 2 wrong
# arguments. A SKIP is a check that could not run because the session check
# failed: it is not a pass.
#
# Checks of a running session (scripts/start_sim_session.sh --domain N):
#   session           ${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/session.env
#                     exists (the start writes it only when all stages are
#                     ready), its LAUNCH_PID runs and carries the session's
#                     SIM_SESSION marker, tmux session sim_session_<domain>
#                     exists. When this fails, the other session checks are
#                     skipped.
#   processes         among the processes that carry SIM_SESSION=sim_session_<domain>
#                     (the scan of stop_sim_session.sh): MicroXRCEAgent, px4,
#                     the Gazebo server (gz sim -s), rtabmap and the ros2
#                     launch of robot_bringup, rover_monitor and px4_bringup.
#   owner             who started the session (file owner in the state
#                     directory, written by start_sim_session.sh): PASS when
#                     it is this Claude session (claude:$CLAUDE_CODE_SESSION_ID)
#                     or when CLAUDE_CODE_SESSION_ID is unset (a person runs
#                     the doctor); WARN otherwise: not yours to restart, stop
#                     or build under.
#   drive_mode        DRIVE_MODE of session.env: speed_rate PASS, manual WARN
#                     (RoverManual results do not validate driving behaviour).
#   real_time_factor  Gazebo's pace: the sim time Gazebo's /stats advances over
#                     about 2 s of wall time (two reads in the container, gz
#                     partition of the session, GZ_IP=127.0.0.1). PASS at
#                     0.40 or more. (The real_time_factor field of /stats is
#                     the pace of a single 1 ms step and scatters from 0.1 to
#                     0.6 between neighbouring steps; it is not used.)
#   control_center    ${CC_URL:-http://localhost:8080}/api/ego answers 200 and
#                     its seq advances between two reads 1 s apart.
#   logs              sim.log, px4.log, px4_bringup.log, monitor.log of the
#                     session: FAIL on "process has died" or a Python
#                     Traceback; WARN listing up to 5 distinct [ERROR] lines
#                     (in px4.log also PX4's own "ERROR [module]" lines)
#                     that are not known noise (KNOWN_NOISE below).
#   source_after_start files under src/ of the tree the container runs from,
#                     changed after SESSION_STARTED: WARN, the session runs
#                     the code from before them.
# Checks of the laptop, also with --preflight (at the end):
#   simulator_free    (--preflight only) no process carries a SIM_SESSION=
#                     marker, no px4 runs, UDP 8888 is free, and no Gazebo
#                     simulator (a gz sim command line, direct or through
#                     ruby, server or GUI) runs outside a session, e.g. the
#                     one of check_course_sim.sh (named with its pid and
#                     GZ_PARTITION): one simulator at a time on this laptop.
#   build_idle        no colcon runs: FAIL for a colcon build whose working
#                     directory is the tree the container has at /workspace
#                     (a container process reads /workspace from the host;
#                     it rewrites the install a session runs from: wait for
#                     it); WARN for any other colcon (a test run, or a build
#                     in a worktree folder: its load lowers the real-time
#                     factor). Matched on the command line, not on comm.
#   build_fresh       for each package under src/ with build/<pkg>/colcon_build.rc
#                     (colcon rewrites that file at the end of every build
#                     job of the package): sources that need a rebuild
#                     (C/C++, CMakeLists.txt, package.xml, msg/srv/action,
#                     setup.py/cfg) newer than it, or a last build that
#                     failed (the file holds its exit code). WARN.
#   control_center_image  the running Control Center container's image is
#                     older than the last commit under control_center/: WARN.
#                     No line when that container does not run.
#   laptop            CPU clock (WARN below 2000 MHz with a 1-min load above
#                     4: clamped, check the charger), USB-C charger power
#                     of the online ucsi-source-psy supplies (WARN below
#                     100 W; this laptop's own charger is 130 W), swap used,
#                     load. WARN only. The charger figure is what UCSI
#                     reports, not a measurement of the power drawn: per
#                     supply the larger of voltage_now x current_now and
#                     voltage_max x current_max (voltage_now read 5 V with
#                     the battery charging under load, 2026-12-12), with
#                     the raw values printed.
#
# The tree that is checked (build_fresh, source_after_start) is the one the
# dev container mounts at /workspace (docker inspect of the running
# container); without a running container, the directory whose
# docker/docker-compose.yml these scripts use (scripts/lib/dc.sh PROJECT_DIR).
# From a git worktree these are not the same: the container runs the main
# checkout.
#
# Environment (for tests): SIM_DOCTOR_PROC (default /proc),
# SIM_DOCTOR_POWER_DIR (default /sys/class/power_supply), CC_URL.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

DOMAIN="78"
PREFLIGHT=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        --domain)    [[ $# -ge 2 && -n "$2" ]] || { echo "ERROR: --domain needs a value" >&2; exit 2; }
                     DOMAIN="$2"; shift 2 ;;
        --domain=*)  DOMAIN="${1#--domain=}"; shift ;;
        --preflight) PREFLIGHT=true; shift ;;
        -h|--help)   sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1 (see --help)" >&2; exit 2 ;;
    esac
done
[[ "${DOMAIN}" =~ ^[0-9]+$ && "${DOMAIN}" -le 232 ]] || { echo "ERROR: --domain must be 0..232" >&2; exit 2; }

source "${SCRIPT_DIR}/lib/dc.sh"
# Exec and ps only (no compose up): the host-side Tailscale resolution of dc.sh
# is not needed. Set after sourcing, because dc.sh loads .env and .env.local,
# which may say ROS_DDS_MODE=tailscale (then every dcomp call fails while
# tailscale0 has no address).
export ROS_DDS_MODE=local

NAME="sim_session_${DOMAIN}"
STATE_DIR="${XDG_RUNTIME_DIR:-/tmp}/${NAME}"
SESSION_ENV_FILE="${STATE_DIR}/session.env"
CC_URL="${CC_URL:-http://localhost:8080}"
PROC="${SIM_DOCTOR_PROC:-/proc}"
POWER_DIR="${SIM_DOCTOR_POWER_DIR:-/sys/class/power_supply}"
AGENT_PORT=8888
RTF_MIN="0.40"
# shellcheck disable=SC2016  # expanded in the container
ROS_PREFIX='export CUDA_HOME=/usr/local/cuda CUDA_PATH=/usr/local/cuda; source /opt/ros/${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash;'

# [ERROR] lines of a healthy running session (extended regexes, matched after
# ANSI codes are stripped). Keep it short: every entry hides a real error too.
KNOWN_NOISE=(
    # Nav2 costmap advisories at start, seen in sim.log of sim_session_77
    # (running, healthy, 2026-12-12; also 73 and 78): planner_server and
    # controller_server, 3 lines each, the footprint is larger than the
    # inflation radius.
    'Inflation layer either not found or inflation is not set sufficiently'
    'The configured inflation radius \([0-9.]+\) is smaller than the computed inscribed radius'
    'The inflation radius \([0-9.]+\) is smaller than the circumscribed radius'
)

N_PASS=0; N_WARN=0; N_FAIL=0; N_SKIP=0
join_by() {  # join_by SEPARATOR ITEM...
    local sep="$1" out="$2"; shift 2
    local item
    for item in "$@"; do out+="${sep}${item}"; done
    printf '%s' "${out}"
}
report() {  # report STATUS CHECK TEXT
    printf '%-4s  %s: %s\n' "$1" "$2" "$3"
    case "$1" in
        PASS) N_PASS=$((N_PASS + 1)) ;;
        WARN) N_WARN=$((N_WARN + 1)) ;;
        FAIL) N_FAIL=$((N_FAIL + 1)) ;;
        SKIP) N_SKIP=$((N_SKIP + 1)) ;;
    esac
}

# ── process scan (as stop_sim_session.sh: the environment marker) ───────
# PIDs whose environment holds exactly the line $1 (e.g. SIM_SESSION=sim_session_78).
pids_with_env() {
    # grep exits 2 for the environ files of other users' processes: not an error here.
    { grep -lsz -x "$1" "${PROC}"/[0-9]*/environ 2>/dev/null || true; } \
        | sed -n "s|^${PROC}/\([0-9]*\)/environ\$|\1|p" | sort -n
}
cmdline_of() { tr '\0' ' ' 2>/dev/null < "${PROC}/$1/cmdline" || true; }
# Distinct SIM_SESSION values of all processes on the machine.
all_session_markers() {
    { grep -hsaoz '^SIM_SESSION=[^[:cntrl:]]*' "${PROC}"/[0-9]*/environ 2>/dev/null || true; } \
        | tr '\0' '\n' | sed -n 's/^SIM_SESSION=//p' | sort -u
}
# PIDs of processes whose program name (comm) is exactly $1 (pgrep -x).
pids_named() {
    local f
    for f in "${PROC}"/[0-9]*/comm; do
        [[ "$(cat "${f}" 2>/dev/null)" == "$1" ]] && { f="${f%/comm}"; echo "${f##*/}"; }
    done
    return 0
}
# Running Gazebo simulators (a `gz sim` command line, direct or through ruby,
# server or GUI) that carry no SIM_SESSION= marker, e.g. the course check's
# (check_course_sim.sh): one "pid partition" line each, partition "?" when
# the environment cannot be read, "-" when it has no GZ_PARTITION.
gz_sims_outside_sessions() {
    local d argv env part
    for d in "${PROC}"/[0-9]*; do
        argv="$(tr '\0' ' ' 2>/dev/null < "${d}/cmdline")" || continue
        [[ "${argv}" =~ ^(([^\ ]*/)?ruby[0-9.]*\ +)?([^\ ]*/)?gz\ +sim(\ |$) ]] || continue
        if env="$(tr '\0' '\n' 2>/dev/null < "${d}/environ")"; then
            grep -q '^SIM_SESSION=' <<< "${env}" && continue
            part="$(sed -n 's/^GZ_PARTITION=//p' <<< "${env}" | head -1)"
            echo "${d##*/} ${part:--}"
        else
            echo "${d##*/} ?"
        fi
    done
    return 0
}
# Value of KEY in a session.env (shell-quoted values, as start_sim_session.sh writes them).
env_get() {
    # shellcheck source=/dev/null  # a session.env, written by start_sim_session.sh
    ( set +eu; source "$2" >/dev/null 2>&1; printf '%s' "${!1:-}" )
}
container_id() {
    dcomp ps -q ackermann_slam 2>/dev/null | head -1
}
# The host directory the running dev container has at /workspace; without a
# running container the one its compose file would mount.
workspace_tree() {
    local id src=""
    id="$(container_id || true)"
    if [[ -n "${id}" ]]; then
        src="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "${id}" 2>/dev/null || true)"
    fi
    if [[ -n "${src}" && -d "${src}" ]]; then
        echo "${src}"
    else
        echo "${PROJECT_DIR}"
    fi
}

# ── session checks ─────────────────────────────────────────────────────
check_session() {
    local missing=() pid=""
    if [[ -f "${SESSION_ENV_FILE}" ]]; then
        pid="$(env_get LAUNCH_PID "${SESSION_ENV_FILE}")"
        if [[ -z "${pid}" ]]; then
            missing+=("session.env names no LAUNCH_PID")
        elif ! grep -qsz -x "SIM_SESSION=${NAME}" "${PROC}/${pid}/environ"; then
            missing+=("its launch process ${pid} is not running")
        fi
    else
        missing+=("no ${SESSION_ENV_FILE} (not started, start not finished or failed, or stopped)")
    fi
    if ! tmux has-session -t "${NAME}" 2>/dev/null; then
        missing+=("no tmux session ${NAME}")
    fi
    if (( ${#missing[@]} == 0 )); then
        report PASS session "${NAME} ready since $(env_get SESSION_READY "${SESSION_ENV_FILE}"), launch pid ${pid} running, tmux session present (session.env, live launch, tmux)"
        return 0
    fi
    local n; n="$(pids_with_env "SIM_SESSION=${NAME}" | wc -l)"
    local text
    text="$(join_by '; ' "${missing[@]}"); ${n} processes carry SIM_SESSION=${NAME}"
    report FAIL session "${text} (start one: ./scripts/start_sim_session.sh --domain ${DOMAIN}; clean up a broken one: ./scripts/stop_sim_session.sh --domain ${DOMAIN})"
    return 1
}

check_processes() {
    local pids cmds=() pid missing=() label regex
    pids="$(pids_with_env "SIM_SESSION=${NAME}")"
    for pid in ${pids}; do cmds+=("$(cmdline_of "${pid}")"); done
    for part in \
        "MicroXRCEAgent|^[^ ]*/MicroXRCEAgent( |$)" \
        "px4|^[^ ]*/bin/px4( |$)" \
        "gz sim -s (Gazebo server)|^(([^ ]*/)?ruby[0-9.]* )?([^ ]*/)?gz sim( .*)? -s( |$)" \
        "rtabmap|^[^ ]*/rtabmap( |$)" \
        "ros2 launch robot_bringup|^[^ ]*python3 [^ ]*/ros2 launch robot_bringup " \
        "ros2 launch rover_monitor|^[^ ]*python3 [^ ]*/ros2 launch rover_monitor " \
        "ros2 launch px4_bringup|^[^ ]*python3 [^ ]*/ros2 launch px4_bringup "; do
        label="${part%%|*}"; regex="${part#*|}"
        local found=false c
        for c in "${cmds[@]+"${cmds[@]}"}"; do
            if grep -Eq "${regex}" <<< "${c}"; then found=true; break; fi
        done
        ${found} || missing+=("${label}")
    done
    if (( ${#missing[@]} == 0 )); then
        report PASS processes "all 7 parts running among ${#cmds[@]} processes with SIM_SESSION=${NAME} (agent, px4, gz server, rtabmap, 3 launches)"
    else
        report FAIL processes "missing: $(join_by ', ' "${missing[@]}") (all 7 parts of the session; ${#cmds[@]} processes carry the marker; restart: ./scripts/stop_sim_session.sh --domain ${DOMAIN} then start_sim_session.sh)"
    fi
}

check_owner() {
    local owner="" me=""
    [[ -f "${STATE_DIR}/owner" ]] && owner="$(head -1 "${STATE_DIR}/owner")"
    if [[ -z "${CLAUDE_CODE_SESSION_ID:-}" ]]; then
        report PASS owner "started by ${owner:-unknown (no owner file)} (CLAUDE_CODE_SESSION_ID unset: a person runs the doctor)"
        return
    fi
    me="claude:${CLAUDE_CODE_SESSION_ID}"
    if [[ "${owner}" == "${me}" ]]; then
        report PASS owner "started by ${owner} (this Claude session)"
    else
        report WARN owner "started by ${owner:-unknown (no owner file)}: not yours to restart, stop or build under (you are ${me})"
    fi
}

check_drive_mode() {
    local mode speed course borrow extra
    mode="$(env_get DRIVE_MODE "${SESSION_ENV_FILE}")"
    speed="$(env_get SPEED_PROFILE "${SESSION_ENV_FILE}")"
    course="$(env_get COURSE "${SESSION_ENV_FILE}")"
    borrow="$(env_get LANE_BORROW "${SESSION_ENV_FILE}")"
    extra="SPEED_PROFILE=${speed:-?} COURSE=${course:-?} LANE_BORROW=${borrow:-?}"
    case "${mode}" in
        speed_rate) report PASS drive_mode "DRIVE_MODE=speed_rate, ${extra} (speed_rate: PX4 Rover Speed Rate)" ;;
        manual)     report WARN drive_mode "DRIVE_MODE=manual, ${extra} (results in RoverManual do not count as validation of driving behaviour)" ;;
        *)          report WARN drive_mode "DRIVE_MODE=${mode:-missing}, ${extra} (expected speed_rate)" ;;
    esac
}

# Gazebo's pace over ~2 s: two reads of /stats in the container.
check_rtf() {
    local partition gz_ip out rc=0 ratio
    partition="$(env_get GZ_PARTITION "${SESSION_ENV_FILE}")"
    gz_ip="$(env_get GZ_IP "${SESSION_ENV_FILE}")"
    local cmd="nice -n 19 timeout 10 gz topic -e -t /stats -n 1 && sleep 2 && nice -n 19 timeout 10 gz topic -e -t /stats -n 1"
    out="$(DC_EXEC_ENV="GZ_PARTITION=${partition:-${NAME}} GZ_IP=${gz_ip:-127.0.0.1}" \
        ct_exec 40 "${ROS_PREFIX} ${cmd}" 2>/dev/null)" || rc=$?
    ratio="$(python3 -c '
import re, sys
text = sys.stdin.read()
def secs(block, name):
    m = re.search(name + r"\s*\{([^}]*)\}", block)
    if not m:
        return None
    s = re.search(r"\bsec:\s*(\d+)", m.group(1))
    n = re.search(r"\bnsec:\s*(\d+)", m.group(1))
    return (int(s.group(1)) if s else 0) + (int(n.group(1)) if n else 0) / 1e9
blocks = [b for b in re.split(r"\n(?=sim_time\s*\{)", text) if "sim_time" in b and "real_time" in b]
if len(blocks) < 2:
    sys.exit(1)
s0, r0 = secs(blocks[0], "sim_time"), secs(blocks[0], "real_time")
s1, r1 = secs(blocks[-1], "sim_time"), secs(blocks[-1], "real_time")
if None in (s0, r0, s1, r1) or r1 - r0 <= 0.5:
    sys.exit(1)
print("%.2f %.2f %.2f" % ((s1 - s0) / (r1 - r0), s1 - s0, r1 - r0))
' <<< "${out}" 2>/dev/null)" || ratio=""
    if [[ -z "${ratio}" ]]; then
        report FAIL real_time_factor "could not be read (gz topic /stats in the container, partition ${partition:-?}, exit ${rc}) (>= ${RTF_MIN})"
        return
    fi
    local rtf dsim dreal
    read -r rtf dsim dreal <<< "${ratio}"
    if python3 -c "import sys; sys.exit(0 if float('${rtf}') >= float('${RTF_MIN}') else 1)"; then
        report PASS real_time_factor "${rtf} (${dsim} s sim time in ${dreal} s Gazebo real time) (>= ${RTF_MIN})"
    else
        report FAIL real_time_factor "${rtf} (${dsim} s sim time in ${dreal} s Gazebo real time) (>= ${RTF_MIN}; verdicts below 0.40 are not usable: the stack is paced on wall time)"
    fi
}
# Run a command in the dev container with dc.sh's exec arguments, under a
# host-side timeout ($1 seconds) and nice.
ct_exec() {
    local limit="$1"; shift
    dc_exec_args exec -T ackermann_slam bash -c "$1"
    nice -n 19 timeout -k 5 "${limit}" "${DC_CMD[@]}" "${DC_FILES[@]}" "${_dc_args[@]}"
}

check_control_center() {
    local tmp code1 code2 seq1 seq2
    tmp="$(mktemp -d)"
    code1="$(curl -s -m 3 -o "${tmp}/1.json" -w '%{http_code}' "${CC_URL}/api/ego" 2>/dev/null || true)"
    sleep 1
    code2="$(curl -s -m 3 -o "${tmp}/2.json" -w '%{http_code}' "${CC_URL}/api/ego" 2>/dev/null || true)"
    seq1="$(python3 -c 'import json,sys; print(int(json.load(open(sys.argv[1]))["seq"]))' "${tmp}/1.json" 2>/dev/null || true)"
    seq2="$(python3 -c 'import json,sys; print(int(json.load(open(sys.argv[1]))["seq"]))' "${tmp}/2.json" 2>/dev/null || true)"
    rm -rf "${tmp}"
    if [[ "${code1}" != 200 || "${code2}" != 200 ]]; then
        report FAIL control_center "${CC_URL}/api/ego answered ${code1:-nothing} and ${code2:-nothing} (200; is the Control Center running?)"
    elif [[ -z "${seq1}" || -z "${seq2}" ]]; then
        report FAIL control_center "${CC_URL}/api/ego gave no seq (JSON with an integer seq)"
    elif (( seq2 > seq1 )); then
        report PASS control_center "${CC_URL}/api/ego seq ${seq1} -> ${seq2} in 1 s (200, seq advances)"
    else
        report FAIL control_center "${CC_URL}/api/ego seq ${seq1} -> ${seq2} in 1 s: the page gets no new rover data (seq advances; is rover_monitor's telemetry up?)"
    fi
}

check_logs() {
    local f died=() errors=() line noise skip base
    local files=()
    for base in sim px4 px4_bringup monitor; do
        [[ -f "${STATE_DIR}/${base}.log" ]] && files+=("${STATE_DIR}/${base}.log")
    done
    if (( ${#files[@]} == 0 )); then
        report WARN logs "no sim/px4/px4_bringup/monitor log in ${STATE_DIR} (the start writes them)"
        return
    fi
    for f in "${files[@]}"; do
        base="$(basename "${f}")"
        # ROS writes [ERROR]; PX4 (px4.log) writes ERROR [module] text.
        local error_re='\[ERROR\]'
        [[ "${base}" != px4.log ]] || error_re='\[ERROR\]|ERROR +\['
        while IFS= read -r line; do
            died+=("${base}: ${line}")
        done < <(sed 's/\x1b\[[0-9;]*m//g' "${f}" | grep -aE 'process has died|Traceback \(most recent call last\)' | head -3 | cut -c1-200)
        while IFS= read -r line; do
            skip=false
            for noise in "${KNOWN_NOISE[@]}"; do
                if grep -Eq "${noise}" <<< "${line}"; then skip=true; break; fi
            done
            ${skip} || errors+=("${base}: ${line}")
        done < <(sed 's/\x1b\[[0-9;]*m//g' "${f}" | grep -aE "${error_re}" | cut -c1-200)
    done
    if (( ${#died[@]} > 0 )); then
        report FAIL logs "${#died[@]} died/Traceback lines, first: ${died[0]} (none; see ${STATE_DIR})"
        printf '        %s\n' "${died[@]:0:5}"
        return
    fi
    if (( ${#errors[@]} > 0 )); then
        # Distinct after numbers (pids, stamps, values) are blanked.
        local distinct
        mapfile -t distinct < <(printf '%s\n' "${errors[@]}" | sed -E 's/\b[0-9]+(\.[0-9]+)?\b/N/g' | awk '!seen[$0]++' | head -5)
        report WARN logs "${#errors[@]} error lines that are not known noise, distinct (up to 5) below (none beyond KNOWN_NOISE)"
        printf '        %s\n' "${distinct[@]}"
        return
    fi
    report PASS logs "no died/Traceback, no [ERROR] beyond known noise in ${#files[@]} logs (KNOWN_NOISE: ${#KNOWN_NOISE[@]} patterns)"
}

check_source_after_start() {
    local started tree list n
    started="$(env_get SESSION_STARTED "${SESSION_ENV_FILE}")"
    tree="$(workspace_tree)"
    if [[ -z "${started}" ]]; then
        report WARN source_after_start "session.env has no SESSION_STARTED (cannot compare)"
        return
    fi
    list="$(find "${tree}/src" \( -name .git -o -name __pycache__ -o -name .pytest_cache -o -name build -o -name install -o -name log \) -prune \
        -o -type f ! -name '*.pyc' -newermt "${started}" -printf '%P\n' 2>/dev/null | sort)"
    n="$(grep -c . <<< "${list}" || true)"
    if (( n == 0 )); then
        report PASS source_after_start "no file under ${tree}/src changed after ${started} (none)"
    else
        report WARN source_after_start "${n} files under ${tree}/src changed after ${started}, e.g. $(head -5 <<< "${list}" | paste -sd ' ' | sed 's/ /, /g') (the session started before these changes: restart it to run them)"
    fi
}

# ── laptop checks ──────────────────────────────────────────────────────
check_simulator_free() {
    local sessions px4 udp problems=() s owner started
    sessions="$(all_session_markers)"
    for s in ${sessions}; do
        owner="$(head -1 "${XDG_RUNTIME_DIR:-/tmp}/${s}/owner" 2>/dev/null || true)"
        started=""
        [[ -f "${XDG_RUNTIME_DIR:-/tmp}/${s}/session.env" ]] \
            && started="$(env_get SESSION_STARTED "${XDG_RUNTIME_DIR:-/tmp}/${s}/session.env")"
        problems+=("${s} runs (owner ${owner:-unknown}, started ${started:-unknown})")
    done
    px4="$(pids_named px4 | paste -sd ' ')"
    [[ -z "${px4}" ]] || problems+=("px4 runs (pid ${px4})")
    local pid part
    while read -r pid part; do
        case "${part}" in
            '?') part="environment not readable" ;;
            -)   part="no GZ_PARTITION" ;;
            *)   part="GZ_PARTITION=${part}" ;;
        esac
        problems+=("a Gazebo simulator outside a sim session runs (gz sim, pid ${pid}, ${part})")
    done < <(gz_sims_outside_sessions)
    udp="$(ss -Hlun "sport = :${AGENT_PORT}" 2>/dev/null | head -1)"
    [[ -z "${udp}" ]] || problems+=("UDP ${AGENT_PORT} is taken")
    if (( ${#problems[@]} == 0 )); then
        report PASS simulator_free "no SIM_SESSION process, no px4, UDP ${AGENT_PORT} free, no gz sim outside a session (one simulator at a time on this laptop)"
    else
        report FAIL simulator_free "$(join_by '; ' "${problems[@]}") (one simulator at a time on this laptop: wait for it, or stop it with ./scripts/stop_sim_session.sh --domain N if it is yours)"
    fi
}

check_build_idle() {
    local tree d argv cwd verb fails=() others=()
    tree="$(workspace_tree)"
    for d in "${PROC}"/[0-9]*; do
        argv="$(tr '\0' ' ' 2>/dev/null < "${d}/cmdline")" || continue
        [[ "${argv}" =~ ^([^\ ]*/)?(python3[.0-9]*\ +([^\ ]*/)?)?colcon(\ |$) ]] || continue
        cwd="$(readlink "${d}/cwd" 2>/dev/null || echo '?')"
        verb="$(tr ' ' '\n' <<< "${argv#*colcon }" | grep -m1 -xE 'build|test|test-result|list|graph|info|metadata|mixin' || echo '?')"
        if [[ "${verb}" == build && ( "${cwd}" == /workspace || "${cwd}" == "${tree}" ) ]]; then
            fails+=("colcon build (pid ${d##*/}) in ${cwd}")
        else
            others+=("colcon ${verb} (pid ${d##*/}) in ${cwd}")
        fi
    done
    if (( ${#fails[@]} > 0 )); then
        report FAIL build_idle "$(join_by '; ' "${fails[@]}" "${others[@]+"${others[@]}"}") (it rewrites the install a session runs from: wait for it)"
    elif (( ${#others[@]} > 0 )); then
        report WARN build_idle "$(join_by '; ' "${others[@]}") (its load lowers the real-time factor)"
    else
        report PASS build_idle "no colcon process (none)"
    fi
}

check_build_fresh() {
    local tree out
    tree="$(workspace_tree)"
    if [[ ! -d "${tree}/build" ]]; then
        report WARN build_fresh "no ${tree}/build (nothing built in the tree the container runs from)"
        return
    fi
    out="$(python3 - "${tree}" <<'EOF'
import fnmatch
import os
import re
import sys

tree = sys.argv[1]
src, build = os.path.join(tree, 'src'), os.path.join(tree, 'build')
PATTERNS = ('*.cpp', '*.cc', '*.c', '*.hpp', '*.h', 'CMakeLists.txt', 'package.xml',
            '*.msg', '*.srv', '*.action', 'setup.py', 'setup.cfg')
PRUNE = {'.git', '__pycache__', '.pytest_cache', 'build', 'install', 'log'}
packages = []
for root, dirs, files in os.walk(src):
    dirs[:] = [d for d in dirs if d not in PRUNE]
    if 'COLCON_IGNORE' in files:
        dirs[:] = []
        continue
    if 'package.xml' in files:
        with open(os.path.join(root, 'package.xml'), errors='replace') as f:
            m = re.search(r'<name>\s*([^<\s]+)\s*</name>', f.read())
        if m:
            packages.append((m.group(1), root))
roots = {r for _, r in packages}
checked = 0
for name, pkg_dir in sorted(packages):
    rc_file = os.path.join(build, name, 'colcon_build.rc')
    if not os.path.isfile(rc_file):
        continue
    checked += 1
    stamp = os.path.getmtime(rc_file)
    with open(rc_file) as f:
        rc = f.read().strip()
    newer = []
    for root, dirs, files in os.walk(pkg_dir):
        dirs[:] = [d for d in dirs if d not in PRUNE and os.path.join(root, d) not in roots]
        for fn in files:
            if any(fnmatch.fnmatch(fn, p) for p in PATTERNS):
                path = os.path.join(root, fn)
                try:
                    if os.path.getmtime(path) > stamp:
                        newer.append(os.path.relpath(path, tree))
                except OSError:
                    pass
    if rc != '0':
        print('STALE %s last build failed (colcon_build.rc %s)' % (name, rc or 'empty'))
    elif newer:
        print('STALE %s %d files, e.g. %s' % (name, len(newer), sorted(newer)[0]))
print('CHECKED %d' % checked)
EOF
)" || { report WARN build_fresh "could not be checked in ${tree}"; return; }
    local checked stale
    checked="$(sed -n 's/^CHECKED //p' <<< "${out}")"
    stale="$(sed -n 's/^STALE //p' <<< "${out}")"
    if [[ -z "${stale}" ]]; then
        report PASS build_fresh "${checked} built packages in ${tree}, none with sources newer than build/<pkg>/colcon_build.rc (none)"
    else
        report WARN build_fresh "$(grep -c . <<< "${stale}") of ${checked} packages in ${tree} built before their sources changed (build it before trusting a run):"
        local line
        while IFS= read -r line; do printf '        %s\n' "${line}"; done <<< "${stale}"
    fi
}

check_control_center_image() {
    local ct="control_center-control_center-1" image created dir commit
    docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "${ct}" || return 0
    image="$(docker inspect -f '{{.Image}}' "${ct}" 2>/dev/null || true)"
    created="$(docker image inspect -f '{{.Created}}' "${image}" 2>/dev/null || true)"
    dir="$(docker inspect -f '{{index .Config.Labels "com.docker.compose.project.working_dir"}}' "${ct}" 2>/dev/null || true)"
    [[ -n "${dir}" && -d "${dir}" ]] || dir="$(workspace_tree)/control_center"
    commit="$(git -C "${dir}" log -1 --format=%cI -- . 2>/dev/null || true)"
    if [[ -z "${created}" || -z "${commit}" ]]; then
        report WARN control_center_image "could not compare (image created '${created}', last commit under ${dir} '${commit}')"
        return
    fi
    if (( $(date -d "${commit}" +%s) > $(date -d "${created}" +%s) )); then
        report WARN control_center_image "image built ${created%.*}, last commit under ${dir} ${commit} (the page you look at is older than the source: rebuild the Control Center image)"
    else
        report PASS control_center_image "image built ${created%.*}, last commit under ${dir} ${commit} (image newer than the source)"
    fi
}

check_laptop() {
    local parts=() warn=false mhz="" load="" watts="" swap
    if [[ -r "${PROC}/cpuinfo" ]]; then
        mhz="$(awk -F: '/^cpu MHz/ { s += $2; n++ } END { if (n) printf "%.0f", s / n }' "${PROC}/cpuinfo")"
    fi
    [[ -r "${PROC}/loadavg" ]] && load="$(cut -d' ' -f1 "${PROC}/loadavg")"
    if [[ -n "${mhz}" ]]; then
        parts+=("CPU ${mhz} MHz")
        if [[ -n "${load}" ]] && (( mhz < 2000 )) && awk -v l="${load}" 'BEGIN { exit !(l > 4) }'; then
            parts+=("WARN: CPU is clamped (below 2000 MHz at load ${load} > 4), check the charger")
            warn=true
        fi
    fi
    local supplies=("${POWER_DIR}"/ucsi-source-psy-*)
    if [[ -e "${supplies[0]}" ]]; then
        # Per online supply: "W raw" with W the larger of now and max (V x A),
        # raw the four values as UCSI reports them.
        local d v_now a_now v_max a_max line raws=() w total=""
        for d in "${supplies[@]}"; do
            [[ "$(cat "${d}/online" 2>/dev/null)" == 1 ]] || continue
            v_now="$(cat "${d}/voltage_now" 2>/dev/null || echo 0)"; a_now="$(cat "${d}/current_now" 2>/dev/null || echo 0)"
            v_max="$(cat "${d}/voltage_max" 2>/dev/null || echo 0)"; a_max="$(cat "${d}/current_max" 2>/dev/null || echo 0)"
            line="$(awk -v vn="${v_now:-0}" -v an="${a_now:-0}" -v vm="${v_max:-0}" -v am="${a_max:-0}" 'BEGIN {
                now = vn * an / 1e12; max = vm * am / 1e12; w = (max > now) ? max : now
                printf "%.0f now %.1f V x %.2f A, max %.1f V x %.2f A", w, vn / 1e6, an / 1e6, vm / 1e6, am / 1e6 }')"
            w="${line%% *}"
            total=$(( ${total:-0} + w ))
            raws+=("$(basename "${d}"): ${line#* }")
        done
        watts="${total}"
        if [[ -z "${watts}" ]]; then
            parts+=("WARN: no USB-C charger online (on battery?)")
            warn=true
        else
            parts+=("charger ${watts} W (UCSI-reported, the larger of now and max: $(join_by '; ' "${raws[@]}"))")
            if (( watts < 100 )); then
                parts+=("WARN: charger below 100 W")
                warn=true
            fi
        fi
    fi
    if [[ -r "${PROC}/meminfo" ]]; then
        swap="$(awk '/^SwapTotal:/ { t = $2 } /^SwapFree:/ { f = $2 } END { if (t) printf "%d of %d MiB", (t - f) / 1024, t / 1024 }' "${PROC}/meminfo")"
        [[ -z "${swap}" ]] || parts+=("swap used ${swap}")
    fi
    [[ -z "${load}" ]] || parts+=("load ${load}")
    (( ${#parts[@]} > 0 )) || return 0
    local text; text="$(join_by ', ' "${parts[@]}")"
    if ${warn}; then
        report WARN laptop "${text} (2000 MHz under load, 100 W)"
    else
        report PASS laptop "${text} (2000 MHz under load, 100 W)"
    fi
}

# ── run ────────────────────────────────────────────────────────────────
if ${PREFLIGHT}; then
    echo "sim_doctor --preflight ($(date -Is))"
    check_simulator_free
else
    echo "sim_doctor ${NAME} ($(date -Is))"
    if check_session; then
        check_processes
        check_owner
        check_drive_mode
        check_rtf
        check_control_center
        check_logs
        check_source_after_start
    else
        for c in processes owner drive_mode real_time_factor control_center logs source_after_start; do
            report SKIP "${c}" "not checked: no running session ${NAME}"
        done
    fi
fi
check_build_idle
check_build_fresh
check_control_center_image
check_laptop

echo "sim_doctor: ${N_PASS} PASS, ${N_WARN} WARN, ${N_FAIL} FAIL, ${N_SKIP} SKIP"
(( N_FAIL == 0 ))
