#!/usr/bin/env bash
# Test scripts/sim_doctor.sh without the dev container and without touching a
# running simulator session: a temporary XDG_RUNTIME_DIR with fabricated
# session state, a fabricated /proc (SIM_DOCTOR_PROC), a fabricated power
# supply directory (SIM_DOCTOR_POWER_DIR) and fake docker, tmux, curl and ss
# first on PATH. One case uses the real /proc: a sleep child of this test
# with SIM_SESSION=sim_session_99 in its environment (killed at the end).
#
# Usage: bash scripts/tests/agent_tools/test_sim_doctor.sh   (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
DOCTOR="${REPO_DIR}/scripts/sim_doctor.sh"

T="$(mktemp -d)"
SLEEP_PID=""
cleanup() {
    [[ -z "${SLEEP_PID}" ]] || kill "${SLEEP_PID}" 2>/dev/null || true
    rm -rf "${T}"
}
trap cleanup EXIT

# ── fakes ────────────────────────────────────────────────────────────
mkdir -p "${T}/bin"
cat > "${T}/bin/docker" <<'EOF'
#!/usr/bin/env bash
# Fake docker: answers what sim_doctor.sh asks, from FAKE_* variables.
echo "docker $*" >> "${FAKE_LOG}"
if [[ "$1" == compose ]]; then
    shift
    [[ "$1" == version ]] && { echo "Docker Compose version v2.fake"; exit 0; }
    [[ "$1" == -f ]] && shift 2
    case "$1" in
        ps)   [[ -z "${FAKE_CT_ID:-}" ]] || echo "${FAKE_CT_ID}"; exit 0 ;;
        exec)
            cmd="${*: -1}"
            if [[ "${cmd}" == *"gz topic"* ]]; then
                [[ "${FAKE_RTF:-}" != fail ]] || { echo "gz: no such topic" >&2; exit 1; }
                python3 - "${FAKE_RTF}" <<'PY'
import sys
rtf = float(sys.argv[1])
for real in (3000.0, 3002.0):
    sim = 1000.0 + (real - 3000.0) * rtf
    print("sim_time {\n  sec: %d\n  nsec: %d\n}\nreal_time {\n  sec: %d\n  nsec: %d\n}\n"
          "iterations: 1\nreal_time_factor: 0.0958\nstep_size {\n  nsec: 1000000\n}\n"
          % (int(sim), round((sim % 1) * 1e9), int(real), round((real % 1) * 1e9)))
PY
                exit 0
            fi
            exit 0 ;;
    esac
    exit 0
fi
case "$1" in
    inspect)
        fmt="$3"
        case "${fmt}" in
            *Mounts*) echo "${FAKE_WORKSPACE:-}" ;;
            *Labels*) echo "${FAKE_CC_DIR:-}" ;;
            *.Image*) echo "sha256:fakeimage" ;;
        esac ;;
    image) echo "${FAKE_CC_IMAGE_CREATED:-}" ;;
    ps)    [[ -z "${FAKE_DOCKER_PS:-}" ]] || printf '%s\n' ${FAKE_DOCKER_PS} ;;
esac
exit 0
EOF
cat > "${T}/bin/tmux" <<'EOF'
#!/usr/bin/env bash
echo "tmux $*" >> "${FAKE_LOG}"
if [[ "$1" == has-session ]]; then
    [[ " ${FAKE_TMUX_SESSIONS:-} " == *" $3 "* ]] && exit 0
    exit 1
fi
exit 0
EOF
cat > "${T}/bin/curl" <<'EOF'
#!/usr/bin/env bash
# Fake curl: /api/ego with a seq that advances by FAKE_SEQ_STEP per call.
echo "curl $*" >> "${FAKE_LOG}"
out=""
while [[ $# -gt 0 ]]; do
    case "$1" in -o) out="$2"; shift 2 ;; *) shift ;; esac
done
if [[ "${FAKE_CC:-up}" == down ]]; then printf '000'; exit 7; fi
n=$(cat "${FAKE_SEQ_FILE}" 2>/dev/null || echo 100)
echo $((n + ${FAKE_SEQ_STEP:-2})) > "${FAKE_SEQ_FILE}"
printf '{"seq":%d,"timestamp":1,"baseFrame":"ackermann/base_link","cmd":{"valid":false}}' "${n}" > "${out}"
printf '200'
EOF
# Fake ip: tailscale0 has no IPv4 address (dc.sh's Tailscale DDS mode must not be needed).
cat > "${T}/bin/ip" <<'EOF'
#!/usr/bin/env bash
echo 'Device "tailscale0" does not exist.' >&2
exit 1
EOF
cat > "${T}/bin/ss" <<'EOF'
#!/usr/bin/env bash
[[ -z "${FAKE_SS_LINE:-}" ]] || echo "${FAKE_SS_LINE}"
EOF
chmod +x "${T}/bin/"*

# A fabricated process in the fake /proc: fake_proc PID "ENV1 ENV2..." ARGV...
fake_proc() {
    local pid="$1" envs=()
    read -r -a envs <<< "$2"; shift 2
    mkdir -p "${PROC}/${pid}"
    printf '%s\0' "${envs[@]}" > "${PROC}/${pid}/environ"
    printf '%s\0' "$@" > "${PROC}/${pid}/cmdline"
    basename "$1" | cut -c1-15 > "${PROC}/${pid}/comm"
}
# A full healthy session on domain 91 (all seven parts), its state directory,
# tmux session, workspace tree with a fresh build.
make_session() {
    rm -rf "${T}/run" "${T}/proc" "${T}/ws" "${T}/power" "${T}/seq"
    mkdir -p "${T}/run" "${T}/proc" "${T}/power"
    PROC="${T}/proc"
    local m="SIM_SESSION=sim_session_91 ROS_DOMAIN_ID=91"
    fake_proc 1001 "${m}" /opt/microxrce/bin/MicroXRCEAgent udp4 -p 8888
    fake_proc 1002 "${m}" /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch robot_bringup robot_bringup.launch.py use_gazebo:=true
    fake_proc 1003 "${m}" "gz sim -s -r /tmp/course_world.sdf                    "
    fake_proc 1004 "${m}" /opt/ros/jazzy/lib/rtabmap_slam/rtabmap --ros-args
    fake_proc 1005 "${m}" /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch rover_monitor monitor.launch.py
    fake_proc 1006 "${m}" /px4/build/px4_sitl_default/bin/px4 -s rcS
    fake_proc 1007 "${m}" /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch px4_bringup px4_bringup.launch.py
    fake_proc 1008 "HOME=/x" /usr/bin/bash
    local sd="${T}/run/sim_session_91"
    mkdir -p "${sd}"
    cat > "${sd}/session.env" <<EOF2
# fabricated
SESSION_NAME=sim_session_91
SESSION_STARTED=2026-12-12T09:00:00+01:00
SESSION_READY=2026-12-12T09:02:00+01:00
LAUNCH_PID=1002
DOMAIN=91
GZ_PARTITION=sim_session_91
GZ_IP=127.0.0.1
COURSE=hall
SPEED_PROFILE=sim
LANE_BORROW=false
DRIVE_MODE=speed_rate
EOF2
    echo "claude:lead-session" > "${sd}/owner"
    printf '[sim] [planner_server-18] [ERROR] [1765.1] [global_costmap.global_costmap]: The configured inflation radius (0.150) is smaller than the computed inscribed radius (0.160) of your footprint\n' > "${sd}/sim.log"
    printf 'pxh> ready\n' > "${sd}/px4.log"
    : > "${sd}/px4_bringup.log"
    printf '\033[31m[INFO] [monitor]: up\033[0m\n' > "${sd}/monitor.log"
    # Workspace tree: one package, built after its sources and after the session start.
    mkdir -p "${T}/ws/src/pkg_a/src" "${T}/ws/build/pkg_a"
    printf '<package><name>pkg_a</name></package>\n' > "${T}/ws/src/pkg_a/package.xml"
    echo 'int main() {}' > "${T}/ws/src/pkg_a/src/a.cpp"
    touch -d '2026-12-12 08:00' "${T}/ws/src/pkg_a/package.xml" "${T}/ws/src/pkg_a/src/a.cpp"
    echo 0 > "${T}/ws/build/pkg_a/colcon_build.rc"
    touch -d '2026-12-12 08:30' "${T}/ws/build/pkg_a/colcon_build.rc"
    # Only the healthy state may be newer than SESSION_STARTED: nothing in src.
    export FAKE_TMUX_SESSIONS="sim_session_91"
    export FAKE_RTF=0.55
    export FAKE_CC=up FAKE_SEQ_STEP=2 FAKE_SEQ_FILE="${T}/seq"
    export FAKE_CT_ID=ctfake FAKE_WORKSPACE="${T}/ws"
    export FAKE_DOCKER_PS="" FAKE_SS_LINE=""
}

PASSED=0; FAILED=0
OUT=""; RC=0
run_doctor() {
    RC=0
    OUT="$(env -u CLAUDE_CODE_SESSION_ID PATH="${T}/bin:${PATH}" XDG_RUNTIME_DIR="${T}/run" \
        SIM_DOCTOR_PROC="${PROC}" SIM_DOCTOR_POWER_DIR="${T}/power" FAKE_LOG="${T}/fake.log" \
        CC_URL=http://cc.test ${DOCTOR_ENV:-} bash "${DOCTOR_UNDER_TEST:-${DOCTOR}}" "$@" 2>&1)" || RC=$?
}
ok()   { PASSED=$((PASSED + 1)); echo "  ok:   $*"; }
bad()  { FAILED=$((FAILED + 1)); echo "  FAIL: $*"; while IFS= read -r l; do echo "      | ${l}"; done <<< "${OUT}"; }
expect_rc()   { if [[ "${RC}" == "$1" ]]; then ok "exit ${RC}"; else bad "exit ${RC}, expected $1"; fi; }
expect_line() { if grep -Eq "$1" <<< "${OUT}"; then ok "line /$1/"; else bad "no line /$1/"; fi; }
expect_no()   { if grep -Eq "$1" <<< "${OUT}"; then bad "unexpected line /$1/"; else ok "no line /$1/"; fi; }
case_() { echo; echo "== $*"; DOCTOR_ENV=""; }

# ── cases ────────────────────────────────────────────────────────────
case_ "no session -> FAIL session, the session checks skipped, exit 1"
make_session; rm -rf "${T}/run/sim_session_91"; FAKE_TMUX_SESSIONS=""; rm -rf "${PROC:?}"/100[1-7]
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  session: no .*/sim_session_91/session.env.*no tmux session sim_session_91; 0 processes'
expect_line 'start_sim_session.sh --domain 91.*stop_sim_session.sh --domain 91'
expect_line '^SKIP  processes: not checked'
expect_line '^SKIP  real_time_factor: not checked'
expect_line '^PASS  build_fresh: '
expect_line '^sim_doctor: [0-9]+ PASS, [0-9]+ WARN, 1 FAIL, 7 SKIP$'

case_ "healthy fabricated session, RTF 0.55, run by a person -> exit 0"
make_session
run_doctor --domain 91
expect_rc 0
expect_line '^PASS  session: sim_session_91 ready since 2026-12-12T09:02:00\+01:00, launch pid 1002 running'
expect_line '^PASS  processes: all 7 parts running among 7 processes'
expect_line '^PASS  owner: started by claude:lead-session \(CLAUDE_CODE_SESSION_ID unset'
expect_line '^PASS  drive_mode: DRIVE_MODE=speed_rate, SPEED_PROFILE=sim COURSE=hall LANE_BORROW=false'
expect_line '^PASS  real_time_factor: 0.55 '
expect_line '^PASS  control_center: http://cc.test/api/ego seq 100 -> 102 in 1 s'
expect_line '^PASS  logs: no died/Traceback'
expect_line '^PASS  source_after_start: '
expect_line '^PASS  build_fresh: 1 built packages'
expect_no '^(FAIL|WARN)'
if grep -q 'exec -e GZ_PARTITION=sim_session_91 -e GZ_IP=127.0.0.1 -T ackermann_slam bash -c .*gz topic -e -t \/stats' "${T}/fake.log"; then
    ok "gz read ran in the container with the session's partition"
else
    bad "gz read did not carry GZ_PARTITION/GZ_IP: $(grep exec "${T}/fake.log" || true)"
fi

case_ "ready session whose LAUNCH_PID is dead -> FAIL session"
make_session; rm -rf "${PROC:?}/1002"
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  session: its launch process 1002 is not running'

case_ "LAUNCH_PID reused by a process without the marker -> FAIL session"
make_session; fake_proc 1002 "HOME=/x" /usr/bin/vim
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  session: its launch process 1002 is not running'

case_ "PX4 and rtabmap missing -> FAIL processes names them"
make_session; rm -rf "${PROC:?}/1006" "${PROC:?}/1004"
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  processes: missing: px4, rtabmap '

case_ "RTF 0.25 -> FAIL real_time_factor"
make_session; FAKE_RTF=0.25
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  real_time_factor: 0.25 .*verdicts below 0.40 are not usable'

case_ "RTF cannot be read -> FAIL could not be read"
make_session; FAKE_RTF=fail
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  real_time_factor: could not be read'

case_ "DRIVE_MODE=manual -> WARN, exit 0"
make_session; sed -i 's/^DRIVE_MODE=.*/DRIVE_MODE=manual/' "${T}/run/sim_session_91/session.env"
run_doctor --domain 91
expect_rc 0
expect_line '^WARN  drive_mode: DRIVE_MODE=manual.*results in RoverManual do not count as validation'

case_ "owner names another Claude session -> WARN"
make_session; DOCTOR_ENV="CLAUDE_CODE_SESSION_ID=agent-xyz"
run_doctor --domain 91
expect_rc 0
expect_line '^WARN  owner: started by claude:lead-session: not yours to restart, stop or build under \(you are claude:agent-xyz\)'

case_ "owner file names this Claude session -> PASS"
make_session; echo "claude:agent-xyz" > "${T}/run/sim_session_91/owner"; DOCTOR_ENV="CLAUDE_CODE_SESSION_ID=agent-xyz"
run_doctor --domain 91
expect_line '^PASS  owner: started by claude:agent-xyz \(this Claude session\)'

case_ "no owner file, run by Claude -> WARN"
make_session; rm "${T}/run/sim_session_91/owner"; DOCTOR_ENV="CLAUDE_CODE_SESSION_ID=agent-xyz"
run_doctor --domain 91
expect_line '^WARN  owner: started by unknown \(no owner file\)'

case_ "Control Center down -> FAIL; seq not advancing -> FAIL"
make_session; FAKE_CC=down
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  control_center: http://cc.test/api/ego answered 000 and 000'
make_session; FAKE_SEQ_STEP=0
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  control_center: .*seq 100 -> 100 in 1 s: the page gets no new rover data'

case_ "logs: a Traceback -> FAIL; an unknown [ERROR] -> WARN"
make_session
printf '[route_plan_relay.py-25] Traceback (most recent call last):\n' >> "${T}/run/sim_session_91/sim.log"
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  logs: 1 died/Traceback lines, first: sim.log: \[route_plan_relay.py-25\] Traceback'
make_session
printf '\033[31m[px4_vision_odom-1] [ERROR] [1765.2] [px4_vision_odom]: odometry is 3.1 s old\033[0m\n' >> "${T}/run/sim_session_91/px4_bringup.log"
printf '[px4_vision_odom-1] [ERROR] [1766.9] [px4_vision_odom]: odometry is 4.7 s old\n' >> "${T}/run/sim_session_91/px4_bringup.log"
run_doctor --domain 91
expect_rc 0
expect_line '^WARN  logs: 2 error lines that are not known noise'
expect_line '^        px4_bringup.log: \[px4_vision_odom-N\] \[ERROR\] \[N\] \[px4_vision_odom\]: odometry is N s old$'
if [[ "$(grep -c '^        px4_bringup.log' <<< "${OUT}")" == 1 ]]; then ok "the two lines count as one distinct line"; else bad "distinct lines not merged"; fi

case_ "logs: PX4's own 'ERROR [module]' format in px4.log -> WARN (only in px4.log)"
make_session
printf '\033[1;31mERROR \033[0m[commander] Arming denied: resolve system health failures first\n' >> "${T}/run/sim_session_91/px4.log"
printf 'INFO  [commander] Ready for takeoff!\n' >> "${T}/run/sim_session_91/px4.log"
printf 'ERROR [not px4 format outside px4.log]\n' >> "${T}/run/sim_session_91/monitor.log"
run_doctor --domain 91
expect_rc 0
expect_line '^WARN  logs: 1 error lines that are not known noise'
expect_line '^        px4.log: ERROR \[commander\] Arming denied: resolve system health failures first$'
expect_no 'monitor.log: ERROR'

case_ "a source changed after the session start -> WARN source_after_start"
make_session; echo '// changed' >> "${T}/ws/src/pkg_a/src/a.cpp"
run_doctor --domain 91
expect_line '^WARN  source_after_start: 1 files under .*/ws/src changed after 2026-12-12T09:00:00\+01:00, e.g. pkg_a/src/a.cpp \(the session started before these changes: restart it to run them\)'
expect_line '^WARN  build_fresh: 1 of 1 packages in .* built before their sources changed'
expect_line '^        pkg_a 1 files, e.g. src/pkg_a/src/a.cpp$'

case_ "a last build that failed -> WARN build_fresh"
make_session; echo 1 > "${T}/ws/build/pkg_a/colcon_build.rc"; touch -d '2026-12-12 08:30' "${T}/ws/build/pkg_a/colcon_build.rc"
run_doctor --domain 91
expect_line '^        pkg_a last build failed \(colcon_build.rc 1\)$'

case_ "a Python-only change does not ask for a rebuild"
make_session; mkdir -p "${T}/ws/src/pkg_a/scripts"; echo 'x = 1' > "${T}/ws/src/pkg_a/scripts/tool.py"
run_doctor --domain 91
expect_line '^PASS  build_fresh: '

case_ "--preflight with a fabricated session process, px4 and UDP 8888 taken -> FAIL simulator_free"
make_session; FAKE_SS_LINE="UNCONN 0 0 0.0.0.0:8888 0.0.0.0:*"
run_doctor --preflight
expect_rc 1
expect_line '^FAIL  simulator_free: sim_session_91 runs \(owner claude:lead-session, started 2026-12-12T09:00:00\+01:00\); px4 runs \(pid 1006\); UDP 8888 is taken \(one simulator at a time on this laptop'
expect_no '^(PASS|FAIL|WARN)  session:'

case_ "--preflight on a free laptop -> PASS simulator_free, exit 0"
make_session; rm -rf "${PROC:?}"/100[1-7]
run_doctor --preflight
expect_rc 0
expect_line '^PASS  simulator_free: no SIM_SESSION process, no px4, UDP 8888 free'

case_ "--preflight: a course-check Gazebo (gz sim through ruby, no SIM_SESSION) -> FAIL naming pid and GZ_PARTITION; a GUI gz sim with unreadable environ too"
make_session; rm -rf "${PROC:?}"/100[1-7]
fake_proc 3001 "GZ_PARTITION=course_sim_check_77 ROS_DOMAIN_ID=77" /usr/bin/ruby3.2 /usr/bin/gz sim -s -r /tmp/w.sdf
fake_proc 3002 "HOME=/x" "gz sim -g                    "
chmod 000 "${PROC}/3002/environ"
fake_proc 3003 "HOME=/x" bash -c "gz sim -s -r w.sdf"
run_doctor --preflight
chmod 644 "${PROC}/3002/environ"
expect_rc 1
expect_line '^FAIL  simulator_free: a Gazebo simulator outside a sim session runs \(gz sim, pid 3001, GZ_PARTITION=course_sim_check_77\); a Gazebo simulator outside a sim session runs \(gz sim, pid 3002, environment not readable\) \(one simulator'
expect_no 'pid 3003'

case_ "build_idle: a colcon build in the container's /workspace -> FAIL (both modes)"
make_session
fake_proc 2001 "HOME=/x" /usr/bin/python3 /usr/bin/colcon build --symlink-install --packages-up-to px4_bringup
ln -s /workspace "${PROC}/2001/cwd"
run_doctor --domain 91
expect_rc 1
expect_line '^FAIL  build_idle: colcon build \(pid 2001\) in /workspace \(it rewrites the install a session runs from: wait for it\)'
run_doctor --preflight
expect_rc 1
expect_line '^FAIL  build_idle: colcon build \(pid 2001\) in /workspace'

case_ "build_idle: a host colcon build in the tree the container mounts -> FAIL"
make_session
fake_proc 2002 "HOME=/x" colcon build
ln -s "${T}/ws" "${PROC}/2002/cwd"
run_doctor --preflight
expect_rc 1
expect_line "^FAIL  build_idle: colcon build \\(pid 2002\\) in ${T}/ws "

case_ "build_idle: a colcon test in /workspace, a build in a worktree folder -> WARN, exit 0"
make_session; rm -rf "${PROC:?}"/100[1-7]   # no simulator: only build_idle decides
fake_proc 2003 "HOME=/x" /usr/bin/python3 /usr/bin/colcon test --packages-select frenet_pursuit_controller
ln -s /workspace "${PROC}/2003/cwd"
fake_proc 2004 "HOME=/x" /usr/bin/python3 /usr/bin/colcon build
ln -s /workspace/.worktrees/agent-x "${PROC}/2004/cwd"
run_doctor --preflight
expect_rc 0
expect_line '^WARN  build_idle: colcon test \(pid 2003\) in /workspace; colcon build \(pid 2004\) in /workspace/.worktrees/agent-x \(its load lowers the real-time factor\)'

case_ "build_idle: a shell that only names colcon, and ctest -> not counted, PASS"
make_session; rm -rf "${PROC:?}"/100[1-7]   # no simulator: only build_idle decides
fake_proc 2005 "HOME=/x" bash -c "source /opt/ros/jazzy/setup.bash; cd /workspace && colcon build"
ln -s /workspace "${PROC}/2005/cwd"
fake_proc 2006 "HOME=/x" /usr/bin/ctest -C Release
ln -s /workspace/build/x "${PROC}/2006/cwd"
run_doctor --preflight
expect_rc 0
expect_line '^PASS  build_idle: no colcon process'

case_ "--preflight, real /proc: a sleep child of this test with SIM_SESSION=sim_session_99 -> FAIL naming it"
make_session; PROC=/proc
env SIM_SESSION=sim_session_99 sleep 120 &
SLEEP_PID=$!
sleep 0.2
run_doctor --preflight
CHILD_PID="${SLEEP_PID}"
kill "${SLEEP_PID}" 2>/dev/null || true; wait "${SLEEP_PID}" 2>/dev/null || true; SLEEP_PID=""
expect_rc 1
expect_line '^FAIL  simulator_free: .*sim_session_99 runs \(owner unknown, started unknown\)'
if [[ -d "/proc/${CHILD_PID}" ]]; then bad "sleep child ${CHILD_PID} still runs"; else ok "sleep child ${CHILD_PID} stopped"; fi

case_ "laptop: clamped CPU under load, weak charger -> WARN laptop (never FAIL)"
make_session
printf 'processor\t: 0\ncpu MHz\t\t: 1400.000\nprocessor\t: 1\ncpu MHz\t\t: 1600.000\n' > "${PROC}/cpuinfo"
echo "6.50 5.00 4.00 3/100 1234" > "${PROC}/loadavg"
printf 'SwapTotal:       2097148 kB\nSwapFree:          1048574 kB\n' > "${PROC}/meminfo"
mkdir -p "${T}/power/ucsi-source-psy-USBC000:001" "${T}/power/ucsi-source-psy-USBC000:002"
echo 1 > "${T}/power/ucsi-source-psy-USBC000:001/online"
echo 5000000 > "${T}/power/ucsi-source-psy-USBC000:001/voltage_now"
echo 3000000 > "${T}/power/ucsi-source-psy-USBC000:001/current_now"
echo 0 > "${T}/power/ucsi-source-psy-USBC000:002/online"
run_doctor --domain 91
expect_rc 0
expect_line '^WARN  laptop: CPU 1500 MHz, WARN: CPU is clamped \(below 2000 MHz at load 6.50 > 4\), check the charger, charger 15 W .*WARN: charger below 100 W, swap used 1023 of 2047 MiB, load 6.50'
echo 20000000 > "${T}/power/ucsi-source-psy-USBC000:001/voltage_now"
echo 5000000 > "${T}/power/ucsi-source-psy-USBC000:001/current_now"
echo "1.00 1.00 1.00 3/100 1234" > "${PROC}/loadavg"
run_doctor --domain 91
expect_line '^PASS  laptop: CPU 1500 MHz, charger 100 W'
# max files present but 0: the now values count.
echo 0 > "${T}/power/ucsi-source-psy-USBC000:001/voltage_max"
echo 0 > "${T}/power/ucsi-source-psy-USBC000:001/current_max"
run_doctor --domain 91
expect_line '^PASS  laptop: CPU 1500 MHz, charger 100 W \(UCSI-reported, the larger of now and max: ucsi-source-psy-USBC000:001: now 20.0 V x 5.00 A, max 0.0 V x 0.00 A\)'

case_ "laptop: charger now < max (UCSI shows 5 V while the battery charges) -> the max counts"
make_session
mkdir -p "${T}/power/ucsi-source-psy-USBC000:001"
echo 1 > "${T}/power/ucsi-source-psy-USBC000:001/online"
echo 5000000 > "${T}/power/ucsi-source-psy-USBC000:001/voltage_now"
echo 2230000 > "${T}/power/ucsi-source-psy-USBC000:001/current_now"
echo 19500000 > "${T}/power/ucsi-source-psy-USBC000:001/voltage_max"
echo 2230000 > "${T}/power/ucsi-source-psy-USBC000:001/current_max"
run_doctor --domain 91
expect_line '^WARN  laptop: charger 43 W \(UCSI-reported, the larger of now and max: ucsi-source-psy-USBC000:001: now 5.0 V x 2.23 A, max 19.5 V x 2.23 A\), WARN: charger below 100 W'
echo 6670000 > "${T}/power/ucsi-source-psy-USBC000:001/current_max"
run_doctor --domain 91
expect_line '^PASS  laptop: charger 130 W \(UCSI-reported, the larger of now and max: ucsi-source-psy-USBC000:001: now 5.0 V x 2.23 A, max 19.5 V x 6.67 A\)'

case_ "Control Center image older than the last commit under control_center/ -> WARN; none running -> no line"
make_session
mkdir -p "${T}/cc"; git -C "${T}/cc" init -q; echo a > "${T}/cc/app.py"; git -C "${T}/cc" add app.py
GIT_COMMITTER_DATE='2026-12-10T20:20:10+01:00' GIT_AUTHOR_DATE='2026-12-10T20:20:10+01:00' \
    git -C "${T}/cc" -c user.name=t -c user.email=t@t commit -qm a
export FAKE_DOCKER_PS="control_center-control_center-1 jazzy_slam_x86_64" FAKE_CC_DIR="${T}/cc"
export FAKE_CC_IMAGE_CREATED="2026-12-09T17:37:14.789269224+01:00"
run_doctor --domain 91
expect_line '^WARN  control_center_image: image built 2026-12-09T17:37:14, last commit under .*/cc 2026-12-10T20:20:10\+01:00 \(the page you look at is older than the source'
export FAKE_CC_IMAGE_CREATED="2026-12-11T10:00:00.1+01:00"
run_doctor --domain 91
expect_line '^PASS  control_center_image: '
export FAKE_DOCKER_PS="jazzy_slam_x86_64"
run_doctor --domain 91
expect_no 'control_center_image'

case_ "the tree comes from the container's /workspace mount; PROJECT_DIR without a container"
make_session; export FAKE_CT_ID=""
run_doctor --domain 91
expect_line "build_fresh: .*${REPO_DIR}"
make_session
run_doctor --domain 91
expect_line "build_fresh: 1 built packages in ${T}/ws"

case_ ".env.local says ROS_DDS_MODE=tailscale, tailscale0 has no address: the container is still found through dcomp ps"
make_session
C="${T}/copy"
mkdir -p "${C}/scripts/lib" "${C}/docker"
cp "${DOCTOR}" "${C}/scripts/"; cp "${REPO_DIR}/scripts/lib/dc.sh" "${C}/scripts/lib/"; : > "${C}/docker/docker-compose.yml"
printf 'ROS_DDS_MODE=tailscale\nROS_STATIC_PEERS=1.2.3.4\n' > "${C}/.env.local"
DOCTOR_UNDER_TEST="${C}/scripts/sim_doctor.sh"
run_doctor --domain 91
DOCTOR_UNDER_TEST=""
expect_rc 0
expect_line "^PASS  build_fresh: 1 built packages in ${T}/ws,"
expect_line '^PASS  real_time_factor: 0.55 '
expect_no 'tailscale0 has no IPv4'
if grep -q "compose .*ps -q ackermann_slam" "${T}/fake.log"; then ok "dcomp ps reached docker"; else bad "dcomp ps did not reach docker"; fi

case_ "wrong arguments -> exit 2"
make_session
run_doctor --bogus
expect_rc 2
run_doctor --domain abc
expect_rc 2
run_doctor --domain
expect_rc 2

case_ "--help prints the header"
run_doctor --help
expect_rc 0
expect_line '^Is the simulator session healthy, and may I use it'

echo
echo "test_sim_doctor: ${PASSED} passed, ${FAILED} failed"
(( FAILED == 0 ))
