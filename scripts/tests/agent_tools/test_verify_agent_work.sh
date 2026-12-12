#!/usr/bin/env bash
# Test scripts/verify_agent_work.sh without the dev container and without a
# simulator: fake docker (compose) and xhost first on PATH, fake patch and
# simulator scripts (VERIFY_SCRIPTS_DIR), a fabricated process table
# (VERIFY_PROC). Every fake appends its call to a log the checks read; the
# step accounting under test is the script's own.
#
# Usage: bash scripts/tests/agent_tools/test_verify_agent_work.sh   (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
VERIFY="${REPO_DIR}/scripts/verify_agent_work.sh"

T="$(mktemp -d)"
trap 'rm -rf "${T}"' EXIT
mkdir -p "${T}/bin" "${T}/scripts"

# Fake docker: compose ps/up/stop/exec/down and inspect. The container's state
# is a file (FAKE_STATE/running). FAKE_FAIL: extended regex; an exec whose
# command matches it exits 1.
cat > "${T}/bin/docker" <<'EOF'
#!/usr/bin/env bash
running() { [[ -f "${FAKE_STATE}/running" ]]; }
if [[ "$1" == compose ]]; then
    shift
    [[ "$1" == version ]] && { echo "Docker Compose version v2.fake"; exit 0; }
    [[ "$1" == -f ]] && shift 2
    echo "compose $*" >> "${FAKE_LOG}"
    case "$1" in
        ps)
            running || exit 0
            if [[ "$2" == -q ]]; then echo ctfake; else echo ackermann_slam; fi ;;
        up)   echo "env at up: ROS_DDS_MODE=${ROS_DDS_MODE:-} ROS_STATIC_PEERS=${ROS_STATIC_PEERS:-}" >> "${FAKE_LOG}"
              [[ -z "${FAKE_UP_FAIL:-}" ]] || exit 1; touch "${FAKE_STATE}/running" ;;
        stop) rm -f "${FAKE_STATE}/running" ;;
        down) rm -f "${FAKE_STATE}/running" ;;
        exec)
            running || { echo "service ackermann_slam is not running" >&2; exit 1; }
            cmd="${*: -1}"
            [[ "${cmd}" == true ]] && exit 0
            if [[ -n "${FAKE_FAIL:-}" ]] && grep -Eq "${FAKE_FAIL}" <<< "${cmd}"; then
                echo "fake failure: ${cmd}"; exit 1
            fi
            exit 0 ;;
    esac
    exit 0
fi
echo "docker $*" >> "${FAKE_LOG}"
if [[ "$1" == inspect ]]; then echo "${FAKE_WORKSPACE}"; fi
exit 0
EOF
# Fake ip: tailscale0 has no IPv4 address (dc.sh's Tailscale DDS mode must not be needed).
cat > "${T}/bin/ip" <<'EOF'
#!/usr/bin/env bash
echo 'Device "tailscale0" does not exist.' >&2
exit 1
EOF
cat > "${T}/bin/xhost" <<'EOF'
#!/usr/bin/env bash
echo "xhost $*" >> "${FAKE_LOG}"
EOF
# Fake patch and simulator scripts: log the call, exit FAKE_RC_<name>.
for s in apply_vins_fusion_patch apply_px4_ros2_patch start_sim_session sim_doctor stop_sim_session; do
    cat > "${T}/scripts/${s}.sh" <<EOF
#!/usr/bin/env bash
echo "${s} \$*" >> "\${FAKE_LOG}"
exit "\${FAKE_RC_${s}:-0}"
EOF
done
chmod +x "${T}/bin/"* "${T}/scripts/"*

PASSED=0; FAILED=0
OUT=""; RC=0
reset() {
    rm -rf "${T}/state" "${T}/proc" "${T}/fake.log"
    mkdir -p "${T}/state" "${T}/proc"
    : > "${T}/fake.log"
    unset FAKE_FAIL FAKE_UP_FAIL FAKE_RC_apply_vins_fusion_patch FAKE_RC_apply_px4_ros2_patch \
        FAKE_RC_start_sim_session FAKE_RC_sim_doctor FAKE_RC_stop_sim_session
    export FAKE_WORKSPACE="${REPO_DIR}"
    touch "${T}/state/running"   # the container runs unless a case says otherwise
}
# DC_ALLOW_WORKTREE=1: this suite may run from a git worktree, where dc.sh
# refuses `compose up`; the guard itself has its own case below.
run_verify() {
    RC=0
    OUT="$(env -u CI PATH="${T}/bin:${PATH}" FAKE_LOG="${T}/fake.log" FAKE_STATE="${T}/state" \
        VERIFY_SCRIPTS_DIR="${T}/scripts" VERIFY_PROC="${T}/proc" DC_ALLOW_WORKTREE="${ALLOW_WT-1}" \
        bash "${VERIFY_UNDER_TEST:-${VERIFY}}" "$@" 2>&1)" || RC=$?
}
ok()  { PASSED=$((PASSED + 1)); echo "  ok:   $*"; }
bad() {
    FAILED=$((FAILED + 1)); echo "  FAIL: $*"
    while IFS= read -r l; do echo "      | ${l}"; done <<< "${OUT}"
    while IFS= read -r l; do echo "      log| ${l}"; done < "${T}/fake.log"
}
expect_rc()   { if [[ "${RC}" == "$1" ]]; then ok "exit ${RC}"; else bad "exit ${RC}, expected $1"; fi; }
expect_line() { if grep -Eq -- "$1" <<< "${OUT}"; then ok "line /$1/"; else bad "no line /$1/"; fi; }
expect_no()   { if grep -Eq -- "$1" <<< "${OUT}"; then bad "unexpected line /$1/"; else ok "no line /$1/"; fi; }
called()      { if grep -Eq -- "$1" "${T}/fake.log"; then ok "called /$1/"; else bad "not called /$1/"; fi; }
not_called()  { if grep -Eq -- "$1" "${T}/fake.log"; then bad "called /$1/"; else ok "not called /$1/"; fi; }
row() {  # row STEP RESULT: the summary table has STEP with RESULT
    if grep -Eq "^  $1 +(gating|advisory) +$2" <<< "${OUT}"; then ok "row ${1} ${2}"; else bad "no row ${1} ${2}"; fi
}
# Lint calls as the script makes them (gating lists start with these dirs).
CMAKE_GATING='ament_lint_cmake src/ackermann_control'
FLAKE8_GATING='ament_flake8 src/cuvslam_bringup$'
CPPLINT_GATING='ament_cpplint src/ackermann_control src/safety$'
FLAKE8_ADVISORY='ament_flake8 scripts tools'

echo "== everything passes -> exit 0, verdict PASS, container left running"
reset
run_verify
expect_rc 0
expect_line '^VERDICT: PASS: every gating step passed'
row "dev container" "PASS"
row patches PASS; row build PASS; row "unit tests" PASS; row simulator PASS
row 'lint lint_cmake \(gating\)' PASS; row 'lint flake8 \(advisory\)' PASS
called '^apply_vins_fusion_patch $'; called '^apply_px4_ros2_patch $'
called 'colcon build .*--packages-up-to px4_ros2_cpp'
called 'colcon build .*--packages-up-to ackermann_control safety px4_bringup robot_bringup ackermann_nav2_bringup rtabmap_bringup cuvslam_bringup description_robot realsense_camera_bringup rover_monitor driving_scenarios'
called 'source /opt/ros/\$\{ROS_DISTRO\}/setup.bash'
not_called 'jazzy/setup.bash'
called 'colcon test .*--return-code-on-test-failure --packages-select ackermann_nav2_bringup course_map driving_scenarios frenet_pursuit_controller px4_bringup realsense_camera_bringup robot_bringup rover_monitor && colcon test-result --verbose'
called '^start_sim_session --domain 76$'; called '^sim_doctor --domain 76$'; called '^stop_sim_session --domain 76$'
not_called 'compose (up|stop|down)'
not_called 'ros2 launch'
if [[ "$(grep -E '^(start_sim_session|sim_doctor|stop_sim_session) ' "${T}/fake.log" | cut -d' ' -f1 | paste -sd,)" == "start_sim_session,sim_doctor,stop_sim_session" ]]; then
    ok "order start, doctor, stop"
else bad "order: $(grep 'sim_' "${T}/fake.log" | tr '\n' ';')"; fi
expect_no 'Completed Successfully'

echo "== the container was not running: started, waited for, stopped at the end"
reset; rm "${T}/state/running"
run_verify
expect_rc 0
called '^compose up -d ackermann_slam$'
called '^compose exec -T ackermann_slam true$'
called '^compose stop ackermann_slam$'
not_called 'compose down'
called '^xhost \+local:'

echo "== the container could not be started -> exit 1, the container steps NOT RUN, the stop still called"
reset; rm "${T}/state/running"; export FAKE_UP_FAIL=1
run_verify
expect_rc 1
row "dev container" FAIL
row build "NOT RUN"; row "unit tests" "NOT RUN"; row simulator "NOT RUN"; row 'lint flake8 \(gating\)' "NOT RUN"
called '^compose stop ackermann_slam$'
not_called 'start_sim_session'

echo "== a patch fails -> exit 1, build/tests/simulator NOT RUN, lint still runs"
reset; export FAKE_RC_apply_px4_ros2_patch=1
run_verify
expect_rc 1
expect_line '^VERDICT: FAIL: gating step\(s\) failed: patches\. The work is not verified\.'
row patches FAIL; row build "NOT RUN"; row "unit tests" "NOT RUN"; row simulator "NOT RUN"
row 'lint cpplint \(gating\)' PASS
not_called 'colcon build'; not_called 'start_sim_session'

echo "== the build fails -> exit 1, tests and simulator NOT RUN, lint runs"
reset; export FAKE_FAIL='colcon build .*--packages-up-to ackermann_control'
run_verify
expect_rc 1
expect_line '^VERDICT: FAIL: gating step\(s\) failed: build\.'
row build FAIL
row "unit tests" "NOT RUN +needs the build: the build failed"; row simulator "NOT RUN"
not_called 'colcon test --'; not_called 'start_sim_session'
called "${CMAKE_GATING}"

echo "== the unit tests fail -> exit 1, the simulator and lint still run"
reset; export FAKE_FAIL='colcon test --'
run_verify
expect_rc 1
expect_line '^VERDICT: FAIL: gating step\(s\) failed: unit tests\.'
row "unit tests" FAIL; row simulator PASS; row 'lint flake8 \(gating\)' PASS

echo "== the simulator start fails -> exit 1, doctor not run, the session stop still called"
reset; export FAKE_RC_start_sim_session=1
run_verify
expect_rc 1
expect_line '^VERDICT: FAIL: gating step\(s\) failed: simulator\.'
row simulator FAIL
called '^start_sim_session --domain 76$'; not_called '^sim_doctor'; called '^stop_sim_session --domain 76$'

echo "== the doctor finds a FAIL -> exit 1, the session still stopped"
reset; export FAKE_RC_sim_doctor=1
run_verify
expect_rc 1
row simulator FAIL
called '^stop_sim_session --domain 76$'

echo "== the session stop fails -> exit 1"
reset; export FAKE_RC_stop_sim_session=1
run_verify
expect_rc 1
row simulator FAIL

echo "== a gating lint fails -> exit 1, named"
reset; export FAKE_FAIL="${FLAKE8_GATING}"
run_verify
expect_rc 1
expect_line '^VERDICT: FAIL: gating step\(s\) failed: lint flake8 \(gating\)\.'
row 'lint flake8 \(gating\)' FAIL; row 'lint flake8 \(advisory\)' PASS

echo "== cpplint gating fails too -> both named"
reset; export FAKE_FAIL="${CPPLINT_GATING}|${CMAKE_GATING}"
run_verify
expect_rc 1
expect_line '^VERDICT: FAIL: gating step\(s\) failed: lint lint_cmake \(gating\), lint cpplint \(gating\)\.'

echo "== an advisory lint fails -> exit 0, the table shows it"
reset; export FAKE_FAIL="${FLAKE8_ADVISORY}"
run_verify
expect_rc 0
expect_line '^VERDICT: PASS'
row 'lint flake8 \(advisory\)' 'FAIL \(advisory\)'

echo "== a SIM_SESSION process runs -> exit 3, nothing built or launched, lint runs (container up)"
reset
mkdir -p "${T}/proc/4242"; printf 'HOME=/x\0SIM_SESSION=sim_session_77\0' > "${T}/proc/4242/environ"; echo bash > "${T}/proc/4242/comm"
run_verify
expect_rc 3
expect_line '^VERDICT: NOT VERIFIED \(inconclusive, not a pass\): gating step\(s\) not run: patches, build, unit tests, simulator\.'
row build "NOT RUN +simulator session sim_session_77 is running: the build would change the install it runs from; run again when it is stopped"
not_called 'colcon'; not_called 'apply_'; not_called 'start_sim_session'; not_called 'stop_sim_session'
row 'lint flake8 \(gating\)' PASS
not_called 'compose (up|stop|down)'
expect_no '^VERDICT: PASS'

echo "== a px4 process runs, container down -> exit 3, the container is not started, lint NOT RUN"
reset; rm "${T}/state/running"
mkdir -p "${T}/proc/555"; printf 'HOME=/x\0' > "${T}/proc/555/environ"; echo px4 > "${T}/proc/555/comm"
run_verify
expect_rc 3
row build "NOT RUN +a PX4 SITL \(px4, pid 555\) is running"
row 'lint flake8 \(gating\)' "NOT RUN +the dev container is not running and is not started while"
not_called 'compose up'; not_called 'colcon'

echo "== a course-check Gazebo (gz sim through ruby, no SIM_SESSION, no px4) runs -> exit 3, nothing built or launched"
reset
mkdir -p "${T}/proc/3001"; printf 'GZ_PARTITION=course_sim_check_77\0ROS_DOMAIN_ID=77\0' > "${T}/proc/3001/environ"
printf '/usr/bin/ruby3.2\0/usr/bin/gz\0sim\0-s\0-r\0/tmp/w.sdf\0' > "${T}/proc/3001/cmdline"; echo ruby > "${T}/proc/3001/comm"
run_verify
expect_rc 3
row build "NOT RUN +a Gazebo simulator \(gz sim, pid 3001, GZ_PARTITION=course_sim_check_77\) is running: the build would change the install"
not_called 'colcon'; not_called 'start_sim_session'

echo "== a SIM_SESSION process and a failing gating lint -> exit 1 (a failure outranks not run)"
reset; export FAKE_FAIL="${FLAKE8_GATING}"
mkdir -p "${T}/proc/4242"; printf 'SIM_SESSION=sim_session_77\0' > "${T}/proc/4242/environ"
run_verify
expect_rc 1

echo "== a colcon test runs in the container's /workspace -> exit 3, nothing built, tested or launched"
reset
mkdir -p "${T}/proc/777"; printf '/usr/bin/python3\0/usr/bin/colcon\0test\0--packages-select\0frenet_pursuit_controller\0' > "${T}/proc/777/cmdline"
ln -s /workspace "${T}/proc/777/cwd"
run_verify
expect_rc 3
row build "NOT RUN +colcon test \(pid 777\) runs in /workspace: it shares build/ and install/ with this run; run again when it has ended"
row "unit tests" "NOT RUN"; row simulator "NOT RUN"; row patches "NOT RUN"
not_called 'colcon'; not_called 'apply_'; not_called 'start_sim_session'
row 'lint flake8 \(gating\)' PASS

echo "== a host colcon build in this checkout -> exit 3"
reset
mkdir -p "${T}/proc/778"; printf 'colcon\0build\0' > "${T}/proc/778/cmdline"
ln -s "${REPO_DIR}" "${T}/proc/778/cwd"
run_verify
expect_rc 3
row build "NOT RUN +colcon build \(pid 778\) runs in ${REPO_DIR}:"

echo "== a colcon build in a worktree folder and a shell naming colcon do not block -> exit 0"
reset
mkdir -p "${T}/proc/779" "${T}/proc/780"
printf '/usr/bin/python3\0/usr/bin/colcon\0build\0' > "${T}/proc/779/cmdline"; ln -s /workspace/.worktrees/agent-x "${T}/proc/779/cwd"
printf 'bash\0-c\0cd /workspace && colcon build\0' > "${T}/proc/780/cmdline"; ln -s /workspace "${T}/proc/780/cwd"
run_verify
expect_rc 0
row build PASS

echo "== the container mounts another tree at /workspace -> exit 3, nothing built, linted or launched"
reset; export FAKE_WORKSPACE=/home/someone/other_checkout
run_verify
expect_rc 3
row build "NOT RUN +the dev container has /home/someone/other_checkout at /workspace, not this checkout"
row 'lint lint_cmake \(gating\)' "NOT RUN"
not_called 'colcon'; not_called 'ament_'; not_called 'start_sim_session'

echo "== a failing step with a container this script started: still stopped"
reset; rm "${T}/state/running"; export FAKE_FAIL='colcon build'
run_verify
expect_rc 1
called '^compose stop ackermann_slam$'
not_called 'compose down'

echo "== a copy in a temporary repository: from its linked worktree a stopped container is NOT RUN (exit 3), from the main checkout it is started"
reset; rm "${T}/state/running"
R="${T}/repo"
mkdir -p "${R}/scripts/lib" "${R}/docker"
cp "${VERIFY}" "${R}/scripts/"; cp "${REPO_DIR}/scripts/lib/dc.sh" "${R}/scripts/lib/"; : > "${R}/docker/docker-compose.yml"
git init -q "${R}"; git -C "${R}" add scripts docker
git -C "${R}" -c user.name=t -c user.email=t@t commit -qm init
git -C "${R}" worktree add -q "${R}/.worktrees/wt" -b wt
ALLOW_WT="" VERIFY_UNDER_TEST="${R}/.worktrees/wt/scripts/verify_agent_work.sh"
FAKE_WORKSPACE="${R}/.worktrees/wt" run_verify
expect_rc 3
row "dev container" "NOT RUN +the dev container is not running, and ${R}/.worktrees/wt is a git worktree: .*run from the main checkout ${R}$"
not_called 'compose up'; not_called 'colcon'
reset; rm "${T}/state/running"
FAKE_WORKSPACE="${R}" VERIFY_UNDER_TEST="${R}/scripts/verify_agent_work.sh" run_verify
expect_rc 0
called '^compose up -d ackermann_slam$'
row build PASS
ALLOW_WT=1; VERIFY_UNDER_TEST=""

echo "== .env.local selects Tailscale DDS with a static peer, tailscale0 has no address: ps/exec still work, the started container gets local DDS and no peers"
reset; rm "${T}/state/running"
R2="${T}/repo2"
mkdir -p "${R2}/scripts/lib" "${R2}/docker"
cp "${VERIFY}" "${R2}/scripts/"; cp "${REPO_DIR}/scripts/lib/dc.sh" "${R2}/scripts/lib/"; : > "${R2}/docker/docker-compose.yml"
printf 'ROS_DDS_MODE=tailscale\nROS_STATIC_PEERS=1.2.3.4\n' > "${R2}/.env.local"
FAKE_WORKSPACE="${R2}" VERIFY_UNDER_TEST="${R2}/scripts/verify_agent_work.sh" run_verify
expect_rc 0
called '^env at up: ROS_DDS_MODE=local ROS_STATIC_PEERS=$'
expect_no 'tailscale0 has no IPv4'
row build PASS
reset
FAKE_WORKSPACE="${R2}" VERIFY_UNDER_TEST="${R2}/scripts/verify_agent_work.sh" run_verify
expect_rc 0
row "dev container" "PASS +was running"
not_called 'compose up'
VERIFY_UNDER_TEST=""

echo "== the test exec runs on domain 75, LOCALHOST, no peers; the build and lint execs do not"
reset
run_verify
called '^compose exec -e ROS_DOMAIN_ID=75 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROS_STATIC_PEERS= -T ackermann_slam bash -c .*colcon test --event-handlers'
called '^compose exec -T ackermann_slam bash -c .*colcon build'
not_called 'ROS_DOMAIN_ID=75 .*colcon build'
not_called 'ROS_DOMAIN_ID=75 .*ament_'

echo "== wrong argument -> exit 2; --help prints the header"
reset
run_verify --bogus
expect_rc 2
run_verify --help
expect_rc 0
expect_line '^verify_agent_work.sh: the verification gate'

echo
echo "test_verify_agent_work: ${PASSED} passed, ${FAILED} failed"
(( FAILED == 0 ))
