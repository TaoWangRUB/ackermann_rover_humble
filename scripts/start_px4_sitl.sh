#!/usr/bin/env bash
# Start PX4 SITL inside the Docker container.
#
# Usage (from host):
#   ./scripts/start_px4_sitl.sh               # custom ackermann model (standalone, needs Gazebo)
#   ./scripts/start_px4_sitl.sh --official    # official gz_rover_ackermann (PX4 spawns Gazebo itself)
#   ./scripts/start_px4_sitl.sh --vio         # custom model + VIO-only EKF2 (no GPS)
#   ./scripts/start_px4_sitl.sh --official --vio  # official model + VIO-only EKF2
#   ./scripts/start_px4_sitl.sh --reversible-drive  # bidirectional wheel ESC (see below)
#   ./scripts/start_px4_sitl.sh --fast-wheels  # custom model: 3.85 m/s at full throttle (see below)
#   ./scripts/start_px4_sitl.sh build         # rebuild PX4 inside Docker first
#
# --- Wheel ESC model ---
# By default the simulated wheel motor behaves like the rover's unidirectional
# ESC: throttle -1 = stop, +1 = full forward. This is what px4_bringup's
# RoverManual sends (bidirectional_esc=false). The stock airframe instead maps
# -1 to full reverse, so arming in RoverManual drove the sim rover backward.
# --reversible-drive keeps the stock mapping (0 = stop, -1 = full reverse);
# pass it together with start_ros2_nodes.sh --reversible-drive, and use it
# when testing PX4's closed-loop rover modes (speed_*), which assume 0 = stop:
# without it their "stop" (throttle 0) is half speed forward.
# Both ways the throttle rate limits are disabled as on the rover
# (RO_ACCEL_LIM/RO_DECEL_LIM/RO_JERK_LIM = -1).
# --fast-wheels (custom model only) widens the wheel range from 30 to
# 100 rad/s at full throttle, 3.85 m/s instead of 1.155, the most the
# Gazebo bridge's wheel output allows (SIM_GZ_WH range 0..200 around 100).
# The simulated wheels are motors with limited torque (ackermann_rover.urdf):
# full throttle is their no-load speed, and the 2.0 m/s profile runs at
# about half throttle with acceleration to spare (3.7 m/s^2 left at 2 m/s).
# Pass it together with px4_bringup
# drive_calibration:=config/sim_drive_calibration.yaml, which tells
# rover_manual_mode the new full-throttle speed (start_sim_session.sh does
# both unless --rover-speed).
#
# --- Default mode (custom model, standalone) ---
# Prerequisites:
#   1. Docker container running (docker-compose up -d)
#   2. Gazebo already running (robot_bringup with enable_px4_sitl:=true)
#   3. PX4-Autopilot mounted read-write at /px4 via docker-compose.yml
#   4. MicroXRCEAgent running (./scripts/start_microxrce_agent.sh)
#
# Environment overrides:
#   PX4_MODEL_NAME  Gazebo model to bind to  (default: ackermann)
#   PX4_AUTOSTART   Airframe ID              (default: 51000)
#   PX4_GZ_WORLD    Gazebo world name        (default: warehouse)
#
# --- Official mode (--official) ---
# Prerequisites:
#   1. Docker container running (docker-compose up -d)
#   2. No prior Gazebo needed — PX4 spawns Gazebo + model automatically.
#   3. PX4-Autopilot mounted read-write at /px4 via docker-compose.yml
#   4. MicroXRCEAgent running (./scripts/start_microxrce_agent.sh)
#
# Environment overrides:
#   PX4_GZ_WORLD    Gazebo world name        (default: rover)
#
# --- VIO mode (--vio) ---
# Disables GPS fusion, enables External Vision (EV) for position + velocity + yaw.
# After PX4 boots, run from pxh>:
#   commander set_ekf_origin 51.4934 7.4120 100.0
#   commander mode auto:loiter
# Verify with:
#   listener vehicle_local_position     (xy_valid and z_valid should be true)
#   ekf2 status                         (should show "Using EV position / EV velocity")
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/dc.sh"

PX4_BUILD_DIR="/px4/build/px4_sitl_default"

# --- Parse flags ---
OFFICIAL_MODEL=0
VIO_MODE=0
REVERSIBLE_DRIVE=0
FAST_WHEELS=0
POSITIONAL=()
for arg in "$@"; do
  case "$arg" in
    --official) OFFICIAL_MODEL=1 ;;
    --vio)      VIO_MODE=1 ;;
    --reversible-drive) REVERSIBLE_DRIVE=1 ;;
    --fast-wheels) FAST_WHEELS=1 ;;
    *) POSITIONAL+=("$arg") ;;
  esac
done
set -- "${POSITIONAL[@]+"${POSITIONAL[@]}"}"
if [[ "${FAST_WHEELS}" == "1" && "${OFFICIAL_MODEL}" == "1" ]]; then
    echo "ERROR: --fast-wheels is for the custom model only, not with --official." >&2
    exit 2
fi

# --- Wheel ESC model ---
# Airframe 51000 maps the reversible wheel motor [-1, 1] onto
# SIM_GZ_WH_MIN1..MAX1 = 70..130, and the Gazebo bridge sets wheel speed to
# output - 100 (GZMixingInterfaceWheel.cpp). So -1 is full reverse. Raising
# the minimum to 100 makes -1 = 0 rad/s, like PWM_MIN on the rover's
# unidirectional ESC. Set it explicitly either way: SITL keeps parameters
# across restarts, so a previous run's value would otherwise stick.
# --fast-wheels: 0..200 (reversible) or 100..200, +-100 rad/s or 0..100 rad/s.
# MAX1 is set every time for the same reason as MIN1: 130 is the airframe's
# own value, so without --fast-wheels nothing changes.
if [[ "${REVERSIBLE_DRIVE}" == "1" ]]; then
    WHEEL_MIN1=70
    ESC_LABEL="bidirectional (0 = stop, -1 = full reverse)"
else
    WHEEL_MIN1=100
    ESC_LABEL="unidirectional (-1 = stop, +1 = full forward)"
fi
WHEEL_MAX1=130
WHEEL_FULL_SPEED=1.155
if [[ "${FAST_WHEELS}" == "1" ]]; then
    WHEEL_MAX1=200
    WHEEL_FULL_SPEED=3.85
    if [[ "${REVERSIBLE_DRIVE}" == "1" ]]; then
        WHEEL_MIN1=0
    fi
    ESC_LABEL="${ESC_LABEL}, fast wheels (3.85 m/s at full throttle)"
fi
# Throttle rate limits as on the rover (RO_ACCEL_LIM/RO_DECEL_LIM/RO_JERK_LIM
# = -1, disabled; airframe 51000 sets 4/6/10). PX4 arms with the motor at 0
# and the SITL limits then ramp it toward the setpoint: with the
# unidirectional mapping above, 0 is half throttle, so the ramp jolted the
# rover ~10 cm forward on every arm.
# --- Rover geometry and speed loop (PX4's closed-loop modes, speed_*) ---
# Airframe 51000 describes PX4's own gz_rover_ackermann (wheelbase 0.5 m,
# 3.1 m/s at full throttle). The custom model is the real rover's size:
# wheelbase 0.174 m, and full wheel output is 30 rad/s on 38.5 mm wheels =
# 1.155 m/s (100 rad/s = 3.85 m/s with --fast-wheels). PX4's rate controller steers with atan(wheelbase * yaw rate /
# speed), the speed estimated from the throttle through RO_MAX_THR_SPEED, so
# both must be right or every turn comes out at the wrong radius. Speed loop,
# measured in the sim on 2026-12-05 with /cmd_vel steps: with the airframe's
# RO_SPEED_P 1.0 the rover overshot (0.50 m/s peak for 0.3) and oscillated
# around 0.1 m/s; 0.1 holds 0.31 for 0.3 and 0.12 for 0.1 without overshoot.
# RO_SPEED_TH 0.1 set the steering to zero below 0.1 m/s, where Nav2 drives
# its tightest arcs; 0.03 keeps them (0.46 m radius for 0.45 asked at
# 0.15 m/s). Set explicitly both ways, because SITL keeps parameters.
# --- Speed and yaw-rate loops for --fast-wheels (Rover Speed Rate mode) ---
# Tuned in the sim on 2026-12-11 (log/scenario_checks/px4tune2/) on the
# --fast-wheels drive: a motor line per wheel, 3.85 m/s at full throttle,
# time constant 0.485 s, dead time ~0.05 s; steering servo 5 rad/s.
# RO_SPEED_P 0.5, RO_SPEED_I 0.05: steps 0->1->2->1 reach 90 % in 0.37 s
# with 0-1 % overshoot and steady errors within 2 %; Nav2's 3 m/s^2 ramps
# are followed 0.15-0.18 s late (0.25-0.34 s with 0.1); P 1.0 made the
# wheels slip on steps (up to 3.8 m/s rim against body), P 0.25 lagged
# 0.21-0.25 s. RO_ACCEL_LIM/RO_DECEL_LIM stay off (above): with
# RO_DECEL_LIM 3 the up-steps overshot 28-34 % and the throttle chattered.
# A step to 0 (collision monitor) is motor braking only in PX4 (throttle 0
# below the PID): v x 0.485 s past the command, 0.97 m from 2 m/s.
# RO_YAW_RATE_P 0.05 (0.02 since the servo count further down),
# RO_YAW_RATE_I 1.0: a 0.3 rad/s kick at 2 m/s started
# a sustained 13-23 Hz cycle with P 0.25 (before), 0.18 (2 m/s) and 0.12
# (2.5 m/s = RO_SPEED_LIM); 0.05 keeps a factor 2 there (P 0.10 / I 2.0
# kicked at 2.5 m/s: no cycle). Yaw-rate steps of 0.3-0.9 rad/s at 1 and
# 2 m/s reach 90 % in 0.03-0.15 s, 100-105 % in steady state; the first
# step from 0 overshoots 19-25 % (6 % with I 0.3, which leaves more of the
# turn error while the speed ramps: PX4 steers with throttle x
# RO_MAX_THR_SPEED as the speed, v + 0.485 x acceleration on this drive).
# RO_YAW_RATE_TH 0.5 deg/s: the gyro's noise on the straights is below
# 0.002 rad/s peak to peak; with 3 deg/s PX4 read 0 for the lane
# controller's small corrections. RO_YAW_RATE_CORR 1: turns reach 100-105 %.
# RA_RATE_SPD_SRC 1, RA_RATE_SPD_MIN 0.3 (PX4 patch d36afee52e + 469563b48b
# on the fork's main; PX4 without it ignores both): the yaw-rate
# controller steers with PX4's measured forward speed, at least 0.3 m/s
# (the lane controller's lowest driven speed), instead of throttle x
# RO_MAX_THR_SPEED. Measured in the sim on 2026-12-12
# (log/scenario_checks/px4patch/), Rover Speed Rate, 0.5 rad/s held while
# the speed ramps at 3 m/s^2: 2 -> 1 m/s 100 % of the yaw rate (110 % with
# the throttle figure), 1 -> 0 and 2 -> 0.3 m/s no wrong-way feed-forward
# (27-51 % of the ramp before) and the rate loop's share of the path error
# 0.001-0.007 m (0.007-0.115); standing armed with a yaw-rate command the
# steering stays 0; a kick at 2 m/s stays quiet. Laps of lane_keep_lap at
# 2 m/s: lane max 0.023-0.025 m (0.033-0.035 before), yaw-rate error p95
# 0.06 rad/s (0.32), servo reversals in the junction 4 per s (16-19).
# RO_YAW_RATE_P 0.02 (was 0.05; measured in the sim on 2026-12-12,
# log/scenario_checks/servo/, Rover Speed Rate, lane_keep_lap at 2 m/s):
# at the rover's control timing (controller 100 ms, smoother 50 ms) the
# yaw-rate command arrives in stairs of up to 0.1-0.2 rad/s; P x the step
# kicked the wheels past the feed-forward for the 20-30 ms the yaw rate
# needs to follow, the yaw rate then overshot and the wheels came back:
# two direction changes per stair. The servo changed direction 5.7-6.4
# times a second in the junction against 1.3 for the command (P share
# 4.4-5.1/s, feed-forward 0.6/s); with P 0.02 1.9-2.0 against 1.3-2.0, the
# swings over 2 deg as often as the command's, lane max 0.020-0.021 m
# (0.021-0.024). P 0 did the same (1.9-2.0/s); I 0 made it worse (7.4/s).
# Confirmed in a fresh session with these values: at the sim's own timing
# 1.9-2.0/s (3.3-3.9 with 0.05), lane max 0.023-0.026 m, stops within
# 0.014 m; a 0.3 rad/s kick at 2 m/s overshoots 7 % (29 % with 0.05) and
# stays quiet; standing armed with a yaw-rate command the steering stays 0.
# RA_STOP_BRAKE 1 (PX4 patch 6a81d7c484 on the fork's main; a PX4 without
# it ignores the parameter): at a zero speed setpoint PX4's speed
# controller keeps braking with its proportional term until the measured speed
# is below RO_SPEED_TH, instead of throttle 0 and the motor braking alone (time
# constant 0.485 s). Needs RA_RATE_SPD_SRC 1 (with the throttle's speed the
# yaw-rate controller steers the wrong way while braking) and the reversible
# mapping (otherwise a negative throttle is a slower forward wheel). Measured
# in the sim on 2026-12-12 (log/scenario_checks/px4brake/), Rover Speed Rate,
# a zero on /cmd_vel: from 0.30 m/s the rover stands after 0.062 m (0.153 m
# before), from 1 m/s after 0.18-0.20 m, from 2 m/s after 0.53-0.65 m (0.99 m;
# throttle at -1 for 0.01-0.02 s, two wheels slip for 0.6-0.8 s, heading
# within 0.1 deg); decay time constant 0.16-0.17 s (0.21-0.23 s from 2 m/s);
# no reverse motion, no hunting, standing armed the throttle stays 0, a push
# to 0.23 m/s is braked out in 0.3 s; a start right after a stop: dead time
# 0.046 s, t90 0.40 s (0.027 / 0.37 s without). Once (1 of 7) PX4's speed
# estimate read -0.03 m/s at the threshold after a 2 m/s stop and the brake
# pushed the rover 0.017 m on. Every other set keeps 0 (--rover-speed mirrors
# the rover's firmware, which has no such option).
if [[ "${FAST_WHEELS}" == "1" ]]; then
    SPEED_P=0.5
    SPEED_I=0.05
    YAW_RATE_P=0.02
    YAW_RATE_I=1.0
    YAW_RATE_TH=0.5
    RATE_SPD_SRC=1
    RATE_SPD_MIN=0.3
    STOP_BRAKE=${REVERSIBLE_DRIVE}
else
    # The airframe's yaw-rate values and the 2026-12-05 speed loop; PX4's
    # default speed source (the throttle) for the yaw-rate controller.
    SPEED_P=0.1
    SPEED_I=0.01
    YAW_RATE_P=0.25
    YAW_RATE_I=0.01
    YAW_RATE_TH=3.0
    RATE_SPD_SRC=0
    RATE_SPD_MIN=0.2
    STOP_BRAKE=0
fi
if [[ "${OFFICIAL_MODEL}" == "1" ]]; then
    ROVER_PARAM_EXPORTS="export PX4_PARAM_RA_WHEEL_BASE=0.5
      export PX4_PARAM_RO_MAX_THR_SPEED=3.1
      export PX4_PARAM_RO_SPEED_P=1.0
      export PX4_PARAM_RO_SPEED_I=0.01
      export PX4_PARAM_RO_SPEED_TH=0.1
      export PX4_PARAM_RA_RATE_SPD_SRC=0
      export PX4_PARAM_RA_RATE_SPD_MIN=0.2
      export PX4_PARAM_RA_STOP_BRAKE=0"
else
    ROVER_PARAM_EXPORTS="export PX4_PARAM_RA_WHEEL_BASE=0.174
      export PX4_PARAM_RO_MAX_THR_SPEED=${WHEEL_FULL_SPEED}
      export PX4_PARAM_RO_SPEED_P=${SPEED_P}
      export PX4_PARAM_RO_SPEED_I=${SPEED_I}
      export PX4_PARAM_RO_SPEED_TH=0.03
      export PX4_PARAM_RO_YAW_RATE_P=${YAW_RATE_P}
      export PX4_PARAM_RO_YAW_RATE_I=${YAW_RATE_I}
      export PX4_PARAM_RO_YAW_RATE_TH=${YAW_RATE_TH}
      export PX4_PARAM_RO_YAW_RATE_CORR=1.0
      export PX4_PARAM_RA_RATE_SPD_SRC=${RATE_SPD_SRC}
      export PX4_PARAM_RA_RATE_SPD_MIN=${RATE_SPD_MIN}
      export PX4_PARAM_RA_STOP_BRAKE=${STOP_BRAKE}"
fi
SITL_PARAM_EXPORTS="export PX4_PARAM_SIM_GZ_WH_MIN1=${WHEEL_MIN1}
      export PX4_PARAM_SIM_GZ_WH_MAX1=${WHEEL_MAX1}
      export PX4_PARAM_RO_ACCEL_LIM=-1
      export PX4_PARAM_RO_DECEL_LIM=-1
      export PX4_PARAM_RO_JERK_LIM=-1
      ${ROVER_PARAM_EXPORTS}"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"
    exit 0
fi

# --- Build subcommand ---
if [[ "${1:-}" == "build" ]]; then
    echo "Building PX4 SITL inside Docker container..."
    xdcomp exec ackermann_slam bash -c "
      git config --global --add safe.directory '*'
      export GZ_DISTRO=harmonic
      cd /px4 && make px4_sitl_default
    "
fi

# --- Mode-specific config ---
if [[ "${OFFICIAL_MODEL}" == "1" ]]; then
    # Official gz_rover_ackermann: PX4 resolves airframe via PX4_SIM_MODEL (-> 51000),
    # spawns Gazebo itself, and loads the model from its own resource paths.
    # Mirrors exactly what `make px4_sitl gz_rover_ackermann` does.
    PX4_GZ_WORLD="${PX4_GZ_WORLD:-rover}"
    MODE_LABEL="official gz_rover_ackermann (PX4-managed Gazebo, world: ${PX4_GZ_WORLD})"

    [[ "${VIO_MODE}" == "1" ]] && MODE_LABEL="${MODE_LABEL} [VIO]"
    echo "Starting PX4 SITL (official mode) inside Docker container..."
    echo "  Mode:          ${MODE_LABEL}"
    echo "  Wheel ESC:     ${ESC_LABEL}"
    echo "  PX4 build dir: ${PX4_BUILD_DIR} (inside container)"
    echo ""
    if [[ "${VIO_MODE}" == "1" ]]; then
        echo "  [VIO] After boot, run from pxh>:"
        echo "    commander set_ekf_origin 51.4934 7.4120 100.0"
        echo "    commander mode auto:loiter"
        echo ""
    fi

    xdcomp exec ackermann_slam bash -c "
      git config --global --add safe.directory '*'
      # Use rootfs/ as working dir — matches SITL_WORKING_DIR used by the make target.
      cd ${PX4_BUILD_DIR}/rootfs
      rm -f lockfile

      # Mirror the exact env the CMake-generated make target sets (no gz_env.sh sourcing —
      # px4-rc.gzsim sets GZ_SIM_RESOURCE_PATH internally from PX4_GZ_MODELS/WORLDS/PLUGINS).
      export PX4_SIM_MODEL=gz_rover_ackermann
      export PX4_GZ_WORLD=${PX4_GZ_WORLD}
      export GZ_IP=127.0.0.1
      export GZ_DISTRO=harmonic
      # Wheel ESC model + rover throttle limits (applied by rcS after the
      # airframe defaults).
      ${SITL_PARAM_EXPORTS}

      $([ "${VIO_MODE}" == "1" ] && echo '
      # --vio: PX4_PARAM_* env vars are applied by init.d-posix/rcS after param import
      # and airframe defaults — this is the correct SITL override mechanism.
      export PX4_PARAM_EKF2_GPS_CTRL=0
      export PX4_PARAM_EKF2_EV_CTRL=15
      export PX4_PARAM_EKF2_HGT_REF=3
      export PX4_PARAM_EKF2_MAG_TYPE=5
      export PX4_PARAM_EKF2_EVP_NOISE=0.1
      export PX4_PARAM_EKF2_EVV_NOISE=0.1
      export PX4_PARAM_EKF2_EVA_NOISE=0.1
      export PX4_PARAM_EKF2_EV_DELAY=50.0
      export PX4_PARAM_COM_RC_IN_MODE=4
      ')

      # Run px4 in foreground with a real TTY — matches \`make px4_sitl gz_rover_ackermann\`
      # (CMake USES_TERMINAL). This gives you an interactive pxh> shell.
      #
      # Once initialized, run from the pxh> prompt:
      #   commander set_ekf_origin 51.4934 7.4120 100.0
      #   commander mode auto:loiter
      ${PX4_BUILD_DIR}/bin/px4
    "
else
    # Custom model: connect to an already-running Gazebo instance (standalone mode).
    PX4_MODEL_NAME="${PX4_MODEL_NAME:-ackermann}"
    PX4_AUTOSTART="${PX4_AUTOSTART:-51000}"
    PX4_GZ_WORLD="${PX4_GZ_WORLD:-warehouse}"
    MODE_LABEL="custom (model: ${PX4_MODEL_NAME}, standalone)"

    [[ "${VIO_MODE}" == "1" ]] && MODE_LABEL="${MODE_LABEL} [VIO]"
    echo "Starting PX4 SITL (custom model mode) inside Docker container..."
    echo "  Mode:          ${MODE_LABEL}"
    echo "  Airframe:      ${PX4_AUTOSTART}"
    echo "  World:         ${PX4_GZ_WORLD}"
    echo "  Wheel ESC:     ${ESC_LABEL}"
    echo "  PX4 build dir: ${PX4_BUILD_DIR} (inside container)"
    echo ""
    if [[ "${VIO_MODE}" == "1" ]]; then
        echo "  [VIO] After boot, run from pxh>:"
        echo "    commander set_ekf_origin 51.4934 7.4120 100.0"
        echo "    commander mode auto:loiter"
        echo ""
    fi

    xdcomp exec ackermann_slam bash -c "
      git config --global --add safe.directory '*'
      # rootfs/ is the working dir PX4 expects (matches SITL_WORKING_DIR).
      cd ${PX4_BUILD_DIR}/rootfs
      rm -f lockfile
      export PX4_SYS_AUTOSTART=${PX4_AUTOSTART}
      export PX4_GZ_STANDALONE=1
      export PX4_GZ_MODEL_NAME=${PX4_MODEL_NAME}
      export PX4_GZ_WORLD=${PX4_GZ_WORLD}
      export PX4_SIMULATOR=gz
      export GZ_DISTRO=harmonic
      # Wheel ESC model + rover throttle limits (applied by rcS after the
      # airframe defaults).
      ${SITL_PARAM_EXPORTS}

      $([ "${VIO_MODE}" == "1" ] && echo '
      # --vio: PX4_PARAM_* env vars are applied by init.d-posix/rcS after param import
      # and airframe defaults — this is the correct SITL override mechanism.
      export PX4_PARAM_EKF2_GPS_CTRL=0
      export PX4_PARAM_EKF2_EV_CTRL=15
      export PX4_PARAM_EKF2_HGT_REF=3
      export PX4_PARAM_EKF2_MAG_TYPE=5
      export PX4_PARAM_EKF2_EVP_NOISE=0.1
      export PX4_PARAM_EKF2_EVV_NOISE=0.1
      export PX4_PARAM_EKF2_EVA_NOISE=0.1
      export PX4_PARAM_EKF2_EV_DELAY=50.0
      export PX4_PARAM_COM_RC_IN_MODE=4
      ')

      # Run px4 in foreground so pxh> shell is fully interactive.
      #
      # Once initialized, run from the pxh> prompt:
      #   commander set_ekf_origin 51.4934 7.4120 100.0
      #   commander mode auto:loiter
      #
      # === Actuator Test Notes ===
      # Rover must be DISARMED before actuator_test — armed Hold mode sends
      # zero-velocity commands that override test output. From pxh>:
      #   commander disarm
      #   actuator_test set -m 1 -v 0.5 -t 3   # motor test
      #   actuator_test set -s 1 -v 0.5 -t 3   # servo test
      #
      # To drive via ROS 2 /cmd_vel, launch px4_bridge after this script:
      #   ros2 launch px4_bringup px4_bringup.launch.py mode_type:=speed_steering
      ${PX4_BUILD_DIR}/bin/px4 -s ${PX4_BUILD_DIR}/etc/init.d-posix/rcS ${PX4_BUILD_DIR}/etc
    "
fi
