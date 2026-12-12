#!/usr/bin/env bash
# Launch ROS 2 nodes inside the Docker container.
# Wraps robot_bringup and optionally px4_bridge so you don't need to
# source workspaces or type long ros2 launch commands manually.
#
# Flags:
#   --hw                   Hardware mode: real cameras instead of Gazebo (use_gazebo:=false).
#                          Starts robot_state_publisher + realsense_camera_bringup.
#   --depth-camera=NAME    Depth camera for RTAB-Map: l515 (default), d435i, or none.
#                          Selects which camera node starts (HW), which Gazebo bridge topics
#                          are exposed (sim), and which RTAB-Map topics are subscribed.
#                          Auto-set to 'none' when --vins-odom/--cuvslam-odom without --rtabmap.
#   --t265                 [HW mode] Enable T265 tracking camera + odom_tf_relay
#   --t265-odom            Use T265 as odometry source for EKF/RTAB-Map while
#                          keeping RTAB-Map VO on /vo_odom for debugging.
#                          In hardware this uses the real T265; in simulation it
#                          auto-enables the simulated T265 odom bridge.
#   --vins-odom            Use VINS-Fusion as the odometry source. In hardware
#                          mode this automatically relies on the T265 fisheye
#                          streams; in simulation it auto-enables the simulated
#                          T265 path via robot_bringup.
#   --cuvslam-odom         Use cuVSLAM as the odometry source. In hardware
#                          mode this automatically relies on the T265 fisheye
#                          streams; in simulation it auto-enables the simulated
#                          T265 path via robot_bringup.
#   --px4              Enable PX4 SITL (disables ros2_control, implies --bridge --vo-bridge)
#   --rtabmap          Launch RTAB-Map in mapping mode
#   --localization     Launch RTAB-Map in localization-only mode
#   --wipe-rtabmap-db Wipe the RTAB-Map DB before launch
#   --keep-rtabmap-db Keep the existing RTAB-Map DB when mapping
#   --nav2             Launch Nav2 navigation stack
#   --bridge[=MODE]    Launch PX4 mode node (default: manual; modes: all, trajectory,
#                          a single rover mode, or a comma-separated rover subset
#                          like manual,speed_rate)
#   --vo-bridge        Launch VO bridge: px4_vision_odom + px4_vehicle_odometry
#   --odom-topic=TOPIC Odometry topic for PX4 VO bridge and readiness gate.
#                          Auto-resolved from odom-source flags when not set explicitly:
#                            --cuvslam-odom → /cuvslam_odom
#                            --rgbd-odom    → /cuvslam_rgbd_odom
#                            --vins-odom    → /vins_odom
#                            --t265-odom    → /t265/odom_base
#                            (none, sim)    → /t265/odom_base (robot_bringup falls back
#                                             to the Gazebo T265 odometry)
#                            (none, --hw)   → /odometry/filtered, which nothing publishes
#                                             since the EKF removal: pass a source flag
#                          Explicit --odom-topic=X overrides the auto-resolve.
#   --controller=TYPE  Nav2 path controller: mppi (default) or rpp (lightweight)
#   --reversible-drive Bidirectional ESC: throttle [-1,1] and allow reverse in Nav2 (default: false)
#   --no-rviz          Disable RViz2
#   --headless         [sim] Gazebo server only with EGL software rendering and no
#                          RViz: for hosts without an X server (macOS). Visualise
#                          with ./scripts/start_foxglove_bridge.sh + Foxglove.
#   --rtabmap-viz      Launch rtabmap_viz alongside RTAB-Map for graph/loop monitoring
#   --build[=PKG]      Build workspace (or specific pkg) before launching
#   --build-only[=PKG] Build only, do not launch
#
# Flag implications:
#   --px4        → auto-enables --bridge + --vo-bridge (PX4 SITL needs both)
#   --vo-bridge  alone launches only px4_vision_odom + px4_vehicle_odometry (no mode node)
#   --bridge     alone launches only the mode node (no VO bridge)
#   --bridge     without --px4 keeps enable_px4_sitl=false (ros2_control stays active)
#
# Usage (from host):
#
#   ── Hardware mode (real cameras, L515 default) ──
#   ./scripts/start_ros2_nodes.sh --hw
#
#   ── Hardware mode + RTAB-Map mapping ──
#   ./scripts/start_ros2_nodes.sh --hw --rtabmap
#
#   ── Hardware mode + RTAB-Map localization ──
#   ./scripts/start_ros2_nodes.sh --hw --localization
#
#   ── Hardware mode + RTAB-Map + Nav2 ──
#   ./scripts/start_ros2_nodes.sh --hw --rtabmap --nav2
#
#   ── Hardware mode + D435i + T265 + RTAB-Map ──
#   ./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --t265 --rtabmap
#
#   ── Hardware mode + D435i + T265 odom (skip VO) + RTAB-Map ──
#   ./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --t265-odom --rtabmap
#
#   ── Hardware mode + D435i + VINS odom + RTAB-Map ──
#   ./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --vins-odom --rtabmap
#
#   ── Hardware mode + D435i + cuVSLAM odom + RTAB-Map ──
#   ./scripts/start_ros2_nodes.sh --hw --depth-camera=d435i --cuvslam-odom --rtabmap
#
#   ── Hardware mode + VINS odom only (T265 only, no depth camera) ──
#   ./scripts/start_ros2_nodes.sh --hw --vins-odom
#
#   ── Hardware mode + cuVSLAM odom only (T265 only, no depth camera) ──
#   ./scripts/start_ros2_nodes.sh --hw --cuvslam-odom
#
#   ── Gazebo + VINS odom + RTAB-Map ──
#   ./scripts/start_ros2_nodes.sh --vins-odom --rtabmap
#
#   ── Gazebo + T265 odom + RTAB-Map ──
#   ./scripts/start_ros2_nodes.sh --depth-camera=d435i --t265-odom --rtabmap
#
#   ── Gazebo + cuVSLAM odom + RTAB-Map ──
#   ./scripts/start_ros2_nodes.sh --cuvslam-odom --rtabmap
#
#   ── Hardware mode + VO bridge to real PX4 ──
#   ./scripts/start_ros2_nodes.sh --hw --rtabmap --vo-bridge --bridge=speed_rate
#
#   ── Gazebo only (ros2_control) ──
#   ./scripts/start_ros2_nodes.sh
#
#   ── Gazebo + RTAB-Map mapping ──
#   ./scripts/start_ros2_nodes.sh --rtabmap
#
#   ── Gazebo + RTAB-Map localization ──
#   ./scripts/start_ros2_nodes.sh --localization
#
#   ── Gazebo + RTAB-Map + Nav2 ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --nav2
#
#   ── Gazebo + RTAB-Map + VO bridge (ros2_control active, no PX4 mode node) ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --vo-bridge
#
#   ── Gazebo + RTAB-Map + VO bridge using rtabmap/odom directly (bypass EKF) ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --vo-bridge --odom-topic=/rtabmap/odom
#
#   ── Gazebo + RTAB-Map + Nav2 + VO bridge (ros2_control active) ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --nav2 --vo-bridge
#
#   ── Gazebo + RTAB-Map + Nav2 + PX4 manual mode + VO bridge (ros2_control active) ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --nav2 --bridge=manual --vo-bridge
#
#   ── Gazebo + RTAB-Map + Nav2 + all 4 PX4 rover modes + VO bridge ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --nav2 --bridge=all --vo-bridge
#
#   ── PX4 SITL (no ros2_control, auto mode + VO) ──
#   ./scripts/start_ros2_nodes.sh --px4
#
#   ── PX4 SITL + RTAB-Map + Nav2 ──
#   ./scripts/start_ros2_nodes.sh --px4 --rtabmap --nav2
#
#   ── PX4 SITL + trajectory mode ──
#   ./scripts/start_ros2_nodes.sh --px4 --bridge=trajectory
#
#   ── Unidirectional ESC (default) ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --nav2 --px4
#
#   ── Bidirectional ESC ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --nav2 --px4 --reversible-drive
#
#   ── Build all, then launch Gazebo ──
#   ./scripts/start_ros2_nodes.sh --build
#
#   ── Build one package, then launch ──
#   ./scripts/start_ros2_nodes.sh --build=description_robot
#
#   ── Build only (no launch) ──
#   ./scripts/start_ros2_nodes.sh --build-only
#   ./scripts/start_ros2_nodes.sh --build-only=pkg1,pkg2
#
#   ── Any combination + disable RViz ──
#   ./scripts/start_ros2_nodes.sh --rtabmap --nav2 --vo-bridge --no-rviz
#
# Prerequisites:
#   1. Docker container must be running (docker-compose up -d)
#   2. For --bridge / --vo-bridge / --px4: MicroXRCEAgent must already be running
#      (./scripts/start_microxrce_agent.sh); for --px4 also PX4 SITL
#   3. For --hw: RealSense cameras must be connected and accessible via USB
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/dc.sh"

CONTAINER_RUNTIME_ENV="export CUDA_HOME=/usr/local/cuda CUDA_PATH=/usr/local/cuda; export LD_LIBRARY_PATH=/usr/local/cuda/lib64:/usr/local/cuda/targets/\${ARCH:-\$(uname -m)}-linux/lib:\${LD_LIBRARY_PATH:-}; export PATH=/usr/local/cuda/bin:\$PATH"

# Defaults
HW="false"
DEPTH_CAMERA=""
DEPTH_CAMERA_EXPLICIT="false"
HW_T265="false"
HW_T265_ODOM="false"
VINS_ODOM="false"
CUVSLAM_ODOM="false"
RGBD_ODOM="false"
PX4="false"
RTABMAP="false"
LOCALIZATION="false"
DELETE_DB_ON_START=""
NAV2="false"
RVIZ="true"
HEADLESS="false"
RTABMAP_VIZ="false"
RTABMAP_VIS_ESTIMATION_TYPE="1"
RTABMAP_VIS_MAX_DEPTH="4.0"
RTABMAP_VIS_MIN_INLIERS="10"
RTABMAP_KP_DETECTOR_STRATEGY="6"
JETSON_PROFILE="false"
BRIDGE="false"
BRIDGE_MODE="manual"
VO_BRIDGE="false"
ODOM_TOPIC="/odometry/filtered"
REVERSIBLE_DRIVE="false"
NAV2_CONTROLLER="mppi"
BUILD="false"
BUILD_ONLY="false"
BUILD_PKGS=""

# Parse arguments
for arg in "$@"; do
    case "$arg" in
        --hw)              HW="true" ;;
        --depth-camera=*)  DEPTH_CAMERA="${arg#--depth-camera=}"; DEPTH_CAMERA_EXPLICIT="true" ;;
        --t265)            HW_T265="true" ;;
        --t265-odom)       HW_T265="true"; HW_T265_ODOM="true" ;;
        --vins-odom)       VINS_ODOM="true" ;;
        --cuvslam-odom)    CUVSLAM_ODOM="true" ;;
        --rgbd-odom)       RGBD_ODOM="true" ;;
        --px4)          PX4="true" ;;
        --rtabmap)      RTABMAP="true"; LOCALIZATION="false" ;;
        --localization) RTABMAP="true"; LOCALIZATION="true" ;;
        --wipe-rtabmap-db) DELETE_DB_ON_START="true" ;;
        --keep-rtabmap-db) DELETE_DB_ON_START="false" ;;
        --nav2)         NAV2="true" ;;
        --no-rviz)      RVIZ="false" ;;
        --headless)     HEADLESS="true"; RVIZ="false" ;;
        --rtabmap-viz)  RTABMAP_VIZ="true" ;;
        --rtabmap-vis-estimation-type=*) RTABMAP_VIS_ESTIMATION_TYPE="${arg#--rtabmap-vis-estimation-type=}" ;;
        --rtabmap-vis-max-depth=*)       RTABMAP_VIS_MAX_DEPTH="${arg#--rtabmap-vis-max-depth=}" ;;
        --rtabmap-vis-min-inliers=*)     RTABMAP_VIS_MIN_INLIERS="${arg#--rtabmap-vis-min-inliers=}" ;;
        --rtabmap-kp-detector-strategy=*) RTABMAP_KP_DETECTOR_STRATEGY="${arg#--rtabmap-kp-detector-strategy=}" ;;
        --jetson-profile)    JETSON_PROFILE="true" ;;
        --no-jetson-profile) JETSON_PROFILE="false" ;;
        --bridge)       BRIDGE="true" ;;
        --bridge=*)     BRIDGE="true"; BRIDGE_MODE="${arg#--bridge=}" ;;
        --vo-bridge)         VO_BRIDGE="true" ;;
        --odom-topic=*)      ODOM_TOPIC="${arg#--odom-topic=}" ;;
        --reversible-drive)  REVERSIBLE_DRIVE="true" ;;
        --controller=*)      NAV2_CONTROLLER="${arg#--controller=}" ;;
        --build)             BUILD="true" ;;
        --build=*)      BUILD="true"; BUILD_PKGS="${arg#--build=}" ;;
        --build-only)   BUILD="true"; BUILD_ONLY="true" ;;
        --build-only=*) BUILD="true"; BUILD_ONLY="true"; BUILD_PKGS="${arg#--build-only=}" ;;
        -h|--help)
            sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"
            exit 0 ;;
        *)
            echo "Unknown argument: $arg"
            echo "Usage: $0 [--hw] [--depth-camera=NAME] [--t265] [--t265-odom] [--vins-odom] [--cuvslam-odom] [--rgbd-odom] [--px4] [--rtabmap|--localization] [--wipe-rtabmap-db|--keep-rtabmap-db] [--nav2] [--controller=mppi|rpp] [--no-rviz] [--headless] [--bridge[=mode]] [--vo-bridge] [--odom-topic=TOPIC] [--build[=pkg]] [--build-only[=pkg,pkg]]"
            exit 1
            ;;
    esac
done

is_valid_rover_mode() {
    case "$1" in
        manual|speed_steering|speed_attitude|speed_rate)
            return 0 ;;
        *)
            return 1 ;;
    esac
}

is_valid_bridge_mode() {
    local mode_type="$1"
    local part
    local parts=()

    case "${mode_type}" in
        all|trajectory)
            return 0 ;;
    esac

    IFS=',' read -r -a parts <<< "${mode_type}"
    [[ ${#parts[@]} -gt 0 ]] || return 1

    for part in "${parts[@]}"; do
        part="${part// /}"
        [[ -n "${part}" ]] || return 1
        is_valid_rover_mode "${part}" || return 1
    done
}

if ! is_valid_bridge_mode "${BRIDGE_MODE}"; then
    echo "ERROR: Invalid bridge mode '${BRIDGE_MODE}'" >&2
    echo "Valid bridge modes: all, trajectory, or rover modes manual,speed_steering,speed_attitude,speed_rate" >&2
    exit 1
fi

# Default DB policy:
# - localization always keeps the existing DB
# - mapping wipes the DB unless explicitly told to keep it
if [[ "${LOCALIZATION}" == "true" ]]; then
    DELETE_DB_ON_START="false"
elif [[ -z "${DELETE_DB_ON_START}" ]]; then
    if [[ "${RTABMAP}" == "true" ]]; then
        DELETE_DB_ON_START="true"
    else
        DELETE_DB_ON_START="false"
    fi
fi

# ── Flag implications ──
# --px4 (PX4 SITL) always needs both mode node and VO bridge
if [[ "${PX4}" == "true" ]]; then
    BRIDGE="true"
    VO_BRIDGE="true"
fi

# Auto-resolve ODOM_TOPIC from odom-source flags (same priority as rtabmap_slam.launch.py).
# Priority: cuVSLAM > cuVSLAM RGBD > VINS > T265 > fallback.
# Fallback: in simulation robot_bringup uses the Gazebo T265 odometry when no
# source is selected, so the bridge reads /t265/odom_base. In hardware nothing
# publishes /odometry/filtered any more (the EKF was removed), so warn.
# Explicit --odom-topic=X overrides this entirely.
if [[ "${ODOM_TOPIC}" == "/odometry/filtered" ]]; then
    if [[ "${CUVSLAM_ODOM}" == "true" ]]; then
        ODOM_TOPIC="/cuvslam_odom"
    elif [[ "${RGBD_ODOM}" == "true" ]]; then
        ODOM_TOPIC="/cuvslam_rgbd_odom"
    elif [[ "${VINS_ODOM}" == "true" ]]; then
        ODOM_TOPIC="/vins_odom"
    elif [[ "${HW_T265_ODOM}" == "true" || "${HW}" == "false" ]]; then
        ODOM_TOPIC="/t265/odom_base"
    elif [[ "${VO_BRIDGE}" == "true" ]]; then
        echo "WARNING: no odometry source selected (--t265-odom, --vins-odom, --cuvslam-odom, --rgbd-odom)." >&2
        echo "         The VO bridge reads /odometry/filtered, which nothing publishes since the EKF was removed." >&2
    fi
fi

# Auto-resolve depth camera: default to 'none' when only T265/VINS/cuVSLAM is needed,
# otherwise fall back to 'l515'.
if [[ -z "${DEPTH_CAMERA}" ]]; then
    if [[ "${DEPTH_CAMERA_EXPLICIT}" == "false" && "${RTABMAP}" == "false" \
          && ( "${VINS_ODOM}" == "true" || "${CUVSLAM_ODOM}" == "true" || "${HW_T265}" == "true" || "${HW_T265_ODOM}" == "true" ) \
          && "${RGBD_ODOM}" == "false" ]]; then
        DEPTH_CAMERA="none"
    else
        DEPTH_CAMERA="l515"
    fi
fi

# ── Build step (if requested) ──
if [[ "${BUILD}" == "true" ]]; then
    if [[ ("${CUVSLAM_ODOM}" == "true" || "${RGBD_ODOM}" == "true") && -z "${BUILD_PKGS}" ]]; then
        echo "Building cuVSLAM and related bringup packages..."
        dcomp exec ackermann_slam bash -lc "${CONTAINER_RUNTIME_ENV} && source /opt/ros/\$ROS_DISTRO/setup.bash && if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi && bash /workspace/scripts/build_cuvslam.sh"
    else
        BUILD_CMD="${CONTAINER_RUNTIME_ENV} && source /opt/ros/\$ROS_DISTRO/setup.bash && cd /workspace && colcon build --symlink-install"
        if [[ -n "${BUILD_PKGS}" ]]; then
        # Replace commas with spaces for --packages-select
            BUILD_CMD+=" --packages-select ${BUILD_PKGS//,/ }"
            echo "Building packages: ${BUILD_PKGS}..."
        else
            BUILD_CMD+=" --packages-ignore-regex '^example_.*' --packages-ignore px4_ros2_py"
            echo "Building all workspace packages (skipping PX4 example packages and px4_ros2_py)..."
        fi
        dcomp exec ackermann_slam bash -c "${BUILD_CMD}"
    fi
    echo ""
    if [[ "${BUILD_ONLY}" == "true" ]]; then
        echo "Build complete. Skipping launch (--build-only)."
        exit 0
    fi
fi

# ── Ensure Docker container is running ────────────────────────────────
if ! dcomp ps --services --filter status=running 2>/dev/null \
        | grep -q '^ackermann_slam$'; then
    echo "Container not running — starting ackermann_slam..."
    dcomp up -d ackermann_slam
fi

echo "Launching ROS 2 nodes inside Docker container..."
if [[ "${HW}" == "true" ]]; then
    echo "  Mode:         hardware (real cameras)"
    if [[ "${DEPTH_CAMERA}" != "none" ]]; then
        echo "  Depth camera: ${DEPTH_CAMERA}"
    fi
    echo "  T265:         ${HW_T265}"
    echo "  T265 odom:    ${HW_T265_ODOM}"
else
    echo "  Mode:         simulation (Gazebo)"
    echo "  Depth camera: ${DEPTH_CAMERA}"
    if [[ "${HW_T265_ODOM}" == "false" && "${VINS_ODOM}" == "false" \
          && "${CUVSLAM_ODOM}" == "false" && "${RGBD_ODOM}" == "false" ]]; then
        echo "  T265 odom:    true (sim default: no other odometry source selected)"
    else
        echo "  T265 odom:    ${HW_T265_ODOM}"
    fi
    echo "  PX4 SITL:     ${PX4}"
    echo "  Headless:     ${HEADLESS}"
fi
echo "  VINS odom:    ${VINS_ODOM}"
echo "  cuVSLAM odom: ${CUVSLAM_ODOM}"
echo "  RGB-D odom:   ${RGBD_ODOM}"
echo "  RTAB-Map:     ${RTABMAP}"
echo "  Localization: ${LOCALIZATION}"
echo "  Wipe RTAB-Map DB: ${DELETE_DB_ON_START}"
echo "  Nav2:         ${NAV2}"
echo "  RViz:         ${RVIZ}"
if [[ "${BRIDGE}" == "true" ]]; then
    echo "  px4_bridge:   ${BRIDGE_MODE}"
fi
if [[ "${VO_BRIDGE}" == "true" ]]; then
    echo "  VO bridge:    true"
    echo "  Odom topic:   ${ODOM_TOPIC}"
fi
echo ""

# Build the launch command
LAUNCH_CMD="${CONTAINER_RUNTIME_ENV} && source /opt/ros/\$ROS_DISTRO/setup.bash && source /workspace/install/setup.bash && "
LAUNCH_CMD+="ros2 launch robot_bringup robot_bringup.launch.py"
LAUNCH_CMD+=" depth_camera:=${DEPTH_CAMERA}"
if [[ "${HW}" == "true" ]]; then
    LAUNCH_CMD+=" use_gazebo:=false"
    LAUNCH_CMD+=" use_sim_time:=false"
    LAUNCH_CMD+=" hw_enable_t265:=${HW_T265}"
else
    LAUNCH_CMD+=" enable_px4_sitl:=${PX4}"
    if [[ "${HEADLESS}" == "true" ]]; then
        # Server only (-s) and EGL/Mesa rendering for the camera and lidar
        # sensors; the world path is resolved inside the container.
        LAUNCH_CMD+=" gazebo_args:=\"-s -r --headless-rendering \$(ros2 pkg prefix description_robot)/share/description_robot/worlds/warehouse.sdf\""
    fi
fi
LAUNCH_CMD+=" use_t265_odom:=${HW_T265_ODOM}"
LAUNCH_CMD+=" use_vins_odom:=${VINS_ODOM}"
LAUNCH_CMD+=" use_cuvslam_odom:=${CUVSLAM_ODOM}"
LAUNCH_CMD+=" use_rgbd_odom:=${RGBD_ODOM}"
LAUNCH_CMD+=" rtabmap:=${RTABMAP}"
LAUNCH_CMD+=" localization:=${LOCALIZATION}"
LAUNCH_CMD+=" delete_db_on_start:=${DELETE_DB_ON_START}"
LAUNCH_CMD+=" nav2:=${NAV2}"
LAUNCH_CMD+=" nav2_controller:=${NAV2_CONTROLLER}"
LAUNCH_CMD+=" rviz:=${RVIZ}"
LAUNCH_CMD+=" rtabmap_viz:=${RTABMAP_VIZ}"
LAUNCH_CMD+=" rtabmap_vis_estimation_type:=${RTABMAP_VIS_ESTIMATION_TYPE}"
LAUNCH_CMD+=" rtabmap_vis_max_depth:=${RTABMAP_VIS_MAX_DEPTH}"
LAUNCH_CMD+=" rtabmap_vis_min_inliers:=${RTABMAP_VIS_MIN_INLIERS}"
LAUNCH_CMD+=" jetson_profile:=${JETSON_PROFILE}"
LAUNCH_CMD+=" rtabmap_kp_detector_strategy:=${RTABMAP_KP_DETECTOR_STRATEGY}"
LAUNCH_CMD+=" reversible_drive:=${REVERSIBLE_DRIVE}"

# Chain px4_bringup after robot_bringup when --bridge and/or --vo-bridge
if [[ "${BRIDGE}" == "true" || "${VO_BRIDGE}" == "true" ]]; then
    LAUNCH_CMD+=" &"
    LAUNCH_CMD+=" BRINGUP_PID=\$!;"
    LAUNCH_CMD+=" PIDS=\$BRINGUP_PID;"
    LAUNCH_CMD+=" echo 'Waiting 5s for Gazebo to start before launching px4 nodes...';"
    LAUNCH_CMD+=" sleep 5;"
    LAUNCH_CMD+=" ${CONTAINER_RUNTIME_ENV};"
    LAUNCH_CMD+=" source /opt/ros/\$ROS_DISTRO/setup.bash;"
    LAUNCH_CMD+=" source /workspace/install/setup.bash;"
    LAUNCH_CMD+=" ros2 launch px4_bringup px4_bringup.launch.py"
    LAUNCH_CMD+=" enable_mode_node:=${BRIDGE}"
    LAUNCH_CMD+=" mode_type:=${BRIDGE_MODE}"
    LAUNCH_CMD+=" enable_vo_bridge:=${VO_BRIDGE}"
    LAUNCH_CMD+=" odom_topic:=${ODOM_TOPIC}"
    LAUNCH_CMD+=" enable_vehicle_odometry:=${VO_BRIDGE}"
    LAUNCH_CMD+=" reversible_drive:=${REVERSIBLE_DRIVE} &"
    LAUNCH_CMD+=" PIDS=\"\$PIDS \$!\";"
    LAUNCH_CMD+=" trap 'kill \$PIDS 2>/dev/null; wait' EXIT INT TERM;"
    LAUNCH_CMD+=" wait"
fi

if [ -t 0 ]; then
    xdcomp exec ackermann_slam bash -c "${LAUNCH_CMD}"
else
    xdcomp exec -T ackermann_slam bash -c "${LAUNCH_CMD}"
fi
