#!/usr/bin/env bash
# Simulation check of the course map (course_map) in the hall course, run
# from the host.
#
# Usage:
#   ./scripts/check_course_sim.sh                                  # all cases
#   ./scripts/check_course_sim.sh --cases lap,loop_closure
#   ./scripts/check_course_sim.sh --gui                            # Gazebo with its window
#   ./scripts/check_course_sim.sh --reference DIR                   # feature-off run compared
#                                                                   # with DIR/nodes.txt and
#                                                                   # DIR/rtabmap_params.yaml
#                                                                   # (a path in the container)
#
# Cases: rest, two_markers, odom_origin, lane_projection, visibility (one
# simulator session from the start place), no_marker, one_then_two (one
# session from check_blind), lap, loop_closure (one session), off_default
# (no course, default world). See src/course_map/scripts/course_sim_check.py.
# Takes about 10 minutes on the laptop alone (sessions 1.7 + 1.2 + 6.2 +
# 0.7 min; longer beside another simulator). The output directory (printed at the end) holds
# results.json, the launch logs, lap.json and the annotated camera frames
# of lane_projection and visibility (frames/).
#
# Starts the dev container in local DDS mode when it is not running (and
# stops it again afterwards). Every ROS process of the check runs on its own
# domain (77 unless --domain), discovers this machine only and has no static
# peers, and Gazebo runs headless in its own gz partition, so neither a rover
# on the network nor a simulation on domain 0 sees it. The check stops what it
# started; it does not touch other processes in the container. The RTAB-Map
# database is a throwaway file; .rtabmap/rover.db is only hashed before and
# after. Results: results.json in the output directory printed at the end.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/dc.sh"

for arg in "$@"; do
    case "${arg}" in
        -h|--help) sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
    esac
done

started=false
if ! dcomp ps 2>/dev/null | grep -q "Up"; then
    echo "Starting the dev container in local DDS mode..."
    ROS_DDS_MODE=local dcomp up -d ackermann_slam
    started=true
fi

rc=0
dcomp exec -T ackermann_slam bash -c '
    source /opt/ros/${ROS_DISTRO}/setup.bash
    source /workspace/install/setup.bash
    exec env ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= \
        python3 /workspace/install/course_map/lib/course_map/course_sim_check.py "$@"
' course_sim_check "$@" || rc=$?

if ${started}; then
    echo "Stopping the dev container again..."
    dcomp stop ackermann_slam
fi
exit ${rc}
