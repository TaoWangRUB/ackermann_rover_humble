#!/usr/bin/env bash
# ExecStartPre of a rover unit: wait in the container until the unit's inputs
# really flow (wait_ready.py), instead of launching the component and timing
# out. With no --timeout the wait has no limit, so the component starts by
# itself whenever its inputs appear.
#
#   unit_gate.sh <name> <wait_ready.py arguments...>
#   e.g. unit_gate.sh slam --odom /t265/odom_base
#
# The waiter's PID goes to /dev/shm/rover_units/<name>-gate.pid like a
# component's, so `unit_stop.sh <name>-gate` (ExecStopPost) ends a waiter that
# is still running when the unit is stopped. The file is removed as soon as the
# wait ends: a stale PID could later belong to another process.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
name="${1:?usage: unit_gate.sh <name> <wait_ready.py arguments...>}"
shift

"${SCRIPT_DIR}/unit_exec.sh" "${name}-gate" -- \
    python3 /workspace/scripts/rover_units/wait_ready.py "$@"
rc=$?
rm -f "/dev/shm/rover_units/${name}-gate.pid"
exit "${rc}"
