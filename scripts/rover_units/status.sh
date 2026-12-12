#!/usr/bin/env bash
# One line per rover unit (units mode): state and the last readiness-gate or
# error message from its journal, in startup order, then what the supervisor
# is doing (from its state file).
#
#   scripts/rover_units/status.sh
set -uo pipefail

units=(rover-container rover-base rover-t265 rover-d435i rover-xrce
       rover-mavlink rover-px4-hw-monitor rover-px4-bringup rover-monitor
       rover-slam rover-nav2 rover-recorder rover-supervisor)
# The optional lidar, listed only where it is on (enabled) or running.
if [[ "$(systemctl is-enabled rover-lidar.service 2>/dev/null)" == enabled ]] \
        || systemctl is-active --quiet rover-lidar.service 2>/dev/null; then
    units+=(rover-lidar)
fi
run_dir=/dev/shm/rover_units

printf '%-21s %-9s %-13s %s\n' UNIT ACTIVE SUB "LAST GATE / ERROR"
for unit in "${units[@]}"; do
    active="$(systemctl show -p ActiveState --value "${unit}.service" 2>/dev/null)"
    sub="$(systemctl show -p SubState --value "${unit}.service" 2>/dev/null)"
    last="$(journalctl -u "${unit}.service" -b -n 200 --no-pager -o cat 2>/dev/null \
        | grep -E '\[wait_for|\[wait_ready|\[supervisor\]|TIMEOUT|ERROR|usb_reset|Failed|killing leftover' | tail -1 | cut -c1-95)"
    printf '%-21s %-9s %-13s %s\n' "${unit}" "${active:-?}" "${sub:-?}" "${last}"
done
echo
echo "target: rover-stack.target $(systemctl show -p ActiveState --value rover-stack.target 2>/dev/null)"

# The supervisor's state file (key=value lines, rewritten every 2 s; the
# Control Center takes one older than 15 s for "no supervisor").
state_file="${run_dir}/supervisor.state"
if [[ -r "${state_file}" ]]; then
    declare -A sv=()
    while IFS='=' read -r key value; do
        [[ -n "${key}" ]] && sv["${key}"]="${value}"
    done < "${state_file}"
    updated="${sv[updated]:-0}"
    [[ "${updated}" =~ ^[0-9]+$ ]] || updated=0
    age=$(( $(date +%s) - updated ))
    stale=""
    (( age > 15 )) && stale=", STALE: the Control Center sees no supervisor"
    line="state=${sv[state]:-?} mode=${sv[mode]:-?}"
    [[ -n "${sv[acting_on]:-}" ]] && line+=" acting_on=${sv[acting_on]} action=\"${sv[action]:-}\""
    [[ -n "${sv[gave_up]:-}" ]] && line+=" gave_up=${sv[gave_up]}"
    [[ -n "${sv[waiting]:-}" ]] && line+=" waiting=${sv[waiting]}"
    [[ -n "${sv[hold]:-}" ]] && line+=" hold=${sv[hold]}"
    echo "supervisor: ${line} (updated ${age} s ago${stale})"
else
    echo "supervisor: no state file (not running, or ROVER_SUPERVISOR_MODE=off)"
fi
if [[ -e "${run_dir}/supervisor.pause" ]]; then
    echo "supervisor: PAUSED by ${run_dir}/supervisor.pause (rm it to resume)"
fi
