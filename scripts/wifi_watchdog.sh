#!/usr/bin/env bash
# Keep the rover's Jetson on WiFi, and with it on the tailnet, while nobody is
# logged in. Installed as /usr/local/sbin/rover-wifi-watchdog and run as root
# by rover-wifi-watchdog.service (scripts/install_wifi_watchdog.sh; re-run it
# after changing this file, the service runs the installed copy).
#
# NetworkManager 1.22 (Ubuntu 20.04, L4T R35) gives up on a WiFi network for
# good after one failed WPA handshake: it asks a secret agent for a new
# password, the headless rover has none ("no secrets: No agents were available
# for this request"), and auto-connect stays blocked until someone activates
# the network by hand. Seen 2026-11-16 14:35: the router's 5 GHz radio dropped
# out (beacon loss on DFS channel 64) and came back refusing the first
# handshake (deauth PREV_AUTH_NOT_VALID). The rover stayed offline until it
# was power-cycled 17 h later.
#
# While the WiFi device is not connected, NetworkManager first gets GRACE_S to
# reconnect on its own. Then the watchdog brings up the best saved network in
# range itself (`nmcli connection up`), which lifts the block, and repeats it
# every RETRY_S. If the device stays down, it restarts NetworkManager (every
# NM_RESTART_S) and reloads the WiFi driver (every DRIVER_RELOAD_S). It leaves
# the device alone while the WiFi radio is switched off in NetworkManager
# (`nmcli radio wifi off`) or the device is unmanaged.
#
# "The best saved network in range" is chosen here, among the station
# profiles with autoconnect, and not by `nmcli device connect`: that picks the
# most recently used profile that is available, and the access point profile
# of the rover's own network (rover-network.service) always is. It would
# start the rover's own network, also where the operator chose never to.
#
# It also does nothing while rover-network.service has the card (design D6,
# rule 9): that service runs the rover's own network on this same device and
# switches between it and the known networks. While its state file, rewritten
# every 2 s, says active=rover or active=switching, a reconnect, a
# NetworkManager restart or a driver reload would tear the access point down
# or cut a switch in half. The time the device is down still counts, so a
# card that stays down through the service's attempts still gets the restart
# and the reload once the service lets go. A state file older than 15 s, or
# none, means nobody else manages the card (the service stopped or crashed).
#
# Settings (WIFI_WATCHDOG_*): /etc/default/rover-wifi-watchdog, optional.
set -uo pipefail

IFACE="${WIFI_WATCHDOG_IFACE:-}"
CHECK_S="${WIFI_WATCHDOG_CHECK_S:-15}"
GRACE_S="${WIFI_WATCHDOG_GRACE_S:-60}"
RETRY_S="${WIFI_WATCHDOG_RETRY_S:-60}"
NM_RESTART_S="${WIFI_WATCHDOG_NM_RESTART_S:-600}"
DRIVER_RELOAD_S="${WIFI_WATCHDOG_DRIVER_RELOAD_S:-1200}"
NETWORK_STATE="${WIFI_WATCHDOG_NETWORK_STATE:-/dev/shm/rover_units/network.state}"
NETWORK_FRESH_S=15

log() { echo "[wifi-watchdog] $*"; }
# nmcli --wait clears its progress line (ESC[2K, CR) even into a pipe, which
# makes journald store the line as a blob that `journalctl` hides: strip it.
indent() { sed -e 's/\x1b\[[0-9;]*[A-Za-z]//g' -e 's/\r//g' -e 's/^/[wifi-watchdog]   /'; }
# Seconds since boot: the Xavier has no RTC battery, so the wall clock jumps by
# hours when NTP first syncs.
uptime_s() { cut -d. -f1 /proc/uptime; }

first_wifi_device() { nmcli -t -f DEVICE,TYPE device 2>/dev/null | awk -F: '$2 == "wifi" { print $1; exit }'; }
device_state() { nmcli -t -f DEVICE,STATE device 2>/dev/null | awk -F: -v d="$1" '$1 == d { print $2; exit }'; }
active_connection() { nmcli -t -f GENERAL.CONNECTION device show "$1" 2>/dev/null | cut -d: -f2-; }
driver_module() {  # empty for a missing device or a built-in driver
    local link="/sys/class/net/$1/device/driver/module"
    [[ -e "${link}" ]] && basename "$(readlink -f "${link}")"
}
# Empty output (NetworkManager not answering) counts as on, so the escalation
# that restarts NetworkManager still runs.
radio_off() { [[ "$(nmcli radio wifi 2>/dev/null)" == disabled ]]; }
# due LAST INTERVAL: LAST (uptime) is unset (-1) or INTERVAL seconds ago.
due() { (( $1 < 0 || now - $1 >= $2 )); }
# network_holds: prints rover or switching while a fresh state file of
# rover-network.service says it has the card, else nothing. `updated` is
# wall-clock time (the service writes it so), unlike the uptime above.
network_holds() {
    local key value updated="" active="" wall
    [[ -f "${NETWORK_STATE}" && -r "${NETWORK_STATE}" ]] || return 0
    while IFS='=' read -r key value; do
        case "${key}" in
            updated) updated="${value}" ;;
            active)  active="${value}" ;;
        esac
    done < "${NETWORK_STATE}"
    [[ "${updated}" =~ ^[0-9]+$ ]] || return 0
    printf -v wall '%(%s)T' -1
    (( wall - updated <= NETWORK_FRESH_S && updated - wall <= NETWORK_FRESH_S )) || return 0
    case "${active}" in rover|switching) echo "${active}" ;; esac
}
# nmcli -t writes ':' and '\' inside a value as '\:' and '\\'.
unescape() { sed -e 's/\\\(.\)/\1/g'; }
# best_saved_network IFACE: "UUID<tab>NAME" of the saved station profile with
# autoconnect whose network is in range, the highest autoconnect priority
# first, then the one used most recently (NetworkManager's own order); empty
# when none is in range. Never an access point (or ad-hoc) profile.
best_saved_network() {
    local visible uuid prio stamp name line mode ssid best="" best_prio=0 best_stamp=0
    visible="$(nmcli -t -f SSID device wifi list ifname "$1" 2>/dev/null | unescape)"
    [[ -n "${visible}" ]] || return 0
    while IFS=$'\t' read -r uuid prio stamp name; do
        [[ -n "${uuid}" ]] || continue
        [[ "${prio}" =~ ^-?[0-9]+$ ]] || prio=0
        [[ "${stamp}" =~ ^[0-9]+$ ]] || stamp=0
        mode=""; ssid=""
        while IFS= read -r line; do
            case "${line}" in
                802-11-wireless.mode:*) mode="${line#*:}" ;;
                802-11-wireless.ssid:*) ssid="$(unescape <<< "${line#*:}")" ;;
            esac
        done < <(nmcli -t -f 802-11-wireless.mode,802-11-wireless.ssid connection show uuid "${uuid}" 2>/dev/null)
        [[ -n "${ssid}" && "${mode}" != ap && "${mode}" != adhoc ]] || continue
        grep -qxF -- "${ssid}" <<< "${visible}" || continue
        if [[ -z "${best}" ]] || (( prio > best_prio || (prio == best_prio && stamp > best_stamp) )); then
            best="${uuid}"$'\t'"${name}"; best_prio="${prio}"; best_stamp="${stamp}"
        fi
    done < <(nmcli -t -f UUID,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,TIMESTAMP,NAME connection show 2>/dev/null \
             | sed -e 's/\\\\/\x02/g' -e 's/\\:/\x01/g' \
             | awk -F: '($2 == "802-11-wireless" || $2 == "wifi") && $3 == "yes" {
                   name = $6; for (i = 7; i <= NF; i++) name = name ":" $i
                   print $1 "\t" $4 "\t" $5 "\t" name }' \
             | tr '\001\002' ':\134')
    if [[ -n "${best}" ]]; then printf '%s\n' "${best}"; fi
}

[[ -n "${IFACE}" ]] || IFACE="$(first_wifi_device)"
IFACE="${IFACE:-wlan0}"
# Remembered, so the driver can be reloaded even after the device vanished.
driver="$(driver_module "${IFACE}")"
log "watching ${IFACE} (driver ${driver:-unknown}): connect after ${GRACE_S} s down and every ${RETRY_S} s," \
    "restart NetworkManager every ${NM_RESTART_S} s, reload the driver every ${DRIVER_RELOAD_S} s"
log "doing nothing while ${NETWORK_STATE} says rover or switching (rover-network.service)"

down_since=-1      # uptime when the device was first seen down; -1 while up
last_connect=-1
last_nm_restart=-1
last_reload=-1
idle_reason=""     # why the device is left alone, logged once
network_held=false # rover-network.service has the card (rule 9), logged once

while true; do
    now="$(uptime_s)"
    held="$(network_holds)"
    if [[ -n "${held}" && "${network_held}" == false ]]; then
        log "rover-network has ${IFACE} (its own network is up, or it is switching): standing down"
        network_held=true
    elif [[ -z "${held}" && "${network_held}" == true ]]; then
        log "rover-network has let go of ${IFACE}: watching it again"
        network_held=false
    fi
    state="$(device_state "${IFACE}")"
    module="$(driver_module "${IFACE}")"
    [[ -n "${module}" ]] && driver="${module}"

    if [[ "${state}" == connected ]]; then
        if (( down_since >= 0 )); then
            log "${IFACE} connected to $(active_connection "${IFACE}") after $(( now - down_since )) s down"
        fi
        down_since=-1; last_connect=-1; last_nm_restart=-1; last_reload=-1; idle_reason=""
    elif radio_off || [[ "${state}" == unmanaged ]]; then
        reason="the WiFi radio is switched off in NetworkManager"
        radio_off || reason="${IFACE} is unmanaged"
        [[ "${reason}" == "${idle_reason}" ]] || log "${reason}: leaving it alone"
        idle_reason="${reason}"; down_since=-1
    else
        idle_reason=""
        if (( down_since < 0 )); then
            down_since="${now}"
            log "${IFACE} is ${state:-not reported (NetworkManager not answering)};" \
                "NetworkManager gets ${GRACE_S} s to reconnect"
        fi
        down=$(( now - down_since ))
        if [[ -n "${held}" ]]; then
            :   # rule 9: rover-network has the card. Nothing is done; the time still counts.
        elif (( down >= DRIVER_RELOAD_S )) && due "${last_reload}" "${DRIVER_RELOAD_S}" && [[ -n "${driver}" ]]; then
            log "down for ${down} s: reloading the WiFi driver (${driver})"
            { modprobe -r "${driver}" && sleep 2 && modprobe "${driver}"; } 2>&1 | indent
            # Give the fresh device a full retry interval before the next step.
            last_reload="${now}"; last_nm_restart="${now}"; last_connect="${now}"
        elif (( down >= NM_RESTART_S )) && due "${last_nm_restart}" "${NM_RESTART_S}"; then
            log "down for ${down} s: restarting NetworkManager"
            systemctl restart NetworkManager 2>&1 | indent
            last_nm_restart="${now}"; last_connect="${now}"
        elif (( down >= GRACE_S )) && due "${last_connect}" "${RETRY_S}"; then
            best="$(best_saved_network "${IFACE}")"
            if [[ -n "${best}" ]]; then
                log "down for ${down} s (${state:-?}): bringing up ${best#*$'\t'} (nmcli connection up uuid ${best%%$'\t'*})"
                nmcli --wait 45 connection up uuid "${best%%$'\t'*}" ifname "${IFACE}" 2>&1 | indent
            else
                log "down for ${down} s (${state:-?}): no saved network in range; NetworkManager keeps looking"
            fi
            last_connect="$(uptime_s)"
        fi
    fi
    sleep "${CHECK_S}"
done
