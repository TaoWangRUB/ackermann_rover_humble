#!/usr/bin/env bash
# The rover's own Wi-Fi network next to the network it has joined, so a phone
# or laptop can reach the rover, and the Control Center page on
# http://10.43.0.1:8080 (scripts/install_rover_control_center.sh), with no
# router. NetworkManager runs it: a virtual access point interface ap0 on the
# Wi-Fi card (wlan0 stays a station on its network), WPA2, 2.4 GHz, address
# 10.43.0.1/24, DHCP for the clients (ipv4.method shared).
# Design: openspec/changes/add-appliance-mode/design.md, D5.
#
# Wi-Fi is the only way to reach the rover, so the network is tried out first
# and only then made permanent:
#   --trial    brings it up without making anything persistent: an in-memory
#              NetworkManager profile and an interface that a reboot removes.
#              Its removal is scheduled before anything else is touched, by a
#              timer of systemd itself (systemd-run), so it happens even when
#              the SSH session that started the trial is gone. A guard removes
#              it at once if wlan0 stays disconnected for 30 s. The station
#              connection's profile is never touched.
#   --confirm  cancels the removal and makes the network permanent: the unit
#              rover-wifi-ap-iface.service (creates ap0 whenever wlan0 appears,
#              also after rover-wifi-watchdog reloads the driver) and the
#              profile rover-ap, saved with autoconnect. If a step fails, the
#              removal is scheduled again (120 s).
#
# Usage (on the rover, as the workspace user; it calls sudo itself, or with sudo):
#   ./scripts/install_rover_hotspot.sh --trial[=SECONDS] [--ssid=NAME] [--password=PW] [--channel=N]
#   ./scripts/install_rover_hotspot.sh --confirm
#   ./scripts/install_rover_hotspot.sh --status
#   ./scripts/install_rover_hotspot.sh --uninstall
#   Add --dry-run to any of them: show every file and command, change nothing.
# Options:
#   --ssid=NAME        network name, 1 to 32 bytes (default: rover)
#   --password=PW      WPA2 password, 8 to 63 characters; never printed. Without
#                      it the script asks on the terminal, which keeps it out of
#                      the shell history.
#   --channel=N        2.4 GHz channel 1 to 13, one the regulatory domain allows
#                      an access point on (default 6)
#   --trial[=SECONDS]  how long the trial lasts unless confirmed: 60 to 3600 (default 180)
#
# Known about this rover (measured 2026-11-22):
#   - Ubuntu 20.04, NetworkManager 1.22.10, dnsmasq-base installed (NetworkManager
#     runs dnsmasq for DHCP and DNS on a shared connection), no hostapd
#     (NetworkManager runs an access point through wpa_supplicant).
#   - Intel 8265 as wlan0, a station on the home network on 5 GHz channel 140
#     (DFS). Interface combinations (iw list): managed <= 1, AP/P2P <= 1,
#     P2P-device <= 1, total <= 3, #channels <= 2: one station and one access
#     point on up to two channels may run together. The trial re-checks this.
#   - 10.42.0.0/24, NetworkManager's default for shared connections, marks an
#     Ethernet tether in the dev container; this network uses 10.43.0.1/24.
#   - rover-wifi-watchdog may restart NetworkManager or reload the Wi-Fi
#     driver; a driver reload removes ap0 with wlan0.
# Assumed, found out by the trial (nothing here checks them beforehand):
#   - NetworkManager manages ap0 without extra configuration (Ubuntu manages
#     Wi-Fi devices by default). If a conf.d rule leaves it unmanaged, the
#     trial stops and says so; NetworkManager's configuration is never changed.
#   - wpa_supplicant keeps an interface created as type __ap in AP mode, and
#     the 8265 firmware runs it on 2.4 GHz while wlan0 stays on 5 GHz. The card
#     then switches between the two channels (time sharing): each link gets
#     roughly half the airtime, and the station link (Tailscale, the mirror)
#     gets slower and more jittery. An access point on wlan0's own channel would
#     avoid that, but the card allows no access point on 5 GHz DFS channels.
#   - iw accepts `addr` when adding an interface (iw 4.x and later).
#   - A profile added with `nmcli connection add save no` lives in memory only
#     and becomes a saved one with `nmcli connection modify` (no --temporary).
#   - No firewall on the rover blocks the page port on ap0 (ufw inactive).
#   - wlan0 keeps its name after a driver reload.
# What ipv4.method shared does by itself: NetworkManager starts dnsmasq on
# 10.43.0.1 (DHCP, DNS), adds iptables rules for it, turns on IPv4 forwarding
# and NATs 10.43.0.0/24, so a phone on the rover's network can also reach the
# internet through the rover's station link (which costs that link airtime).
#
# Test seam: ROVER_HOTSPOT_ROOT=DIR writes every file below DIR and runs no
# command that changes something; ROVER_HOTSPOT_FAKE_DIR=DIR reads the state
# of the machine (nmcli, iw, sysfs) from files in DIR (see scripts/tests/rover_cc).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT_TEMPLATE="${SCRIPT_DIR}/systemd/rover-wifi-ap-iface.service.in"
UNIT_NAME="rover-wifi-ap-iface.service"
UNIT_PATH="/etc/systemd/system/${UNIT_NAME}"
PHY_IFACE="wlan0"                       # the station interface (rover-wifi-watchdog watches it)
AP_IFACE="ap0"
CON_NAME="rover-ap"
AP_CIDR="10.43.0.1/24"
AP_ADDRESS="${AP_CIDR%/*}"
STATE_PATH="/etc/default/rover-hotspot"
RUN_DIR="/run/rover-hotspot"            # tmpfs: a reboot removes the trial's files too
ROLLBACK="rover-hotspot-rollback"       # transient timer + service (systemd-run)
GUARD="rover-hotspot-guard"             # transient service (systemd-run)
GUARD_GRACE_S=30
REARM_S=120
WATCHDOG_DEFAULTS="/etc/default/rover-wifi-watchdog"
WATCHDOG_MARK="# Added by scripts/install_rover_hotspot.sh: ap0 can be listed before wlan0, watch the station."

ACTION=""
TRIAL_S=180
SSID="rover"
PASSWORD=""
PASSWORD_GIVEN=false
CHANNEL=6
DRY_RUN=false
for arg in "$@"; do
    case "${arg}" in
        --trial)      ACTION="trial" ;;
        --trial=*)    ACTION="trial"; TRIAL_S="${arg#--trial=}" ;;
        --confirm)    ACTION="confirm" ;;
        --status)     ACTION="status" ;;
        --uninstall)  ACTION="uninstall" ;;
        --dry-run)    DRY_RUN=true ;;
        --ssid=*)     SSID="${arg#--ssid=}" ;;
        --password=*) PASSWORD="${arg#--password=}"; PASSWORD_GIVEN=true ;;
        --channel=*)  CHANNEL="${arg#--channel=}" ;;
        -h|--help)    sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        --password)   echo "ERROR: use --password=PW (or leave it out to be asked)" >&2; exit 1 ;;
        *)            echo "ERROR: unknown argument (see --help)" >&2; exit 1 ;;
    esac
done
[[ -n "${ACTION}" ]] || { echo "ERROR: give one of --trial, --confirm, --status, --uninstall (see --help)" >&2; exit 1; }

ROOT="${ROVER_HOTSPOT_ROOT:-}"
ROOT="${ROOT%/}"
FAKE="${ROVER_HOTSPOT_FAKE_DIR:-}"
IW="$(command -v iw || echo /sbin/iw)"
NMCLI="$(command -v nmcli || echo /usr/bin/nmcli)"

die()  { echo "ERROR: $*" >&2; exit 1; }
warn() { echo "WARNING: $*" >&2; }
step() { echo; echo "== $*"; }
as_root() { if [[ "${EUID}" -eq 0 ]]; then "$@"; else sudo "$@"; fi; }
# live: commands may act on this machine (not in the test seam).
live() { [[ -z "${ROOT}" && -z "${FAKE}" ]]; }

# The password never appears in what this script prints.
mask() {
    local text="$1"
    if (( ${#PASSWORD} >= 8 )); then text="${text//"${PASSWORD}"/********}"; fi
    printf '%s' "${text}"
}
quote_arg() {
    if [[ "$1" =~ ^[A-Za-z0-9_./:=@%+,-]+$ ]]; then printf '%s' "$1"
    elif [[ "$1" != *"'"* ]]; then printf "'%s'" "$1"
    else printf '%q' "$1"; fi
}
shown() {
    local arg line=""
    for arg in "$@"; do line+="$(quote_arg "${arg}") "; done
    [[ "${EUID}" -ne 0 ]] && line="sudo ${line}"
    mask "${line% }"
}
# act CMD...: a command that changes something, run as root. Printed first;
# --dry-run only prints it, the test seam skips it.
act() {
    if [[ "${DRY_RUN}" == true ]]; then echo "  would run: $(shown "$@")"; return 0; fi
    if ! live; then echo "  skipped (test seam): $(shown "$@")"; return 0; fi
    echo "  + $(shown "$@")"
    as_root "$@"
}
act_ok() { act "$@" || true; }   # the same, where "already gone" is fine

# put_file PATH MODE < CONTENT (root-owned; --dry-run prints it).
put_file() {
    local path="$1" mode="$2" target="${ROOT}$1" tmp
    tmp="$(mktemp)"
    cat > "${tmp}"
    if [[ "${DRY_RUN}" == true ]]; then
        echo "  would write ${path} (mode ${mode}):"
        mask "$(sed 's/^/    | /' "${tmp}")"; echo
        rm -f "${tmp}"
        return 0
    fi
    echo "  writing ${path}"
    if [[ -n "${ROOT}" ]]; then
        mkdir -p "$(dirname "${target}")"
        install -m "${mode}" "${tmp}" "${target}"
    else
        as_root install -D -m "${mode}" -o root -g root "${tmp}" "${target}"
    fi
    rm -f "${tmp}"
}
remove_path() {  # remove_path PATH (file or directory)
    [[ -e "${ROOT}$1" ]] || return 0
    if [[ "${DRY_RUN}" == true ]]; then echo "  would remove $1"; return 0; fi
    echo "  removing $1"
    if [[ -n "${ROOT}" ]]; then rm -rf "${ROOT}$1"; else as_root rm -rf "$1"; fi
}

# ── The state of the machine (read only) ─────────────────────────────
# probe NAME CMD...: the output of CMD; with ROVER_HOTSPOT_FAKE_DIR the file NAME there.
probe() {
    local name="$1"
    shift
    if [[ -n "${FAKE}" ]]; then cat "${FAKE}/${name}" 2>/dev/null || true; return 0; fi
    "$@" 2>/dev/null || true
}
nm_version()  { probe nm_version "${NMCLI}" --version | grep -o '[0-9][0-9.]*[0-9]' | head -n 1 || true; }
nm_running()  { [[ "$(probe nm_running "${NMCLI}" -t -f RUNNING general)" == running ]]; }
devices()     { probe devices "${NMCLI}" -t -f DEVICE,TYPE,STATE,CONNECTION device; }
# dev_field IFACE 3|4: state, or connection (the rest of the line; nmcli -t writes ':' in names as '\:').
dev_field() {
    devices | awk -F: -v d="$1" -v f="$2" '$1 == d {
        if (f < 4) { print $f; exit }
        rest = $0; for (i = 1; i < 4; i++) sub(/^([^:\\]|\\.)*:/, "", rest)
        gsub(/\\:/, ":", rest); print rest; exit }' || true
}
iface_exists() {
    if [[ -n "${FAKE}" ]]; then [[ -e "${FAKE}/iface_$1" ]]; else [[ -e "/sys/class/net/$1" ]]; fi
}
phy_of() {
    if [[ -n "${FAKE}" ]]; then cat "${FAKE}/phy" 2>/dev/null || true; return 0; fi
    local link="/sys/class/net/$1/phy80211"
    [[ -e "${link}" ]] && basename "$(readlink -f "${link}")"
    return 0
}
phy_info()    { probe phy_info "${IW}" phy "$1" info; }
iface_info()  { probe "iw_$1" "${IW}" dev "$1" info; }
perm_mac()    { probe perm_mac cat "/sys/class/ieee80211/$1/macaddress"; }
iface_mac()   { probe "mac_$1" cat "/sys/class/net/$1/address"; }
nm_ap_capable() { probe nm_ap "${NMCLI}" -g WIFI-PROPERTIES.AP device show "$1"; }
ipv4_addrs()  { probe ipv4_addrs ip -4 -o addr show; }
connections() { probe connections "${NMCLI}" -t -f NAME,UUID,TYPE,DEVICE connection show; }
conn_mode()   { probe "mode_$1" "${NMCLI}" -g 802-11-wireless.mode connection show uuid "$1"; }
conn_file()   { probe conn_files "${NMCLI}" -t -f UUID,FILENAME connection show | awk -F: -v u="$1" '$1 == u { sub(/^[^:]*:/, ""); print; exit }' || true; }
active_on()   { probe active "${NMCLI}" -t -f UUID,DEVICE connection show --active | awk -F: -v d="$1" '$2 == d { print $1; exit }' || true; }
unit_state()  { probe "unit_$1" systemctl is-active "$1"; }
channel_of()  { iface_info "$1" | sed -n 's/^[[:space:]]*channel \([0-9]*\) (\([0-9]*\) MHz).*/\1 \2/p' | head -n 1 || true; }

# ── Checks ───────────────────────────────────────────────────────────
check_trial_s() {
    if ! [[ "${TRIAL_S}" =~ ^[0-9]+$ ]] || (( TRIAL_S < 60 || TRIAL_S > 3600 )); then
        die "--trial: 60 to 3600 seconds, got '${TRIAL_S}'"
    fi
}
check_ssid() {
    local LC_ALL=C
    (( ${#SSID} >= 1 && ${#SSID} <= 32 )) || die "--ssid: 1 to 32 bytes"
    [[ "${SSID}" =~ ^[[:print:]]+$ ]] || die "--ssid: printable characters only"
}
check_channel() {
    [[ "${CHANNEL}" =~ ^([1-9]|1[0-3])$ ]] || die "--channel: a 2.4 GHz channel, 1 to 13"
}
check_password() {
    local again LC_ALL=C re='^[ -~]{8,63}$' hex='^[0-9A-Fa-f]{64}$'
    if [[ "${PASSWORD_GIVEN}" == false ]]; then
        if [[ "${DRY_RUN}" == true ]]; then
            PASSWORD="dry-run-password"; echo "(dry run without --password: a placeholder stands in for it)"; return 0
        fi
        [[ -t 0 ]] || die "--password=PW is required when not run on a terminal"
        read -r -s -p "Password for the network ${SSID} (8 to 63 characters): " PASSWORD; echo
        read -r -s -p "The same again: " again; echo
        [[ "${PASSWORD}" == "${again}" ]] || die "the two entries differ"
    fi
    [[ "${PASSWORD}" =~ ${re} || "${PASSWORD}" =~ ${hex} ]] \
        || die "the password must have 8 to 63 printable ASCII characters (WPA2); the one given does not (it is not shown)"
}

# Can this card run a station and an access point at the same time, on two
# channels? From "valid interface combinations" of `iw phy PHY info`, e.g.
#   * #{ managed } <= 1, #{ AP, P2P-client, P2P-GO } <= 1, #{ P2P-device } <= 1,
#     total <= 3, #channels <= 2
combination_ok() {
    local text combos combo rest members limit managed_group ap_group managed_limit ap_limit total channels n
    local re='#\{ *([^}]*)\} *<= *([0-9]+)(.*)'
    text="$(awk '/valid interface combinations:/ { on = 1; next } on && /^\t\t/ { printf "%s ", $0; next } on { exit }' <<< "$1")"
    IFS='*' read -r -a combos <<< "${text}"
    for combo in "${combos[@]}"; do
        managed_group=""; ap_group=""; n=0; rest="${combo}"
        while [[ "${rest}" =~ ${re} ]]; do
            members="${BASH_REMATCH[1]}"; limit="${BASH_REMATCH[2]}"; rest="${BASH_REMATCH[3]}"; n=$(( n + 1 ))
            if [[ ",${members// /}," == *",managed,"* ]]; then managed_group="${n}"; managed_limit="${limit}"; fi
            if [[ ",${members// /}," == *",AP,"* ]]; then ap_group="${n}"; ap_limit="${limit}"; fi
        done
        [[ -n "${managed_group}" && -n "${ap_group}" ]] || continue
        total="$(grep -o 'total <= [0-9]*' <<< "${combo}" | grep -o '[0-9]*$' || echo 0)"
        channels="$(grep -o '#channels <= [0-9]*' <<< "${combo}" | grep -o '[0-9]*$' || echo 1)"
        if [[ "${managed_group}" == "${ap_group}" ]]; then (( managed_limit >= 2 )) || continue
        else (( managed_limit >= 1 && ap_limit >= 1 )) || continue; fi
        (( total >= 2 && channels >= 2 )) && return 0
    done
    return 1
}

# The 2.4 GHz frequency line of CHANNEL, e.g. "* 2437 MHz [6] (22.0 dBm)".
channel_line() { grep -E "\* 24[0-9]{2}(\.[0-9]+)? MHz \[$2\]" <<< "$1" | head -n 1 || true; }
allowed_channels() {
    grep -E '\* 24[0-9]{2}(\.[0-9]+)? MHz \[[0-9]+\]' <<< "$1" | grep -viE 'disabled|no IR|passive|no IBSS' \
        | grep -oE '\[[0-9]+\]' | tr -d '[]' | tr '\n' ' ' || true
}

derive_ap_mac() {  # a locally administered MAC from the card's own, never wlan0's
    local base current first last mac
    base="$(perm_mac "$1" | tr 'A-F' 'a-f')"
    current="$(iface_mac "${PHY_IFACE}" | tr 'A-F' 'a-f')"
    [[ "${base}" =~ ^[0-9a-f]{2}(:[0-9a-f]{2}){5}$ ]] || base="${current}"
    [[ "${base}" =~ ^[0-9a-f]{2}(:[0-9a-f]{2}){5}$ ]] || die "cannot read the MAC address of ${PHY_IFACE}"
    first=$(( (16#${base:0:2} | 0x02) & 0xfe ))
    mac="$(printf '%02x' "${first}")${base:2}"
    if [[ "${mac}" == "${current}" ]]; then
        last=$(( 16#${base:15:2} ^ 0x01 ))
        mac="${mac:0:15}$(printf '%02x' "${last}")"
    fi
    echo "${mac}"
}

# ── Files ────────────────────────────────────────────────────────────
gen_rollback() {
    cat <<EOF
#!/bin/sh
# Removes the trial of the rover's own Wi-Fi network. Written by
# scripts/install_rover_hotspot.sh --trial; run as root by the transient unit
# ${ROLLBACK}.service: by its timer at the end of the trial, started early by
# ${GUARD}.service when ${PHY_IFACE} stays disconnected, or by the script when a
# step fails. Removes only what the trial added: the in-memory profile
# ${UUID}, the interface ${AP_IFACE} and, if a --confirm failed half-way, the
# unit ${UNIT_NAME}. Never ${PHY_IFACE} or its connection.
PATH=/usr/sbin:/usr/bin:/sbin:/bin
echo "[rover-hotspot] removing the trial of the rover's own Wi-Fi network (\${1:-requested})"
systemctl stop --no-block ${ROLLBACK}.timer 2>/dev/null
timeout 30 ${NMCLI} connection delete uuid ${UUID} 2>&1 || echo "[rover-hotspot] profile ${UUID}: already gone"
if [ -f ${UNIT_PATH} ]; then
    systemctl disable ${UNIT_NAME} 2>&1
    rm -f ${UNIT_PATH}
    systemctl daemon-reload
fi
if [ -e /sys/class/net/${AP_IFACE} ]; then ${IW} dev ${AP_IFACE} del && echo "[rover-hotspot] ${AP_IFACE} removed"; fi
rm -rf ${RUN_DIR}
echo "[rover-hotspot] done; ${PHY_IFACE}: \$(timeout 10 ${NMCLI} -t -f DEVICE,STATE,CONNECTION device 2>/dev/null | grep '^${PHY_IFACE}:')"
# Last: the guard may be the one running this script.
systemctl stop --no-block ${GUARD}.service 2>/dev/null
exit 0
EOF
}

gen_guard() {
    cat <<EOF
#!/bin/sh
# Guards the station link during the trial of the rover's own Wi-Fi network.
# Written by scripts/install_rover_hotspot.sh --trial; run as root by the
# transient unit ${GUARD}.service. If ${PHY_IFACE} was connected when the trial
# started and then stays disconnected for ${GUARD_GRACE_S} s, it removes the
# trial at once (${ROLLBACK}.service) instead of at the end: the rover must
# not stay unreachable because of it.
PATH=/usr/sbin:/usr/bin:/sbin:/bin
state() { timeout 10 ${NMCLI} -t -f DEVICE,STATE device 2>/dev/null | awk -F: '\$1 == "${PHY_IFACE}" { print \$2; exit }'; }
uptime_s() { cut -d. -f1 /proc/uptime; }
if [ "\$(state)" != connected ]; then
    echo "[rover-hotspot] ${PHY_IFACE} is not connected at the start of the trial: nothing to guard"
    exit 0
fi
echo "[rover-hotspot] guarding ${PHY_IFACE}: the trial is removed if it stays disconnected for ${GUARD_GRACE_S} s"
down_since=""
while :; do
    s="\$(state)"
    if [ "\$s" = connected ]; then
        [ -n "\$down_since" ] && echo "[rover-hotspot] ${PHY_IFACE} connected again"
        down_since=""
    else
        now="\$(uptime_s)"
        if [ -z "\$down_since" ]; then down_since="\$now"; echo "[rover-hotspot] ${PHY_IFACE} is \${s:-not reported}"; fi
        if [ \$((now - down_since)) -ge ${GUARD_GRACE_S} ]; then
            echo "[rover-hotspot] ${PHY_IFACE} disconnected for ${GUARD_GRACE_S} s during the trial: removing the trial now"
            systemctl start --no-block ${ROLLBACK}.service || /bin/sh ${RUN_DIR}/rollback.sh "guard"
            exit 0
        fi
    fi
    sleep 5
done
EOF
}

gen_trial_env() {
    cat <<EOF
# Written by scripts/install_rover_hotspot.sh --trial (no password in here).
UUID=${UUID}
MAC=${MAC}
SSID=${SSID}
CHANNEL=${CHANNEL}
EOF
}

gen_state() {
    cat <<EOF
# Written by scripts/install_rover_hotspot.sh --confirm: the rover's own Wi-Fi
# network. The password is only in the NetworkManager profile (root only).
ROVER_AP_UUID=${UUID}
ROVER_AP_IFACE=${AP_IFACE}
ROVER_AP_MAC=${MAC}
ROVER_AP_ADDRESS=${AP_CIDR}
EOF
}

render_unit() {
    sed -e "s|@AP_IFACE@|${AP_IFACE}|g" -e "s|@PHY_IFACE@|${PHY_IFACE}|g" \
        -e "s|@AP_MAC@|${MAC}|g" -e "s|@IW@|${IW}|g" "${UNIT_TEMPLATE}"
}

value_of() { sed -n "s/^$1=//p" "$2" 2>/dev/null | tail -n 1; }   # value_of KEY FILE (never sourced)

# ── Scheduling the removal ───────────────────────────────────────────
schedule_removal() {  # schedule_removal SECONDS
    act_ok systemctl reset-failed "${ROLLBACK}.timer" "${ROLLBACK}.service" "${GUARD}.service"
    act systemd-run --collect --unit="${ROLLBACK}" \
        --description="Rover: remove the trial Wi-Fi network of the rover" \
        --on-active="$1s" --timer-property=AccuracySec=1s \
        /bin/sh "${RUN_DIR}/rollback.sh" "end of the trial"
    act systemd-run --collect --unit="${GUARD}" \
        --description="Rover: guard the station link during the Wi-Fi trial" \
        --property=RuntimeMaxSec="$(( $1 + 60 ))" \
        /bin/sh "${RUN_DIR}/guard.sh"
}

remove_trial_now() {  # remove_trial_now REASON: run the removal at once and wait for it
    echo "ERROR: $1" >&2
    if live && [[ "${DRY_RUN}" == false ]]; then
        echo "Removing the trial now (${ROLLBACK}.service)..."
        as_root systemctl start "${ROLLBACK}.service" || as_root /bin/sh "${RUN_DIR}/rollback.sh" "failed step" || true
        echo "${PHY_IFACE}: $(dev_field "${PHY_IFACE}" 3) ($(dev_field "${PHY_IFACE}" 4)). Log: journalctl -u ${ROLLBACK} -u ${GUARD} -u NetworkManager --since -5min"
    fi
    exit 1
}

# ── Actions ──────────────────────────────────────────────────────────
do_trial() {
    local phy info line station station_conn chan ver
    check_trial_s; check_ssid; check_channel; check_password

    if live; then
        command -v nmcli >/dev/null || die "nmcli not found: NetworkManager runs the network"
        command -v iw >/dev/null || die "iw not found (apt install iw)"
        command -v systemd-run >/dev/null || die "systemd-run not found"
    fi
    nm_running || die "NetworkManager is not running"
    ver="$(nm_version)"
    iface_exists "${PHY_IFACE}" || die "there is no ${PHY_IFACE} on this machine"
    phy="$(phy_of "${PHY_IFACE}")"
    [[ -n "${phy}" ]] || die "${PHY_IFACE} is not a Wi-Fi interface (no phy80211)"
    info="$(phy_info "${phy}")"
    grep -qE '^[[:space:]]+\* AP$' <<< "${info}" || die "the card (${phy}) does not support access point mode"
    combination_ok "${info}" \
        || die "the card (${phy}) cannot run a station and an access point on two channels at once (iw phy ${phy} info: valid interface combinations)"
    line="$(channel_line "${info}" "${CHANNEL}")"
    [[ -n "${line}" ]] || die "the card lists no 2.4 GHz channel ${CHANNEL}; allowed: $(allowed_channels "${info}")"
    if grep -qiE 'disabled|no IR|passive|no IBSS' <<< "${line}"; then
        die "channel ${CHANNEL} does not allow an access point here (${line//[$'\t']/}); allowed: $(allowed_channels "${info}")"
    fi
    [[ "$(nm_ap_capable "${PHY_IFACE}")" == yes ]] \
        || die "NetworkManager reports that ${PHY_IFACE} cannot be an access point (nmcli -f WIFI-PROPERTIES device show ${PHY_IFACE})"
    iface_exists "${AP_IFACE}" && die "${AP_IFACE} exists already: is a trial running? (--status; --uninstall removes it)"
    [[ -e "${ROOT}${UNIT_PATH}" ]] && die "the network is installed permanently already; --uninstall first to try other settings"
    [[ "$(unit_state "${ROLLBACK}.timer")" == active ]] && die "a trial is running already (--status, --confirm or --uninstall)"
    connections | awk -F: -v n="${CON_NAME}" '$1 == n { found = 1 } END { exit !found }' \
        && die "a NetworkManager profile named ${CON_NAME} exists already (nmcli connection show ${CON_NAME}); remove it or --uninstall"
    ipv4_addrs | grep -q ' inet 10\.43\.0\.' && die "10.43.0.0/24 is in use on this machine already (ip -4 addr)"

    station="$(dev_field "${PHY_IFACE}" 3)"
    station_conn="$(dev_field "${PHY_IFACE}" 4)"
    chan="$(channel_of "${PHY_IFACE}")"
    MAC="$(derive_ap_mac "${phy}")"
    UUID="$(cat /proc/sys/kernel/random/uuid)"

    echo "The rover's own Wi-Fi network, trial$([[ "${DRY_RUN}" == true ]] && echo " (dry run: nothing is changed)"):"
    echo "  network:   \"${SSID}\", WPA2, 2.4 GHz channel ${CHANNEL}, ${AP_CIDR} (DHCP for clients)"
    echo "  interface: ${AP_IFACE} on ${phy}, MAC ${MAC}; profile ${CON_NAME} (${UUID}), in memory only"
    echo "  station:   ${PHY_IFACE} ${station:-?}${station_conn:+ to \"${station_conn}\"}${chan:+, channel ${chan% *} (${chan#* } MHz)}; not touched"
    echo "  removal:   after ${TRIAL_S} s, or ${GUARD_GRACE_S} s after ${PHY_IFACE} loses its connection, or at reboot"
    echo "  NetworkManager ${ver:-?}"
    if [[ -n "${chan}" ]] && (( ${chan#* } >= 5000 )); then
        echo "  note: ${PHY_IFACE} is on 5 GHz, the access point on 2.4 GHz: the card time-shares two channels."
    elif [[ -n "${chan}" && "${chan% *}" != "${CHANNEL}" ]]; then
        echo "  note: ${PHY_IFACE} is on 2.4 GHz channel ${chan% *}; --channel=${chan% *} would spare the card switching channels."
    fi
    [[ "${station}" == connected ]] || warn "${PHY_IFACE} is not connected, so the guard has nothing to protect; the timer still removes the trial."

    step "1. Removal scheduled first (fires even if this session ends)"
    gen_rollback | put_file "${RUN_DIR}/rollback.sh" 700
    gen_guard | put_file "${RUN_DIR}/guard.sh" 700
    gen_trial_env | put_file "${RUN_DIR}/trial.env" 600
    schedule_removal "${TRIAL_S}"

    step "2. Access point interface"
    act "${IW}" dev "${PHY_IFACE}" interface add "${AP_IFACE}" type __ap addr "${MAC}" \
        || remove_trial_now "could not create ${AP_IFACE} (see the message above)"
    if live && [[ "${DRY_RUN}" == false ]]; then
        local state=""
        for _ in {1..30}; do
            state="$(dev_field "${AP_IFACE}" 3)"
            [[ -n "${state}" && "${state}" != unmanaged && "${state}" != unavailable ]] && break
            sleep 0.5
        done
        case "${state}" in
            ""|unmanaged) remove_trial_now "NetworkManager does not manage ${AP_IFACE} (state '${state}'): a rule in /etc/NetworkManager/conf.d or a udev rule leaves it unmanaged. Nothing was changed there." ;;
            unavailable)  remove_trial_now "NetworkManager lists ${AP_IFACE} as unavailable: wpa_supplicant could not take it over (journalctl -u NetworkManager -u wpa_supplicant --since -2min)" ;;
        esac
        echo "  NetworkManager manages ${AP_IFACE} (${state})"
    else
        echo "  (then waits up to 15 s for NetworkManager to take ${AP_IFACE} over)"
    fi

    step "3. Network on ${AP_IFACE} (profile in memory only: save no, autoconnect no)"
    act "${NMCLI}" connection add save no type wifi ifname "${AP_IFACE}" con-name "${CON_NAME}" \
        connection.uuid "${UUID}" connection.autoconnect no \
        802-11-wireless.ssid "${SSID}" 802-11-wireless.mode ap 802-11-wireless.band bg \
        802-11-wireless.channel "${CHANNEL}" 802-11-wireless.cloned-mac-address "${MAC}" \
        802-11-wireless-security.key-mgmt wpa-psk 802-11-wireless-security.proto rsn \
        802-11-wireless-security.pairwise ccmp 802-11-wireless-security.group ccmp \
        802-11-wireless-security.pmf disable 802-11-wireless-security.psk "${PASSWORD}" \
        ipv4.method shared ipv4.addresses "${AP_CIDR}" ipv6.method ignore \
        || remove_trial_now "NetworkManager refused the profile (see the message above)"
    act "${NMCLI}" --wait 45 connection up uuid "${UUID}" ifname "${AP_IFACE}" \
        || remove_trial_now "the network did not start on ${AP_IFACE} (journalctl -u NetworkManager --since -2min)"

    if live && [[ "${DRY_RUN}" == false ]]; then
        step "4. Checks"
        iface_info "${AP_IFACE}" | grep -E 'type|channel|addr' | sed 's/^[[:space:]]*/  /' || true
        ip -4 -o addr show dev "${AP_IFACE}" 2>/dev/null | awk '{ print "  address " $4 }' || true
        if [[ "${station}" == connected ]]; then
            echo "  watching ${PHY_IFACE} for 10 s..."
            sleep 10
            [[ "$(dev_field "${PHY_IFACE}" 3)" == connected ]] \
                || remove_trial_now "${PHY_IFACE} lost its connection after the access point started"
            echo "  ${PHY_IFACE} is still connected (to \"$(dev_field "${PHY_IFACE}" 4)\")"
        fi
    fi

    cat <<EOF

The trial network "${SSID}" is up$([[ "${DRY_RUN}" == true ]] && echo " (in a real run)"). It is removed at $(date -d "+${TRIAL_S} sec" +%H:%M:%S) (in ${TRIAL_S} s)
unless you confirm it, and at once if ${PHY_IFACE} stays disconnected for ${GUARD_GRACE_S} s.
Try it now:
  1. On a phone or laptop join "${SSID}" with the password.
  2. Open http://${AP_ADDRESS}:8080 (when the Control Center runs on the rover), or ssh ${SUDO_USER:-$(id -un)}@${AP_ADDRESS}.
  3. Check that this SSH session over the rover's other network still answers.
Then, from any session:
  keep it:     $0 --confirm
  remove now:  $0 --uninstall
  state:       $0 --status
EOF
}

CONFIRMING=false
rearm_after_failed_confirm() {
    [[ "${CONFIRMING}" == true ]] || return 0
    CONFIRMING=false
    echo >&2
    echo "ERROR: --confirm did not finish. The removal of the trial is scheduled again (${REARM_S} s);" >&2
    echo "run --confirm again before then, or --uninstall." >&2
    schedule_removal "${REARM_S}" || echo "ERROR: could not schedule the removal; run --uninstall" >&2
}

do_confirm() {
    local env="${ROOT}${RUN_DIR}/trial.env" file
    [[ -f "${env}" ]] || die "no trial is running (${RUN_DIR}/trial.env is missing; the trial may have been removed already). Start one with --trial."
    UUID="$(value_of UUID "${env}")"; MAC="$(value_of MAC "${env}")"; SSID="$(value_of SSID "${env}")"
    [[ -n "${UUID}" && -n "${MAC}" ]] || die "${RUN_DIR}/trial.env is incomplete; --uninstall and try again"
    if live; then
        [[ "$(active_on "${AP_IFACE}")" == "${UUID}" ]] \
            || die "the trial network is not active on ${AP_IFACE} (removed already?); --status, then --trial again"
    fi
    echo "Making the network \"${SSID}\" permanent$([[ "${DRY_RUN}" == true ]] && echo " (dry run: nothing is changed)")."

    step "1. Cancelling the scheduled removal"
    # Separately: the guard may have ended already (nothing to guard), the timer must not have.
    act_ok systemctl stop "${GUARD}.service"
    act systemctl stop "${ROLLBACK}.timer" || die "could not cancel the removal (has it run already? --status)"
    if live && [[ "${DRY_RUN}" == false && "$(unit_state "${ROLLBACK}.service")" == active* ]]; then
        die "the removal is running right now; start again with --trial"
    fi
    # From here on a failure schedules the removal again (EXIT trap).
    CONFIRMING=true
    trap rearm_after_failed_confirm EXIT

    step "2. Interface unit ${UNIT_NAME} (creates ${AP_IFACE} whenever ${PHY_IFACE} appears)"
    render_unit | put_file "${UNIT_PATH}" 644
    act systemctl daemon-reload
    act systemctl enable "${UNIT_NAME}"
    act systemctl start "${UNIT_NAME}"

    step "3. Profile ${CON_NAME} saved, autoconnect"
    # Without --temporary nmcli saves the in-memory profile to disk.
    act "${NMCLI}" connection modify uuid "${UUID}" connection.autoconnect yes \
        connection.autoconnect-priority 100 connection.autoconnect-retries 0
    if live && [[ "${DRY_RUN}" == false ]]; then
        file="$(conn_file "${UUID}")"
        case "${file}" in
            /etc/*) echo "  saved: ${file}" ;;
            "")     warn "could not read where NetworkManager keeps the profile; check: sudo ls /etc/NetworkManager/system-connections" ;;
            *)      die "the profile is still not saved to disk (${file})" ;;
        esac
    fi

    step "4. rover-wifi-watchdog watches ${PHY_IFACE}"
    pin_watchdog

    step "5. State"
    gen_state | put_file "${STATE_PATH}" 644
    remove_path "${RUN_DIR}"
    CONFIRMING=false
    trap - EXIT
    cat <<EOF

The network "${SSID}" is permanent: it comes up at boot and after a Wi-Fi driver reload.
  state:  $0 --status
  remove: $0 --uninstall
EOF
}

# With ap0 next to wlan0 NetworkManager lists two Wi-Fi devices, and ap0 can
# come first; rover-wifi-watchdog picks the first one when WIFI_WATCHDOG_IFACE
# is not set, and would then watch the access point instead of the station.
pin_watchdog() {
    local file="${ROOT}${WATCHDOG_DEFAULTS}" current
    if [[ ! -f "${file}" ]]; then
        if ! live || ! systemctl cat rover-wifi-watchdog.service >/dev/null 2>&1; then
            echo "  rover-wifi-watchdog is not installed: nothing to do"
            return 0
        fi
    elif grep -qE '^[[:space:]]*WIFI_WATCHDOG_IFACE=' "${file}"; then
        current="$(sed -n 's/^[[:space:]]*WIFI_WATCHDOG_IFACE=//p' "${file}" | tail -n 1)"
        if [[ "${current}" == "${PHY_IFACE}" ]]; then echo "  already set: WIFI_WATCHDOG_IFACE=${PHY_IFACE}"
        else warn "${WATCHDOG_DEFAULTS} sets WIFI_WATCHDOG_IFACE=${current}; left as it is, but the watchdog must watch ${PHY_IFACE}"; fi
        return 0
    fi
    # awk 1: the file's last line ends with a newline before the new lines.
    { [[ -f "${file}" ]] && awk 1 "${file}"; printf '%s\nWIFI_WATCHDOG_IFACE=%s\n' "${WATCHDOG_MARK}" "${PHY_IFACE}"; } \
        | put_file "${WATCHDOG_DEFAULTS}" 644
    act systemctl try-restart rover-wifi-watchdog.service
}

unpin_watchdog() {
    local file="${ROOT}${WATCHDOG_DEFAULTS}" content
    [[ -f "${file}" ]] && grep -qxF "${WATCHDOG_MARK}" "${file}" || return 0
    content="$(awk -v mark="${WATCHDOG_MARK}" '$0 == mark { skip = 1; next } skip && /^WIFI_WATCHDOG_IFACE=/ { skip = 0; next } { skip = 0; print }' "${file}")"
    printf '%s\n' "${content}" | put_file "${WATCHDOG_DEFAULTS}" 644
    echo "  (rover-wifi-watchdog keeps watching ${PHY_IFACE} until it restarts; with ap0 gone that is the default anyway)"
}

do_uninstall() {
    local uuids=() uuid name rest
    echo "Removing the rover's own Wi-Fi network$([[ "${DRY_RUN}" == true ]] && echo " (dry run: nothing is changed)"). ${PHY_IFACE} and its connection are not touched."
    step "Trial timer and guard"
    act_ok systemctl stop "${ROLLBACK}.timer" "${GUARD}.service"

    step "Profile ${CON_NAME}"
    for uuid in "$(value_of ROVER_AP_UUID "${ROOT}${STATE_PATH}")" "$(value_of UUID "${ROOT}${RUN_DIR}/trial.env")"; do
        [[ -n "${uuid}" && " ${uuids[*]} " != *" ${uuid} "* ]] && uuids+=("${uuid}")
    done
    # Profiles by that name too, but only access point profiles: never a station's.
    while IFS=: read -r name uuid rest; do
        [[ "${name}" == "${CON_NAME}" && -n "${uuid}" ]] || continue
        if [[ "$(conn_mode "${uuid}")" == ap ]]; then
            [[ " ${uuids[*]} " == *" ${uuid} "* ]] || uuids+=("${uuid}")
        else
            warn "a profile named ${CON_NAME} (${uuid}) is not an access point profile: left alone"
        fi
    done < <(connections)
    (( ${#uuids[@]} )) || echo "  none found"
    for uuid in "${uuids[@]}"; do act_ok "${NMCLI}" connection delete uuid "${uuid}"; done

    step "Interface unit and ${AP_IFACE}"
    if [[ -e "${ROOT}${UNIT_PATH}" ]]; then
        act_ok systemctl disable --now "${UNIT_NAME}"     # its stop removes ap0
        remove_path "${UNIT_PATH}"
        act systemctl daemon-reload
    fi
    if iface_exists "${AP_IFACE}" || [[ "${DRY_RUN}" == true ]]; then
        act_ok "${IW}" dev "${AP_IFACE}" del
    fi

    step "rover-wifi-watchdog setting"
    unpin_watchdog
    remove_path "${STATE_PATH}"
    remove_path "${RUN_DIR}"
}

do_status() {
    local chan uuid file clients timer
    echo "NetworkManager $(nm_version) ($(nm_running && echo running || echo NOT running))"
    chan="$(channel_of "${PHY_IFACE}")"
    echo "Station ${PHY_IFACE}: $(dev_field "${PHY_IFACE}" 3) to \"$(dev_field "${PHY_IFACE}" 4)\"${chan:+, channel ${chan% *} (${chan#* } MHz)}"
    if iface_exists "${AP_IFACE}"; then
        chan="$(channel_of "${AP_IFACE}")"
        echo "Access point ${AP_IFACE}: $(dev_field "${AP_IFACE}" 3) ($(dev_field "${AP_IFACE}" 4))${chan:+, channel ${chan% *} (${chan#* } MHz)}, $(iface_info "${AP_IFACE}" | sed -n 's/^[[:space:]]*type //p' | head -n 1)"
        ipv4_addrs | awk -v d="${AP_IFACE}" '$2 == d { print "  address " $4 }' || true
        clients="$(probe stations "${IW}" dev "${AP_IFACE}" station dump | grep -c '^Station' || true)"
        echo "  clients: ${clients:-0}"
    else
        echo "Access point ${AP_IFACE}: not present"
    fi
    uuid="$(connections | awk -F: -v n="${CON_NAME}" '$1 == n { print $2; exit }' || true)"
    if [[ -n "${uuid}" ]]; then
        file="$(conn_file "${uuid}")"
        case "${file}" in
            /run/*) file="in memory only (trial): ${file}" ;;
            /etc/*) file="saved: ${file}" ;;
        esac
        echo "Profile ${CON_NAME}: ${uuid}, ${file:-location unknown}"
    else
        echo "Profile ${CON_NAME}: none"
    fi
    echo "Unit ${UNIT_NAME}: $(probe unit_enabled systemctl is-enabled "${UNIT_NAME}" || true) $(unit_state "${UNIT_NAME}")"
    timer="$(probe timers systemctl list-timers --all --no-legend "${ROLLBACK}.timer" | head -n 1 || true)"
    if [[ "$(unit_state "${ROLLBACK}.timer")" == active ]]; then
        echo "Trial: removal scheduled (${timer:-see systemctl list-timers}); guard $(unit_state "${GUARD}.service")"
    else
        echo "Trial: none running"
    fi
    echo "Page on ${AP_ADDRESS}:8080: $(probe page ss -Hltn "sport = :8080" | awk '{ print $4 }' | tr '\n' ' ' || true)"
    if [[ -f "${ROOT}${WATCHDOG_DEFAULTS}" ]]; then
        echo "rover-wifi-watchdog: $(grep -E '^[[:space:]]*WIFI_WATCHDOG_IFACE=' "${ROOT}${WATCHDOG_DEFAULTS}" | tail -n 1 || echo "WIFI_WATCHDOG_IFACE not set (first Wi-Fi device)")"
    fi
}

case "${ACTION}" in
    trial)     do_trial ;;
    confirm)   do_confirm ;;
    status)    do_status ;;
    uninstall) do_uninstall ;;
esac
