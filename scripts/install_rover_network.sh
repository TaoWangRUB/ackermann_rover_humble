#!/usr/bin/env bash
# The rover's own Wi-Fi network, as the alternative to the home network,
# managed by rover-network.service: the rover is either on a known Wi-Fi
# network ("home") or offers its own ("rover": an access point on wlan0
# itself, which replaces the station connection while it is up), by itself in
# mode auto or as chosen on the Control Center page.
# Design: openspec/changes/add-appliance-mode/design.md, D6.
#
# What it does:
#   1. Creates or updates the NetworkManager profile rover-ap on wlan0: access
#      point, WPA2 (CCMP), 2.4 GHz (band bg) on --channel, ipv4.method shared
#      on 10.43.0.1/24 (NetworkManager hands out addresses to the devices that
#      join), autoconnect no (only the service starts it), saved by
#      NetworkManager (/etc/NetworkManager/system-connections, root only). The
#      password is only in there.
#   2. Writes /etc/default/rover-network (interface, profile, SSID, channel,
#      timings; local changes to the timings survive a re-run) and the mode
#      (/etc/rover-network/mode).
#   3. Installs and enables rover-network.service: starts at boot, with --now
#      also now. It is independent of the rover stack units.
#   4. If rover-wifi-watchdog.service is installed: copies scripts/wifi_watchdog.sh
#      to /usr/local/sbin/rover-wifi-watchdog again (the service runs that copy)
#      and restarts the watchdog if it runs, so that it stands down while the
#      rover network is up or switching (D6 rule 9).
#
# Nothing here brings the rover network up or takes a connection down: the
# service does that, by its rules. Installing in mode auto (the default) while
# the rover is on a known network changes nothing on the air.
#
# Usage (on the rover, as the workspace user; it calls sudo itself, or with sudo
# from that user's shell):
#   ./scripts/install_rover_network.sh --dry-run [options]  # show every file and command, change nothing
#   ./scripts/install_rover_network.sh [options]            # install; the service starts at the next boot
#   ./scripts/install_rover_network.sh --now [options]      # ... and (re)start it now
#   ./scripts/install_rover_network.sh --status             # service, mode, profile, state, watchdog
#   ./scripts/install_rover_network.sh --uninstall          # remove what this installed
# Options:
#   --ssid=NAME      network name: letters, digits, space, _ . + -, 1 to 32 (default: rover)
#   --password=PW    WPA2 password, 8 to 63 printable ASCII characters; never printed and
#                    written nowhere but the profile (it reaches nmcli through stdin, not
#                    on a sudo command line, which sudo logs). Without it the script asks
#                    on the terminal, which keeps it out of the shell history; never put
#                    it on a sudo command line yourself. A re-run without it keeps the
#                    profile's password.
#   --channel=N      2.4 GHz channel 1 to 13 on which this card may run an access point
#                    (default 6)
#   --mode=MODE      auto | rover | home (default auto). It switches as the page does: a
#                    running service gets a request (refused while armed, taken back when no
#                    device joins or no station connects in time); a stopped one starts with
#                    it, under the same watch. Without --mode a re-run keeps the mode.
#   --force          --uninstall also while the rover network is up (the devices on it lose
#                    the rover; it then connects a known network)
#
# Getting back by hand, e.g. over the USB cable (the Jetson's own network,
# ssh nvidia@192.168.55.1) or with a keyboard and screen:
#   sudo systemctl stop rover-network       # the network stays as it is, nothing switches
#   echo home | sudo tee /etc/rover-network/mode && sudo rm -f /etc/rover-network/pending
#   sudo nmcli connection down rover-ap; sudo nmcli device connect wlan0
#   sudo systemctl start rover-network      # or --uninstall
#
# Test seam: ROVER_NET_ROOT=DIR writes every file below DIR instead of /,
# never uses sudo, and runs the commands that look at or change the system
# (nmcli, systemctl, iw, ss) only from ROVER_NET_FAKE_BIN=DIR, skipping those
# not there (see scripts/tests/rover_net).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
UNIT_TEMPLATE="${SCRIPT_DIR}/systemd/rover-network.service.in"
SERVICE_SCRIPT="${REPO_DIR}/scripts/rover_units/network_mode.py"
UNIT_NAME="rover-network.service"
UNIT_PATH="/etc/systemd/system/${UNIT_NAME}"
IFACE="wlan0"
PROFILE="rover-ap"
AP_CIDR="10.43.0.1/24"
AP_ADDRESS="${AP_CIDR%/*}"
DEFAULTS_PATH="/etc/default/rover-network"
CONFIG_DIR="/etc/rover-network"
MODE_PATH="${CONFIG_DIR}/mode"
PENDING_PATH="${CONFIG_DIR}/pending"
RUN_DIR="/dev/shm/rover_units"
STATE_PATH="${RUN_DIR}/network.state"
REQUEST_PATH="${RUN_DIR}/network.request"
WATCHDOG_NAME="rover-wifi-watchdog.service"
WATCHDOG_UNIT="/etc/systemd/system/${WATCHDOG_NAME}"
WATCHDOG_BIN="/usr/local/sbin/rover-wifi-watchdog"
WATCHDOG_SRC="${SCRIPT_DIR}/wifi_watchdog.sh"
# The timings of D6 (rules 4 to 7), as /etc/default/rover-network names them.
TIMINGS=(ROVER_NET_STATION_WAIT_S=60 ROVER_NET_CYCLE_S=300 ROVER_NET_IDLE_S=120
         ROVER_NET_PROBE_S=45 ROVER_NET_JOIN_WAIT_S=180 ROVER_NET_LEAVE_WAIT_S=90)

ACTION="install"
START_NOW=false
DRY_RUN=false
FORCE=false
SSID="rover"
PASSWORD=""
PASSWORD_GIVEN=false
CHANNEL=6
MODE=""
for arg in "$@"; do
    case "${arg}" in
        --now)        START_NOW=true ;;
        --dry-run)    DRY_RUN=true ;;
        --force)      FORCE=true ;;
        --status)     ACTION="status" ;;
        --uninstall)  ACTION="uninstall" ;;
        --ssid=*)     SSID="${arg#--ssid=}" ;;
        --password=*) PASSWORD="${arg#--password=}"; PASSWORD_GIVEN=true ;;
        --channel=*)  CHANNEL="${arg#--channel=}" ;;
        --mode=*)     MODE="${arg#--mode=}" ;;
        -h|--help)    sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        --password)   echo "ERROR: use --password=PW, or leave it out to be asked" >&2; exit 1 ;;
        # Only the name: a mistyped --password=... must not be echoed.
        *)            echo "ERROR: unknown argument ${arg%%=*} (see --help)" >&2; exit 1 ;;
    esac
done

ROOT="${ROVER_NET_ROOT:-}"
ROOT="${ROOT%/}"
FAKE_BIN="${ROVER_NET_FAKE_BIN:-}"

die()  { echo "ERROR: $(mask "$*")" >&2; exit 1; }
warn() { echo "WARNING: $(mask "$*")" >&2; }
step() { echo; echo "== $*"; }
# live: on this machine for real, not in the test seam.
live() { [[ -z "${ROOT}" ]]; }
# as_root CMD...: through sudo unless root already. In the test seam through
# the fake sudo of ROVER_NET_FAKE_BIN if there is one (it records what sudo
# would log), else directly.
as_root() {
    local fake
    if [[ "${EUID}" -eq 0 ]]; then "$@"
    elif live; then sudo "$@"
    else
        fake="$(bin sudo)"
        if [[ -n "${fake}" ]]; then "${fake}" "$@"; else "$@"; fi
    fi
}

# The workspace user: the caller, or the one who ran sudo. The service hands
# the shared run directory to this user if it creates it.
if ! live; then
    SERVICE_USER="$(id -un)"
elif [[ "${EUID}" -eq 0 ]]; then
    [[ -n "${SUDO_USER:-}" && "${SUDO_USER}" != root ]] \
        || { echo "ERROR: run as the workspace user, or with sudo from that user's shell." >&2; exit 1; }
    SERVICE_USER="${SUDO_USER}"
else
    SERVICE_USER="$(id -un)"
fi

# ── The password never appears in what this script prints ────────────
mask() {
    local text="$1"
    if [[ -n "${PASSWORD}" ]]; then text="${text//"${PASSWORD}"/********}"; fi
    printf '%s' "${text}"
}
mask_stream() {
    local line
    while IFS= read -r line || [[ -n "${line}" ]]; do printf '%s\n' "$(mask "${line}")"; done
}
quote_arg() {  # an argument as one would type it: plain, in single quotes, or escaped
    if [[ "$1" =~ ^[A-Za-z0-9_./:=@%+,-]+$ ]]; then printf '%s' "$1"
    elif [[ "$1" != *"'"* ]]; then printf "'%s'" "$1"
    else printf '%q' "$1"; fi
}
shown() {  # the command line as it runs, sudo included, password masked
    local arg line=""
    # Masked before quoting: quoted, a password with a ' in it would no
    # longer be found.
    for arg in "$@"; do line+="$(quote_arg "$(mask "${arg}")") "; done
    if live && [[ "${EUID}" -ne 0 ]]; then line="sudo ${line}"; fi
    printf '%s' "${line% }"
}

# ── Commands ─────────────────────────────────────────────────────────
# bin NAME: what runs for NAME. Live: NAME from PATH. Test seam: only the fake
# in ROVER_NET_FAKE_BIN, else nothing (and the command is skipped).
bin() {
    if live; then command -v "$1" 2>/dev/null || echo "$1"; return 0; fi
    if [[ -n "${FAKE_BIN}" && -x "${FAKE_BIN}/$1" ]]; then echo "${FAKE_BIN}/$1"; fi
    return 0
}
# act CMD...: a command that changes something, run as root. Printed first;
# --dry-run only prints it. Its output is passed through the mask too.
act() {
    local name="$1" exe status=0
    shift
    if [[ "${DRY_RUN}" == true ]]; then echo "  would run: $(shown "${name}" "$@")"; return 0; fi
    exe="$(bin "${name}")"
    if [[ -z "${exe}" ]]; then echo "  skipped (test seam): $(shown "${name}" "$@")"; return 0; fi
    echo "  + $(shown "${name}" "$@")"
    as_root "${exe}" "$@" 2>&1 | mask_stream | sed 's/^/    /' || status=$?
    return "${status}"
}
act_ok() { act "$@" || true; }   # where "already gone" is fine
# act_secret CMD...: as act, for the command that carries the password, which
# stands among its arguments as ${PSK_MARK}. sudo writes the whole command
# line it runs to the journal (auth.log), so the password must not be on it:
# root's shell reads it from stdin and puts it in place just before nmcli
# runs. (While nmcli runs, a fraction of a second, its arguments can be read
# in /proc by local users, as with any nmcli command that sets a password.)
PSK_MARK='@PSK@'
act_secret() {
    local name="$1" exe status=0 line
    shift
    line="$(shown "${name}" "$@")"
    line="${line//${PSK_MARK}/********}"
    if [[ "${DRY_RUN}" == true ]]; then echo "  would run: ${line}"; return 0; fi
    exe="$(bin "${name}")"
    if [[ -z "${exe}" ]]; then echo "  skipped (test seam): ${line}"; return 0; fi
    echo "  + ${line}"
    # shellcheck disable=SC2016  # expanded by root's shell
    printf '%s\n' "${PASSWORD}" | as_root /bin/bash -c \
        'IFS= read -r secret; args=(); for a in "$@"; do [[ "${a}" == "'"${PSK_MARK}"'" ]] && a="${secret}"; args+=("${a}"); done; exec "${args[@]}"' \
        set-password "${exe}" "$@" 2>&1 | mask_stream | sed 's/^/    /' || status=$?
    return "${status}"
}
# query CMD...: the output of a command that only looks; empty when it may not run.
query() {
    local exe
    exe="$(bin "$1")"
    shift
    [[ -n "${exe}" ]] || return 0
    "${exe}" "$@" 2>/dev/null || true
}

# put_file PATH MODE < CONTENT: a root-owned file, showing what changes.
put_file() {
    local path="$1" mode="$2" target="${ROOT}$1" tmp state
    tmp="$(mktemp)"
    cat > "${tmp}"
    if [[ ! -e "${target}" ]]; then state="new"
    elif cmp -s "${tmp}" "${target}"; then state="unchanged"
    else state="changed"; fi
    if [[ "${DRY_RUN}" == true ]]; then
        echo "  would write ${path} (${state}, mode ${mode}):"
        sed 's/^/    | /' "${tmp}" | mask_stream
        rm -f "${tmp}"
        return 0
    fi
    case "${state}" in
        unchanged) echo "  unchanged: ${path}"; rm -f "${tmp}"; return 0 ;;
        new)       echo "  writing ${path}" ;;
        changed)   echo "  updating ${path}:"
                   diff -u --label "${path} (before)" --label "${path} (after)" "${target}" "${tmp}" \
                       | sed 's/^/    > /' | mask_stream || true ;;
    esac
    if live; then
        as_root install -D -m "${mode}" -o root -g root "${tmp}" "${target}"
    else
        mkdir -p "$(dirname "${target}")"
        install -m "${mode}" "${tmp}" "${target}"
    fi
    rm -f "${tmp}"
}
remove_path() {  # remove_path PATH: a file or a directory of this installer
    [[ -e "${ROOT}$1" || -L "${ROOT}$1" ]] || return 0
    if [[ "${DRY_RUN}" == true ]]; then echo "  would remove $1"; return 0; fi
    echo "  removing $1"
    if live; then as_root rm -rf -- "$1"; else rm -rf -- "${ROOT}$1"; fi
}
# value_of KEY FILE: the value, empty when the file or the key is missing (never sourced).
value_of() { sed -n "s/^$1=//p" "$2" 2>/dev/null | tail -n 1 || true; }

# ── The state of the machine (read only) ─────────────────────────────
nm_running()    { [[ "$(query nmcli -t -f RUNNING general)" == running ]]; }
# Fields of one `nmcli -t -f A,B,...` line, with '\:' kept inside a field.
first_field()   { sed -e 's/\\:/\x01/g' | cut -d: -f"$1" | tr '\001' ':'; }
profiles()      { query nmcli -t -f NAME,UUID,TYPE connection show; }
profile_mode()  { query nmcli -t -f 802-11-wireless.mode connection show uuid "$1" | sed -n 's/^802-11-wireless.mode://p'; }
profile_exists() { [[ -n "$1" ]] && profiles | first_field 2 | grep -qxF "$1"; }
device_field()  { query nmcli -t -f "$1" device show "${IFACE}" | sed -n "s/^$1\(\[[0-9]*\]\)\?://p" | head -n 1 || true; }
unit_active()   { [[ "$(query systemctl is-active "$1")" == active ]]; }
unit_enabled()  { query systemctl is-enabled "$1"; }
current_mode()  { sed -n '/^[[:space:]]*\(#\|$\)/!{ s/^mode=//; s/[[:space:]]//g; p; q; }' "${ROOT}${MODE_PATH}" 2>/dev/null || true; }

# The rover network's profile: the one this installer recorded, else access
# point profiles named rover-ap. Never a station profile, whatever its name.
find_profile() {
    local recorded uuid
    recorded="$(value_of ROVER_NET_PROFILE_UUID "${ROOT}${DEFAULTS_PATH}")"
    if profile_exists "${recorded}" && [[ "$(profile_mode "${recorded}")" == ap ]]; then
        echo "${recorded}"
        return 0
    fi
    while IFS= read -r uuid; do
        [[ -n "${uuid}" ]] || continue
        if [[ "$(profile_mode "${uuid}")" == ap ]]; then echo "${uuid}"; return 0; fi
        die "a NetworkManager profile named ${PROFILE} exists (${uuid}) that is not an access point; it is left alone. Rename or remove it first."
    done < <(profiles | awk -F: -v n="${PROFILE}" '$1 == n && ($3 == "802-11-wireless" || $3 == "wifi") { print $2 }')
    return 0
}
rover_network_up() {
    local uuid="$1"
    [[ -n "${uuid}" && "$(device_field GENERAL.STATE)" == 100* ]] || return 1
    # By its name too, for an nmcli that does not print GENERAL.CON-UUID.
    [[ "$(device_field GENERAL.CON-UUID)" == "${uuid}" || "$(device_field GENERAL.CONNECTION)" == "${PROFILE}" ]]
}

# ── Checks ───────────────────────────────────────────────────────────
check_ssid() {
    # Plain characters only: the name also goes into /etc/default/rover-network.
    local re='^[A-Za-z0-9][A-Za-z0-9 _.+-]{0,31}$'
    [[ "${SSID}" =~ ${re} ]] \
        || die "--ssid: 1 to 32 characters, letters, digits, space, _ . + - (starting with a letter or digit)"
}
check_channel() { [[ "${CHANNEL}" =~ ^([1-9]|1[0-3])$ ]] || die "--channel: a 2.4 GHz channel, 1 to 13"; }
check_mode()    { [[ -z "${MODE}" || "${MODE}" =~ ^(auto|rover|home)$ ]] || die "--mode: auto, rover or home"; }
check_password() {  # check_password needed(true|false)
    local again LC_ALL=C re='^[ -~]{8,63}$'
    if [[ "${PASSWORD_GIVEN}" == false ]]; then
        [[ "$1" == true ]] || return 0
        if [[ "${DRY_RUN}" == true ]]; then
            PASSWORD="dry-run-password"
            echo "(dry run without --password: a placeholder stands in for it)"
            return 0
        fi
        [[ -t 0 ]] || die "--password=PW is needed when not run on a terminal"
        read -r -s -p "Password for the network \"${SSID}\" (8 to 63 characters): " PASSWORD; echo
        read -r -s -p "The same again: " again; echo
        [[ "${PASSWORD}" == "${again}" ]] || die "the two entries differ"
    fi
    # Not through die: the password was not accepted, so it is not masked either.
    [[ "${PASSWORD}" =~ ${re} ]] \
        || { echo "ERROR: the password must have 8 to 63 printable ASCII characters (WPA2); the one given does not (it is not shown)" >&2; exit 1; }
}
# Can this card run an access point on CHANNEL here? (iw phy PHY info; live only)
check_card() {
    local ap phy info line
    ap="$(query nmcli -t -f WIFI-PROPERTIES.AP device show "${IFACE}" | sed -n 's/^WIFI-PROPERTIES.AP://p')"
    case "${ap}" in
        yes) ;;
        no)  die "NetworkManager says ${IFACE} cannot be an access point (nmcli -f WIFI-PROPERTIES device show ${IFACE})" ;;
        *)   warn "could not ask NetworkManager whether ${IFACE} can be an access point" ;;
    esac
    live || return 0
    phy="$(basename "$(readlink -f "/sys/class/net/${IFACE}/phy80211" 2>/dev/null)" 2>/dev/null || true)"
    [[ -n "${phy}" && "${phy}" != . ]] || { warn "cannot find the card of ${IFACE}; channel ${CHANNEL} is not checked"; return 0; }
    info="$(query iw phy "${phy}" info)"
    line="$(grep -E "\* 24[0-9]{2}(\.[0-9]+)? MHz \[${CHANNEL}\]" <<< "${info}" | head -n 1 || true)"
    if [[ -z "${line}" ]]; then
        warn "iw lists no 2.4 GHz channel ${CHANNEL} for ${phy}; the rover network may not start"
    elif grep -qiE 'disabled|no IR|passive|no IBSS' <<< "${line}"; then
        die "channel ${CHANNEL} does not allow an access point here (${line//[$'\t']/}); try --channel=1, 6 or 11"
    fi
}

# ── Files ────────────────────────────────────────────────────────────
gen_defaults() {
    local entry key old
    cat <<EOF
# Written by scripts/install_rover_network.sh: the rover's own Wi-Fi network
# (design D6). Read by rover-network.service. The password is not in here: it
# is only in the NetworkManager profile ${PROFILE} (root only).
# A re-run of the installer rewrites this file and keeps the timings.
# After a change: sudo systemctl restart rover-network
ROVER_NET_IFACE=${IFACE}
ROVER_NET_PROFILE=${PROFILE}
ROVER_NET_PROFILE_UUID=${UUID}
ROVER_NET_SSID=${SSID}
ROVER_NET_CHANNEL=${CHANNEL}
ROVER_NET_ADDRESS=${AP_CIDR}
# Timings in seconds (D6): rule 4 no station before the rover network starts;
# rule 5 its search cycle, how long no device must have been joined, how long
# it looks; rule 6 the wait for a device after a switch to it; rule 7 the wait
# for a station after a switch away from it.
EOF
    for entry in "${TIMINGS[@]}"; do
        key="${entry%%=*}"
        old="$(value_of "${key}" "${ROOT}${DEFAULTS_PATH}")"
        echo "${key}=${old:-${entry#*=}}"
    done
}
render_unit() {
    sed -e "s|@REPO@|${REPO_DIR}|g" -e "s|@USER@|${SERVICE_USER}|g" "${UNIT_TEMPLATE}"
}

# ── Actions ──────────────────────────────────────────────────────────
UUID=""
# The mode as the page would ask for it: a request file for the running
# service (temporary name, then a rename: the service never sees half of one).
send_request() {
    local rid now tmp
    now="$(date +%s)"
    rid="install-${now}"
    tmp="$(mktemp)"
    printf 'id=%s\nmode=%s\nrequested=%s\n' "${rid}" "${MODE}" "${now}" > "${tmp}"
    if [[ "${DRY_RUN}" == true ]]; then
        echo "  would ask the running service for mode ${MODE}: ${REQUEST_PATH} (id=${rid})"
        rm -f "${tmp}"
        return 0
    fi
    echo "  asking the running service for mode ${MODE} (${REQUEST_PATH}, id=${rid})"
    if live; then
        as_root install -m 644 "${tmp}" "${REQUEST_PATH}.installer"
        as_root mv -f "${REQUEST_PATH}.installer" "${REQUEST_PATH}"
    else
        mkdir -p "${ROOT}${RUN_DIR}"
        install -m 644 "${tmp}" "${ROOT}${REQUEST_PATH}.installer"
        mv -f "${ROOT}${REQUEST_PATH}.installer" "${ROOT}${REQUEST_PATH}"
    fi
    rm -f "${tmp}"
    live || return 0
    local result=""
    for _ in {1..10}; do
        sleep 0.5
        [[ "$(value_of last_id "${STATE_PATH}")" == "${rid}" ]] || continue
        result="$(value_of last_result "${STATE_PATH}")"
        [[ -n "${result}" ]] && break
    done
    echo "  service: $(value_of active "${STATE_PATH}"), ${result:-switching}: $(value_of detail "${STATE_PATH}")"
    if [[ "${result}" == refused ]]; then
        echo "  Refused as the page would be: the rover is armed, or, to leave the rover network, its"
        echo "  state is not known (the robot software does not run). Disarm, or start the robot software,"
        echo "  and run this again. Or, on purpose: sudo systemctl stop rover-network, then this with --now."
    fi
}

# The mode for a service that is not running: it reads the file at its start.
# A mode that has to prove itself gets the watch a request would get
# (/etc/rover-network/pending): rover until a device reaches the rover over
# it, home until a station connects; otherwise back to the mode before.
write_mode() {
    local current="$1" kind=""
    [[ "${MODE}" == rover && "${current}" != rover ]] && kind="start"
    [[ "${MODE}" == home && "${current}" != home ]] && kind="leave"
    if [[ -n "${kind}" ]]; then
        printf '# A switch that is not confirmed yet (written by scripts/install_rover_network.sh).\nkind=%s\nprevious=%s\nid=install-%s\n' \
            "${kind}" "${current:-auto}" "$(date +%s)" | put_file "${PENDING_PATH}" 644
    else
        remove_path "${PENDING_PATH}"
    fi
    printf '%s\n' "${MODE}" | put_file "${MODE_PATH}" 644
}

do_install() {
    local existing current running=false
    check_ssid
    check_channel
    check_mode
    [[ -f "${UNIT_TEMPLATE}" && -f "${SERVICE_SCRIPT}" && -f "${WATCHDOG_SRC}" ]] \
        || die "files of this repository are missing (${UNIT_TEMPLATE}, ${SERVICE_SCRIPT}, ${WATCHDOG_SRC})"
    if live; then
        command -v nmcli >/dev/null || die "nmcli not found: NetworkManager runs the rover network"
        command -v python3 >/dev/null || die "python3 not found: the service is a Python 3 script"
        # Without them no device on the rover network would ever count as
        # joined: rule 6 would always switch back.
        command -v iw >/dev/null || die "iw not found (sudo apt install iw): the service counts the devices on the rover network with it"
        command -v ip >/dev/null || die "ip not found (iproute2): the service sees with it which devices reached the rover"
    fi
    nm_running || die "NetworkManager is not running (nmcli -t -f RUNNING general)"
    existing="$(find_profile)"
    if [[ -n "${existing}" ]]; then UUID="${existing}"; else UUID="$(cat /proc/sys/kernel/random/uuid)"; fi
    check_password "$([[ -z "${existing}" ]] && echo true || echo false)"
    check_card
    current="$(current_mode)"
    unit_active "${UNIT_NAME}" && running=true

    echo "The rover's own Wi-Fi network$([[ "${DRY_RUN}" == true ]] && echo " (dry run: nothing is changed)"):"
    echo "  network:  \"${SSID}\", WPA2, 2.4 GHz channel ${CHANNEL}, ${AP_CIDR} (addresses for the devices that join)"
    echo "  profile:  ${PROFILE} on ${IFACE} (${UUID}), $([[ -n "${existing}" ]] && echo "updated$([[ "${PASSWORD_GIVEN}" == false ]] && echo ", password kept")" || echo new), autoconnect no"
    echo "  mode:     $(if [[ -n "${MODE}" ]]; then echo "${MODE}"; elif [[ -n "${current}" ]]; then echo "${current} (kept)"; else echo "auto (first install)"; fi)"
    echo "  service:  ${UNIT_NAME} as root, run directory handed to ${SERVICE_USER}; repository ${REPO_DIR}"
    echo "  station:  ${IFACE} $(device_field GENERAL.STATE) $(device_field GENERAL.CONNECTION); not touched here"

    step "1. Profile ${PROFILE}"
    local props=(connection.autoconnect no
                 802-11-wireless.ssid "${SSID}" 802-11-wireless.mode ap
                 802-11-wireless.band bg 802-11-wireless.channel "${CHANNEL}"
                 802-11-wireless-security.key-mgmt wpa-psk 802-11-wireless-security.proto rsn
                 802-11-wireless-security.pairwise ccmp 802-11-wireless-security.group ccmp
                 802-11-wireless-security.pmf disable
                 ipv4.method shared ipv4.addresses "${AP_CIDR}" ipv6.method ignore)
    local run=act
    if [[ -n "${PASSWORD}" ]]; then
        props+=(802-11-wireless-security.psk "${PSK_MARK}")
        run=act_secret
    fi
    if [[ -n "${existing}" ]]; then
        "${run}" nmcli connection modify uuid "${UUID}" connection.interface-name "${IFACE}" "${props[@]}" \
            || die "NetworkManager refused the changes to ${PROFILE} (see above)"
        if rover_network_up "${UUID}"; then
            echo "  The rover network is up: the changes apply the next time it starts."
        fi
    else
        # The form the earlier hotspot trial used on the rover (NetworkManager
        # 1.22 accepted it): ifname, con-name, then properties. No
        # connection.uuid: nmcli 1.22 refuses it on add ("the property can't
        # be changed", seen on the rover 2026-11-22), so NetworkManager picks
        # the UUID and it is read back by the profile's name.
        "${run}" nmcli connection add type wifi ifname "${IFACE}" con-name "${PROFILE}" \
            "${props[@]}" \
            || die "NetworkManager refused the profile (see above)"
        if [[ "${DRY_RUN}" == false ]]; then
            UUID="$(profiles | awk -F: -v n="${PROFILE}" '$1 == n { print $2; exit }')"
            [[ -n "${UUID}" ]] || die "NetworkManager added ${PROFILE} but does not list it (nmcli connection show)"
            echo "  NetworkManager gave ${PROFILE} the UUID ${UUID}"
        fi
    fi

    step "2. Settings"
    gen_defaults | put_file "${DEFAULTS_PATH}" 644

    step "3. Service ${UNIT_NAME}"
    render_unit | put_file "${UNIT_PATH}" 644
    act systemctl daemon-reload || die "systemctl daemon-reload failed"
    act systemctl enable "${UNIT_NAME}" || die "systemctl enable ${UNIT_NAME} failed"

    step "4. rover-wifi-watchdog (stands down while the rover network is up, D6 rule 9)"
    if [[ -e "${ROOT}${WATCHDOG_UNIT}" ]]; then
        put_file "${WATCHDOG_BIN}" 755 < "${WATCHDOG_SRC}"
        if [[ "${DRY_RUN}" == false ]] && ! grep -q '^NETWORK_STATE=' "${ROOT}${WATCHDOG_BIN}"; then
            die "${WATCHDOG_BIN} does not have rule 9 after the copy"
        fi
        # try-restart: only if it runs; it reads its script once, at its start.
        act systemctl try-restart "${WATCHDOG_NAME}" || warn "could not restart ${WATCHDOG_NAME}"
    else
        echo "  ${WATCHDOG_NAME} is not installed: nothing to do (scripts/install_wifi_watchdog.sh"
        echo "  installs the script with rule 9 already)."
    fi

    step "5. Mode"
    if [[ "${START_NOW}" == true && "${running}" == true ]]; then
        act systemctl restart "${UNIT_NAME}" || die "${UNIT_NAME} did not restart: journalctl -u ${UNIT_NAME} -b"
    fi
    if [[ -z "${MODE}" ]]; then
        if [[ -z "${current}" ]]; then
            printf 'auto\n' | put_file "${MODE_PATH}" 644
        else
            echo "  kept: ${current} (${MODE_PATH})"
        fi
    elif [[ "${running}" == true ]]; then
        send_request
    elif [[ "${MODE}" == "${current}" ]]; then
        echo "  already ${MODE} (${MODE_PATH})"
    else
        write_mode "${current}"
    fi

    step "6. Start"
    if [[ "${START_NOW}" == true && "${running}" == false ]]; then
        act systemctl start "${UNIT_NAME}" || die "${UNIT_NAME} did not start: journalctl -u ${UNIT_NAME} -b"
    elif [[ "${START_NOW}" == false && "${running}" == false ]]; then
        echo "  ${UNIT_NAME} starts at the next boot (or run this again with --now)."
    elif [[ "${START_NOW}" == false ]]; then
        echo "  ${UNIT_NAME} runs; it uses a changed script or settings after: sudo systemctl restart rover-network"
    fi
    if live && [[ "${DRY_RUN}" == false ]]; then
        local saved
        saved="$(query nmcli -t -f UUID,FILENAME connection show | awk -F: -v u="${UUID}" '$1 == u { sub(/^[^:]*:/, ""); print; exit }')"
        case "${saved}" in
            /etc/*) echo "  profile saved: ${saved}" ;;
            "")     warn "could not read where NetworkManager keeps the profile; check: sudo ls -l /etc/NetworkManager/system-connections" ;;
            *)      warn "the profile is not saved to /etc (${saved}); it may be gone after a reboot" ;;
        esac
    fi
    cat <<EOF

  state:   $0 --status      (or cat ${STATE_PATH})
  logs:    journalctl -u ${UNIT_NAME} -f
  join:    "${SSID}", then http://${AP_ADDRESS}:8080 (the Control Center on the rover)
  remove:  $0 --uninstall
EOF
}

do_uninstall() {
    local uuids=() uuid name rest up=false recorded
    echo "Removing the rover's own Wi-Fi network$([[ "${DRY_RUN}" == true ]] && echo " (dry run: nothing is changed)"). Other profiles and NetworkManager's configuration are not touched."
    recorded="$(value_of ROVER_NET_PROFILE_UUID "${ROOT}${DEFAULTS_PATH}")"
    profile_exists "${recorded}" && [[ "$(profile_mode "${recorded}")" == ap ]] && uuids+=("${recorded}")
    while IFS=: read -r name uuid rest; do
        [[ "${name}" == "${PROFILE}" && -n "${uuid}" && " ${uuids[*]} " != *" ${uuid} "* ]] || continue
        if [[ "$(profile_mode "${uuid}")" == ap ]]; then uuids+=("${uuid}")
        else warn "a profile named ${PROFILE} (${uuid}) is not an access point profile: left alone"; fi
    done < <(profiles)
    for uuid in "${uuids[@]}"; do rover_network_up "${uuid}" && up=true; done
    if [[ "${up}" == true && "${FORCE}" == false ]]; then
        die "the rover's own network is up right now: every device on it would lose the rover. Switch to the home network first (the page, or --mode=home --now), or give --force (the rover then connects a known network)."
    fi

    step "Service ${UNIT_NAME} (first, so that it does not start the network again)"
    if [[ -e "${ROOT}${UNIT_PATH}" ]]; then
        act_ok systemctl disable --now "${UNIT_NAME}"
        remove_path "${UNIT_PATH}"
        act_ok systemctl daemon-reload
    else
        echo "  not installed"
    fi

    step "Profile ${PROFILE}"
    (( ${#uuids[@]} )) || echo "  none found"
    for uuid in "${uuids[@]}"; do act_ok nmcli connection delete uuid "${uuid}"; done
    if [[ "${up}" == true ]]; then
        act nmcli --wait 30 device connect "${IFACE}" \
            || warn "no known network connected yet; NetworkManager and rover-wifi-watchdog keep trying"
    fi

    step "Files"
    remove_path "${CONFIG_DIR}"
    remove_path "${DEFAULTS_PATH}"
    remove_path "${STATE_PATH}"
    remove_path "${REQUEST_PATH}"
    echo
    echo "rover-wifi-watchdog keeps its script with rule 9: without the state file it watches as before."
}

do_status() {
    local enabled uuid key value age updated now
    enabled="$(unit_enabled "${UNIT_NAME}")"
    if [[ -z "${enabled}" || "${enabled}" == not-found ]]; then
        echo "Service ${UNIT_NAME}: not installed"
    else
        echo "Service ${UNIT_NAME}: ${enabled}, $(query systemctl is-active "${UNIT_NAME}")"
    fi
    echo "Mode (${MODE_PATH}): $(current_mode || true)$([[ -f "${ROOT}${MODE_PATH}" ]] || echo "none (auto)")"
    if [[ -f "${ROOT}${PENDING_PATH}" ]]; then
        echo "  not confirmed yet: $(value_of kind "${ROOT}${PENDING_PATH}"), back to $(value_of previous "${ROOT}${PENDING_PATH}") (request $(value_of id "${ROOT}${PENDING_PATH}"))"
    fi
    if [[ -r "${ROOT}${STATE_PATH}" ]]; then
        updated="$(value_of updated "${ROOT}${STATE_PATH}")"
        now="$(date +%s)"
        age="?"; [[ "${updated}" =~ ^[0-9]+$ ]] && age="$(( now - updated ))"
        echo "State (${STATE_PATH}, ${age} s old$([[ "${age}" =~ ^-?[0-9]+$ ]] && (( age > 15 )) && echo ", STALE: nobody manages the card"))":
        while IFS='=' read -r key value; do
            case "${key}" in updated|"") ;; *) echo "  ${key}: ${value}" ;; esac
        done < "${ROOT}${STATE_PATH}"
    else
        echo "State: no ${STATE_PATH} (the service does not run)"
    fi
    uuid="$(find_profile 2>/dev/null || true)"
    if [[ -n "${uuid}" ]]; then
        echo "Profile ${PROFILE} (${uuid}; no secrets shown):"
        query nmcli -t -f connection.interface-name,connection.autoconnect,802-11-wireless.ssid,802-11-wireless.mode,802-11-wireless.band,802-11-wireless.channel,802-11-wireless-security.key-mgmt,ipv4.method,ipv4.addresses \
            connection show uuid "${uuid}" | sed 's/^/  /'
    else
        echo "Profile ${PROFILE}: none"
    fi
    echo "${IFACE}: $(device_field GENERAL.STATE), $(device_field GENERAL.CONNECTION), $(device_field IP4.ADDRESS)"
    if [[ -e "${ROOT}${WATCHDOG_UNIT}" ]]; then
        if grep -q '^NETWORK_STATE=' "${ROOT}${WATCHDOG_BIN}" 2>/dev/null; then
            echo "rover-wifi-watchdog: $(query systemctl is-active "${WATCHDOG_NAME}"), stands down while the rover network is up (rule 9)"
        else
            echo "rover-wifi-watchdog: $(query systemctl is-active "${WATCHDOG_NAME}"), OLD script without rule 9: run this installer again"
        fi
    else
        echo "rover-wifi-watchdog: not installed"
    fi
    echo "Page on port 8080: $(query ss -Hltn 'sport = :8080' | awk '{ print $4 }' | tr '\n' ' ')"
}

case "${ACTION}" in
    install)   do_install ;;
    uninstall) do_uninstall ;;
    status)    do_status ;;
esac
