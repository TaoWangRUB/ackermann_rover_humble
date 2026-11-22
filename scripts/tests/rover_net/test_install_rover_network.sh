#!/usr/bin/env bash
# Tests for scripts/install_rover_network.sh and the rule 9 part of
# scripts/wifi_watchdog.sh that change nothing on this machine. The installer
# runs against a temporary directory as its root (ROVER_NET_ROOT) with fake
# nmcli and systemctl (ROVER_NET_FAKE_BIN) that keep NetworkManager's profiles
# and the units in files and record every call; the watchdog runs a few
# seconds against fake nmcli, systemctl and modprobe. No sudo, and no real
# nmcli, iw, systemctl or modprobe command runs.
#
# Usage: scripts/tests/rover_net/test_install_rover_network.sh   (exit 0 = all passed)
#
# "check && pass || fail" throughout: pass only prints, so fail runs exactly
# when the check failed.
# shellcheck disable=SC2015
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
NET="${REPO_DIR}/scripts/install_rover_network.sh"
WATCHDOG="${REPO_DIR}/scripts/wifi_watchdog.sh"
WORK="$(mktemp -d)"
trap 'rm -rf "${WORK}"' EXIT
PASSWORD="Correct-Horse-42"
QUOTED_PASSWORD="it's a s3cret"
PANGMI="5f6a1c2e-0000-4000-8000-000000000001"
HOSTEL="5f6a1c2e-0000-4000-8000-000000000002"
failures=0
pass() { echo "  ok    $*"; }
fail() { echo "  FAIL  $*"; failures=$(( failures + 1 )); }
expect() {  # expect DESCRIPTION COMMAND...: the command succeeds
    local what="$1"; shift
    if "$@" >/dev/null 2>&1; then pass "${what}"; else fail "${what}"; fi
}
refuses() {  # refuses DESCRIPTION PATTERN COMMAND...: fails with ERROR matching PATTERN
    local what="$1" pattern="$2" out; shift 2
    if out="$("$@" 2>&1)"; then fail "${what} (was accepted)"
    elif grep -q "ERROR.*${pattern}" <<< "${out}"; then pass "${what}"
    else fail "${what} (wrong message: $(grep ERROR <<< "${out}" | head -n 1))"; fi
}
tree_sum() { (cd "$1" && find . -type f -exec sha256sum {} + | sort); }

echo "Static checks"
for f in "${NET}" "${WATCHDOG}" "$0"; do
    expect "bash -n $(basename "${f}")" bash -n "${f}"
done
if command -v shellcheck >/dev/null; then
    expect "shellcheck (installer, watchdog, this test)" shellcheck -x "${NET}" "${WATCHDOG}" "$0"
fi

# ── Fakes ────────────────────────────────────────────────────────────
FAKE="${WORK}/fake"           # state of the fakes
BIN="${WORK}/bin"             # the fake commands
mkdir -p "${FAKE}" "${BIN}"
cat > "${BIN}/nmcli" <<'EOF'
#!/bin/sh
# Fake nmcli for the installer: profiles and wlan0 in files, every call recorded.
d="${FAKE_DIR:?}"
printf 'nmcli %s\n' "$*" >> "$d/calls"
fields=""
while [ $# -gt 0 ]; do
    case "$1" in
        -t) shift ;;
        -f) fields="$2"; shift 2 ;;
        --wait) shift 2 ;;
        *) break ;;
    esac
done
if [ "$1" = general ]; then echo running; exit 0; fi
case "$1 $2" in
    "connection show")
        if [ "$3" = uuid ]; then
            grep -q ":$4:" "$d/profiles" || { echo "Error: $4 - no such connection profile." >&2; exit 10; }
            if [ "$fields" = 802-11-wireless.mode ]; then
                echo "802-11-wireless.mode:$(cat "$d/mode_$4" 2>/dev/null || echo infrastructure)"
            else
                printf 'connection.interface-name:wlan0\n802-11-wireless.ssid:rover\n802-11-wireless.mode:ap\n'
            fi
            exit 0
        fi
        cat "$d/profiles"
        exit 0 ;;
    "connection add")
        # As nmcli 1.22 on the rover: connection.uuid is refused on add
        # (found 2026-11-22), and NetworkManager picks the UUID itself.
        if printf '%s\n' "$@" | grep -qx 'connection.uuid'; then
            echo "Error: failed to modify connection.uuid: the property can't be changed." >&2
            exit 2
        fi
        u="u-added-$(cut -c1-8 /proc/sys/kernel/random/uuid)"
        n="$(printf '%s\n' "$@" | awk 'prev == "con-name" { print; exit } { prev = $0 }')"
        echo "$n:$u:802-11-wireless" >> "$d/profiles"
        echo ap > "$d/mode_$u"
        # The one argument after the password property, exactly as nmcli got it.
        printf '%s\n' "$@" | awk 'prev == "802-11-wireless-security.psk" { print; exit } { prev = $0 }' > "$d/psk_arg"
        exit 0 ;;
    "connection modify")
        grep -q ":$4:" "$d/profiles" || exit 10
        exit 0 ;;
    "connection delete")
        grep -v ":$4:" "$d/profiles" > "$d/profiles.new" || true
        mv "$d/profiles.new" "$d/profiles"
        exit 0 ;;
    "connection up"|"connection down")
        exit 0 ;;
    "device show")
        case "$fields" in
            WIFI-PROPERTIES.AP) echo "WIFI-PROPERTIES.AP:yes" ;;
            GENERAL.STATE) echo "GENERAL.STATE:$(cat "$d/state")" ;;
            GENERAL.CONNECTION) echo "GENERAL.CONNECTION:$(cat "$d/con")" ;;
            GENERAL.CON-UUID) echo "GENERAL.CON-UUID:$(cat "$d/uuid")" ;;
            IP4.ADDRESS) echo "IP4.ADDRESS[1]:192.168.0.248/24" ;;
        esac
        exit 0 ;;
    "device connect")
        echo "100 (connected)" > "$d/state"
        echo PangMi > "$d/con"
        cat "$d/pangmi_uuid" > "$d/uuid"
        exit 0 ;;
esac
echo "Error: the fake nmcli does not know: $*" >&2
exit 2
EOF
cat > "${BIN}/systemctl" <<'EOF'
#!/bin/sh
# Fake systemctl: units as files, every call recorded.
d="${FAKE_DIR:?}"
printf 'systemctl %s\n' "$*" >> "$d/calls"
case "$1" in
    is-active)  if [ -e "$d/active_$2" ]; then echo active; exit 0; fi; echo inactive; exit 3 ;;
    is-enabled) if [ -e "$d/enabled_$2" ]; then echo enabled; exit 0; fi; echo disabled; exit 1 ;;
    enable)     touch "$d/enabled_$2" ;;
    disable)    if [ "$2" = --now ]; then rm -f "$d/enabled_$3" "$d/active_$3"; else rm -f "$d/enabled_$2"; fi ;;
    start|restart) touch "$d/active_$2" ;;
esac
exit 0
EOF
cat > "${BIN}/sudo" <<'EOF'
#!/bin/sh
# Fake sudo: records the command line, which the real sudo writes to the journal.
printf 'sudo %s\n' "$*" >> "${FAKE_DIR:?}/calls"
exec "$@"
EOF
chmod +x "${BIN}/nmcli" "${BIN}/systemctl" "${BIN}/sudo"
export FAKE_DIR="${FAKE}"

ROOT="${WORK}/root"
reset_machine() {
    rm -rf "${ROOT}" "${FAKE:?}"/*
    mkdir -p "${ROOT}/etc/default" "${ROOT}/etc/systemd/system" "${ROOT}/usr/local/sbin" \
             "${ROOT}/etc/NetworkManager/system-connections"
    # What is there before, and must be there after.
    echo 'ROVER_BROKER_HOST=127.0.0.1' > "${ROOT}/etc/default/rover-stack"
    echo '#WIFI_WATCHDOG_CHECK_S=15' > "${ROOT}/etc/default/rover-wifi-watchdog"
    printf '[connection]\nid=PangMi\n' > "${ROOT}/etc/NetworkManager/system-connections/PangMi.nmconnection"
    printf '[Service]\nExecStart=/usr/local/sbin/rover-wifi-watchdog\n' > "${ROOT}/etc/systemd/system/rover-wifi-watchdog.service"
    printf '#!/usr/bin/env bash\n# the old watchdog, without rule 9\n' > "${ROOT}/usr/local/sbin/rover-wifi-watchdog"
    # The rover as measured on 2026-11-22: wlan0 on PangMi.
    printf 'PangMi:%s:802-11-wireless\naohostels FREE Wifi:%s:802-11-wireless\n' "${PANGMI}" "${HOSTEL}" > "${FAKE}/profiles"
    echo "${PANGMI}" > "${FAKE}/pangmi_uuid"
    echo "100 (connected)" > "${FAKE}/state"
    echo "PangMi" > "${FAKE}/con"
    echo "${PANGMI}" > "${FAKE}/uuid"
    touch "${FAKE}/active_rover-wifi-watchdog.service"
    : > "${FAKE}/calls"
}
net() { ROVER_NET_ROOT="${ROOT}" ROVER_NET_FAKE_BIN="${BIN}" "${NET}" "$@" < /dev/null; }
changing_calls() {  # calls that change something
    grep -E 'nmcli .*connection (add|modify|delete|up|down)|nmcli .*device connect|systemctl (enable|disable|start|restart|try-restart|daemon-reload|stop)' "${FAKE}/calls" || true
}
outputs=()          # every output file, for the password check at the end

# ── Dry run ──────────────────────────────────────────────────────────
echo "Dry run"
reset_machine
before="$(tree_sum "${ROOT}")"
net --dry-run --password="${PASSWORD}" > "${WORK}/dry.txt" 2>&1 && pass "dry run succeeds" || { fail "dry run"; cat "${WORK}/dry.txt"; }
outputs+=("${WORK}/dry.txt")
[[ "$(tree_sum "${ROOT}")" == "${before}" ]] && pass "dry run writes nothing" || fail "dry run wrote files"
[[ -z "$(changing_calls)" ]] && pass "dry run runs nothing that changes something" || fail "dry run ran: $(changing_calls | head -n 1)"
grep -q 'would run: nmcli connection add type wifi ifname wlan0 con-name rover-ap' "${WORK}/dry.txt" \
    && pass "dry run shows the profile command" || fail "dry run shows the profile command"
grep -qE "802-11-wireless-security.psk '?\*{8}'?( |$)" "${WORK}/dry.txt" \
    && pass "password masked in the shown command" || fail "password not masked"
grep -q 'would write /etc/default/rover-network' "${WORK}/dry.txt" && grep -q 'would write /etc/systemd/system/rover-network.service' "${WORK}/dry.txt" \
    && pass "dry run shows the files" || fail "dry run shows the files"
net --dry-run > "${WORK}/dry-nopw.txt" 2>&1 && grep -q 'placeholder' "${WORK}/dry-nopw.txt" \
    && pass "dry run without --password needs no terminal" || fail "dry run without --password"

# ── Install, default mode ────────────────────────────────────────────
echo "Install (mode auto, the rover on PangMi)"
reset_machine
net --password="${PASSWORD}" > "${WORK}/install.txt" 2>&1 && pass "install in the test root" || { fail "install"; cat "${WORK}/install.txt"; }
outputs+=("${WORK}/install.txt")
add="$(grep '^nmcli connection add' "${FAKE}/calls" || true)"
uuid="$(sed -n 's/^ROVER_NET_PROFILE_UUID=//p' "${ROOT}/etc/default/rover-network")"
# NetworkManager picks the UUID (nmcli 1.22 refuses connection.uuid on add);
# the settings must record the one it picked.
[[ "${add}" != *"connection.uuid"* ]] && pass "profile added without connection.uuid" \
    || fail "profile added with connection.uuid (nmcli 1.22 refuses it)"
grep -q "^rover-ap:${uuid}:" "${FAKE}/profiles" && [[ -n "${uuid}" ]] \
    && pass "settings record the UUID NetworkManager gave the profile (${uuid})" \
    || fail "settings record '${uuid}', not the profile's UUID"
for prop in "type wifi ifname wlan0 con-name rover-ap" "connection.autoconnect no" \
            "802-11-wireless.ssid rover" "802-11-wireless.mode ap" "802-11-wireless.band bg" \
            "802-11-wireless.channel 6" "802-11-wireless-security.key-mgmt wpa-psk" \
            "802-11-wireless-security.proto rsn" "ipv4.method shared" "ipv4.addresses 10.43.0.1/24" \
            "ipv6.method ignore" "802-11-wireless-security.psk ${PASSWORD}"; do
    [[ "${add}" == *" ${prop}"* ]] && pass "profile: ${prop/${PASSWORD}/PW}" || fail "profile lacks: ${prop/${PASSWORD}/PW}"
done
! grep -qE 'nmcli .*connection up|nmcli .*device connect|systemctl (start|restart) rover-network' "${FAKE}/calls" \
    && pass "the default mode does not start the access point (no connection up, service not started)" \
    || fail "the access point or the service was started: $(grep -E 'connection up|device connect|systemctl (start|restart) rover-network' "${FAKE}/calls" | head -n 1)"
grep -q '^sudo .*nmcli connection add .*802-11-wireless-security.psk @PSK@' "${FAKE}/calls" \
    && ! grep '^sudo ' "${FAKE}/calls" | grep -qF "${PASSWORD}" \
    && pass "never on a sudo command line (sudo logs those): root's shell put it in from stdin" \
    || fail "the password and sudo: $(grep '^sudo .*connection add' "${FAKE}/calls" | head -n 1)"
! grep -qE 'nmcli .*connection (modify|delete|down) .*('"${PANGMI}"'|'"${HOSTEL}"'|PangMi)' "${FAKE}/calls" \
    && pass "the station's profiles are never touched" || fail "a station profile was touched"
grep -q '^systemctl enable rover-network.service$' "${FAKE}/calls" && pass "service enabled" || fail "service enabled"
unit="${ROOT}/etc/systemd/system/rover-network.service"
grep -q "^ExecStart=/usr/bin/python3 -B ${REPO_DIR}/scripts/rover_units/network_mode.py --run-dir-owner $(id -un)\$" "${unit}" && ! grep -q '@' "${unit}" \
    && pass "unit fully rendered" || fail "unit rendering"
grep -q '^Restart=always$' "${unit}" && ! grep -v '^#' "${unit}" | grep -qE 'PartOf=|rover-stack' \
    && pass "unit restarts always and is independent of rover-stack.target" || fail "unit dependencies"
[[ "$(cat "${ROOT}/etc/rover-network/mode")" == auto && ! -e "${ROOT}/etc/rover-network/pending" ]] \
    && pass "mode auto, nothing pending" || fail "mode file"
grep -q '^ROVER_NET_SSID=rover$' "${ROOT}/etc/default/rover-network" && grep -q '^ROVER_NET_CHANNEL=6$' "${ROOT}/etc/default/rover-network" \
    && grep -q '^ROVER_NET_JOIN_WAIT_S=180$' "${ROOT}/etc/default/rover-network" \
    && pass "settings: SSID, channel, timings" || fail "settings file"
cmp -s "${WATCHDOG}" "${ROOT}/usr/local/sbin/rover-wifi-watchdog" && grep -q '^systemctl try-restart rover-wifi-watchdog.service$' "${FAKE}/calls" \
    && pass "watchdog script re-installed with rule 9 and restarted" || fail "watchdog re-install"
[[ "$(stat -c %a "${ROOT}/usr/local/sbin/rover-wifi-watchdog")" == 755 ]] && pass "watchdog script executable" || fail "watchdog mode"

echo "Re-run"
sed -i 's/^ROVER_NET_CYCLE_S=.*/ROVER_NET_CYCLE_S=600/' "${ROOT}/etc/default/rover-network"
: > "${FAKE}/calls"
net --channel=11 > "${WORK}/rerun.txt" 2>&1 && pass "re-run without --password (no terminal needed)" || { fail "re-run"; cat "${WORK}/rerun.txt"; }
outputs+=("${WORK}/rerun.txt")
grep -q "nmcli connection modify uuid ${uuid} connection.interface-name wlan0 " "${FAKE}/calls" \
    && ! grep -q 'wireless-security.psk ' "${FAKE}/calls" \
    && pass "the profile is updated and keeps its password" || fail "profile update"
! grep -q 'nmcli connection add' "${FAKE}/calls" && pass "no second profile" || fail "a second profile was added"
grep -q '^ROVER_NET_CYCLE_S=600$' "${ROOT}/etc/default/rover-network" && grep -q '^ROVER_NET_CHANNEL=11$' "${ROOT}/etc/default/rover-network" \
    && pass "a re-run keeps changed timings and takes the new channel" || fail "re-run settings"
[[ "$(cat "${ROOT}/etc/rover-network/mode")" == auto ]] && pass "a re-run without --mode keeps the mode" || fail "mode changed"

echo "Mode rover with the service stopped"
net --mode=rover > "${WORK}/mode-rover.txt" 2>&1 && pass "--mode=rover" || { fail "--mode=rover"; cat "${WORK}/mode-rover.txt"; }
[[ "$(cat "${ROOT}/etc/rover-network/mode")" == rover ]] && grep -q '^kind=start$' "${ROOT}/etc/rover-network/pending" \
    && grep -q '^previous=auto$' "${ROOT}/etc/rover-network/pending" \
    && pass "mode rover with a watch: back to auto unless a device reaches the rover" || fail "mode rover files"
! grep -q 'nmcli .*connection up' "${FAKE}/calls" && pass "the installer never brings the access point up itself" || fail "connection up by the installer"

echo "Mode home with the service running"
touch "${FAKE}/active_rover-network.service"
: > "${FAKE}/calls"
net --mode=home --now > "${WORK}/mode-home.txt" 2>&1 && pass "--mode=home --now" || { fail "--mode=home --now"; cat "${WORK}/mode-home.txt"; }
request="${ROOT}/dev/shm/rover_units/network.request"
grep -q '^systemctl restart rover-network.service$' "${FAKE}/calls" && pass "the running service is restarted (new script)" || fail "restart"
grep -q '^mode=home$' "${request}" && grep -q '^id=install-[0-9]*$' "${request}" && grep -q '^requested=[0-9]*$' "${request}" \
    && pass "the running service gets a request, as from the page" || fail "request file: $(cat "${request}" 2>/dev/null)"
[[ "$(cat "${ROOT}/etc/rover-network/mode")" == rover ]] && pass "the mode file is the service's to change" || fail "mode file written directly"
rm -f "${request}" "${FAKE}/active_rover-network.service"

# ── Refusals ─────────────────────────────────────────────────────────
echo "Refusals"
refuses "password shorter than 8" "8 to 63" net --password=short1
refuses "channel 14" "1 to 13" net --password="${PASSWORD}" --channel=14
refuses "SSID with a quote" "ssid" net --password="${PASSWORD}" --ssid="rover'1"
refuses "unknown mode" "auto, rover or home" net --password="${PASSWORD}" --mode=sideways
if out="$(net --pasword=TopSecretTypo 2>&1)"; then fail "misspelt option accepted"
elif grep -q 'unknown argument --pasword' <<< "${out}" && ! grep -q TopSecretTypo <<< "${out}"; then pass "a misspelt option is named, its value not shown"
else fail "misspelt option: ${out}"; fi
reset_machine
net --dry-run --password="${QUOTED_PASSWORD}" > "${WORK}/dry-quote.txt" 2>&1 && pass "a password with a quote and spaces is accepted" || fail "quoted password"
outputs+=("${WORK}/dry-quote.txt")
! grep -qF "s3cret" "${WORK}/dry-quote.txt" && pass "and masked in the shown command" || fail "quoted password shown: $(grep -F s3cret "${WORK}/dry-quote.txt" | head -n 1)"
printf 'rover-ap:%s:802-11-wireless\n' "9b1d0000-0000-4000-8000-00000000000b" >> "${FAKE}/profiles"
refuses "a station profile named rover-ap is left alone" "not an access point" net --password="${PASSWORD}"
[[ -z "$(changing_calls)" ]] && pass "and nothing was changed" || fail "changed after refusing: $(changing_calls | head -n 1)"

# ── Status and uninstall ─────────────────────────────────────────────
echo "Status and uninstall"
reset_machine
before_other="$(cd "${ROOT}" && sha256sum etc/default/rover-stack etc/default/rover-wifi-watchdog etc/NetworkManager/system-connections/PangMi.nmconnection etc/systemd/system/rover-wifi-watchdog.service)"
net --password="${PASSWORD}" --now > "${WORK}/install2.txt" 2>&1 || { fail "install --now"; cat "${WORK}/install2.txt"; }
outputs+=("${WORK}/install2.txt")
grep -q '^systemctl start rover-network.service$' "${FAKE}/calls" && ! grep -q 'nmcli .*connection up' "${FAKE}/calls" \
    && pass "--now starts the service, still no access point from the installer" || fail "--now"
uuid="$(sed -n 's/^ROVER_NET_PROFILE_UUID=//p' "${ROOT}/etc/default/rover-network")"
mkdir -p "${ROOT}/dev/shm/rover_units"
printf 'updated=%s\nmode=auto\nactive=home\nssid=PangMi\n' "$(date +%s)" > "${ROOT}/dev/shm/rover_units/network.state"
net --status > "${WORK}/status.txt" 2>&1 && grep -q 'active: home' "${WORK}/status.txt" && grep -q 'stands down while the rover network is up' "${WORK}/status.txt" \
    && pass "status" || { fail "status"; cat "${WORK}/status.txt"; }
outputs+=("${WORK}/status.txt")
# The rover network is up: uninstalling would cut off whoever is on it.
echo "100 (connected)" > "${FAKE}/state"; echo rover-ap > "${FAKE}/con"; echo "${uuid}" > "${FAKE}/uuid"
: > "${FAKE}/calls"
refuses "uninstall while the rover network is up" "every device on it would lose the rover" net --uninstall
[[ -e "${ROOT}/etc/systemd/system/rover-network.service" && -z "$(changing_calls)" ]] && pass "and nothing was removed" || fail "removed while refusing"
net --uninstall --force > "${WORK}/uninstall.txt" 2>&1 && pass "uninstall --force" || { fail "uninstall --force"; cat "${WORK}/uninstall.txt"; }
outputs+=("${WORK}/uninstall.txt")
[[ "$(grep -c '^nmcli connection delete' "${FAKE}/calls")" == 1 ]] && grep -q "nmcli connection delete uuid ${uuid}\$" "${FAKE}/calls" \
    && pass "deletes only the rover network's profile" || fail "profile deletion: $(grep 'connection delete' "${FAKE}/calls")"
grep -q "^nmcli --wait 30 device connect wlan0$" "${FAKE}/calls" && pass "then connects a known network" || fail "no reconnect"
first_disable="$(grep -n 'systemctl disable --now rover-network.service' "${FAKE}/calls" | head -n 1 | cut -d: -f1)"
first_delete="$(grep -n 'connection delete' "${FAKE}/calls" | head -n 1 | cut -d: -f1)"
[[ -n "${first_disable}" && -n "${first_delete}" ]] && (( first_disable < first_delete )) \
    && pass "the service is stopped before the profile goes" || fail "order of uninstall"
for path in etc/systemd/system/rover-network.service etc/rover-network etc/default/rover-network dev/shm/rover_units/network.state; do
    [[ ! -e "${ROOT}/${path}" ]] && pass "removed /${path}" || fail "left /${path}"
done
after_other="$(cd "${ROOT}" && sha256sum etc/default/rover-stack etc/default/rover-wifi-watchdog etc/NetworkManager/system-connections/PangMi.nmconnection etc/systemd/system/rover-wifi-watchdog.service)"
[[ "${before_other}" == "${after_other}" ]] && grep -q "^PangMi:${PANGMI}:" "${FAKE}/profiles" && grep -q "^aohostels FREE Wifi:${HOSTEL}:" "${FAKE}/profiles" \
    && pass "uninstall removes only what the installer created" || fail "uninstall touched other files or profiles"

# ── The password ─────────────────────────────────────────────────────
echo "Password"
if grep -rlF "${PASSWORD}" "${outputs[@]}" "${ROOT}" 2>/dev/null | grep -q .; then
    fail "the password appears in output or files: $(grep -rlF "${PASSWORD}" "${outputs[@]}" "${ROOT}" | head -n 3 | tr '\n' ' ')"
else
    pass "the password appears in no output and no file"
fi
bad="$(grep -F "${PASSWORD}" "${FAKE}/calls" | grep -vE '^nmcli connection (add|modify) ' || true)"
[[ -z "${bad}" ]] && pass "only the profile command carried it (to nmcli)" || fail "the password went to: ${bad%% *}"
reset_machine
net --password="${QUOTED_PASSWORD}" > "${WORK}/install-quote.txt" 2>&1 || { fail "install with a quoted password"; cat "${WORK}/install-quote.txt"; }
outputs+=("${WORK}/install-quote.txt")
[[ "$(cat "${FAKE}/psk_arg")" == "${QUOTED_PASSWORD}" ]] && ! grep -qF "s3cret" "${WORK}/install-quote.txt" \
    && pass "a password with a quote and spaces reaches nmcli as one argument, unseen" \
    || fail "quoted password install: nmcli got '$(sed 's/s3cret/******/' "${FAKE}/psk_arg")'"

# ── rover-wifi-watchdog ──────────────────────────────────────────────
echo "rover-wifi-watchdog: rule 9, and its reconnect never starts an access point"
WBIN="${WORK}/wbin"
WSTATE="${WORK}/wstate"
mkdir -p "${WBIN}" "${WSTATE}"
# wlan0 disconnected; saved: PangMi (in range), Neighbour (not in range), and
# two access point profiles with newer timestamps than PangMi: rover-ap
# (autoconnect no) and a stranger's hotspot profile with autoconnect.
cat > "${WBIN}/nmcli" <<'EOF'
#!/bin/sh
# Fake nmcli for the watchdog: the state above; every call recorded.
printf 'nmcli %s\n' "$*" >> "${WATCH_DIR:?}/calls"
case "$*" in
    "-t -f DEVICE,STATE device") echo "wlan0:disconnected" ;;
    "radio wifi") echo enabled ;;
    "-t -f SSID device wifi list ifname wlan0") [ -e "${WATCH_DIR}/nothing_in_range" ] || printf 'PangMi\nrover\nHotspot\n' ;;
    "-t -f UUID,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,TIMESTAMP,NAME connection show")
        printf 'u-home:802-11-wireless:yes:0:1795000000:PangMi\n'
        printf 'u-neigh:802-11-wireless:yes:5:1795000500:Neighbour\\: 2nd floor\n'
        printf 'u-ap:802-11-wireless:no:0:1795009999:rover-ap\n'
        printf 'u-hot:802-11-wireless:yes:9:1795009998:Hotspot\n'
        printf 'u-eth:802-3-ethernet:yes:0:1795009999:Wired connection 1\n' ;;
    "-t -f 802-11-wireless.mode,802-11-wireless.ssid connection show uuid u-home") printf '802-11-wireless.mode:infrastructure\n802-11-wireless.ssid:PangMi\n' ;;
    "-t -f 802-11-wireless.mode,802-11-wireless.ssid connection show uuid u-neigh") printf '802-11-wireless.mode:infrastructure\n802-11-wireless.ssid:Neighbour\n' ;;
    "-t -f 802-11-wireless.mode,802-11-wireless.ssid connection show uuid u-ap") printf '802-11-wireless.mode:ap\n802-11-wireless.ssid:rover\n' ;;
    "-t -f 802-11-wireless.mode,802-11-wireless.ssid connection show uuid u-hot") printf '802-11-wireless.mode:ap\n802-11-wireless.ssid:Hotspot\n' ;;
esac
exit 0
EOF
for name in systemctl modprobe; do
    cat > "${WBIN}/${name}" <<EOF
#!/bin/sh
printf '${name} %s\n' "\$*" >> "\${WATCH_DIR:?}/calls"
exit 0
EOF
done
chmod +x "${WBIN}"/*
watch_for() {  # watch_for SECONDS STATE-TEXT [ESCALATE_S]: the watchdog's log; its calls in ${WSTATE}/calls
    : > "${WSTATE}/calls"
    if [[ -n "$2" ]]; then printf '%s\n' "$2" > "${WSTATE}/network.state"; else rm -f "${WSTATE}/network.state"; fi
    WATCH_DIR="${WSTATE}" PATH="${WBIN}:${PATH}" WIFI_WATCHDOG_IFACE=wlan0 WIFI_WATCHDOG_CHECK_S=0.2 \
        WIFI_WATCHDOG_GRACE_S=0 WIFI_WATCHDOG_RETRY_S=0 WIFI_WATCHDOG_NM_RESTART_S="${3:-100000}" \
        WIFI_WATCHDOG_DRIVER_RELOAD_S=100000 WIFI_WATCHDOG_NETWORK_STATE="${WSTATE}/network.state" \
        timeout "$1" bash "${WATCHDOG}" 2>&1 || true
}
reconnects() { grep -c 'connection up' "${WSTATE}/calls" || true; }
now="$(date +%s)"
for active in rover switching; do
    log="$(watch_for 2 "updated=${now}"$'\n'"active=${active}")"
    [[ "$(reconnects)" == 0 ]] && pass "active=${active}: no reconnect" || fail "active=${active}: reconnected $(reconnects) times"
    [[ "$(grep -c 'standing down$' <<< "${log}")" == 1 ]] && pass "active=${active}: said so once" || fail "active=${active}: log: ${log}"
done
for case_text in "updated=$(( now - 60 ))"$'\n'"active=rover" "updated=${now}"$'\n'"active=home" ""; do
    watch_for 2 "${case_text}" > /dev/null
    what="${case_text//$'\n'/ }"
    (( $(reconnects) >= 1 )) && pass "${what:-no state file}: watches as before" || fail "${what:-no state file}: did not reconnect"
done
grep -q '^nmcli --wait 45 connection up uuid u-home ifname wlan0$' "${WSTATE}/calls" \
    && ! grep -qE 'connection up uuid (u-ap|u-hot|u-neigh)' "${WSTATE}/calls" \
    && pass "it brings up the saved station network in range, never an access point profile" \
    || fail "reconnect: $(grep 'connection up' "${WSTATE}/calls" | head -n 1)"
! grep -q 'device connect' "${WSTATE}/calls" && pass "never nmcli device connect (it would pick the access point profile)" || fail "device connect used"
touch "${WSTATE}/nothing_in_range"
log="$(watch_for 2 "")"
[[ "$(reconnects)" == 0 ]] && grep -q 'no saved network in range' <<< "${log}" \
    && pass "nothing in range: nothing brought up, said so" || fail "nothing in range: ${log}"
rm -f "${WSTATE}/nothing_in_range"
! grep -qE '^(systemctl|modprobe) ' "${WSTATE}/calls" && pass "no NetworkManager restart, no driver reload so far" || fail "escalated"
# The time down counts on through a stand-down (the restart comes after it).
held_until=$(( $(date +%s) + 2 ))
(sleep 2.2; printf 'updated=%s\nactive=home\n' "$(date +%s)" > "${WSTATE}/network.state") &
log="$(watch_for 4 "updated=${held_until}"$'\n'"active=switching" 1)"
wait
grep -q 'standing down$' <<< "${log}" && grep -q '^systemctl restart NetworkManager$' "${WSTATE}/calls" \
    && [[ "$(grep -c 'restarting NetworkManager' <<< "${log}")" -ge 1 ]] \
    && pass "a NetworkManager restart due during a stand-down comes right after it" || fail "escalation after a stand-down: ${log}"

echo
if (( failures )); then echo "FAILED: ${failures}"; exit 1; fi
echo "PASSED"
