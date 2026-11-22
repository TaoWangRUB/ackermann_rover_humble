#!/usr/bin/env bash
# Tests for scripts/install_rover_control_center.sh and
# scripts/install_rover_hotspot.sh that change nothing on this machine: both
# run against temporary directories as their root (ROVER_CC_ROOT,
# ROVER_HOTSPOT_ROOT), and the hotspot script reads the machine's state from
# fake files modelled on the rover (Intel 8265, NetworkManager 1.22;
# ROVER_HOTSPOT_FAKE_DIR). No sudo, docker, systemctl, nmcli or iw command runs.
#
# Usage: scripts/tests/rover_cc/test_installers.sh      (exit 0 = all passed)
#
# "check && pass || fail" throughout: pass only prints, so fail runs exactly
# when the check failed.
# shellcheck disable=SC2015
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
CC="${REPO_DIR}/scripts/install_rover_control_center.sh"
AP="${REPO_DIR}/scripts/install_rover_hotspot.sh"
WORK="$(mktemp -d)"
trap 'rm -rf "${WORK}"' EXIT
PASSWORD="Correct-Horse-42"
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
for f in "${CC}" "${AP}" "${SCRIPT_DIR}/test_bridge.sh" "$0"; do
    expect "bash -n $(basename "${f}")" bash -n "${f}"
done
if command -v shellcheck >/dev/null; then
    expect "shellcheck (both installers, both tests)" shellcheck -x "${CC}" "${AP}" "${SCRIPT_DIR}/test_bridge.sh" "$0"
fi

# ── Control Center installer ─────────────────────────────────────────
echo "Control Center installer"
CC_ROOT="${WORK}/cc"
mkdir -p "${CC_ROOT}/etc/default"
cat > "${CC_ROOT}/etc/default/rover-stack" <<'EOF'
# Settings for the rover systemd units (written by scripts/install_rover_service.sh).
ROVER_BROKER_HOST=100.124.173.51
ROVER_STACK_ARGS="--t265-odom --nav2 --with-telemetry --broker-host=100.124.173.51"
ROVER_STACK_START_DELAY_S=20
ROVER_BENCH_MODE=true
EOF
cc() { ROVER_CC_ROOT="${CC_ROOT}" ROVER_CC_TAILNET_IP=100.86.179.22 "${CC}" "$@"; }

before="$(tree_sum "${CC_ROOT}")"
cc --dry-run --now --mirror-host=100.124.173.51 > "${WORK}/cc-dry.txt" 2>&1 && pass "dry run succeeds" || fail "dry run"
[[ "$(tree_sum "${CC_ROOT}")" == "${before}" ]] && pass "dry run writes nothing" || fail "dry run wrote files"
grep -q 'would write /etc/rover-control-center/mosquitto.conf' "${WORK}/cc-dry.txt" && pass "dry run shows the files" || fail "dry run shows the files"
grep -q 'would run: .*systemctl restart rover-control-center.service' "${WORK}/cc-dry.txt" && pass "dry run shows the commands" || fail "dry run shows the commands"

cc --mirror-host=100.124.173.51 > "${WORK}/cc-1.txt" 2>&1
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack" \
    && pass "no switch while the local broker is not running" || fail "switched without a running broker"
conf="${CC_ROOT}/etc/rover-control-center/mosquitto.conf"
[[ "$(grep -c '^listener' "${conf}")" == 1 ]] && grep -q '^listener 1883 127.0.0.1$' "${conf}" \
    && pass "broker listens on 127.0.0.1:1883 only" || fail "broker listeners"
grep -q '^topic rover/cmd/# ' "${conf}" && fail "bridge must not take rover/cmd/# in" || pass "command topics named one by one"
grep -q '^cleansession true$' "${conf}" && grep -q '^local_cleansession true$' "${conf}" \
    && pass "clean sessions on both ends" || fail "clean sessions"
[[ "$(grep -c '^topic .* in ' "${conf}")" == 11 && "$(grep -c '^topic .* out ' "${conf}")" == 3 ]] \
    && pass "11 topics in, 3 out" || fail "topic counts"
if command -v python3 >/dev/null && python3 -c 'import yaml' 2>/dev/null; then
    hosts="$(cd "${REPO_DIR}/control_center" && python3 -c '
import sys, yaml
from cc.dashboard_server import listen_hosts
print(",".join(listen_hosts(yaml.safe_load(open(sys.argv[1]))["dashboard"])))' \
        "${CC_ROOT}/etc/rover-control-center/control_center.yaml" 2>/dev/null || true)"
    [[ "${hosts}" == "127.0.0.1,100.86.179.22,10.43.0.1" ]] \
        && pass "page addresses as the Control Center reads them: ${hosts}" || fail "page addresses: '${hosts}'"
fi

cc --now --mirror-host=100.124.173.51 > "${WORK}/cc-2.txt" 2>&1
grep -q '^ROVER_BROKER_HOST=127.0.0.1$' "${CC_ROOT}/etc/default/rover-stack" \
    && grep -q -- '--broker-host=127.0.0.1"$' "${CC_ROOT}/etc/default/rover-stack" \
    && pass "--now switches both values" || fail "--now switch"
grep -q '^ROVER_BENCH_MODE=true$' "${CC_ROOT}/etc/default/rover-stack" && pass "other settings kept" || fail "other settings lost"
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack.before-rover-cc" \
    && pass "backup holds the previous broker" || fail "backup"
cc --now --mirror-host=100.124.173.51 > "${WORK}/cc-3.txt" 2>&1
! grep -qE '^  (writing|updating) ' "${WORK}/cc-3.txt" && pass "a re-run changes nothing" || fail "re-run changed files"
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack.before-rover-cc" \
    && pass "a re-run keeps the original backup" || fail "re-run overwrote the backup"
cc --uninstall --now > "${WORK}/cc-4.txt" 2>&1
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack" \
    && grep -q -- '--broker-host=100.124.173.51"$' "${CC_ROOT}/etc/default/rover-stack" \
    && pass "--uninstall restores both values" || fail "uninstall restore"
[[ ! -e "${CC_ROOT}/etc/systemd/system/rover-control-center.service" && ! -e "${CC_ROOT}/etc/sysctl.d/60-rover-control-center.conf" ]] \
    && pass "--uninstall --now removes the unit and the sysctl file" || fail "uninstall leftovers"

refuses "page on 0.0.0.0" "every address" cc --dry-run --page-hosts=0.0.0.0
refuses "page on a name" "not an IP address" cc --dry-run --page-hosts=rover.local
refuses "mirror to itself" "own broker" cc --dry-run --mirror-host=127.0.0.1
refuses "bad retention" "retention" cc --dry-run --retention=forever
joined="$(ip -4 -o addr show 2>/dev/null | awk '$2 ~ /^(wl|en|eth)/ { split($4, a, "/"); print a[1]; exit }')"
if [[ -n "${joined}" ]]; then
    refuses "page on a joined network's address (${joined})" "a network the rover joins" cc --dry-run --page-hosts="${joined}"
fi

# ── Hotspot installer ────────────────────────────────────────────────
echo "Hotspot installer"
FAKE="${WORK}/fake"
AP_ROOT="${WORK}/ap"
mkdir -p "${FAKE}" "${AP_ROOT}/etc/default"
# The rover as measured on 2026-11-22 (iw 5.x output format).
echo "nmcli tool, version 1.22.10" > "${FAKE}/nm_version"
echo "running" > "${FAKE}/nm_running"
printf 'wlan0:wifi:connected:PangMi\\:5G\nl4tbr0:bridge:unmanaged:\nlo:loopback:unmanaged:\n' > "${FAKE}/devices"
touch "${FAKE}/iface_wlan0"
echo "phy0" > "${FAKE}/phy"
echo "a0:c5:89:12:34:56" > "${FAKE}/perm_mac"
echo "a0:c5:89:12:34:56" > "${FAKE}/mac_wlan0"
echo "yes" > "${FAKE}/nm_ap"
printf '1: lo    inet 127.0.0.1/8 scope host lo\n3: wlan0    inet 192.168.0.248/24 brd 192.168.0.255 scope global dynamic wlan0\n5: tailscale0    inet 100.86.179.22/32 scope global tailscale0\n' > "${FAKE}/ipv4_addrs"
echo "PangMi_5G:5f6a1c2e-0000-4000-8000-000000000001:802-11-wireless:wlan0" > "${FAKE}/connections"
printf 'Interface wlan0\n\tifindex 3\n\taddr a0:c5:89:12:34:56\n\tssid PangMi\n\ttype managed\n\twiphy 0\n\tchannel 140 (5700 MHz), width: 80 MHz, center1: 5690 MHz\n' > "${FAKE}/iw_wlan0"
echo "inactive" > "${FAKE}/unit_rover-hotspot-rollback.timer"
{
    printf 'Wiphy phy0\n\tmax # scan SSIDs: 20\n\tBand 1:\n\t\tFrequencies:\n'
    for ch in 1 2 3 4 5 6 7 8 9 10 11; do printf '\t\t\t* %d MHz [%d] (22.0 dBm)\n' $(( 2407 + 5 * ch )) "${ch}"; done
    printf '\t\t\t* 2467 MHz [12] (22.0 dBm) (no IR)\n\t\t\t* 2472 MHz [13] (22.0 dBm) (no IR)\n'
    printf '\tBand 2:\n\t\tFrequencies:\n\t\t\t* 5180 MHz [36] (22.0 dBm) (no IR)\n\t\t\t* 5700 MHz [140] (22.0 dBm) (no IR, radar detection)\n'
    printf '\tSupported interface modes:\n\t\t * IBSS\n\t\t * managed\n\t\t * AP\n\t\t * AP/VLAN\n\t\t * monitor\n\t\t * P2P-client\n\t\t * P2P-GO\n\t\t * P2P-device\n'
    printf '\tvalid interface combinations:\n\t\t * #{ managed } <= 1, #{ AP, P2P-client, P2P-GO } <= 1, #{ P2P-device } <= 1,\n\t\t   total <= 3, #channels <= 2\n'
    printf '\tHT Capability overrides:\n\t\t * MCS: ff ff ff ff ff ff ff ff ff ff\n'
} > "${FAKE}/phy_info"
cat > "${AP_ROOT}/etc/default/rover-wifi-watchdog" <<'EOF'
# Settings for rover-wifi-watchdog.service (written by scripts/install_wifi_watchdog.sh).
#WIFI_WATCHDOG_IFACE=wlan0            # default: the first WiFi device NetworkManager lists
#WIFI_WATCHDOG_CHECK_S=15             # poll interval
EOF
ap() { ROVER_HOTSPOT_ROOT="${AP_ROOT}" ROVER_HOTSPOT_FAKE_DIR="${FAKE}" "${AP}" "$@"; }

before="$(tree_sum "${AP_ROOT}")"
ap --trial --dry-run --password="${PASSWORD}" > "${WORK}/ap-dry.txt" 2>&1 && pass "trial dry run succeeds" || { fail "trial dry run"; cat "${WORK}/ap-dry.txt"; }
[[ "$(tree_sum "${AP_ROOT}")" == "${before}" ]] && pass "trial dry run writes nothing" || fail "trial dry run wrote files"
grep -q 'systemd-run --collect --unit=rover-hotspot-rollback .*--on-active=180s' "${WORK}/ap-dry.txt" \
    && pass "removal scheduled with systemd-run --on-active=180s" || fail "removal scheduling"
first_change="$(grep -n 'would run:' "${WORK}/ap-dry.txt" | grep -v 'reset-failed' | head -n 1)"
[[ "${first_change}" == *systemd-run* ]] && pass "the removal is scheduled before anything else changes" || fail "first change is: ${first_change}"
grep -q 'interface add ap0 type __ap addr a2:c5:89:12:34:56' "${WORK}/ap-dry.txt" \
    && pass "ap0 gets its own locally administered MAC (a2:...)" || fail "ap0 MAC"
grep -q 'connection add save no .*802-11-wireless.mode ap .*802-11-wireless.band bg .*ipv4.method shared ipv4.addresses 10.43.0.1/24' "${WORK}/ap-dry.txt" \
    && pass "in-memory AP profile, bg, shared, 10.43.0.1/24" || fail "profile command"
grep -q '802-11-wireless-security.psk \*\*\*\*\*\*\*\*' "${WORK}/ap-dry.txt" && pass "password masked in the shown command" || fail "password not masked"
grep -q "wlan0" "${WORK}/ap-dry.txt" && ! grep -qE 'connection (modify|delete|down).*PangMi' "${WORK}/ap-dry.txt" \
    && pass "the station's profile is never touched" || fail "station profile touched"
grep -q 'time-shares two channels' "${WORK}/ap-dry.txt" && pass "warns about two channels (station on 5 GHz)" || fail "two-channel note"
grep -q 'wlan0 connected to "PangMi:5G"' "${WORK}/ap-dry.txt" && pass "station name with a colon read correctly" || fail "station name parsing"

refuses "password shorter than 8" "8 to 63" ap --trial --dry-run --password=short1
refuses "channel 13 (no IR here)" "does not allow an access point" ap --trial --dry-run --password="${PASSWORD}" --channel=13
refuses "channel 14" "1 to 13" ap --trial --dry-run --password="${PASSWORD}" --channel=14
refuses "trial of 10 s" "60 to 3600" ap --trial=10 --dry-run --password="${PASSWORD}"
refuses "confirm without a trial" "no trial is running" ap --confirm --dry-run
cp "${FAKE}/phy_info" "${WORK}/phy_info.good"
sed -i 's/#{ managed } <= 1, #{ AP, P2P-client, P2P-GO } <= 1/#{ managed, AP } <= 1/' "${FAKE}/phy_info"
refuses "card that cannot run station and AP together" "cannot run a station and an access point" ap --trial --dry-run --password="${PASSWORD}"
cp "${WORK}/phy_info.good" "${FAKE}/phy_info"
touch "${FAKE}/iface_ap0"
refuses "ap0 already there" "exists already" ap --trial --dry-run --password="${PASSWORD}"
rm "${FAKE}/iface_ap0"

ap --trial --password="${PASSWORD}" > "${WORK}/ap-trial.txt" 2>&1 && pass "trial in the test root" || { fail "trial in the test root"; cat "${WORK}/ap-trial.txt"; }
for f in rollback.sh guard.sh; do
    expect "generated ${f}: sh -n" sh -n "${AP_ROOT}/run/rover-hotspot/${f}"
    if command -v shellcheck >/dev/null; then expect "generated ${f}: shellcheck" shellcheck -s sh "${AP_ROOT}/run/rover-hotspot/${f}"; fi
done
grep -q 'nmcli connection delete uuid ' "${AP_ROOT}/run/rover-hotspot/rollback.sh" && ! grep -q 'PangMi\|wlan0 del' "${AP_ROOT}/run/rover-hotspot/rollback.sh" \
    && pass "rollback removes only the trial profile and ap0" || fail "rollback content"
ap --confirm --dry-run > "${WORK}/ap-confirm-dry.txt" 2>&1 && pass "confirm dry run" || { fail "confirm dry run"; cat "${WORK}/ap-confirm-dry.txt"; }
grep -q "systemctl stop rover-hotspot-rollback.timer" "${WORK}/ap-confirm-dry.txt" \
    && pass "confirm cancels the removal first" || fail "confirm cancel"
ap --confirm > "${WORK}/ap-confirm.txt" 2>&1 && pass "confirm in the test root" || { fail "confirm in the test root"; cat "${WORK}/ap-confirm.txt"; }
unit="${AP_ROOT}/etc/systemd/system/rover-wifi-ap-iface.service"
grep -q '^BindsTo=sys-subsystem-net-devices-wlan0.device$' "${unit}" && grep -q '^WantedBy=sys-subsystem-net-devices-wlan0.device$' "${unit}" \
    && pass "unit bound to and wanted by the wlan0 device" || fail "unit device binding"
grep -q 'interface add ap0 type __ap addr a2:c5:89:12:34:56' "${unit}" && ! grep -q '@' "${unit}" \
    && pass "unit fully rendered" || fail "unit rendering"
grep -q '^WIFI_WATCHDOG_IFACE=wlan0$' "${AP_ROOT}/etc/default/rover-wifi-watchdog" \
    && pass "watchdog pinned to wlan0" || fail "watchdog pin"
[[ ! -e "${AP_ROOT}/run/rover-hotspot" ]] && pass "confirm removes the trial files (no rollback possible afterwards)" || fail "trial files left"
ap --status > "${WORK}/ap-status.txt" 2>&1 && pass "status" || fail "status"
ap --uninstall > "${WORK}/ap-uninstall.txt" 2>&1 && pass "uninstall in the test root" || fail "uninstall"
[[ ! -e "${unit}" && ! -e "${AP_ROOT}/etc/default/rover-hotspot" ]] && pass "uninstall removes unit and state" || fail "uninstall leftovers"
! grep -q 'WIFI_WATCHDOG_IFACE=wlan0$' "${AP_ROOT}/etc/default/rover-wifi-watchdog" \
    && grep -q '^#WIFI_WATCHDOG_CHECK_S=15' "${AP_ROOT}/etc/default/rover-wifi-watchdog" \
    && pass "uninstall removes only its own watchdog line" || fail "watchdog unpin"
if grep -rqF "${PASSWORD}" "${WORK}"/ap-*.txt "${AP_ROOT}"; then fail "the password appears in output or files"; else pass "the password appears in no output and no file"; fi

echo
if (( failures )); then echo "FAILED: ${failures}"; exit 1; fi
echo "PASSED"
