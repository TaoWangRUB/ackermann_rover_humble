#!/usr/bin/env bash
# Tests for scripts/install_rover_control_center.sh that change nothing on
# this machine: it runs against a temporary directory as its root
# (ROVER_CC_ROOT). No sudo, docker or systemctl command runs. The rover's own
# Wi-Fi network has its own tests: scripts/tests/rover_net.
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
WORK="$(mktemp -d)"
trap 'rm -rf "${WORK}"' EXIT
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
for f in "${CC}" "${SCRIPT_DIR}/test_bridge.sh" "$0"; do
    expect "bash -n $(basename "${f}")" bash -n "${f}"
done
if command -v shellcheck >/dev/null; then
    expect "shellcheck (installer, both tests)" shellcheck -x "${CC}" "${SCRIPT_DIR}/test_bridge.sh" "$0"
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
[[ "$(grep -c '^topic .* in ' "${conf}")" == 12 && "$(grep -c '^topic .* out ' "${conf}")" == 3 ]] \
    && pass "12 topics in, 3 out" || fail "topic counts"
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

echo
if (( failures )); then echo "FAILED: ${failures}"; exit 1; fi
echo "PASSED"
