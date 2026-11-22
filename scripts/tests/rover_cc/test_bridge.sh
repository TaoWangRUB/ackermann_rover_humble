#!/usr/bin/env bash
# Test the mirror bridge that scripts/install_rover_control_center.sh writes:
# two scratch brokers (eclipse-mosquitto:2, host network) on 127.0.0.1:1885
# ("rover", with the generated configuration) and 127.0.0.1:1886 ("home", a
# plain broker). Proves that telemetry and ACKs go out, every command topic
# comes in, nothing goes the other way, and nothing echoes back. Before that,
# checks that every command topic the Control Center publishes
# (control_center/cc/cmd_gateway.py) is one the bridge takes in.
#
# Runs on a development machine with Docker; touches nothing else (the
# installer runs with ROVER_CC_ROOT, a temporary directory). The only change
# to the generated mosquitto.conf is the listener port (1885 instead of 1883),
# so it does not collide with a broker on the machine.
#
# Usage: scripts/tests/rover_cc/test_bridge.sh      (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
INSTALLER="${REPO_DIR}/scripts/install_rover_control_center.sh"
IMAGE="eclipse-mosquitto:2"
ROVER_PORT=1885
HOME_PORT=1886
ROVER_CT="rcc-bridgetest-rover"
HOME_CT="rcc-bridgetest-home"
LISTEN_S=12

# Topics as the installer lists them (kept in sync by reading its arrays: from
# the line NAME=( to the line that closes it, which may be the same line).
array_topics() {
    awk -v name="$1" '$0 ~ "^" name "=\\(" { on = 1 } on { print } on && /\)/ { exit }' "${INSTALLER}" \
        | grep -o '"rover/[^ "]*' | tr -d '"'
}
mapfile -t OUT_TOPICS < <(array_topics OUT_TOPICS)
mapfile -t IN_TOPICS < <(array_topics IN_TOPICS)
(( ${#OUT_TOPICS[@]} > 0 && ${#IN_TOPICS[@]} > 0 )) || { echo "could not read the topic lists from ${INSTALLER}"; exit 1; }

# A command topic the Control Center publishes but the bridge does not take in
# is a command a Control Center at home cannot send, and the traffic checks
# below would not notice: they test the installer's list against itself.
GATEWAY="${REPO_DIR}/control_center/cc/cmd_gateway.py"
mapfile -t CC_TOPICS < <(awk '/^TOPIC_MAP = \{/ { on = 1; next } on && /^\}/ { exit } on' "${GATEWAY}" \
    | grep -o '"rover/cmd/[^"]*"' | tr -d '"')
(( ${#CC_TOPICS[@]} > 0 )) || { echo "could not read TOPIC_MAP from ${GATEWAY}"; exit 1; }
missing=()
for topic in "${CC_TOPICS[@]}"; do
    [[ " ${IN_TOPICS[*]} " == *" ${topic} "* ]] || missing+=("${topic}")
done
if (( ${#missing[@]} > 0 )); then
    echo "FAIL: the Control Center publishes ${missing[*]}, which the bridge does not take in (IN_TOPICS in ${INSTALLER})"
    exit 1
fi
echo "Every command topic the Control Center publishes (${#CC_TOPICS[@]}, cmd_gateway.py) is in the bridge's in list."

# A concrete topic for a pattern (rover/health/# -> two real ones).
concrete() { if [[ "$1" == */# ]]; then echo "${1%#}overall ${1%#}px4_hw"; else echo "$1"; fi; }

WORK="$(mktemp -d)"
cleanup() {
    docker rm -f "${ROVER_CT}" "${HOME_CT}" >/dev/null 2>&1 || true
    rm -rf "${WORK}"
}
trap cleanup EXIT

for port in "${ROVER_PORT}" "${HOME_PORT}"; do
    if ss -Hltn "sport = :${port}" | grep -q .; then echo "port ${port} is in use; stop that first"; exit 1; fi
done
docker image inspect "${IMAGE}" >/dev/null 2>&1 || { echo "${IMAGE} is not present locally (docker pull ${IMAGE})"; exit 1; }

# ── Configuration from the installer ─────────────────────────────────
ROVER_CC_ROOT="${WORK}/root" "${INSTALLER}" --no-switch --page-hosts=127.0.0.1 \
    --mirror-host="127.0.0.1:${HOME_PORT}" > "${WORK}/installer.log" 2>&1 \
    || { cat "${WORK}/installer.log"; exit 1; }
generated="${WORK}/root/etc/rover-control-center/mosquitto.conf"
sed "s/^listener 1883 127.0.0.1\$/listener ${ROVER_PORT} 127.0.0.1/" "${generated}" > "${WORK}/rover.conf"
changed="$(diff "${generated}" "${WORK}/rover.conf" | grep -c '^[<>]' || true)"
[[ "${changed}" == 2 ]] || { echo "expected exactly one changed line (the listener), got ${changed}"; exit 1; }
printf 'listener %s 127.0.0.1\nallow_anonymous true\npersistence false\nlog_dest stdout\n' "${HOME_PORT}" > "${WORK}/home.conf"
chmod 644 "${WORK}/rover.conf" "${WORK}/home.conf"

echo "Bridge section under test:"
sed -n '/^connection /,$p' "${WORK}/rover.conf" | grep -v '^#' | sed 's/^/  /'

docker run -d --name "${HOME_CT}" --network host -v "${WORK}/home.conf:/mosquitto/config/mosquitto.conf:ro" "${IMAGE}" >/dev/null
docker run -d --name "${ROVER_CT}" --network host -v "${WORK}/rover.conf:/mosquitto/config/mosquitto.conf:ro" "${IMAGE}" >/dev/null

state=""
for _ in {1..20}; do
    state="$(docker exec "${ROVER_CT}" mosquitto_sub -p "${ROVER_PORT}" -t '$SYS/broker/connection/+/state' -C 1 -W 2 2>/dev/null || true)"
    [[ "${state}" == 1 ]] && break
    sleep 1
done
[[ "${state}" == 1 ]] || { echo "bridge did not connect"; docker logs "${ROVER_CT}"; exit 1; }
echo "Bridge connected (\$SYS/broker/connection/.../state = 1)."

# ── Traffic ──────────────────────────────────────────────────────────
# One subscriber on each broker sees everything under rover/ for LISTEN_S s.
docker exec "${ROVER_CT}" mosquitto_sub -p "${ROVER_PORT}" -t 'rover/#' -v -W "${LISTEN_S}" > "${WORK}/rover.seen" 2>/dev/null &
rover_sub=$!
docker exec "${HOME_CT}" mosquitto_sub -p "${HOME_PORT}" -t 'rover/#' -v -W "${LISTEN_S}" > "${WORK}/home.seen" 2>/dev/null &
home_sub=$!
sleep 1.5

pub() { docker exec "$1" mosquitto_pub -p "$2" -q 1 -t "$3" -m "$4"; }
for pattern in "${OUT_TOPICS[@]}"; do
    for topic in $(concrete "${pattern}"); do
        pub "${ROVER_CT}" "${ROVER_PORT}" "${topic}" "rover-sent"   # must reach home, once
        pub "${HOME_CT}" "${HOME_PORT}" "${topic}" "home-sent"      # must stay at home
    done
done
for topic in "${IN_TOPICS[@]}"; do
    pub "${HOME_CT}" "${HOME_PORT}" "${topic}" "home-sent"          # must reach the rover, once
    pub "${ROVER_CT}" "${ROVER_PORT}" "${topic}" "rover-sent"       # must stay on the rover
done
wait "${rover_sub}" "${home_sub}" || true

# ── Checks ───────────────────────────────────────────────────────────
count() { grep -cxF "$2 $3" "$1" || true; }   # count FILE TOPIC PAYLOAD
fail=0
check() {  # check TOPIC PAYLOAD EXPECTED_ROVER EXPECTED_HOME WHAT
    local r h verdict="ok"
    r="$(count "${WORK}/rover.seen" "$1" "$2")"
    h="$(count "${WORK}/home.seen" "$1" "$2")"
    if [[ "${r}" != "$3" || "${h}" != "$4" ]]; then verdict="FAIL"; fail=1; fi
    printf '  %-4s %-28s %-10s rover %s (want %s)  home %s (want %s)  %s\n' "${verdict}" "$1" "$2" "${r}" "$3" "${h}" "$4" "$5"
}
echo "Results (a count of 2 would be an echo or a loop):"
for pattern in "${OUT_TOPICS[@]}"; do
    for topic in $(concrete "${pattern}"); do
        check "${topic}" rover-sent 1 1 "out"
        check "${topic}" home-sent 0 1 "not in"
    done
done
for topic in "${IN_TOPICS[@]}"; do
    check "${topic}" home-sent 1 1 "in"
    check "${topic}" rover-sent 1 0 "not out"
done
unexpected="$(cat "${WORK}/rover.seen" "${WORK}/home.seen" | grep -cvE ' (rover-sent|home-sent)$' || true)"
[[ "${unexpected}" == 0 ]] || { echo "  FAIL: ${unexpected} unexpected message(s)"; fail=1; }

if (( fail )); then echo "FAILED"; docker logs "${ROVER_CT}" 2>&1 | tail -20; exit 1; fi
echo "Passed: ${#IN_TOPICS[@]} command topics in, ${#OUT_TOPICS[@]} telemetry/ACK patterns out, no reverse flow, no echo."

# ── A command given while the link is down is not delivered later ────
# The rover does not check the age of a command, so the bridge must not let
# one through that was published while it was disconnected (clean sessions).
# Order: rover broker stopped (bridge gone), command published at home, home
# paused so the bridge's reconnect waits, rover started with a subscriber in
# place, home resumed, bridge reconnects; then a fresh command proves the link.
echo
echo "Link-down check:"
docker stop "${ROVER_CT}" >/dev/null
docker exec "${HOME_CT}" mosquitto_pub -p "${HOME_PORT}" -q 2 -t rover/cmd/arm -m "sent-while-link-down"
docker pause "${HOME_CT}" >/dev/null
docker start "${ROVER_CT}" >/dev/null
for _ in {1..20}; do
    docker exec "${ROVER_CT}" mosquitto_sub -p "${ROVER_PORT}" -t '$SYS/broker/version' -C 1 -W 1 >/dev/null 2>&1 && break
    sleep 0.5
done
docker exec "${ROVER_CT}" mosquitto_sub -p "${ROVER_PORT}" -t 'rover/#' -v -W 20 > "${WORK}/rover.after" 2>/dev/null &
rover_sub=$!
sleep 1.5
docker unpause "${HOME_CT}" >/dev/null
state=""
for _ in {1..30}; do
    state="$(docker exec "${ROVER_CT}" mosquitto_sub -p "${ROVER_PORT}" -t '$SYS/broker/connection/+/state' -C 1 -W 2 2>/dev/null || true)"
    [[ "${state}" == 1 ]] && break
    sleep 0.5
done
[[ "${state}" == 1 ]] || { echo "  FAIL: bridge did not reconnect"; docker logs "${ROVER_CT}" | tail -20; exit 1; }
sleep 1
docker exec "${HOME_CT}" mosquitto_pub -p "${HOME_PORT}" -q 2 -t rover/cmd/arm -m "sent-after-reconnect"
wait "${rover_sub}" || true
late="$(count "${WORK}/rover.after" rover/cmd/arm sent-while-link-down)"
fresh="$(count "${WORK}/rover.after" rover/cmd/arm sent-after-reconnect)"
printf '  command sent while the link was down: delivered %s time(s) after reconnect (want 0)\n' "${late}"
printf '  command sent after the reconnect:     delivered %s time(s) (want 1)\n' "${fresh}"
[[ "${late}" == 0 && "${fresh}" == 1 ]] || { echo "FAILED"; exit 1; }
echo "  bridge connect seen by the home broker: $(docker logs "${HOME_CT}" 2>&1 | grep -o 'as rover-bridge[^ ]* ([^)]*)' | tail -n 1)"
echo "PASSED"
