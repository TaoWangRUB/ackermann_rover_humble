#!/usr/bin/env bash
# Run the Control Center stack (MQTT broker, InfluxDB, the page) on the rover
# itself, so the rover can be operated with nothing but the rover and a phone
# or laptop; optionally mirror it to a second Control Center (at home) while
# that one is reachable. Design: openspec/changes/add-appliance-mode/design.md, D5.
#
# What it does:
#   1. Generates the configuration in /etc/rover-control-center (the tracked
#      files in control_center/config stay as they are):
#        mosquitto.conf       broker on 127.0.0.1:1883 only; with --mirror-host
#                             a bridge to the broker of the second Control Center
#        control_center.yaml  the page on the --page-hosts addresses, port 8080
#        stack.env            InfluxDB retention, for docker compose
#   2. Sets net.ipv4.ip_nonlocal_bind=1 (/etc/sysctl.d/60-rover-control-center.conf).
#   3. Builds the image rover-control-center:prebuilt on this machine from
#      control_center/Dockerfile.prebuilt, and pulls eclipse-mosquitto:2 and
#      influxdb:2 once if they are missing.
#   4. Installs and enables rover-control-center.service (starts at boot).
#   5. Points the rover's units at the local broker: ROVER_BROKER_HOST=127.0.0.1
#      and --broker-host=127.0.0.1 inside ROVER_STACK_ARGS in
#      /etc/default/rover-stack (only those two values; the file as it was is
#      kept in /etc/default/rover-stack.before-rover-cc). This is done only
#      while the local broker answers, so the rover is never pointed at a
#      broker that is not running: on a first install that needs --now.
#
# Security: the page can arm and drive the rover and has no login. It listens
# on localhost, the tailnet address and the rover's own Wi-Fi address
# (10.43.0.1, scripts/install_rover_network.sh), never on an address of a
# network the rover merely joined. The broker and InfluxDB listen on localhost
# only. The mirror bridge connects out; it opens no port on the rover.
#
# Usage (on the rover, as the workspace user; it calls sudo itself, or run it
# with sudo from that user's shell, e.g. `sudo -S ./scripts/install_rover_control_center.sh ...`):
#   ./scripts/install_rover_control_center.sh --dry-run [options]  # show every file and command, change nothing
#   ./scripts/install_rover_control_center.sh [options]            # install; the stack starts at the next boot
#   ./scripts/install_rover_control_center.sh --now [options]      # ... start it now and switch the rover units
#   ./scripts/install_rover_control_center.sh --status             # what runs, where it listens, the mirror
#   ./scripts/install_rover_control_center.sh --uninstall [--now]  # previous broker host back, stack disabled
#                                                                  # (--now: stopped and removed at once)
# Options:
#   --mirror-host=HOST[:PORT]  bridge to the broker of a second Control Center,
#                              port 1883 if not given (e.g. 100.124.173.51)
#   --page-hosts=A,B,...       IP addresses the page listens on (default: 127.0.0.1,
#                              the tailnet address, 10.43.0.1); 127.0.0.1 is always
#                              included: the rover's own units use it
#   --retention=DURATION       InfluxDB history on the rover, e.g. 14d (default), 4w, 72h
#   --no-switch                leave the rover units on the broker they use now
#
# Re-runnable: every run writes the configuration from its own options (a run
# without --mirror-host removes the bridge) and shows what changed.
# Run --now and --uninstall --now with the rover disarmed: they restart
# rover-monitor, which carries the commands from the page to the rover.
#
# Test seam: ROVER_CC_ROOT=DIR writes every file below DIR instead of / and runs
# no system command (sudo, docker, systemctl, sysctl); with --now it assumes the
# stack started. ROVER_CC_TAILNET_IP=ADDR replaces the detected tailnet address.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CC_DIR="${REPO_DIR}/control_center"
UNIT_TEMPLATE="${SCRIPT_DIR}/systemd/rover-control-center.service.in"
UNIT_NAME="rover-control-center.service"
PROJECT="rover-control-center"            # compose project (name: in docker-compose.rover.yaml)
IMAGE="rover-control-center:prebuilt"
UPSTREAM_IMAGES=(eclipse-mosquitto:2 influxdb:2)
LOCAL_BROKER="127.0.0.1"
BROKER_PORT=1883
AP_ADDRESS="10.43.0.1"                    # the rover's own Wi-Fi network (install_rover_network.sh)
DEFAULT_RETENTION="14d"
ROVER_UNITS=(rover-monitor.service rover-px4-hw-monitor.service)   # read ROVER_BROKER_HOST

# Paths on the target system; written below ROVER_CC_ROOT when that is set.
CONFIG_DIR="/etc/rover-control-center"
DEFAULTS_PATH="/etc/default/rover-stack"
BACKUP_PATH="/etc/default/rover-stack.before-rover-cc"
SYSCTL_PATH="/etc/sysctl.d/60-rover-control-center.conf"
SYSCTL_PREVIOUS="${CONFIG_DIR}/sysctl.previous"
UNIT_PATH="/etc/systemd/system/${UNIT_NAME}"

# Topics of the mirror bridge. Out: what the rover publishes for a Control
# Center (rover_monitor's telemetry_publisher.cpp, scripts/px4_hw_monitor.py).
# In: every topic rover_monitor subscribes to for commands (the same file;
# control_center/cc/cmd_gateway.py publishes them). A new command topic must
# be added here, or a Control Center at home cannot send it. "TOPIC QOS".
OUT_TOPICS=("rover/health/# 0" "rover/alerts 1" "rover/cmd/ack 1")
IN_TOPICS=("rover/cmd/goal 2" "rover/cmd/arm 2" "rover/cmd/disarm 2"
           "rover/cmd/mode 2" "rover/cmd/estop 2" "rover/cmd/cancel_goal 2"
           "rover/cmd/drive 0" "rover/cmd/record 2" "rover/cmd/register_mode 2"
           "rover/cmd/unregister_mode 2" "rover/cmd/ekf_origin 2" "rover/cmd/network 2")

ACTION="install"
START_NOW=false
DRY_RUN=false
SWITCH=true
MIRROR_SPEC=""
PAGE_HOSTS_SPEC=""
RETENTION="${DEFAULT_RETENTION}"
for arg in "$@"; do
    case "${arg}" in
        --now)           START_NOW=true ;;
        --dry-run)       DRY_RUN=true ;;
        --uninstall)     ACTION="uninstall" ;;
        --status)        ACTION="status" ;;
        --no-switch)     SWITCH=false ;;
        --mirror-host=*) MIRROR_SPEC="${arg#--mirror-host=}" ;;
        --page-hosts=*)  PAGE_HOSTS_SPEC="${arg#--page-hosts=}" ;;
        --retention=*)   RETENTION="${arg#--retention=}" ;;
        -h|--help)       sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        *) echo "ERROR: unknown argument: ${arg} (see --help)" >&2; exit 1 ;;
    esac
done

ROOT="${ROVER_CC_ROOT:-}"
ROOT="${ROOT%/}"

die()  { echo "ERROR: $*" >&2; exit 1; }
warn() { echo "WARNING: $*" >&2; }
step() { echo; echo "== $*"; }

# ── Who runs what ────────────────────────────────────────────────────
# The stack runs as the workspace user (docker group; on the Xavier the
# compose plugin lives in that user's ~/.docker): the caller, or the user who
# ran sudo. Root is needed for /etc, systemd and sysctl.
if [[ -n "${ROOT}" ]]; then
    SERVICE_USER="$(id -un)"
elif [[ "${EUID}" -eq 0 ]]; then
    if [[ -z "${SUDO_USER:-}" || "${SUDO_USER}" == "root" ]]; then
        die "run as the workspace user, or with sudo from that user's shell."
    fi
    SERVICE_USER="${SUDO_USER}"
else
    SERVICE_USER="$(id -un)"
fi
SERVICE_GROUP="$(id -gn "${SERVICE_USER}")"
DOCKER="$(command -v docker || echo /usr/bin/docker)"

as_root() { if [[ "${EUID}" -eq 0 ]]; then "$@"; else sudo "$@"; fi; }
as_user() { if [[ "${EUID}" -eq 0 ]]; then sudo -u "${SERVICE_USER}" -H "$@"; else "$@"; fi; }

# live: commands may look at (never change) this machine: not in the test seam.
live() { [[ -z "${ROOT}" ]]; }

quote_arg() {  # an argument as one would type it: plain, in single quotes, or escaped
    if [[ "$1" =~ ^[A-Za-z0-9_./:=@%+,-]+$ ]]; then printf '%s' "$1"
    elif [[ "$1" != *"'"* ]]; then printf "'%s'" "$1"
    else printf '%q' "$1"; fi
}
shown() {  # shown root|user CMD...: the command line as it runs, sudo included
    local who="$1" prefix="" arg line=""
    shift
    if [[ "${who}" == root && "${EUID}" -ne 0 ]]; then prefix="sudo "
    elif [[ "${who}" == user && "${EUID}" -eq 0 ]]; then prefix="sudo -u ${SERVICE_USER} -H "; fi
    for arg in "$@"; do line+="$(quote_arg "${arg}") "; done
    printf '%s%s' "${prefix}" "${line% }"
}

# act root|user CMD...: a command that changes something. Printed before it
# runs; --dry-run only prints it, ROVER_CC_ROOT skips it.
act() {
    local who="$1"
    shift
    if [[ "${DRY_RUN}" == true ]]; then echo "  would run: $(shown "${who}" "$@")"; return 0; fi
    if [[ -n "${ROOT}" ]]; then echo "  skipped (ROVER_CC_ROOT is set): $(shown "${who}" "$@")"; return 0; fi
    echo "  + $(shown "${who}" "$@")"
    if [[ "${who}" == root ]]; then as_root "$@"; else as_user "$@"; fi
}

# put_file PATH MODE < CONTENT: write a root-owned file, showing what changes.
# --dry-run prints the whole new file (and the changes against the current one).
put_file() {
    local path="$1" mode="$2" target="${ROOT}$1" tmp state
    tmp="$(mktemp)"
    cat > "${tmp}"
    if [[ ! -e "${target}" ]]; then state="new"
    elif cmp -s "${tmp}" "${target}"; then state="unchanged"
    else state="changed"; fi
    if [[ "${DRY_RUN}" == true ]]; then
        echo "  would write ${path} (${state}, mode ${mode}):"
        sed 's/^/    | /' "${tmp}"
        if [[ "${state}" == changed ]]; then
            echo "    changes against the current file:"
            diff -u --label "${path} (now)" --label "${path} (new)" "${target}" "${tmp}" | sed 's/^/    > /' || true
        fi
        rm -f "${tmp}"
        return 0
    fi
    case "${state}" in
        unchanged) echo "  unchanged: ${path}"; rm -f "${tmp}"; return 0 ;;
        new)       echo "  writing ${path}" ;;
        changed)   echo "  updating ${path}:"
                   diff -u --label "${path} (before)" --label "${path} (after)" "${target}" "${tmp}" | sed 's/^/    > /' || true ;;
    esac
    if [[ -n "${ROOT}" ]]; then
        mkdir -p "$(dirname "${target}")"
        install -m "${mode}" "${tmp}" "${target}"
    else
        as_root install -D -m "${mode}" -o root -g root "${tmp}" "${target}"
    fi
    rm -f "${tmp}"
}

remove_file() {  # remove_file PATH
    local target="${ROOT}$1"
    [[ -e "${target}" ]] || return 0
    if [[ "${DRY_RUN}" == true ]]; then echo "  would remove $1"; return 0; fi
    echo "  removing $1"
    if [[ -n "${ROOT}" ]]; then rm -f "${target}"; else as_root rm -f "${target}"; fi
}

# docker compose for this stack, with the variables the compose files use.
DC=("${DOCKER}" compose -f "${CC_DIR}/docker-compose.yaml" -f "${CC_DIR}/docker-compose.rover.yaml")
dc_env() { echo "ROVER_CC_CONFIG_DIR=${CONFIG_DIR}" "ROVER_CC_INFLUX_RETENTION=${RETENTION}"; }
dc_act()   { local e; read -r -a e <<< "$(dc_env)"; act user env "${e[@]}" "${DC[@]}" "$@"; }
dc_query() { local e; read -r -a e <<< "$(dc_env)"; as_user env "${e[@]}" "${DC[@]}" "$@"; }

# ── Small checks ─────────────────────────────────────────────────────
is_ipv4() {
    local IFS=. part
    [[ "$1" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]] || return 1
    for part in $1; do (( 10#${part} <= 255 )) || return 1; done
}
is_ipv6() { [[ "$1" == *:* && "$1" =~ ^[0-9A-Fa-f:]+$ ]]; }
# The interface that holds ADDRESS on this machine, if any.
iface_of() { ip -o addr show 2>/dev/null | awk -v a="$1" '{ split($4, p, "/"); if (p[1] == a) { print $2; exit } }'; }
is_own_address() {
    case "$1" in localhost|127.*|::1) return 0 ;; esac
    [[ "$1" == "${AP_ADDRESS}" || -n "$(iface_of "$1")" ]]
}
broker_answers() {
    # In the test seam, --now stands for a stack that started.
    if ! live; then [[ "${START_NOW}" == true ]]; return; fi
    (exec 3<>"/dev/tcp/${LOCAL_BROKER}/${BROKER_PORT}") 2>/dev/null
}
stack_running() {
    live || return 1
    [[ -n "$(as_user "${DOCKER}" ps -q --filter "label=com.docker.compose.project=${PROJECT}" 2>/dev/null)" ]]
}
unit_installed() { [[ -e "${ROOT}${UNIT_PATH}" ]]; }

detect_tailnet_ip() {
    if [[ -n "${ROVER_CC_TAILNET_IP:-}" ]]; then echo "${ROVER_CC_TAILNET_IP}"; return; fi
    local addr
    addr="$(ip -4 -o addr show dev tailscale0 2>/dev/null | awk '{ split($4, a, "/"); print a[1]; exit }')"
    if [[ -z "${addr}" ]] && command -v tailscale >/dev/null; then
        addr="$(tailscale ip -4 2>/dev/null | head -n 1 || true)"
    fi
    echo "${addr}"
}

# ── /etc/default/rover-stack ─────────────────────────────────────────
broker_of() {       # broker_of FILE: the value of ROVER_BROKER_HOST
    sed -n 's/^ROVER_BROKER_HOST=//p' "$1" | tail -n 1 | tr -d "\"'"
}
args_broker_of() {  # args_broker_of FILE: the --broker-host= inside ROVER_STACK_ARGS
    sed -n "/^ROVER_STACK_ARGS=/ s/.*--broker-host=\\([^[:space:]\"']*\\).*/\\1/p" "$1" | tail -n 1
}
with_broker() {     # with_broker FILE HOST ARGS_HOST: FILE with exactly those two values replaced
    sed -e "s|^ROVER_BROKER_HOST=.*|ROVER_BROKER_HOST=$2|" \
        -e "/^ROVER_STACK_ARGS=/ s|--broker-host=[^[:space:]\"']*|--broker-host=$3|" "$1"
}
mode_of() { stat -c '%a' "$1" 2>/dev/null || echo 644; }

# ── Generated configuration ──────────────────────────────────────────
gen_mosquitto_conf() {
    local entry
    cat <<EOF
# Generated by scripts/install_rover_control_center.sh. Do not edit: re-run
# the installer, which rewrites this file.
#
# The MQTT broker of the Control Center on the rover. Only programs on the
# rover connect to it (rover_monitor, px4_hw_monitor, the page), so it listens
# on localhost only and needs no password: it is reachable neither from a
# network the rover joins nor from the rover's own Wi-Fi network.
listener ${BROKER_PORT} ${LOCAL_BROKER}
allow_anonymous true
# Nothing here is worth keeping across a restart, and a command must never
# outlive one.
persistence false
log_dest stdout
log_timestamp_format %Y-%m-%dT%H:%M:%S
EOF
    [[ -n "${MIRROR_HOST}" ]] || return 0
    cat <<EOF

# ── Mirror to a second Control Center ───────────────────────────────────
# This broker connects out to the broker at ${MIRROR_HOST}:${MIRROR_PORT} whenever it is
# reachable and retries every 5 to 60 s while it is not. The rover needs
# nothing from it: away from home only this bridge waits.
#
# Out: telemetry and command ACKs, so the Control Center there shows the
# rover and sees the answers to its commands. In: the command topics, so it
# can command the rover as before (same trust as when the rover connected to
# that broker directly).
#
# Why messages cannot loop or echo:
# - The out and in lists have no topic in common: a message that came in is
#   never sent out again, and one that went out never comes back in. The
#   command topics are named one by one because rover/cmd/# would include
#   rover/cmd/ack, which goes out, and would bring every ACK straight back.
# - try_private: the broker there knows this connection is a bridge and does
#   not send back what the bridge itself published to it.
#
# Clean sessions on both ends: no broker keeps messages for the bridge while
# the link is down. A command given there while the rover was unreachable must
# not arrive minutes later when the link returns (the rover does not check the
# age of a command), and alerts from the time away stay in the rover's own
# InfluxDB instead of arriving there as new.
connection mirror
address ${MIRROR_HOST}:${MIRROR_PORT}
remote_clientid ${BRIDGE_CLIENTID}
cleansession true
local_cleansession true
try_private true
start_type automatic
restart_timeout 5 60
# As rover_monitor's own MQTT link (publisher.yaml, tuned for flaky Wi-Fi): a
# dead link is noticed within about 10 s, and its session dropped with it.
keepalive_interval 5
# State on this broker only, retained: \$SYS/broker/connection/${BRIDGE_CLIENTID}/state (1 up, 0 down).
notifications true
notifications_local_only true
EOF
    for entry in "${OUT_TOPICS[@]}"; do echo "topic ${entry% *} out ${entry##* }"; done
    for entry in "${IN_TOPICS[@]}"; do echo "topic ${entry% *} in ${entry##* }"; done
}

# The tracked control_center/config/control_center.yaml with three values
# replaced; everything else (command topics, notifier, EKF origin) stays in
# step with the repository.
gen_control_center_yaml() {
    local hosts_yaml="$1"
    cat <<'EOF'
# Generated by scripts/install_rover_control_center.sh from
# control_center/config/control_center.yaml. Do not edit: re-run the installer.
# Changed against that file: mqtt.broker_host, dashboard.host/hosts,
# influxdb.url (all on this machine).
EOF
    awk -v broker="${LOCAL_BROKER}" -v hosts="${hosts_yaml}" \
        -v note1="  # Generated: the page listens on these addresses only. It can arm and drive" \
        -v note2="  # the rover and has no login, so never on an address of a network the rover" \
        -v note3="  # merely joined. host is the fallback for a Control Center without hosts." '
        BEGIN { section = ""; skip_block = 0 }
        # A top-level key starts a section; the patched values follow its header.
        /^[A-Za-z_][A-Za-z0-9_]*:/ {
            section = $0; sub(/:.*/, "", section); skip_block = 0
            print
            if (section == "mqtt")      { print "  broker_host: \"" broker "\""; n_mqtt++ }
            if (section == "dashboard") { print note1; print note2; print note3
                                          print "  host: \"127.0.0.1\""; print "  hosts: " hosts; n_dash++ }
            if (section == "influxdb")  { print "  url: \"http://127.0.0.1:8086\""; n_influx++ }
            next
        }
        # Items of a replaced block list (hosts:\n    - a).
        skip_block { if ($0 ~ /^    / || $0 ~ /^  - /) next; skip_block = 0 }
        section == "mqtt" && /^  broker_host:/ { next }
        section == "dashboard" && /^  #/ { next }
        section == "dashboard" && /^  hosts?:/ { if ($0 ~ /^  hosts:[[:space:]]*$/) skip_block = 1; next }
        section == "influxdb" && /^  url:/ { next }
        { print }
        END { if (n_mqtt != 1 || n_dash != 1 || n_influx != 1) exit 3 }
    ' "${CC_DIR}/config/control_center.yaml"
}

gen_stack_env() {
    cat <<EOF
# Generated by scripts/install_rover_control_center.sh (--retention). Read by
# rover-control-center.service; docker-compose.rover.yaml uses it when InfluxDB
# creates its database, the installer sets it on an existing one.
ROVER_CC_INFLUX_RETENTION=${RETENTION}
EOF
}

gen_sysctl() {
    cat <<'EOF'
# Written by scripts/install_rover_control_center.sh.
#
# Lets a program listen on an IPv4 address that is not (yet) on this machine.
# The Control Center page on the rover listens on the tailnet address and on
# the rover's own Wi-Fi address (10.43.0.1). At boot it starts before tailscaled
# has brought up tailscale0, and the access point may come up later or not at
# all; without this setting the bind fails ("Cannot assign requested address")
# and the page would be missing on that address until someone restarts it.
# With it the socket is bound at once and answers as soon as the address
# appears. (Newer Control Center code also sets IP_FREEBIND on such sockets;
# this covers every version.)
#
# Side effect: it applies to every program on the rover, so a program that
# relies on a failing bind to notice a missing address no longer notices.
net.ipv4.ip_nonlocal_bind = 1
EOF
}

render_unit() {
    sed -e "s|@USER@|${SERVICE_USER}|g" -e "s|@GROUP@|${SERVICE_GROUP}|g" \
        -e "s|@REPO@|${REPO_DIR}|g" -e "s|@CONFIG_DIR@|${CONFIG_DIR}|g" \
        -e "s|@DOCKER@|${DOCKER}|g" "${UNIT_TEMPLATE}"
}

# ── Options ──────────────────────────────────────────────────────────
MIRROR_HOST=""
MIRROR_PORT=""
BRIDGE_CLIENTID=""
PAGE_HOSTS=()

parse_mirror() {
    [[ -n "${MIRROR_SPEC}" ]] || return 0
    [[ "${MIRROR_SPEC}" =~ ^([A-Za-z0-9][A-Za-z0-9.-]*)(:([0-9]{1,5}))?$ ]] \
        || die "--mirror-host: expected HOST or HOST:PORT (IPv4 address or name), got '${MIRROR_SPEC}'"
    MIRROR_HOST="${BASH_REMATCH[1]}"
    MIRROR_PORT="${BASH_REMATCH[3]:-1883}"
    (( MIRROR_PORT >= 1 && MIRROR_PORT <= 65535 )) || die "--mirror-host: port ${MIRROR_PORT} is out of range"
    # A bridge to this very broker would send every message round in circles.
    if (( MIRROR_PORT == BROKER_PORT )) && is_own_address "${MIRROR_HOST}"; then
        die "--mirror-host: ${MIRROR_HOST}:${MIRROR_PORT} is this rover's own broker; give the address of the other Control Center"
    fi
    local host
    host="$(hostname -s 2>/dev/null || echo rover)"
    BRIDGE_CLIENTID="rover-bridge-${host//[^A-Za-z0-9_-]/-}"
}

parse_page_hosts() {
    local spec="${PAGE_HOSTS_SPEC}" host iface tailnet hosts=()
    if [[ -z "${spec}" ]]; then
        tailnet="$(detect_tailnet_ip)"
        [[ -n "${tailnet}" ]] || die "no tailnet address found (tailscale0 has no IPv4 address). Start Tailscale, or give the addresses: --page-hosts=127.0.0.1,<tailnet address>,${AP_ADDRESS}"
        spec="${LOCAL_BROKER},${tailnet},${AP_ADDRESS}"
    fi
    PAGE_HOSTS=("${LOCAL_BROKER}")   # always: rover-monitor POSTs its hw_mode there
    IFS=',' read -r -a hosts <<< "${spec}"
    for host in "${hosts[@]}"; do
        host="${host// /}"
        [[ -n "${host}" ]] || continue
        case "${host}" in
            0.0.0.0|::|"[::]"|*'*'*)
                die "--page-hosts: ${host} means every address, including those of networks the rover joins; the page can arm the rover and has no login" ;;
        esac
        is_ipv4 "${host}" || is_ipv6 "${host}" \
            || die "--page-hosts: '${host}' is not an IP address (names are refused: they can resolve to any address)"
        iface="$(iface_of "${host}")"
        case "${iface}" in
            wl*|en*|eth*)
                die "--page-hosts: ${host} is the address of ${iface}, a network the rover joins; everyone on that network could arm the rover" ;;
        esac
        [[ " ${PAGE_HOSTS[*]} " == *" ${host} "* ]] || PAGE_HOSTS+=("${host}")
    done
}

check_retention() {
    [[ "${RETENTION}" =~ ^[1-9][0-9]*[hdw]$ ]] || die "--retention: expected a number and h, d or w (e.g. 14d), got '${RETENTION}'"
}

# Every command topic coming in must be outside every pattern going out, or a
# message could go round (see the bridge comment in gen_mosquitto_conf).
check_topics_disjoint() {
    local in_entry out_entry in_topic out_topic
    for in_entry in "${IN_TOPICS[@]}"; do
        in_topic="${in_entry% *}"
        for out_entry in "${OUT_TOPICS[@]}"; do
            out_topic="${out_entry% *}"
            if [[ "${in_topic}" == "${out_topic}" ]] \
                || [[ "${out_topic}" == */# && "${in_topic}/" == "${out_topic%#}"* ]]; then
                die "bridge topics overlap: ${in_topic} (in) and ${out_topic} (out) would loop"
            fi
        done
    done
}

check_ui_dist() {
    local index="${CC_DIR}/ui/dist/index.html" ref
    [[ -f "${index}" ]] || die "${index} is missing: build the UI on a development machine (npm run build in control_center/ui) and commit ui/dist"
    local refs=()
    mapfile -t refs < <(grep -o '/assets/[^"]*' "${index}")
    for ref in "${refs[@]}"; do
        [[ -f "${CC_DIR}/ui/dist${ref}" ]] \
            || die "ui/dist/index.html refers to ${ref}, which is not in ui/dist (a half-updated checkout?); the page would load blank"
    done
}

check_docker() {
    live || return 0
    [[ -x "${DOCKER}" ]] || die "docker is not installed."
    as_user "${DOCKER}" info >/dev/null 2>&1 \
        || die "'${SERVICE_USER}' cannot use docker without sudo (add it to the docker group)."
    as_user "${DOCKER}" compose version >/dev/null 2>&1 \
        || die "'docker compose' does not work for ${SERVICE_USER} (the compose plugin is missing)."
}

check_disk() {
    live || return 0
    local root avail_kb
    root="$(as_user "${DOCKER}" info -f '{{.DockerRootDir}}' 2>/dev/null || echo /var/lib/docker)"
    avail_kb="$(df -Pk "${root}" 2>/dev/null | awk 'NR == 2 { print $4 }')"
    [[ -n "${avail_kb}" ]] || return 0
    # The images take about 1 GB (python base + dependencies, InfluxDB, the
    # broker); InfluxDB then grows to its retention limit.
    (( avail_kb >= 2 * 1024 * 1024 )) \
        || die "only $(( avail_kb / 1024 )) MB free for Docker (${root}); the stack needs about 1 GB plus room for its history"
}

check_ports() {
    live || return 0
    stack_running && return 0
    local port busy=()
    for port in "${BROKER_PORT}" 8080 8086; do
        if ss -Hltn "sport = :${port}" 2>/dev/null | grep -q .; then busy+=("${port}"); fi
    done
    (( ${#busy[@]} == 0 )) \
        || die "port(s) ${busy[*]} already in use on this machine (sudo ss -ltnp | grep -E ':(1883|8080|8086) '); stop that program first"
}

# ── Steps ────────────────────────────────────────────────────────────
write_config() {
    local hosts_yaml="[" host yaml
    for host in "${PAGE_HOSTS[@]}"; do hosts_yaml+="\"${host}\", "; done
    hosts_yaml="${hosts_yaml%, }]"
    yaml="$(gen_control_center_yaml "${hosts_yaml}")" \
        || die "control_center/config/control_center.yaml no longer has exactly one mqtt, dashboard and influxdb section; adapt gen_control_center_yaml"
    gen_mosquitto_conf | put_file "${CONFIG_DIR}/mosquitto.conf" 644
    printf '%s\n' "${yaml}" | put_file "${CONFIG_DIR}/control_center.yaml" 644
    gen_stack_env | put_file "${CONFIG_DIR}/stack.env" 644
}

write_sysctl() {
    # Remember the value before the first install, so --uninstall --now can put it back.
    if [[ ! -e "${ROOT}${SYSCTL_PATH}" && ! -e "${ROOT}${SYSCTL_PREVIOUS}" ]]; then
        local previous=0
        live && previous="$(sysctl -n net.ipv4.ip_nonlocal_bind 2>/dev/null || echo 0)"
        printf '%s\n' "${previous}" | put_file "${SYSCTL_PREVIOUS}" 644
    fi
    gen_sysctl | put_file "${SYSCTL_PATH}" 644
    act root sysctl -q -p "${SYSCTL_PATH}"
}

ensure_images() {
    local image revision
    for image in "${UPSTREAM_IMAGES[@]}"; do
        # Only when missing: a re-run must not upgrade InfluxDB behind the user's back.
        if live && as_user "${DOCKER}" image inspect "${image}" >/dev/null 2>&1; then
            echo "  ${image}: present"
        else
            act user "${DOCKER}" pull "${image}"
        fi
    done
    revision="$(git -C "${REPO_DIR}" rev-parse --short HEAD 2>/dev/null || echo unknown)"
    git -C "${REPO_DIR}" diff --quiet HEAD -- control_center 2>/dev/null || revision+="-modified"
    # buildx where it exists (the Xavier's apt buildx is too old for
    # `docker compose build`, but `docker buildx build` works); plain docker
    # build otherwise.
    if live && as_user "${DOCKER}" buildx version >/dev/null 2>&1; then
        act user "${DOCKER}" buildx build --load -f "${CC_DIR}/Dockerfile.prebuilt" -t "${IMAGE}" \
            --label "rover.git-revision=${revision}" "${CC_DIR}"
    else
        act user "${DOCKER}" build -f "${CC_DIR}/Dockerfile.prebuilt" -t "${IMAGE}" \
            --label "rover.git-revision=${revision}" "${CC_DIR}"
    fi
}

# Read the generated configuration with the image's own code, so a version
# that does not know dashboard.hosts is noticed before the page goes live.
validate_config_with_image() {
    local check
    check='import yaml
c = yaml.safe_load(open("/app/config/control_center.yaml"))
print("  broker:", c["mqtt"]["broker_host"], " InfluxDB:", c["influxdb"]["url"])
try:
    from cc.dashboard_server import listen_hosts
except ImportError:
    print("  WARNING: this Control Center version ignores dashboard.hosts; the page listens on", c["dashboard"]["host"], "only")
else:
    print("  page addresses:", ", ".join(listen_hosts(c["dashboard"])))'
    act user "${DOCKER}" run --rm --network none -v "${CONFIG_DIR}:/app/config:ro" "${IMAGE}" python -c "${check}"
}

install_unit() {
    render_unit | put_file "${UNIT_PATH}" 644
    act root systemctl daemon-reload
    act root systemctl enable "${UNIT_NAME}"
}

# The single-quoted script is expanded by the shell in the InfluxDB container.
# shellcheck disable=SC2016
apply_retention() {
    # On a database that already exists the DOCKER_INFLUXDB_INIT_RETENTION of
    # the compose file is ignored; set it on the bucket (idempotent).
    local script
    script='for i in $(seq 1 60); do influx ping --host http://127.0.0.1:8086 >/dev/null 2>&1 && break; sleep 1; done; '
    script+='id=$(influx bucket list --host http://127.0.0.1:8086 --token "$DOCKER_INFLUXDB_INIT_ADMIN_TOKEN" --org "$DOCKER_INFLUXDB_INIT_ORG" --name "$DOCKER_INFLUXDB_INIT_BUCKET" --hide-headers | cut -f1); '
    script+='[ -n "$id" ] || { echo "bucket $DOCKER_INFLUXDB_INIT_BUCKET not found"; exit 1; }; '
    script+='influx bucket update --host http://127.0.0.1:8086 --token "$DOCKER_INFLUXDB_INIT_ADMIN_TOKEN" --id "$id" --retention "$1"'
    dc_act exec -T influxdb sh -c "${script}" sh "${RETENTION}" \
        || warn "could not set the InfluxDB retention; run this script again with --now"
}

start_stack() {
    echo "  Starting the stack (recreates the containers; waits until the broker answers)..."
    act root systemctl restart "${UNIT_NAME}" \
        || die "${UNIT_NAME} did not start: journalctl -u ${UNIT_NAME} -b -n 50. The rover units were not switched."
    if ! live || [[ "${DRY_RUN}" == true ]]; then return 0; fi
    local ok=false
    for _ in {1..30}; do
        if (exec 3<>/dev/tcp/127.0.0.1/8080) 2>/dev/null; then ok=true; break; fi
        sleep 1
    done
    if [[ "${ok}" == true ]]; then echo "  the page answers on 127.0.0.1:8080"
    else warn "the page does not answer on 127.0.0.1:8080 yet (docker logs ${PROJECT}-control_center-1)"; fi
}

report_bridge() {
    [[ -n "${MIRROR_HOST}" ]] || return 0
    if ! live || [[ "${DRY_RUN}" == true ]]; then echo "  (the bridge state is shown by --status)"; return 0; fi
    local state=""
    for _ in {1..15}; do
        state="$(dc_query exec -T mosquitto mosquitto_sub -h 127.0.0.1 -p "${BROKER_PORT}" \
            -t "\$SYS/broker/connection/${BRIDGE_CLIENTID}/state" -C 1 -W 2 2>/dev/null | tail -n 1 || true)"
        [[ "${state}" == 1 ]] && break
        sleep 1
    done
    if [[ "${state}" == 1 ]]; then echo "  mirror: connected to ${MIRROR_HOST}:${MIRROR_PORT}"
    else echo "  mirror: not connected to ${MIRROR_HOST}:${MIRROR_PORT} (yet); the bridge keeps trying. That is normal while that Control Center is unreachable."; fi
}

restart_rover_units() {
    local unit state
    echo "  The rover must be disarmed: rover-monitor carries the commands from the page."
    for unit in "${ROVER_UNITS[@]}"; do
        state="unknown"
        live && state="$(systemctl is-active "${unit}" 2>/dev/null || true)"
        case "${state}" in
            active|activating|reloading) act root systemctl restart --no-block "${unit}" ;;
            failed) act root systemctl reset-failed "${unit}"; act root systemctl start --no-block "${unit}" ;;
            unknown) act root systemctl try-restart --no-block "${unit}" ;;
            *) echo "  ${unit} is ${state:-not installed}: left alone (it reads the broker host when it starts)" ;;
        esac
    done
    if live && systemctl is-active --quiet rover-stack.service 2>/dev/null; then
        warn "the rover stack runs in tmux mode (rover-stack.service); restart it yourself, disarmed, so it uses the new broker host: sudo systemctl restart rover-stack.service"
    fi
}

wait_for_telemetry() {
    if ! live || [[ "${DRY_RUN}" == true ]]; then return 0; fi
    echo "  Waiting up to 180 s for rover telemetry on the local broker (rover-monitor needs a while to start)..."
    if dc_query exec -T mosquitto mosquitto_sub -h 127.0.0.1 -p "${BROKER_PORT}" -t rover/health/overall -C 1 -W 180 >/dev/null 2>&1; then
        echo "  telemetry arrives on the local broker"
    else
        warn "no telemetry on the local broker within 180 s: systemctl status rover-monitor; journalctl -u rover-monitor -b -n 50. Undo: $0 --uninstall --now"
    fi
}

# Point the rover units at the local broker. Returns 0 when the file changed.
switch_broker() {
    local file="${ROOT}${DEFAULTS_PATH}" current args_host new_args_host content
    [[ -f "${file}" ]] || die "${DEFAULTS_PATH} is missing (install the rover units with scripts/install_rover_service.sh first, or pass --no-switch)"
    current="$(broker_of "${file}")"
    [[ -n "${current}" ]] || die "${DEFAULTS_PATH} has no ROVER_BROKER_HOST line (re-run scripts/install_rover_service.sh --broker-host=..., or pass --no-switch)"
    args_host="$(args_broker_of "${file}")"
    [[ -n "${args_host}" ]] || warn "ROVER_STACK_ARGS in ${DEFAULTS_PATH} has no --broker-host=; tmux mode would not use the local broker (left as it is)"
    new_args_host="${args_host:+${LOCAL_BROKER}}"
    if [[ "${current}" == "${LOCAL_BROKER}" && "${args_host}" == "${new_args_host}" ]]; then
        echo "  the rover units already use the local broker (${DEFAULTS_PATH})"
        return 1
    fi
    if [[ "${current}" != "${LOCAL_BROKER}" ]]; then
        # The file as it was before the switch; --uninstall takes the broker host from here.
        # shellcheck disable=SC2094  # reads FILE, writes the backup
        put_file "${BACKUP_PATH}" "$(mode_of "${file}")" < "${file}"
    fi
    content="$(with_broker "${file}" "${LOCAL_BROKER}" "${LOCAL_BROKER}")"
    printf '%s\n' "${content}" | put_file "${DEFAULTS_PATH}" "$(mode_of "${file}")"
    return 0
}

# ── Actions ──────────────────────────────────────────────────────────
do_install() {
    parse_mirror
    parse_page_hosts
    check_retention
    check_topics_disjoint
    check_ui_dist
    check_docker
    check_disk
    check_ports
    [[ -f "${UNIT_TEMPLATE}" && -f "${CC_DIR}/Dockerfile.prebuilt" && -f "${CC_DIR}/docker-compose.rover.yaml" ]] \
        || die "files of this repository are missing (${UNIT_TEMPLATE}, control_center/Dockerfile.prebuilt, control_center/docker-compose.rover.yaml)"

    echo "Control Center on this rover$([[ "${DRY_RUN}" == true ]] && echo " (dry run: nothing is changed)"):"
    echo "  page:      port 8080 on ${PAGE_HOSTS[*]}"
    echo "  broker:    ${LOCAL_BROKER}:${BROKER_PORT} (localhost only)"
    echo "  InfluxDB:  127.0.0.1:8086, history ${RETENTION}"
    if [[ -n "${MIRROR_HOST}" ]]; then
        echo "  mirror:    ${MIRROR_HOST}:${MIRROR_PORT} (bridge client id ${BRIDGE_CLIENTID})"
    else
        echo "  mirror:    none"
    fi
    echo "  runs as:   ${SERVICE_USER}; repository ${REPO_DIR}"

    step "Configuration (${CONFIG_DIR})"
    write_config

    step "Listening on addresses that are not up yet (sysctl)"
    write_sysctl

    step "Images"
    ensure_images
    validate_config_with_image

    step "systemd unit ${UNIT_NAME}"
    install_unit

    local running=false
    if [[ "${START_NOW}" == true ]]; then
        step "Starting the stack"
        start_stack
        running=true
    elif stack_running; then
        running=true
        echo
        echo "The stack runs with its previous configuration; it changes at the next start"
        echo "(sudo systemctl restart ${UNIT_NAME}, or this script with --now)."
    fi
    if [[ "${running}" == true ]]; then
        apply_retention
        report_bridge
    fi

    step "Rover units' broker (${DEFAULTS_PATH})"
    local switched=false
    if [[ "${SWITCH}" == false ]]; then
        echo "  --no-switch: the rover units keep their broker ($(broker_of "${ROOT}${DEFAULTS_PATH}" 2>/dev/null || echo unknown))"
    elif [[ "${DRY_RUN}" == true && "${START_NOW}" == true ]]; then
        echo "  after the stack has started and its broker answers:"
        switch_broker && switched=true
    elif [[ "${DRY_RUN}" == false && "${START_NOW}" == true ]] && ! broker_answers; then
        die "the local broker does not answer; the rover units were not switched (journalctl -u ${UNIT_NAME} -b)"
    elif broker_answers; then
        switch_broker && switched=true
    else
        echo "  not switched: the local broker is not running, and the rover units must never point at a"
        echo "  broker that does not run. Run this script again with --now to start the stack and switch."
    fi
    if [[ "${SWITCH}" == true && -z "${MIRROR_HOST}" ]]; then
        # The broker the rover used before: the backup once switched, else the file itself.
        local old=""
        [[ -f "${ROOT}${BACKUP_PATH}" ]] && old="$(broker_of "${ROOT}${BACKUP_PATH}")"
        [[ -z "${old}" && -f "${ROOT}${DEFAULTS_PATH}" ]] && old="$(broker_of "${ROOT}${DEFAULTS_PATH}")"
        if [[ -n "${old}" && "${old}" != "${LOCAL_BROKER}" ]]; then
            echo "  note: without --mirror-host the Control Center at ${old} no longer gets the rover's"
            echo "  data once the units are switched; --mirror-host=${old} keeps it informed."
        fi
    fi
    if [[ "${switched}" == true ]]; then
        if [[ "${START_NOW}" == true ]]; then
            restart_rover_units
            wait_for_telemetry
        else
            echo "  rover-monitor and rover-px4-hw-monitor use the local broker from their next start"
            echo "  (reboot, or this script with --now)."
        fi
    fi

    cat <<EOF

  state:  $0 --status
  logs:   journalctl -u ${UNIT_NAME} -b;  docker logs ${PROJECT}-control_center-1
  page:   $(for h in "${PAGE_HOSTS[@]}"; do printf 'http://%s:8080  ' "${h}"; done)
  undo:   $0 --uninstall --now
EOF
}

do_uninstall() {
    echo "Removing the Control Center from this rover$([[ "${DRY_RUN}" == true ]] && echo " (dry run: nothing is changed)")."
    step "Rover units' broker (${DEFAULTS_PATH})"
    local file="${ROOT}${DEFAULTS_PATH}" backup="${ROOT}${BACKUP_PATH}" restored=false previous previous_args content
    if [[ ! -f "${file}" ]]; then
        echo "  ${DEFAULTS_PATH} is missing: nothing to restore"
    elif [[ "$(broker_of "${file}")" != "${LOCAL_BROKER}" ]]; then
        echo "  the rover units use $(broker_of "${file}"), not the local broker: left as it is"
    elif [[ ! -f "${backup}" ]] || [[ -z "$(broker_of "${backup}")" ]]; then
        warn "no backup with the previous broker host (${BACKUP_PATH}); set it with scripts/install_rover_service.sh --broker-host=HOST"
    else
        previous="$(broker_of "${backup}")"
        previous_args="$(args_broker_of "${backup}")"
        echo "  back to the broker before the switch: ${previous}"
        content="$(with_broker "${file}" "${previous}" "${previous_args:-${LOCAL_BROKER}}")"
        printf '%s\n' "${content}" | put_file "${DEFAULTS_PATH}" "$(mode_of "${file}")"
        restored=true
    fi

    step "Stack (${UNIT_NAME})"
    if ! unit_installed; then
        echo "  ${UNIT_NAME} is not installed"
    elif [[ "${START_NOW}" == true ]]; then
        act root systemctl disable --now "${UNIT_NAME}"
        # Containers go, the history (volumes) and the image stay.
        dc_act down --remove-orphans
        remove_file "${UNIT_PATH}"
        act root systemctl daemon-reload
    else
        act root systemctl disable "${UNIT_NAME}"
        echo "  disabled: the stack keeps running until the next boot (--uninstall --now stops it at once)."
    fi

    step "sysctl"
    remove_file "${SYSCTL_PATH}"
    if [[ "${START_NOW}" == true && -f "${ROOT}${SYSCTL_PREVIOUS}" ]]; then
        act root sysctl -q -w "net.ipv4.ip_nonlocal_bind=$(cat "${ROOT}${SYSCTL_PREVIOUS}")"
        remove_file "${SYSCTL_PREVIOUS}"
    else
        echo "  net.ipv4.ip_nonlocal_bind returns to the default at the next boot."
    fi

    if [[ "${restored}" == true ]]; then
        if [[ "${START_NOW}" == true ]]; then
            step "Rover units"
            restart_rover_units
        else
            echo
            echo "rover-monitor and rover-px4-hw-monitor use ${previous} from their next start (reboot, or --uninstall --now)."
        fi
    fi
    cat <<EOF

Kept: ${CONFIG_DIR} (generated configuration), ${BACKUP_PATH}, the InfluxDB
history (volume ${PROJECT}_influxdb_data) and the image ${IMAGE}. To remove them too:
  sudo rm -r ${CONFIG_DIR} ${BACKUP_PATH}
  docker volume rm ${PROJECT}_influxdb_data ${PROJECT}_mosquitto_data ${PROJECT}_mosquitto_log
  docker image rm ${IMAGE}
EOF
}

# The single-quoted influx command is expanded by the shell in the container.
# shellcheck disable=SC2016
do_status() {
    local file="${ROOT}${DEFAULTS_PATH}" config="${ROOT}${CONFIG_DIR}/mosquitto.conf" address clientid state code enabled
    enabled="$(systemctl is-enabled "${UNIT_NAME}" 2>/dev/null || true)"
    if [[ -z "${enabled}" || "${enabled}" == not-found ]]; then
        echo "Unit ${UNIT_NAME}: not installed"
    else
        echo "Unit ${UNIT_NAME}: ${enabled}, $(systemctl is-active "${UNIT_NAME}" 2>/dev/null || true)"
    fi
    echo "Containers:"
    as_user "${DOCKER}" ps -a --filter "label=com.docker.compose.project=${PROJECT}" \
        --format '  {{.Names}}  {{.Status}}' 2>/dev/null || echo "  (docker not available)"
    echo "Listening (1883 broker, 8080 page, 8086 InfluxDB):"
    ss -Hltn 2>/dev/null | awk '{ print $4 }' | grep -E ':(1883|8080|8086)$' | sort -u | sed 's/^/  /' || echo "  nothing"
    echo "Rover units (${DEFAULTS_PATH}):"
    if [[ -f "${file}" ]]; then
        echo "  ROVER_BROKER_HOST=$(broker_of "${file}"), --broker-host=$(args_broker_of "${file}") in ROVER_STACK_ARGS"
    else
        echo "  ${DEFAULTS_PATH} is missing"
    fi
    [[ -f "${ROOT}${BACKUP_PATH}" ]] && echo "  before the switch: $(broker_of "${ROOT}${BACKUP_PATH}") (${BACKUP_PATH})"
    address="$(sed -n 's/^address //p' "${config}" 2>/dev/null || true)"
    if [[ -n "${address}" ]]; then
        clientid="$(sed -n 's/^remote_clientid //p' "${config}")"
        state="$(dc_query exec -T mosquitto mosquitto_sub -h 127.0.0.1 -p "${BROKER_PORT}" \
            -t "\$SYS/broker/connection/${clientid}/state" -C 1 -W 3 2>/dev/null | tail -n 1 || true)"
        case "${state}" in 1) state="connected" ;; 0) state="not connected (retrying)" ;; *) state="unknown (broker not running?)" ;; esac
        echo "Mirror: ${address}: ${state}"
    else
        echo "Mirror: none"
    fi
    code="$(curl -s -o /dev/null -m 3 -w '%{http_code}' http://127.0.0.1:8080/api/status 2>/dev/null || true)"
    echo "Page on 127.0.0.1:8080: ${code:-no answer}"
    if dc_query exec -T mosquitto mosquitto_sub -h 127.0.0.1 -p "${BROKER_PORT}" -t rover/health/overall -C 1 -W 5 >/dev/null 2>&1; then
        echo "Telemetry: arriving on the local broker"
    else
        echo "Telemetry: none on the local broker in 5 s"
    fi
    echo "InfluxDB bucket (name, retention):"
    dc_query exec -T influxdb sh -c 'influx bucket list --host http://127.0.0.1:8086 --token "$DOCKER_INFLUXDB_INIT_ADMIN_TOKEN" --org "$DOCKER_INFLUXDB_INIT_ORG" --name "$DOCKER_INFLUXDB_INIT_BUCKET" --hide-headers' 2>/dev/null \
        | awk -F'\t' '{ print "  " $2 ", " $3 }' || echo "  (InfluxDB not running)"
    echo "net.ipv4.ip_nonlocal_bind = $(sysctl -n net.ipv4.ip_nonlocal_bind 2>/dev/null || echo '?')"
}

case "${ACTION}" in
    install)   do_install ;;
    uninstall) do_uninstall ;;
    status)    do_status ;;
esac
