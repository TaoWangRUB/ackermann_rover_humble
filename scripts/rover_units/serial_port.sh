#!/usr/bin/env bash
# Find the serial port (/dev/ttyUSB*, /dev/ttyACM*) of a USB device by its
# VID:PID, whatever number the kernel gave it. A board with two USB serial
# adapters (the Jetson Nano: the PX4 TELEM2 CH340 and an RPLidar CP2102 on one
# hub) numbers them in the order they enumerate, which changes from boot to
# boot and after usb_reset.sh, so a fixed /dev/ttyUSB0 may be the wrong one.
#
#   serial_port.sh VID:PID [--device PATH] [--timeout S] [-- COMMAND [ARGS...]]
#
# Waits up to S seconds (default 20; 0: look once) until exactly one tty of a
# USB device VID:PID exists in sysfs, its device node exists and the running
# user may read and write it, then prints the node (e.g. /dev/ttyUSB1), or
# with a COMMAND runs COMMAND ARGS... NODE (the node as the last argument, in
# place of this script). The kernel (devtmpfs) creates the node root-only
# (0600) and udev opens it to the dialout group a moment later.
# --device PATH (non-empty): use PATH as given and only wait for it to exist
# and be readable and writable (through a link such as /dev/rover-px4: its
# target); the USB id is not looked up (the override of a board's settings
# file).
# Fails (exit 1) with the reason on stderr when no usable tty appears in time,
# or at once when more than one tty matches (it names them all rather than
# guess).
#
# Reads only sysfs and /dev. ROVER_SYSFS_ROOT and ROVER_DEV_ROOT (default /sys
# and /dev) point it at a fake tree for the tests.
set -uo pipefail

usage="usage: serial_port.sh VID:PID [--device PATH] [--timeout S] [-- COMMAND [ARGS...]]"
sysfs="${ROVER_SYSFS_ROOT:-/sys}"
devroot="${ROVER_DEV_ROOT:-/dev}"
usb_id=""
device=""
timeout_s=20
command=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --device) device="${2-}"; shift ;;
        --device=*) device="${1#--device=}" ;;
        --timeout) timeout_s="${2-}"; shift ;;
        --timeout=*) timeout_s="${1#--timeout=}" ;;
        --) shift; command=("$@"); break ;;
        -*) echo "serial_port: unknown option $1; ${usage}" >&2; exit 2 ;;
        *) [[ -z "${usb_id}" ]] || { echo "serial_port: ${usage}" >&2; exit 2; }
           usb_id="$1" ;;
    esac
    shift
done
[[ "${timeout_s}" =~ ^[0-9]+$ ]] || { echo "serial_port: bad --timeout '${timeout_s}'" >&2; exit 2; }
if [[ -z "${device}" && ! "${usb_id}" =~ ^[0-9a-fA-F]{4}:[0-9a-fA-F]{4}$ ]]; then
    echo "serial_port: need a VID:PID or --device PATH; ${usage}" >&2
    exit 2
fi
vid="${usb_id%%:*}"
pid="${usb_id##*:}"
vid="${vid,,}"
pid="${pid,,}"

log() { echo "[serial_port ${usb_id:-${device}}] $*" >&2; }
# Seconds since boot: unlike the wall clock it never jumps.
uptime_s() { cut -d. -f1 /proc/uptime; }
deadline=$(( $(uptime_s) + timeout_s ))

# The tty names of every USB device VID:PID, one line each as "<usb path> <tty>".
# usb-serial drivers (ch341, cp210x, ftdi_sio, pl2303) put the port under the
# interface as <intf>/ttyUSBn/tty/ttyUSBn, cdc_acm as <intf>/tty/ttyACMn
# (kernel 4.9 on the Nano and newer kernels alike).
find_ttys() {
    local dev intf tty
    shopt -s nullglob
    for dev in "${sysfs}"/bus/usb/devices/*; do
        [[ -f "${dev}/idVendor" && -f "${dev}/idProduct" ]] || continue
        [[ "$(<"${dev}/idVendor")" == "${vid}" && "$(<"${dev}/idProduct")" == "${pid}" ]] || continue
        for intf in "${dev}/${dev##*/}":*; do
            for tty in "${intf}"/tty/* "${intf}"/*/tty/*; do
                echo "${dev##*/} ${tty##*/}"
            done
        done
    done
    shopt -u nullglob
}

# True when the running user may read and write node $1 (through a link: its
# target); else sets state to what it waits for.
accessible() {
    [[ -r "$1" && -w "$1" ]] && return 0
    state="$1 is there, waiting until $(id -un) may read and write it (now $(stat -L -c '%A %U:%G' "$1" 2>/dev/null))"
    return 1
}

found_node=""
last_state=""
while true; do
    if [[ -n "${device}" ]]; then
        state="waiting for ${device} (set by ROVER_*_DEVICE)"
        if [[ -e "${device}" ]] && accessible "${device}"; then
            log "using ${device} as set (USB id not looked up)"
            found_node="${device}"
            break
        fi
    else
        mapfile -t matches < <(find_ttys | sort -u)
        if [[ ${#matches[@]} -gt 1 ]]; then
            log "ERROR: ${#matches[@]} serial ports belong to USB id ${usb_id}: $(printf '%s, ' "${matches[@]}" | sed 's/, $//')." \
                "Not guessing: unplug the one that is not meant, or set the port in /etc/default/rover-stack."
            exit 1
        elif [[ ${#matches[@]} -eq 1 ]]; then
            tty="${matches[0]#* }"
            state="USB ${usb_id} has ${tty}, waiting for ${devroot}/${tty}"
            if [[ -e "${devroot}/${tty}" ]] && accessible "${devroot}/${tty}"; then
                log "USB ${usb_id} at ${matches[0]%% *} is ${devroot}/${tty}"
                found_node="${devroot}/${tty}"
                break
            fi
        else
            state="no serial port of USB id ${usb_id} in ${sysfs}/bus/usb/devices"
        fi
    fi
    [[ "${state}" == "${last_state}" ]] || log "${state}"
    last_state="${state}"
    if (( $(uptime_s) >= deadline )); then
        log "TIMEOUT after ${timeout_s}s: ${state}"
        exit 1
    fi
    sleep 1
done

if [[ ${#command[@]} -gt 0 ]]; then
    exec "${command[@]}" "${found_node}"
fi
echo "${found_node}"
