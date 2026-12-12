#!/usr/bin/env bash
# Shared docker-compose helper — compatible with v1.25+ and v2.x.
#
# Source this file from any script under scripts/:
#   SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
#   source "${SCRIPT_DIR}/lib/dc.sh"   # or "${SCRIPT_DIR}/../scripts/lib/dc.sh"
#
# After sourcing you get:
#   PROJECT_DIR   — repo root
#   COMPOSE_FILE  — path to docker/docker-compose.yml
#   dcomp()          — drop-in replacement for "docker-compose --env-file … -f …"
#
# Why: docker-compose v1.25 does NOT support --env-file (added in v1.28).
#      v2 loads .env from the compose-file directory, not CWD.
#      Exporting the vars into the shell works for every version.
#
# Worktree guard: from a linked git worktree (PROJECT_DIR inside
# .worktrees/<name>), dcomp and xdcomp refuse `up`, `create` and `run` (also
# after compose's global options, e.g. `--profile p up`) and return 1: the
# compose project ("docker") and container_name are the same as the main
# checkout's, so compose would recreate the shared container with the
# worktree at /workspace. Run those from the main checkout. Every other command
# (ps, exec, logs, stop, build, ...) is unchanged; without git, or outside a
# repository, there is no guard. DC_ALLOW_WORKTREE=1 skips it.

# Guard against double-sourcing
[[ -n "${_DC_LOADED:-}" ]] && return 0
_DC_LOADED=1

# ── resolve paths ──────────────────────────────────────────────────────
# Walk up from this file (scripts/lib/dc.sh) to the repo root.
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
COMPOSE_FILE="${PROJECT_DIR}/docker/docker-compose.yml"

# ── export .env into the current shell ─────────────────────────────────
_DC_ENV_FILE="${PROJECT_DIR}/.env"
if [[ -f "${_DC_ENV_FILE}" ]]; then
    set -a
    # shellcheck source=/dev/null
    source "${_DC_ENV_FILE}"
    set +a
fi

# Per-machine overrides (gitignored), e.g. ROS_DDS_MODE=tailscale and
# ROS_STATIC_PEERS on one robot or laptop without touching the tracked .env.
_DC_ENV_LOCAL_FILE="${PROJECT_DIR}/.env.local"
if [[ -f "${_DC_ENV_LOCAL_FILE}" ]]; then
    set -a
    # shellcheck source=/dev/null
    source "${_DC_ENV_LOCAL_FILE}"
    set +a
fi

# ── runtime defaults (not in .env) ─────────────────────────────────────
export ARCH="${ARCH:-$(uname -m)}"
# macOS reports arm64; the images and the Jetson use the Linux name aarch64.
[[ "${ARCH}" == "arm64" ]] && export ARCH=aarch64
export USERNAME="${USERNAME:-$(id -un)}"
export USER_UID="${USER_UID:-$(id -u)}"
export USER_GID="${USER_GID:-$(id -g)}"

# Expose a host CUDA toolkit to the container when available. This keeps the
# Compose file portable across Jetson (typically /usr/local/cuda-11.4) and x86
# desktop installs (typically /usr/local/cuda or /usr/local/cuda-12.x). When
# no toolkit exists, fall back to a tiny placeholder directory so the container
# can still start and CMake can cleanly choose the CPU path.
_DC_EMPTY_CUDA_DIR="${PROJECT_DIR}/docker/empty_cuda"
mkdir -p "${_DC_EMPTY_CUDA_DIR}"
if [[ -z "${CUDA_HOST_MOUNT:-}" ]]; then
    _dc_cuda_candidates=()
    if command -v nvcc >/dev/null 2>&1; then
        _dc_nvcc_dir="$(cd "$(dirname "$(command -v nvcc)")" && pwd)"
        _dc_cuda_candidates+=("$(dirname "${_dc_nvcc_dir}")")
    fi
    _dc_cuda_candidates+=(
        /usr/local/cuda
        /usr/local/cuda-12.8
        /usr/local/cuda-12.6
        /usr/local/cuda-12.4
        /usr/local/cuda-12.2
        /usr/local/cuda-12.0
        /usr/local/cuda-11.8
        /usr/local/cuda-11.6
        /usr/local/cuda-11.4
    )
    for _dc_cuda_root in "${_dc_cuda_candidates[@]}"; do
        if [[ -n "${_dc_cuda_root}" && -x "${_dc_cuda_root}/bin/nvcc" ]]; then
            export CUDA_HOST_MOUNT="${_dc_cuda_root}"
            break
        fi
    done
fi
export CUDA_HOST_MOUNT="${CUDA_HOST_MOUNT:-${_DC_EMPTY_CUDA_DIR}}"

# ── wrapper command selection ──────────────────────────────────────────
# Support both Compose v2 (`docker compose`) and Compose v1 (`docker-compose`).
# Some snap-based Docker installs ship a broken `/snap/bin/docker-compose`
# wrapper for non-interactive shells while the real v2 plugin binary still
# exists on disk, so keep a direct-plugin fallback as well.
if docker compose version >/dev/null 2>&1; then
    DC_CMD=(docker compose)
elif command -v docker-compose >/dev/null 2>&1 && docker-compose version >/dev/null 2>&1; then
    DC_CMD=(docker-compose)
elif [[ -x /snap/docker/current/usr/libexec/docker/cli-plugins/docker-compose ]] \
    && /snap/docker/current/usr/libexec/docker/cli-plugins/docker-compose version >/dev/null 2>&1; then
    DC_CMD=(/snap/docker/current/usr/libexec/docker/cli-plugins/docker-compose)
else
    echo "No working Compose command found (checked 'docker compose', 'docker-compose', and snap plugin path)." >&2
    return 1 2>/dev/null || exit 1
fi

# ── ROS 2 DDS over Tailscale ───────────────────────────────────────────
# ROS_DDS_MODE=tailscale is resolved here on the host, because the entrypoint
# baked into the image only knows eth+shm, eth-only and local. The container
# uses host networking, so the host's tailscale0 address is the container's
# too. The eth+shm profile whitelists ROS_ETH_INTERFACE_IP, so pointing it at
# tailscale0 sends DDS through the tunnel, with SHM for same-machine traffic.
# Tailscale carries no multicast, so list the other machine's Tailscale IP in
# ROS_STATIC_PEERS (semicolon-separated). Both reach the container through the
# environment block of docker-compose.yml. The address is captured when the
# container is created: recreate it after switching Tailscale profiles.
dc_resolve_dds_mode() {
    [[ "${ROS_DDS_MODE:-}" == "tailscale" ]] || return 0
    local ts_ip
    ts_ip="$(ip -4 -o addr show dev tailscale0 2>/dev/null \
        | awk '{ split($4, a, "/"); print a[1]; exit }')"
    if [[ -z "${ts_ip}" ]]; then
        echo "ROS_DDS_MODE=tailscale, but tailscale0 has no IPv4 address. Is Tailscale up on the right profile?" >&2
        return 1
    fi
    if [[ -z "${ROS_STATIC_PEERS:-}" ]]; then
        echo "WARNING: ROS_DDS_MODE=tailscale without ROS_STATIC_PEERS; no other machine will be discovered." >&2
    fi
    export ROS_DDS_MODE="eth+shm"
    export ROS_ETH_INTERFACE_IP="${ts_ip}"
    echo "DDS over Tailscale: whitelisting tailscale0 ${ts_ip}, static peers '${ROS_STATIC_PEERS:-}'." >&2
}

# ── environment for commands run in the container ──────────────────────
# DC_EXEC_ENV: optional space-separated NAME=VALUE list (no spaces inside a
# value; an empty value is allowed). Every `dcomp exec` / `xdcomp exec` then
# gets one `-e NAME=VALUE` per item, so the start_*.sh scripts run unchanged
# on another ROS domain or gz partition, e.g. from start_sim_session.sh:
#   DC_EXEC_ENV="ROS_DOMAIN_ID=78 ROS_STATIC_PEERS=" ./scripts/start_px4_sitl.sh
# Not read from .env / .env.local (set it per command). Unset = no change.
_dc_args=()
dc_exec_args() {
    _dc_args=("$@")
    [[ "${1:-}" == "exec" && -n "${DC_EXEC_ENV:-}" ]] || return 0
    local kv items extra=()
    read -r -a items <<< "${DC_EXEC_ENV}"
    for kv in "${items[@]}"; do
        extra+=(-e "${kv}")
    done
    _dc_args=(exec "${extra[@]}" "${@:2}")
}

# ── compose file set ───────────────────────────────────────────────────
# macOS (Docker Desktop) needs the overrides in docker/docker-compose.mac.yml
# (no nvidia runtime, no host networking, no udev). Add it automatically there
# so every helper script sees the same stack as a manual `docker compose` call.
DC_FILES=(-f "${COMPOSE_FILE}")
COMPOSE_MAC_FILE="${PROJECT_DIR}/docker/docker-compose.mac.yml"
if [[ "$(uname -s)" == "Darwin" && -f "${COMPOSE_MAC_FILE}" ]]; then
    DC_FILES+=(-f "${COMPOSE_MAC_FILE}")
fi

# The main checkout when PROJECT_DIR is a linked git worktree; nothing (and 0)
# otherwise, also without git or outside a repository.
dc_worktree_main() {
    command -v git >/dev/null 2>&1 || return 0
    local git_dir common
    # --git-common-dir may be relative and older git has no --path-format: resolve with cd.
    git_dir="$(cd "${PROJECT_DIR}" && d="$(git rev-parse --git-dir 2>/dev/null)" && cd "${d}" && pwd -P)" || return 0
    common="$(cd "${PROJECT_DIR}" && d="$(git rev-parse --git-common-dir 2>/dev/null)" && cd "${d}" && pwd -P)" || return 0
    [[ "${git_dir}" == "${common}" ]] || dirname "${common}"
}
# The compose subcommand in a dcomp argument list: the first word after
# docker compose's global options. Those that take a value skip it;
# --opt=value is one word; any other word starting with - is a flag.
dc_compose_subcommand() {
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --ansi|--env-file|-f|--file|--parallel|--profile|--progress|--project-directory|-p|--project-name)
                [[ $# -ge 2 ]] || return 0
                shift 2 ;;
            -*) shift ;;
            *)  printf '%s' "$1"; return 0 ;;
        esac
    done
}
# Worktree guard (see the header): returns 1 for up/create/run from a worktree.
dc_worktree_guard() {
    [[ "${DC_ALLOW_WORKTREE:-}" != 1 ]] || return 0
    local sub main
    sub="$(dc_compose_subcommand "$@")"
    case "${sub}" in up|create|run) ;; *) return 0 ;; esac
    main="$(dc_worktree_main)"
    [[ -n "${main}" ]] || return 0
    echo "dc.sh: refusing 'compose ${sub}' from the git worktree ${PROJECT_DIR}: it would recreate the shared container with the worktree at /workspace. Run it from the main checkout ${main} (DC_ALLOW_WORKTREE=1 overrides)." >&2
    return 1
}
# ── wrappers ───────────────────────────────────────────────────────────
# dcomp  — run docker compose (returns to caller; safe for multi-call scripts)
# xdcomp — exec docker compose (replaces current process; use as last command)
#           Needed because `exec` only works with external commands, not functions.
dcomp() {
    dc_worktree_guard "$@" || return 1
    dc_resolve_dds_mode || return 1
    dc_exec_args "$@"
    "${DC_CMD[@]}" "${DC_FILES[@]}" "${_dc_args[@]}"
}
xdcomp() {
    dc_worktree_guard "$@" || return 1
    dc_resolve_dds_mode || return 1
    dc_exec_args "$@"
    exec "${DC_CMD[@]}" "${DC_FILES[@]}" "${_dc_args[@]}"
}
