"""CC-6a: Safety Gate — per-CommandType precondition checks."""
import logging
from typing import Any

from cc.network import NETWORK_MODES
from cc.readiness import arm_allowed, arm_refusal, get_readiness
from cc.telemetry_cache import TelemetryCache

logger = logging.getLogger(__name__)


class SafetyGate:
    """Validates command preconditions using telemetry cache state."""

    def __init__(self, cache: TelemetryCache, cfg: dict[str, Any]) -> None:
        self._cache = cache
        self._cfg = cfg

    async def check(self, cmd_type: str, params: dict[str, Any] | None = None) -> tuple[bool, str]:
        """Return (allowed, reason). Check preconditions for given command type."""
        # E-STOP always passes
        if cmd_type == "estop":
            return True, "E-STOP always allowed"

        # Record control is independent of vehicle/PX4 state.
        if cmd_type == "record":
            return True, "Record always allowed"

        # Check cache staleness
        health_data, health_stale = await self._cache.get("health")

        if cmd_type == "arm":
            return await self._check_arm(health_data, health_stale)
        elif cmd_type == "disarm":
            return True, "Disarm always allowed"
        elif cmd_type == "nav_goal":
            return await self._check_nav_goal(health_data, health_stale)
        elif cmd_type == "set_mode":
            return await self._check_set_mode(health_data, health_stale)
        elif cmd_type == "cancel_goal":
            return True, "Cancel goal always allowed"
        elif cmd_type == "drive":
            return await self._check_drive(health_data, health_stale)
        elif cmd_type in ("register_mode", "unregister_mode"):
            return await self._check_set_mode(health_data, health_stale)
        elif cmd_type == "set_ekf_origin":
            return await self._check_set_ekf_origin(health_data, health_stale)
        elif cmd_type == "set_network_mode":
            return await self._check_set_network_mode(params, health_data, health_stale)

        return False, f"Unknown command type: {cmd_type}"

    async def _check_arm(self, health: Any, stale: bool) -> tuple[bool, str]:
        if stale or health is None:
            return False, "Telemetry stale — cannot arm"

        px4 = health.px4
        if not px4.connected:
            return False, "PX4 not connected — cannot arm"

        readiness = get_readiness(health)
        if readiness is None:
            # Older rover software sends no verdict: PX4's own checks decide.
            if not px4.armable:
                return False, "PX4 preflight checks failed — cannot arm"
            return True, "Arm preconditions met"

        # The rover's verdict decides. It covers PX4's checks and adds what PX4
        # does not know (drive battery, a dark room, a part being restarted),
        # and the refusal names the part to check.
        if not arm_allowed(readiness):
            return False, arm_refusal(readiness)

        return True, "Arm preconditions met"

    async def _check_nav_goal(self, health: Any, stale: bool) -> tuple[bool, str]:
        px4, px4_stale = await self._cache.get_effective_px4()

        if px4_stale or px4 is None:
            return False, "Telemetry stale — cannot navigate"

        if not px4.armed:
            return False, "Not armed — cannot navigate"

        return True, "Nav goal preconditions met"

    async def _check_set_mode(self, health: Any, stale: bool) -> tuple[bool, str]:
        if stale or health is None:
            return False, "Telemetry stale — cannot change mode"

        if not health.px4.connected:
            return False, "PX4 not connected — cannot change mode"

        return True, "Set mode preconditions met"

    async def _check_set_ekf_origin(self, health: Any, stale: bool) -> tuple[bool, str]:
        if stale or health is None:
            return False, "Telemetry stale — cannot set the EKF origin"

        if not health.px4.connected:
            return False, "PX4 not connected — cannot set the EKF origin"
        # Moving the origin re-references PX4's global position mid-drive.
        if health.px4.armed:
            return False, "Armed — disarm before changing the EKF origin"

        return True, "EKF origin preconditions met"

    async def _check_set_network_mode(self, params: Any, health: Any,
                                      stale: bool) -> tuple[bool, str]:
        mode = params.get("mode") if isinstance(params, dict) else None
        if mode not in NETWORK_MODES:
            return False, f"Network mode must be auto, rover or home, got {mode!r}"

        if stale or health is None:
            return False, "Telemetry stale — cannot change the Wi-Fi"
        # Every change of network cuts the connection to the rover for a while,
        # E-STOP and Disarm included. The rover refuses it while armed as well.
        if health.px4.armed:
            return False, ("Disarm before changing the Wi-Fi: the page loses its "
                           "connection while the rover switches.")

        return True, "Network mode preconditions met"

    async def _check_drive(self, health: Any, stale: bool) -> tuple[bool, str]:
        px4, px4_stale = await self._cache.get_effective_px4()

        if px4_stale or px4 is None:
            return False, "Telemetry stale — cannot drive"

        if not px4.connected:
            return False, "PX4 not connected — cannot drive"
        if not px4.armed:
            return False, "Not armed — cannot drive"

        return True, "Drive preconditions met"
