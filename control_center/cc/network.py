"""The rover's Wi-Fi, as the Control Center handles it (design D6).

The rover is on its home Wi-Fi or on its own network. rover-network.service on
the rover decides which; the operator only chooses the mode, and rover_monitor
reports the state as RoverHealth.network. This module holds what the backend
needs of it. The page applies the same rules in ui/src/network.js.
"""
from typing import Any

# SetNetworkMode.mode: the operator's choice. "auto" is home Wi-Fi when a known
# network connects, otherwise the rover's own; "rover" is always its own;
# "home" is never its own.
NETWORK_MODES = ("auto", "rover", "home")


def get_network(health: Any) -> Any | None:
    """Return the network state of a health message, or None when it carries none.

    Older rover software does not send the field, and the rover leaves it out
    while its network service reports nothing. A state that names neither the
    mode nor the active network says nothing either and is treated the same way.
    """
    if health is None or not health.HasField("network"):
        return None
    network = health.network
    return network if (network.mode or network.active) else None
