"""Dashboard server: the addresses it listens on."""
import asyncio
import json
import logging
import socket
import sys
import urllib.request

import pytest

from cc.dashboard_server import DashboardServer, listen_hosts, open_listen_sockets
from cc.event_bus import EventBus
from cc.telemetry_cache import TelemetryCache

# An address that is on no machine (TEST-NET-1, reserved for documentation).
NOT_ON_THIS_MACHINE = "192.0.2.10"


# ── dashboard.host / dashboard.hosts ─────────────────────────────────


def test_host_alone_keeps_working():
    assert listen_hosts({"host": "127.0.0.1", "port": 8080}) == ["127.0.0.1"]


def test_without_host_and_hosts_the_old_default_applies():
    assert listen_hosts({}) == ["0.0.0.0"]


def test_hosts_lists_several_addresses_in_order():
    assert listen_hosts({"hosts": ["127.0.0.1", "10.43.0.1", "::1"]}) == [
        "127.0.0.1", "10.43.0.1", "::1"]


def test_hosts_replaces_host():
    assert listen_hosts({"host": "0.0.0.0", "hosts": ["127.0.0.1"]}) == ["127.0.0.1"]


def test_hosts_left_empty_in_yaml_means_not_set():
    # `hosts:` with every entry commented out loads as None.
    assert listen_hosts({"host": "127.0.0.1", "hosts": None}) == ["127.0.0.1"]


def test_one_address_as_a_string_is_accepted():
    assert listen_hosts({"hosts": "10.43.0.1"}) == ["10.43.0.1"]


def test_an_address_is_listed_once_and_without_spaces():
    assert listen_hosts({"hosts": ["127.0.0.1", " 10.43.0.1 ", "127.0.0.1"]}) == [
        "127.0.0.1", "10.43.0.1"]


@pytest.mark.parametrize("hosts", [[], [""], ["   "], ["127.0.0.1", 8080], [None], 8080, {"a": 1}])
def test_a_hosts_that_is_not_a_list_of_addresses_is_an_error(hosts):
    # No fallback to `host` here: its default is every network.
    with pytest.raises(ValueError, match="dashboard.hosts"):
        listen_hosts({"host": "127.0.0.1", "hosts": hosts})


def test_the_shipped_config_listens_on_this_machine_only():
    import yaml
    from pathlib import Path

    config = Path(__file__).resolve().parents[1] / "config" / "control_center.yaml"
    dashboard = yaml.safe_load(config.read_text())["dashboard"]
    assert listen_hosts(dashboard) == ["127.0.0.1"]
    assert dashboard["port"] == 8080


# ── Sockets ──────────────────────────────────────────────────────────


def _close(sockets: list[socket.socket]) -> None:
    for sock in sockets:
        sock.close()


def test_one_socket_per_address():
    sockets = open_listen_sockets(["127.0.0.1", "127.0.0.2"], 0)
    try:
        assert [sock.getsockname()[0] for sock in sockets] == ["127.0.0.1", "127.0.0.2"]
    finally:
        _close(sockets)


@pytest.fixture
def unknown_name(monkeypatch):
    """A host name that does not resolve, without asking a name server."""
    name = "no-such-host"
    real_getaddrinfo = socket.getaddrinfo

    def getaddrinfo(host, *args, **kwargs):
        if host == name:
            raise socket.gaierror(socket.EAI_NONAME, "Name or service not known")
        return real_getaddrinfo(host, *args, **kwargs)

    monkeypatch.setattr(socket, "getaddrinfo", getaddrinfo)
    return name


def test_a_name_that_does_not_resolve_is_left_out(unknown_name, caplog):
    with caplog.at_level(logging.ERROR, logger="cc.dashboard_server"):
        sockets = open_listen_sockets([unknown_name, "127.0.0.1"], 0)
    try:
        assert [sock.getsockname()[0] for sock in sockets] == ["127.0.0.1"]
        assert f"{unknown_name} is not a usable address" in caplog.text
    finally:
        _close(sockets)


def test_an_address_whose_port_is_taken_is_left_out(caplog):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as taken:
        taken.bind(("127.0.0.1", 0))
        taken.listen()
        port = taken.getsockname()[1]
        with caplog.at_level(logging.ERROR, logger="cc.dashboard_server"):
            sockets = open_listen_sockets(["127.0.0.1", "127.0.0.2"], port)
        try:
            assert [sock.getsockname() for sock in sockets] == [("127.0.0.2", port)]
            assert f"cannot listen on http://127.0.0.1:{port}" in caplog.text
        finally:
            _close(sockets)


def test_no_usable_address_at_all_is_an_error(unknown_name):
    with pytest.raises(OSError, match="none of the addresses"):
        open_listen_sockets([unknown_name], 0)


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="binding ahead of the address is Linux only")
def test_an_address_not_on_this_machine_yet_is_opened_in_advance(caplog):
    # Without this the Control Center on the rover would have to start after
    # every network it serves, or be restarted when one comes up.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as plain:
        with pytest.raises(OSError):
            plain.bind((NOT_ON_THIS_MACHINE, 0))

    with caplog.at_level(logging.WARNING, logger="cc.dashboard_server"):
        sockets = open_listen_sockets(["127.0.0.1", NOT_ON_THIS_MACHINE], 0)
    try:
        assert [sock.getsockname()[0] for sock in sockets] == ["127.0.0.1", NOT_ON_THIS_MACHINE]
        assert f"{NOT_ON_THIS_MACHINE} is not an address of this machine yet" in caplog.text
    finally:
        _close(sockets)


# ── One app on several addresses ─────────────────────────────────────


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _get_json(url: str) -> dict:
    with urllib.request.urlopen(url, timeout=5) as response:
        return json.loads(response.read())


def test_the_page_answers_on_every_address_listed():
    port = _free_port()

    async def run() -> list[dict]:
        bus = EventBus()
        dashboard = DashboardServer(
            bus, TelemetryCache(bus, {}), gateway=None, ack_tracker=None,
            cfg={"hosts": ["127.0.0.1", "127.0.0.2"], "port": port})
        await dashboard.start()
        try:
            for _ in range(100):
                if dashboard._server.started:
                    break
                await asyncio.sleep(0.05)
            assert dashboard._server.started
            loop = asyncio.get_running_loop()
            return [
                await loop.run_in_executor(None, _get_json, f"http://{host}:{port}/api/hw_mode")
                for host in ("127.0.0.1", "127.0.0.2")
            ]
        finally:
            await dashboard.stop()
            await dashboard._serve_task

    assert asyncio.run(run()) == [{}, {}]
