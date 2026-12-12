"""CC-5: Dashboard Server — FastAPI REST + WebSocket endpoints."""
import asyncio
import errno
import json
import logging
import socket
import sys
from typing import Any

from cc.ego import costmap_to_dict, ego_to_dict, semantic_map_to_dict
from cc.event_bus import EventBus
from cc.telemetry_cache import TelemetryCache

logger = logging.getLogger(__name__)

try:
    from fastapi import FastAPI, WebSocket, WebSocketDisconnect
    from fastapi.staticfiles import StaticFiles
    from fastapi.responses import FileResponse
    import uvicorn
    HAS_FASTAPI = True
except ImportError:
    HAS_FASTAPI = False
    logger.warning("fastapi/uvicorn not installed — dashboard disabled")

# Protobuf
try:
    from google.protobuf.json_format import MessageToDict
except ImportError:
    MessageToDict = None

# Linux socket option: bind to an address that is not on this machine (yet).
# Python's socket module has no name for it.
_IP_FREEBIND = 15


def listen_hosts(cfg: dict[str, Any]) -> list[str]:
    """Addresses the page listens on, from the dashboard config.

    `hosts` (a list, or one address as a string) replaces `host` when it is
    set. Each address is returned once, in the order given. A `hosts` that is
    empty or holds something other than addresses is an error: guessing here
    could open the page, which can arm and drive the rover, to a network it
    was not meant for.
    """
    hosts = cfg.get("hosts")
    if hosts is None:
        return [cfg.get("host", "0.0.0.0")]
    if isinstance(hosts, str):
        hosts = [hosts]
    if not isinstance(hosts, (list, tuple)) or not hosts:
        raise ValueError(f"dashboard.hosts must be a list of addresses, got {hosts!r}")

    result: list[str] = []
    for host in hosts:
        if not isinstance(host, str) or not host.strip():
            raise ValueError(f"dashboard.hosts: {host!r} is not an address")
        host = host.strip()
        if host not in result:
            result.append(host)
    return result


def _bind(family: int, sockaddr: tuple) -> tuple[socket.socket, bool]:
    """Bind one listening socket. Return it and whether its address is still missing."""
    sock = socket.socket(family, socket.SOCK_STREAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if family == socket.AF_INET6:
            # IPv6 only, so that "::" and "0.0.0.0" can both be listed.
            sock.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
        try:
            sock.bind(sockaddr)
            return sock, False
        except OSError as exc:
            if exc.errno != errno.EADDRNOTAVAIL or not sys.platform.startswith("linux"):
                raise
        # The address is not on this machine yet, e.g. a Wi-Fi interface that
        # comes up after the Control Center. Bind it in advance: connections
        # arrive as soon as the address exists, without a restart.
        sock.setsockopt(socket.IPPROTO_IP, _IP_FREEBIND, 1)
        sock.bind(sockaddr)
        return sock, True
    except BaseException:
        sock.close()
        raise


def _url(sockaddr: tuple) -> str:
    host, port = sockaddr[0], sockaddr[1]
    return f"http://[{host}]:{port}" if ":" in host else f"http://{host}:{port}"


def open_listen_sockets(hosts: list[str], port: int) -> list[socket.socket]:
    """Bind a TCP socket for every address; one server then serves them all.

    An address that cannot be opened is logged and left out, so the page stays
    reachable on the others. Only when none can be opened is that an error.
    """
    sockets: list[socket.socket] = []
    seen: set[tuple] = set()
    for host in hosts:
        try:
            infos = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
        except socket.gaierror as exc:
            logger.error("Dashboard: %s is not a usable address: %s", host, exc)
            continue
        for family, _type, _proto, _name, sockaddr in infos:
            if (family, sockaddr) in seen:
                continue
            seen.add((family, sockaddr))
            try:
                sock, missing = _bind(family, sockaddr)
            except OSError as exc:
                logger.error("Dashboard: cannot listen on %s: %s", _url(sockaddr), exc)
                continue
            sockets.append(sock)
            if missing:
                logger.warning(
                    "Dashboard: %s is not an address of this machine yet; "
                    "the page answers at %s once it is", sockaddr[0], _url(sock.getsockname()))
            else:
                logger.info("Dashboard listening on %s", _url(sock.getsockname()))
    if not sockets:
        raise OSError(f"Dashboard: none of the addresses {hosts} could be opened on port {port}")
    return sockets


class DashboardServer:
    """FastAPI-based dashboard with REST and WebSocket endpoints."""

    def __init__(self, bus: EventBus, cache: TelemetryCache,
                 gateway: Any, ack_tracker: Any,
                 cfg: dict[str, Any]) -> None:
        self._bus = bus
        self._cache = cache
        self._gateway = gateway
        self._ack_tracker = ack_tracker
        # `hosts` (several addresses) replaces `host` when it is set.
        self._hosts = listen_hosts(cfg)
        self._bind_each_host = cfg.get("hosts") is not None
        self._host = self._hosts[0]
        self._port = cfg.get("port", 8080)
        self._ws_rate_hz = cfg.get("ws_health_rate_hz", 2.0)
        # Default EKF origin offered in the UI (config: ekf_origin).
        origin = cfg.get("ekf_origin", {}) or {}
        self._ekf_origin_default = {
            "latitude_deg": float(origin.get("latitude_deg", 51.4934)),
            "longitude_deg": float(origin.get("longitude_deg", 7.4120)),
            "altitude_m": float(origin.get("altitude_m", 100.0)),
        }

        self._app: Any = None
        self._server: Any = None
        self._serve_task: Any = None
        self._health_ws_clients: set[Any] = set()
        self._alert_ws_clients: set[Any] = set()
        self._cmd_ack_ws_clients: set[Any] = set()
        self._ego_ws_clients: set[Any] = set()
        self._ego_costmap_ws_clients: set[Any] = set()
        self._ego_semantic_map_ws_clients: set[Any] = set()
        # Latest motion state, costmap and semantic map (ego view) as the page
        # reads them; None until the rover sends one (older rover software
        # never does).
        self._ego: dict | None = None
        self._ego_costmap: dict | None = None
        self._ego_semantic_map: dict | None = None
        self._hw_mode: dict[str, str] = {}

        if HAS_FASTAPI:
            self._build_app()

        self._px4_hw: dict = {}  # latest PX4 HW metrics from MAVLink

        # Subscribe to events for WS broadcast
        bus.subscribe("evt.health", self._broadcast_health)
        bus.subscribe("evt.alert", self._broadcast_alert)
        bus.subscribe("evt.cmd_ack_resolved", self._broadcast_cmd_ack)
        bus.subscribe("evt.px4_hw", self._on_px4_hw)
        bus.subscribe("evt.ego", self._on_ego)
        bus.subscribe("evt.ego_costmap", self._on_ego_costmap)
        bus.subscribe("evt.ego_semantic_map", self._on_ego_semantic_map)

    def _build_app(self) -> None:
        self._app = FastAPI(title="Rover Control Center")

        @self._app.get("/api/status")
        async def get_status() -> dict:
            all_data = await self._cache.get_all()
            result = {}
            for key, (data, stale) in all_data.items():
                if data is not None and MessageToDict:
                    result[key] = {"data": MessageToDict(data), "stale": stale}
                else:
                    result[key] = {"data": None, "stale": stale}
            if MessageToDict:
                effective_health, effective_stale = await self._cache.get_effective_health()
                health_dict = MessageToDict(effective_health) if effective_health is not None else None
                # Merge PX4 HW metrics (CPU/RAM) into the health px4 sub-dict
                if health_dict and self._px4_hw and "px4" in health_dict:
                    if "cpu_load_pct" in self._px4_hw:
                        health_dict["px4"]["cpuLoadPct"] = self._px4_hw["cpu_load_pct"]
                    if "ram_usage_pct" in self._px4_hw:
                        health_dict["px4"]["ramUsagePct"] = self._px4_hw["ram_usage_pct"]
                result["health"] = {
                    "data": health_dict,
                    "stale": effective_stale,
                }
            return result

        @self._app.post("/api/command")
        async def post_command(body: dict) -> dict:
            cmd_type = body.get("cmd_type", "")
            params = body.get("params", {})
            issued_by = body.get("issued_by", "dashboard")
            try:
                cmd_id = await self._gateway.send_command(
                    cmd_type, params, issued_by)
                return {"cmd_id": cmd_id, "status": "sent"}
            except ValueError as e:
                await self._ack_tracker.record_local_rejection(cmd_type, str(e))
                return {"error": str(e), "status": "rejected"}

        @self._app.get("/api/command/history")
        async def get_command_history() -> list:
            return self._ack_tracker.get_history()

        @self._app.get("/api/ekf_origin/default")
        async def get_ekf_origin_default() -> dict:
            return self._ekf_origin_default

        @self._app.get("/api/hw_mode")
        async def get_hw_mode() -> dict:
            return self._hw_mode

        @self._app.post("/api/hw_mode")
        async def set_hw_mode(body: dict) -> dict:
            self._hw_mode = {
                k: v for k, v in body.items()
                if isinstance(k, str) and v in ("hw", "mock")
            }
            logger.info("HW mode updated: %s", self._hw_mode)
            return self._hw_mode

        @self._app.get("/api/ego")
        async def get_ego() -> dict:
            # The latest motion state, or {} before the first one.
            return self._ego or {}

        @self._app.get("/api/ego_costmap")
        async def get_ego_costmap() -> dict:
            # The latest costmap around the rover, or {} before the first one.
            return self._ego_costmap or {}

        @self._app.get("/api/ego_semantic_map")
        async def get_ego_semantic_map() -> dict:
            # The latest semantic map (a course's lanes, bays, markers), or {}
            # before the first one.
            return self._ego_semantic_map or {}

        @self._app.get("/api/health/history")
        async def get_health_history() -> dict:
            # Return current cache snapshot (InfluxDB has historical data)
            all_data = await self._cache.get_all()
            result = {}
            for key, (data, stale) in all_data.items():
                if data is not None and MessageToDict:
                    result[key] = MessageToDict(data)
            effective_health, _ = await self._cache.get_effective_health()
            if effective_health is not None and MessageToDict:
                result["health"] = MessageToDict(effective_health)
            return result

        # Serve React SPA static files
        import os
        static_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "static")
        if os.path.isdir(static_dir):
            # Serve index.html for SPA root. no-cache makes browsers revalidate it on
            # every load (ETag), so a rebuilt UI shows up at once; the hashed files
            # under /assets can stay cached.
            @self._app.get("/")
            async def serve_root():
                return FileResponse(os.path.join(static_dir, "index.html"),
                                    headers={"Cache-Control": "no-cache"})

            # Serve static assets (JS, CSS, etc.)
            self._app.mount("/assets", StaticFiles(directory=os.path.join(static_dir, "assets")), name="assets")

        @self._app.websocket("/ws/health")
        async def ws_health(ws: WebSocket) -> None:
            await ws.accept()
            self._health_ws_clients.add(ws)
            try:
                if MessageToDict:
                    effective_health, _ = await self._cache.get_effective_health()
                    if effective_health is not None:
                        await ws.send_text(json.dumps(MessageToDict(effective_health)))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                self._health_ws_clients.discard(ws)

        @self._app.websocket("/ws/alerts")
        async def ws_alerts(ws: WebSocket) -> None:
            await ws.accept()
            self._alert_ws_clients.add(ws)
            try:
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                self._alert_ws_clients.discard(ws)

        @self._app.websocket("/ws/ego")
        async def ws_ego(ws: WebSocket) -> None:
            await ws.accept()
            self._ego_ws_clients.add(ws)
            try:
                # The last one first, as for health: the page tells a replay
                # from a live message by its seq.
                if self._ego is not None:
                    await ws.send_text(json.dumps(self._ego, separators=(",", ":")))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                self._ego_ws_clients.discard(ws)

        @self._app.websocket("/ws/ego_costmap")
        async def ws_ego_costmap(ws: WebSocket) -> None:
            await ws.accept()
            self._ego_costmap_ws_clients.add(ws)
            try:
                # The last costmap first: the rover sends none while Nav2
                # leaves it unchanged, so a page opened then would wait.
                if self._ego_costmap is not None:
                    await ws.send_text(json.dumps(self._ego_costmap, separators=(",", ":")))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                self._ego_costmap_ws_clients.discard(ws)

        @self._app.websocket("/ws/ego_semantic_map")
        async def ws_ego_semantic_map(ws: WebSocket) -> None:
            await ws.accept()
            self._ego_semantic_map_ws_clients.add(ws)
            try:
                # The last map first: the rover repeats it only every few
                # seconds, and a page should not wait for that.
                if self._ego_semantic_map is not None:
                    await ws.send_text(json.dumps(self._ego_semantic_map, separators=(",", ":")))
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                self._ego_semantic_map_ws_clients.discard(ws)

        @self._app.websocket("/ws/cmd_ack")
        async def ws_cmd_ack(ws: WebSocket) -> None:
            await ws.accept()
            self._cmd_ack_ws_clients.add(ws)
            try:
                while True:
                    await ws.receive_text()
            except WebSocketDisconnect:
                self._cmd_ack_ws_clients.discard(ws)

    async def start(self) -> None:
        if not HAS_FASTAPI or not self._app:
            logger.warning("Dashboard server disabled (missing FastAPI)")
            return
        config = uvicorn.Config(
            self._app, host=self._host, port=self._port, log_level="info")
        self._server = uvicorn.Server(config)
        if self._bind_each_host:
            # dashboard.hosts: one socket per address, all served by this one
            # server. Name lookups can block, so they stay off the event loop.
            sockets = await asyncio.get_running_loop().run_in_executor(
                None, open_listen_sockets, self._hosts, self._port)
            self._serve_task = asyncio.create_task(self._server.serve(sockets=sockets))
            logger.info("Dashboard server started on %d address(es), port %d",
                        len(sockets), self._port)
        else:
            self._serve_task = asyncio.create_task(self._server.serve())
            logger.info("Dashboard server started on %s:%d", self._host, self._port)

    async def stop(self) -> None:
        if self._server:
            self._server.should_exit = True
            logger.info("Dashboard server stopped")

    async def _on_px4_hw(self, data: Any = None, **kwargs: Any) -> None:
        if isinstance(data, dict):
            self._px4_hw = data

    async def _on_ego(self, data: Any = None, **kwargs: Any) -> None:
        if data is None:
            return
        self._ego = ego_to_dict(data)
        await self._send_to_each(self._ego_ws_clients, self._ego)

    async def _on_ego_costmap(self, data: Any = None, **kwargs: Any) -> None:
        if data is None:
            return
        self._ego_costmap = costmap_to_dict(data)
        await self._send_to_each(self._ego_costmap_ws_clients, self._ego_costmap)

    async def _on_ego_semantic_map(self, data: Any = None, **kwargs: Any) -> None:
        if data is None:
            return
        self._ego_semantic_map = semantic_map_to_dict(data)
        await self._send_to_each(self._ego_semantic_map_ws_clients, self._ego_semantic_map)

    @staticmethod
    async def _send_to_each(clients: set[Any], message: dict) -> None:
        """Sends one JSON message to every client; a client that fails is dropped."""
        if not clients:
            return
        payload = json.dumps(message, separators=(",", ":"))
        dead: set[Any] = set()
        for ws in clients:
            try:
                await ws.send_text(payload)
            except Exception:
                dead.add(ws)
        clients -= dead

    async def _broadcast_health(self, data: Any = None, **kwargs: Any) -> None:
        if not self._health_ws_clients or not MessageToDict:
            return
        effective_health, _ = await self._cache.get_effective_health()
        health_dict = MessageToDict(effective_health if effective_health is not None else data)
        # Merge PX4 HW metrics (CPU/RAM from MAVLink) into the px4 sub-dict
        if self._px4_hw and "px4" in health_dict:
            if "cpu_load_pct" in self._px4_hw:
                health_dict["px4"]["cpuLoadPct"] = self._px4_hw["cpu_load_pct"]
            if "ram_usage_pct" in self._px4_hw:
                health_dict["px4"]["ramUsagePct"] = self._px4_hw["ram_usage_pct"]
        payload = json.dumps(health_dict)
        dead: set[Any] = set()
        for ws in self._health_ws_clients:
            try:
                await ws.send_text(payload)
            except Exception:
                dead.add(ws)
        self._health_ws_clients -= dead

    async def _broadcast_alert(self, data: Any = None, **kwargs: Any) -> None:
        if not self._alert_ws_clients or not MessageToDict:
            return
        payload = json.dumps(MessageToDict(data))
        dead: set[Any] = set()
        for ws in self._alert_ws_clients:
            try:
                await ws.send_text(payload)
            except Exception:
                dead.add(ws)
        self._alert_ws_clients -= dead

    async def _broadcast_cmd_ack(self, data: Any = None, **kwargs: Any) -> None:
        if not self._cmd_ack_ws_clients:
            return
        payload = json.dumps(data if isinstance(data, dict) else kwargs)
        dead: set[Any] = set()
        for ws in self._cmd_ack_ws_clients:
            try:
                await ws.send_text(payload)
            except Exception:
                dead.add(ws)
        self._cmd_ack_ws_clients -= dead
