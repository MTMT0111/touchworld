from __future__ import annotations

import argparse
import asyncio
import json
import math
from pathlib import Path
import time
from typing import Any

from server.gateway.runtime import TouchWorldRuntimeEngine
from server.gateway.standalone_server import StandaloneTwinServer, encode_ws_text_frame

_PROJECT_ROOT = Path(__file__).resolve().parents[2]
_TWIN_UI_PATH = _PROJECT_ROOT / "twin_ui" / "index.html"


class TouchWorldGatewayController:
    """
    统一管理 TouchWorld 50Hz 引擎、双向 UDP、15Hz WebSocket 孪生广播与 REST 控制指令。
    同时兼容 FastAPI+Uvicorn 与零依赖 StandaloneTwinServer 两种后端模式。
    """

    def __init__(self, enable_udp: bool = True):
        self.engine = TouchWorldRuntimeEngine()
        self.enable_udp = enable_udp
        self.t0 = time.monotonic()
        self.engine.set_scenario("stairs", 0.0)
        self._tick_count = 0
        self._started = False
        self._loop_task: asyncio.Task | None = None
        self.fastapi_clients: set[Any] = set()
        self.stdlib_clients: set[asyncio.StreamWriter] = set()

    def now(self) -> float:
        return time.monotonic() - self.t0

    async def start(self) -> None:
        if self._started:
            return
        self._started = True
        if self.enable_udp:
            try:
                self.engine.open_udp_socket()
            except OSError:
                pass
        self._loop_task = asyncio.create_task(self._run_loop())

    async def stop(self) -> None:
        self._started = False
        if self._loop_task is not None:
            self._loop_task.cancel()
            try:
                await self._loop_task
            except asyncio.CancelledError:
                pass
            self._loop_task = None
        self.engine.close_udp_socket()

    async def _run_loop(self) -> None:
        while self._started:
            now = self.now()
            self.engine.poll_uplink_udp(now)

            if self.engine.auto_sweep:
                # 与 UI 约定一致：slider 正向为右偏，世界坐标系右偏对应负 yaw
                slider_deg = 36.0 * math.sin(now * 1.45)
                self.engine.set_hand_yaw_deg(-slider_deg)

            self.engine.step_scenario_frame(now)
            include_voxels = (self._tick_count % 5 == 0)
            pkt = self.engine.step_once(now, include_voxels=include_voxels)
            self.engine.send_downlink_udp(pkt, now)

            if self._tick_count % 3 == 0:
                await self._broadcast_snapshot(self.engine.latest_twin_snapshot)
            self._tick_count += 1
            await asyncio.sleep(0.02)  # 50Hz

    async def _broadcast_snapshot(self, snapshot: dict) -> None:
        if not snapshot:
            return
        if self.fastapi_clients:
            dead_fa = []
            for ws in list(self.fastapi_clients):
                try:
                    await ws.send_json(snapshot)
                except Exception:
                    dead_fa.append(ws)
            for ws in dead_fa:
                self.fastapi_clients.discard(ws)

        if self.stdlib_clients:
            frame = encode_ws_text_frame(json.dumps(snapshot, ensure_ascii=False))
            dead_std = []
            for writer in list(self.stdlib_clients):
                try:
                    writer.write(frame)
                    await writer.drain()
                except Exception:
                    dead_std.append(writer)
            for writer in dead_std:
                self.stdlib_clients.discard(writer)

    def apply_command(self, payload: dict[str, Any]) -> dict[str, Any]:
        now = self.now()
        cmd = str(payload.get("type", payload.get("command", ""))).strip()

        if cmd == "set_scenario":
            scen = str(payload.get("scenario", "stairs"))
            self.engine.set_scenario(scen, now)
        elif cmd == "set_hand_yaw":
            # 接收 UI 左负右正角度，转换为世界右手系 (+Y左) 航向角
            ui_deg = float(payload.get("yaw_deg", 0.0))
            self.engine.auto_sweep = False
            self.engine.set_hand_yaw_deg(-ui_deg)
        elif cmd == "set_auto_sweep":
            self.engine.auto_sweep = bool(payload.get("enabled", False))
            if self.engine.auto_sweep and self.engine.fsm.mode == 0:
                from server.interaction.mode_fsm import InteractionMode

                self.engine.fsm.mode = InteractionMode.PROBE
        elif cmd == "move_user":
            self.engine.move_user(float(payload.get("dx", 0.0)), float(payload.get("dy", 0.0)), now)
        elif cmd == "reset_pos":
            self.engine.set_scenario(self.engine.scenario_name, now)
        elif cmd == "set_head_turn":
            self.engine.head_turned_away = bool(payload.get("turned_away", False))
        elif cmd == "button_event":
            btn = int(payload.get("btn_event", 1))
            self.engine.handle_button_event(btn, now)
        elif cmd == "voice_query":
            q = str(payload.get("query", "前面挡路是啥"))
            return {"status": "ok", "voice": self.engine.handle_voice_query(q, now)}
        elif cmd == "watchdog_test":
            self.engine.inject_watchdog_test(now, float(payload.get("duration_sec", 1.4)))
        elif cmd == "calib_update":
            applied = self.engine.apply_calibration_patch(payload.get("calibration", payload))
            return {"status": "ok", "applied": applied}
        elif cmd == "calib_wizard":
            action = str(payload.get("action", "start"))
            return {"status": "ok", "wizard": self.engine.handle_calib_wizard(action)}
        else:
            return {"status": "error", "detail": f"Unknown command: {cmd}"}

        self.engine.step_once(now, include_voxels=True)
        return {"status": "ok", "snapshot": self.engine.latest_twin_snapshot}

    def handle_http_sync(self, method: str, path: str, body: bytes) -> tuple[int, str, bytes]:
        if method == "GET" and path in ("/", "/index.html"):
            if _TWIN_UI_PATH.exists():
                return 200, "text/html; charset=utf-8", _TWIN_UI_PATH.read_bytes()
            return 404, "text/plain; charset=utf-8", b"twin_ui/index.html not found"

        if method == "GET" and path == "/api/health":
            data = {
                "status": "ok",
                "scenario": self.engine.scenario_name,
                "mode": self.engine.fsm.mode.name,
                "udp": {
                    "glove_addr": list(self.engine.glove_addr),
                    "listen_port": self.engine.listen_port,
                    "rx_count": self.engine.uplink_rx_count,
                    "tx_count": self.engine.downlink_tx_count,
                },
            }
            return 200, "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode("utf-8")

        if method == "GET" and path == "/api/state":
            self.engine.step_once(self.now(), include_voxels=True)
            return (
                200,
                "application/json; charset=utf-8",
                json.dumps(self.engine.latest_twin_snapshot, ensure_ascii=False).encode("utf-8"),
            )

        if method == "POST":
            try:
                parsed = json.loads(body.decode("utf-8")) if body else {}
            except Exception:
                return 400, "application/json; charset=utf-8", b'{"status":"error","detail":"invalid json"}'

            if path == "/api/calib":
                res = self.apply_command({"type": "calib_update", "calibration": parsed})
            elif path == "/api/calib/wizard":
                res = self.apply_command({"type": "calib_wizard", **parsed})
            elif path == "/api/scenario":
                res = self.apply_command({"type": "set_scenario", **parsed})
            elif path == "/api/voice":
                res = self.apply_command({"type": "voice_query", **parsed})
            elif path == "/api/command":
                res = self.apply_command(parsed)
            else:
                return 404, "application/json; charset=utf-8", b'{"status":"error","detail":"not found"}'

            status = 200 if res.get("status") == "ok" else 400
            return status, "application/json; charset=utf-8", json.dumps(res, ensure_ascii=False).encode("utf-8")

        return 404, "application/json; charset=utf-8", b'{"status":"error","detail":"not found"}'


controller = TouchWorldGatewayController(enable_udp=True)
engine = controller.engine  # 向后兼容直接导入 `engine` 的脚本/测试

try:
    from fastapi import FastAPI, WebSocket, WebSocketDisconnect
    from fastapi.responses import HTMLResponse, JSONResponse
    from pydantic import BaseModel

    app = FastAPI(title="TouchWorld TwinUI & Calibration Gateway")

    class CalibrationPatch(BaseModel):
        u_thresh: float = 0.45
        tau_0_sec: float = 3.0
        gain_left: float = 1.0
        gain_center: float = 1.0
        gain_right: float = 1.0
        min_floor_rtp: int = 18

    @app.on_event("startup")
    async def _on_startup() -> None:
        await controller.start()

    @app.on_event("shutdown")
    async def _on_shutdown() -> None:
        await controller.stop()

    @app.get("/", response_class=HTMLResponse)
    def serve_twin_ui() -> HTMLResponse:
        if _TWIN_UI_PATH.exists():
            return HTMLResponse(_TWIN_UI_PATH.read_text(encoding="utf-8"))
        return HTMLResponse("<h1>twin_ui/index.html not found</h1>", status_code=404)

    @app.get("/api/health")
    def get_health() -> JSONResponse:
        _, _, raw = controller.handle_http_sync("GET", "/api/health", b"")
        return JSONResponse(json.loads(raw.decode("utf-8")))

    @app.get("/api/state")
    def get_state() -> JSONResponse:
        _, _, raw = controller.handle_http_sync("GET", "/api/state", b"")
        return JSONResponse(json.loads(raw.decode("utf-8")))

    @app.post("/api/calib")
    def update_calibration(patch: CalibrationPatch) -> dict:
        """支持定向行走康复师或路演人员在线热调触觉灵敏度与盲区阈值"""
        return controller.apply_command({"type": "calib_update", "calibration": patch.model_dump()})

    @app.post("/api/calib/wizard")
    def calib_wizard(payload: dict) -> dict:
        return controller.apply_command({"type": "calib_wizard", **payload})

    @app.post("/api/scenario")
    def switch_scenario(payload: dict) -> dict:
        return controller.apply_command({"type": "set_scenario", **payload})

    @app.post("/api/voice")
    def voice_query(payload: dict) -> dict:
        return controller.apply_command({"type": "voice_query", **payload})

    @app.post("/api/command")
    def run_command(payload: dict) -> dict:
        return controller.apply_command(payload)

    @app.websocket("/ws/twin")
    async def websocket_twin_stream(ws: WebSocket) -> None:
        """15Hz 低延迟双向数字孪生 WebSocket 通道"""
        await ws.accept()
        await controller.start()
        controller.fastapi_clients.add(ws)
        controller.engine.step_once(controller.now(), include_voxels=True)
        await ws.send_json(controller.engine.latest_twin_snapshot)
        try:
            while True:
                msg = await ws.receive_json()
                if isinstance(msg, dict):
                    res = controller.apply_command(msg)
                    await ws.send_json(controller.engine.latest_twin_snapshot)
                    if "voice" in res:
                        await ws.send_json({"event": "voice", **res["voice"]})
        except WebSocketDisconnect:
            controller.fastapi_clients.discard(ws)

except ImportError:
    app = None  # type: ignore


async def run_standalone_async(host: str = "127.0.0.1", port: int = 8765) -> None:
    async def on_ws_msg(msg: dict) -> None:
        controller.apply_command(msg)

    srv_impl = StandaloneTwinServer(
        http_handler=controller.handle_http_sync,
        ws_clients=controller.stdlib_clients,
        ws_message_handler=on_ws_msg,
    )
    await controller.start()
    server = await asyncio.start_server(srv_impl.handle_client, host, port)
    print(f"TouchWorld TwinUI & UDP Gateway listening on http://{host}:{port} (standalone stdlib mode)")
    try:
        async with server:
            await server.serve_forever()
    finally:
        await controller.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description="TouchWorld TwinUI & Calibration Gateway")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=controller.engine.config.network.twin_ws_port)
    parser.add_argument("--standalone", action="store_true", help="Force built-in stdlib HTTP/WS server")
    args = parser.parse_args()

    if not args.standalone and app is not None:
        try:
            import uvicorn  # type: ignore

            uvicorn.run(app, host=args.host, port=args.port)
            return
        except ImportError:
            pass

    try:
        asyncio.run(run_standalone_async(args.host, args.port))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
