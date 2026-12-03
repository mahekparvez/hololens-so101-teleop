"""Authenticated pull-based WebSockets for pose and camera/state."""

import argparse
import asyncio
from contextlib import ExitStack
import hmac
import json
import os
from pathlib import Path
import secrets
import subprocess
import sys
import threading
from time import monotonic

from aiohttp import WSMsgType, web
from vr_teleop_kit.ik.so101_ik import SO101IKSolver

from .controller import Controller, PERIOD, TTL
from .protocol import decode
from .simulation import Simulation

KEY = web.AppKey("key", str)


async def receive(ws, timeout):
    message = await ws.receive(timeout=timeout)
    if message.type != WSMsgType.TEXT:
        raise ConnectionError("Expected text")
    payload = json.loads(message.data)
    if not isinstance(payload, dict):
        raise ValueError("Expected object")
    return payload


def create_app(controller, backend, key, hand, *, console=False):
    app = web.Application()
    app[KEY] = key
    active = {}
    camera_lock = asyncio.Lock()
    camera_at = float("-inf")

    async def open_socket(request):
        expected = "Bearer " + request.app[KEY]
        if not hmac.compare_digest(request.headers.get("Authorization", "").encode(), expected.encode()):
            raise web.HTTPUnauthorized()
        if request.path in active:
            raise web.HTTPConflict()
        ws = web.WebSocketResponse(max_msg_size=2048, heartbeat=5)
        active[request.path] = ws
        try:
            await ws.prepare(request)
        except BaseException:
            active.pop(request.path, None)
            raise
        return ws

    async def motion(request):
        ws = await open_socket(request)
        controller.stop("new session")
        last_seq, last_time = -1, -1
        try:
            if await receive(ws, 5) != {"v": 1, "kind": "ready"}:
                raise ValueError("Expected readiness handshake")
            while not ws.closed:
                token = secrets.token_hex(16)
                issued = monotonic()
                async with asyncio.timeout(TTL):
                    await ws.send_json({"v": 1, "kind": "tick", "token": token})
                    message = await receive(ws, TTL)
                now = monotonic()
                if now - issued >= TTL or message.get("token") != token:
                    raise ValueError("Stale challenge")
                sample = decode(message, hand)
                if sample.seq <= last_seq or sample.time <= last_time:
                    raise ValueError("Stale sequence or timestamp")
                last_seq, last_time = sample.seq, sample.time
                if isinstance(backend, Simulation) or now - camera_at <= .65:
                    controller.accept(sample, now)
                else:
                    controller.stop("missing camera frames")
                await asyncio.sleep(PERIOD)
        except (ValueError, ConnectionError, TimeoutError):
            pass
        except Exception:
            controller.fault = True
            raise
        finally:
            try:
                controller.stop("motion session ended")
                await ws.close()
            finally:
                active.pop(request.path, None)
        return ws

    async def video(request):
        nonlocal camera_at
        ws = await open_socket(request)
        sent_frame = False
        try:
            while not ws.closed:
                if (await receive(ws, 3)).get("kind") != "frame":
                    break
                if sent_frame:
                    camera_at = monotonic()
                async with asyncio.timeout(2):
                    async with camera_lock:
                        if isinstance(backend, Simulation):
                            jpeg = backend.jpeg()
                        else:
                            # Keep ownership until the camera read actually finishes.
                            job = asyncio.create_task(asyncio.to_thread(backend.jpeg))
                            try:
                                jpeg = await asyncio.shield(job)
                            except asyncio.CancelledError:
                                await job
                                raise
                        state = controller.measured.tolist()
                        await ws.send_json({
                            "v": 1, "kind": "state", "q": state,
                            "simulation": isinstance(backend, Simulation),
                            "local": bool(controller.local), "enabled": bool(controller.enabled),
                            "reason": controller.reason,
                        })
                        await ws.send_bytes(jpeg)
                        sent_frame = True
                await asyncio.sleep(.1)
        except (ValueError, ConnectionError, TimeoutError, RuntimeError):
            pass
        finally:
            camera_at = float("-inf")
            try:
                controller.stop("camera session ended")
                await ws.close()
            finally:
                active.pop(request.path, None)
        return ws

    async def watchdog():
        while True:
            try:
                now = monotonic()
                controller.watchdog(now)
                if not isinstance(backend, Simulation) and now - camera_at > .65:
                    if controller.enabled:
                        controller.stop("camera timeout")
                controller.measured = backend.read()
            except Exception as error:
                print(f"Robot fault: {error}", file=sys.stderr)
                controller.fault = True
                controller.stop("robot fault")
                return
            await asyncio.sleep(PERIOD)

    def local(command):
        if command == "enable" and monotonic() - controller.last <= TTL:
            controller.allow()
        elif command == "stop":
            controller.stop("local software stop")
        else:
            print("Commands: enable (after headset is streaming), stop")

    async def lifecycle(_app):
        loop = asyncio.get_running_loop()
        task = asyncio.create_task(watchdog())
        if console:
            def read_console():
                for line in sys.stdin:
                    try:
                        loop.call_soon_threadsafe(local, line.strip())
                    except RuntimeError:
                        return
            threading.Thread(target=read_console, daemon=True).start()
        try:
            yield
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            finally:
                controller.stop("server shutdown")

    async def shutdown(_app):
        controller.stop("server shutdown")
        await asyncio.gather(*(ws.close() for ws in tuple(active.values())),
                             return_exceptions=True)

    app.on_shutdown.append(shutdown)
    app.cleanup_ctx.append(lifecycle)
    app.router.add_get("/motion", motion)
    app.router.add_get("/video", video)
    return app


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--hardware", action="store_true")
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    key = os.environ["TELEOP_KEY"]
    if len(key) < 32:
        parser.error("TELEOP_KEY must be at least 32 characters")
    if args.bind != "127.0.0.1":
        parser.error("Use a TLS reverse proxy with the backend on loopback")
    checkout = Path(os.environ.get("SO101_MODEL_DIR", ".deps/SO-ARM100"))
    revision = subprocess.check_output(["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True).strip()
    if revision != "141aea7bcac2744d92998e30268c413202a56f96":
        parser.error("Use the pinned SO-ARM100 checkout")
    ik = SO101IKSolver(checkout / "Simulation/SO101/so101_new_calib.urdf", mu=0)
    bounds = json.loads(os.environ["SO101_WORKSPACE"]) if args.hardware else [[-.45, -.45, .015], [.45, .45, .55]]
    pinch = (float(os.getenv("PINCH_CLOSED", ".17")), float(os.getenv("PINCH_OPEN", ".65")))
    hand = os.getenv("TELEOP_HAND", "Right")
    if hand not in ("Left", "Right"):
        parser.error("TELEOP_HAND must be Left or Right")
    with ExitStack() as stack:
        if args.hardware:
            from .hardware import Hardware
            backend = Hardware(stack)
        else:
            backend = Simulation(ik)
        controller = Controller(ik, backend, bounds, *pinch)
        app = create_app(controller, backend, key, hand, console=True)
        web.run_app(app, host=args.bind, port=args.port, shutdown_timeout=1)


if __name__ == "__main__":
    main()
