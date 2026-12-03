"""Synthetic headset for exercising the same WSS/WS endpoints without Unity."""

import argparse
import asyncio
from math import sin
import os

from aiohttp import ClientSession, ClientTimeout, WSMsgType


async def run(origin):
    headers = {"Authorization": "Bearer " + os.environ["TELEOP_KEY"]}
    async with ClientSession(headers=headers, timeout=ClientTimeout(total=5)) as session:
        async with session.ws_connect(origin + "/motion") as motion, session.ws_connect(origin + "/video") as video:
            print("Waiting for local enable. Type enable in the simulation server terminal.", flush=True)
            ticks = 0
            seq = 0
            local = False
            enabled = False
            moved = False
            reference = None
            verified_simulation = asyncio.Event()

            async def camera():
                nonlocal local, enabled, moved, reference
                while True:
                    await video.send_json({"kind": "frame"})
                    state = await video.receive_json(timeout=3)
                    if state.get("simulation") is not True:
                        raise RuntimeError("Synthetic input requires simulation mode")
                    verified_simulation.set()
                    jpeg = await video.receive_bytes(timeout=3)
                    if not jpeg.startswith(b"\xff\xd8"):
                        raise ValueError("Expected a JPEG")
                    local, enabled = state["local"], state["enabled"]
                    if not enabled:
                        reference = state["q"]
                    elif reference and max(abs(a - b) for a, b in zip(reference[:5], state["q"][:5])) > .002:
                        if not moved:
                            print("Verified measured joint motion and JPEG delivery.", flush=True)
                        moved = True
                    if moved and not enabled:
                        print("Verified disarm after tracking loss.", flush=True)
                        return

            async def send():
                nonlocal seq, ticks
                await motion.send_json({"v": 1, "kind": "ready"})
                enable_sent = False
                while True:
                    event = await motion.receive(timeout=3)
                    if event.type != WSMsgType.TEXT:
                        raise RuntimeError("Motion connection closed")
                    tick = event.json()
                    seq += 1
                    if enabled:
                        ticks += 1
                    request_enable = verified_simulation.is_set() and local and not enabled and not enable_sent
                    if request_enable:
                        enable_sent = True
                    await motion.send_json({
                        "v": 1, "kind": "lost" if ticks >= 60 else "pose", "seq": seq,
                        "time": asyncio.get_running_loop().time(), "token": tick["token"],
                        "tracked": True, "hand": os.getenv("TELEOP_HAND", "Right"),
                        "clutch": ticks > 5, "enable": request_enable, "recenter": False,
                        "position": [.035 * sin(max(0, ticks - 6) / 12), 0, 0],
                        "rotation": [0, 0, 0, 1], "pinch": .45,
                    })

            tasks = [asyncio.create_task(send()), asyncio.create_task(camera())]
            try:
                done, _ = await asyncio.wait(tasks, timeout=45, return_when=asyncio.FIRST_COMPLETED)
                if not done:
                    raise TimeoutError("Simulation demo timed out")
                for task in done:
                    task.result()
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--origin", default="ws://127.0.0.1:8765")
    asyncio.run(run(parser.parse_args().origin.rstrip("/")))
