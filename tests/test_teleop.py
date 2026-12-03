import asyncio
from pathlib import Path
from time import monotonic
import unittest

from aiohttp import WSServerHandshakeError
from aiohttp.test_utils import TestClient, TestServer
import mujoco
import numpy as np
from vr_teleop_kit.ik.so101_ik import SO101IKSolver

from teleop.controller import Controller, PERIOD, TTL
from teleop.protocol import UNITY_TO_BASE, convert_pose, decode
from teleop.server import create_app
from teleop.simulation import Simulation

KEY = "test-key-which-is-only-used-by-local-tests"
HEADERS = {"Authorization": "Bearer " + KEY}


def message(seq, x=0, **flags):
    return dict(v=1, kind="pose", seq=seq, time=seq * .05, hand="Right", tracked=True,
                clutch=False, enable=False, recenter=False, position=[x, 0, 0],
                rotation=[0, 0, 0, 1], pinch=.4) | flags


class ObservedSimulation(Simulation):
    def __init__(self, ik):
        super().__init__(ik)
        self.holds = 0

    def hold(self):
        self.holds += 1


def setup(bounds=None):
    ik = SO101IKSolver(Path(".deps/SO-ARM100/Simulation/SO101/so101_new_calib.urdf"), mu=0)
    sim = ObservedSimulation(ik)
    controller = Controller(ik, sim, bounds or [[-.45, -.45, .015], [.45, .45, .55]], .17, .65)
    return sim, controller


class ControlTests(unittest.TestCase):
    def test_coordinates_and_reflected_rotation(self):
        p, q = convert_pose([1, 2, 3], [0, .6, 0, .8])
        self.assertEqual(p.tolist(), [3, -1, 2])
        before, after = np.empty(9), np.empty(9)
        mujoco.mju_quat2Mat(before, np.array([.8, 0, .6, 0]))
        mujoco.mju_quat2Mat(after, q)
        np.testing.assert_allclose(after.reshape(3, 3),
                                   UNITY_TO_BASE @ before.reshape(3, 3) @ UNITY_TO_BASE.T)
        with self.assertRaises(ValueError):
            decode(message(1, position=[float("nan"), 0, 0]), "Right")
        with self.assertRaises(ValueError):
            decode(message(1, hand="Left"), "Right")

    def setUp(self):
        self.sim, self.controller = setup()
        self.initial = self.sim.read()
        self.seq = 0

    def send(self, x=0, **flags):
        self.seq += 1
        sample = decode(message(self.seq, x, **flags), "Right")
        self.controller.measured = self.sim.read()
        self.controller.accept(sample, sample.time)

    def enable(self):
        self.send()
        self.controller.allow()
        self.send(enable=True)

    def test_clutch_recenter_and_speed(self):
        self.send(clutch=True)
        self.send(.03, clutch=True)
        np.testing.assert_array_equal(self.sim.read(), self.initial)
        self.enable()
        self.send(clutch=True)
        np.testing.assert_array_equal(self.sim.read(), self.initial)
        self.send(.03, clutch=True)
        moved = self.sim.read()
        self.assertGreater(np.linalg.norm(moved[:5] - self.initial[:5]), .0001)
        self.assertLessEqual(np.max(np.abs(moved[:5] - self.initial[:5])), .35 * PERIOD + 1e-12)
        self.assertLessEqual(abs(moved[5] - self.initial[5]), .4 * PERIOD + 1e-12)
        self.send(clutch=True, recenter=True)
        self.send(.12, clutch=True)
        np.testing.assert_array_equal(self.sim.read(), moved)
        self.assertEqual(self.sim.holds, 1)
        self.send(.12)
        self.send(.12, clutch=True)
        np.testing.assert_array_equal(self.sim.read(), moved)
        self.send(.14, clutch=True)
        self.send(.14)
        self.assertEqual(self.sim.holds, 2)

    def test_limits_tracking_loss_and_watchdog(self):
        self.enable()
        self.send(clutch=True)
        self.send(6, clutch=True)
        np.testing.assert_array_equal(self.sim.read(), self.initial)
        self.assertFalse(self.controller.enabled)
        self.assertEqual(self.controller.reason, "target outside workspace")
        self.enable()
        self.send(clutch=True)
        self.send(.015, clutch=True)
        self.send(kind="lost")
        self.assertFalse(self.controller.enabled)
        self.assertEqual(self.sim.holds, 1)
        self.enable()
        self.send(clutch=True)
        self.send(.015, clutch=True)
        self.controller.watchdog(self.seq * .05 + TTL + .01)
        self.assertFalse(self.controller.enabled)
        self.assertEqual(self.sim.holds, 2)
        self.send(clutch=True, enable=True)
        self.assertFalse(self.controller.enabled)

    def test_local_stop_requires_both_enables_again(self):
        self.enable()
        self.send(clutch=True)
        self.send(.02, clutch=True)
        self.controller.stop("local software stop")
        self.assertEqual(self.sim.holds, 1)
        self.send(enable=True)
        self.send(.03, clutch=True)
        self.assertFalse(self.controller.enabled)
        self.controller.allow()
        self.send(clutch=True, enable=True)
        self.assertFalse(self.controller.enabled)
        self.send(enable=True)
        self.assertTrue(self.controller.enabled)

    def test_ik_result_clamped_to_urdf_joint_limits(self):
        self.sim.q[4] = self.controller.ik.joint_limits[4, 1] - .001
        self.enable()
        self.send(clutch=True)
        self.controller.ik.solve = lambda _, __, q: q + [0, 0, 0, 0, 1]
        self.send(clutch=True)
        self.assertAlmostEqual(self.sim.q[4], self.controller.ik.joint_limits[4, 1])


class TransportTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.sim, self.control = setup()
        self.client = TestClient(TestServer(create_app(self.control, self.sim, KEY, "Right")))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def send(self, ws, msg):
        challenge = await ws.receive_json(timeout=1)
        await ws.send_json(msg | {"token": challenge["token"]})
        # Give the loopback handler a chance to consume the command.
        await asyncio.sleep(PERIOD / 2)

    async def test_authenticated_video_and_disconnect(self):
        with self.assertRaises(WSServerHandshakeError) as error:
            await self.client.ws_connect("/motion")
        self.assertEqual(error.exception.status, 401)
        ws = await self.client.ws_connect("/motion", headers=HEADERS)
        await ws.send_json({"v": 1, "kind": "ready"})
        with self.assertRaises(WSServerHandshakeError) as error:
            await self.client.ws_connect("/motion", headers=HEADERS)
        self.assertEqual(error.exception.status, 409)
        await self.send(ws, message(1))
        self.control.allow()
        await self.send(ws, message(2, enable=True))
        await self.send(ws, message(3, clutch=True))
        await self.send(ws, message(4, .015, clutch=True))
        video = await self.client.ws_connect("/video", headers=HEADERS)
        await video.send_json({"kind": "frame"})
        state = await video.receive_json(timeout=1)
        self.assertTrue(state["enabled"])
        self.assertEqual(len(state["q"]), 6)
        self.assertTrue((await video.receive_bytes(timeout=1)).startswith(b"\xff\xd8"))
        await ws.close()
        self.assertFalse(self.control.enabled)
        self.assertEqual(self.sim.holds, 1)
        ws = await self.client.ws_connect("/motion", headers=HEADERS)
        await ws.send_json({"v": 1, "kind": "ready"})
        await self.send(ws, message(1, enable=True, clutch=True))
        self.assertFalse(self.control.enabled)
        await ws.close()
        await video.close()

    async def test_replay_and_expired_challenge(self):
        for invalid in ("seq", "token", "timeout", "time"):
            with self.subTest(invalid=invalid):
                ws = await self.client.ws_connect("/motion", headers=HEADERS)
                await ws.send_json({"v": 1, "kind": "ready"})
                await self.send(ws, message(1))
                self.control.allow()
                await self.send(ws, message(2, enable=True))
                self.assertTrue(self.control.enabled)
                challenge = await ws.receive_json(timeout=1)
                if invalid == "timeout":
                    await asyncio.sleep(TTL + .02)
                else:
                    msg = message(2 if invalid == "seq" else 3, clutch=True)
                    if invalid == "time":
                        msg["time"] = .05
                    await ws.send_json(msg | {"token": "expired" if invalid == "token" else challenge["token"]})
                await ws.receive(timeout=1)
                await ws.close()
                self.assertFalse(self.control.enabled)
                self.assertLess(monotonic() - self.control.last, 1)
