import unittest

import numpy as np

from teleop.hardware import Hardware, NAMES


class BusDouble:
    def __init__(self):
        self.raw = dict.fromkeys(NAMES, 2048)
        self.goals = dict.fromkeys(NAMES, 1900)
        self.speed = {}
        self.events = []
        self.drop_goal = False

    def sync_read(self, register, *, normalize):
        return self.raw if register == "Present_Position" else self.goals

    def sync_write(self, register, values, *, normalize):
        self.events.append(register)
        if not self.drop_goal:
            self.goals = values

    def write(self, register, motor, value, *, normalize):
        self.speed[motor] = value

    def read(self, register, motor, *, normalize):
        return self.speed[motor]

    def enable_torque(self):
        if self.goals != self.raw:
            raise AssertionError("Stale goal when enabling torque")
        self.events.append("enable")


class HardwareContract(unittest.TestCase):
    def test_first_enable_write_hold_and_unverified_hold(self):
        backend = Hardware.__new__(Hardware)
        backend.bus = BusDouble()
        backend.lo = np.full(6, 1500)
        backend.hi = np.full(6, 2500)
        backend.zero = np.full(5, 2048)
        backend.signs = np.ones(5)
        backend.powered = False
        backend.speed = 60
        desired = np.r_[[.03] * 5, .5]
        backend.write(desired)
        self.assertEqual(backend.bus.events, ["Goal_Position", "enable"])
        backend.write(desired)
        self.assertNotEqual(backend.bus.goals, backend.bus.raw)
        backend.hold()
        self.assertEqual(backend.bus.goals, backend.bus.raw)
        backend.bus.raw = dict.fromkeys(NAMES, 2051)
        backend.bus.drop_goal = True
        with self.assertRaisesRegex(RuntimeError, "verify hold"):
            backend.hold()
