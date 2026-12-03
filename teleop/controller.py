"""Robot-local authority, watchdog, clutch, IK and setpoint limits."""

import numpy as np
from vr_teleop_kit.core.pose_mapping import ClutchPoseMapper

PERIOD = 0.05
TTL = 0.25


class Controller:
    def __init__(self, ik, backend, bounds, pinch_closed, pinch_open):
        self.ik, self.backend = ik, backend
        self.lower, self.upper = map(np.asarray, bounds)
        if (self.lower.shape != (3,) or self.upper.shape != (3,)
                or not np.all(self.lower < self.upper)
                or not np.all(np.isfinite([self.lower, self.upper]))):
            raise ValueError("Workspace must be a finite XYZ box")
        if not 0 <= pinch_closed < pinch_open <= 4:
            raise ValueError("Invalid pinch thresholds")
        self.pinch_closed, self.pinch_open = pinch_closed, pinch_open
        self.mapper = ClutchPoseMapper(scale=.6, scale_rotation=.5)
        self.measured = backend.read()
        self.local = self.enabled = self.moving = self.fault = False
        self.released = False
        self.reason = "startup"
        self.last = float("-inf")

    def stop(self, reason, *, disarm=True):
        was_moving = self.moving
        self.moving = self.released = False
        self.mapper.disengage()
        self.reason = reason
        if disarm:
            self.local = self.enabled = False
        if was_moving:
            try:
                self.backend.hold()
            except Exception:
                self.fault = True
                self.local = self.enabled = False
                self.reason = "hold failed; use physical stop"
                raise

    def allow(self):
        if not self.enabled and not self.fault:
            self.local = True
            self.reason = "waiting for headset enable with clutch released"

    def watchdog(self, now):
        if (self.local or self.enabled) and now - self.last > TTL:
            self.stop("watchdog")

    def in_workspace(self, p):
        return np.all(p >= self.lower) and np.all(p <= self.upper)

    def accept(self, sample, now):
        self.watchdog(now)
        self.last = now
        if sample.kind != "pose":
            self.stop(sample.kind)
            return
        if self.local and sample.enable and not sample.clutch and not self.enabled:
            self.enabled = True
        if not self.enabled:
            return
        if not sample.clutch or sample.recenter:
            if self.moving or sample.recenter:
                self.stop("recenter" if sample.recenter else "clutch released", disarm=False)
            self.released = not sample.clutch and not sample.recenter
            return
        if not self.released:
            return
        q = self.measured[:5]
        position, rotation = self.ik.fk(q)
        limits = self.ik.joint_limits
        if not self.in_workspace(position) or np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
            self.stop("measured pose outside limits")
            return
        if not self.mapper.engaged:
            self.mapper.engage(sample.position, sample.rotation, position, rotation,
                               pivot_armbase=self.ik.wrist_anchor_xpos())
            self.reason = "clutch engaged"
            return
        target, quat = self.mapper.target(sample.position, sample.rotation)
        if not self.in_workspace(target):
            self.stop("target outside workspace")
            return
        solution = self.ik.solve(target, quat, q)
        delta = np.clip(solution - q, -.35 * PERIOD, .35 * PERIOD)
        goal = np.clip(q + delta, limits[:, 0], limits[:, 1])
        grip = np.clip((sample.pinch - self.pinch_closed) /
                       (self.pinch_open - self.pinch_closed), 0, 1)
        grip = self.measured[5] + np.clip(grip - self.measured[5], -.4 * PERIOD, .4 * PERIOD)
        if not np.all(np.isfinite(goal)) or not self.in_workspace(self.ik.fk(goal)[0]):
            self.stop("IK result outside workspace")
            return
        self.moving = True  # An interrupted write still requires a hold.
        self.backend.write(np.r_[goal, grip])
        self.reason = "moving"
