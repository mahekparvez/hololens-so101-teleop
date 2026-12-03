"""Kinematic plant with a robot-local camera-style model view."""

import cv2
import numpy as np


class Simulation:
    def __init__(self, ik):
        self.ik = ik
        self.q = np.r_[[0, -.40, .65, .20, 0], .6]

    def read(self):
        return self.q.copy()

    def write(self, q):
        self.q = q.copy()

    def hold(self):
        pass  # The kinematic plant has no queued target or inertia.

    def jpeg(self):
        self.ik.fk(self.q[:5])
        names = ("world", "shoulder_link", "upper_arm_link", "lower_arm_link",
                 "wrist_link", "gripper_link")
        points = [self.ik.data.body(name).xpos.copy() for name in names]
        points.append(self.ik.data.site_xpos[self.ik.site_id].copy())
        image = np.full((300, 480, 3), (31, 22, 17), dtype=np.uint8)
        uv = [(int(206 + 600*(x - y*.6)), int(252 - 620*z - 165*y)) for x, y, z in points]
        cv2.polylines(image, [np.asarray(uv, np.int32)], False, (190, 226, 81), 6, cv2.LINE_AA)
        for point in uv:
            cv2.circle(image, point, 8, (238, 238, 238), -1, cv2.LINE_AA)
        cv2.putText(image, "SO-101 SIMULATION", (20, 32), cv2.FONT_HERSHEY_SIMPLEX, .65,
                    (235, 235, 235), 1, cv2.LINE_AA)
        return cv2.imencode(".jpg", image)[1].tobytes()
