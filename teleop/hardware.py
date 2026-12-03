"""Calibrated SOFollower bus backend. Servo I/O is owned by the robot process."""

import fcntl
from pathlib import Path
from contextlib import ExitStack
import os
import termios

import cv2
import numpy as np

NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


class Hardware:
    def __init__(self, stack: ExitStack):
        from lerobot.robots.so_follower.config_so_follower import SOFollowerRobotConfig
        from lerobot.robots.so_follower.so_follower import SOFollower

        if os.environ.get("SO101_COMMISSIONED") != "yes":
            raise ValueError("Verify URDF zero, direction, workspace and servo speed before commissioning")
        self.signs = np.array([int(x) for x in os.environ["SO101_JOINT_SIGNS"].split(",")])
        self.zero = np.array([int(x) for x in os.environ["SO101_ZERO_TICKS"].split(",")])
        self.speed = int(os.environ["SO101_SERVO_SPEED"])
        if (self.signs.shape != (5,) or not np.all(np.abs(self.signs) == 1)
                or self.zero.shape != (5,) or not 1 <= self.speed <= 100):
            raise ValueError("Invalid commissioning settings")
        port = str(Path(os.environ["SO101_PORT"]).resolve(strict=True))
        lockdir = Path.home() / ".cache/hololens-so101-teleop"
        lockdir.mkdir(mode=0o700, parents=True, exist_ok=True)
        lock = stack.enter_context((lockdir / (Path(port).name + ".lock")).open("a"))
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        follower = SOFollower(SOFollowerRobotConfig(
            port=port, id=os.environ["SO101_CALIBRATION_ID"], use_degrees=True))
        self.calibration = follower.calibration
        if set(self.calibration) != set(NAMES) or any(
            self.calibration[name].id != index or self.calibration[name].range_min >= self.calibration[name].range_max
            for index, name in enumerate(NAMES, 1)
        ):
            raise RuntimeError("Invalid or missing saved calibration")
        self.lo = np.array([self.calibration[n].range_min for n in NAMES])
        self.hi = np.array([self.calibration[n].range_max for n in NAMES])
        if np.any(self.zero < self.lo[:5]) or np.any(self.zero > self.hi[:5]):
            raise RuntimeError("Zero ticks outside saved calibration")
        existing_lock = os.getenv("SO101_EXISTING_LOCK")
        if existing_lock:
            lock = stack.enter_context(Path(existing_lock).open("a"))
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.bus = follower.bus
        # SOFollower.connect() configures motors and can enable torque.
        # Use its calibrated transport while keeping torque under local control.
        self.bus.connect(handshake=False)
        stack.callback(self.bus.disconnect, disable_torque=False)
        serial = self.bus.port_handler.ser
        serial.exclusive = True
        fcntl.ioctl(serial.fileno(), termios.TIOCEXCL)
        serial.write_timeout = .05
        self.bus.set_timeout(60)
        if not self.bus.is_calibrated:
            raise RuntimeError("Saved calibration differs from bus calibration")
        for name in NAMES:
            if self.bus.read("Operating_Mode", name, normalize=False) != 0:
                raise RuntimeError("Expected position mode on every servo")
            if self.bus.read("Torque_Enable", name, normalize=False) != 0:
                raise RuntimeError("Mechanically support the arm and start with torque disabled")
        self.powered = False
        camera = os.environ["SO101_CAMERA"]
        self.camera = cv2.VideoCapture(int(camera) if camera.isdecimal() else camera)
        stack.callback(self.camera.release)
        if not self.camera.isOpened():
            raise RuntimeError("Could not open robot camera")

    def raw(self):
        positions = self.bus.sync_read("Present_Position", normalize=False)
        ticks = np.array([positions[n] for n in NAMES])
        if np.any(ticks < self.lo) or np.any(ticks > self.hi):
            raise RuntimeError("Present position outside calibrated range")
        return ticks

    def read(self):
        ticks = self.raw()
        arm = (ticks[:5] - self.zero) * self.signs * (2*np.pi/4095)
        grip = (ticks[5] - self.lo[5]) / (self.hi[5] - self.lo[5])
        return np.r_[arm, grip]

    def goal(self, ticks):
        self.bus.sync_write("Goal_Position", dict(zip(NAMES, map(int, ticks))), normalize=False)

    def write(self, q):
        ticks = np.r_[self.zero + q[:5] * self.signs * (4095/(2*np.pi)),
                      self.lo[5] + q[5] * (self.hi[5] - self.lo[5])]
        if not self.powered:
            self.hold_at(self.raw())
            for name in NAMES:
                self.bus.write("Goal_Velocity", name, self.speed, normalize=False)
                if self.bus.read("Goal_Velocity", name, normalize=False) != self.speed:
                    raise RuntimeError("Servo speed register failed verification")
            self.powered = True  # A partial enable still requires a hold.
            self.bus.enable_torque()
            return
        self.goal(np.clip(np.rint(ticks), self.lo, self.hi))

    def hold_at(self, ticks):
        expected = dict(zip(NAMES, map(int, ticks)))
        for _ in range(2):
            self.goal(ticks)
            actual = self.bus.sync_read("Goal_Position", normalize=False)
            if actual == expected:
                return
        raise RuntimeError("Could not verify hold goal on all servos")

    def hold(self):
        if self.powered:
            self.hold_at(self.raw())

    def jpeg(self):
        ok, frame = self.camera.read()
        if not ok:
            raise RuntimeError("Camera read failed")
        scaled = cv2.resize(frame, (480, 270))
        ok, jpeg = cv2.imencode(".jpg", scaled, [cv2.IMWRITE_JPEG_QUALITY, 65])
        if not ok:
            raise RuntimeError("Camera encoding failed")
        return jpeg.tobytes()
