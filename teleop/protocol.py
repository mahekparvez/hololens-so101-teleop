"""Unity world pose decoding, independent of transport."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

# Robot X forward, Y left, Z up. Unity X right, Y up, Z forward.
UNITY_TO_BASE = np.array([[0, 0, 1], [-1, 0, 0], [0, 1, 0]])
POSE_KINDS = {"pose", "lost", "stop"}


def vector(values, size):
    if not isinstance(values, list) or len(values) != size:
        raise ValueError("Wrong vector size")
    if any(type(x) not in (float, int) or abs(x) > 10000 for x in values):
        raise ValueError("Invalid vector component")
    result = np.asarray(values, dtype=float)
    if not np.all(np.isfinite(result)):
        raise ValueError("Non-finite vector")
    return result


def convert_pose(position, xyzw):
    xyz = vector(position, 3)
    quaternion = vector(xyzw, 4)
    norm = np.linalg.norm(quaternion)
    if not 0.98 <= norm <= 1.02:
        raise ValueError("Expected unit quaternion")
    # Quaternion imaginary part is axial: under reflection it maps as det(B)*B.
    return UNITY_TO_BASE @ xyz, np.r_[quaternion[3], -UNITY_TO_BASE @ quaternion[:3]] / norm


@dataclass(frozen=True)
class Sample:
    kind: str
    seq: int
    time: float
    clutch: bool = False
    enable: bool = False
    recenter: bool = False
    position: np.ndarray | None = None
    rotation: np.ndarray | None = None
    pinch: float = 0


def decode(msg, hand):
    if not isinstance(msg, dict) or type(msg.get("v")) is not int or msg["v"] != 1:
        raise ValueError("Expected protocol v1")
    kind, seq, stamp = msg.get("kind"), msg.get("seq"), msg.get("time")
    if not isinstance(kind, str) or kind not in POSE_KINDS:
        raise ValueError("Invalid sample kind")
    if type(seq) is not int or not 0 <= seq < 2**31:
        raise ValueError("Invalid sequence")
    if type(stamp) not in (int, float) or not 0 <= stamp <= 1e12:
        raise ValueError("Invalid capture time")
    if kind != "pose":
        return Sample(kind, seq, stamp)
    if msg.get("hand") != hand or msg.get("tracked") is not True:
        raise ValueError("Unexpected hand or tracking state")
    flags = [msg.get(name) for name in ("clutch", "enable", "recenter")]
    if any(type(flag) is not bool for flag in flags):
        raise ValueError("Invalid control flags")
    pinch = msg.get("pinch")
    if type(pinch) not in (int, float) or not isfinite(pinch) or not 0 <= pinch <= 4:
        raise ValueError("Invalid pinch ratio")
    position, rotation = convert_pose(msg.get("position"), msg.get("rotation"))
    return Sample(kind, seq, stamp, *flags, position, rotation, pinch)
