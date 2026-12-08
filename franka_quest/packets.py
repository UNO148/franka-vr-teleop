"""Capture samples and the local binary arm command/feedback protocol."""
import json
import math
import struct
from dataclasses import dataclass

import numpy as np


def vector(value, size):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"Expected {size} finite numbers")
    return result


def quaternion(value):
    q = vector(value, 4)
    norm = np.linalg.norm(q)
    if not 0.95 <= norm <= 1.05:
        raise ValueError("Expected normalized XYZW quaternion")
    return q / norm


@dataclass(frozen=True)
class Sample:
    sequence: int
    sent: float  # host monotonic time; transport is same-machine only
    valid: bool
    position: np.ndarray
    orientation: np.ndarray
    grip: float
    trigger: float

    @classmethod
    def parse(cls, data):
        if data["version"] != 1 or type(data["valid"]) is not bool:
            raise ValueError("Unsupported packet")
        if type(data["sequence"]) is not int or data["sequence"] < 0:
            raise ValueError("Invalid sequence")
        sent, grip, trigger = (float(data[k]) for k in ("sent", "grip", "trigger"))
        if not math.isfinite(sent) or not 0 <= grip <= 1 or not 0 <= trigger <= 1:
            raise ValueError("Invalid timestamp or analog input")
        return cls(data["sequence"], sent, data["valid"],
                   vector(data["position"], 3), quaternion(data["quaternion_xyzw"]),
                   grip, trigger)


COMMAND = struct.Struct('<QdB7d')
FEEDBACK = struct.Struct('<QdB14d')


def unpack_feedback(data, now):
    sequence, stamp, fault, *values = FEEDBACK.unpack(data)
    if fault not in (0,1) or not all(math.isfinite(x) for x in (stamp,*values)) or not 0 <= now-stamp < .15:
        raise ValueError('Invalid/stale direct feedback')
    if not .99 <= np.linalg.norm(values[3:7]) <= 1.01:
        raise ValueError('Invalid feedback quaternion')
    return dict(sequence=sequence,stamp=stamp,fault=bool(fault),pose=values[:7],q=values[7:])


def read_samples(sock, limit=100):
    """Read the latest queued sample and preserve any malformed-packet flag."""
    sample, malformed = None, False
    for _ in range(limit):
        try:
            sample = Sample.parse(json.loads(sock.recv(4096)))
        except BlockingIOError:
            break
        except (ValueError, KeyError, TypeError, OverflowError):
            malformed = True
    return sample, malformed
