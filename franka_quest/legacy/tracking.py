"""Feedback-limited Twist tracking for the legacy MoveIt Servo path."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from ..mapping import FeedbackMapper, limited
from ..packets import quaternion, vector


ARM_JOINTS = tuple(f"fr3_joint{i}" for i in range(1, 8))


def arm_positions(names, positions):
    """Return the 7 FR3 arm joint positions by name, or None if incomplete/invalid."""
    if len(names) != len(positions):
        return None
    lookup = dict(zip(names, positions))
    if not all(j in lookup and math.isfinite(lookup[j]) for j in ARM_JOINTS):
        return None
    return np.array([lookup[j] for j in ARM_JOINTS])


def states_consistent(a, b, tolerance=0.01):
    """True when two arm joint vectors exist and agree (Servo input == hardware state)."""
    return a is not None and b is not None and float(np.max(np.abs(a - b))) <= tolerance


class ServoLogic(FeedbackMapper):
    def __init__(self, config):
        super().__init__(config)
        self.position_gain = config.get("position_gain", 3.0)
        self.rotation_gain = config.get("rotation_gain", 3.0)
        self.max_position_error = config.get("max_tracking_position_error", 0.05)
        self.max_rotation_error = config.get("max_tracking_rotation_error", 0.35)
        for limit, cap in ((self.max_position_error, 0.1), (self.max_rotation_error, 0.55)):
            if not math.isfinite(limit) or not 0 < limit <= cap:
                raise ValueError("Tracking error limit outside staged range")
        for gain in (self.position_gain, self.rotation_gain):
            if not math.isfinite(gain) or gain <= 0:
                raise ValueError("Tracking gains must be positive and finite")

    def update(self, sample, now, position, orientation, feedback_valid=True):
        m = self.mapper
        zero = np.zeros(6)
        if not feedback_valid:
            m.hold("feedback_missing")
            self.last_sample = None
            return zero
        p, q = vector(position, 3), quaternion(orientation)
        if np.any(p < m.low) or np.any(p > m.high):
            m.hold("feedback_outside_workspace")
            return zero
        rotation = Rotation.from_quat(q)
        if not self.advance(sample, now, p, rotation):
            return zero
        error, angular = self.errors(p, rotation)
        if m.c.get("simulation_only", False):
            # Bound target lead rather than latch on normal lag in simulation.
            # Discard accumulated target lead so collision/singularity slowdowns
            # cannot build an arbitrarily large command to catch up later.
            error = limited(error, 0.03)
            angular = limited(angular, 0.2)
            m.p = p + error
            m.r = Rotation.from_rotvec(angular) * rotation
        if np.linalg.norm(error) > self.max_position_error or np.linalg.norm(angular) > self.max_rotation_error:
            m.hold("tracking_error")
            return zero
        return np.r_[limited(self.position_gain * error, m.c["max_linear_speed"]),
                     limited(self.rotation_gain * angular, m.c["max_angular_speed"])]
