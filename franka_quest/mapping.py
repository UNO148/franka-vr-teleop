"""Relative pose mapping and measured-pose tracking for the direct controller."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .packets import quaternion, vector


def axis_sign(config, key):
    signs = vector(config.get(key, [1, 1, 1]), 3)
    if not np.isin(signs, [-1, 1]).all():
        raise ValueError(f'{key} must contain only -1 or 1')
    return signs


def limited(value, maximum):
    return value * min(1., maximum / max(np.linalg.norm(value), 1e-12))


class Mapper:
    def __init__(self, config):
        self.c = config
        self.p = vector(config["initial_position"], 3)
        self.r = Rotation.from_quat(quaternion(config["initial_quaternion_xyzw"]))
        self.basis = np.asarray(config["xr_to_base"], dtype=float)
        if (self.basis.shape != (3, 3) or not np.isfinite(self.basis).all()
                or not np.allclose(self.basis.T @ self.basis, np.eye(3))
                or not np.isclose(np.linalg.det(self.basis), 1)):
            raise ValueError("xr_to_base must be a proper rotation matrix")
        self.translation_sign = axis_sign(config, 'translation_axis_sign')
        self.rotation_sign = axis_sign(config, 'rotation_axis_sign')
        self.low = vector(config["workspace_min"], 3)
        self.high = vector(config["workspace_max"], 3)
        mode = config.get('workspace_mode', 'box')
        if mode not in ('box', 'robot_model'):
            raise ValueError('Invalid workspace_mode')
        if mode == 'robot_model' and config.get('direct_pose_target') is not True:
            raise ValueError('Model workspace requires the direct IK backend')
        self.box_workspace = mode == 'box'
        if np.any(self.low >= self.high) or np.any(self.p < self.low) or np.any(self.p > self.high):
            raise ValueError("Initial pose must be inside a nonempty workspace")
        for key in ("translation_scale", "max_linear_speed", "max_angular_speed",
                    "timeout", "gripper_max_width"):
            if not math.isfinite(config[key]) or config[key] <= 0:
                raise ValueError(f"Invalid {key}")
        if not 0 < config["grip_threshold"] <= 1:
            raise ValueError("Invalid grip_threshold")
        self.width = config["gripper_max_width"]
        self.anchor = None
        self.released = False
        self.last_time = None
        self.last_sequence = -1
        self.last_sent = -math.inf
        self.status = "waiting_for_release"

    def hold(self, reason):
        self.anchor = None
        self.released = False
        self.status = reason
        return self.output()

    def output(self):
        return {"status": self.status, "position": self.p.tolist(),
                "quaternion_xyzw": self.r.as_quat().tolist(), "gripper_width": self.width}

    def step(self, sample, now):
        dt = 0 if self.last_time is None else now - self.last_time
        self.last_time = now
        if not math.isfinite(now) or dt < 0:
            return self.hold("clock_error")
        if sample is None:
            return self.hold("input_missing")
        age = now - sample.sent
        if age < 0 or age > self.c["timeout"]:
            return self.hold("stale_input")
        if sample.sequence <= self.last_sequence or sample.sent <= self.last_sent:
            return self.hold("out_of_order")
        self.last_sequence, self.last_sent = sample.sequence, sample.sent
        if not sample.valid:
            return self.hold("tracking_lost")
        if dt > self.c["timeout"]:
            self.hold("loop_timeout")
        if sample.grip < self.c["grip_threshold"]:
            self.anchor = None
            self.released = True
            self.status = "released"
            return self.output()
        if not self.released:
            self.status = "waiting_for_release"
            return self.output()
        if self.anchor is None:
            self.anchor = (sample.position.copy(), Rotation.from_quat(sample.orientation),
                           self.p.copy(), self.r)
            self.status = "engaged"
            return self.output()
        xp, xr, rp, rr = self.anchor
        desired_p = rp + self.c["translation_scale"] * self.translation_sign * (self.basis @ (sample.position - xp))
        if self.box_workspace and (np.any(desired_p < self.low) or np.any(desired_p > self.high)):
            if self.c.get("simulation_only", False):
                desired_p = np.clip(desired_p, self.low, self.high)
            else:
                return self.hold("workspace_limit")
        delta_r = Rotation.from_quat(sample.orientation) * xr.inv()
        delta_r = Rotation.from_rotvec(self.rotation_sign * delta_r.as_rotvec())
        desired_r = Rotation.from_matrix(self.basis @ delta_r.as_matrix() @ self.basis.T) * rr
        if self.c.get("direct_pose_target", False):
            # Joint dynamics are handled by Ruckig, without a second pose ramp.
            self.p, self.r = desired_p, desired_r
        else:
            self.p += limited(desired_p - self.p, self.c["max_linear_speed"] * dt)
            rotvec = (desired_r * self.r.inv()).as_rotvec()
            self.r = Rotation.from_rotvec(limited(rotvec, self.c["max_angular_speed"] * dt)) * self.r
        self.width = self.c["gripper_max_width"] * (1 - sample.trigger)
        self.status = "engaged"
        return self.output()


class FeedbackMapper:
    """Shared measured-pose anchoring and input watchdog for both arm backends."""

    def __init__(self, config):
        self.mapper = Mapper(config)
        self.last_sample = None

    def advance(self, sample, now, position, rotation):
        m = self.mapper
        if m.anchor is None:
            m.p, m.r = position.copy(), rotation
        if sample is not None:
            self.last_sample = sample
            m.step(sample, now)
        if self.last_sample is None or not 0 <= now - self.last_sample.sent <= m.c['timeout']:
            m.hold('stale_input')
        return m.status == 'engaged'

    def errors(self, position, rotation):
        m = self.mapper
        return m.p - position, (m.r * rotation.inv()).as_rotvec()


class DirectLogic(FeedbackMapper):
    def __init__(self, config):
        super().__init__(config)
        self.lead_position = float(config.get('target_lead_position', .06))
        self.lead_rotation = float(config.get('target_lead_rotation', .30))
        if not 0 < self.lead_position < .10 or not 0 < self.lead_rotation < .55:
            raise ValueError('Target lead must be below backend tracking limits')
        self.target_limited = False

    def update(self, sample, now, feedback, malformed=False):
        m = self.mapper
        self.target_limited = False
        if feedback is None or not 0 <= now-feedback['stamp'] < .15:
            m.hold('feedback_missing')
            return False
        p = np.asarray(feedback['pose'][:3])
        actual_rotation = Rotation.from_quat(feedback['pose'][3:])
        if malformed:
            m.hold('invalid_packet')
            self.last_sample = None
            return False
        if feedback['fault']:
            m.hold('controller_fault')
            return False
        if m.box_workspace and (np.any(p < m.low) or np.any(p > m.high)):
            m.hold('feedback_outside_workspace')
            return False
        # The last issued target, not a new raw hand target, checks actual tracking.
        if m.status == 'engaged':
            error, angular = self.errors(p, actual_rotation)
            if np.linalg.norm(error) > .10 or np.linalg.norm(angular) > .55:
                m.hold('tracking_error')
                return False
        if sample is not None and sample.valid and m.anchor is not None and self.last_sample is not None:
            jump = np.linalg.norm(sample.position - self.last_sample.position)
            rotation = Rotation.from_quat(sample.orientation) * Rotation.from_quat(self.last_sample.orientation).inv()
            if jump > .15 or np.linalg.norm(rotation.as_rotvec()) > 1.0:
                m.hold('input_pose_jump')
                self.last_sample = sample
                return False
        if not self.advance(sample, now, p, actual_rotation):
            return False
        # Constrain the command horizon rather than faulting when the hand outruns
        # the arm. No time-based Cartesian ramp; Ruckig still handles joint dynamics.
        delta, delta_rotation = self.errors(p, actual_rotation)
        distance = np.linalg.norm(delta)
        if distance > self.lead_position:
            m.p = p + delta * (self.lead_position / distance)
            self.target_limited = True
        angle = np.linalg.norm(delta_rotation)
        if angle > self.lead_rotation:
            m.r = Rotation.from_rotvec(delta_rotation * (self.lead_rotation / angle)) * actual_rotation
            self.target_limited = True
        return True
