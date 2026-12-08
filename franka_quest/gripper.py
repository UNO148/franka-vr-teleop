"""Trigger-to-width mapping and serialized Franka Hand actions with watchdogs."""
import math
import time


class TriggerGripper:
    def __init__(self, max_width=0.08, speed=0.2, timeout=0.2,
                 close_threshold=0.55, open_threshold=0.45):
        if not all(math.isfinite(v) and v > 0 for v in (max_width, speed, timeout)):
            raise ValueError("Gripper limits must be positive and finite")
        if not 0 <= open_threshold < close_threshold <= 1:
            raise ValueError("Invalid trigger thresholds")
        self.close_threshold, self.open_threshold = close_threshold, open_threshold
        self.max_width, self.speed, self.timeout = max_width, speed, timeout
        self.width = self.target = max_width
        self.last_time = None
        self.last_sent = -math.inf
        self.sequence = -1
        self.valid = False

    def update(self, sample, now, malformed=False):
        dt = 0 if self.last_time is None else now - self.last_time
        self.last_time = now
        if malformed or dt < 0 or dt > self.timeout:
            self.valid = False
        if sample is not None:
            fresh = (sample.sequence > self.sequence and sample.sent > self.last_sent
                     and 0 <= now - sample.sent <= self.timeout)
            if fresh:
                self.sequence, self.last_sent = sample.sequence, sample.sent
            self.valid = fresh and sample.valid and not malformed
            if self.valid:
                # Hysteresis prevents chatter when trigger is near its threshold.
                if sample.trigger >= self.close_threshold:
                    self.target = 0.0
                elif sample.trigger <= self.open_threshold:
                    self.target = self.max_width
        if not self.valid or not 0 <= now - self.last_sent <= self.timeout:
            self.valid = False
            self.target = self.width
            return self.width
        step = self.speed * max(0, min(dt, 0.05))
        self.width += max(-step, min(step, self.target - self.width))
        return self.width


class GripperGate:
    """Startup/recovery requires release, but release alone never opens the hand."""
    def __init__(self, max_width=0.08, timeout=0.2):
        self.max_width, self.timeout = max_width, timeout
        self.reset()

    def reset(self):
        self.armed = False
        self.previous = None
        self.desired = None
        self.received = -math.inf

    def receive(self, width, now):
        if not math.isfinite(width) or not (abs(width) < 1e-6 or abs(width-self.max_width) < 1e-6):
            self.reset()
            return
        if now-self.received > self.timeout:
            self.reset()
        self.received = now
        if not self.armed:
            if width > self.max_width / 2:
                self.armed = True
                self.previous = self.max_width
            return
        if width != self.previous:
            self.desired = width
            self.previous = width

    def target(self, now, feedback_ok):
        if not feedback_ok or not 0 <= now-self.received <= self.timeout:
            self.reset()
        return self.desired


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from control_msgs.action import GripperCommand
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from action_msgs.msg import GoalStatus

    class HardwareGripper(Node):
        def __init__(self):
            super().__init__("quest_hardware_gripper")
            self.declare_parameter("max_width", 0.08)
            self.declare_parameter("force", 20.0)
            self.force = float(self.get_parameter("force").value)
            width = float(self.get_parameter("max_width").value)
            if not math.isfinite(width) or not 0 < width <= .08 or not math.isfinite(self.force) or not 5 <= self.force <= 70:
                raise ValueError("Invalid Franka Hand width/force")
            self.gate = GripperGate(width)
            self.client = ActionClient(self, GripperCommand, "/franka_gripper/gripper_action")
            self.stop = self.create_client(Trigger, "/franka_gripper/stop")
            self.goal_handle = None
            self.pending = False
            self.cancel_sent = False
            self.active = None
            self.sent = None
            self.feedback_time = -math.inf
            self.measured_width = None
            self.motion_origin = None
            self.motion_pending = False
            self.create_subscription(JointState, "/quest_servo/gripper_command", self.command, 1)
            self.create_subscription(JointState, "/franka_gripper/joint_states", self.feedback, 1)
            self.create_timer(.01, self.tick)

        def fresh(self, msg):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            return 0 <= (self.get_clock().now().nanoseconds-stamp)/1e9 <= .2

        def feedback(self, msg):
            if (self.fresh(msg) and msg.name == ["fr3_finger_joint1", "fr3_finger_joint2"]
                    and len(msg.position) == 2 and all(math.isfinite(x) for x in msg.position)):
                self.feedback_time = time.monotonic()
                self.measured_width = sum(msg.position)
                if (self.motion_pending and self.motion_origin is not None
                        and abs(self.measured_width-self.motion_origin) >= .0005):
                    self.get_logger().info(
                        f"Gripper first measured motion >=0.5mm after "
                        f"{(self.feedback_time-self.request_time)*1000:.1f} ms from send")
                    self.motion_pending = False

        def command(self, msg):
            if self.fresh(msg) and msg.name == ["width"] and len(msg.position) == 1:
                self.gate.receive(msg.position[0], time.monotonic())
            else:
                self.gate.reset()
            self.tick()  # Process input edges immediately; timer remains the watchdog.

        def tick(self):
            now = time.monotonic()
            target = self.gate.target(now, now-self.feedback_time < .3)
            if target is None:
                self.sent = None
            if self.goal_handle is not None:
                if target != self.active and not self.cancel_sent:
                    self.get_logger().info(f"Cancel gripper target={self.active:.3f}; latest={target}")
                    self.goal_handle.cancel_goal_async()
                    self.cancel_sent = True
                return
            if self.pending or target is None or target == self.sent or not self.client.server_is_ready():
                return
            goal = GripperCommand.Goal()
            # Franka's control_msgs action takes one finger's displacement.
            goal.command.position = target / 2
            goal.command.max_effort = self.force
            self.pending = True
            self.request_time = now
            self.motion_origin = self.measured_width
            self.motion_pending = True
            self.get_logger().info(f"Send gripper width={target:.3f}")
            self.active = self.sent = target
            self.client.send_goal_async(goal).add_done_callback(self.accepted)

        def accepted(self, future):
            self.pending = False
            try:
                self.goal_handle = future.result()
                if not self.goal_handle.accepted:
                    raise RuntimeError("Gripper rejected goal")
                self.get_logger().info(
                    f"Gripper accepted after {(time.monotonic()-self.request_time)*1000:.1f} ms")
                self.cancel_sent = False
                self.goal_handle.get_result_async().add_done_callback(self.completed)
            except Exception as error:
                self.get_logger().error(str(error))
                self.goal_handle = None
                self.gate.reset()
            self.tick()

        def completed(self, future):
            try:
                result = future.result()
                self.get_logger().info(
                    f"Gripper result status={result.status}, elapsed={time.monotonic()-self.request_time:.3f}s")
                if result.status == GoalStatus.STATUS_CANCELED:
                    # Close -> open -> close during cancellation must resend close.
                    # The last sent goal was canceled, not successfully completed.
                    self.sent = None
                if result.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED):
                    self.get_logger().error("Gripper action failed; release trigger before retrying")
                    self.gate.reset()
            except Exception as error:
                self.get_logger().error(str(error))
                self.gate.reset()
            self.goal_handle = None
            self.cancel_sent = False
            self.motion_pending = False
            self.tick()

    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HardwareGripper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok() and node.stop.service_is_ready():
            future = node.stop.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=.5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
