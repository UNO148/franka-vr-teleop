"""Quest UDP -> feedback-limited TwistStamped -> MoveIt Servo."""
import argparse
import json
from pathlib import Path
import socket
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Float64
from std_srvs.srv import Trigger
from moveit_msgs.srv import GetPlanningScene
from moveit_msgs.msg import PlanningSceneComponents
from tf2_ros import Buffer, TransformListener, TransformException

from ..packets import read_samples
from ..preview import mock_sample
from .tracking import ServoLogic, arm_positions, states_consistent
from ..gripper import TriggerGripper


class Bridge(Node):
    def __init__(self, args):
        super().__init__("quest_servo_bridge")
        self.logic = ServoLogic(json.loads(args.config.read_text()))
        self.args = args
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", args.port))
        self.sock.setblocking(False)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.last_feedback = -float("inf")
        self.hw_q = None
        self.servo_q, self.servo_q_time = None, -float("inf")
        self.create_subscription(JointState, "/arm_joint_states", self.feedback,
                                 qos_profile_sensor_data)
        # Servo reads /joint_states (merged); it must match the hardware before Servo starts.
        self.create_subscription(JointState, "/joint_states", self.servo_input, 10)
        self.pub = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 1)
        self.status = self.create_publisher(String, "/quest_servo/status", 1)
        self.width = self.create_publisher(Float64, "/quest_servo/gripper_width_preview", 1)
        self.real_gripper_pub = (self.create_publisher(JointState, "/quest_servo/gripper_command", 1)
                                 if args.real_gripper else None)
        self.gripper = TriggerGripper(self.logic.mapper.c["gripper_max_width"],
                                      timeout=self.logic.mapper.c["timeout"],
                                      close_threshold=self.logic.mapper.c.get("trigger_close_threshold", .15),
                                      open_threshold=self.logic.mapper.c.get("trigger_open_threshold", .05))
        self.gripper_pub = (self.create_publisher(JointState, "/franka_gripper/joint_states", 1)
                            if args.fake_gripper else None)
        self.start_client = self.create_client(Trigger, "/servo_node/start_servo")
        self.start_future = None
        self.scene_client = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.scene_future = None
        self.started = False
        self.start = time.monotonic()
        self.seq = 0
        self.last_status = ""
        self.create_timer(0.01, self.tick)

    def feedback(self, msg):
        names = {f"fr3_joint{i}" for i in range(1, 8)}
        age = (self.get_clock().now().nanoseconds -
               (msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)) / 1e9
        if names.issubset(msg.name) and len(msg.position) == len(msg.name) and 0 <= age < 0.2:
            self.last_feedback = time.monotonic()
            self.hw_q = arm_positions(msg.name, msg.position)

    def servo_input(self, msg):
        q = arm_positions(msg.name, msg.position)
        if q is not None:
            self.servo_q, self.servo_q_time = q, time.monotonic()

    def publish_zero(self):
        msg = TwistStamped()
        msg.header.frame_id = "fr3_link0"
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

    def tick(self):
        now = time.monotonic()
        sample, malformed = read_samples(self.sock)
        if self.args.mock:
            sample = mock_sample(self.seq, now, self.start)
            self.seq += 1
        if malformed:
            self.logic.mapper.hold("invalid_packet")
            self.logic.last_sample = None
            sample = None
        finger_width = self.gripper.update(sample, now, malformed)
        if self.gripper_pub is not None:
            fingers = JointState()
            fingers.header.stamp = self.get_clock().now().to_msg()
            fingers.name = ["fr3_finger_joint1", "fr3_finger_joint2"]
            fingers.position = [finger_width / 2, finger_width / 2]
            self.gripper_pub.publish(fingers)
        valid = now - self.last_feedback < 0.2
        p, q = [0., 0., 0.], [0., 0., 0., 1.]
        try:
            transform = self.buffer.lookup_transform("fr3_link0", "fr3_link8", rclpy.time.Time())
            age = (self.get_clock().now().nanoseconds - (
                transform.header.stamp.sec * 10**9 + transform.header.stamp.nanosec)) / 1e9
            valid = valid and 0 <= age < 0.2
            t, r = transform.transform.translation, transform.transform.rotation
            p, q = [t.x, t.y, t.z], [r.x, r.y, r.z, r.w]
        except TransformException:
            valid = False
        servo_state_ok = (now - self.servo_q_time < 0.2 and states_consistent(self.servo_q, self.hw_q))
        if valid and not self.started and not servo_state_ok:
            if self.last_status != "waiting_for_servo_state":
                self.get_logger().info("waiting_for_servo_state: /joint_states does not match hardware yet")
                self.last_status = "waiting_for_servo_state"
        # Compare Servo's OWN state monitor, not just our subscription. The two
        # subscribers can receive the merged startup defaults at different times.
        internal_state_ok = False
        if valid and servo_state_ok and not self.started:
            if self.scene_future is None and self.scene_client.service_is_ready():
                request = GetPlanningScene.Request()
                request.components.components = PlanningSceneComponents.ROBOT_STATE
                self.scene_future = self.scene_client.call_async(request)
            elif self.scene_future is not None and self.scene_future.done():
                result = self.scene_future.result()
                if result is not None:
                    state = result.scene.robot_state.joint_state
                    internal_state_ok = states_consistent(
                        arm_positions(state.name, state.position), self.hw_q, tolerance=0.001)
                self.scene_future = None
        if valid and servo_state_ok and internal_state_ok and not self.started:
            if self.start_future is None and self.start_client.service_is_ready():
                self.start_future = self.start_client.call_async(Trigger.Request())
        if not self.started:
            if self.start_future is not None and self.start_future.done():
                self.started = bool(self.start_future.result().success)
                if self.started and self.args.mock:
                    self.start = now
                if not self.started:
                    self.start_future = None
        velocity = self.logic.update(sample, now, p, q, valid and self.started)
        if (self.real_gripper_pub is not None and self.gripper.valid and valid and self.started
                and sample is not None):
            command = JointState()
            command.header.stamp = self.get_clock().now().to_msg()
            command.name = ["width"]
            command.position = [float(self.gripper.target)]
            self.real_gripper_pub.publish(command)
        msg = TwistStamped()
        msg.header.frame_id = "fr3_link0"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = map(float, velocity[:3])
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = map(float, velocity[3:])
        self.pub.publish(msg)
        status = self.logic.mapper.status
        self.status.publish(String(data=status))
        self.width.publish(Float64(data=float(self.gripper.target)))
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/preview.json"))
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--mock", action="store_true")
    parser.add_argument("--fake-gripper", action="store_true",
                        help="Publish simulated finger states; never sends hardware actions")
    parser.add_argument("--real-gripper", action="store_true")
    args = parser.parse_args()
    if args.real_gripper and (args.fake_gripper or args.mock):
        parser.error("Real gripper cannot be combined with mock input or fake gripper")
    rclpy.init()
    bridge = Bridge(args)
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            bridge.publish_zero()
        bridge.sock.close()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
