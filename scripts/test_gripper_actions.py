"""Mock action-server test; no Franka driver or robot connection is created."""
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import GripperCommand
from sensor_msgs.msg import JointState


def main():
    assert os.environ.get("ROS_DOMAIN_ID") == "179", "Use isolated domain 179"
    rclpy.init()
    node = Node("mock_franka_hand")
    goals, cancels = [], []

    def execute(handle):
        goals.append((handle.request.command.position, handle.request.command.max_effort))
        deadline = time.monotonic()+1.5
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                cancels.append(handle.request.command.position)
                time.sleep(.15)  # Model delayed hardware cancellation acknowledgement.
                handle.canceled()
                return GripperCommand.Result()
            time.sleep(.01)
        handle.succeed()
        result = GripperCommand.Result()
        result.reached_goal = True
        return result

    server = ActionServer(node, GripperCommand, "/franka_gripper/gripper_action", execute,
                          cancel_callback=lambda _: CancelResponse.ACCEPT,
                          callback_group=ReentrantCallbackGroup())
    state = node.create_publisher(JointState, "/franka_gripper/joint_states", 1)
    command = node.create_publisher(JointState, "/quest_servo/gripper_command", 1)

    def feedback():
        msg = JointState()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.name = ["fr3_finger_joint1", "fr3_finger_joint2"]
        msg.position = [.04, .04]
        state.publish(msg)

    node.create_timer(.02, feedback)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    log = open("/tmp/franka-gripper-action-test.log", "w")
    proc = subprocess.Popen(["/usr/bin/python3", "-m", "franka_quest.gripper"],
                            cwd=Path(__file__).resolve().parents[1], stdout=log, stderr=subprocess.STDOUT)

    def send(width, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            if width is not None:
                msg = JointState()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.name, msg.position = ["width"], [width]
                command.publish(msg)
            time.sleep(.02)

    try:
        send(.08, 2)
        assert not goals, "Initial released trigger must not move the hand"
        send(0., .5)
        assert goals and goals[-1] == (0., 20.), goals
        send(.08, 2)
        assert cancels and goals[-1] == (.04, 20.), (goals, cancels)
        send(0., .3)
        before = len(cancels)
        send(None, .7)
        assert len(cancels) > before, "Lost input did not cancel active close"
        count = len(goals)
        send(0., .3)
        assert len(goals) == count, "Reconnected held trigger must not restart motion"
        send(.08, .3)
        send(0., .3)
        before = len(goals)
        send(.08, .06)
        send(0., .5)
        assert len(goals) == before + 1 and goals[-1] == (0., 20.), (
            "Close/open/close during cancellation lost the latest target", goals)
        print("PASS: delayed-cancel close/open/close resends latest close")
        print("PASS: startup no-motion, close/open half-width mapping, cancel before reversal, watchdog cancellation, rearm")
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        executor.shutdown()
        thread.join()
        server.destroy()
        node.destroy_node()
        rclpy.shutdown()
        log.close()


if __name__ == "__main__":
    main()
