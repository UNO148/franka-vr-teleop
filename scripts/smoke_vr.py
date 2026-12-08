"""Run a bounded fake-hardware test, send UDP input, verify movement and timeout."""
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from geometry_msgs.msg import TwistStamped

ROOT = Path(__file__).resolve().parents[1]


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "176":
        raise SystemExit("Run with ROS_DOMAIN_ID=176 to isolate the fake test")
    log = open("/tmp/franka-vr-integration.log", "w")
    proc = subprocess.Popen(["bash", "scripts/vr.sh", "fake", "use_rviz:=false", "input_port:=5556"], cwd=ROOT,
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("quest_integration_test")
    positions, statuses, twists = [], [], []
    fingers = []
    node.create_subscription(JointState, "/franka_gripper/joint_states",
                             lambda m: fingers.append(list(m.position)), 10)
    node.create_subscription(JointState, "/arm_joint_states",
                             lambda m: positions.append(list(m.position)), 10)
    node.create_subscription(String, "/quest_servo/status", lambda m: statuses.append(m.data), 10)
    node.create_subscription(TwistStamped, "/servo_node/delta_twist_cmds",
                            lambda m: twists.append([m.twist.linear.x, m.twist.linear.y, m.twist.linear.z,
                                                     m.twist.angular.x, m.twist.angular.y, m.twist.angular.z]), 10)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            begin = time.monotonic()
            seq = 0
            while time.monotonic() - begin < 12:
                elapsed = time.monotonic() - begin
                if elapsed < 10:
                    packet = dict(version=1, sequence=seq, sent=time.monotonic(), valid=True,
                                  position=[0, 0, -0.04 * math.sin(elapsed)],
                                  quaternion_xyzw=[0, 0, 0, 1], grip=0 if elapsed < 5 else 1,
                                  trigger=1 if 3 <= elapsed < 6 else 0)
                    sock.sendto(json.dumps(packet).encode(), ("127.0.0.1", 5556))
                    seq += 1
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.005)
        assert proc.poll() is None, "launch exited early; inspect /tmp/franka-vr-integration.log"
        assert positions, "no robot joint state"
        delta = max(max(abs(a - b) for a, b in zip(positions[0], p)) for p in positions)
        assert delta > 0.001, f"fake robot did not move: {delta}"
        assert "engaged" in statuses and statuses[-1] == "stale_input", set(statuses)
        assert twists and max(abs(x) for x in twists[-1]) == 0, "timeout did not zero twist"
        assert fingers and min(sum(p) for p in fingers) < 0.001, "trigger did not close fingers"
        assert abs(sum(fingers[-1]) - .08) < .001, "trigger release did not reopen fingers"
        print(f"PASS: UDP -> Servo -> fake FR3; max joint change {delta:.5f} rad; timeout zero verified")
        print("PASS: trigger closed both fingers and release reopened to 0.08 m")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        log.close()


if __name__ == "__main__":
    main()
