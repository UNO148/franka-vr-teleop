"""Preview targets in JSON or ROS 2. Never opens a Franka connection."""
import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
import socket
import time

from .mapping import Mapper
from .packets import Sample


class RosPreview:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String, Float64
        self.rclpy, self.pose_type, self.text_type, self.width_type = rclpy, PoseStamped, String, Float64
        rclpy.init()
        self.node = rclpy.create_node("franka_quest_preview")
        self.pose_pub = self.node.create_publisher(PoseStamped, "/quest_preview/target_pose", 1)
        self.status_pub = self.node.create_publisher(String, "/quest_preview/status", 1)
        self.width_pub = self.node.create_publisher(Float64, "/quest_preview/gripper_width", 1)

    def publish(self, output):
        pose = self.pose_type()
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.header.frame_id = "fr3_link0"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = output["position"]
        q = pose.pose.orientation
        q.x, q.y, q.z, q.w = output["quaternion_xyzw"]
        self.pose_pub.publish(pose)
        self.status_pub.publish(self.text_type(data=output["status"]))
        self.width_pub.publish(self.width_type(data=output["gripper_width"]))
        self.rclpy.spin_once(self.node, timeout_sec=0)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def mock_sample(seq, now, start):
    elapsed = now - start
    return Sample.parse(dict(version=1, sequence=seq, sent=now, valid=True,
                             position=[0, 0, -0.1 * math.sin(elapsed)],
                             quaternion_xyzw=[0, 0, 0, 1],
                             grip=0 if elapsed < 0.5 else 1, trigger=0.2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/preview.json"))
    parser.add_argument("--mock", action="store_true")
    parser.add_argument("--ros", action="store_true", help="Publish preview-only ROS topics")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--duration", type=float, default=0, help="Seconds; 0 runs until Ctrl+C")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("duration must be finite and non-negative")
    mapper = Mapper(json.loads(args.config.read_text()))
    ros = RosPreview() if args.ros else None
    start = time.monotonic()
    last_print = -math.inf
    seq = 0
    try:
        with (nullcontext() if args.mock else socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as sock:
            if not args.mock:
                sock.bind(("127.0.0.1", args.port))
                sock.settimeout(mapper.c["timeout"])
            while not args.duration or time.monotonic() - start < args.duration:
                if args.mock:
                    sample = mock_sample(seq, time.monotonic(), start)
                    seq += 1
                else:
                    try:
                        data, _ = sock.recvfrom(4096)
                        sample = Sample.parse(json.loads(data))
                    except (socket.timeout, ValueError, KeyError, TypeError, OverflowError):
                        sample = None
                now = time.monotonic()
                output = mapper.step(sample, now)
                if ros:
                    ros.publish(output)
                if now - last_print >= 0.2:
                    print(json.dumps(output, allow_nan=False), flush=True)
                    last_print = now
                if args.mock:
                    time.sleep(1 / 60)
    except KeyboardInterrupt:
        pass
    finally:
        if ros:
            ros.publish(mapper.hold("stopped"))
            ros.close()


if __name__ == "__main__":
    main()
