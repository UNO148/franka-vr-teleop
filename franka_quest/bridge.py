"""Bridge Capture packets to the native arm controller and optional ROS hand."""
import argparse
import json
from pathlib import Path
import signal
import socket
import struct
import time

from .gripper import TriggerGripper
from .mapping import DirectLogic
from .packets import COMMAND, read_samples, unpack_feedback


class ArmLink:
    """Local C++ protocol; drain bounded queues and reject old feedback."""

    def __init__(self, sock):
        self.sock = sock
        self.sequence = 0
        self.feedback = None
        self.feedback_seq = -1

    def receive(self):
        for _ in range(100):
            try:
                feedback = unpack_feedback(self.sock.recv(4096), time.monotonic())
                if feedback['sequence'] <= self.feedback_seq:
                    raise ValueError('Out-of-order feedback')
                self.feedback, self.feedback_seq = feedback, feedback['sequence']
            except BlockingIOError:
                break
            except (ValueError, TypeError, struct.error):
                self.feedback = None
        return self.feedback

    def send(self, mapper, now, engaged):
        payload = COMMAND.pack(self.sequence, now, int(engaged), *mapper.p, *mapper.r.as_quat())
        self.sock.sendto(payload, ('127.0.0.1', 5559))
        self.sequence += 1

    def feedback_ok(self, now):
        f = self.feedback
        return f is not None and 0 <= now - f['stamp'] < .15 and not f['fault']


class HandPublisher:
    """Only the optional hand path imports ROS."""

    def __init__(self):
        import rclpy
        from sensor_msgs.msg import JointState

        self.ros, self.message = rclpy, JointState
        rclpy.init()
        self.node = rclpy.create_node('quest_direct_hand_bridge')
        self.publisher = self.node.create_publisher(JointState, '/quest_servo/gripper_command', 1)

    def send(self, width):
        msg = self.message()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name, msg.position = ['width'], [float(width)]
        self.publisher.publish(msg)

    def close(self):
        self.node.destroy_node()
        self.ros.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path('config/vr_direct.json'))
    parser.add_argument('--port', type=int, default=5557)
    parser.add_argument('--translation-scale', type=float, choices=(1., 1.2, 1.3, 1.5, 2.))
    parser.add_argument('--real-gripper', action='store_true')
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    if args.translation_scale is not None:
        config['translation_scale'] = args.translation_scale
    if config.get('simulation_only') or config.get('direct_pose_target') is not True:
        parser.error('Direct controller requires its full-pose config')
    logic = DirectLogic(config)
    print(f"direct bridge: translation scale={config['translation_scale']}x", flush=True)
    gripper = TriggerGripper(config['gripper_max_width'], timeout=config['timeout'],
                             close_threshold=.15, open_threshold=.05)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    last_status = None
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as capture, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as backend:
        for sock, port in ((capture, args.port), (backend, 5560)):
            sock.bind(('127.0.0.1', port))
            sock.setblocking(False)
        arm = ArmLink(backend)
        hand = HandPublisher() if args.real_gripper else None
        try:
            while running:
                start = time.monotonic()
                sample, malformed = read_samples(capture)
                feedback = arm.receive()
                now = time.monotonic()
                engaged = logic.update(sample, now, feedback, malformed)
                arm.send(logic.mapper, now, engaged)
                gripper.update(sample, now, malformed)
                if hand and arm.feedback_ok(now) and gripper.valid and sample is not None:
                    hand.send(gripper.target)
                status = 'tracking_limited' if engaged and logic.target_limited else logic.mapper.status
                if status != last_status:
                    last_status = status
                    print('direct bridge:', status, flush=True)
                time.sleep(max(0, .01 - (time.monotonic() - start)))
        finally:
            try:
                arm.send(logic.mapper, time.monotonic(), False)
            finally:
                if hand:
                    hand.close()


if __name__ == '__main__':
    main()
