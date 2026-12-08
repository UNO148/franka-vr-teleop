"""Read-only ROS telemetry; never publishes or starts robot control.
Run in the same ROS_DOMAIN_ID=178 as the real launch while making small motions.
Compares commanded and measured JOINT speeds, not Cartesian end-effector speeds.
"""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Int8
from trajectory_msgs.msg import JointTrajectory

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--seconds', type=float, default=20)
args = parser.parse_args()
if not 0 < args.seconds <= 120:
    parser.error('--seconds must be in (0,120]')
rclpy.init()
node = Node('vr_response_observer')
summary = dict(arm_messages=0, trajectory_messages=0, gripper_messages=0,
               max_command_joint_speed_rad_s=0., max_actual_joint_speed_rad_s=0.,
               vr_states=[], servo_status_codes=[])

def arm(m):
    summary['arm_messages'] += 1
    summary['max_actual_joint_speed_rad_s'] = max(
        summary['max_actual_joint_speed_rad_s'], max(map(abs, m.velocity), default=0.))

def trajectory(m):
    summary['trajectory_messages'] += 1
    for point in m.points:
        summary['max_command_joint_speed_rad_s'] = max(
            summary['max_command_joint_speed_rad_s'], max(map(abs, point.velocities), default=0.))

def status(m):
    if not summary['vr_states'] or summary['vr_states'][-1] != m.data:
        summary['vr_states'].append(m.data)

def servo(m):
    if m.data not in summary['servo_status_codes']:
        summary['servo_status_codes'].append(m.data)

def gripper(m):
    summary['gripper_messages'] += 1

node.create_subscription(JointState, '/arm_joint_states', arm, qos_profile_sensor_data)
node.create_subscription(JointState, '/franka_gripper/joint_states', gripper, qos_profile_sensor_data)
node.create_subscription(JointTrajectory, '/fr3_arm_controller/joint_trajectory', trajectory, 10)
node.create_subscription(String, '/quest_servo/status', status, 10)
node.create_subscription(Int8, '/servo_node/status', servo, 10)
try:
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
finally:
    print(json.dumps(summary, indent=2))
    node.destroy_node()
    rclpy.shutdown()
if not summary['arm_messages']:
    raise SystemExit('No arm state received: start the real launch in the same ROS domain first.')
