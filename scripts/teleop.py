"""Start and supervise the native arm, VR bridge and optional ROS hand."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from franka_quest import realtime


def check_robot(parser):
    plan = realtime.plan('auto', realtime.kernel_is_rt(), realtime.rtprio_limit(), realtime.cpu_governors())
    if not realtime.kernel_is_rt() or plan.errors:
        parser.error('PREEMPT_RT/RT permissions required: ' + str(plan.errors))
    for warning in plan.warnings:
        print('WARNING:', warning, flush=True)
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            command = (proc / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if not command:
            continue
        executable = Path(os.fsdecode(command[0])).name
        if executable in ('ros2_control_node', 'franka_direct', 'franka_gripper_node'):
            parser.error(f'Existing robot process {proc.name}: {executable}; stop it first')


def commands_for(args, binary):
    arm = [str(binary), '--stage', str(args.stage), '--duration', str(args.duration)]
    arm += (['--simulate', '--model', str(args.model)] if args.simulate else
            ['--enable-robot', '--robot-ip', args.robot_ip])
    bridge = [sys.executable, '-m', 'franka_quest.bridge', '--config', str(ROOT / 'config/vr_direct.json'),
              '--port', str(args.input_port)]
    if args.translation_scale is not None:
        bridge += ['--translation-scale', str(args.translation_scale)]
    commands = [arm, bridge]
    if not args.simulate and not args.no_gripper:
        bridge.append('--real-gripper')
        # Hand actions stay separate from the real-time arm path.
        commands += [
            [str(ROOT / 'install/franka_gripper/lib/franka_gripper/franka_gripper_node'),
             '--ros-args', '-r', '__node:=franka_gripper', '-p', 'robot_ip:=' + args.robot_ip,
             '-p', 'joint_names:=[fr3_finger_joint1, fr3_finger_joint2]',
             '-p', 'default_speed:=0.1', '-p', 'state_publish_rate:=30', '-p', 'feedback_publish_rate:=30',
             '-p', 'default_grasp_epsilon.inner:=0.005', '-p', 'default_grasp_epsilon.outer:=0.08'],
            [sys.executable, '-m', 'franka_quest.gripper'],
        ]
    return commands


def signal_child(child, sig):
    if child.poll() is None:
        try:
            os.killpg(child.pid, sig)
        except ProcessLookupError:
            pass


def shutdown(children):
    # Stop arm and input first; let the hand watchdog stop while its driver is alive.
    for child in children[:2]:
        signal_child(child, signal.SIGINT)
    if len(children) > 3 and children[3].poll() is None:
        signal_child(children[3], signal.SIGINT)
        try:
            children[3].wait(timeout=3)
        except subprocess.TimeoutExpired:
            pass
    for child in children[2:]:
        signal_child(child, signal.SIGINT)
    for child in children:
        for sig, timeout in ((signal.SIGTERM, 5), (signal.SIGKILL, 3)):
            try:
                child.wait(timeout=timeout)
                break
            except subprocess.TimeoutExpired:
                signal_child(child, sig)
        child.wait()


def supervise(commands):
    children = []
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    os.environ.setdefault('ROS_DOMAIN_ID', '178')
    try:
        for command in commands:
            if stopping:
                break
            children.append(subprocess.Popen(command, cwd=ROOT, start_new_session=True))
        while not stopping:
            exited = [child for child in children if child.poll() is not None]
            if exited:
                return next((c.returncode for c in exited if c.returncode), 0)
            time.sleep(.05)
        return 0
    finally:
        shutdown(children)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-ip', help='Required for real control; use your robot C2 IP')
    parser.add_argument('--stage', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--translation-scale', type=float, choices=(1., 1.2, 1.3, 1.5, 2.),
                        help='Controller-to-robot translation multiplier (default: config)')
    parser.add_argument('--enable-robot', action='store_true')
    parser.add_argument('--no-gripper', action='store_true')
    parser.add_argument('--simulate', action='store_true')
    parser.add_argument('--model', type=Path, default=ROOT / 'log/real_runtime/fr3-direct-model.urdf')
    parser.add_argument('--input-port', type=int, default=5557)
    parser.add_argument('--duration', type=float, default=0)
    args = parser.parse_args()
    if args.simulate and args.enable_robot:
        parser.error('Cannot combine --simulate and --enable-robot')
    if not args.simulate and not args.enable_robot:
        parser.error('Real control requires --enable-robot')
    if not args.simulate:
        if not args.robot_ip:
            parser.error("Real control requires --robot-ip")
        check_robot(parser)
    binary = ROOT / 'build/direct_control/franka_direct'
    if not binary.exists():
        parser.error('Run bash scripts/build_direct.sh first')
    return supervise(commands_for(args, binary))


if __name__ == '__main__':
    raise SystemExit(main())
