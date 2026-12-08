"""Offline integration checks for native and full bridge paths (no robot connection)."""
import argparse
from contextlib import contextmanager, ExitStack
import json
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from franka_quest.mapping import DirectLogic
from franka_quest.packets import COMMAND, Sample, unpack_feedback

LOG = ROOT / 'log/real_runtime'
MODEL = LOG / 'fr3-direct-model.urdf'


def check_idle(ports):
    # These tests intentionally use the standard direct-control ports. Refuse to
    # run alongside an existing controller rather than disrupting its session.
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            name = (proc / 'comm').read_text().strip()
        except OSError:
            continue
        if name in ('franka_direct', 'ros2_control_no', 'franka_gripper_'):
            raise RuntimeError('Stop existing arm/hand controllers before the offline smoke test')
    with ExitStack() as stack:
        for port in ports:
            sock = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            sock.bind(('127.0.0.1', port))


@contextmanager
def simulation(command, name):
    LOG.mkdir(parents=True, exist_ok=True)
    path = LOG / name
    with path.open('w') as log:
        proc = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=5)
    if proc.returncode:
        raise RuntimeError(f'Simulator failed; see {path}')


def input_packet(seq, now, grip, z):
    return dict(version=1, sequence=seq, sent=now, valid=True, position=[0, 0, z],
                quaternion_xyzw=[0, 0, 0, 1], grip=grip, trigger=0)


def native():
    check_idle((5559, 5560))
    logic = DirectLogic(json.loads((ROOT / 'config/vr_direct.json').read_text()))
    records = []
    seq = 0
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 5560))
        sock.settimeout(.05)
        command = [str(ROOT / 'build/direct_control/franka_direct'), '--simulate',
                   '--model', str(MODEL), '--duration', '7']
        with simulation(command, 'direct-smoke.log') as proc:
            start = time.monotonic()
            while time.monotonic() - start < 6:
                try:
                    feedback = unpack_feedback(sock.recv(4096), time.monotonic())
                except socket.timeout:
                    if proc.poll() is not None:
                        raise RuntimeError('Simulator exited early')
                    continue
                now = time.monotonic()
                elapsed = now - start
                grip = int(.5 < elapsed < 2 or 3 < elapsed)
                z = -.02 if 1 < elapsed < 3.5 else (-.04 if elapsed >= 3.5 else 0)
                sample = Sample.parse(input_packet(seq, now, grip, z))
                engaged = logic.update(sample, now, feedback)
                records.append((elapsed, np.array(feedback['q']), feedback['fault']))
                if elapsed < 4:
                    pose = [*logic.mapper.p, *logic.mapper.r.as_quat()]
                    sock.sendto(COMMAND.pack(seq, now, engaged, *pose), ('127.0.0.1', 5559))
                seq += 1
    origin = records[0][1]
    movement = max(float(np.max(np.abs(q - origin))) for t, q, f in records if t < 2)
    assert movement > .005, f'No useful IK movement: {movement}'
    for low, high in ((2.7, 2.95), (5.5, 6.0)):
        q = np.array([q for t, q, f in records if low < t < high])
        assert len(q) > 3 and np.max(np.ptp(q, axis=0)) < 1e-5, 'Did not settle on release/dropout'
    assert all(f for t, q, f in records if t > 5.5), 'Missing transport did not fault'
    print(f'PASS: native IK motion {movement:.6f}rad, clutch-release and stale UDP braking')


def bridge():
    check_idle((5556, 5559, 5560))
    command = [sys.executable, 'scripts/teleop.py', '--simulate', '--input-port', '5556',
               '--duration', '6']
    name = 'direct-bridge-smoke.log'
    with simulation(command, name) as proc:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            start, seq = time.monotonic(), 0
            while proc.poll() is None and time.monotonic() - start < 9:
                now = time.monotonic()
                t = now - start
                if t < 4:
                    packet = input_packet(seq, now, int(1 < t < 3), -.02 if t > 1.5 else 0)
                    sock.sendto(json.dumps(packet).encode(), ('127.0.0.1', 5556))
                    seq += 1
                time.sleep(.01)
            proc.wait(timeout=5)
    text = (LOG / name).read_text()
    for marker in ('direct bridge: engaged', 'direct bridge: released',
                   'direct bridge: stale_input', 'Direct controller stopped.'):
        assert marker in text, text
    motion = re.search(r'Simulation max_joint_motion=([\d.e+-]+)', text)
    assert motion and float(motion[1]) > .005, text
    print('PASS: Capture-shaped UDP -> bridge -> IK -> Ruckig -> fake plant, release/timeout/shutdown')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('all', 'native', 'bridge'), default='all')
    args = parser.parse_args()
    if args.mode in ('all', 'native'):
        native()
    if args.mode in ('all', 'bridge'):
        bridge()


if __name__ == '__main__':
    main()
