"""Read-only checks for local real-robot execution; no robot commands.

Usage: python3 scripts/check_real.py [--realtime auto|off] --robot-ip ROBOT_IP
"""
import argparse
import json
import socket
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from franka_quest import realtime  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--realtime", choices=realtime.MODES, default="auto")
parser.add_argument("--robot-ip", required=True)
parser.add_argument("--robot-interface", help="Require your dedicated robot network interface")
args = parser.parse_args()

rt_kernel = realtime.kernel_is_rt()
plan = realtime.plan(args.realtime, rt_kernel, realtime.rtprio_limit(), realtime.cpu_governors())
print(f"INFO kernel PREEMPT_RT={rt_kernel}, realtime:={args.realtime} -> libfranka {plan.libfranka_config}")

checks = [("Realtime plan has no blocking errors", not plan.errors)]
if args.robot_interface:
    route = subprocess.run(["ip", "-j", "route", "get", args.robot_ip],
                           capture_output=True, text=True, check=True)
    defaults = subprocess.run(["ip", "-j", "route", "show", "default"],
                              capture_output=True, text=True, check=True)
    selected = json.loads(route.stdout)[0]
    shared = any(r.get("dev") == args.robot_interface for r in json.loads(defaults.stdout))
    checks.append(("Robot route uses dedicated interface without gateway",
                   selected.get("dev") == args.robot_interface
                   and "gateway" not in selected and not shared))
    print("INFO robot route:", selected)
    print("INFO routing checks cannot verify physical cabling or 1 kHz command delivery")
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
    try:
        s.bind(("127.0.0.1", 5557))
        available = True
    except OSError:
        available = False
checks.append(("Real input port 5557 free", available))
ping = subprocess.run(["ping", "-c", "20", "-i", "0.05", "-W", "1", args.robot_ip],
                      capture_output=True, text=True)
checks.append((f"Robot {args.robot_ip} reachable", ping.returncode == 0))
summary = [line for line in ping.stdout.splitlines() if "rtt" in line or "loss" in line]
for label, ok in checks:
    print(("OK   " if ok else "FAIL ") + label)
for line in summary:
    print("INFO ping " + line.strip())
for message in plan.errors:
    print("FAIL " + message)
for message in plan.warnings:
    print("WARN " + message)
print("Next (read-only): bash scripts/read_robot_state.sh", args.robot_ip, "--latency 30")
print("Also required: Desk FCI active, workspace/axis calibration, correct FR3 + Franka Hand model.")
raise SystemExit(0 if all(ok for _, ok in checks) else 1)
