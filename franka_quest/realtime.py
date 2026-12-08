"""Decide how the real FR3 process runs: with or without PREEMPT_RT.

realtime="auto" (default): upstream behavior. RT kernel -> kEnforce (needs rtprio >= 98), else kIgnore.
realtime="off": libfranka RealtimeConfig::kIgnore on any kernel.
"""
import resource
from dataclasses import dataclass, field
from pathlib import Path

MODES = ("off", "auto")
REQUIRED_RTPRIO = 98


@dataclass
class RealtimePlan:
    env: dict = field(default_factory=dict)
    warnings: list = field(default_factory=list)
    errors: list = field(default_factory=list)
    libfranka_config: str = "ignore"


def kernel_is_rt(path=Path("/sys/kernel/realtime")):
    return path.exists() and path.read_text().strip() == "1"


def rtprio_limit():
    return resource.getrlimit(resource.RLIMIT_RTPRIO)[0]


def cpu_governors(root=Path("/sys/devices/system/cpu")):
    return sorted({p.read_text().strip() for p in root.glob("cpu[0-9]*/cpufreq/scaling_governor")})


def plan(mode, rt_kernel, rtprio, governors=()):
    if mode not in MODES:
        raise ValueError(f"realtime must be one of {MODES}, got {mode!r}")
    result = RealtimePlan()
    if mode == "auto" and rt_kernel:
        result.libfranka_config = "enforce"
        result.env["FRANKA_REALTIME_CONFIG"] = "auto"
        if rtprio < REQUIRED_RTPRIO:
            result.errors.append(f"realtime:=auto on a PREEMPT_RT kernel needs rtprio >= {REQUIRED_RTPRIO} "
                                 f"(current {rtprio}); use realtime:=off or run setup_realtime_permissions.sh")
        return result
    result.env["FRANKA_REALTIME_CONFIG"] = "ignore"
    result.warnings.append("Running without PREEMPT_RT: 1 kHz loop jitter can trigger "
                           "communication_constraints_violation. Check scripts/check_real.py and "
                           "the franka_read_state --latency result first.")
    if rtprio < REQUIRED_RTPRIO:
        result.warnings.append(f"rtprio limit {rtprio} < {REQUIRED_RTPRIO}: controller_manager thread will "
                               "not get SCHED_FIFO. Recommended even without PREEMPT_RT.")
    if governors and set(governors) != {"performance"}:
        result.warnings.append(f"CPU governor {','.join(governors)}: 'performance' reduces latency "
                               "(consult your platform and robot documentation).")
    return result
