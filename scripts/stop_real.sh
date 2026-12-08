#!/usr/bin/env bash
# Stop only the real sessions recorded in this workspace (not the CloudXR service).
set -euo pipefail
cd "$(dirname "$0")/.."
python3 - <<'PY'
import os
import signal
from pathlib import Path

for name, marker in [('capture', b'franka_quest.capture'),
                     ('robot', os.fsencode(Path.cwd() / 'launch/quest_servo.launch.py'))]:
    record = Path('log/real_runtime') / (name + '.pid')
    if not record.exists():
        continue
    pid = int(record.read_text())
    try:
        command = Path(f'/proc/{pid}/cmdline').read_bytes()
        if marker not in command or os.getpgid(pid) != pid:
            print(f'{name}: PID no longer belongs to the recorded session; skipped')
            continue
        os.killpg(pid, signal.SIGINT)
        print(f'{name}: stop requested')
    except (FileNotFoundError, ProcessLookupError):
        print(f'{name}: already stopped')
PY
