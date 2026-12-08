#!/usr/bin/env bash
# Run manually with sudo after reviewing; does not install a kernel or reboot.
set -euo pipefail
if [ "$EUID" -ne 0 ] || [ -z "${SUDO_USER:-}" ]; then
  echo 'Run: sudo bash scripts/setup_realtime_permissions.sh' >&2
  exit 1
fi
getent group realtime >/dev/null || groupadd realtime
usermod -aG realtime "$SUDO_USER"
cat > /etc/security/limits.d/90-franka-realtime.conf <<'EOF'
@realtime soft rtprio 99
@realtime hard rtprio 99
@realtime soft memlock 102400
@realtime hard memlock 102400
EOF
echo 'Permissions written. Log out and back in, then verify ulimit -r.'
echo 'A PREEMPT_RT kernel must also be installed and selected at boot.'
