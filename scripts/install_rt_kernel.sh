#!/usr/bin/env bash
# Install only the kernel packages produced by build_rt_kernel.sh.
# Keeps existing kernels and does not reboot or change the GRUB default.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work="$root/build/realtime"
[[ $EUID -eq 0 && -n ${SUDO_USER:-} ]] || { echo 'Run: sudo bash scripts/install_rt_kernel.sh'; exit 1; }
release=$(cat "$work/kernelrelease")
[[ "$release" == 6.8.0-rt8-franka ]] || { echo "Unexpected kernel: $release"; exit 1; }
headers="$work/linux-headers-${release}_6.8.0-rt8-franka-1_amd64.deb"
image="$work/linux-image-${release}_6.8.0-rt8-franka-1_amd64.deb"
[[ -f "$headers" && -f "$image" ]] || { echo 'Build both kernel packages first.'; exit 1; }
export IGNORE_PREEMPT_RT_PRESENCE=1
dpkg -i "$headers" "$image"
dkms autoinstall -k "$release"
modinfo -k "$release" nvidia >/dev/null
[[ -s "/boot/initrd.img-$release" ]]
bash "$root/scripts/setup_realtime_permissions.sh"
update-grub
echo "Installed $release. Save your work, then reboot manually."
echo 'Choose this kernel in GRUB → Advanced options for Ubuntu.'
echo 'If graphics/network fail, boot the previous generic kernel from the same menu.'
echo "After login: verify uname -r, /sys/kernel/realtime, ulimit -r, and nvidia-smi"
