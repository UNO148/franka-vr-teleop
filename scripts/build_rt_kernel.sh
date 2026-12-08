#!/usr/bin/env bash
# Ubuntu Pro 없이 Franka 문서의 Linux 6.8 + RT8 패키지를 생성합니다.
# 시스템 설치/재부팅은 하지 않습니다. prepare 또는 build (기본) 사용.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work="$root/build/realtime"
mode=${1:-build}
[[ "$mode" == prepare || "$mode" == build ]] || { echo 'Usage: build_rt_kernel.sh [prepare|build]'; exit 2; }
[[ $EUID -ne 0 ]] || { echo 'Run as your normal user, without sudo.'; exit 1; }
mkdir -p "$work/downloads" "$work/gnupg"
chmod 700 "$work/gnupg"
cd "$work/downloads"
fetch() {
  local url=$1 name=${1##*/}
  if [[ ! -s "$name" ]]; then
    curl -fL --retry 3 "$url" -o "$name.part"
    mv "$name.part" "$name"
  fi
}
fetch https://www.kernel.org/pub/linux/kernel/v6.x/linux-6.8.tar.xz
fetch https://www.kernel.org/pub/linux/kernel/v6.x/linux-6.8.tar.sign
fetch https://www.kernel.org/pub/linux/kernel/projects/rt/6.8/older/patch-6.8-rt8.patch.xz
fetch https://www.kernel.org/pub/linux/kernel/projects/rt/6.8/older/patch-6.8-rt8.patch.sign
# Greg Kroah-Hartman / Sebastian Andrzej Siewior; keys scoped to this workspace.
for key in 647F28654894E3BD457199BE38DBBDC86092693E 57892E705233051337F6FDD105641F175712FA5B; do
  gpg --homedir "$work/gnupg" --list-keys "$key" >/dev/null 2>&1 ||
    gpg --homedir "$work/gnupg" --batch --keyserver hkps://keyserver.ubuntu.com --recv-keys "$key"
done
xz -cd linux-6.8.tar.xz | gpg --homedir "$work/gnupg" --verify linux-6.8.tar.sign -
xz -cd patch-6.8-rt8.patch.xz | gpg --homedir "$work/gnupg" --verify patch-6.8-rt8.patch.sign -
if [[ ! -f "$work/linux-6.8/.franka-patched" ]]; then
  if [[ -e "$work/linux-6.8" ]]; then
    echo 'Incomplete source tree exists; inspect it before retrying.' >&2
    exit 1
  fi
  tar -xf linux-6.8.tar.xz -C "$work"
  xz -cd patch-6.8-rt8.patch.xz | patch -d "$work/linux-6.8" -p1
  touch "$work/linux-6.8/.franka-patched"
fi
[[ "$mode" == prepare ]] && { echo "Verified and patched: $work/linux-6.8"; exit 0; }
for tool in gcc make flex bison bc dpkg-buildpackage dh fakeroot rsync cpio; do
  command -v "$tool" >/dev/null || { echo "Missing $tool. Install README RT build dependencies first."; exit 1; }
done
cd "$work/linux-6.8"
if [[ ! -f .franka-configured ]]; then
  cp "/boot/config-$(uname -r)" .config
  scripts/config --disable PREEMPT_NONE --disable PREEMPT_VOLUNTARY --disable PREEMPT \
    --enable EXPERT --enable PREEMPT_RT --disable PREEMPT_DYNAMIC \
    --disable DEBUG_INFO --disable DEBUG_INFO_DWARF_TOOLCHAIN_DEFAULT \
    --disable DEBUG_INFO_DWARF4 --disable DEBUG_INFO_DWARF5 --enable DEBUG_INFO_NONE \
    --disable DEBUG_INFO_BTF --disable DEBUG_INFO_BTF_MODULES \
    --set-str SYSTEM_TRUSTED_KEYS '' --set-str SYSTEM_REVOCATION_KEYS '' \
    --set-str LOCALVERSION '-franka' --disable LOCALVERSION_AUTO
  make olddefconfig
  grep -qx 'CONFIG_PREEMPT_RT=y' .config
  touch .franka-configured
fi
grep -qx 'CONFIG_PREEMPT_RT=y' .config
jobs=${RT_BUILD_JOBS:-8}
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || exit 2
make -j"$jobs" bindeb-pkg KDEB_PKGVERSION=6.8.0-rt8-franka-1 2>&1 | tee "$work/build.log"
make -s kernelrelease > "$work/kernelrelease"
echo "Packages ready in $work. Review scripts/install_rt_kernel.sh before installation."
