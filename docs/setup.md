# Installation and operation on a new workstation

[English](#0-prerequisites-and-versions) · [한국어](#한국어)

This guide covers the final `direct` path on Ubuntu 22.04 x86_64. The arm computes its own C++ inverse kinematics and does not require MoveIt. ROS 2 Humble provides the build environment and the optional Franka Hand action. Versions were inspected on the development workstation; a complete installation from a fresh machine has not yet been reproduced.

## 0. Prerequisites and versions

See the [reference environment](../README.md#reference-versions).

- Ubuntu 22.04 PC with supported NVIDIA hardware and network interfaces.
- Franka Research 3, Control box, access to FCI, optional Franka Hand, and a work area prepared according to the manufacturer instructions.
- Meta Quest 3 with Touch Plus controllers and Wi-Fi connectivity to the PC.
- Initial robot system image 5.9.1 and libfranka 0.20.4. Verify the [FR3 compatibility matrix](https://franka.de/fr3-compatibility-matrix) and the requirements for your system image.
- Check GPU and driver requirements in the [Isaac Capture quick start](https://nvidia.github.io/IsaacCapture/main/teleop/quick_start.html), including compatibility with a real-time kernel.

```bash
lsb_release -ds
uname -r
nvidia-smi
/usr/bin/python3 --version
```

Keep the Ubuntu system Python (3.10). Use a separate Python 3.11 environment for Capture. NVIDIA operation should be verified before using the headset; the recorded driver/hardware combination does not guarantee compatibility with every PC.

## 1. Get the project

Clone the repository or extract its source ZIP. From GitHub, copy the HTTPS URL under **Code**:

```bash
git clone https://github.com/UNO148/franka-vr-teleop.git
cd franka-vr-teleop
```

If the repository name differs, use its actual URL and directory. For a source archive, enter the extracted directory containing `README.md`, `config/`, and `scripts/`. All subsequent project commands run from the root. External checkouts, install prefixes and virtual environments are rebuilt locally.

## 2. Install ROS 2 Humble and build tools

If ROS is not installed, configure the package repository and signing key using the [official Humble Ubuntu guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Then install:

```bash
sudo apt-get update
sudo apt-get install ros-humble-ros-base git cmake build-essential \
  python3-colcon-common-extensions python3-vcstool python3-rosdep python3-pip \
  python3-numpy python3-scipy libeigen3-dev libtinyxml2-dev \
  libpoco-dev libconsole-bridge-dev libfmt-dev \
  ros-humble-pinocchio ros-humble-ruckig
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
```

The distribution should be `humble`. The reference system Python uses NumPy 1.26.4 and SciPy 1.15.3. If the distribution packages are older than the project requirements, or to reproduce those versions, install them in the user site of a dedicated development account:

```bash
/usr/bin/python3 -m pip install --user 'numpy==1.26.4' 'scipy==1.15.3'
/usr/bin/python3 -c 'import numpy, scipy, rclpy; print(numpy.__version__, scipy.__version__)'
python3 -m unittest discover -s tests -v
```

Do not replace the ROS system Python or overwrite system packages with `sudo pip`. Consider effects on other projects sharing the account.

## 3. Download and build libfranka and the hand driver

```bash
source /opt/ros/humble/setup.bash
mkdir -p src
vcs import src < config/dependencies.repos
git -C src/libfranka submodule update --init --recursive
```

The [manifest](../config/dependencies.repos) pins libfranka 0.20.4 and the reference franka_ros2 Humble commit. The libfranka `common` submodule is required. Do not import over a modified existing checkout.

If rosdep has not been initialized, run `sudo rosdep init` once. Then:

```bash
rosdep update
rosdep install --from-paths src/libfranka src/franka_ros2/franka_msgs \
  src/franka_ros2/franka_gripper --ignore-src --rosdistro humble -r -y
colcon build --packages-up-to franka_gripper \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
source install/setup.bash
bash scripts/build_direct.sh
```

This builds the required message, library and hand packages and the native arm executable. A full MoveIt workspace build is unnecessary.

```bash
build/direct_control/franka_direct --help
ros2 pkg prefix franka_gripper
python3 scripts/teleop.py --help
```

If CMake cannot find Franka, source `install/setup.bash`. If it cannot find Ruckig, verify `ros-humble-ruckig` and the Humble environment. Distribution package build numbers can change with updates.

## 4. Install NVIDIA Isaac Capture

Open a fresh terminal without sourcing ROS. Install [uv](https://docs.astral.sh/uv/getting-started/installation/) and run from the project root:

```bash
uv venv --python 3.11.16 --seed .venv-capture
.venv-capture/bin/python -m pip install --pre \
  --extra-index-url https://pypi.nvidia.com \
  -r config/capture-requirements.lock 'isaaccapture[cloudxr]==1.8.70a1'
.venv-capture/bin/python -m pip check
.venv-capture/bin/python -c 'import sys, importlib.metadata as m; print(sys.version); print(m.version("isaaccapture"))'
```

Alternatively, create the environment using an installed Python 3.11.16 (`python3.11 -m venv .venv-capture`). If that exact patch version is unavailable, document any 3.11.x substitution. Capture 1.8.70a1 is a pre-release; check the NVIDIA index and [distribution instructions](https://nvidia.github.io/IsaacCapture/main/teleop/quick_start.html) before changing SDK versions. The adapter uses the `HeadPose` or `None` return format from `HeadTracker.get_head()`.

The lock records the inspected Capture environment, including the CloudXR extra. Run `pip check` without ROS Python paths. If your shell automatically sources ROS, compare with `env -u PYTHONPATH .venv-capture/bin/python -m pip check`. Review the CloudXR EULA and certificate setup yourself.

## 5. PREEMPT_RT and privileges

The direct hardware path requires PREEMPT_RT and a real-time priority limit of at least 98. Follow the [official Franka RT guide](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html) for a kernel compatible with your PC, NVIDIA driver, and NIC. The reference kernel is `6.8.0-rt8-franka`.

```bash
uname -r
cat /sys/kernel/realtime
ulimit -r
```

The latter two results must be `1` and at least `98`. If permissions are missing, review and run:

```bash
sudo bash scripts/setup_realtime_permissions.sh
```

Log out and back in, then recheck. Do not run the real controller as root. Ubuntu Pro is not inherently required; use a supported RT kernel compatible with your hardware and keep a recovery boot path. Kernel or driver changes are not performed automatically.

<details>
<summary>Reference Linux 6.8 + RT8 build (optional)</summary>

Skip this if a compatible PREEMPT_RT kernel is already running. These are historical reproduction scripts, not a universal kernel installation recommendation. Review NVIDIA/NIC drivers, DKMS, Secure Boot policy, kernel maintenance and the existing recovery kernel with your administrator first.

```bash
sudo apt-get install build-essential bc curl debhelper dpkg-dev devscripts \
  fakeroot libssl-dev libelf-dev bison flex cpio kmod rsync libncurses-dev \
  gnupg xz-utils dkms
bash scripts/build_rt_kernel.sh prepare
bash scripts/build_rt_kernel.sh build
```

Inspect the generated packages and installation script before installing:

```bash
sudo bash scripts/install_rt_kernel.sh
```

The script installs kernel packages and builds DKMS modules. Investigate any failure before rebooting. After a successful installation, save work and reboot manually into `6.8.0-rt8-franka` under GRUB Advanced options. Verify the RT flag, permissions, NVIDIA operation and NIC connectivity. Boot the previous working kernel if driver setup fails.

</details>

## 6. Network and Franka Desk

```text
Quest 3 -- Wi-Fi / CloudXR -- PC
                             |
                             +-- dedicated Ethernet -- FR3 Control C2
```

Connect the Control box C2 port to the workstation. The reference configuration separates Quest networking from the dedicated FCI connection. Use addresses appropriate to your network: the documentation-only addresses `192.0.2.11/24` (robot) and `192.0.2.10/24` (PC) illustrate different addresses on one subnet. Replace them with the actual configured addresses. If the two interfaces use overlapping networks, distinguish routing between them. Machine-specific routing and NIC installation helpers are excluded from public distribution.

```bash
ip -br addr
ip route get 192.0.2.11
ping -c 3 192.0.2.11
```

Replace the example IP with the robot's actual address. Verify that its route uses the FCI Ethernet interface. In Franka Desk, check the system image and FCI feature, then activate FCI following the robot instructions. Consult the [compatibility matrix](https://franka.de/fr3-compatibility-matrix).

Configure CloudXR networking using the [NVIDIA firewall documentation](https://nvidia.github.io/IsaacCapture/main/teleop/quick_start.html). Restrict access to the necessary trusted LAN connections. The control UDP ports 5557/5559/5560 are localhost-only and do not need external exposure.

| Quest WebXR default ports | Purpose |
|---|---|
| UDP 47998 | CloudXR runtime |
| TCP 49100, 48322 | Connection and web client/proxy |

Check port requirements against your installed CloudXR version and launcher configuration.

## 7. Read-only checks and offline validation

With all other controllers stopped and the robot prepared for FCI:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p log/real_runtime
build/direct_control/franka_direct --check --robot-ip 192.0.2.11 \
  --export-model log/real_runtime/fr3-direct-model.urdf
```

This reads the model and state without starting arm control. Look for `PASS: read-only robot model/state check`. Robot-exported models are not bundled; the real backend reads the model at startup, whereas the offline plant uses the saved file.

```bash
python3 -m unittest discover -s tests -v
build/direct_control/franka_direct --self-test --model log/real_runtime/fr3-direct-model.urdf
python3 scripts/smoke.py
```

The smoke script uses the offline plant and checks existing controllers/ports. Do not run it concurrently with real robot control. This plant models ideal joint tracking, not collision or inertial dynamics.

## 8. Quest connection and real operation

Verify a clear work area and suitable separation from people and objects for initial tests. Stop existing arm controllers. Start each terminal from the repository root.

**Terminal 1 — Capture (wearing the headset):**

```bash
bash scripts/vr.sh capture-real
```

For a fixed headset with its outside cameras facing the operator:

```bash
bash scripts/vr.sh capture-real --desktop-facing-user
```

Run one mode only. Open the PC's CloudXR URL printed by the launcher, usually `https://<PC_IP>:48322/client/`, in the Quest browser and connect. This is not the robot Desk address. Keep the controller within tracking coverage. Confirm `valid=True`; in desktop mode, release both buttons until `desktop_frame_ready` appears.

**Terminal 2 — optional offline direction/input check:**

```bash
bash scripts/vr.sh direct-fake --translation-scale 1.2
```

Check tracking and stop logs. End this process completely before starting real control. This mode does not launch RViz or a physical simulator.

**Terminal 2 — real arm and hand:**

```bash
bash scripts/vr.sh direct --enable-robot --robot-ip 192.0.2.11 --translation-scale 1.2 --stage 1
```

Start with released grip and trigger. Grip, make a small movement, and confirm direction and deceleration on release. Add `--no-gripper` for arm-only operation. Translation scale and joint trajectory stage are separate parameters; the defaults are 1.2 and 1.

| Input | Function |
|---|---|
| Press and hold right grip | Anchor to measured pose and track relative hand motion |
| Release grip | Decelerate arm to stop |
| Press/release trigger | Close/open hand through separate action (start delay possible) |
| Tracking recovery | Observe a valid released grip, then grip again |
| Ctrl+C in arm terminal | Stop arm and optional hand processes |

The controller's bounds do not replace safety equipment or scene collision planning. Model IK checks reachability but not surrounding obstacles. Stop the arm terminal before the Capture terminal. The separate CloudXR service may remain running; stop it if needed:

```bash
.venv-capture/bin/python -m isaaccapture.cloudxr.service stop
```

## 9. Detailed version record

| Component | Reference version |
|---|---|
| libfranka / common | 0.20.4 / `d96c221a32c343384cbe2f77c61116ed58b84231` |
| franka_ros2 / franka_gripper | Humble 2.7.1, commit `3b50164eabbe2d461baca007bbbbe03c024387bd` |
| Ruckig / Pinocchio | 0.9.2 / 4.1.0 |
| rclpy / control_msgs | 3.3.22 / 4.9.0 |
| Eigen / TinyXML2 / Poco / console_bridge | 3.4.0 / 9.0.0 / 1.11.0 / 1.0.1 |
| Python (arm / Capture) | 3.10.12 / 3.11.16 |
| Arm NumPy / SciPy | 1.26.4 / 1.15.3 |
| Isaac Capture / Isaac Teleop / Capture NumPy | 1.8.70a1 / 1!1.8.70a1 / 2.4.6 |
| Capture CUDA Python packages | cupy-cuda12x 14.2.0, cuda-pathfinder 1.9.1 |
| Build tools | GCC 11.4.0, CMake 3.22.1 |

See the [Capture lock](../config/capture-requirements.lock), [version record](../config/versions.txt), and [source manifest](../config/dependencies.repos). When diagnosing issues, record kernel/priority, NVIDIA status, both Python versions and Capture/arm logs. See [troubleshooting](troubleshooting.md).

## Optional legacy MoveIt path

Not needed for direct control. Restore only to study the older path:

```bash
vcs import src < config/legacy-dependencies.repos
git -C src/franka_ros2 apply --check ../../patches/franka_ros2-humble-local.patch
git -C src/franka_ros2 apply ../../patches/franka_ros2-humble-local.patch
```

Apply the patch once to the clean pinned commit; do not reapply it to an already modified checkout. Restore `moveit_ros/moveit_servo` from the MoveIt commit noted in `config/versions.txt` into `src/moveit_servo`, together with its license, then resolve legacy dependencies and build the ROS packages separately. A fresh rebuild of that path has not been verified in this preparation.

## Management and diagnostic tools

| Tool | Effect |
|---|---|
| `build_direct.sh`, Python unit tests | Local build/test |
| `read_robot_state.sh`, `franka_direct --check` | Read real robot state/model |
| `smoke.py`, `smoke_vr.py` | Offline/fake operation; shared ports |
| `test_gripper_actions.py`, `compare_gripper_ros.py`, `gripper_direct.sh` | Can move the physical hand |
| `build_rt_kernel.sh`, `install_rt_kernel.sh` | Kernel build/system installation |
| `setup_realtime_permissions.sh` | Real-time privileges |
| `stop_real.sh` | Stops recorded legacy sessions; use Ctrl+C for direct control |

The NIC names, addresses and kernel paths in management tools are examples or previous workstation settings. Review them before using them on another machine.

---

## 한국어

이 가이드는 소스만 내려받은 Ubuntu 22.04 x86_64 PC의 최종 `direct` 제어 경로를 기준으로 합니다.
**팔의 역기구학은 자체 C++로 계산하며 MoveIt 설치는 필요하지 않습니다.** ROS 2 Humble은 빌드 환경과 선택적
Franka Hand action을 위해 사용합니다. 기존 개발 PC의 버전을 기록했지만 빈 PC 전체 재설치는 이번에 수행하지 않았습니다.

## 0. 준비 및 버전 확인

[README의 실행 환경 표](../README.md#개발-및-실행-환경)를 먼저 확인하세요.

- PC: Ubuntu 22.04 LTS x86_64, GPU와 네트워크 인터페이스가 지원되는 환경.
- 로봇: FR3와 Control 박스, FCI 기능 사용 권한, Franka Hand(그리퍼를 사용할 경우), 제조사 규정에 따라 준비한 작업 공간.
- VR: Meta Quest 3 및 Touch Plus 컨트롤러. PC와 통신 가능한 Wi-Fi.
- 시스템 이미지/라이브러리: 초기 시험 5.9.1 / libfranka 0.20.4. [FR3 호환표](https://franka.de/fr3-compatibility-matrix) 및 설치할 이미지의 릴리스 요구사항을 확인합니다.
- NVIDIA: [Isaac Capture 설치 안내](https://nvidia.github.io/IsaacCapture/main/teleop/quick_start.html)에 맞는 GPU/드라이버. RT 커널과 드라이버 호환 여부도 확인합니다.

```bash
lsb_release -ds
uname -r
nvidia-smi
/usr/bin/python3 --version
```

Ubuntu의 `/usr/bin/python3`(3.10)을 유지합니다. Python 3.11은 Capture 전용 가상환경에 설치합니다.
실제 동작 전 `nvidia-smi`가 정상 작동해야 합니다. 초기 시험의 GPU/드라이버 조합은 모든 PC에 대한 지원을 보장하지 않습니다.

## 1. 프로젝트 받기

GitHub에서 **Code → HTTPS**의 실제 저장소 URL을 복사하고 다음처럼 clone합니다.
다른 포크나 저장소를 사용한다면 주소와 폴더 이름을 실제 값으로 바꾸세요.

```bash
git clone https://github.com/UNO148/franka-vr-teleop.git
cd franka-vr-teleop
```

또는 소스 ZIP을 별도 폴더에 풀고 `README.md`, `config/`, `scripts/`가 있는 루트로 이동합니다.
이후 모든 프로젝트 명령은 루트에서 실행합니다. 아직 다른 PC에 원래 개발용 `src/`, `install/`, `.venv-capture/`를 복사할 필요는 없습니다.

## 2. ROS 2 Humble 및 빌드 도구 설치

ROS가 없다면 [ROS 2 Humble 공식 Ubuntu 설치 문서](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)의
저장소 설정과 키 설치를 먼저 완료합니다. ROS 패키지 저장소를 설정하고 나서:

```bash
sudo apt-get update
sudo apt-get install ros-humble-ros-base git cmake build-essential \
  python3-colcon-common-extensions python3-vcstool python3-rosdep python3-pip \
  python3-numpy python3-scipy libeigen3-dev libtinyxml2-dev \
  libpoco-dev libconsole-bridge-dev libfmt-dev \
  ros-humble-pinocchio ros-humble-ruckig
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
```

`humble`이 표시되어야 합니다. 현재 개발 PC는 ROS Python에 NumPy 1.26.4 및 SciPy 1.15.3을 사용합니다.
배포판 패키지가 프로젝트의 Python 요구 범위보다 낮거나 동일 버전으로 재현하고 싶은 경우, 전용 사용자 계정의 Python 사용자 영역에 설치합니다.

```bash
/usr/bin/python3 -m pip install --user 'numpy==1.26.4' 'scipy==1.15.3'
/usr/bin/python3 -c 'import numpy, scipy, rclpy; print(numpy.__version__, scipy.__version__)'
python3 -m unittest discover -s tests -v
```

`sudo pip`로 시스템 패키지를 덮어쓰지 않습니다. ROS Humble이 사용하는 시스템 Python 버전을 바꾸지 마세요.
다른 프로젝트에서 별도의 Python 의존성을 사용한다면 사용자 패키지 변경의 영향을 검토합니다.

## 3. libfranka와 그리퍼 소스 다운로드 및 빌드

```bash
source /opt/ros/humble/setup.bash
mkdir -p src
vcs import src < config/dependencies.repos
git -C src/libfranka submodule update --init --recursive
```

[`config/dependencies.repos`](../config/dependencies.repos)는 libfranka 0.20.4와 franka_ros2 Humble의
검증에 쓰인 커밋을 지정합니다. libfranka의 common 서브모듈도 체크아웃해야 합니다.
이미 수정된 `src/` 또는 이전 빌드가 있는 개발 PC에 위 import를 덮어 실행하지 마세요.

rosdep이 구성되지 않았다면 최초 1회 `sudo rosdep init`을 수행합니다. 그 후:

```bash
rosdep update
rosdep install --from-paths src/libfranka src/franka_ros2/franka_msgs \
  src/franka_ros2/franka_gripper --ignore-src --rosdistro humble -r -y
colcon build --packages-up-to franka_gripper \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
source install/setup.bash
bash scripts/build_direct.sh
```

이렇게 필요한 소스 패키지와 네이티브 제어기를 빌드합니다. 전체 franka_ros2/MoveIt 워크스페이스를 빌드할 필요는 없습니다.
다음 명령으로 바이너리 및 그리퍼 설치를 확인합니다.

```bash
build/direct_control/franka_direct --help
ros2 pkg prefix franka_gripper
python3 scripts/teleop.py --help
```

CMake에서 Franka를 찾지 못하면 `source install/setup.bash` 여부를 확인합니다.
Ruckig를 찾지 못하면 `ros-humble-ruckig` 설치와 Humble 환경을 확인합니다.
APT 패키지의 세부 빌드 번호는 업데이트에 따라 달라질 수 있습니다. 현재의 기준 버전은 README에 적었습니다.

## 4. NVIDIA Isaac Capture 설치

ROS 환경을 source하지 않은 새 터미널에서 저장소 루트로 이동합니다.
[uv 설치 문서](https://docs.astral.sh/uv/getting-started/installation/)를 따라 uv를 설치한 후:

```bash
uv venv --python 3.11.16 --seed .venv-capture
.venv-capture/bin/python -m pip install --pre \
  --extra-index-url https://pypi.nvidia.com \
  -r config/capture-requirements.lock 'isaaccapture[cloudxr]==1.8.70a1'
.venv-capture/bin/python -m pip check
.venv-capture/bin/python -c 'import sys, importlib.metadata as m; print(sys.version); print(m.version("isaaccapture"))'
```

이미 별도로 설치한 Python 3.11.16이 있다면 `python3.11 -m venv .venv-capture`로 가상환경을 만들고 동일한 pip 명령을 사용해도 됩니다.
정확한 Python 패치 버전을 구할 수 없다면 3.11 계열로 환경을 만들 수 있지만, 검증 버전과 달라졌음을 기록합니다.
Capture 1.8.70a1은 사전 릴리스이므로 NVIDIA 인덱스에서 현재 배포되는지 확인해야 합니다. 정확한 패키지가 사라졌다면
임의로 최신 SDK로 바꾸지 말고 [NVIDIA 배포 문서](https://nvidia.github.io/IsaacCapture/main/teleop/quick_start.html)와 API 호환성을 확인합니다.
위 lock은 초기 개발 환경의 실제 패키지 목록과 재확인한 목록이며 CloudXR extra를 함께 설치합니다.

`pip check`는 ROS Python을 섞지 않은 환경에서 정상이어야 합니다. 쉘 설정에 ROS source가 있다면
`env -u PYTHONPATH .venv-capture/bin/python -m pip check`로 외부 ROS Python 경로를 제외하고 비교합니다.
CloudXR 런처가 처음 출력하는 EULA와 인증서 연결 안내는 사용자가 직접 검토합니다.

## 5. PREEMPT_RT 환경과 권한

실물 `direct`는 PREEMPT_RT와 실시간 우선순위 제한 98 이상을 필요로 합니다.
[Franka 공식 RT 커널 가이드](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html)를 기준으로
PC/Ubuntu/GPU/NIC에 호환되는 RT 커널을 준비합니다. 현재 프로젝트에서 사용한 커널 이름은 `6.8.0-rt8-franka`입니다.

```bash
uname -r
cat /sys/kernel/realtime
ulimit -r
```

`/sys/kernel/realtime` 결과는 1, `ulimit -r` 결과는 98 이상이어야 합니다. 후자가 낮으면 권한 스크립트를 검토한 후:

```bash
sudo bash scripts/setup_realtime_permissions.sh
```

로그아웃 후 다시 로그인해 확인합니다. `sudo`로 실제 제어기를 실행할 필요는 없습니다.
프로젝트에 포함된 과거 커널 빌드/설치 스크립트는 Linux 6.8 + RT8을 재현하는 참고용입니다.
새 PC는 제조사가 권장하는 유지보수 중인 RT 커널을 우선 검토하고, 기존 커널과 드라이버 복구 경로를 확보하세요.
Ubuntu Pro 자체는 프로젝트 필수 의존성이 아닙니다. 커널 교체나 드라이버 설치는 자동으로 수행하지 않으며
NVIDIA 드라이버가 RT 커널에서 동작하는지 별도 확인해야 합니다.

<details>
<summary>기존 개발 환경에서 사용한 Linux 6.8 + RT8 빌드 방식 (선택)</summary>

이미 호환되는 PREEMPT_RT 커널로 부팅했다면 이 단계는 필요하지 않습니다.
아래는 기존 프로젝트의 커널을 재현하는 참고 절차입니다. 새 PC의 NVIDIA/NIC 드라이버, DKMS 및 Secure Boot 정책과
커널 지원 상태를 확인하고, 기존 부팅 가능한 커널을 유지한 경우에만 관리자와 검토합니다.

```bash
sudo apt-get install build-essential bc curl debhelper dpkg-dev devscripts \
  fakeroot libssl-dev libelf-dev bison flex cpio kmod rsync libncurses-dev \
  gnupg xz-utils dkms
bash scripts/build_rt_kernel.sh prepare
bash scripts/build_rt_kernel.sh build
```

생성된 커널 패키지를 확인한 뒤 설치 스크립트를 검토하고 실행합니다.

```bash
sudo bash scripts/install_rt_kernel.sh
```

이 스크립트는 시스템 커널을 설치하고 DKMS 모듈을 빌드하므로, 실패하면 원인을 확인하기 전 재부팅하지 마세요.
설치가 성공하면 작업을 저장하고 수동으로 재부팅한 뒤 GRUB의 Advanced options에서 `6.8.0-rt8-franka`를 선택합니다.
`uname -r`, `/sys/kernel/realtime`, `ulimit -r`, `nvidia-smi`와 NIC 연결을 확인합니다.
드라이버가 동작하지 않으면 기존 커널로 부팅합니다. 다른 지원 커널을 쓰는 경우 해당 배포판의 가이드를 따릅니다.

</details>

## 6. 네트워크 및 Franka Desk 준비

```text
Quest 3 ── Wi-Fi / CloudXR ── PC
                             │
                             └── 전용 Ethernet ── FR3 Control C2
```

- Control 박스 C2와 PC를 연결합니다. 기존 환경은 Quest용 네트워크와 FCI 전용 유선망을 분리했습니다.
- 로봇의 C2 IP와 PC 유선 인터페이스를 같은 통신망으로 설정합니다. 문서용 주소 예시는 로봇 `192.0.2.11/24`,
  PC `192.0.2.10/24`입니다. 실제 통신망에 맞는 중복 없는 주소로 대체하고 관리자에게 확인합니다.
- Quest용 네트워크와 로봇망에 겹치는 서브넷이 있으면 인터페이스 및 호스트 경로를 구분해야 합니다.
  PC 전용 라우팅 및 NIC 설치 도구는 공개 소스에서 제외했습니다.
- 아래 확인 명령에서 IP는 자신의 로봇 주소로 바꿉니다.

```bash
ip -br addr
ip route get 192.0.2.11
ping -c 3 192.0.2.11
```

로봇 IP로 가는 경로가 FCI용 유선 인터페이스인지 확인합니다. Franka Desk를 열어 FCI 기능과 시스템 버전을 확인하고,
제조사 절차에 따라 FCI를 활성화합니다. 로봇의 시스템 이미지/하드웨어 조합은 [호환표](https://franka.de/fr3-compatibility-matrix)를 따릅니다.

Quest와 PC 사이의 CloudXR 연결은 [NVIDIA Quick Start의 방화벽 항목](https://nvidia.github.io/IsaacCapture/main/teleop/quick_start.html)을 따릅니다.
Quest WebXR 연결에는 해당 버전의 CloudXR 네트워크 포트가 허용되어야 합니다. 사설 네트워크 범위에 한정해 설정하고
내부 제어용 UDP 5557/5559/5560 포트는 외부에 노출할 필요가 없습니다.

| Quest WebXR 기본 포트 | 용도 |
|---|---|
| UDP 47998 | CloudXR runtime |
| TCP 49100, 48322 | 연결 및 웹 클라이언트/proxy |

포트 번호는 사용하는 CloudXR 버전 및 런처 구성에 따라 확인합니다. 해당 LAN의 필요한 연결만 허용하세요.

## 7. 읽기 전용 점검 및 가상 실행

실물 제어 프로세스가 모두 종료됐고 로봇이 FCI 준비 상태인지 확인한 다음:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p log/real_runtime
build/direct_control/franka_direct --check --robot-ip 192.0.2.11 \
  --export-model log/real_runtime/fr3-direct-model.urdf
```

이 명령은 로봇의 모델/상태를 읽으며 팔 제어를 시작하지 않습니다. `PASS: read-only robot model/state check`가 출력되어야 합니다.
가상 플랜트는 저장한 모델을 사용합니다. 실물은 실행할 때 모델을 다시 읽습니다. 모델은 장비에서 읽으므로 저장소에 포함하지 않습니다.

```bash
python3 -m unittest discover -s tests -v
build/direct_control/franka_direct --self-test --model log/real_runtime/fr3-direct-model.urdf
python3 scripts/smoke.py
```

`smoke.py`는 가상 실행만 사용하며 기존 실물 프로세스 및 제어 포트 사용 여부를 검사합니다.
실물 제어와 동시에 실행하지 않습니다. 가상 플랜트는 충돌/관성 시뮬레이션이 아닙니다.

## 8. Quest 연결과 실제 실행

초기 동작 검증은 사람·테이블 등 주변 물체와 안전한 거리를 확보한 상태로 진행합니다.
ROS/실물 제어가 실행 중이었다면 종료합니다. 각 터미널은 프로젝트 루트에서 시작합니다.

**터미널 1 — Capture (착용 모드)**

```bash
bash scripts/vr.sh capture-real
```

책상에 HMD를 올려두고 카메라를 사용자 쪽으로 고정하는 경우:

```bash
bash scripts/vr.sh capture-real --desktop-facing-user
```

둘 중 하나만 실행합니다. 첫 실행 시 CloudXR 런처가 안내하는 PC의 주소(보통 `https://<PC_IP>:48322/client/`)를
Quest 브라우저에서 열고 Connect합니다. 로봇 IP를 입력하는 것이 아닙니다. 추적 카메라가 컨트롤러를 볼 수 있어야 합니다.
Capture 로그에서 `valid=True`를 확인하고, 책상 모드는 그립/트리거를 놓은 상태로 `desktop_frame_ready`까지 기다립니다.

**터미널 2 — 가상 제어로 방향 확인(선택)**

```bash
bash scripts/vr.sh direct-fake --translation-scale 1.2
```

가상 플랜트에서 정상 입력 및 정지 로그를 확인하고 Ctrl+C로 완전히 종료합니다. 이 실행은 RViz나 물리 시뮬레이터를 시작하지 않습니다.

**터미널 2 — 실제 로봇 팔 및 그리퍼**

```bash
bash scripts/vr.sh direct --enable-robot --robot-ip 192.0.2.11 --translation-scale 1.2 --stage 1
```

FCI가 활성화되고 팔/Hand 제어가 준비된 상태에서 시작합니다. 실물 제어 처음에는 그립과 트리거를 놓고,
그립을 잡아 작은 동작으로 방향과 해제 시 감속 정지를 확인합니다. `--no-gripper`를 추가하면 팔만 제어합니다.
`--translation-scale`은 손 이동 거리 배율, `--stage`는 관절 궤적의 제한 단계입니다. 기본값은 1.2와 1입니다.

| 입력 / 동작 | 기능 |
|---|---|
| 오른손 그립 누르기 | 실제 로봇 자세를 기준으로 새 상대 매핑 시작 |
| 그립 놓기 | 팔 감속 정지 |
| 트리거 누르기/놓기 | Hand 닫기/열기 (별도 action 지연 가능) |
| 추적 복구 후 재그립 | 유효한 그립 해제 입력 후 새 그립으로 재개 |
| Ctrl+C (팔 터미널) | 팔과 선택적 그리퍼 제어 프로세스 종료 |

팔 제어 상한은 안전 장치나 충돌 회피를 대신하지 않습니다. 프로젝트는 모델 IK로 도달 여부를 판단하지만 주변 물체와의 충돌을 검사하지 않습니다.
종료 순서는 팔 터미널, Capture 터미널 순서입니다. CloudXR 서비스는 별도로 남을 수 있으며 설치된 SDK의 안내에 따라 종료할 수 있습니다.

```bash
.venv-capture/bin/python -m isaaccapture.cloudxr.service stop
```

## 9. 재현 확인에 필요한 버전 정보

| 항목 | 개발 PC 기준 |
|---|---|
| libfranka / common | 0.20.4 / `d96c221a32c343384cbe2f77c61116ed58b84231` |
| franka_ros2 / franka_gripper | Humble 2.7.1, 고정 커밋 `3b50164eabbe2d461baca007bbbbe03c024387bd` |
| Ruckig / Pinocchio | 0.9.2 / 4.1.0 |
| rclpy / control_msgs | 3.3.22 / 4.9.0 |
| Eigen / TinyXML2 / Poco / console_bridge | 3.4.0 / 9.0.0 / 1.11.0 / 1.0.1 |
| Python (팔, Capture) | 3.10.12, 3.11.16 |
| NumPy/SciPy (팔) | 1.26.4 / 1.15.3 |
| Isaac Capture / Isaac Teleop / Capture NumPy | 1.8.70a1 / 1!1.8.70a1 / 2.4.6 |
| Capture CUDA Python 패키지 | cupy-cuda12x 14.2.0, cuda-pathfinder 1.9.1 |
| 빌드 | GCC 11.4.0, CMake 3.22.1 |

전체 의존성은 [Capture lock](../config/capture-requirements.lock), [소스 버전 기록](../config/versions.txt),
[고정 Git 커밋](../config/dependencies.repos)을 사용합니다. 빌드·연결 문제가 있으면 `uname -r`, `ulimit -r`,
`nvidia-smi`, 두 Python 버전 및 Capture/팔 로그를 함께 확인하세요. 자세한 로그별 대처는 [troubleshooting.md](troubleshooting.md)에 있습니다.

## 이전 MoveIt 경로 복원

일반 직접 제어에는 불필요합니다. 기존 기능을 연구할 때만 추가합니다.

```bash
vcs import src < config/legacy-dependencies.repos
git -C src/franka_ros2 apply --check ../../patches/franka_ros2-humble-local.patch
git -C src/franka_ros2 apply ../../patches/franka_ros2-humble-local.patch
```

패치는 깨끗한 고정 커밋에 한 번 적용합니다. 현재 개발 PC에는 이미 같은 수정이 있으므로 적용하지 않습니다.
MoveIt Servo는 `config/versions.txt`에 적힌 moveit2 커밋의 `moveit_ros/moveit_servo` 하위 디렉터리를
`src/moveit_servo`로 가져온 소스입니다. 해당 소스와 라이선스를 복원한 뒤 rosdep 및 필요한 ROS 패키지 빌드를
별도로 수행해야 합니다. 이번 배포 준비에서는 이전 경로의 깨끗한 환경 재빌드를 검증하지 않았습니다.

## 관리·계측 도구

| 도구 | 영향 |
|---|---|
| `build_direct.sh`, Python 단위 테스트 | 로컬 빌드/테스트 |
| `read_robot_state.sh`, `franka_direct --check` | 실제 로봇 상태/모델 읽기 |
| `smoke.py`, `smoke_vr.py` | 가상 실행; 제어 포트 공유 주의 |
| `test_gripper_actions.py`, `compare_gripper_ros.py`, `gripper_direct.sh` | 실제 그리퍼 동작 가능 |
| `build_rt_kernel.sh`, `install_rt_kernel.sh` | 커널 빌드/시스템 설치 |
| `setup_realtime_permissions.sh` | 실시간 권한 설정 |
| `stop_real.sh` | 이전 경로의 기록된 PID 세션 종료; 직접 제어 종료는 Ctrl+C |

관리 도구의 NIC 이름·IP·커널 경로는 예시/기존 환경 값입니다. 새 PC에 그대로 적용하지 마세요.
