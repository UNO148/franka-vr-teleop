# Franka FR3 VR Teleoperation with Quest 3

[English](#features) · [한국어](#한국어)

A VR teleoperation project for Franka Research 3 using the Meta Quest 3 controller and NVIDIA Isaac Capture. The arm runs a direct control pipeline: relative pose mapping, model-based inverse kinematics (IK), Ruckig trajectory generation, and libfranka. The Franka Hand uses a separate ROS 2 action interface.

## Features

- Hold the right grip to control the arm; release it to decelerate and stop.
- Press the trigger to close the hand; release it to open.
- Supports both worn-headset and fixed desktop-headset modes.
- Re-anchors to measured robot pose when gripping; requires a fresh grip after tracking loss.
- Includes Python unit tests, C++ FK/IK checks, and robot-free integration tests.

Default translation scale: **1.2×**, with no additional translation or orientation inversion. The XR-to-robot coordinate transformation and desktop heading correction remain active. Review [config/vr_direct.json](config/vr_direct.json) for your physical setup. Restart the controller to apply configuration changes.

## Architecture

![VR teleoperation framework: Quest 3, Isaac Capture, pose mapping, C++ IK, Ruckig, libfranka, and FR3](docs/assets/framework.svg)

```text
Quest 3 → CloudXR / Isaac Capture (Python 3.11)
  → localhost UDP 5557
  → Python pose mapping / validation / bounded target lead
  → localhost UDP 5559
  → C++ FR3 IK worker (100 Hz) → Ruckig / libfranka (1 kHz) → FR3
  ← localhost UDP 5560 (measured pose and state)

Trigger → ROS 2 gripper action → Franka Hand
```

**The direct arm path does not use MoveIt Servo or JointTrajectoryController.** The older `real` and `fake` modes are optional legacy paths and must not run alongside direct control. See [architecture and settings](docs/architecture.md) and [source organization](docs/refactor.md).

## Environment and installation

### Reference versions

The following versions combine the original hardware development record and the workstation inspection on 2026-12-08. Reproduce this environment where practical.

| Component | Version |
|---|---|
| Operating system | Ubuntu 22.04.5 LTS (Jammy, x86_64) |
| Robot | Franka Research 3 / Franka Hand; system image 5.9.1 (initial record) |
| VR | Meta Quest 3 / Touch Plus |
| ROS | ROS 2 Humble, rclpy 3.3.22 |
| Real-time kernel | Linux 6.8.0-rt8-franka (PREEMPT_RT) |
| libfranka | 0.20.4 |
| franka_ros2 / franka_gripper | 2.7.1 (pinned Humble source) |
| Ruckig | 0.9.2 |
| Pinocchio / Eigen | 4.1.0 / 3.4.0 |
| C++ / build | C++17, GCC 11.4.0, CMake 3.22.1 |
| TinyXML2 / Poco | 9.0.0 / 1.11.0 |
| Arm bridge Python | 3.10.12, NumPy 1.26.4, SciPy 1.15.3 |
| Capture Python | 3.11.16, NumPy 2.4.6 (separate environment) |
| Isaac Capture / Isaac Teleop | 1.8.70a1 / 1!1.8.70a1 |
| NVIDIA GPU / driver | NVIDIA RTX (development record), 580.178.04 (initial tests), 580.196.07 (inspected module) |

Verify GPU operation with `nvidia-smi` on your workstation. Later robot system images require separate compatibility checks. MoveIt Servo 2.5.10 belongs to the optional legacy path only.

### Install on a new workstation

1. Prepare Ubuntu 22.04, ROS 2 Humble, supported NVIDIA hardware/drivers, and an FCI-enabled FR3.
2. Download or clone this repository, then follow the [complete setup guide](docs/setup.md).
3. Build pinned libfranka and franka_ros2 sources; create an isolated Python 3.11 Capture environment.
4. Check PREEMPT_RT, real-time permissions, the dedicated C2 Ethernet connection, and Quest-to-PC networking.
5. Run unit tests, read-only robot/model checks and the offline smoke tests before operating the robot.

See [pinned dependencies](config/dependencies.repos), [Capture package lock](config/capture-requirements.lock), and [optional legacy patch](patches/franka_ros2-humble-local.patch). External checkouts, virtual environments and build artifacts are not bundled.

## Run

Run commands from the repository root. Stop other robot controllers, prepare the robot according to the manufacturer instructions, and activate FCI in Desk. The example 192.0.2.11 is a documentation-only address; replace it with your robot C2 IP. The real controller requires an explicit --robot-ip.

Terminal 1 — desktop mode (headset fixed in place, outside cameras facing the operator and controller):

```bash
bash scripts/vr.sh capture-real --desktop-facing-user
```

Open the CloudXR client URL printed by the launcher in the Quest browser, normally `https://<PC_IP>:48322/client/`, and connect. Release grip and trigger until `frame=desktop_frame_ready`. For worn-headset operation, omit `--desktop-facing-user`.

Terminal 2 — real arm and hand:

```bash
bash scripts/vr.sh direct --enable-robot --robot-ip 192.0.2.11 --translation-scale 1.2 --stage 1
```

Release and press the grip to establish the reference at the measured flange pose. Use small movements to verify direction and deceleration on release. Stop with Ctrl+C in the arm terminal. Add `--no-gripper` for arm-only operation. `--stage 1/2/3` selects joint trajectory bounds, independently of translation scale.

## Validation and limitations

```bash
# Run without ROS, Quest, or a physical robot.
python3 -m unittest discover -s tests -v
```

Native checks and the offline plant require a built executable and a robot-exported model. See [setup and validation](docs/setup.md) and [troubleshooting](docs/troubleshooting.md).

- The reference point is the flange (link8), not the fingertips.
- Model IK and joint margins are used; **this is not an obstacle or table collision planner**.
- Robot protections are retained. Releasing the grip requests a controlled deceleration, not an instantaneous stop.
- The issued target is bounded to 6 cm / 0.30 rad ahead of measured pose. The arm may continue toward the remaining hand target while the grip is held, even after the hand stops moving.
- The SDK controller validity flag does not fully establish active optical tracking. Desktop mode does not prevent headset sleep or XR session interruption.
- Franka Hand has a separate observed start delay; the direct arm path does not resolve it.

## Source layout

| Path | Responsibility |
|---|---|
| `franka_quest/capture.py` | VR input, desktop heading correction and tracking recovery |
| `franka_quest/packets.py` | Input validation and UDP/binary protocol |
| `franka_quest/mapping.py` | Relative pose mapping, target bounds and clutch |
| `franka_quest/bridge.py` | UDP bridge to native arm control |
| `franka_quest/gripper.py` | Trigger logic and ROS hand action |
| `franka_quest/realtime.py` | Real-time environment checks |
| `tools/direct_control/motion.hpp` | FR3 FK/IK and Ruckig trajectory |
| `tools/direct_control/arm.cpp` | libfranka 1 kHz callback and 100 Hz worker |
| `scripts/teleop.py` | Process supervision and shutdown |
| `franka_quest/legacy/`, `preview.py` | Optional older MoveIt path and preview |
| `config/` | Configurations and dependency versions |
| `scripts/`, `tests/` | Build, operation, diagnostics and tests |
| `launch/` | Legacy MoveIt launch |
| `tools/robot_probe/` | Read-only state tools and hand diagnostics |
| `patches/` | Optional upstream modifications |

Some diagnostic scripts move the physical hand or alter the operating system. Review the [tool classifications](docs/setup.md#management-and-diagnostic-tools) before running them.

## Distribution and licensing

See [distribution notes](docs/publishing.md) and [third-party notices](THIRD_PARTY_NOTICES.md). A project-wide license has not yet been selected.

---

## 한국어

Meta Quest 3의 컨트롤러를 NVIDIA Isaac Capture로 읽어 Franka Research 3를 제어하는 프로젝트입니다.
팔은 **상대 자세 매핑 → FR3 모델 IK → Ruckig → libfranka**로 제어하며, 그리퍼는 별도 ROS 2 action 경로를 사용합니다.

## 현재 기능

- 오른손 그립으로 팔 제어 시작, 그립 해제로 감속 정지
- 트리거로 그리퍼 닫기 / 놓으면 열기
- HMD 착용 모드 및 책상에 고정해 사용자를 바라보는 모드
- 실제 로봇 피드백 기준 재그립, 추적 손실 후 새 그립 입력으로 재개
- Python 단위 테스트와 로봇 없이 수행하는 C++ FK/IK·궤적 자체 검사

현재 기본 설정은 **이동 1.2배, 이동·손목 회전의 추가 반전 없음**입니다.
XR 공간을 로봇 베이스로 바꾸는 좌표 변환과 책상 모드의 방향 보정은 유지합니다. 사용자와 로봇의 배치에 맞춰
[`config/vr_direct.json`](config/vr_direct.json)을 확인하세요. 설정 변경은 재시작 후 적용됩니다.

## 구조

![VR teleoperation framework: Quest 3 to Isaac Capture, pose mapping, C++ IK, Ruckig, libfranka and FR3](docs/assets/framework.svg)

```text
Quest 3 → CloudXR / Isaac Capture (Python 3.11)
  → localhost UDP 5557
  → Python 상대 자세 매핑 / 입력 검증 / 목표 선행 거리 제한
  → localhost UDP 5559
  → C++ FR3 IK worker (100 Hz) → Ruckig / libfranka (1 kHz) → FR3
  ← localhost UDP 5560 (실제 자세 및 상태)

트리거 → ROS 2 그리퍼 action → Franka Hand
```

현재 경로는 MoveIt Servo/JTC를 통과하지 않습니다. `real` / `fake` 실행 모드는 이전 MoveIt 경로이며
직접 제어와 동시에 실행하지 않습니다. [아키텍처와 설정](docs/architecture.md) · [코드 정리 내역](docs/refactor.md)

## 환경 및 설치

### 개발 및 실행 환경

아래는 실물 개발 당시 기록과 2026-12-08 현재 PC에서 확인한 버전입니다.
새 PC에서도 우선 동일한 환경으로 재현하는 것을 권장합니다.

| 구성 | 사용 버전 |
|---|---|
| 운영체제 | Ubuntu 22.04.5 LTS (Jammy, x86_64) |
| 로봇 | Franka Research 3 + Franka Hand, 시스템 이미지 5.9.1 (초기 확인) |
| VR | Meta Quest 3 / Touch Plus |
| ROS | ROS 2 Humble, rclpy 3.3.22 |
| RT 커널 | Linux 6.8.0-rt8-franka (PREEMPT_RT) |
| libfranka | 0.20.4 |
| franka_ros2 / franka_gripper | 2.7.1 (고정 Humble 소스) |
| Ruckig | 0.9.2 |
| Pinocchio / Eigen | 4.1.0 / 3.4.0 |
| C++ / 빌드 | C++17, GCC 11.4.0, CMake 3.22.1 |
| TinyXML2 / Poco | 9.0.0 / 1.11.0 |
| 팔 bridge Python | 3.10.12, NumPy 1.26.4, SciPy 1.15.3 |
| Capture Python | 3.11.16, NumPy 2.4.6 (별도 가상환경) |
| Isaac Capture / Isaac Teleop | 1.8.70a1 / 1!1.8.70a1 |
| NVIDIA GPU / 드라이버 | NVIDIA RTX (개발 기록), 580.178.04 (초기 시험), 580.196.07 (현재 모듈) |

드라이버의 현재 동작 여부는 새 PC에서 `nvidia-smi`로 확인합니다. 로봇 시스템 버전 5.9.1 이후의 실제 호환성은 별도 검증해야 합니다.
MoveIt Servo 2.5.10은 이전 경로에만 해당하며 최종 `direct` 실행에 필요하지 않습니다.
[세부 버전 및 재현 설치 가이드](docs/setup.md) · [고정 커밋](config/dependencies.repos) · [Capture 의존성](config/capture-requirements.lock)

### 처음 설치하는 사용자

1. Ubuntu 22.04 PC, ROS 2 Humble, 지원 NVIDIA GPU/드라이버와 FCI가 활성화 가능한 FR3를 준비합니다.
2. 프로젝트를 clone하거나 소스 ZIP을 풀고 [설치 가이드](docs/setup.md#1-프로젝트-받기)의 명령을 순서대로 수행합니다.
3. 고정 버전의 libfranka/franka_ros2를 내려받아 빌드하고, 별도의 Python 3.11 Capture 환경을 만듭니다.
4. PREEMPT_RT와 권한, 로봇 C2 유선 네트워크, Quest-PC 연결을 확인합니다.
5. Python 테스트와 읽기 전용 모델 점검, 가상 플랜트 시험을 먼저 통과한 뒤 실제 제어를 실행합니다.

외부 소스·가상환경·빌드 결과물은 저장소에 포함하지 않습니다. [이전 ROS 경로 복원 패치](patches/franka_ros2-humble-local.patch)는 선택 사항입니다.

## 실행

저장소 루트에서 실행합니다. 기존 팔 제어를 종료하고 Desk에서 FCI를 활성화하세요.
IP는 각자의 로봇/PC 주소로 바꿉니다. 아래 `192.0.2.11`은 문서용 예시 주소입니다. 실제 로봇 C2 IP로 바꾸세요. 실제 제어는 `--robot-ip`를 명시해야 합니다.

터미널 1 — HMD를 책상에 고정하고 **바깥쪽 카메라가 사용자와 컨트롤러를 향하는 모드**:

```bash
bash scripts/vr.sh capture-real --desktop-facing-user
```

Quest에서 런처가 안내하는 PC의 CloudXR 클라이언트 주소로 접속해 Connect합니다.
현재 구성의 주소 형식은 `https://<PC_IP>:48322/client/`입니다. 로봇 Desk 주소와 다릅니다.
버튼을 놓은 상태에서 `frame=desktop_frame_ready`를 확인합니다.
HMD를 착용해 사용하려면 `--desktop-facing-user`를 생략합니다.

터미널 2 — 실제 팔 및 그리퍼:

```bash
bash scripts/vr.sh direct --enable-robot --robot-ip 192.0.2.11 --translation-scale 1.2 --stage 1
```

그립을 놓았다가 잡으면 그 순간의 실제 플랜지 자세에 컨트롤러를 상대 매핑합니다.
종료는 팔 제어 터미널에서 `Ctrl+C`입니다. `--no-gripper`는 팔만 실행합니다.
`--stage 1/2/3`은 관절 속도·가속도·저크 상한이며 이동 거리 배율과 다릅니다.

## 검증 및 제한

```bash
# ROS, Quest, 로봇 없이 실행 가능한 Python 테스트
python3 -m unittest discover -s tests -v
```

C++ 자체 검사와 가상 플랜트 실행에는 빌드 및 로봇에서 읽은 모델 파일이 필요합니다.
[설치·검증 절차](docs/setup.md)와 [오류별 대처](docs/troubleshooting.md)를 참고하세요.

- 제어 기준점은 손가락 끝이 아닌 **플랜지(link8)**입니다.
- 모델 IK와 관절 한계 여유를 사용하지만 **주변 장애물·테이블 충돌을 검사하는 계획기는 아닙니다.**
- 로봇 자체 보호는 유지합니다. 그립 해제는 감속 정지이며 즉시 정지는 아닙니다.
- 빠른 손 이동은 전달 목표를 실제 위치에서 6cm / 0.30rad 이내로 제한합니다.
  그립을 잡은 채 손을 멈춰도 남은 목표를 향해 움직일 수 있습니다.
- SDK의 컨트롤러 `is_valid`는 실제 광학 추적 상태를 완전히 보장하지 않습니다.
  책상 모드는 미착용 시 절전이나 XR 세션 중단을 해제하지 않습니다.
- Franka Hand에는 별도 시작 지연이 관측됐습니다. 팔 제어 경로 개선으로 해결되는 문제가 아닙니다.

## 파일 안내

| 경로 | 내용 |
|---|---|
| `franka_quest/capture.py` | VR 입력, 책상 HMD 보정 및 추적 복구 |
| `franka_quest/packets.py` | 입력 검증, UDP 수신 및 바이너리 프로토콜 |
| `franka_quest/mapping.py` | 상대 자세 매핑, 추종 제한 및 재그립 |
| `franka_quest/bridge.py` | 실시간 팔 제어기와의 UDP 연결 |
| `franka_quest/gripper.py` | 트리거 및 ROS 그리퍼 action |
| `franka_quest/realtime.py` | RT 환경 점검 |
| `tools/direct_control/motion.hpp` | FR3 FK/IK 및 Ruckig 궤적 |
| `tools/direct_control/arm.cpp` | libfranka 1kHz 제어와 100Hz 목표 worker |
| `scripts/teleop.py` | 실행 및 프로세스 종료 관리 |
| `franka_quest/legacy/`, `preview.py` | 이전 MoveIt 경로 및 별도 목표 미리보기 |
| `config/` | 현재·이전 경로 설정 및 의존성 버전 |
| `scripts/` | 실행, 빌드, 진단 및 관리 도구 |
| `tests/` | Python 단위 테스트 |
| `launch/` | 이전 MoveIt 경로 launch |
| `tools/robot_probe/` | 로봇 읽기 및 그리퍼 계측 도구 |
| `patches/` | 외부 저장소 로컬 변경사항 |

일부 `scripts/` 도구는 실제 그리퍼를 움직이거나 관리자 권한으로 네트워크·커널을 변경합니다.
일반 실행에는 위의 두 명령만 사용하며, 기타 도구는 [도구 분류](docs/setup.md#관리계측-도구)를 먼저 확인하세요.

## 배포 및 라이선스

[업로드 준비 문서](docs/publishing.md)를 참고하세요. 공개 라이선스는 아직 선택하지 않았으며
외부 의존성 및 패치의 라이선스 안내는 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)에 있습니다.
