# Franka FR3 VR Teleoperation with Quest 3

[English](#overview) · [한국어](#한국어)

## Overview

Control a Franka Research 3 with a Meta Quest 3 controller using NVIDIA Isaac Capture. The arm computes IK directly in C++ and uses Ruckig and libfranka. ROS 2 handles the optional Franka Hand. **MoveIt is not required for direct control.**

- Worn-headset and desktop-headset modes.
- Hold grip to track; release to decelerate and stop.
- Trigger to close/open the hand. Default translation scale: **1.2×**.

![VR teleoperation framework](docs/assets/framework.svg)

## Reference versions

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

## Installation

Follow the [installation guide](docs/setup.md) for dependency installation, builds, real-time permissions, network setup and offline checks. Source commits and packages are pinned in [dependencies.repos](config/dependencies.repos) and [capture-requirements.lock](config/capture-requirements.lock).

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

## Source layout

| File | Role |
|---|---|
| `franka_quest/capture.py` | VR input and desktop calibration |
| `franka_quest/mapping.py`, `packets.py` | Relative pose mapping and packet validation |
| `franka_quest/bridge.py`, `gripper.py` | Arm communication and hand control |
| `tools/direct_control/motion.hpp`, `arm.cpp` | IK, trajectory generation and 1 kHz control |
| `scripts/teleop.py`, `vr.sh` | Launch and shutdown |
| `config/vr_direct.json` | Direct-control settings |

## Validation and limitations

```bash
python3 -m unittest discover -s tests -v
```

56 Python tests and native/offline integration tests passed; a complete fresh-PC installation and post-refactor hardware validation remain separate. The target references the flange, not fingertips. Grip release requests deceleration. While held, the arm may still follow a remaining hand target. The controller does not plan around obstacles, and SDK validity does not guarantee optical tracking.

[Control settings](docs/architecture.md) · [Troubleshooting](docs/troubleshooting.md) · [Third-party licenses](THIRD_PARTY_NOTICES.md)

---

## 한국어

### 프로젝트 소개

Meta Quest 3 컨트롤러와 NVIDIA Isaac Capture로 Franka Research 3를 제어합니다. 팔은 C++에서 직접 IK를 계산하고 Ruckig와 libfranka로 제어합니다. ROS 2는 선택적 그리퍼 제어에 사용합니다. **직접 제어에는 MoveIt이 필요하지 않습니다.**

- HMD 착용 또는 책상 고정 모드
- 그립을 잡으면 추종, 놓으면 감속 정지
- 트리거로 그리퍼 개폐, 기본 이동 배율 **1.2배**

### 사용 버전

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

### 설치

[설치 가이드](docs/setup.md#한국어)에 의존성 설치, 빌드, RT 권한, 네트워크 구성 및 가상 검증 방법을 안내합니다. [고정 소스 커밋](config/dependencies.repos)과 [Capture 패키지 목록](config/capture-requirements.lock)을 사용합니다.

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

### 검증 및 제한

Python 테스트 56개와 C++·가상 통합 검증을 통과했습니다. 새 PC 전체 설치와 정리 후 실물 검증은 별도입니다. 제어 기준은 플랜지이며 그립 해제는 감속 정지입니다. 그립을 유지하면 남은 목표를 따라갈 수 있습니다. 주변 물체 충돌 회피 기능은 없으며 SDK valid 값만으로 광학 추적을 보장하지 않습니다.

[제어 설정](docs/architecture.md#한국어) · [오류 대응](docs/troubleshooting.md#한국어) · [외부 라이선스](THIRD_PARTY_NOTICES.md#한국어)
