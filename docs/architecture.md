# Architecture and control settings

[English](#data-flow) · [한국어](#한국어)

## Data flow

![Direct VR teleoperation architecture](assets/framework.svg)

`capture.py` reads the right controller grip pose and buttons and sends them over UDP 5557. The input uses the OpenXR STAGE space. Its `DesktopFrame` adapter defines user forward opposite the headset's horizontal forward direction in desktop mode. This does not identify the user's physical position; the operator must face the fixed headset.

`mapping.py` records the controller and measured robot poses at grip engagement. The target position is computed as `measured anchor + scale × axis signs × basis transform × relative controller displacement`. Relative rotation-vector signs are applied before the robot basis transformation. Translation and rotation inversion are independent settings.

`DirectLogic` checks the measured pose and previously issued target and limits the new target lead. `tracking_limited` means bounded tracking, not a stop. While the grip remains held, the arm may continue toward the remaining hand target even after the hand stops moving. Grip release requests deceleration.

The C++ worker receives goals at a nominal 100 Hz and computes FK/Jacobians and damped least-squares IK from the model exported by the robot. IK starts from measured joints, allows up to 40 iterations within a 6 ms budget, and rejects solutions more than 0.5 rad from the seed in any joint. Even a physically reachable target may be rejected if the local solver cannot find a solution. The nominal 1 kHz callback uses a single Ruckig instance to generate joint-position commands without FK/IK, network I/O, or logging in that callback.

## Direct controller settings

| Setting | Value |
|---|---|
| Translation scale | 1.2 |
| Robot-base XYZ translation signs | `[1, 1, 1]` (no additional inversion) |
| User-frame XYZ rotation-vector signs | `[1, 1, 1]` (no additional inversion) |
| Rotation magnitude | 1:1, bounded target lead |
| Reachability | Model IK and 0.10 rad joint-limit margin |
| Issued target lead | 0.06 m / 0.30 rad |
| Issued target vs. measured pose fault limit | 0.10 m / 0.55 rad |
| Input timeout | 0.2 s |
| Python feedback freshness | 0.15 s |
| RT goal freshness | 0.05 s |
| Consecutive input jump fault | Over 0.15 m or 1 rad |

`workspace_min/max` and Cartesian velocity/gain fields remain for the shared legacy schema. With `workspace_mode=robot_model`, the Cartesian box is not used; with `direct_pose_target=true`, the old Cartesian ramp and P controller are not used.

| Stage | Joint speed (rad/s) | Acceleration (rad/s²) | Jerk (rad/s³) |
|---|---:|---:|---:|
| 1 | 0.3 | 0.5 | 10 |
| 2 | 0.6 | 1.0 | 20 |
| 3 | 0.9 | 1.5 | 30 |

These bounds do not guarantee tracking performance or collision avoidance.

## Tracking recovery

A controller-only dropout preserves desktop calibration if the headset remains fixed and tracked. After recovery, a valid released grip must be observed before a fresh press resumes control. Holding the grip throughout recovery does not resume motion automatically. Headset movement beyond 2 cm or 5°, or loss of head tracking, requires releasing the buttons and recalibrating for 0.5 s.

## Legacy path

`franka_quest/legacy/servo.py`, `franka_quest/legacy/tracking.py`, `launch/quest_servo.launch.py`, and `vr_real*.json` preserve the optional MoveIt Servo → JTC → franka_hardware path. Local Ruckig/RT changes to the upstream hardware plugin are preserved as a separate patch. Direct arm control does not use that plugin; ROS is used for the hand action.

---

## 한국어

## 데이터 흐름

![Direct VR teleoperation architecture](assets/framework.svg)

`capture.py`는 오른손 grip pose와 버튼 값을 읽어 UDP 5557로 전달합니다.
STAGE 공간의 데이터를 쓰며, 같은 파일의 `DesktopFrame`은 책상 모드에서 HMD의 수평 정면 반대 방향을
사용자 정면으로 보정합니다. 사용자 위치를 인식하는 기능이 아니므로 사용자는 HMD와 마주 보게 서야 합니다.

`mapping.py`는 그립을 잡을 때 컨트롤러 자세와 실제 로봇 자세를 저장합니다.
위치는 `실제 기준 위치 + 배율 × 축 부호 × 좌표축 변환 × 컨트롤러 상대 이동`으로 계산합니다.
회전은 기준 컨트롤러에 대한 상대 회전 벡터에 축별 부호를 적용하고 로봇 기준으로 변환합니다.
좌우 이동 반전과 회전 부호는 서로 독립적입니다.

`mapping.py`의 `DirectLogic`은 실제 자세 피드백과 이전 전달 목표를 검사하고 새 목표의 선행 거리를 제한합니다.
`tracking_limited`는 정지가 아닙니다. 원래 손 목표를 계속 참조하므로 그립을 유지한 채 손을 멈추면
로봇은 남은 목표를 향해 이동할 수 있습니다. 그립을 놓으면 감속을 요청합니다.

C++ worker는 100Hz로 목표를 받아 로봇이 제공한 URDF 기반 FK/Jacobian과 감쇠 최소제곱 IK를 수행합니다.
IK는 현재 관절값에서 시작하며 최대 40회 / 6ms 예산, 해의 관절 변화 최대 0.5rad 조건을 둡니다.
물리적으로 도달 가능하더라도 이 탐색에서 해를 찾지 못하면 정지할 수 있습니다.
1kHz callback은 단일 Ruckig로 관절 위치 명령을 생성하며 FK/IK, 네트워크 I/O, 로그를 수행하지 않습니다.

## 현재 직접 제어 설정

| 항목 | 값 |
|---|---|
| 이동 배율 | 1.2 |
| 로봇 베이스 XYZ 이동 부호 | `[1, 1, 1]` (추가 반전 없음) |
| 사용자 XYZ 회전 벡터 부호 | `[1, 1, 1]` (추가 반전 없음) |
| 회전 크기 | 1:1, 목표 선행 제한 적용 |
| 작업 범위 | 로봇 모델 IK + 관절 한계에서 0.10rad 여유 |
| 전달 목표 선행 상한 | 0.06m / 0.30rad |
| 전달 목표·실제 자세 오차 정지 | 0.10m / 0.55rad |
| 입력 타임아웃 | 0.2초 |
| Python 피드백 유효 시간 | 0.15초 |
| RT 목표 유효 시간 | 0.05초 |
| 연속 입력 점프 정지 | 0.15m 또는 1rad 초과 |

`workspace_min/max`와 Cartesian 속도·gain 필드는 이전 공통 스키마에서 남아 있습니다.
`workspace_mode=robot_model`에서는 직육면체 목표 범위를 적용하지 않으며,
`direct_pose_target=true`에서는 기존 Cartesian 램프/P 제어를 적용하지 않습니다.

| stage | 관절 속도 rad/s | 가속도 rad/s² | 저크 rad/s³ |
|---|---:|---:|---:|
| 1 | 0.3 | 0.5 | 10 |
| 2 | 0.6 | 1.0 | 20 |
| 3 | 0.9 | 1.5 | 30 |

이 값은 상한입니다. 실제 추종 성능이나 충돌 회피를 보장하지 않습니다.

## 추적 복구

컨트롤러만 무효화되고 HMD 추적과 고정 자세가 유지되면 책상 보정을 보존합니다.
복구된 유효 입력에서 그립을 놓은 상태가 관측된 후 새 그립 누름으로 재개합니다.
복구 순간부터 그립을 계속 잡고 있으면 자동 재개하지 않습니다.
HMD가 2cm/5° 이상 움직이거나 HMD 추적을 잃으면 버튼을 놓고 0.5초 재보정이 필요합니다.

## 이전 경로

`franka_quest/legacy/servo.py`, `franka_quest/legacy/tracking.py`, `launch/quest_servo.launch.py`, `vr_real*.json`은
MoveIt Servo → JTC → franka_hardware 경로를 보존합니다.
외부 `franka_hardware`의 Ruckig 및 RT 관련 로컬 변경은 패치로 별도 보존합니다.
직접 팔 제어는 이 하드웨어 플러그인을 사용하지 않으며 그리퍼만 ROS를 사용합니다.

