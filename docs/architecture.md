# Architecture and control settings

[English](#control-flow) · [한국어](#한국어)

## Control flow

![Direct VR teleoperation architecture](assets/framework.svg)

- Capture reads STAGE-space poses; desktop mode defines user forward opposite the fixed headset's heading.
- Mapping stores measured robot and controller poses on grip engagement and computes relative SE(3) targets. Translation signs and rotation signs are independent.
- C++ computes damped least-squares IK at 100 Hz from measured joints (40 iterations, 6 ms budget, maximum 0.5 rad joint difference). Ruckig generates joint positions at 1 kHz.

## Settings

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

The direct path uses model reachability instead of the legacy Cartesian box and ramp. Limits do not guarantee collision avoidance.

| Stage | Joint speed (rad/s) | Acceleration (rad/s²) | Jerk (rad/s³) |
|---|---:|---:|---:|
| 1 | 0.3 | 0.5 | 10 |
| 2 | 0.6 | 1.0 | 20 |
| 3 | 0.9 | 1.5 | 30 |

Controller-only dropout retains calibration if head tracking is stable. A valid released grip followed by a new press is required to resume. Headset movement beyond 2 cm/5° or head tracking loss requires 0.5 s recalibration with buttons released.

---

## 한국어

### 제어 흐름

- Capture는 STAGE 좌표를 사용하며 책상 모드는 고정 HMD의 반대 수평 방향을 사용자 정면으로 설정합니다.
- 그립을 잡는 순간 실제 로봇과 컨트롤러 자세를 저장하고 상대 SE(3) 목표를 계산합니다. 이동·회전 부호는 독립 설정입니다.
- C++가 실제 관절값에서 100Hz 감쇠 최소제곱 IK를 계산합니다(40회, 6ms, 관절 변화 최대 0.5rad). Ruckig가 1kHz 관절 위치를 생성합니다.

### 제어 설정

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

직접 제어는 이전 Cartesian 박스와 램프 대신 모델 기반 도달 가능성을 사용합니다. 충돌 회피는 보장하지 않습니다.

| stage | 관절 속도 rad/s | 가속도 rad/s² | 저크 rad/s³ |
|---|---:|---:|---:|
| 1 | 0.3 | 0.5 | 10 |
| 2 | 0.6 | 1.0 | 20 |
| 3 | 0.9 | 1.5 | 30 |

컨트롤러만 끊기면 HMD 추적·자세가 유지되는 동안 보정을 보존합니다. 복구 후 유효한 그립 해제 입력과 새 그립이 필요합니다. HMD 2cm/5° 초과 이동 또는 추적 손실 시 버튼을 놓고 0.5초 재보정합니다.
