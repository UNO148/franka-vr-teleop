# Source organization and refactoring

[English](#final-control-path) · [한국어](#한국어)

## Final control path

`direct` uses neither MoveIt Servo, MoveIt IK, nor JointTrajectoryController. C++ computes IK from the FR3 model Jacobian, then Ruckig and libfranka issue joint positions. ROS 2 is used by the optional Franka Hand action.

## File consolidation

| Previous files | Current files | Role |
|---|---|---|
| `capture.py`, `desktop_frame.py` | `capture.py` | VR input, desktop heading and tracking recovery |
| `core.py`, `direct_logic.py` | `mapping.py`, `packets.py` | Relative mapping, direct tracking and protocol validation |
| `direct_bridge.py` | `bridge.py` | VR-to-native controller bridge |
| `gripper_logic.py`, `hardware_gripper.py` | `gripper.py` | Trigger state and hand action |
| `direct_vr.py` | `teleop.py` | Process supervision and shutdown |
| `control.hpp`, `main.cpp` | `motion.hpp`, `arm.cpp` | Model IK, Ruckig, real-time joint control |
| `servo_bridge.py`, `servo_logic.py` | `legacy/servo.py`, `legacy/tracking.py` | Optional older MoveIt path |
| `smoke_direct.py`, `smoke_direct_bridge.py` | `smoke.py` | Two offline integration tests |

Shared measured-pose anchoring, timing checks, and tracking error calculations were consolidated. Packet processing and hand state logic each have a dedicated module. The C++ controller retains its calculations and acceleration/deceleration/stop bounds. Process supervision and communication are separated. Seven Python test files became five, retaining all 56 tests; top-level package files decreased from twelve to eight. The optional MoveIt path is under `legacy/`. The 1.2 translation scale, no added inversions, desktop mode, and `scripts/vr.sh` interface remain unchanged.

## Validation

- 56 Python unit tests passed.
- C++ rebuild and model FK/IK, unreachable-goal rejection, reversal/braking and derivative bounds for all three stages passed.
- Native UDP offline plant: tracking, grip-release and transport-loss braking passed.
- End-to-end Capture-format UDP → bridge → IK → Ruckig → offline plant passed.
- Direct bridge imports neither ROS nor legacy MoveIt modules; CLI help paths passed.

No real arm or hand motion was executed during refactoring. These changes improve maintainability and remove duplicated calculations; they are not evidence of faster hardware tracking. Fresh workstation installation remains to be verified. A local backup is excluded from the source archive.

---

## 한국어

## 최종 제어 방식

최종 `direct` 모드는 MoveIt Servo, MoveIt IK 및 JointTrajectoryController를 사용하지 않습니다.
FR3에서 읽은 모델의 Jacobian으로 C++에서 IK를 계산하고 Ruckig와 libfranka로 관절 위치를 제어합니다.
ROS 2는 현재 기본 실행에서 Franka Hand action에만 사용됩니다.

## 코드 변경

| 이전 파일 | 정리 후 | 역할 |
|---|---|---|
| `capture.py`, `desktop_frame.py` | `capture.py` | VR 입력과 HMD 방향 보정·추적 복구 |
| `core.py`, `direct_logic.py` | `mapping.py`, `packets.py` | 상대 자세 매핑과 직접 추종, 입력/프로토콜 검증 |
| `direct_bridge.py` | `bridge.py` | VR 입력과 C++ 제어기 연결 |
| `gripper_logic.py`, `hardware_gripper.py` | `gripper.py` | 트리거 상태와 실제 Hand action |
| `direct_vr.py` | `teleop.py` | 실행 및 종료 감독 |
| `control.hpp`, `main.cpp` | `motion.hpp`, `arm.cpp` | FR3 모델 IK, Ruckig, 실시간 관절 제어 |
| `servo_bridge.py`, `servo_logic.py` | `legacy/servo.py`, `legacy/tracking.py` | 이전 MoveIt 선택 경로 |
| `smoke_direct.py`, `smoke_direct_bridge.py` | `smoke.py` | 로봇 없이 실행하는 두 통합 시험 |

- 실제 자세 기준 재그립, 입력 시간 검사와 추종 오차 계산을 두 백엔드의 공통 코드로 통합했습니다.
- VR 패킷 수신·검증과 그리퍼 관련 상태 코드를 한 파일에서 관리합니다.
- C++ 실시간 제어는 포맷 및 파일명을 정리하고 기존 계산과 가감속/정지 한계를 유지했습니다.
- 브리지와 실행 감독은 전송·프로세스 구성·정리 책임을 명확하게 나눴습니다.
- Python 테스트 파일 7개를 역할별 5개로 합쳤으며 56개 테스트를 유지합니다.
- 핵심 패키지 최상위 Python 파일은 12개에서 8개로 줄었습니다. 이전 MoveIt 파일은 별도의 legacy 하위 패키지에 있습니다.
- 사용자 설정(이동 1.2배, 추가 이동·회전 반전 없음, 책상 모드)과 `scripts/vr.sh` 실행 인터페이스는 유지했습니다.

## 검증 결과

- Python 단위 테스트 56개 통과.
- C++ 재빌드 및 FR3 모델 FK/IK, 도달 불가 목표 거부, 3단계 방향 전환·감속·미분 상한 자체 검사 통과.
- 네이티브 UDP 가상 플랜트: 관절 추종 및 그립 해제/명령 단절 감속 시험 통과.
- Capture 형식 UDP → 실제 Python bridge → C++ IK → Ruckig → 가상 플랜트 통합 시험 통과.
- 직접 bridge import 시 ROS와 legacy MoveIt 모듈을 import하지 않음을 확인했습니다.
- 기존 `vr.sh direct --help`와 새 스크립트 도움말 확인.

실제 로봇 또는 그리퍼는 실행하지 않았습니다. 이번 변경의 목적은 유지보수성 및 중복 계산 정리이며,
실제 로봇의 추종 속도나 지연이 개선되었다는 성능 측정 결과는 아닙니다. 새 PC 전체 설치는 별도 검증이 필요합니다.

기존 소스는 공개 대상에서 제외되는 `.local-notes/before-refactor/`에 보존했습니다.

