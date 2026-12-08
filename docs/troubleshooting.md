# Troubleshooting and operation notes

[English](#log-messages) · [한국어](#한국어)

## Log messages

| Log | Meaning / response |
|---|---|
| `desktop_frame_ready` | Calibration complete; release and press the grip to control |
| `waiting_for_desktop_calibration` | Keep the headset fixed and buttons released for 0.5 s |
| `desktop_release_buttons_to_calibrate` | Release both grip and trigger to calibrate |
| `desktop_controller_invalid` | No controller sample or invalid pose; check camera coverage, occlusion, and connection |
| `desktop_head_tracking_lost` | No valid head tracking; check XR session and tracking, then recalibrate |
| `desktop_head_moved_release_to_calibrate` | Headset moved beyond the calibrated position/orientation threshold (2 cm / 5°) |
| `tracking_limited` | Hand target is ahead; tracking continues with a bounded goal |
| `tracking_error` | Issued goal vs. measured pose exceeds the limit; release grip and investigate |
| `input_pose_jump` | Large change between consecutive controller samples |
| `feedback_missing`, `stale_input` | Feedback or input timeout |
| `ik_failed_or_budget_exceeded` | IK failed or exceeded budget; target, posture or joint constraints may be responsible |
| `stale_command_or_state`, `rt_goal_stale` | Native command/state or RT goal is stale |
| `Missed FCI cycle` | RT callback exceeded its cycle; investigate network/scheduling before restart |
| `Address already in use` | A controller or offline plant is already using the port; stop duplicates |

With `valid=False`, printed zero grip/trigger values are placeholders, not proof that the operator released the buttons. Recovery requires a valid released input. Record Capture and arm logs together to distinguish tracking problems from arm-controller faults.

## Hand response latency

The initial small-range `move` comparison observed mean onset of reported width change around 1.41 s through ROS and 1.19 s via direct libfranka. In further measurements, complete TCP acknowledgment was observed within approximately 44 ms, but width change occurred about 1.2–1.3 s later. These are reported state changes, not independently filmed motor-start times. The measurements cannot distinguish an internal queue, firmware, bus, motor, or state reporting delay.

Removing ROS alone did not resolve the delay. Compare identical measurements before and after an approved system update, using the [Franka compatibility matrix](https://franka.de/fr3-compatibility-matrix). Raw hardware logs and robot-exported models are excluded from distribution.

## Network

The development configuration used dedicated Ethernet from PC to C2 and a separate Quest network path. Specify your actual robot C2 address using `--robot-ip`. Workstation-specific NIC and routing tools are not included.

---

## 한국어

| 로그 | 의미 / 대응 |
|---|---|
| `desktop_frame_ready` | 책상 모드 보정 완료. 그립을 놓았다가 잡아 제어 |
| `waiting_for_desktop_calibration` | HMD 고정 및 버튼 해제 상태로 0.5초 대기 |
| `desktop_release_buttons_to_calibrate` | 그립과 트리거를 모두 놓아야 보정 가능 |
| `desktop_controller_invalid` | 컨트롤러 데이터 없음 또는 pose invalid. 카메라 정면·가림·연결 확인 |
| `desktop_head_tracking_lost` | HMD의 유효한 추적 정보 없음. XR 세션/추적 확인 후 재보정 |
| `desktop_head_moved_release_to_calibrate` | HMD가 보정 위치에서 2cm/5° 이상 변함 |
| `tracking_limited` | 손 목표가 앞섬. 제한된 목표로 계속 추종하며 정지는 아님 |
| `tracking_error` | 이전 전달 목표와 실제 자세 차이가 상한 초과. 그립 해제 후 원인 확인 |
| `input_pose_jump` | 연속 컨트롤러 입력에서 큰 위치/자세 변화 |
| `feedback_missing`, `stale_input` | 피드백 또는 입력 타임아웃 |
| `ik_failed_or_budget_exceeded` | IK 실패 또는 시간 예산 초과. 도달 불가/관절 한계/자세 문제 가능 |
| `stale_command_or_state`, `rt_goal_stale` | C++ 명령/상태 또는 RT 목표가 오래됨 |
| `Missed FCI cycle` | RT callback 주기 초과. 네트워크/스케줄링 확인; 자동 재시작하지 않음 |
| `Address already in use` | 다른 제어기/가상 플랜트가 같은 포트 사용 중. 중복 실행 종료 |

`valid=False`일 때 표시되는 grip/trigger 0은 실제 버튼 해제를 의미하지 않습니다.
무효 입력을 보내면서 코드가 0으로 채운 값입니다. 추적 복구 후 유효한 해제 입력이 필요합니다.
Capture 로그와 팔 터미널 로그를 함께 기록해야 추적 문제와 제어기 정지를 구분할 수 있습니다.

## 그리퍼 지연

초기 환경의 소범위 move 비교에서 ROS 경유 첫 폭 변화는 평균 약 1.41초,
libfranka 직접 호출은 약 1.19초였습니다. 후속 계측에서 명령의 TCP 수신 확인은 약 44ms 이내,
폭 변화는 약 1.2~1.3초 뒤에 관측됐습니다. 모터 기동을 카메라로 직접 측정한 값은 아닙니다.
로봇 내부 큐·펌웨어·내부 버스·모터·상태 보고 중 세부 위치는 확정하지 못했습니다.

ROS 제거만으로 해결된 문제가 아니며, 업데이트 전후 동일 조건의 계측이 필요합니다.
시스템 이미지와 libfranka 호환성은 [Franka 공식 호환표](https://franka.de/fr3-compatibility-matrix)를 확인하세요.
원본 로그와 장비에서 읽은 모델은 공개 패키지에 포함하지 않습니다.

## 네트워크

로봇 C2와 PC의 전용 유선 연결, Quest와 PC의 별도 통신 경로를 권장 구성으로 사용했습니다.
실제 환경에 맞춰 `--robot-ip`를 지정합니다.
PC별 NIC 및 라우팅 도구는 공개 소스에서 제외했습니다.

