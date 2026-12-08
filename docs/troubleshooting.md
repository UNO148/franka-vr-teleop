# Troubleshooting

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

`valid=False` button zeros are placeholders. Resume only after a valid released grip. Check both Capture and arm logs.

**Hand delay:** previous small-range tests observed width-change onset of 1.41 s via ROS and 1.19 s via direct libfranka. TCP acknowledgment was observed within 44 ms; reported motion started around 1.2–1.3 s. The robot-internal cause is not confirmed. See the [FR3 compatibility matrix](https://franka.de/fr3-compatibility-matrix) before updates.

---

## 한국어

### 로그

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

`valid=False`의 버튼 0은 임시 값입니다. 유효한 그립 해제 후 재개하고 Capture와 팔 로그를 함께 확인하세요.

**그리퍼 지연:** 과거 소범위 시험에서 첫 폭 변화는 ROS 약 1.41초, libfranka 직접 호출 약 1.19초였습니다. TCP 수신 확인은 44ms 이내, 폭 변화는 1.2~1.3초였습니다. 로봇 내부 원인은 확정되지 않았습니다. 업데이트 전 [FR3 호환표](https://franka.de/fr3-compatibility-matrix)를 확인하세요.
