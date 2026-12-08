# Third-party sources and licensing

This project integrates external software; it does not redistribute installed SDKs,
virtual environments, kernel binaries, robot-exported models, or ROS build artifacts.

| Component | Source | License / terms |
|---|---|---|
| libfranka | https://github.com/frankarobotics/libfranka | Apache-2.0; see pinned upstream license |
| franka_ros2 | https://github.com/frankarobotics/franka_ros2 | Apache-2.0; see upstream and file headers |
| MoveIt Servo (legacy) | https://github.com/moveit/moveit2 | BSD-3-Clause in retained source headers |
| Franka / OLVX descriptions (legacy) | `config/legacy-dependencies.repos` | Consult upstream model/mesh and code licenses |
| Isaac Capture / CloudXR | https://developer.nvidia.com/isaac/capture | NVIDIA distribution terms and runtime EULA apply |
| Ruckig | https://github.com/pantor/ruckig | Consult the installed upstream distribution license |

`patches/franka_ros2-humble-local.patch` contains local changes against the exact
franka_ros2 commit in the dependency manifest, including newly added files.
Original upstream copyright and license headers must be retained when applying or redistributing it.
The upstream [Apache-2.0 license](docs/licenses/franka-ros2-APACHE-2.0.txt) and [NOTICE](docs/licenses/franka-ros2-NOTICE.txt) are included for the patch.
A dependency's license does not license this entire project.

No project-wide license has been selected by the owner yet. No blanket MIT/Apache
license or copyright ownership claim is added by this preparation. Select the intended
license and verify rights to locally added code before publishing it as open source.

---

## 한국어

이 프로젝트는 외부 소프트웨어를 연동하며 설치된 SDK, 가상환경, 커널 바이너리, 로봇에서 읽은 모델 및 ROS 빌드 결과물을 재배포하지 않습니다.

| 구성 요소 | 라이선스 및 이용 조건 |
|---|---|
| libfranka | Apache-2.0, 고정 upstream 라이선스 확인 |
| franka_ros2 | Apache-2.0, upstream과 소스 헤더 확인 |
| MoveIt Servo (이전 경로) | 소스 헤더의 BSD-3-Clause |
| Franka / OLVX descriptions | upstream 모델·메시 및 코드 라이선스 확인 |
| Isaac Capture / CloudXR | NVIDIA 배포 조건 및 runtime EULA |
| Ruckig | 사용한 upstream 배포본 라이선스 확인 |

위 영문 표에 원본 저장소 링크가 있습니다. `patches/franka_ros2-humble-local.patch`는 고정 커밋에 대한 로컬 변경이며 기존 저작권 및 라이선스 헤더를 유지해야 합니다. 외부 의존성 라이선스가 프로젝트 전체에 자동 적용되는 것은 아닙니다. 프로젝트 소유자가 아직 전체 라이선스를 선택하지 않았으므로 오픈소스 이용 허가를 임의로 부여하지 않습니다.

패치에 대한 upstream [Apache-2.0 라이선스](docs/licenses/franka-ros2-APACHE-2.0.txt)와 [NOTICE](docs/licenses/franka-ros2-NOTICE.txt)를 포함했습니다.
