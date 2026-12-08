# Release preparation record — 2026-12-08

[English](#prepared-source) · [한국어](#한국어)

## Prepared source

This is a historical preparation record. See [refactoring](refactor.md) for subsequent source changes. Current defaults are `translation_axis_sign=[1,1,1]`, `rotation_axis_sign=[1,1,1]`, and scale 1.2. Earlier inverted settings are historical only.

| Item | Result |
|---|---|
| README | Current direct control introduction, operation and limitations |
| Documentation | Separate setup, architecture, troubleshooting and distribution guides |
| Dependencies | Pinned upstream commits and Capture dependency record |
| Upstream modifications | Eight tracked edits and two new franka_ros2 files in one patch |
| Privacy / artifacts | Extended Git ignore rules and allowlist-based source export |
| Portability | Replaced the old user-specific path in the stop helper |
| Package metadata | Updated the description from preview to VR teleoperation |
| CI | Robot-free Python unit test workflow |
| Licensing | Third-party notices; no assumed project-wide license |

Original documentation and external working trees were preserved locally. During the initial preparation there was no upload or robot motion. The latest source archive contains the renamed and consolidated modules, bilingual documents, and English framework graphic.

## Validation

- 56 Python tests passed both in the working copy and in an extracted source archive.
- Python and shell syntax checks passed.
- The external patch applied to the clean pinned franka_ros2 commit; ten changed/new files were restored byte-for-byte.
- Export file hashes and artifact exclusions passed.
- Basic private key, GitHub token and AWS key patterns were not detected in the selected source. This is not a complete credential or licensing audit.
- Subsequent native C++ and offline UDP integration checks are documented in [refactor.md](refactor.md).

## Remaining verification

A clean end-to-end installation on a new workstation, retesting real hardware after refactoring, and firmware-update compatibility/hand latency remain separate tasks. GitHub Actions server results are separate from local test results. Review rights and choose a project license before granting open-source reuse rights.

---

## 한국어

## 결과

후속 소스 구조 정리는 [refactor.md](refactor.md)를 참고하세요. 최신 압축본에는 짧아진 파일명과 중복 통합 구조가 반영됩니다.

후속 변경: 사용자 요청으로 이동·회전의 추가 반전을 모두 해제했습니다.
현재 설정은 `translation_axis_sign=[1,1,1]`, `rotation_axis_sign=[1,1,1]`, 이동 1.2배입니다.
아래 표의 반전 설정은 최초 정리 당시 기록이며 최신 설정은 README와 config를 따릅니다.

실행 코드와 현재 설정을 유지하면서 GitHub 독자가 설치·실행·진단 흐름을 따라갈 수 있도록 정리했습니다.
최초 정리 작업에서는 저장소 생성·업로드·로봇 실행·펌웨어 업데이트를 수행하지 않았습니다. 이후 배포와 검증은 별도 기록입니다.

## 변경 내용

| 항목 | 결과 |
|---|---|
| README | 장문의 현장 기록을 현재 직접 제어 중심의 소개·실행·제한사항으로 교체 |
| 문서 | 설치, 아키텍처/설정, 오류 대응, 업로드 안내 분리 |
| 현재 설정 | 이동 1.2배, 좌우 이동 반전, 앞뒤/위아래 이동 유지, pitch 유지·yaw/roll 반전 명시 |
| 의존성 | 직접 경로 및 이전 경로의 외부 소스 커밋을 `.repos` 파일로 고정 |
| 외부 로컬 수정 | franka_ros2 추적 파일 8개 + 새 파일 2개를 단일 패치로 보존 |
| 개인정보/산출물 | `.gitignore` 확장 및 허용 목록 기반 소스 ZIP 내보내기 |
| 이식성 | 이전 종료 스크립트의 특정 사용자 절대 경로를 현재 프로젝트 경로로 대체 |
| 패키지 설명 | preview 전용이라는 오래된 설명을 VR teleoperation으로 수정 |
| CI | 로봇/ROS 없이 실행하는 Python 테스트 workflow 추가 |
| 라이선스 | 외부 소프트웨어 안내 작성; 프로젝트 전체 라이선스는 소유자 결정 전까지 미지정 |

기존 README는 `.local-notes/README.before-github-prep.md`에 로컬 보존합니다.
외부 체크아웃, 빌드 결과, 가상환경, 실험 기록을 삭제하거나 이동하지 않았습니다.

## 검증

- 현재 작업 폴더 Python 테스트 **56개 통과**.
- 업로드 ZIP을 별도 임시 폴더에 풀어 Python 테스트 **56개 통과**.
- 프로젝트 및 실행 스크립트 Python 구문 검사 통과.
- 모든 shell 스크립트 `bash -n` 검사 통과.
- 패치를 깨끗한 franka_ros2 고정 커밋에 적용 가능함을 확인.
- 적용 후 수정/신규 **10개 파일이 현재 소스와 바이트 단위로 일치**.
- ZIP의 파일별 SHA-256 및 제외 경로 검사 통과.
- 선택된 소스에서 기본 비밀키/GitHub 토큰/AWS 액세스 키 패턴 미검출.
  이 검사는 완전한 비밀정보·저작권 감사를 대신하지 않습니다.

## 이번 작업에서 검증하지 않은 것

- 새 PC에서 ROS/NVIDIA/RT 의존성을 처음부터 설치하는 전체 과정.
- 이번 소스 ZIP의 실물 로봇 운전. 이후 가상 UDP 통합 검증은 refactor.md에 기록했습니다.
- GitHub Actions 서버 결과는 로컬 테스트와 별도로 확인합니다.
- 시스템 업데이트 후 호환성 및 그리퍼 지연 개선 효과.

로봇 상태와 통신 포트를 변경하지 않았고 움직임 명령도 보내지 않았습니다.
문서에 적힌 기존 실험 결과와 이번 준비 과정의 검증 결과를 구분했습니다.

## 게시 전 남은 결정

1. 저장소 이름과 공개/비공개 범위 결정.
2. 프로젝트 전체 라이선스 선택 및 로컬 코드/외부 패치 공개 권한 확인.
3. 새 PC에서 재현 설치가 필요한 공개 수준이라면 해당 설치 검증 수행.

현재 루트의 `.git`은 정상 Git 저장소가 아닌 보호된 경로이므로 직접 초기화하지 않았습니다.
제공한 ZIP을 별도 폴더에 풀어 Git 저장소로 만드는 방법을 사용하면 기존 환경을 보존할 수 있습니다.
