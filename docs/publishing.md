# Source distribution and publishing

[English](#included-content) · [한국어](#한국어)

## Included content

Project-owned source, configuration, tests, build/run tools, documentation, English SVG artwork, pinned dependency manifests and the optional upstream patch. `src/` is restored from upstream instead of redistributed. The franka_ros2 patch preserves eight modified and two new files.

## Excluded content

- `build/`, `install/`, `log/`, `recordings/`, `dist/`
- `.venv-capture/`, `.python/`, caches and local development backups
- external checkouts and nested Git history
- `.aws/`, `.codex/`, `.agents/`, `.env*`, keys and certificates
- robot-exported models, raw hardware logs and original workstation notes

Only documentation-only IP examples are included; actual robot addressing and workstation-specific management scripts are excluded. Use the allowlist export instead of adding the entire workstation directory.

## Create a source archive

```bash
python3 scripts/export_github.py --output dist/franka-vr-source.zip
```

The exporter selects source paths/extensions, checks basic credential patterns, and writes `EXPORT_MANIFEST.json` with SHA-256 hashes. It is not a comprehensive security audit. Review rights, contents, visibility and the intended project license before any public distribution. Extract the archive into a separate directory to initialize or update a Git repository without disturbing the hardware workstation.

## Verification before distribution

Run the Python tests from the extracted source and review the [setup guide](setup.md). The CI workflow only runs offline Python tests and does not connect to a robot or perform administrative work. See [third-party notices](../THIRD_PARTY_NOTICES.md); the project owner has not selected a project-wide license.

---

## 한국어

## 포함하는 것

프로젝트 코드, 설정, 테스트, 실행 도구, 영문 이미지, 문서, 의존성 고정 커밋 목록 및 외부 소스 수정 패치를 포함합니다. `src/` 전체를 올리지 않으며 franka_ros2 수정 파일 8개와 새 파일 2개는 패치로 보존합니다.

## 제외하는 것

- `build/`, `install/`, `log/`, `recordings/`, `dist/`
- `.venv-capture/`, `.python/`, 캐시, 로컬 백업
- 외부 체크아웃과 Git 이력
- `.aws/`, `.codex/`, `.agents/`, `.env*`, 키/인증서
- 장비에서 읽은 모델, 원본 실험 로그 및 개발 PC 기록

실제 로봇 IP와 PC별 네트워크 관리 스크립트를 제외하고 문서용 IP 예시만 포함합니다. 작업 폴더 전체 대신 허용 목록 기반 내보내기를 사용하세요.

## 소스 ZIP 생성

```bash
python3 scripts/export_github.py --output dist/franka-vr-source.zip
```

내보내기는 허용 경로와 파일 확장자를 검사하고 기본 자격증명 패턴 검사 및 SHA-256 해시 목록을 생성합니다. 완전한 보안 감사를 대신하지 않습니다. 공개 전 소스 권리, 내용, 공개 범위와 프로젝트 라이선스를 확인하세요. ZIP을 별도 폴더에 풀어 Git 저장소를 초기화하거나 업데이트하면 개발 환경을 보존할 수 있습니다.

## 배포 전 검증

압축을 푼 소스에서 Python 테스트를 실행하고 [설치 가이드](setup.md)를 확인합니다. GitHub Actions는 오프라인 Python 테스트만 실행합니다. [외부 의존성 라이선스](../THIRD_PARTY_NOTICES.md)를 참고하세요. 프로젝트 전체 라이선스는 아직 선택하지 않았습니다.
