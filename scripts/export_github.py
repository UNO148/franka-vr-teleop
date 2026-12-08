"""Export a source-only GitHub review archive; never initializes Git or pushes."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import zipfile

ROOT = Path(__file__).resolve().parents[1]
TOP_FILES = ('README.md', 'pyproject.toml', '.gitignore', 'THIRD_PARTY_NOTICES.md')
DIRECTORIES = ('franka_quest', 'config', 'scripts', 'tools', 'tests', 'launch',
               'docs', 'patches', '.github/workflows')
SUFFIXES = {'.py', '.sh', '.cpp', '.hpp', '.h', '.json', '.yaml', '.yml', '.md',
            '.toml', '.lock', '.txt', '.rviz', '.repos', '.patch', '.svg'}
SECRET_PATTERNS = (
    re.compile(rb'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----'),
    re.compile(rb'\bghp_[A-Za-z0-9]{30,}\b'),
    re.compile(rb'\bgithub_pat_[A-Za-z0-9_]{30,}\b'),
    re.compile(rb'\bAKIA[A-Z0-9]{16}\b'),
)


def source_files():
    selected = {ROOT / name for name in TOP_FILES}
    for directory in DIRECTORIES:
        for path in (ROOT / directory).rglob('*'):
            relative = path.relative_to(ROOT)
            if any(p.startswith('.') or p == '__pycache__' for p in relative.parts[1:]):
                continue
            if path.is_symlink() or not path.is_file():
                continue
            if path.suffix in SUFFIXES and not path.name.startswith('.'):
                selected.add(path)
    for path in sorted(selected):
        if path.is_symlink() or not path.is_file():
            raise ValueError(f'Missing or symlinked source: {path.relative_to(ROOT)}')
        if not path.resolve().is_relative_to(ROOT):
            raise ValueError('Source resolves outside the project')
        yield path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'dist/franka-vr-github.zip')
    args = parser.parse_args()
    contents = []
    for path in source_files():
        payload = path.read_bytes()
        if any(pattern.search(payload) for pattern in SECRET_PATTERNS):
            raise SystemExit(f'Credential pattern detected in {path.relative_to(ROOT)}; export stopped')
        contents.append((path.relative_to(ROOT).as_posix(), payload))
    manifest = {name: hashlib.sha256(payload).hexdigest() for name, payload in contents}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation: never silently overwrite an already reviewed archive.
    with zipfile.ZipFile(args.output, 'x', compression=zipfile.ZIP_DEFLATED) as archive:
        for name, payload in contents:
            archive.writestr(name, payload)
        archive.writestr('EXPORT_MANIFEST.json', json.dumps(manifest, indent=2) + '\n')
    print(f'Exported {len(contents)} source files: {args.output}')
    print('No source checkout, runtime data, virtual environment, Git history, or robot model included.')


if __name__ == '__main__':
    main()
