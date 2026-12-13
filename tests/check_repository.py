"""Check publishable files, documentation links and GitHub configuration."""
from __future__ import annotations

import ast
from pathlib import Path
import re
import subprocess
import sys
from urllib.parse import unquote, urlsplit


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    result = subprocess.run(
        ['git', 'ls-files', '--cached', '--others', '--exclude-standard', '-z'],
        cwd=ROOT, check=True, stdout=subprocess.PIPE,
    )
    candidates = {Path(name) for name in result.stdout.decode().split('\0') if name}
    errors: list[str] = []
    required = (
        'README.md', 'README.zh-CN.md', 'CONTRIBUTING.md', 'CHANGELOG.md',
        'LICENSE', 'THIRD_PARTY_NOTICES.md', '.editorconfig', '.gitattributes',
        '.github/workflows/ci.yml', '.github/pull_request_template.md',
        'native/_deps/pybind11-wheel/pybind11-3.0.2.dist-info/licenses/LICENSE',
        'native/_deps/licenses/onnxruntime-LICENSE', 'docs/yolo-license.txt',
    )
    for name in required:
        if not (ROOT / name).is_file():
            errors.append(f'Missing repository file: {name}')

    for relative in sorted(candidates):
        path = ROOT / relative
        if not path.exists():  # Existing, unstaged deletions are not published.
            continue
        if path.is_symlink():
            errors.append(f'Machine-local symlink in publish candidates: {relative}')
            continue
        if not path.is_file():
            continue
        if path.stat().st_size >= 100 * 1024 * 1024:
            errors.append(f'File exceeds GitHub 100 MiB limit: {relative}')
        if ('__pycache__' in relative.parts or 'build' in relative.parts
                or relative.parts[0] in ('work', '.venv')
                or path.suffix in ('.so', '.pyc', '.log', '.whl')):
            errors.append(f'Generated artifact in publish candidates: {relative}')
        if path.suffix == '.py':
            try:
                ast.parse(path.read_text(encoding='utf-8'), filename=str(relative))
            except (SyntaxError, UnicodeError) as exc:
                errors.append(f'Invalid Python: {relative}: {exc}')

    # Do not globally ignore .obj: MuJoCo loads these source meshes directly.
    meshes = list((ROOT / 'sim/assets/meshes').glob('*.obj'))
    if meshes:
        ignored = subprocess.run(
            ['git', 'check-ignore', '--no-index', '--stdin'], cwd=ROOT,
            input='\n'.join(str(p.relative_to(ROOT)) for p in meshes),
            text=True, stdout=subprocess.PIPE, check=False,
        )
        if ignored.returncode not in (0, 1):
            errors.append('Unable to check mesh ignore rules')
        elif ignored.stdout.strip():
            errors.append(f'Required mesh files ignored: {ignored.stdout.strip()}')

    documents = list(ROOT.glob('*.md')) + list((ROOT / 'docs').rglob('*.md'))
    for path in documents:
        body = re.sub(r'```.*?```', '', path.read_text(encoding='utf-8'), flags=re.S)
        for match in re.finditer(r'!?\[[^\]\n]*\]\(([^)\n]+)\)', body):
            target = match.group(1).strip()
            if target.startswith('<') and '>' in target:
                target = target[1:target.index('>')]
            else:
                target = target.split(' "', 1)[0]
            url = urlsplit(target)
            if url.scheme or url.netloc or not url.path:
                continue
            if url.path.startswith('/'):
                errors.append(f'Absolute local doc link: {path.relative_to(ROOT)}: {target}')
            elif not (path.parent / unquote(url.path)).exists():
                errors.append(f'Broken doc link: {path.relative_to(ROOT)}: {target}')

    try:
        import yaml
    except ImportError:
        errors.append('Install requirements-dev.txt to check GitHub YAML')
    else:
        for path in (ROOT / '.github').rglob('*.yml'):
            try:
                value = yaml.load(path.read_text(), Loader=yaml.BaseLoader)
                if not isinstance(value, dict):
                    raise ValueError('expected a mapping')
                if path.parent.name == 'workflows':
                    if not value.get('on') or not value.get('jobs'):
                        raise ValueError('workflow needs triggers and jobs')
            except (yaml.YAMLError, ValueError) as exc:
                errors.append(f'Invalid GitHub YAML: {path.relative_to(ROOT)}: {exc}')

    if errors:
        print('\n'.join(errors), file=sys.stderr)
        return 1
    print(f'Repository checks passed: {len(candidates)} Git candidates, '
          f'{len(documents)} Markdown documents; meshes and licenses retained.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
