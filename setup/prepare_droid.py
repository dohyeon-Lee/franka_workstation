"""Build ignored runtime files from a pinned upstream commit and local edits."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
REV = '33ae6a67274f36d2e29525b86f23a56616ef43a7'
URL = 'https://github.com/droid-dataset/droid.git'


def assemble(source, spec):
    raw = subprocess.check_output(['git', '-C', str(source), 'show', REV + ':' + spec['source']])
    if spec['edits']:
        lines = raw.decode().splitlines(keepends=True)
        for start, end, replacement in reversed(spec['edits']):
            lines[start:end] = replacement
        raw = ''.join(lines).encode()
    if sha256(raw).hexdigest() != spec['sha256']:
        raise SystemExit(f"Unexpected DROID content for {spec['source']}")
    return raw


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--source', type=Path, help='Local Git repository containing the pinned commit')
    cli.add_argument('--check', action='store_true', help='Verify only, without downloads or writes')
    args = cli.parse_args()
    manifest = json.loads((ROOT / 'setup/droid_files.json').read_text())
    missing = {}
    upgrades = {}
    for name, spec in manifest.items():
        dest = ROOT / name
        if not dest.resolve().is_relative_to(ROOT) or dest.is_symlink():
            raise SystemExit(f'Unsafe destination {name}')
        if dest.exists():
            digest = sha256(dest.read_bytes()).hexdigest()
            if digest == spec.get('previous_sha256'):
                upgrades[dest] = spec
            elif digest != spec['sha256']:
                raise SystemExit(f'Local changes in {name}. Back up and resolve manually.')
        else:
            missing[dest] = spec
    if not missing and not upgrades:
        return
    if args.check:
        raise SystemExit('Missing or outdated DROID files. Run python3 setup/prepare_droid.py first.')
    with TemporaryDirectory() as tmp:
        source = args.source
        if source is None:
            source = Path(tmp)
            subprocess.run(['git', 'init', '-q', str(source)], check=True)
            subprocess.run(['git', '-C', str(source), 'fetch', '--depth=1', URL, REV], check=True)
        files = {path: assemble(source, spec) for path, spec in (missing | upgrades).items()}
        for dest, data in files.items():
            dest.parent.mkdir(parents=True, exist_ok=True)
            if dest in upgrades:
                # Only replace a known, unmodified generated version.
                with TemporaryDirectory(dir=dest.parent) as folder:
                    staged = Path(folder) / dest.name
                    staged.write_bytes(data)
                    if dest.is_symlink() or sha256(dest.read_bytes()).hexdigest() != upgrades[dest]['previous_sha256']:
                        raise SystemExit(f'Local changes in {dest}. Back up and resolve manually.')
                    staged.replace(dest)
                continue
            with dest.open('xb') as output:
                output.write(data)
    print(f'Prepared {len(files)} local DROID files.')


if __name__ == '__main__':
    main()
