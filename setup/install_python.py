"""Install the collection runtime with pip's dependency resolver enabled."""
import argparse
from pathlib import Path
import subprocess
import tarfile
import tempfile

from artifacts import CACHE, HERE, fetch


def prepare_source(archive, directory):
    """Build a local desktop variant. Only the distribution metadata changes."""
    with tarfile.open(archive) as source:
        source.extractall(directory, filter='data')
    root = Path(directory) / 'lerobot-0.4.4'
    project = root / 'pyproject.toml'
    text = project.read_text()
    dependency = 'opencv-python-headless>=4.9.0,<4.13.0'
    if text.count(dependency) != 1 or text.count('version = "0.4.4"') != 1:
        raise ValueError('Unexpected LeRobot source layout. Review the desktop build.')
    text = text.replace(dependency, 'opencv-contrib-python>=4.9.0,<4.13.0')
    text = text.replace('version = "0.4.4"', 'version = "0.4.4+franka.1"')
    project.write_text(text)
    return root


def install(python):
    CACHE.mkdir(parents=True, exist_ok=True)
    artifacts = {}
    for line in (HERE / 'downloads.lock').read_text().splitlines():
        kind, entry = line.split(maxsplit=1)
        if kind in ('lerobot', 'wheels'):
            artifacts.setdefault(kind, []).append(fetch(entry))
    archive, = artifacts['lerobot']
    with tempfile.TemporaryDirectory(dir=CACHE) as directory:
        source = prepare_source(archive, directory)
        subprocess.run([python, '-m', 'pip', 'install', '--prefer-binary',
                        '-r', HERE / 'requirements.txt', source, *artifacts['wheels']], check=True)
    subprocess.run([python, '-m', 'pip', 'check'], check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('python', type=Path)
    install(parser.parse_args().python)
