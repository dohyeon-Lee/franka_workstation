"""Fetch pinned files and unpack the ROS 2 and ZED runtimes into a private prefix."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import file_digest
from pathlib import Path
import argparse
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / '.cache' / 'downloads'
ROS = 'http://packages.ros.org/ros2/ubuntu/'
MIRROR = 'https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu/'


def digest(path):
    with path.open('rb') as stream:
        return file_digest(stream, 'sha256').hexdigest()


def fetch(entry):
    checksum, url = entry.split()
    path = CACHE / url.rsplit('/', 1)[-1].replace('%2B', '+')
    if path.is_file() and digest(path) == checksum:
        return path
    tmp = path.with_suffix(path.suffix + '.part')
    sources = [url.replace(ROS, MIRROR), url] if url.startswith(ROS) else [url]
    for source in sources:
        result = subprocess.run(['curl', '-fsSL', '--connect-timeout', '15', '--retry', '2',
                                 '--speed-time', '60', '--speed-limit', '1024',
                                 '-o', str(tmp), source])
        if result.returncode == 0 and digest(tmp) == checksum:
            tmp.replace(path)
            return path
        tmp.unlink(missing_ok=True)
    raise SystemExit(f'Download failed or SHA-256 mismatch: {path.name}. Check network and lock file.')


def copy_runtime(source, destination):
    # cp -a can restore symlinks left by an interrupted installation.
    destination.mkdir(parents=True, exist_ok=True)
    subprocess.run(['cp', '-a', str(source) + '/.', destination], check=True)


def install_ros(prefix):
    entries = (HERE / 'ros-humble.lock').read_text().splitlines()
    with ThreadPoolExecutor(max_workers=6) as pool:
        packages = list(pool.map(fetch, entries))
    with tempfile.TemporaryDirectory(dir=CACHE) as temp:
        for package in packages:
            subprocess.run(['dpkg-deb', '-x', package, temp], check=True)
        root = Path(temp)
        ros = root / 'opt/ros/humble'
        shutil.copytree(root / 'usr/lib/x86_64-linux-gnu', ros / 'lib',
                        symlinks=True, dirs_exist_ok=True)
        cli = ros / 'bin/ros2'
        cli.write_text('#!/usr/bin/env python3\n' + cli.read_text().split('\n', 1)[1])
        copy_runtime(ros, prefix / 'opt/ros/humble')


def install_zed(prefix, installer):
    with tempfile.TemporaryDirectory(dir=CACHE) as temp:
        sdk = Path(temp) / 'sdk'
        subprocess.run(['bash', installer, '--noexec', '--target', sdk], check=True)
        license_file = sdk / 'doc/license/LICENSE.txt'
        print(license_file.read_text())
        if input('Accept the ZED SDK license? [y/N] ').strip().lower() not in ('y', 'yes'):
            raise SystemExit('ZED installation cancelled.')
        target = prefix / 'opt/zed'
        for name in ('lib', 'tools', 'resources', 'firmware', 'include', 'doc'):
            copy_runtime(sdk / name, target / name)
        copy_runtime(sdk / 'dependencies/ai_dependencies/lib', target / 'lib')
        (target / 'settings').mkdir(exist_ok=True)
        shutil.copyfile(sdk / '99-slabs.rules', target / '99-slabs.rules')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('component', choices=['miniconda', 'ros', 'zed', 'wheels'])
    parser.add_argument('prefix', type=Path, nargs='?')
    args = parser.parse_args()
    CACHE.mkdir(parents=True, exist_ok=True)
    if args.component in ("ros", "zed") and not args.prefix:
        parser.error("A private environment path is required.")
    if args.component == "ros":
        install_ros(args.prefix)
        return
    for line in (HERE / 'downloads.lock').read_text().splitlines():
        component, entry = line.split(maxsplit=1)
        if component == args.component:
            path = fetch(entry)
            if component == 'zed':
                install_zed(args.prefix, path)
            else:
                print(path)


if __name__ == '__main__':
    main()
