"""Installer regression checks with no network, sudo, SSH or device access."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import tarfile
import tomllib

from install_python import prepare_source
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]


class InstallTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        shutil.copytree(ROOT / 'setup', self.root / 'setup')
        shutil.copy(ROOT / 'install.sh', self.root)
        self.cfg = yaml.safe_load((ROOT / 'config.example.yaml').read_text())
        self.cfg.update(robot_serial='TEST', wrist_serial='123', external_serial='456')
        for folder in ('cam_cali', 'cam_cali/cam_match', 'gello_cali'):
            (self.root / folder).mkdir(exist_ok=True)
            shutil.copy(ROOT / folder / 'config.yaml.in', self.root / folder)
        for name, command in [('sudo', 'touch unexpected-sudo; exit 1'),
                              ('nvidia-smi', 'echo "GPU 0: mock"')]:
            file = self.root / name
            file.write_text('#!/bin/sh\n' + command + '\n')
            file.chmod(0o700)

    def invoke(self, *args):
        (self.root / 'config.yaml').write_text(yaml.safe_dump(self.cfg))
        env = dict(os.environ, HOME=str(self.root), PATH=f'{self.root}:/usr/bin:/bin')
        result = subprocess.run(['./install.sh', *args], cwd=self.root, env=env,
                                capture_output=True, text=True)
        self.assertFalse((self.root / 'unexpected-sudo').exists())
        return result

    def test_preview_and_invalid_options_do_not_render(self):
        self.assertEqual(self.invoke('--plan').returncode, 0)
        self.assertEqual(self.invoke('--ful').returncode, 2)
        self.assertFalse((self.root / '.local').exists())

    def test_existing_environment_is_protected(self):
        prefix = self.root / 'existing'
        prefix.mkdir()
        self.cfg['workstation_env'] = str(prefix)
        result = self.invoke('--full')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Existing environment protected', result.stderr)
        self.assertFalse((self.root / '.local/settings.sh').exists())

    def test_desktop_build_keeps_other_requirements(self):
        folder = self.root / 'lerobot-0.4.4'
        folder.mkdir()
        project = folder / 'pyproject.toml'
        project.write_text('[project]\nversion = "0.4.4"\ndependencies = '
                           '["opencv-python-headless>=4.9.0,<4.13.0", "draccus==0.10.0"]\n')
        archive = self.root / 'source.tar.gz'
        with tarfile.open(archive, 'w:gz') as source:
            source.add(folder, arcname=folder.name)
        built = prepare_source(archive, self.root / 'build')
        metadata = tomllib.loads((built / 'pyproject.toml').read_text())['project']
        self.assertEqual(metadata['version'], '0.4.4+franka.1')
        self.assertEqual(metadata['dependencies'], [
            'opencv-contrib-python>=4.9.0,<4.13.0', 'draccus==0.10.0'])

    def test_charuco_parameters_match_lab_board(self):
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        params = (self.root / 'droid/droid/misc/parameters.py').read_text().splitlines()
        self.assertIn('CHARUCOBOARD_COLCOUNT = 14', params)
        self.assertIn('CHARUCOBOARD_ROWCOUNT = 9', params)
        self.assertIn('CHARUCOBOARD_CHECKER_SIZE = 0.02', params)
        self.assertIn('CHARUCOBOARD_MARKER_SIZE = 0.015', params)

    def test_config_only(self):
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.invoke('--check').returncode, 0)
        self.cfg['wrist_serial'] = '789'
        self.assertNotEqual(self.invoke('--check').returncode, 0)

    def test_duplicate_serial_stops_before_install(self):
        self.cfg['wrist_serial'] = self.cfg['external_serial']
        self.assertIn('distinct camera serials', self.invoke('--full').stderr)


if __name__ == '__main__':
    unittest.main()
