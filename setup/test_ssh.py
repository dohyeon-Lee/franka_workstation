"""Test workstation key enrollment against stand-ins. Never connect to a host."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import yaml


class SshTests(unittest.TestCase):
    def test_public_key_only(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            shutil.copytree(root/'setup',work/'setup')
            shutil.copy(root/'install.sh',work)
            cfg=yaml.safe_load((root/'config.example.yaml').read_text())
            cfg.update(wrist_serial='123',external_serial='456',robot_serial='FR3')
            (work/'config.yaml').write_text(yaml.safe_dump(cfg))
            for name in ['cam_cali','cam_cali/cam_match','gello_cali']:
                (work/name).mkdir(parents=True,exist_ok=True)
                shutil.copy(root/name/'config.yaml.in',work/name)
            (work/'droid/droid/misc').mkdir(parents=True)
            for command in ['ssh','ssh-copy-id','ssh-keygen']:
                script=work/command
                script.write_text("""#!/bin/bash
echo "$(basename "$0") $*" >> calls
if [[ $1 == -G ]]; then echo "identityfile $HOME/.ssh/id_ed25519"; fi
""")
                script.chmod(0o700)
            env=dict(os.environ, HOME=tmp, PATH=tmp+':/usr/bin:/bin')
            key=work/'.ssh/id_ed25519'
            key.parent.mkdir()
            key.write_text('dummy')
            def run(*args):
                return subprocess.run(['./install.sh',*args],cwd=tmp,env=env,capture_output=True)
            self.assertEqual(run().returncode,0)
            self.assertNotEqual(run('--ssh-nuc').returncode,0)
            self.assertNotIn('ssh-copy-id',(work/'calls').read_text())
            key.with_suffix('.pub').write_text('dummy public')
            self.assertEqual(run('--ssh-nuc').returncode,0)
            calls=(work/'calls').read_text()
            self.assertIn('ssh-copy-id -i '+str(key)+'.pub ',calls)
            self.assertIn('BatchMode=yes',calls)
            self.assertNotIn('ssh-keygen -t',calls)
            self.assertEqual(key.read_text(),'dummy')


if __name__ == '__main__':
    unittest.main()
