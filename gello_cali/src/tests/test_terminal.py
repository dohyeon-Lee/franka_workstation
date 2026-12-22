"""Real PTY regression: repeated alias shells must not stop the foreground job."""
import os
from pathlib import Path
import pty
import re
import select
import shlex
import signal
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from main import load_settings, ssh_arguments


class TerminalTests(unittest.TestCase):
    def test_repeated_alias_shell_keeps_foreground_and_terminal_settings(self):
        settings = load_settings(Path(__file__).resolve().parents[2]/'config.yaml')
        invocation = ssh_arguments(settings, 'calibrate')
        # Exercise real run_remote twice with a harmless SSH substitute. Its
        # pipe/session handling, prompts and cleanup are production code.
        prefix = [invocation[0], '--noprofile', '--norc']+invocation[1:-1]
        remote_code = """import json
print('GELLO_CALIBRATION_INPUT=release_torque',flush=True)
input()
print('GELLO_CALIBRATION_INPUT=sample_pose',flush=True)
input()
print('INPUT_OK',flush=True)
print('GELLO_CALIBRATION_RESULT='+json.dumps({'applied':False}),flush=True)
"""
        check_code = "import json; print('GELLO_CALIBRATION_RESULT='+json.dumps({'applied':False}),flush=True)"
        source = f'''import os, sys, shlex, termios
from pathlib import Path
sys.path.insert(0,{str(Path(__file__).resolve().parents[1])!r})
import main
print('PROBE_GROUP='+str(os.getpgrp()),flush=True)
before=termios.tcgetattr(0)
assert os.tcgetpgrp(0)==os.getpgrp()
prefix={prefix!r}
def fake_ssh(settings,mode):
 code={remote_code!r} if mode=='dry-run' else {check_code!r}
 return prefix+[shlex.join([sys.executable,'-u','-c',code])]
main.ssh_arguments=fake_ssh
settings=main.load_settings({str(Path(__file__).resolve().parents[2]/'config.yaml')!r})
settings['output_root']=str(Path(__file__).parent/'sessions')
main.run_remote(settings,'check')
assert os.tcgetpgrp(0)==os.getpgrp(), 'lost terminal after first alias shell'
main.run_remote(settings,'dry-run')
assert os.tcgetpgrp(0)==os.getpgrp(), 'lost terminal after second alias shell'
assert termios.tcgetattr(0)==before, 'terminal echo/newline flags changed'
print('TEST_DONE',flush=True)
'''
        with tempfile.TemporaryDirectory() as temp:
            probe = Path(temp)/'terminal_probe.py'
            probe.write_text(source)
            pid, fd = pty.fork()
            if pid == 0:
                os.execv('/bin/bash', ['/bin/bash', '--noprofile', '--norc', '-i'])
            output = b''
            answered = 0
            try:
                os.write(fd, (shlex.join([sys.executable, str(probe)])+'\n').encode())
                deadline = time.monotonic()+10
                while time.monotonic() < deadline:
                    readable, _, _ = select.select([fd], [], [], .1)
                    if readable:
                        try:
                            output += os.read(fd, 8192)
                        except OSError:
                            break
                    prompts = output.count('Press Enter to continue: '.encode())
                    if prompts > answered:
                        os.write(fd, b'\n')
                        answered += 1
                    if b'TEST_DONE\r\n' in output or b'Stopped' in output:
                        break
                decoded = output.decode(errors='replace')
                self.assertIn('INPUT_OK\r\n', decoded, decoded)
                self.assertIn('TEST_DONE\r\n', decoded, decoded)
                self.assertNotIn('Stopped', decoded)
            finally:
                # Reap only the PTY shell and its own test job, even on failure.
                match = re.search(rb'PROBE_GROUP=(\d+)', output)
                if match:
                    group = int(match[1])
                    if group != os.getpgrp():
                        try:
                            os.killpg(group, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                os.waitpid(pid, 0)
                os.close(fd)


if __name__ == '__main__':
    unittest.main()
