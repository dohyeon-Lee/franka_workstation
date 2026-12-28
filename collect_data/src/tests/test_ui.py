import io
import json
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

SRC=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(SRC))
from console import CollectorConsole
from ui import Progress,Tail,Window,format_duration


class AlignmentTests(unittest.TestCase):
    def test_green_requires_j2_confirmation_and_fresh_joint_data(self):
        ui = SimpleNamespace(joint_badges=[Mock() for _ in range(7)], alignment_caption=Mock())
        packet = dict(differences_rad=[0.0]*7, limit_rad=0.2, fresh=True,
                      monotonic_ns=time.monotonic_ns(), max_age_s=2.0)
        flow = dict(phase='ready', joint_alignment=packet)
        status = dict(j2_pending=True, j2_home_deg=-36.0, j2_deg=-35.0)
        def update():
            Window.update_joint_alignment(ui, flow, 'running', status)
            return ui.alignment_caption.configure.call_args.kwargs['text']
        self.assertNotIn('Press Record', update())
        self.assertIn('+/-11.5 deg', update())
        badge = ui.joint_badges[1].configure.call_args.kwargs
        self.assertIn('+1.0 deg', badge['text'])
        self.assertEqual(badge['bg'], '#fff3bf')
        status.update(j2_pending=False, j2_confirmed=True)
        self.assertIn('Press Record', update())
        packet['differences_rad'][1] = 0.21
        self.assertNotIn('Press Record', update())
        packet.update(fresh=False, differences_rad=[0.0]*7)
        self.assertNotIn('Press Record', update())


class ProgressTests(unittest.TestCase):
    def test_success_duration_counts_only_confirmed_successes_once(self):
        state=Progress(5,3,2,existing_success_duration_s=3600.,fps=10.)
        state.feed('Episode 5 finished (success, 650 steps). Saving...')
        self.assertEqual(state.success_duration_s,3600.)
        state.feed('Saved success LeRobot episode 5 (650 steps).')
        state.feed('Saved success LeRobot episode 5 (650 steps).')
        state.feed('Saved failure LeRobot episode 6 (200 steps).')
        state.feed('Saved success LeRobot episode 1 (100 steps).')
        self.assertEqual(state.success_duration_s,3665.)
        self.assertEqual(format_duration(state.success_duration_s),'01:01:05')

    def test_outcome_totals_include_history_and_only_confirmed_saves(self):
        state=Progress(5,3,2)
        state.feed('Episode 5 finished (success, 50 steps). Saving...')
        self.assertEqual((state.total,state.successes,state.failures),(5,3,2))
        state.feed('Saved success LeRobot episode 5 (50 steps).')
        state.feed('Saved success LeRobot episode 5 (50 steps).')
        state.feed('Saved failure LeRobot episode 6 (30 steps).')
        state.feed('Saved success LeRobot episode 1 (50 steps).')
        self.assertEqual((state.total,state.successes,state.failures),(7,4,3))

    def test_first_green_starts_recording_and_only_save_ack_increments_count(self):
        state=Progress(3)
        state.feed('Recording episode 3...')
        self.assertTrue(state.recording);self.assertEqual(state.total,3)
        state.feed('Episode 3 finished (success, 350 steps). Saving...')
        self.assertFalse(state.recording);self.assertTrue(state.saving);self.assertEqual(state.total,3)
        line='Saved success LeRobot episode 3 (350 steps).'
        state.feed(line);state.feed(line)
        self.assertFalse(state.saving);self.assertEqual(state.total,4)
        self.assertTrue(state.saved[3]['success'])

    def test_failed_save_never_counts_as_saved_and_episode_id_gaps_do_not_inflate_total(self):
        state=Progress()
        state.feed('Recording episode 0...')
        state.feed('Episode 0 finished (failure, 50 steps). Saving...')
        state.feed('Failed to save episode 0: disk error')
        self.assertEqual(state.total,0);self.assertIn('disk error',state.error)
        state.feed('Saved failure LeRobot episode 1 (60 steps).')
        self.assertEqual(state.total,1);self.assertFalse(state.saved[1]['success'])

    def test_tail_preserves_partial_lines_and_upload_prompt_without_newline(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'collector.log';tail=Tail(path)
            self.assertEqual(tail.lines(),[])
            path.write_text('Recording episode ')
            self.assertEqual(tail.lines(),[])
            with path.open('a') as f:f.write('0...\nUpload dataset \'local/demo\' to HuggingFace Hub? [y/N] ')
            lines=tail.lines();self.assertEqual(len(lines),2)
            self.assertEqual(lines[0],'Recording episode 0...')
            self.assertEqual(tail.lines(),[])

    def test_ui_exit_does_not_discard_active_recording(self):
        with tempfile.TemporaryDirectory() as folder:
            window=Window.__new__(Window)
            window.session=Path(folder);window.progress=Progress();window.progress.recording=True
            window.error=Mock();window.button=Mock();window.note=Mock();window.exit_sent=False
            window.request_exit()
            self.assertFalse((Path(folder)/'ui_exit.request').exists())
            window.progress.recording=False
            window.request_exit()
            self.assertTrue((Path(folder)/'ui_exit.request').is_file())
            self.assertTrue(window.exit_sent)


class ConsoleTests(unittest.TestCase):
    def scenario(self,ui_exit=False,terminal_answer='y'):
        terminal=queue.Queue();output=io.StringIO()
        stdin=SimpleNamespace(readline=lambda:terminal.get(timeout=5))
        # This is only a stand-in for input()/finalize()/upload prompt. It
        # never imports the real collector or opens ROS/cameras/robot links.
        code=('print("READY",flush=True);print("State keys: [joint_positions]",flush=True);input();print("FINALIZED",flush=True);'
              'a=input("Upload dataset \'local/demo\' to HuggingFace Hub? [y/N] ");'
              'print("ANSWER="+a,flush=True)')
        with tempfile.TemporaryDirectory() as folder:
            child=subprocess.Popen([sys.executable,'-u','-c',code],stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1,start_new_session=True)
            bridge=CollectorConsole(child,Path(folder)/'collector.log',terminal_in=stdin,terminal_out=output)
            bridge.start()
            def wait_for(text):
                deadline=time.monotonic()+3
                while text not in output.getvalue():
                    self.assertLess(time.monotonic(),deadline,output.getvalue());time.sleep(.01)
            try:
                wait_for('READY')
                if ui_exit:bridge.request_finish(local_only=True)
                else:
                    terminal.put('\n');wait_for('[y/N]');terminal.put(terminal_answer+'\n')
                child.wait(timeout=3)
                terminal.put('')
                bridge.close();bridge.input_thread.join(timeout=1)
                self.assertEqual(child.returncode,0,output.getvalue())
                self.assertTrue(bridge.finish_requested.is_set())
                self.assertTrue(bridge.ready.is_set())
                self.assertIn('FINALIZED',output.getvalue())
                self.assertIn('ANSWER='+('n' if ui_exit else terminal_answer),output.getvalue())
                self.assertIn('FINALIZED',(Path(folder)/'collector.log').read_text())
            finally:
                if child.poll() is None:child.kill();child.wait()
        return output.getvalue()

    def test_ui_exit_uses_existing_enter_and_local_only_upload_answer(self):
        self.scenario(ui_exit=True)

    def test_terminal_enter_and_explicit_upload_choice_remain_unchanged(self):
        self.scenario(terminal_answer='y')

    def test_terminal_enter_and_default_no_upload_remain_unchanged(self):
        self.scenario(terminal_answer='')


if __name__=='__main__':unittest.main()
