from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'gello_cali/src'))
from episode_trimming import trim_collector_class
from episode_flow import EpisodeFlow
from verification import JointState
import tempfile


class Base:
    def __init__(self):
        self.recording=True;self.episode_id=0;self.episode_steps=list(range(100));self.saved=[];self.logger=Mock()
    def get_parameter(self,key):return SimpleNamespace(value={'fps':15.,'min_episode_steps':1}[key])
    def get_logger(self):return self.logger
    def _finish_episode(self,success):
        self.saved.append((list(self.episode_steps),success));self.episode_steps=[];self.recording=False


class TrimTests(unittest.TestCase):
    def test_success_and_failure_trim_before_serializer(self):
        for success in [True,False]:
            node=trim_collector_class(Base,3.)();node._finish_episode(success)
            self.assertEqual(node.saved,[(list(range(55)),success)])

    def test_error_close_uses_same_trim_once(self):
        node=trim_collector_class(Base,3.)()
        state=JointState({'topic_max_age_s':2.,'max_start_joint_error_rad':.2});state.enabled=False
        with tempfile.TemporaryDirectory() as folder:
            flow=EpisodeFlow(node,state,Mock(),[0]*7,folder,Mock());flow.close();flow.close()
        self.assertEqual(node.saved,[(list(range(55)),False)])

    def test_short_demo_is_dropped_and_ui_can_leave_recording(self):
        from ui import Progress
        node=trim_collector_class(Base,3.)();node.episode_steps=list(range(45));node._finish_episode(True)
        self.assertEqual(node.saved,[]);self.assertFalse(node.recording)
        progress=Progress();progress.recording=True;progress.feed(node.logger.warning.call_args[0][0])
        self.assertFalse(progress.recording);self.assertEqual(progress.total,0)

    def test_disabled_trim_keeps_all_frames(self):
        node=trim_collector_class(Base,0.)();node._finish_episode(True)
        self.assertEqual(len(node.saved[0][0]),100)


if __name__=='__main__':unittest.main()
