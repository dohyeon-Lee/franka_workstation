import copy
from pathlib import Path
import sys
import tempfile
from unittest.mock import Mock,patch
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'gello_cali/src'))
from episode_flow import EpisodeFlow
from verification import JointState
from connection_status import write_wrist_camera_outcome


class Owner:
    def __init__(self):self.recording=False;self.events=[];self.logger=Mock();self.allow=True
    def get_logger(self):return self.logger
    def _start_episode(self):
        if self.allow:self.recording=True;self.events.append('record-start')
    def _finish_episode(self,success):self.recording=False;self.events.append(('record-end',success))


class Backend:
    def __init__(self,owner):self.events=owner.events
    def begin_collection_home(self,target):
        self.events.append('home-start');return dict(id=1,phase='holding')
    def advance_collection_home(self,task):return dict(id=1,phase='complete')
    def cancel_collection_home(self,task):self.events.append('home-cancel');return dict(id=1,phase='cancelled')


class FlowTests(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory();self.addCleanup(self.directory.cleanup)
        self.clock=[1.0]
        self.state=JointState(dict(topic_max_age_s=2,max_start_joint_error_rad=0.2),clock=lambda:self.clock[0])
        self.owner=Owner();self.backend=Backend(self.owner)
        self.flow=EpisodeFlow(self.owner,self.state,self.backend,[0]*7,self.directory.name,
            lambda:self.owner.events.append('toggle'),clock=lambda:self.clock[0])
        self.refresh(False);self.flow.tick()

    def refresh(self,enabled):
        self.state.receive('GELLO',[0]*7);self.state.receive('Franka',[0]*7);self.state.receive_enabled(enabled)

    def test_record_waits_for_j2(self):
        status = Path(self.directory.name)/'status.json'
        status.write_text('{"j2_pending":true}')
        self.flow._button('record')
        self.assertFalse(self.owner.recording)
        status.write_text('{"j2_pending":false}')
        self.flow._button('record')
        self.assertTrue(self.owner.recording)

    def start(self):
        self.flow.button('record',True);self.flow.tick()
        self.assertEqual(self.owner.events,['record-start','toggle'])
        self.clock[0]+=0.05;self.refresh(True);self.flow.tick()
        self.assertEqual(self.flow.phase,'following')

    def end(self,key,outcome):
        self.clock[0]+=0.4
        self.flow.button(key,True)
        self.clock[0]+=0.1;self.flow.tick()
        self.assertFalse(self.owner.recording)
        self.assertEqual(self.owner.events[-2:],[('record-end',outcome),'toggle'])
        self.assertNotIn('home-start',self.owner.events)
        self.clock[0]+=0.05;self.refresh(False);self.flow.tick()
        self.assertEqual(self.owner.events[-1],'home-start')
        self.flow.tick();self.assertEqual(self.flow.phase,'ready')

    def test_record_starts_capture_before_following_and_success_ends_then_home(self):
        self.start();self.end('success',True)

    def test_failed_ends_following_and_returns_home(self):
        self.start();self.end('failed',False)

    def test_record_off_is_failure_and_returns_home(self):
        self.start();self.end('record',False)

    def test_success_or_failure_while_idle_never_starts_recording(self):
        self.flow.button('success',True);self.clock[0]+=0.1;self.flow.tick()
        self.flow.button('failed',True);self.clock[0]+=0.1;self.flow.tick()
        self.assertFalse(self.owner.recording);self.assertEqual(self.owner.events,[])

    def test_alignment_or_full_queue_prevents_following(self):
        self.state.receive('GELLO',[1.0]*7)
        self.flow.button('record',True);self.flow.tick();self.assertEqual(self.owner.events,[])
        self.clock[0]+=0.5;self.refresh(False);self.owner.allow=False
        self.flow.button('record',True);self.flow.tick();self.assertEqual(self.owner.events,[])

    def test_record_success_double_edge_starts_without_immediate_finish(self):
        self.flow.button('success',True);self.clock[0]+=0.01
        self.flow.button('record',True);self.flow.tick()
        self.clock[0]+=0.1;self.refresh(True);self.flow.tick()
        self.assertTrue(self.owner.recording)
        self.assertEqual(self.owner.events,['record-start','toggle'])

    def test_stale_input_stops_without_home_and_exit_cancels_home(self):
        self.start();self.clock[0]+=3;self.flow.tick()
        self.assertTrue(self.flow.closed);self.assertNotIn('home-start',self.owner.events)
        self.assertIn(('record-end',False),self.owner.events)

    def test_exit_during_home_cancels_and_never_restarts(self):
        self.start()
        self.clock[0]+=0.4;self.flow.button('record',True);self.flow.tick()
        self.refresh(False);self.flow.tick()
        self.assertEqual(self.flow.phase,'homing')
        self.flow.close(save_active=False);self.flow.tick()
        self.assertEqual(self.owner.events.count('home-start'),1)
        self.assertIn('home-cancel',self.owner.events)

    def test_wrist_usb_error_uses_success_default_and_stops_before_diagnosis(self):
        self.flow.wrist_camera_error_outcome='success';self.start();self.clock[0]+=3
        self.state.receive('GELLO',[0]*7)
        def evidence(*args):
            self.assertEqual(self.owner.events[-1],'toggle')
            return ['Wrist camera']
        with patch('episode_flow.recent_usb_disconnects',side_effect=evidence):self.flow.tick()
        self.assertIn(('record-end',True),self.owner.events)
        self.assertNotIn('home-start',self.owner.events)
        self.assertIn('Recording outcome is success',self.flow.error)

    def test_wrist_usb_error_respects_live_ui_failure_selection(self):
        self.flow.wrist_camera_error_outcome='success';self.start()
        write_wrist_camera_outcome(self.directory.name,'failure')
        self.clock[0]+=3;self.state.receive('GELLO',[0]*7)
        with patch('episode_flow.recent_usb_disconnects',return_value=['Wrist camera']):self.flow.tick()
        self.assertIn(('record-end',False),self.owner.events)

    def test_external_camera_error_is_still_failure(self):
        self.flow.wrist_camera_error_outcome='success';self.start();self.clock[0]+=3
        with patch('episode_flow.recent_usb_disconnects',return_value=['External camera']):self.flow.tick()
        self.assertIn(('record-end',False),self.owner.events)

    def test_camera_error_does_not_relabel_an_explicit_failure_already_ended(self):
        self.flow.wrist_camera_error_outcome='success';self.start();self.end('failed',False)
        self.clock[0]+=3
        with patch('episode_flow.recent_usb_disconnects',return_value=['Wrist camera']):self.flow.tick()
        self.assertEqual([e for e in self.owner.events if isinstance(e,tuple)],[('record-end',False)])


if __name__=='__main__':unittest.main()
