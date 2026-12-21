import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from connection_status import timeout_message,recent_usb_disconnects,session_failure,read_wrist_camera_outcome,write_wrist_camera_outcome


class ConnectionStatusTests(unittest.TestCase):
    def test_live_wrist_outcome_defaults_and_validates_file(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(read_wrist_camera_outcome(directory),'failure')
            write_wrist_camera_outcome(directory,'failure')
            self.assertEqual(read_wrist_camera_outcome(directory),'failure')
            (Path(directory)/'wrist_camera_outcome.json').write_text('{broken')
            self.assertEqual(read_wrist_camera_outcome(directory,'success'),'success')
            with self.assertRaises(ValueError):write_wrist_camera_outcome(directory,'invalid')

    def test_confirmed_usb_disconnect_identifies_camera(self):
        message=timeout_message({'GELLO':.05,'Franka':2.1,'enabled':2.1},2.,
                                {'wrist_left':2.2},['Wrist camera'])
        self.assertIn('Wrist camera USB disconnected',message)
        self.assertNotIn('GELLO joint updates stopped',message)

    def test_camera_stall_does_not_claim_usb_disconnect(self):
        message=timeout_message({'GELLO':.05,'enabled':2.1},2.,{'wrist_left':1.8})
        self.assertIn('Wrist camera video and robot state delayed',message)
        self.assertIn('USB disconnect unconfirmed',message)

    def test_gello_only_and_robot_only_are_distinct(self):
        self.assertIn('GELLO joint updates stopped',timeout_message({'GELLO':2.1,'Franka':.1},2.))
        self.assertIn('Robot state or following updates stopped',timeout_message({'GELLO':.1,'Franka':2.1},2.))
        self.assertIn('stopped together',timeout_message({'GELLO':2.1,'Franka':2.1},2.,{'wrist_left':2.1}))

    def test_only_matching_usb_ports_count_as_evidence(self):
        log='usb 2-9: USB disconnect, device number 1\nusb 2-5: USB disconnect, device number 3'
        with patch('connection_status.subprocess.run',return_value=SimpleNamespace(returncode=0,stdout=log)):
            self.assertEqual(recent_usb_disconnects({'2-5':'Wrist camera'},1),['Wrist camera'])
        with patch('connection_status.subprocess.run',return_value=SimpleNamespace(returncode=1,stdout=log)):
            self.assertEqual(recent_usb_disconnects({'2-5':'Wrist camera'},1),[])

    def test_supervisor_preserves_collector_error(self):
        with tempfile.TemporaryDirectory() as directory:
            (Path(directory)/'episode_flow.json').write_text(json.dumps({'error':'Wrist camera USB disconnected'}))
            self.assertEqual(session_failure(directory),'Wrist camera USB disconnected')


if __name__=='__main__':unittest.main()
