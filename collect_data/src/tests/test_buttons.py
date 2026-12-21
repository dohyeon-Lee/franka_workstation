from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from button_guard import ButtonGuard


class ButtonGuardTests(unittest.TestCase):
    def test_success_first_then_record_does_not_start_recording(self):
        guard=ButtonGuard()
        self.assertEqual(guard.receive('success',True,1.0),[])
        self.assertEqual(guard.receive('record',True,1.019),[('record',True)])
        self.assertEqual(guard.drain(1.2),[])

    def test_record_first_suppresses_adjacent_success_and_failed(self):
        guard=ButtonGuard()
        guard.receive('record',True,1.0)
        guard.receive('success',True,1.001)
        guard.receive('failed',True,1.02)
        self.assertEqual(guard.drain(1.2),[])

    def test_separate_success_and_failure_still_pass(self):
        guard=ButtonGuard()
        guard.receive('record',True,1.0)
        guard.receive('success',True,1.2)
        self.assertEqual(guard.drain(1.25),[])
        self.assertEqual(guard.drain(1.3),[('success',True)])
        guard.receive('failed',True,1.5)
        self.assertEqual(guard.drain(1.6),[('failed',True)])


if __name__=='__main__':unittest.main()
