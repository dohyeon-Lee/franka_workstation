import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SRC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SRC))
sys.path.insert(0, str(SRC.parents[1]/'gello_cali/src'))
from gripper_signal import quantize, validate_config
from joint_transport import transport_environment

CONFIG = dict(enabled=True, open_threshold=0.05, close_threshold=0.95, middle_value=0.5)


class GripperSignalTests(unittest.TestCase):
    def test_endpoints_and_invalid_settings(self):
        validate_config(CONFIG)
        self.assertEqual([quantize(x, CONFIG) for x in [0, .05, .051, .4, .9, .949, .95, 1]],
                         [0, 0, .5, .5, .5, .5, 1, 1])
        with self.assertRaises(ValueError):
            quantize(float('nan'), CONFIG)
        for bad in [dict(CONFIG, middle_value=1), dict(CONFIG, close_threshold=.01)]:
            with self.assertRaises(ValueError):
                validate_config(bad)

    def test_robot_and_recorder_receive_same_transformed_action(self):
        # Isolated ROS domain: no NUC, GELLO, cameras, or physical commands.
        code = '''import time
import rclpy
from std_msgs.msg import Float64MultiArray, Bool
rclpy.init()
node=rclpy.create_node('gripper_signal_test')
robot=[];recorder=[]
pub=node.create_publisher(Float64MultiArray,'/gello/joint_command',10)
sub1=node.create_subscription(Float64MultiArray,'/gello/joint_command',lambda m:robot.append(list(m.data)),10)
sub2=node.create_subscription(Float64MultiArray,'/gello/joint_command',lambda m:recorder.append(list(m.data)),10)
other=node.create_publisher(Float64MultiArray,'/unrelated',10)
other_values=[]
sub3=node.create_subscription(Float64MultiArray,'/unrelated',lambda m:other_values.append(list(m.data)),10)
time.sleep(.3)
try:
 for raw,expected in [(0,0),(.05,0),(.06,.5),(.4,.5),(.94,.5),(.95,1),(1,1)]:
  arm=[.1,.2,.3,.4,.5,.6,.7]
  message=Float64MultiArray(data=arm+[raw])
  previous=len(robot)
  pub.publish(message)
  assert list(message.data)==arm+[raw], 'original message mutated'
  deadline=time.monotonic()+2
  while (len(robot)<=previous or len(recorder)<=previous) and time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.05)
  assert robot[-1]==recorder[-1]==arm+[expected], (robot,recorder)
 other.publish(Float64MultiArray(data=[.3]*8))
 deadline=time.monotonic()+2
 while not other_values and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
 assert other_values==[[.3]*8]
 print('Robot and recorder match; arm and unrelated messages unchanged')
finally:
 node.destroy_node();rclpy.shutdown()
'''
        for mode in ['reliable', 'best_effort']:
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as folder:
                env=transport_environment(mode, folder, gripper=CONFIG,
                    gripper_source=(SRC/'gripper_signal.py').read_text())
                env.update(ROS_DOMAIN_ID='188', ROS_LOCALHOST_ONLY='1')
                result=subprocess.run([sys.executable,'-B','-c',code],env=env,
                    capture_output=True,text=True,timeout=15)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                # ROS CLI output is captured by the package-prefix check.
                # Startup diagnostics must never contaminate that stdout.
                prefix=subprocess.run([sys.executable,'-B','-c','print("/expected/gello_driver")'],
                    env=env,capture_output=True,text=True,timeout=5)
                self.assertEqual(prefix.returncode,0,prefix.stderr)
                self.assertEqual(prefix.stdout,'/expected/gello_driver\n')
                self.assertIn('GELLO gripper:',prefix.stderr)


if __name__=='__main__':
    unittest.main()
