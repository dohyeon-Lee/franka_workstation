import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from joint_transport import joint_profile,transport_environment


class JointTransportTests(unittest.TestCase):
    def test_profile_validation_and_exact_legacy_environment(self):
        self.assertEqual(joint_profile({}),'reliable')
        self.assertEqual(joint_profile({'transport':{'joint_profile':'best_effort'}}),'best_effort')
        with self.assertRaises(ValueError):joint_profile({'transport':{'joint_profile':'bad'}})
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(transport_environment('reliable',Path(folder)/'unused',{'PYTHONPATH':'before'}),
                             {'PYTHONPATH':'before'})
            self.assertFalse((Path(folder)/'unused').exists())

    def test_real_ros_endpoints_change_only_joint_qos_without_hardware(self):
        code='''import rclpy
from std_msgs.msg import Bool,Float64MultiArray
from rclpy.qos import ReliabilityPolicy
rclpy.init()
node=rclpy.create_node('franka_lab_joint_qos_test')
try:
    pub=node.create_publisher(Float64MultiArray,'/gello/joint_command',10)
    sub=node.create_subscription(Float64MultiArray,'/gello/joint_command',lambda msg:None,10)
    button=node.create_publisher(Bool,'/gello/switch/record',10)
    button_sub=node.create_subscription(Bool,'/gello/switch/record',lambda msg:None,10)
    for endpoint in [pub,sub]:
        assert endpoint.qos_profile.depth==1
        assert endpoint.qos_profile.reliability==ReliabilityPolicy.BEST_EFFORT
    for endpoint in [button,button_sub]:
        assert endpoint.qos_profile.depth==10
        assert endpoint.qos_profile.reliability==ReliabilityPolicy.RELIABLE
    pub.publish(Float64MultiArray(data=[0.0]*8))
    import time
    time.sleep(1.05)
    print('Joint endpoints BEST_EFFORT/1; buttons unchanged. Local test message only.')
finally:
    node.destroy_node();rclpy.shutdown()
'''
        with tempfile.TemporaryDirectory() as folder:
            env=transport_environment('best_effort',folder)
            env.update(ROS_DOMAIN_ID='187',ROS_LOCALHOST_ONLY='1')
            result=subprocess.run([sys.executable,'-B','-c',code],env=env,capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            self.assertIn('buttons unchanged',result.stdout)
            self.assertIn('[GELLO SOURCE HEALTH]',result.stderr)
            self.assertIn('"completed": 1',result.stderr)
