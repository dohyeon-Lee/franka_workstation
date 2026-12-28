"""Coordinate recording, following and HOME in the collector's ROS thread."""
import json
import math
from pathlib import Path
import sys
import time

from button_guard import ButtonGuard
from connection_status import LABELS, usb_camera_ports,recent_usb_disconnects,timeout_message,read_wrist_camera_outcome

ROOT=Path(__file__).resolve().parents[2]
REQUIRED={'get_joint_smoothing_status','set_joint_smoothing','set_joint_serialization',
          'begin_collection_home','advance_collection_home','cancel_collection_home'}


def require_backend(settings):
    import zerorpc
    client=zerorpc.Client(timeout=3,heartbeat=10)
    try:
        client.connect(settings['robot_home']['nuc_endpoint'])
        if not REQUIRED.issubset(client._zerorpc_list()):
            raise RuntimeError('Run the updated start_server.sh on the NUC.')
    finally:
        client.close()


class EpisodeFlow:
    def __init__(self,owner,state,client,target,folder,publish,clock=time.monotonic,
                 wrist_camera_error_outcome='failure'):
        self.owner,self.state,self.client=owner,state,client
        self.target,self.folder,self.publish=list(target),Path(folder),publish
        self.clock=clock
        self.wrist_camera_error_outcome=wrist_camera_error_outcome
        self.guard=ButtonGuard()
        self.phase='waiting'
        self.desired=False
        self.pending=None
        self.home=None
        self.error=''
        self.closed=False
        self.started_at=clock()
        self.started_wall=time.time()
        self.usb_ports=usb_camera_ports()
        self.folder.mkdir(parents=True,exist_ok=True)

    def _write(self):
        value=dict(phase=self.phase,error=self.error,following=self.state.enabled,
                   recording=self.owner.recording,home=self.home,wall_ns=time.time_ns(),
                   recorded_steps=len(getattr(self.owner,'episode_steps',[])))
        # Use the same collector state and limit as accept_button(), so UI
        # alignment reflects the actual start gate, not another subscriber.
        value['joint_alignment']=dict(fresh=self.state.fresh(),
            differences_rad=self.state.joint_difference() if all(
                name in self.state.latest for name in ('GELLO','Franka')) else [],
            limit_rad=self.state.cfg['max_start_joint_error_rad'],
            max_age_s=self.state.cfg['topic_max_age_s'],monotonic_ns=time.monotonic_ns())
        tracking=getattr(self.owner,'_tracking_status',None)
        if tracking is not None:value['tracking_error']=tracking
        if hasattr(self.owner,'_joint_profile'):value['gello_joint_profile']=self.owner._joint_profile
        path=self.folder/'episode_flow.json';temporary=path.with_suffix('.tmp')
        temporary.write_text(json.dumps(value,ensure_ascii=False)+'\n');temporary.replace(path)

    def button(self,key,value):
        if self.closed:return
        for key,_ in self.guard.receive(key,value,self.clock()):self._button(key)

    def _button(self,key):
        if key=='record':
            if self.phase=='ready':
                status_file = self.folder/'status.json'
                if status_file.exists() and json.loads(status_file.read_text()).get('j2_pending'):
                    self.owner.get_logger().warning('Align J2 at HOME and wait for J2 hold ON before Record.')
                    return
                if not self.state.accept_button(True):
                    self.owner.get_logger().warning('Align GELLO with Franka before pressing Record.')
                    return
                self.owner._start_episode()
                if self.owner.recording:
                    self.desired=True;self.phase='starting'
            elif self.phase=='following' and self.state.accept_button(True):
                self.finish(False)
        elif self.owner.recording and self.phase in ('starting','following'):
            self.finish(key=='success')

    def finish(self,success):
        # Freeze/enqueue the demo before any HOME request can be submitted.
        if self.owner.recording:self.owner._finish_episode(success)
        self.desired=False
        self.phase='stopping'

    def _drive_following(self):
        now=self.clock()
        if self.pending is not None:
            target,sent=self.pending
            received=self.state.latest.get('enabled',(None,-math.inf))[1]
            if self.state.enabled==target and received>=sent:
                self.pending=None
            elif now-sent>2:
                raise RuntimeError('No response to following change. HOME will not start.')
        if self.pending is None and self.state.enabled is not None and self.state.enabled!=self.desired:
            self.publish()
            self.pending=(self.desired,now)

    def tick(self):
        if self.closed:return
        try:
            for key,_ in self.guard.drain(self.clock()):self._button(key)
            if self.phase=='waiting':
                if self.state.fresh() and self.state.enabled is False:
                    self.state.ready=True;self.phase='ready'
                elif self.clock()-self.started_at>10:
                    raise RuntimeError('Timed out waiting for collection topics.')
            elif not self.state.fresh():
                now=self.clock()
                ages={name:now-self.state.latest.get(name,(None,-math.inf))[1]
                      for name in ('Franka','GELLO','enabled')}
                cameras={name:now-stamp for name,stamp in getattr(self.owner,'_camera_receipts',{}).items()}
                self._timeout_context=(ages,cameras)
                raise RuntimeError(timeout_message(ages,self.state.cfg['topic_max_age_s'],cameras))
            if self.phase!='waiting':self._drive_following()
            if self.phase=='starting' and self.pending is None and self.state.enabled is True:
                self.phase='following'
            elif self.phase=='stopping' and self.pending is None and self.state.enabled is False:
                self.home=self.client.begin_collection_home(self.target)
                self.phase='homing'
            elif self.phase=='homing':
                self.home=self.client.advance_collection_home(self.home['id'])
                if self.home['phase']=='complete':self.phase='ready'
                elif self.home['phase'] in ('error','cancelled'):
                    raise RuntimeError(self.home.get('error') or 'HOME interrupted.')
        except Exception as exc:
            self.error=str(exc)
            success=False
            # Send the existing stop/OFF request before consulting kernel logs.
            # This query runs only once on failure, never in normal capture.
            if hasattr(self,'_timeout_context'):
                self.desired=False
                try:self._drive_following()
                except Exception:pass
                ages,cameras=self._timeout_context
                disconnected=recent_usb_disconnects(self.usb_ports,max(self.started_wall,time.time()-8))
                self.error=timeout_message(ages,self.state.cfg['topic_max_age_s'],cameras,disconnected)
                if LABELS['wrist_left'] in disconnected:
                    selected=read_wrist_camera_outcome(self.folder,self.wrist_camera_error_outcome)
                    success=selected=='success'
                    if self.owner.recording:
                        self.error+=' Recording outcome is '+('success' if success else 'failure')+' (UI selection).'
            self.close(success_if_recording=success)
            self.owner.get_logger().error(self.error)
        self._write()

    def close(self,save_active=True,success_if_recording=False):
        if self.closed:return
        self.closed=True
        self.state.ready=False
        try:
            if self.owner.recording and save_active:self.owner._finish_episode(success_if_recording)
            if self.home is not None and self.home.get('phase') not in ('complete','cancelled','error'):
                self.home=self.client.cancel_collection_home(self.home['id'])
            self.desired=False
            self._drive_following()
        except Exception as exc:
            self.error=self.error or str(exc)
        self.phase='error' if self.error else 'closed'
        self._write()


def episode_collector_class(base_class,settings,folder,client_factory=None,wrist_camera_error_outcome='failure'):
    sys.path.insert(0,str(ROOT/'gello_cali/src'))
    from joint_transport import joint_profile,joint_qos
    profile=joint_profile(settings)
    class EpisodeCollector(base_class):
        def create_subscription(self,msg_type,topic,callback,qos_profile,*args,**kwargs):
            # Includes the ORIGINAL recorder's action callback, constructed by
            # super().__init__, as well as the separate following monitor.
            if str(topic).lstrip('/')=='gello/joint_command' and msg_type.__name__=='Float64MultiArray':
                qos_profile=joint_qos(profile)
            if msg_type.__name__ in ('Image','CompressedImage') and '/camera/' in str(topic):
                original_callback=callback
                camera=str(topic).split('/camera/',1)[1].split('/',1)[0]
                def callback(msg):
                    self._camera_receipts[camera]=time.monotonic()
                    return original_callback(msg)
            return super().create_subscription(msg_type,topic,callback,qos_profile,*args,**kwargs)

        def __init__(self):
            self._camera_receipts={}
            super().__init__()
            import zerorpc
            from std_msgs.msg import Bool,Float64MultiArray
            sys.path.insert(0,str(ROOT/'gello_cali/src'))
            from verification import JointState,TOGGLE_TOPIC
            from joint_transport import joint_profile,joint_qos
            self._joint_profile=joint_profile(settings)
            self._flow_state=JointState(settings['verification'])
            self._flow_client=(client_factory or (lambda:zerorpc.Client(timeout=3,heartbeat=10)))()
            self._flow_client.connect(settings['robot_home']['nuc_endpoint'])
            status=self._flow_client.get_joint_smoothing_status()
            if not status.get('serialization_enabled'):self._flow_client.set_joint_serialization(True)
            if not status.get('enabled'):self._flow_client.set_joint_smoothing(True)
            status=self._flow_client.get_joint_smoothing_status()
            if not (status.get('serialization_enabled') and status.get('enabled')):
                raise RuntimeError('Could not verify serialization and smoothing settings.')
            self._flow_toggle=self.create_publisher(Bool,TOGGLE_TOPIC,10)
            self._flow=EpisodeFlow(self,self._flow_state,self._flow_client,
                settings['calibration']['reference_joints_rad'],folder,
                lambda:self._flow_toggle.publish(Bool(data=True)),
                wrist_camera_error_outcome=wrist_camera_error_outcome)
            self._tracking_status=dict(enabled=status.get('tracking_error_enabled',False),
                                       limit_rad=status.get('max_tracking_error_rad',0.0))
            for topic,cls,callback in [
                ('/gello/joint_command',Float64MultiArray,lambda msg:self._flow_state.receive('GELLO',msg.data)),
                ('/droid_ros/joint_positions',Float64MultiArray,lambda msg:self._flow_state.receive('Franka',msg.data)),
                ('/droid_ros/action_enabled',Bool,lambda msg:self._flow_state.receive_enabled(msg.data)),
                ('/gello/switch/record',Bool,lambda msg:self._flow.button('record',msg.data))]:
                qos=joint_qos(self._joint_profile) if topic=='/gello/joint_command' else 10
                self._topic_subscriptions.append(self.create_subscription(cls,topic,callback,qos))
            self._flow_timer=self.create_timer(0.05,self._flow_tick)

        def _start_episode(self):
            stamp=self.latest_action_stamp
            now=self.get_clock().now().nanoseconds/1e9
            if self.latest_action is None or stamp is None or not 0<=now-stamp<=settings['verification']['topic_max_age_s']:
                self.get_logger().error('Recording not started: No recent action. Check QoS and joint updates.')
                return
            return super()._start_episode()

        def _on_success_button(self,msg):
            if hasattr(self,'_flow'):self._flow.button('success',msg.data)

        def _on_failure_button(self,msg):
            if hasattr(self,'_flow'):self._flow.button('failed',msg.data)

        def _flow_tick(self):
            self._flow.tick()
            if self._flow.error:raise RuntimeError(self._flow.error)

        def stop_collection(self):
            if not hasattr(self,'_flow') or getattr(self,'_flow_stopped',False):return
            self._flow_stopped=True
            self._flow_timer.cancel()
            self.timer.cancel()
            self._flow.close(save_active=False)
            # Let the one outstanding OFF toggle be acknowledged; never send
            # another toggle while an earlier one could still be in flight.
            import rclpy
            deadline=time.monotonic()+1.5
            try:
                while rclpy.ok() and time.monotonic()<deadline:
                    self._flow._drive_following()
                    if self._flow_state.enabled is False and self._flow.pending is None:break
                    rclpy.spin_once(self,timeout_sec=0.03)
            except Exception as exc:
                self.get_logger().warning('Could not confirm following state on exit. '+str(exc))
            finally:
                self._flow_client.close()
                path=Path(folder)/'collection_stopped.json'
                path.write_text(json.dumps(dict(following=self._flow_state.enabled,error=self._flow.error))+'\n')

    return EpisodeCollector
