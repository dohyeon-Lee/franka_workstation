"""Offline-testable bounded evaluation motion; never sends a robot command."""
import numpy as np
from scipy.spatial.transform import Rotation

from src.motion import check_workspace, trajectory
from .projection import point_projection


class LoopMotion:
    def __init__(self, settings, runtime_config, result, enabled=None):
        self.settings = settings
        self.config = runtime_config
        self.result = result
        self.enabled = settings['motion']['enabled'] if enabled is None else enabled
        self.phase = 'waiting' if self.enabled and settings['motion']['auto_start'] else 'paused'
        self.phase_start = None
        self.cycle = 0
        self.centre = None
        self.targets = []
        self.index = -1
        self.path = None
        self.goal = None
        self.previous_schedule = 0
        self.next_due = 0
        self.last_command = None
        self.completed = False
        self.hold_requested = False

    def pause(self):
        if self.enabled and self.phase not in ['paused', 'complete']:
            self.phase = 'paused'
            self.hold_requested = True

    def resume(self, now):
        if self.enabled and not self.completed:
            self.phase = 'waiting'
            self.phase_start = now

    def prepare(self, packet):
        motion = self.settings['motion']
        G = np.asarray(packet['T_base_ee'], float)
        check_workspace(G, self.config)
        velocity = np.asarray(packet['joint_velocities'], float)
        if velocity.shape != (7,) or not np.isfinite(velocity).all() or np.max(np.abs(velocity)) > self.config['max_joint_speed_rad_s']:
            raise ValueError('Start evaluation from a stationary robot')
        centre = G.copy()
        centre[:3, 3] = motion['center_base_xyz_m']
        if np.linalg.norm(centre[:3,3]-G[:3,3]) > motion['max_initial_distance_m']:
            raise ValueError('Current pose is too far from eval centre; review centre/approach settings')
        if self.centre is None:
            self.centre = centre
            self.targets = []
            for axis in range(3):
                for sign in [1, -1]:
                    target = centre.copy()
                    target[axis,3] += sign*motion['translation_range_m'][axis]
                    self.targets.append(target)
            self.targets.append(centre.copy())
        else:
            centre = self.centre
        external = self.config['external_camera']
        item = packet['cameras'][external]
        for pose in [centre] + self.targets:
            check_workspace(pose, self.config, self.centre)
            if motion['require_visible_waypoints']:
                offset = self.settings['view']['tcp_offset_m']
                local = [0.,0.,0.] if offset is None else offset
                target_point = (pose @ np.r_[local,1.])[:3]
                p = point_projection(target_point, np.asarray(self.result['T_base_external']), item['K'], item['image_size'])
                margin = motion['image_margin_px']
                if (p['status'] != 'inside' or not margin <= p['uv'][0] < item['image_size'][0]-margin or
                    not margin <= p['uv'][1] < item['image_size'][1]-margin):
                    raise ValueError('An eval waypoint is outside external view; adjust YAML centre/range before motion')
        self.index = -1
        self.begin_segment(G, centre)
        self.phase = 'approach'

    def begin_segment(self, measured, target):
        self.path = iter(trajectory(measured, target, self.config))
        self.goal = target
        self.previous_schedule = 0
        self.next_due = 0

    def update(self, packet, now):
        if not self.enabled or self.phase in ['paused', 'complete']:
            return None
        if self.phase == 'waiting':
            if self.phase_start is None:
                self.phase_start = now
            if now-self.phase_start < self.settings['motion']['start_delay_s']:
                return None
            self.prepare(packet)
        measured = np.asarray(packet['T_base_ee'], float)
        check_workspace(measured, self.config, None if self.phase == 'approach' else self.centre)
        if self.phase == 'settling':
            distance = np.linalg.norm(measured[:3,3]-self.goal[:3,3])
            angle = np.rad2deg(Rotation.from_matrix(measured[:3,:3].T @ self.goal[:3,:3]).magnitude())
            if distance < self.config['motion']['arrival_translation_m'] and angle < self.config['motion']['arrival_rotation_deg']:
                if self.index == len(self.targets)-1:
                    self.cycle += 1
                    maximum = self.settings['motion']['max_cycles']
                    if maximum and self.cycle >= maximum:
                        self.phase = 'complete'
                        self.completed = True
                        self.hold_requested = True
                        return None
                    self.index = -1
                self.index += 1
                target = self.targets[self.index]
                self.begin_segment(measured, target)
                self.phase = 'repeat'
            elif now-self.phase_start > self.settings['motion']['settle_timeout_s']:
                raise ValueError(f'Eval arrival timed out: {distance*1000:.2f}mm / {angle:.2f}deg')
            else:
                return None
        if now < self.next_due:
            return None
        try:
            schedule, command = next(self.path)
        except StopIteration:
            self.phase = 'settling'
            self.phase_start = now
            return None
        distance = np.linalg.norm(command[:3,3]-measured[:3,3])
        angle = np.rad2deg(Rotation.from_matrix(command[:3,:3] @ measured[:3,:3].T).magnitude())
        if distance > self.config['motion']['tracking_translation_m'] or angle > self.config['motion']['tracking_rotation_deg']:
            raise ValueError('Eval robot tracking error exceeded its limit')
        # No catch-up bursts after a slow camera frame or a pause.
        self.next_due = now + schedule-self.previous_schedule
        self.previous_schedule = schedule
        self.last_command = command
        return command

    def status(self, now):
        if not self.enabled:
            return 'VIEW ONLY - NO ROBOT MOTION'
        if self.phase == 'waiting':
            start = now if self.phase_start is None else self.phase_start
            remaining = self.settings['motion']['start_delay_s'] - (now-start)
            return f'AUTO START in {max(0,remaining):.1f}s | SPACE: pause'
        if self.phase == 'paused':
            return 'PAUSED / holding current pose | SPACE: start'
        return f'{self.phase.upper()} | completed cycles {self.cycle} | waypoint {self.index+1}/{len(self.targets)}'
