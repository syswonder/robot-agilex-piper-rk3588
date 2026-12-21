"""Piper standard pick contracts. SI values; measured arrival, independent jaws.

Pose IK is kept at the vendor primitive boundary and uses the deployment URDF.
The generic motion service receives only endpoint_only checks, no collision claim.
"""
from __future__ import annotations

from collections import OrderedDict
from copy import deepcopy
import math
import logging
from pathlib import Path
import threading
import time
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation
from .ik import PiperRoboarmIk, pose_matrix_from_xyz_quat


def vector(value, size, name):
    if not isinstance(value, (list, tuple)) or len(value) != size or any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError(f"INVALID_REQUEST: {name} requires {size} finite numbers")
    return np.asarray(value, float)


def _find_can_by_usb_serial(serial, net_root='/sys/class/net'):
    """Resolve one gs_usb CAN interface by its USB adapter serial number."""
    wanted = str(serial).strip()
    if not wanted:
        return None
    root = Path(net_root)
    matches = []
    for interface in root.iterdir():
        device = interface / 'device'
        if not device.exists():
            continue
        current = device.resolve()
        while current != current.parent:
            try:
                found = (current / 'serial').read_text().strip()
            except (OSError, UnicodeError):
                found = ''
            if found == wanted:
                matches.append(interface.name)
                break
            current = current.parent
    if len(matches) > 1:
        raise ValueError(f'AMBIGUOUS_USB_CAN: serial {wanted} maps to {matches}')
    return matches[0] if matches else None


class PiperPickAdapter:
    def __init__(self, config, sdk=None):
        self.config = config
        self.frame = config.get('frame_id', 'arm/base_link')
        self.max_speed = float(config.get('maximum_speed_scale', 0.10))
        self.timeout = float(config.get('motion_timeout_s', 45))
        self.max_age = float(config.get('feedback_max_age_s', 0.5))
        self.width_max = float(config.get('max_gripper_width_m', 0.08))
        self.holding_min = float(config.get('holding_min_width_m', 0.005))
        self.holding_effort = float(config.get('holding_min_effort_nm', 0.10))
        self.solver = PiperRoboarmIk(config['urdf_path'])
        self.lower = vector(config['workspace_m']['min'], 3, 'workspace min')
        self.upper = vector(config['workspace_m']['max'], 3, 'workspace max')
        if np.any(self.lower >= self.upper) or not 0 < self.max_speed <= 1:
            raise ValueError('INVALID_CONFIG: workspace or speed')
        self.sdk = sdk
        self.lock = threading.RLock()
        self.sample_condition = threading.Condition(self.lock)
        self.operations = OrderedDict()
        self.active = None
        self.cancel = threading.Event()
        self.done = threading.Event()
        self.sample_thread = None
        self.motion_thread = None
        self.sample = None
        self.last_gripper_action = None
        self.gripper_command_at = 0.
        self.previous = None
        self.stationary_since = None
        self.gripper_still_since = None
        self.sampler_error = ''
        self.ik_cache = OrderedDict()
        self.ik_cache_lock = threading.Lock()

    def start(self):
        usb_serial = str(self.config.get('can_usb_serial', '')).strip()
        if usb_serial:
            interface = _find_can_by_usb_serial(usb_serial)
            if interface is None:
                raise ValueError(
                    f'USB_CAN_NOT_FOUND: adapter serial {usb_serial}; '
                    'refusing to connect to the configured fallback CAN port'
                )
            self.config['can_port'] = interface
        if self.sdk is None:
            from piper_sdk import C_PiperInterface_V2
            self.sdk = C_PiperInterface_V2(can_name=self.config['can_port'])
            # Never initialize/reconfigure/enable actuators at startup.
            self.sdk.ConnectPort(piper_init=False)
        self.done.clear()
        self.sample_thread = threading.Thread(target=self._sample_loop, daemon=True)
        self.sample_thread.start()
        deadline = time.monotonic() + float(self.config.get('sentinel_timeout_s', 10))
        while time.monotonic() < deadline:
            try:
                self.state_snapshot()
                return
            except ValueError:
                time.sleep(.05)
        self.close()
        raise ValueError('STALE_FEEDBACK: Piper CAN feedback unavailable: ' + self.sampler_error)

    @staticmethod
    def _stamp(message):
        stamp = float(message.time_stamp)
        if not math.isfinite(stamp) or not 0 <= time.time() - stamp <= .5:
            raise ValueError('STALE_FEEDBACK: missing/stale device CAN timestamp')
        return stamp

    def _sample_loop(self):
        while not self.done.is_set():
            try:
                self.sample_once()
                self.sampler_error = ''
            except Exception as error:
                self.sampler_error = str(error)
            self.done.wait(.05)

    def sample_once(self):
        joint = self.sdk.GetArmJointMsgs()
        status = self.sdk.GetArmStatus()
        motors = self.sdk.GetArmLowSpdInfoMsgs()
        grip = self.sdk.GetArmGripperMsgs()
        stamp = min(self._stamp(x) for x in (joint, status, motors, grip))
        j = joint.joint_state
        joints = np.radians([getattr(j, f'joint_{i}') / 1000 for i in range(1, 7)])
        g = grip.gripper_state
        width = abs(float(g.grippers_angle)) / 1e6
        effort = abs(float(g.grippers_effort)) / 1000
        s = status.arm_status
        faults = []
        if s.arm_status:
            faults.append(f'arm_status={s.arm_status}')
        if s.err_code:
            faults.append(f'err_code={s.err_code}')
        enabled_flags = [bool(getattr(motors, f'motor_{i}').foc_status.driver_enable_status) for i in range(1, 7)]
        for i in range(1, 7):
            foc = getattr(motors, f'motor_{i}').foc_status
            for name in ('voltage_too_low', 'motor_overheating', 'driver_overcurrent', 'driver_overheating', 'collision_status', 'driver_error_status', 'stall_status'):
                if getattr(foc, name, False):
                    faults.append(f'joint{i}:{name}')
        gripper_faults = [name for name in ('voltage_too_low','motor_overheating','driver_overcurrent','driver_overheating','sensor_status','driver_error_status') if getattr(g.foc_status, name, False)]
        now = time.monotonic()
        with self.lock:
            previous = self.previous
            distinct = previous is not None and stamp > previous['stamp']
            dt = max(stamp - previous['stamp'], .001) if previous else .001
            still = distinct and np.max(abs(joints - previous['joints'])) / dt < .02 and s.motion_status == 0
            grip_still = distinct and abs(width - previous['width']) / dt < .002
            if distinct or previous is None:
                self.stationary_since = (self.stationary_since or now) if still else None
                self.gripper_still_since = (self.gripper_still_since or now) if grip_still else None
                self.previous = dict(stamp=stamp, joints=joints, width=width)
            stationary = self.stationary_since is not None and now - self.stationary_since >= .2
            moving = self.gripper_still_since is None or now - self.gripper_still_since < .2
            transform = self.solver.chain.forward_kinematics(joints).matrix()
            p = dict(frame_id=self.frame, position_m=transform[:3,3].tolist(), quaternion_xyzw=Rotation.from_matrix(transform[:3,:3]).as_quat().tolist())
            self.sample = dict(joints_rad=joints.tolist(), pose=p, enabled=all(enabled_flags), ready=all(enabled_flags) and not faults and s.ctrl_mode in (0,1), stationary=stationary, faults=faults, ctrl_mode=s.ctrl_mode, sampled_at_unix_s=stamp,
                gripper=dict(holding=self._grasp_state(width, effort, moving, bool(g.foc_status.driver_enable_status)) == 2,
                    grasp_state=self._grasp_state(width, effort, moving, bool(g.foc_status.driver_enable_status)),
                    moving=moving, faults=gripper_faults, sampled_at_unix_s=stamp, opening_width_valid=True, opening_width_m=width, effort_nm=effort))
            self.sample_condition.notify_all()

    def _grasp_state(self, width, effort, moving, enabled):
        if moving or not enabled:
            return 0
        if width >= self.width_max - .003:
            return 1
        if self.last_gripper_action == 'CLOSE':
            if self.holding_min < width and effort >= self.holding_effort:
                return 2
            if width <= self.holding_min:
                return 1
        # After restart, a partly closed tool has no confirmed contact state.
        # Do not let the generic skill discard a carrying record on that basis.
        return 0

    def state_snapshot(self):
        with self.sample_condition:
            deadline = time.monotonic() + .25
            while True:
                age = float('inf') if self.sample is None else time.time() - self.sample['sampled_at_unix_s']
                if 0 <= age <= self.max_age:
                    return {k:deepcopy(v) for k,v in self.sample.items() if k != 'gripper'}
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    detail = self.sampler_error or 'feedback did not refresh within 250 ms'
                    raise ValueError(f'STALE_FEEDBACK: no fresh complete Piper sample: {detail}')
                self.sample_condition.wait(min(.05, remaining))

    def gripper_state(self):
        self.state_snapshot()
        with self.lock:
            return deepcopy(self.sample['gripper'])

    def arm_capabilities(self):
        return dict(frame_id=self.frame, native_pose_move=True, native_linear_move=True, native_joint_move=True, stop=True, execute_trajectory=False, ensure_enabled=True, check_level='endpoint_only', pose_implementation='vendor URDF IK; sampled linear waypoints')

    def ensure_enabled(self):
        state = self.state_snapshot()
        if state['faults'] or not state['stationary']:
            raise ValueError('DEVICE_NOT_READY: stationary, fault-free arm required')
        if state['ctrl_mode'] == 2:
            with self.lock:
                if self.active:
                    raise ValueError('BUSY: an arm move is active')
                state = self.state_snapshot()
                if state['faults'] or not state['stationary']:
                    raise ValueError('DEVICE_NOT_READY: stationary, fault-free arm required')
                # Switch mode only; no reset and no joint target is transmitted.
                self.sdk.ModeCtrl(0x01, 0x01, 10)
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                state = self.state_snapshot()
                if state['faults'] or not state['stationary']:
                    raise ValueError('DEVICE_NOT_READY: fault or movement while switching to CAN control')
                if state['ctrl_mode'] in (0, 1):
                    break
                time.sleep(.05)
            else:
                raise ValueError('CONTROL_MODE_TIMEOUT: Piper did not confirm joint CAN control')
        elif state['ctrl_mode'] not in (0, 1):
            raise ValueError(f'DEVICE_NOT_READY: unsupported Piper control mode {state["ctrl_mode"]}')
        with self.lock:
            state = self.state_snapshot()
            if state['faults'] or not state['stationary'] or state['ctrl_mode'] not in (0, 1):
                raise ValueError('DEVICE_NOT_READY: Piper readiness changed before enable')
            if not state['enabled']:
                self.sdk.EnableArm(7)
            return dict(enable_issued=not state['enabled'], ctrl_mode=state['ctrl_mode'])

    def _pose(self, value):
        if value['frame_id'] != self.frame:
            raise ValueError('INVALID_FRAME: expected '+self.frame)
        xyz = vector(value['position_m'],3,'position_m')
        q = vector(value['quaternion_xyzw'],4,'quaternion_xyzw')
        if abs(np.linalg.norm(q)-1) > .001 or np.any(xyz < self.lower) or np.any(xyz > self.upper):
            raise ValueError('INVALID_POSE: quaternion or workspace bounds')
        return pose_matrix_from_xyz_quat(xyz,q)

    def _ik(self, value, joints):
        target = self._pose(value)
        # The motion service checks an endpoint immediately before dispatch.
        # Reuse only an identical target AND measured seed, within this model's
        # lifetime. A changed starting configuration still requires a new solve.
        key = (target.tobytes(), np.asarray(joints, dtype=float).tobytes())
        with self.ik_cache_lock:
            cached = self.ik_cache.get(key)
            if cached is not None:
                self.ik_cache.move_to_end(key)
                return cached.copy()
        result = self.solver.solve_local_pose_matrix(target, joints)
        if result is None:
            result = self.solver.solve_pose_matrix(target, current_joints_rad=joints, init_joints_rad=joints, attempts=5, maxiter=100)
        actual = self.solver.chain.forward_kinematics(result.joints_rad).matrix()
        dp = np.linalg.norm(actual[:3,3]-target[:3,3])
        angle = Rotation.from_matrix(actual[:3,:3].T @ target[:3,:3]).magnitude()
        if not result.success or dp > .006 or angle > math.radians(5):
            raise ValueError(f'UNREACHABLE_POSE: IK error {dp:.4f} m, {math.degrees(angle):.1f} deg')
        with self.ik_cache_lock:
            self.ik_cache[key] = result.joints_rad.copy()
            self.ik_cache.move_to_end(key)
            while len(self.ik_cache) > 128:
                self.ik_cache.popitem(last=False)
        return result.joints_rad

    def check_pose(self, request):
        self._ik(request['pose'], self.state_snapshot()['joints_rad'])
        return dict(valid=True, check_level='endpoint_only')

    def _speed(self, value):
        if type(value) not in (float,int) or not math.isfinite(value) or not .01 <= value <= self.max_speed:
            raise ValueError('INVALID_REQUEST: speed_scale exceeds deployment limit')
        return max(1,round(value*100))

    def _ready(self):
        state=self.state_snapshot()
        if not state['ready'] or not state['enabled'] or state['faults']:
            raise ValueError('DEVICE_NOT_READY: '+str(state['faults']))
        return state

    def native_move_joints(self, request):
        target=vector(request['joints_rad'],6,'joints_rad')
        for value,(lower,upper) in zip(target,self.solver.joint_bounds):
            if not lower <= value <= upper:
                raise ValueError('JOINT_LIMIT: target outside limits')
        return self._start([target], request['speed_scale'], request.get('deadline_unix_s'))

    def native_move_pose(self, request):
        prepared_at = time.monotonic()
        speed=self._speed(request['speed_scale'])
        current=self._ready()
        start=deepcopy(current['pose']); target=request['pose']; self._pose(target)
        if request['path'] not in ('linear','free'):
            raise ValueError('INVALID_REQUEST: unsupported path')
        if request['path']=='linear':
            angle=(Rotation.from_quat(start['quaternion_xyzw']).inv()*Rotation.from_quat(target['quaternion_xyzw'])).magnitude()
            if angle > math.radians(5):
                raise ValueError('INVALID_REQUEST: linear grasp motion requires fixed orientation')
        count=max(1, math.ceil(np.linalg.norm(np.asarray(target['position_m'])-start['position_m'])/.005)) if request['path']=='linear' else 1
        joints=current['joints_rad']; route=[]
        for index in range(1,count+1):
            p=deepcopy(target)
            p['position_m']=(np.asarray(start['position_m'])+(np.asarray(target['position_m'])-start['position_m'])*index/count).tolist()
            joints=self._ik(p,joints); route.append(joints)
        logging.getLogger(__name__).info('Prepared %s motion: points=%d ik_prepare_ms=%.1f',
                                        request['path'], len(route), (time.monotonic()-prepared_at)*1000)
        return self._start(route, request['speed_scale'], request.get('deadline_unix_s'))

    def _start(self, route, speed_scale, deadline_unix_s=None):
        speed=self._speed(speed_scale)
        with self.lock:
            if deadline_unix_s is not None and time.time() >= deadline_unix_s:
                raise ValueError('DEADLINE_EXCEEDED: motion was not dispatched')
            state=self._ready()
            if not state['stationary'] or self.active:
                raise ValueError('BUSY: an arm move is active')
            run_id=uuid4().hex
            self.operations[run_id]=dict(run_id=run_id,state='RUNNING',message='')
            while len(self.operations)>128: self.operations.popitem(last=False)
            self.active=run_id; self.cancel.clear()
            self.motion_thread=threading.Thread(target=self._move,args=(run_id,route,speed),daemon=True)
            self.motion_thread.start()
            return deepcopy(self.operations[run_id])

    def _move(self, run_id, route, speed):
        started_at = time.monotonic()
        result=dict(state='SUCCEEDED',message='Measured joint arrival')
        deadline=time.monotonic()+self.timeout
        try:
            with self.lock:
                if self.cancel.is_set(): raise InterruptedError('Motion canceled')
                self._ready()
                # All points in this operation use the same mode and speed.
                self.sdk.MotionCtrl_2(0x01,0x01,speed)
            for index, target in enumerate(route):
                with self.lock:
                    if self.cancel.is_set(): raise InterruptedError('Motion canceled')
                    self._ready()
                    sent=time.time()
                    self.sdk.JointCtrl(*np.rint(np.degrees(target)*1000).astype(int).tolist())
                final_target = index == len(route) - 1
                # Native Piper position mode accepts a stream of target updates.
                # Do not force the arm to become stationary at every 5 mm IK
                # waypoint; doing so creates a visible stop/start oscillation.
                if not final_target:
                    deadline_next = time.monotonic() + 0.12
                    while time.monotonic() < deadline_next:
                        with self.sample_condition:
                            if self.cancel.is_set(): raise InterruptedError('Motion canceled')
                            self.sample_condition.wait(min(.02, max(0., deadline_next-time.monotonic())))
                            if self.cancel.is_set(): raise InterruptedError('Motion canceled')
                            state = self._ready()
                        if state['sampled_at_unix_s'] > sent + .02:
                            break
                    continue
                while True:
                    with self.sample_condition:
                        if self.cancel.is_set(): raise InterruptedError('Motion canceled')
                        state=self._ready()
                        if state['sampled_at_unix_s']>sent+.2 and state['stationary'] and max(abs(np.asarray(state['joints_rad'])-target))<=math.radians(.5):
                            break
                        if time.monotonic()>deadline: raise TimeoutError('Measured arrival timed out')
                        self.sample_condition.wait(min(.05, max(0., deadline-time.monotonic())))
        except InterruptedError as error:
            result=dict(state='CANCELED',message=str(error))
        except Exception as error:
            logging.getLogger(__name__).exception("Piper motion %s failed; issuing emergency stop", run_id)
            try: self.sdk.MotionCtrl_1(0x01,0,0)
            except Exception: pass
            result=dict(state='FAILED',message=str(error))
        finally:
            with self.lock:
                self.operations[run_id].update(result); self.active=None
            logging.getLogger(__name__).info('Motion complete: run_id=%s state=%s points=%d elapsed_ms=%.1f',
                run_id, result['state'], len(route), (time.monotonic()-started_at)*1000)

    def native_motion_status(self, request):
        with self.lock:
            return deepcopy(self.operations.get(request['operation_id'],dict(state='OUTCOME_UNKNOWN',message='Unknown motion ID')))

    def stop_motion(self):
        with self.lock:
            state = self.state_snapshot()
            if self.active is None and state['stationary']:
                # Confirm an already idle arm without latching emergency stop.
                return dict(stopped=True, pose=state['pose'], stop_issued=False)
            self.cancel.set()
            self.sample_condition.notify_all()
            self.sdk.MotionCtrl_1(0x01,0,0)
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            state=self.state_snapshot()
            if state['stationary']:
                return dict(stopped=True,pose=state['pose'])
            time.sleep(.05)
        return dict(stopped=False,pose=self.state_snapshot()['pose'])

    def gripper_info(self):
        return dict(grip_without_expected_object_width_supported=True, grip_with_expected_object_width_supported=True,
            grip_effort_configurable=True,grip_speed_configurable=False,open_speed_configurable=False,
            opening_width_range_valid=True,min_opening_width_m=0.,max_opening_width_m=self.width_max)

    def grip(self, relative_speed=0., relative_effort=0., expected_object_width_valid=False, expected_object_width_m=0.):
        if relative_speed != 0:
            raise ValueError('UNSUPPORTED: Piper gripper speed is not configurable')
        if type(relative_effort) not in (int,float) or not 0 <= relative_effort <= 1:
            raise ValueError('INVALID_REQUEST: relative effort')
        if expected_object_width_valid and not 0 < expected_object_width_m < self.width_max:
            raise ValueError('INVALID_REQUEST: expected width exceeds jaw range')
        with self.lock:
            self._ready(); self.gripper_state()
            self.sdk.GripperCtrl(0,round((relative_effort*3 if relative_effort else .7)*1000),0x01,0)
            self.last_gripper_action='CLOSE'; self.gripper_command_at=time.monotonic()
            # New feedback, not cached pre-command stationary feedback, must settle.
            self.gripper_still_since=None
        return dict(accepted=True)

    def open(self, relative_speed=0.):
        if relative_speed != 0: raise ValueError('UNSUPPORTED: Piper gripper speed is not configurable')
        with self.lock:
            self._ready(); self.gripper_state()
            self.sdk.GripperCtrl(round(self.width_max*1e6),700,0x01,0)
            self.last_gripper_action='OPEN'; self.gripper_command_at=time.monotonic(); self.gripper_still_since=None
        return dict(accepted=True)

    def close(self):
        self.done.set(); self.cancel.set()
        if self.sample_thread and self.sample_thread is not threading.current_thread(): self.sample_thread.join(timeout=1)
        if self.sdk is not None:
            self.sdk.DisconnectPort()
