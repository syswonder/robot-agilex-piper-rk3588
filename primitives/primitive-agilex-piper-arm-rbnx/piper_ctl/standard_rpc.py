"""Standard arm RPCs over the existing, serial-bound Piper hardware adapter."""
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import threading
import time
from uuid import uuid4

import grpc
from google.protobuf.json_format import MessageToDict, ParseDict


class StandardArm:
    def __init__(self, adapter):
        self.adapter = adapter
        self.instance = uuid4().hex
        self.revision = hashlib.sha256(Path(adapter.config['urdf_path']).read_bytes() +
            json.dumps(adapter.config, sort_keys=True).encode()).hexdigest()
        self.names = [f'joint{i}' for i in range(1, 7)]
        self.controlled_frame = adapter.config.get('controlled_frame_id', 'link6')
        self.requests = OrderedDict()
        self.lock = threading.RLock()

    def info(self, args):
        return dict(instance_id=self.instance, configuration_revision=self.revision,
            base_frame_id=self.adapter.frame, controlled_frame_id=self.controlled_frame,
            joint_names=self.names, lower_limits_rad=[q[0] for q in self.adapter.solver.joint_bounds],
            upper_limits_rad=[q[1] for q in self.adapter.solver.joint_bounds],
            operations=['move_pose','move_joints','solve_ik','stop','enable'],
            path_types=['CONTROLLER_PTP','CARTESIAN_LINEAR'], enable_policy='REQUIRED')

    def get_state(self, args):
        s = self.adapter.state_snapshot()
        source = 'EXTERNAL' if s['ctrl_mode'] in (0,1) else 'TEACHING' if s['ctrl_mode']==2 else 'UNKNOWN'
        return dict(state=dict(instance_id=self.instance, sampled_at_unix_s=s['sampled_at_unix_s'],
            control_source=source, drive_state='ENABLED' if s['enabled'] else 'DISABLED',
            motion_state='IDLE' if s['stationary'] else 'MOVING',
            fault_state='FAULT' if s['faults'] else 'CLEAR', faults=s['faults'],
            frame_id=self.adapter.frame, controlled_frame_id=self.controlled_frame,
            pose_valid=True, position_m=s['pose']['position_m'], quaternion_xyzw=s['pose']['quaternion_xyzw'],
            joint_names=self.names, positions_rad=s['joints_rad']))

    def enable(self, args):
        if args.get('enabled') is not True:
            raise ValueError('UNSUPPORTED: disabling through grasp RPC is not supported')
        self.adapter.ensure_enabled()
        return dict(confirmed=bool(self.adapter.state_snapshot()['ready']))

    def solve_ik(self, args):
        value={k:args[k] for k in ('frame_id','position_m','quaternion_xyzw')}
        try:
            joints=self.adapter._ik(value,self.adapter.state_snapshot()['joints_rad'])
        except ValueError as error:
            if str(error).startswith('UNREACHABLE_POSE:'):
                raise ValueError('NO_IK: '+str(error)) from error
            raise
        return dict(joint_names=self.names,positions_rad=joints.tolist())

    def move(self, action, args):
        request_id=args.get('request_id','')
        if not request_id or len(request_id)>128:
            raise ValueError('INVALID_REQUEST: a fresh request_id is required')
        fingerprint=json.dumps(args,sort_keys=True)
        with self.lock:
            if request_id in self.requests:
                old=self.requests[request_id]
                if old['fingerprint']!=fingerprint or old['action']!=action:
                    raise ValueError('REQUEST_ID_CONFLICT')
                status = self.status(action, {'request_id': request_id})
                return dict(accepted=True, **{key: status[key] for key in ('run_id', 'state', 'outcome')})
            if args.get('expected_instance_id')!=self.instance or args.get('expected_configuration_revision')!=self.revision:
                raise ValueError('CONFIG_CHANGED: arm identity or configuration differs')
            deadline=args.get('deadline_unix_s',0)
            if not isinstance(deadline,(float,int)) or not math.isfinite(deadline) or time.time()>=deadline:
                raise ValueError('DEADLINE_EXCEEDED: motion was not dispatched')
            if action=='move_pose':
                if args.get('controlled_frame_id')!=self.controlled_frame:
                    raise ValueError('FRAME_MISMATCH: controlled frame differs')
                path={'CONTROLLER_PTP':'free','CARTESIAN_LINEAR':'linear'}.get(args.get('path_type'))
                if path is None: raise ValueError('UNSUPPORTED: path_type')
                payload=dict(pose={k:args[k] for k in ('frame_id','position_m','quaternion_xyzw')},
                             path=path,speed_scale=args['speed_scale'],deadline_unix_s=deadline)
                result=self.adapter.native_move_pose(payload)
            else:
                names=args.get('joint_names',[])
                values=args.get('positions_rad',[])
                if len(names)!=6 or len(set(names))!=6 or set(names)!=set(self.names) or len(values)!=6:
                    raise ValueError('JOINT_SET_MISMATCH')
                by_name=dict(zip(names,values))
                result=self.adapter.native_move_joints(dict(joints_rad=[by_name[n] for n in self.names],speed_scale=args['speed_scale'],deadline_unix_s=deadline))
            self.requests[request_id]=dict(fingerprint=fingerprint,action=action,run_id=result['run_id'])
            # Retain request identities for the full provider lifetime. Eviction
            # could otherwise replay an old physical command after a reconnect.
            return dict(accepted=True,run_id=result['run_id'],state=result['state'],outcome='PENDING_RESULT')

    def status(self, action, args):
        with self.lock:
            selected=None
            for request_id,record in self.requests.items():
                if (args.get('run_id') and record['run_id']==args['run_id']) or (not args.get('run_id') and request_id==args.get('request_id')):
                    selected=(request_id,record); break
            if selected is None or selected[1]['action']!=action:
                return dict(known=False,run_id=args.get('run_id',''),request_id=args.get('request_id',''),state='UNKNOWN',outcome='INDETERMINATE')
            request_id,record=selected
            if args.get('request_id') and args['request_id']!=request_id:
                raise ValueError('REQUEST_ID_CONFLICT')
            raw=self.adapter.native_motion_status({'operation_id':record['run_id']})
            state=raw['state']
            outcome='PENDING_RESULT' if state in ('PENDING','RUNNING') else 'CONFIRMED' if state in ('SUCCEEDED','FAILED','CANCELED','TIMEOUT') else 'INDETERMINATE'
            return dict(known=True,run_id=record['run_id'],request_id=request_id,state=state,outcome=outcome,message=raw.get('message',''))

    def cancel(self, action, args):
        status=self.status(action,args)
        if not status['known']: return dict(accepted=False,stopped=False,state='UNKNOWN')
        if status['state'] in ('PENDING','RUNNING'):
            with self.lock:
                if self.adapter.active!=status['run_id']:
                    raise ValueError('OUTCOME_UNKNOWN: active motion identity differs')
                self.adapter.stop_motion()
        state=self.adapter.state_snapshot()
        return dict(accepted=True,stopped=state['stationary'],state=self.status(action,args)['state'])

    def stop(self, args):
        result=self.adapter.stop_motion()
        deadline=time.monotonic()+3
        while self.adapter.active and time.monotonic()<deadline: time.sleep(.02)
        stationary=self.adapter.state_snapshot()['stationary']
        return dict(accepted=True,stopped=bool(result['stopped'] and stationary),
                    stationary_confirmed=stationary,queue_cleared=self.adapter.active is None)

    def gripper_state(self, args):
        s=self.adapter.gripper_state()
        sec=int(s['sampled_at_unix_s']); ns=int((s['sampled_at_unix_s']-sec)*1e9)
        return dict(state=dict(opening_width_valid=s['opening_width_valid'],opening_width_m=s['opening_width_m'],
            grasp_state=s['grasp_state'], motion_state=1 if s['moving'] else 2,
            stamp=dict(sec=sec,nanosec=ns)),faults=s['faults'])


def start(provider, adapter):
    import piper_standard_pb2 as arm_pb2
    import piper_standard_pb2 as gripper_pb2
    component=StandardArm(adapter)
    server=grpc.server(ThreadPoolExecutor(max_workers=8))
    bindings=[]
    for method,kind in [('info','GetArmInfo'),('get_state','GetArmState'),('enable','Enable'),('solve_ik','SolveIK'),('stop','Stop'),('move_pose','MovePose'),('move_joints','MoveJoints')]:
        bindings.append(('arm',method,kind,arm_pb2))
    for action in ('move_pose','move_joints'):
        for suffix,kind in [('status','MotionStatus'),('cancel','CancelMotion')]:
            bindings.append(('arm',action+'/'+suffix,kind,arm_pb2))
    bindings.append(('gripper','get_state','GetGripperState',gripper_pb2))
    routes=[]
    for group,method,kind,module in bindings:
        request_type=getattr(module,kind+'_Request'); response_type=getattr(module,kind+'_Response')
        service='Robonix'+''.join(part.capitalize() for part in ('primitive/'+group+'/'+method).replace('/','_').split('_'))
        def handler(request,context,*,group=group,method=method,response_type=response_type):
            try:
                args=MessageToDict(request,preserving_proto_field_name=True,always_print_fields_with_no_presence=True)
                if group=='gripper': result=component.gripper_state(args)
                elif '/' in method:
                    action,suffix=method.split('/'); result=getattr(component,suffix)(action,args)
                elif method in ('move_pose','move_joints'): result=component.move(method,args)
                else: result=getattr(component,method)(args)
                return ParseDict({"ok":True,"message":"",**result},response_type())
            except Exception as error:
                return response_type(ok=False,message=str(error))
        server.add_generic_rpc_handlers((grpc.method_handlers_generic_handler('robonix.contracts.'+service,{
            kind:grpc.unary_unary_rpc_method_handler(handler,request_deserializer=request_type.FromString,response_serializer=response_type.SerializeToString)}),))
        routes.append((group,method,kind,service))
    port=server.add_insecure_port('0.0.0.0:0'); server.start()
    for group,method,kind,service in routes:
        provider.declare_grpc('robonix/primitive/'+group+'/'+method,'127.0.0.1:'+str(port),
            service_name='robonix.contracts.'+service,method='/robonix.contracts.'+service+'/'+kind,
            proto_file='piper_standard.proto',description='Standard Piper RPC; serial-bound hardware and measured feedback.')
    return server
