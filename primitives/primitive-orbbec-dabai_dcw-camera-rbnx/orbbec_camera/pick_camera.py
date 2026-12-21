"""Fresh, timestamped Orbbec color snapshots for calibrated planar pick."""
from __future__ import annotations
import base64
import json
import os
from pathlib import Path
import threading
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from mcp.server.fastmcp import FastMCP
from mcp.server.transport_security import TransportSecuritySettings
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo


def snapshot_config(config):
    config = dict(config)
    filename = config.get('pick_intrinsics_path')
    if filename:
        filename = Path(filename)
        if not filename.is_absolute():
            root = os.environ.get('ROBONIX_PICK_CONFIG_ROOT')
            if not root:
                raise ValueError('INVALID_CONFIG: relative intrinsics require ROBONIX_PICK_CONFIG_ROOT')
            filename = Path(root) / filename
        calibration = json.loads(filename.read_text())
        if calibration.get('accepted') is not True:
            raise ValueError('CALIBRATION_NOT_ACCEPTED: validate the local calibration before calibrated capture')
        expected = [int(config.get('color_width', 1280)), int(config.get('color_height', 720))]
        if calibration.get('image_size') != expected:
            raise ValueError('CALIBRATION_MISMATCH: intrinsics resolution differs')
        config.update(pick_camera_matrix=calibration['camera_matrix'],
                      pick_dist_coeffs=calibration['dist_coeffs'], pick_camera_key=calibration['camera_key'])
    return config


class SnapshotNode(Node):
    def __init__(self, config):
        super().__init__('robonix_pick_camera_snapshot')
        config = snapshot_config(config)
        self.config=config; self.bridge=CvBridge(); self.lock=threading.Lock(); self.latest=None
        self.width=int(config.get('color_width',1280)); self.height=int(config.get('color_height',720))
        self.K=np.asarray(config['pick_camera_matrix'],float); self.D=np.asarray(config['pick_dist_coeffs'],float)
        if self.K.shape!=(3,3) or self.D.size<4 or not np.isfinite(self.K).all() or not np.isfinite(self.D).all():
            raise ValueError('INVALID_CONFIG: calibrated camera intrinsics required')
        self.maps=cv2.initUndistortRectifyMap(self.K,self.D,None,self.K,(self.width,self.height),cv2.CV_32FC1)
        name=config.get('camera_name','camera')
        self.create_subscription(Image,config.get('rgb_topic',f'/{name}/color/image_raw'),self.on_image,qos_profile_sensor_data)
        self.create_subscription(CameraInfo,config.get('camera_info_topic',f'/{name}/color/camera_info'),self.on_info,qos_profile_sensor_data)
        self.info=None

    def on_info(self,msg):
        with self.lock:
            if self.info is None: self.info=(msg.width,msg.height,list(msg.k),list(msg.d))

    def on_image(self,msg):
        try:
            if (msg.width,msg.height)!=(self.width,self.height): raise ValueError('CALIBRATION_MISMATCH: camera resolution changed')
            image=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            image=cv2.remap(image,*self.maps,cv2.INTER_LINEAR)
            ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,92])
            if not ok: raise ValueError('JPEG encoding failed')
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            if stamp<=0: raise ValueError('Camera image has no exposure timestamp')
            frame={'camera_key':self.config['pick_camera_key'],'frame_id':msg.header.frame_id or 'camera_color_optical_frame','mime_type':'image/jpeg','jpeg_base64':base64.b64encode(jpeg).decode(),'captured_at_unix_s':stamp,'image_size':[self.width,self.height]}
            with self.lock: self.latest=frame
        except Exception as error: self.get_logger().warning(str(error))

    def snapshot(self):
        with self.lock:
            frame=None if self.latest is None else dict(self.latest)
            info=self.info
        if frame is None: raise ValueError('STALE_FEEDBACK: no camera frame received')
        if info is not None and info[:2]!=(self.width,self.height): raise ValueError('CALIBRATION_MISMATCH: CameraInfo resolution differs')
        if info is not None and (not np.allclose(info[2],self.K.ravel(),atol=1.0) or not np.allclose(info[3],self.D[:len(info[3])],atol=.02) or np.any(np.abs(self.D[len(info[3]):])>.02)):
            raise ValueError('CALIBRATION_MISMATCH: CameraInfo intrinsics differ from accepted homography calibration')
        age=time.time()-frame['captured_at_unix_s']
        if not 0<=age<=float(self.config.get('pick_max_frame_age_s',2)):
            raise ValueError(f'STALE_FEEDBACK: camera frame age is {age:.3f}s')
        return {**frame,'age_s':age}


    def audit(self, frame):
        """Keep the actual exposure used for a detection, never every video frame."""
        directory = self.config.get('pick_audit_dir', '')
        if not directory:
            return
        root = Path(directory)
        root.mkdir(parents=True, exist_ok=True)
        name = str(int(frame['captured_at_unix_s'] * 1e9))
        image = root / (name + '.jpg')
        if not image.exists():
            image.write_bytes(base64.b64decode(frame['jpeg_base64']))
            metadata = {k: v for k, v in frame.items() if k != 'jpeg_base64'}
            metadata['sensor_id'] = self.config['serial_number']
            image.with_suffix('.json').write_text(json.dumps(metadata, indent=2))
            # Bounded local diagnostic history. Do not retain a video recording.
            for old in sorted(root.glob('*.jpg'))[:-100]:
                old.unlink(missing_ok=True)
                old.with_suffix('.json').unlink(missing_ok=True)


app=FastMCP('calibrated-camera',transport_security=TransportSecuritySettings(enable_dns_rebinding_protection=False))
_node=None
_executor=None
_spin_thread=None


@app.tool()
def calibrated_snapshot() -> dict:
    try: return dict(ok=True,message='',result_json=json.dumps(_node.snapshot(),allow_nan=False))
    except Exception as error: return dict(ok=False,message=str(error),result_json='{}')


@app.tool()
def snapshot() -> dict:
    data=_node.snapshot()
    return dict(data=data['jpeg_base64'],encoding='jpeg',width=data['image_size'][0],height=data['image_size'][1])


@app.tool()
def capture(require_depth: bool = False) -> dict:
    """Expose the same calibrated pixels through the standard camera contract."""
    try:
        if require_depth:
            raise ValueError('MISSING_CAPABILITY: this planar calibration has no exposure-time depth extrinsics')
        data=_node.snapshot()
        _node.audit(data)
        image=cv2.imdecode(np.frombuffer(base64.b64decode(data['jpeg_base64']),np.uint8),cv2.IMREAD_COLOR)
        if image is None: raise ValueError('INVALID_OBSERVATION: color decode failed')
        sec=int(data['captured_at_unix_s'])
        stamp={'sec':sec,'nanosec':int((data['captured_at_unix_s']-sec)*1e9)}
        header={'stamp':stamp,'frame_id':data['frame_id']}
        width,height=data['image_size']
        rgb=dict(header=header,width=width,height=height,encoding='bgr8',is_bigendian=0,
                 step=width*3,data=base64.b64encode(image.tobytes()).decode())
        k=_node.K
        info=dict(header=header,width=width,height=height,distortion_model='plumb_bob',
                  d=[0.]*5,k=k.ravel().tolist(),r=np.eye(3).ravel().tolist(),
                  p=np.column_stack((k,np.zeros(3))).ravel().tolist())
        return dict(ok=True,message='',sensor_id=str(_node.config['serial_number']),
                    sample_id=f"{data['camera_key']}:{data['captured_at_unix_s']}",
                    calibration_revision=data['camera_key'],timestamp_uncertainty_s=0.5,
                    age_s=time.time()-data['captured_at_unix_s'],images={'rgb':rgb},
                    camera_info=info,depth_valid=False)
    except Exception as error:
        return dict(ok=False,message=str(error))


def initialize(primitive, config):
    global _node, _executor, _spin_thread
    from rclpy.executors import SingleThreadedExecutor
    import rclpy
    if not rclpy.ok(): rclpy.init(args=None)
    _node=SnapshotNode(config)
    _executor=SingleThreadedExecutor(); _executor.add_node(_node)
    _spin_thread=threading.Thread(target=_executor.spin,daemon=True)
    _spin_thread.start()
    primitive.use_mcp_app(app)
    return _executor


def register(primitive):
    import asyncio
    for tool in asyncio.run(app.list_tools()):
        primitive.declare_mcp('robonix/primitive/camera/'+tool.name,primitive.mcp_endpoint,input_schema_json=json.dumps(tool.inputSchema),description='Fresh calibrated and undistorted Orbbec color snapshot with exposure time.')


def close(executor=None):
    global _node, _executor, _spin_thread
    if _executor is not None:
        _executor.shutdown(timeout_sec=1.0)
    if _node is not None:
        try:
            if _executor is not None: _executor.remove_node(_node)
        except Exception: pass
        _node.destroy_node(); _node=None
    if _spin_thread is not None and _spin_thread is not threading.current_thread():
        _spin_thread.join(timeout=1.0)
    _executor=None; _spin_thread=None
