"""Lifecycle and MCP transport for the Piper pick adapter.

Arm and gripper expose separate MCP endpoints because both have state_snapshot.
They share one hardware connection and one command lock in this process.
"""
import asyncio
import json
import os
from pathlib import Path
import socket
import threading
import time

from mcp.server.fastmcp import FastMCP
from mcp.server.transport_security import TransportSecuritySettings
from robonix_api import Primitive, Ok, Err
import uvicorn
from .pick_adapter import PiperPickAdapter

provider = Primitive(id=os.environ.get('RBNX_INSTANCE_NAME','piper_ctl'), namespace='robonix/primitive/arm',pkg_root=Path(__file__).resolve().parents[1])
security=TransportSecuritySettings(enable_dns_rebinding_protection=False)
arm_app=FastMCP('piper-arm',transport_security=security)
gripper_app=FastMCP('piper-gripper',transport_security=security)
provider.use_mcp_app(arm_app)
adapter=None
gripper_server=None
gripper_thread=None
gripper_socket=None
standard_server=None
feedback_publisher=None


def reply(fn,*args,**kwargs):
    try:
        if adapter is None: raise ValueError('DEVICE_NOT_READY: primitive is not initialized')
        result=fn(*args,**kwargs)
        return dict(ok=True,message='',result_json=json.dumps(result,allow_nan=False))
    except Exception as error:
        return dict(ok=False,message=str(error),result_json='{}')


@arm_app.tool()
def arm_capabilities() -> dict:
    return reply(lambda: adapter.arm_capabilities())


@arm_app.tool()
def state_snapshot() -> dict:
    return reply(lambda: adapter.state_snapshot())


@arm_app.tool()
def ensure_enabled() -> dict:
    return reply(lambda: adapter.ensure_enabled())


@arm_app.tool()
def stop_motion() -> dict:
    return reply(lambda: adapter.stop_motion())


def exchange(name):
    def call(request_json: str) -> dict:
        return reply(lambda: getattr(adapter,name)(json.loads(request_json)))
    call.__name__=name
    arm_app.tool()(call)


for method in ('check_pose','native_move_pose','native_move_joints','native_motion_status'):
    exchange(method)


@gripper_app.tool(name='state_snapshot')
def gripper_state_snapshot() -> dict:
    return reply(lambda: adapter.gripper_state())


@gripper_app.tool()
def info() -> dict:
    return reply(lambda: adapter.gripper_info())


@gripper_app.tool()
def grip(relative_speed: float=0.,relative_effort: float=0.,expected_object_width_valid: bool=False,expected_object_width_m: float=0.) -> dict:
    return reply(lambda: adapter.grip(relative_speed,relative_effort,expected_object_width_valid,expected_object_width_m))


@gripper_app.tool(name='open')
def gripper_open(relative_speed: float=0.) -> dict:
    return reply(lambda: adapter.open(relative_speed))


@provider.on_init
def init(config):
    global adapter
    try:
        adapter=PiperPickAdapter(config)
        return Ok()
    except Exception as error:
        return Err(str(error))


@provider.on_activate
def activate():
    global gripper_server,gripper_thread,gripper_socket,standard_server,feedback_publisher
    try:
        adapter.start()
        from .feedback_ros import FeedbackPublisher
        feedback_publisher = FeedbackPublisher(provider, adapter)
        from .standard_rpc import start as start_standard_rpc
        standard_server=start_standard_rpc(provider,adapter)
        gripper_socket=socket.socket(); gripper_socket.bind(('0.0.0.0',0)); gripper_socket.listen(128)
        port=gripper_socket.getsockname()[1]
        gripper_server=uvicorn.Server(uvicorn.Config(gripper_app.streamable_http_app(),log_level='warning'))
        gripper_thread=threading.Thread(target=lambda:gripper_server.run(sockets=[gripper_socket]),daemon=True)
        gripper_thread.start()
        deadline=time.monotonic()+5
        while not gripper_server.started and time.monotonic()<deadline: time.sleep(.02)
        if not gripper_server.started: raise RuntimeError('Gripper MCP server did not start')
        for app,ns,endpoint in ((arm_app,'arm',provider.mcp_endpoint),(gripper_app,'gripper',f'http://127.0.0.1:{port}/mcp')):
            for tool in asyncio.run(app.list_tools()):
                provider.declare_mcp(f'robonix/primitive/{ns}/{tool.name}',endpoint,input_schema_json=json.dumps(tool.inputSchema),description=f'Piper {ns} {tool.name}; SI units, measured feedback.')
        return Ok()
    except Exception as error:
        shutdown()
        return Err(str(error))


@provider.on_shutdown
@provider.on_deactivate
def shutdown():
    global feedback_publisher
    if feedback_publisher:
        feedback_publisher.close()
        feedback_publisher = None
    if standard_server: standard_server.stop(1).wait(timeout=2)
    if gripper_server: gripper_server.should_exit=True
    if gripper_thread: gripper_thread.join(timeout=2)
    if gripper_socket: gripper_socket.close()
    if adapter:
        if adapter.active:
            try: adapter.stop_motion()
            except Exception: pass
        adapter.close()
    return Ok()


if __name__=='__main__': provider.run()
