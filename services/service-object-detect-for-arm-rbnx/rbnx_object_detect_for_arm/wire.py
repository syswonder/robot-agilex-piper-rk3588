"""Atlas RPC binding for manipulation. Contract IDs are fixed; instance IDs are configured."""

from __future__ import annotations

import asyncio
from datetime import timedelta
import json
import threading
import time
from pathlib import Path

from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
from robonix_api import ATLAS
import yaml


PREFIX = {
    "camera": "robonix/primitive/camera",
    "detector": "robonix/service/perception/object_detect",
    "planner": "robonix/service/perception/grasp_pose",
    "motion": "robonix/service/manipulation",
}


def dumps(data):
    return json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))


def load_yaml(path):
    with Path(path).open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected a mapping in {path}")
    return data


class AtlasClient:
    def __init__(self, provider, bindings):
        self.provider = provider
        self.bindings = bindings
        self.topic_lock = threading.Lock()
        self.topic_streams = {}

    def grpc_snapshot(self):
        import grpc
        from camera_pb2 import GetCameraImage_Request, GetCameraImage_Response
        from google.protobuf.json_format import MessageToDict

        contract = PREFIX["camera"] + "/snapshot"
        target = self.bindings["camera"]
        ATLAS.find_unique_capability(contract_id=contract, provider_id=target, transport="grpc")
        edge = ATLAS.connect_capability(consumer_id=self.provider.id, provider_id=target,
                                        contract_id=contract, transport="grpc")
        try:
            with grpc.insecure_channel(edge.endpoint, options=[
                ("grpc.max_receive_message_length", 33_000_000)
            ]) as channel:
                rpc = channel.unary_unary(
                    "/robonix.contracts.RobonixPrimitiveCameraSnapshot/GetCameraImage",
                    request_serializer=GetCameraImage_Request.SerializeToString,
                    response_deserializer=GetCameraImage_Response.FromString)
                image = rpc(GetCameraImage_Request(), timeout=5).image
                return MessageToDict(image, preserving_proto_field_name=True,
                                     always_print_fields_with_no_presence=True)
        finally:
            edge.close()

    def topic_snapshot(self, group, method, message_type):
        key = (group, method)
        if key not in self.topic_streams:
            with self.topic_lock:
                if key not in self.topic_streams:
                    from rosidl_runtime_py.convert import message_to_ordereddict

                    contract = f"{PREFIX[group]}/{method}"
                    cap = ATLAS.find_unique_capability(
                        contract_id=contract,
                        provider_id=self.bindings[group],
                        transport="ros2",
                    )
                    edge = self.provider.connect_capability(cap, contract, "ros2")
                    cache = {"message": None, "stamp": 0.0}

                    def on_message(message):
                        cache.update(
                            message=message_to_ordereddict(message),
                            stamp=time.monotonic(),
                        )

                    try:
                        sub = self.provider.create_subscription(
                            contract,
                            topic=edge.endpoint,
                            msg_type=message_type,
                            callback=on_message,
                            qos="best_effort",
                            declare=False,
                        )
                    except Exception:
                        edge.close()
                        raise
                    self.topic_streams[key] = (cache, edge, sub)
        cache = self.topic_streams[key][0]
        deadline = time.monotonic() + 2
        while cache["message"] is None and time.monotonic() < deadline:
            time.sleep(0.02)
        if cache["message"] is None or time.monotonic() - cache["stamp"] > 2:
            raise ValueError("STALE_FEEDBACK: standard device topic is stale")
        return cache["message"]

    def close(self):
        for _, edge, _ in self.topic_streams.values():
            edge.close()
        self.topic_streams.clear()

    async def _call(self, group, method, arguments):
        method = {("detector", "detect"): "detect_object", ("planner", "plan"): "grasp_request"}.get((group, method), method)
        target = self.bindings[group]
        contract = f"{PREFIX[group]}/{method}"
        cap = ATLAS.find_unique_capability(
            contract_id=contract, provider_id=target, transport="mcp"
        )
        # This call owns the edge lifetime. Avoid retaining closed edges in the provider.
        edge = ATLAS.connect_capability(
            consumer_id=self.provider.id,
            provider_id=cap.provider_id,
            contract_id=contract,
            transport="mcp",
        )
        try:
            timeout = timedelta(seconds=75)
            async with streamablehttp_client(
                edge.endpoint, timeout=timeout, sse_read_timeout=timeout
            ) as (read, write, _):
                async with ClientSession(
                    read, write, read_timeout_seconds=timeout
                ) as session:
                    await session.initialize()
                    reply = await session.call_tool(method, arguments)
            if reply.isError:
                raise RuntimeError(f"{contract}: MCP transport or handler error")
            response = reply.structuredContent
            if response is None:
                response = json.loads(
                    "".join(
                        item.text for item in reply.content if hasattr(item, "text")
                    )
                )
            if not response.get("ok", True):
                # Preserve machine-readable semantic codes across service hops.
                raise ValueError(response["message"])
            return (
                json.loads(response["result_json"])
                if "result_json" in response
                else response
            )
        finally:
            edge.close()

    def call(self, group, method, **arguments):
        return asyncio.run(self._call(group, method, arguments))

    def exchange(self, group, method, payload):
        return self.call(group, method, request_json=dumps(payload))


async def respond(response_type, fn, *args):
    try:
        result = await asyncio.to_thread(fn, *args)
        return response_type(ok=True, message="", result_json=dumps(result))
    except Exception as exc:
        return response_type(ok=False, message=str(exc), result_json="{}")
