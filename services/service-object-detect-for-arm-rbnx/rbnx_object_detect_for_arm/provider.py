"""Package-local lifecycle entry; no sibling workspace imports."""

import asyncio
import importlib
import json
from pathlib import Path
from robonix_api import Err, Ok, Service
from .detector import ObjectDetectionForArm
from .wire import AtlasClient, respond

provider = Service(
    id="object_detect_for_arm",
    namespace="robonix/service/perception/object_detect_for_arm",
    pkg_root=Path(__file__).resolve().parents[1],
)
component = None
client = None


@provider.on_init
def initialize(config):
    global component, client
    try:
        bindings = {
            group: config[key]
            for group, key in {"camera": "camera_provider_id"}.items()
        }
        client = AtlasClient(provider, bindings)
        client.camera_protocol = config.get("camera_protocol", "standard")
        if client.camera_protocol not in ("standard", "snapshot", "snapshot_grpc", "ros2"):
            raise ValueError("INVALID_CONFIG: unsupported camera protocol")
        client.optical_frame_id = config.get("optical_frame_id", "")
        client.camera_revision = config.get("camera_revision", "")
        if client.camera_protocol in ("snapshot", "snapshot_grpc", "ros2"):
            if not all(isinstance(v, str) and v.strip() for v in
                       (client.optical_frame_id, client.camera_revision)):
                raise ValueError("INVALID_CONFIG: RGB requires optical_frame_id and camera_revision")
        component = ObjectDetectionForArm(config, client)
        return Ok()
    except Exception as error:
        return Err(str(error))


@provider.on_activate
def activate():
    return Ok() if component is not None else Err("Provider must be initialized")


@provider.on_shutdown
@provider.on_deactivate
def shutdown():
    if client is not None:
        client.close()
    return Ok()


def dispatch(tool, request):
    if component is None:
        raise RuntimeError("Provider must be initialized")
    handler = getattr(component, tool)
    return (
        handler(json.loads(request.request_json))
        if hasattr(request, "request_json")
        else handler()
    )


TOOLS = {
    "detect": (
        "Exchange",
        "Locate a described target in a fresh configured camera frame. object_description, calibration, require_3d, not_before. Read-only; no robot movement.",
    ),
    "verify": (
        "Exchange",
        "Read fresh visual holding/position evidence. Inputs include object_description and, for RGB-D, expected_position_m. Does not move or operate the tool.",
    ),
}


TYPES = {"detect_object":"DetectObject","verify":"Verify"}
CANONICAL = {"detect": "detect_object", "plan": "grasp_request"}


def register(tool, description):
    from .protocol import invoke
    method = CANONICAL.get(tool, tool)
    types = importlib.import_module("object_observation_mcp")
    response = getattr(types, TYPES[method] + "_Response")

    async def handler(request):
        try:
            result = await asyncio.to_thread(invoke, component, tool, request.to_dict())
            return response.from_dict({**result, "ok": True})
        except Exception as exc:
            code = str(exc).partition(":")[0]
            return response(ok=False, error_code=code if code.isupper() else "SERVICE_ERROR", message=str(exc))

    handler.__name__ = method
    handler.__annotations__ = {"request": getattr(types, TYPES[method] + "_Request"), "return": response}
    provider.mcp("robonix/service/perception/object_detect/" + method, description=description)(handler)

    if method != tool:
        legacy = importlib.import_module("pick_pilot_mcp")

        async def compat(request):
            return await respond(legacy.Exchange_Response, dispatch, tool, request)

        compat.__name__ = tool
        compat.__annotations__ = {"request": legacy.Exchange_Request, "return": legacy.Exchange_Response}
        provider.mcp("robonix/service/perception/object_detect_for_arm/" + tool, description=description)(compat)


for name, (_, description) in TOOLS.items():
    register(name, description)

if __name__ == "__main__":
    provider.run()
