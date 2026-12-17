# robonix.service.object_detect_for_arm

从同一新鲜帧提取目标，输出带时间、相机、分辨率和标定版本的观测，以及有唯一 ID 的检测列表。支持 VLM、YOLO 和按部署阈值分割的颜色后端。

MCP 服务契约前缀：`robonix/service/perception/object_detect/`，版本 2。直接传递 IDL 字段，不使用 request_json。公共结果字段 ok、error_code、message；ok 表示调用成功，不代替运动完成证据。

| 方法 | 请求和结果 |
|---|---|
| `detect_object` | [DetectObject.srv](capabilities/lib/object_observation/srv/DetectObject.srv) |
| `verify` | [Verify.srv](capabilities/lib/object_observation/srv/Verify.srv) |

detect_object 输入 object_name、calibration、require_3d、not_before（Unix 秒）。返回 observation 及 detections；二维没有深度不等于定位到 Z=0。像素点按 x,y 展平，矩阵按行展平。bbox 是轴对齐框；flat_top 是四角；side_pair 是两点。orientation_ambiguous 表示不应把图像短边当作确定方向。verify 依据 tool_pose 与工具内偏移校验持物。

通过 `camera_provider_id` 绑定相机。默认 `camera_protocol: standard` 消费 `robonix/primitive/camera/capture`（MCP）。参考实现：[Orbbec USB](https://github.com/syswonder/robot-dobot-nova2/tree/main/primitives/orbbec_camera)。平面部署也可用 `snapshot`（MCP camera/snapshot）、`snapshot_grpc`（gRPC camera/snapshot）或 `ros2`（camera/rgb），三者需配置 `optical_frame_id` 和与标定一致的 `camera_revision`。仅支持已校正图像；RGB-D 要求同一采集时刻的配准深度及外参。

兼容入口 object_detect_for_arm/detect 仅供旧调用方读取，不用于新版技能。
