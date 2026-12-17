# robonix.service.object_detect_for_arm

从同一新鲜帧提取目标，输出带时间、相机、分辨率和标定版本的观测，以及有唯一 ID 的检测列表。支持 VLM、YOLO 和按部署阈值分割的颜色后端。

## 依赖与配置

通过 `camera_provider_id` 绑定相机。默认 `camera_protocol: standard` 消费 `robonix/primitive/camera/capture`（MCP）。参考实现：[Orbbec USB](https://github.com/syswonder/robot-dobot-nova2/tree/main/primitives/orbbec_camera)。平面部署也可用 `snapshot_grpc`（gRPC camera/snapshot）、`snapshot`（MCP camera/snapshot）或 `ros2`（camera/rgb），三者需配置 `optical_frame_id` 和与标定一致的 `camera_revision`。检测服务只读取工位中的 frame_id、calibration_path 和可选 calibrations，不需要准备位、机械臂或放置点。仅支持已校正图像；RGB-D 要求同一采集时刻的配准深度及外参。

组件版本 `0.3.0`。在机器人部署的 `service` 中配置实例名、来源和 [config](config.example.yaml)。字段说明见 [config.spec](config.spec)。相对路径从本体根目录解析；独立运行时设置 `ROBONIX_PICK_CONFIG_ROOT`。不把标定、工位、设备地址或密钥放入共享包。

```yaml
- name: object_detect_for_arm
  url: https://github.com/syswonder/service-object-detect-for-arm-rbnx
  branch: main
  # config: 参见 config.example.yaml
```

## 构建与调用

安装 Robonix CLI、uv 和 Python 3.11，在仓库根目录运行：

```bash
rbnx validate .
bash scripts/build.sh
```

构建只使用本包文件和已安装的 Robonix SDK。由本体的 `rbnx boot` 管理生命周期。接口见 [CAPABILITY.md](CAPABILITY.md)，机器可读定义见 [capabilities](capabilities)。

detect_object 输入 object_name、calibration、require_3d、not_before（Unix 秒）。返回 observation 及 detections；二维没有深度不等于定位到 Z=0。像素点按 x,y 展平，矩阵按行展平。bbox 是轴对齐框；flat_top 是四角；side_pair 是两点。orientation_ambiguous 表示不应把图像短边当作确定方向。verify 依据 tool_pose 与工具内偏移校验持物。

## 可切换的 YOLO / VLM 后端

`backend: vlm` 沿用原来的 VLM、提示词和 `.env`；不会加载 YOLO 模型或应用 `yolo_roi_px`。`backend: yolo` 按 `yolo_model_path` 加载模型。ONNX 模型使用可选 CPU ONNX Runtime（`requirements-yolo-onnx.txt`），`.pt` 等模型使用可选 Ultralytics（`requirements-yolo.txt`）。不自动下载权重，也不因失败切换后端。ONNX 支持包含 names/task 元数据、未内置 NMS 的 Ultralytics OBB 导出；不支持的布局会报错。

部署可配置 `yolo_imgsz: 1024`、`yolo_iou: 0.45`、`yolo_roi_px: [x0,y0,x1,y1]`。ROI 使用原图像素，空列表表示全图。预测框在返回标准 detection 前会加回 ROI 偏移；下游标定和 pick 接口不变。不能把裁剪局部像素直接送入标定。

换模型只需更换权重路径、匹配输入尺寸和类别别名；类别或相机坐标不写在通用服务代码里。中文描述通过 `yolo_class_aliases_json` 映射到模型英文类别名。多实例用 `selection` 明确配置；`unique` 遇到两个同类会拒绝，`rightmost/leftmost/largest/highest_confidence` 会确定性选择一个。
