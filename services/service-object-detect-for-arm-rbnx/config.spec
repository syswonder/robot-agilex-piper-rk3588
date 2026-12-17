# 人可读配置说明；运行时由本包校验。所有路径属于部署。
config:
  # standard: camera/capture; planar RGB only: snapshot_grpc / snapshot / ros2.
  camera_protocol: standard
  # snapshot_grpc/snapshot/ros2: bind rectified image frame and deployment calibration revision.
  optical_frame_id: ""
  camera_revision: ""
  camera_provider_id: scene_camera
  # 部署工位 YAML，必须由机器人部署提供；相对部署根目录解析。
  workcell_path: config/manipulation/workcell.yaml
  # vlm / yolo / color；color 仅适合配置过颜色范围的目标。
  backend: vlm
  # 允许最大帧龄，秒，0.1～10；旧图像仍被拒绝。
  max_frame_age_s: 3.0
  # 采集进程与消费者的有界时钟偏差，秒，0～1；不会修改原始时间戳。
  clock_skew_tolerance_s: 0.5
  # 单次模型请求超时，秒；不自动重放失败请求。
  vlm_timeout_s: 30.0
  # 最低检测置信度，0～1。
  min_confidence: 0.5
  # 用户提供的权重路径；空值时 YOLO 不可用。
  yolo_model_path: ''
  # 目标描述到模型类别的 JSON 对象字符串。
  yolo_class_aliases_json: '{}'
  # YOLO only: multiple of 32; match exported ONNX input/training resolution.
  yolo_imgsz: 1024
  yolo_iou: 0.45
  # [] for full image, otherwise ORIGINAL-image [x0,y0,x1,y1]; restored before calibration.
  yolo_roi_px: []
  # unique / leftmost / rightmost / largest / highest_confidence。
  selection: unique
  # 可选：color_targets 是 aliases / hsv 阈值列表；vlm_bbox_only=true 强制只输出框。
  # 可选：vlm_base_url / vlm_api_key / vlm_model 可覆盖环境变量，凭据不要提交。
