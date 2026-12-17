# 人可读配置说明；运行时由本包校验。所有路径属于部署。
config:
  arm_state_max_age_s: 2.0  # (0, 10] seconds; standard arm acquisition time
  motion_state_path: rbnx-boot/motion/requests.json
  # 提供标准 arm 能力的实例 ID。
  arm_provider_id: arm
  # 部署工位 YAML，必须由机器人部署提供；相对部署根目录解析。
  workcell_path: config/manipulation/workcell.yaml

# workcell_path points to deployment-owned named_poses and optional joint_tolerance_rad
# (default 0.00872664626 rad, range 0.00001..0.2). Named entries must reference
# ready or contain joints_rad; joint_names is optional.
