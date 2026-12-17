# 人可读配置说明；运行时由本包校验。所有路径属于部署。
config:
  # 部署工位 YAML，必须由机器人部署提供；相对部署根目录解析。
  workcell_path: config/manipulation/workcell.yaml
  # 部署抓取 profile YAML；不从包目录寻找机器人私有配置。
  profiles_path: config/manipulation/grasp_profiles.yaml
  # 未传 profile_id 时使用的 profile 名称。
  default_profile_id: tabletop
