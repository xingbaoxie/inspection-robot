# 智能巡检平台 · ROSOrin 车端（`inspection-robot`）

本项目为 11.93 的 ROSOrin / MentorPi 小车提供平台适配器。底盘、雷达、IMU、Aurora 相机、SLAM 和 Nav2 由设备现有的 ROS 2 Humble 工作空间提供。本仓库读取遥测，对接现有建图与导航，执行平台巡检并回传照片和事件。

## 项目入口

| 路径 | 用途 |
| --- | --- |
| [观察节点](scripts/observer.py) | 心跳、实时地图、雷达、里程、IMU、RGB、电量和位姿 |
| [受管建图与导航](scripts/mapping.py) | 建图、地图保存与上传、导航会话 |
| [单点导航](scripts/single_goal.py)与[禁行区](scripts/keepout.py) | 现场 Nav2 目标、取消、失联保护和禁行过滤 |
| [巡检适配器](scripts/patrol.py) | 执行冻结路线、到点拍照和结果回传 |
| [共享 Python 包](src/inspection_robot_bridge/) | 校验路线与地图、持久化作业、云通信、照片及地图上传 |
| [观察节点服务](patches/systemd/inspection-robot.service) | 从 MentorPi 宿主机监督适配器 |
| [补丁与重建说明](patches/README.md) | 车端部署状态、版本依赖和重编译注意事项 |

## 车端部署与只读检查

本地受管导航以 Point1 B 为基线，使用原厂二维雷达、EKF 里程计、IMU、Navfn 和 RotationShim + TEB。部署前须确认基础驱动已运行，容器内已有完整的 `/home/ubuntu/shared/inspection-robot/navigation/point1-b`、行为树和路线检查插件。缺少依赖时拒绝加载，不回退到系统导航入口。旧版雷达避障实验记录见本地工作区的「历史导航调试归档/15_历史避障实验文档」，仅供追溯。

单点、巡检和返程使用 B 版默认行为树，可能触发清图、旋转和等待。平台检查里程计和雷达数据时效，结合 IMU 判断停稳，并在到点后复核定位和误差（0.10 m、0.35 rad）。这些检查不能替代独立的碰撞保护。带部署的导航会从冻结路线生成会话专用禁行区，普通地图直接加载 B 版。现场发布前须重新验收。

在 MentorPi 容器中使用 `ubuntu` 用户，先加载厂商 ROS 工作空间。在独立工作空间构建共享包，确认适配器进程所在的 Python 环境可以导入 `inspection_robot_bridge`、`rclpy`、`cv_bridge`、`cv2`、Pillow 和 PyYAML。

```bash
source /home/ubuntu/ros2_ws/install/setup.bash
colcon build --packages-select inspection_robot_bridge
source install/setup.bash
python3 src/inspection_robot_bridge/test/smoke_robot_platform_v1.py
```

将 `scripts/observer.py` 部署为 `/home/ubuntu/shared/inspection-robot/app/observer.py`。同目录配套脚本为 `mapping.py`、`patrol.py`、`start_localization.py`、`single_goal.py`、`fixed_path.py`、`route_plan.py`、`stage_map.py`、`keepout.py`、`keepout.launch.py` 和 `generate_keepout_mask.py`。IMU 补偿由厂商外设启动链加载 `app/imu_bias.py`。共享包 `inspection_robot_bridge/` 放在 `app/` 中或安装到已加载的工作空间。

车端根目录为 `/home/ubuntu/shared/inspection-robot`。令牌与启动配置放在 `config/`，`INSPECTION_ROBOT_MAPPING_DIR` 指向 `data/operations`，选中地图放在 `data/maps`，部署缓存默认使用 `data/deployments`。正式巡检若指定了 `INSPECTION_ROBOT_PATROL_STORE`，须迁移已有数据并继续使用该持久目录。切换前停止旧观察服务，不能同时运行两个实例。

在宿主机 `pi` 用户下，将 [inspection-robot.service](patches/systemd/inspection-robot.service) 放入 `~/.config/systemd/user/`，临时联调也可放入 `$XDG_RUNTIME_DIR/systemd/user/`。持久配置放在 `~/.config/inspection-robot/observer.env`，`$XDG_RUNTIME_DIR/inspection-robot.env` 可从现场覆盖。令牌文件须可由容器运行用户读取；设备令牌与现场作业令牌各自配置，实际值留在现场。

| 能力 | 环境变量 |
| --- | --- |
| 只读心跳和回环快照 | `INSPECTION_ROBOT_DEVICE_ID`、`INSPECTION_ROBOT_DEVICE_TOKEN_FILE`、`INSPECTION_ROBOT_HEARTBEAT_URL` |
| 建图与地图上传 | `INSPECTION_ROBOT_OPERATIONS_TOKEN_FILE`、`INSPECTION_ROBOT_MAPPING_DIR`、`INSPECTION_CLOUD_BASE_URL`、`INSPECTION_CLOUD_CA_FILE` |
| 无现成驱动时从冷启动建图 | `INSPECTION_ROBOT_BRINGUP_PROFILE` 指向已核对型号、雷达、相机、HOST、MASTER 的现场 JSON |
| 单点导航和失联保护 | `INSPECTION_ROBOT_SINGLE_GOAL_LINK_TIMEOUT_SEC` |
| 旧观察环境 | 仍设置 `INSPECTION_ROBOT_NAV_EVALUATION=1` 时阻止启动。现场需保持只观察时请保留原版服务和脚本 |
| 正式巡检与照片回传 | `INSPECTION_ROBOT_PATROL_ENABLED=true`、`INSPECTION_CLOUD_ENABLED=true`、持久目录 `INSPECTION_ROBOT_PATROL_STORE`，带拍照点时启用 `INSPECTION_IMAGE_UPLOAD_ENABLED=true` |

在现场空闲时停止已有的手工观察进程，再执行 `systemctl --user daemon-reload` 和 `systemctl --user start inspection-robot`。只读检查使用 `systemctl --user status inspection-robot` 和 `journalctl --user -u inspection-robot`。默认监听回环地址。局域网测试车使用 HTTP 直连：设置 `INSPECTION_ROBOT_PREVIEW_HOST=0.0.0.0` 以适应 DHCP 换址。此模式只允许本机 127.0.0.1 和心跳 URL 中的平台 IPv4 地址访问 18086，心跳 URL 须使用 IPv4 字面量。平台从认证心跳获取车端地址，无需在车端配置自身 IP。使用 HTTP 时，清除 `INSPECTION_ROBOT_PREVIEW_CERT`、`INSPECTION_ROBOT_PREVIEW_KEY` 和 `INSPECTION_CLOUD_CA_FILE`，启用 `INSPECTION_CLOUD_ALLOW_HTTP=1`。管理端读取车端 HTTP 18086，`INSPECTION_ROBOT_HEARTBEAT_URL` 与 `INSPECTION_CLOUD_BASE_URL` 指向车端可达的管理端 HTTP 入口。用 `/live` 核对里程、雷达、IMU、RGB 的更新时间，用 `/preview.jpg` 检查新画面，以平台收到的新心跳判断在线。厂商建图或导航可独立运行。

## 建图、导航与巡检

1. 建图前核对驱动和会话归属。已有厂商建图时可从网页保存并上传，地图经平台审核后供路线使用。平台结束作业只停止本会话持有的进程组。
2. 「建图管理 → 现场建图」先暂存所选地图，再加载导航。设备把 YAML、PGM 暂存在 `INSPECTION_ROBOT_MAPPING_DIR` 同级的 `maps/<assetId>/`；`selected.json` 记录资产 ID、文件名和摘要。地图摘要匹配且 map_server 就绪后，现场人员在自由区域核对并确认初始位姿，再检查 AMCL 和 TF。
3. 正式巡检绑定已发布的路线版本。现场人员在任务详情确认「一键启动巡检」后，管理端按需暂存地图并加载导航。带禁行区的路线须使用同一部署加载导航和过滤器。车端在自动定位前按需下载部署，直接启动已有导航时也会核对路线与地图。
4. 单点目标和取消都按 UUID 对账。心跳失联时由车端按配置取消原目标；是否停稳还需核对新鲜低速里程和现场状态。现场运动由操作员执行，同一时刻只使用一套控制入口。

### 一键启动与返航

- 初次定位时将小车静置在路线起点 0.6 米内。管理端需要远程启动、机器人管理和路线编辑权限。检查全程和返航通道，确认后保持页面可见。启动请求发出前取消准备可阻止后续发车，已提交的地图或定位操作可能继续。启动命令发出后使用任务控制，关闭页面无法停车。
- [起点匹配](scripts/start_localization.py)使用三帧车体坐标系雷达数据，在起点周围搜索位置与朝向。遇到重复结构、遮挡或匹配不稳定时不自动发车。检查位置及地图，必要时在路线规划中手动定位，然后重新确认。
- 车端复核 AMCL、TF、代价地图、导航状态和通信。导航会话和地图未变且定位仍有效时可以复用。自动定位的会话在发车前还会复核实时雷达。请勿在定位后搬动车辆。
- 路线启用 `return_to_start` 时，最后一个检查点完成后返回发布的 `start_pose`，包括起点朝向。到位校验通过后才上报完成。异常中止遵循路线的 `failure_policy`，取消和急停不会自动触发返航。

如需提前下载部署包，可手动运行 [部署包下载工具](tools/stage_deployment.py)。下载步骤只接收和校验文件，导航加载、定位和启动巡检分别在现场完成。

```bash
python3 tools/stage_deployment.py "$deployment_id" --store "$deployment_store"
```

路线正式发布使用 v3，坐标系为 `map`，位置用米、yaw 用弧度。地图 YAML、PGM、栅格尺寸、分辨率、原点和摘要须匹配；起点和目标位置在 `start_pose`、`targets[]` 中定义，`routes[].target_ids` 指定巡检顺序。在管理平台的路线规划页面选择地图，编辑起点、巡检点和禁行区后导出路线 JSON。使用[路线安全校验工具](tools/validate_route_safety.py)检查外廓与禁行边界时，用同一份路线地图和现场一致的 Nav2 参数。

```bash
python3 tools/validate_route_safety.py \
  --map map.yaml --route route.json --nav2-params nav2_params.yaml --report
```

现场核对全局、局部 costmap 使用同一会话的禁行过滤器，`rosorin_mask_server` 与 `rosorin_filter_info` 均为 active，再检查代价地图和车体外廓。静态几何报告只覆盖输入校验，避让和停车用现场运动结果验收。

## Point1 B 版本管理

[Point1 B 构建材料](patches/navigation/point1-b)用于从指定 A 版一次性生成 B 版。脚本要求 B 目录不存在，且输入包括原始 A 版 `rosorin_mapping.py`。已有 B 版的车端不要重跑 `stage.sh`。本地合并后的业务脚本单独校验，禁止用它替换历史补丁输入或更新 `before.sha`、`after.sha`。

## Nav2 组件容器

厂商导航入口和管理端 Point1 B 均使用 ROS 2 Humble 的 `rclcpp_components` 包提供的 `component_container_isolated`。启动文件按包名解析可执行文件，无需另外构建或复制组件容器。TEB 工作线程补丁独立保留。

在 MentorPi 中加载厂商工作空间后，可只读核对组件路径和执行权限。

```bash
source /home/ubuntu/ros2_ws/install/setup.bash
container="$(ros2 pkg prefix rclcpp_components)/lib/rclcpp_components/component_container_isolated"
test -x "$container" && readlink -f "$container"
```

现场预期路径为 `/opt/ros/humble/lib/rclcpp_components/component_container_isolated`。退出导航后需同时检查平台恢复空闲和 Launch 日志中的进程退出结果。若出现 `SIGKILL` 或退出码 `-9`，即使平台已返回空闲，也应记录为异常退出。

## 历史导航实验

旧版定位、IMU 补偿、TEB 跟踪和停车距离补丁及操作记录已移至本地工作区的「历史导航调试归档/03_历史导航参数补丁」。归档独立于 Git 仓库。现有工程保留原厂 V7、点 1 A 版和 B 版部署材料，B 版的构建依赖 A 版输入。

## 验证与协议

安装共享包以及 pytest、Pillow、PyYAML 后，从仓库根目录执行：

```bash
python3 -m pytest -q src/inspection_robot_bridge/test
python3 src/inspection_robot_bridge/test/smoke_robot_platform_v1.py
```

设备协议由[管理平台仓库](https://github.com/xingbaoxie/inspection-platform/blob/dev/docs/protocol/robot-platform-v1.md)统一维护。联调时请核对对应平台版本的 `docs/protocol/robot-platform-v1.md`，本仓库不再保存副本。
