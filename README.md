# 智能巡检平台 · ROSOrin 车端

本项目为 11.93 的 ROSOrin / MentorPi 小车提供平台适配器。底盘、雷达、IMU、Aurora 相机、SLAM 和 Nav2 由设备现有的 ROS 2 Humble 工作空间提供。本仓库读取遥测，对接现有建图与导航，执行平台巡检并回传照片和事件。

## 项目入口

| 路径 | 用途 |
| --- | --- |
| [观察节点](scripts/rosorin_observer.py) | 心跳、实时地图、雷达、里程、IMU、RGB、电量和位姿 |
| [受管建图与导航](scripts/rosorin_mapping.py) | 建图、地图保存与上传、导航会话 |
| [单点导航](scripts/rosorin_single_goal.py)与[禁行区](scripts/rosorin_keepout.py) | 现场 Nav2 目标、取消、失联保护和禁行过滤 |
| [巡检适配器](scripts/rosorin_patrol.py) | 执行冻结路线、到点拍照和结果回传 |
| [共享 Python 包](src/ylhb_mobile_bridge/) | 校验路线与地图、持久化作业、云通信、照片及地图上传 |
| [观察节点服务](deploy/rosorin-observer.service) | 从 MentorPi 宿主机监督适配器 |
| [离线路线工具](tools/route_map_tool/route_map_tool.html) | 在浏览器中编辑路线和禁行区 |

## 车端部署与只读检查

在 MentorPi 容器中使用 `ubuntu` 用户，先加载厂商 ROS 工作空间。在独立工作空间构建共享包，确认适配器进程所在的 Python 环境可以导入 `ylhb_mobile_bridge`、`rclpy`、`cv_bridge`、`cv2`、Pillow 和 PyYAML。

```bash
source /home/ubuntu/ros2_ws/install/setup.bash
colcon build --packages-select ylhb_mobile_bridge
source install/setup.bash
python3 scripts/smoke_robot_platform_v1.py
```

将 `scripts/rosorin_observer.py` 部署为 `/home/ubuntu/shared/rosorin-observer/observer.py`。同时将 `rosorin_mapping.py`、`rosorin_patrol.py`、`rosorin_single_goal.py`、`rosorin_stage_map.py`、`rosorin_keepout.py`、`rosorin_keepout.launch.py` 和 `generate_keepout_mask.py` 放到同一目录。设备环境中的厂商驱动和 Nav2 由现场维护。

在宿主机 `pi` 用户下，将 [rosorin-observer.service](deploy/rosorin-observer.service) 放入 `~/.config/systemd/user/`，临时联调也可放入 `$XDG_RUNTIME_DIR/systemd/user/`。持久配置放在 `~/.config/rosorin/observer.env`，`$XDG_RUNTIME_DIR/rosorin-observer.env` 可从现场覆盖。令牌文件须可由容器运行用户读取；设备令牌与现场作业令牌各自配置，实际值留在现场。

| 能力 | 环境变量 |
| --- | --- |
| 只读心跳和回环快照 | `ROSORIN_DEVICE_ID`、`ROSORIN_DEVICE_TOKEN_FILE`、`ROSORIN_HEARTBEAT_URL` |
| 建图与地图上传 | `ROSORIN_OPERATIONS_TOKEN_FILE`、`ROSORIN_MAPPING_DIR`、`YLHB_CLOUD_BASE_URL`、`YLHB_CLOUD_CA_FILE` |
| 无现成驱动时从冷启动建图 | `ROSORIN_BRINGUP_PROFILE` 指向已核对型号、雷达、相机、HOST、MASTER 的现场 JSON |
| 单点导航和失联保护 | `ROSORIN_SINGLE_GOAL_LINK_TIMEOUT_SEC` |
| 正式巡检与照片回传 | `ROSORIN_PATROL_ENABLED=true`、`YLHB_CLOUD_ENABLED=true`、持久目录 `ROSORIN_PATROL_STORE`，带拍照点时启用 `YLHB_INSPECTION_IMAGE_UPLOAD_ENABLED=true` |

在现场空闲时停止已有的手工观察进程，再执行 `systemctl --user daemon-reload` 和 `systemctl --user start rosorin-observer`。只读检查使用 `systemctl --user status rosorin-observer` 和 `journalctl --user -u rosorin-observer`。默认监听回环地址。局域网测试车使用 HTTP 直连：设置 `ROSORIN_PREVIEW_HOST` 为车端局域网地址，清除 `ROSORIN_PREVIEW_CERT`、`ROSORIN_PREVIEW_KEY` 和 `YLHB_CLOUD_CA_FILE`，启用 `YLHB_CLOUD_ALLOW_HTTP=1`。管理端读取车端 HTTP 18086，`ROSORIN_HEARTBEAT_URL` 与 `YLHB_CLOUD_BASE_URL` 指向车端可达的管理端 HTTP 入口。用 `/live` 核对里程、雷达、IMU、RGB 的更新时间，用 `/preview.jpg` 检查新画面，以平台收到的新心跳判断在线。厂商建图或导航可独立运行。

## 建图、导航与巡检

1. 建图前核对驱动和会话归属。已有厂商建图时可从网页保存并上传，地图经平台审核后供路线使用。平台结束作业只停止本会话持有的进程组。
2. 「建图管理 → 现场建图」先暂存所选地图，再加载导航。设备把 YAML、PGM 暂存在 `ROSORIN_MAPPING_DIR` 同级的 `navigation/<assetId>/`；`selected.json` 记录资产 ID、文件名和摘要。地图摘要匹配且 map_server 就绪后，现场人员在自由区域核对并确认初始位姿，再检查 AMCL 和 TF。
3. 正式巡检绑定不可变的路线和部署 ID，车端收到 START 时按需下载。普通路线绑定所选地图，带禁行区的路线须使用同一部署加载导航和过滤器。平台允许受管任务后，再由现场人员在已定位、Nav2 就绪的条件下启动。
4. 单点目标和取消都按 UUID 对账。心跳失联时由车端按配置取消原目标；是否停稳还需核对新鲜低速里程和现场状态。现场运动由操作员执行，同一时刻只使用一套控制入口。

也可提前下载部署包。下载步骤只接收和校验文件，导航加载、定位和启动巡检分别在现场完成。

```bash
python3 scripts/rosorin_stage_deployment.py "$deployment_id" --store "$deployment_store"
```

路线正式发布使用 v3，坐标系为 `map`，位置用米、yaw 用弧度。地图 YAML、PGM、栅格尺寸、分辨率、原点和摘要须匹配；起点和目标位置在 `start_pose`、`targets[]` 中定义，`routes[].target_ids` 指定巡检顺序。离线工具打开对应 YAML、PGM 和路线 JSON，编辑起点、目标和禁行多边形后导出。需要检查外廓与禁行边界时，用同一份路线地图和现场一致的 Nav2 参数。

```bash
python3 scripts/validate_route_safety.py \
  --map map.yaml --route route.json --nav2-params nav2_params.yaml --report
```

现场核对全局、局部 costmap 使用同一会话的禁行过滤器，`rosorin_mask_server` 与 `rosorin_filter_info` 均为 active，再检查代价地图和车体外廓。静态几何报告只覆盖输入校验，避让和停车用现场运动结果验收。

## 11.93 的导航组件容器

11.93 的厂商导航入口配置使用 [导航组件容器](deploy/rosorin-nav2-container/CMakeLists.txt)。适用于当前 MentorPi 的 ROS 2 Humble、rclcpp_components 16.0.8 和启用 PhotoAtWaypoint 的配置。CMake 校验上游源码摘要，在 MentorPi 容器中从仓库根目录构建：

```bash
source /opt/ros/humble/setup.bash
cmake -S deploy/rosorin-nav2-container -B build/rosorin-nav2-container -DCMAKE_BUILD_TYPE=Release
cmake --build build/rosorin-nav2-container -j2
readelf -d build/rosorin-nav2-container/component_container_isolated | grep libphoto_at_waypoint.so
```

现场配置通过 `/home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py` 指向 `/home/ubuntu/shared/rosorin-observer/nav2-container-cfdb3b7/component_container_isolated`。只在导航空闲的部署窗口更换产物并保留原启动文件。静止验收核对地图摘要、Nav2 节点状态以及退出日志。需要回滚时，现场用备份的 `bringup.launch.py.original` 恢复厂商入口。厂商补丁随设备版本管理，发布前在现场核对兼容性。

## 验证与协议

安装共享包以及 pytest、Pillow、PyYAML 后，从仓库根目录执行：

```bash
python3 -m pytest -q src/ylhb_mobile_bridge/test
python3 scripts/smoke_robot_platform_v1.py
```

管理端与车端使用同一份[设备协议](docs/protocol/robot-platform-v1.md)。修改协议时从管理端仓库同步并检查两份文件一致。
