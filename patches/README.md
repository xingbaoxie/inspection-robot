# ROSOrin 车端部署与补丁维护

本文记录 2026-12-17 在测试车 MentorPi 容器中的只读核验结果。换车、刷机或升级 ROS 后需重新核对。下文路径均在容器内，宿主机路径另行注明。

**不要在现车上依次重放全部补丁。** 当前管理端导航使用 Point1 B，车端已有 B 版目录。厂商工作区的源码与实际安装的导航库、相机驱动存在差异，直接重编并覆盖安装可能丢失修复。

## 文件与部署状态

| 文件 | 用途 | 现场核验结果 |
|---|---|---|
| [inspection-robot.service](systemd/inspection-robot.service) | 宿主机用户级 systemd 服务，负责在 MentorPi 中启停观察节点并传入运行环境 | 宿主机服务为 active。安装位置和配置见[工程说明](../README.md#车端部署与只读检查) |
| [factory-v7.patch](navigation/factory-v7.patch) | 将管理端接入原厂二维导航，调整启动检查、禁行区边距和单点导航行为树选择 | 功能已合入正式脚本。车端四个对应脚本与仓库版本的 SHA-256 一致。保留补丁用于追溯 A 版的输入 |
| [teb-point1-a.patch](navigation/teb-point1-a.patch) | 在 V7 基础上调整 TEB 线速度、角速度和角加速度限制，切换到独立的 A 版目录 | 车端保留 A 版，供生成 B 版使用。当前导航入口已指向 B 版 |
| [point1-b.patch](navigation/point1-b/point1-b.patch) | 调整定位、控制器、到点判定和行为树，加入反向大绕行检查 | 车端存在 B 版目录和路径检查插件。A、B 两份历史映射脚本的摘要分别与构建清单一致 |
| [worker.patch](nav2/worker.patch) | 修复代价地图转换线程空转、重复停止和 TEB 清理空指针问题 | 已安装的 TEB 库包含修复特征，厂商源码和已安装头文件仍为旧实现。核验时导航未运行，未复核本轮进程加载 |
| [aurora930-valid-points.patch](camera/aurora930-valid-points.patch) | 跳过无订阅者时的点云转换，复用缓冲区，按有效点数发布 XYZ 和彩色点云 | 运行中的相机程序与历史修复版摘要前缀一致，厂商源码仍旧。深度开启，点云发布关闭 |

## 重建原厂导航、Point1 A 和 Point1 B

历史演进顺序为 **原厂导航接入 V7 → Point1 A → Point1 B**。这条路径只用于恢复历史构建环境。日常更新正式脚本时，使用 [scripts](../scripts/) 中的合并版本，单独核对与车端的差异。

- **V7** 以 2026-12-16 当时的车端观察服务为基线，涉及 `observer.py`、`rosorin_mapping.py`、`rosorin_keepout.py`、`rosorin_single_goal.py`。不要再向现有正式脚本打此补丁。
- **A 版** 需要原厂 `navigation/config`、`navigation/launch` 和 V7 的 `rosorin_mapping.py` 副本。保留原厂目录，单独生成 `navigation-point1-a`。缺少历史输入时，先恢复匹配的快照。
- **B 版** 以指定 A 版为输入。当前 [mapping.py](../scripts/mapping.py) 指向 `/home/ubuntu/shared/inspection-robot/navigation/point1-b`。准备导航会检查启动文件、参数、行为树及 `lib/librosorin_route_check_bt_node.so`，缺失时会报 `FACTORY_NAV_MISSING`。

### B 版构建约束

1. 在匹配的 MentorPi、ROS 2 Humble 环境中使用构建目录副本。[compile.sh](navigation/point1-b/compile.sh) 将 [path_check.cpp](navigation/point1-b/path_check.cpp) 编译为同目录的 `librosorin_route_check_bt_node.so`。插件向行为树注册 `CheckRouteDetour`，检查规划路径是否先远离目标且绕行过大。它不承担碰撞检测。
2. [stage.sh](navigation/point1-b/stage.sh) 只用于首次生成 B 版。它要求目标目录不存在，先检查原厂 `checksums`，再复制 A 版配置、启动文件和观察服务目录中的映射脚本。**已有 B 版的车端不要重跑，也不要删除现有目录来绕过检查。**
3. 脚本实际读取 `/home/ubuntu/shared/rosorin-observer/rosorin_mapping.py`，不会自动选取历史副本 `rosorin_mapping.point1-a`。该路径仅适用于旧构建环境，当前业务入口位于 `inspection-robot/app/`。重建时在隔离环境准备原始 A 版输入，按 [before.sha](navigation/point1-b/before.sha) 和 [after.sha](navigation/point1-b/after.sha) 校验全部文件。校验失败就停止，不要改写清单或覆盖现车正式脚本。
4. 构建产物包括 `navigation-point1-b/` 和 `rosorin_mapping.point1-b`。暂存成功只说明文件及插件加载检查通过，正式脚本版本和现场导航仍需独立验收。

## 重编第三方组件

厂商工作区为 `/home/ubuntu/third_party_ros2/third_party_ws`。先备份现用可执行文件、动态库、配置及摘要。在匹配的源码副本中检查补丁能否干净应用，再用独立构建和安装目录验证。厂商升级后若已有等效修复，先核对差异，避免重复打补丁。

### Nav2 工作线程

- 在工作区的 `src/` 副本上应用工作线程补丁，涉及 `costmap_converter_interface.h` 和 `teb_local_planner_ros.cpp`。**两个包要一起重编**，确保 TEB 编译时使用修复后的头文件。仅替换转换器动态库可能保留旧的内联线程逻辑。
- 现场 B 版配置启用独立转换线程，频率 5 Hz。已安装 TEB 库的 `spinThread()` 可见常驻 `SingleThreadedExecutor`、`add_node` 和 `spin_once`。厂商源码仍调用 `spin_some`。核验时未启动导航。
- 保持原厂 `rclcpp_components/component_container_isolated`。工作线程补丁与组件容器独立，不能据此认定导航退出延迟已解决。
- 重编后先在隔离环境检查回调频率、重复启停和析构，再在现场准备导航时核对组件进程实际加载的两个库、生命周期日志及退出情况。

### Aurora930 相机

- 补丁基于 `src/deptrum-ros-driver-aurora930/` 下的 `src/ros2_device.cc`。在驱动源码副本中构建 `aurora930_node`，SDK 类型使用 `AURORA930`。本次现场的 `build/` 产物与运行程序 Build ID 不同，不能直接拿旧构建产物覆盖安装目录。
- 运行中的 `aurora930_node` 使用修复版程序。现场参数为 `depth_enable: true`、`point_cloud_enable: false`。本次未验证点云输出，也不能据此推断导航启用了深度避障。
- 重编后先核对运行程序路径与摘要、RGB 预览和深度流。若现场需要点云，再验证有无订阅者时的负载、有效点数、颜色字段和帧率，同时观察雷达及里程计是否稳定。

## 现场版本核对

以下命令在 MentorPi 内只读取安装文件及当前用户可访问的进程信息。没有对应进程时不会启动服务。

```bash
ws=/home/ubuntu/third_party_ros2/third_party_ws
sha256sum "$ws/install/teb_local_planner/lib/libteb_local_planner.so" \
          "$ws/install/costmap_converter/lib/libcostmap_converter.so"
for pid in $(pgrep -x aurora930_node); do
  readlink -f "/proc/$pid/exe"
  sha256sum "/proc/$pid/exe"
done
grep -hE '/lib(teb_local_planner|costmap_converter)\.so' /proc/[0-9]*/maps 2>/dev/null | awk '{print $NF}' | sort -u
```

2026-12-17 核验的 SHA-256 如下，仅用于识别当时版本。重新编译后的摘要可能不同。

| 对象 | SHA-256 |
|---|---|
| 已安装的 `libteb_local_planner.so` | `0c10d69b8aa02f966cc7e11fa4e7f984b6326eab196d842662d4a9b9dfd29734` |
| 已安装的 `libcostmap_converter.so` | `115ffd013ae3af338117c7b7af9bcf8187de83e0d9e7fe04199b118729e7de84` |
| 运行中的 `aurora930_node` | `5c678429c0992cc6d148d14d463fe31e72e2f3b0931d48b014932ab0580c00c1` |

发布前保留可回滚的上一版。现场由操作员在无巡检任务时核对定位、禁行区、导航准备与退出，再按现场流程验收避障和巡检。出现库加载失败、节点异常退出或传感器数据中断时，停止验收并恢复已验证版本。

## 已有 Point1 B 的目录迁移

在 MentorPi 内确认没有活动建图、导航或巡检任务，备份旧目录、服务及数据。已有 2026-12-16 的 B 版时，用 [迁移工具](../tools/relocate_point1_b.py) 从 `/home/ubuntu/shared/rosorin-original-20261216a/navigation-point1-b` 复制到 `/home/ubuntu/shared/inspection-robot/navigation/point1-b`。目标已存在时工具拒绝覆盖。它校验 8 个文件，仅替换 3 个 launch 文件与 nav2_params.yaml 中的 5 处绝对路径，保留旧树。无需重打补丁或重编插件。

切换观察服务前检查插件加载、两份行为树路径、当前地图摘要及禁行区启动模板。宿主机用 `systemctl --user status inspection-robot` 和 `journalctl --user -u inspection-robot -n 50` 检查服务与心跳。现场人员在管理端点击「准备导航」并完成定位后，在已加载 ROS 环境的 MentorPi 内只读检查。

```bash
source /home/ubuntu/ros2_ws/install/setup.bash
ros2 node list
ros2 topic hz /scan_raw
ros2 run tf2_ros tf2_echo map base_link
ros2 lifecycle get /bt_navigator
ros2 action info /navigate_to_pose
```

持续输出的命令用 Ctrl+C 结束。确认雷达持续更新、定位变换稳定、导航节点 active 且目标动作只有一个服务端。发现重复节点、地图错位、插件加载错误或 TF 缺失时，停止验收，不下发目标。若需回滚，先退出导航，确认无活动任务，停止新服务并备份切换后新增的数据，恢复匹配的脚本、数据、IMU 启动路径及旧服务配置，避免两套服务同时运行。
