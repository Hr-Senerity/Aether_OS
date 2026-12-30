# Airy → aether_mola_grid → Nav2 集成候选
适用于 Track、Airy 和实时建图。
默认 AETHER_TERRAIN_ENABLED=0、AETHER_TERRAIN_GRID=0。仅前者为 1 是旧观察模式。均为 1 后按原 Track 流程重新创建容器，启动有效身份的 Core 和原有实时 mola_grid 组。开关不代替启动地图组。不要同时启用文件地图服务器或加载冻结地图。回退两开关设 0，保留 YAML terrain_input: false，重建容器。测试使用新地图目录，避免把试验地图保存为正式地图。
## 验证
在 Jazzy 车端工作区按原流程重新构建 airy_ground_filter、aether_mola_grid 和 track_launch，加载新安装环境。启用 BUILD_TESTING 后可运行 colcon test --packages-select aether_mola_grid 并检查 colcon test-result --verbose。
以下隔离探针仅验证栅格，不启动导航和底盘。每个终端先加载同一安装环境，并执行 export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1，确认域内无其他系统。以下每行各用独立终端，最后一行从源码仓库根运行。
~~~bash
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id lidar_link
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id terrain_level
ros2 run aether_mola_grid aether_mola_grid --ros-args -p terrain_input:=true -p obstacle_topic:=/probe/risk -p traversable_topic:=/probe/free -p map_topic:=/probe/map -p map_root:=/tmp/terrain-grid-probe
python3 model/localization/aether_mola_grid/test/terrain_grid_probe.py
~~~
预期同格冲突为 100，缺路或空帧不清除，重见地面变 0，低处风险再标 100。之后退出所有探针和测试 TF，切回车端环境。保持车辆静止。
## 当前接线和验收边界
启用时 MOLA 输入不变。地图节点在实时建图状态下按时间戳配对 /perception/traversable_points（26 字节）和 /perception/grid_marks（XYZIRT 后追加 uint8 grid_role，0 地形风险、1 普通物体、2 仅辅助确认短缺口）。外部通用 /perception/obstacle_points 保持原格式。地图中普通物体只有直接可通行证据，或近侧地面和远侧同高支持跨越最多 3 个 5 cm 空格时才清除。辅助点本身不写空闲。搜索两端支持时，遇到本帧占据格立即停止，禁止跨过障碍物补空。无回波不代表通行。
Track 的 navigation.launch.py 在两个开关均开启时重写全局和局部 ObstacleLayer。/perception/nav_marks 只标记，/perception/nav_clear 只清除。分割区内使用已判通行的地面和坡面，以及短缺口两端有平地支持的回波清除。侧方分割区外的连续坡面须通过拟合残差、坡度和原点高度检查，点高超过同格最低回波 2 cm 时标记障碍。区外仍保留近零高回波清障。标记和清障同时存在时，按帧时间查找雷达原点，屏蔽同方向风险点后方的清障射线。此时缺失 TF 会发布空清障帧。角度离散近似不能代替实车遮挡验证。边缘盲区和坡后仍可能留痕，使用前检查 TF 与安装高度。地图高度门限保持宽松，以兼容地图原点高程差。不要另行把未分割的整云加回 marking。关闭时使用原 Nav2 配置。
在隔离域验证平地、约 10° 坡面、箱子放入移走、三格地面缺口、单侧支持、高处回波、侧方连续坡条及侧坡竖箱。同步看 /map、/local_costmap/costmap 和 /global_costmap/costmap。未知格和地图外的位置单独记录。单个采样格不代表整幅地图。启动无数据或持续丢帧、TF 异常时停止试验。侧方稀疏、遮挡、运动时间差与真实负载仍需车端复核。仅供教学集成验证，不能据此放行自动行驶。

## 坡面清障回归

在一次性断网 Jazzy 容器内加载已构建的工作区，安装 nav2_costmap_2d 和 ros2cli 工具，从仓库根执行以下命令。脚本启动独立的 Nav2 ObstacleLayer、静态 TF 和分割节点，发布合成点云。不得连接运行中的机器人。

~~~bash
bash model/perception/airy_ground_filter/test/nav_slope_probe.sh
~~~

平地、正前方上下坡、侧方上下坡和横坡均检查空场、箱子与地面同时可见、箱子遮挡下方地面、移箱四个阶段。目标格应为 0、100、100、0，同时核对两路点云。此项不覆盖动态 TF、完整导航栈、全局静态层或实车行为。
