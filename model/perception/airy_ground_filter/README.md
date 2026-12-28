# Aether 地形感知适配包

基于 dev/robot_core 的 37e6a63，保留 airy_ground_filter 包名。仅启动 airy_align 和 airy_segment。已加入 robot_core 的构建清单。Track 默认关闭地形感知。在 Compose 解析环境中设置 `AETHER_TERRAIN_ENABLED=1` 后，带有效身份的 Track Core 会单独启动 filtered 观察进程，缺包时记录日志并跳过。该开关在启动时读取，容器环境变更需重新创建容器。未启用时也可在雷达与 Sensor Kit 就绪后手动启动，避免同时使用两种启动方式。不会切换导航输入。

## 输入及坐标系

- /lidar/points_filtered 和 /lidar/imu 使用 SensorDataQoS，要求 lidar_link。默认 input_mode:=filtered 消费已裁剪的点云及已完成轴校正的 SI IMU。不要同时启动旧版驱动、旧版对齐节点或再做车体裁剪。
- 过滤云要求 height=1，原始云允许多行及行末填充，输出统一压紧。输入记录要求小端紧凑 26 字节。x、y、z、intensity 为 float32，ring 为 uint16，timestamp 为偏移 18 的 float64。对齐只写前 12 字节，分类按整条记录复制。保留帧时间戳。
- 通过 TF 读取 base_link ← lidar_link。履带车地面高度按 base_link 零高设置。实车外参仅在 Sensor Kit 修正。默认静置时转入车体的加速度朝上，若现场出现方向异常先核实 IMU 校正链。
- terrain_level 与 base_link 共原点，Z 沿估计上方，X 沿车头在水平面的投影。对齐节点发布对应动态 TF。缺少外参或有效重力时抑制输出。
- 体素滤波会影响小目标密度。实车需重验 5 cm 路沿、坡脚和负障碍物，尤其注意低矮目标及盲区。台架历史数据未经过本次完整管线。

## 近场高密输入

独立验证时可选 `ros2 launch airy_ground_filter terrain.launch.py input_mode:=raw`。只订阅 /lidar/points_raw 或 /lidar/points_filtered 其中一路，两种模式都使用同一条 /lidar/imu。原始模式剔除非有限 XYZ，在 base_link 下使用 raw_box，随后调平。配置中的车身框仅对应 Track 的参考安装，请核对实际车型及外参。默认保留 2.5 m 内密度，远场使用 0.05 m 体素首点，水平半径与绝对高度限于 6.5 m。far_leaf_m 为 0 时关闭远场体素。切换输入需重启。过滤模式不会再次裁剪或降采样。

车载配置下，种子允许由相邻同坡度、外推至车体原点高度一致的网格建立。落差检测增加半格错位复核，双点格要求横向分离且高度相近，仍须满足四格连续及相邻带支持。稀疏回波不足以确认边缘时仍可能漏检。

## 输出

/perception/ 前缀下的 points_aligned 是分割输入。分类话题为 ground_points、ramp_points、down_points、steep_points、steep_down_points、step_points、drop_points、object_points 和 unknown_points。obstacle_points 汇总普通障碍、双向陡坡、台阶和落差实测点，也会保留有落差疑点的 UNKNOWN 风险点，其他 UNKNOWN 不自动加入。debug_points 属于可视化格式。slope_marker、risk_zone、grade_arrow 用于 RViz2。

落差实测点可能低于代价地图高度门限，且低面位置不等于跌落边缘。空云和未知区域不能视为可通行。禁止仅凭本次接口测试启用自动行驶。

/diagnostics 的独立条目 aether/terrain_perception 每 150 ms 报告一次处理状态，不代替 aether/lidar_pipeline。启动为 STARTING，时间戳推进且 ROI 有非 UNKNOWN 分类为 READY，全未知为 NOT_READY，连续空帧先 NOT_READY，第三帧起 EMPTY。1 秒无进展为 STALE。时间戳回退至少一秒后，连续三个递增样本重新建立进度基准。独立的 aether/terrain_align 报告 NO_CLOUD、NO_TF、NO_IMU 及 INVALID_LAYOUT 等状态。READY 不代表地形可通行。回放时可传 use_sim_time:=true 并提供 /clock，时间跳转时消费端也要重置 TF 缓存。

## 隔离验证

在空白终端加载目标 ROS 环境，构建目录与整车分离。NX 示例使用 Humble，Jazzy 容器需另行复验。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/terrain_build_37e6
cd ~/terrain_build_37e6
colcon build --base-paths ~/aether-terrain-check/model/perception --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
ros2 launch airy_ground_filter terrain.launch.py
```

另开终端使用相同环境和隔离域，只在该域没有其他驱动、TF 或导航系统时运行合成测试。

```bash
source /opt/ros/humble/setup.bash
source ~/terrain_build_37e6/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
python3 ~/aether-terrain-check/model/perception/airy_ground_filter/test/check_aether.py
```

使用同一环境运行 `python3 ~/aether-terrain-check/model/perception/airy_ground_filter/test/compare_inputs.py filtered`，测试坡面、体素落差、路沿、属性、非零俯仰及时间回退。重启隔离节点并指定 input_mode:=raw 后，将测试参数换为 raw。两次均为合成输入，不能代替现场试验。每个脚本建议单独启动新的一对节点。

实机联调前先停止合成测试所在域的两个节点。使用车端环境和正式 Sensor Kit，确认 /lidar/points_filtered 仅由原有管线发布，再启动本包。检查 TF、诊断、时间同步和各类输出。保留 MOLA 和导航原输入。
