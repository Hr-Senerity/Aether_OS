#!/usr/bin/env bash
# Run only in a disposable, network-isolated ROS 2 Jazzy container.
set -eo pipefail
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
tmp=$(mktemp -d)
trap 'kill $(jobs -pr) 2>/dev/null || true; rm -f "$tmp/nav.yaml"; rmdir "$tmp"' EXIT
cat >$tmp/nav.yaml <<EOF
costmap:
  ros__parameters:
    global_frame: terrain_level
    robot_base_frame: lidar_link
    width: 12
    height: 12
    origin_x: -6.0
    origin_y: -6.0
    resolution: 0.05
    publish_frequency: 10.0
    update_frequency: 10.0
    always_send_full_costmap: true
    plugins: ["obstacle_layer"]
    obstacle_layer:
      plugin: "nav2_costmap_2d::ObstacleLayer"
      observation_sources: "lidar terrain"
      min_obstacle_height: -10000.0
      max_obstacle_height: 10000.0
      lidar:
        topic: /perception/nav_clear
        sensor_frame: lidar_link
        data_type: PointCloud2
        marking: false
        clearing: true
        raytrace_max_range: 8.0
        min_obstacle_height: -10000.0
        max_obstacle_height: 10000.0
      terrain:
        topic: /perception/nav_marks
        sensor_frame: lidar_link
        data_type: PointCloud2
        marking: true
        clearing: false
        obstacle_max_range: 6.0
        min_obstacle_height: -10000.0
        max_obstacle_height: 10000.0
EOF
ros2 run tf2_ros static_transform_publisher --frame-id terrain_level --child-frame-id lidar_link --z 0.33 &
ros2 run nav2_costmap_2d nav2_costmap_2d --ros-args --params-file "$tmp/nav.yaml" &
sleep 2
for id in 1 3; do
  timeout 15 ros2 service call /costmap/change_state lifecycle_msgs/srv/ChangeState \
    "{transition: {id: $id}}" | grep 'success=True'
done
ros2 run airy_ground_filter airy_segment --ros-args --params-file "$(ros2 pkg prefix --share airy_ground_filter)/config/aether.yaml" &
sleep 1
python3 "$(dirname "$0")/nav_slope_probe.py"
