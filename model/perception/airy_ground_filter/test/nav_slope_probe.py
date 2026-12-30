"""Run with an isolated airy_segment, static TF and Nav2 ObstacleLayer (TERRAIN_TEST.md)."""
import math
import os
import struct
import time
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import PointCloud2, PointField

assert os.environ.get('ROS_DOMAIN_ID') == '87' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
rclpy.init()
node = rclpy.create_node('nav_slope_probe')
pub = node.create_publisher(PointCloud2, '/perception/points_aligned', qos)
received = {}
roi_topics = ('grid_marks', 'traversable_points', 'obstacle_points', 'debug_points')
for name in ('nav_marks', 'nav_clear', *roi_topics):
    node.create_subscription(PointCloud2, '/perception/' + name,
                             lambda m, n=name: received.update({n: m}), qos)
node.create_subscription(OccupancyGrid, '/costmap', lambda m: received.update(grid=m), 1)
record = struct.Struct('<ffffHd')


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)


def check(name, points, target, expected):
    msg = PointCloud2(height=1, width=len(points), point_step=26, row_step=26*len(points))
    msg.header.frame_id = 'terrain_level'
    msg.fields = [PointField(name=k, offset=o, datatype=t, count=1) for k, o, t in zip(
        ['x', 'y', 'z', 'intensity', 'ring', 'timestamp'], [0, 4, 8, 12, 16, 18], [7, 7, 7, 7, 4, 8])]
    msg.data = b''.join(record.pack(x, y, z, 0., 1, 0.) for x, y, z in points)
    received.clear()
    for _ in range(6):
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        spin(.125)
    spin(.2)
    grid = received['grid']
    info = grid.info
    x, y = target
    i = math.floor((x-info.origin.position.x)/info.resolution)
    j = math.floor((y-info.origin.position.y)/info.resolution)
    assert 0 <= i < info.width and 0 <= j < info.height
    value = grid.data[j*info.width+i]
    # All side scenes are entirely outside the unchanged +/-2.1 m segmentation ROI.
    # They may drive Nav2 observations but must contribute no classification or grid records.
    if abs(y) > 2.1:
        for key in roi_topics:
            cloud = received[key]
            assert cloud.header.stamp == msg.header.stamp
            assert cloud.width == 0 and not cloud.data, (name, key, cloud.width)
    hits = []
    for key in ('nav_marks', 'nav_clear'):
        cloud = received[key]
        assert cloud.header.stamp == msg.header.stamp
        hits.append(any(abs(a-x)<.001 and abs(b-y)<.001
                        for a, b, *_ in record.iter_unpack(bytes(cloud.data))))
    print(name, expected, value, hits, flush=True)
    assert value == expected and hits == [expected == 100, expected == 0]


spin(2)
assert pub.get_subscription_count() == 1
for name, a, b, y in [('flat', 0., 0., .025), ('up', .176, 0., .025),
                      ('down', -.176, 0., .025), ('side-up', .176, 0., 2.225),
                      ('side-down', -.176, 0., -2.225), ('cross', 0., .15, 2.225)]:
    side = abs(y) > 2
    xy = [(.325+i*.05, y+j*.05) for i in range(32) for j in range(-2 if side else -5, 3 if side else 6)]
    floor = [(x, v, a*x+b*v+(.01 if side else 0.)) for x, v in xy]
    target = (1.225, y)
    box = [(x, v, z+.30) for x, v, z in floor if abs(x-target[0])<.08 and abs(v-y)<.08]
    occluded = [p for p in floor if abs(p[0]-target[0]) >= .08 or abs(p[1]-y) >= .08]
    for points, expected in [(floor, 0), (floor+box, 100), (occluded+box, 100), (floor, 0)]:
        check(name, points, target, expected)
node.destroy_node()
rclpy.shutdown()
