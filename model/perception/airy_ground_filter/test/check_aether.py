"""Run against terrain.launch.py only in the isolated test domain."""
import os
import struct
import time
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import PointCloud2, PointField, Imu
from tf2_ros import StaticTransformBroadcaster, Buffer, TransformListener

assert os.environ.get('ROS_DOMAIN_ID') == '87' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
rclpy.init()
node = rclpy.create_node('terrain_contract_test')
static = StaticTransformBroadcaster(node)
buf = Buffer()
listener = TransformListener(buf, node)
imu = node.create_publisher(Imu, '/lidar/imu', qos)
cloud = node.create_publisher(PointCloud2, '/lidar/points_filtered', qos)
states = []
outputs = {}
node.create_subscription(DiagnosticArray, '/diagnostics',
    lambda a: states.extend(d.message for d in a.status if d.name == 'aether/terrain_perception'), 10)
for key in ['points_aligned', 'obstacle_points', 'ground_points']:
    node.create_subscription(PointCloud2, '/perception/' + key,
        lambda m, k=key: outputs.update({k: m}), qos)


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)


def publish(empty=False, bad=False, acc=9.80665):
    msg = PointCloud2()
    msg.header.frame_id = 'lidar_link'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.height = 1
    msg.fields = [PointField(name=k, offset=o, datatype=t, count=1) for k, o, t in zip(
        ['x', 'y', 'z', 'intensity', 'ring', 'timestamp'], [0, 4, 8, 12, 16, 19 if bad else 18],
        [7, 7, 7, 7, 4, 8])]
    msg.point_step = 26
    msg.data = b'' if empty else data
    msg.width = len(msg.data) // 26
    msg.row_step = len(msg.data)
    a = Imu()
    a.header = msg.header
    a.linear_acceleration.z = acc
    imu.publish(a)
    spin(.025)
    cloud.publish(msg)
    spin(.12)
    return msg


spin(2)
assert cloud.get_subscription_count() == 1 and imu.get_subscription_count() == 1
assert node.count_publishers(cloud.topic_name) == 1
points = [(i*.05, j*.05, 0.) for i in range(5, 41) for j in range(-9, 10)]
points.append((1., 0., .18))
data = b''.join(struct.pack('<ffffHd', -x-.005, -y, z-.33, 23., 11, 1700000000.125)
                for x, y, z in points)
publish()
assert not outputs, 'missing TF must suppress output'
tf = TransformStamped()
tf.header.frame_id = 'base_link'
tf.child_frame_id = 'lidar_link'
tf.transform.translation.x = -.005
tf.transform.translation.z = .33
tf.transform.rotation.z = 1.
tf.transform.rotation.w = 0.
static.sendTransform(tf)
spin(.5)
publish(acc=1.)
assert not outputs, 'g instead of SI must not initialize gravity'
publish(bad=True)
assert not outputs, 'malformed timestamp offset accepted'
for _ in range(5):
    msg = publish()
spin(.25)
for k in ('points_aligned', 'ground_points', 'obstacle_points'):
    m = outputs[k]
    assert m.header.stamp == msg.header.stamp and m.header.frame_id == 'terrain_level'
    assert m.point_step == 26 and m.row_step == m.width * 26 and m.fields == msg.fields
    assert all(bytes(m.data[i+12:i+26]) == data[12:26] for i in range(0, len(m.data), 26))
risk = outputs['obstacle_points']
print("aligned last", struct.unpack_from('<fff', bytes(outputs['points_aligned'].data), -26),
      "ground", outputs['ground_points'].width, "risk", risk.width, flush=True)
assert risk.width == 1, risk.width
x, y, z = struct.unpack_from('<fff', bytes(risk.data))
assert abs(x-1)<1e-5 and abs(y)<1e-5 and abs(z-.18)<1e-5
assert outputs['ground_points'].width > 600
assert buf.can_transform('base_link', 'terrain_level', rclpy.time.Time.from_msg(msg.header.stamp))
assert states[-1] == 'READY', states
print('PASS TF, SI, XYZIRT26, stamps, segmentation', outputs['ground_points'].width, risk.width)
for _ in range(5):
    publish(empty=True)
spin(.25)
assert states[-1] == 'EMPTY', states
spin(1.2)
assert states[-1] == 'STALE', states
print('PASS READY EMPTY STALE')
node.destroy_node()
rclpy.shutdown()
