"""Isolated Jazzy test. Requires one grid in terrain mode on private test topics."""
import math
import struct
import time
import rclpy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = rclpy.create_node('terrain_grid_probe')
    maps = []
    node.create_subscription(OccupancyGrid, '/probe/map', maps.append, 10)
    free, risk = [node.create_publisher(PointCloud2, '/probe/' + name, qos_profile_sensor_data)
                  for name in ('free', 'risk')]

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def send(pub, stamp, points):
        step = 27 if pub is risk else 26
        cloud = PointCloud2(height=1, width=len(points), point_step=step, row_step=step*len(points))
        cloud.header.frame_id = 'terrain_level'
        cloud.header.stamp = stamp
        cloud.fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
                        for i, name in enumerate('xyz')]
        if pub is risk:
            cloud.fields.append(PointField(name='grid_role', offset=26, datatype=2, count=1))
        cloud.data = b''.join(struct.pack('<fff14x' if step == 26 else '<fff15x', *p) for p in points)
        pub.publish(cloud)

    def value(msg):
        g = msg.info
        x = math.floor((1.025 - g.origin.position.x) / g.resolution)
        y = math.floor((0.125 - g.origin.position.y) / g.resolution)
        if 0 <= x < g.width and 0 <= y < g.height:
            return msg.data[y*g.width+x]
        return -1

    spin(2)
    if any(p.get_subscription_count() != 1 for p in (free, risk)):
        raise RuntimeError('Check private grid topics')
    high = [(1.025, .125, .8)]
    low = [(1.025, .125, -.25)]
    for label, ground, obstacle, expected in [
        ('occupied wins', high, low, 100), ('missing risk', high, None, 100),
        ('empty', [], [], 100), ('observed removal', high, [], 0),
        ('risk first', [], low, 100)
    ]:
        maps.clear()
        for _ in range(6):
            stamp = node.get_clock().now().to_msg()
            if label == 'risk first':
                send(risk, stamp, obstacle)
            send(free, stamp, ground)
            if obstacle is not None and label != 'risk first':
                send(risk, stamp, obstacle)
            spin(.12)
        spin(.6)
        values = [value(msg) for msg in maps]
        if label in ('missing risk', 'empty'):
            if any(v != 100 for v in values):
                raise RuntimeError((label, values))
        elif not values or values[-1] != expected:
            raise RuntimeError((label, values))
        print(label, values)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
