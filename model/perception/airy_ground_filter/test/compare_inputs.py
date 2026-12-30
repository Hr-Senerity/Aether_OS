"""Isolated end-to-end contract test, run with matching raw/filtered launch."""
import os
import time
import sys
import struct
import math
import rclpy
from sensor_msgs.msg import PointCloud2, PointField, Imu
from geometry_msgs.msg import TransformStamped
from diagnostic_msgs.msg import DiagnosticArray
from tf2_ros import StaticTransformBroadcaster, Buffer, TransformListener
from rclpy.qos import qos_profile_sensor_data as qos

mode = sys.argv[1]
assert mode in ('raw', 'filtered')
assert os.getenv('ROS_DOMAIN_ID') == '87' and os.getenv('ROS_LOCALHOST_ONLY') == '1'
rclpy.init()
node = rclpy.create_node('compare_inputs')
pub = node.create_publisher(PointCloud2, '/lidar/points_' + mode, qos)
imu = node.create_publisher(Imu, '/lidar/imu', qos)
br = StaticTransformBroadcaster(node)
buffer = Buffer()
listener = TransformListener(buffer, node)
tf = TransformStamped()
tf.header.frame_id = 'base_link'
tf.child_frame_id = 'lidar_link'
tf.transform.translation.x = -.005
tf.transform.translation.z = .33
tf.transform.rotation.w = 0.
tf.transform.rotation.z = 1.
br.sendTransform(tf)
out = {}
state = []
node.create_subscription(DiagnosticArray, '/diagnostics',
    lambda a: state.extend(s.message for s in a.status if s.name == 'aether/terrain_perception'), 10)
keys = ['points_aligned', 'obstacle_points', 'drop_points', 'ramp_points', 'down_points', 'unknown_points', 'nav_clear', 'nav_marks']
for k in keys:
    node.create_subscription(PointCloud2, '/perception/' + k, lambda m, k=k: out.update({k:m}), qos)


def spin(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)


spin(2)
assert pub.get_subscription_count() == 1 and imu.get_subscription_count() == 1
record = struct.Struct('<ffffHd')
seq = 200


def send(name, points, tilt=0.):
    global seq
    seq += 1
    msg = PointCloud2()
    msg.header.frame_id = 'lidar_link'
    msg.header.stamp.sec = seq
    msg.fields = [PointField(name=k, offset=o, datatype=t, count=1) for k, o, t in zip(
        ['x','y','z','intensity','ring','timestamp'], [0,4,8,12,16,18], [7,7,7,7,4,8])]
    xyz = [(-x-.005, -y, z-.33) for x,y,z in points]
    if mode == 'filtered':
        voxels = {}
        for v in xyz:
            f = struct.unpack('<fff', struct.pack('<fff', *v))
            voxels.setdefault(tuple(math.floor(x/.05) for x in f), f)
        xyz = list(voxels.values())
    expected = len(xyz)
    if mode == 'raw':
        xyz += [(0.,0.,0.), (math.nan,0.,0.)]
        if len(xyz)%2:
            xyz.append((math.inf,0.,0.))
    msg.height = 2 if mode == 'raw' else 1
    msg.width = len(xyz)//msg.height
    msg.point_step = 26
    pad = 4 if mode == 'raw' else 0
    msg.row_step = msg.width*26+pad
    records = [record.pack(*v, float(i), i%96, seq+i*.000001) for i,v in enumerate(xyz)]
    msg.data = b''.join(b''.join(records[i:i+msg.width])+bytes(pad) for i in range(0,len(xyz),msg.width))
    a = Imu()
    a.header = msg.header
    a.linear_acceleration.z = 9.80665*math.cos(tilt)
    a.linear_acceleration.x = -9.80665*math.sin(tilt)
    out.clear()
    imu.publish(a)
    spin(.05)
    pub.publish(msg)
    spin(.25)
    assert len(out) == len(keys), (name,out.keys())
    assert out['points_aligned'].width == expected
    for m in out.values():
        assert m.header.stamp == msg.header.stamp and m.height == 1 and m.width*26 == len(m.data)
        for x,y,z,i,ring,stamp in record.iter_unpack(bytes(m.data)):
            u,v,w,_,r,t = record.unpack(records[int(i)])
            assert (r,t) == (ring,stamp)
            assert abs(x-((-u-.005)*math.cos(tilt)-(w+.33)*math.sin(tilt))) < 1e-5
            assert abs(y+v)<1e-5 and abs(z-((-u-.005)*math.sin(tilt)+(w+.33)*math.cos(tilt))) < 1e-5
    if tilt:
        tr = buffer.lookup_transform('base_link','terrain_level',rclpy.time.Time.from_msg(msg.header.stamp))
        assert abs(tr.transform.rotation.y - math.sin(tilt/2))<1e-5
    print(mode, name, [out[k].width for k in keys], state[-1], flush=True)
    return out['obstacle_points'].width, out['drop_points'].width


grid = [(.32+i*.02,-.24+j*.02) for i in range(74) for j in range(25)]
for deg in [0,5,12,15,-12,-15]:
    risk,drop = send('slope'+str(deg), [(x,y,x*math.tan(math.radians(deg))) for x,y in grid])
    assert not drop and not risk
    if abs(deg)>=10:
        k='ramp_points' if deg>0 else 'down_points'
        assert out[k].width > .95*out['points_aligned'].width
        assert out['nav_clear'].width >= out[k].width
        assert not out['nav_marks'].width
for h in [.05,.065,.18]:
    for edge in (1.,1.02,1.04,1.06,1.08):
        risk,drop = send('drop'+str(h)+'@'+str(edge),
                         [(x,y,-h if x>=edge else 0.) for x,y in grid])
        assert drop and risk>=drop
for h in [.05,.08]:
    risk,drop = send('curb'+str(h), [(x,y,h if x>=1 else 0.) for x,y in grid])
    assert risk and not drop
send('tilt',[(1.,0.,0.)],.22)
assert state[-1]=='NOT_READY' or out['unknown_points'].width==0
seq=10
buffer.clear()  # Simulate a playback consumer resetting its own TF history.
spin(1.15)
assert state[-1]=='STALE'
for _ in range(5):
    send('rewind',[(x,y,0.) for x,y in grid])
assert state[-1]=='READY'
send('unknown',[(1.,0.,0.)])
assert state[-1]=='NOT_READY'
spin(1.2)
assert state[-1]=='STALE'
print('PASS',mode)
node.destroy_node()
rclpy.shutdown()
