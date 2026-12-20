#!/usr/bin/python3
"""Convert user mm/degree commands to ROS SI units, or read a PhysX pose."""
import json
import math
import os
import sys
import time

import PyKDL as kdl


def encode_target(args):
    values = list(map(float, args))
    if len(values) not in (3, 6) or not all(map(math.isfinite, values)):
        raise ValueError('Expected finite X Y Z (mm) [Roll Pitch Yaw (deg)]')
    if len(values) == 3:
        return 'target_mm', 'Point', dict(zip('xyz', values))
    rotation = kdl.Rotation.RPY(*map(math.radians, values[3:]))
    return 'target_pose', 'PoseStamped', {
        'header': {'frame_id': 'world'},
        'pose': {'position': dict(zip('xyz', [v / 1000 for v in values[:3]])),
                 'orientation': dict(zip('xyzw', rotation.GetQuaternion()))}}


def read_pose(prefix):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=[])
    node = rclpy.create_node('read_isaac_pose', namespace='/openarm_demo')
    try:
        samples = []
        node.create_subscription(PoseStamped, prefix + 'isaac_pose', samples.append, 1)
        end = time.monotonic() + 6.
        while not samples and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        if not samples:
            raise SystemExit('No Isaac pose received. Check that the simulation is running.')
        msg = samples[-1]
        p, o = msg.pose.position, msg.pose.orientation
        r, pitch, y = kdl.Rotation.Quaternion(o.x, o.y, o.z, o.w).GetRPY()
        frame = 'left_palm_reference' if prefix else 'a725_palm_reference'
        print(f'{msg.header.frame_id} -> {frame}')
        print(f'XYZ (mm)   {p.x*1000:.3f} {p.y*1000:.3f} {p.z*1000:.3f}')
        print(f'RPY (deg)  {math.degrees(r):.3f} {math.degrees(pitch):.3f} {math.degrees(y):.3f}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    args = sys.argv[1:]
    prefix = 'left/' if args[:1] == ['left'] else ''
    if args and args[0] in ('left', 'right'):
        args = args[1:]
    if args == ['pose']:
        read_pose(prefix)
    elif args[:1] == ['target']:
        try:
            topic, kind, msg = encode_target(args[1:])
        except ValueError as ex:
            raise SystemExit(str(ex))
        os.execvp('ros2', ['ros2', 'topic', 'pub', '--once', '-w', '1',
                           '/openarm_demo/' + prefix + topic, 'geometry_msgs/msg/' + kind,
                           json.dumps(msg, allow_nan=False)])
    else:
        raise SystemExit('Usage: pose | target X Y Z [Roll Pitch Yaw]')
