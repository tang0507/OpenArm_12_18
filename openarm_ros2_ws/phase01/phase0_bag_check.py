"""Read-only Phase 0 analysis of rosbag2 SQLite data. No ROS nodes or replay."""
import argparse
import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1] /
                       'install/openarm_custom_ik/lib/openarm_custom_ik'))
from model import build_robot, PALM, LEFT_PALM
from collision_guard import origin, vector


def stamp(t):
    return t.sec * 10**9 + t.nanosec


def matrix(p, r):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
    out[:3, 3] = (p.x, p.y, p.z)
    return out


def stats(x):
    v = np.asarray(x)
    if not len(v) or not np.isfinite(v).all():
        raise ValueError('Empty or invalid samples')
    return dict(n=len(v), mean=float(np.mean(v)), median=float(np.median(v)),
                p95=float(np.percentile(v, 95)), p99=float(np.percentile(v, 99)),
                max=float(np.max(v)))


def analyze(path):
    robot, _ = build_robot(mock=False)
    joints = {j.find('child').get('link'): (j.get('name'), origin(j)[:3, :3],
              vector(j.find('axis'), 'xyz')) for j in robot.findall('joint')
              if j.get('type') == 'revolute'}
    db = sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True)

    def rows(name, kind):
        query = ('SELECT timestamp,data FROM messages JOIN topics ON topics.id=topic_id '
                 'WHERE name=? ORDER BY messages.id')
        for t, data in db.execute(query, (name,)):
            yield t, deserialize_message(data, kind)

    samples = list(rows('/openarm_demo/joint_states', JointState))
    wall = np.array([t for t, _ in samples], dtype=np.int64)
    sim = np.array([stamp(m.header.stamp) for _, m in samples], dtype=np.int64)
    if len(sim) < 2 or min(np.diff(sim)) <= 0 or min(np.diff(wall)) <= 0:
        raise ValueError('Missing or non-monotonic sample times')
    span, elapsed = (sim[-1]-sim[0])/1e9, (wall[-1]-wall[0])/1e9
    states = {stamp(m.header.stamp): (t, m) for t, m in samples}
    clocks = {stamp(m.clock) for _, m in rows('/clock', Clock)}
    poses = {}
    for side, prefix in [('right', ''), ('left', 'left/')]:
        poses[side] = {stamp(m.header.stamp): matrix(m.pose.position, m.pose.orientation)
                       for _, m in rows('/openarm_demo/'+prefix+'isaac_pose', PoseStamped)
                       if m.header.frame_id == 'world'}
    edges = {}

    def update(msg):
        for tr in msg.transforms:
            edges[tr.child_frame_id] = (tr.header.frame_id,
                matrix(tr.transform.translation, tr.transform.rotation))

    for _, m in rows('/tf_static', TFMessage):
        update(m)
    static_count = len(edges)
    joint_diff, moving, tf_lag = [], [], []
    errors = {'right': [], 'left': []}
    matched = set()
    for t, msg in rows('/tf', TFMessage):
        stamps = {stamp(tr.header.stamp) for tr in msg.transforms}
        if len(stamps) != 1 or {tr.child_frame_id for tr in msg.transforms} != joints.keys():
            raise ValueError('A TF batch must contain all 14 joints at the same timestamp')
        key = stamps.pop()
        if key not in states or any(key not in p for p in poses.values()) or key not in clocks:
            continue
        if key in matched:
            raise ValueError('Duplicate TF sample')
        matched.add(key)
        ts, state = states[key]
        tf_lag.append((t-ts)/1e6)
        angles = dict(zip(state.name, state.position))
        moving.append(max(np.abs(state.velocity)) > .01)
        update(msg)
        # Compare all 14 local rotations, including the axis sign and URDF origin.
        differences = []
        for child, (name, base, axis) in joints.items():
            predicted = base @ Rotation.from_rotvec(axis * angles[name]).as_matrix()
            residual = predicted.T @ edges[child][1][:3, :3]
            differences.append(Rotation.from_matrix(residual).magnitude())
        joint_diff.append(max(differences))
        for side, link in [('right', PALM), ('left', LEFT_PALM)]:
            tcp = np.eye(4)
            while link != 'world':
                link, local = edges[link]
                tcp = local @ tcp
            pose = poses[side][key]
            error = Rotation.from_matrix(tcp[:3, :3].T @ pose[:3, :3])
            errors[side].append([1000*np.linalg.norm(tcp[:3, 3]-pose[:3, 3]),
                                 np.rad2deg(error.magnitude())])
    db.close()
    result = dict(count=len(sim), sim_s=span, wall_s=elapsed, realtime_factor=span/elapsed,
                  sim_hz=(len(sim)-1)/span, host_hz=(len(sim)-1)/elapsed,
                  sim_interval_ms=stats(np.diff(sim)/1e6), host_interval_ms=stats(np.diff(wall)/1e6),
                  sim_gaps_over_25ms=int(sum(np.diff(sim)>25e6)),
                  exact_matches=len(matched), moving_samples=int(sum(moving)),
                  static_links=static_count, joint_tf_worst_rad=stats(joint_diff),
                  tf_minus_state_bag_ms=stats(tf_lag))
    for side, values in errors.items():
        data = np.asarray(values)
        result[side] = dict(position_mm=stats(data[:, 0]), angle_deg=stats(data[:, 1]),
                            moving_position_mm=stats(data[moving, 0]),
                            moving_angle_deg=stats(data[moving, 1]))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('db3', type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(args.db3), indent=2, allow_nan=False))
