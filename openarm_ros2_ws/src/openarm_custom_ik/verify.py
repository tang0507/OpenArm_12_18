#!/usr/bin/python3
"""Offline model audit. No ROS graph or hardware connections."""
import csv
import json
from xml.etree import ElementTree as ET
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_directory

from model import (ik, mock_robot, PALM, DOWN, DOWN_XYZ, INITIAL, ROT,
                   isaac_model, solve_xyz, solve_pose, ArmFrame, LEFT_PALM)
from pose_cli import encode_target
from collision_guard import CollisionGuard, SIDES


def vector(element, attr):
    return [float(a) for a in element.get(attr, '0 0 0').split()]


def check_collisions(folder, arms, limits):
    guard = CollisionGuard(folder, arms)
    assert len(guard.adjacent) == 14 and sum(map(len, guard.shapes.values())) == 99
    home = {s: DOWN for s in SIDES}
    assert not guard.check(home, {})
    assert not guard.check({s: ArmFrame(s).signs*INITIAL for s in SIDES}, {})

    # A clear goal can still sweep the gripper through the torso.
    sweep = np.deg2rad([-49, 30, -88, 110, 30, 18, 51])
    assert np.all((limits[:, 0] <= sweep) & (sweep <= limits[:, 1]))
    assert not guard.check(dict(home, right=sweep), {})
    assert 'body_link0' in guard.check(home, {'right': (2., sweep)})
    folded = np.deg2rad([-11, 124, 23, 40, 40, -44, 64])
    assert guard.check(dict(home, right=folded), {}).count('right_') == 2

    # Each arm can reach this point alone. The earlier arrival must stay
    # in the comparison after its interpolation has finished.
    q = solve_xyz(np.array([.250, 0., .400]), DOWN, limits)
    goals = {s: (1.+i, ArmFrame(s).signs*q) for i, s in enumerate(SIDES)}
    for side in SIDES:
        assert not guard.check(home, {side: goals[side]})
    blocked = guard.check(home, goals)
    assert 'left_' in blocked and 'right_' in blocked
    assert guard.check(dict(home, right=np.full(7, np.nan)), {})
    frames = guard.frames(np.array([np.r_[q, goals['left'][1]]]))[0]
    for i, side in enumerate(SIDES, 1):
        wrist = frames[i*7]
        palm = wrist @ np.r_[arms[side]['tcp_offset'], 1.]
        assert np.linalg.norm(palm-ArmFrame(side).fk(goals[side][1])[0]) < 3e-6
    print('Collision OK: 99 shapes, 14 hinges, FK, self, mid-path torso and overlapping goals')


def check_isaac_start():
    with TemporaryDirectory() as tmp:
        folder = Path(tmp)
        for fixed, expected in [(True, INITIAL), (False, DOWN)]:
            xml, _ = isaac_model(folder, fixed_orientation=fixed)
            arms = json.loads((folder / 'arms.json').read_text())
            for side, cfg in arms.items():
                frame = ArmFrame(side)
                assert cfg['names'] == frame.names
                assert np.array_equal(cfg['initial'], frame.signs * expected)
            limits = np.array(arms['right']['limits'])
            assert np.allclose(ArmFrame('left').reflect_limits(np.array(arms['left']['limits'])), limits)
        check_collisions(folder, arms, limits)
    home = np.array([.2, -152.348, 214.4]) / 1000
    assert np.linalg.norm(home - DOWN_XYZ) < 1e-6
    q = DOWN.copy()
    for target in (home + [0, 0, .03], home + [.05, 0, .03], home + [.05, -.03, .03],
                   np.array([.357, -.380, .5228]), home):
        q = solve_xyz(target, q, limits)
        assert q is not None and np.isfinite(q).all(), target
        assert np.all((limits[:, 0] <= q) & (q <= limits[:, 1]))
        assert np.linalg.norm(ik.kinematics(0, q)[0] - target) < 1e-6
    assert np.array_equal(q, DOWN)
    assert solve_xyz(home - [0, 0, .01], q, limits) is None
    print('Isaac offline OK: both start modes, lift, X/Y, work point, home and reach limit')
    assert encode_target([1, 2, 3]) == ('target_mm', 'Point', dict(x=1, y=2, z=3))
    for angles in [(-90, 0, 90), (-85, 5, 95), (-80, 10, 100)]:
        topic, kind, msg = encode_target([.2, -152.348, 244.4, *angles])
        assert (topic, kind, msg['header']['frame_id']) == ('target_pose', 'PoseStamped', 'world')
        position = np.array(list(msg['pose']['position'].values()))
        assert np.allclose(position, home + [0, 0, .03])
        rot = ik.rpy(np.deg2rad(angles))
        expected = kdl.Rotation(*rot.flatten()).GetQuaternion()
        assert abs(np.dot(expected, list(msg['pose']['orientation'].values()))) > 1 - 1e-12
        q = solve_pose(position, rot, q, limits)
        assert q is not None and np.all((limits[:, 0] <= q) & (q <= limits[:, 1]))
        p, actual, _ = ik.kinematics(0, q)
        assert np.linalg.norm(p - position) < 1e-6
        assert np.linalg.norm(ik.rotation_error(actual, rot)) < 5e-6
    assert solve_pose(home, ROT, q, limits) is None
    assert np.array_equal(solve_pose(home, ik.rpy(np.deg2rad([-90, 0, 90])), q, limits), DOWN)
    print('Pose IK OK: XYZ and RPY conversion, rotation, incompatible pose and home')
    return ET.fromstring(xml), arms


def main():
    robot, arms = check_isaac_start()
    model, _ = mock_robot()
    meshes = {m.get('filename') for m in model.findall('.//mesh')}
    for uri in meshes:
        package, rel = uri.removeprefix('package://').split('/', 1)
        file = Path(get_package_share_directory(package))/rel
        if not file.is_file() or file.stat().st_size < 200:
            raise ValueError(f'Missing mesh: {file}')
    print(f'Mesh OK: {len(meshes)} distinct files')

    for side in ('right', 'left'):
        check_chain(robot, ArmFrame(side), np.array(arms[side]['limits']))


def check_chain(model, arm, limits):
    by_child = {j.find('child').get('link'): j for j in model.findall('joint')}
    chain = []
    tcp = LEFT_PALM if arm.left else PALM
    child = tcp
    while child != 'world':
        joint = by_child[child]
        origin = joint.find('origin')
        frame = kdl.Frame(kdl.Rotation.RPY(*vector(origin, 'rpy')),
                          kdl.Vector(*vector(origin, 'xyz')))
        axis = joint.find('axis')
        rotation = None
        if joint.get('type') != 'fixed':
            rotation = (arm.names.index(joint.get('name')), kdl.Vector(*vector(axis, 'xyz')))
        chain.append((frame, rotation))
        child = joint.find('parent').get('link')

    errors = []
    with Path(ik.SOURCE).with_name('A725_Forceps_IK.csv').open(encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            q = arm.signs * np.deg2rad([float(row[f'J{i}_cmd_deg']) for i in range(1, 8)])
            if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
                raise ValueError(f"Outside official model bounds at {row['s']}")
            result = kdl.Frame()
            for frame, rotation in reversed(chain):
                result = result * frame
                if rotation:
                    i, axis = rotation
                    result = result * kdl.Frame(kdl.Rotation.Rot(axis, float(q[i])))
            p, r = arm.fk(q)
            delta = kdl.diff(result, kdl.Frame(kdl.Rotation(*r.flatten()), kdl.Vector(*p)))
            errors.append([1000*delta.vel.Norm(), np.rad2deg(delta.rot.Norm())])
    maxima = np.max(errors, axis=0)
    print(f'{tcp} URDF vs solver FK | {len(errors)} samples | '
          f'max {maxima[0]:.6f} mm, {maxima[1]:.6f} deg')
    if len(errors) != 949 or not np.all(maxima < .01):
        raise ValueError('Model mismatch')


if __name__ == '__main__':
    main()
