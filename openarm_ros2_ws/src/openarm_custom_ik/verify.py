#!/usr/bin/python3
"""Offline model audit. No ROS graph or hardware connections."""
import csv
from pathlib import Path

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_directory

from model import ik, mock_robot, PALM, NAMES


def vector(element, attr):
    return [float(a) for a in element.get(attr, '0 0 0').split()]


def main():
    model, limits = mock_robot()
    meshes = {m.get('filename') for m in model.findall('.//mesh')}
    for uri in meshes:
        package, rel = uri.removeprefix('package://').split('/', 1)
        file = Path(get_package_share_directory(package))/rel
        if not file.is_file() or file.stat().st_size < 200:
            raise ValueError(f'Missing mesh: {file}')
    print(f'Mesh OK: {len(meshes)} distinct files')

    by_child = {j.find('child').get('link'): j for j in model.findall('joint')}
    chain = []
    child = PALM
    while child != 'world':
        joint = by_child[child]
        origin = joint.find('origin')
        frame = kdl.Frame(kdl.Rotation.RPY(*vector(origin, 'rpy')),
                          kdl.Vector(*vector(origin, 'xyz')))
        axis = joint.find('axis')
        rotation = None
        if joint.get('type') != 'fixed':
            rotation = (NAMES.index(joint.get('name')), kdl.Vector(*vector(axis, 'xyz')))
        chain.append((frame, rotation))
        child = joint.find('parent').get('link')

    errors = []
    with Path(ik.SOURCE).with_name('A725_Forceps_IK.csv').open(encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            q = np.deg2rad([float(row[f'J{i}_cmd_deg']) for i in range(1, 8)])
            if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
                raise ValueError(f"Outside official model bounds at {row['s']}")
            result = kdl.Frame()
            for frame, rotation in reversed(chain):
                result = result * frame
                if rotation:
                    i, axis = rotation
                    result = result * kdl.Frame(kdl.Rotation.Rot(axis, float(q[i])))
            p, r, _ = ik.kinematics(0, q)
            delta = kdl.diff(result, kdl.Frame(kdl.Rotation(*r.flatten()), kdl.Vector(*p)))
            errors.append([1000*delta.vel.Norm(), np.rad2deg(delta.rot.Norm())])
    maxima = np.max(errors, axis=0)
    print(f'Official URDF + palm vs handoff FK | {len(errors)} samples | '
          f'max {maxima[0]:.6f} mm, {maxima[1]:.6f} deg')
    if len(errors) != 949 or not np.all(maxima < .01):
        raise ValueError('Model mismatch')


if __name__ == '__main__':
    main()
