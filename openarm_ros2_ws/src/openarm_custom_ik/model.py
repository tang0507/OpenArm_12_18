"""Build the same calibrated OpenArm geometry for RViz and Isaac Sim."""
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import PyKDL as kdl
from ament_index_python.packages import get_package_share_directory
import xacro

import check_kinematics as ik

NAMES = [f'openarm_right_joint{i}' for i in range(1, 8)]
START = np.array([.352, -.380, .5228])
ROT = ik.rotation([0, 0, 1], -np.pi/2)
INITIAL = ik.solve(0, START, ROT, np.deg2rad([56., 47., -84., 31., -85., 28., -20.]))
DOWN = np.zeros(len(NAMES))
DOWN_XYZ, DOWN_ROT, _ = ik.kinematics(0, DOWN)
PALM = 'a725_palm_reference'
LEFT_PALM = 'left_palm_reference'
RIGHT_MOUNT = np.array([0., -.031, .698])
LEFT_MOUNT = np.array([0., .030, .697])


class ArmFrame:
    """Map world goals and URDF joints to the existing right-chain solver."""
    def __init__(self, side, shift=None):
        if side not in ('right', 'left'):
            raise ValueError(side)
        self.left = side == 'left'
        self.names = [f'openarm_{side}_joint{i}' for i in range(1, 8)]
        # Under reflection S, axes transform as -S axis. J4 is the only
        # joint whose positive rotation is preserved in the expanded v2 URDF.
        self.signs = np.array([-1., -1., -1., 1., -1., -1., -1.]) if self.left else np.ones(7)
        self.S = np.diag([1., -1., 1.]) if self.left else np.eye(3)
        self.offset = LEFT_MOUNT - self.S @ RIGHT_MOUNT if self.left else np.zeros(3)

        if shift is not None:
            self.offset += np.asarray(shift)

    def reflect_limits(self, limits):
        return np.sort(limits * self.signs[:, None], axis=1)

    def world(self, p):
        return self.S @ p + self.offset

    def solver(self, p):
        target = self.S @ (p - self.offset)
        # The handoff shoulder angle is rounded to 1.5708 rad. Allow the
        # measured URDF zero (within 3 micrometres) to return exactly home.
        if self.left and np.linalg.norm(target - DOWN_XYZ) < 3e-6:
            return DOWN_XYZ.copy()
        return target

    def rotation(self, rotation):
        return self.S @ rotation @ self.S

    def fk(self, joints):
        p, r, _ = ik.kinematics(0, self.signs * joints)
        return self.world(p), self.rotation(r)


def solve_pose(target, rotation, seed, limits):
    """Use the handoff six-dimensional IK, never relax the requested orientation."""
    if (np.linalg.norm(target - DOWN_XYZ) < 1e-6 and
            np.linalg.norm(ik.rotation_error(DOWN_ROT, rotation)) < 1e-5):
        return DOWN.copy()
    # The local solve can stall at a joint limit. Retry known seeds for a
    # discrete pose command only, always planning motion from actual feedback.
    for start in (seed, DOWN, INITIAL):
        q = ik.solve(0, target, rotation, start)
        if q is not None and np.all((q >= limits[:, 0]) & (q <= limits[:, 1])):
            return q
    return None


def solve_xyz(target, seed, limits):
    """Position-only DLS for Isaac, using the handoff chain and Jacobian."""
    # At full extension the elbow is singular. Resolve the home point exactly
    # so a return to its XYZ also restores the original wrist orientation.
    if np.linalg.norm(target - DOWN_XYZ) < 1e-6:
        return DOWN.copy()
    lo, hi = limits.T
    q = np.clip(seed, lo, hi)
    if q[3] < .02 and target[2] > ik.kinematics(0, q)[0][2] + 1e-6:
        # Break the straight-arm singularity in the solver only.
        q[3] += .04
        q[0] = max(lo[0], q[0] - .02)
    for _ in range(90):
        p, _, jacobian = ik.kinematics(0, q)
        dx = target - p
        if np.linalg.norm(dx) < 1e-6:
            return q
        J = jacobian[:3]
        # Prefer shoulder and elbow motion to large wrist swings.
        weighted = J.T.copy()
        weighted[4:] *= .06
        damping = min(.006, max(.0003, np.linalg.norm(dx)))
        for _ in range(len(q) + 1):
            dq = weighted @ np.linalg.solve(J @ weighted + damping**2 * np.eye(3), dx)
            blocked = ((q <= lo) & (dq < 0)) | ((q >= hi) & (dq > 0))
            if not blocked.any():
                break
            weighted[blocked] = 0.
        step = dq / max(1., np.max(np.abs(dq)) / .12)
        q = np.clip(q + step, lo, hi)
    return None


def exclusive_demo():
    """Keep a launch-wide lock and reject already active state/TF sources."""
    import fcntl
    import os
    import time
    import rclpy
    if os.getenv('ROS_DOMAIN_ID') != '72' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Use ./rviz_ik.sh for localhost simulation on domain 72')
    lock = (Path(os.getenv('XDG_RUNTIME_DIR') or '/tmp') /
            f'openarm-demo-{os.getuid()}.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('Another OpenArm demo is running. Close it first.') from None
    rclpy.init(args=[])
    probe = rclpy.create_node('openarm_start_check', enable_rosout=False,
                              start_parameter_services=False)
    try:
        time.sleep(1.)
        commands = [f'/openarm_demo/{side}_joint_trajectory_controller/joint_trajectory'
                    for side in ('right', 'left')]
        for topic in ('/openarm_demo/joint_states', '/tf', '/tf_static', '/clock', *commands):
            if probe.count_publishers(topic):
                raise RuntimeError('Already published: ' + topic)
        if any(probe.count_subscribers(topic) for topic in commands):
            raise RuntimeError('Another trajectory listener already exists')
    finally:
        probe.destroy_node()
        rclpy.try_shutdown()
    return lock


def build_robot(*, mock):
    path = Path(get_package_share_directory('openarm_description'))/'urdf/openarm.urdf.xacro'
    doc = xacro.process_file(str(path), mappings={
        'robot_preset': 'v2/default_bimanual', 'ros2_control': str(mock).lower(),
        'use_fake_hardware': 'true'})
    robot = ET.fromstring(doc.toxml())
    plugins = [e.text for e in robot.findall('ros2_control/hardware/plugin')]
    if mock and plugins != ['mock_components/GenericSystem'] * 2:
        raise RuntimeError(f'Expected two mock systems, got {plugins}')
    if not mock:
        if robot.findall('.//ros2_control'):
            raise RuntimeError('Isaac model must not include ros2_control')
        # Keep the stock pinch grippers rigid at their zero angles in both views.
        for joint in robot.findall('joint'):
            if '_finger_joint' in joint.get('name'):
                joint.set('type', 'fixed')
                for elem in list(joint):
                    if elem.tag not in ('origin', 'parent', 'child'):
                        joint.remove(elem)

    # Align the virtual right shoulder to the supplied Isaac world, in metres.
    mount = robot.find("joint[@name='openarm_right_base_link_mount_joint']/origin")
    mount.set('xyz', ' '.join(map(str, RIGHT_MOUNT)))
    # At zero, Isaac link7 axes expressed in the official wrist are +Y, +X, -Z.
    ET.SubElement(robot, 'link', name=PALM)
    wrist = ET.SubElement(robot, 'joint', name='palm_reference_joint', type='fixed')
    ET.SubElement(wrist, 'parent', link='openarm_right_ee_base_link')
    ET.SubElement(wrist, 'child', link=PALM)
    ET.SubElement(wrist, 'origin', xyz='0.0002 0.00115 -0.0476',
                  rpy=f'{-np.pi/2} 0 {np.pi/2}')
    if not mock:
        left_mount = robot.find("joint[@name='openarm_left_base_link_mount_joint']/origin")
        if not np.allclose(np.fromstring(left_mount.get('xyz'), sep=' '), LEFT_MOUNT):
            raise ValueError('Check left arm mount calibration')
        ET.SubElement(robot, 'link', name=LEFT_PALM)
        wrist = ET.SubElement(robot, 'joint', name='left_palm_reference_joint', type='fixed')
        ET.SubElement(wrist, 'parent', link='openarm_left_ee_base_link')
        ET.SubElement(wrist, 'child', link=LEFT_PALM)
        ET.SubElement(wrist, 'origin', xyz='0.0002 -0.00115 -0.0476',
                      rpy=f'{np.pi/2} 0 {-np.pi/2}')

    limits = []
    for name, q in zip(NAMES, INITIAL):
        limit = robot.find(f"joint[@name='{name}']/limit")
        bounds = [float(limit.get(k)) for k in ('lower', 'upper')]
        if not bounds[0] <= q <= bounds[1]:
            raise ValueError(f'Initial value outside {name} limits')
        limits.append(bounds)
        if mock:
            init = robot.find(f"ros2_control/joint[@name='{name}']/"
                              "state_interface[@name='position']/param[@name='initial_value']")
            init.text = str(q)
    return robot, np.array(limits)


def mock_robot():
    return build_robot(mock=True)


def isaac_colliders(robot):
    """Retain the URDF's side-specific mirrors and split concave moving parts."""
    from copy import deepcopy
    import yaml
    assets = Path(get_package_share_directory('openarm_description')) / 'assets'
    for path, prefix, recipe in [
            ('arm/openarm_v2.0', '', 'split_isaac'),
            ('end_effector/pinch_gripper', 'ee_', 'split_fingers_5parts')]:
        config = assets / path / 'config/link'
        sets = yaml.safe_load((config / 'collision_sets.yaml').read_text())
        selection = yaml.safe_load((config / 'collisions.yaml').read_text())[recipe]
        if prefix:
            # Include the flange and bar missing from the single housing mesh.
            selection['base_link'] = 'normal_convex_6parts'
        for name, key in selection.items():
            if key == 'single':
                continue
            for side in ('left', 'right'):
                link = robot.find(f"link[@name='openarm_{side}_{prefix}{name}']")
                original, = link.findall('collision')
                link.remove(original)
                for i, part in enumerate(sets[name][key]):
                    collision = deepcopy(original)
                    collision.set('name', f"{link.get('name')}_{i}")
                    origin = part['origin']
                    for attr, keys in [('xyz', 'xyz'), ('rpy', ('roll', 'pitch', 'yaw'))]:
                        collision.find('origin').set(attr, ' '.join(str(origin[k]) for k in keys))
                    collision.find('geometry/mesh').set('filename', part['geometry']['mesh'])
                    link.append(collision)

    # B0495 has only a visual. Enclose its DAE vertices in camera-local metres.
    for side in ('left', 'right'):
        camera = robot.find(f"link[@name='openarm_{side}_camera_base_link']")
        collision = ET.SubElement(camera, 'collision')
        ET.SubElement(collision, 'origin', xyz='-0.00225 0 0.017075')
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size='0.0386 0.0341 0.0412')


def isaac_model(folder, *, fixed_orientation=False, lab=False):
    """Export the displayed description to Isaac with local mesh paths."""
    import json
    if lab:
        path = Path(get_package_share_directory('openarm_custom_ik'))/'lab/openarm_lab.urdf.xacro'
        robot = ET.fromstring(xacro.process_file(str(path)).toxml())
        if robot.findall('.//ros2_control') or robot.findall(".//joint[@type='prismatic']"):
            raise ValueError('Unexpected actuator in lab model')
    else:
        robot, _ = build_robot(mock=False)
        isaac_colliders(robot)
    description = ET.tostring(robot, encoding='unicode')
    for mesh in robot.findall('.//mesh'):
        pkg, rel = mesh.get('filename').removeprefix('package://').split('/', 1)
        path = Path(get_package_share_directory(pkg)) / rel
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh.set('filename', str(path))
    robot.set('name', 'OpenArm')
    folder.mkdir(exist_ok=True, parents=True)
    ET.ElementTree(robot).write(folder / 'OpenArm.urdf', encoding='utf-8')
    arms = {}
    for side in ('right', 'left'):
        frame = ArmFrame(side)
        limits = frame.reflect_limits(ik.limits[0])
        for i, name in enumerate(frame.names):
            limit = robot.find(f"joint[@name='{name}']/limit")
            limits[i, 0] = max(limits[i, 0], float(limit.get('lower')))
            limits[i, 1] = min(limits[i, 1], float(limit.get('upper')))
        initial = frame.signs * (INITIAL if fixed_orientation else DOWN)
        if np.any(initial < limits[:, 0]) or np.any(initial > limits[:, 1]):
            raise ValueError(f'Isaac {side} start pose outside joint limits')
        joint = 'left_palm_reference_joint' if frame.left else 'palm_reference_joint'
        origin = robot.find(f"joint[@name='{joint}']/origin")
        tcp_rpy = [float(v) for v in origin.get('rpy').split()]
        arms[side] = dict(names=frame.names, initial=initial.tolist(), limits=limits.tolist(),
                          tcp_offset=[float(v) for v in origin.get('xyz').split()],
                          tcp_quaternion=kdl.Rotation.RPY(*tcp_rpy).GetQuaternion())
        if lab:
            mount = robot.find(f"joint[@name='openarm_{side}_base_link_mount_joint']/origin")
            delta = np.fromstring(mount.get('xyz'), sep=' ') - (LEFT_MOUNT if frame.left else RIGHT_MOUNT)
            arms[side]['mount_shift'] = delta.tolist()
    (folder / 'arms.json').write_text(json.dumps(arms))
    return description, arms
