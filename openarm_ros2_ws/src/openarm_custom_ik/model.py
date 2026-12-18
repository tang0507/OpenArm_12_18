"""Shared by the mock launch, the interactive node and the model audit."""
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory
import xacro

import check_kinematics as ik

NAMES = [f'openarm_right_joint{i}' for i in range(1, 8)]
START = np.array([.352, -.380, .5228])
ROT = ik.rotation([0, 0, 1], -np.pi/2)
INITIAL = ik.solve(0, START, ROT, np.deg2rad([56., 47., -84., 31., -85., 28., -20.]))
PALM = 'a725_palm_reference'


def mock_robot():
    path = Path(get_package_share_directory('openarm_description'))/'urdf/openarm.urdf.xacro'
    doc = xacro.process_file(str(path), mappings={
        'robot_preset': 'v2/default_bimanual', 'ros2_control': 'true',
        'use_fake_hardware': 'true'})
    robot = ET.fromstring(doc.toxml())
    plugins = [e.text for e in robot.findall('ros2_control/hardware/plugin')]
    if plugins != ['mock_components/GenericSystem'] * 2:
        raise RuntimeError(f'Expected two mock systems, got {plugins}')

    # Align the virtual right shoulder to the supplied Isaac world, in metres.
    mount = robot.find("joint[@name='openarm_right_base_link_mount_joint']/origin")
    mount.set('xyz', '0 -0.031 0.698')
    # At zero, Isaac link7 axes expressed in the official wrist are +Y, +X, -Z.
    ET.SubElement(robot, 'link', name=PALM)
    wrist = ET.SubElement(robot, 'joint', name='palm_reference_joint', type='fixed')
    ET.SubElement(wrist, 'parent', link='openarm_right_ee_base_link')
    ET.SubElement(wrist, 'child', link=PALM)
    ET.SubElement(wrist, 'origin', xyz='0.0002 0.00115 -0.0476',
                  rpy=f'{-np.pi/2} 0 {np.pi/2}')

    limits = []
    for name, q in zip(NAMES, INITIAL):
        limit = robot.find(f"joint[@name='{name}']/limit")
        bounds = [float(limit.get(k)) for k in ('lower', 'upper')]
        if not bounds[0] <= q <= bounds[1]:
            raise ValueError(f'Initial value outside {name} limits')
        limits.append(bounds)
        init = robot.find(f"ros2_control/joint[@name='{name}']/"
                          "state_interface[@name='position']/param[@name='initial_value']")
        init.text = str(q)
    return robot, np.array(limits)
