#!/usr/bin/python3
"""Run offline checks only. Use the installed Humble environment, without ros2 run."""
import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

import numpy as np
from ament_index_python.packages import get_package_share_directory

HERE = Path(__file__).resolve().parent
WS = HERE.parent
LIB = WS / 'install/openarm_custom_ik/lib/openarm_custom_ik'
sys.path.insert(0, str(LIB))

from collision_guard import CollisionGuard, SIDES
from model import isaac_model
from jacobian_check import check_side
from command_check import check_channel, check_feedback, check_hold, check_ik


def source_versions():
    versions = {}
    for source, names in [
        (WS / 'src/openarm_custom_ik',
         ['model.py', 'collision_guard.py', 'ik_node.py', 'isaac_ros_adapter.py']),
        (WS.parent / 'OpenArm_Handoff/sim_reference',
         ['check_kinematics.py', 'sim_chain_only.urdf'])]:
        for name in names:
            data = (LIB / name).read_bytes()
            if data != (source / name).read_bytes():
                raise RuntimeError(f'Installed copy differs from source: {name}')
            versions[name] = hashlib.sha256(data).hexdigest()
    return versions


def main():
    if not __debug__:
        raise RuntimeError('Run without -O to enable all assertions')
    description = Path(get_package_share_directory('openarm_description'))
    if description.resolve() != (WS / 'install/openarm_description/share/openarm_description').resolve():
        raise RuntimeError('Source this workspace and check openarm_description')
    report = dict(mode='offline only, no nodes or physics', sha256=source_versions(),
                  numpy=np.__version__, jacobian={}, ik={}, adapter={})
    with TemporaryDirectory(prefix='openarm-offline-') as tmp:
        xml, arms = isaac_model(Path(tmp))
        report['sha256']['expanded_description'] = hashlib.sha256(xml.encode()).hexdigest()
        robot = ElementTree.fromstring(xml)
        guard = CollisionGuard(Path(tmp), arms)
        report['feedback'] = check_feedback(arms, guard)
        for side in SIDES:
            report['jacobian'][side] = check_side(robot, arms[side], side)
            report['ik'][side] = check_ik(side, arms, guard)
            report['adapter'][side] = check_channel(side, arms, guard)
        report['hold'] = check_hold(arms, guard)
    output = WS / 'evidence/phase01_offline.json'
    output.parent.mkdir(exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Offline checks passed:', output)
    for side in SIDES:
        j = report['jacobian'][side]
        measured = j['urdf']['1e-05']['twist']
        print(side, 'max |J*qdot - URDF FD| in m/s and rad/s:',
              measured['linear']['max_abs'], measured['angular']['max_abs'])
        print(side, 'older stamp replaced newer outside HOLD:',
              report['adapter'][side]['older_stamp_replaced_newer'])


if __name__ == '__main__':
    main()
