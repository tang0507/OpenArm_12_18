"""Generate the laboratory *kinematic* tree. No fabricated wrist inertia or hull."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
import sys

import numpy as np
from scipy.spatial.transform import Rotation

WS = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(WS / 'install/openarm_custom_ik/lib/openarm_custom_ik'), str(WS / 'phase01')]
from model import ArmFrame, isaac_model, PALM, LEFT_PALM
from collision_guard import origin, SIDES
from jacobian_check import urdf_fk, check_side


def branch(root, side):
    wrist = f'openarm_{side}_ee_base_link'
    tcp = LEFT_PALM if side == 'left' else PALM
    joint = root.find(f"joint[@name='openarm_{side}_joint7']")
    assert joint.find('child').get('link') == wrist
    assert joint.find('axis').get('xyz') == '1 0 0'
    # Keep the V2 J7 child datum and TCP; remove the entire tool and both
    # wrist-mounted camera branches. The pedestal camera is independent.
    retired = {wrist}
    edges = list(root.findall('joint'))
    for _ in range(len(edges)):
        for j in edges:
            child = j.find('child').get('link')
            if j.find('parent').get('link') in retired and child != tcp:
                retired.add(child)
    assert len(retired) == 5
    removed = {}
    for link in sorted(retired):
        el = root.find(f"link[@name='{link}']")
        removed[link] = dict(visual=len(el.findall('visual')), collision=len(el.findall('collision')),
                             inertial=ET.tostring(el.find('inertial'),encoding='unicode')
                             if el.find('inertial') is not None else None)
        if link == wrist:
            for child in list(el):
                el.remove(child)
        else:
            root.remove(el)
    for j in edges:
        if j.find('child').get('link') in retired - {wrist}:
            root.remove(j)
    palm = root.find(f"joint/child[@link='{tcp}']/..")
    assert palm.find('parent').get('link') == wrist
    # V2 ee_mount_point is +20.5 mm along the J7 local X axis. This datum
    # must not be confused with the unverified outer surface of J8_A/B.
    mount = f'openarm_{side}_v2_mount'
    ET.SubElement(root, 'link', name=mount)
    fixed = ET.SubElement(root, 'joint', name=mount + '_joint', type='fixed')
    ET.SubElement(fixed, 'parent', link=wrist)
    ET.SubElement(fixed, 'child', link=mount)
    ET.SubElement(fixed, 'origin', xyz='0.0205 0 0', rpy='0 0 0')
    for name in [wrist, tcp, mount]:
        assert not list(root.find(f"link[@name='{name}']"))
    return dict(removed=removed, tcp=tcp, T_J7_TCP=origin(palm).round(12).tolist(),
                T_J7_v2_mount=origin(fixed).tolist(),
                T_v2_mount_TCP=(np.linalg.inv(origin(fixed)) @ origin(palm)).round(12).tolist(),
                T_lab_flange_TCP=None)


def main():
    out = WS / 'evidence/phase1'
    out.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory() as d:
        xml, arms = isaac_model(Path(d))
    root = ET.fromstring(xml)
    base = ET.fromstring(xml)
    root.set('name', 'openarm_v2_lab_kinematic_only')
    result = {'scope': 'kinematics only. V1 attachment mass, geometry and placement unconfirmed'}
    for side in SIDES:
        result[side] = branch(root, side)
    for side in SIDES:
        arm = ArmFrame(side)
        info = result[side]
        info['axes'] = {}
        for i, name in enumerate(arm.names):
            j = root.find(f"joint[@name='{name}']")
            assert ET.tostring(j) == ET.tostring(base.find(f"joint[@name='{name}']"))
            info['axes'][name] = dict(axis=j.find('axis').get('xyz'), origin=j.find('origin').attrib,
                                      urdf=j.find('limit').attrib, effective=arms[side]['limits'][i])
        r = urdf_fk(root, arm)
        ref = urdf_fk(base, arm)
        lo, hi = np.array(arms[side]['limits']).T
        diff = []
        for q in np.vstack([np.zeros(7), np.random.default_rng(70).uniform(lo, hi, (256, 7))]):
            p, R = r(q)
            p0, R0 = ref(q)
            pk, Rk = arm.fk(q)
            diff.append([np.linalg.norm(p-p0), np.max(abs(R-R0)), np.linalg.norm(p-pk),
                         Rotation.from_matrix(R @ Rk.T).magnitude()])
        maxdiff = np.max(diff, axis=0)
        assert maxdiff[0] == maxdiff[1] == 0 and maxdiff[2] < 1.e-5 and maxdiff[3] < 2.e-5
        info['max_257_fk'] = dict(zip(['old_new_m','old_new_rot_entry','vs_solver_m','vs_solver_rad'],maxdiff))
        info['fd'] = check_side(root, arms[side], side)
        print(side, info['max_257_fk'], 'J FD', info['fd']['urdf']['1e-05']['jacobian']['linear']['max_abs'])
    assert len(root.findall("joint[@type='revolute']")) == 14
    assert all(j.get('type') in ('fixed', 'revolute') for j in root.findall('joint'))
    assert not root.findall('.//ros2_control')
    assert len(root.findall('link/collision')) == 65
    for token in ['pinch_gripper','finger_joint','ee_link1','ee_link2','b0495']:
        assert token not in ET.tostring(root, encoding='unicode')
    root.insert(0, ET.Comment(' KINEMATIC PREVIEW ONLY. Missing real J7 tool body. Do not import into dynamics. '))
    ET.ElementTree(root).write(out/'lab_kinematics_only.urdf', encoding='utf-8', xml_declaration=True)
    (out/'model.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
