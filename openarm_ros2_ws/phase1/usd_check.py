"""Read the converter's ASCII USD joint fields and compare with the actual URDF.
Specific to Isaac Sim 6.0.1, URDF USD Converter 0.1.3. No Kit or ROS graph."""
import argparse
from pathlib import Path
import re
import json
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from lab_model import WS
from collision_guard import origin, vector

OUT=WS/'evidence/phase1'


def check(path, out=OUT, lab=False):
    robot=ET.parse(path/'OpenArm.urdf')
    cfg=json.loads((path/'arms.json').read_text())
    source=path/'OpenArm.usda'
    if not source.exists():
        source=path/'OpenArm/OpenArm.usda'
    text=source.read_text()
    assert 'metersPerUnit = 1\n' in text and 'upAxis = "Z"' in text
    joint_blocks=re.findall(r'def PhysicsRevoluteJoint "(\w+)"[^{]*\{([^}]+)\}',text)
    assert len(joint_blocks)==len(set(n for n,_ in joint_blocks))==14
    assert len(robot.findall("joint[@type='revolute']"))==14
    stats = dict(joints={}, wrist={}, model='lab' if lab else 'stock v2 with fixed fingers')
    for name,block in joint_blocks:
        joint=robot.find(f"joint[@name='{name}']")
        side=name.split('_')[1]
        def value(key):
            return re.search(re.escape(key)+r' = (.+)',block)[1].strip()
        def xyz(key):
            return np.fromstring(value('physics:'+key).strip('()'),sep=',')
        def local(n):
            T=np.eye(4)
            T[:3,:3]=Rotation.from_quat(np.roll(xyz('localRot'+n),-1)).as_matrix()
            T[:3,3]=xyz('localPos'+n)
            return T
        T0,T1=local('0'),local('1')
        T=T0@np.linalg.inv(T1)
        U=origin(joint)
        parent=joint.find('parent').get('link')
        if name.endswith('joint1'):
            U=origin(robot.find(f"joint/child[@link='{parent}']/.."))@U
            parent='world'
        child=joint.find('child').get('link')
        assert value('physics:body0').endswith('/'+parent+'>')
        assert value('physics:body1').endswith('/'+child+'>')
        unit=np.eye(3)['XYZ'.index(value('physics:axis').strip('"'))]
        axis=T1[:3,:3]@unit
        err=np.max(abs(axis-vector(joint.find('axis'),'xyz')))
        assert err<1.e-7 and np.max(abs(T-U))<1.e-7
        bounds=np.deg2rad([float(value('physics:'+k+'Limit')) for k in ('lower','upper')])
        limits=joint.find('limit')
        limerr=max(abs(bounds-[float(limits.get(k)) for k in ('lower','upper')]))
        assert limerr<2.e-6
        for k in ('effort','velocity'):
            assert abs(float(value('urdf:limit:'+k))-float(limits.get(k)))<1.e-6
        stats['joints'][name]=dict(parent=parent,child=child,axis=axis.tolist(),
            limits_rad=bounds.tolist(),limit_error_rad=limerr,axis_error=err,
            frame_error=float(np.max(abs(T-U))))
    for side,datum in cfg.items():
        prefix='openarm_'+side+'_'
        parent=prefix+'ee_base_link'
        block=text.split('def Xform "'+parent+'" (',1)[1].split('def Xform',1)[0]
        mass=float(re.search(r'float physics:mass = ([\d.]+)',block)[1])
        inertial=sum(float(robot.find(f"link[@name='{prefix}{n}']/inertial/mass").get('value'))
                     for n in (['ee_base_link'] if lab else ('ee_base_link','ee_link1','ee_link2')))
        assert abs(inertial-mass)<1.e-6
        tcp='left_palm_reference' if side=='left' else 'a725_palm_reference'
        j=robot.find(f"joint/child[@link='{tcp}']/..")
        assert j.find('parent').get('link')==parent and j.get('type')=='fixed'
        A=origin(j)
        np.testing.assert_allclose(A[:3,3],datum['tcp_offset'],atol=1e-12)
        np.testing.assert_allclose(A[:3,:3],Rotation.from_quat(datum['tcp_quaternion']).as_matrix(),atol=1e-12)
        assert not list(robot.find(f"link[@name='{tcp}']"))
        stats['wrist'][side]=dict(merged_usd_kg=mass,source_kg=inertial,
                                  virtual_tcp_offset=datum['tcp_offset'])
    print(len(stats['joints']),'axes verified')
    for k in ('limit_error_rad','frame_error','axis_error'):
        print(k,max(c[k] for c in stats['joints'].values()))
    print(stats['wrist'])
    (out/'usd_audit.json').write_text(json.dumps(stats,indent=2)+'\n')
    (out/'usd_joints.txt').write_text('\n'.join(n+'\n'+block for n,block in joint_blocks)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('directory',type=Path,nargs='?',default=WS/'log/phase1/imported')
    check(p.parse_args().directory)
