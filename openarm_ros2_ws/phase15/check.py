"""Kinematic, frame and collision regression for the independent lab preset."""
import json
from xml.etree import ElementTree as ET
import subprocess
import numpy as np
from scipy.spatial.transform import Rotation
from lab_model import WS, urdf_fk, check_side
from model import ArmFrame, isaac_model, PALM, LEFT_PALM, solve_xyz, DOWN
from collision_guard import CollisionGuard, origin, vertices
from offline import test
from dls_math import ready

out=WS/'evidence/phase15'
path=WS/'log/phase15/model'


def main():
    base=ET.fromstring(isaac_model(WS/'log/phase15/stock')[0])
    xml,arms=isaac_model(path,lab=True)
    root=ET.fromstring(xml)
    (out/'openarm_lab.urdf').write_text(xml)
    with (out/'check_urdf.txt').open('w') as f:
        subprocess.run(['check_urdf',str(path/'OpenArm.urdf')],stdout=f,check=True)
    assert not any(token in xml for token in ('finger','gripper','ros2_control','ee_link1','ee_link2','camera'))
    assert len(root.findall("joint[@type='revolute']"))==14
    g=CollisionGuard(path,arms)
    assert g.lab and 'Platform' not in g.labels
    data=dict(colliders=len(g.labels))
    rng=np.random.default_rng(915)
    for index,(s,a) in enumerate(arms.items()):
        arm=ArmFrame(s,a['mount_shift'])
        tcp=LEFT_PALM if arm.left else PALM
        f=origin(root.find(f"joint/child[@link='openarm_{s}_flange']/.."))
        T=origin(root.find(f"joint/child[@link='{tcp}']/.."))
        assert not list(root.find(f"link[@name='{tcp}']"))
        assert np.linalg.norm(f[:3,2]-[0,0,-1])<1.e-9
        assert g.labels.count(s+'_ee_base_link')==2
        for n in arm.names:
            joint=f"joint[@name='{n}']"
            old,new=base.find(joint),root.find(joint)
            assert old.attrib==new.attrib and [(x.tag,x.attrib) for x in old]==[(x.tag,x.attrib) for x in new]
        new,old=urdf_fk(root,arm),urdf_fk(base,arm)
        samples=np.vstack([DOWN,rng.uniform(*np.array(a['limits']).T,(256,7))])
        q=np.zeros((len(samples),14))
        q[:,index*7:index*7+7]=samples
        frames=g.frames(q)[:,7*(index+1)]
        errors=[]
        for x,m in zip(samples,frames):
            p,R=new(x)
            p0,R0=old(x)
            pk,Rk=arm.fk(x)
            errors.append([np.linalg.norm(p-p0-arm.offset+(ArmFrame(s).offset)),np.max(abs(R-R0)),
                           np.linalg.norm(p-pk),Rotation.from_matrix(R@Rk.T).magnitude(),np.max(abs(m@T-np.c_[R,p]))])
        maximum=np.max(errors,0)
        assert np.all(maximum < [1.e-6,1.e-9,1.e-5,2.e-5,1.e-9]),maximum
        stats=check_side(root,a,s)
        data[s]=dict(mount_shift=a['mount_shift'],T_J7_F=f.tolist(),T_F_TCP=(np.linalg.inv(f)@T).tolist(),
            T_J7_TCP=T.tolist(),home_m=new(DOWN)[0].tolist(),errors257=maximum.tolist(),fd=stats)
        print(s,data[s]['home_m'],maximum,flush=True)
    z={s:DOWN.copy() for s in arms}
    assert not g.check(z,{})
    for s,a in arms.items():
        f=ArmFrame(s,a['mount_shift'])
        for p in ([0,0,.3],[.25,0,.4]):
            sol=solve_xyz(f.solver(np.asarray(p)),DOWN,f.reflect_limits(np.asarray(a['limits'])))
            assert sol is not None
            result=g.check(z,{s:(1.,f.signs*sol)})
            print(s,p,result,flush=True)
            assert ('body_link0' in result) if p[0]==0 else (not result)
    assert not g.check({s:ready(s,a['limits']) for s,a in arms.items()},{})
    (out/'model.json').write_text(json.dumps(data,indent=2)+'\n')
    (out/'offline.json').write_text(json.dumps(test(path,lab=True),indent=2)+'\n')
    print('offline passed')


if __name__=='__main__':main()
