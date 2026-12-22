"""Check local tessellations against STEP occurrences and articulated placement."""
import csv
import json
from collections import defaultdict
from xml.etree import ElementTree as E
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from collision_guard import CollisionGuard, vertices, origin, vector
from cad import CAD, OUT, WS, stl, tform
from check import path

def main():
    arms=json.loads((path/'arms.json').read_text())
    guard=CollisionGuard(path,arms)
    robot=E.parse(path/'OpenArm.urdf')
    names=[robot.find(f"joint[@name='{j}']/child").get('link') for j in guard.names]
    samples=np.vstack([np.zeros(14),np.random.default_rng(815).uniform(-.4,.4,(16,14))])
    samples[:,[3,10]]=abs(samples[:,[3,10]])
    T=guard.frames(samples)
    groups=defaultdict(list)
    mapping=list(csv.reader((OUT/'assembly.csv').open()))[1:]
    tree=list(csv.reader((CAD/'tree.tsv').open(),delimiter='\t'))
    assert len(mapping)==len(tree)
    for row,raw in zip(mapping,tree):
        if row[3] not in names:continue
        assert row[2]==raw[2]
        pts=np.fromfile(CAD/(row[0]+'.stl'),dtype=stl,offset=84)['points'].reshape(-1,3)
        U=tform(raw)
        world=(pts@U[:,:3].T+U[:,3])*.001
        name=row[3]
        if int(row[0]) in (67,68):
            R=Rotation.from_euler('x',30 if 'right' in name else -30,degrees=True).as_matrix()
            p=T[0,names.index(name)+1,:,3]
            world=(world-p)@R.T+p
        groups[name].append(world)
    result={}
    for i,name in enumerate(names,1):
        pts=vertices(robot.find(f"link[@name='{name}']/visual/geometry"))
        baseline=pts+T[0,i,:,3]
        ref=np.vstack(groups[name])
        err=max(cKDTree(baseline).query(ref)[0].max(),cKDTree(ref).query(baseline)[0].max())
        # Independent product of 4x4 URDF transforms from root through this link.
        j=i-1
        s=guard.names[j].split('_')[1]
        base=origin(robot.find(f"joint[@name='openarm_{s}_base_link_mount_joint']"))
        posed=0.
        for k,q in enumerate(samples):
            U=base.copy()
            for m in range(j-j%7,j+1):
                joint=robot.find(f"joint[@name='{guard.names[m]}']")
                U=U@origin(joint)
                U[:3,:3]=U[:3,:3]@Rotation.from_rotvec(q[m]*vector(joint.find('axis'),'xyz')).as_matrix()
            posed=max(posed, np.max(abs(T[k,i]-U[:3])))
        # Vertical travel bound. J1,J2 offsets are horizontal, J1 turns around Y.
        lengths=[np.linalg.norm(origin(robot.find(f"joint[@name='{guard.names[m]}']"))[:3,3])
                 for m in range(j-j%7+2,j+1)]
        min_z=base[2,3]-sum(lengths)-np.linalg.norm(pts,axis=1).max()
        assert err<1e-6 and posed<1e-10 and min_z>0.
        result[name]=dict(occurrences=len(groups[name]),max_vertex_m=err,max_transform=posed,lower_z_m=min_z)
    print('max vertex error', max(e['max_vertex_m']for e in result.values()),
          'z bound',min(e['lower_z_m'] for e in result.values()))
    (OUT/'geometry.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':main()
