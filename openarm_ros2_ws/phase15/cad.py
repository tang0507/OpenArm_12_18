"""Build lab meshes in SI from the measured occurrence paths, keeping URDF axes."""
import csv
import hashlib
import json
from pathlib import Path
from collections import defaultdict
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from collision_guard import origin
from model import isaac_model

WS = Path(__file__).resolve().parents[1]
CAD = WS/'log/phase15/cad'
OUT = WS/'evidence/phase15'
LAB = WS/'src/openarm_custom_ik/lab'
MESH = LAB/'meshes'
S = np.eye(3)[[2,0,1]]
stl = np.dtype([('normal','<3f4'),('points','<9f4'),('attribute','<u2')])
assert stl.itemsize==50


def mesh(name, pts, convex=False):
    if convex:
        p = np.unique(pts,axis=0)
        hull = ConvexHull(p)
        a = p[hull.simplices].copy()
        wrong = (np.cross(a[:,1]-a[:,0],a[:,2]-a[:,0])*hull.equations[:,:3]).sum(1)<0
        a[wrong] = a[wrong,::-1]
    else:
        a = pts.reshape(-1,3,3)
    normals = np.cross(a[:,1]-a[:,0],a[:,2]-a[:,0])
    n = np.linalg.norm(normals,axis=1)
    ok = n>1e-14
    data = np.zeros(ok.sum(),stl)
    data['points'] = a[ok].reshape(-1,9)
    data['normal'] = normals[ok]/n[ok,None]
    with (MESH/(name+'.stl')).open('wb') as out:
        out.write(b'OpenArm lab metres'.ljust(80)+len(data).to_bytes(4,'little'))
        data.tofile(out)
    return name+'.stl'


def tform(row):
    a = np.asarray(row[4:16],float).reshape(3,4)
    a[:,3] -= [0,8,-95]
    return S@a


def assign(i, path, p, axis, wrist_y):
    if i in (4,5,6,7,76,77,78):
        return {77:'optical_table',78:'mount_plate'}.get(i,'openarm_body_link0')
    if i in (31,48):return 0
    if i==47:return int(abs(axis[0])>.99)
    if i in (32,33,34,45,46):return 1
    if i in (39,40,41,43) and '/J2-J3' not in path:
        return 0 if abs(p[1])<57 else 1
    if i in (36,37,38,39,40,41,42,44):return 2
    if i==29:return 3
    if i in (10,11,12,13,24,26):return 3
    if i in (14,16,17,18,19,27):return 4
    if i in (23,28,50,51,52,53,73):return 5
    if i in (67,68):return 7
    if 'J3-J5' in path:
        if i==21:return 4
        assert i==25
        if p[2]<-310:return 4
        if p[2]<-185 and p[1]-wrist_y < -35:return 4
        return 3
    if '/J6' in path:return 5
    assert '/J7' in path
    # The parallelogram rod is represented rigidly on the proximal side.
    if i in (62,75,66) or (p[2]>-400 and i in (25,65,60,61)):return 5
    return 6


def key(i,b):
    # Split concavities at part boundaries instead of convexifying the robot.
    if b=='openarm_body_link0':return 'chest' if i==76 else 'pillar' if i==7 else 'foot'
    if b in (0,1,2,3):return str(i) if i in (10,11,26,29,31,44,45,46,47,48) else 'rest'
    if b==4:return str(i) if i in (16,17,27,21) else 'rest'
    if b==5:return str(i)
    if b==6:return str(i) if i in (21,56,59) else 'rest'
    return str(i)


def main():
    src = WS.parent/'stp/OpenArm_2.5_TOP.stp'
    sha = hashlib.sha256(src.read_bytes()).hexdigest()
    assert sha=='998d0cb7c1b9870bc0e69c5fce608802e7122b6fcb876b7a0b3576875c3c2d21'
    assert b'SI_UNIT(.MILLI.,.METRE.)' in src.read_bytes()
    OUT.mkdir(parents=True,exist_ok=True)
    MESH.mkdir(parents=True,exist_ok=True)
    xml,_ = isaac_model(WS/'log/phase15/stock')
    root = ET.fromstring(xml)
    rows = list(csv.reader((CAD/'tree.tsv').open(),delimiter='\t'))
    cylinders = np.loadtxt(CAD/'cylinders.tsv')
    sides = ('right','left')
    mounts = {s:next(tform(r)[:,3] for r in rows if int(r[0])==idx) for s,idx in zip(sides,[8,69])}
    axes, frames, shifts = {},{},{}
    for s in sides:
        base = mounts[s]
        prefix = 'openarm_'+s+'_'
        shifts[s] = (base*.001-origin(root.find(f"joint[@name='{prefix}base_link_mount_joint']"))[:3,3]).tolist()
        p = base.copy()
        frames[s] = [p.copy()]
        for j in range(1,8):
            joint=root.find(f"joint[@name='{prefix}joint{j}']")
            p = p+origin(joint)[:3,3]*1000
            frames[s].append(p)
            axes[s,j] = dict(urdf_mm=p.tolist(), axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ').tolist())
    areas = defaultdict(lambda:defaultdict(list))
    tools = defaultdict(list)
    cfg = dict(step_sha256=sha,delta_m=shifts,parts={},mounts={s:(mounts[s]*.001).tolist() for s in sides},flanges={})
    audit = []
    for row in rows:
        i,name,path,count = int(row[0]),row[1],row[2],int(row[3])
        if count or i==22:
            audit.append([i,name,path,'assembly' if count else 'wire',*row[4:16]])
            continue
        T = tform(row)
        s = 'left' if 'openarm_v2.0_mir' in path else 'right'
        p = S@(np.asarray(row[16:22],float).reshape(2,3).mean(0)-[0,8,-95])-mounts[s]
        b = assign(i,path,p,T[:,1],frames[s][4][1]-mounts[s][1])
        if isinstance(b,int):
            link = f'openarm_{s}_'+({0:'base_link',7:'ee_base_link'}.get(b,f'link{b}'))
            datum = frames[s][b]
        else:
            link,datum = b,np.zeros(3)
        if i in (47,29,10,21,58):
            if i!=21 or b!=5:
                j = {47:b+1,29:3,10:4,21:b+1,58:6}[i]
                c = cylinders[cylinders[:,0]==i]
                line = c[np.argmax(c[:,1])]
                unit = T[:,:3]@line[5:]
                a = T[:,:3]@line[2:5]+T[:,3]
                record=axes[s,j]
                err = np.linalg.norm(np.cross(unit,frames[s][j]-a))
                deg = np.rad2deg(np.arcsin(np.linalg.norm(np.cross(unit,record['axis']))))
                record.update(cylinder=name,axis_distance_mm=err,parallel_deg=deg)
                assert err<.05 and deg<.01, (s,j,record)
        T[:,3] -= datum
        if b==7:
            tilt=30 if s=='right' else -30
            raw=T.copy()
            T = Rotation.from_euler('x',tilt,degrees=True).as_matrix()@T
            density=float(row[26])
            assert abs(density-.00785)<1.e-10
            mass=float(row[22])*density/1000
            R=T[:,:3]
            com=(R@np.asarray(row[23:26],float)+T[:,3])*.001
            inertia=R@np.asarray(row[27:36],float).reshape(3,3)@R.T*density*1.e-9
            tools[s].append((mass,com,inertia))
            if i==67:
                F=np.eye(4)
                F[:3,:3]=R@np.diag([1,-1,-1])
                F[:3,3]=T[:,3]*.001
                assert np.linalg.norm(F[:3,2]+[0,0,1])<1.e-8
                cfg['flanges'][s]=dict(T_J7_F=F.tolist(),original_B_mm=raw.tolist(),correction_deg=tilt)
        data=np.fromfile(CAD/f'{i}.stl',dtype=stl,offset=84)
        points=(data['points'].reshape(-1,3)@T[:,:3].T+T[:,3])*.001
        areas[link][key(i,b)].append(points)
        audit.append([i,name,path,link,*row[4:16],*T.ravel()])
    assert all('axis_distance_mm' in v for v in axes.values())
    for link,parts in areas.items():
        allpts=np.vstack([p for group in parts.values() for p in group])
        if link in ('optical_table','mount_plate'):
            center=(allpts.min(0)+allpts.max(0))*.5
            cfg['parts'][link]=dict(center=center.tolist(),size=np.ptp(allpts,axis=0).tolist(),
                                    visual=mesh(link,allpts-center))
        else:
            cfg['parts'][link]=dict(visual=mesh(link,allpts),collision=[
                mesh(link+'_'+k,np.vstack(group),True) for k,group in parts.items()])
    for s,items in tools.items():
        m=sum(a for a,_,_ in items)
        center=sum(a*c for a,c,_ in items)/m
        inertia=sum(I+a*((v@v)*np.eye(3)-np.outer(v,v)) for a,c,I in items for v in [c-center])
        assert np.linalg.eigvalsh(inertia).min()>0
        cfg['flanges'][s].update(mass_kg=m,com_m=center.tolist(),inertia_kg_m2=inertia.tolist())
    (LAB/'geometry.json').write_text(json.dumps(cfg,indent=2)+'\n')
    (OUT/'axes.json').write_text(json.dumps({f'{s}_J{i}':r for (s,i),r in axes.items()},indent=2)+'\n')
    with (OUT/'assembly.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['id','product','occurrence','link']+[f'{k}{i}{j}' for k in ['cad_mm_','link_mm_'] for i in range(3) for j in range(4)])
        w.writerows(audit)
    print(len(audit),'occurrences, maximum axis offset mm',max(r['axis_distance_mm'] for r in axes.values()))
    print(cfg['flanges']['right'])
    for k in ('optical_table','mount_plate'):print(cfg['parts'][k])


if __name__=='__main__':main()
