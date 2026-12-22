"""Conservative capsule fit to the lab CAD hulls, offline only."""
import hashlib
import json
from pathlib import Path
import numpy as np
from xml.etree import ElementTree as ET
from collision_guard import vertices, origin
from model import isaac_model
from tempfile import TemporaryDirectory

WS=Path(__file__).resolve().parents[1]
LAB=WS/'src/openarm_custom_ik/lab'


def fit(p):
    # Try axis-aligned and principal directions. Select the minimum volume
    # enclosing candidate. One convex capsule encloses every assigned hull.
    center=(p.max(0)+p.min(0))*.5
    _,axes=np.linalg.eigh(np.cov(p.T))
    best=None
    for v in np.vstack([np.eye(3),axes.T]):
        t=(p-center)@v
        lo,hi=t.min(),t.max()
        d2=np.maximum(0.,np.sum((p-center)**2,1)-t*t)
        for trim in np.linspace(0.,.4,17):
            h=(hi-lo)*trim
            a,b=lo+h,hi-h
            r=float(np.sqrt(np.max(d2+(t-np.clip(t,a,b))**2))+1.e-6)
            volume=np.pi*r*r*(b-a+4*r/3)
            if best is None or volume<best[0]:
                best=(volume,center+a*v,center+b*v,r)
    return best[1:]


def group(i,part):
    if i==7:return 'disk' if part=='67' else 'bracket'
    if i==5:
        if part in ('62','75','65','60','61','66'):return 'rod'
        if part in ('21','53'):return 'motor'
        if part in ('50','51'):return 'yoke'+part
    return 'body'


def main():
    cfg=json.loads((LAB/'geometry.json').read_text())
    result=dict(source=cfg['step_sha256'],arms={})
    with TemporaryDirectory() as d:
        _,arms=isaac_model(Path(d),lab=True)
        robot=ET.parse(Path(d)/'OpenArm.urdf')
        for side,arm in arms.items():
            entries=result['arms'][side]=[]
            for i,j in enumerate(arm['names'],1):
                name=robot.find(f"joint[@name='{j}']/child").get('link')
                link=robot.find(f"link[@name='{name}']")
                groups={}
                for c in link.findall('collision'):
                    geometry=c.find('geometry')
                    key=Path(geometry.find('mesh').get('filename')).stem.split('_')[-1]
                    assert np.allclose(origin(c),np.eye(4))
                    groups.setdefault(group(i,key),[]).append(vertices(geometry))
                pts=vertices(link.find('visual/geometry'))
                gap=np.full(len(pts),np.inf)
                for key,pieces in sorted(groups.items()):
                    p=np.unique(np.vstack(pieces),axis=0)
                    a,b,r=fit(p)
                    v=b-a
                    assert np.linalg.norm(v)>1.e-6
                    t=np.clip((pts-a)@v/(v@v),0,1)
                    gap=np.minimum(gap,np.linalg.norm(pts-a-t[:,None]*v,axis=1)-r)
                    entries.append(dict(link=name,body=i,part=key,a=a.tolist(),b=b.tolist(),radius=r))
                print(side,name,'max gap µm',round(gap.max()*1e6,3))
                assert gap.max()<=1e-6
    result['collision_sha256']={f:hashlib.sha256((LAB/'meshes'/f).read_bytes()).hexdigest()
        for name,v in cfg['parts'].items() if name.startswith(('openarm_right','openarm_left'))
        for f in v['collision'] if 'base_link' not in name or 'ee_base' in name}
    (LAB/'capsules.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':main()
