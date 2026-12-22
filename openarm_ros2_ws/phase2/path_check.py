"""Low-speed manual XYZ experiment. Only world positions are issued on ROS."""
import json
from pathlib import Path
import numpy as np
from tempfile import TemporaryDirectory
from model import ArmFrame,solve_xyz,isaac_model
from minimum_distance import Geometry

WS=Path(__file__).resolve().parents[1]
E=WS/'evidence/phase2'
SIDES=('right','left')


def path(g):
    arms=[ArmFrame(s,g.guard.mount_shift[s]) for s in SIDES]
    q=np.zeros((2,7))
    def solve(i,p):
        a=arms[i]
        v=solve_xyz(a.solver(p),a.signs*q[i],a.reflect_limits(g.limits[7*i:7*i+7]))
        assert v is not None
        return a.signs*v
    def drive(tag,targets,steps):
        nonlocal q
        starts=q.copy()
        end={i:solve(i,p) for i,p in targets.items()}
        for f in np.linspace(1/steps,1,steps):
            xyz={i:arms[i].fk(starts[i]+f*(end[i]-starts[i]))[0] for i in targets}
            new=q.copy()
            for i,p in xyz.items():new[i]=solve(i,p)
            delta=float(np.max(abs(q-new)))
            current=dict(zip(SIDES,q))
            for subset in (list(xyz),*[[i] for i in xyz]):
                err=g.guard.check(current,{SIDES[i]:(.12,new[i]) for i in subset})
                assert not err,(tag,err)
            r,_=g.measure(new.ravel())
            assert r['capsule']['distance_m']>.035
            assert delta<.024,(tag,f,delta)
            q=new
            yield dict(stage=tag,xyz_mm={SIDES[i]:(p*1000).tolist() for i,p in xyz.items()},
                       delta_rad=delta,preflight_m=r['capsule']['distance_m'])
    for i in (1,0):
        p=arms[i].fk(np.zeros(7))[0]+[0.,0.,.002]
        yield from drive(SIDES[i],{i:p},12)
    for name,y,count in [('both',.134,74),('approach',.068,20),('separate',.14,22)]:
        yield from drive(name,{0:np.array([.27,-y,.38]),1:np.array([.27,y,.38])},count)


if __name__=='__main__':
    with TemporaryDirectory() as folder:
        isaac_model(Path(folder),lab=True)
        plan=list(path(Geometry(folder)))
    print(len(plan),max(s['delta_rad']for s in plan),min(s['preflight_m']for s in plan))
    (E/'preflight.json').write_text(json.dumps(plan,indent=1)+'\n')
