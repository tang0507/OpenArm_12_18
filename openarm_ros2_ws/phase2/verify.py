"""Deterministic independent FCL, segment edge cases, feedback and static poses."""
from ctypes import CDLL,c_int,c_void_p
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import numpy as np

from model import ArmFrame,solve_xyz,isaac_model
from minimum_distance import Geometry,Feedback,segment_pairs,direction

WS=Path(__file__).resolve().parents[1]
out=WS/'evidence/phase2'
lib=CDLL(str(WS/'log/phase2/reference.so'))
lib.compare.argtypes=[c_int,c_void_p,c_void_p]


def independent(g,segments,r):
    i,j=np.indices((len(g.r['left']),len(g.r['right']))).reshape(2,-1)
    m=np.ascontiguousarray(np.c_[segments['left'][i].reshape(-1,6),segments['right'][j].reshape(-1,6),
                                g.r['left'][i],g.r['right'][j]],dtype=np.float64)
    ref=np.empty((len(i),2))
    assert lib.compare(len(i),m.ctypes.data,ref.ctypes.data)
    actual=np.column_stack([np.ravel(r[k]) for k in ('segment_line_m','segment_surface_m')])
    err=np.max(abs(ref-actual),axis=0)
    assert np.all(err<[1.e-7,1.e-6]),err
    for n,key in enumerate(['line','capsule']):
        w=r[key]
        assert abs(ref[:,n].min()-w['distance_m'])<1.e-7
        if w['points_m'] is not None:
            assert abs(np.linalg.norm(np.diff(w['points_m'],axis=0))-abs(w['distance_m']))<1.e-9
    return err


def analytic():
    base=[[0,0,0],[1,0,0]]
    tests=[
        ('parallel',base,[[0,2,0],[1,2,0]],2),
        ('cross',base,[[.4,-1,0],[.4,1,0]],0),
        ('skew',base,[[.4,-1,2],[.4,1,2]],2),
        ('endpoint',base,[[2,1,0],[3,1,0]],np.sqrt(2)),
        ('finite only',base,[[2,-2,0],[2,2,0]],1),
        ('overlap',base,[[2,0,0],[.4,0,0]],0),
        ('collinear gap',base,[[2,0,0],[3,0,0]],1),
        ('point',base,[[.3,1,0]]*2,1),
        ('two points',[[0,0,0]]*2,[[0,3,4]]*2,5),
        ('tiny',[[.3,0,0],[.3,0,1.e-14]],base,0),
        ('near parallel',base,[[0,1.e-9,0],[1,-1.e-9,0]],0),
        ('touch',base,[[1,0,0],[2,0,1]],0)]
    result={}
    for name,a,b,target in tests:
        for x,y in [(a,b),(b,a),(a[::-1],b[::-1])]:
            d,p,q=segment_pairs([x],[y])
            assert abs(d.item()-target)<1e-11,(name,d)
            if target==0:assert direction(q[0,0]-p[0,0]) is None
        result[name]=target
    return result


def invalid(g):
    f=Feedback(g)
    t=1000000000
    good=[g.names,[0.]*14,[0.]*14,t,t,1.]
    f.accept(*good)
    assert f.stale(t,1.26) and f.stale(t+110000000,1.1)
    cases=[]
    for name,i,v in [('partial',0,g.names[:-1]),('duplicate name',0,g.names[:-1]+[g.names[0]]),
         ('no position',1,[]),('bad velocity',2,[0]),('nan',1,[float('nan')]*14),
         ('infinite',2,[float('inf')]*14),('limits',1,[5.]*14),('future',4,t-50000000),
         ('past',4,t+90000000),('duplicate time',3,t),('out of order',3,t-1),('no stamp',3,0)]:
        args=good.copy()
        args[3]+=10000000
        args[i]=v
        try:f.accept(*args)
        except ValueError:cases.append(name)
        else:raise AssertionError(name)
    assert f.last==t
    q=np.mean(g.limits,axis=1)
    assert np.allclose(f.accept(g.names[::-1],q[::-1],[],t+1,t+1,1.1),q)
    return cases


def main():
    assert __debug__
    with TemporaryDirectory() as d:
        isaac_model(Path(d),lab=True)
        g=Geometry(d)
    result=dict(analytic=analytic(),invalid=invalid(g),static={})
    poses={'down':np.zeros(14)}
    for tag,y in [('forward',.15),('close',.065),('overlap',.03),('cross',-.04)]:
        q=[]
        for i,s in enumerate(('right','left')):
            a=ArmFrame(s,g.guard.mount_shift[s])
            pos=np.array([.27,y if i else -y,.38])
            v=solve_xyz(a.solver(pos),np.zeros(7),a.reflect_limits(g.limits[7*i:7*i+7]))
            assert v is not None
            q.extend(a.signs*v)
        poses[tag]=np.array(q)
    rng=np.random.default_rng(725)
    for _ in range(4000):
        q=rng.uniform(*g.limits.T)
        r,_=g.measure(q)
        if r['hull_contact_or_unknown'] or r['capsule']['distance_m']<.005:continue
        for name,term in [('elbow','link4'),('flange','ee_base_link')]:
            if name not in poses and any(x.endswith(term) for x in r['capsule']['links']):
                poses[name]=q
        if len(poses)==7:break
    assert len(poses)==7,poses.keys()
    errors=[]
    for tag,q in poses.items():
        r,segments=g.measure(q)
        errors.append(independent(g,segments,r))
        result['static'][tag]=r
        print(tag,r['capsule']['links'],*[round(1000*r[k]['distance_m'],2) for k in ['line','capsule']],r['hull_contact_or_unknown'])
    assert result['static']['overlap']['capsule']['distance_m']<0
    cross=result['static']['cross']['tcp_m']
    assert cross['left'][1]<cross['right'][1]
    changes=[]
    for u in np.linspace(0,1,31):
        q=poses['forward']*(1-u)+poses['close']*u
        r,segments=g.measure(q)
        errors.append(independent(g,segments,r))
        if not changes or changes[-1]['pair']!=r['capsule']['links']:
            changes.append(dict(u=u,pair=r['capsule']['links']))
    assert len(changes)>1
    result['switch']=changes
    for q in rng.uniform(*g.limits.T,(128,14)):
        r,segments=g.measure(q)
        errors.append(independent(g,segments,r))
    result['fcl_pairs']=len(errors)*len(g.r['right'])*len(g.r['left'])
    result['fcl_error_m']=np.max(errors,axis=0).tolist()
    print(result['fcl_pairs'],result['fcl_error_m'])
    (out/'offline.json').write_text(json.dumps(result,indent=1,allow_nan=False)+'\n')


if __name__=='__main__':main()
