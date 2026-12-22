"""Replay measurements (never commands) to validate, export and quantify error."""
import csv
import ctypes as ct
import gzip
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from minimum_distance import Geometry
from model import isaac_model

WS=Path(__file__).resolve().parents[1]
E=WS/'evidence/phase2'


def pair(r,k):
    names=r[k]['links']
    return '/'.join(n.replace('openarm_left_','L').replace('openarm_right_','R').replace('ee_base_link','7').replace('link','') for n in names)


def summary(x):
    return dict(zip(('min','median','p95','max'),map(float,np.percentile(x,[0,50,95,100]))))


def main():
    with TemporaryDirectory() as d:
        isaac_model(Path(d),lab=True)
        g=Geometry(d)
    bullet=ct.CDLL(str(WS/'log/phase2/hull.so'))
    bullet.arm_gap.argtypes=[ct.c_void_p]*3
    bullet.arm_gap.restype=ct.c_double
    def reference(q):
        frame=g.guard.frames(np.array([q],float))
        ix=np.empty(2,dtype=np.int32)
        m=bullet.arm_gap(g.guard.handle,frame.ctypes.data,ix.ctypes.data)
        assert np.isfinite(m)
        return 1000*m,f'L{ix[0]}/R{ix[1]}'
    static=json.loads((E/'offline.json').read_text())['static']
    with (E/'static.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['pose','line_mm','capsule_mm','capsule_pair','bullet_mm','bullet_pair','any_hull_contact_or_unknown'])
        for key,r in static.items():
            w.writerow([key,r['line']['distance_m']*1000,r['capsule']['distance_m']*1000,pair(r,'capsule'),
                        *reference(r['q_rad']),r['hull_contact_or_unknown']])
    with gzip.open(E/'live.jsonl.gz','rt') as f:
        rows=[json.loads(line) for line in f]
    bad=[r for r in rows if not r['valid']]
    assert not bad and all('physx_m' in r and r['actual_joint_max_error']==0 for r in rows)
    t=np.array([r['stamp_ns'] for r in rows],np.int64)
    sim=(t-t[0])*1.e-9
    wall=np.array([r['wall_s'] for r in rows])-rows[0]['wall_s']
    assert np.all(np.diff(sim)>0) and np.all(np.diff(wall)>0)
    stage=np.array([r['stage'] for r in rows])
    q=np.array([r['q_rad'] for r in rows])
    vel=np.array([r['joint_velocity'] for r in rows])
    ms=np.array([r['compute_ms'] for r in rows])
    p=np.array([[r['tcp_m'][s] for s in ('right','left')] for r in rows])
    phys=np.array([[r['physx_m'][s] for s in ('right','left')] for r in rows])
    tcp_err=1000*np.linalg.norm(phys-p,axis=2)
    line=np.array([r['line']['distance_m'] for r in rows])*1000
    caps=np.array([r['capsule']['distance_m'] for r in rows])*1000
    gap,pairs=zip(*(reference(a) for a in q))
    gap=np.array(gap)
    contacts=sum(bool(r['hull_contact_or_unknown']) for r in rows)
    with (E/'timeseries.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['stamp_ns','sim_s','wall_s','stage','line_mm','capsule_mm','bullet_mm',
                    'line_pair','capsule_pair','bullet_pair','compute_ms','valid','hull_contact_or_unknown',
                    'max_tcp_error_mm',*rows[0]['joint_names'],
                    *[s+'_tcp_'+a+'_m' for s in ('right','left') for a in 'xyz'],
                    *[k+'_'+s+'_'+a+'_m' for k in ('line','capsule') for s in ('left','right') for a in 'xyz']])
        for i,r in enumerate(rows):
            w.writerow([t[i],sim[i],wall[i],stage[i],line[i],caps[i],gap[i],
                        pair(r,'line'),pair(r,'capsule'),pairs[i],ms[i],r['valid'],r['hull_contact_or_unknown'],
                        tcp_err[i].max(),*q[i],*p[i].ravel(),*np.ravel([r[k]['points_m'] for k in ['line','capsule']])])
    data=dict(samples=len(rows),sim_seconds=sim[-1],wall_seconds=wall[-1],sim_hz=(len(t)-1)/sim[-1],
              wall_hz=(len(t)-1)/wall[-1],sim_dt_ms=summary(np.diff(sim)*1000),
              wall_dt_ms=summary(np.diff(wall)*1000),compute_ms=summary(ms),
              missing=int(np.sum(np.diff(sim)>.025)),invalid=len(bad),hull_contacts_or_unknown=contacts,
              max_rate_rad_s=np.max(abs(vel)),max_tcp_mm=tcp_err.max(),line_mm=summary(line),
              capsule_mm=summary(caps),bullet_mm=summary(gap),bullet_minus_capsule_mm=summary(gap-caps),
              switches={},stages={})
    for k in ('line','capsule'):
        data['switches'][k]=[dict(sim_s=sim[i],pair=pair(r,k)) for i,r in enumerate(rows)
                            if not i or pair(r,k)!=pair(rows[i-1],k)]
    for s in dict.fromkeys(stage):
        ix=np.flatnonzero(stage==s)
        i,j=ix[0],ix[-1]
        dx=(1000*(p[j]-p[i]))
        stationary=0.
        if s in ('right','left'):
            pos=q[ix,7:] if s=='right' else q[ix,:7]
            stationary=np.max(abs(pos-pos[0]))
        data['stages'][s]=dict(sim_s=sim[i],n=len(ix),tcp_displacement_mm_RL=dx.tolist(),
                               capsule_start_end_mm=[caps[i],caps[j]],idle_drift_rad=stationary)
    print(json.dumps(data,indent=1))
    assert contacts==0 and gap.min()>0 and tcp_err.max()<.02 and len(data['switches']['capsule'])>=2
    assert data['compute_ms']['p95']<10 and min(data['sim_hz'],data['wall_hz'])>=10
    st=data['stages']
    for i,s in enumerate(('right','left')):
        assert st[s]['idle_drift_rad']<.001 and st[s]['tcp_displacement_mm_RL'][i][2]>1.
        assert st['both']['tcp_displacement_mm_RL'][i][0]>1.
    for s,sign in [('approach',-1),('separate',1)]:
        a,b=st[s]['capsule_start_end_mm']
        assert (b-a)*sign>1.
    (E/'metrics.json').write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':main()
