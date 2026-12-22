"""Read only completed trials. Evaluate world velocities in SI units."""
import csv
import json
import argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from lab_model import WS
from dls_math import jacobian, SIDES

import os
OUT=WS/('evidence/phase15' if os.getenv('OPENARM_TEST_LAB') == '1' else 'evidence/phase1')


def rms(a):
    return np.sqrt(np.mean(np.square(a)))


def assess(path):
    with np.load(path) as f:
        d=dict(f)
    rep,idx,axis,sign,h=map(int,d['meta'])
    s=SIDES[idx]
    t=d['t']
    seconds=(t-t[0])/1.e9
    q,v=d['q'],d['v']
    stamps,applied=d['source'],d['applied']
    assert np.all(np.diff(t)>0) and len(stamps)==len(applied)==20
    assert np.all(applied>=stamps) and np.all(np.diff(applied)>0)
    a=slice(idx*7,idx*7+7)
    other=slice((1-idx)*7,(2-idx)*7)
    est=np.array([jacobian(s,x[a]) @ u[a] for x,u in zip(q,v)])
    # Independent PhysX world pose finite differences at the virtual TCP.
    p=d['pose'][:,idx,:3]
    r=Rotation.from_quat(d['pose'][:,idx,3:])
    dt=(seconds[2:]-seconds[:-2])[:,None]
    fd=np.column_stack(((p[2:]-p[:-2])/dt,(r[2:]*r[:-2].inv()).as_rotvec()/dt))
    mask=(seconds>=.50)&(seconds<1.80)
    full=(t>=applied[0]) & (t<d['stop_applied'])
    settled=(t>=applied[0]+500000000) & (t<applied[0]+1800000000)
    desired=d['xi'][idx,axis]
    assert sign*desired>0.
    err=est[mask,axis]-desired
    orth=[k for k in range(6) if k//3==axis//3 and k!=axis]
    rest=[k for k in range(6) if k//3!=axis//3]
    gain=np.mean(est[mask,axis])/desired
    cross=rms(np.linalg.norm(est[mask][:,orth],axis=1))/abs(desired)
    other_velocity=rms(np.linalg.norm(est[mask][:,rest],axis=1))
    samples=est[mask,axis]/desired
    measured=fd[mask[1:-1],axis]
    later=np.where((t>=d['stop_applied']) & (np.max(abs(v),axis=1)<.001))[0]
    assert len(later)
    stop=np.searchsorted(t,d['stop_applied'])
    dispatch=np.searchsorted(t,stamps)
    idle=np.max(abs(q[:,other]-q[0,other]))
    row=dict(trial=path.stem,rep=rep,side=s,axis=['vx','vy','vz','wx','wy','wz'][axis],
        sign=sign,ms=h,requested=desired,mean_actual=np.mean(est[mask,axis]),
        fd_mean=np.mean(measured),mean_ratio=gain,rmse=rms(err),
        rel_rmse=rms(err)/abs(desired),cross_ratio=cross,other_unit_rms=other_velocity,
        fd_rel_rmse=rms(measured-desired)/abs(desired),
        rel_rmse_applied=rms(est[settled,axis]-desired)/abs(desired),
        full_rel_rmse=rms(est[full,axis]-desired)/abs(desired),ripple=np.std(samples),
        peak_ratio=np.max(est[full,axis]/desired),
        accept_hz=19.e9/(applied[-1]-applied[0]),
        wall_hz=19/(d['wall'][dispatch[-1]]-d['wall'][dispatch[0]]),
        compute_ms_p95=np.percentile(d['compute_ms'],95),
        accept_p95_ms=np.percentile((applied-stamps)/1.e6,95),
        first_half_speed_ms=(t[np.argmax(est[:,axis]/desired>=.5)]-t[0])/1e6,
        stop_ms=(t[later[0]]-d['stop_applied'])/1e6,
        stop_rad=np.max(abs(q[stop:]-q[stop-1])),max_joint_rate=np.max(abs(v)),
        min_sigma=np.min(d['sigma']),min_scale=np.min(d['scale']),
        idle_max_rad=idle,missing=int(np.sum(np.diff(t)>25000000)))
    row['pass']=int(row['rel_rmse']<=.15 and cross<=.10 and
                    9.8<=row['accept_hz']<=10.2 and idle<.001 and gain>0
                    and row['max_joint_rate']<=.2 and not row['missing'])
    return row,d


def stats(x):
    return dict(zip(('min','median','p95','max'),map(float,np.percentile(x,[0,50,95,100]))))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('name',choices=['ab','pilot'])
    p.add_argument('--preview',type=int)
    args=p.parse_args()
    paths=sorted((OUT/args.name).glob('trial_*.npz'))
    data=[assess(path) for path in paths[:args.preview]]
    if not args.preview and args.name=='ab':
        count=48 if OUT.name=='phase15' else 240
        assert len(paths)==count and len({(x['rep'],x['side'],x['axis'],x['sign'],x['ms'])for x,_ in data})==count
    results={}
    for ms in [100,120]:
        group=[(r,d) for r,d in data if r['ms']==ms]
        if not group:continue
        results[ms]=dict(n=len(group), passed=sum(r['pass'] for r,_ in group),
            samples=sum(len(d['t']) for _,d in group),
            compute_ms=stats(np.concatenate([d['compute_ms'] for _,d in group])),
            dt_ms=stats(np.concatenate([np.diff(d['applied'])/1.e6 for _,d in group])),
            lag_ms=stats(np.concatenate([(d['applied']-d['source'])/1e6 for _,d in group])))
        for k in ['rel_rmse','fd_rel_rmse','rel_rmse_applied','full_rel_rmse','mean_ratio',
                  'cross_ratio','accept_hz','wall_hz','first_half_speed_ms','ripple','stop_ms',
                  'stop_rad','max_joint_rate','min_sigma','min_scale','idle_max_rad','missing']:
            results[ms][k]=stats([r[k] for r,_ in group])
        print(ms,'ms',len(group),'passed',results[ms]['passed'],'relative RMSE',results[ms]['rel_rmse'])
    if args.preview:
        for r,_ in data[-6:]:
            print(r['trial'],r['axis'],r['ms'],*[round(r[k],5) for k in
                  ['mean_ratio','rel_rmse','cross_ratio','fd_rel_rmse','accept_hz','wall_hz']])
        return
    with (OUT/(args.name+'.csv')).open('w') as f:
        w=csv.DictWriter(f,fieldnames=data[0][0].keys())
        w.writeheader()
        w.writerows(r for r,_ in data)
    (OUT/(args.name+'.json')).write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
