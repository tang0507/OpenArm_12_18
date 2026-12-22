"""Isolated, finite, paired A/B test. A new process never releases HOLD."""
from probe import *


def schedule():
    for repetition in range(5):
        for axis in range(6):
            for side in range(2):
                for sign in (-1,1):
                    for ab in (0,1):
                        yield repetition,side,axis,sign,(100,120)[ab^(repetition%2)]


def execute(node, args):
    assert node.returning.service_is_ready()
    assert (OUT/'safety.json').exists()
    checks=json.loads((OUT/'safety.json').read_text())
    assert len(checks)==8 and all(x['session_changed'] and x['drift']<1.e-4 for x in checks)
    baseline=json.loads((OUT/'offline.json').read_text())
    assert len(baseline['fault_cases'])==14 and min(baseline['fault_cases'].values())==20
    q0=np.concatenate([baseline[s]['q0'] for s in SIDES])
    directory=OUT/args.name
    directory.mkdir(exist_ok=True)
    prev=None
    node.pulse(ZERO)
    def reset():
        node.call(node.returning,True)
        for k in range(35):
            node.pulse(ZERO)
            q,v,_=node.js[node.t]
            if np.max(abs(q-q0))<1.e-5 and np.max(abs(v))<.001:
                break
        else:
            raise RuntimeError('Return to ready failed')
        node.call(node.returning,False)
        node.pulse(ZERO)

    reset()
    for i,(rep,side,axis,sign,ms) in enumerate(schedule()):
        if i<args.start or i>=args.end:continue
        path=directory/f'trial_{i:03d}.npz'
        assert not path.exists(),path
        node.verify_endpoints()
        if ms!=prev:
            node.call(node.duration,ms==120)
            prev=ms
        xi=ZERO.copy()
        xi[side,axis]=sign*MAGS[axis]
        t0=node.t
        assert np.max(abs(node.js[t0][0]-q0))<1.e-4
        keys=[node.pulse(xi) for _ in range(20)]
        assert all(node.trace[k]['horizon']==ms/1000. for k in keys)
        stop=node.pulse(ZERO)
        for _ in range(2):
            node.pulse(ZERO)
        ts=[k for k in node.js if t0<=k<node.t-17000000]
        missing=[k for k in ts if not all(k in node.pose[s] for s in SIDES)]
        assert not missing,missing
        q,v,wall=zip(*(node.js[k] for k in ts))
        pose=[[node.pose[s][k] for s in SIDES] for k in ts]
        ack=[node.acks[k]['applied'] for k in keys]
        np.savez(path,meta=[rep,side,axis,sign,ms],t=ts,q=q,v=v,wall=wall,pose=pose,source=keys,
                 applied=ack,stop=stop,stop_applied=node.acks[stop]['applied'],xi=xi,
                 compute_ms=[node.trace[k]['compute_ms'] for k in keys],
                 safe=[node.trace[k]['safe'] for k in keys],
                 sigma=[node.trace[k]['diagnostics'][side]['sigma'] for k in keys],
                 scale=[node.trace[k]['diagnostics'][side]['scale'] for k in keys])
        print('saved',i,SIDES[side],axis,sign,ms,'sigma',round(min(node.trace[k]['diagnostics'][side]['sigma']
              for k in keys),4),'sim_s',round(node.t/1e9,2),'wall',round(time.monotonic(),2),flush=True)
        for cache in [node.js,*node.pose.values(),node.trace,node.acks]:
            for k in list(cache):
                if k<node.t-200000000:del cache[k]
        reset()
    node.finish()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name',choices=['ab','pilot'])
    p.add_argument('--start',type=int,default=0)
    p.add_argument('--end',type=int,default=240)
    args=p.parse_args()
    run('benchmark',lambda node:execute(node,args))
