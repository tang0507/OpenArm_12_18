"""No graph or hardware required. Test production DLS and the production commit guard."""
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from tempfile import TemporaryDirectory
import numpy as np
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_srvs.srv import SetBool

from lab_model import WS
from model import isaac_model
from collision_guard import CollisionGuard
from jacobian_check import predicted_jacobian
from dls_math import FRAMES, ready, velocity, jacobian, SIDES
from dls_guard import DlsAdapter, PairGuard


def test(folder, lab=False):
    _, cfg = isaac_model(folder, lab=lab)
    guard = CollisionGuard(folder,cfg)
    channels = {}
    results = {}
    for s in SIDES:
        c = cfg[s]
        lim = np.array(c['limits'])
        q = ready(s,lim)
        channels[s] = SimpleNamespace(names=c['names'], limits=lim, measured=q, plan=None,
                                     indices=np.arange(7)+7*SIDES.index(s))
        rng = np.random.default_rng(100)
        for pose in rng.uniform(*lim.T, size=(128,7)):
            np.testing.assert_array_equal(jacobian(s,pose),predicted_jacobian(FRAMES[s],pose))
        checks = []
        for h in (.1,.12):
            for sign in (-1,1):
                for i,u in enumerate(sign*np.diag([.005,.005,.0025,.02,.02,.02])):
                    v,d = velocity(s,q,u,lim,np.zeros(7),h,.1)
                    y = jacobian(s,q)@v
                    assert y[i]/u[i] > .999 and np.max(abs(v)) <= .20
                    checks.append(float(np.linalg.norm(y-u)))
        for bad,vec in [(np.zeros(7),u),(q,u*100),(q,np.full(6,np.nan)),
                        (q, np.ones(6)*1.e-1),(lim[:,0],u)]:
            try:
                velocity(s,bad,vec,lim,np.zeros(7),.1,.1)
            except ValueError:
                continue
            raise AssertionError('invalid input accepted')
        near=q.copy()
        near[3]=.03501
        try:
            velocity(s,near,u,lim,np.zeros(7),.10,.1)
        except ValueError as err:
            assert str(err)=='rank or condition'
        else:
            raise AssertionError('accepted poorly conditioned input')
        near[3]=.18
        v,detail=velocity(s,near,[0,0,.009,0,0,0],lim,np.zeros(7),.10,.1)
        assert 0 < detail['scale'] < 1 and abs(max(abs(v))-.2)<1e-9
        assert detail['damping']>.0005
        results[s] = dict(cases=len(checks),max_error=max(checks),q0=q.tolist(),
                          singular_guard=True, velocity_scaling=detail['scale'],
                          damped_lambda=detail['damping'])
    now = 1_000_000_000
    start = np.concatenate([channels[s].measured for s in SIDES])
    def msg(st, pos):
        cmd=JointTrajectory(joint_names=[n for s in SIDES for n in cfg[s]['names']])
        cmd.header.frame_id='world'
        cmd.header.stamp=Time(nanoseconds=st).to_msg()
        point=JointTrajectoryPoint(positions=pos.tolist())
        point.time_from_start.nanosec=100000000
        cmd.points.append(point)
        return cmd

    # Run the real Adapter callbacks without constructing a middleware node.
    class Bench(DlsAdapter):
        def __init__(self):
            self.now=1.
            self.held=self.paused=False
            self.tick=240
            self.released_ns=-1
            self.channels=channels
            self.collision=guard
            self.pair=PairGuard(0)
            self.arm=Mock()
            self.arm.get_dof_positions.return_value=start[None,:]
            self.targets=start[None,:].copy()
            self.instance=np.array([0])
            self.hold_state=Mock()
            self.report=Mock()
            self.get_logger=Mock()
            self.sole_writer=lambda:True
        def session(self):
            self.pair=PairGuard(self.ns())

    cases = ['partial','duplicate','out_of_order','future','corrupt','speed','collision',
             'writer','pause','watchdog','regress','stale','wall_watchdog','hold']
    counts = dict.fromkeys(cases,0)
    for s in SIDES:
        idx = SIDES.index(s)*7
        for i in range(10):
            for case in cases:
                b=Bench()
                delta=.0005*(i+1)
                first=msg(now,start+delta)
                b.receive(first)
                assert not b.held and all(c.plan is not None for c in channels.values())
                old=[c.plan for c in channels.values()]
                b.now=1.1
                m=msg(now+100000000,start+delta)
                if case in ('duplicate','out_of_order','stale'):
                    # Even an old packet inside the age window cannot replace a newer pair.
                    b.now=1.01 if case!='stale' else 1.1
                    m.header.stamp=Time(nanoseconds=now+{'duplicate':0,'out_of_order':-5000000,
                                                         'stale':10000000}[case]).to_msg()
                    b.receive(m)
                    assert not b.held and all(x is c.plan for x,c in zip(old,channels.values()))
                    assert b.pair.last==now
                    counts[case]+=1
                    continue
                if case=='watchdog':
                    b.now=1.161
                    b.watch()
                elif case=='wall_watchdog':
                    b.pair.wall-=1
                    b.watch()
                elif case=='regress':
                    b.now=.9
                    b.watch()
                elif case=='pause':
                    b.pause()
                elif case=='hold':
                    b.set_hold(SetBool.Request(data=True),SetBool.Response())
                else:
                    if case=='partial': del m.joint_names[idx:idx+7]
                    if case=='corrupt': m.points[0].positions[idx]=float('nan')
                    if case=='future': m.header.stamp=Time(seconds=1.2).to_msg()
                    if case=='writer': b.sole_writer=lambda:False
                    if case=='speed': m.points[0].positions[idx]+=1.
                    if case=='collision': b.collision=Mock(check=Mock(return_value='injected collision'))
                    b.receive(m)
                assert b.held and not b.pair.active and all(c.plan is None for c in channels.values()),case
                np.testing.assert_array_equal(b.targets[0],start)
                b.arm.set_dof_velocities.assert_called_once()
                b.paused=False
                b.set_hold(SetBool.Request(data=False),SetBool.Response())
                b.receive(first)
                assert all(c.plan is None for c in channels.values())
                counts[case]+=1
    results['fault_cases']=counts
    # A rejected *adjusted* ramp must not commit an otherwise valid pair.
    b=Bench()
    b.receive(msg(now,start+.0005))
    b.now=1.1
    b.collision=Mock()
    b.collision.check.side_effect=['', '', 'blocked continuity']
    b.receive(msg(now+100000000,start+.0005))
    assert b.held and all(c.plan is None for c in channels.values())
    results['continuity_rechecked']=True
    b=Bench()
    b.targets[0,0]+=.011
    b.receive(msg(now,start+.0005))
    assert b.held and all(c.plan is None for c in channels.values())
    results['excessive_drive_error_blocked']=True
    return results


if __name__=='__main__':
    if not __debug__: raise RuntimeError('Assertions required')
    with TemporaryDirectory() as d:
        result=test(Path(d))
    print(result)
    (WS/'evidence/phase1/offline.json').write_text(json.dumps(result,indent=2)+'\n')
