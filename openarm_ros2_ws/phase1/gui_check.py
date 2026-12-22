"""Small, non-intersecting world X pulses. Requires live DLS GUI. Leaves HOLD engaged."""
import json
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.qos import QoSProfile,DurabilityPolicy
from tf2_msgs.msg import TFMessage
from probe import run, ZERO, OUT, SIDES, stamp
from model import PALM, LEFT_PALM


def matrix(tr):
    p,r=tr.translation,tr.rotation
    M=np.eye(4)
    M[:3,3]=[p.x,p.y,p.z]
    M[:3,:3]=Rotation.from_quat([r.x,r.y,r.z,r.w]).as_matrix()
    return M


def exercise(node):
    nodes=node.get_node_names()
    assert 'openarm_ik_view' in nodes and 'hold_panel' in nodes
    assert not node.returning.service_is_ready()
    for topic in ('/tf','/tf_static'):
        assert [e.node_name for e in node.get_publishers_info_by_topic(topic)]==['robot_state_publisher']
    frames={}
    static={}
    def collect(m):
        assert len(m.transforms)==14 and len({stamp(tr) for tr in m.transforms})==1
        frames[stamp(m.transforms[0])]=m.transforms
    def fixed(m):
        for tr in m.transforms:
            static[tr.child_frame_id]=(tr.header.frame_id,matrix(tr.transform))
    node.create_subscription(TFMessage,'/tf',collect,100)
    node.create_subscription(TFMessage,'/tf_static',fixed,
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.wait(lambda:len(frames)>30 and PALM in static and LEFT_PALM in static)
    node.verify_endpoints()
    node.call(node.duration,True)
    node.dwell(300000000)
    pulses=[]
    t0=node.t
    for arms in ((0,),(1,),(0,1)):
        cmd=ZERO.copy()
        for i in arms:cmd[i,0]=.003
        start=node.t
        for _ in range(10):node.pulse(cmd)
        end=node.t
        for _ in range(3):node.pulse(ZERO)
        dx=[(node.pose[s][end][0]-node.pose[s][start][0])*1000 for s in SIDES]
        for i,v in enumerate(dx):
            assert (1.<v<4.) if i in arms else abs(v)<.05, dx
        pulses.append(dict(arms=[SIDES[i]for i in arms],dx_mm=dx))
    # Separate mid-motion service test without an automatic release.
    node.pulse(cmd)
    node.pulse(cmd)
    assert min(np.max(abs(node.js[node.t][1].reshape(2,7)),axis=1))>.001
    node.finish()
    node.dwell(200000000)
    stopped=node.t
    node.dwell(1000000000)
    drift=max(float(max(abs(q-node.js[stopped][0]))) for t,(q,_,_) in node.js.items() if t>=stopped)
    assert drift<1.e-4
    errors=[]
    moving=0
    for t,trs in frames.items():
        if t<t0 or t not in node.js or not all(t in node.pose[s] for s in SIDES):continue
        edges=static.copy()
        for tr in trs:
            edges[tr.child_frame_id]=(tr.header.frame_id,matrix(tr.transform))
        moving+=int(max(abs(node.js[t][1]))>.001)
        worst=[0.,0.]
        for s,child in zip(SIDES,[PALM,LEFT_PALM]):
            m=np.eye(4)
            while child!='world':
                child,T=edges[child]
                m=T@m
            pose=node.pose[s][t]
            r=Rotation.from_quat(pose[3:]).as_matrix()
            err=np.linalg.norm(m[:3,3]-pose[:3])*1000
            angle=np.rad2deg(Rotation.from_matrix(m[:3,:3].T@r).magnitude())
            worst=[max(worst[0],err),max(worst[1],angle)]
        errors.append(worst)
    assert moving>100 and np.max(errors)<.02
    report=dict(pulses=pulses,moving_matched=moving,matched=len(errors),
                joint_samples=sum(t>=t0 for t in node.js),held_drift_rad=drift,
                tf_physx_max_mm_deg=np.max(errors,axis=0).tolist(),
                accepted=len(node.acks),nodes=nodes)
    (OUT/'gui.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report)


if __name__=='__main__':
    run('gui',exercise)
