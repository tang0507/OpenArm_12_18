"""Finite Isaac-only verification; never starts a driver. Run from openarm_ros2_ws."""
import argparse
import json
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import TwistStamped, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

SIDES = ('right','left')
NS = '/openarm_demo'
SIM = 'isaac_openarm_adapter'
MAGS = np.array([.005,.005,.0025,.02,.02,.02])
ZERO = np.zeros((2,6))
OUT = Path('evidence/phase15' if os.getenv('OPENARM_TEST_LAB') == '1' else 'evidence/phase1')


def stamp(m):
    return Time.from_msg(m.header.stamp).nanoseconds


class Probe(Node):
    def __init__(self):
        super().__init__('phase1_probe',namespace=NS)
        self.js = {}
        self.pose = {s:{} for s in SIDES}
        self.events, self.acks, self.trace = [],{},{}
        self.t = 0
        self.pub = {}
        self.hold = self.create_client(SetBool,'set_hold')
        self.duration = self.create_client(SetBool,'dls/use_120ms')
        self.returning = self.create_client(SetBool,'dls/return_on_zero')
        self.create_subscription(JointState,'joint_states',self.state,100)
        self.create_subscription(String,'dls/ack',self.event,50)
        self.create_subscription(String,'dls/trace',self.diag,50)
        for s in SIDES:
            prefix = '' if s=='right' else 'left/'
            self.pub[s] = self.create_publisher(TwistStamped,'dls/'+s+'/twist',5)
            self.create_subscription(PoseStamped,prefix+'isaac_pose',lambda m,s=s:self.tcp(s,m),100)

    def state(self,m):
        self.t=stamp(m)
        assert self.t not in self.js
        names = [f'openarm_{s}_joint{i}' for s in SIDES for i in range(1,8)]
        assert len(m.name)==14 and set(names)==set(m.name)
        idx = [m.name.index(n) for n in names]
        self.js[self.t]=(np.asarray(m.position)[idx],np.asarray(m.velocity)[idx],time.monotonic())

    def tcp(self,s,m):
        p,r=m.pose.position,m.pose.orientation
        assert m.header.frame_id=='world'
        self.pose[s][stamp(m)]=[p.x,p.y,p.z,r.x,r.y,r.z,r.w]

    def event(self,m):
        d=json.loads(m.data)
        self.events.append(d)
        if d['event']=='accepted':
            self.acks[d['source']]=d

    def diag(self,m):
        d=json.loads(m.data)
        self.trace[d['source']]=d

    def wait(self,predicate,timeout=5.):
        end=time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>end:
                raise TimeoutError((self.t,self.events[-3:]))
            rclpy.spin_once(self,timeout_sec=.01)

    def dwell(self,ns):
        until=self.t+ns
        self.wait(lambda:self.t>=until)

    def call(self,client,flag):
        assert client.service_is_ready()
        f=client.call_async(SetBool.Request(data=flag))
        self.wait(f.done)
        assert f.result().success

    def verify(self):
        self.wait(lambda:self.t and self.events and all(p.get_subscription_count()==1
                  for p in self.pub.values()) and self.hold.service_is_ready())
        self.dwell(500000000)
        nodes=self.get_node_names()
        assert not any(n in nodes for n in ('palm_ik','left_palm_ik','controller_manager'))
        assert self.events[-1]['held']==False, 'Refusing to release an existing HOLD'
        self.verify_endpoints()
        if OUT.name=='phase15':
            self.wait(lambda:all(self.pose[s] for s in SIDES))
            # Both models start at the same joint angles, different mount heights.
            assert all(.214 < list(self.pose[s].values())[-1][2] < .217 for s in SIDES)
        print('nodes',nodes,'time',self.t,'q',self.js[self.t][0],flush=True)

    def verify_endpoints(self):
        for topic in ('joint_states','/clock','dls/ack','hold_state'):
            assert [(e.node_namespace,e.node_name)for e in self.get_publishers_info_by_topic(topic)]==[(NS,SIM)]
        for side in SIDES:
            t=side+'_joint_trajectory_controller/joint_trajectory'
            assert not self.count_publishers(t) and not self.count_subscribers(t)
            t='dls/'+side+'/twist'
            assert self.count_publishers(t)==1
            assert [(e.node_namespace,e.node_name) for e in self.get_subscriptions_info_by_topic(t)]==[(NS,'dls_controller')]
        topic='dls/'+self.events[-1]['session']+'/joint_trajectory'
        assert [(e.node_namespace,e.node_name) for e in self.get_publishers_info_by_topic(topic)]==[(NS,'dls_controller')]
        assert [(e.node_namespace,e.node_name) for e in self.get_subscriptions_info_by_topic(topic)]==[(NS,SIM)]

    def send(self,xi,at=None,skip=None,frame='world'):
        t=at or self.t
        for i,s in enumerate(SIDES):
            if s==skip:continue
            m=TwistStamped()
            m.header.frame_id=frame
            m.header.stamp=Time(nanoseconds=t).to_msg()
            m.twist.linear.x,m.twist.linear.y,m.twist.linear.z=map(float,xi[i,:3])
            m.twist.angular.x,m.twist.angular.y,m.twist.angular.z=map(float,xi[i,3:])
            self.pub[s].publish(m)
        return t

    def pulse(self,xi):
        assert not self.events[-1]['held']
        t=self.send(xi)
        self.wait(lambda:self.t>=t+99999980 or self.events[-1]['held'])
        assert not self.events[-1]['held'],self.events[-2:]
        assert t in self.acks and t in self.trace,(t,self.events[-3:])
        return t

    def safety(self):
        # Only the isolated test harness can issue the planned explicit release below.
        assert self.returning.service_is_ready()
        rows=[]
        for i,s in enumerate(SIDES):
            for case in ('invalid','missing','stopped_stream','manual_hold'):
                self.verify_endpoints()
                xi=ZERO.copy()
                xi[i,0]=.004 if case in ('missing','manual_hold') else -.004
                self.dwell(150000000)
                t=self.send(xi)
                self.wait(lambda: t in self.acks and self.t >= t+33000000)
                assert np.max(abs(self.js[self.t][1]))>.001
                self.send(-xi,at=t)  # duplicate source tick cannot replace accepted command
                self.send(-xi,at=t-16666667)
                fail=self.t
                if case=='invalid':self.send(xi,frame='bad_frame')
                if case=='missing':self.send(xi,skip=s)
                if case=='manual_hold':self.call(self.hold,True)
                self.wait(lambda:self.events[-1]['held'])
                self.dwell(200000000)
                assert len([k for k in self.acks if k>=t])==1
                halted=self.t
                epoch=self.events[-1]['session']
                q=self.js[halted][0]
                assert np.max(abs(self.js[halted][1])) < .001
                self.send(-xi)
                self.dwell(300000000)
                self.call(self.hold,False)
                self.wait(lambda:self.events[-1]['session']!=epoch)
                self.send(xi,at=t)
                self.dwell(600000000)
                drift=max(float(np.max(abs(st[0]-q))) for k,st in self.js.items() if k>=halted)
                assert drift<1e-4 and len([k for k in self.acks if k>=t])==1
                stopped=next(k for k,v in self.js.items() if k>=fail and max(abs(v[1]))<.001)
                row=dict(side=s,case=case,drift=drift,source=t,request=fail,
                         first_still_ms=(stopped-fail)/1e6,session_changed=True)
                print(row,flush=True)
                rows.append(row)
        (OUT/'safety.json').write_text(json.dumps(rows,indent=2)+'\n')

    def finish(self):
        if self.events and not self.events[-1]['held'] and self.hold.service_is_ready():
            self.call(self.hold,True)
            self.wait(lambda:self.events[-1]['held'])


def run(which,callback):
    if not __debug__ or os.getenv('ROS_DOMAIN_ID')!='72' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Simulation only, assertions required')
    rclpy.init(args=[])
    node=Probe()
    try:
        node.verify()
        callback(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    run('safety',Probe.safety)
