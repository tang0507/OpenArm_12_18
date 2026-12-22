"""Finite XYZ-only, low-speed simulation verification. Not part of the observer."""
import os
import time
import json
import gzip
import subprocess
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point,PoseStamped
from std_msgs.msg import String,Bool
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory
from path_check import WS,E,SIDES

NS='/openarm_demo'
SIM='isaac_openarm_adapter'


def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec


class Trial(Node):
    def __init__(self):
        super().__init__('distance_experiment',namespace=NS)
        self.stage='startup'
        self.data=[]
        self.enabled=False
        self.held=None
        self.stop=self.create_client(SetBool,'set_hold')
        self.pub={}
        self.pose={s:{} for s in SIDES}
        self.js={}
        self.cmd={s:[] for s in SIDES}
        self.create_subscription(JointState,'joint_states',self.joints,100)
        self.create_subscription(Bool,'hold_state',lambda m:setattr(self,'held',m.data),10)
        self.create_subscription(String,'distance/result',self.measure,100)
        for s in SIDES:
            p='' if s=='right' else 'left/'
            self.pub[s]=self.create_publisher(Point,p+'target_mm',5)
            self.create_subscription(PoseStamped,p+'isaac_pose',lambda m,s=s:self.tcp(m,s),100)
            self.create_subscription(JointTrajectory,s+'_joint_trajectory_controller/joint_trajectory',
                                     self.cmd[s].append,10)

    def tcp(self,m,s):
        p=m.pose.position
        self.pose[s][stamp(m)]=np.array([p.x,p.y,p.z])

    def joints(self,m):
        idx=[m.name.index('openarm_'+s+'_joint'+str(j))for s in SIDES for j in range(1,8)]
        self.js[stamp(m)]=(np.array(m.position)[idx],np.array(m.velocity)[idx])

    def measure(self,m):
        d=json.loads(m.data)
        d.update(wall_s=time.monotonic(),stage=self.stage)
        self.data.append(d)
        if self.enabled:
            if not d['valid']:raise RuntimeError(d)
            if d['hull_contact_or_unknown'] or d['capsule']['distance_m']<.035:
                raise RuntimeError('insufficient clearance')

    def wait(self,test,timeout=4.):
        end=time.monotonic()+timeout
        while not test():
            if time.monotonic()>end:raise TimeoutError(self.stage)
            rclpy.spin_once(self,timeout_sec=.02)
            if self.enabled and (self.held is not False or time.monotonic()-self.data[-1]['wall_s']>.25):
                raise RuntimeError('stop or missing measurement')

    def check_graph(self):
        for key,node in [('joint_states',SIM),('/clock',SIM),('distance/result','minimum_distance'),
                         ('hold_state',SIM)]:
            assert [(x.node_namespace,x.node_name) for x in self.get_publishers_info_by_topic(key)]==[(NS,node)]
        for s in SIDES:
            t=s+'_joint_trajectory_controller/joint_trajectory'
            # Include this trial's own passive counter and exactly one actuator.
            listeners=sorted((x.node_namespace,x.node_name)
                             for x in self.get_subscriptions_info_by_topic(t))
            assert listeners==sorted([(NS,SIM),(NS,self.get_name())]),listeners
            ik='left_palm_ik' if s=='left' else 'palm_ik'
            assert [x.node_name for x in self.get_publishers_info_by_topic(t)]==[ik]
            assert self.pub[s].get_subscription_count()==1 and self.count_publishers(self.pub[s].topic_name)==1
        assert 'controller_manager' not in self.get_node_names()

    def trial(self):
        plan=json.loads((E/'preflight.json').read_text())
        self.wait(lambda:len(self.data)>25 and self.held is False and self.stop.service_is_ready()
                  and self.js and all(self.pose.values()) and all(p.get_subscription_count() for p in self.pub.values()),10.)
        self.check_graph()
        assert self.data[-1]['valid'] and max(abs(np.array(self.data[-1]['q_rad'])))<.001
        assert np.allclose(self.data[-1]['tcp_m']['right'],[.0002,-.15135,.2054],atol=1e-4)
        assert len(plan)==140 and min(d['preflight_m'] for d in plan)>.035
        self.stage='down'
        self.enabled=True
        first=len(self.data)
        self.wait(lambda:len(self.data)>first+24)
        self.data=self.data[first:]
        for i,waypoint in enumerate(plan):
            if self.stage!=waypoint['stage']:
                self.check_graph()
                self.stage=waypoint['stage']
                print(i,self.stage,self.data[-1]['capsule']['distance_m'],flush=True)
            targets=waypoint['xyz_mm']
            started=self.data[-1]['stamp_ns']
            count={s:len(self.cmd[s]) for s in SIDES}
            for s,xyz in targets.items():
                self.pub[s].publish(Point(x=xyz[0],y=xyz[1],z=xyz[2]))
            def complete():
                row=self.data[-1]
                return (row['stamp_ns']-started>=199999980 and
                        all(len(self.cmd[s])>count[s] and
                            np.linalg.norm(np.array(row['tcp_m'][s])*1000-goal)<.08 for s,goal in targets.items()))
            self.wait(complete)
            assert all(len(self.cmd[s])-count[s]==int(s in targets) for s in SIDES)
            if i==len(plan)-1 or self.stage!=plan[i+1]['stage']:
                t=self.data[-1]['stamp_ns']
                self.wait(lambda:self.data[-1]['stamp_ns']-t>=500000000)
                if self.stage in ('approach','separate'):
                    # Capture in a child so the subscriber never stops spinning.
                    snap=subprocess.Popen([sys.executable,'phase15/capture.py','rviz',
                                           'evidence/phase2/'+self.stage+'.png'])
                    self.wait(lambda:snap.poll() is not None,timeout=8.)
                    assert snap.returncode==0
        self.enabled=False

    def save(self,path):
        with gzip.open(path,'wt',encoding='utf8') as out:
            for r in self.data:
                t=r['stamp_ns']
                if t in self.js:
                    q,dq=self.js[t]
                    r['joint_velocity']=dq.tolist()
                    r['actual_joint_max_error']=float(np.max(abs(q-r['q_rad']))) if r['valid'] else None
                if all(t in self.pose[s] for s in SIDES):
                    r['physx_m']={s:self.pose[s][t].tolist() for s in SIDES}
                out.write(json.dumps(r,allow_nan=False,separators=(',',':'))+'\n')


if __name__=='__main__':
    if not __debug__ or os.getenv('ROS_DOMAIN_ID')!='72' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('local isolated simulation only')
    rclpy.init(args=[])
    node=Trial()
    path=E/'live.jsonl.gz'
    try:
        assert not path.exists()
        node.trial()
    except BaseException:
        if node.enabled and node.stop.service_is_ready():
            node.enabled=False
            f=node.stop.call_async(SetBool.Request(data=True))
            rclpy.spin_until_future_complete(node,f,timeout_sec=1.)
        path=WS/'log/phase2'/f'failed-{time.time_ns()}.jsonl.gz'
        raise
    finally:
        node.save(path)
        print(len(node.data),path)
        node.destroy_node()
        rclpy.shutdown()
