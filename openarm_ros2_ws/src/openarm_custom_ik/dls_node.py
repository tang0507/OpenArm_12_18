#!/usr/bin/python3
"""Simulation-only. Exactly one paired, stamped world Twist per update."""
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from collision_guard import CollisionGuard
from dls_math import velocity, FRAMES, SIDES
from dls_guard import MAX_AGE, stamp


class Controller(Node):
    def __init__(self, folder):
        super().__init__('dls_controller', namespace='/openarm_demo')
        self.cfg = json.loads((folder/'arms.json').read_text())
        self.guard = CollisionGuard(folder, self.cfg)
        self.ready = np.vstack([self.cfg[s]['initial'] for s in SIDES])
        self.names = [n for s in SIDES for n in FRAMES[s].names]
        self.epoch = self.pub = self.state = None
        self.held = True
        self.tripped = False
        self.feedback_at = self.status_at = 0.
        self.pending = {}
        self.last = self.sent = self.applied = 0
        self.h = .10
        self.last_v = np.zeros((2,7))
        self.test = '--benchmark' in sys.argv
        self.returning = False
        self.client = self.create_client(SetBool, 'set_hold')
        self.trace = self.create_publisher(String, 'dls/trace', 20)
        self.create_subscription(String, 'dls/ack', self.ack, 20)
        self.create_subscription(JointState, 'joint_states', self.feedback, 10)
        for side in SIDES:
            self.create_subscription(TwistStamped, 'dls/'+side+'/twist',
                                     lambda msg, side=side:self.input(side,msg), 5)
        self.create_service(SetBool, 'dls/use_120ms', self.horizon)
        if self.test:
            self.create_service(SetBool, 'dls/return_on_zero', self.reset)
        self.create_timer(.02,self.watch,clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def reset(self, req, res):
        self.returning = req.data
        res.success = True
        return res

    def horizon(self, req, res):
        res.success = bool(not self.pending and np.max(abs(self.last_v)) < 1.e-4)
        if res.success:
            self.h = .12 if req.data else .10
        return res

    def stop(self, reason):
        if not self.tripped and not self.held:
            self.get_logger().error('DLS stop: '+reason)
            self.tripped = True
            self.client.call_async(SetBool.Request(data=True))
            self.pending.clear()

    def ack(self, msg):
        info = json.loads(msg.data)
        self.status_at = time.monotonic()
        self.held = info['held']
        if self.held:
            self.pending.clear()
            self.last_v.fill(0.)
            self.returning = False
        if info['session'] != self.epoch:
            if self.pub:
                self.destroy_publisher(self.pub)
            self.epoch = info['session']
            self.pub = self.create_publisher(JointTrajectory,'dls/'+self.epoch+'/joint_trajectory',5)
            self.last = self.release = info['release']
            self.sent = self.applied = 0
            self.last_v.fill(0.)
            self.pending.clear()
            self.tripped = False
        if info['event'] == 'accepted':
            self.applied = info['source']

    def feedback(self, msg):
        t = stamp(msg.header.stamp)
        if (len(msg.name)!=14 or set(msg.name)!=set(self.names) or
                len(msg.position)!=14 or len(msg.velocity)!=14 or
                not np.isfinite([msg.position,msg.velocity]).all()):
            self.stop('invalid feedback')
            return
        if self.state and t <= self.state[0]:
            self.stop('nonmonotonic feedback')
            return
        self.feedback_at = time.monotonic()
        self.state = (t, np.array([msg.position[msg.name.index(n)] for n in self.names]).reshape(2,7))
        if self.pending and t-self.pair_t > MAX_AGE:
            self.stop('missing half')
        if self.sent > self.applied and t-self.sent > 100000000:
            self.stop('missing acknowledgement')
        self.process()

    def watch(self):
        if self.held or not self.sent:
            return
        now = time.monotonic()
        if now-min(self.feedback_at,self.status_at) > .5:
            self.stop('stale simulation')
        elif self.pending and now-self.pending_at > .35:
            self.stop('unpaired input')

    def input(self, side, msg):
        if self.held or self.tripped or not self.state:
            return
        t = stamp(msg.header.stamp)
        if t <= self.last or self.state[0]-t > MAX_AGE:
            return
        if msg.header.frame_id != 'world' or t > self.state[0]+20000000:
            self.stop('invalid input time or frame')
            return
        if self.pending:
            if t < self.pair_t:
                return
            if t != self.pair_t:
                self.stop('incomplete previous pair')
                return
            if side in self.pending:
                return
        else:
            self.pair_t, self.pending_at = t, time.monotonic()
        v,w = msg.twist.linear,msg.twist.angular
        self.pending[side] = [v.x,v.y,v.z,w.x,w.y,w.z]
        self.process()

    def sources(self):
        def writers(topic):
            return [(e.node_namespace,e.node_name) for e in self.get_publishers_info_by_topic(topic)]
        sim = [('/openarm_demo','isaac_openarm_adapter')]
        inputs = [writers('dls/'+s+'/twist') for s in SIDES]
        return (inputs[0] == inputs[1] and len(inputs[0]) == 1 and
                all(writers(topic)==sim for topic in ('joint_states','/clock','dls/ack')) and
                [(e.node_namespace,e.node_name) for e in
                 self.get_subscriptions_info_by_topic(self.pub.topic_name)]==sim and
                self.client.service_is_ready())

    def process(self):
        if self.held or self.tripped or len(self.pending)!=2 or self.pair_t>self.state[0]:
            return
        t,q = self.state
        source = self.pair_t
        xi = np.asarray([self.pending[s] for s in SIDES])
        self.pending.clear()
        if (not self.sources() or self.sent != self.applied or
                time.monotonic()-min(self.feedback_at,self.status_at)>.5):
            self.stop('endpoints, stale feedback or pending command')
            return
        started = time.monotonic()
        h = self.h
        dt = (source-self.last)/1.e9 if self.sent else .1
        try:
            values = [velocity(s,q[i],xi[i],self.cfg[s]['limits'],self.last_v[i],h,dt)
                      for i,s in enumerate(SIDES)]
            v = np.vstack([value[0] for value in values])
            if self.test and self.returning:
                if np.any(xi):
                    raise ValueError('test return requires explicit zero pair')
                # Test-only, one bounded segment per incoming paired zero.
                delta = self.ready-q
                v = delta/max(h,np.max(abs(delta))/.09)
                if np.max(abs(v-self.last_v))>2.*dt+1e-6:
                    raise ValueError('return slew')
            end = q+v*h
            fault = self.guard.check(dict(zip(SIDES,q)),{s:(h,end[i]) for i,s in enumerate(SIDES)})
            if fault:
                raise ValueError(fault)
        except (ValueError,ArithmeticError,np.linalg.LinAlgError) as error:
            self.stop(str(error))
            return
        cmd = JointTrajectory(joint_names=self.names)
        cmd.header.frame_id = 'world'
        cmd.header.stamp = Time(nanoseconds=source).to_msg()
        point = JointTrajectoryPoint(positions=end.ravel().tolist())
        point.time_from_start.nanosec = round(h*1.e9)
        cmd.points.append(point)
        self.pub.publish(cmd)
        self.last = self.sent = source
        self.last_v = v
        self.trace.publish(String(data=json.dumps(dict(source=source, feedback=t, horizon=h,
            returning=self.returning, compute_ms=(time.monotonic()-started)*1.e3,
            input=xi.tolist(), safe=v.tolist(), diagnostics=[value[1] for value in values]))))


def main():
    if os.getenv('ROS_DOMAIN_ID')!='72' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Local Isaac simulation only')
    rclpy.init(args=[])
    node = Controller(Path(sys.argv[1]))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
