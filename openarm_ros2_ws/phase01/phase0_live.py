#!/usr/bin/python3
"""Phase 0 only: isolated XYZ steps against an already running local Isaac demo.

No joint command publisher. Run separately from test_motion.py and test_hold.py.
The optional rosbag recorder is a passive subscriber.
"""
import json
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker


NS = '/openarm_demo'
ISAAC = NS + '/isaac_openarm_adapter'
ARMS = ('right', 'left')
HOME = {'right': (.2, -152.348, 214.4), 'left': (.2, 151.35, 213.4)}
clock = time.monotonic


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def run(node):
    states, holds = [], []
    trajectories = {s: [] for s in ARMS}
    status = {s: '' for s in ARMS}
    pub, commands, targets = {}, {}, {}
    client = node.create_client(SetBool, 'set_hold')
    me = node.get_fully_qualified_name()

    def state(m):
        t = clock()
        require(len(m.position) == len(m.velocity) == len(m.name) == len(set(m.name)) == 14,
                'Expected one complete dual-arm state')
        index = [m.name.index(f'openarm_{s}_joint{i}') for s in ARMS for i in range(1, 8)]
        q = np.asarray(m.position)[index].reshape(2, 7)
        v = np.asarray(m.velocity)[index].reshape(2, 7)
        stamp = m.header.stamp.sec + m.header.stamp.nanosec/1e9
        require(np.isfinite([q, v]).all() and (not states or stamp > states[-1][1]),
                'Invalid or non-increasing feedback')
        states.append((t, stamp, q, v))

    node.create_subscription(JointState, 'joint_states', state, 30)
    node.create_subscription(Bool, 'hold_state', lambda m: holds.append((clock(), m.data)), 10)
    for s in ARMS:
        prefix = 'left/' if s == 'left' else ''
        targets[s] = prefix + 'target_mm'
        commands[s] = s + '_joint_trajectory_controller/joint_trajectory'
        pub[s] = node.create_publisher(Point, targets[s], 1)
        node.create_subscription(JointTrajectory, commands[s],
                                 lambda m, s=s: trajectories[s].append((clock(), m)), 10)
        node.create_subscription(Marker, prefix + 'status',
                                 lambda m, s=s: status.update({s: m.text}), 5)

    def wait(test, timeout=10.):
        end = clock() + timeout
        while not test():
            require(clock() < end, f'Timeout: {status}')
            rclpy.spin_once(node, timeout_sec=.02)

    def dwell(seconds):
        until = states[-1][1] + seconds
        wait(lambda: states[-1][1] >= until)

    def endpoints(topic, writers):
        getter = (node.get_publishers_info_by_topic if writers else
                  node.get_subscriptions_info_by_topic)
        return [e.node_namespace.rstrip('/') + '/' + e.node_name for e in getter(topic)]

    def check_graph():
        for topic in ('joint_states', '/clock', 'hold_state'):
            require(endpoints(topic, True) == [ISAAC], 'Wrong source: ' + topic)
        for topic in ('/tf', '/tf_static'):
            require(endpoints(topic, True) == [NS+'/robot_state_publisher'], 'Unexpected TF')
        require('controller_manager' not in node.get_node_names(), 'Controller manager detected')
        require('openarm_ik_view' in node.get_node_names(), 'RViz absent')
        for side in ARMS:
            ik = NS + ('/left_palm_ik' if side == 'left' else '/palm_ik')
            for topic, writer, reader in ((commands[side], ik, ISAAC), (targets[side], me, ik)):
                require(endpoints(topic, True) == [writer], 'Conflicting writer: ' + topic)
                actual = [e for e in endpoints(topic, False)
                          if e not in (me, '/rosbag2_recorder')]
                require(actual == [reader], f'Unexpected readers: {topic} {actual}')
        require(clock()-states[-1][0] < .5 and clock()-holds[-1][0] < .75,
                'Missing fresh feedback')

    def angle(side, sample=-1):
        return states[sample][2][ARMS.index(side)]

    def issue(side, dz, bad=False):
        check_graph()
        require(not holds[-1][1], 'Hold is active')
        x, y, z = HOME[side]
        start = clock()
        pub[side].publish(Point(x=1900. if bad else x, y=y, z=z+dz))
        return start

    def arrived(side):
        cmd = trajectories[side][-1][1]
        require(list(cmd.joint_names) == [f'openarm_{side}_joint{i}' for i in range(1, 8)],
                'Unknown command order')
        return (np.max(abs(angle(side) - cmd.points[0].positions)) < .0001 and
                np.max(abs(states[-1][3][ARMS.index(side)])) < .001)

    def normal(side, dz):
        other = ARMS[1-ARMS.index(side)]
        before = {s: len(trajectories[s]) for s in ARMS}
        initial, idle = angle(side), angle(other)
        i = len(states)
        t = issue(side, dz)
        wait(lambda: len(trajectories[side]) == before[side]+1)
        t_cmd, msg = trajectories[side][-1]
        wait(lambda: np.max(abs(angle(side)-initial)) > .001)
        j = next(k for k in range(i, len(states)) if np.max(abs(angle(side, k)-initial)) > .001)
        wait(lambda: arrived(side))
        dwell(.15)
        drift = max(float(np.max(abs(angle(other, k)-idle))) for k in range(i, len(states)))
        require(drift < .001 and len(trajectories[other]) == before[other], 'Other arm moved')
        stamp = msg.header.stamp
        return dict(side=side, z_offset_mm=dz, idle_max_rad=drift,
                    trajectory_ms=(t_cmd-t)*1000, first_motion_ms=(states[j][0]-t)*1000,
                    source_sim_ns=stamp.sec*10**9+stamp.nanosec)

    wait(lambda: len(states) >= 60 and holds and client.service_is_ready() and all(status.values()))
    check_graph()
    require(not holds[-1][1] and np.max(abs(states[-1][2])) < .001, 'Need both arms down')
    report = {'timing': [], 'overlap': [], 'hold': []}
    for _ in range(4):
        for side in ARMS:
            for dz in (30., 0.):
                report['timing'].append(normal(side, dz))

    for side in ARMS:
        for bad in (True, False):
            n = len(trajectories[side])
            issue(side, 60.)
            wait(lambda: len(trajectories[side]) == n+1 and angle(side)[3] > .17)
            old = trajectories[side][-1][1].points[0].positions[3]
            start = float(angle(side)[3])
            require(.1 < start < .5 < old, 'Not in flight')
            k = len(states)
            issue(side, 30. if bad else 0., bad)
            if bad:
                wait(lambda: 'converge' in status[side])
            else:
                wait(lambda: len(trajectories[side]) == n+2)
            wait(lambda: arrived(side))
            dwell(.2)
            require(len(trajectories[side]) == n + (1 if bad else 2), 'Unexpected trajectory')
            peak = max(float(angle(side, j)[3]) for j in range(k, len(states)))
            require(bad or peak < old-.05, 'Replacement did not interrupt the previous goal')
            report['overlap'].append(dict(side=side, rejected=bad, old_j4=old, start_j4=start,
                                          peak_j4=peak, end_j4=float(angle(side)[3])))
            if bad:
                normal(side, 0.)

    def set_hold(value):
        check_graph()
        offset = len(holds)
        t = clock()
        future = client.call_async(SetBool.Request(data=value))
        wait(lambda: future.done())
        t_ack = clock()
        require(future.result().success, 'HOLD service failed')
        wait(lambda: len(holds) > offset and holds[-1][1] == value)
        return t, t_ack

    for _ in range(3):
        for side in ARMS:
            issue(side, 60.)
        wait(lambda: min(states[-1][2][:, 3]) > .18)
        pre = states[-1][2].copy()
        require(max(pre[:, 3]) < .55 and min(states[-1][3][:, 3]) > .1, 'Not both moving')
        k = len(states)
        t, ack = set_hold(True)
        dwell(1.1)
        stopped = next(i for i in range(k, len(states)-2)
                       if all(np.max(abs(row[3])) < .001 for row in states[i:i+3]))
        fixed = states[stopped][2]
        counts = [len(trajectories[s]) for s in ARMS]
        require(holds[-1][1] and max(fixed[:, 3]) < .95, 'Failed to stop in flight')
        set_hold(False)
        dwell(1.2)
        drift = np.max(np.abs(np.array([row[2] for row in states[stopped:]])-fixed), axis=(0, 2))
        require(max(drift) < 1e-4 and counts == [len(trajectories[s]) for s in ARMS], 'Replay')
        report['hold'].append(dict(ack_ms=(ack-t)*1000, first_still_ms=(states[stopped][0]-t)*1000,
                                   drift_rad=drift.tolist(), pre_j4=pre[:, 3].tolist(),
                                   stopped_j4=fixed[:, 3].tolist()))
        for side in ARMS:
            normal(side, 0.)
    check_graph()
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    require(os.getenv('ROS_LOCALHOST_ONLY') == '1' and os.getenv('ROS_DOMAIN_ID') == '72',
            'Local simulation domain 72 only')
    rclpy.init(args=[])
    probe = rclpy.create_node('phase0_probe', namespace=NS)
    try:
        run(probe)
    finally:
        probe.destroy_node()
        rclpy.shutdown()
