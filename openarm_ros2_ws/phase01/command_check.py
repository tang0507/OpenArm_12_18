"""In-memory callback contracts. No node, transport, timeline or physics engine."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from collision_guard import SIDES
from ik_node import Demo
from isaac_ros_adapter import Adapter, ArmChannel
from model import ArmFrame, DOWN, DOWN_XYZ


def fixture(arms, guard):
    # Interleave axes in the order seen in evidence/collision_motion.txt.
    names = [name for pair in zip(arms['left']['names'], arms['right']['names'])
             for name in pair]
    node = SimpleNamespace(
        held=False, paused=False, tick=240, now=1., released_ns=-1,
        names=names, targets=np.zeros((1, 14)), instance=np.array([0], np.uint32),
        arm=Mock(), get_logger=Mock(), hold_state=Mock(), collision=guard,
        create_publisher=lambda *args: Mock(), create_subscription=Mock(),
        feedback=Mock(), clock_pub=Mock())
    node.arm.shared_metatype.link_names = [f'openarm_{s}_ee_base_link' for s in SIDES]
    node.channels = {s: ArmChannel(node, s, arms[s]) for s in SIDES}
    return node


def check_feedback(arms, guard):
    """Probe discrete callback inputs, not a running physics loop."""
    q = np.arange(1., 15.) * .001
    dq = np.arange(14., 0., -1.) * -.01
    by_side = dict(right=q[1::2], left=q[0::2])
    frames = guard.frames(np.array([np.r_[by_side['right'], by_side['left']]]))[0]
    wrists = [frames[7], frames[14]]
    links = np.array([np.r_[f[:, 3], Rotation.from_matrix(f[:, :3]).as_quat()]
                      for f in wrists])
    errors, receipts = {}, {}
    for tick in (3, 4, 23, 24, 25):
        node = fixture(arms, guard)
        node.tick, node.now = tick-1, (tick-1)/240.
        node.arm.get_dof_positions.return_value = q[None, :]
        node.arm.get_dof_velocities.return_value = dq[None, :]
        node.arm.get_link_transforms.return_value = links[None, :, :]
        Adapter.after_physics(node, 1./240.)
        count = int(tick % 4 == 0)
        assert node.feedback.publish.call_count == node.clock_pub.publish.call_count == count
        assert node.hold_state.publish.call_count == int(tick == 24)
        receipts[str(tick)] = dict(feedback=count, hold=node.hold_state.publish.call_count)
        if not count:
            continue
        msg = node.feedback.publish.call_args.args[0]
        np.testing.assert_array_equal(msg.position, q)
        np.testing.assert_array_equal(msg.velocity, dq)
        assert msg.header.stamp == node.clock_pub.publish.call_args.args[0].clock
        for side, ch in node.channels.items():
            demo = SimpleNamespace(isaac=True, last_stamp=0, frame=ArmFrame(side),
                                   guard=guard, warning='', sync_target=False)
            Demo.state(demo, msg)
            np.testing.assert_array_equal(demo.q, by_side[side])
            for s in SIDES:
                np.testing.assert_array_equal(demo.current[s], by_side[s])
            pose = ch.pose_pub.publish.call_args.args[0]
            tcp = ch.tcp.publish.call_args.args[0]
            assert pose.header.frame_id == 'world'
            assert pose.header.stamp == tcp.header.stamp == msg.header.stamp
            assert pose.pose.position == tcp.point
            p, r = demo.frame.fk(demo.q)
            quat = pose.pose.orientation
            actual = Rotation.from_quat([quat.x, quat.y, quat.z, quat.w])
            dp = np.linalg.norm(p - [tcp.point.x, tcp.point.y, tcp.point.z])
            dr = (actual * Rotation.from_matrix(r).inv()).magnitude()
            assert dp < 1e-5 and dr < 1e-5
            errors[side] = dict(position_m=float(dp), angle_rad=float(dr))
            Demo.state(demo, msg)
            assert demo.q is None  # duplicate stamp
    return dict(tick_probes=receipts, tcp_vs_fk=errors, duplicate_stamp_blocked=True)


def message(channel, q, duration=.12, stamp=1.):
    point = JointTrajectoryPoint(positions=q.tolist(),
                                 time_from_start=Duration(seconds=duration).to_msg())
    msg = JointTrajectory(joint_names=channel.names, points=[point])
    msg.header.stamp = Time(seconds=stamp).to_msg()
    return msg


def check_ik(side, arms, guard):
    arm = ArmFrame(side)
    limits = np.array(arms[side]['limits'])
    # Run the actual IK and collision test. Capture the outgoing message in memory.
    demo = SimpleNamespace(
        frame=arm, q=DOWN.copy(), current={s: DOWN.copy() for s in SIDES},
        side=side, limits=limits, solver_limits=arm.reflect_limits(limits),
        blocked=lambda: False, isaac_ready=lambda: True, isaac=True, fixed=False,
        command=Mock(), warning='', last_stamp=10**9, plans={}, guard=guard,
        get_logger=Mock(), reset_marker=Mock())
    durations = {}
    for mm in (1, 60):
        Demo.move(demo, arm.world(DOWN_XYZ + [0., 0., mm/1000]), False)
        assert not demo.warning
        msg = demo.command.publish.call_args.args[0]
        p, = msg.points
        t = Duration.from_msg(p.time_from_start).nanoseconds * 1.e-9
        assert msg.joint_names == arm.names and not p.velocities
        assert abs(t - max(.12, max(np.abs(p.positions))/1.2)) < 2e-9
        durations[str(mm)] = t
    assert abs(durations['1']-.12) < 1e-9 and durations['60'] > .12
    previous = demo.plans[side]
    Demo.move(demo, np.array([0., 0., .299 if arm.left else .300]), False)
    assert 'body_link0' in demo.warning and demo.command.publish.call_count == 2
    assert demo.plans[side] is previous
    return dict(lift_mm_to_seconds=durations, rejected=demo.warning,
                rejected_extra_messages=0, old_ik_plan_retained=True)


def check_channel(side, arms, guard):
    # Stateless time probes. Feedback is supplied explicitly, never generated
    # from interpolated references or integrated forward as a plant.
    j1 = np.eye(7)[0]
    probes = {}
    for duration in (.12, .10):
        node = fixture(arms, guard)
        channel = node.channels[side]
        channel.command(message(channel, .012*j1, duration))
        assert channel.plan is not None
        node.now = 1.1
        channel.update(np.zeros(14))
        ref = float(node.targets[0, channel.indices[0]])
        assert abs(ref - .012 * min(.1/duration, 1.)) < 1e-12
        probes[str(duration)] = dict(j1_target_at_100ms=ref, fraction=ref/.012)

    node = fixture(arms, guard)
    ch = node.channels[side]
    other = node.channels['right' if side == 'left' else 'left']
    ch.command(message(ch, .012*j1))
    other.command(message(other, .005*j1, .25))
    previous, peer = ch.plan, other.plan
    assert previous is not None and peer is not None
    node.now = 1.1
    sample = np.zeros(14)
    sample[ch.indices[0]] = .008
    ch.update(sample)
    ch.command(message(ch, -.004*j1, stamp=node.now))
    assert ch.plan is not previous and other.plan is peer
    np.testing.assert_allclose(ch.plan[2], .008*j1)
    np.testing.assert_allclose(ch.plan[3], -.004*j1)
    node.now = 1.16
    ch.update(sample)
    midpoint = float(node.targets[0, ch.indices[0]])
    assert abs(midpoint - .002) < 1e-12

    # Reject a new goal on the very same arm with a still-pending valid plan.
    node = fixture(arms, guard)
    ch = node.channels[side]
    ch.command(message(ch, .12*j1, .4))
    previous = ch.plan
    assert previous is not None
    node.now = 1.1
    ch.update(np.zeros(14))
    before = float(node.targets[0, ch.indices[0]])
    sweep = ArmFrame(side).signs * np.deg2rad([-49, 30, -88, 110, 30, 18, 51])
    invalid = message(ch, j1*.01, stamp=node.now)
    invalid.points[0].velocities = [0.]*7
    warnings = []
    for new, reason in [(invalid, 'position commands'),
                        (message(ch, 5*j1, stamp=node.now), 'Invalid trajectory'),
                        (message(ch, sweep, 2., node.now), 'body_link0')]:
        logger = node.get_logger()
        logger.warning.reset_mock()
        ch.command(new)
        logger.warning.assert_called_once()
        warnings.append(logger.warning.call_args.args[0])
        assert reason in warnings[-1] and ch.plan is previous
    node.now = 1.2
    ch.update(np.zeros(14))
    after = float(node.targets[0, ch.indices[0]])
    np.testing.assert_allclose([before, after], [.03, .06])

    # Characterize the current absence of monotonicity checks outside HOLD.
    ch.command(message(ch, .04*j1, stamp=1.19))
    assert ch.plan[3][0] == .04
    ch.command(message(ch, .02*j1, stamp=1.05))
    reordered = bool(ch.plan[3][0] == .02)
    return dict(probes=probes, replacement=dict(start=.008, end=-.004, midpoint=midpoint,
                                                other_plan_retained=True),
                refusal=dict(warnings=warnings, retained_j1_references=[before, after]),
                older_stamp_replaced_newer=reordered)


def check_hold(arms, guard):
    node = fixture(arms, guard)
    for ch in node.channels.values():
        ch.command(message(ch, .12*np.eye(7)[0], .4))
        assert ch.plan is not None
    snapshot = np.zeros((1, 14))
    snapshot[0, :2] = [-.018, .022]
    node.arm.get_dof_positions.return_value = snapshot
    node.now = 1.1
    assert Adapter.set_hold(node, SetBool.Request(data=True), SetBool.Response()).success
    assert node.held and all(c.plan is None for c in node.channels.values())
    node.arm.set_dof_position_targets.assert_called_once()
    np.testing.assert_array_equal(node.arm.set_dof_position_targets.call_args.args[0], snapshot)
    node.arm.set_dof_velocities.assert_called_once()
    np.testing.assert_array_equal(node.arm.set_dof_velocities.call_args.args[0], np.zeros((1, 14)))
    for ch in node.channels.values():
        ch.command(message(ch, DOWN, stamp=1.1))
        assert ch.plan is None
    node.now = 1.25
    assert Adapter.set_hold(node, SetBool.Request(data=False), SetBool.Response()).success
    assert not node.held and node.released_ns == 1250000000
    node.now = 1.5
    for ch in node.channels.values():
        assert ch.plan is None
        for old_stamp in (1., 1.25):
            ch.command(message(ch, DOWN, stamp=old_stamp))
            assert ch.plan is None
        ch.update(snapshot[0])
        np.testing.assert_array_equal(node.targets, snapshot)
        ch.command(message(ch, DOWN, stamp=node.now))
        assert ch.plan is not None
    return dict(cancelled_plans=2, held_j1_rad=dict(left=-.018, right=.022),
                velocity_zero_request_axes=14, rejected_while_held=2,
                rejected_before_or_at_release=4, fresh_accepted=2)
