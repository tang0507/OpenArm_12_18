"""Check the running virtual demo's marker, topics, controller feedback and TF."""
import sys
from phase15.home import right as home, left as left_home, point, folder
import time

import numpy as np
import PyKDL as kdl
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from trajectory_msgs.msg import JointTrajectory
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import InteractiveMarkerFeedback as Feedback, Marker
from sensor_msgs.msg import JointState


isaac = '--isaac' in sys.argv
rclpy.init(args=[])
node = rclpy.create_node('test_palm', namespace='/openarm_demo')
if isaac:
    node.set_parameters([Parameter('use_sim_time', value=True)])
b = Buffer()
listener = TransformListener(b, node)
target = node.create_publisher(Point, 'target_mm', 1)
mouse = node.create_publisher(Feedback, 'palm/feedback', 1)
logs = []
states = []
samples = []
commands = []
trajectory = 'right_joint_trajectory_controller/joint_trajectory'
if isaac:
    left_poses, left_samples, left_commands, left_logs = [], [], [], []
    left_trajectory = 'left_joint_trajectory_controller/joint_trajectory'
    left_target = node.create_publisher(Point, 'left/target_mm', 1)
    left_pose_target = node.create_publisher(PoseStamped, 'left/target_pose', 1)
    left_mouse = node.create_publisher(Feedback, 'left/palm/feedback', 1)
    node.create_subscription(Marker, 'left/status', lambda m: left_logs.append(m.text), 2)
    node.create_subscription(JointTrajectory, left_trajectory, left_commands.append, 2)
    node.create_subscription(PoseStamped, 'left/isaac_pose', left_poses.append, 2)
    node.create_subscription(PointStamped, 'left/isaac_tcp', lambda m: left_samples.append(
        np.array([m.point.x, m.point.y, m.point.z]) * 1000), 2)
    poses = []
    pose_target = node.create_publisher(PoseStamped, 'target_pose', 1)
    node.create_subscription(PoseStamped, 'isaac_pose', poses.append, 2)
    node.create_subscription(PointStamped, 'isaac_tcp', lambda m: samples.append(
        np.array([m.point.x, m.point.y, m.point.z]) * 1000), 2)
    node.create_subscription(JointTrajectory, trajectory, commands.append, 2)
node.create_subscription(Marker, 'status', lambda m: logs.append(m.text), 2)
node.create_subscription(JointState, 'joint_states', lambda m: states.append(m), 1)


def wait_for(test):
    end = time.monotonic() + (20 if isaac else 8)
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
        if test():
            return
    raise RuntimeError((logs[-2:], len(states), node.get_topic_names_and_types()))


def reached(xyz, desired=None, *, left=False):
    frame = 'left_palm_reference' if left else 'a725_palm_reference'
    try:
        result = b.lookup_transform('world', frame, rclpy.time.Time())
    except TransformException:
        return False
    p = result.transform.translation
    tf_xyz = np.array([p.x, p.y, p.z])*1000
    if np.linalg.norm(tf_xyz - xyz) >= .02:
        return False
    if isaac:
        actual = left_samples if left else samples
        rotations = left_poses if left else poses
        if desired is not None:
            if not rotations:
                return False
            for quat in (rotations[-1].pose.orientation, result.transform.rotation):
                rotation = kdl.Rotation.Quaternion(quat.x, quat.y, quat.z, quat.w)
                if np.rad2deg(kdl.diff(rotation, desired).Norm()) >= .02:
                    return False
        if not actual or np.linalg.norm(actual[-1] - xyz) >= .02:
            return False
        if np.linalg.norm(tf_xyz - actual[-1]) >= .02:
            return False
        print(frame, 'PhysX mm', actual[-1].round(5), 'TF mm', tf_xyz.round(5), flush=True)
    return True


wait_for(lambda: states and logs and target.get_subscription_count() and mouse.get_subscription_count())
if isaac:
    wait_for(lambda: samples and node.count_publishers(trajectory) == 1)
    wait_for(lambda: poses and pose_target.get_subscription_count())
    # DDS can deliver data before endpoint node names have been discovered.
    wait_for(lambda: left_poses and left_samples and left_logs and all(
        pub.get_subscription_count() for pub in (left_target, left_mouse, left_pose_target)))
    for name in ('joint_states', 'isaac_tcp', 'isaac_pose', 'left/isaac_tcp', 'left/isaac_pose', '/clock'):
        wait_for(lambda: any(p.node_name == 'isaac_openarm_adapter'
                             for p in node.get_publishers_info_by_topic(name)))
        pubs = node.get_publishers_info_by_topic(name)
        assert [(p.node_namespace, p.node_name) for p in pubs] == [
            ('/openarm_demo', 'isaac_openarm_adapter')], (name, pubs)
    for channel in (trajectory, left_trajectory):
        wait_for(lambda: any(s.node_name == 'isaac_openarm_adapter'
                             for s in node.get_subscriptions_info_by_topic(channel)))
    assert 'controller_manager' not in node.get_node_names()
    print('Verified sole Isaac state and clock source', flush=True)
print('Initial status', logs[-1], flush=True)
if isaac:
    initial_counts = len(commands), len(left_commands)
    left_target.publish(point(left_home))
    target.publish(Point(x=home[0], y=home[1], z=home[2]))
    # Already at zero on a fresh launch: the original states can arrive before
    # the two home commands. Observe both before measuring arm independence.
    wait_for(lambda: len(commands) > initial_counts[0] and len(left_commands) > initial_counts[1])
    wait_for(lambda: np.max(np.abs(states[-1].position)) < .001 and
             reached(home) and reached(left_home, left=True))
    left_before = len(left_commands)
    lift = Feedback(marker_name='palm', event_type=Feedback.POSE_UPDATE)
    lift.header.frame_id = 'world'
    lift.pose.orientation.w = 1.
    lift.pose.position = point(home,30,meters=True)
    samples.clear()
    mouse.publish(Feedback(marker_name='palm', event_type=Feedback.MOUSE_DOWN))
    mouse.publish(lift)
    wait_for(lambda: reached(home + [0, 0, 30.]))
    assert any(1. < v[2]-home[2] < 29. for v in samples), 'No lift from extension'
    print('Drag from straight down reached', flush=True)
    for rpy in [(-90, 0, 90), (-85, 5, 95)]:
        msg = PoseStamped()
        msg.header.frame_id = 'world'
        msg.pose.position = lift.pose.position
        desired = kdl.Rotation.RPY(*np.deg2rad(rpy))
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = desired.GetQuaternion()
        poses.clear()
        samples.clear()
        pose_target.publish(msg)
        wait_for(lambda: reached(home + [0, 0, 30.], desired))
        print('PhysX and TF reached RPY', rpy, flush=True)
    count = len(commands)
    msg.pose.position.z = home[2]/1000
    o.x, o.y, o.z, o.w = kdl.Rotation.RPY(0., 0., -np.pi/2).GetQuaternion()
    pose_target.publish(msg)
    wait_for(lambda: 'Pose IK failed' in logs[-1])
    assert len(commands) == count and reached(home + [0, 0, 30.], desired)
    print('Incompatible pose rejected without XYZ fallback', flush=True)
for x in (352., 357.):
    samples.clear()
    before = len(states)
    target.publish(Point(x=x, y=-380., z=522.8))
    wait_for(lambda: reached([x, -380., 522.8]))
    if isaac and x == 357.:
        assert any(352.1 < sample[0] < 356.9 for sample in samples), 'No intermediate PhysX pose'
        assert len(states) > before and states[-1].position != states[before-1].position
    print('Reached', x, flush=True)
feedback = Feedback(marker_name='palm', event_type=Feedback.POSE_UPDATE)
feedback.header.frame_id = 'world'
feedback.pose.orientation.w = 1.
feedback.pose.position = Point(x=.357, y=-.380, z=.5328)
samples.clear()
mouse.publish(feedback)
wait_for(lambda: reached([357., -380., 532.8]))
print('Drag feedback reached', flush=True)
count = len(commands)
target.publish(Point(x=1900., y=-380., z=522.8))
wait_for(lambda: 'converge' in logs[-1])
assert reached([357., -380., 532.8])
if isaac:
    assert len(commands) == count and count >= 3, 'Unexpected trajectory count'
print('Unreachable point rejected', flush=True)
samples.clear()
end = home if isaac else np.array([352., -380., 522.8])
target.publish(Point(x=end[0], y=end[1], z=end[2]))
wait_for(lambda: reached(end) and (not isaac or np.max(np.abs(states[-1].position)) < .001))
print('Returned to start', flush=True)
if isaac:
    def max_angle(side, state):
        return max(abs(q) for name, q in zip(state.name, state.position)
                   if name.startswith(f'openarm_{side}_joint'))

    assert len(left_commands) == left_before
    right_before, start = len(commands), len(states)
    left_lift = left_home + [0, 0, 30.]
    left_target.publish(point(left_home,30))
    wait_for(lambda: reached(left_lift, left=True))
    msg = PoseStamped()
    msg.header.frame_id = 'world'
    msg.pose.position = point(left_home,30,meters=True)
    desired = kdl.Rotation.RPY(*np.deg2rad([85., 5., -95.]))
    o = msg.pose.orientation
    o.x, o.y, o.z, o.w = desired.GetQuaternion()
    left_pose_target.publish(msg)
    wait_for(lambda: reached(left_lift, desired, left=True))
    feedback.pose.position = point(left_home,30,10,True)
    left_mouse.publish(Feedback(marker_name='palm', event_type=Feedback.MOUSE_DOWN))
    left_mouse.publish(feedback)
    wait_for(lambda: reached(left_lift + [10., 0., 0.], left=True))
    count = len(left_commands)
    left_target.publish(Point(x=1900., y=151.35, z=243.4))
    wait_for(lambda: 'converge' in left_logs[-1])
    assert len(left_commands) == count and len(commands) == right_before
    assert all(max_angle('right', s) < .001 for s in states[start:])
    print('Left XYZ, RPY, drag and unreachable goal passed with right held', flush=True)

    # Start the second command during the first trajectory, in both orders.
    for first, second in [('left', 'right'), ('right', 'left')]:
        left_target.publish(point(left_home))
        target.publish(point(home))
        wait_for(lambda: np.max(np.abs(states[-1].position)) < .001 and
                 reached(home) and reached(left_home, left=True))
        goals = {'left': (left_target, point(left_home,60)),
                 'right': (target, point(home,60))}
        goals[first][0].publish(goals[first][1])
        wait_for(lambda: .12 < max_angle(first, states[-1]) < .6)
        goals[second][0].publish(goals[second][1])
        wait_for(lambda: max_angle(second, states[-1]) > .05 and max_angle(first, states[-1]) < .95)
        wait_for(lambda: reached(home + [0, 0, 60.]))
        wait_for(lambda: reached(left_home + [0, 0, 60.], left=True))
        print(f'Overlapping {first} then {second} passed', flush=True)
    for side, history in [('left', left_commands), ('right', commands)]:
        assert all(list(c.joint_names) == [f'openarm_{side}_joint{i}' for i in range(1, 8)]
                   for c in history)
    left_target.publish(point(left_home))
    target.publish(point(home))
    wait_for(lambda: np.max(np.abs(states[-1].position)) < .001 and
             reached(home) and reached(left_home, left=True))
    print('Dual arms returned to start', flush=True)

    # The torso is reachable by IK. A blocked command must never reach DDS.
    counts = len(commands), len(left_commands)
    target.publish(Point(x=0., y=0., z=300.))
    wait_for(lambda: 'Collision' in logs[-1] and 'body_link0' in logs[-1])
    feedback.pose.position = Point(x=0., y=0., z=.299)
    left_mouse.publish(Feedback(marker_name='palm', event_type=Feedback.MOUSE_DOWN))
    left_mouse.publish(feedback)
    wait_for(lambda: 'Collision' in left_logs[-1] and 'body_link0' in left_logs[-1])
    assert counts == (len(commands), len(left_commands))
    assert np.max(np.abs(states[-1].position)) < .001
    print('Torso blocked for right XYZ and left drag, zero trajectories', flush=True)

    # Each goal is clear in isolation. Only the first may enter the shared space.
    right_count, left_count = counts
    target.publish(Point(x=250., y=0., z=400.))
    wait_for(lambda: len(commands) > right_count)
    left_target.publish(Point(x=250., y=-1., z=399.))
    wait_for(lambda: 'Collision' in left_logs[-1] and 'right_' in left_logs[-1]
             and 'left_' in left_logs[-1])
    wait_for(lambda: reached([250., 0., 400.]))
    assert len(left_commands) == left_count and max_angle('left', states[-1]) < .001
    print('Opposing target rejected while right reached its goal', flush=True)
    target.publish(point(home))
    wait_for(lambda: np.max(np.abs(states[-1].position)) < .001 and reached(home))
    print('Recovered after collision rejection', flush=True)
node.destroy_node()
rclpy.shutdown()
