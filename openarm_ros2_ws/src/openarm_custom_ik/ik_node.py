#!/usr/bin/python3
"""One interactive IK node per arm. All target positions are in world."""
import argparse
import json
from pathlib import Path
import numpy as np
import PyKDL as kdl
import time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.utilities import remove_ros_args
from collision_guard import CollisionGuard, SIDES
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from rclpy.qos import QoSProfile
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl as Control
from visualization_msgs.msg import InteractiveMarkerFeedback as Feedback, Marker

from model import ik, ArmFrame, START, ROT, DOWN_XYZ, solve_xyz, solve_pose


def pose(xyz):
    return Pose(position=Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])),
                orientation=Quaternion(w=1.0))


class Demo(Node):
    def __init__(self, side='right', guard=None, plans=None, limits=None):
        super().__init__('left_palm_ik' if side == 'left' else 'palm_ik')
        self.isaac = self.declare_parameter('isaac', False).value
        if self.isaac != (guard is not None):
            raise RuntimeError('Isaac IK requires the live collision model')
        self.side = side
        self.guard = guard
        self.plans = plans
        self.frame = ArmFrame(self.side, guard.mount_shift[side] if guard else None)
        prefix = 'left/' if self.frame.left else ''
        self.fixed = self.declare_parameter('fixed_orientation', not self.isaac).value
        self.last_feedback = 0.
        self.last_stamp = 0
        if limits is None:
            limits = self.declare_parameter('limits', rclpy.Parameter.Type.DOUBLE_ARRAY).value
        self.limits = np.array(limits).reshape(7, 2)
        self.q = None
        self.solver_limits = self.frame.reflect_limits(self.limits)
        self.target = self.frame.world(START if self.fixed else DOWN_XYZ)
        self.target_rotation = self.frame.rotation(ROT) if self.fixed else None
        self.warning = ''
        self.command = self.create_publisher(
            JointTrajectory, f'{self.side}_joint_trajectory_controller/joint_trajectory', 1)
        self.status = self.create_publisher(Marker, prefix + 'status', 1)
        self.create_subscription(JointState, 'joint_states', self.state, 1)
        self.prefix = prefix
        self.held = None if self.isaac else False
        self.last_hold_state = 0.
        self.sync_target = False
        self.need_mouse_down = False
        self.inputs = []
        self.subscribe_goals()
        if self.isaac:
            self.create_subscription(Bool, 'hold_state', self.hold_changed, 10)
        self.server = InteractiveMarkerServer(self, '/openarm_demo/' + prefix + 'palm',
                                              feedback_sub_qos=QoSProfile(depth=10))
        marker = InteractiveMarker(name='palm', scale=0.24, pose=pose(self.target))
        marker.header.frame_id = 'world'
        for axis, direction in [('x', (0., 0., 0., 1.)), ('y', (0., 0., 1., 1.)),
                                ('z', (0., -1., 0., 1.))]:
            x, y, z, w = np.array(direction)/np.linalg.norm(direction)
            marker.controls.append(Control(name='move_'+axis, interaction_mode=Control.MOVE_AXIS,
                orientation=Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))))
        self.server.insert(marker, feedback_callback=self.drag)
        self.server.applyChanges()
        self.create_timer(.1, self.display, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(('Isaac' if self.isaac else 'Mock') +
                               f' DLS | drag XYZ or send /openarm_demo/{prefix}target_mm')

    def subscribe_goals(self):
        # Volatile subscriptions discard queued, unstamped XYZ/pose goals on release.
        for sub in self.inputs:
            self.destroy_subscription(sub)
        self.inputs = [self.create_subscription(Point, self.prefix + 'target_mm', self.point, 1)]
        if self.isaac:
            self.inputs.append(self.create_subscription(
                PoseStamped, self.prefix + 'target_pose', self.pose_goal, 1))

    def hold_changed(self, msg):
        self.last_hold_state = time.monotonic()
        if self.held == msg.data:
            return
        was_held = self.held
        self.held = msg.data
        if self.held or was_held:
            self.plans.pop(self.side, None)
            self.warning = ''
            self.target_rotation = None
            self.need_mouse_down = True
            self.sync_target = True
            if not self.held:
                self.subscribe_goals()

    def blocked(self):
        return self.isaac and (self.held is not False or self.sync_target or
                               time.monotonic() - self.last_hold_state > .75)

    def reset_marker(self):
        self.server.setPose('palm', pose(self.target))
        self.server.applyChanges()

    def state(self, msg):
        if self.isaac:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= self.last_stamp:
                self.q = None
                return
            self.last_stamp = stamp
            self.q = None
            if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
                return
        positions = dict(zip(msg.name, msg.position))
        if self.isaac:
            if set(positions) != set(self.guard.names) or not np.isfinite(msg.position).all():
                return
            angles = np.array([positions[name] for name in self.guard.names])
            self.current = dict(zip(SIDES, np.split(angles, 2)))
        if all(name in positions for name in self.frame.names):
            q = np.array([positions[name] for name in self.frame.names])
            if np.isfinite(q).all():
                self.q = q
                self.last_feedback = time.monotonic()
                if self.sync_target:
                    self.target = self.frame.fk(q)[0]
                    self.reset_marker()
                    self.sync_target = False
                if self.warning == 'Isaac feedback unavailable':
                    self.warning = ''

    def isaac_ready(self):
        if self.q is None or time.monotonic() - self.last_feedback > .75:
            self.q = None
            return False
        pubs = self.get_publishers_info_by_topic('joint_states')
        subs = self.get_subscriptions_info_by_topic(self.command.topic_name)
        return (len(pubs) == 1 and all(
            e.node_name == 'isaac_openarm_adapter' and e.node_namespace == self.get_namespace()
            for e in pubs) and any(
            e.node_name == 'isaac_openarm_adapter' and e.node_namespace == self.get_namespace()
            for e in subs))

    def drag(self, msg):
        if self.blocked():
            self.reset_marker()
            return
        if self.need_mouse_down:
            # A mouse-up from a drag started before/during HOLD is not a new command.
            if msg.event_type == Feedback.MOUSE_DOWN:
                self.need_mouse_down = False
            else:
                self.reset_marker()
            return
        if msg.event_type in (Feedback.POSE_UPDATE, Feedback.MOUSE_UP):
            p = msg.pose.position
            self.move(np.array([p.x, p.y, p.z]), msg.event_type == Feedback.MOUSE_UP)

    def point(self, msg):
        self.move(np.array([msg.x, msg.y, msg.z])/1000., True)

    def pose_goal(self, msg):
        if self.blocked():
            return
        p, o = msg.pose.position, msg.pose.orientation
        quat = np.array([o.x, o.y, o.z, o.w])
        if msg.header.frame_id != 'world' or not np.isclose(np.linalg.norm(quat), 1., atol=1e-4):
            self.warning = 'Expected world pose with unit quaternion'
            self.get_logger().warning(self.warning)
            return
        rot = kdl.Rotation.Quaternion(*(quat / np.linalg.norm(quat)))
        rotation = np.array([[rot[i, j] for j in range(3)] for i in range(3)])
        self.move(np.array([p.x, p.y, p.z]), True, rotation)

    def move(self, target, report, rotation=None):
        if self.blocked():
            return
        explicit_pose = rotation is not None
        error = ''
        if self.isaac and not self.isaac_ready():
            error = 'Isaac feedback unavailable'
        elif self.q is None or not self.command.get_subscription_count():
            error = 'Waiting for mock controller'
        elif not np.isfinite(target).all() or np.max(np.abs(target)) > 2:
            error = 'Invalid target (world mm)'
        else:
            position = self.frame.solver(target)
            seed = self.frame.signs * self.q
            if rotation is not None:
                q = solve_pose(position, self.frame.rotation(rotation), seed, self.solver_limits)
            elif self.fixed:
                rotation = self.frame.rotation(ROT)
                q = ik.solve(0, position, ROT, seed)
            else:
                q = solve_xyz(position, seed, self.solver_limits)
            if q is not None:
                q = self.frame.signs * q
            if q is None or not np.isfinite(q).all():
                error = 'Pose IK failed or outside limits' if explicit_pose else 'IK did not converge'
            elif np.any(q < self.limits[:, 0]) or np.any(q > self.limits[:, 1]):
                error = 'Outside official joint limits'
        if not error:
            seconds = max(.12, float(np.max(np.abs(q-self.q)))/1.2)
            if self.isaac:
                # Both IK nodes share pending goals, including those issued since
                # the last state message. The adapter checks again on receipt.
                now = self.last_stamp * 1e-9
                pending = {s: (finish-now, goal) for s, (finish, goal) in self.plans.items()
                           if finish > now}
                pending[self.side] = (seconds, q)
                error = self.guard.check(self.current, pending)
                if not self.isaac_ready():
                    error = 'Isaac feedback unavailable'
        if not error:
            self.target = target
            self.target_rotation = rotation
            point = JointTrajectoryPoint(positions=q.tolist(),
                time_from_start=Duration(seconds=seconds).to_msg())
            trajectory = JointTrajectory(joint_names=self.frame.names, points=[point])
            if self.isaac:
                trajectory.header.stamp.sec, trajectory.header.stamp.nanosec = divmod(
                    self.last_stamp, 10**9)
            self.command.publish(trajectory)
            if self.isaac:
                self.plans[self.side] = (now + seconds, q)
            if report:
                residual = np.linalg.norm(self.frame.fk(q)[0]-target)*1000
                self.get_logger().info(f'XYZ mm {np.round(target*1000, 2)} | '
                    f'J1-J7 deg {np.round(np.rad2deg(q), 3)} | IK {residual:.5f} mm')
        elif report or self.warning != error:
            self.get_logger().warning(error + ' | keeping previous target')
        self.warning = error
        self.reset_marker()

    def display(self):
        label = Marker(type=Marker.TEXT_VIEW_FACING, ns='dls')
        label.header.frame_id = 'world'
        y_offset = (.255 if self.frame.left else -.255) if self.isaac else 0.
        label.pose = pose([0., y_offset, .94])
        label.scale.z = .024
        label.color.r, label.color.g, label.color.b, label.color.a = .53, .95, .95, 1.
        if self.frame.left:
            label.color.r, label.color.b = .83, .52
        if self.isaac and not self.isaac_ready():
            label.text = 'Isaac feedback lost / paused' if self.last_feedback else 'Waiting for Isaac PhysX'
            label.color.r, label.color.g, label.color.b = 1., .55, .25
        elif self.blocked():
            label.text = 'HOLD - goals cancelled' if self.held else 'Waiting for hold state'
            label.color.r, label.color.g, label.color.b = 1., .3, .25
        elif self.warning or self.q is None:
            label.text = self.warning or 'Waiting for joint states'
            label.color.r, label.color.g, label.color.b = 1., .55, .25
        else:
            p, rotation = self.frame.fk(self.q)
            x, y, z = p*1000
            roll, pitch, yaw = np.rad2deg(kdl.Rotation(*rotation.flatten()).GetRPY())
            label.text = (f'Palm(mm):{x:.1f},{y:.1f},{z:.1f}\n'
                          f'RPY(deg):{roll:.1f},{pitch:.1f},{yaw:.1f}\n'
                          f'Error:{np.linalg.norm(p-self.target)*1000:.3f}mm')
            if self.target_rotation is not None:
                angle = np.linalg.norm(ik.rotation_error(rotation, self.target_rotation))
                label.text += f'/{np.rad2deg(angle):.3f}deg'
        if self.isaac:
            label.text = self.side.upper() + '\n' + label.text
        self.status.publish(label)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=Path)
    folder = parser.parse_args(remove_ros_args()[1:]).scene
    rclpy.init()
    executor = SingleThreadedExecutor()
    if folder:
        arms = json.loads((folder / 'arms.json').read_text())
        guard = CollisionGuard(folder, arms)
        plans = {}
        nodes = [Demo(side, guard, plans, arms[side]['limits']) for side in SIDES]
    else:
        nodes = [Demo()]
    try:
        for node in nodes:
            executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()
