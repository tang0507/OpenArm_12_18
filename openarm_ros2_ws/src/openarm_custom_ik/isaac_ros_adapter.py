"""Bridge one-point ROS position goals to PhysX drives, measure after each step."""
import time
import numpy as np
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from geometry_msgs.msg import PointStamped, PoseStamped
from trajectory_msgs.msg import JointTrajectory


class ArmChannel:
    """Each channel only writes its own seven named joints in the shared target."""
    def __init__(self, node, side, cfg):
        self.node = node
        self.side = side
        self.names = cfg['names']
        self.limits = np.array(cfg['limits'])
        self.indices = [node.names.index(name) for name in self.names]
        self.wrist = list(node.arm.shared_metatype.link_names).index(f'openarm_{side}_ee_base_link')
        self.tcp_offset = np.array(cfg['tcp_offset'])
        self.tcp_rotation = np.array(cfg['tcp_quaternion'])
        self.measured = node.targets[0, self.indices].copy()
        if not np.allclose(self.measured, cfg['initial'], atol=.001):
            raise RuntimeError(f'Inspect {side} initial pose: {self.measured}')
        self.plan = None
        prefix = 'left/' if side == 'left' else ''
        self.tcp = node.create_publisher(PointStamped, prefix + 'isaac_tcp', 1)
        self.pose_pub = node.create_publisher(PoseStamped, prefix + 'isaac_pose', 1)
        if getattr(node, 'accept_manual', True):
            node.create_subscription(JointTrajectory, f'{side}_joint_trajectory_controller/joint_trajectory',
                                     self.command, 1)

    def command(self, msg):
        if self.node.held or self.node.paused or not self.node.tick:
            return
        # IK stamps each immediate goal with the feedback used for solving.
        # After a release, even a delayed pre-stop solve must be discarded.
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.node.released_ns or stamp > Time(seconds=self.node.now).nanoseconds:
            self.node.get_logger().warning('Discarded stale or future trajectory')
            return
        if (set(msg.joint_names) != set(self.names) or len(msg.joint_names) != 7
                or len(msg.points) != 1):
            self.node.get_logger().warning('Expected one immediate seven-axis position goal')
            return
        point = msg.points[0]
        if len(point.positions) != 7 or point.velocities or point.accelerations or point.effort:
            self.node.get_logger().warning('Only seven position commands are supported')
            return
        end = np.array([point.positions[msg.joint_names.index(n)] for n in self.names])
        duration = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
        if (duration <= 0 or not np.isfinite(end).all() or
                np.any(end < self.limits[:, 0]) or np.any(end > self.limits[:, 1])):
            self.node.get_logger().warning('Invalid trajectory time or position')
            return
        # Recheck with the latest measured positions and actual remaining times.
        current = {s: c.measured for s, c in self.node.channels.items()}
        pending = {}
        for side, channel in self.node.channels.items():
            if channel.plan is not None:
                start, seconds, _, goal = channel.plan
                pending[side] = (start + seconds - self.node.now, goal)
        pending[self.side] = (duration, end)
        error = self.node.collision.check(current, pending)
        if error:
            self.node.get_logger().warning(error + ' | adapter rejected trajectory')
            return
        self.plan = (self.node.now, duration, self.measured.copy(), end)

    def update(self, q):
        self.measured = q[self.indices]
        if self.plan is not None:
            start, duration, begin, end = self.plan
            fraction = min(1., (self.node.now - start) / duration)
            self.node.targets[0, self.indices] = begin + (end - begin) * fraction
            if fraction == 1.:
                self.plan = None

    def publish_pose(self, links, stamp):
        # Independent world-space measurement: transform the tool point by
        # the actual PhysX wrist transform (xyzw), without the IK/FK solver.
        pose = links[self.wrist].astype(float)
        v, w = pose[3:6], pose[6]
        offset = self.tcp_offset
        xyz = pose[:3] + offset + 2 * np.cross(v, np.cross(v, offset) + w * offset)
        tcp = PointStamped()
        tcp.header.stamp = stamp
        tcp.header.frame_id = 'world'
        tcp.point.x, tcp.point.y, tcp.point.z = xyz.tolist()
        self.tcp.publish(tcp)
        # world->wrist times wrist->palm, both quaternions in xyzw order.
        u, s = self.tcp_rotation[:3], self.tcp_rotation[3]
        quat = np.r_[w*u + s*v + np.cross(v, u), w*s - v@u]
        measured = PoseStamped(header=tcp.header)
        measured.pose.position = tcp.point
        rot = measured.pose.orientation
        rot.x, rot.y, rot.z, rot.w = (quat / np.linalg.norm(quat)).tolist()
        self.pose_pub.publish(measured)


class Adapter(Node):
    def __init__(self, arm, cfg, collision):
        super().__init__('isaac_openarm_adapter', namespace='/openarm_demo')
        self.arm = arm
        self.collision = collision
        self.world_index = (list(arm.shared_metatype.link_names).index('world')
                            if collision.lab else None)
        self.world_reference = None
        self.names = list(arm.shared_metatype.dof_names)
        self.instance = np.array([0], dtype=np.uint32)
        self.targets = arm.get_dof_positions().copy()
        expected = [f'openarm_{side}_joint{i}' for side in ('right', 'left') for i in range(1, 8)]
        if sorted(self.names) != sorted(expected):
            raise RuntimeError(f'Inspect imported joints: {self.names}')
        self.now = 0.
        self.tick = 0
        self.failure = None
        self.last_guard = 0.
        self.paused = False
        self.held = False
        self.released_ns = -1
        self.hold_state = self.create_publisher(Bool, 'hold_state', 10)
        self.create_service(SetBool, 'set_hold', self.set_hold)
        self.feedback = self.create_publisher(JointState, 'joint_states', 1)
        self.clock_pub = self.create_publisher(Clock, '/clock', 1)
        self.channels = {}
        for side in ('right', 'left'):
            if cfg[side]['names'] != [f'openarm_{side}_joint{i}' for i in range(1, 8)]:
                raise RuntimeError(f'Incorrect joint configuration for {side}')
            self.channels[side] = ArmChannel(self, side, cfg[side])
        indices = {side: c.indices for side, c in self.channels.items()}
        self.get_logger().info(f'PhysX ready | names={self.names} indices={indices}')

    def set_hold(self, request, response):
        # Called on the Kit thread between physics steps. Never pause the
        # timeline: keep measuring and publishing the actual joint positions.
        if request.data and not self.held:
            self.held = True
            for channel in self.channels.values():
                channel.plan = None
            self.targets[:] = self.arm.get_dof_positions()
            if not np.isfinite(self.targets).all():
                raise RuntimeError('Cannot hold invalid PhysX positions')
            self.arm.set_dof_position_targets(self.targets, self.instance)
            # Simulation only. Cancel residual momentum without teleporting joints.
            self.arm.set_dof_velocities(np.zeros_like(self.targets), self.instance)
        elif not request.data and self.held:
            if self.paused or not self.tick:
                response.message = 'Resume the Isaac timeline before releasing'
                return response
            self.released_ns = Time(seconds=self.now).nanoseconds
            self.held = False
        self.hold_state.publish(Bool(data=self.held))
        response.success = True
        response.message = 'HOLD' if self.held else 'READY for a new command'
        self.get_logger().info(response.message)
        return response

    def pause(self):
        self.paused = True
        for channel in self.channels.values():
            channel.plan = None
            if not self.held:
                self.targets[0, channel.indices] = channel.measured

    def guard(self):
        # Discovery is independent of simulation time, even during a pause.
        if time.monotonic() - self.last_guard < .5:
            return
        self.last_guard = time.monotonic()
        for topic in ('joint_states', '/clock', '/tf', '/tf_static'):
            if self.count_publishers(topic) > 1:
                raise RuntimeError('Conflicting publisher on ' + topic)

    def step(self, dt, context):
        if self.failure:
            return
        try:
            self.after_physics(dt)
        except Exception as exc:
            # Kit catches callback exceptions. Surface them in the main loop.
            self.failure = exc

    def after_physics(self, dt):
        self.now += dt
        self.tick += 1
        self.paused = False
        q = self.arm.get_dof_positions()[0].copy()
        if not np.isfinite(q).all():
            raise RuntimeError('Invalid PhysX feedback')
        for channel in self.channels.values():
            channel.update(q)
        self.arm.set_dof_position_targets(self.targets, self.instance)
        if self.tick % 24 == 0:
            self.hold_state.publish(Bool(data=self.held))
        if self.tick % 4:
            return
        # No echo of the goal. Both samples come from the same physics step.
        stamp = Time(seconds=self.now).to_msg()
        self.clock_pub.publish(Clock(clock=stamp))
        state = JointState(name=self.names, position=q.tolist())
        state.header.stamp = stamp
        state.velocity = self.arm.get_dof_velocities()[0].tolist()
        self.feedback.publish(state)
        links = self.arm.get_link_transforms()[0]
        if self.world_index is not None:
            fixed = links[self.world_index]
            if self.world_reference is None:
                self.world_reference = fixed.copy()
                self.get_logger().info(f'Fixed table and plate on PhysX world {fixed.tolist()}')
            if not np.isfinite(fixed).all() or np.max(np.abs(fixed-self.world_reference)) > 1.e-6:
                raise RuntimeError('Fixed lab environment moved')
        for channel in self.channels.values():
            channel.publish_pose(links, stamp)
