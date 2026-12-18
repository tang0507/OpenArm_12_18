#!/usr/bin/python3
"""Interactive virtual OpenArm right arm. All target positions are in world."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point, Pose, Quaternion
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl as Control
from visualization_msgs.msg import InteractiveMarkerFeedback as Feedback, Marker

from model import ik, NAMES, START, ROT


def pose(xyz):
    return Pose(position=Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])),
                orientation=Quaternion(w=1.0))


class Demo(Node):
    def __init__(self):
        super().__init__('palm_ik')
        self.limits = np.array(self.declare_parameter(
            'limits', rclpy.Parameter.Type.DOUBLE_ARRAY).value).reshape(7, 2)
        self.q = None
        self.target = START.copy()
        self.warning = ''
        self.command = self.create_publisher(
            JointTrajectory, 'right_joint_trajectory_controller/joint_trajectory', 1)
        self.status = self.create_publisher(Marker, 'status', 1)
        self.create_subscription(JointState, 'joint_states', self.state, 1)
        self.create_subscription(Point, 'target_mm', self.point, 1)
        self.server = InteractiveMarkerServer(self, '/openarm_demo/palm')
        marker = InteractiveMarker(name='palm', scale=0.24, pose=pose(START))
        marker.header.frame_id = 'world'
        for axis, direction in [('x', (0., 0., 0., 1.)), ('y', (0., 0., 1., 1.)),
                                ('z', (0., -1., 0., 1.))]:
            x, y, z, w = np.array(direction)/np.linalg.norm(direction)
            marker.controls.append(Control(name='move_'+axis, interaction_mode=Control.MOVE_AXIS,
                orientation=Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))))
        self.server.insert(marker, feedback_callback=self.drag)
        self.server.applyChanges()
        self.create_timer(.1, self.display)
        self.get_logger().info('Mock DLS | drag XYZ or send /openarm_demo/target_mm')

    def state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in NAMES):
            q = np.array([positions[name] for name in NAMES])
            if np.isfinite(q).all():
                self.q = q

    def drag(self, msg):
        if msg.event_type in (Feedback.POSE_UPDATE, Feedback.MOUSE_UP):
            p = msg.pose.position
            self.move(np.array([p.x, p.y, p.z]), msg.event_type == Feedback.MOUSE_UP)

    def point(self, msg):
        self.move(np.array([msg.x, msg.y, msg.z])/1000., True)

    def move(self, target, report):
        error = ''
        if self.q is None or not self.command.get_subscription_count():
            error = 'Waiting for mock controller'
        elif not np.isfinite(target).all() or np.max(np.abs(target)) > 2:
            error = 'Invalid target (world mm)'
        else:
            q = ik.solve(0, target, ROT, self.q)
            if q is None or not np.isfinite(q).all():
                error = 'IK did not converge'
            elif np.any(q < self.limits[:, 0]) or np.any(q > self.limits[:, 1]):
                error = 'Outside official joint limits'
        if not error:
            self.target = target
            # Smooth the virtual arm's response to large point commands.
            seconds = max(.12, float(np.max(np.abs(q-self.q)))/1.2)
            point = JointTrajectoryPoint(positions=q.tolist(),
                time_from_start=Duration(seconds=seconds).to_msg())
            self.command.publish(JointTrajectory(joint_names=NAMES, points=[point]))
            if report:
                residual = np.linalg.norm(ik.kinematics(0, q)[0]-target)*1000
                self.get_logger().info(f'XYZ mm {np.round(target*1000, 2)} | '
                    f'J1-J7 deg {np.round(np.rad2deg(q), 3)} | IK {residual:.5f} mm')
        elif report or self.warning != error:
            self.get_logger().warning(error + ' | keeping previous target')
        self.warning = error
        self.server.setPose('palm', pose(self.target))
        self.server.applyChanges()

    def display(self):
        label = Marker(type=Marker.TEXT_VIEW_FACING, ns='dls')
        label.header.frame_id = 'world'
        label.pose = pose([0., 0., .96])
        label.scale.z = .029
        label.color.r, label.color.g, label.color.b, label.color.a = .53, .95, .95, 1.
        if self.warning or self.q is None:
            label.text = self.warning or 'Waiting for joint states'
            label.color.r, label.color.g, label.color.b = 1., .55, .25
        else:
            p = ik.kinematics(0, self.q)[0]
            x, y, z = p*1000
            label.text = (f'Palm(mm):{x:.1f},{y:.1f},{z:.1f}\n'
                          f'Error:{np.linalg.norm(p-self.target)*1000:.3f}mm')
        self.status.publish(label)


if __name__ == '__main__':
    rclpy.init()
    node = Demo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
