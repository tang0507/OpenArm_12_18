"""Exercise the actual Qt buttons against the local, headless Isaac demo."""
import os
import sys
from phase15.home import right as home, left as left_home, point, folder
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import InteractiveMarkerFeedback as Feedback, Marker
from PyQt5.QtTest import QTest
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QApplication

sys.path.insert(0, str(Path(get_package_prefix('openarm_custom_ik')) / 'lib/openarm_custom_ik'))
from hold_panel import HoldPanel


def main():
    if os.getenv('ROS_DOMAIN_ID') != '72' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Use ./rviz_ik.sh test-hold')
    app = QApplication([])
    rclpy.init(args=[])
    node = rclpy.create_node('test_hold', namespace='/openarm_demo')
    panel_node = rclpy.create_node('test_hold_ui', namespace='/openarm_demo')
    panel = HoldPanel(panel_node)
    panel.show()
    panel.activateWindow()
    states, commands = [], []
    status = ['', '']
    trajectories = [s+'_joint_trajectory_controller/joint_trajectory' for s in ('right', 'left')]
    node.create_subscription(JointState, 'joint_states', states.append, 10)
    for i, prefix in enumerate(('', 'left/')):
        node.create_subscription(Marker, prefix+'status',
                                 lambda msg, i=i: status.__setitem__(i, msg.text), 1)
        node.create_subscription(JointTrajectory, trajectories[i], commands.append, 10)
    right = node.create_publisher(Point, 'target_mm', 1)
    left = node.create_publisher(Point, 'left/target_mm', 1)
    pose = node.create_publisher(PoseStamped, 'left/target_pose', 1)
    mouse = node.create_publisher(Feedback, 'palm/feedback', 1)

    def wait(test):
        end = time.monotonic() + 12.
        while time.monotonic() < end:
            app.processEvents()
            rclpy.spin_once(node, timeout_sec=.005)
            if test():
                return
        raise RuntimeError((panel.status.text(), status, len(states), len(commands)))

    def observed(held):
        return (panel.held is held and panel.pending is None and
                panel.release.isEnabled() == held and
                all(('HOLD' if held else 'Palm(mm)') in s for s in status))

    def angle(side):
        return max(abs(q) for name, q in zip(states[-1].name, states[-1].position)
                   if name.startswith('openarm_'+side+'_'))

    def drag(event, z):
        msg = Feedback(marker_name='palm', event_type=event)
        msg.header.frame_id = 'world'
        msg.pose.position = point(home,z,meters=True)
        msg.pose.orientation.w = 1.
        mouse.publish(msg)

    try:
        wait(lambda: states and panel.held is False and panel.client.service_is_ready()
             and all(pub.get_subscription_count() for pub in (right, left, pose, mouse)))
        wait(lambda: all(any(e.node_name == 'isaac_openarm_adapter'
                             for e in node.get_subscriptions_info_by_topic(topic))
                         for topic in trajectories))
        for topic in trajectories:
            endpoints = node.get_subscriptions_info_by_topic(topic)
            assert [(e.node_namespace, e.node_name) for e in endpoints if e.node_name != node.get_name()] == [
                ('/openarm_demo', 'isaac_openarm_adapter')]
        assert [p.node_name for p in node.get_publishers_info_by_topic('joint_states')] == [
            'isaac_openarm_adapter']
        assert max(map(abs, states[-1].position)) < .001, 'Start from both arms down'
        panel.grab().save(folder+'hold_ready.png')
        right.publish(point(home,60))
        left.publish(point(left_home,60))
        wait(lambda: len(commands) == 2 and min(angle('left'), angle('right')) > .12)
        QTest.mouseClick(panel.stop, Qt.LeftButton)
        wait(lambda: observed(True))
        panel.grab().save(folder+'hold_active.png')
        held = np.array(states[-1].position)
        assert all(.10 < angle(side) < .95 for side in ('right', 'left'))
        print('Stopped mid-motion, measured J1-J7 for both arms (rad)', held.round(5), flush=True)
        begin = len(states)
        right.publish(point(home))
        left.publish(point(left_home))
        goal = PoseStamped()
        goal.header.frame_id = 'world'
        goal.pose.position = point(left_home,30,meters=True)
        goal.pose.orientation.x, goal.pose.orientation.y = .5, -.5
        goal.pose.orientation.z, goal.pose.orientation.w = -.5, .5
        pose.publish(goal)
        drag(Feedback.MOUSE_DOWN, 30.)
        drag(Feedback.POSE_UPDATE, 30.)
        wait(lambda: len(states) >= begin+65)
        assert len(commands) == 2
        QTest.mouseClick(panel.release, Qt.LeftButton)
        wait(lambda: observed(False))
        drag(Feedback.MOUSE_UP, 30.)
        released = len(states)
        wait(lambda: len(states) >= released+70)
        delta = np.max(np.abs(np.array([s.position for s in states[begin:]]) - held))
        print(f'Held and released with no replay. Max drift {delta:.8f} rad', flush=True)
        assert len(commands) == 2 and delta < 1.e-4
        # Deliberately replay one pre-stop message only to the verified simulator.
        stale = next(msg for msg in commands if 'right' in msg.joint_names[0])
        replay = node.create_publisher(JointTrajectory, trajectories[0], 1)
        wait(lambda: replay.get_subscription_count() == 2)
        replay.publish(stale)
        start = len(states)
        wait(lambda: len(states) >= start+30)
        assert len(commands) == 3 and np.allclose(states[-1].position, held, atol=1e-4)
        node.destroy_publisher(replay)
        print('Late pre-stop trajectory rejected by adapter', flush=True)
        wait(lambda: left.get_subscription_count() and right.get_subscription_count())
        drag(Feedback.MOUSE_DOWN, 0.)
        drag(Feedback.POSE_UPDATE, 0.)
        left.publish(point(left_home))
        wait(lambda: len(commands) == 5 and max(map(abs, states[-1].position)) < .001)
        print('Fresh left XYZ and right drag accepted after release', flush=True)
        QTest.keyClick(panel, Qt.Key_Space)
        wait(lambda: observed(True))
        QTest.keyClick(panel, Qt.Key_Space)
        wait(lambda: observed(True))
        QTest.mouseClick(panel.release, Qt.LeftButton)
        wait(lambda: observed(False))
        print('Space only stops. Explicit release passed', flush=True)
    finally:
        panel.timer.stop()
        panel_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
