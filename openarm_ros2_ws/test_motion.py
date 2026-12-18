"""Check the running virtual demo's marker, topics, controller feedback and TF."""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import InteractiveMarkerFeedback as Feedback, Marker
from sensor_msgs.msg import JointState


rclpy.init()
node = rclpy.create_node('test_palm', namespace='/openarm_demo')
b = Buffer()
listener = TransformListener(b, node)
target = node.create_publisher(Point, 'target_mm', 1)
mouse = node.create_publisher(Feedback, 'palm/feedback', 1)
logs = []
states = []
node.create_subscription(Marker, 'status', lambda m: logs.append(m.text), 2)
node.create_subscription(JointState, 'joint_states', lambda m: states.append(m), 1)


def wait_for(test):
    end = time.monotonic() + 8
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
        if test():
            return
    raise RuntimeError((logs[-2:], len(states), node.get_topic_names_and_types()))


def reached(xyz):
    try:
        result = b.lookup_transform('world', 'a725_palm_reference', rclpy.time.Time())
    except TransformException:
        return False
    p = result.transform.translation
    return np.linalg.norm(np.array([p.x, p.y, p.z])*1000 - xyz) < .02


wait_for(lambda: states and logs and target.get_subscription_count() and mouse.get_subscription_count())
print('Initial status', logs[-1], flush=True)
for x in (352., 357.):
    target.publish(Point(x=x, y=-380., z=522.8))
    wait_for(lambda: reached([x, -380., 522.8]))
    print('Reached', x, flush=True)
feedback = Feedback(marker_name='palm', event_type=Feedback.POSE_UPDATE)
feedback.header.frame_id = 'world'
feedback.pose.orientation.w = 1.
feedback.pose.position = Point(x=.357, y=-.380, z=.5328)
mouse.publish(feedback)
wait_for(lambda: reached([357., -380., 532.8]))
print('Drag feedback reached', flush=True)
target.publish(Point(x=1900., y=-380., z=522.8))
wait_for(lambda: 'converge' in logs[-1])
assert reached([357., -380., 532.8])
print('Unreachable point rejected', flush=True)
target.publish(Point(x=352., y=-380., z=522.8))
wait_for(lambda: reached([352., -380., 522.8]))
print('Returned to start', flush=True)
node.destroy_node()
rclpy.shutdown()
