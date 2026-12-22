"""Read-only diagnostics of the live measurement graph."""
import collections
from pathlib import Path
import time,json
import rclpy
from std_msgs.msg import String
rclpy.init(args=[])
n=rclpy.create_node('distance_inspector',namespace='/openarm_demo')
data=[]
n.create_subscription(String,'distance/result',lambda m:data.append((time.monotonic(),json.loads(m.data))),50)
t=time.monotonic()
while time.monotonic()-t<6:rclpy.spin_once(n,timeout_sec=.1)
for key in ['joint_states','/clock','/tf','/tf_static','distance/result','distance/markers',
            'target_mm','left/target_mm','right_joint_trajectory_controller/joint_trajectory',
            'left_joint_trajectory_controller/joint_trajectory']:
    print(key,'pub',[e.node_name for e in n.get_publishers_info_by_topic(key)],
          'sub',[e.node_name for e in n.get_subscriptions_info_by_topic(key)])
print('observer endpoints',n.get_publisher_names_and_types_by_node('minimum_distance','/openarm_demo'))
print('counts',collections.Counter(d.get('reason','valid') for t,d in data))
valid=[d for _,d in data if d['valid']]
print('wall Hz',len(valid)/6,'sim Hz',(len(valid)-1)*1.e9/(valid[-1]['stamp_ns']-valid[0]['stamp_ns']))
n.destroy_node()
rclpy.shutdown()
