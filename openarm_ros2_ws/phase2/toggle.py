"""Exercise only the display service. No motion publisher."""
import json,time
import rclpy
from std_srvs.srv import SetBool
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray,Marker
rclpy.init(args=[])
node=rclpy.create_node('distance_display_test',namespace='/openarm_demo')
marks=[]
measurements=[]
node.create_subscription(MarkerArray,'distance/markers',lambda m:marks.append(m.markers[0].action),10)
node.create_subscription(String,'distance/result',lambda m:measurements.append(json.loads(m.data)['valid']),10)
client=node.create_client(SetBool,'distance/debug')
def wait(test):
    end=time.monotonic()+4.
    while not test():
        if time.monotonic()>end:raise TimeoutError
        rclpy.spin_once(node,timeout_sec=.03)
def toggle(on):
    f=client.call_async(SetBool.Request(data=on))
    wait(f.done)
    assert f.result().success

try:
    wait(lambda:client.service_is_ready() and len(marks)>2)
    assert [e.node_name for e in node.get_publishers_info_by_topic('distance/markers')]==['minimum_distance']
    toggle(False)
    wait(lambda:marks and marks[-1]==Marker.DELETEALL)
    n,total=len(marks),len(measurements)
    wait(lambda:len(measurements)>=total+25)
    assert n==len(marks) and all(measurements[total:])
    print('display off: DELETEALL received; 25 valid measurements without debug markers')
finally:
    if client.service_is_ready():toggle(True)
wait(lambda:len(marks)>n+2 and marks[-1]==Marker.ADD)
print('display on: markers restored')
node.destroy_node()
rclpy.shutdown()
