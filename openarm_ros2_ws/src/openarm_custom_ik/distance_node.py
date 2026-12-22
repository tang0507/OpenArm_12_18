#!/usr/bin/python3
"""Passive lab distance observer. Never creates a trajectory or Twist endpoint."""
import json
import time
from pathlib import Path
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point
from std_msgs.msg import String
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker,MarkerArray
from minimum_distance import Feedback,Geometry


def point(v):
    return Point(x=float(v[0]),y=float(v[1]),z=float(v[2]))


def clear():
    return MarkerArray(markers=[Marker(action=Marker.DELETEALL)])


def markers(model,segments,result,stamp):
    out=MarkerArray()
    def item(ns,kind,color,scale,pos=None):
        m=Marker(ns=ns,type=kind,id=len(out.markers))
        m.header.frame_id='world'
        m.header.stamp=stamp
        m.pose.orientation.w=1.
        if pos is not None:m.pose.position=point(pos)
        m.color.r,m.color.g,m.color.b,m.color.a=map(float,color)
        m.scale.x,m.scale.y,m.scale.z=map(float,scale)
        m.lifetime.nanosec=450000000
        out.markers.append(m)
        return m
    line,gap=result['line'],result['capsule']
    for idx,s in enumerate(('left','right')):
        rgb=(.06,.82,1.) if idx==0 else (1.,.53,.13)
        for j,(a,b) in enumerate(segments[s]):
            radius=model.r[s][j]
            active=j==gap['index'][idx]
            color=(*rgb,.17) if not active else (1.,.12,.32,.42)
            v=b-a
            h=np.linalg.norm(v)
            if h>1.e-10:
                x,y,z=v/h
                m=item('capsules',Marker.CYLINDER,color,[2*radius,2*radius,h],.5*(a+b))
                # Shortest rotation from local +Z. Handle antiparallel explicitly.
                q=np.array([-y,x,0.,1.+z])
                q=q/np.linalg.norm(q) if np.linalg.norm(q)>1.e-10 else [1.,0.,0.,0.]
                o=m.pose.orientation
                o.x,o.y,o.z,o.w=map(float,q)
            for p in (a,b):
                item('capsules',Marker.SPHERE,color,[2*radius]*3,p)
            m=item('axes',Marker.LINE_LIST,(*rgb,1.),[.006,0,0])
            m.points=[point(a),point(b)]
    for ns,w,color in [('center',line,(1.,.86,.15,1.)),('surface',gap,(.24,1.,.52,1.))]:
        pair=w['points_m'] or w['center_points_m']
        m=item(ns,Marker.LINE_LIST,color,[.005,0.,0.])
        m.points=[point(v) for v in pair]
        for p in pair:item(ns,Marker.SPHERE,color,[.016]*3,p)
        def tag(n):return n.replace('openarm_left_','L').replace('openarm_right_','R').replace('ee_base_link','7').replace('link','')
        y=.885 if ns=='center' else .835
        text=item(ns,Marker.TEXT_VIEW_FACING,color,[.024]*3,[.04,0.,y])
        text.text=f"{ns}={w['distance_m']*1000:.1f}mm[{'/'.join(map(tag,w['links']))}]"
    return out


class Observer(Node):
    def __init__(self,folder):
        super().__init__('minimum_distance')
        self.model=Geometry(folder)
        self.samples=Feedback(self.model)
        self.output=self.create_publisher(String,'distance/result',5)
        self.debug=self.create_publisher(MarkerArray,'distance/markers',1)
        self.enabled=True
        self.sources=False
        self.last_viz=0
        self.last_error=''
        self.create_service(SetBool,'distance/debug',self.toggle)
        self.create_subscription(JointState,'joint_states',self.receive,5)
        self.create_timer(.10,self.monitor,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def toggle(self,req,res):
        self.enabled=req.data
        self.last_viz=0
        if not self.enabled:self.debug.publish(clear())
        res.success=True
        return res

    def emit(self,r):
        self.output.publish(String(data=json.dumps(r,separators=(',',':'),allow_nan=False)))

    def invalid(self,reason,stamp):
        self.emit(dict(valid=False,frame='world',stamp_ns=stamp,reason=reason))
        if not self.last_error:self.debug.publish(clear())
        self.last_error=reason
        self.last_viz=0

    def monitor(self):
        info=self.get_publishers_info_by_topic('joint_states')
        self.sources=[(e.node_namespace,e.node_name) for e in info]==[('/openarm_demo','isaac_openarm_adapter')]
        now=self.get_clock().now().nanoseconds
        if not self.sources:self.invalid('source unavailable or ambiguous',now)
        elif self.samples.stale(now,time.monotonic()):self.invalid('feedback timeout',now)

    def receive(self,msg):
        if not self.sources:return
        t=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        try:
            q=self.samples.accept(msg.name,msg.position,msg.velocity,t,
                                  self.get_clock().now().nanoseconds,time.monotonic())
            result,segments=self.model.measure(q,t)
            self.emit(result)
        except (ValueError,FloatingPointError) as error:
            self.invalid(str(error),t)
            return
        self.last_error=''
        if self.enabled and t-self.last_viz>=99999980 and self.debug.get_subscription_count():
            self.last_viz=t
            self.debug.publish(markers(self.model,segments,result,msg.header.stamp))


if __name__=='__main__':
    rclpy.init()
    node=Observer(Path(remove_ros_args()[1]))
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
