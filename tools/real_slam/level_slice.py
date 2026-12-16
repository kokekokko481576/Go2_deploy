#!/usr/bin/env python3
# 床除去の試作(2026-11-24): 点群を機体の傾き(roll/pitch)で水平に直し、その点群自身から床の高さを求めて、床からの高さで輪切りにする。
# 9月構成の床除去は「床は base_link の0.35m下で水平」と固定しているため、歩行後の立ち姿勢(高さ−2cm・前傾+1〜3度)で前方の床が残る。
# 入力: cloud_in(base_link座標の点群)、odom_in(姿勢つきOdometry)。出力: cloud_filtered(水平に直した点、frameはbase_linkのまま)。購読と配信のみ。
import os; os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import math, numpy as np
LO,HI=0.12,0.65   # 床からの高さの帯[m]
def level_filter(xyz,q,lo=LO,hi=HI,body=(-0.38,0.35,-0.18,0.18)):
    """xyz: (N,3) base_link座標, q: (x,y,z,w) 機体の姿勢。戻り値: (水平に直した障害物点, 推定した床の高さ)"""
    x,y,z,w=q
    roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)); pitch=math.asin(max(-1,min(1,2*(w*y-z*x))))
    cr,sr,cp,sp=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch)
    R=np.array([[cp,sp*sr,sp*cr],[0,cr,-sr],[-sp,cp*sr,cp*cr]])   # Ry(pitch)·Rx(roll): 向き(yaw)はそのまま
    P=xyz@R.T; r=np.hypot(P[:,0],P[:,1])
    near=(r<2.5)&(P[:,2]<-0.15)
    fz=float(np.median(P[near,2])) if near.sum()>30 else -0.33
    self_body=(xyz[:,0]>=body[0])&(xyz[:,0]<=body[1])&(xyz[:,1]>=body[2])&(xyz[:,1]<=body[3])
    keep=(P[:,2]>fz+lo)&(P[:,2]<fz+hi)&~self_body
    return P[keep],fz
if __name__=='__main__':
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from nav_msgs.msg import Odometry
    class N(Node):
        def __init__(s):
            super().__init__('level_slice'); s.q=None
            s.pub=s.create_publisher(PointCloud2,'cloud_filtered',10)
            s.create_subscription(Odometry,'odom_in',s.on_odom,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
            s.create_subscription(PointCloud2,'cloud_in',s.on_cloud,qos_profile_sensor_data)
        def on_odom(s,m): o=m.pose.pose.orientation; s.q=(o.x,o.y,o.z,o.w)
        def on_cloud(s,m):
            if s.q is None: return
            p=point_cloud2.read_points(m,field_names=('x','y','z'),skip_nans=True)
            xyz=np.column_stack([p['x'],p['y'],p['z']]).astype(float)
            out,_=level_filter(xyz,s.q)
            s.pub.publish(point_cloud2.create_cloud_xyz32(m.header,out.astype(np.float32).tolist()))
    rclpy.init(); rclpy.spin(N())
