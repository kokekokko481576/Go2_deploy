#!/usr/bin/env python3
# 静止中もAMCLを更新させる(/request_nomotion_update を呼び続ける)。撒き直し間隔を指定すると、静止が続く間は数秒おきに
# 「いまの推定のまわりに粒子を小さく撒き直す」(/go2_localization/initialpose を小さい分散で送る)。
# 静止中は動きのノイズが入らず粒子が1点に固まるため、オドメトリの向きの流れ(約0.02度/秒)をスキャンで直せない、への対策案。
# 2026-11-26、walk_1126aの再生(各4本): 撒き直しなしは最後の静止2分でAMCLの向きが1〜2.5度流れる→ありは±0.8度以内、印Aの誤差4〜5cm→2〜3cm。
# サービス呼び出しと初期姿勢トピックの配信だけで、機体には触らない。
# usage: amcl_nomotion.py [更新Hz=2] [撒き直し間隔s=0(しない)] [位置σm=0.02] [向きσ度=1.5]
import sys, math, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Empty
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
a=[v for v in sys.argv[1:] if not v.startswith('--')]+[None]*4
HZ=float(a[0] or 2); DT=float(a[1] or 0); SP=float(a[2] or 0.02); SY=math.radians(float(a[3] or 1.5))
rclpy.init(); n=Node('nomo'); c=n.create_client(Empty,'/request_nomotion_update')
pub=n.create_publisher(PoseWithCovarianceStamped,'/go2_localization/initialpose',10)
S={'pose':None,'hist':[],'last':None}
def on_odom(m):
    p=m.pose.pose; o=p.orientation; y=math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z)); t=n.get_clock().now().nanoseconds/1e9
    h=S['hist']; h.append((t,p.position.x,p.position.y,y))
    while h and h[0][0]<t-2.0: h.pop(0)
def still():
    h=S['hist']
    if len(h)<10 or h[-1][0]-h[0][0]<1.5: return False
    return math.hypot(h[-1][1]-h[0][1],h[-1][2]-h[0][2])<0.01 and abs(h[-1][3]-h[0][3])<math.radians(0.5)
def tick():
    if c.service_is_ready(): c.call_async(Empty.Request())
    t=n.get_clock().now().nanoseconds/1e9
    if not still(): S['last']=t; return          # 動いている間は撒き直さない(止まってからDT秒後に初回)
    if DT>0 and S['pose'] is not None and S['last'] is not None and t-S['last']>=DT:
        m=PoseWithCovarianceStamped(); m.header=S['pose'].header; m.header.stamp=n.get_clock().now().to_msg(); m.pose.pose=S['pose'].pose.pose
        cov=[0.0]*36; cov[0]=cov[7]=SP*SP; cov[35]=SY*SY; m.pose.covariance=cov; pub.publish(m); S['last']=t
n.create_subscription(Odometry,'/go2_state_bridge/odom',on_odom,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
n.create_subscription(PoseWithCovarianceStamped,'/go2_localization/amcl_pose',lambda m:S.__setitem__('pose',m),10)
n.create_timer(1.0/HZ,tick)
rclpy.spin(n)
