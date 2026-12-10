#!/usr/bin/env python3
# usage: plan_only.py <x> <y> <yaw度> [map_yaml]
# いまの位置からゴールまでの経路だけを計算して表示する(planner_server の ComputePathToPose を呼ぶ)。
# 経路追従は呼ばないので、走行系が動いていても機体は動かない。経路の長さと、地図の壁までの最小距離を出す。
import sys, math, yaml, os, numpy as np, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
x,y,yd=map(float,sys.argv[1:4]); mp=sys.argv[4] if len(sys.argv)>4 else None
rclpy.init(); n=Node('plan_only'); c=ActionClient(n,ComputePathToPose,'compute_path_to_pose')
if not c.wait_for_server(timeout_sec=5): sys.exit('planner_server が見つかりません(live_nav.sh start 済みか確認)')
g=ComputePathToPose.Goal(); g.goal.header.frame_id='map'; g.goal.pose.position.x=x; g.goal.pose.position.y=y
g.goal.pose.orientation.z=math.sin(math.radians(yd)/2); g.goal.pose.orientation.w=math.cos(math.radians(yd)/2); g.planner_id='GridBased'; g.use_start=False
f=c.send_goal_async(g); rclpy.spin_until_future_complete(n,f,timeout_sec=5); r=f.result().get_result_async(); rclpy.spin_until_future_complete(n,r,timeout_sec=10)
P=np.array([(p.pose.position.x,p.pose.position.y) for p in r.result().result.path.poses])
if len(P)<2: sys.exit('経路が出ませんでした')
L=np.hypot(*np.diff(P,axis=0).T).sum(); print(f'経路: {len(P)}点 長さ{L:.2f}m 始点({P[0,0]:.2f},{P[0,1]:.2f}) 終点({P[-1,0]:.2f},{P[-1,1]:.2f}) 直線距離{math.hypot(*(P[-1]-P[0])):.2f}m')
if mp:
    from PIL import Image
    m=yaml.safe_load(open(mp)); im=np.array(Image.open(os.path.join(os.path.dirname(mp),m['image']))); ox,oy=m['origin'][:2]; r_=m['resolution']; h=im.shape[0]
    o=np.argwhere(im<100); ex=ox+o[:,1]*r_; ey=oy+(h-1-o[:,0])*r_; d=np.array([np.hypot(ex-a,ey-b).min() for a,b in P]); i=int(d.argmin())
    print(f'地図の壁までの最小距離 {d[i]:.2f}m(経路上の ({P[i,0]:.2f},{P[i,1]:.2f}))  始点付近を除く(0.5m以降)最小 {d[np.hypot(*(P-P[0]).T)>0.5].min():.2f}m')
    np.savetxt('/tmp/live_nav/plan_last.txt',P)
