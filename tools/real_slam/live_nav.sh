#!/bin/bash
# 実機ライブで、経路生成(go2_path_planning)と経路追従(go2_path_following)を起動する(2026-11-26)。
# 既存の統合起動(ros2_ws/launch/demo.launch.py)はGazebo専用(sim時刻・/go2_localization/tf・/robot1/cmd_vel)
# なので、同じノードを実機向け(壁時計・素の/tf・/cmd_vel_raw)に起動し直す。設定ファイルは書き換えず、起動時の上書きだけ。
#
# 前提: real_up.sh up → live_sept.sh start lvl → live_amcl.sh start(地図とAMCLが動いている)。devコンテナの中で実行する。
#   start [位置の許容m] [向きの許容rad] [最高速度m/s] [最低速度m/s] : 経路生成・経路追従・BTナビ・ゴール橋渡しを起動
#          (既定 0.15m / 0.15rad / 0.32 / 0.28。第6引数は最低旋回速度rad/s、既定0.4)
#   stop   : 上の4つを止める      status : 状態を表示
#
# ** このスクリプトだけでは機体は動かない **。出すのは /cmd_vel_raw まで。機体へ届くのは
#    real_up.sh --motion(cmd_vel_safety → /cmd_vel → cmd_vel_to_sport)が動いているときだけ。
# ゴールの指定: src/go2_path_following/scripts/send_goal.sh <x> <y> <向き度>(/goal_pose、地図座標)。RVizの「2D Goal Pose」でも同じ。
#
# 実機向けに変えている点:
#   - 行き詰まり時のその場回転・後退を入れないBT(real_slam/nav_simple.xml)。behavior_server・collision_detectorは起動しない
#   - inf_is_valid:=false … 実機のスキャンは1枚50〜100本しか有効でなく残りはinf。infを「障害物なし」と扱うと見えた障害物がすぐ消える
#   - odom_topic を EKF の出力に(設定ファイルは未指定で既定の odom になる)
#   - 到達判定を絞る(設定ファイルは0.25m/0.2rad)
#   - 速度: 設定ファイルの上限0.18m/sはGo2が歩ける下限(0.15m/s程度)すれすれで、2026-11-26の実機1回目は0.39m進んで足踏みになり中止した。
#     2回目(0.20〜0.30)は1.7m歩いたが、ゴール手前0.42mで指令が0.22〜0.24に下がったところで足踏みになり中止。指令0.30で実速度は約0.2m/s。
#     → 並進は0.28〜0.32のほぼ一定速にし、「並進が最低速度未満かつ旋回が最低旋回速度未満」の指令を出させない(min_speed_xy / min_speed_theta)
# 環境変数 TTC : 「このまま進むと何秒後にぶつかるか」の先読み秒数(既定0.5)。1.0だと壁まで0.6mの印Bの手前0.15mで
#               「collision ahead」になり、向き合わせの前に中止した(2026-11-26 実機4回目)
# 環境変数 PROG_T : 「進んでいない」と判定して中止するまでの秒数(既定25、設定ファイルは10秒で0.5m)。その場旋回は移動に数えられないので、
#               大きく回ってから歩く区間は10秒では足りない(2026-11-26 実機7回目: 旋回9秒のあと歩き出した直後に中止)
# 環境変数 CTRL=dwb : 経路追従を元のDWBに戻す(既定は rpp)。 WROT : その場回転の速さrad/s(既定0.6)
# 環境変数 SIM=1 : 録画の再生で確かめるとき用(use_sim_time:=true)
T=/home/ros/real_slam; LOG=/tmp/live_nav; mkdir -p "$LOG"
source /opt/ros/humble/setup.bash; source /home/ros/ros2_ws/install/setup.bash
SH=/home/ros/ros2_ws/install; PC=$SH/go2_path_planning/share/go2_path_planning/config/planner_server.yaml
CC=$SH/go2_path_following/share/go2_path_following/config/controller_server.yaml
BC=$SH/go2_path_following/share/go2_path_following/config/bt_navigator.yaml
ST="-p use_sim_time:=$([ -n "${SIM:-}" ] && echo true || echo false)"
kill_pat() { pgrep -f "$1" | xargs -r kill -9 2>/dev/null; }
stop_nav() { for p in 'nav2_planner/planner_server' 'nav2_controller/controller_server' 'nav2_bt_navigator/bt_navigator' 'go2_path_following/goal_pose_bridge' '__node:=lifecycle_manager_(planning|navigation|bt)'; do kill_pat "$p"; done; }
status() { ps -eo pid,etime,args | grep -E '[p]lanner_server|[c]ontroller_server|[b]t_navigator|[g]oal_pose_bridge|[c]md_vel_safety_node|[n]av2_amcl/amcl' | cut -c1-150; }
case "${1:-}" in
  start)
    XY=${2:-0.15}; YAW=${3:-0.15}; VMAX=${4:-0.32}; VMIN=${5:-0.28}; WMIN=${6:-0.4}
    pgrep -f 'nav2_amcl/amcl' > /dev/null || echo '!! AMCLが動いていません。先に live_amcl.sh start を実行してください'
    stop_nav; sleep 1
    nohup /opt/ros/humble/lib/nav2_planner/planner_server --ros-args -r __node:=planner_server --params-file $PC $ST \
      -p obstacle_layer.chin_lidar_scan.inf_is_valid:=false > "$LOG/planner.log" 2>&1 &
    if [ "${CTRL:-rpp}" = dwb ]; then
      CTRL_P="-p FollowPath.xy_goal_tolerance:=$XY -p FollowPath.max_vel_x:=$VMAX -p FollowPath.max_speed_xy:=$VMAX -p FollowPath.min_speed_xy:=$VMIN -p FollowPath.min_speed_theta:=$WMIN"
    else
      # 経路追従の方式をDWBからRegulated Pure Pursuitに替える(既定)。一定の速さで経路をなぞり、向きが大きく違うときと
      # ゴールでの向き合わせは、止まってその場で回る。Go2は低速の前進(指令0.25m/s未満)で歩けないので、ゴール直前に
      # 細かい速度で寄せるDWBは足踏みになる(2026-11-26、実機3回とも「Failed to make progress」で中止)。
      CTRL_P="-p FollowPath.plugin:=nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController \
        -p FollowPath.desired_linear_vel:=$VMAX -p FollowPath.min_approach_linear_velocity:=$VMIN -p FollowPath.approach_velocity_scaling_dist:=0.3 \
        -p FollowPath.regulated_linear_scaling_min_speed:=$VMIN -p FollowPath.use_regulated_linear_velocity_scaling:=false \
        -p FollowPath.use_cost_regulated_linear_velocity_scaling:=false -p FollowPath.use_velocity_scaled_lookahead_dist:=false \
        -p FollowPath.lookahead_dist:=0.5 -p FollowPath.use_rotate_to_heading:=true -p FollowPath.rotate_to_heading_min_angle:=0.6 \
        -p FollowPath.rotate_to_heading_angular_vel:=${WROT:-0.6} -p FollowPath.max_angular_accel:=20.0 -p FollowPath.allow_reversing:=false \
        -p FollowPath.use_collision_detection:=true -p FollowPath.max_allowed_time_to_collision_up_to_carrot:=${TTC:-0.5} -p FollowPath.transform_tolerance:=0.2"
    fi
    nohup /opt/ros/humble/lib/nav2_controller/controller_server --ros-args -r __node:=controller_server --params-file $CC $ST \
      -p obstacle_layer.chin_lidar_scan.inf_is_valid:=false -p odom_topic:=/go2_localization/odometry/filtered \
      -p general_goal_checker.xy_goal_tolerance:=$XY -p general_goal_checker.yaw_goal_tolerance:=$YAW $CTRL_P \
      -p progress_checker.movement_time_allowance:=${PROG_T:-25.0} -p progress_checker.required_movement_radius:=0.3 \
      -r cmd_vel:=/cmd_vel_raw > "$LOG/controller.log" 2>&1 &
    nohup /opt/ros/humble/lib/nav2_bt_navigator/bt_navigator --ros-args -r __node:=bt_navigator --params-file $BC $ST \
      -p default_nav_to_pose_bt_xml:=$T/nav_simple.xml -p default_nav_through_poses_bt_xml:=$T/nav_simple.xml > "$LOG/bt.log" 2>&1 &
    for n in planning:planner_server navigation:controller_server bt:bt_navigator; do
      nohup /opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __node:=lifecycle_manager_${n%%:*} $ST \
        -p autostart:=true -p "node_names:=[${n##*:}]" > "$LOG/lcm_${n%%:*}.log" 2>&1 &
    done
    nohup $SH/go2_path_following/lib/go2_path_following/goal_pose_bridge --ros-args $ST > "$LOG/bridge.log" 2>&1 &
    sleep 12; status
    for n in planning navigation bt; do grep -q 'Managed nodes are active' "$LOG/lcm_$n.log" && echo "$n: 起動完了(active)" || echo "!! $n がactiveになっていません: $LOG/lcm_$n.log"; done
    pgrep -f cmd_vel_safety_node > /dev/null && echo '** 走行系(cmd_vel_safety)が動いています。ゴールを送ると機体が動きます **' || echo '走行系は動いていません(ゴールを送っても機体は動かない)'
    echo "方式: ${CTRL:-rpp}  到達判定: 位置 ${XY}m / 向き ${YAW}rad  速度: ${VMIN}〜${VMAX}m/s   ログ: $LOG/"
    ;;
  stop) stop_nav; sleep 1; status ;;
  status) status ;;
  *) echo "usage: $0 start [位置の許容m] [向きの許容rad] | stop | status"; exit 1 ;;
esac
