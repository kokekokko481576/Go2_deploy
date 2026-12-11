# go2d1_crossing — 防撓材を跨ぐアクション(#93)

> **注意:このアクションサーバーは実機では未確認(Gazebo とダミーだけで確認)。**
> 中の流れは 12/8 の実機で通った台本(planner の `sim/go2d1/realrobot/go2d1_course`)と同じだが、
> アクションの形では実機で動かしていない。実機で使う前に、**ブリッジを止める・受け渡す・戻す を 1 段ずつ確かめる**
> (非常停止 `estop.sh` と物理リモコンを手元に)。

板の手前で純正(工場出荷の歩容)が止まって立っているところから、跨ぎを 1 回やって純正に戻すまでを、
ROS 2 のアクション `CrossStiffener`(`go2d1_crossing_interfaces`)1 つで呼べるようにする。
BT(#25)や手から呼ぶ。近づくのは呼ぶ側(Nav2 など)の仕事。

## 中でやること

| 段(feedback の stage) | すること |
|---|---|
| `check` | go2d1_ctrl(`/go2d1/status`)・LiDAR のノード(`/go2d1/cross_ready`)・純正の odom が来ているか、関節の温度(48℃ まで) |
| `wait_confirmed` | LiDAR のノードの確認済み(`confirmed=1`)が 1 秒続くのを待つ(20 秒まで) |
| `align` | 向きが ±3° を超えていたら、純正でその場で回す(`/cmd_vel_raw`、0.6 rad/s)。下の「向きのそろえ方」 |
| `bridge_off` | ブリッジに送るのを止める(`/cmd_vel_to_sport_node/set_enabled` false、#92) |
| `wait_ready` | 跨ぎ始めてよいかの合図(`ready=1`)を待つ(20 秒まで) |
| `takeover` | `/go2d1/mode` に `takeover`(go2d1_ctrl が純正から受け取る) |
| `wait_after_takeover` | 10 秒待ってから合図を確かめ直す。純正の odom は受け取ると止まるので、ここでは odom を見ない(12/8 実機) |
| `cross` | `/go2d1/mode` に `cross` → `/go2d1/status` で越え終わり(`done=1`)を待つ(60 秒まで) |
| `handback` | `/go2d1/mode` に `handback` → go2d1_ctrl が終わる(status が止まる)のを待つ |
| `bridge_on` | ブリッジを再開する |

- result:`success`、止めた段 `stage`、理由 `reason`、受け渡したか `handed_over`、返したか `handed_back`、越えたあとの位置 `x, y, yaw`(map)
- 止める決まりは台本と同じ(確認済みにならない・合図が来ない・回してもそろわない・跨ぎが終わらない・温度など)。止めたら理由を result に入れる
- **受け渡す前**に止めた・取り消されたとき:0 速度を送り、ブリッジを止めていれば再開する
- **受け渡したあと**に止めた・取り消されたとき:何も送らない(途中で引きはがさない)。機体は go2d1_ctrl が持っているので、人が見て `/go2d1/mode` に `handback` か `down` を送る。
  ブリッジは止めたまま。`handback` で純正に戻ると、ブリッジが自動で再開する(下の「まだ止めておく」)。または人が `set_enabled(true)` を呼ぶ
- ブリッジを止めている間は、goal が続く限り「まだ止めておく」(`/cmd_vel_to_sport_node/keep_disabled`、0.5 秒ごと、#92)を送る。
  このサーバーが落ちて途絶えたら、ブリッジは**純正が機体を持っているときだけ**自動で再開する(低レベル制御が持っている間は止めたまま)。間隔は目安で、実機で決める
- 止める呼び出しが時間切れでも(実際には止まっていることがある)、やめるときは必ず再開を試す
- 思わぬ失敗(例外)でも、受け渡す前なら止めて・ブリッジを再開してから abort する。受け渡したあとなら何も送らない
- 返したあとにブリッジを再開できなかったとき:`success=false`・`stage=bridge_on` だが、越えたあとの位置 `x, y, yaw` は入れて返す(BT が使える)
- 跨いでいる間に来た新しい goal は断る

### 向きのそろえ方

LiDAR の向きは遅れて届き、1 回ごとに 4〜5° ぶれるので、回す量は odom の向き(IMU)で測り、止まってから届いた確認済みの向き(1.5 秒分・5 個以上)の中央値で見直す(5 回まで)。
狙う先は 0° ではなく、**0° を越えた反対側の範囲の中**(`over_deg` 2.5°)。たとえば +3.1° なら −2.5° まで、約 5.6° 回す。
純正は小さい指令ではほとんど回らない(12/8 実機:−3.8° の指令で 0.7°)ので、多めに出してちょうど ±3° に入れる。回り足りなければ次は多めに(1〜3 倍)。

## 前提(このパッケージに入っていないもの)

- go2d1_ctrl(跨ぎの方策を動かす制御プログラム)を、受け取り待ち(`GO2D1_REAL=1 GO2D1_TAKEOVER=1`)で起動しておく。受け取る合図までは `rt/lowcmd` を出さない
- LiDAR のノード(`plate_localize_ctrl_node`)を、跨ぐ板の地図で起動しておく
- どちらも planner(`sim/go2d1`)にある。起動のしかたは planner の台本の手順書(`手順_台本で板1枚.md`)
- ブリッジ(`go2_sport_bridge` の `cmd_vel_to_sport_node`)が #92 の `~/set_enabled` を持っていること
- 安全フィルタ(`cmd_vel_safety`)が `/cmd_vel_raw` → `/cmd_vel` を通していること

## 使い方

```bash
# 起動(実機の標準:config/crossing.yaml)
ros2 launch go2d1_crossing crossing.launch.py
# ダミー:go2d1_ctrl と LiDAR のノードなしで「止まる → ブリッジを止める → 待つ → 再開」だけ(機体は跨がない)
ros2 launch go2d1_crossing crossing.launch.py dummy:=true

# 呼ぶ(cross の原点 = 跨ぐ板の手前の面から 0.75 m 手前、x 軸 = 板に直角。map の座標で)
ros2 action send_goal --feedback /cross_stiffener go2d1_crossing_interfaces/action/CrossStiffener \
  "{origin_x: 2.25, origin_y: 0.0, origin_yaw: 0.0, use_amcl: true}"
# AMCL がないとき:今の位置を initial_* で渡す(あとは純正の odom で進める)
#   "{origin_x: 2.25, origin_y: 0.0, origin_yaw: 0.0, use_amcl: false, initial_x: 0.5, initial_y: 0.0, initial_yaw: 0.0}"
```

主なパラメーター(`crossing_server.py` の宣言のコメントも見る):

| 名前 | 標準 | 意味 |
|---|---|---|
| `dummy` | false | ダミー |
| `bridge_service` | `/cmd_vel_to_sport_node/set_enabled` | ブリッジの口(#92) |
| `bridge_keep_topic` / `bridge_keep_period_s` | `/cmd_vel_to_sport_node/keep_disabled` / 0.5 | ブリッジを止めている間に送る「まだ止めておく」(#92)。間隔は実機で決める |
| `bridge_off_after_takeover` | false | true:ブリッジを止めるのを受け渡しの直後に回す(Gazebo で純正の代わりの方策を使うとき。実機は false) |
| `odom_scale` | 1.15 | 純正の odom の倍率(実機は実際より 7〜18% 短い。Gazebo は 1.0) |
| `rot_speed` / `tol_deg` / `over_deg` | 0.6 / 3.0 / 2.5 | 回す速さ・回さない範囲・0° を越えて狙う量 |
| `takeover_wait_s` | 10 | 受け取ったあと待つ秒数 |
| `cross_timeout_s` | 60 | 跨ぎがこれで終わらなければ止める(何も送らない) |
| `temp_start` / `temp_stop` / `temp_required` | 48 / 55 / false | 温度(`/lowstate`)。読めないときに止めるか |

## 確かめたこと(2026-12-09)

- ダミー(ネットワークを切ったコンテナで、#92 のブリッジと一緒に):止まる → ブリッジを止める(StopMove 1 回、以後 Move なし)→ 待つ → 再開(Move に戻る)。途中の取り消しでブリッジが再開すること。跨いでいる間の 2 つめの goal を断ること
- Gazebo(Fortress の板の部屋、板の手前の面 x 3.0 m、出発 x 1.0 m・向き 0°/4°/8°、AMCL のつもりあり):3 回とも、確認済み → 回す(2 回で ±3° に入った)→ 受け渡し → 跨ぐ → 返す → 再開まで成功
  - Gazebo には純正がないので、純正の代わりに方策で歩く係を置き、ブリッジの口のつもり(試験用、このパッケージには入れていない)で止める/起こすをした(`bridge_off_after_takeover:=true`)
- 判定の部分(`logic.py`)の単体テスト:`python3 -m pytest test`
- (2026-12-10、レビューの直し)ダミーでサーバーを動かすテスト `test/test_server_dummy.py`(同じプロセスにブリッジの口のつもりを立てる):
  止めている間「まだ止めておく」を送り、終わったら送らない・2 つめの goal を断る・止める呼び出しが時間切れでも再開を試す・思わぬ例外でも再開して次の goal を受けられる
- **実機では未確認**

## 残っていること

- 実機で 1 段ずつ確かめる(ブリッジを止める・受け渡す・戻す)
- 越えたあと、AMCL に位置を返すか(今は result に入れるだけ)
- go2d1_ctrl が「受け取った」ことを status で知る口がない(台本はログの文字で見ていた)。今は status が来続けているかと、受け取ったあとの合図で見ている
