# LIMO実機走行記録｜WSL2の時刻ずれと自律探索がIDLEに留まる問題

2026-12-22 · 検証時点 [8c8137b](https://github.com/okome88/limo-gesture-nav/tree/8c8137b77b2396d6d8f71b17126f1ea486418fdc)

**結果**　WSL側の時刻同期を見直して駆動監視がゼロ速度指令を受理することを確認した。その後も探索は `IDLE` に留まった。全10候補でLiDARの経路判定に引っかかっていたため、機体右前方の物を移動したところ、実機が走行した。安全距離・駆動監視の閾値は変更していない。確認範囲は走行開始まで。探索完走と長時間の安定性は未評価。

- PCはWindows＋WSL2、Ubuntu 24.04、ROS 2 Jazzy、Python 3.12。機体はAgileX LIMO、ROS 1 Melodic。SSHで接続。
- RealSense D455fをジェスチャー認識と3D点群、YDLIDAR X2Lと車輪オドメトリを2D SLAMに使用。Orbbecは使用しなかった。

## 1. 駆動監視が invalid になり、カメラの生存信号も途絶えた

[ROS 1ブリッジ](../src/limo_gesture_nav/limo_gesture_nav/ros1_sensor_bridge_node.py) は起動時に測った時刻差を固定し、画像と速度指令の時刻を変換する。時計の進み方が異なると、補正後の画像が未来扱いになったり、[機体の駆動監視](../src/limo_gesture_nav/scripts/limo_ros1_drive_guard.py) が指令を古いと判定したりする。機体は120 msを超える未来または250 msを超える過去の指令を拒否する。時刻の逆行や非有限値でも `invalid` になる。

| 測定 | 対処前 | 対処後 |
|---|---:|---:|
| WSLの実時間と CLOCK_MONOTONIC_RAW の経過時間差（15秒後） | −881.487 ms | −0.044 ms |
| LIMO−WSLの時刻差の変化（SSH 20回、約10秒） | +619.56 ms | −7.29 ms |
| 駆動監視の観測値 | invalid、silence_ms 25166.2 | drive、stop、ready と armed が true |

対処後もLIMOの時計は約1.07秒進んでいた。注目したのは起動後に時刻差が拡大するかどうか。JSTとCSTの表示差はUnix時刻の比較には影響しない。

### この環境での対処

クロックソースを tsc から hyperv_clocksource_tsc_page に変更してもずれが続いた。[Ubuntu公式のWSL時刻同期ガイド](https://ubuntu.com/wsl/docs/stable/explanation/time-sync/) に沿い、Windowsの時刻が正しいことを前提にHyper-V側へ同期を任せる構成を試した。同期サービスの競合が有力だが、再起動の効果とは切り分けていない。

走行とROSを停止し、ほかのWSL作業も保存する。以下は **WSLのUbuntu 24.04側だけ** で実施。機体やネイティブUbuntuのNTP設定は維持する。

```bash
sudo systemctl disable --now systemd-timesyncd.service
# 元の設定に戻す場合
# sudo systemctl enable --now systemd-timesyncd.service
```

Windows PowerShellで `wsl --shutdown` を実行。全WSL環境が終了する。Ubuntuを開き直し、SSHマスター接続を再確立する。次の測定では、[README](../README.md) の手順と同じ接続先を環境変数 LIMO_SSH_TARGET に設定する。

```bash
python3 - <<'PY'
import os, subprocess, time
sock = os.path.expanduser('~/.ssh/limo-ros1-control')
offsets = []
for i in range(20):
    a = time.time_ns()
    remote = int(subprocess.check_output(['ssh', '-S', sock, os.environ['LIMO_SSH_TARGET'], 'date +%s%N']))
    b = time.time_ns()
    offsets.append((remote - (a+b)/2)/1e6)
    print(i+1, 'RTT %.1f ms, offset %+.2f ms, change %+.2f ms' %
          ((b-a)/1e6, offsets[-1], offsets[-1]-offsets[0]))
    time.sleep(.5)
PY
```

SSHの往復遅延を含む概算。時刻差が安定してからブリッジを再起動し、まず `verify` で静止確認する。専用の `/limo/stationary_test/cmd_vel` にゼロ速度を送る前は waiting、送信中は stop、armed=true、motor=[0,0] を確認した。

**別に発生したPython環境の問題**　MediaPipe 0.10.21は仮想環境にあり、生成したノードの先頭行は `#!/usr/bin/python3` だった。システムPythonではimportに失敗。ワークスペースで `.venv/bin/python /usr/bin/colcon build --symlink-install --packages-select limo_gesture_nav --build-base build_venv --install-base install` を使って再ビルド後、ノード起動を確認。時刻対処後は `/gesture_camera_alive` を約3.6 Hzで受信した。Publisherの存在だけでなく実際の受信を確認する。

## 2. 探索開始が成功してもIDLEから動かない

`success=True` は開始要求を受理した段階。条件が揃うと動き出す可能性がある。**物を動かす前に探索を停止し、実機が動かない状態を確保する。** 状態表示をCtrl+Cで閉じても探索は停止しない。

```bash
cd ~/limo_ws
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./run_local.sh --ros2 service call /limo/exploration/stop std_srvs/srv/Trigger '{}'
```

| 切り分け | 当日の結果 |
|---|---|
| 入力・駆動 | alive=true、drive、armed=true。LiDARは約9.4 Hz、観測した最大間隔149 ms |
| 地図・自己位置 | map → base_linkを取得。地図から10候補を生成 |
| Nav2 | 正面0.449 mへの計画はSUCCEEDED、終点誤差0。全10候補も診断時に経路生成成功 |
| 探索目標 | /limo/mapping/goalを15秒間観測しても出力なし |
| 独自のLiDAR判定 | 10件すべて棄却。9件が最小距離19.7 cm、1件が19.3 cm |

[探索ノードの poll_plan()](../src/limo_gesture_nav/limo_gesture_nav/exploration_node.py) は、車体中心から17 cmを超える測距点を使い、開始位置から31 cm以内の経路点を検査する。経路点から22 cm未満に測距点が1つでもあれば、目標を発行せずに戻る。

最も近い測距点は車体座標で x=+0.122〜+0.142 m、y=−0.215〜−0.211 m 付近。つまり**前方12〜14 cm、右約21 cm**。19.3〜19.7 cmは経路点からの距離で、車体中心からの距離とは異なる。前方閉塞判定は x=0.17〜0.29 m、|y|≤0.15 m の別領域を使うため、blocked_frames=0 と両立する。

物を移動した後に実機走行を確認。移動後の候補通過数は未計測。再発時はケーブル、固定具、周囲の物体とLiDARの走査面を照合する。機体を持ち上げて移動した場合は自己位置を再確認する。

## 付録｜停止中の経路診断

下記をワークスペース外の `~/limo_probe.py` に保存する。探索停止後もSLAM・Nav2・探索ノードは維持し、上記と同じROSドメインで実行する。Nav2には経路計算だけを依頼する。走行指令や探索開始要求は送らない。失敗地点の履歴は再現しないため、実行中の候補と差が出ることがある。

```bash
cd ~/limo_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source .venv/bin/activate
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python ~/limo_probe.py
```

LIDARは近接点による棄却、NAV2は計画失敗、PASSはこの診断の経路検査を通ったことを示す。走行許可や安全性を保証するものではない。

<details>
<summary>診断に使用したPythonコード</summary>

```python
"""Plan only. No motion, navigation goal, or exploration start publisher."""
import math as m
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from action_msgs.msg import GoalStatus
from std_msgs.msg import Bool
from limo_gesture_nav.exploration_node import Explorer

class Probe(Node):
    on_map = Explorer.on_map
    on_scan = Explorer.on_scan
    pose = Explorer.pose
    goal_options = Explorer.goal_options
    make_goal = Explorer.make_goal

    def __init__(self):
        super().__init__('limo_plan_probe')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.grid = self.scan = self.live = None
        self.turn_return = False
        self.avoid = []
        self.blocked = self.clear = 0
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool,'/limo/exploration/alive',self.watch,2)
        self.client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')

    def watch(self,msg):
        self.live = msg.data
        if msg.data:
            raise SystemExit('Exploration active. Stop exploration before probing.')

    def wait(self,f,end):
        rclpy.spin_until_future_complete(self,f,timeout_sec=max(0.,end-time.monotonic()))
        if not f.done():
            raise SystemExit('Planner timeout (4s)')
        return f.result()

    def run(self):
        end = time.monotonic()+12
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.1)
            pose = self.pose()
            if self.live is False and pose and self.grid and self.scan and self.client.server_is_ready():
                break
        else:
            print('Missing input? pose=',pose,'map=',bool(self.grid),'scan=',bool(self.scan),
                  'alive=',self.live,'planner=',self.client.server_is_ready())
            return
        opts = self.goal_options(pose)
        print('Candidates:',len(opts),'pose:',pose)
        for x,y,t in opts:
            print(f'({x:.3f},{y:.3f})',end=' ',flush=True)
            end = time.monotonic()+4
            req = ComputePathToPose.Goal(goal=self.make_goal((x,y,t)),planner_id='GridBased')
            h = self.wait(self.client.send_goal_async(req),end)
            if not h.accepted:
                print('REJECTED')
                continue
            out = self.wait(h.get_result_async(),end)
            if out.status != GoalStatus.STATUS_SUCCEEDED:
                print('NAV2',out.result.error_code,out.result.error_msg)
                continue
            pts = [(a.pose.position.x,a.pose.position.y) for a in out.result.path.poses]
            if len(pts)<2 or m.dist(pts[-1],(x,y))>.12:
                print('ENDPOINT',pts[-1:])
                continue
            length=sum(m.dist(a,b) for a,b in zip(pts,pts[1:]))
            if not .24<=length<=2.15:
                print('LENGTH',length)
                continue
            p=self.pose()
            ts,sx,sy=self.scan
            if not p or time.monotonic()-ts>.48:
                print('STALE_SCAN_OR_TF')
                continue
            c,s=m.cos(p[2]),m.sin(p[2])
            best=(float('inf'),0.,0.)
            for px,py in pts:
                dx,dy=px-p[0],py-p[1]
                if m.hypot(dx,dy)>.31:
                    break
                ds=np.where(np.hypot(sx,sy)>.17,np.hypot(sx-c*dx-s*dy,sy+s*dx-c*dy),np.inf)
                i=ds.argmin()
                best=min(best,(ds[i],sx[i],sy[i]))
            print('LIDAR' if best[0]<.22 else 'PASS',
                  'min=%.3fm point=(%.3f,%.3f)m'%best,'blocked_frames=',self.blocked)
            time.sleep(.05)

rclpy.init()
node=Probe()
try:
    node.run()
finally:
    node.destroy_node()
    rclpy.shutdown()
```

</details>
