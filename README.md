# AgileX LIMO のジェスチャー操作・自律探索・2D/3Dマッピング

ROS 1 Melodic 搭載の AgileX LIMO を、別の PC 上の ROS 2 Jazzy から制御するシステムです。LiDAR で2D地図を作り、RealSense のカラー画像と深度から同じ座標系に3D点群を蓄積します。Orbbec の RGB 映像は前方の物体候補を検出するために使います。RViz で地図、車体位置、点群、枠付きの認識映像を表示できます。

## できること

| 機能 | 内容 |
| --- | --- |
| ジェスチャー操作 | RGBと位置合わせ済み深度から手を認識し、停止、巡回、ホーム帰還、ロックなどを指示 |
| 2D SLAM | SLAM Toolbox が LiDAR とオドメトリから占有格子を更新。画像と YAML、再開用のポーズグラフを出力 |
| 自律探索 | 地図の未観測領域に近い安全な候補を選び、Nav2 の経路計画とライブ LiDAR で確かめて走行 |
| スタック復帰 | 空転も含めて前進不足を検知。旋回して通過点へ前進で戻る方法を優先し、旋回できない場合は後方確認後に短く後退 |
| 保存地図での自己位置推定 | AMCL と LiDAR 照合を使って現在位置を推定。車体を手で移動した後は再測位を明示的に実行 |
| カラー3Dマッピング | RealSense の校正情報で深度を3Dに戻し、画像取得時刻の姿勢を使ってカラー点群を蓄積。PLYとして保存・再読込 |
| Orbbec の前方認識 | RGB単独で物体を検出。分類が付かない場合も床との見た目の差で候補を表示 |
| 停止と通信断への備え | PC側の速度監視と機体側の監視を通して駆動。停止指示や必要な入力の途絶でゼロ速度を出力 |

## ハードウェアと実行環境

| 機器 | 検証構成と役割 |
| --- | --- |
| AgileX LIMO | 差動二輪モード。機体側で ROS 1 Melodic、LIMO のベースドライバーと車輪オドメトリを使用 |
| YDLIDAR X2L | 2D SLAM、障害物検出、空転判定。検証機で配信された LiDAR の範囲は前方180° |
| Intel RealSense D455f | ジェスチャー認識とカラー3D点群に使用。640×480 のカラーと深度を取得し、ROS 2 には位置合わせ済みの320×240を配信 |
| Orbbec DaBai | 機体前方の RGB カメラ。検証機では深度側のUSB切断を観測したため、同時マッピング時はRGBだけを使用 |
| 後方センサー | オプション。検証機では現地確認で後退を許可。別の後方 LiDAR を使う構成では `LaserScan` と `base_link` への TF を設定 |
| ROS 2 PC | Ubuntu 24.04、ROS 2 Jazzy、Python 3.12、Nav2、SLAM Toolbox、RViz。機体とはローカルネットワークの SSH で接続 |

RealSense を取り付けた位置と向きに合わせて、RGB-Dノードの取付TFまたはパラメータを設定します。実機試験では台車中央・床から約30 cm・前向き水平という概算値を使用したため、センサー間の厳密な位置合わせには取付位置の計測が必要です。

## アーキテクチャ

```mermaid
flowchart LR
    subgraph l["AgileX LIMO / ROS 1 Melodic"]
        scan["X2L · オドメトリ · TF"]
        camera["RealSense RGB・深度・校正"]
        orbbec["Orbbec RGB"]
        guard["駆動監視ノード"]
        chassis["ベースドライバー"]
        guard -->|"監視済み速度"| chassis
    end

    subgraph p["PC / ROS 2 Jazzy"]
        bridge["ROS 1 センサーブリッジ"]
        slam["SLAM Toolbox / AMCL"]
        map["2D地図 · map → odom"]
        rgbd["RGB-D 点群蓄積"]
        gesture["MediaPipe ジェスチャー"]
        detect["Orbbec 物体認識"]
        explorer["探索・復帰判定"]
        nav["Nav2"]
        behavior["行動管理"]
        mux["twist_mux · 速度監視"]
        rviz["RViz"]
        bridge --> slam --> map
        bridge --> rgbd
        map --> rgbd
        bridge --> gesture --> behavior
        map --> explorer
        bridge --> explorer
        detect --> explorer
        explorer -->|"復帰の安全確認とゴール"| behavior
        behavior -->|"ナビゲーションアクション"| nav
        nav -->|"速度指令"| behavior
        behavior -->|"許可された速度または停止"| mux
        map --> rviz
        rgbd --> rviz
        detect --> rviz
    end

    scan -->|"SSH"| bridge
    camera -->|"SSH"| bridge
    orbbec -->|"独立したSSHストリーム"| detect
    mux -->|"ブリッジ経由のSSH"| guard
```

### 実装の内訳

| 実装 | 主な責務 |
| --- | --- |
| [ROS 1 ブリッジ](src/limo_gesture_nav/limo_gesture_nav/ros1_sensor_bridge_node.py) | SSH経由のセンサー転送、機体とPCの時刻差の推定、RGB-Dの縮小と校正のスケーリング、速度指令と監視状態の中継 |
| [行動管理](src/limo_gesture_nav/limo_gesture_nav/behavior_manager_node.py) | Nav2のゴール所有、状態遷移、センサー・通信の監視、運動範囲の制限、ゴール取り消し |
| [探索ノード](src/limo_gesture_nav/limo_gesture_nav/exploration_node.py) | 未観測領域に近い候補の選定、経路と直近の観測の照合、空転・停止・復帰の判断 |
| [空転判定](src/limo_gesture_nav/limo_gesture_nav/stuck_detection.py) | 速度指令、オドメトリの前進量、LiDARで見た周囲の相対運動を比較 |
| [旋回して戻る判定](src/limo_gesture_nav/limo_gesture_nav/turn_recovery.py) | 通過点の軌跡、地図、最近のLiDAR測距、Orbbec候補から旋回範囲と前進経路を確認 |
| [後方確認](src/limo_gesture_nav/limo_gesture_nav/rear_clearance.py) | 後方観測のカバー範囲と距離をチェック。範囲外・障害物あり・不明を区別 |
| [再測位](src/limo_gesture_nav/limo_gesture_nav/relocalization_node.py) | 停止状態のLiDARを保存地図と照合し、候補をAMCLで確認 |
| [RGB-D点群](src/limo_gesture_nav/limo_gesture_nav/rgbd_map_node.py) | RGB-Dと工場校正から投影し、既定4 cmのボクセルで蓄積。ROSの `map` 座標で配信・保存 |
| [Orbbec認識](src/limo_gesture_nav/limo_gesture_nav/orbbec_obstacle_node.py) | RGB単独ストリームと EfficientDet-Lite の推論、床の見た目との差による候補、枠付き画像 |
| [機体側駆動監視](src/limo_gesture_nav/scripts/limo_ros1_drive_guard.py) | 受け取った速度指令の鮮度と接続状態を監視。約250 ms途絶すると停止し、新しいゼロ指令を受け取ってから再許可 |

### 復帰と停止

1. 前方障害物が続くか、直進指令に対して進行が足りないと判断したら、ゴールを取り消して停止します。車輪が空転してオドメトリだけが進む場合は、前後の LiDAR 観測から実際の移動と周囲が静止している仮説を比較します。形状に乏しい場所では両者の区別が難しくなります。
2. `WAIT_REAR` で、直近8秒の観測と過去に通った短い区間から旋回できるか判断します。条件を満たす場合は `TURN_BACK` で旋回します。
3. `WAIT_RETURN` で、旋回後に取得した LiDAR と Orbbec の結果で前方を確認します。通れる場合は `RETURN_RECENT` に移り、直前の通過点までおよそ30〜48 cm前進します。
4. 旋回できない場合は `WAIT_REAR` で停止し、後方の安全を確認できた時点で `BACKUP` に移ります。Nav2 の `BackUp` は約22 cm、約4 cm/sです。後方観測がない機体では、現地の操作者が1回分を明示的に許可します。旋回を途中で中止した場合は、その時点の向きで後方を確認し直します。
5. 復帰に成功すると、スタックした場所を避けて次の候補を計画します。STOP、通信・必要なセンサーの途絶、運動範囲外、復帰中の空転などでは `PAUSED` になります。

Orbbec の RGB 出力は前方候補です。分類の誤りや影による反応があり、距離と幾何学的な走行可否は LiDAR と地図で確認します。LiDARが通る高さより低い段差や物体、視野外から進入する物体は検知に限界があります。試験では現地で停止できる状態を確保してください。

### 主なインターフェース

| トピック・サービス | 内容 |
| --- | --- |
| `/scan`、`/odom`、`/tf`、`/tf_static` | LiDAR、車輪オドメトリと座標変換 |
| `/camera/color/image_raw`、`/camera/depth/image_raw`、`/camera/color/camera_info` | RealSenseのカラー、登録済み深度、RGB校正 |
| `/map` | 2D占有格子 |
| `/limo/rgbd/live_points`、`/limo/rgbd/map_points` | 現在のカラー点群と蓄積した3D点群 |
| `/limo/perception/front_view`、`/limo/perception/front_obstacles` | Orbbecの枠付き映像と候補のJSON |
| `/gesture_cmd`、`/limo/control/status` | ジェスチャー指示、駆動監視・速度の状態 |
| `/limo/mapping/state` | 最新の探索ステート。起動コマンドから継続表示 |
| `/limo/exploration/start`、`/limo/exploration/stop` | 探索開始と停止 |
| `/limo/exploration/confirm_rear_clear` | 後方確認済みの短い後退を1回許可 |
| `/limo/relocalize`、`/limo/localization/status` | 保存地図で再測位を要求し、その結果を取得 |
| `/limo/rgbd/save` | 現在の3D点群を設定済みのPLYへ保存 |

## セットアップ

### 1. PCにROS 2ワークスペースを用意

ROS 2 Jazzy を `/opt/ros/jazzy` に導入した Ubuntu 24.04 で実行します。ROSのPythonパッケージを仮想環境から参照できるよう、システムのPython 3.12を使用します。Git、curl、rosdep、colcon、venvが必要です。 [ROS 2 Jazzy のインストール](https://docs.ros.org/en/jazzy/Installation.html)

```bash
git clone https://github.com/okome88/limo-gesture-nav.git limo_ws
cd limo_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/limo_gesture_nav --ignore-src -r -y

python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
colcon build --symlink-install --packages-select limo_gesture_nav
```

初めてrosdepを使うPCでは、ROSのインストール手順に沿って `sudo rosdep init` と `rosdep update` を済ませます。RVizや地図保存ツールが入っていない環境では `ros-jazzy-rviz2`、`ros-jazzy-nav2-map-server` を追加してください。

Jetson上のROS 1 Melodic機をSSHで使う場合、PCにはLIMOのベースドライバーは不要です。PCに直結したROS 2機で `base_port` を使う場合は、対応するブランチの公式パッケージを `src/limo_ros2` に配置してビルドします。 [AgileX LIMO ROS 2](https://github.com/agilexrobotics/limo_ros2)

### 2. 認識モデルを準備

```bash
mkdir -p models
curl -fL -o models/hand_landmarker.task \
  https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
curl -fL -o models/efficientdet_lite2_int8.tflite \
  https://storage.googleapis.com/mediapipe-models/object_detector/efficientdet_lite2/int8/1/efficientdet_lite2.tflite
```

モデルは Google の配布元から取得します。 [Hand Landmarker](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker) · [Object Detector](https://developers.google.com/edge/mediapipe/solutions/vision/object_detector)

### 3. LIMO側のドライバーとRealSenseを準備

機体側の `~/agilex_ws/devel/setup.bash` で、`limo_bringup`、`ydlidar_ros`、必要に応じて `astra_camera` が参照できるようにします。ブリッジが専用のROS masterでセッションを開始します。実機のデバイスは通常 `/dev/ttyTHS1` と `/dev/ydlidar` です。 [AgileX LIMO ROS 1](https://github.com/agilexrobotics/limo_ros) · [Orbbec Astra ROS ドライバー](https://github.com/orbbec/ros_astra_camera)

RealSense を使う場合、LIMOに [Librealsense v2.55.1](https://github.com/realsenseai/librealsense/releases/tag/v2.55.1) と、ROS Melodic の `roscpp`、`image_transport`、`sensor_msgs` を用意してください。Jetson の実機では RSUSB バックエンドを使いました。次はリポジトリをLIMO側にも配置して、機体上でビルドする例です。 `REALSENSE_SDK` は SDK のインストール先に合わせてください。 [RealSense SDK と Jetson](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md)

```bash
source /opt/ros/melodic/setup.bash
REALSENSE_SDK="$HOME/.local/realsense"
install -d "$HOME/.local/libexec"
g++ -std=c++14 -O2 $(pkg-config --cflags roscpp image_transport) \
  -I"$REALSENSE_SDK/include" src/limo_gesture_nav/scripts/limo_realsense_ros1.cpp \
  -L"$REALSENSE_SDK/lib" -Wl,-rpath,"$REALSENSE_SDK/lib" \
  -lrealsense2 $(pkg-config --libs roscpp image_transport) \
  -o "$HOME/.local/libexec/limo-realsense-camera"
```

USBアクセスが拒否される場合は `lsusb` でRealSenseのバス番号とデバイス番号を確認し、機体側のUSB権限を設定します。D455fで一時的に個別デバイスを許可する例です。

```bash
limo_usb=$(lsusb -d 8086:0b5c | awk 'sub(/:$/, "", $4) {print "/dev/bus/usb/"$2"/"$4}')
if [ -c "$limo_usb" ] && [ ! -w "$limo_usb" ]; then
  limo_acl=$(mktemp)
  getfacl -p "$limo_usb" > "$limo_acl" && sudo setfacl -m "u:$USER:rw" "$limo_usb"
fi
# 動作確認を終えた同じ端末から復元
# sudo setfacl --restore="$limo_acl"
```

## 実行例

### A. SSHを確立して車輪を止めたまま検証

PCの端末を1つ開き、LIMOのユーザー名とアドレスを指定します。SSHのホスト鍵は初回接続時に機体と照合します。

```bash
export LIMO_SSH_TARGET='agilex@LIMOのIPアドレス'
ssh -M -S "$HOME/.ssh/limo-ros1-control" -N "$LIMO_SSH_TARGET"
```

別のPC端末で次を実行します。 `verify` モードでは、機体の `/cmd_vel` にゼロ速度を出力しながらLiDAR・オドメトリ・SLAMを検証できます。

```bash
cd ~/limo_ws
export LIMO_SSH_TARGET='agilex@LIMOのIPアドレス'
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./run_local.sh mode:=slam ros1_target:="$LIMO_SSH_TARGET" \
  ros1_control_path:="$HOME/.ssh/limo-ros1-control" \
  ros1_control:=verify ros1_camera:=realsense \
  model_path:="$PWD/models/hand_landmarker.task"
```

`preview` モードには地図作成や駆動を伴わず、センサーやジェスチャーだけを確認する使い方もあります。設置場所に合わせるには `./run_local.sh --show-args` で引数を確認します。

### B. 自律探索と2D・3D同時マッピング

静止検証の起動を終了してから、以下で動作用の設定を用意します。巡回とホーム帰還を使う場合は、地図の原点と現地の経路を照合した座標を設定します。

```bash
mkdir -p config.local maps
cp -n src/limo_gesture_nav/config/waypoints.yaml waypoints.local.yaml
cat > config.local/rgbd.yaml <<YAML
limo_rgbd_map:
  ros__parameters:
    use_camera_mount: true
    camera_pose_xyz_rpy: [0.0, 0.0, 0.30, 0.0, 0.0, 0.0]
    voxel_size: 0.04
    save_path: "$PWD/maps/room_rgbd.ply"
YAML
```

`camera_pose_xyz_rpy` は `[x, y, z, roll, pitch, yaw]` です。位置は前・左・上の順でメートル、角度は前向き水平を基準にラジアンで指定します。上の値は検証機の例です。外部からカメラの取付TFを配信できる構成では `use_camera_mount: false` を指定します。

```bash
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./run_local.sh mode:=slam exploration:=true turn_return:=true \
  ros1_target:="$LIMO_SSH_TARGET" ros1_control_path:="$HOME/.ssh/limo-ros1-control" \
  ros1_control:=drive ros1_camera:=realsense enable_motion:=true \
  model_path:="$PWD/models/hand_landmarker.task" \
  orbbec_model_path:="$PWD/models/efficientdet_lite2_int8.tflite" \
  rgbd_params:="$PWD/config.local/rgbd.yaml" waypoints:="$PWD/waypoints.local.yaml"
```

別端末で同じROSドメインを指定してRVizを開きます。

```bash
cd ~/limo_ws
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./run_local.sh --ros2 run rviz2 rviz2 -d src/limo_gesture_nav/config/simultaneous_mapping.rviz
```

RVizで自己位置と周囲を確認し、以下を別端末で実行して探索を開始します。このコマンドは開始要求を一度送り、その後は状態を表示します。車体を止める操作にはSTOPサービスを使います。

```bash
cd ~/limo_ws
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./run_local.sh --start-exploration
```

`WAIT_REAR` で旋回できないと判定された場合、後方センサー付き構成では最新の後方測距で安全を確認すると後退します。後方センサーがない機体では、現地で車体の真後ろ50 cmとその左右を確認し、次のサービスを呼びます。旋回の判定中は後退許可が通りません。

```bash
./run_local.sh --ros2 service call /limo/exploration/confirm_rear_clear std_srvs/srv/Trigger '{}'
```

停止します。

```bash
./run_local.sh --ros2 service call /limo/exploration/stop std_srvs/srv/Trigger '{}'
```

### C. 地図を保存・再利用

停止後に、SLAMノードを起動した状態で保存します。画像とYAMLはAMCL用、ポーズグラフは後日のマッピング再開用、PLYはカラー点群用です。

```bash
mkdir -p maps
./run_local.sh --ros2 run nav2_map_server map_saver_cli -t /map -f "$PWD/maps/room"
./run_local.sh --ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/room'}"
./run_local.sh --ros2 service call /limo/rgbd/save std_srvs/srv/Trigger '{}'
```

マッピングを再開するには、[SLAM設定の例](src/limo_gesture_nav/config/slam_params.yaml)をコピーし、`map_file_name` にポーズグラフの拡張子なしのパス、`map_start_pose` に地図上で確認した現在の `[x, y, yaw]` を設定します。その設定を `slam_params:=...` で指定します。同じ2D地図座標で3D点群も引き継ぐときは、RGB-DパラメータYAMLに `resume_path` として保存済みPLYを指定し、`save_path` には別名を設定できます。

既存地図で位置推定する場合は、上の走行コマンドのモードを `mode:=localization` にし、`map:="$PWD/maps/room.yaml"` と `relocalization:=true` を指定します。SLAM専用の `rgbd_params` は省略します。車体を手で運ぶときは先に探索を止め、床に置いて静止してから再測位します。

```bash
./run_local.sh --ros2 service call /limo/relocalize std_srvs/srv/Trigger '{}'
./run_local.sh --ros2 topic echo /limo/localization/status \
  --qos-durability transient_local --qos-depth 1
```

`localized` と出たらRVizで位置・向きを確認して探索を始めます。候補が曖昧な場合は、RVizの **2D Pose Estimate** の出力先を `/limo/relocalization/hint` に設定し、おおよその位置と向きを与えて照合範囲を絞れます。

### ジェスチャー

| 合図 | 指示 | 主な条件 |
| --- | --- | --- |
| パー | STOP | 走行や復帰を停止 |
| ピース | PATROL | 通常の巡回モードの待機中 |
| 人差し指 | RETURN_HOME | 通常の巡回モードでホームへ帰還 |
| グー | LOCK | 現在の運動を取り消してロック |
| サムズアップ | RESUME | 通常の巡回モードの一時停止から再開 |
| サムズアップを2秒保持 | UNLOCK | 通常の巡回モードのロック解除 |

手首の深度を取り、既定では0.5〜2.0 mの範囲で合図を処理します。巡回・帰還を使う起動では `exploration:=false` とし、現地で確認した座標を指定します。自律探索中は開始サービスと停止サービスが基本の操作口です。

## 検証と既知の制約

- 実機で、LiDAR・RealSense・Orbbec RGBの同時配信、2D地図とカラー3D点群の生成・保存、駆動通信断時の停止、後方確認後の短い後退と別経路の選択を確認しました。
- 空転判定は、停止中の実機LiDARに模擬の車輪オドメトリを組み合わせて検証しました。旋回から前進で戻る復帰と、旋回できない場合の最新版の後退切り替えは、分岐と停止をテストし、実機ではアクションとセンサーが利用可能なところまで確認しました。
- 保存地図での再測位は実機のLiDARで照合しました。似た場所が複数ある場合や、手で運んだ後に観測が足りない場合は確認が保留になります。手動プロポの操作確認は未実施です。
- 3D点群には2D SLAMの座標変換とオドメトリ由来の誤差が残ります。過去の全視点を再最適化する独立した3D SLAMは未実装です。

ROSを起動せずに単体テストを実行できます。

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/local_setup.bash
python -m pytest -q src/limo_gesture_nav/test
```

テストはジェスチャー判定、通信監視、RGB-D復号、地図処理、空転検知、旋回・後退の許可と停止条件を含みます。メディアモデル、ベンダー依存、ビルド成果物、現地地図、画像、接続情報はリポジトリ外で管理します。

## 今後の展望

1. **低い障害物の検知**。RealSenseを車体に対して校正し、床面を除いた近距離の3D点群をNav2のコストマップに反映する。低い壁や箱で、停止距離と誤検知率を記録する。
2. **後方の観測と復帰能力**。後方LiDARや近距離センサーで死角を減らす。直線後退、旋回復帰、停止維持を同じ試験コースで比較し、成功率と停止距離で評価する。
3. **地図の精度と再測位**。取付姿勢を実測し、キーフレームごとの姿勢補正を導入する。往復で同じ壁がどれだけ二重に見えるかと、手で移動した後の再測位成功率を測る。
4. **再現できるテストと監視**。同意を得た検証用の短いROS bagを用意し、空転、カメラ途絶、通信断、低い障害物を再生できるようにする。CIで単体テストを実行し、RVizで止まった理由を確認できる表示を追加する。

## ライセンス

本リポジトリの独自実装は [Apache License 2.0](LICENSE) です。AgileXのドライバー、RealSense SDK、MediaPipeモデルには各配布元の条件が適用されます。
