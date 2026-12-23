# RealSense D455 + LiDAR による早期再計画（試験用）

既定は無効。ROS 2 実機で未検証。Orbbec は使用しない。既存の速度監視、空転時の停止、WAIT_REAR と後方確認を残す。すでに停止した車体のロック解除や後退許可は行わない。

## 停止して検証

地図を保存して既存の起動を終了し、このブランチをビルド。通常の SLAM 起動で ros1_control:=verify、enable_motion:=false、exploration:=false、turn_return:=false、ros1_camera:=realsense と rgbd_params:="$PWD/config.local/rgbd.yaml" を指定する。カメラの取付位置と角度は実測値に合わせ、use_camera_mount: true とする。

別端末で同じ ROS ドメイン、仮想環境、install/local_setup.bash を読み込んで、ワークスペース直下から python tools/preview_detour.py を実行。空の状態と前方50cmの箱で両センサーの表示を比較する。? や誤検出が続く場合は走行しない。

## 有効化

静止検証後に停止し、探索用の起動端末で次を設定する。

```bash
export LIMO_DETOUR_YAML="$PWD/config.local/rgbd.yaml"
```

同じ YAML を rgbd_params に指定し、turn_return:=false、ros1_camera:=realsense、exploration:=true を使用する。orbbec_model_path は指定しない。独立した停止手段と監督者を用意し、平坦で開けた試験区域でのみ使用。機体と地図、点群の位置を確認してから探索を開始する。停止は /limo/exploration/stop を使用。次回起動前に unset LIMO_DETOUR_YAML で従来動作に戻る。

前方のLiDAR点が2回続く、または近い深度点を検出すると、前進中の目標を REPLAN で取り消す。左右の候補に絞り、経路の先頭を再検査する。深度は前方の補助判定でありNav2全域に障害物を追加しない。40cm未満の深度、死角、段差には対応できない。閾値は暫定。経路が成立しない場合やデータの途絶時は停止し得る。連続走行や衝突防止は保証しない。
