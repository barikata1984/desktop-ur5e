# 設計方針

## 目的

mjwarp_ur5e (慣性パラメータ同定) と mj-2d-push (2D pusher-slider) の 2 つの UR5e シミュレーション環境を, 単一コンテナ上の統合パッケージ `ur5e-sim` に統合する.

統合は 2026-06-19 に完了した.

## 構成原則

1. **モジュラーシーン**: ロボット (UR5e, FT300s, グリッパ) は `MjSpec.attach()` でプログラム的に合成し, 環境 / タスク対象物 (ペイロード, スライダー) はオプション引数で選択的に接続する
2. **モジュラーシミュレーション**: Controller, Sensor, Logger を Protocol ベースで差し替え可能にし, SimRunner が組み合わせてループを回す
3. **単一パッケージ**: `ur5e_sim` パッケージ内に `core/`, `pushing/`, `identification/`, `trajectories/` のサブパッケージ

## グリッパ XML 命名規則

グリッパ構成要素 (body/joint/site/geom/actuator) の名前は `gripper_` プレフィックスを付けない.
`pinch`, `base_mount`, `right_*`, `left_*`, `split`, `fingers_actuator` が標準形.
push 版 (`ur5e_gripper.xml`) は 2026-06-23 にこの規則へ統一済み.

## SimRunner の契約

`controller.compute_control(state: dict) -> ctrl(np.ndarray)` を統一インタフェースとする.
PusherSliderMPC はこのシグネチャと異なるため, アダプタ controller で包む.

## 移行方針の結果

import パスの書き換えが主で, ロジック変更は最小限に収まった.
pusher_slider/sim/runner.py の monolithic run() は SimRunner + PushTask に分解した.

## モデルビルダー (2026-06-25 追加)

MuJoCo モデルの組み立てを monolithic XML から `MjSpec.attach()` ベースの Python コードへ移行した.

### 設計決定

- `src/ur5e_sim/core/model_builder.py` に `build_ur5e_model()` を実装
- Menagerie の `ur5e.xml` と `2f85.xml` をそのまま参照 (コピーしない)
- FT300s は `scenes/common/sensors/ft300s.xml` としてスタンドアロン XML を新設
- オフセット値 (attachment_site=0.094 m, gripper_base_mount=0.004 m) は XML ではなく model_builder.py で実行時に上書き
- 全同定パイプラインスクリプトは `build_ur5e_model()` でモデルをロードする

### 移行完了 (2026-06-28)

push migration plan (`notes/PLAN_push_model_builder_migration.md`) に従い, pushing/ スクリプト群の `build_ur5e_model()` 移行を完了した.
`ft300s_xml=None` オプションで FT300s なし構成 (push 用) と FT300s あり構成 (同定用) を同一ビルダーで生成する.

### 直書きシーン XML の削除 (2026-07-02)

`build_ur5e_model()` / `build_spec()` への移行が全経路で完了したことを受け, 直書き XML シーン (`scenes/tasks/*.xml`, `scenes/robots/*.xml`, `scenes/common/robots/*.xml`) を削除した.
モデル組み立ての経路は `build_spec()` の `MjSpec.attach()` 呼び出し列のみになった.
残るシーン XML フラグメントは `scenes/common/environment.xml`, `scenes/common/sensors/ft300s.xml`, `scenes/common/tools/2f85_gripper.xml`, `scenes/objects/payload_box.xml`, `scenes/objects/payload_flat.xml`, `scenes/objects/slider.xml` のみで, いずれも `build_spec()` からのみ読み込まれる.

## ワークスペース・ペイロード・ホームポーズ (2026-06-25~26 追加)

### ワークスペース定義

ワークスペースはロボットベース中心ではなく, 同定初期姿勢におけるピンチサイト位置を中心とする.

- 中心: [0, 0.75, 0.8]
- 半幅: [0.3, 0.3, 0.45]

`build_ur5e_model()` 内の `workspace_region_geom` (contype=0, group=4) にこの値を埋め込み,
最適化スクリプトはこのジオメトリから境界を読み取る.
値は 2026-07-11 にベース位置シフト (`base.pos` を `[0, 0.1, 0.3]` から `[0, 0.2, 0.3]` に変更) と合わせて再チューニングした.

### ペイロードアタッチポイント

ペイロードは `ft300s_ft_sensor` ではなく `gripper_pinch` にアタッチする.
FT センサ以降の質量を測定対象に含めるための設計判断.

### ホームポーズ

`_ARM_HOME_QPOS` は同定初期姿勢 `[1.324683, -1.468515, 1.368294, -1.470575, -1.570796, -0.246113]` とする.
これにより最適化開始点がワークスペース内に収まる.

### 速度・加速度制約のデフォルト値 (2026-07-11 追加)

励起軌道最適化の関節速度・加速度上限をデフォルトで有効化した.

- `dq_max`: π/2 rad/s (UR5e 公式速度上限 π rad/s の半分)
- `ddq_max`: π rad/s² (Cambridge Robotica 2024 実践値 6 rad/s² の半分)
- `ee_max_linear_velocity`: 0.25 m/s

回帰行列の列正規化 (`column_scale`) も `with_ft_offset` の設定に関わらず常時適用する (デフォルト True).
