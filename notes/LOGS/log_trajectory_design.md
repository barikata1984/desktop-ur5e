# 軌道設計ログ

## 2026-06-23 インタラクティブ軌道設計ツール (IK コーンスイープ) の実装

### 目的

慣性同定用の励起軌道を手動設計するのではなく, UR5e の手首付近に作業面を設け, MuJoCo GUI でリアルタイムにプレビューしながら軌道を生成・エクスポートするツールを実装した.

---

### 追加ファイル

- `scripts/view_pose.py` — IK ベースのコーンスイープ軌道生成スクリプト. MuJoCo passive viewer (GUI) でリアルタイム可視化, 軌道を `_traj.json` 形式でエクスポートする
- `scenes/tasks/trajectory_design.xml` — 軌道設計専用シーン (UR5e + FT300s + Robotiq 2F-85, ペイロードなし)
- `scenes/common/robots/ur5e_ft300s_gripper_no_payload.xml` — FT300s ロボット変形版 (慣性同定ペイロードを除いた構成)

---

### 軌道パラメータ

| パラメータ | 値 |
|---|---|
| 総時間 | 20 s |
| サンプリングレート | 100 fps |
| ステップ数 | 2000 |
| 作業面中心 (TCP からの高さ) | +15 cm |
| コーン半頂角 | 30 deg (= 頂角 60 deg) |
| wrist_3 オフセット | +90 deg |

---

### 出力形式

`results/cone_sweep_traj.json` に `_traj.json` 形式で出力する.
各ステップに `t`, `q`, `dq`, `ddq` を持つオブジェクトの配列.

---

### /simplify レビューで適用したクリーンアップ

`view_pose.py` に対して /simplify レビューを実施し, 以下を修正した.

- コメント内の角度表記の誤り (45 deg → 30 deg, 90 deg → 60 deg 頂角) を修正
- `close_gripper_sim()` を `pushing.keyframe` から再利用するよう変更 (独自実装の dead code を削除)
- 意味のない `*1.0` 乗算を削除

---

### 発見した知見

**FT300s ロボット XML の body/site 命名**

FT300s あり構成のロボット XML は, FT300s なし版と body/site 名が異なる.
例: `pinch` → `gripper_pinch`, `base_mount` → `gripper_base_mount`.
FT300s あり構成を使うスクリプトでは, これらの名前を確認して参照する必要がある.

**MuJoCo passive viewer でのカスタムフレーム可視化**

`mujoco.viewer.launch_passive` の `user_scn` に対し, `mjv_connector` と `mjv_initGeom` を組み合わせることで, RGB 矢印 (XYZ 軸) などのカスタムジオメトリをリアルタイム描画できることを確認した.

---

## 2026-06-23 グリッパ命名統一, MPC 進捗表示, 軌道時間変更

### グリッパ XML 命名統一

push 版 (`ur5e_gripper.xml`) のグリッパ body/joint/site/geom 名に付いていた `gripper_` プレフィックスを除去し, FT300s 版との命名規則を揃えた.

主な変更対応表:

| 変更前 | 変更後 |
|---|---|
| `gripper` (body) | `gripper_mount` |
| `gripper_base_mount` | `base_mount` |
| `gripper_pinch` | `pinch` |
| `gripper_right_*` | `right_*` |
| `gripper_left_*` | `left_*` |
| `gripper_split` | `split` |
| `gripper_fingers` | `fingers_actuator` |

参照側ファイル (`push.xml`, `task.py`, `keyframe.py`) の名前も同時更新した.
全 94 テストがパスしたことを確認した.

変更対象ファイル:

- `scenes/common/robots/ur5e_gripper.xml`
- `scenes/tasks/push.xml`
- `src/ur5e_sim/pushing/task.py`
- `src/ur5e_sim/pushing/keyframe.py`

### MPC 進捗表示

`pushing/task.py` の MPC プッシュループに, `\r` 上書きによるリアルタイム進捗表示を追加した.
10 ステップごとに `[XX.X%]` 形式で標準出力に出力される.

### 軌道時間変更

`scripts/view_pose.py` のコーンスイープ軌道を 20 s (2000 ステップ, 100 fps) に変更した.
(上記"軌道パラメータ"表は初回記録時点で既に 20 s を反映済み)

---

## 2026-06-25~26 グリッドサーチ実行 (ワークスペース・ペイロード更新後) と励起品質分析

### グリッドサーチ実行結果 (24 条件)

スイープ構成: ワークスペース半幅 (3) × EE 速度 (2) × dq (2) × ddq (2) = 24 条件.
ワーカー数を 14 から 24 に増加 (32 コアマシンに合わせ, 条件数にも一致).

全 24 条件で条件数は有限 (6.2–11.2) となり, site_name バグ修正の効果を確認した.
ただし全条件が infeasible (余裕 ≈ -0.0000).

| 評価軸 | 最良値 | 備考 |
|---|---|---|
| 条件数最小 | 6.234 | dq=π, ddq=4π (高速; 実機では危険) |
| 安全寄り | ≈ 10.9 | dq=π/2, ddq=2π |

違反した制約は主に EE 速度上限と payload_workspace (ペイロードがワークスペース境界をわずかに超える).

### 励起品質分析 — FIM と相関行列

条件数を補完する診断として, FIM 固有値スペクトル, パラメータ相関行列, 列ノルムを算出した.

**主な発見**:

- b_tz↔m 相関 0.98: z 方向バイアスと質量が強く結合している
- b_fx↔hy 相関 0.98: x 方向力バイアスと y 軸角運動量が結合している
- b_fy↔hx 相関 -0.97: y 方向力バイアスと x 軸角運動量が逆相関している

この結合は, 最適化後もポーズ変動が矢状面 (xz 平面) に偏っているため,
バイアスと重力ベクトルの相対的な変化が不十分であることを示す.

**文献との整合**:
Duan et al. (2022), Swevers et al. の先行研究および Cramér-Rao 理論はいずれも,
FIM 相関行列を条件数の補助診断として使うことを支持する.

### 結論

条件数を目的関数とすること自体は妥当.
問題は制約が緊すぎて十分なポーズ変動が得られないことにある.
制約の緩和 (EE 速度上限, payload_workspace 上限) か,
矢状面外への軌道変動を促すペナルティ項の追加が次の方針候補.

---

## 2026-06-26 dq スイープ, 水平初期姿勢実験, D-最適基準の分析

### dq スイープ結果 (FIM 相関行列への影響)

dq = π/2, π, 2π, 3π, 4π および制約なしの 6 条件で b_tz↔m 相関を測定した.

| dq (rad/s) | b_tz↔m 相関 | 備考 |
|---|---|---|
| π/2 | 0.98 | ハードウェア安全限界未満 |
| π | 0.98 | UR5e 仕様上限 |
| 2π | ~0.90 | 仕様超過 |
| 3π | ~0.80 | 仕様超過 |
| 4π | 0.67 | 仕様超過 |
| 無制限 | さらに低下 | 仕様超過 |

UR5e のハードウェア制限は dq ≤ π rad/s (180°/s). ddq は公式仕様なし; 実用上限は約 2π rad/s².
dq ≤ π の範囲内では, バイアス-重力相関は EE 速度, 軌道時間, 初期姿勢に関係なく 0.97–0.98 に留まる.

**根本原因**: Fourier 係数の探索上限は dq_max/ddq_max から計算される (Fourier 境界).
EE 速度制約は Fourier 境界に影響しない.
軌道時間の増加は base_freq=0.2 (周期 5 s) の繰り返しにすぎず, 探索空間を広げない.

### 水平初期姿勢実験

tool0 の初期姿勢を水平姿勢 (z 軸が world y 方向) に変更して最適化を再実行した.

- 相関ペアが b_tz↔m → b_ty↔m にシフトした
- 相関の大きさはほぼ変化なし (~0.97)

初期姿勢の変更ではバイアス-重力の構造的結合を解消できないことを確認した.
結合が生じる軸は姿勢に依存して入れ替わるだけであり, 問題の本質は Fourier 境界にある.

### D-最適基準の分析

目的関数として det(FIM) 最大化 (D-optimality) と条件数最小化を比較・検討した.

- **条件数**: 最大固有値と最小固有値の比のみを評価する. 中間の固有値方向の改善は目的に含まれない
- **D-最適**: 全固有値の積 (行列式) を最大化する. 相関の高い方向を含むすべての固有値方向に対して積極的に改善しようとする

D-optimality のほうがバイアス-重力相関の低減に有効である可能性がある.
実験的検証は未実施 → TODO 参照.

---

## 2026-06-28 グリッドサーチ 24 条件の詳細結果

site_name バグ修正・ワークスペース再定義・ペイロード設定変更後に 24 条件のグリッドサーチを実施した.
スイープ構成: EE 速度 [0.20, 0.25 m/s] × dq [π/2, π rad/s] × ddq [2π, 4π rad/s²] × ワークスペース半幅 3 設定.

**ベスト条件**

| 条件名 | 条件数 |
|---|---|
| wsx25_y35_ee025_dq1pi_ddq4pi | 6.23 |

全 24 条件が infeasible (ee_velocity 余裕 ≈ -0.0000). 条件数は全条件で有限 (6.2–11.2) となり,
site_name バグ修正の効果を最終確認した.

infeasibility の主要違反制約は EE 速度上限と payload_workspace (ペイロードがワークスペース境界をわずかに超える).
EE 速度上限を引き上げるか, 反復回数を増やすことで実行可能解が得られる可能性がある → ISSUES 参照.

---

## 2026-07-11 列正規化バグ修正, リスタート選定バグ修正, 最適化パラメータ調整

### 回帰行列の列正規化がデフォルト無効になっていたバグ

**発見**: `OptimizerConfig.ft_offset_column_scale and cfg.with_ft_offset` というゲート式が入っており, `with_ft_offset=False` のデフォルト経路 (10 パラメータ回帰) では `compute_condition_number(column_scale=...)` に常に False が渡されていた.
回帰行列の列 L2 ノルムは慣性テンソル・一次モーメント・質量で単位が異なり, max/min 比 ≈ 16 倍あるため, 列正規化なしの条件数はスケール依存で意味が歪む.

**文献確認**: Presse & Gautier (1993, IEEE ICRA), Wilson et al. (2014, IEEE T-RO), Lee et al. (2021, Automatica) が座標依存な条件数基準の問題と正規化の必要性を主張している.

**実測**: 同じ回帰行列で条件数が cond=29.7 (未正規化) → 3.9 (列正規化) と大きく変わることを確認した.

**修正**: `OptimizerConfig.ft_offset_column_scale` を `column_scale` にリネームし, `with_ft_offset` と独立に常時適用する (デフォルト True) よう変更した. `io.py` の JSON key, `scripts/optimize_trajectory.py` と `scripts/grid_search.py` の CLI 変数, テストの期待値スナップショットも合わせて更新した.
テスト `test_condition_number_column_scale_affects_base_regressor` を追加した.

### リスタート選定ロジックのバグ

**発見**: `_RestartAggregator.process` が feasibility を無視し, 生の条件数だけで best を選んでいた.
結果として, margin=-4.3 (大きな制約違反) で cond=1.84 のリスタートが, margin=-0.001 (数値誤差レベル) で cond=2.04 のリスタート群を押しのけて選ばれる誤動作が生じていた.

**修正**: `_is_better_restart` 関数を追加した. 判定順序は feasible が infeasible に優先し, 両方 feasible なら条件数が低い方, 両方 infeasible なら margin の絶対値が小さい方 (違反が小さい方) を優先する.
`restart_history` の各エントリに軌道パラメータ `x` を保存するよう変更し, 事後的なリスタート選び直しを可能にした.
テスト `test_is_better_restart_prefers_feasible_over_lower_condition_number`, `test_restart_aggregator_selection_prefers_feasible` を追加した.

### CLI/YAML デフォルト値の更新

`scripts/optimize_trajectory.py` と `configs/identification_default.yaml` のデフォルト値を変更した.

| パラメータ | 変更前 | 変更後 | 根拠 |
|---|---|---|---|
| `--with-ft-offset` | False | True | 16 パラメータ回帰 (FT センサバイアス 6 項を含む) をデフォルトに |
| `--ee-max-linear-velocity` | 0.0 (無効) | 0.25 m/s | |
| `--dq-max` | 1.5 | π/2 ≈ 1.5708 rad/s | UR5e 公式速度上限 π rad/s の半分 |
| `--ddq-max` | 0.0 (無効) | π ≈ 3.1416 rad/s² | Cambridge Robotica (2024) "Electro-mechanical modeling and identification of the UR5 e-series robot" の実践値 6 rad/s² の半分 |
| `render_excitation.py --multi-camera` | False | True | 4 視点グリッド動画をデフォルトに |

### 最適化実行の実測結果

max_iter=200, n_monte_carlo=40, early_stop (target_cond=10, patience=25) で複数回フルランを実施した.

- cond=2.16, margin ≈ -0.0001 水準 (数値誤差レベルのわずかな違反) まで到達
- ワークスペース半幅を [0.3, 0.3, 0.45] (中心 y=0.75, z=0.8) に広げた設定で max_iter=100 に短縮すると, SLSQP の収束が浅くなり margin ≈ -0.3 水準まで悪化した (ddq 違反 0.308, ee_vel 違反 0.042). max_iter を絞る場合は収束不足に注意が必要 → ISSUES 参照
- 生成軌道の動画 (`results/excitation_playback.mp4`) を都度更新した
