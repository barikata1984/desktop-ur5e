# A/B procedure: condition number vs Ds-optimality

同一制約・同一 seed で条件数目的と D-opt (Ds-optimality) 目的を 1 回ずつ実行し、
両者の返却軌道を比較する手順。実行は本 change の範囲外（設定と手順のみ用意）。

## 設定ファイル

| ファイル | objective |
| --- | --- |
| `configs/ab_condition_number.yaml` | `condition_number` |
| `configs/ab_d_optimal.yaml` | `d_optimal` |

2 ファイルは `optimizer.objective` の 1 行を除いて完全に一致する
（`diff configs/ab_condition_number.yaml configs/ab_d_optimal.yaml` が 1 行だけ差分を出す）。
既定 YAML `configs/identification_default.yaml` は変更していないので、
`--config` を渡さない実行の挙動は従来どおりである。

条件は 2026-07-31 の最終正式実行に揃えた: nh=5、base frequency 0.1Hz、10s、100Hz、seed 42、
1 restart、50 iteration、SLSQP、subsample 5、Fourier bounds 無効、関節速度上限 3.1416rad/s、
関節加速度上限 6.283rad/s²、EE 並進速度上限 0.5m/s、payload workspace
lower=`[-0.35, 0.35, 0.30]`m / upper=`[0.35, 1.05, 1.30]`m
（`payload_half_extent_delta: 0.05`、`payload_center_y_offset: -0.05` から生成される）、
FT オフセット推定あり、FT300-S ノイズ標準偏差 `[0.005, 0.005, 0.003, 0.1, 0.1, 0.1]`。

## feasible start / best-feasible incumbent の扱い

既定値は `configs/identification_default.yaml` と `OptimizerConfig` のどちらも
`use_feasible_start: false`、`use_best_feasible_incumbent: false` である。
A/B の両設定ではこれを **true** にした。根拠は次の 2 点。

- feasible start を切ると初期点は Monte-Carlo の乱択のままで、不可行な初期点から
  始まった run は working-set の受理判定が last-feasible を持たないため、
  可行点に到達しないまま終わりうる。返却点の可行性が目的の違いではなく
  初期点の当たり外れで決まってしまい、A/B が成立しない。
- best-feasible incumbent を切ると、保存される点は「目的値が最良の点」であって
  「可行な点のうち目的値が最良の点」ではない。D-opt は制約の縁で情報量を稼ぐ方向へ
  動くため、可行性を無視した返却点が出やすい。厳密に可行な返却点を保証するには
  incumbent が必要である。

2026-07-31 の最終正式実行も両方 true（`use_feasible_start=True`,
`use_best_feasible_incumbent=True`, `feasible_start_margin=0.02`）だったので、
この選択は再現条件とも一致する。

## 実行コマンド

```bash
pixi run python scripts/optimize_trajectory.py --config configs/ab_condition_number.yaml --no-wandb
pixi run python scripts/optimize_trajectory.py --config configs/ab_d_optimal.yaml --no-wandb
```

`--output` / `--trajectory-output` は指定しない。指定すると timestamped run dir が作られず、
iteration JSONL が残らない（既知の未修正項目）。

## 比較項目

両 run の `result.json` から次を並べる。E/A/D 指標は目的の種別によらず同一定義で
記録されるので、そのまま比較できる。

| 項目 | 取得元 |
| --- | --- |
| 目的値 | `objective_value`（条件数側は条件数、D-opt 側は `-logdet(I_s)`） |
| 条件数 | `condition_number`（両 run で列正規化ありの同一定義） |
| E/A/D 指標 | `information_metrics.lambda_min` / `.trace_inverse` / `.logdet` |
| 最大関節速度の対上限比 | `trajectory_stats.dq_max` / 3.1416 |
| 最大関節加速度の対上限比 | `trajectory_stats.ddq_max` / 6.283 |
| 各制約余裕 | `constraint_margins`（joint_position, joint_velocity, joint_acceleration, payload_workspace, collision, ee_velocity） |
| 可行性 | `feasible` |
| 実行時間・評価回数 | `wall_time`, `n_evaluations` |

D-opt が「安全制約下で情報量を最大化し、関節制約を使い切る振幅へ誘導する」という
意図どおりに働いたかは、対上限比が条件数目的より大きく、かつ `feasible` が true で
制約余裕がすべて非負であること、で判定する。

## 結果の置き場所

各 run は `results/excitation/<timestamp>/`（`result.json`, `trajectory.json`,
`iter_logs_restart0.jsonl`）に出力され、`results/excitation/latest` は最後に走った run を
指す。A/B では 2 つの timestamp を記録し、議事録から参照する。

保存済み軌道と同じ条件で E/A/D 指標を並べ直す場合は次を使う（A/B の 2 run も
同じ 10s / 100Hz グリッド上で再評価される）。

```bash
pixi run python scripts/evaluate_saved_trajectories.py \
  --roots results/excitation --output results/excitation/information_metrics.json
```
