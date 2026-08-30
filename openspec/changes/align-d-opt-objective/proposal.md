# align-d-opt-objective

## Why

励起軌道最適化の現行目的（列正規化した回帰行列の条件数）はスケールにほぼ不変で、関節速度・加速度上限の 22% 程度の小振幅解でも最良値に達する。2026-07-28 議事録の情報量評価では、振幅の大きい軌道は最弱方向の情報量 `lambda_min(I)` が 2 桁大きく、振幅そのものが情報量を支配することが確認された。既存の `d_optimal_objective` は素の `-log det(W^T W)` であり、FT300-S 軸別ノイズ重みと FT オフセット周辺化を含まない上、`column_scale` を適用すると振幅情報が消えるため、D-opt の意図（安全制約下で情報量を最大化し、関節制約を使い切る振幅へ誘導する）と不整合である。なお logdet の argmax はパラメータスケールに不変なので、7-31 評価で使った単位スケール正規化は目的関数には不要である（指標の報告時のみ意味を持つ）。

## What Changes

- D-opt 目的を **Ds-optimality**（nuisance 周辺化付き D-optimality）として定式化する: 軸別ノイズ標準偏差 `[0.005, 0.005, 0.003, 0.1, 0.1, 0.1]`（`[tx, ty, tz, fx, fy, fz]`、torque Nm / force N）による重み付け `W̃ = Σ^(-1/2) W` から `I = W̃ᵀW̃` を作り、FT オフセット 6 変数を nuisance として恒等式 `logdet(I_s) = logdet(I) − logdet(I_nn)` で周辺化する（Schur 補元は陽に形成しない）。目的は `-logdet(I_s)` の最小化
- 評価は SVD ではなく Cholesky 分解ベースで行い、ほぼ特異な `I` に対する発散対策（正則化または inf 返却の規約）を含める
- D-opt 目的では `column_scale` による列正規化を適用しない。logdet の argmax はパラメータのスケール・再パラメータ化に不変なので正規化は不要であり、適用すると振幅情報が消えて基準の意図に反する
- restart・incumbent の候補選定と結果 serialization を、設定された目的値（D-opt なら `-logdet(I_s)`）で一貫させる
- 条件数目的と同一制約・同一 seed で A/B 比較できるよう、結果に E/A/D 指標（`lambda_min(I_s)`、`trace(I_s^-1)`、`logdet(I_s)`）を併記する
- 既定値は現行実験を変えない（`configs/identification_default.yaml` は `condition_number` のまま）

設計根拠の調査記録: `notes/SURVEY_excitation_optimality_criteria.md`

### Non-goals

- λ_min 下限制約や条件数罰則との**ハイブリッド目的は本 change のスコープ外**。D-opt は最悪方向の劣化を許すため検討余地はあるが、A/B 比較の結果を見てから別 change として判断する
- 座標・フレーム不変な励起基準（Lee 2021 系）への対応

## Capabilities

### New Capabilities

- `excitation-objective`: 励起軌道最適化の目的関数の要件。条件数目的と Ds-optimality 目的（ノイズ重み付き情報行列、FT オフセット周辺化、Cholesky ベース評価）の定義、列正規化の適用条件、restart/incumbent 選定と結果出力の一貫性、A/B 比較可能性を規定する

### Modified Capabilities

（なし。openspec/specs は空であり、既存 capability はない）

## Impact

- `src/ur5e_sim/identification/objective.py`: D-opt 目的の情報行列化（ノイズ重み、Schur 周辺化、スケール正規化）
- `src/ur5e_sim/identification/optimizer.py`: 目的値の受け渡し、restart/incumbent 選定の一貫化
- `src/ur5e_sim/identification/io.py`, `scripts/optimize_trajectory.py`, `configs/identification_default.yaml`: 設定・CLI・serialization への E/A/D 指標と重み設定の追加
- `tests/identification/`: 目的関数の単体テスト（重み・周辺化・スケールの効果、振幅への単調性）と回帰テスト
- 依存追加なし（NumPy の SVD/solve で完結）
