# excitation-objective Specification

## Purpose

励起軌道最適化の目的関数の挙動を規定する。条件数目的と Ds-optimality 目的の定義、ノイズ重み・FT オフセット周辺化・列正規化の適用条件、restart/incumbent 選定と結果出力の一貫性、および両目的の A/B 比較可能性を対象とする。

## Requirements

### Requirement: Ds-optimality 目的の定義
D-opt 目的が選択されたとき、システムは軌道パラメータに対し、軸別ノイズ標準偏差で重み付けした回帰行列から情報行列 I を構成し、FT オフセット 6 変数を nuisance として周辺化した部分情報行列 I_s の `-logdet(I_s)` を目的値として返さなければならない (SHALL)。周辺化は恒等式 `logdet(I_s) = logdet(I) − logdet(I_nn)` に基づいて評価されなければならない (SHALL)。軸別ノイズ標準偏差は設定可能とし、既定値は FT300-S の `[0.005, 0.005, 0.003, 0.1, 0.1, 0.1]`（`[tx, ty, tz, fx, fy, fz]`、torque Nm, force N）とする。

#### Scenario: 重み付きと重みなしの区別
- **WHEN** 同一軌道に対し、軸別ノイズ標準偏差が一様な場合と FT300-S 既定値の場合で目的値を評価する
- **THEN** 2 つの目的値は異なり、既定値の場合はノイズの小さいトルク軸の寄与が一様ノイズ時より増加している

#### Scenario: オフセット周辺化の効果
- **WHEN** FT オフセットと重力項の分離に必要な姿勢変化が乏しい軌道と、姿勢変化が大きい軌道を評価する
- **THEN** 周辺化後の目的値は姿勢変化が大きい軌道を優位に評価する

### Requirement: D-opt 目的での振幅情報の保持
D-opt 目的の評価では列正規化を適用してはならない (SHALL NOT)。条件数目的の列正規化の挙動は変更してはならない (SHALL NOT)。

#### Scenario: 振幅への単調性
- **WHEN** 同一形状で振幅のみ拡大した軌道系列を D-opt 目的で評価する
- **THEN** 目的値 `-logdet(I_s)` は振幅拡大とともに単調に減少（情報量が単調に増加）する

#### Scenario: 条件数目的の後方互換
- **WHEN** 条件数目的で既存の設定のまま最適化を実行する
- **THEN** 目的値は変更前実装と一致する

### Requirement: ほぼ特異な情報行列の扱い
情報行列がほぼ特異または分解不能な場合、目的評価は例外で停止せず、有限でない値（inf）または正則化された有限値を返し、最適化を退行方向へ誘導しなければならない (SHALL)。

#### Scenario: 縮退軌道の評価
- **WHEN** ほぼ静止した縮退軌道を D-opt 目的で評価する
- **THEN** 評価は例外を送出せず、その軌道が最良と判定されない値を返す

### Requirement: 目的値の一貫性
restart 間の候補選定、best-feasible incumbent の更新判定、および結果 serialization に記録される目的値は、設定された目的（条件数または Ds-opt）と同一の定義でなければならない (SHALL)。

#### Scenario: D-opt での incumbent 更新
- **WHEN** D-opt 目的で可行な候補点が incumbent より小さい `-logdet(I_s)` を持つ
- **THEN** incumbent はその候補で更新され、保存結果の目的値も同じ定義の値である

### Requirement: 条件数目的との A/B 比較可能性
最適化結果には、目的の種別によらず周辺化後情報行列の E/A/D 指標（`lambda_min(I_s)`、`trace(I_s^-1)`、`logdet(I_s)`）と、評価に用いたノイズ標準偏差・周辺化設定が記録されなければならない (SHALL)。既定の目的は条件数のままとし、既存設定の実行結果を変えてはならない (SHALL NOT)。

#### Scenario: 同一条件での比較
- **WHEN** 同一制約・同一 seed で条件数目的と D-opt 目的をそれぞれ実行する
- **THEN** 両結果に同一定義の E/A/D 指標が記録され、直接比較できる

#### Scenario: 既定設定の不変
- **WHEN** 既定設定ファイルのまま最適化を実行する
- **THEN** 目的は条件数であり、挙動は本変更の導入前と同一である

### Requirement: raw D-optimality 目的の定義
`raw_d_optimal` 目的が選択されたとき、システムは FT オフセット列を含まない 10 列の clean regressor `F` に対する `-logdet(F^T F)` を目的値として返さなければならない (SHALL)。この目的には測定ノイズ重み、サンプル数正規化、列正規化を適用してはならない (SHALL NOT)。

#### Scenario: 直接計算との一致
- **WHEN** 正則な固定 regressor を `raw_d_optimal` で評価する
- **THEN** 目的値は同じ regressor の `-logdet(F^T F)` の直接計算と数値許容誤差内で一致する

#### Scenario: 縮退 regressor
- **WHEN** `F^T F` が正定値でない regressor を評価する
- **THEN** 目的値は例外で停止せず `inf` となる

#### Scenario: 非互換設定の拒否
- **WHEN** `raw_d_optimal` と FT オフセット列または測定ノイズ重みを同時に有効化する
- **THEN** システムは目的の意味が変わる設定として実行前に拒否する

### Requirement: raw 条件数の一貫した報告
`raw_d_optimal` の最適化結果と反復ログには、目的値と同じ clean regressor `F` の列非正規化条件数 `cond(F)` が記録されなければならない (SHALL)。restart と incumbent の選定は条件数ではなく `raw_d_optimal` の目的値で行わなければならない (SHALL)。

#### Scenario: 条件数と目的値の役割分離
- **WHEN** raw 条件数が大きいが `-logdet(F^T F)` の小さい可行候補と、その逆の可行候補を比較する
- **THEN** optimizer は前者を目的値で選択し、raw 条件数は独立した評価値として保存する

#### Scenario: 既存目的の後方互換
- **WHEN** `condition_number` または既存の `d_optimal` を選択する
- **THEN** 目的値、ノイズ重み、FT オフセット周辺化、列正規化の既存挙動は変更されない
