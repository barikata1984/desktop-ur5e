## ADDED Requirements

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
