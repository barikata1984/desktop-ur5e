## Why

UR5e の慣性同定用励起軌道について、外部文書で採用された clean regressor の raw D-optimality を、現在の windowed Fourier 軌道・安全制約上で公平に検証できていない。長時間の multi-start 最適化を中断から復旧できる記録もなく、反復予算を安全に増やしながら実験することができない。

## What Changes

- 既存のノイズ重み付き Ds-opt を保ったまま、10 列の clean regressor に対する厳密な `-logdet(F^T F)` を独立した `raw_d_optimal` 目的として追加する。
- raw D-opt の結果に、同じ clean regressor の列非正規化条件数を記録する。
- solver 変数を関節ごとの公称位置範囲で無次元化し、保存成果物は従来どおり物理単位の Fourier 係数とする。
- windowed Fourier 軌道の始端・終端を、実行時に解決して固定した `q0` とする。
- 各 SLSQP 反復の候補、可行点、incumbent、制約余裕、working set を永続化し、中断した restart を最後の受理済み可行点から warm restart できるようにする。
- EE 速度 0.25 m/s と EE 速度制約なしの 2 条件、seed 42–45、各 6 restart を一つの campaign として管理する。総反復数は起動時の必須引数とする。
- 8 run を直列実行せず、48 restart を campaign 全体の単一 worker 上限で横断スケジュールし、16 worker を全 run で利用可能にする。
- raw 条件数 10 未満、密な制約再評価、MuJoCo の状態指定・サーボ追従 replay による候補検証を追加する。

## Capabilities

### New Capabilities

- `resumable-excitation-optimization`: 反復単位の永続ログ、atomic checkpoint、中断 restart の warm restart、設定整合性検査を規定する。
- `raw-d-opt-campaign`: q0 を端点とする UR5e 軌道条件、2 種類の EE 速度条件、seed/restart 行列、候補選定と MuJoCo replay 検証を規定する。

### Modified Capabilities

- `excitation-objective`: 既存の条件数目的・Ds-opt 目的に影響させず、clean regressor の raw D-opt 目的と raw 条件数報告を追加する。

## Impact

- `src/ur5e_sim/identification/objective.py`、`optimizer.py`、`io.py`、`working_set.py`
- `scripts/optimize_trajectory.py`、新規 campaign・resume・validation スクリプト
- raw D-opt campaign 用 YAML 設定と OpenSpec 手順
- objective、無次元化、checkpoint/resume、campaign 選定、MuJoCo replay のテスト
- SciPy SLSQP の内部状態は永続化できないため、再開は保存した物理点からの warm restart となり、無中断実行との探索経路一致は保証しない
