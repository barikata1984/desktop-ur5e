## Context

現行 optimizer は物理単位の Fourier 係数を直接 SLSQP へ渡し、各 restart の callback `x` を JSONL に追記する。JSONL は restart 開始時に切り詰められ、最終 `result.json` は全 restart 完了後にだけ保存される。active working-set は infeasible proposal を最後の可行点との線分へ射影し、best-feasible incumbent を別に保持する。SciPy SLSQP は内部の準 Newton 状態や乗数を外部へ公開しない。

既存 `d_optimal` はサンプル数正規化と軸別ノイズ白色化を行い、任意で FT オフセットを周辺化する Ds-opt である。今回の raw D-opt は意味が異なるため、同じ設定名を再利用できない。

## Goals / Non-Goals

**Goals:**

- 既存 objective と保存形式の後方互換を維持しながら raw D-opt を追加する。
- solver 座標だけを無次元化し、軌道生成・制約・保存成果物は物理単位のまま保つ。
- 各 restart を独立して crash-safe に永続化し、完了済み restart を再計算せず復旧する。
- campaign の全 solve に同じ q0、モデル、制約、反復予算を固定する。

**Non-Goals:**

- SciPy SLSQP の内部状態を復元する exact/hot restart。
- raw D-opt と既存 Ds-opt の優劣判定。
- OLS、TLS、ノイズ注入同定の campaign 内実行。
- 実機 UR5e への軌道送信。
- 追従誤差に根拠のない固定合否閾値を導入すること。

## Decisions

### 1. raw D-opt は独立した objective type とする

`raw_d_optimal` は、FT オフセットなしの stacked body regressor `F` を一度構築し、Cholesky で `-logdet(F^T F)` と raw `cond(F)` を同時に評価する。サンプル数正規化、ノイズ行重み、列正規化は行わない。既存 `d_optimal` へフラグを追加して多義化する案は、保存済み設定から目的の意味を判定しにくくなるため採用しない。

campaign は `subsample_factor=1` とする。raw D-opt で `with_ft_offset=true` または noise weighting を要求する設定は、暗黙に無視せず validation error とする。

### 2. solver 境界に対角 DecisionTransform を置く

外部・保存上の係数を `x`、SLSQP が扱う無次元係数を `z` とし、`x = S z` とする。campaign の `S` は全 Fourier sine/cosine 係数について関節ごとに `pi` を反復した対角行列である。

- objective と非線形制約は `z` を `x` へ戻して既存評価器へ渡す。
- `LinearConstraint(A, lb, ub)` は `A S` へ変換する。
- 物理 `Bounds` は `S` で除して solver bounds にする。
- callback、incumbent、制約余裕の評価は物理 `x` で行う。
- `OptimizationResult.x_opt` と trajectory JSON は物理 `x` を保持する。

optimizer 全体を無次元単位へ変更する案は、既存 objective、cache、serialization への影響が大きいため採用しない。

### 3. q0 と安全係数は resolved config に固定する

campaign 作成時にモデル home keyframe から q0 を一度解決し、6 要素の数値として各 run manifest にコピーする。windowed Fourier の既存 window により `q(0)=q(T)=q0` と端点 `dq=ddq=0` を維持する。

公称 `q/dq/ddq = pi/2pi/4pi` と `joint_limit_scale=0.99` を別に保存する。solver 用 `JointLimits` にだけ scale を掛け、最終 validation は公称値で行う。workspace、collision、EE 速度には 0.99 を掛けない。

collision は現行修正版の `safety_margin_m=0.005` と構造的固定ペアの除外を用い、retired `safety_margin` は使わない。EE 速度は `EE_SITE` で評価する。

### 4. append-only journal と atomic snapshot を併用する

各 restart は独立ディレクトリを持ち、次を保存する。

- `iterations.jsonl`: 監査・進捗解析用の append-only journal
- `checkpoint.json`: 最新復旧点の atomic snapshot
- `restart_result.json`: 完了 restart を aggregator へ戻す自己完結した結果

checkpoint は同一ディレクトリの一時ファイルへ書き、flush/fsync 後に `os.replace` する。directory fsync も行う。JSONL は各行 flush/fsync し、loader は末尾の不完全な 1 行だけを無視する。

callback の solver candidate は infeasible の可能性があるため、checkpoint は `solver_candidate_x`、`accepted_x`、`incumbent_x` を区別する。再開点は `accepted_x`、候補選定の下限は保存済み incumbent とする。active working-set の key 集合は復元し、安全 streak はゼロから再構築する。

### 5. 再開は segment として記録する

一つの restart は 1 個以上の solver segment から構成する。再開時は累積 callback 数を総反復予算から引き、残りだけを新しい SLSQP `maxiter` とする。segment ごとに開始理由、開始点、開始・終了反復、solver status を記録する。

完了済み `restart_result.json` は再実行せず aggregator に読み戻す。中断 restart は checkpoint から、未開始 restart は manifest に保存済みの初期点から開始する。総反復上限を減らす再開は拒否する。

### 6. manifest fingerprint は意味的設定を検証する

manifest には schema version、完全に解決した optimizer 設定、物理 q0、全 restart 初期点、seed、payload XML hash、MuJoCo model fingerprint、Git commit と dirty 状態を保存する。再開時は JSON の canonical hash を比較する。

許容する差分は `max_total_iterations` の増加と `n_workers` の変更だけとする。Git dirty 状態での本 campaign は既定で拒否し、smoke test だけ明示 opt-in を許す。

### 7. campaign と単一 run の責務を分け、restart を全体スケジュールする

campaign runner は EE 条件 × seed の 8 run manifest を先に生成し、各 run は 6 restart を管理する。`--max-iterations` は必須とし、`--dry-run` は 48 初期点、出力先、fingerprint を生成・表示するが optimizer を起動しない。

本実行では 8 個の `ExcitationOptimizer.optimize()` を直列に呼ばない。48 restart を `(run index, restart index, config, x0)` の job に平坦化し、campaign の `n_workers` を上限とする単一 `ProcessPoolExecutor` へ投入する。worker は既存 `_run_single_restart` を呼び、restart 固有ディレクトリだけを更新する。親プロセスは完了済み `restart_result.json` を pool へ投入せず読み戻し、返却結果を run ごと・restart index 順に aggregator へ渡して `result.json` を構築する。

campaign manifest は invocation ごとの wall time と worker 上限を `execution_history` に追記し、再開時にも過去の実行履歴を保持する。

各 run の optimizer が内部 ProcessPool を作る入れ子並列は、16 worker 指定が最大96 processへ膨張し得るため採用しない。run manifest と campaign manifest は最初の worker を起動する前に全件保存する。

並列 run が共通 `results/excitation/latest` を競合更新しないよう、campaign 中は symlink を更新しない。最終候補の選定後にだけ明示的に publish する。

### 8. 最終 validation は最適化評価から独立させる

各候補を同じ 100 Hz clean regressor で再評価して raw `cond(F)<10` を gate とし、500 Hz の解析サンプルで公称関節制約・workspace・collision・EE 速度を確認する。通過候補を raw D-opt 値で順位付けする。

選定候補は、状態を直接設定する replay と MuJoCo servo を使う動的 replay の両方へ通す。状態指定 replay は軌道・幾何・サンプリングを、servo replay は追従安定性を検証する。追従誤差は報告のみとし、有限性と明示制約の違反を hard failure とする。

## Risks / Trade-offs

- [warm restart で探索経路が変わる] → segment 境界を成果物へ残し、無中断と同一とは記述しない。
- [反復ごとの fsync で遅くなる] → 1 反復が重い現 optimizer では相対負荷は小さいが、smoke benchmark で計測する。
- [callback 時点の候補と working-set 受理点が異なる] → 両方を別フィールドで保存し、再開は受理点だけを使う。
- [raw 条件数は単位依存] → 固定した 10 列 regressor 内の campaign gate に限定し、外部実験との絶対比較に使わない。
- [48 solve が長時間化する] → 総反復数を必須にし、dry run と短い interruption smoke test の後に本番値を決める。
- [global pool の完了順が非決定的] → restart result を index で並べ直してから run ごとに集約し、選定と保存順を決定論的にする。
- [ログに dirty code を再現できない] → 本 campaign は clean commit を要求し、manifest に commit と fingerprint を保存する。

## Migration Plan

1. 既存 objective、optimizer、serialization の回帰テストを固定する。
2. `raw_d_optimal` と DecisionTransform を opt-in で追加する。
3. checkpoint schema と単一 restart の resume を追加する。
4. sequential/parallel multi-start の復旧を追加する。
5. campaign/validation/replay を追加し、短い smoke campaign で全経路を確認する。
6. 本番反復数と並列度を決めた後、clean commit から campaign を開始する。

ロールバックは新しい objective type と新規スクリプトを使わず、既存設定をそのまま実行することで行う。既存 result JSON の読み込み形式は変更しない。

## Open Questions

- 本 campaign の総反復上限と同時 worker 数は、実装後の 1～2 反復 smoke benchmark を見て実行直前に決める。
- サーボ追従誤差の数値閾値は、今回の replay 結果と実機追従記録を比較するまで設定しない。
