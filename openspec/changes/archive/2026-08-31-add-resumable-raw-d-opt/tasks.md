## 1. raw D-opt objective

- [x] 1.1 `-logdet(F^T F)` と raw `cond(F)` を同じ clean regressor から計算する `raw_d_optimal` 評価器を追加し、直接計算・縮退行列の単体テストを追加する
- [x] 1.2 optimizer/CLI/serialization に `raw_d_optimal` を接続し、FT オフセット・ノイズ重み・subsample・列正規化の非互換設定を実行前に拒否する
- [x] 1.3 restart/incumbent が raw D-opt 目的値で選択され、raw 条件数を独立して報告するテストと既存目的の回帰テストを追加する

## 2. 無次元 solver 座標と campaign 制約

- [x] 2.1 物理係数 `x` と無次元 solver 係数 `z` を相互変換し、Bounds・LinearConstraint・非線形制約を変換する DecisionTransform を実装する
- [x] 2.2 DecisionTransform を restart 実行、callback、incumbent、結果保存へ接続し、保存結果が物理係数を維持する同値性テストを追加する
- [x] 2.3 CLI/YAML に絶対関節位置上限と `joint_limit_scale` を追加し、`pi/2pi/4pi` の 0.99 倍が solver 制約へ入るテストを追加する
- [x] 2.4 解決済み q0 を設定・結果へ固定し、windowed Fourier の始終端 q0 と端点 dq/ddq ゼロを検証する

## 3. 反復 journal と checkpoint

- [x] 3.1 run/restart manifest、iteration record、checkpoint、segment、restart result の versioned schema と JSON serialization を追加する
- [x] 3.2 append＋fsync の反復 journal、atomic checkpoint、末尾破損行を無視する loader を実装し、障害注入テストを追加する
- [x] 3.3 solver candidate、受理済み可行点、incumbent、制約余裕、raw 指標、物理/無次元係数を各反復で一貫して保存する
- [x] 3.4 ActiveWorkingSet の key 集合を export/restore し、resume 後に保存済み制約集合を再構築するテストを追加する

## 4. warm restart

- [x] 4.1 `_execute_restart` に累積反復数、保存済み受理点・incumbent・working set、残り反復予算を渡し、新しい segment として再開できるようにする
- [x] 4.2 sequential multi-start で完了 restart を読み戻し、中断 restart を再開し、未開始 restart を保存済み初期点から開始する
- [x] 4.3 parallel multi-start で restart ごとの永続領域を分離し、再開時の skip/resume/start を競合なく実行する
- [x] 4.4 manifest fingerprint と互換性検査を実装し、総反復上限の増加・worker 数以外の変更を拒否する
- [x] 4.5 `scripts/resume_trajectory_optimization.py` を追加し、累積予算、segment、完了数を表示して再開する

## 5. raw D-opt campaign

- [x] 5.1 共通条件と EE 0.25 m/s／無効の差分だけを持つ campaign 設定を追加し、q0、修正版 collision 5 mm、payload workspaceを固定する
- [x] 5.2 seed 42–45 × 6 restart × 2 EE 条件の manifest と48初期点を決定論的に生成する campaign runner を追加する
- [x] 5.3 `--max-iterations` 必須化、`--dry-run`、clean Git/fingerprint gate、campaign 中の `latest` 非更新を実装してテストする

## 6. 候補選定と MuJoCo replay

- [x] 6.1 100 Hz raw `cond(F)<10` と500 Hz公称関節・workspace・collision・EE速度を再評価する候補 gate を追加する
- [x] 6.2 gate 通過候補を raw D-opt 値で順位付けし、候補なしを自動緩和せず報告する集約処理を追加する
- [x] 6.3 500 Hz状態指定 replay とservo追従 replayを実行し、有限性、制約余裕、EE速度、追従誤差、MuJoCo警告を保存する validation script を追加する
- [x] 6.4 各 EE 条件の選定候補と validation 結果を campaign summary にまとめ、明示操作でのみ `latest` へpublishする

## 7. 実行前検証

- [x] 7.1 関連 unit/integration test、Ruff、OpenSpec strict validationを実行し、既存 objective・optimizer・serialization の後方互換を確認する
- [x] 7.2 1～2反復・2 restart の interruption/resume smoke campaign を実行し、ログ追記、完了skip、可行点復元、segment記録を確認する
- [x] 7.3 反復ログ永続化を含む1反復あたりの時間を計測し、本 campaign の反復数・worker数・所要時間見積もりを提示する。本 campaign はユーザー決定まで起動しない

## 8. campaign 全体並列化

- [x] 8.1 全 run manifest を solver 起動前に保存し、48 restart を run 境界を越えた単一 worker pool へ平坦化する
- [x] 8.2 完了 restart の親プロセス読み戻し、中断・未開始 restart のみの投入、run別・restart順の決定論的集約を実装する
- [x] 8.3 16 worker が campaign 全体の上限になり入れ子 pool を作らないテストと、resumeを含む短い並列 smoke testを追加する
