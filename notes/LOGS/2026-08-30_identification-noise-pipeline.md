# 2026-08-30 identification noise pipeline

## Topic
MuJoCo 記録時刻の同期と慣性同定ノイズ経路の修正、および実機整合検証範囲の整理

## Summary
PD 再生の `mj_step` 後に `mj_forward` を追加し、記録する状態とセンサ値の 2 ms ずれを解消した。
wrench の軸順を空間力順へ統一し、6 軸軌道の 14 自由度展開後にノイズを加えるよう修正した。
OLS の目的変数をモデルから再生成せず、再生時に記録した wrench へ接続した。
移植した `empirical` profile は既存の要約統計を生成するモデルであり、実機ログとの整合検証は未完了と判断した。

## History
最初に、実機ログと仕様に基づく慣性同定データ収集方針を記した資料と現行実装を比較した。
資料のディレクトリ構成を現行リポジトリが再現していることは前提にしなかった。
比較対象は、記録時刻、回帰へ渡す観測値、ノイズ過程、および実機ログの保管状況とした。

MuJoCo 再生では、記録した `qpos` と `qvel` が積分後の状態である一方、`qacc` と `sensordata` が積分前の forward 計算を保持する可能性が問題になった。
原因候補は次の三つだった。

- 回帰式またはセンサ座標変換の不整合
- ペイロード姿勢の更新漏れ
- `mj_step` 前後の値を混在させた 1 物理ステップの時刻ずれ

同一時刻の状態を与えた回帰は機械精度で一致したため、回帰式と姿勢変換は原因から外れた。
PD 再生の最終 `mj_step` 後に `mj_forward` を実行すると、OLS 残差は `2.108e-3` から `2.541e-15` へ低下した。
この追加は物理軌道の `q` と `dq` を変えなかった。
以上から記録時刻の同期を採用し、commit `92fca62` に分離した。

次に、現行ノイズ設定が OLS へ到達するかを追跡した。
三つの独立した不整合が見つかった。

- FT300-S の標準偏差ベクトルを force-first と説明しながら、値は torque-first で保持していた
- 6 軸軌道を 14 自由度へ展開した後も、6 要素の関節ノイズを加えて形状エラーを起こしていた
- `DataBuffer.build_regressor_data()` が記録 wrench を捨て、モデルパラメータから正解 wrench を再生成していた

これらの不整合により、従来の `--noise-std 0.1` は形状エラーで停止した。
形状エラーを単独で直しても、wrench ノイズは OLS の目的変数へ入らない構造だった。
そこで wrench 順を `[Tx, Ty, Tz, Fx, Fy, Fz]` に統一した。
関節ノイズは自由度展開後の配列へ加えるよう変更した。
OLS は各 `SensorSample` に記録された wrench を使うよう変更した。

実機由来設定については、現行リポジトリ内の 4 記録 1,766 点と隣接リポジトリの 1 記録 459 点を確認した。
過去の記録には 71 run を解析した記述があるが、その保存先は現ワークスペースに存在しなかった。
隣接リポジトリには、良好な FT300-S ログ 18 断片を 60 Hz 換算した 563 点から得た標準偏差、同時刻相関、lag-1 自己相関、および量子化幅が残っていた。
この既存値を使い、関節位置の白色ガウスノイズから 34 ms 因果差分速度と一次フィルタ加速度を生成する処理と、6 次元対角 VAR(1) wrench 過程を移植した。

実装が設定値を再現することは、生成系列の標準偏差、同時刻相関、lag-1 自己相関、および量子化で確認した。
同定経路の接続は、clean 条件の OLS 残差 `2.81e-13` と `empirical` 条件の残差 `7.06` の差で確認した。
`empirical` 条件では質量誤差が `0.0219%` だった一方、慣性誤差は `71.8%` だった。
この一回の乱数系列は配線確認には使えるが、推定性能の評価には使えない。

議論の結果、今回のテストは既存 profile の実装整合だけを確認していると整理した。
生の `recording.npz` から統計量を再推定していない。
別ログを使った検証も、多数 seed での推定誤差分布との比較も行っていない。
したがって `empirical` profile の移植を実機整合検証とは扱わず、生ログ再校正と確率的な検証を次作業へ回すことにした。

## Decisions
- PD 再生では最終 `mj_step` 後に `mj_forward` を実行し、記録時刻の `q`、`dq`、`ddq`、`sensordata` を同期する / 却下: 2 ms ずれを許容 — ユーザー確認済み
- 同定パッケージの wrench 順を `[Tx, Ty, Tz, Fx, Fy, Fz]` に統一し、OLS の目的変数に記録 wrench を使う — エージェント判断
- 既存 `empirical` profile の移植を実機整合検証とは扱わない — エージェント判断
- 生の recording からの再校正と hold-out、多数 seed 検証は次作業へ回す — ユーザー確認済み

## Changes
- commit `92fca62` (`fix(identification): synchronize recording timestamps`) — PD 再生の記録時刻同期と回帰テスト
- `src/ur5e_sim/identification/noise.py` — 実機ログ由来の要約統計を使う関節観測過程と 6 次元 VAR(1) wrench 過程を追加
- `src/ur5e_sim/identification/execution.py`、`data_buffer.py` — 軸別ノイズ、6→14 自由度展開、記録 wrench の OLS 接続を修正
- `src/ur5e_sim/identification/objective.py`、`optimizer.py` — wrench 軸順と FT300-S 重みを空間力順へ統一
- `scripts/run_identification.py`、`optimize_trajectory.py`、`evaluate_saved_trajectories.py`、`configs/*.yaml`、`README.md` — 設定、CLI、表示、および利用手順を更新
- `openspec/changes/align-d-opt-objective/` — ノイズ軸順とトルク軸の重み付け要件を修正
- `tests/identification/test_identification_execution.py`、`test_identification_noise.py`、`test_identification_objective.py` — ノイズ統計、自由度展開、記録 wrench、行重みの回帰テストを追加・更新
- `notes/TODO.md`、`ISSUES.md`、`DECISIONS.md` — 実機整合検証の未完了状態と決定を同期

## Open Items
- 生の `recording.npz` からノイズ統計を再推定し、別ログと多数 seed の生成系列を比較する。
- 未追跡 WIP の `tests/identification/test_mpc_costs.py` は `MPCConfig.cost` 未実装のため 2 件失敗したままであり、今回の変更には含めない。
