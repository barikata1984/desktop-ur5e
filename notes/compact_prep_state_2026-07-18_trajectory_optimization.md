# Compact Prep State

## Active Plan

- アクティブな計画ファイル: 未確認。
- 計画名: 動力学的制約を厳密に満たす励起軌道最適化。
- 現在の作業: 実行可能な continuation 軌道と、その再生動画の保存・確認。
- フェーズ状況: 採用軌道と動画の生成は完了。動的励起をさらに高める段階的な最適化実験は未完了。

## Current Phase

- Fourier 係数境界を用いた保守的な最適化結果を `results/excitation/20260717_175322/result.json` から読み込んだ。
- Fourier 係数境界を `1.5` 倍まで緩和し、COBYLA の関数評価回数を `300` とした決定論的な continuation を1段実行した。
- 採用された continuation 結果を `results/excitation/20260717_continuation_10p33/` に保存した。
- 保存結果は実行可能で、条件数は `10.330826615421396`、最大関節速度は `0.6988448048241687 rad/s`、最大関節加速度は `2.7611328109061026 rad/s^2`。
- 4視点の再生動画を生成し、動画仕様を検証した。
- 残作業は、厳密な制約充足と許容可能な条件数を維持しながら、より強い動的励起を得るための仮説駆動型・段階的探索。

## TaskList Summary

- リポジトリ内のタスク ID は確認できなかった。
- 完了: 以前に得られた良好な候補を再現できる continuation 設定の特定。
- 完了: continuation 最適化の再実行と `result.json`、`trajectory.json` の保存。
- 完了: `playback.mp4` の生成と検証。
- 未完了: 実験条件と採用基準を定義し、動的励起に関する複数設定を continuation 軌道と比較する。

## Session Decisions

- Monte Carlo のリスタート数や start ごとの iteration 数を増やすことだけを、実行可能性と励起向上の唯一の手段とはしなかった。
- 最初に保守的な Fourier 係数境界で実行可能解を作り、その後 continuation で境界を緩和しながら、サンプル点上の厳密な制約を有効に保つ方針を採用した。
- 再現設定は `continuation_stages=1`、`continuation_max_bound_scale=1.5`、`continuation_max_iter=300`、`n_workers=1` とした。
- continuation の目的関数は、厳密な物理制約と条件数上限の下で、正規化加速度 RMS を増加させるものとした。
- 採用結果では、ベース解の条件数 `11.066349254082974` が `10.330826615421396` に改善し、正規化加速度 RMS は `0.12204915581199359` から `0.14975314625387548` に増加した。
- ユーザー指定に従い既存の notes の書式は使用せず、`u-ichi/compact-plus` の固定10見出しによる handoff 形式を採用した。

## Constraints and Blockers

- エンドエフェクタ速度制約の余裕は `1.000202827949881e-06` しかなく、実行可能ではあるが実質的に制約境界上にある。
- その他の制約余裕は正: 関節位置 `4.582232960880255`、関節速度 `2.442747848765621`、関節加速度 `1.951256169478587`、payload workspace `0.003252953010047863`、collision `0.07664467204334303`。
- continuation solver は、生の候補が全制約を満たさなかったため非成功 status `3` を返した。線分上の実行可能領域への射影により、射影係数 `0.9225327372550964` の実行可能点を採用した。
- 実機ロボットでの実行・検証は行っていない。
- working tree には多数の既存 modified / untracked ファイルがある。今回の作業との関係や所有者を確認できないため、書き換えも今回の成果としての帰属も行っていない。
- 出力ディレクトリは Git status に表示されない。現在の workspace 外への永続化や、リポジトリ整理後の保持は未確認。

## Worker Topology

使用していない。

## Skills Invoked

- `implement`: 最適化・動画生成経路の確認、採用 continuation 解の再現と保存、動画検証に使用。
- `log-progress`: この根拠ベースの作業記録を `notes/` 配下へ作成するために使用。

## Editing Files

- 生成した最適化結果: `results/excitation/20260717_continuation_10p33/result.json`（`288257` bytes）。
- 生成した軌道: `results/excitation/20260717_continuation_10p33/trajectory.json`（`231806` bytes、`100 Hz`、`5.0 s`、`501` samples）。
- 生成した動画: `results/excitation/20260717_continuation_10p33/playback.mp4`（`912154` bytes）。
- 作成した作業記録: `notes/compact_prep_state_2026-07-18_trajectory_optimization.md`。
- 記録対象の再現・動画生成フェーズでは、ソースコードを変更していない。
- リポジトリの branch: `feat/p4-derisking-v2`。
- stage / commit 状況: stage および commit は実施していない。

## Failed Attempts

- 最初の診断で得た continuation 候補はプロセス内にしか存在せず、保存されていなかったため直接動画化できなかった。
- 保守的なベース結果をそのまま動画化すると、採用した条件数 `10.330826615421396` ではなく、条件数 `11.066349254082974` の軌道になるため、この経路は採用しなかった。
- 最初の GitHub tree API 呼び出しは query string が引用されておらず、`zsh` の `no matches found: repos/u-ichi/compact-plus/git/trees/main?recursive=1` で失敗した。API path を引用して解消した。
- continuation solver の生の候補は最小制約余裕が `-0.0004114965960313466` だったため直接採用せず、実行可能な線分上へ射影した。

## Recovery Notes

- 日付: `2026-07-18`（`Asia/Tokyo`）。
- branch: `feat/p4-derisking-v2`。
- ベース結果: `results/excitation/20260717_175322/result.json`。
- 採用結果: `results/excitation/20260717_continuation_10p33/result.json`。
- 採用軌道: `results/excitation/20260717_continuation_10p33/trajectory.json`。
- 再生動画: `results/excitation/20260717_continuation_10p33/playback.mp4`。
- 動画検証結果: H.264、`1920x1088`、`30 fps`、`150` frames、長さ `5.0 s`。
- 採用軌道の統計: 条件数 `10.330826615421396`、実行可能 `true`、`dq_max=0.6988448048241687 rad/s`、`ddq_max=2.7611328109061026 rad/s^2`、`dq_rms=0.1852210967210901 rad/s`、`ddq_rms=0.7056950761846996 rad/s^2`。
- 再現設定: ベース結果を読み込み、optimizer config を continuation 1段、最大境界倍率 `1.5`、continuation 評価回数 `300`、worker 1に置き換え、`scenes/objects/payload_flat.xml` を用いて `ExcitationOptimizer._continue_with_relaxed_bounds` を呼び出す。
- 動画生成コマンド: `MUJOCO_GL=egl python scripts/render_excitation.py --result-json results/excitation/20260717_continuation_10p33/result.json --output results/excitation/20260717_continuation_10p33/playback.mp4`。
- session ID と transcript path: 未確認。
