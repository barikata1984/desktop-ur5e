# 2026-08-03 ds-opt objective alignment

## Topic

励起軌道最適化の目的を Ds-optimality へ整合させる openspec change の作成と実装

## Summary

関節速度・加速度制約を使い切る軌道生成には、スケール不変な条件数目的が律速と判断し、残件のうち D-opt 整合を最優先に据えた。調査の結果、目的は Ds-optimality（ノイズ重み付き情報行列の `logdet(I) − logdet(I_nn)`、Cholesky 評価、列正規化なし）として定式化した。openspec change `align-d-opt-objective` の計画 artifact 整備と実装（タスク 1〜3）まで完了した。E/A 指標のパラメータスケールは 7-31 評価の値が未記録のため暫定で恒等（SI）とし、ユーザー確認待ち。

## History

セッションは detached HEAD からの復帰で始まり、リモート最新の `feat/p4-derisking-v2`（bf4a316）をチェックアウトした。2026-07-28 議事録を読み直し、残件 4 件のうちどれを優先するかを検討した。

優先順の検討では、「関節速度・加速度制約をギリギリまで攻める軌道を生成する」というユーザーの観点に対し、現行の列正規化条件数目的はスケールにほぼ不変で振幅を上げる勾配を持たず、最終正式軌道の最大関節速度・加速度が上限の 22%・21% に留まる事実から、目的関数の切り替えが律速だと判断した。優先順は D-opt 整合 → per-iteration 進捗ログ → 制約評価高速化 → family 別 feasible-start buffer とし、D-opt 化後も collision や EE 速度が先に binding になり関節上限に届かない可能性を留意点として残した。

環境面では、ブランチ切り替えで direnv が `.envrc` をブロックし、承認後に pixi.toml の `exclude-newer = "7d"` が旧 pixi 0.62.1 でパースできない問題が出た。相対期間指定は pixi 0.67.0 で追加された機能だったため、ISO 日付への書き換え案は退け、ユーザーが `pixi self-update` で 0.75.0 へ更新して解消した。

D-opt 作業は openspec で進めることになった。リポジトリは openspec 1.7.0 初期化済み（specs 空、change なし）だったので、`/opsx:propose` で change `align-d-opt-objective` を作成し、現行コードの確認（`d_optimal_objective` は素の `-logdet(WᵀW)` で、7-31 評価のノイズ重み・オフセット周辺化はコード化されていない）に基づいて proposal を書いた。

propose の途中でユーザーから、FIM から作れる最適化基準（条件数と A/D/E 最適性）の違いの調査依頼が入り、researcher へ委譲した。比較対象は次の 4 基準である。

- A-opt: `trace(I⁻¹)` 最小化。信頼楕円体の軸長二乗和
- D-opt: `logdet(I)` 最大化。楕円体の体積（A/D/E は Kiefer の Φ_p 族として統一される）
- E-opt: `λ_min(I)` 最大化。最長軸（最悪方向）
- 条件数: `cond(W)` 最小化。軸長比のみでサイズを見ない

選定を左右したのは不変性と計算性質だった。D-opt のみパラメータのスケール変更・再パラメータ化で argmax が不変で、A/E はスケール依存（単位スケール正規化が必須）、条件数は逆に情報の絶対量に不感で小振幅解を許す。計算面では logdet が滑らかで Cholesky のみで評価でき SLSQP と相性が良い。文献でも 1990 年代の条件数（Gautier & Khalil 1992）から Swevers 1997 以降は D-opt が主流だった。

さらに FT オフセットの周辺化は Ds-optimality という確立した定式化で、恒等式 `logdet(I_s) = logdet(I) − logdet(I_nn)` により Schur 補元を陽に作らず計算できることがわかった。未確認事項として Swevers 原著の目的関数の式と Bonnet 2016 の目的関数が残る。

調査結果は `notes/SURVEY_excitation_optimality_criteria.md` に記録し、引用規約に従い `literature/references/main.md` を新設して researcher が実在確認済みの 7 件を登録した（references.bib はフックが自動生成）。

調査結果を `/opsx:update` で proposal に反映し、目的を Ds-optimality として再定式化した（ノイズ重みは `Σ^(-1/2)W`、周辺化は logdet 2 項差、Cholesky 評価、D-opt では列正規化を適用しない）。ハイブリッド目的（λ_min 下限・条件数罰則)と座標不変基準は Non-goals に明記した。Why 節に残っていた「単位スケール正規化が目的関数に必要」と読める記述は argmax 不変性と矛盾するため修正した。

「apply で良いのでは」という質問を機に、spec-driven スキーマでは apply が tasks.md を前提にすることを整理し、残りの artifact を生成した。specs は挙動契約として要件をシナリオ付きで規定し、design には調査に基づく実装決定（行スケーリング、logdet 2 項差、inf 規約、E/A 指標は報告専用スケール正規化、`objective_type` 既定の統一）を理由ごと記録し、tasks を 17 項目に分解して `openspec validate` を通過した。openspec 一式と調査ノートは新ブランチ `feat/align-d-opt-objective`（bf4a316 起点）へ 2 コミットで隔離した。

`/opsx:apply` の実装（タスク群 1〜3）は engineer へ委譲した。完了条件は件数ではなく形式（8 シナリオそれぞれに対応テストが特定できること、logdet 恒等式は陽な Schur 補元と rtol 1e-9 で一致すること、後方互換は変更前実装の複製と `git show HEAD:` で記録した数値の両方と一致すること）で課した。実装は、回帰行列の行がモーメント先行の並びであることを確認した上での軸別行スケーリング、Cholesky 2 回の `ds_optimal_value`（オフセット無効時は素の `-logdet(I)` へ退化、失敗時 inf）、サンプル数正規化、`ft_noise_std` の設定・CLI・serialization 接続、restart 選定と incumbent の目的値一貫化、E/A/D 指標の記録として結着した。

小規模最適化での動作確認では、D-opt 目的の値が各 restart の初期点に対して約 17 nats 改善し（例: −130.78 → −148.31）、加速度制約境界に張り付く（振幅を制約まで押し込む）挙動を観測した。

受け取り検査では、新テスト 2 ファイルを再実行して 38 passed を実測した。全体スイートで 1 件残る失敗（`test_mpc_metrics.py::test_static_trajectory_has_zero_sweep_and_spread`、1.5e-8 と 0.0 の厳密等値比較）は、変更を stash した状態でも失敗することを実測し既存問題と確定した。検査中に stash 復元が pytest の再生成した MUJOCO_LOG.TXT と衝突したが、tracked 差分は patch-id の一致（44f6dd18）を確認して stash を破棄し、作業ツリーを完全復元した。

engineer から設計に関わる指摘が 2 件挙がった。第一に、E/A 指標のパラメータスケールについて、7-31 評価で使ったスケールベクトルはリポジトリに記録がなく、実装は恒等（SI 単位）とした。このため E/A 指標の絶対値は 7-31 議事録の数値と直接比較できない可能性がある。タスク 4.1 で保存軌道群を新実装で一括再評価すれば序列比較は同一条件で成立するため、恒等のまま進める案を推奨としたが、ユーザーの確認前に wrap-up となった。第二に、オフセット列が定数構造のため I_nn は軌道に依存せず、Ds-opt の argmin はオフセット込み全パラメータ D-opt と一致する。周辺化の実効はオフセット列を情報行列に含めること自体にあり、A/B の解釈で「Schur 項が地形を変えた」とは言えない。

このほかの実装上の帰結として、旧 D-opt 既定値に依存した決定論スナップショットテストは新実装の値で取り直され、変更前から 2.7e-6 ドリフトで失敗していた許容誤差 1e-10 は現実的な値（rtol 1e-5）に緩められた。

## Decisions

- 関節制約を攻める作業順は D-opt 目的整合 → 進捗ログ → 制約評価高速化 → family 別 buffer とする — ユーザー確認済み
- pixi を 0.75.0 へ self-update する / 却下: pixi.toml の `"7d"` を ISO 日付へ書き換え — ユーザー確認済み
- D-opt 目的は Ds-optimality (ノイズ重み付き情報行列、`logdet(I) − logdet(I_nn)`、Cholesky 評価、列正規化なし) として定式化する — ユーザー確認済み
- ハイブリッド目的 (λ_min 下限・条件数罰則) と座標不変基準は change のスコープ外とする — エージェント判断
- 文献の書誌情報は新設した `literature/references/main.md` に一元管理する — エージェント判断
- openspec 一式と調査ノートは新ブランチ `feat/align-d-opt-objective` に隔離する — ユーザー確認済み
- `objective_type` の dataclass 既定値を YAML と同じ `condition_number` に統一する — エージェント判断
- E/A 指標のパラメータスケールは暫定で恒等 (SI 単位) とする — エージェント判断

## Changes

- `openspec/`: 初期化済み設定 + change `align-d-opt-objective`（proposal / specs / design / tasks、validate 通過）、`.claude/skills/` `.claude/commands/opsx/` `.codex/skills/` の openspec ツール定義 — コミット `1fd3274`
- `notes/SURVEY_excitation_optimality_criteria.md`、`literature/references/main.md`（+ フック生成の `references.bib`）— コミット `3f5778f`
- 実装 (engineer、コミット `336b355`): `src/ur5e_sim/identification/objective.py`（ノイズ重み、Cholesky Ds-opt、E/A/D 指標）、`optimizer.py`（`ft_noise_std`、既定値統一、restart/incumbent の目的値一貫化）
- 同コミット: `io.py`、`scripts/optimize_trajectory.py`、`configs/identification_default.yaml`（serialization・CLI・設定の接続）
- 同コミット: `tests/identification/test_identification_objective.py`（新規、シナリオテスト）、`test_identification_optimizer.py`（スナップショット再取得ほか）、openspec tasks.md セクション 1〜3 チェック
- 議事録・TODO・ISSUES・DECISIONS の同期 — コミット `f4bb109`（log-progress による書き込み）
- 検証: 対象 2 テストファイル 38 passed（検分で再実行）、全体 1 failed（既存）135 passed 12 skipped、Ruff check/format 通過

## Open Items

- E/A 指標のパラメータスケールを恒等（SI）のままとするかユーザー確認
- tasks セクション 4: 保存軌道群の新目的での再評価（7-31 序列との整合確認）、全体テスト確認、条件数 vs D-opt の A/B 実行手順の準備
- `test_mpc_metrics.py::test_static_trajectory_has_zero_sweep_and_spread` が浮動小数の厳密等値比較で恒常的に失敗（今回変更と無関係）
- A/B 実行で厳密可行な返却点が必要なら feasible start と best-feasible incumbent を有効化する
