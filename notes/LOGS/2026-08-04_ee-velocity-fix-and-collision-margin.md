# 2026-08-04 ee-velocity-fix-and-collision-margin

## Topic

EE 速度評価バグの修正と、実機リプレイ分析にもとづく制約系の是正（評価サイト・EE 上限・衝突マージン）

## Summary

EE 速度バグ修正後の再評価で主要 3 軌道とも上限 0.8 m/s は満たしたが、未記録の実機リプレイ 4 本（`scale_dependency/`）の分析で判断が転換した。評価サイトは実機 TCP と 0.2% 以内で一致する EE_SITE が正（FT_SITE は 3.3% 過小）、0.8 の根拠「TCP 仕様 1 m/s の 2 割マージン」はペイロード角の速度 1.24–1.33 m/s で不成立、1.95 倍速版は衝突クリアランス 8 µm（実測追従誤差ピーク 1.9 mm を大きく下回る）で正式候補化を却下した。
対処として EE 上限を EE_SITE で 0.70 m/s（実機 Tool Speed 設定値の読み取りまで暫定）、collision 実効マージン 5 mm + クリアランス不変の構造ペア 2 対の除外、物質点速度の事後ゲート（≤ 1.0 m/s）を実装・検証した。s=1/s=2 の対再最適化はコマンド準備まで行い、run は未起動。

## History

前セッションで承認待ちだった EE 速度評価バグの修正から着手した。engineer が `workspace.py` の `_evaluate_ee_linear_velocity` のループ内、`mj_kinematics` 直後に `mj_comPos` を追加した（`mj_kinematics` はサイト位置を更新するが subtree COM を更新せず、`mj_jacSite` の点 Jacobian がホーム姿勢の COM で凍結されるため）。回帰テストを 4 件新設した: `mj_objectVelocity` との照合（許容差 1e-10、attachment_site / ft300s_ft_sensor の 2 サイト）、中心差分との照合（許容差 1e-3）、COM 凍結の旧実装相当がホームから離れた姿勢で 10% 超ずれることの固定。

クロスチェックとして、リポジトリ直下の旧軌道の修正後 EE 速度は 0.3795 m/s で前セッションの検証値 0.380 と一致し、旧実装との比 2.462 も「約 2.46 倍過小評価」の記録と一致した。

修正後のコードで主要 3 軌道を再評価した（サイトは最適化時と同一の `ft300s_ft_sensor`、各 result.json の `config.site_name` とコードの両方で確認）。修正後の最大 EE 速度は s=1 解（`20260803_140054`）0.325 m/s、s=2 解（`20260803_170016`）0.533 m/s、1.95 倍速版（`20260803_140054_x195`）0.633 m/s で、3 軌道とも上限 0.8 なら可行、0.5 では s=2 解と 1.95 倍速版が違反。EE 以外の制約（関節速度・加速度・workspace・collision）は幾何と関節量のみに依存しバグの影響を受けないことも再実測で確認した。ただし点ごとの相対誤差は最大 241%（s=1）に達しており、最終解の最大値の一致は保証されたものではなく、たまたま近かった可能性が高い。3 解はいずれも誤った制約面の下で SLSQP が得た解であり、今回確定したのは「保存済み解が 0.8 上限を満たす」ことまで。

EE 上限 0.8 の妥当性と 1.95 倍速版の正式候補化の判断を analyst に委譲したところ、リポジトリ直下に未追跡・未記録の実機データセット `scale_dependency/` が見つかった。旧軌道（実機実行済み）を速度係数 0.70 / 1.00 / 1.30 / 1.60 で実機再生した 4 記録（2026-07-22）である。この分析で次が確定した。

- 実機 TCP 速度はシミュの EE_SITE（attachment_site）速度 × 速度係数と誤差 0.2% 以内で一致し、FT_SITE 予測は一貫して 3.3% 過小（危険側）。剛体変換テストでも実機 tip は EE_SITE と定数オフセット（散らばり 1.4–2.5 mm）で対応し FT_SITE では対応しない。前セッションからの未決「EE 制約が FT_SITE で評価される仕様意図」は、EE_SITE が正という実証で決着
- 0.8 の根拠「TCP 仕様約 1 m/s の 2 割マージン」は不成立。ペイロード（0.30 m 箱）の角は FT_SITE より 0.26 m 外側にあり速度は FT_SITE の 1.55–1.66 倍。FT_SITE 0.8 m/s を許すと角は 1.24–1.33 m/s と仕様値を超える
- EE 速度制約は 3 解のどれでも binding でなく、律速は ddq（1.95 倍速版で上限の 97%）、collision、workspace。上限 0.7 と 0.8 の差は解の自由度を変えない
- 1.6 倍速再生時の実機は関節加速度 8.14 rad/s²（シミュ上限 6.283 の 130%）に達しながら、経路追従誤差は全速度域で RMS 約 0.5 mm・最大 1.9 mm と平坦。速度向上自体はリスクでなく、シミュ上限の保守性と「シミュの不可行判定は実行可能性の判定ではない」という前提を加速度についても裏付けた
- 1.95 倍速版の実欠陥は速度でなく幾何。ペイロードと作業面のクリアランス 8 µm は実測追従誤差ピーク 1.9 mm の 0.5% で、接触がほぼ確実。同一経路の親 s=1 解（クリアランス 0 mm）も同様に実機投入不適。実機実行済みの旧軌道は 3.0 mm を持つ

分析の留保は 2 点: 記録の tip 位置が記録側 FK 由来なら一致判定は部分的に循環する（mm 級の残差は純粋な循環を否定する方向で、FT_SITE の棄却はどちらでも成立）、リプレイ時の質量推定値が負でペイロード搭載が未確認（上記の結論はすべて運動学のみで影響なし）。

以上から analyst は、(1) EE 上限は EE_SITE で 0.70 m/s（実機実証済みフランジ速度 0.626 m/s からの 12% 外挿。実機の Tool Speed 安全設定値の読み取りまで暫定）+ ペイロード角 8 点と EE_SITE の最速物質点 ≤ 1.0 m/s の事後ゲート（max の非平滑性のため SLSQP 制約にはしない）、(2) 1.95 倍速版は正式候補化しない（持ち帰るのは軌道でなく「経路不変の時間スケーリングで logdet +24 nats」という知見）、(3) s=2 単独の restart 増しは行わず、制約修正（マージン・サイト・上限）後に s=1/s=2 を対で再実行、を提案した。

この提案はユーザーへの前提説明の往復（時間スケーリングで加速度が s² 倍になること、追従誤差がマージンの根拠になる橋、EE 制約の存在意義は Tool Speed 保護停止の事前フィルタであること）を経て、1–3 とも実施が承認された。

engineer が実装した。EE 制約サイトは `EeVelocityConfig.site_name`（既定 EE_SITE）に一本化し、`working_set.py` が最適化本体と別に FT_SITE を独自既定で見ていた隠れた二重化も解消した（回帰行列・FT オフセット側の FT_SITE は計測フレームとして正しいため全経路で維持）。上限 0.70 の corrected config 2 本を新設した。

この過程で、config YAML の `collision:` セクションはそもそも一切パースされていなかったことが判明した（`safety_margin: 0.05` が死んでいたのは「読まれて無視」ではなく「読まれてすらいない」）。live フィールド `safety_margin_m` の YAML/CLI 経路を追加し、deprecated キーに非ゼロ値が来たら警告を出す形にした（エラーにしないのは過去 config の再現性維持のため）。

物質点速度ゲートも実装し、煙テストではフランジ 0.52 m/s のときペイロード角が 0.91 m/s に達してゲートの存在意義を裏付けた。

ここでブロッカーが出た。5 mm マージンは監視対象の全ジオメトリペアから一律に引かれるが、組み付け上クリアランスが 5 mm 未満で固定のペアが 2 つある: shoulder_link ↔ env_table_surface（3.0 mm、関節全域で不変）と ft300s_mount ↔ gripper_base（3.8 mm、剛結合）。このためホーム姿勢すら不可行と判定され run が即中断する。過去の run が全部通っていたのは実効マージンが 0 mm だったからで、5 mm 要求は今回が初、という整合的な挙動である。対処案は次の 2 つ:

- (a) 全ペア一律 2 mm（動作確認済みだが、実測追従誤差ピーク 1.9 mm に対し 1.05 倍で余裕が薄い）
- (b) 構造ペア 2 対を `excluded_body_name_pairs` で除外し、動くペアに 5 mm を維持

2 ペアともクリアランスが姿勢によらず一定で軌道選択では衝突し得ないため監視価値がなく、追従誤差由来のマージンを課すのは意味論としても誤りであることから (b) を推奨し、ユーザーが (b) を承認した。

実装を継続した（途中ユーザーの一時停止と再開を挟み、停止エージェントは再開不能のため新規 engineer で引き継ぎ）。ここで `excluded_body_name_pairs` がロボット対環境ペアの列挙に一度も適用されていなかったこと（自己衝突ペアのみに有効）が判明し、`collision.py` の列挙ループを修正した。YAML キーは `collision.extra_excluded_body_pairs` で、既定の gripper↔payload 除外に追記する加算方式。監視ペアは 285 → 283 に減り、除外 2 ペアの不変性は 273 姿勢で再検証した（距離変動 1e-13 mm 未満）。あわせて、除外後に残る最小の固定クリアランスはグリッパ内部の coupler ↔ spring_link の 7.02 mm（グリッパ関節は軌道中不動）で、マージンを 7 mm 超に上げると同型の不可行が再発することも実測で判明した。

煙テストでは両 config とも home feasible で起動し、binding は payload_box_mount ↔ env_work_surface で生クリアランスちょうど 5.000 mm、同じ軌道を除外なしで判定し直すと −2.000 mm となり、除外が意図した箇所にだけ効くことを確認した。テストは identification スイートで 179 passed（本セッション新規は計 11 件。既知の無関係 2 失敗は `test_mpc_costs.py` の未追跡 WIP 起因）。

最後に、制約修正による計算コスト増は実測 ±2% でほぼないことを確認し、`--n-monte-carlo 4` の本番 run コマンド 2 本を準備した（見積もり: s=1 約 4.2 時間、s=2 約 2.2 時間、restart 直列時）。ユーザー指示により本番 run は起動せず、受け取り検証で終了した。

## Decisions

- EE 速度制約の評価サイトを FT_SITE から EE_SITE に変更する — ユーザー確認済み
- EE 並進速度上限を 0.70 m/s とする（実機 Tool Speed 設定値の読み取りまで暫定） / 却下: 0.8 m/s — ユーザー確認済み
- 1.95 倍速版と親 s=1 解を実機候補から除外する / 却下: EE 上限 0.8 とセットの正式候補化 — ユーザー確認済み
- collision の実効マージンを 5 mm とし、構造ペア 2 対を監視から除外する / 却下: 全ペア一律 2 mm — ユーザー確認済み
- s=2 単独の restart 増し再最適化は行わず、制約修正後に s=1/s=2 を対で再実行する — ユーザー確認済み
- 最速物質点速度（ペイロード角 8 点 + EE_SITE）≤ 1.0 m/s の事後ゲートを導入する（SLSQP 制約にはしない） — ユーザー確認済み
- deprecated な `collision.safety_margin` はエラーでなく警告とする — エージェント判断

## Changes

- `src/ur5e_sim/identification/workspace.py`: `_evaluate_ee_linear_velocity` に `mj_comPos` 追加、`EeVelocityConfig.site_name` 新設、物質点速度ゲート（`evaluate_material_point_speeds` ほか）追加
- `src/ur5e_sim/identification/constraints.py` / `working_set.py` / `optimizer.py`: EE 制約サイトの直渡し引数を除去し config 経由に一本化
- `src/ur5e_sim/identification/collision.py`: `excluded_body_name_pairs` をロボット対環境ペアにも適用（共有コードの挙動変更。既存 config の監視ペア集合は不変を確認済み）
- `scripts/optimize_trajectory.py`: `collision:` セクションのパース（`safety_margin_m`、`extra_excluded_body_pairs`）、`ee_velocity.site`、deprecated キー警告、起動 banner
- `configs/d_optimal_s1_corrected.yaml` / `d_optimal_s2_corrected.yaml`（新規）: EE 0.70 / EE_SITE / 5 mm + 構造ペア除外、根拠コメント付き
- `tests/identification/test_workspace_ee_velocity.py`（新規 7 件）、`test_identification_constraints.py`（+4 件）、`test_identification_working_set.py`（シグネチャ追従）
- scratchpad（リポジトリ外）: 再評価・速度プローブ・stale 比較の使い捨てスクリプト
- 上記はすべて本議事録執筆時点で未コミット（このあと wrap-up で整理）

## Open Items

- 再最適化 run 2 本（s=1 / s=2、`--n-monte-carlo 4`、コマンド準備済み）の実行と結果評価（物質点ゲート合否を含む）
- 実機ティーチペンダントの Tool Speed 安全設定値の読み取り（EE 上限 0.70 の確定条件）
- `scale_dependency/` リプレイ時のペイロード搭載有無の確認（質量推定が負で搭載なしの疑い。慣性負荷面の外挿の信頼性に関わる）
- `scale_dependency/` の処遇（今回の判断根拠データが未追跡・未記録。コミットまたはアーカイブと記録化）
- 可視メッシュと衝突形状の約 30 mm 乖離の解消（5 mm は当面の一歩。既存 TODO の Phase B `safety_margin_m` 判断と同件）
- `CollisionConfig` に残る廃止済みフィールド群（`safety_margin`、`ground_z_min` ほか）の監査。「宣言された値を評価経路が使わない」同型事故の温床
- collision マージンを将来 7 mm 超へ引き上げる場合の構造床対処（グリッパ内部固定ペア 7.02 mm の除外可否の判断）
- tyro の dataclass フィールド上コメントがヘルプ文字列に漏れる問題（既存 1 箇所、`ft_noise_std` 上）
- `test_mpc_costs.py` の既知 2 失敗（未追跡 WIP の `MPCConfig` 不整合起因）の解消
