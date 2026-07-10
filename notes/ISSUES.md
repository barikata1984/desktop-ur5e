# 未解決の技術課題

- グリッドサーチ全 24 条件が実行不可能 (余裕 ≈ -0.0000, 2026-06-28 時点の記録). 違反制約は主に EE 速度上限と payload_workspace. 本セッション以降のデフォルト変更 (`--ee-max-linear-velocity` 0.25, `--dq-max` π/2, `--ddq-max` π, ワークスペース中心・半幅の再チューニング) の効果は `grid_search.py` 側では未検証. `optimize_trajectory.py` の単発フルランでは margin ≈ -0.0001 水準 (max_iter=200) まで到達済み
- max_iter=100 に絞ると SLSQP の収束が浅く margin ≈ -0.3 まで悪化する (ddq 違反 0.308, ee_vel 違反 0.042 の実測あり). max_iter=200 では margin ≈ -0.0001 水準まで到達するため, 反復回数と実行可能性のトレードオフを整理する必要がある
- FIM 相関行列でバイアス-重力結合が高い: b_tz↔m 相関 0.98, b_fx↔hy 0.98, b_fy↔hx -0.97. ポーズ変動が矢状面に偏り, バイアスと重力の分離が不十分. EE 速度, 軌道時間, 初期姿勢の変更では改善しない (根本原因: Fourier 境界が dq_max/ddq_max で決まり, dq ≤ π rad/s のハードウェア制限内では探索空間が不足). D-optimality を目的関数にすることで改善できる可能性があるが未検証
- attachment_site 94mm vs DH パラメータ L_TP=100mm のギャップが未解消. 94mm は旧 ft300s_mount オフセット値で, 物理的な正しさが不明. 実機寸法を確認して正しい値を決定する必要がある
- ホームポーズ (同定初期姿勢, フランジダウン `[1.324683, -1.468515, 1.368294, -1.470575, -1.570796, -0.246113]`) が実機的に物理的に正しいか未検証. コード側の復元漏れ (2026-06-28 に「戻した」と記録されていたが実際は未反映だった) は 2026-07-11 に修正し, `model_builder.py` の `_ARM_HOME_QPOS`/`_ARM_HOME_CTRL` は同定初期姿勢に統一済み. 残る論点は値そのものの実機的な正しさで, 実機寸法との照合が必要
- wrist_1/2/3 リンクの workspace 制約が未実装. 既存の `make_payload_workspace_constraint` は box 形状専用 (`find_payload_constraint_geom` が `mjGEOM_BOX` のみ検索, `_box_surface_points` が 3 軸半幅前提) だが, wrist リンクの衝突プリミティブは capsule/cylinder のみで box が無い. geom_type ごとの AABB half_extents 計算の追加で対応可能 (方針は `notes/LOGS/log_model_builder.md` 2026-07-11 参照) だが実装は未着手
