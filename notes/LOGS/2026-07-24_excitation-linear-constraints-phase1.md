# 2026-07-24 excitation linear constraints phase 1

## Topic
励起軌道最適化の Phase 1 として、関節角度 q・関節速度 dq・関節加速度 ddq の制限を、各時刻・各関節について最適化器に渡す形へ直す。係数そのものを小さく制限する Fourier coefficient bounds は使わず、変更前後で制約の意味が同じことと、最適化中の係数 step がどう変わるかを比較する。

## History
最適化で動かす変数は、6関節 × 5 harmonic × sin/cos の60個の Fourier 係数である。従来は、例えば q なら「1001時刻 × 6関節 = 6006個の角度がすべて制限内か」を調べたあと、最も余裕の小さい1個だけを返していた。dq、workspace、collision も同じで、最適化器には最大4個の数値しか渡していなかった。すると最適化器は「今いちばん危ない時刻・関節」しか考慮できず、別の時刻や関節を大きく壊す係数 step を選びやすい。どこが最悪かが反復ごとに切り替わるため、step の向きも反転した。

q、dq、ddq はいずれも Fourier 係数から直接計算できる。そこで Phase 1 では、q/dq/ddq の各々について「すべての時刻・すべての関節が上限と下限の間にある」という制約を、そのまま最適化器へ渡した。具体的には、各時刻・各関節に1行ずつ作った行列 A に係数 x を掛け、`下限 <= A @ x + 定数 <= 上限` として表した。これが `LinearConstraint` である。位置だけは初期姿勢 q0 が定数として加わり、速度と加速度は係数だけで決まる。これは係数の値を直接クリップする Fourier coefficient bounds とは別物であり、本実験では coefficient bounds を使っていない。

`src/ur5e_sim/identification/constraints.py` に、この制約行列を作る `make_joint_{position,velocity,acceleration}_linear_constraint` を追加した。`build_scipy_constraints` は q/dq/ddq をこの形で渡し、workspace/collision/EE velocity は今回変更せず従来のまま残した。`optimizer.py` の診断・callback ログ・validation は、行列制約でも「その制約の中で最も余裕が小さい値」を表示できるよう対応した。

新旧の可行集合が変わらないことを確認するため、`tests/identification/test_identification_constraints.py` で小振幅・大振幅の各 x に対し次を比較した。

- `A @ x` の全要素と trajectory sample の q/dq/ddq 値（位置は q0 offset を除く）
- `LinearConstraint` の最小 signed margin と旧 scalar hard-min の戻り値

どちらも `1e-12` で一致した。`pixi run ruff check ...` と `pixi run python -m pytest -q tests/identification/test_identification_constraints.py tests/identification/test_identification_optimizer.py` は 44 passed, 2 skipped だった。

次に nh=5、base frequency=0.1Hz、duration=10s、100Hz、seed=42、bounds無効、1 restart、50 iter、`n_workers=1`、dq=π/2、ddq=π、EE speed=0.25m/s、payload workspace/collision有効という同一設定で比較した。新しい定式化の完走結果は `results/excitation/20260723_154956/`、旧 q/dq/ddq scalar hard-min の一時的 baseline は `results/excitation/20260723_phase1_scalar_baseline/` に保存した。baseline は本番コードを戻さず、実験用ラッパーで joint 3制約だけを旧式に差し替えた。

旧 scalar baseline は status 9、cond 1.8984、step中央値 6.075、最大 119.242、dq margin −0.1367rad/s、ddq margin −0.6808rad/s² だった。LinearConstraint run も status 9 で完全可行にはならなかったが、cond 1.4017、step中央値 0.936、最大 8.091、dq margin +0.00381rad/s、ddq margin +0.00305rad/s² となった。比較対象の設定を揃えているため、この q/dq/ddq の可行化と最大 step 93%低下は制約表現の効果と判断できる。

最終軌道は、関節の q/dq/ddq 制限は守れたが、ロボット先端まわりの3つの安全制限を守れなかった。各 `−` は「必要な余裕がどれだけ足りないか」を表す。

- **payload workspace: −4.032mm**。payload が作業可能な箱の外へ4.032mm出た。t=1.48s に payload の一部が y方向の下側へ寄り、位置は y=0.45597m だった。箱の下端は y=0.45m だが、端ぎりぎりではなく10mm内側に留める必要がある。必要な最小位置は y=0.46m なので、4.032mm不足した。
- **collision: −1.220mm**。t=1.88s にロボットの前腕 (`forearm_link`) と搭載物 (`payload_box_red`) が1.220mm重なった。0mm以上なら接触していない、負なら重なっているという距離の表記である。
- **EE velocity: −60.123mm/s**。t=4.17s に力覚センサ位置 (`ft300s_ft_sensor`) の移動速度が0.31012m/sになった。許容上限は0.25m/sなので、0.060123m/s、すなわち60.123mm/s速すぎた。

残る workspace・collision・EE速度の違反について、まず「制約をすべて満たす軌道そのものが存在しない」可能性を確認した。係数をすべて0にした home 軌道は、3つを含む全制約を満たしたため、可行な軌道は存在する。今回の最適化は50反復上限で停止しており、反復数も影響している。しかし、callback の値は最後まで一方向に改善せず、workspace・collision・EE速度の違反量が反復ごとに増減した。したがって、反復数を増やすだけでは解決しない。

この増減が起きる直接の理由は、3制約の渡し方にある。現在は、workspace なら「全時刻・payload全表面のうち最も悪い1箇所」、collision なら「全時刻・全geom pairのうち最も近い1組」、EE速度なら「最も速い1時刻」だけを最適化器に渡している。最適化器がその1箇所を改善する方向へ動くと、次の評価では別の時刻・箱の面・衝突ペアが最悪箇所になる。実際に callback 46–50 では、workspace の最悪箇所が x下限・y下限・z上限の間を、collision の最悪ペアが forearm–payload・gripper内部・payload–table の間を切り替わった。この「最悪箇所が動く」性質のため、最適化器が推定した改善方向が次の評価で通用せず、違反量が振動する。infeasible な初期値から始めること、途中で得た可行解を保存しないこと、workspace/collision と EE速度のスケールを揃えていないことは、この不安定さを強める副次要因である。

可視確認のため、最初の動画出力は GLFW が `DISPLAY=:1` を開けず失敗した。EGL backend の最小 `mujoco.Renderer` 初期化は成功したため、入力やモデルではなくヘッドレス描画 backend の設定が原因と切り分けた。`MUJOCO_GL=egl` で再実行し、4視点・1280×720・30fps・10秒の `results/excitation/20260723_154956/playback.mp4` を出力した。

以上から、Phase 1 は q/dq/ddq の hard-min を除去して有効性を確認できた。次段階では solver を交換する前に、workspace/EE velocity を時刻・point/facetごとの vector constraint、collision を near-active pair/time の working set として露出し、制約無次元化、feasible start、best-feasible/最小違反 incumbent を実装する。

## Decisions
- q/dq/ddq は Fourier coefficient bounds を使わず、全サンプルの厳密な `LinearConstraint` として維持する / 却下: scalar hard-min へ戻す — ユーザー確認済み

## Changes
- `src/ur5e_sim/identification/constraints.py`: q/dq/ddq 用 `LinearConstraint` の行列構成と `build_scipy_constraints` の混在制約対応
- `src/ur5e_sim/identification/optimizer.py`: linear vector constraint の margin 診断・ログ・validation 対応
- `tests/identification/test_identification_constraints.py`: 軌道値と signed margin の新旧等価性テスト
- `tests/identification/test_identification_optimizer.py`: 新しい制約定式化の deterministic snapshot 更新
- 成果物: `results/excitation/20260723_154956/result.json`、`results/excitation/20260723_154956/playback.mp4`、`results/excitation/20260723_phase1_scalar_baseline/result.json`
- 検証: `pixi run ruff check src/ur5e_sim/identification/constraints.py src/ur5e_sim/identification/optimizer.py tests/identification/test_identification_constraints.py tests/identification/test_identification_optimizer.py`、`pixi run python -m pytest -q tests/identification/test_identification_constraints.py tests/identification/test_identification_optimizer.py` → 44 passed, 2 skipped

## Open Items
- payload workspace と EE velocity を全時刻・point/facet の vector constraint、collision を near-active pair/time の working setとして再定式化し、制約を無次元化する
- home側への縮小またはreject samplingで feasible start を作り、best-feasible/最小違反 incumbent を solver返却点とは独立に保持する
- 再定式化後に SLSQP、trust-region、CasADi+IPOPT を同一条件で比較する
- 実機前に torque 制約と `CollisionConfig.safety_margin_m`（可視mesh–collision形状差約30mm）を決定する
