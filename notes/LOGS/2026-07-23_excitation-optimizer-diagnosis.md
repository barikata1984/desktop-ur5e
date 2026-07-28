# 2026-07-23 excitation-optimizer-diagnosis

## Topic
`mj_geomDistance` 版の励起軌道最適化が制約表面付近で振動し、50 反復で collision/workspace 違反を解消できない原因を調べる。Fourier coefficient bounds の診断実験と max-iter 増加試験を行い、類似研究のソルバ・目的関数・制約表現と現行 SLSQP 実装を比較して次の改修方向を決める。

## History

前セッションの `results/excitation/20260723_103131/` は `mj_geomDistance` への置換後、4 restart 全てが SLSQP 50 反復を完走したが、選択結果は cond 1.54 / collision −64mm / payload workspace −46mm の infeasible 軌道だった。反復ログを最初に読む際、scalar `constraint_margin` の −278 などを collision の m 値として扱い「数十〜数百 m 跳ねる」と解釈したが、これは誤りだった。`constraint_margin` は joint position [rad]、joint velocity [rad/s]、workspace/collision [m] の最小値で単位が混在し、巨大な負値の主成分は関節位置・速度だった。衝突量の判断は `named_margins.collision`、workspace は `named_margins.payload_workspace` を個別に読む必要がある。

原因候補を fault-tree analysis で次のように分けた。

- H1: SLSQP が前反復の情報を保持していない
- H2: `mj_geomDistance` の最近点・監視ペア切替えと全要素 hard-min により制約が非滑らか
- H3: 数値微分、制約スケーリング、無制限ステップにより局所 QP が実際の可行領域を表せない
- H4: 50 反復という上限だけが不足し、100–200 へ増やせば同じ定式化で収束する
- H5: `distmax=0.3` のクリップで遠方からの勾配が消える

実装を読むと、`src/ur5e_sim/identification/optimizer.py::_execute_restart` は `scipy.optimize.minimize(method="SLSQP")` に `jac`、制約 Jacobian、有限差分 step、trust radius を渡さず、`maxiter` と `ftol=1e-6` だけを指定していた。SLSQP 自体は逐次 QP と BFGS 近似を反復間で保持するため H1 は棄却した。ただし現在の制約は、関節位置、関節速度、payload workspace、collision をそれぞれ全時刻・全関節/点/geom pair の `np.min` で scalar 1 個へ潰している。60 Fourier 係数に対し局所 QP が見る制約行は最大4行で、残りの方向へ大きなステップを取れる。

ユーザーは Fourier coefficient bounds が極端に保守的になるため本番では使わず、利用可能性を確認する1 restartだけ許可した。`results/excitation/20260723_132155/` を nh=5, bf=0.1Hz, duration=10s, 100Hz, seed=42, max_iter=50, n_mc=1, n_workers=1, `use_fourier_bounds=True` で実行した。status 9 "Iteration limit reached"、cond 3.049、workspace −24.351mm、collision 0、wall 1056.5s で infeasible。callback 中の最良は反復23の workspace −0.275mmだったが、返却された最終点は −24.351mmへ後退していた。係数 step は中央値 0.348、最大 0.932まで抑えられたものの、連続 step の47%が逆向きで振動は消えなかった。bounds は発散抑制には効くが、保守性と active-min 問題を残すため本番解にはしない判断を維持した。

次にユーザー確認どおり Fourier bounds を無効化し、同じ seed、1 restart、`n_workers=1` で max_iter=100 を実行した (`results/excitation/20260723_133935/`)。100 callback 中 feasible は0件で、単位混在の集約 `constraint_margin` が最大だった反復32でも cond 1.755 / joint velocity −0.032rad/s / workspace −85.340mm / collision −69.358mm。SLSQP の返却点は callback 100 の巨大違反点とは別で、cond 1.637 / joint velocity +0.010rad/s / workspace −46.596mm / collision −63.016mm、status 9、6614 function evaluations、wall 2360.1sだった。50から100へ倍増しても collision/workspace 違反は前セッションの50反復結果と同程度に残り、H4を支持しなかった。

この完走済み100 callbackを `iter_logs_restart0.jsonl` の `x` 差分から再計算すると、係数 stepのノルムは中央値7.389、最大199.877、連続stepのcosineは中央値−0.099、58.2%が負、最小−0.999965だった。反復30–40の最悪collision pairもpayload–work surface、gripper pad–table、payload–floorなどへ切り替わり、payload workspaceではactiveな時刻・box面・軸が頻繁に変わった。これらはH2/H3と整合する。`distmax`は巨大step後の勾配欠落には寄与しうるが、制約境界付近でもactive elementが切り替わるためH5単独では説明できない。

max_iter=150 (`results/excitation/20260723_141856/`) と200 (`results/excitation/20260723_142005/`) も bounds無効・1 restart・`n_workers=1` で開始した。待ち時間短縮のため外側の2 runを並行させたが、各 optimizer 内の worker 数は1のままにし、wall time は比較対象から外した。150-run の最初の25反復と200-runの最初の22反復は、100-run の同区間と `x`・全 `named_margins` が bit-for-bit 一致した。max-iter は初期探索を変えず、同じ不安定な prefix を再計算するだけだと確認できた時点で、ユーザーが「これ以上続けても意味がない」と判断し、150/200を中断した。両ディレクトリには部分 JSONL のみ残り `result.json` はない。

初期化も確認した。再現には `results/excitation/20260723_133935/result.json` のconfigを使い、`ExcitationOptimizer._generate_random_x0(np.random.default_rng(42))` で初期係数を再生成して `_evaluate_margins` を評価した。seed 42 のbounds無効初期係数はpayload workspaceが−0.050mmだけ違反しcollisionは0で、係数をhome (`x=0`) 側へ0.999倍するとworkspaceが正になった。feasible startの候補は次の2案である。

- random x0をhome側へradial scalingして全制約が正になる点を探す
- 制約を満たすx0だけをreject samplingで採用する

どちらも保守的なcoefficient boxを使わずに初期点をfeasible化できる。また現行windowed Fourier軌道のq, dq, ddqは係数xの線形関数なので、関節制約をscalar hard-minではなく全サンプルの`scipy.optimize.LinearConstraint`として厳密に与えられる。これはcoefficient-wise sufficient boundの保守性を持たず、関節制約のactive-min非滑らかさも除去できる。

類似研究の一次資料を比較した。

- [Swevers et al. (1997)](https://lirias.kuleuven.be/bitstream/123456789/166506/1/robot_identification.pdf) は5項 Fourier、0.1Hz、150Hz、位置/速度/加速度と単純なEE制約を Matlab `CONSTR` の SQP で解き、10,000反復で停止した。列正規化した regressor の condition number と情報行列/covariance determinant の両方を比較している。
- [Rackl et al. (2012)](https://elib.dlr.de/76903/1/2012_ICRA_WRackl.pdf) は B-spline と Matlab SQP を使い、選択した全 trajectory point に q/dq/ddq/torque/workspace/self-collision 制約を与え、random multistartを行った。
- [Ayusawa et al. (2017)](https://staff.aist.go.jp/e.yoshida/papers/ICRA17_Ayusawa.pdf) は condition number と regressor の解析勾配を導出して quasi-Newton を使った。294変数、目的40時刻、物理制約400時刻で、解析勾配0.2sに対し数値微分17.8sと報告し、精度・安定性の利点を明記した。
- [Duan et al. (2022)](https://www.mdpi.com/1424-8220/22/2/439) は payload/FT同定で N=5、0.1Hz、100Hz、1000点と現設定に近く、Matlab `fmincon` を使うが、対象は主にjoint 4–6と単純なq/dq/ddq制約で詳細collisionを含まない。
- [Tian et al. (2024)](https://arxiv.org/html/2401.16566) は直接SVD condition numberの数値勾配を不安定要因とし、closed-form gradientを持つGramian上界、virtual ellipsoid collision、reject-sampled multistart、IPOPT、collisionを後段に入れる二段階warm startを採用した。全制約を最初から入れると15,000反復超、二段階でも約2,000反復/startと報告した。

文献比較から、SQP/SLSQPというソルバ族自体は励起軌道設計で前例があり、N=5、0.1Hz、10s、100Hz、列正規化という現設定も概ね妥当と判断した。一方、文献側は各サンプルの制約、単純で滑らかな幾何、解析勾配、feasible/multistart、二段階化のいずれかを組み合わせており、現行の「4 scalar hard-min + exact MuJoCo最近点距離 + 全数値微分 + mixed units + trust regionなし」とは条件が異なる。IPOPTへ名前だけ交換しても MuJoCo hard-min は自動微分できず、同じ問題が残る。

以上から、反復上限を先に増やす案を棄却した。workspace/collisionの再定式化候補は次の3案である。

- 各サンプル・facet・geom pairをvector constraintとして露出する
- near-active要素だけを追加・更新するworking-set方式にする
- hard-minを安全側のsmooth aggregationへ置換する

まずq/dq/ddqを全サンプルの厳密な線形制約へ変更し、上記3案からworkspace/collision表現を選び、制約を物理スケールで無次元化する。その上でfeasible startと最良feasible/最小違反incumbentを保持し、解析/自動微分可能な目的・幾何へ整理する。定式化後に比較するソルバ候補は次の3つである。

- 現行SLSQPを継続する
- trust-region系へ切り替える
- CasADi+IPOPTへ切り替える

この順序で3候補を同一条件比較するのが妥当と結論した。実機前には現在無効なddq/torque制約を戻し、[前回議事録](2026-07-21_excitation-collision-checker-fix.md)で未解決とした可視mesh–collision形状差約30mmを`CollisionConfig.safety_margin_m=0`のままにしない判断も必要である。

## Decisions
- Fourier coefficient bounds は利用可能性確認の1 restartだけに限定し、本番の100/150/200試験では使用しない / 却下: coefficient bounds を常用 — ユーザー確認済み
- 反復上限だけを増やす試験を停止 / 却下: 150/200を完走 — ユーザー確認済み
- ソルバ交換より先に scalar hard-min 制約、数値微分、スケーリング、初期化、incumbent保持を改修する / 却下: 現定式化のままSLSQPのmax_iterだけ増加 — エージェント判断

## Changes
- ソースコード変更なし
- 完走成果物: `results/excitation/20260723_132155/` (Fourier bounds有効、50 iter)、`results/excitation/20260723_133935/` (bounds無効、100 iter)
- 中断成果物: `results/excitation/20260723_141856/iter_logs_restart0.jsonl` (150設定、25反復)、`results/excitation/20260723_142005/iter_logs_restart0.jsonl` (200設定、22反復)。`result.json` なし
- 検証: `python -m pytest -q tests/identification/test_identification_constraints.py tests/identification/test_identification_optimizer.py` → 38 passed, 2 skipped
- 文書: 本議事録、`notes/TODO.md`、`notes/ISSUES.md`、`notes/DECISIONS.md`

## Open Items
- q/dq/ddq の scalar `np.min` 制約を全サンプルの厳密な `LinearConstraint` へ置換する。Fourier coefficient bounds は使わない
- payload workspace/collision を vector constraint、active working-set、または安全側smooth aggregationのいずれで表すか設計し、m/rad/rad/sを無次元化する
- bounds無効のrandom x0を home側へ縮小/reject samplingしてfeasible化し、最良feasibleまたは最小違反iterateをcallbackとは独立に保持して返す
- 上記定式化後、解析/自動微分可能なcondition surrogateまたはD-optimalityを用い、SLSQP、trust-region、CasADi+IPOPTを同一条件で比較する
- 実機向けにddq/torque制約を有効化し、`safety_margin_m`へ可視mesh–collision形状差約30mmを反映するか決める
- 中断した150/200の部分成果物を保持するか削除するか決める
