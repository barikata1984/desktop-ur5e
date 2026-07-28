# 2026-07-28 excitation working-set diagnosis

## Topic
payload workspace・collision・EE velocityをscalarの最悪値1個ではなくactive working-setとして扱い、制約の無次元化、feasible start、best-feasible incumbentまで実装・検証する。正式条件で効果を確認し、期待どおりの可行解改善が得られなかった場合は保存データから原因を特定する。

## History
前回はq/dq/ddqを全サンプルの`LinearConstraint`へ変更した一方、payload workspace・collision・EE velocityは最悪値1個を返すscalar制約のままだった。次の改修を「Phase 2」と呼び始めたが、Phaseの範囲をユーザーと共有していなかったため、以後は未定義のPhase名ではなくactive working-set、無次元化、feasible start、incumbentという機能名で進捗を表すことにした。

active working-setは、1回のSLSQP実行中には制約行の意味を固定し、短いinner solveの終了後に全候補を再走査して行を交換する外側ループとして設計した。workspaceは時刻・payload表面点・箱の面、collisionは時刻・geom pair、EE velocityは時刻を安定したキーとし、違反中または境界近傍の複数行を選ぶ。既定上限はworkspace 36行、collision 48行、EE velocity 24行、更新間隔は10 SLSQP iterationとした。各familyの物理余裕はworkspace/collisionを0.01m、EE velocityを0.05m/sで割って無次元化し、q/dq/ddqの`LinearConstraint`も関節ごとの許容幅で無次元化した。

`working_set.py`を追加し、`workspace.py`と`collision.py`には全候補の余裕配列を返すAPIを追加した。

`optimizer.py`にはhome軌道からランダム提案へ伸ばした線分上で可行点を探すfeasible startを実装した。collision余裕が線分上で厳密な内部値を作れない場合があったため、指定した2% bufferを作れなければ全制約0以上の最大点へfallbackするようにした。

さらに、SLSQPのcallback点を全制約で検証し、途中で得た最良の可行解をsolver返却点と別に保持するbest-feasible incumbentを追加した。CLI・YAML・結果serializationにも3機能のflagを追加し、既存実験を変えないためdefaultはfalseのままとした。

小規模最適化ではactive working-set、無次元化、feasible start、incumbentを同時に有効化し、複数制約行の受け渡し、可行開始点生成、可行incumbent更新、不可行なsolver終点より可行incumbentを返すことを確認した。合成回帰テストでは途中点`x=0.5`を保存し、solver終点`x=2.0`を返さないことを確認した。`pixi run python -m pytest -q tests/identification`は157 passed, 12 skipped、対象10ファイルのRuffと`git diff --check`も通過した。この時点で確認できたのは各機構の作動であり、正式条件で可行性と条件数が同時改善することまでは未確認だった。

正式条件はnh=5、base frequency=0.1Hz、duration=10s、100Hz、seed=42、Fourier bounds無効、1 restart、50 iteration、`n_workers=1`、dq=1.5708rad/s、ddq=3.1416rad/s²、EE speed=0.25m/s、payload workspace/collision有効で実行した。active working-set、feasible start、incumbentを有効化し、成果物を`results/excitation/20260727_154808_formal_working_set/`へ保存した。起動時に`--output`と`--trajectory-output`を両方明示したため`run_dir=None`となり、iteration JSONLが無効になった。標準出力にもper-iteration表示はなく、W&Bも無効だったため、実行中の進捗を観測できなかった。ただし50 callback点の`x`と条件数は最終`result.json`内の`restart_history.iter_logs`に残った。

正式実行は3773.2秒、3383 function evaluationsで50 iterationを使い切り、solver status 9 `Iteration limit reached`となった。SLSQP終点は条件数1.4503まで改善したが、workspace −180.969mm、collision −707.242mm、EE velocity −0.708031m/sで不可行だった。50 callback点はすべて全制約では不可行で、incumbent更新はiteration 0のfeasible startだけだった。そのため返却結果は条件数23.4963、workspace +21.388mm、collision 0mm、EE velocityほぼ0mm/sの開始点となった。feasible startとincumbentは危険な終点を防いだが、active working-setで制約を守りながら条件数を改善する目的は達成できなかった。

原因調査では、先に次の競合仮説を立て、保存済み50点を再走査した。

- working-setが真の最悪時刻・面・geom pairを取り逃している
- active行を選べていても、10 iterationのinner SLSQPがその行を満たせない
- 無次元化の符号・尺度、キーと制約行の対応、cache状態が誤っている
- feasible startが内部余裕を持たず、初回stepで可行領域を離れている
- collision入力自体に非連続または偽の境界値がある
- race、依存関係、環境差、資源枯渇が結果を変えている

50点で全候補と各epochのactive行を再評価すると、workspaceのactive行は42/50、collisionは46/50、EE velocityは50/50 iterationで負だった。最悪行をworking-setに含めた回数もworkspace 22/50、collision 21/50、EE velocity 28/50に留まったが、取り逃した行だけが違反した回数はworkspace 8、collision 4、EE velocity 0だった。

iteration 20、30、40、50の更新直後には3 familyの真の最悪行をactive setへ取り込めていたにもかかわらず、次のinner solve終了時にもactive行が負だった。したがって選択数の不足は副次要因であり、主因はactive行自体を満たせないinner solveと、その不可行終点を無条件で次の`current_x`へ渡す外側ループだと切り分けた。10 iterationごとに新しい`minimize`を開始するためSLSQP内部状態も毎回失われ、失敗点をrejectまたは可行側へprojectする処理はなかった。

開始点の再走査ではworkspace正規化余裕2.1388に対しcollision 0、EE velocity `2.92e-8`で、指定した2%の内部余裕を作れていなかった。collisionは298,298候補中545行、30 geom pair・415時刻でexact zeroとなり、初期active 48行のうち45行がzeroだった。EE velocityも11連続時刻が正規化余裕0.02以下だった。collisionのzeroによりfeasible startが全family共通でtarget 0へfallbackし、EE velocityまで境界上から開始していた。

collision zeroの数値的性質を調べるため、開始点の係数1個をSLSQP既定相当の`1.49e-8`だけ摂動した。545 zero行中516行が正規化値0.1超、230行が10超へ跳び、最大は0mから約0.300mへ変化した。開始時active行の有限差分Jacobian行ノルムはworkspace 64–185、EE velocity 34–59に対しcollision `1.7e8–1.5e10`だった。

代表pairを同一姿勢で直接比較すると、native CCDは0m、legacy CCDは0.030–0.300mを返し、微小摂動後もlegacy値は連続だった。この現象は既知対策済みのbox-boxだけでなく、gripper内部リンク同士とgripper–table/work-surface pairでも再現した。

よってnative CCDの偽zeroと不連続な有限差分JacobianがSLSQPの局所線形化を壊し、最初の大stepとactive制約違反を誘発したことを根本原因と確定した。

無次元値を物理単位へ戻すとsolver終点のworkspace −0.180969m、collision −0.707242m、EE velocity −0.708031m/sが保存値と一致し、符号・尺度誤りは除外した。更新点でactiveキーと全候補argminが一致すること、独立に再構築したmodel/cacheで50点を再現できることから、キー対応とcache破損も除外した。`n_workers=1`なのでraceはなく、資源消費は63分の実行時間を説明するが不可行化は説明しない。

一方、active制約関数が選択行だけを計算せず、有限差分評価ごとに1001時刻×298 pairの全collision候補を走査していることが長時間化の直接要因だと確認した。

以上から、solver交換やworking-set個数調整の前に、native CCD偽zeroの除去、失敗・active不可行なinner solve終点のrejectまたはfeasibility restoration、family別feasible-start bufferが必要である。active working-setの全候補走査もouter update時だけに限定し、正式条件再実行ではper-iterationログを必ず有効化する必要がある。これらの修正は本セッションでは実施していない。

## Decisions
- active working-setはinner SLSQP中に行を差し替えず、固定行の短いsolveと全候補再走査による外側更新に分ける — ユーザー確認済み
- feasible startとbest-feasible incumbentを実装し、不可行なsolver返却点より途中の可行解を優先する — ユーザー確認済み
- 正式条件で可行解改善が得られなかったため、現実装を成功扱いせず保存データで原因調査する — ユーザー確認済み
- 未定義のPhase名を進捗表現に使わず、機能名と検証範囲を明示する — ユーザー確認済み

## Changes
- `src/ur5e_sim/identification/working_set.py`: active候補の選択、hysteresis、無次元化、固定vector制約、全候補scan
- `src/ur5e_sim/identification/workspace.py`: payload workspace全時刻・表面点・面の余裕配列とEE velocity全時刻余裕
- `src/ur5e_sim/identification/collision.py`: monitor pair公開、pair別・trajectory別clearance配列
- `src/ur5e_sim/identification/optimizer.py`: joint制約無次元化、feasible start、working-set外側ループ、best-feasible incumbent、診断履歴
- `src/ur5e_sim/identification/io.py`, `src/ur5e_sim/identification/__init__.py`, `scripts/optimize_trajectory.py`, `configs/identification_default.yaml`: 設定・serialization・CLI接続
- `tests/identification/test_identification_working_set.py`, `tests/identification/test_identification_optimizer.py`: working-set、feasible start、incumbentの単体・小規模最適化・回帰テスト
- 成果物: `results/excitation/20260727_154808_formal_working_set/result.json`、`trajectory.json`、`run.log`
- 検証: `pixi run python -m pytest -q tests/identification` → 157 passed, 12 skipped、対象10ファイルのRuffと`git diff --check`通過
- コミット: `d1d3810` (`fix(identification): use signed geometry collision clearances`)、`37ef0f1` (`feat(identification): harden excitation trajectory optimization`)

## Open Items
- native CCDがbox-box以外でも返す偽`0.0`を解消し、保存姿勢と微小摂動を使ったpair距離連続性テストを追加する
- inner SLSQPが失敗またはactive制約違反なら終点をrejectし、last-feasibleへの復帰、線分projection、またはfeasibility restorationを行う
- feasible startのbuffer/fallbackをfamily別にし、collisionの構造的zeroでworkspace・EE velocityの内部余裕まで失わないようにする
- active制約評価では選択した時刻・面・pairだけを計算し、全候補scanをouter update時だけに限定する
- 明示的なoutput pathでもper-iteration JSONLを保存し、標準出力にも低頻度の進捗を出す
- 上記修正後、同じ1 restart・50 iteration条件でworkspace/collision/EE velocity余裕、step、active切替、incumbent更新を再比較する
