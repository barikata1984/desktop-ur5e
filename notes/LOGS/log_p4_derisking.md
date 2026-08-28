# P4 de-risking ログ

## 2026-07-14 — T1.5 roahmlab OnlineSafeSysID 調査

### 調査対象と方法

roahmlab/OnlineSafeSysID を scratchpad に clone した。
本体リポジトリは Docker ラッパーであり、実コードは 2 つのサブモジュールにある。

- `kinova_robust_control`: ハードウェア Kinova-Gen3 用のロバスト制御器とハードウェアインタフェース。
- `RAPTOR`: 軌道最適化とシステム同定の中核。励起軌道生成もここにある。

サブモジュールは `--depth 1` clone では取得されないため、RAPTOR を直接 clone して読んだ。
励起軌道最適化の実体は `RAPTOR/Examples/Kinova/SystemIdentification/ExcitingTrajectories/` にある。
論文は Zhang, Zhou, Vasudevan, "Provably-Safe, Online System Identification", arXiv:2504.21486 (2025)。

### (a) コストと ARMOUR 到達可能性制約層の分離構造

分離は実在し、しかも RAPTOR の設計として明示的である。
励起軌道最適化器 `SafePayloadExcitingTrajectoryGenerator` は Ipopt の TNLP (`public Optimizer`) を継承した単一の NLP クラスである。
コストと制約は同一 NLP の中で別クラスとして分かれている。別ソルバには分かれていない。この点は事前情報のとおり。

コスト側の実体は次のとおり。

- クラス: `EndEffectorRegressorConditionNumber` (`Costs/include|src/EndEffectorRegressorConditionNumber.cpp`)。基底は抽象クラス `Costs`。
- 中身: 回帰行列の末尾 10 列 (エンドエフェクタの慣性パラメータに対応) を SVD し、条件数の対数 `log(σ_max) − log(σ_min)` を目的関数とする。
- 勾配: 解析的。特異値の微分公式 (svd-derivative) を用い、`ridPtr_->pY_pz(i)` (回帰行列の決定変数に対する勾配) から `grad_f` を組み立てる。全体で約 60 行。
- 最適化器への接続: `set_parameters` の中で `costPtr_ = std::make_unique<EndEffectorRegressorConditionNumber>(...)` として生成され (該当ファイル 54 行目)、`eval_f`/`eval_grad_f` が `costPtr_->compute()` を呼んで `obj_value`/`grad_f` に渡す。

制約側 (ARMOUR 由来の到達可能性) の実体は次のとおり。すべて `eval_g`/`eval_jac_g` の中で構成される。

- トルク制限: `dynPtr_` (`PZDynamics`) が保持する多項式ゾノトープ `PZSparse` を決定変数 `k` で `slice` し、トルクの到達区間を得る。上下限は `TORQUE_LIMITS ± dynPtr_->torque_radii` で、到達集合の半径ぶんを絞る。これが ARMOUR の到達可能性保証の中核。
- 衝突回避: `bcaPtrs` (`BoxCollisionAvoidance`) と、`PZSparse` から得た球中心の到達区間の組み合わせ。
- 関節位置・速度制限: `trajIntervalPtr_->returnJointPositionExtremum` などが極値を返す。ここでも ultimate bound (`ultimate_bound_info.qe`/`.qde`) で制約を絞る。
- Jacobian: 全制約について解析的に与える (`eval_jac_g`)。Hessian は無効 (`enable_hessian = false`)、Ipopt は L-BFGS 近似を使う。

RAPTOR の一般的な `Optimizer` 基底には `std::vector<std::unique_ptr<Costs>> costsPtrVec_` と `std::vector<std::unique_ptr<Constraints>> constraintsPtrVec_` があり、コストと制約を差し替え可能なオブジェクトとして集約する設計になっている。
この励起軌道最適化器はその集約機構を使わず `eval_f`/`eval_g` を手書きで上書きしているが、コストが独立した `Costs` サブクラスとして差し込まれている構造は共通である。

CasADi/自動微分の使用は確認されなかった。
実装は Eigen + 独自の多項式ゾノトープ演算 (`PZSparse`) + 手書き解析勾配である。
`PZSparse` は boost multiprecision による単項式次数のハッシュ、sin/cos の Taylor 展開、区間演算を含む約 1160 行の専用コードで、`PZDynamics` が約 320 行。この点も事前情報 (Ipopt + 手書き解析微分、CasADi 未使用) と一致する。

Python バインディングは存在する (事前情報では未確認だった)。
nanobind による `SafePayloadExcitingPybindWrapper` があり、`set_obstacles`/`set_ipopt_parameters`/`set_trajectory_parameters`/`set_endeffector_inertial_parameters`/`optimize`/`analyze_solution` を公開する。
ただしコスト関数は C++ の `set_parameters` 内でハードコードされており、Python 側からコストを注入するフックはない。
つまり Python からはこの最適化器をブラックボックスとして呼べるが、コストを差し替えるには C++ を編集して再ビルドが要る。

### 「コスト関数のみ置換」スコープの成否

結論は「どちらの陣営で作業するかに依存する」。単純な yes/no ではない。

**roahmlab の C++ スタック内で作業する場合: yes。**
コストは独立した `Costs` サブクラス (`EndEffectorRegressorConditionNumber`, 約 60 行) として分離されており、A-最適性/Woodbury コストを実装した新しい `Costs` サブクラスを書き、`set_parameters` の 54 行目を差し替えれば、ARMOUR 到達可能性制約層には一切触れずにコストだけを置換できる。
決定的な追い風として、回帰行列 `ridPtr_->Y` とその決定変数勾配 `ridPtr_->pY_pz` が既に利用可能で、条件数コストの勾配実装と同程度の手間で A-最適性コストの解析勾配が書ける。
証拠: `EndEffectorRegressorConditionNumber.cpp:27-58` (回帰行列と勾配の取得〜勾配組み立て)、`SafePayloadExcitingTrajectoryGenerator.cpp:54` (コスト生成箇所)。

**我々の CasADi/acados ベースの Python NMPC に ARMOUR 制約を持ち込む場合: no。**
提案書の「コスト関数のみ置換」がもし「我々の Python NMPC のコストだけを励起指標に変え、ARMOUR の安全性はそのまま使う」という意味なら、スコープは崩れる。
崩れる原因は制約の再実装であって、コストの置換ではない。
ARMOUR 到達可能性制約は `PZSparse`/`PZDynamics` という多項式ゾノトープ演算 (約 1500 行、boost multiprecision と区間演算に依存) の上に構成されており、CasADi のシンボリック式へ書き直すのは実質的に ARMOUR の再実装に等しい。
多項式ゾノトープは依存関係を追跡した集合値の過近似であり、CasADi の点値・自動微分の式グラフに素直には写らない。

事前情報の「制約式の CasADi シンボリック書き直しが必要になり提案スコープが崩れうる」という懸念は、上記のうち後者の統合方式を選んだ場合にのみ当てはまる。
前者 (roahmlab C++ 内でコスト置換) を選べば、提案書の「コスト関数のみ置換」は文字どおり成立する。

### (b) Stage 2 統合方式 2 案の比較と工数

前提: 我々の資産は numpy/scipy/mujoco ベースの Python。ARMOUR/RAPTOR は C++ 97%、HSL (要ライセンス取得)、pinocchio、nanobind、ROS2 の Docker スタック。

**案 A: ARMOUR 到達可能性制約を CasADi シンボリックへ書き直し、我々の Python NMPC に組み込む**

- 必要作業: `PZSparse`/`PZDynamics` の多項式ゾノトープ演算 (単項式ハッシュ、sin/cos Taylor 展開、区間演算、トルク・球位置の到達集合) を CasADi 式として再実装。到達集合の勾配整合性の検証。ARMOUR の ultimate bound 理論の再現。
- 工数見積もり: 8〜16 人週以上。実質的に ARMOUR の再実装であり、正しさ (安全性保証) の検証まで含めると下限は楽観的。
- リスク: 高。多項式ゾノトープは CasADi の式グラフに素直に写らず、集合値演算の過近似の正しさを我々が再証明する必要がある。安全性保証がこの再実装の正しさに全面的に依存する。
- 我々の Python 資産との整合性: 高い (最終的に純 Python/CasADi になる)。ただしそこに至る実装コストとリスクがこの整合性の対価を上回る。

**案 B: roahmlab C++ スタック側に P4 の A-最適性コスト (Woodbury) を実装する**

- 必要作業: (1) `Costs` サブクラスとして A-最適性/Woodbury コスト + 解析勾配を C++ で実装 (`ridPtr_->Y`, `pY_pz` を再利用、条件数コストの約 60 行が雛形)。(2) `set_parameters` のコスト生成を差し替え。(3) RAPTOR + HSL + pinocchio + ARMOUR + nanobind + ROS2 の Docker スタックを構築 (HSL ライセンス取得を含む)。(4) nanobind 経由で Python から呼び、我々の実験パイプラインに接続。
- 工数見積もり: コア実装 (コスト + 勾配) 1〜2 人週。ビルド環境構築 (HSL 取得、Docker、C++ 依存の解決) 1〜3 人週。パイプライン接続 1 人週。合計 3〜6 人週。
- リスク: 中。コスト実装自体は既存コストの構造に沿うため低リスク。主リスクはビルド環境 (HSL ライセンス、C++/ROS2 依存) と、最適化器をブラックボックスとして扱うことで我々の Python 側の柔軟性が下がる点。
- 我々の Python 資産との整合性: 中。最適化器は C++ ブラックボックスとして nanobind 越しに呼ぶ。numpy/scipy/mujoco 側はデータの受け渡しに限られる。

**推奨: 案 B。**
理由は 3 点。第一に、コストが分離オブジェクトとして差し込める設計なので「コスト関数のみ置換」が C++ 内で文字どおり成立し、ARMOUR の安全性保証をそのまま (再検証なしで) 継承できる。
第二に、工数が案 A の半分以下で、最大の技術リスク (ゾノトープ演算の再実装と安全性の再証明) を負わない。
第三に、回帰行列とその勾配が既に C++ 側で利用可能なため、A-最適性コストの解析勾配実装が既存コストの雛形にほぼ乗る。
案 B の主コストは実装ではなくビルド環境 (HSL ライセンスと C++/Docker スタック) にあり、ここが Stage 2 で最初に潰すべきリスク項目である。

### メモ保存先

/home/ak/workspace/desktop-ur5e/notes/LOGS/log_p4_derisking.md

---

## 2026-07-14 — W1 完了: FIM モジュール実装と実行時間の計測

### 結論: kill criterion Q2 (実時間性) は条件付きで通過

10 Hz 再計画は達成可能。
ただし条件が付く: ソルバは CasADi 系 (自動微分)、ホライズンは 1 秒 (N=10)、warm start が前提。

| ソルバ | 構成 | N=10 warm の実行時間 | 達成周期 |
|---|---|---|---|
| CasADi + Ipopt (独立実装 A) | Woodbury + L-BFGS + max_iter=50 | p95 40 ms | 25 Hz |
| CasADi + Ipopt (独立実装 B) | 情報行列形式 + exact Hessian | p95 79 ms | 12.6 Hz |
| scipy SLSQP | 有限差分勾配、5 反復 | 515 ms | 1.9 Hz |

二つの CasADi 実装は独立に書かれ、独立に同じ結論に到達した。
W のシンボリック実装はいずれも MuJoCo 版と機械精度で一致する (最悪相対誤差 1.1e-15)。
N=20 (2 秒ホライズン) はいずれの実装でも未達 (3.9–8.8 Hz)。
cold start は N=10 でも 319 ms を要し、warm start なしでは 10 Hz に届かない。

### scipy スタックが届かない理由

律速は有限差分勾配である。
1 反復あたり n_vars+1 = 61–121 回の目的関数評価を要求する (nfev/nit ≈ 81 / 161 を実測)。
目的関数の 1 評価自体は 0.8–3.0 ms と軽いが、この倍率が掛かる。

縮退案の効き目を実測した (計画書 §7)。
ホライズン短縮 (20→10) が 4.0 倍、W_k 間引きが 2.1–3.7 倍、両者の併用で 7.1 倍。
warm start は反復あたりコストを変えず、収束反復数を 2 倍以内で減らすのみ。
これらをすべて適用しても収束求解は 100 ms に入らない (最良で 1 反復 103 ms)。
オーダーの合う手段は解析勾配 (推定 12–24 倍) だけであり、これは実質的に自動微分を意味する。

したがってソルバ選定 (計画書 §5-(vi)) は CasADi 系に確定する。
律速が 1 反復のコスト (1.2 ms) ではなく反復回数であることも判明し、反復を 1 回に固定する acados SQP_RTI が構造的に噛み合うという推奨を補強する。

### 実装上の知見 (3 件、いずれも計画書に反映済み)

**1. コストのスケーリングを誤ると最適化器が動かない。**
生の Tr(P) はデータ蓄積後に O(1e-6) まで落ち、ソルバの絶対 ftol を初期点で満たして 0 反復で終了する。
三つのエージェントが独立にこの罠を踏んだ。
log Tr(P) または Tr(P)/Tr(P_0) による正規化で O(1) にすれば解決する (単調変換なので argmin は不変)。
修正後、到達 Tr(P) が 1.5e-6 から 1.9e-8 へ約 77 倍改善した。
Tr(P) の単調減少はデータを入れれば必ず起きる現象であり、計画が効いている証拠にはならない。

**2. NMPC のコスト式に Woodbury 再帰を使ってはならない。**
P の逐次更新は 6×6 solve を鎖状に合成する深い非線形グラフを作り、exact Hessian の評価がソルブ時間の大半を占める。
等価な情報行列形式 (F_N = F_0 + Σ_k W_k^T Σ^-1 W_k を加算し、終端で 1 回だけ 10×10 solve) は加算構造でグラフが浅い。
CasADi + Ipopt、N=10、warm start で Woodbury 262 ms に対し情報行列形式 54 ms (5 倍)。
両者の Tr(P_N) の一致は相対差 3.2e-16 で確認した。
ループ側が保持する実蓄積の P_k は Woodbury のままでよい (逐次 1 サンプル更新なのでグラフ深さの問題が生じない)。
scipy 経路ではコスト評価が目的関数評価の 10% にすぎないため、どちらでも判定に影響しない。

**3. BLAS のスレッド過剰購読はソルバによって効き方が違う。**
CasADi + Ipopt では線形ソルバ (MUMPS/OpenMP) がスピンし、求解時間が最大 63 倍に膨張する。
scipy 経路では目的関数評価の行列が 6×10 と 6×6 で OpenBLAS のマルチスレッド閾値を下回るためスレッドが起きず、影響は SLSQP 内部の QP (60×60 / 120×120) に限られる (1.55–1.58 倍)。
いずれの場合も 1 スレッド固定が正しい運用である。
また、ベンチマークを並行実行すると 32 スレッドのプロセスがコアを奪い、測定が 1.5 倍悪化する。直列に走らせること。

**4. W_k 構成の内訳は予想と違った。**
計画書は MuJoCo キネマティクスが律速と見ていたが、1 サンプル 0.13–0.20 ms のうち MuJoCo は 0.042 ms (32%) にすぎず、残り 68% は rigid_body_wrench_regressor の 10 基底ループ (純 Python/numpy) である。
ベクトル化すれば 2–3 倍の余地がある。計画書 §7 に無い低コストな縮退手段として記録する。

### multiple shooting は効かない

A-最適性コストはホライズン全体を結合するため Hessian が密になり、multiple shooting の疎性が出ない。
単一シューティングの 2–4 倍遅くなる。

### T1.5 (roahmlab) の結果と Stage 2 への含意

別項 (2026-07-14 T1.5) に記載済み。
要点は、コストと ARMOUR 到達可能性制約の分離は実在し、roahmlab の C++ 内で作業するなら「コスト関数のみ置換」が成立する (3–6 人週)。
我々の Python NMPC に ARMOUR 制約を移植する案は多項式ゾノトープ演算 (約 1500 行) の再実装に等しく、8–16 人週で非推奨。

なお本 de-risking (Stage 1) で 25 Hz を出した max_iter 打ち切り運用は、制約が線形 (単一シューティング + 関節ボックス) だから途中反復でも実行可能性が保たれるという性質に依存する。
Stage 2 で ARMOUR の非線形制約を入れるとこの前提は崩れる。

### 安全制約スコープの決定 (人間との議論により確定)

Stage 2 以降の安全制約を「トルク限界 + 関節位置・速度限界」に絞り、障害物回避は扱わない。

根拠は、Gap 1 が要求する「大域的励起性と実時間安全計画の両立」の緊張がトルク限界に集約されるからである。
励起は高加速度を要求し、把持物体が重ければトルクが飽和し、追従できず実現 FIM が痩せる。
これが柱2 (励起実現性) の機構そのものである。

障害物回避は幾何的な経路計画の関心事であり、励起の質とは独立の別レイヤーに属する。
励起性との内在的なトレードオフを持たず、実験に入れれば「障害物のせいで励起できなかった」という交絡を生むだけである。
提案書 H3 の「到達可能性ベース安全制約との統合」という貢献は、トルク制約が多項式ゾノトープのスライスで構成される以上、障害物回避を落としても維持される。

WAITR (arXiv:2309.03111) のすべり制約の流用も検討したが、同論文が扱うのはトレイ上の非固定載置物体の接触力学であり、グリッパで挟持する本設定とは接触モデルが異なる。
高加速度で物体がグリッパから滑るリスクは実在するが、把持点の接触モデルを自前で定式化する必要があり、de-risking のスコープには入れない。
Stage 3 では加速度上限という実務的な形で扱う。
