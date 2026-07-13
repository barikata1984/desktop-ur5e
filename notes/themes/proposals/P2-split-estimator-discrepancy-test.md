---
proposal_id: P2
title: "Split-Estimator Discrepancy Testing: Metrology-Grade Uncertainty Inflation for Inertial Parameter Identification under Systematic Errors"
mechanism: cross-domain-transfer
survey_slug: inertial-parameter-identification-manipulated-objects
gap_refs: ["G3"]
status: screened
iteration: 2
novelty_log: output/proposals/novelty/P2-split-estimator-discrepancy-test.md
novelty_verdict: distinct
baselines_verified: true
citations_total: 11
citations_recent_18mo: 3
kill_criterion_quantified: true
human_approved: false
---

# P2: Split-Estimator Discrepancy Testing: Metrology-Grade Uncertainty Inflation for Inertial Parameter Identification under Systematic Errors

## Heilmeier Answers

### H1. What are you trying to do? (no jargon)

ロボットが物体を把持して動かし、その動きから物体の重さ・重心・慣性テンソルを推定する。この推定には運動学誤差や関節の柔軟性など、ランダムでない「系統的なズレ」が混ざるが、現在の手法はこのズレを検出できず、算出される信頼区間 (「この値の何パーセント以内に真値がある」という区間) を過信させてしまう。
本提案は、ロボットの動かし方 (速度帯・姿勢・振動数帯) を変えて複数回推定を行い、それらの推定値同士がどれだけ食い違うかを測ることで系統誤差の存在を検出し、その食い違いの大きさに応じて信頼区間を保守的に広げる方法を作る。
食い違いが無ければ区間は狭いまま、食い違いが大きければ区間を広げるという、状況に応じた保守性を持つ不確かさ評価を実現する。

### H2. How is it done today, and what are the limits?

現在の主流手法 (OLS/RTLS などの Errors-in-Variables (EIV) モデルに基づく推定) は、観測ノイズがランダムであるという前提のもとで信頼区間を計算する。
[[papers/Swevers-TRA1997-OptimalExcitation/optimal-robot-excitation-and-identification|Swevers+ 1997]] は運動学誤差・スティクション・バックラッシュ・伝達系柔軟性による推定バイアスのため、共分散行列がもはやパラメータ不確かさの妥当な指標ではなく、推定パラメータが 3σ 範囲に収まらないことを明記している。
[[papers/Kubus-IROS2008-Recursive_Total_Least-Squares/on-line-estimation-of-inertial-parameters-using-a-recursive-total-least-squares-approach|Kubus+ 2008]] は、設計時に条件数最小化で選んだ励起軌道の条件数 (7.72) と、実センサ信号で測った実効条件数 (23.23) の大きな乖離を報告しており、励起設計そのものが系統誤差に脆弱であることを示す。
最新の保証付きアプローチである [[papers/Zhang-arXiv2025-ProvablySafe/provably-safe-online-system-identification|Zhang+ 2025]] も、ノイズがトルク計測に支配されるという仮定と前進オイラー積分によるデータ生成の仮定が真のダイナミクスの近似に留まることを Limitations に挙げており、系統誤差そのものへの対処は与えていない。
このように系統誤差は統計的枠組み (MLE / CRLB / FIM) の前提そのものを破るため、既存の理論資産が使えず、誤差源ごとの個別モデル化 (運動学補正等) しか対処手段が無いというのが現状である ([[literature/surveys/inertial-parameter-identification-manipulated-objects|survey]] Gap 3)。

### H3. What is new, and why now (not last year)?

本提案が持ち込む解法は、慣性同定分野の外部にある二つの理論系譜の交点にある。

一つ目は計量経済学・システム同定分野の EIV 理論である。Markovsky, Kukush & Van Huffel 2006 は、回帰行列側 (説明変数側) のノイズ分散比が未知だと EIV モデルのパラメータが原理的に識別不能になるという問題を扱い、観測集合を性質の異なる部分集合にクラスタリングして部分集合間の推定量を比較することで識別可能にする一般理論を確立した。
二つ目は計量学 (metrology) の実験室間比較 (interlaboratory comparison) の系譜である。Birge 1932 は複数の部分推定値の内的不確かさ (各部分推定値自身の分散) と外的不確かさ (部分推定値間のばらつき) の比 (Birge ratio) が 1 から乖離することを不整合の signature とし、乖離量に応じて公称不確かさをスケーリングする方法を与えた。この系譜は DerSimonian & Laird 1986 のランダム効果メタアナリシスや Vangel & Rukhin 1999 の実験室間比較の異分散モデルへと発展し、Bodnar & Elster 2014 は単純な Birge 比補正が不確かさを過小評価する場合があることを指摘し補正法を与えている。

本提案の新規性は、この二系統を単純に貼り合わせることではなく、慣性同定特有の障害を解いてこの二系統を接続する点にある。計量学の実験室間比較では、どのラボがどのデータを測るかは系統誤差の原因 (機材個体差など) とは無関係にランダムに割り付けられる。これに対し、慣性同定で観測集合を分割できる自然な軸 (速度帯・負荷姿勢・励起周波数帯という「運動条件」) は、系統誤差の原因 (運動学誤差は姿勢に、柔軟性は周波数帯に、量子化誤差は速度帯に、それぞれ強く依存する) と本質的に交絡している。ラボ間比較のランダム割付けに相当する保証が無いため、Birge 比を単純に運動条件分割へ適用しても、乖離が系統誤差によるものかサンプル数不足のノイズによるものかを区別できない。本提案はこの交絡を、励起軌道設計 (本ラボが直接保有するスキル) によって逆に利用する。運動条件間の異質性を意図的に大きく設計する (例えば速度帯を大きく変えることで量子化誤差の寄与を強調する) ことで、乖離のパターンから誤差源を粗く帰属させることまでを狙う。

why-now は二つある。第一に、Markovsky, Kukush & Van Huffel 2006 のクラスタリングによる識別理論はロボット慣性同定への適用例が (novelty ログの 7 系統の検索で) 発見されておらず、既存サーベイの Gap 3 が指摘する「系統誤差下の不確かさ理論資産の不在」を埋める具体的な移植元として、この理論の存在自体がこれまで見落とされてきた。第二に、Sha+ 2025 (TAG-K) のような計算効率的なオンライン推定器の登場により、運動条件ごとに複数の部分推定量を実時間で維持するというオーバーヘッドが実用的になっている。また運用制約下の逐次実験計画 (Hu+ 2025) が整備され、分割励起を運用制約と両立させる設計部品も揃った。

なお本ラボは「蓄積型オンライン励振」という内部テーマを別途検討している (実測から蓄積した Fisher 情報行列を NMPC の計画コストに戻し、A-最適性の漸化式で励起を非 myopic 化する)。このテーマはランダム誤差下で FIM が妥当な情報量の指標であるという前提に立ち、その前提のもとで情報蓄積を計画へ戻すことを主眼とする。本提案は逆に、その前提 (FIM が妥当な指標であるという前提) が崩れているかどうかを検出する。両者は独立に成立し、事後的には本提案が検出したインフレ係数を蓄積型テーマの共分散監視に供給する相補的な関係になりうる (詳細は Approach Sketch の対抗系統と比較方針を参照)。

### H4. Who cares? What difference does it make?

学術的には、慣性同定を含む励起軌道設計・オンライン推定コミュニティ (CoRL / RA-L / ICRA 読者) に対し、系統誤差下でも意味のある区間推定を与える枠組みを提供する。特に [[papers/Albee-RAL2022-RATTLE/the-rattle-motion-planning-algorithm-for-robust-online-parametric-model-improvement-with-on-orbit-validation|Albee+ 2022 (RATTLE)]] の CovarWeight や [[papers/Zhang-arXiv2025-ProvablySafe/provably-safe-online-system-identification|Zhang+ 2025]] の安全計画のように、共分散や区間推定を安全制約に直結させる後続研究群にとって、その入力となる不確かさ指標自体の信頼性を底上げする意義がある。
応用側では、系統誤差を明示的に検出できない不確かさ指標は、実際には保証されていない安全マージンで運用されるリスクを生む。系統誤差の signature を検出して区間を保守的に補正する手法は、この隠れたリスクを顕在化させ、安全計画の前提を実態に合わせる。

### H5. What are the risks?

最大のリスクは Expected failure modes に挙げる 3 点 (分割間乖離がサンプル数不足のノイズに支配される、運動条件と誤差源の交絡が一意でなく誤差帰属が曖昧になる、実機の系統誤差が小さすぎて手法の出番がない) である。加えて、novelty ログが指摘する通り、候補が前提とする「GIVE (Generalized Instrumental Variable Estimation)」的な枠組みがロボット慣性同定文献内でどう使われているかは未検証であり、本提案では GIVE への依存を避け EIV クラスタリング識別の一般理論に議論を限定する。

### H6. Resource estimate

de-risking は MuJoCo sim (CPU 主体、RTX 3090 不要) で完結し、系統誤差 4 水準 × 分割方式 3 種 × シード 20 の格子探索が計算資源の中心となる。実機検証は UR5e + FT300-S + 把持物体 3 種で、データ収集は数時間規模。新規ハードウェアや追加機材は不要 (Required Components & Readiness 参照)。

### H7. How long will the first de-risking take?

2–4 週間。sim 上で運動条件分割 + Birge 型インフレ係数が公称共分散よりカバレッジを改善するかを最小構成で検証する (Mini Experiment Plan の De-risking experiment を参照)。

### H8. What are the mid-term and final exams?

mid-term は de-risking 実験そのもので、kill criterion (系統誤差注入 sim の中水準でカバレッジ 85% 未満、または区間幅が Zhang 2025 系の保証区間の 3 倍超なら撤退) の判定を 4 週目に行う。
final exam は、sim のカバレッジ率格子評価が目標 95% に到達し、かつ実機での自然系統誤差検出が定性的に確認できることであり、CoRL / RA-L 水準では「公称共分散に対する実カバレッジの改善」と「baseline (単一推定量、RTLS、保証付き区間推定、TAG-K) との区間幅・検出力の比較」を示すことが採録水準の目安になる。

## Gap Grounding

本提案は [[literature/surveys/inertial-parameter-identification-manipulated-objects|survey]] の **Gap 3: 系統誤差下での不確かさ定量化** に直接根差す。
survey は Foundation 7 (ノイズ処理の系譜) がいずれもランダム誤差を前提としていることを指摘したうえで、Gap 3 として「モデル化誤差 (系統誤差) が存在する条件下で信頼できる不確かさ指標を与える枠組みは確立していない」と明記し、その根拠として [[papers/Swevers-TRA1997-OptimalExcitation/optimal-robot-excitation-and-identification|Swevers+ 1997]] の 3σ 非収束の自認、[[papers/Kubus-IROS2008-Recursive_Total_Least-Squares/on-line-estimation-of-inertial-parameters-using-a-recursive-total-least-squares-approach|Kubus+ 2008]] の条件数乖離 (7.72 対 23.23)、[[papers/Zhang-arXiv2025-ProvablySafe/provably-safe-online-system-identification|Zhang+ 2025]] の Limitations (ノイズがトルク計測に支配されるという仮定・前進オイラー積分の近似) を挙げている (survey 111–119 行)。
survey はこの gap の enabler として「保証付き区間推定 (Zhang+ 2025 の摂動解析) / EIV・TLS 理論 (Markovsky & Van Huffel 2007)」を挙げつつ「enabler がやや薄い gap」と付記している。本提案はこの enabler の薄さを、計量学の実験室間比較系譜 (Birge 1932 系譜) という survey には無い理論資産を追加移植することで補う。

なお本 gap は内部テーマ「蓄積型オンライン励振」が部分的にカバーする Gap 1・Gap 3 の一部 (柱2: 追従誤差の系統的欠損の補填) と近接領域にあるが、gap_inventory.md が要求する直交性は H3 で論証した通り、前提 (FIM の妥当性) を検証する側と、前提が成り立つ場合の情報蓄積を扱う側という役割分担で満たされる。

## Approach Sketch

- **構成要素と動作原理**:
  1. **運動条件分割励起**: 励起軌道を速度帯・負荷姿勢・励起周波数帯という 3 軸で複数の部分集合に分けて実行する。各部分集合は単独でも励起性の数値基準 (回帰行列の条件数 $\kappa(F_i) \le \kappa_{\max}$。初期値 $\kappa_{\max}=100$、de-risk で確定) を満たすよう設計する。分割数 $k$ を増やすほど各部分集合のデータ量が減り推定共分散が悪化するため、sim 格子に $k \in \{2,3,4\}$ を含め、カバレッジ率と区間幅の Pareto で分割数を評価する。
  2. **分割一致推定量**: 部分集合 $i$ ごとに EIV モデル (RTLS 等) で慣性パラメータの推定量 $\hat\theta_i$ とその共分散推定 $\hat\Sigma_i$ の組を独立に得る。「比較可能」とは、分割間のサンプル数・信号特性の差を各分割の $\hat\Sigma_i$ で標準化して吸収することを指す (推定器自体は既存 RTLS を流用するが、分割ごとの共分散推定と標準化が追加処理となる)。
  3. **乖離検定**: Markovsky, Kukush & Van Huffel 2006 のクラスタリング識別理論に基づき、部分集合間の乖離を検定する。帰無仮説は「系統誤差なし (乖離は内的不確かさで説明可能)」で、検定統計量は共分散加重平均 $\bar\theta$ まわりの $\chi^2 = \sum_i (\hat\theta_i-\bar\theta)^\top \hat\Sigma_i^{-1} (\hat\theta_i-\bar\theta)$ (分割数 $k$、パラメータ次元 $p$ に対し自由度 $(k-1)p$)。Birge 比はこの統計量を自由度で割った比であり、$\chi^2$ 分位点で棄却域を定める。有限サンプルで共分散推定自体が不正確な場合の過大棄却は、誤差ゼロ条件の sim で校正した補正 (Bodnar & Elster 2014 型) で抑える。
  4. **インフレ係数への変換**: 乖離が有意な場合に公称共分散をスケーリングして保守的な信頼区間を構成する。初期設計は「パラメータ成分ごとの Birge 比 (1 を超える場合のみ) を分散の倍率とし、有限サンプル補正は Bodnar & Elster 2014 の方式を採用する」。乗法スケーリングの代替として、超過分散を加法的に推定する DerSimonian & Laird 1986 型ランダム効果分散を対抗インフレ形式として同じ sim 格子で比較し、選択基準はカバレッジ率と区間幅の Pareto 優越とする (de-risk 実験で確定)。ベクトル値パラメータには成分ごとに係数を適用する。

- **要素間の依存関係**: 1 (分割励起) は 2 (分割推定) の前提だが、分割励起の設計自体は励起軌道最適化スキルのみで独立に検証可能 (単独部分集合の条件数評価で確認できる)。2 は 3 (乖離検定) の入力を作るが、2 自体は既存の RTLS 実装をそのまま流用でき新規性を要しない。3 と 4 は本提案の中核であり、3 が乖離を検出できなければ 4 は動作しない (乖離検定の感度が全体のボトルネック)。循環依存は無い。分割励起の設計 (1) が乖離検定 (3) の結果を前提とすることはなく、一方向のパイプラインである。

- **統合方針**: オフラインでの区間推定の後処理として実装する (励起軌道自体はオンライン計画でもオフライン設計でもよく、本提案はどちらにも独立に適用できる)。設計則としては「運動条件分割の軸をどう選ぶか」を励起軌道設計段階で確定し、適応則としては「乖離が検出されたときにどの誤差源に帰属させるか」を分割パターンから推定する。

- **対抗系統と比較方針**:
  - 単一推定量 + 公称共分散系統 (OLS/WLS, [[papers/Swevers-TRA1997-OptimalExcitation/optimal-robot-excitation-and-identification|Swevers+ 1997]] 系譜): 比較に含める。本提案が改善しようとする対象そのものであり baseline の基準点。
  - EIV/RTLS 系統 ([[papers/Kubus-IROS2008-Recursive_Total_Least-Squares/on-line-estimation-of-inertial-parameters-using-a-recursive-total-least-squares-approach|Kubus+ 2008]]): 比較に含める。本提案の分割推定量の内部で使う推定器そのものでもあり、単一推定量運用時との対比対象。
  - 保証付き区間推定系統 ([[papers/Zhang-arXiv2025-ProvablySafe/provably-safe-online-system-identification|Zhang+ 2025]] の摂動解析): 比較に含める。区間幅の kill criterion の基準として直接使用する。この系統はランダム誤差の有界性を仮定した保証であり、系統誤差への頑健性を主張しない点が本提案との差異。
  - 軽量オンライン推定器系統 (Sha+ 2025, TAG-K): 比較に含める。red-team A3 で baseline 欠落を指摘され追加した系統。TAG-K はロバスト性・計算効率を主眼とするが、系統誤差の検出・区間インフレは扱わない。分割推定量の内部推定器としても代替候補になりうる。
  - 触覚探索・視覚ベースの物性推定系統 ([[papers/Wang-IROS2020-SwingBot/swingbot-learning-physical-features-from-in-hand-tactile-exploration-for-dynamic-swing-up-manipulation|Wang+ 2020]] 等): 比較に含めない。理由は、これらは推定値そのものの精度向上を目指す系統であり、本提案が扱う「不確かさ指標の信頼性」という問いのスコープ外であるため。

- **未確定事項**: (1) 運動条件分割の軸 (速度帯・姿勢・周波数帯) をどう具体的に離散化するか (境界の決め方) は de-risk 実験で確定する。(2) 乖離検定の閾値 (何をもって「有意」とするか) は sim のカバレッジ率格子評価の結果を見て決める。(3) 誤差源帰属 (どの分割パターンがどの誤差源を示唆するか) の対応表は sim の格子実験で経験的に構築する必要があり、理論的な一意性は保証されていない。帰属の主張範囲は「単独注入の混同行列で識別精度が確認できた主要因の特定」までに限定する — これは Expected failure mode (2) と直結する未確定点。

## Required Components & Readiness

| Component | Status | Detail (paper / lab capability mapping) |
|-----------|--------|------------------------------------------|
| 励起軌道設計 (運動条件別の分割生成) | Available | research-context.md: 励起軌道最適化スキル保有。Swevers 1997 型のフーリエ級数設計をラボで実装済み |
| RTLS 推定器 | Available | research-context.md: RTLS 実装経験あり。Kubus+ 2008 のオンライン推定を流用 |
| UR5e + FT300-S 実機 | Available | research-context.md: UR5e ×1、FT300-S 力覚センサ保有。追加機材不要 |
| 把持物体 3 種 (正解値較正) | Adaptable | 精密秤 + 吊り下げ法による較正が必要 (新規計測作業だが機材は保有) |
| MuJoCo 系統誤差注入 sim (運動学パラメータ摂動・関節柔軟性・エンコーダ量子化・FT バイアスドリフト) | New development required | 既存 MuJoCo 環境へのパラメトリックな誤差注入機構の実装が必要。sim 自体は保有スキル (MuJoCo 使用実績あり) |
| Birge 比 / DerSimonian-Laird 型インフレ係数計算 | New development required | 計量学系譜の数式をロボット慣性同定の分割推定量に適用する実装。理論部品は文献にあるが移植コードは新規 |
| TAG-K baseline 実装 | Adaptable | Sha+ 2025 は arXiv 掲載 (2510.04839)。公開実装の有無は未確認、論文記述からの再実装が必要な可能性 |

## Mini Experiment Plan

- **Task & embodiment**: UR5e + FT300-S、把持物体 3 種 (正解慣性値は精密秤 + 吊り下げ法で較正)。
- **Sim / Real**: de-risk は MuJoCo sim で実施し、系統誤差 (運動学パラメータ摂動・関節柔軟性・エンコーダ量子化・FT バイアスドリフト) をパラメトリックに注入できる環境を新規構築する。実機 UR5e は誤差注入を行わず、sim 通過後に「自然に存在する系統誤差」の検出を実証する段階でのみ使用する。
- **Baselines**:

| Baseline | Public impl. | Verified | Why this baseline |
|----------|--------------|----------|-------------------|
| 単一推定量 + 公称共分散 (OLS/WLS, Swevers 1997 系) | 汎用実装多数 (repo 特定なし) | yes (novelty ログ) | 本提案が改善対象とする現状手法そのもの |
| RTLS (Kubus+ 2008) | 論文内実装記述あり、公開 repo 未確認 | yes (novelty ログ、既知サーベイ収録) | EIV モデルの標準 baseline。分割推定量の内部推定器としても使用 |
| 保証付き区間推定 (Zhang+ 2025 の摂動解析) | arXiv 2504.21486、実装公開状況未確認 | yes (survey hub 論文) | 区間幅の kill criterion 基準。ランダム誤差限定の保証との対比 |
| TAG-K (Sha+ 2025) | arXiv 2510.04839、公開実装未確認 | yes (survey Paper Catalogue #10) | 計算効率的なオンライン推定器系統。red-team A3 により追加 |

- **Metrics & trials**: 区間の実カバレッジ率 (目標 95%)、区間幅、系統誤差検出力 (AUC)。sim 格子は系統誤差 4 水準 (無・小・中・大) × 分割方式 3 種 (速度帯・姿勢・周波数帯) × シード 20 で実施する。
- **Data / compute budget**: sim 主体で GPU 不要 (CPU で完結)。実機データ収集は数時間規模で追加ハードウェア調達は不要。
- **De-risking experiment (first 2–4 weeks)**: MuJoCo sim で「運動条件分割 + Birge 型インフレ係数」が公称共分散よりもカバレッジを改善するかを最小構成 (誤差水準・分割方式を絞った小格子) で検証する。
- **Kill criterion**: 系統誤差注入 sim (中水準) で、提案区間の実カバレッジが 85% 未満 (目標 95%)、または区間幅が Zhang 2025 系の保証区間の 3 倍を超える場合は撤退する。判定は de-risking 4 週目に行う。
- **Expected failure modes**:
  1. 分割間乖離が系統誤差でなく分割あたりのサンプル数不足によるノイズに支配される — 誤差ゼロ条件での偽陽性率を最初に測ることで検知する。
  2. 運動条件と誤差源の交絡設計が一意でなく、誤差帰属が曖昧になる — sim で誤差源を単独注入したときの乖離パターン (分割軸 3 種 × 成分ごとの Birge 比のベクトル) を特徴量とし、単独誤差源の分類精度 (混同行列) で分離可能性を定量評価することで検知する。複数誤差源の同時存在下では主要因の粗い帰属に主張を限定し、完全な分解は主張しない (未確定事項参照)。
  3. 実機の系統誤差が手法の検出限界に対して小さすぎ、手法の出番がない — 実機での分割間乖離を予備測定することで検知する。

## Red-team Record

iteration 2 (改訂上限)。iteration 1 の red-team 攻撃とリーダー裁定を以下に記録する。

| Attack | Verdict | Resolution |
|--------|---------|------------|
| A1(high): 計量学の interlaboratory calibration に核心機構の先行がある可能性 | revised | 計量学系譜 (Birge 1932, Bodnar & Elster 2014, DerSimonian & Laird 1986, Vangel & Rukhin 1999) を移植元として明示的に引用し、mechanism を cross-domain-transfer として再定位した。移植の非自明な障害を「ラボ間分割はランダム化されるが、運動条件分割は系統誤差と交絡する。この交絡を励起軌道設計で意図的に制御し、乖離から誤差源への帰属を可能にする設計」として明確化し (H3, Approach Sketch 構成要素 1)、Birge 比の単純適用でないことを示した |
| A1(medium): 内部テーマ (蓄積型オンライン励振) との関係未論証 | revised | H3 末尾と Gap Grounding 末尾で直交性を明記。蓄積型テーマは「ランダム誤差下での情報蓄積を計画に戻す」(FIM の妥当性を前提とする)、本提案は「その前提の破れを検出する」側であり、両者は補完関係になりうると論じた |
| A2(high): UR5e に系統誤差を制御注入する実験系が無い | revised | 系統誤差の制御注入は MuJoCo sim (運動学パラメータ摂動・関節柔軟性・エンコーダ量子化・FT バイアスドリフト) で実施する方針に変更。実機 UR5e は自然に存在する系統誤差の検出のみを担当し、追加機材は不要とした (Mini Experiment Plan Sim/Real) |
| A3(high): TAG-K が baseline から欠落 | revised | Sha+ 2025, TAG-K (arXiv 2510.04839) を baseline 表に追加し、比較方針にも系統として明記した |
| A6(high): カバレッジ率検証プロトコルの欠落 | revised | カバレッジ率検証を Mini Experiment Plan の中核に据え、系統誤差 4 水準 × 分割方式 3 種 × シード 20 の sim 格子で実カバレッジを測定するプロトコルを明記した |
| A5(low): why-now の先行優位が弱い | conceded (部分的) | 先行優位は「励起軌道設計スキルにより条件間異質性を意図的に生成できる」点と、内部の蓄積型テーマとの相補性に限定されることを認めた。誇張はしていない |

| CR-1: 分割推定量の「比較可能性」が未定義 (cold-read) | revised | $(\hat\theta_i, \hat\Sigma_i)$ の組と共分散標準化として定義を本文に追加 (Approach Sketch 構成要素 2) |
| CR-2: 乖離検定の検定量・棄却域が未定義 (cold-read) | revised | $\chi^2$ 統計量・自由度・棄却域・有限サンプル補正を明記 (構成要素 3) |
| CR-3: 励起性基準と分割数トレードオフの評価軸が未規定 (cold-read) | revised | $\kappa_{\max}=100$ の初期基準と $k \in \{2,3,4\}$ の Pareto 評価を明記 (構成要素 1) |
| CR-4: 3 種のインフレ形式の関係・選択基準が不明 (cold-read) | revised | 初期設計 (成分ごと Birge 比 + Bodnar-Elster 補正) と対抗形式 (DerSimonian-Laird)、選択基準 (カバレッジ×区間幅の Pareto) を明記 (構成要素 4) |
| CR-5: 誤差源帰属の分離可能性の検証手続きが未定義 (cold-read) | revised | 単独注入の混同行列による分離可能性評価と、主張範囲の限定 (主要因の粗い帰属まで) を明記 (Expected failure modes 2, 未確定事項) |

## Rubric Scores

| Axis | Score | Evidence (1 文) |
|------|-------|------------------|
| Novelty | 4 | novelty log P2 で distinct、追加で researcher 検証により Birge ratio / interlaboratory 系譜のロボット慣性同定への適用が 3 クエリで未発見 — 移植自体が未実施で、交絡設計 (運動条件×誤差源) が新規貢献点 |
| Why-now | 3 | enabler (TAG-K 2025 の軽量推定器, Hu 2025 の制約付き逐次実験計画) はあるが、移植元理論は古典であり「なぜ昨年でないか」への必然性は相対的に弱い (red-team A5 を部分 concede) |
| Interest | 4 | survey Gap 3 は Swevers/Kubus/Zhang の 3 hub が独立に認める不確かさ指標の信頼性問題であり、Zhang 系安全計画・RATTLE 系 CovarWeight の入力の信頼性を底上げする波及がある |
| Feasibility | 4 | Required Components: Available 3 / Adaptable 2 / New development 2 (sim 誤差注入・インフレ係数実装、いずれも小規模)。de-risk は CPU の MuJoCo sim で完結し実機は既存機材のみ |
| Plan rigor | 4 | カバレッジ検証格子 (誤差 4 水準 × 分割 3 方式 × シード 20)、baseline 4 系統実在確認済み、検定統計量・自由度・補正まで cold-read 対応で確定 |
| Kill sharpness | 4 | 「中水準の系統誤差注入 sim でカバレッジ 85% 未満 (目標 95%) または区間幅が Zhang 2025 系保証区間の 3 倍超なら撤退、判定 4 週目」— 閾値が baseline (Zhang 系) に接地 |
| **Verdict** | PASS | iteration 2/2 (上限)。全軸 3 以上、Novelty/Feasibility/Kill sharpness の 3 軸が 4 |

## References

1. Birge, R. T. (1932). "The Calculation of Errors by the Method of Least Squares." *Physical Review*, 40(2), 207–227. DOI: [10.1103/PhysRev.40.207](https://doi.org/10.1103/PhysRev.40.207)
2. Bodnar, O., & Elster, C. (2014). "On the adjustment of inconsistent data using the Birge ratio." *Metrologia*, 51(5), 516–521. DOI: [10.1088/0026-1394/51/5/516](https://doi.org/10.1088/0026-1394/51/5/516)
3. DerSimonian, R., & Laird, N. (1986). "Meta-analysis in clinical trials." *Controlled Clinical Trials*, 7(3), 177–188. DOI: [10.1016/0197-2456(86)90046-2](https://doi.org/10.1016/0197-2456(86)90046-2)
4. Vangel, M. G., & Rukhin, A. L. (1999). "Maximum Likelihood Analysis for Heteroscedastic One-Way Random Effects ANOVA in Interlaboratory Studies." *Biometrics*, 55(1), 129–136. DOI: [10.1111/j.0006-341x.1999.00129.x](https://doi.org/10.1111/j.0006-341x.1999.00129.x)
5. Markovsky, I., Kukush, A., & Van Huffel, S. (2006). "On errors-in-variables estimation with unknown noise variance ratio." *IFAC Proceedings Volumes*, 39(1), 172–177. DOI: [10.3182/20060329-3-au-2901.00021](https://doi.org/10.3182/20060329-3-au-2901.00021)
6. Swevers, J., Ganseman, C., Tükel, D. B., de Schutter, J., & Van Brussel, H. (1997). "Optimal robot excitation and identification." *IEEE Transactions on Robotics and Automation*, 13(5). DOI: [10.1109/70.631234](https://doi.org/10.1109/70.631234) [[papers/Swevers-TRA1997-OptimalExcitation/optimal-robot-excitation-and-identification|deep read]]
7. Kubus, D., Kroger, T., & Wahl, F. M. (2008). "On-line estimation of inertial parameters using a recursive total least-squares approach." *IROS 2008*. DOI: [10.1109/iros.2008.4650672](https://doi.org/10.1109/iros.2008.4650672) [[papers/Kubus-IROS2008-Recursive_Total_Least-Squares/on-line-estimation-of-inertial-parameters-using-a-recursive-total-least-squares-approach|deep read]]
8. Zhang, T., Zhou, T., & Vasudevan, R. (2025). "Provably-Safe, Online System Identification." *RSS 2025*. DOI: [10.15607/rss.2025.xxi.121](https://doi.org/10.15607/rss.2025.xxi.121) | [arXiv:2504.21486](https://arxiv.org/abs/2504.21486) [[papers/Zhang-arXiv2025-ProvablySafe/provably-safe-online-system-identification|deep read]]
9. Sha, S., Bhakta, A., Jiang, Z., Qiu, K., Mahajan, I., et al. (2025). "TAG-K: Tail-Averaged Greedy Kaczmarz for Computationally Efficient and Performant Online Inertial Parameter Estimation." arXiv: [2510.04839](https://arxiv.org/abs/2510.04839)
10. Albee, K., et al. (2022). "The RATTLE Motion Planning Algorithm for Robust Online Parametric Model Improvement with On-Orbit Validation." *IEEE Robotics and Automation Letters*. DOI: [10.1109/LRA.2022.3196957](https://doi.org/10.1109/LRA.2022.3196957) | [arXiv:2203.01547](https://arxiv.org/abs/2203.01547) [[papers/Albee-RAL2022-RATTLE/the-rattle-motion-planning-algorithm-for-robust-online-parametric-model-improvement-with-on-orbit-validation|deep read]]
11. Hu, J., Zachariah, D., Wigren, T., & Stoica, P. (2025). "Adaptive Experiment Design for Nonlinear System Identification with Operational Constraints." *IEEE Signal Processing Letters*. DOI: [10.1109/lsp.2025.3639512](https://doi.org/10.1109/lsp.2025.3639512) | [arXiv:2502.20941](https://arxiv.org/abs/2502.20941)
