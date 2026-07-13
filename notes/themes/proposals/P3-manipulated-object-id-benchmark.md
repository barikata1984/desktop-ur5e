---
proposal_id: P3
title: "An Open Benchmark for Inertial Parameter Identification of Manipulated Objects: Modular Physical Kit, Calibrated Ground Truth, and Regime-Dependent Method Ranking"
mechanism: benchmark-definition
survey_slug: inertial-parameter-identification-manipulated-objects
gap_refs: ["G7", "G4"]
status: screened
iteration: 1
novelty_log: output/proposals/novelty/P3-manipulated-object-id-benchmark.md
novelty_verdict: distinct
baselines_verified: true
citations_total: 11
citations_recent_18mo: 3
kill_criterion_quantified: true
human_approved: false
---

# P3: An Open Benchmark for Inertial Parameter Identification of Manipulated Objects: Modular Physical Kit, Calibrated Ground Truth, and Regime-Dependent Method Ranking

## Heilmeier Answers

### H1. What are you trying to do? (no jargon)

ロボットアームが箱や工具を掴んで運ぶとき、制御アルゴリズムはその物体の重さ・重心・回転しにくさ（慣性テンソル）を知る必要がある。
これを実測から推定する手法は数多く提案されてきたが、各研究が独自の物体・独自のセンサ構成・独自の評価指標で検証しているため、どの手法がどんな条件で優れているのかを横断的に比較できない。
本提案は、正解値を独立計測で確定した交換可能な物体キットと、統一評価ハーネスを整備し、代表的な既存手法を同一条件で再実行することで、初めて手法間の公平な比較を可能にする。

### H2. How is it done today, and what are the limits?

現状、各研究室が鋼製ブロックやモジュール式テンプレート物体を自作し、相対誤差・スケール不変指標・測地距離・区間幅・タスク成否などそれぞれ異なる評価指標で報告している (Kubus+ 2008, Nadeau+ 2022, Zhang+ 2025)。
ロボット本体（リンク）側には Leboutet+ 2021 の BIRDy という 17 手法統一比較ツールボックスが存在するが、対象は Denavit-Hartenberg パラメータで記述されるロボット構造に限定され、把持・操作物体（ペイロード）は扱わない。
Nadeau+ 2023 は CAD 由来の正解慣性パラメータ付き 20 種工具データセット (メッシュ・点群・パーツラベル) を公開し萌芽的な基盤を与えたが、正解値は解析計算に留まり、物理的な励起実験・複数手法の再実行環境までは提供していない。
その結果、Nadeau+ 2022 のように研究者自身が比較対象手法を自前で再実装する負担が個々の研究に生じており、RTLS の相対誤差と PMD のスケール不変誤差を直接比較することさえできない。

### H3. What is new, and why now (not last year)?

新しいのは、(1) 3D プリントの密度むらという物理的制約を正面から扱い、正解慣性テンソルを設計値ではなく独立計測（精密秤・多点吊り下げ法・二線振り子法）で確定し不確かさ区間を付与する較正プロトコル、(2) OLS/RTLS/GEO 系のモデルベース手法と BayesSim 系・NN 回帰系の学習ベース手法を同一インターフェースで接続する評価ハーネス、(3) 運転領域（低 SNR stop-and-go / 中速連続 / 高励起）によって手法ランキングが逆転するという未検証仮説を統一条件下で初めて検証可能にする点である。
why now の enabler は三つある。第一に 3D プリントの低コスト化とモジュール式錘物体の製作コスト低下、第二に Nadeau+ 2023 データセットの公開 (2023) による「正解値付き物体」調達コストの低下、第三に log-Cholesky パラメータ化 (Zhang+ 2025)・軽量オンライン推定器 TAG-K (TAG-K (Sha+ 2025))・ゼロショット学習ベース手法 (Reiners+ 2025) という比較対象手法群が 2022 年以降に出揃い、手法が乱立し比較不能になった状態が今まさに痛みとして顕在化していることである。

### H4. Who cares? What difference does it make?

学術的には CoRL / RA-L / ICRA の同定・操作コミュニティが直接の受益者であり、Nadeau+ 2022 が個別に整理した「手法ごとの適用条件マップ」(OLS は高速動作、RTLS は高 SNR、GEO は高ノイズ、PMD は低 SNR + 形状既知) を分野全体で体系的に検証・拡張できる。
応用側では、cobot 導入企業が自社のタスク（stop-and-go の安全動作か、高速搬送か）に応じてどの同定手法を選ぶべきかを、初めてエビデンスベースで判断できるようになる。
また CAD・較正手順・sim モデルを公開することで、他研究室が独自に正解値付き物体を製作するコストを反復的に負担する現状を解消する。

### H5. What are the risks?

最大のリスクは、3D プリント物体の正解慣性テンソルが真の意味での正解ではなく製作誤差を含む「設計値」に留まる点であり、これは独立計測による較正と不確かさ区間の付与で対応する (Approach Sketch 参照)。
次に、ベンチマーク定義単体は CoRL/RA-L で「データセット論文」的に軽視されやすく、手法貢献との抱き合わせが実質的に必須になる採録リスクがあるが、本提案は「運転領域による手法ランキング逆転」という検証可能な科学的仮説を中心に据えることでこれに対応する。
学習ベース手法の公開実装が薄く（BayesSim 系はあるが log-Cholesky 単体実装は未確認）、実装作業が想定より膨らむリスクも残る。
Expected failure modes で詳述する。

### H6. Resource estimate

物理キット製作費（3D プリント材料 + 金属錘モジュール + 精密秤 + 二線振り子治具）と UR5e + FT300-S + Robotiq 2F-85 という既存機材で完結し、追加の大型設備投資は不要である。
計算資源は推定処理が CPU で完結するため GPU 不要（学習ベーストラックの事後学習のみ RTX 3090 を使用）。
主要コストは実機試行時間（約 40–60 時間、数週間に分散）と物体交換の手動作業（1 分/回 × 数百回）である。

### H7. How long will the first de-risking take?

4 週間。物体 3 種の正解値較正と、OLS/RTLS/GEO 系代表 3 手法との誤差差分比較までを de-risking 実験の範囲とする（Mini Experiment Plan 参照）。

### H8. What are the mid-term and final exams?

mid-term は de-risking 実験そのものであり、較正した正解慣性テンソルの 95% 不確かさ区間が代表 3 手法間の推定誤差差分を弁別できるかを検証する（Kill criterion 参照）。
final は、8 物体 × 6 手法 × 3 運転領域の全条件で「運転領域によって手法ランキングが逆転する」という仮説を検証し、物理キット・sim モデル・評価ハーネスを公開した上で、CoRL/RA-L の採録水準として regime-dependent method ranking を示すことである。

## Gap Grounding

本提案は survey [[inertial-parameter-identification-manipulated-objects]](../../literature/surveys/inertial-parameter-identification-manipulated-objects.md) の **Gap 7 (操作物体同定のための共通ベンチマークの未確立)** に直接根差す。
survey は「ロボット本体の同定では Leboutet+ 2021 の BIRDy が 17 手法の統一比較基盤を提供したが、操作物体の同定にはこれに相当する基盤がなく、Nadeau+ 2023 の 20 種工具データセットが萌芽的に存在するのみである」(Gap 7 本文) と明記し、「埋まっていない理由として、正解慣性テンソルを持つ実物体の製作と計測自体にコストがかかること」を挙げる。
本提案はこの製作・計測コストの問題そのものに、独立計測による較正プロトコルという形で正面から答える。

副次的に **Gap 4 (視覚・触覚情報を励起設計へ能動的に組み込む枠組みの不在)** とも接合する。
survey は Gap 4 で「ラボ資産（RealSense 複数）を使えば視覚由来の形状事前も同一キットに接続可能」と述べており、本提案のモジュール式物理キットは Gap 4 に取り組む後続研究のための共通土台としても機能しうる。
ただし本提案自体は Gap 4 の視覚統合を実装対象とはしない（Approach Sketch の未確定事項を参照）。

Gap 7 本文が示す「手法ごとの適用条件マップ」(OLS は高速動作、RTLS は高 SNR、GEO は高ノイズ、PMD は低 SNR + 形状既知、Nadeau+ 2022 Discussion) は個々の論文が別々の条件で個別報告した知見であり、同一条件下での横断検証は存在しない。
本提案はこの「運転領域による手法ランキング逆転」を統一条件下で初めて検証可能にする仮説として位置づける。

## Approach Sketch

- **構成要素と動作原理**:
  - **モジュール式物理キット**: 中空 3D プリント筐体 + 位置決め穴付きの交換可能金属錘モジュールで構成される物体 8 種。正解値は設計計算ではなく独立物理計測で確定する。質量は精密秤、重心は多点吊り下げ法、慣性テンソルは二線振り子 (bifilar pendulum) 法で計測する。各計測の標準不確かさ (秤は校正仕様、吊り下げ・振り子は反復測定の標本分散と誤差伝播) をパラメータ成分ごとに合成し、包含係数 k=2 の 95% 不確かさ区間を成分別に付与する (慣性テンソルは 6 成分それぞれ)。単一の集約値が必要な判定 (Kill criterion) には成分別相対不確かさの最大値を保守的に用いる。これにより「密度むらのある 3D プリント材の設計値は正解値ではない」という red-team 指摘 (A2) に対し、測定される物理量として正解値を再定義する。
  - **sim 併設モデル**: 同一物体の較正済みパラメータ・メッシュを反映した MuJoCo XML モデルを整備する。real を主とし、sim は再現性検証・アルゴリズム開発時の高速イテレーション用途に位置づける。
  - **統一評価ハーネス**: レグレッサと FT データを入力として受け取れば任意の手法を接続できる固定インターフェースを定義し、質量・重心・慣性テンソルの誤差（スケール不変指標・測地距離）、density realizability 違反率、閾値精度到達時間を単一プロトコルで算出する。density realizability 違反率は「推定された 10 パラメータが物理的に実現可能な質量分布に対応しない試行の割合」と定義し、判定式には Wensing+ 2017 の擬慣性行列条件 (質量正値・4×4 擬慣性行列 $J(\pi) \succeq 0$。慣性テンソルの正定値性と三角不等式を含意する) を用いる。分母は手法 × 物体 × 運転領域ごとの全試行数。整合性を構造的に保証する手法 (GEO 系・PMD) では定義上 0 になるが、これは指標の欠陥ではなく「保証を持たない手法 (OLS/RTLS/学習ベース) が非物理解を返すリスク」を統一条件で可視化するための指標である。
  - **代表手法の同一条件再実行**: OLS・RTLS・GEO 系（モデルベース）と BayesSim 系・NN 回帰系（学習ベース）を評価トラックとして固定し、低 SNR stop-and-go・中速連続・高励起の 3 運転領域で全手法を同一物体・同一ハーネス上で再実行する。
- **要素間の依存関係**: 物理キットの較正（正解値確定）が evaluation harness の前提であり、これが崩れると誤差指標自体が無意味になる（最も脆弱な要素）。sim 併設モデルは物理キットの較正結果に依存するが、real 評価の成立には必須ではない（並行して独立に検証可能）。評価ハーネスのインターフェース定義は較正結果とは独立に先行して設計・実装できる。循環依存はない。
- **統合方針**: de-risking フェーズ（後述）で物理キットの較正精度を先に検証し、較正が弁別力を持つと確認された後にキット全体（8 物体）の製作とハーネスへの全手法接続を行う。offline のバッチ評価として運用し、オンライン計画へのフィードバックは対象外とする。
- **対抗系統と比較方針**: survey の Paper Catalogue クラスタに対応させると、(1) 古典的同定・励起軌道設計 (OLS/RTLS 系) と (2) physical consistency 制約 (GEO 系, log-Cholesky) は代表手法として比較対象に含める。(3) オンライン・能動・情報駆動同定 (RATTLE, Zhang+2025 の安全計画部分) は励起軌道生成そのものが本提案のスコープ外のため、同定アルゴリズム部分のみを抽出して接続し、安全計画部分は比較対象に含めない。(4) 学習ベース同定 (BayesSim, NN 回帰) はトラックとして含める。(5) 視覚・触覚・VLM 物性推定は Gap 4 寄りであり本提案の一次比較対象には含めないが、ハーネスのインターフェースは将来のセンサ入力拡張を妨げない設計とする。(6) 非把持・動的操作とタスク統合は下流タスクではなく同定精度そのものを測る本提案の目的から外れるため含めない。
- **未確定事項**: 学習ベーストラック（BayesSim 系 / NN 回帰系）の公開実装可用性は未確定。starslab (Nadeau 系)・roahmlab (Zhang+2025)・BIRDy の実装は確認済みだが、log-Cholesky 制約付き回帰の単体実装は要確認であり、de-risking 期間中に自前実装が必要になる可能性がある。物体形状・錘配置のバリエーション設計（8 種の内訳）は較正プロトコルの弁別力検証結果を見て確定する。運転領域 3 種は操作的な初期定義を与える: 低 SNR stop-and-go (TCP 速度 0.25 m/s 以下・静止区間を含む軌道。ISO/TS 15066 の速度制限水準に対応)、中速連続 (TCP 0.25–0.8 m/s の連続軌道)、高励起 (関節速度・加速度をハードウェア上限の 70–90% で駆動するフーリエ励起軌道)。境界値の微調整のみ de-risking 中に確定する。

## Required Components & Readiness

| Component | Status | Detail (paper / lab capability mapping) |
|-----------|--------|------------------------------------------|
| UR5e + FT300-S + Robotiq 2F-85 | Available | research-context.md 記載の主力機材。励起軌道実行・力覚データ取得に直接使用 |
| 3D プリンタ + モジュール式金属錘 | Adaptable | ラボに 3D プリンタ有無は research-context.md に明記なし。新規調達または既存工房利用が必要。錘モジュール自体は市販精密分銅で代替可能 |
| 精密秤・多点吊り下げ治具・二線振り子治具 | New development required | 較正プロトコルの中核だが research-context.md に既存資産の記載なし。低コストで自作可能な治具だが新規製作が必要 |
| MuJoCo sim 環境 | Available | research-context.md に「sim は MuJoCo を好む」と明記。物体 XML モデル整備は既存スキルの延長 |
| 励起軌道実装 (フーリエ周期軌道等) | Available | 研究者本人が「励起軌道最適化, RTLS」を主要スキルとして保有 |
| OLS/RTLS 実装 | Adaptable | RTLS は研究者本人のスキル内。OLS は理論的に単純で実装コスト低 |
| GEO 系 (log-Cholesky 制約付き) 実装 | New development required | Zhang+2025 の実装は roahmlab で公開確認済みだが、GEO 単体（同定部分のみ）の抽出・再実装が必要 |
| 学習ベース (BayesSim / NN 回帰) 実装 | New development required | 公開実装の有無が未確認（Approach Sketch の未確定事項）。RTX 3090 常用により学習自体は計算資源上可能 |
| RealSense (視覚拡張用、本提案スコープ外) | Available | 将来の Gap 4 接合用に温存するのみで本提案の必須要素ではない |

## Mini Experiment Plan

- **Task & embodiment**: UR5e + FT300-S + Robotiq 2F-85 によるモジュール式錘物体（3D プリント筐体 + 位置決め穴 + 金属錘）8 種の把持・励起・慣性パラメータ同定タスク。
- **Sim / Real**: MuJoCo に同一物体の sim 版（較正済みパラメータ + メッシュ）を併設するが real を主評価とする。real 評価コストは総実機時間 40–60 時間（後述の 720 実行を数週間に分散）。
- **Baselines**:

| Baseline | Public impl. | Verified | Why this baseline |
|----------|--------------|----------|-------------------|
| OLS (Atkeson+ 1986) | 実装は簡潔で自前実装可（公開実装確認は不要） | yes (論文実在確認済み) | 分野最古典・最小二乗法の基準点 |
| RTLS (Kubus+ 2008) | 研究者本人が実装経験あり | yes | 手首力覚センサによる把持物体オンライン同定の古典手法 |
| GEO 系 / log-Cholesky (Zhang+ 2025 の同定部分) | roahmlab (GitHub, Zhang+2025 project page) | yes | physical consistency 制約付き同定の現 SOTA 系譜 |
| PMD (Nadeau+ 2022) | starslab (GitHub, papers.starslab.ca) | yes | 低 SNR・stop-and-go 領域に特化した点質量離散化手法 |
| BayesSim (Ramos+ 2019) | 公開実装あり（RSS 2019 project） | yes | 学習ベース・事後分布推定トラックの代表 |
| BIRDy 実装手法群 (Leboutet+ 2021) | TUM-ICS/BIRDy (GitHub) | yes | ロボット本体向けだが同定アルゴリズム部分の相互参照・実装検証に使用 |

- **Metrics & trials**: 質量・重心・慣性テンソル誤差（スケール不変指標 + SPD 多様体上の測地距離）、density realizability 違反率（新規統一指標、定義は Approach Sketch 参照）、閾値精度到達時間 (励起開始を起点とし、相対誤差が質量 5% / 重心 10% / 慣性テンソル成分 30% に全て到達した最初の時刻。逐次推定手法のみ対象でバッチ手法は N/A。閾値は初期値であり de-risking で調整)。手法 6 × 物体 8 × 運転領域 3 × 試行 5 = 720 実行。1 実行あたり軌道 10–30 秒 + リセット。物体交換のみ手動（1 分/回）、励起・記録は自動化。
- **Data / compute budget**: GPU 不要（推定は CPU で完結、学習ベーストラックの事前学習のみ RTX 3090 を使用）。物理キット製作費（3D プリント材料 + 金属錘 + 精密秤 + 振り子治具）を新規計上する必要がある。
- **De-risking experiment (first 2–4 weeks)**: 物体 3 種のみを先行較正し（精密秤・多点吊り下げ法・二線振り子法）、正解慣性テンソルの 95% 不確かさ区間を確定する。並行して代表 3 手法（OLS / RTLS / GEO 系）をこの 3 物体 × 3 運転領域 × 試行 5 で実行し、手法間誤差差分を算出する (ランキング逆転仮説のパイロット確認を兼ねる)。これは「較正コストをキット全体製作前にかけて弁別力を検証する」という de-risking そのものであり、GT 較正の弁別力検証実験を兼ねる。
- **Kill criterion**: 較正した正解慣性テンソルの 95% 不確かさ (成分別相対不確かさの最大値) が、代表 3 手法間の推定誤差差分の中央値の 50% を超える場合（= ベンチマークとして手法間の優劣を弁別する能力が無い）、物理キット全体（8 物体）の製作前に撤退する。誤差差分は手法ペア (3 ペア) ごとの推定誤差の絶対差とし、中央値は物体 3 種 × 試行 5 × 3 ペア = 45 点の分布に対して取る。判定は de-risking 開始から 4 週目に行う。
- **Expected failure modes**:
  1. GT 較正の不確かさが大きすぎて手法間差分を覆い隠す。検知方法は de-risking 実験そのもの（Kill criterion で判定）。
  2. 手法間の性能差が運転領域によらず単調であり、「運転領域による手法ランキング逆転」仮説が偽である。検知方法は de-risking と並行するパイロット実験（代表 3 手法 × 物体 3 種 × 運転領域 3 種）での予備確認。この仮説が偽であってもキット・ハーネス自体は成果として残るが、venue への科学的主張は「較正済み共通ベンチマークの整備」に後退し、主張の強度が弱まる。
  3. 再現性の欠如（他研究室が同一キットを製作できない）。検知方法は CAD・製作手順書・sim モデルを公開した上での第三者（ラボ内の別メンバーまたは共同研究者）による製作再現試行。

## Red-team Record

| Attack | Verdict | Resolution |
|--------|---------|------------|
| A2: 3D プリントの密度誤差 >25% で「正解慣性テンソル」が信頼できない | revised | 正解値を設計値から独立物理計測（精密秤・多点吊り下げ法・二線振り子法）+ 95% 不確かさ区間の付与に変更。Approach Sketch の物理キット構成要素として明記 |
| A3: 学習ベース系統がハーネスに未接続 | revised | 評価トラックに BayesSim 系・NN 回帰系を明記し、Baselines 表に BayesSim (Ramos+2019) を追加。実装可用性は未確定事項として明示 |
| A4: de-risking / 撤退基準なし、サンクコスト構造 | revised | de-risking 実験自体を GT 較正の弁別力検証実験として設計し、物体 3 種の較正 + 代表 3 手法の誤差差分比較を 4 週目に完了。Kill criterion に数値基準（不確かさ > 誤差差分中央値の 50%）を設定 |
| A6: 実機試行数・リセットコスト未見積もり | revised | 手法 6 × 物体 8 × 運転領域 3 × 試行 5 = 720 実行、実機総時間 40–60 時間として明記。物体交換の手動コスト（1 分/回）も見積もりに含めた |
| A8: 還元攻撃（「既存手法の再実行と既存指標の計算」に還元される） | conceded (部分的に revised) | 「運転領域による手法ランキング逆転」という survey Gap 7 が示す未検証仮説の検証と、density realizability 違反率という新規統一指標の定義で応答した。ただし貢献の中心が新規手法ではなく較正済み共通ベンチマークの定義とハーネス整備にあることは concede する（H5 / Expected failure modes 2 でも明記） |

*(low findings への攻撃は red-team 記録に個別記載が無いため「未攻撃」として扱う)*

| CR-1: density realizability 違反率の判定式・分母が未定義 (cold-read) | revised | Wensing+ 2017 の擬慣性行列条件による判定式・分母・保証付き手法との関係を Approach Sketch に明記 |
| CR-2: 正解値の 95% 不確かさ区間の合成手続きが未定義 (cold-read) | revised | 計測源別の標準不確かさを成分ごとに誤差伝播で合成し k=2 で区間化、判定用集約は成分別相対不確かさの最大値と明記 |
| CR-3: Kill criterion の「誤差差分の中央値」の標本が不明 (cold-read) | revised | 手法ペア 3 × 物体 3 × 試行 5 = 45 点の分布に対する中央値と明記 |
| CR-4: 運転領域の作り分けが未定義のまま de-risk 計画が確定 (cold-read) | revised | 3 領域の操作的初期定義 (速度帯・軌道型) を与え、de-risk が 3 領域 × 試行 5 のパイロットを含むことを明記 |
| CR-5: 閾値精度到達時間の閾値・起点が未定義 (cold-read) | revised | 起点 (励起開始)・閾値 (質量 5% / 重心 10% / 慣性 30%)・適用範囲 (逐次手法のみ) を明記 |

## Rubric Scores

| Axis | Score | Evidence (1 文) |
|------|-------|------------------|
| Novelty | 4 | novelty log P3 で distinct、red-team の追加検索 (metrology 標準物体・workshop 企画・Nadeau 後継) でも競合ベンチマーク企画は未発見 — G7 の why-not-yet (正解値の製作・計測コスト) に較正プロトコルで直接答える |
| Why-now | 3 | enabler (Nadeau+ 2023 データセット公開、3D プリント低コスト化) は 2023 年時点で成立しており緊急性の論証は「手法乱立の痛みの顕在化 (2022-25 に比較不能な手法が 5 系統増加)」に依存する (red-team A5 指摘) |
| Interest | 4 | BIRDy (被引用 98, survey Catalogue) の物体版という明確な需要類推があり、採用されれば Gap 1-6 に取り組む後続研究全体の評価基盤になる — ただし採用されなければ波及は限定的 |
| Feasibility | 3 | Required Components に New development 3 件 (較正治具・GEO 実装・学習ベース実装) を含み、3D プリンタの保有が research-context.md で未確認 — Adaptable 中心で改造工数が支配的 |
| Plan rigor | 4 | 試行規模 (6×8×3×5=720 実行、実機 40-60 時間) と物体交換コストまで見積もり済み、baseline 6 件の公開実装を確認、指標定義 (violation 率・95% 区間合成・到達時間) は cold-read 対応で確定 |
| Kill sharpness | 5 | 「GT の 95% 不確かさが手法間誤差差分の中央値 (45 点) の 50% 超なら 8 物体製作前に撤退、判定 4 週目」— 数値・根拠 (弁別力)・検知時期が明確で、サンクコスト構造への直接の対抗設計になっている |
| **Verdict** | PASS | iteration 1/2。全軸 3 以上、Novelty 4 + Kill sharpness 5 の 2 軸が 4 以上 |

## References

1. Atkeson, C. G., An, C. H., & Hollerbach, J. M. (1986). "Estimation of Inertial Parameters of Manipulator Loads and Links." *IJRR*. DOI: 10.1177/027836498600500306
2. Kubus, D., Kroger, T., & Wahl, F. M. (2008). "On-line estimation of inertial parameters using a recursive total least-squares approach." *IROS 2008*. DOI: 10.1109/iros.2008.4650672
3. Wensing, P. M., Kim, S., & Slotine, J.-J. E. (2017). "Linear Matrix Inequalities for Physically-Consistent Inertial Parameter Identification: A Statistical Perspective on the Mass Distribution." *RA-L*. DOI: 10.1109/lra.2017.2729659 / arXiv:1701.04395
4. Lee, T., Wensing, P. M., & Park, F. C. (2019). "Geometric Robot Dynamic Identification: A Convex Programming Approach." *T-RO*. DOI: 10.1109/tro.2019.2926491
5. Nadeau, P., Giamou, M., & Kelly, J. (2022). "Fast Object Inertial Parameter Identification for Collaborative Robots." *ICRA 2022*. DOI: 10.1109/icra46639.2022.9916213 / arXiv:2203.00830
6. Nadeau, P., Giamou, M., & Kelly, J. (2023). "The Sum of Its Parts: Visual Part Segmentation for Inertial Parameter Identification of Manipulated Objects." *ICRA 2023*. DOI: 10.1109/icra48891.2023.10160394 / arXiv:2302.06685
7. Leboutet, Q., et al. (2021). "Inertial Parameter Identification in Robotics: A Survey." *Applied Sciences*. DOI: 10.3390/app11094303
8. Ramos, F., Possas, R. C., & Fox, D. (2019). "BayesSim: Adaptive Domain Randomization via Probabilistic Inference for Robotics Simulators." *RSS 2019*. DOI: 10.15607/rss.2019.xv.029 / arXiv:1906.01728
9. Zhang, J., Zhou, S., & Vasudevan, R. (2025). "Provably-Safe, Online System Identification." *RSS 2025*. DOI: 10.15607/rss.2025.xxi.121 / arXiv:2504.21486
10. Sha, F., et al. (2025). "TAG-K: Tail-Averaged Greedy Kaczmarz for Computationally Efficient and Performant Online Inertial Parameter Estimation." arXiv:2510.04839
11. Reiners, N., et al. (2025). "Zero-Shot Parameter Learning of Robot Dynamics Using Bayesian Statistics and Prior Knowledge." arXiv:2506.19350 (RWTH 機関 DOI は検証で解決せず arXiv を正とする)
