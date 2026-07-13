---
proposal_id: P1
title: "Visual-Uncertainty-Guided Excitation: Converting 3DGS Reconstruction Uncertainty into Inertial Identification Priority"
mechanism: enabler-driven
survey_slug: inertial-parameter-identification-manipulated-objects
gap_refs: ["G4"]
status: screened
iteration: 1
novelty_log: output/proposals/novelty/P1-visual-uncertainty-guided-excitation.md
novelty_verdict: distinct
baselines_verified: true
citations_total: 10
citations_recent_18mo: 5
kill_criterion_quantified: true
human_approved: false
---

# P1: Visual-Uncertainty-Guided Excitation: Converting 3DGS Reconstruction Uncertainty into Inertial Identification Priority

## Heilmeier Answers

### H1. What are you trying to do? (no jargon)

ロボットが物体を把持する前に、その物体を複数視点から見て 3D 形状を再構成する。
この再構成には「どこがよく見えていて、どこが見えにくいか」という不確実性の情報が付随する。
本提案は、この視覚的な不確実性を使って、把持後にロボットが物体をどう振り回せば質量分布を最も効率よく測定できるかを事前に決める。

### H2. How is it done today, and what are the limits?

現状、物体の質量分布 (慣性パラメータ) を同定する励起軌道の設計は、視覚情報を使わずに力学的な指標 (Fisher 情報行列や条件数) のみで最適化される ([[papers/Swevers-TRA1997-OptimalExcitation/optimal-robot-excitation-and-identification|Swevers+ 1997]], Wilson+ 2015)。
視覚を使う数少ない例である [[papers/Nadeau-ICRA2023-SumOfItsParts/the-sum-of-its-parts-visual-part-segmentation-for-inertial-parameter-identification-of-manipulated-objects|Nadeau+ 2023]] の Homogeneous Part Segmentation (HPS) は、視覚によるパーツ分割で未知パラメータ数そのものを減らし励起への依存を下げる。
しかしこの手法は視覚を「励起の代替」として一方向に使うのみで、視覚が持つ再構成の不確実性の大小を励起軌道の設計に戻す経路を持たない。
その結果、対称物体でパーツ質量が拘束されずゼロに縮退する失敗モードが Nadeau+ 2023 で報告されている ([[/home/ak/workspace/realtime_excitation/output/gap_inventory.md|gap inventory G4]])。

### H3. What is new, and why now (not last year)?

新しいのは、3D Gaussian Splatting (3DGS) の再構成不確実性を Shannon 相互情報量として定量化する GauSS-MI (2025) の手法を、視点選択ではなく力学的励起軌道の目的関数 (FIM の重み行列) に転用する点である。
これが今可能になったのは、(1) 3DGS の再構成不確実性を情報量として扱う手法が 2025 年に確立し (GauSS-MI)、(2) 視覚的パーツ構造の不確実性が力学的な同定可能性 (レグレッサの縮退方向) を規定するという実証が Nadeau+ 2023 によって既に与えられているためである。
両者を接続する研究は survey の Concept Matrix 上、visual-tactile-sensing と excitation-design の交差が空欄であることに対応して存在しない。

### H4. Who cares? What difference does it make?

学術的には CoRL / RA-L / ICRA の同定・能動知覚コミュニティに向く。
GauSS-MI や Next Best Sense (2025) の著者コミュニティは視覚不確実性の定量化を視点選択にしか使っておらず、力学的パラメータ同定への接続は新しい応用先を開く。
応用側では、対称物体や質量分布が視覚的に読み取りにくい物体 (工具、家電部品) を扱う協働ロボットにおいて、少ない励起動作回数で全慣性パラメータを取得できることは、cobot の安全規格が課す速度制限下での同定効率に直結する。

### H5. What are the risks?

最大のリスクは、視覚的再構成不確実性とレグレッサの縮退方向の間に実際には強い相関がなく、視覚由来の重み付けが力学的な効果を持たない可能性である。
次点のリスクは、3DGS のパーツ分割が実物体 (特に均質な色・テクスチャの工具) で不安定になり、パーツ候補への不確実性の射影自体が破綻することである。
三点目は、特定パーツ方向の感度を上げるように FIM を重み付けすることで、他パラメータ方向の励起が犠牲になり、慣性テンソル全体としての推定精度が悪化する可能性である。
これら 3 点は Mini Experiment Plan の Expected failure modes に対応する。

### H6. Resource estimate

De-risking は MuJoCo sim のみで完結し、追加の GPU 予算は不要である (既存 RTX 3090 常用環境で十分)。
実機フェーズでは 3DGS 再構成 (把持前 1 回、オフライン) に RTX 3090 を数分~数十分単位で占有するのみであり、時分割共有環境でも問題にならない。
新規開発が必要なのは 3DGS の再構成不確実性からパーツ候補への射影パイプラインであり (Required Components 参照)、これが Feasibility 上の主要なコスト項目である。

### H7. How long will the first de-risking take?

Mini Experiment Plan の de-risking 実験は 2–4 週間を想定する。
sim 環境で「視覚パーツ由来の縮退方向を狙う重み付き FIM 励起」対「一様 FIM 励起」の比較を行い、4 週目に kill criterion で判定する。

### H8. What are the mid-term and final exams?

Mid-term (de-risk) は、sim で重み付き励起が一様 FIM 励起に対し慣性テンソルの縮退方向成分の推定標準偏差を物体 5 種の中央値で 30% 以上縮小できるかどうかである (Kill criterion 参照)。
Final exam は、de-risk 通過後の実機評価で、パーツ構造が明確な工具様物体 5 種 (対称物体を含む) において、4 種類の baseline (一様 FIM 最適励起、条件数最適励起、HPS 視覚のみ、ランダム軌道) に対し、慣性テンソル推定誤差 (特に縮退方向成分) で優位を示すことである。
これが CoRL / RA-L 水準の採録に必要な実証規模となる。

## Gap Grounding

本提案は [[/home/ak/workspace/realtime_excitation/literature/surveys/inertial-parameter-identification-manipulated-objects.md#Gap 4|survey の Gap 4]] (視覚・触覚情報を励起設計へ能動的に組み込む枠組みの不在) に根差す。
Gap 4 の記述によれば、Concept Matrix 上 visual-tactile-sensing と excitation-design の交差は空欄であり、既存の視覚活用は Nadeau+ 2023 の「励起への依存を減らす」一方向、Wang+ 2020 (SwingBot) の触覚探索は行動自体が固定の開ループに留まる。
gap inventory の記述もこれを引き継ぎ、Nadeau+ 2022 の future work「形状・姿勢・慣性の不確実性を考慮して同定中の動作をガイドする」がこの gap をほぼ名指ししていること、Nadeau+ 2023 の対称物体でのパーツ質量縮退が視覚由来構造の可観測性規定の具体例であることを根拠として挙げている。
survey の enabler candidates は「3DGS / NeRF による高速・高精度な形状再構成 (2023–24)」「HPS (Nadeau+ 2023) による視覚→未知数削減の実証」「VLM 物性事前」を挙げるが、本提案はさらに GauSS-MI (2025) の Shannon 相互情報量による再構成不確実性定量化を第三の enabler として加える。
これは novelty ログの why-now 記述とも整合する。

## Approach Sketch

- **構成要素と動作原理**:
  (1) **3DGS 形状再構成と不確実性マップ**: 把持前に複数視点から RealSense で撮影し 3DGS で物体形状を再構成する。GauSS-MI の Shannon 相互情報量定式化に倣い、各ガウス要素・各表面領域の再構成不確実性 (視点網羅度に依存する共分散) を算出する。
  (2) **パーツ候補分割と不確実性の射影**: 再構成済み 3DGS をパーツ候補に分割し (色・幾何的連結性によるセグメンテーション)、各パーツ候補に不確実性マップを集約する。これにより「どのパーツの形状・質量分布が視覚的に不確かか」を数値化する。
  (3) **FIM 重み行列の修正**: パラメータ化は HPS (Nadeau+ 2023) に倣い、未知数をパーツ質量ベクトル (パーツ数次元) とする。このとき**縮退方向**は次の 2 通りで機械的に算出できる: (i) パーツ重心配置行列の特異値分解による共面性の定量化 (最小特異値が小さいほど共面に近く、対応する右特異ベクトルが縮退方向。Nadeau+ 2023 のランク解析の流用)、(ii) 一様最適励起下の FIM $F_0$ の最小固有値群に対応する固有ベクトルが張る部分空間。パーツ $j$ の視覚的不確実性は再構成分散をパーツ内で集約したスカラー $u_j$ とし、対応するパーツ質量列に対角重み $w_j = 1 + \alpha\, u_j / \bar{u}$ を与える ($\alpha$ は de-risk 実験で掃引する設計パラメータ)。目的関数は重み付き D-最適性 $\log\det(W^{1/2} F W^{1/2})$ ($W = \mathrm{diag}(w_j)$) とする。
  (4) **励起軌道最適化**: 修正済み重み付き FIM を目的関数として、把持後の励起軌道をオフラインで最適化する (Swevers+ 1997 のフーリエ級数パラメータ化を踏襲)。
- **要素間の依存関係**: (1) は独立に検証可能 (GauSS-MI の手法をそのまま適用し不確実性マップの妥当性を単体で確認できる)。(2) は (1) の出力を前提とするが、パーツ分割自体は 3DGS 再構成のみに依存し力学測定を必要としないため (1)→(2) は単方向依存であり循環しない。(3)(4) は (2) のパーツ不確実性を入力とする単方向依存である。実測後に不確実性マップを更新する双方向ループは本提案のスコープに含めない (下記スコープ限定を参照) ため、循環依存は生じない。
- **統合方針**: 本提案は「把持前の一回の視覚再構成 → 励起軌道の初期設計」という offline 設計則に限定する。3DGS 再構成は把持前に 1 回のみ実行し (実時間制約なし)、その出力から励起軌道を一括最適化して把持後に実行する。実測後に視覚不確実性マップを事後更新し再度励起を修正する双方向オンラインループは、本提案のスコープ外とする。ラボ内部で検討済みの蓄積型オンライン励振テーマ (実測 FIM を NMPC の計画コストへ Woodbury 漸化式で戻す) との統合は将来課題であり、本提案のスコープには含めない。両者は情報源 (視覚 vs 実測力学データ) と更新タイミング (把持前 1 回 vs 把持後逐次) が直交するため、制御構造上の重複はない。
- **対抗系統と比較方針**: survey の Concept Matrix クラスタに沿うと、(a) excitation-design 単独系統 (Swevers+ 1997 の周期励起、Wilson+ 2015 の FIM 最大化) は比較対象に含める。視覚情報を一切使わない基準として励起性能の下限を確認する。(b) visual-tactile-sensing 単独系統 (HPS = Nadeau+ 2023) も比較対象に含める。視覚を「励起代替」として使う既存路線に対し、本提案が「励起強化」として使う設計の優位性を直接比較できる。(c) 情報理論的実験計画の一般形として、Learning What Matters (arXiv:2605.12084, 2026) が Fisher 情報行列の固有空間分析により識別可能パラメータ部分空間を特定し探索目標を絞り込む枠組みを提示している。これは「不確実性を情報量として計画に戻す」という抽象度で本提案と共通するが、対象が探索目標選択であり視覚的再構成不確実性への接続は未確認である。したがって直接の baseline ではなく、比較の位置づけを明確にするための対抗系統として言及に留め、Mini Experiment Plan の baseline には含めない。(d) 3DGS 不確実性 × 能動探索系統 (GauSS-MI, Next Best Sense) は視点選択が対象であり本提案の励起軌道設計とは出力の型が異なるため baseline には含めないが、(1) の不確実性定量化手法の直接の依拠元として引用する。
- **未確定事項**: パーツ候補分割の具体的アルゴリズム (色ベースか幾何連結性ベースか、あるいは両者の併用か) は de-risk 実験で確定する。FIM 重み行列の重み付けを対角成分のみに限定するか、パーツ間の相関を含む非対角成分まで拡張するかも未確定。マルチビュー観測のカメラ構成 (外部固定 vs 手先スキャン) はいずれを標準とするか、sim de-risk の結果を見て人間と議論したい。

## Required Components & Readiness

| Component | Status | Detail (paper / lab capability mapping) |
|-----------|--------|------------------------------------------|
| 3DGS 形状再構成パイプライン | Available | 研究者本人が NeRF/3DGS スキルを保持 (research-context.md)。RealSense D435/D455 複数台がラボにあり撮影自体は既存資産で可能 |
| GauSS-MI 型の再構成不確実性定量化 (Shannon 相互情報量) | Adaptable | GauSS-MI (RSS 2025) は視点選択用途で実装・実証済みだが、パーツ候補への射影という用途は本提案独自であり、不確実性マップの出力形式を候補分割向けに変換する実装が必要 |
| 3DGS → パーツ候補分割 | New development required | novelty ログでも自己申告済みの実装工数項目。既存研究に直接使えるパーツ分割手法はなく (HPS はマルチビュー RGB からの分割であり 3DGS 再構成後のガウス要素分割ではない)、新規実装が必要 |
| 慣性レグレッサの縮退方向特定と FIM 重み修正 | Adaptable | 研究者本人が励起軌道最適化 (FIM) スキルを保持。HPS のパーツ質量縮退の知見を重み行列修正則に翻訳する部分が新規設計要素 |
| 励起軌道最適化 (フーリエ級数 + 重み付き D-最適性) | Available | Swevers+ 1997 の標準的枠組みを踏襲。研究者本人のスキルセットに直結 |
| UR5e + FT300-S + RealSense 実機統合 | Available | research-context.md の機材構成そのもの。GELLO テレオペ経由のデータ取得基盤も既存 |
| MuJoCo sim (視覚不確実性のパラメトリック注入) | Adaptable | MuJoCo 自体は Available だが、パーツ表面の再構成分散を sim 内でパラメトリックに注入する仕組みは新規実装が必要 |

## Mini Experiment Plan

- **Task & embodiment**: UR5e + FT300-S + RealSense。物体はパーツ構造が明確な工具様物体 5 種 (対称構造を持つ物体 2 種を含む) を用い、把持前の一回の視覚再構成から励起軌道を設計し、把持後に励起軌道を実行して慣性パラメータを同定する。
- **Sim / Real**: de-risk は MuJoCo sim で行う。視覚的不確実性は実際に 3DGS を回さず、パーツごとの集約不確実性 $u_j$ を対数一様レンジから直接サンプルして注入する (パーツ表面点群への等方ガウス摂動の分散として実装)。これは 2 段階検証の第 1 段であり、**sim で検証するのは「不確実性の大きいパーツに励起を重み付けする則の力学的効果」のみ**である。実世界の 3DGS 不確実性が注入分布とどう対応するか (視覚的不確実性と縮退方向の実相関) は、de-risk 通過後の real フェーズ冒頭で GauSS-MI 由来の $u_j$ を実測して検証する第 2 段の課題として切り分ける。real 評価では 3DGS 再構成 (把持前 1 回、オフライン、実時間制約なし) と実機励起軌道実行のフルパイプラインを検証する。
- **Baselines**:

| Baseline | Public impl. | Verified | Why this baseline |
|----------|--------------|----------|-------------------|
| 一様 FIM 最適励起 (Wilson+ 2015 系) | 論文記載のみ、公開実装未確認 | yes (survey hub 論文として存在確認済み) | 視覚情報を使わない励起性能の下限を与える |
| 条件数最適励起 (Swevers+ 1997 / Zhang+ 2025 系) | Zhang+ 2025 は [project page](https://roahmlab.github.io/OnlineSafeSysID/) あり | yes (survey hub、novelty ログで実在確認済み) | 決定論的基準による古典的励起設計との比較 |
| HPS 視覚のみ (Nadeau+ 2023) | [project page](https://papers.starslab.ca/part-segmentation-for-inertial-identification/) あり | yes (survey hub、novelty ログで実在確認済み) | 「視覚を励起代替として使う」既存路線との直接比較。HPS は励起軌道を出力しないため、原著の運用どおり「HPS 分割 + stop-and-go 標準軌道」の構成で走らせ、到達精度を本提案 (視覚を励起強化に使う) と比較する。橋渡し実装は不要 |
| ランダム軌道 | 実装コストなし (自明な baseline) | yes | 励起設計そのものの効果を検証する下限 |

- **Metrics & trials**: 慣性テンソル推定誤差を全体誤差と縮退方向成分誤差の両方で評価する。縮退方向成分は、物体ごとに Approach Sketch (3) の手続きで算出した自身の縮退部分空間へ推定誤差ベクトルを射影した成分と定義する。物体間の集約は「一様 FIM 励起に対する縮退方向成分の推定標準偏差の相対改善率」(無次元) で行い、物体 5 種の中央値を取る (物体ごとに縮退方向が異なっても改善率は比較可能)。物体 5 種 × ノイズシード 10 の paired comparison (同一物体・同一ノイズシードで手法間を比較し分散を抑える)。
- **Data / compute budget**: sim de-risk は MuJoCo のみで GPU 負荷は小さく、RTX 3090 の空き時間帯で完結する。実機フェーズでは 3DGS 再構成は物体 1 個あたり数分~数十分 (把持前 1 回のみ、実時間制約なし) を要するが、これは把持後の励起軌道実行とは時間的に分離されているため RTX 3090 の時分割共有と衝突しない。
- **De-risking experiment (first 2–4 weeks)**: sim で「視覚パーツ由来の縮退方向を狙う重み付き FIM 励起」対「一様 FIM 励起」を比較する。
- **Kill criterion**: sim de-risk で、重み付き励起が一様 FIM 励起に対し慣性テンソルの縮退方向成分の推定標準偏差を物体 5 種の中央値で 30% 以上縮小できなければ撤退する。判定は de-risk 開始から 4 週目に行う。
- **Expected failure modes**:
  (1) 視覚的再構成不確実性とレグレッサ縮退方向の相関が弱い。sim では注入した $u_j$ と縮退方向の関係しか測れないため、実世界の相関の早期検知は real フェーズ冒頭に GauSS-MI 由来の $u_j$ と縮退方向の相関係数を測定する専用ステップを置くことで行う (sim de-risk では重み付け則の力学的効果のみを判定する)。
  (2) 3DGS パーツ分割が実物体で不安定になる。検知は分割結果の再現性テスト (同一物体を異なる視点系列で複数回再構成し分割一致度を測定) で行う。
  (3) 特定パーツ方向への重み付けが励起の他方向を犠牲にし、慣性テンソル全体の誤差が悪化する。検知は de-risk 実験で全パラメータ誤差 (縮退方向成分だけでなく質量・重心を含む全 10 パラメータ) を同時監視することで行う。

## Red-team Record

| Attack | Verdict | Resolution |
|--------|---------|------------|
| A1 (medium): 実測後に視覚不確実性マップを事後更新する双方向ループが、ラボ内部の既存テーマ (蓄積型オンライン励振) と制御構造レベルで重複する | revised | スコープを「把持前の一回の視覚再構成 → 励起軌道の初期設計」に限定し、双方向オンラインループを未確定事項から除外して明示的にスコープ外とした。Approach Sketch の統合方針節に、情報源 (視覚 vs 実測力学データ) と更新タイミング (把持前 1 回 vs 把持後逐次) が直交する旨を明記した |
| A2 (medium): 双方向ループの 3DGS 再計算が RTX 3090 時分割共有で実時間破綻するリスク | revised | 3DGS 再構成を把持前 1 回のみ (オフライン、実時間制約なし) に限定し、Data / compute budget に把持後の励起軌道実行と時間的に分離されている旨を明記した |
| A1/A3 (low): QOED 系統 (情報理論的実験計画の一般形、arXiv:2605.12084 "Learning What Matters") の未反映 | revised | Approach Sketch の対抗系統と比較方針節に (c) として追加した。Fisher 情報行列の固有空間分析による識別可能部分空間の特定という抽象度は本提案と共通するが、視覚的再構成不確実性への接続が未確認であるため直接の baseline には含めず対抗系統としての言及に留めた |
| A2 (low): 3DGS → パーツ分割変換の実装工数 | revised | Required Components で "New development required" と正直に分類し、既存研究に直接転用できる手法がないことを明記した |
| A6 (low): マルチビュー観測のカメラ構成・衝突が未定義 | revised | Mini Experiment Plan には反映せず、Approach Sketch の未確定事項に「外部固定 RealSense D435 複数 + 手先 D455 スキャン軌道 (事前定義・衝突フリー) の二案」を明記し、de-risk 結果を見て人間と議論する論点とした |
| A4 (kill criterion の数値根拠) | 未攻撃 (本提案書で新規定義) | red-team ではこの項目への攻撃記録はない。本提案書で「縮退方向成分の推定標準偏差 30% 縮小、判定 4 週目」を新規に数値定義した |

| CR-1: 「縮退方向成分」の定義・物体間比較の方法が未定義 (cold-read) | revised | 縮退方向の算出手続き (パーツ重心配置行列の SVD / 一様励起 FIM の最小固有空間) を Approach Sketch (3) に、物体間集約 (相対改善率の中央値) を Metrics に明記 |
| CR-2: 視覚不確実性 → FIM 重みの変換式が未定義 (cold-read) | revised | パーツ集約不確実性 $u_j$ → 対角重み $w_j = 1+\alpha u_j/\bar u$ → 重み付き D-最適性 $\log\det(W^{1/2}FW^{1/2})$ の写像を明記 ($\alpha$ は de-risk で掃引) |
| CR-3: sim 注入不確実性と実 3DGS 不確実性の対応が未定義 (cold-read) | revised | 2 段階検証 (sim = 重み付け則の力学的効果のみ / real 冒頭 = GauSS-MI 由来 $u_j$ と縮退方向の実相関測定) として切り分けを明記 |
| CR-4: パーツ分割 → 共面性判定 → 重み規則の接続が不明 (cold-read) | revised | 共面性の定量化 (重心配置行列の最小特異値) と重み対象列の特定手続きを Approach Sketch (3) に明記 |
| CR-5: HPS baseline の運用形態が不明 (cold-read) | revised | 「HPS 分割 + stop-and-go 標準軌道 (原著の運用どおり)、橋渡し実装不要」を Baselines 表に明記 |

## Rubric Scores

| Axis | Score | Evidence (1 文) |
|------|-------|------------------|
| Novelty | 4 | novelty log P1: 最近接 5 本 (Phys2Real, GauSS-MI, Next Best Sense 等) との差分が「視覚不確実性→FIM 重み」という接続様式の method レベルで確認され distinct、ただし log 自身が差分の生命線は接続様式の具体性と付記 |
| Why-now | 4 | GauSS-MI (RSS 2025) の不確実性定量化と HPS (2023) の力学的縮退の実証という具体 enabler 2 点が G4 に結合。ただし Phys2Real (2025) の存在は同方向への他グループの接近を示す |
| Interest | 4 | survey Thesis の緊張 (励起 vs 運用制約) に視覚事前の側から触れ、GauSS-MI/Next Best Sense の能動知覚コミュニティと同定コミュニティを橋渡しする |
| Feasibility | 4 | Required Components: Available 4 / Adaptable 2 / New development 1 (3DGS→パーツ分割)。de-risk は MuJoCo sim のみで research-context の RTX 3090 環境で完結 |
| Plan rigor | 4 | baseline 4 系統は novelty log / survey で実在確認済み、物体 5 × シード 10 の paired comparison、縮退方向成分の定義まで cold-read 対応で確定 |
| Kill sharpness | 4 | 「縮退方向成分の推定標準偏差の相対改善率が物体 5 種の中央値で 30% 未満なら撤退、判定 4 週目」— 数値・検知時期明確、閾値根拠 (30%) は経験的初期値である点のみ弱い |
| **Verdict** | PASS | iteration 1/2。全軸 3 以上、Novelty/Feasibility/Kill sharpness の 3 軸が 4 |

## References

- [[papers/Nadeau-ICRA2023-SumOfItsParts/the-sum-of-its-parts-visual-part-segmentation-for-inertial-parameter-identification-of-manipulated-objects|Nadeau+ 2023]], "The Sum of Its Parts: Visual Part Segmentation for Inertial Parameter Identification of Manipulated Objects", ICRA 2023, DOI: 10.1109/icra48891.2023.10160394 / arXiv:2302.06685
- [[papers/Nadeau-ICRA2022-FastObjectInertial/fast-object-inertial-parameter-identification-for-collaborative-robots|Nadeau+ 2022]], "Fast Object Inertial Parameter Identification for Collaborative Robots", ICRA 2022, DOI: 10.1109/icra46639.2022.9916213 / arXiv:2203.00830
- [[papers/Swevers-TRA1997-OptimalExcitation/optimal-robot-excitation-and-identification|Swevers+ 1997]], "Optimal robot excitation and identification", IEEE TRA 1997, DOI: 10.1109/70.631234
- Wilson+ 2015, "Real-time trajectory synthesis for information maximization using Sequential Action Control and least-squares estimation", IROS 2015, DOI: 10.1109/IROS.2015.7354071
- [[papers/Zhang-arXiv2025-ProvablySafe/provably-safe-online-system-identification|Zhang+ 2025]], "Provably-Safe, Online System Identification", RSS 2025, DOI: 10.15607/rss.2025.xxi.121 / arXiv:2504.21486
- GauSS-MI: "Gaussian Splatting Shannon Mutual Information for Active 3D Reconstruction", RSS 2025, arXiv:2504.21067
- Phys2Real: "Fusing VLM Priors with Interactive Online Adaptation for Uncertainty-Aware Sim-to-Real Manipulation", arXiv:2510.11689, 2025
- Next Best Sense: "Guiding Vision and Touch with FisherRF for 3D Gaussian Splatting", ICRA 2025, DOI: 10.1109/icra55743.2025.11127233
- "Active Visuo-Haptic Object Shape Completion", arXiv:2203.09149, 2022
- "Learning What Matters: Adaptive Information-Theoretic Objectives for Robot Exploration", arXiv:2605.12084, 2026
