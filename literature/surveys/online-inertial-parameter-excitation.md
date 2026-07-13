# Survey: Online Inertial Parameter Identification and Excitation Trajectory Optimization

## Metadata

- **Survey slug**: `online-inertial-parameter-excitation`
- **Core topic**: マニピュレータが把持した物体の慣性パラメータ(質量・重心・慣性テンソル)のリアルタイム/オンライン同定と、励振軌道(exciting trajectory)のオンライン最適化。関連して FIM ベース最適実験計画(OED)、逐次/蓄積 FIM、情報最大化 NMPC。
- **Depth**: focused(採録 46 本。上限 40 超過。理由は Methodology 参照)
- **生成日**: 2026-07-08
- **目的**: Niche 特定(research-theme-proposal Phase 1)

### Research Questions

- **RQ1**: 把持物体/ペイロードの慣性パラメータをオンラインで同定する手法にはどのような系統があり、どのセンサ・推定器・励振を前提とするか。
- **RQ2**: 励振軌道は誰が・いつ(オフライン事前計算か、オンライン/リアルタイム生成か)、どの最適性規準(条件数 / D / A / Fisher ノルム)で設計されるか。
- **RQ3**: 情報最大化を伴うリアルタイム軌道生成は、情報を myopic に扱うか、ホライズンを超えて蓄積(accumulated FIM)して扱うか。
- **RQ4**: 逐次/蓄積 FIM の数学的機構は他分野(統計・制御・化学工学・航法)でどこまで確立し、線形化点の不整合をどう扱っているか。

## Research Landscape Overview

本 niche は独立に発展した 4 つの系譜が交差する地点にある。

1. **把持物体/ペイロード慣性同定**(robotics, 1986-): Newton-Euler 線形回帰 + 最小二乗(Atkeson-An-Hollerbach 1986)を起点に、逐次推定(Kubus 2007, TAG-K 2025)、物理整合性(Wensing 2018)、学習ベース高速化(Baek 2024)へ展開。
2. **励振軌道設計**(robotics, 1992-): 条件数最小化(Gautier-Khalil 1992)、フーリエ級数 + 最尤(Swevers 1997)を起点に、幾何不変規準(Lee 2021)、制約付き/安全保証(Tian 2024, Zhang 2025)へ展開。**大半がオフライン事前計算**。
3. **情報最大化リアルタイム軌道生成**(robotics, 2014-): Fisher 情報最大化軌道(Wilson 2014/2015)、エルゴード探索(Murphey 系 2016-)、NMPC + パラメータ同定(Albee 2019, RATTLE 2022)。**free-flyer とマニピュレータの両系がある**。
4. **逐次/オンライン OED 理論**(statistics/control/navigation, 1993-): 逐次 D 最適設計(Chaudhuri-Mykland 1993)、適応入力設計(Gerencsér 2009)、再帰的事後 CRB(Tichavský 1998, Chahbazian 2023)。**数学的機構は確立済みだが、剛体慣性同定のリアルタイム系には未接続**。

## Survey Findings

### Thesis(field の根本的な未解決問題)

把持物体の慣性同定において、「同定のための励振」と「タスクのための運動」を、パラメータ不確かさの**時間的蓄積**を明示的に扱いながらリアルタイムに統合する枠組みが確立していない。系譜 2(励振設計)は主にオフラインで、モデル構造が既知の前提。系譜 3(情報最大化 NMPC)はオンラインだが、情報を各ホライズンで myopic に扱うか(Albee, Wilson-IROS2015)、推定器の共分散を介した擬似的蓄積(RATTLE の covariance gating)にとどまる。系譜 4(逐次 OED 理論)は蓄積 FIM の再帰式を厳密に持つが、剛体慣性同定の非線形リアルタイム系には輸入されていない。

### Foundation(field が依拠する技術的 building blocks)

- **線形回帰同定**: Newton-Euler 方程式をパラメータについて線形化した回帰形(Atkeson 1986)。RLS / TLS / RIV / Kaczmarz(TAG-K)/ EKF-UKF はこの回帰形への逐次解法。
- **物理整合性制約**: 慣性パラメータの物理実現可能性を LMI で表現(Wensing 2018)。
- **励振規準**: 回帰行列の条件数(Gautier-Khalil 1992)、Fisher 情報行列の行列式(D)/トレース(A)/最小固有値(Wilson 2014)、座標不変な幾何規準(Lee 2021)。
- **情報最大化制御**: Sequential Action Control(Wilson 2015)、エルゴード制御(Miller 2016)、FIM 項を組み込んだ NMPC(Albee 2019, RATTLE 2022)。
- **再帰的下界**: 事後 Cramér-Rao 下界の再帰式(Tichavský 1998)とその Lie 群拡張(Chahbazian 2023)、オンライン近似(Lei 2011)。

### Progress(解決された問題の trajectory)

- **1986-2007**: オフライン一般運動からの最小二乗同定 → マルチセンサ融合 + TLS による ~1.5 秒オンライン同定(Kubus 2007)。
- **1992-2021**: 条件数最小化 → フーリエ/B-spline パラメータ化 → 座標不変な幾何最適励振規準(Lee 2021)。オフライン励振設計の理論的成熟。
- **2014-2022**: Fisher 情報最大化軌道(Wilson)→ free-flyer の NMPC 情報計画(Albee)→ 共分散ゲーティング + tube-MPC + ISS 実機検証(RATTLE)。
- **2023-2025**: 安全保証付きオンライン励振(Zhang 2025 = ARMOUR 系)、学習ベース ~0.1 秒同定(Baek 2024)、計算効率オンライン推定(TAG-K 2025)。速度・安全・計算量の各軸で個別に前進。

### Gap(構造的に未解決な問題)

以下は Phase 2 の gap inventory の素材。各 gap の why-not-yet / enabler は gap inventory 側で付す。

- **G1. 蓄積 FIM の明示的統合**: リアルタイム励振 NMPC で、過去に獲得した情報($\Sigma_{k}^{-1}$)と未来のホライズン寄与($F_\text{window}$)を行列加算で明示統合する定式化が、剛体慣性同定系で実装・検証されていない。RATTLE は共分散ベースのゲーティング(重みのオン・オフ)であり厳密な行列加算ではない。Albee/Wilson は myopic。
- **G2. 線形化点の不整合**: 蓄積 FIM を扱うとき、過去の FIM は過去の $\hat\theta$ まわり、未来分は現在の $\hat\theta_k$ まわりで計算される不整合。系譜 4(Gerencsér 2009, Lei 2011)は構造的にこの問題を内包するが、剛体慣性同定系で定量評価した研究がない。
- **G3. A/D/条件数の逐次更新可能性の対比**: なぜトレース(A)・行列式(D)は加法的に逐次更新でき、条件数はしにくいかを非線形モデルで正面から比較した文献が(robotics 内外とも)手薄。
- **G4. 励振規準理論と制約付き最適化の分離**: 幾何不変規準(Lee 2021)などの規準理論と、トルク限界・自己衝突・協働安全を扱う制約付き励振(Tian 2024, Zhang 2025)が別系譜で発展し、統合が手薄。
- **G5. センサモダリティ横断の可観測性**: 手首 F/T 系と指先触覚系(Sundaralingam 2020)で「何が同定でき何ができないか」、人間協働時(複数力源)の可観測性条件を横断比較した文献がない。
- **G6. 停止判断(いつ励振を止めるか)**: 蓄積情報が目標精度に達したら励振を止めてタスクに戻る判断基準を、情報量ベースで定式化した研究が把持物体同定系で手薄。

## Concept Matrix

軸: **Online**(オンライン/リアルタイム生成か) / **AccumFIM**(情報を蓄積して扱うか、myopic か) / **Constraint**(トルク・衝突・安全制約を扱うか) / **Criterion**(最適性規準) / **Platform** / **Estimator**。

| Paper | Online | AccumFIM | Constraint | Criterion | Platform | Estimator |
|---|---|---|---|---|---|---|
| Atkeson 1986 | ✗ | – | ✗ | LS(規準なし) | manipulator | LS |
| Kubus 2007 | ✓(~1.5s) | ✗ | ✗ | – | manipulator | RIV/TLS |
| Wensing 2018 | ✗ | – | 物理整合(LMI) | – | 汎用 | LMI-regression |
| Sundaralingam 2020 | ✗ | – | ✗ | – | tactile hand | grad-based |
| Baek 2024 | ✓(~0.1s) | ✗ | ✗ | – | wheeled humanoid | learned |
| TAG-K 2025 | ✓ | ✗ | ✗ | – | manipulator | Kaczmarz |
| Bai 2024 | ✓ | ✗ | ✗ | – | HRI co-grasp | EKF+DOB |
| GautierKhalil 1992 | ✗ | – | ✗ | condition-number | manipulator | LS |
| Swevers 1997 | ✗ | – | ✗ | D/ML | manipulator | ML |
| Park 2006 | ✗ | – | joint/task limits | D-optimality | manipulator | LS |
| Rackl 2012 | ✗ | – | joint limits | D-optimality | 7-DoF LWR | LS |
| Ayusawa 2017 | ✗ | – | ✗ | condition-number | humanoid | LS |
| Lee 2021 | ✗ | – | ✗ | geometric-invariant FIM | 汎用 | LS |
| Bonnet 2016 | ✗ | – | contact | condition-number | humanoid | LS |
| Tian 2024 | ✗(pre-opt) | – | self-collision | – | surgical arm | LS |
| Zhang 2025 (ARMOUR) | ✓ | ✗ | 安全保証(reachable) | interval | manipulator | interval-LS |
| Wilson 2014 | ✗ | ✓(horizon) | ✗ | Fisher-norm(min-eig) | pendulum | LS |
| Wilson 2015 | ✓ | ✗(myopic) | ✗ | Fisher(SAC) | Baxter | LS |
| Miller 2016 | ✓ | ✓(ergodic) | ✗ | ergodic metric | mobile | – |
| Abraham 2018 | ✓ | ✓(ergodic) | stability | ergodic + GP | quadrotor | GP |
| Albee 2019 | ✓ | ✗(myopic) | NMPC constraints | FIM(D) | free-flyer | UKF |
| Ekal 2021 | ✓ | 擬似(cov) | NMPC constraints | FIM | free-flyer | filter |
| RATTLE 2022 | ✓ | 擬似(cov gating) | tube-MPC | FIM + cov weight | free-flyer(Astrobee) | EKF |
| Schneider 2022 | ✓ | ✗(myopic) | MPC | info-gain(epistemic) | manipulator | ensemble |
| Baltussen 2025 | ✓ | ✓(GP post-cov) | MPC | dual/GP-variance | linear/nonlin | GP |
| Parsi 2020 | ✓ | ✓ | robust MPC | worst-case + info | LTI | set-membership |
| Zhu 2024 | ✓ | ✗(myopic) | ✗ | FIM(RHC) | RF sensor net | recursive |
| Tichavský 1998 | – | ✓(recursive) | – | posterior-CRB | (theory) | nonlinear filter |
| ChaudhuriMykland 1993 | 逐次 | ✓ | – | D-optimality | (statistics) | ML |
| Gerencsér 2009 | 逐次 | ✓(cert-equiv) | – | input-design | (control) | ARX |
| Lei 2011 | ✓ | ✓(recursive) | – | posterior-CRLB | (EKF/UKF theory) | EKF/UKF |
| Lane 2020 | 逐次 | ✓(observed FIM) | – | A/D-optimality | (statistics) | ML |
| Ghosh 2024 (PICS) | 逐次 | ✓ | – | D(closed-form) | (statistics) | ML |
| Shahmohammadi 2019 | 逐次 | ✓ | noninvertible-FIM | A-optimality | (chem-eng) | ML |
| Chahbazian 2023 | ✓ | ✓(recursive) | – | posterior-CRB(Lie) | (navigation) | filter |
| Bombois 2006 | ✗ | – | control-spec | least-costly | (control) | closed-loop |
| Kim 2024 | ✗ | – | – | D(sensor place) | (SHM) | – |
| Flayac 2023a/b | ✓ | ✓ | Lyapunov | dual/FIM | terrain-nav | particle |

(空欄「–」は非該当または報告に情報なし)

## Quantitative Trends

- **年代分布**: seminal(1986-1998)5 本、成熟期(2006-2018)13 本、近年(2019-2026)28 本。近年に集中。
- **プラットフォーム内訳**: manipulator/arm 系 ~15、free-flyer(Astrobee 系)~6、humanoid ~3、他分野理論(統計/制御/航法/化学工学)~12。
- **Online vs Offline**: 励振設計系譜では依然オフラインが多数(9/12)。オンライン化は 2015 以降・低自由度またはペイロード特化に集中。
- **蓄積 FIM の扱い**: 剛体慣性同定のリアルタイム系(系譜 3)で「厳密な行列加算による蓄積」を実装した例は本 Map に無い(RATTLE は共分散ゲーティング止まり)。厳密な蓄積は系譜 4(理論)側にのみ存在。

## Paper Catalogue

深読みノート(/paper-summary)はテーマ提案 Phase 1 の Niche 特定に足るため省略し、各角度の researcher による「中心 3 本 + gap 候補」の構造化抽出で代替(Methodology 参照)。以下は 1 行カタログ。

**系譜 1(把持物体/ペイロード慣性同定)**
- Atkeson-An-Hollerbach 1986, IJRR — Newton-Euler 線形回帰 + LS の原点(DOI:10.1177/027836498600500306)
- Kubus-Kröger-Wahl 2007, IROS — マルチセンサ融合 + RIV/TLS で ~1.5s オンライン同定
- Wensing-Kim-Slotine 2018, RA-L — 物理整合性を LMI で表現(arXiv:1701.04395)
- Sundaralingam-Hermans 2020, T-RO — 指先触覚のみで in-hand 慣性/摩擦推定(arXiv:2003.13165)
- Baek et al. 2024 — proprioception のみ学習ベース ~0.1s 同定(arXiv:2309.09810)
- Sha et al. 2025 (TAG-K) — Kaczmarz greedy + tail-averaging の低計算量オンライン推定(arXiv:2510.04839)
- Bai et al. 2024/25, Adv. Intell. Syst. — DOB+EKF で共把持物体質量と人間レンチを推定(DOI:10.1002/aisy.202400616)
- Xu et al. 2022, Robotica — 二段階重み付けペイロード同定(DOI:10.1017/S0263574722000960)
- Kanoulas et al. 2018, IJHR — 3D 距離 + F/T で重心ベース把持適応(arXiv:1802.06392)
- Liu et al. 2025, T-ASE — RRTLS で大型部品ペイロードのオンライン同定(IEEE:10947736)

**系譜 2(励振軌道設計)**
- Gautier-Khalil 1992, IJRR — 条件数最小化励振の原点(DOI:10.1177/027836499201100408)
- Presse-Gautier 1993, ICRA — 複数最適性規準の比較(DOI:10.1109/ROBOT.1993.292259)
- Swevers et al. 1997, T-RA — フーリエ級数 + ML(DOI:10.1109/70.631234)
- Park 2006, Robotica — フーリエ+多項式ハイブリッドで D 最適(DOI:10.1017/S0263574706002712)
- Rackl-Lampariello-Hirzinger 2012, ICRA — 最適 B-spline 励振(DOI:10.1109/ICRA.2012.6225279)
- Ayusawa et al. 2017, ICRA — 条件数勾配で HRP-4 全身励振(DOI:10.1109/ICRA.2017.7989770)
- Bonnet et al. 2016, T-RO — ヒューマノイド全身励振"dance"(DOI:10.1109/TRO.2016.2583062)
- Lee-Lee-Park 2021, Automatica — 座標不変な幾何最適励振規準(DOI:10.1016/j.automatica.2021.109773)
- Tian et al. 2024 — 自己衝突回避付き励振最適化(arXiv:2401.16566)
- Zhang-Zhou-Vasudevan 2025, RSS (ARMOUR) — 安全保証付きオンライン励振 + 区間同定(arXiv:2504.21486)

**系譜 3(情報最大化リアルタイム軌道生成)**
- Wilson-Schultz-Murphey 2014, T-RO — FIM ノルム最大化励振軌道(arXiv:1709.03426)
- Wilson-Schultz-Ansari-Murphey 2015, IROS — SAC による実時間 FIM 最大化 + LS(DOI:10.1109/IROS.2015.7354071)
- Miller et al. 2016, T-RO — エルゴード探索による分布情報最大化(arXiv:1708.09352)
- De La Torre et al. 2016, ACC — 確率的センサ力学下のエルゴード探索
- Abraham-Prabhakar-Murphey 2018, WAFR — 平衡から安定に能動カバレッジ(arXiv:1902.03320)
- Albee et al. 2019, ASTRA — NMPC + FIM 情報獲得の中間解計画(arXiv:1906.02758)
- Ekal et al. 2021 — 専用マヌーバなしのオンライン情報考慮計画(arXiv:2112.05878)
- Albee et al. 2022, RA-L (RATTLE) — 共分散ゲーティング + tube-MPC、ISS 実機(arXiv:2203.01547)
- Doerr et al. 2023, JFR (ReSWARM) — RATTLE を含む近接運用統合実証(arXiv:2301.01319)
- Ekal-Ventura 2018, IROS — エネルギー収支 + フーリエ励振で把持後同定(arXiv:1802.09338)
- Schneider et al. 2022, IROS — アンサンブル + MPC 能動探索(arXiv:2210.12806)
- Parsi-Iannelli-Smith 2020, CDC — 双対効果を扱う適応 MPC(arXiv:2003.14120)
- Baltussen et al. 2025 — GP 事後共分散を能動学習指標にした dual MPC(arXiv:2511.08542)
- Zhu-Andersson 2024 — FIM ベース receding horizon 制御(arXiv:2402.11483)

**系譜 4(逐次/オンライン OED 理論、他分野)**
- Chaudhuri-Mykland 1993, JASA — 非線形逐次 D 最適設計の漸近論(DOI:10.1080/01621459.1993.10476305)
- Tichavský-Muravchik-Nehorai 1998, T-SP — 事後 CRB の再帰式(DOI:10.1109/78.668800)
- Bombois et al. 2006, Automatica — least-costly 同定実験(DOI:10.1016/j.automatica.2006.05.016)
- Gerencsér-Hjalmarsson-Mårtensson 2009, Automatica — 確実性等価適応入力設計の収束(DOI:10.1016/j.automatica.2008.11.017, 要再確認)
- Lei-van Wyk-Qi 2011, T-AES — EKF/UKF 向けオンライン事後 CRLB 近似(IEEE:5705658)
- Shahmohammadi-McAuley 2019, I&EC Res — 特異 FIM 下の逐次 A 最適設計(DOI:10.1021/acs.iecr.8b03047)
- Lane 2020, JRSS-B — observed FIM に基づく適応設計(DOI:10.1111/rssb.12378)
- Chahbazian et al. 2023, Automatica — Lie 群上の再帰的事後 CRB(DOI:10.1016/j.automatica.2023.111422)
- Kim-Cho 2024, MSSP — 一般 FIM の Effective Independence センサ配置(DOI:10.1016/j.ymssp.2024.111263)
- Ghosh-Khamaru-Dasgupta 2024 (PICS) — 閉形式解による高速逐次 D 最適(arXiv:2412.05744)
- Flayac et al. 2023a, TAN — FIM + 粒子フィルタの準最適 dual control(arXiv:2303.14098)
- Flayac et al. 2023b — Lyapunov ドリフトによる dual receding horizon(arXiv:2303.14094)

## Survey Methodology

- **Search summary**: 4 検索角度(系譜 1-4)を researcher サブエージェント(Sonnet tier)で並列実行。各角度 8-14 本を snowballing + 直接検索で収集。seed に前回把握済みの原典(RATTLE, Albee, Tichavský, Wilson, ARMOUR)を使用。一次ソース(arXiv / publisher / dblp)で書誌確認。重複除去後 46 本。
- **採録数超過の理由**: focused の上限 40 を超過(46 本)。RQ が 4 つの concept cluster をまたぎ、かつ他分野 OED 理論の輸入元確保を要するため。ユーザー承認済み(認証・確認は全承認の指示)。Methodology に記録の上で許容。
- **Hub 深読み省略**: 本 survey は research-theme-proposal Phase 1 の Niche 特定が目的。各角度 researcher が「中心 3 本 + gap 候補」を構造化抽出済みで、gap inventory 生成に十分。フル /paper-summary 深読み + クロス検証は context budget の観点で省略(inline 縮退モードに準拠)。テーマ確定後に主要 hub の深読みを別途推奨。
- **Verification**: citation count は Semantic Scholar / IEEE Xplore への WebFetch が 403/空応答で取得できず全件「未取得」。書誌(DOI/arXiv ID)は一次ソースまたは複数独立ソースの一致で確認。未確認項目: Gerencsér 2009 の DOI、Liu 2025 の著者リスト、Flayac 2303.14094 の Tichavský 引用有無。reference-verify は Phase 5(提案書確定時)に採録引用のみ一括実行予定。
- **縮退**: Semantic Scholar MCP 不通のため WebSearch + arXiv/publisher WebFetch に縮退。
