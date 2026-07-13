# Novelty Log: M2-2r 逐次励起と不連続タスク損失の下でのTask-Driven Bayesian Experimental Designの破れ

## 環境縮退の記録

- Semantic Scholar MCP は不通のため使用せず。
- OpenAlex script (`search_openalex.py`) を系統1・系統3で試行したが、クエリが一般的すぎるとノイズ (VR/教育/ヘルスケア論文) が上位を占め、対象分野の論文をほぼ拾えなかった。以降は WebSearch + arXiv API + WebFetch (abstract/本文抽出) を主経路とした。
- arXiv API 直接クエリ (`abs:"task-driven" AND abs:"experimental design" AND abs:"inertial"`) は 0 件。この結果自体は「候補のニッチが未開拓」の弱い傍証として記録するが、arXiv 抄録の完全一致検索は再現率が低いため過大評価しない。
- 直近 6 ヶ月 (2026-01〜2026-07) の arXiv は WebSearch 経由で複数件確認 (Action-BED 2606.23662 / 2026-06、COPEx 2605.26990 / 2026-05、Zero Collapse 2605.30896 / 2026-05 等)。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接 (baseline実在) | "Action-BED amortized Bayesian experimental design" | WebSearch | 8 |
| 直接 (baseline実在) | "TNDP amortized Bayesian experimental design decision-making NeurIPS 2024" | WebSearch | 10 |
| 直接 (baseline詳細) | arxiv.org/abs/2606.23662 (Action-BED 全文/abstract) | WebFetch | 1 |
| 直接 (baseline詳細) | arxiv.org/abs/2411.02064 (TNDP 全文/abstract) | WebFetch | 1 |
| 隣接 (移植先: 慣性同定×BED) | "sequential Bayesian optimal experimental design robot excitation trajectory inertial parameter identification" | WebSearch | 8 |
| 隣接 (移植先: 慣性同定×task-driven) | arXiv API `abs:"task-driven" AND "experimental design" AND "inertial"` | arXiv API | 0 |
| 隣接 (移植先: amortized×robot dynamics) | "amortized Bayesian experimental design system identification robot dynamics parameters 2026" | WebSearch | 8 |
| 構造 (逐次設定での勾配分散という機構) | "policy gradient variance exploding horizon reinforcement learning experimental design non-myopic" | WebSearch | 10 |
| 構造 (逐次BEDの勾配/分散/スケーリング) | "sequential experimental design amortized policy long horizon information accumulation variance" | WebSearch | 8 |
| 構造 (sOED as POMDP + PG、詳細) | arxiv.org/abs/2110.15335 (Shen & Huan, sOED via Policy Gradient) | WebFetch | 1 |
| 構造 (逐次×線形コストスケーリング、詳細) | arxiv.org/html/2511.04403 (Online BED for POMDP-SSM) | WebFetch | 1 |
| 構造 (Step-DAD、逐次+不連続損失の詳細) | arxiv.org/html/2507.14057v1 (Step-DAD) | WebFetch | 1 |
| 隣接 (不連続損失×BED×contact-rich操作) | "Bayesian experimental design contact-rich manipulation excitation trajectory task loss failure discontinuous" | WebSearch | 8 |
| 隣接 (不連続報酬下のPG破綻という機構そのもの) | "non-myopic Bayesian experimental design discontinuous utility function policy gradient collapse" | WebSearch | 8 |
| 隣接 (Zero Collapse詳細) | arxiv.org/pdf/2605.30896 | WebFetch | 1 |
| 直接 (TNDP著者グループの直近拡張) | "Aline joint amortization Bayesian inference active data acquisition Huang Wen Bharti Kaski Acerbi NeurIPS" | WebSearch | 10 |
| 直接 (制約付き非近視眼オンラインBED) | ""Constrained Bayesian Experimental Design via Online Planning" 2026" | WebSearch | 8 |
| 隣接 (FIM/励起計画×不連続接触損失) | ""Fisher information" recursive online excitation planning task loss discontinuous robot manipulation contact failure" | WebSearch | 9 |

検索系統は「直接 (baseline確認・拡張)」「隣接 (移植先分野: 慣性同定への適用可能性)」「構造 (中核機構: 逐次設定での勾配分散増大・不連続損失下の破綻)」の 3 系統以上を実施 (計 17 クエリ)。縮退規則 (系統3未満で distinct 不可) はクリアしている。

## Nearest prior work (N=8)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Rossa, Phillips, Rainforth, "Action-BED: Task-Driven Bayesian Experimental Design with Singly Intractable Objectives" (arXiv 2606.23662, 2026-06) | EFL (expected future loss) に基づき BED を doubly→singly intractable な同時最適化に再定式化し、設計方策と下流行動方策を勾配法で共同学習 | problem/method (候補が明示するbaseline) | 候補の主張通り、abstractには単発設計・滑らかな決定効用を明示的に前提する記述はない一方、逐次設定や不連続損失への拡張実証があるとも書かれていない (abstract レベルでは中立)。候補が主張する「単発・滑らかを暗黙に前提」を裏付けるには本文(手法・実験セクション)の確認が必要で、abstract情報だけでは断定不可 — 未カバー角度としてred-teamに引き継ぐ |
| 2 | Huang, Guo, Acerbi, Kaski, "Amortized Bayesian Experimental Design for Decision-Making" (TNDP, NeurIPS 2024, arXiv 2411.02064) | Transformer Neural Decision Process で設計提案と下流決定推論を単一ネットワークにamortize | problem/method (候補が明示するbaseline) | 同上。ただしTNDPの下流タスクは意思決定(例: 治療選択等)であり、逐次的な物理励起・不連続な操作成否は扱わない。候補の把握は妥当 |
| 3 | Shen & Huan, "Bayesian Sequential Optimal Experimental Design for Nonlinear Models Using Policy Gradient Reinforcement Learning" (CMAME 2023, arXiv 2110.15335) | sOED を finite-horizon POMDP として定式化し、情報理論的効用 (EIG) を policy gradient (RL) で逐次最適化する設計方策を学習 | method (逐次設定へのpolicy gradient適用という中核機構が2023年時点で既存) | 候補が「解析的に示す」とする"逐次設定でのsingly-intractable目的関数の勾配分散が時間ホライズンに対して増大する"という現象の土台 (逐次sOED×PG) は既にこの論文で確立済み。ただし目的関数はEIG (滑らかな情報利得) であり、Action-BED流のtask-driven損失でもなければ不連続損失でもない。候補の新規性は「task-driven」「不連続」という2軸の追加にある — この論文が既に逐次+PGの枠組みを与えている分、候補の第一の解析パートが「勾配分散増大」を示すだけなら method レベルでの新規性は薄い。候補が今後この論文を明示的に baseline として位置づけ、diffを「情報利得(smooth)ではなくtask loss(discontinuous)」に絞る必要あり |
| 4 | Chen et al. (推定著者名、要検証), "Online Bayesian Experimental Design for Partially Observed Dynamical Systems" (arXiv 2511.04403, 2025-11) | 部分観測動的システム (SIRモデル・移動音源追跡・生態系成長モデル) に対し、逐次的設計のコストをホライズンに対し線形にスケールさせるオンラインEIG最大化手法 | method (逐次×動的システムという設定が近い) / problem (EIG最大化のみでtask-drivenではない) | 「逐次的な動的システムに対するBED」という設定は候補と重なるが、目的関数はEIGのみで下流task loss(decision-aware)ではなく、不連続性も扱わない。候補の「task-driven ×逐次 ×不連続」の三重の組み合わせ自体は依然この論文に存在しない |
| 5 | Ivanova et al. (共著者体制要確認), "Step-DAD: Semi-Amortized Policy-Based Bayesian Experimental Design" (arXiv 2507.14057, 2025-07) | DAD (Deep Adaptive Design) を多段階更新スケジュールで半amortize化し、CES実験など打ち切り正規分布に起因する不連続的な局所最大値を持つ効用下でDADより頑健な性能を示す | problem (逐次×不連続効用という組み合わせが部分的に先行) | WebFetch抽出によれば、Step-DADは「y が打ち切り正規分布からサンプルされ観測境界に確率が集中し局所最大値を生じる」という不連続性のある効用下で、標準DADが劣化しStep-DADが優れることを示している。これは候補が主張する「不連続タスク損失下でのsample-and-evaluate型勾配最適化の系統的破れ」という現象の実証的先行例に相当しうる。ただし対象はCES等の統計実験であり物理励起・慣性同定ではなく、崩れの機構分析 (勾配分散の理論的特徴づけ) も明示的には行っていない (WebFetch抽出では「勾配分散問題への明示的言及なし」と判定)。この論文の存在は候補の「why-now」における独自性主張 ("いずれも単発設計・滑らかな決定効用の設定に留まる") を部分的に弱める — 完全に単発・滑らかとは言えない先行例が既にある |
| 6 | Huang, Wen, Bharti, Kaski, Acerbi, "ALINE: Joint Amortization for Bayesian Inference and Active Data Acquisition" (NeurIPS 2025, arXiv 2506.07259) | TNDP著者陣の後継研究。transformerを強化学習で訓練し、自己推定情報利得を報酬として逐次的にデータ取得と推論を統合。posterior推定・予測タスクいずれにも対応 | problem (TNDP系譜の逐次拡張が既に存在) | TNDPの「単発設計」という前提は、少なくとも同一著者グループ内では2025年時点で既に逐次的active data acquisitionへ拡張されている。候補が「TNDPは単発設計を前提」と述べる際、この後継研究の存在を無視すると red-team A1 (「実は最近接の後継研究が既に一部を解決している」) の攻撃を受けやすい |
| 7 | Guo, Huang, Zhang, Katt, Kaski, Bharti, "Constrained Bayesian Experimental Design via Online Planning" (COPEx, arXiv 2605.26990, 2026-05) | オフラインamortized policy事前学習とオンラインmulti-step lookahead (scenario tree) を組み合わせ、予算制約・設計依存の実行可能性制約下で非近視眼的なBEDを実現 | problem/method (逐次・制約・非近視眼という要素の組み合わせが直近に既発表) | TNDP系譜が2026年5月時点で「非近視眼的 (non-myopic) なオンライン計画」「動的制約」まで踏み込んでいる。候補の「逐次的な励起軌道全体でtask-relevantな情報を蓄積」という主張との重複度が高い部分がある。ただしCOPExの制約は予算・実行可能性であり、不連続な「タスク成否」損失ではない。差分は残るが、候補が想定する以上に周辺分野は逐次化・非近視眼化が進んでいる |
| 8 | Kumar, Areyan Viqueira, Greenwald, "Zero Collapse: A Failure Mode of Policy Gradient Methods in Discontinuous Reward Environments" (arXiv 2605.30896, 2026-05) | 不連続報酬環境における policy gradient の失敗モード ("zero collapse": 情報のある領域を登った後、報酬の急な不連続を飛び越えてフラットな低情報領域に落ちる) を一般的なRL設定で特定 | problem (機構そのものが一般RL文献で既に名指しされている) | 候補の「不連続タスク損失下でのsample-and-evaluate型勾配最適化が系統的に機能しなくなる」という中核メカニズムは、BED/慣性同定という文脈を外せば、一般的なRL/policy gradient文献で既に "zero collapse" として現象記述・命名されている。候補独自の貢献は「この一般現象がBEDのsingly-intractable目的関数という特定の定式化に対して同型に起きるか」の理論的検証と「補正定式化」の提示に絞られる。候補の自己申告リスク (「移植障害の特定という主張が一般的で新規性の薄い結論に収束する可能性」) はこの論文の存在によって具体的に裏付けられる |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| Action-BED (Rossa, Phillips, Rainforth, arXiv 2606.23662) | 確認済み (WebFetch で abstract 全文取得、著者名・投稿日 2026-06-22 を確認) | 未確認 (project page / repo の有無を明示的に検索していない — 未カバー角度) | 候補記載通り2026-06の論文として実在 |
| TNDP / Amortized BED for Decision-Making (Huang, Guo, Acerbi, Kaski, NeurIPS 2024, arXiv 2411.02064) | 確認済み (NeurIPS 2024 proceedings, OpenReview, arXiv 全て一致) | 確認済み — GitHub `huangdaolang/amortized-decision-aware-bed` (TNP-pytorch ベース) | 候補記載通り |
| SwingBot (Wang+, IROS 2020/2021) | 確認済み (既存 survey Hub paper として literature/surveys 側で既に実在確認済み) | 確認済み — project page (gelsight.csail.mit.edu/swingbot) | 候補が「非単調性の実証的手がかり」として引用する根拠として妥当 |

候補は「Action-BED」「TNDP」の2件のみを明示的baselineとして名指ししており、6件未満のため reference-verify skill 起動は不要、インライン確認で足りる。

## Verdict: incremental

**根拠**: 候補の中核主張 (「Action-BED/TNDPが前提とする単発設計・滑らかな決定効用は、逐次的な物理励起×不連続タスク損失という設定で系統的に破れる」) は、problem レベルでは依然として明確に埋まっていないニッチ (慣性パラメータ同定×task-driven BED の直接的先行研究は0件、arXiv抄録完全一致検索でも確認) である。しかし、候補が「why-now」で述べる独自性の前提 ── 「Action-BEDとTNDPはいずれも単発設計・滑らかな決定効用の設定に留まる」── は、TNDP系譜の後継研究 (ALINE, NeurIPS 2025) が既に逐次的active data acquisitionへ拡張し、COPEx (2026-05) がさらに非近視眼的オンライン計画・動的制約まで踏み込んでいる事実によって部分的に崩れている。加えて候補が「解析的に示す」とする第一パート (逐次設定での勾配分散増大) の土台となる「sOEDをPOMDP+policy gradientで解く」という枠組み自体は Shen & Huan (2023) で既に確立しており、崩れの機構を一般的な"zero collapse" (Kumar+ 2026-05, 一般RL文献) 以上に特徴づけられなければ method レベルの新規性は薄まる。したがって差分は「evaluation レベルのみ」ではないが、「problem 全体が手つかず」とも言えない中間状態であり、候補の自己申告する最大の弱点 (「一般的で新規性の薄い結論に収束するリスク」) が具体的な先行研究によって裏付けられたため、判定に迷う場合は incremental に倒す規約に従う。

**カバーできていない検索角度**: (1) Action-BED本文 (手法・実験セクション) を未読— abstract判定のみで「単発設計・滑らかな決定効用を暗黙に前提」という候補の主張の真偽を検証できていない。本文でsequential/discontinuousへの言及や future work の記述があれば verdict がさらに下がる可能性がある。(2) MuJoCo/MJX を使った「逐次励起×不連続接触損失」のロボティクス具体実装の先行研究を直接ヒットさせるクエリが弱く、ロボティクス側 (慣性同定・動的操作) からの検索角度が手薄 (慣性同定survey内のGap 6「タスクが要求する同定精度の理論」およびSwingBot以外の直接接続が見つかっていない)。(3) Semantic Scholar MCP不通のため、被引用関係によるAction-BED/TNDPの「citing papers」経由での直近追随研究の探索ができていない (OpenAlexでも同等クエリを試みたがノイズに埋もれ有効な結果を得られなかった)。(4) 候補が内部先行テーマとして言及する「蓄積型オンライン励振」「FIM閉形式漸化式」との重複判定は、当該内部資料を参照していないため本ログでは評価対象外。(5) "COPEx"論文の不連続性への対応可否 (feasibility制約が離散的成否とどう異なるか) を本文レベルで未確認。