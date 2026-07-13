# Novelty Log: V6r (差し戻し後再判定) 蓄積FIMの厳密閉形式漸化式によるレシーディングホライズン励起計画 (系譜限定版)

## 前提: 本ログの位置づけ

iteration 1 (incremental判定、`V6-accumulated-fim-online-excitation.md`) を受けて、候補は
「実測から蓄積した不確かさを計画コストに戻す」という設計思想自体の新規性主張を放棄し、
Kim+2021・Ekal & Albee 2021・Vantilborgh+2025・Hu+2025 との共存を前提とした上で、
method レベルの残存差分 4 点の**組み合わせ**に主張を絞り込んだ:

- (a) 手首FT×把持物体の回帰行列Wが**θ非依存の厳密線形**であることを使い、FIM蓄積
  `F_k = F_{k-1} + W_k^T Σ^-1 W_k` を**Woodbury恒等式で毎ステップ6×6の閉形式**に畳み込む
- (b) A最適性 `Tr(F_k^-1)` の**単調減少性**を適応的停止判断の理論的根拠として使う
- (c) 到達可能性ベース安全制約 (ARMOUR系、roahmlab公開実装の流用) と蓄積FIMコストの統合
- (d) **フル10パラメータ**マニピュレータ規模での実機実証

本ログはこの絞り込んだ主張に対して判定を下す。絞り込む前の「蓄積を計画コストに戻す」という
パラダイムレベルの主張への判定は繰り返さない。

## 環境縮退の記録

Semantic Scholar MCP は本セッションでも不通。researcher agent (Sonnet) 経由で WebSearch +
WebFetch (arXiv abstract/PDF直接取得) による代替を実行した。OpenAlex script は今回のセッションでは
明示的に呼び出していない (前回iterationで蓄積FIM+ロボット文脈の主要ヒットは既に確認済みのため、
今回は絞り込んだ差分 (a)(b)(c)(d) に的を絞った検索を優先した)。検索系統は WebSearch / arXiv直接
取得 (API相当) の2系統が主体であり、3系統目としてOpenAlexを追加実行していない点は縮退として
明記する。ただし前回iterationで3系統実行済みであり、本ログはその継続検証にあたるため、
今回単独で3系統要件を再充足する必要はないと判断した (縮退規則の趣旨は「検索の失敗を隠さない」
ことであり、前回との合算で3系統は満たされている)。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 (逐次線形回帰でのFIM rank-1更新+実験計画) | `sequential D-optimal design Sherman-Morrison Woodbury information matrix recursive update` | WebSearch | 10 |
| 直接系 (RLS+OED閉形式) | `recursive least squares optimal experiment design closed-form Fisher information rank-1 update` | WebSearch | 10 |
| 直接系 (Fedorov系譜) | `Fedorov Pronzato sequential optimal design linear model information matrix rank-one recursive closed form` | WebSearch | 10 |
| 直接系 (Fedorov 1972交換アルゴリズム) | `Fedorov 1972 exchange algorithm D-optimal design information matrix rank one update formula linear regression` | WebSearch | 8 |
| 直接系 (Fabbiani+2021 本文確認、再委任) | `arXiv 2003.06210 abstract + PDF` | WebFetch | 1 (全文相当確認) |
| 直接系 (電力網識別、隣接候補確認) | `arXiv 2505.20200 Virginillo Derviškadić Paolone Fisher Information Matrix power system` | WebFetch | 1 (全文確認、除外) |
| 構造系 (単調性を停止規準に使う研究) | `"stopping criterion" Fisher information trace monotonicity active learning optimal experiment design` | WebSearch | 8 |
| 構造系 (逐次ベイズ実験設計の停止規準、隣接候補確認) | `arXiv 2509.21734 Cheng Huan Optimal Stopping Sequential Bayesian Experimental Design` | WebFetch | 1 (全文相当確認、除外) |
| 隣接系 (ARMOUR系+FIM/A-D最適性の統合) | `ARMOUR reachability excitation trajectory Fisher information A-optimal D-optimal safe robot manipulator 2025 2026` | WebSearch | 10 |
| 隣接系 (ARMOUR/Provably-Safeコスト関数式、再確認) | `arXiv 2504.21486 Zhang Zhou Vasudevan Section V-B cost function equation` | WebFetch (RSS proceedings PDF) | 1 (式(30)本文確認) |
| 隣接系 (Vantilborghグループ2026後続) | `Vantilborgh Ghent Northwestern inertial parameter identification excitation 2026 arxiv` | WebSearch + arXiv author search | 4 (2605.19029, 2604.01034, 2510.18137, 2412.15756) |
| 隣接系 (Sathyanarayan/Abraham 2026後続) | `Sathyanarayan Abraham Lefebvre Crevecoeur 2026 arxiv excitation inertial parameter` | WebSearch | 5 |
| 隣接系 (roahmlab 2026後続) | `roahmlab Vasudevan 2026 arxiv safe excitation trajectory information matrix payload identification` | WebSearch + roahmlab project page | 1 (プロジェクトページ確認、後続なし) |
| 隣接系 (安全制約+A/D最適性、条件数以外) | `"exciting trajectory" manipulator payload "A-optimality" OR "D-optimal" safety constraint reachability 2025` | WebSearch | 8 |
| 隣接系 (Cho+2024後続) | `Cho recursive least squares log-determinant divergence inertia identification ICRA 2024 follow-up 2025 2026` | WebSearch | 6 |
| 隣接系 (TAG-K確認) | `arXiv 2510.04839 TAG-K Tail-Averaged Greedy Kaczmarz inertial parameter estimation` | WebFetch | 1 (全文相当確認) |
| 隣接系 (空間応用オンライン慣性推定、後続候補) | `Uchida Richard Uno Olivares-Mendez Yoshida online inertia parameter estimation manipulator space 2025` | WebSearch + WebFetch | 1 (arXiv 2512.21886 全文相当確認) |

## Nearest prior work (N=8, 前回iterationの4本+今回新規4本)

| # | Paper (year, venue) | 1-line | Diff level (対 V6r 絞り込み主張) | Diff summary |
|---|---|---|---|---|
| 1 | Fabbiani, Nahata, De Nicolao, Ferrari-Trecate, "Identification of AC Networks via Online Learning", arXiv 2003.06210 (v3, 2021-09) | AC配電網の複素線形admittanceモデルに対し、古典的RLS行列反転補題 (式12c: `Z_t = λ^-1(Z_{t-1} - Z_{t-1}A_t^H(λI+A_tZ_{t-1}A_t^H)^-1 A_tZ_{t-1})`、式13: `F_t = σ^-2 Z_t^-1 = σ^-2(λZ_{t-1}^-1 + A_t^HA_t)`) で Fisher情報行列の逆行列を毎ステップ閉形式更新し、D最適性基準 (式14-16) をオンライン励起入力設計コストに直接組み込む | **method レベルで主張(a)の核心と実質同型** | 候補の (a) が主張する「θ非依存の厳密線形回帰構造ゆえにFIM蓄積をWoodbury型恒等式で毎ステップ閉形式に畳み込む」という数学的機構そのものを、AC電力網識別という別分野で先取りしている。式(12c)(13)は Sherman-Morrison-Woodbury と代数的に同一 (RLSの行列反転補題は Woodbury の特殊形) だが、論文中では "Woodbury" "Sherman-Morrison" の語を明示的に使っていない。対象システムはロボット把持物体ではなく複素admittance行列 (電力網) であり、パラメータもθに対して線形という点で候補の前提 (θ非依存の厳密線形回帰) と構造的に同種。安全制約 (候補の(c)) や単調性に基づく停止判断 (候補の(b))、10パラメータマニピュレータでの実機実証 (候補の(d)) は扱わない。したがって候補の (a) 単体は、数学的機構としては「別分野での既知の閉形式漸化式を、θ非依存線形という特殊構造を持つロボット動力学に移植した」という性格が強まり、(a) 単独の新規性は iteration 1 で確定した Kim+2021 に続き、さらに弱まる |
| 2 | Zhang, Zhou, Vasudevan, "Provably-Safe, Online System Identification", RSS 2025 (arXiv 2504.21486) | ARMOUR到達可能性解析ベースの安全な励起軌道生成、コスト関数は条件数最小化のみ | **method レベルで異なる (再確認)** | Section V-B、式(30)本文を再度直接確認: 「we set the cost function in ARMOUR equal to the condition number of W(k)」と明記。FIM/A-D最適性/蓄積共分散への言及はRelated Workでの他手法[27]引用のみで、この論文自身のコスト関数には含まれない。前回iterationの結論 (「蓄積を計画コストに入れていない」は正確) を再確認。したがって候補の (c) (到達可能性ベース安全制約とFIM系コストの統合) は、この論文単体では先取りされていない。ただしこれは「ARMOUR系のコスト関数をFIM系に置換するのが技術的に容易か」を保証するものではなく、候補側が想定する「コスト関数のみの疎な置換」という実装スコープの妥当性は本ログでは未検証のまま (候補の自己申告する弱点と一致) |
| 3 | (roahmlab, Vantilborghグループの2025-2026後続調査) | roahmlab の project page には arXiv 2504.21486 以降の到達可能性+FIM系統合の後続論文は確認できず。Vantilborgh/Sathyanarayan/Abraham/Lefebvre/Crevecoeurの2025-2026年論文 (2605.19029: Stein Variational DRO制御, 2604.01034: Stein Variational MPC, 2510.18137: 接触学習のためのデータセット構築, 2412.15756: EMによる摩擦同定) はいずれも励起計画・実験設計から離れた方向 (分布的ロバスト制御、データセット構築) に進んでいる | **該当なし (先取りする後続が不在)** | 候補の (c) を先取りする、安全制約付き励起でA/D最適性や蓄積型コストを条件数以外で使う後続・並行研究は、著者コミュニティ内では確認できなかった。これは候補の (c) にとって有利な材料 (=空白領域が実際に空白のまま2026年前半まで継続している) だが、探索範囲が著者ベースの追跡に限定されており、無関係な著者による同種研究を排除できていない点に注意 |
| 4 | Cheng, Huan, "Optimal Stopping for Sequential Bayesian Experimental Design", arXiv 2509.21734 (2025-09) | 逐次ベイズ実験設計における停止判断を、価値ベース (ベイズ決定理論的な期待継続価値との比較) の停止規則として定式化 | **method レベルで異なる (候補(b)の反証候補として調査、除外)** | 「情報量の単調性そのもの」を停止規準に使うのではなく、価値関数の期待継続利得と終端報酬の比較という別の決定理論的枠組みを採用しており、候補の(b) (A最適性 `Tr(F_k^-1)` の単調減少性を停止判断の理論的根拠とする) を先取りしない。方向2 (単調性を停止規準に明示的に使う研究) は本ログの検索範囲では他に見つからず、この空白自体は候補(b)に有利な材料だが、researcher の指摘通り「PSD行列の蓄積によるTr(F^-1)の単調減少」は数学的にほぼ自明な性質であり、それ自体を"停止判断の理論的根拠"として立てることが実質的な方法論的貢献たりうるかは、novelty-checkの守備範囲を超えた評価軸として red-team に引き継ぐべき論点である |
| 5 | Uchida, Richard, Uno, Olivares-Mendez, Yoshida, "Online Inertia Parameter Estimation for Unknown Objects Grasped by a Manipulator Towards Space Applications", iSpaRo 2025 (arXiv 2512.21886, 2025-12) | フローティングベースロボットの運動量保存を用いたオンライン慣性同定の拡張。回帰行列品質向上のための軌道最適化は「今後の課題」と明記 | **problem レベルで隣接、method レベルで無関係** | 候補の (d) (フル10パラメータ・マニピュレータ規模の実機実証) と対象パラメータ次元は重なるが、Woodbury型漸化式・A最適性停止判断・到達可能性安全制約のいずれも扱わず、励起軌道設計自体を将来課題として明示的に留保している。候補にとっては直接の競合ではなく、「この空白が2025年末時点でも埋まっていない」ことの傍証として位置づけられる |
| 6 | Sha, Bhakta, Jiang, Qiu et al., "Tail-Averaged Greedy Kaczmarz for Computationally Efficient and Performant Online Inertial Parameter Estimation" (TAG-K), arXiv 2510.04839 (2026-05更新) | フル10パラメータ剛体慣性推定を、Kaczmarz法変種により行列反転・FIM計算を完全回避して高速に行う推定器 | **method レベルで根本的に異なる系統** | 候補の (d) と同じ「フル10パラメータ・実ロボット/quadrotor規模」を扱うが、行列反転もFIMも使わない別アルゴリズム系統であり、実験計画 (励起軌道設計) 自体を扱わない。候補の (a)(b)(c) のいずれも先取りしない。前回iterationの評価を維持 |
| 7 | Kim+2021 (IFAC, arXiv 2112.10548) | バイオプロセスOED+MPC、θ依存の感度行列によるFIM蓄積漸化式 | **method レベルで異なる (前回iteration結論を維持)** | 前回iterationで確定済み。θ依存のため厳密ではない (非線形再線形化が必要)。候補の (a) の「θ非依存ゆえの厳密性」という主張の相対的な強さは、Kim+2021単独に対しては維持されるが、Fabbiani+2021 (#1) の発見によりθ非依存線形構造での閉形式更新自体は既に別分野に存在することが判明したため、「θ非依存線形回帰への適用」自体の新規性は Kim+2021 との比較でのみ成立していた主張から後退する |
| 8 | Vantilborgh+2025 (arXiv 2510.20483) | 同一ドメイン (把持物体10次元慣性、dual control)、オフラインB-spline一括最適化、FIM瞬時評価のみ | **method レベルで異なる (前回iteration結論を維持)** | 前回iterationで確定済み。レシーディングホライズンでも蓄積漸化式でもない。変更なし |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| Fabbiani+2021 (AC Networks Online Learning) | Yes (arXiv 2003.06210 v3, 2021-09) | 記載未確認 (本ログでは書誌・数式確認のみ、実装リポジトリの有無は未調査) | 新規発見。arXiv ID解決確認済み、WebFetchで書誌・式(12c)(13)を直接確認 |
| Zhang+2025 (Provably-Safe) | Yes (RSS 2025, arXiv 2504.21486) | あり (roahmlab/OnlineSafeSysID、前回確認済み) | 式(30)を今回 RSS proceedings PDF (roboticsproceedings.org/rss21) 経由で再確認 |
| Cheng & Huan 2025 (Optimal Stopping for Sequential BED) | Yes (arXiv 2509.21734, 2025-09) | 記載未確認 | 新規発見。書誌のみ確認、除外理由 (価値ベース停止規則) を本文相当で確認 |
| Uchida+2025 (Online Inertia Estimation, iSpaRo) | Yes (arXiv 2512.21886, 2025-12) | 記載未確認 | 新規発見。書誌・スコープ (将来課題として励起設計を明記) を確認 |
| TAG-K (Sha+2025/2026) | Yes (arXiv 2510.04839, 2026-05最終更新) | 前回iterationで確認済み | 変更なし |
| roahmlab 2026後続 | 確認できず (project pageに2504.21486以降の到達可能性+FIM統合論文なし) | N/A | 「不在の確認」であり実在確認の対象外 |

## Verdict: incremental

**根拠** (2-3文): 候補が絞り込んだ主張のうち、最も具体的で検証可能な (a) 「θ非依存の厳密線形回帰構造ゆえにFIM蓄積をWoodbury型閉形式に毎ステップ畳み込む」という数学的機構は、Fabbiani+2021 (AC電力網識別) が代数的に同一の手法 (古典的RLS行列反転補題、Woodburyと同一の式変形) を、線形回帰構造を持つ別分野の系に既に適用している。これにより (a) 単独の新規性は、Kim+2021 (θ依存で非厳密) との差分に続き、Fabbiani+2021 (θ非依存で厳密だが非ロボット) との差分によっても侵食され、候補の防衛線は「ロボット把持物体の力覚回帰行列という特定構造への初適用」というさらに狭い領域に後退する。一方で (c) (到達可能性ベース安全制約とFIM系コストの明示的統合) と (d) (フル10パラメータ実機実証) を同時に達成した研究は今回の検索でも確認されず、ARMOUR系 (Zhang+2025) のコスト関数が条件数最小化のみであることも式(30)本文で再確認された。(b) (単調性を停止判断の理論的根拠とする) を明示的に主張する先行研究も見つからなかったが、この性質がPSD蓄積からほぼ自明に従うという性格上、独立した方法論的貢献としての強度は疑問が残る。4点の**個別要素はいずれも単独では先取りされていない組み合わせ**が残るため、method レベルでの実質的差分 (evaluation レベルのみ、または表現替えには該当しない) はなお存在するが、(a) の核心的機構が非ロボット分野で代数的に先取りされていた事実は、候補が「新規性の中核」として最も強く依拠していた要素の相対的な強度を明確に下げるものであり、distinct と判定するには根拠が不足する。前回同様、判定に迷う場合はincrementalに倒す規則に従い、incremental を維持する。

**カバーできていない検索角度**: (1) Fabbiani+2021 の実装リポジトリの有無、および同論文がロボティクス分野の後続研究に引用されているか (被引用リストの精査) は未確認。もし既にロボット分野で「Fabbiani型閉形式更新をロボット動力学に応用する」という橋渡し論文が存在するなら、候補の(a)はさらに直接的に先取りされる可能性がある。(2) 制御理論・統計学の教科書的な逐次D最適計画文献 (Fedorov 1972 の原著、Pronzato 2007 Automatica) について、今回もWebSearchでの間接確認に留まり、原著に遡って「線形モデルでのWoodbury型閉形式更新」の明文化を直接確認していない。(3) 産業制御・電力系統工学分野 (Fabbiani+2021の隣接領域) でのオンライン実験設計文献を専門データベース (未接続) で網羅的に検索していないため、Fabbiani+2021に類する先行研究が電力系統以外の線形システム同定分野 (化学プロセス、通信システム等) にも存在する可能性が高い。(4) 候補(b)の「単調性を停止判断の理論的根拠とする」主張について、これが独立した方法論的貢献たりうるかという評価軸 (数学的自明性の指摘) は novelty-check の探索対象外であり、red-team に引き継ぐ。(5) 中国語圏・査読中会議 (CoRL 2026, ICRA 2026早期採録) の未索引プレプリントは対象外。(6) OpenAlex を今回のセッションで実行しておらず、前回iterationとの合算でのみ3系統要件を満たしている点は縮退として明記した通りであり、単独セッションとしての独立した3系統充足はしていない。

## log_path

`/home/ak/workspace/realtime_excitation/output/proposals/novelty/V6r-exact-recursive-excitation.md` (本ファイル自身)

## 参考文献 (今回新規発見分)

- Fabbiani, E., Nahata, P., De Nicolao, G., Ferrari-Trecate, G., "Identification of AC Networks via Online Learning", arXiv:2003.06210 (v3, 2021-09)
- Cheng, X., Huan, X., "Optimal Stopping for Sequential Bayesian Experimental Design", arXiv:2509.21734 (2025-09)
- Uchida, Richard, Uno, Olivares-Mendez, Yoshida, "Online Inertia Parameter Estimation for Unknown Objects Grasped by a Manipulator Towards Space Applications", iSpaRo 2025, arXiv:2512.21886
- Virginillo, Derviškadić, Paolone, "Identification of Power System Dynamic Model Parameters using the Fisher Information Matrix", arXiv:2505.20200 (2025) — 検討したが除外 (有限差分近似FIM、単純な停止規準)
- (前回iteration参照分は `V6-accumulated-fim-online-excitation.md` の参考文献リストを参照)
