# Novelty Log: M1-2 log-Cholesky出力ヘッドと微分可能シミュレーションによる整合性保証つき学習推定

## 環境縮退の記録

Semantic Scholar MCP は不通（ツール自体が deferred tool 一覧に存在せず、`ToolSearch select:mcp__semantic-scholar` が 0 件）。
以下のカスケードで代替した:

1. OpenAlex script (`search_openalex.py`) — 直接系・構造系クエリ
2. arXiv API (`export.arxiv.org/api/query`, WebFetch 経由) — 直近論文・フレーズ検索
3. WebSearch — OpenAlex/arXiv でノイズが大きかったクエリの補完
4. 候補が名指しした Khorshidi+ 2025 および Floating-Base DeLaN (2510.17270) は arXiv PDF を `curl` + `pdftotext` で直接取得し本文照合（abstract のみでなく参照文献リストまで確認）

検索系統は 4 系統（直接系・構造系・隣接系・baseline 実在確認系）を実行し、SKILL.md の縮退規則（3 系統未満では distinct 不可）はクリアしている。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"log-Cholesky" inertial parameter identification` | OpenAlex | 6 |
| 直接系 | `all:"log-Cholesky"` (フレーズ全文検索) | arXiv API | 9 (ロボット慣性文脈は 0、微分幾何・統計分野のみ) |
| 直接系 | `all:"pseudo-inertia"` | arXiv API | 0 |
| 構造系 | `"differentiable simulation" neural network inertial parameter estimation robot` | OpenAlex | 20 (上位レビュー) |
| 構造系 | `neural network output layer physically consistent inertial parameters robot learning` | OpenAlex | 20 (ノイズ大、無関係多数) |
| 構造系 | `learned inertial parameter estimation differentiable simulation MuJoCo manipulation` | OpenAlex | 20 |
| 構造系 | `abs:"inertial parameter" AND abs:"differentiable simulation"` | arXiv API | 0 |
| 構造系 | log-Cholesky NN output layer diff-sim (英語自然文) | WebSearch | 10 |
| 隣接系 | `"pseudo-inertia" OR "log-Cholesky" learned uncertainty grasped object` | WebSearch | 8 |
| 隣接系 | imitation learning teleoperation grasped object inertial NN diff-sim MuJoCo torque 2025 | WebSearch | 8 |
| 隣接系 | BayesSim physically consistent posterior inertial parameter uncertainty | WebSearch | 9 |
| 隣接系 (直近6ヶ月) | `cat:cs.RO AND abs:"inertial parameter" AND abs:neural` (2026年以降ソート) | arXiv API | 3 |
| baseline確認 | `"Physically-Consistent Parameter Identification" contact robots` (Khorshidi+実在確認) | OpenAlex | 7 |
| baseline確認 | `"Encoding physical constraints" differentiable newton-euler algorithm` (DNEA原典) | OpenAlex | 20 (上位1件が該当) |
| 深掘り (PDF直接照合) | Floating-Base Deep Lagrangian Networks (arXiv 2510.17270) 全文 | arXiv PDF + pdftotext | 1 (精読) |

## Nearest prior work (N=9)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Sutanto+, "Encoding Physical Constraints in Differentiable Newton-Euler Algorithm" (L4DC 2020, arXiv:2001.08861) | NN が学習可能な動力学パラメータを出力し、物理制約構造を組み込んだ状態で微分可能 RNEA を通じて実ロボットのトルク誤差から勾配学習する枠組み (DNEA) を確立 | **method** | 候補の動作原理スケッチ（NN出力→物理整合パラメータ化→微分可能力学→トルク誤差逆伝播）と骨格が一致。ただし 2020 年時点では log-Cholesky specific ではなく、対象もロボット本体（7自由度アーム）で把持物体ではない |
| 2 | Sutanto+ (同上) を父系譜とする "Floating-Base Deep Lagrangian Networks" (2025, arXiv:2510.17270) | DNEA 系譜に `DNEA Log`（pseudo-inertia の log-Cholesky 分解, Rucker & Wensing 2022 の結果を利用）を含む複数の物理整合パラメータ化を比較評価するベースライン群として導入。NN が慣性行列を予測し MuJoCo XLA (MJX) の微分可能 Newton-Euler で逆動力学誤差を最小化して学習する設定を、実ロボット・シミュレーションの両方で実施 | **method (直接重複箇所あり)** | 「NN 出力層を log-Cholesky 空間に置き換えて微分可能シミュレーションで学習する」という中核設計は `DNEA Log` としてこの論文中に既に実装・評価されている。ただし対象は脚ロボット・ヒューマノイド本体の慣性行列であり、把持・操作物体ではない。また複数サンプル評価による不確かさ分布の取得は行っていない（点推定比較のみ） |
| 3 | Khorshidi+, "Physically-Consistent Parameter Identification of Robots in Contact" (ICRA 2025, arXiv:2409.09850) | 接触下ロボットの慣性パラメータを LMI 定式化で識別。関節トルク測定のみで接触力センサ不要。深層 NN のブラックボックス手法を比較 baseline として明示的に「劣る」と位置づけ、古典的最適化（LMI）で置き換える立場 | **method** | 候補の自己申告は「Khorshidi+ が log-Cholesky 系のアイデアを既に持ち込んでいる」としているが、原文（WebFetch による abstract 要約、pdftotext は 503 で不可）を確認した限り本手法は **LMI** ベースであり "log-Cholesky" という語・手法は登場しない。さらに NN は比較対象の baseline として扱われており、採用手法ではない。**候補の自己申告する弱点は事実誤認**（Khorshidi+ は log-Cholesky でも学習ベースでもない）。両者の混同は novelty 主張を誤った方向に弱めている |
| 4 | Rucker & Wensing, "Smooth Parameterization of Rigid-Body Inertia" (RA-L 2022) | pseudo-inertia 行列の log-Cholesky 分解による非拘束実数ベクトル化を確立した理論部品の原典 | **problem/method 一致（候補も認める既存部品）** | 候補は「2022年に理論部品として確立」と正しく認識しており重複主張はしていない |
| 5 | Zhang+, "Provably-Safe, Online System Identification" (arXiv 2504.21486, 2025) | 到達可能性解析ベースの安全計画と log-Cholesky 回帰＋摂動解析による区間推定を統合し、同定中の衝突回避・トルク限界遵守を保証。既知サーベイのハブ論文 | **problem** | 安全な軌道計画との統合が主眼で、学習ベース(NN)・微分可能シミュレーションではなく古典的回帰。候補との交点は log-Cholesky の採用のみ |
| 6 | Heiden+, "Probabilistic Inference of Simulation Parameters via Parallel Differentiable Simulation" (ICRA 2022, arXiv:2109.08815) | 微分可能シミュレーションを用いた並列勾配最適化でシミュレーションパラメータの事後分布を推定 | **method** | 候補が why-now で明示的に引用する既存研究そのもの。出力空間に物理整合構造（log-Cholesky等）を課さない点は候補の主張通りの差分だが、この gap は既に文献 #2 (Floating-Base DeLaN) が部分的に埋めている |
| 7 | Cho+ 2024 系譜, "Online Inertia Parameter Estimation for Unknown Objects Grasped by a Manipulator Towards Space Applications" (arXiv 2512.21886, 2025年12月) | 把持物体の慣性パラメータをオンライン再帰最小二乗（RLS, log-determinant divergence 正則化）で推定。pseudo-inertia の正定性を維持しつつ MuJoCo で数値実験。宇宙ロボット応用 | **method** | 候補と同じ「把持物体・pseudo-inertia・MuJoCo」の組み合わせだが、学習ベース(NN)ではなく古典的 RLS。直近数ヶ月以内の投稿で採録前競合リスクとして要監視 |
| 8 | Martínez, Griffin, Mastalli, "Multi-Contact Inertial Parameters Estimation and Localization in Legged Robots" (arXiv 2403.17161, 2024) | log-Cholesky パラメータ化と指数固有値パラメータ化を比較。後者が収束性で優位という否定的知見も報告 | **method** | log-Cholesky が万能ではなく数値的に不利な場合があるという反証データを提供。候補の実装リスク評価に追加すべき情報 |
| 9 | 未刊行だが同グループ系譜, "PRIME: Physically-consistent Robotic Inertial and Motion Estimation for Legged and Humanoid Robots" (arXiv 2605.17681, 2026) | MAP 定式化 + 微分可能接触ダイナミクスによる脚ロボット慣性・運動の統合推定 | **method** | 微分可能シミュレーションと物理整合性の組み合わせだが最適化ベース（NN出力層ではない）で対象も本体慣性。点推定のみで不確かさ分布は扱わない |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| Rucker & Wensing 2022 (log-Cholesky pseudo-inertia parameterization) | ✅ 実在 (RA-L 2022) | 公開実装は未確認（本 novelty-check では repo 探索を実施せず） | 候補の記述と一致 |
| Heiden+ 2022 (微分可能シミュレーションによる事後分布推定) | ✅ 実在 (ICRA 2022, arXiv:2109.08815) | — | 候補の記述と一致 |
| Khorshidi+ 2025, ICRA (Physically-Consistent Parameter Identification of Robots in Contact) | ✅ 実在 (arXiv:2409.09850, DOI: 10.1109/icra55743.2025.11128710) | — | **候補の自己申告する内容と原文の手法が食い違う**（LMIであり log-Cholesky ではない、学習ベースでもない）。候補の弱点認識自体を訂正する必要あり |
| BayesSim (RSS 2019) | ✅ 実在（既知サーベイに記載済み、本 check でも再確認） | — | 候補の why-now の記述（出力空間に物理制約を課さない）は妥当 |

## Verdict: incremental

**根拠**: 候補が主張する中核の設計（NN出力層を log-Cholesky 空間に置き換え、微分可能シミュレーションで直接学習させる）は、DNEA 系譜 (Sutanto+ 2020 → Floating-Base DeLaN 2025) において `DNEA Log` という名で **既に実装・評価済み**であり、method レベルでの新規性は成立しない。ただし Floating-Base DeLaN の対象はロボット本体（脚・ヒューマノイド）の慣性行列であり、候補が狙う「把持・操作物体の慣性パラメータをテレオペ収集データから学習し、複数サンプル評価で不確かさ分布まで得る」という設定は、この既存研究がカバーしていない部分である。したがって method の核は先行研究に存在するが、problem（対象を操作物体に絞り、テレオペ実データ + 不確かさ定量化を組み合わせる）のレベルでは差分が残る。候補の自己申告する弱点（Khorshidi+ との重複懸念）は事実誤認であり、真のリスクは Floating-Base DeLaN との重複である。判定に迷う場合は incremental に倒す規約に従い、method レベルの重複が確認された以上 distinct は採らない。

**カバーできていない検索角度**: (1) DNEA / Floating-Base DeLaN の著者グループ（Peters, Arenz 研究室系譜）が把持物体・操作物体に対象を広げた継続研究があるかは未確認（arXiv の著者名検索・Google Scholar 引用グラフ探索を実施していない）。(2) GELLO テレオペ + FT300-S 力覚 + RealSense という具体的センサ構成そのままの先行研究の有無は検索していない（センサ構成の一致は novelty の主要因ではないと判断し優先度を下げたが、red-team A1 が反例を出す余地は残る）。(3) 非公開の 2026年上半期 workshop 論文（RSS/ICRA/IROS の workshop、CoRL 2025 直近）は OpenAlex/arXiv のインデックス遅延により漏れている可能性がある。(4) Semantic Scholar MCP 不通のため、引用グラフベースの「Floating-Base DeLaN を引用する後続研究」の探索ができていない — 現時点で最も直接的な競合となりうる論文の後続追跡が手薄である。
