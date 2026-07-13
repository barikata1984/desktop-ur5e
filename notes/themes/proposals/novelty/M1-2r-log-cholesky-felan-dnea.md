# Novelty Log: M1-2r 把持物体の劣決定・単一視点観測下でのlog-Cholesky学習推定

## 環境縮退の記録

Semantic Scholar MCP は本セッションで不通。OpenAlex script (`search_openalex.py`)・arXiv API (WebFetch 経由)・WebSearch のカスケードで代替した。
OpenAlex script は一般語クエリ (例: `"underdetermined" inertial parameter identification`) でノイズの多いヒット (無関係分野の論文) を返す傾向が強く、本ログでは実質的にヒット精度の高かった WebSearch と、個別候補の WebFetch 深掘りを主軸に据えた。検索系統は 3 系統以上実施しているため、skill の縮退規則 (3 系統未満は distinct 禁止) には抵触しない。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"log-Cholesky" neural network inertial parameter` | OpenAlex | 5 |
| 直接系 | `Sutanto "Encoding Physical Constraints" Newton-Euler differentiable network log-Cholesky 2020` | WebSearch | 10 |
| 直接系 | `Floating-Base Deep Lagrangian Networks 2025 MuJoCo XLA DNEA arXiv` | WebSearch | 8 |
| 直接系 | `"log-Cholesky" neural network grasped object inertial parameter identification single force-torque sensor` | WebSearch | 5 |
| 構造系 | `learning-based grasped object inertial parameter estimation wrist force-torque sensor slip contact varying per trial uncertainty` | WebSearch | 8 |
| 構造系 | `neural network structured physically consistent inertial parameter estimation manipulated object teleoperation dataset` | WebSearch | 9 |
| 構造系 | `"underdetermined" inertial parameter identification single-shot grasp neural network structural prior physically consistent 2025 2026` | WebSearch | 9 |
| 隣接系 | `score-based posterior estimation physically consistent inertial parameters underdetermined single observation object` | WebSearch | 9 |
| 隣接系 | `"DeLaN" OR "Deep Lagrangian Network" payload object identification single grasp trial neural network` | WebSearch | 10 |
| 隣接系 | `grasped object inertial parameter uncertainty quantification neural network amortized inference single trial no repeated grasp` | WebSearch | 8 |
| 隣接系 | `GELLO teleoperation grasped object inertial parameter identification learning imitation MuJoCo` | WebSearch | 10 |
| 深掘り (WebFetch) | arXiv 2605.17681 (PRIME), 2507.15604 (Hand Guiding), 2409.09850 (Contact Robots), 2512.21886 (Space RLS), GNP (ICRA 2024) | WebFetch | 5 論文個別確認 |
| OpenAlex 補助 | `Sutanto encoding physical constraints differentiable Newton-Euler`, `DeLaN Newton-Euler payload identification neural network grasp`, `differentiable physics learned inertial parameter one-shot grasp uncertainty` | OpenAlex script | 20+3+20 (大半ノイズ、分野外ヒット) |

3 系統 (直接系・構造系・隣接系) をいずれも複数クエリで実施済み。直近6ヶ月圏内の arXiv (2601–2605 台の ID) も隣接系検索の中で複数件確認している (PRIME 2605, Space RLS 2512, Hand Guiding 2507 など)。

## Nearest prior work (N=7)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Sutanto+ 2020 (L4DC), "Encoding Physical Constraints in Differentiable Newton-Euler Algorithm" (DNEA) | NN 出力を log-Cholesky 空間に写像し微分可能 Newton-Euler でトルク誤差を逆伝播、ロボット本体の動力学パラメータを学習 | problem | 候補が明示的に baseline として認める設計元。対象はロボット本体で、同一システムを多様な運動で反復観測できる設定。candidate はこの前提が崩れる把持物体設定を problem として新設する主張であり method 自体は継承 |
| 2 | Schulze+ 2025 (arXiv 2510.17270), "Floating-Base Deep Lagrangian Networks" (FeLaN) | DNEA の設計を floating-base 系 (脚型・ヒューマノイド) に拡張し MuJoCo XLA 上で DNEA Log を実装、Go2/Talos で検証 | problem | 対象はロボット自身のリンク・floating base であり、把持物体でも単一センサでもない。candidate が「未着手」と主張する対象 (未知把持物体・単一FT・一回性観測) をカバーしない |
| 3 | Noseworthy, Shaw, Kessens, Roy 2024 (ICRA), "Amortized Inference for Efficient Grasp Model Adaptation" (Grasp Neural Processes, GNP) | 未知物体の質量・重心・摩擦の事後分布を、インタラクション列からアモータイズド推論 (NN が事後分布を予測) で推定し、不確かさを利用した把持適応を行う | method | 「毎回異なる未知物体を単一の(または少数の)インタラクションから学習ベースで事後分布として推定する」という劣決定設定への対処は candidate と同型。ただし推定対象は質量・重心・摩擦でありIxx等の慣性テンソルの物理的整合性 (log-Cholesky 等) は明示的に扱っていない。剛体力学 (Newton-Euler) を微分可能に組み込む decoder ではなく action-feasibility を予測するタスク特化 decoder である点で method レベルの違いが残るが、「事後分布推定 + amortization による毎試行非繰り返し観測への対処」という candidate の核心アイデアの先行例として最近接 |
| 4 | Uchida, Richard, Uno, Olivares-Mendez, Yoshida 2025 (arXiv 2512.21886), 宇宙ロボット向け把持物体オンライン慣性同定 | RLS + log-determinant 発散正則化により擬慣性行列の物理的整合性を保ちつつ 10 パラメータをオンライン推定。運動量ベースレグレッサで加速度ノイズを回避 | method | NN を一切使わず古典的再帰最小二乗 (RLS) である点で method レベルで明確に異なる。ただし「劣決定な励起下での把持物体オンライン推定」という problem 設定は candidate と重なり、log-determinant 正則化という擬慣性行列ベースの整合性強制は log-Cholesky と代替関係にある競合手法として比較対象になる |
| 5 | Hartwig, Lienhardt, Henrich 2025 (arXiv 2507.15604), "Estimation of Payload Inertial Parameters from Human Demonstrations by Hand Guiding" | 人手ガイダンスの非接触区間から質量・重心・慣性テンソルを推定。質量は正確だが重心・慣性テンソルはノイズと励起不足の影響を受けると自己申告 | problem | 「一回性・低励起の人操作由来データからの把持物体同定」という劣決定設定は candidate と共通するが、NN による学習ベース推定ではなく古典的回帰の枠内に留まる。励起不足の影響を明示的な限界として認めており、candidate が主張する「決定論的単一点推定は機能しない」という仮説の傍証になりうる |
| 6 | Khorshidi, Dawood, Nederkorn, Bennewitz, Khadiv 2024/2025 (arXiv 2409.09850), "Physically-Consistent Parameter Identification of Robots in Contact" | LMI による物理的整合性を課しつつ接触中のロボット本体パラメータを関節電流から同定 (接触力センサ不要) | problem | 対象はロボット本体 (Spot) であり把持物体ではない。物理的整合性の定式化 (LMI) が log-Cholesky と異なる路線である点も method レベルの相違。candidate の対象ドメイン外 |
| 7 | Kang, Ren, Pang, Xiong 2026 (arXiv 2605.17681), "PRIME: Physically-consistent Robotic Inertial and Motion Estimation" | MAP 定式化で接触力・キネマティクス・物理的整合な慣性パラメータを同時推定、脚型・ヒューマノイドの移動運動が対象 | problem | 対象は脚型ロボットの移動運動における接触力付き軌道復元であり、把持物体の同定ではない。NN 構造・log-Cholesky 使用の有無は abstract からは確認不可 (要 PDF 深掘りだが対象ドメインの相違で除外根拠として十分) |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| DNEA (Sutanto+ 2020, L4DC) | 確認済み (arXiv 2001.08861, MLR proceedings v120) | Papers with Code に記載あり (具体的 repo URL は本セッションで未特定) | log-Cholesky による剛体正定性制約と微分可能 Newton-Euler の組み合わせを提案した原著として実在確認 |
| Floating-Base DeLaN / FeLaN (Schulze+ 2025) | 確認済み (arXiv 2510.17270) | 公開実装あり: https://github.com/schulze18/felan (ICRA 2026 向け icra_2026 ブランチに DNEA Log 実装含む) | 候補記述の「MuJoCo XLA 上で DNEA Log を実装済み」は WebSearch 結果と一致、実在確認 |

候補本文が baseline として明示的に名指すのはこの 2 本のみであり、いずれも実在・実装ありと確認できた。

## Verdict: incremental

**根拠**: DNEA (Sutanto+ 2020) と FeLaN (Schulze+ 2025) はいずれもロボット本体・floating-base 側の同定を対象としており、候補が主張する「未知把持物体・単一 FT センサ・一回性観測」という problem 設定そのものは、この 2 論文の直系には存在しない。しかし、この problem 設定 (毎試行で対象実体が変わる劣決定観測から NN が事後分布ないし物理的整合パラメータを学習ベースで推定する) には Grasp Neural Processes (Noseworthy+ 2024) という method レベルで強く重なる先行研究が存在する。GNP は「同一物体を繰り返し観測できない」設定を前提に amortized inference で対処しており、候補の自己申告する最大の弱点 (「FeLaN のコードにデータセットを差し替えるだけで再現できる可能性」) を裏返すと、GNP は「データセットを差し替える」以上の設計変更 (event-driven な事後分布推定への転換) を既に別系譜で実証済みであることを意味する。候補が追加する差別化要素 (慣性テンソルの log-Cholesky 物理的整合性、剛体 Newton-Euler を明示的に組み込んだ微分可能力学、力覚単一センサでの慣性テンソル同定) は GNP がカバーしない部分であり、method レベルで完全な重複ではないが、「劣決定・非繰り返し観測に対する学習ベース事後分布推定」という中核アイデアの新規性主張は独占できない。

**カバーできていない検索角度**: (1) log-Cholesky パラメータ化を明示的に維持しつつ Grasp Neural Processes 的な amortized 事後分布推定を組み合わせた論文の有無は未検証 (この交差点が実際に空白かどうかは確認できていない)。(2) FT300-S のような単一 6 軸力覚センサに限定した学習ベース慣性テンソル同定 (質量・重心止まりでなくフルテンソル) の先行研究を網羅的に洗えていない — 検索は英語クエリのみで、中国語圏・日本語圏の学会論文 (JSME, RSJ 等) は不検索。(3) 2026年上半期の非 arXiv preprint (RSS/ICRA/IROS 2026 の accepted だが未公開版) は WebSearch の索引遅延により漏れている可能性がある。(4) Semantic Scholar MCP 不通のため、DNEA・FeLaN・GNP の被引用ネットワークからの forward citation 追跡 (「DNEA を引用して把持物体に適用した論文」の直接検索) を実施できておらず、この経路での取りこぼしが最大のリスクとして残る。
