# Novelty Log: M1-1 視覚的形状不確実性を力学的励起の優先度に変換する能動計画

## 環境縮退の記録

Semantic Scholar MCP は本セッションで不通 (デプロイ済みツール一覧に存在せず)。
OpenAlex script (`search_openalex.py`) → arXiv API (WebFetch 経由) → WebSearch のカスケードで代替した。
検索系統は 3 系統すべて実行済み (縮退規則の「3 系統未満」には該当しない)。
OpenAlex の一般語クエリ (`shape uncertainty inertial parameter identification excitation`) は
"inertial" が物理学 (慣性振動モード等) にヒットしノイズ化したため、以降は WebSearch と
絞り込みクエリで補正した。citation 数は一部 null (未取得であり 0 ではない)。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 (3DGS 不確実性 × 能動視点) | `"Gaussian Splatting" uncertainty active view` | OpenAlex | 15 |
| 直接系 (補完) | `"Breaking the Epistemic Trap" Active Perception Compound Uncertainty arxiv` | WebSearch | 7 |
| 直接系 (補完) | `NeRF Gaussian Splatting reconstruction uncertainty part segmentation mass distribution robot arXiv` | WebSearch | 8 |
| 構造系 (視覚不確実性→力学的励起の接続) | `shape uncertainty inertial parameter identification excitation` | OpenAlex | 15 (ノイズ大、隣接分野語と衝突) |
| 構造系 (絞り込み) | `"reconstruction uncertainty" robot manipulation grasping` | OpenAlex | 10 |
| 構造系 (絞り込み) | `visual geometric uncertainty guide dynamic excitation trajectory inertial parameter Fisher information manipulator 2026` | WebSearch | 8 |
| 構造系 (絞り込み) | `visual uncertainty guided robot excitation motion inertial parameter estimation` (recent sort) | OpenAlex | 15 |
| 隣接系 (VLM 物性事前 × 制御ループ) | `Phys2Real VLM physical property prior control` | OpenAlex | 5 (ヒットせず、WebSearch で確認) |
| 隣接系 (VLM 物性事前) | `Phys2Real vision language model physical parameter prior robot control arxiv 2025` | WebSearch | 9 |
| 隣接系 (触覚能動探索による重心/質量分布推定) | `shape reconstruction uncertainty mass distribution inertia estimation active grasping 2026` | WebSearch | 10 |
| 隣接系 (PhysQuantAgent 実在確認) | `PhysQuantAgent vision language model mass estimation` | OpenAlex | 2 |

直近 6 ヶ月 (2026-01〜2026-07) の arXiv は "Breaking the Epistemic Trap" (2605, 2026-05),
"FlyAware" (2601, 2026-01), "Active Tactile Exploration for Rigid Body Pose and Shape
Estimation" (2510, 2025-10) 等を通じてカバーした。

## Nearest prior work (N=8)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Phys2Real (Fusing VLM Priors with Interactive Online Adaptation for Uncertainty-Aware Sim-to-Real Manipulation), arXiv 2510.11689, 2025 | 3DGS 幾何再構成 + VLM 物性事前分布 + 相互作用データからのオンライン物理パラメータ推定を ensemble 不確実性定量化で融合し sim-to-real 方策を条件付ける | **method** レベルで異なる (問題設定は近接) | 3DGS 再構成・VLM 物性事前・オンライン推定の三本柱という構成は候補と極めて近いが、不確実性は policy 条件付けのための ensemble 分散であり、励起軌道設計や FIM への写像は行っていない。対象物性も摩擦・質量等の sim パラメータで、慣性テンソルのレグレッサ縮退方向への接続はない。候補の中核 (視覚不確実性→FIM 重み修正) は Phys2Real の scope 外 |
| 2 | PhysQuantAgent: An Inference Pipeline of Mass Estimation for Vision-Language Models, arXiv 2603.16958, 2026 | VLM 推論パイプラインで多視点 RGB-D から質量を推定するベンチマーク・手法 | **problem** レベルで異なる | 視覚→物性推定は一方向の推論であり、能動的な励起・探索行動の計画は扱わない。パーツ不確実性を励起計画に接続する発想がない |
| 3 | GauSS-MI: Gaussian Splatting Shannon Mutual Information for Active 3D Reconstruction, RSS 2025 (arXiv 2504.21067) | 3DGS の再構成不確実性を Shannon 相互情報量として定量化し次善視点選択に使う | **problem** レベルで異なる | 候補が why-now で明示的に依拠する enabler そのもの。用途は視点選択のみに限定され、力学的パラメータや励起軌道には接続していないことを WebFetch で確認 (要旨に力学関連の言及なし) |
| 4 | Next Best Sense: Guiding Vision and Touch with FisherRF for 3D Gaussian Splatting, ICRA 2025 | FisherRF (Fisher 情報ベースの視覚不確実性) で次善視点・次善タッチ位置を統合的に選択 | **method** レベルで近接、**problem** レベルで異なる | 視覚不確実性を Fisher 情報の言語で扱い触覚行動選択に接続する点は候補の設計思想 (不確実性の情報量的統一) と類似。ただし対象は形状補完のためのタッチ位置選択であり、剛体慣性パラメータのレグレッサ縮退方向や FIM 重み行列には接続しない |
| 5 | Active Visuo-Haptic Object Shape Completion (2022, arXiv 2203.09149) | IGR による形状再構成不確実性を計算し、不確実性の高い箇所を優先して触覚探索する (Act-VH) | **problem** レベルで異なる | 「視覚不確実性が高い箇所を物理的相互作用の優先度に変換する」という骨格は候補と同型だが、対象は純粋幾何形状の補完であり、力学パラメータ (質量・慣性) には一切接続しない。候補の新規性主張の型そのものが 2022 年時点で幾何領域では先例を持つことを示す |
| 6 | Learning to Double Guess: An Active Perception Approach for Estimating the Center of Mass of Arbitrary Objects, arXiv 2502.02663, 2025 | F/T センサ + BNN 不確実性定量化で、情報の多い相互作用行動をグリッドサーチ+スコアリングで能動選択し重心を推定 | **method** レベルで異なる | 能動的な不確実性駆動の物性推定という目的は共有するが、視覚的 3D 再構成 (NeRF/3DGS) を一切使わず、力覚のみで完結する。視覚→力学の接続という候補の核が欠落 |
| 7 | Nadeau+ 2023, The Sum of Its Parts (HPS), ICRA 2023 (既知周辺文献 hub) | 視覚パーツ分割で未知数をパーツ質量に縮約し、低速動作でも全慣性パラメータ同定を可能にする | **method** レベルで異なる | 候補の中核主張が直接依拠する「パーツ構造由来の力学的縮退」の知見そのものだが、視覚は励起の代替(依存低減)として使われ、視覚側の不確実性を励起側の重み付けに使う双方向ループは持たない。Gap 4 として既存サーベイが名指しした空白と一致 |
| 8 | Breaking the Epistemic Trap: Active Perception Under Compound Uncertainty, arXiv 2605.26627, 2026-05 | 状態不確実性と動力学不確実性の複合 (Epistemic Trap) を、動力学情報を能動的に求める行動と κ 不確実性定量化で緩和する強化学習の枠組み | **problem** レベルで異なる | 「複数種の不確実性を単一の情報量言語で統合する」という抽象度では類似するが、対象はロコモーションの状態推定/動力学シフトであり、3DGS 形状不確実性や剛体慣性パラメータの励起設計とは無関係。直近 (2026-05) の competing framing として認識しておく価値はあるが直接の先行研究ではない |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| Phys2Real | Yes (arXiv 2510.11689, 2025-10) | プロジェクトページ言及あり (WebSearch 経由、URL 未確認) | 候補の自己申告通り、視覚→力学 (物性事前→制御ループ) の直接統合を先行して行っている。候補との差別化点 (不確実性の FIM 変換) は Phys2Real の範囲外であることを本ログで確認 |
| PhysQuantAgent | Yes (arXiv 2603.16958, 2026) | VisPhysQuant ベンチマークと共に公開 (既存サーベイ Catalogue に記載済み) | 質量推定パイプラインのみ。励起計画・能動制御ループへの統合はなし |
| GauSS-MI (why-now の根拠論文) | Yes (RSS 2025, arXiv 2504.21067) | あり (RSS 2025 採録) | 候補が why-now で名指しする Shannon 相互情報量による 3DGS 不確実性定量化。実在・用途 (次善視点選択限定) を確認 |
| HPS (Nadeau+ 2023) | Yes (既存サーベイ hub 論文、ICRA 2023) | プロジェクトページ・データセット公開済み | 既存サーベイで実在・詳細確認済み。再検証不要 |

## Verdict: distinct

**根拠** (2-3 文): 「視覚的形状不確実性 (3DGS/NeRF 由来) を力学的励起軌道の FIM 重み行列に情報量として直接変換し、視覚→力学の双方向ループを構成する」という具体的なメカニズムに一致する先行研究は 3 系統の検索で発見できなかった。最も近い Phys2Real は 3DGS + VLM 物性事前 + オンライン推定という構成要素は共有するが、不確実性を励起計画のコスト関数に組み込む設計を持たず (method レベルで差分)、Active Visuo-Haptic Shape Completion / Next Best Sense は「不確実性が高い箇所への能動探索」という骨格を先取りするが対象が幾何形状または触覚位置選択に留まり慣性パラメータのレグレッサ縮退方向には接続しない (problem レベルで差分)。ただし候補の自己申告通り、視覚由来の物性事前を制御ループに組み込む発想自体の新規性は Phys2Real・Nadeau+2023 により大きく先取りされており、候補の novelty は「不確実性を FIM 重み行列の言語に変換する」という接続様式の具体性に強く依存する薄い distinct である。

**カバーできていない検索角度**: (1) ロボティクス以外の分野 (医療画像・SLAM) での「再構成不確実性→計測計画の情報量的変換」の一般形 (active perception under uncertainty as information-theoretic sensor placement) は未探索。この一般形に先行例があれば、候補の新規性は「ドメイン変更 (幾何→力学)」の domain-transfer 型に格下げされうる。(2) 中国語圏・査読中会議 (CoRL 2026 submission, ICRA 2026 早期採録) の未索引プレプリントは OpenAlex/arXiv の索引ラグにより見落としている可能性がある。(3) GauSS-MI と HPS を明示的に接続する構想が著者コミュニティ内 (Nadeau のグループの後続 arXiv や workshop paper) に存在しないかは、著者名を軸にした snowballing を実施していないため未確認。(4) 特許・産業界の非学術文献は対象外。

## 参考文献

- Phys2Real: Fusing VLM Priors with Interactive Online Adaptation for Uncertainty-Aware Sim-to-Real Manipulation, arXiv:2510.11689
- PhysQuantAgent: An Inference Pipeline of Mass Estimation for Vision-Language Models, arXiv:2603.16958
- GauSS-MI: Gaussian Splatting Shannon Mutual Information for Active 3D Reconstruction, RSS 2025, arXiv:2504.21067
- Next Best Sense: Guiding Vision and Touch with FisherRF for 3D Gaussian Splatting, ICRA 2025, DOI 10.1109/icra55743.2025.11127233
- Active Visuo-Haptic Object Shape Completion, arXiv:2203.09149
- Learning to Double Guess: An Active Perception Approach for Estimating the Center of Mass of Arbitrary Objects, arXiv:2502.02663
- Nadeau+ 2023, The Sum of Its Parts: Visual Part Segmentation for Inertial Parameter Identification of Manipulated Objects, ICRA 2023 (既存サーベイ hub 参照: `literature/surveys/inertial-parameter-identification-manipulated-objects.md`)
- Breaking the Epistemic Trap: Active Perception Under Compound Uncertainty, arXiv:2605.26627
