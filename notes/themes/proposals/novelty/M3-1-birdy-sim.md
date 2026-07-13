# Novelty Log: M3-1 操作物体版 BIRDy — モジュール式物理キットと sim 併設による共通同定ベンチマーク

## 環境フォールバック（縮退の記録）

Semantic Scholar MCP 不通のため、OpenAlex script（`search_openalex.py`）、arXiv API（`export.arxiv.org/api/query`、WebFetch 経由）、WebSearch の 3 経路で代替した。
Semantic Scholar 特有の Citation Graph 探索（本候補と引用関係にある論文の芋づる式発見）が欠落しており、これは「カバーできていない検索角度」として引き継ぐ。
検索系統は 3 系統以上実行しており、縮退規則（3 未満なら distinct 不可）には抵触しない。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"inertial parameter" benchmark manipulated object dataset` | OpenAlex | 20 |
| 直接系 | `benchmark dataset inertial parameter identification manipulated object 3D printed ground truth 2025` | WebSearch | 10 |
| 直接系 | `abs:"inertial parameter" AND abs:benchmark AND abs:manipulat`（arXiv API） | arXiv (WebFetch, 429で不通→WebSearch側でカバー) | — |
| 直接系 | `abs:"inertial parameter identification"`（直近ソート） | arXiv API (WebFetch) | 4（2025-2026 全件） |
| 構造系 | `"BIRDy" inertial parameter identification toolbox` | OpenAlex | 4 |
| 構造系 | `"BIRDy" benchmark extension manipulated object payload identification` | WebSearch | 10 |
| 構造系 | BIRDy GitHub README 直接確認（スコープ・拡張予定） | WebFetch (github.com/TUM-ICS/BIRDy) | 1（README全文） |
| 構造系 | `FIGAROH toolbox Nguyen dynamic identification geometric calibration robots humans Humanoids 2023` | WebSearch | 10 |
| 隣接系 | `3D printed modular inertial parameter ground truth object dataset robot` | OpenAlex | 20（ノイズ多、無関係） |
| 隣接系 | `known inertial properties test object dataset robot manipulation calibration payload` | OpenAlex | 20（ノイズ多、無関係） |
| 隣接系 | `modular weight kit interchangeable known mass position 3D printed calibration object robot dynamics identification hardware` | WebSearch | 10 |
| 隣接系 | `DIODEM Bachhuber Lehmann Seel dataset kinematic chain IMU 3D printed segments inertial parameters` | WebSearch + OpenAlex | 8 |
| 隣接系 | `Nadeau Giamou Kelly 20 tools dataset ground truth inertial parameters point cloud github release` | WebSearch | 10（GitHub実装確認） |
| 隣接系 | `standardized excitation trajectory F/T sensor payload inertia benchmark MuJoCo sim2real UR5e evaluation protocol 2025 2026` | WebSearch | 8 |
| 隣接系 | `cross-method comparison payload inertia estimation unified evaluation protocol robot arm` | OpenAlex | 20（ノイズ多、無関係） |

## Nearest prior work (N=7)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Leboutet+ 2021, Applied Sciences（BIRDy） | ロボット本体の動力学同定 17 手法を統一比較する OSS Matlab ツールボックス | **problem** | 対象がロボット本体（リンク）でシミュレーションのみ（GitHub README で実機ハードウェア非搭載を確認）。操作物体は扱わない。候補は「BIRDy に対応物が無い操作物体側」を埋めるものであり、直接の重複ではなく candidate 自身が明示する起点 |
| 2 | Nadeau, Giamou, Kelly (ICRA 2023)（The Sum of Its Parts） | CAD 由来の 20 種工具の watertight mesh・点群・正解慣性パラメータ・パーツラベル付きデータセットを公開 | **method** | 正解値は CAD からの解析計算であり、物理的な3Dプリント錘キット・FTセンサでの実励起・統一評価ハーネスの提供は無い。候補が明示する「萌芽」の位置づけと一致し、候補の method（物理ハードウェア較正 + sim 併設 + 固定インターフェース評価ハーネス）はこれを拡張する新規要素 |
| 3 | Bachhuber, Lehmann, Weygers, Seel (Scientific Data 2025)（DIODEM） | 3Dプリント5セグメント運動連鎖キット + IMU/光学モーキャプによる、機械的に既知運動学を持つ正解値付きデータセット | **problem** | 対象が関節運動学（キネマティクス・姿勢推定）であり、力学的慣性パラメータ（質量・重心・慣性テンソル）の同定ではない。FTセンサ・励起軌道・慣性テンソル正解値という候補の中核要素を持たない |
| 4 | Nguyen+ (Humanoids 2023)（FIGAROH） | ロボット・人体の幾何校正 + 動力学同定を統合する Python OSS ツールボックス、励起姿勢自動生成 | **problem** | 対象がロボット本体・人体であり、把持・操作物体（ペイロード）の同定は扱わない。BIRDy 後継的だが同じスコープの限界を引き継ぐ |
| 5 | TUM-ICS/BIRDy GitHub リポジトリ（実装確認） | BIRDy のスコープは「ロボット構造（Denavit-Hartenberg パラメータ）」に限定、payload・操作物体拡張の言及なし | **problem** | 拡張予定の記載もなく、候補が主張する「対応物の不在」を裏付ける |
| 6 | Baek, Peng, Gupta, Ramos (arXiv 2309.09810, wheeled humanoid) | Real-to-Sim 適応（ロボット同定 + Gaussian Process）で正解値取得コストを回避し、約0.1秒のオンライン推定を実現 | **method** | 正解値をシミュレーション内で調達し実物体の物理較正を回避する戦略。候補とは正解値取得の設計思想が逆（候補は実物体を物理的に較正する） |
| 7 | Khorshidi, Dawood, Nederkorn, Bennewitz, Khadiv (arXiv 2409.09850, 2025年改訂) | 接触力センサ無しで関節トルクのみからロボット本体の物理的整合慣性パラメータを同定 | **problem** | 対象がロボット本体（接触中の脚ロボット）であり操作物体ではない |

## Baselines verified

候補提案文中に named baseline としての具体的先行手法名（OLS/RTLS/GEO/PMD/log-Cholesky 等）は列挙されているが、これらは survey の Paper Catalogue に既に実在確認済みのハブ論文由来（Kubus+2008, Nadeau+2022, Zhang+2025 等）であり、本候補文書内で新規 baseline として名指しされているのは主に "Nadeau+2023 の 20種工具データセット" と "BIRDy" の 2件。

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| BIRDy (Leboutet+ 2021) | 実在確認済み（DOI 10.3390/app11094303） | あり（GitHub: TUM-ICS/BIRDy, RobotExplore/BIRDy フォーク） | ロボット本体限定・sim限定と確認 |
| Nadeau+2023 20種工具データセット | 実在確認済み（arXiv 2302.06685, ICRA2023） | あり（GitHub: utiasSTARS/inertial-identification-with-part-segmentation） | メッシュ・点群・正解慣性パラメータ・segmentation labels を公開済み |

## Verdict: distinct

**根拠**: 最近接7本のうち、operating-object 慣性同定の統一ベンチマークという problem 設定そのものを扱う論文は存在しない。BIRDy・FIGAROH はロボット本体限定（problem レベルで異なる）、DIODEM は運動学キネマティクス限定で力学的慣性同定を扱わない（problem レベルで異なる）、Nadeau+2023 は正解値付きデータセットの萌芽だが CAD 由来メッシュに留まり物理的な3Dプリント較正キット・FTセンサ実励起・sim 併設・統一評価ハーネス（固定インターフェース）を持たない（method レベルで異なる）。survey 自身の Gap 7 が「操作物体同定にはこれ（BIRDy）に相当する基盤がなく、Nadeau+2023 が萌芽的に存在するのみ」と明記しており、候補の中核主張は survey の gap 分析と整合する。ただし、候補が dataset 論文的枠組みに近く「手法貢献との抱き合わせが実質必須」と自己申告する弱点は、novelty というより採録可能性のリスクであり verdict には影響しない。

**カバーできていない検索角度**: (1) Semantic Scholar MCP 不通により、BIRDy・Nadeau+2023・DIODEM を引用する論文からの芋づる式探索（citation graph traversal）ができていない — 直近数ヶ月に投稿され arXiv 検索語に「benchmark」「BIRDy」等を含まない未公開の競合企画が漏れている可能性がある。(2) 非英語圏（中国語・日本語）の会議・学位論文データベース（CNKI 等）は未検索であり、同種のモジュール式較正物体キットが地域限定で発表されている可能性を排除できない。(3) 「密度むらの系統誤差」「density realizability violation rate」という候補独自の評価指標に対応する既存指標比較（計量学・metrology 分野での類似較正物体規格、例えば ISO の質量標準や慣性計測トレーサビリティ規格）は検索していない — この方向は method の新規性ではなく evaluation metric の新規性を検証する角度であり、red-team A1 で優先的に埋めるべきである。
