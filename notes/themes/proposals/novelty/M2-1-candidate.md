# Novelty Log: M2-1 イノベーション系列の自己共分散構造による系統誤差の検出とロバスト区間推定

## 環境縮退の記録

Semantic Scholar MCP が本セッションで不通のため、以下のカスケードで代替した:
OpenAlex script (`search_openalex.py`) → arXiv API (`export.arxiv.org` 直叩き、WebFetch 経由は 503 のため `curl -sL` で代替) → WebSearch。
Crossref は本チェックでは未使用（OpenAlex + arXiv + WebSearch の 3 系統で十分な被覆が得られたため）。
直近 6 ヶ月の arXiv は検索クエリに `sortBy=submittedDate` を含め確認済み（2026-07 時点で ALS 関連は 2026-03 の outlier-robust ALS が最新）。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"autocovariance least squares"` | OpenAlex | 20 (total 226) |
| 直接系 | `"autocovariance least-squares" robot` | OpenAlex | 20 (total 78) |
| 直接系 | `"autocovariance least squares" noise covariance estimation Kalman filter tuning` | WebSearch | 10 |
| 直接系 | `abs:"autocovariance least squares"` (sortBy submittedDate) | arXiv API | 3 (総ヒット数) |
| 構造系 | `"model error" "systematic error" "inertial parameter" identification residual robot` | OpenAlex | 2 |
| 構造系 | `"innovation sequence" autocorrelation residual diagnosis robot parameter estimation` | OpenAlex | 13 |
| 構造系 | `robot dynamic parameter identification confidence interval systematic error correlated residuals colored noise` | WebSearch | 9 |
| 構造系 | `abs:"inertial parameter identification" AND abs:error` (sortBy submittedDate) | arXiv API | 1 |
| 構造系 | `abs:"residual" AND abs:"autocorrelation" AND abs:"parameter identification" AND abs:robot` | arXiv API | 0 |
| 構造系 | `robot base parameter identification "colored noise" OR "correlated residuals" confidence bounds robust estimation kinematic error flexibility friction` | WebSearch | 9 |
| 隣接系 | `"autocovariance least squares" fault detection diagnosis` | OpenAlex | 16 |
| 隣接系 | `"outlier-robust ALS" OR "real-time ALS" 2025 2026 model mismatch detection covariance` | WebSearch | 7 |

3 系統（直接系・構造系・隣接系）すべてを実行済み。縮退規則（系統 3 未満で distinct 不可）は非該当。

## Nearest prior work (N=8)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Odelson, Rajamani, Rawlings, "A new autocovariance least-squares method for estimating noise covariances" (2005, Automatica) | ALS の原論文。イノベーション系列のラグ付き自己共分散を線形最小二乗問題として解き、プロセスノイズ・観測ノイズ共分散を分離推定する枠組みを確立 | problem レベルで異なる（対象は線形状態空間モデルのカルマンフィルタチューニング、静的回帰の系統誤差検出ではない） | 候補が移植元として明示する ALS 本体。慣性パラメータ同定への言及なし |
| 2 | Åkesson, Jørgensen, Poulsen, Jørgensen, "A generalized autocovariance least-squares method for Kalman filter tuning" (2008, J. Process Control) | ALS の一般化（相互相関ノイズ・予測形/フィルタ形の両対応） | problem レベルで異なる（プロセス制御、状態空間前提） | 同上、静的回帰への拡張なし |
| 3 | Duník, Straka, Šimandl, "On Autocovariance Least-Squares Method for Noise Covariance Matrices Estimation" (2016, IEEE TAC) | ALS の理論的性質（可解性条件、収束）を整理 | problem レベルで異なる | ALS の適用範囲を状態空間モデルの枠内で議論、回帰残差への転用は扱わない |
| 4 | Hu, Lyu, Duan, Shi, Shi, "An Autocovariance Least-Squares-Based Data-Driven Kalman Filter for Unknown Systems" (2025, arXiv 2505.19077) | ALS をデータ駆動 Kalman フィルタ構成に統合 | problem レベルで異なる | カルマンフィルタ構成問題。ロボット動力学の静的線形回帰は扱わない |
| 5 | (arXiv 2603.08158, 2026-03) "Outlier-robust Autocovariance Least Square Estimation via Iteratively Reweighted Least Square" | ALS を外れ値に頑健化（IRLS + Huber コスト）した ALS-IRLS を提案 | problem レベルで異なる（状態空間・外れ値頑健性が主眼） | 候補が why-now で挙げる「実時間 ALS 変種」の実在を確認。慣性パラメータ同定への応用は無い |
| 6 | Brown, Su, Kong, Sukkarieh, Kerrigan, "Improved noise covariance estimation in visual servoing using an autocovariance least-squares approach" (2020, Mechatronics) | ALS をロボットのビジュアルサーボイングのノイズ共分散推定に応用 | problem レベルで異なる（対象はビジュアルサーボの状態推定ノイズ、慣性パラメータ同定ではない） | ALS のロボティクス応用例として最も近いが、対象タスク・回帰構造が異なる。同定分野への「移植」がまだ行われていないことの傍証 |
| 7 | Nadeau+ 2022 "Fast Object Inertial Parameter Identification for Collaborative Robots" (survey hub, ICRA 2022) | 低 SNR・短時間動作下での cobot 向け慣性パラメータ同定 (PMD) | problem レベルで一部重複（同じ運用制約領域）だが method は別（点質量離散化であり ALS 系の診断的枠組みではない） | 系統誤差そのものは扱わず、観測モデルの単純化で対処。候補の Gap3 該当性の傍証 |
| 8 | Zhang+ 2025 "Provably-Safe, Online System Identification" (survey hub, RSS 2025) | 到達可能性解析ベースの安全計画 + log-Cholesky 回帰による保証付き区間推定 | problem レベルで重複（区間推定の保証という目的は共通）だが method は別（摂動解析ベースであり、ランダム誤差前提を明示的に自認、系統誤差の時間相関構造は診断しない） | サーベイ Gap3 の直接的な言及元。候補が指摘する「ノイズがトルク計測に支配されるという仮定」の限界と正確に対応する |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| Autocovariance Least Squares (Odelson+ 2005, Automatica) | Yes — DOI 10.1016/j.automatica.2005.09.006 (OpenAlex 確認, 被引用 376) | MATLAB ALS Toolbox (Rawlings group, テキサス大が配布。本チェックではリポジトリ URL 直接確認まで未実施) | 実在確認済み。制御工学で確立した手法という候補の記述は正確 |
| Real-time ALS / RT-ALS (2022-2025 変種) | Yes — "A real-time autocovariance least-squares algorithm" (ScienceDirect, 2022) 実在確認 | 未確認 | 候補の "real-time ALS variants" の裏付け |
| Outlier-robust ALS (2025-2026) | Yes — arXiv 2603.08158 (2026-03) 実在確認 | 未確認（arXiv preprint、コード有無は本チェック未調査） | 候補の "outlier-robust ALS" 裏付け。ただし候補の年代表記「2022-2025」はやや不正確（この論文自体は 2026-03 提出） |

## Verdict: incremental

**根拠**: ALS 手法自体、その最近の実時間・外れ値頑健変種、およびロボティクス応用例（visual servoing のノイズ共分散推定）はいずれも実在し、候補の記述に事実誤認はない。
しかし慣性パラメータ同定の回帰残差診断へ ALS を適用した先行研究は、直接系・構造系・隣接系のいずれの検索角度でも 1 件も発見できなかった。
一方で、候補自身が「自己申告の最大の弱点」で認める通り、ALS はカルマンフィルタの線形状態空間モデル（プロセスノイズ・観測ノイズを持つ動的モデル）を前提に定式化されており、慣性パラメータ同定の回帰残差（状態遷移を持たない静的線形回帰の残差）に「イノベーション系列」を数学的にどう対応づけるかの理論的接続が示されていない。
サーベイの Gap3（系統誤差下での不確かさ定量化）は複数ハブが認める未解決課題として存在し（Swevers+ 1997 の 3σ 範囲不整合の指摘、Kubus+ 2008 のセットポイント条件数と実測条件数の乖離、Zhang+ 2025 のノイズ仮定の限界）、候補が狙う problem 自体は実在する gap に対応している。
ただし現状の候補記述は「ALS という確立手法をラベルとして貼り替え、対象を静的回帰に読み替える」という method レベルの提案に留まっており、対応づけの理論的詰め（イノベーション系列 = 何に相当するか、ラグをどう定義するか、静的回帰でも ALS の識別可能性条件が成り立つか）が示されない限り、method レベルでの実質的差分と評価しきれない。この理論的接続が明確化されれば method レベルで distinct 相当に昇格しうるため、incremental とする（判定基準の「差分を明確化できれば再提出可」に該当）。

**カバーできていない検索角度**: (1) ALS 以外の時系列診断手法（例: ポートマントー検定、Ljung-Box 検定、Durbin-Watson 統計量など、回帰残差の自己相関を直接検定する古典的計量経済学的手法）が慣性パラメータ同定の系統誤差検出に使われていないかは未検索——これらは ALS よりさらに構造の近い「先行例」である可能性があり、red-team A1 の最有力攻撃点。(2) 制御工学以外（構造ヘルスモニタリング分野、Greś+ 2024 の "Subspace-based noise covariance estimation... virtual sensing" がヒットしたが深掘り未実施）での ALS 派生手法が持つ「診断」的側面の精査が不足。(3) ALS Toolbox の実装詳細・ライセンス・実際に静的回帰へ適用可能かの技術的検証は未実施（baseline 実装確認が「存在する」の確認に留まり repo 精査までは行っていない）。(4) IDIM-IV/PIV 系（instrumental variable, prefilter による相関ノイズ対処）とALSの理論的関係（両者が同じ問題を異なる仮定で解いている可能性）の比較は未実施。
