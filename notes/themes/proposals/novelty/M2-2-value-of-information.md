# Novelty Log: M2-2 決定理論的 Value of Information によるタスク要求精度の定量化

## 環境フォールバック

Semantic Scholar MCP 不通のため、以下の縮退構成で実施した。

- OpenAlex script (`search_openalex.py`): フレーズクエリ (`"..."` 付き AND 構造) が期待通り機能せず、一般語 (robot, sensing 等) にヒットが流れて有効な絞り込みができなかった。EVPPI 計算手法系のクエリ (INLA / nested Monte Carlo / Gaussian approximation) のみ有効なヒットを得た。
- arXiv API: 直接 `curl` は本セッションのネットワーク制限でサイレント失敗 (0 バイト応答)。WebFetch 経由で `export.arxiv.org` / `www.export.arxiv.org` の Atom API を叩き回避した (`export.arxiv.org` は 503、`www.export.arxiv.org` 相当の https エンドポイントで成功)。
- WebSearch: 直接系・構造系・隣接系の主力として使用。直近 6 ヶ月 (2026-01〜2026-07) の arXiv 論文は arXiv API の日付降順取得と WebSearch の両方でカバーした。
- 上記により **3 系統の検索は実行済み** (直接系・構造系・隣接系)。ただし各系統内のカバレッジは OpenAlex の失敗分だけ WebSearch/arXiv API に依存が偏っている。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"value of information" robot parameter identification` | OpenAlex | 20 (関連 1: Chen+2015 Submodular VoI) |
| 直接系 | `"Expected Value of Partial Perfect Information" robotics manipulation` | WebSearch | 8 (ロボティクス適用例なし、EVPPI 計算手法論文群を確認) |
| 直接系 | `abs:"value of information" AND abs:robot` (arXiv, 日付降順) | arXiv API (WebFetch) | 13 (2015–2026、ロボティクス VoI 直接該当なし) |
| 直接系 | `EVPPI robot decision analysis parameter estimation which parameters matter task` | WebSearch | 9 (医療経済学に限定) |
| 構造系 | `decision-theoretic active parameter identification cost-aware robot manipulation policy loss` | WebSearch | 7 (ASID, Ramos+2017 情報理論的モデル同定がヒット) |
| 構造系 | `Bayesian experimental design robot dynamics parameters expected loss reduction task-specific` | WebSearch | 9 (**Action-BED** 2606.23662 を発見) |
| 構造系 | `"value of information" experiment design robot excitation trajectory parameter uncertainty cost` | WebSearch | 10 (Fisher 情報量ベースの励起設計、VoI 定義への言及あり) |
| 隣接系 | `EVPPI nested Monte Carlo Gaussian process health economic evaluation` | OpenAlex | 15 (INLA, MLMC/QMC, GAM 回帰などの計算手法系譜を確認) |
| 隣接系 | `VoSI Krishna ICLR 2025 value of information sensing robot` | WebSearch | 8 (候補文書の baseline を実在確認、内容を精査) |
| 隣接系 | `"Amortized Bayesian Experimental Design for Decision-Making"` (TNDP) | WebFetch | 1 (決定論的下流タスクに向けた BED、医療応用のみ言及) |
| 隣接系 | `Mavrakis Stolkin object inertial parameter survey task requirement precision` | WebSearch | 9 (既知サーベイの実在確認、precision requirement への直接言及は survey 本文になし) |

## Nearest prior work (N=8)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Krishna, Hu, Jayaraman, "The Value of Sensory Information to a Robot" (VoSI, ICLR 2025) | 完全観測・決定論的シミュレータ環境で、タスク実行中の各時点でどのセンサ入力 (モダリティ) が方策に重要かを経験的に測定する | problem (異) | 対象は「どの入力モダリティがいつ重要か」であり、「パラメータ推定にどれだけ投資すべきか」という**同定コスト設計**の問いを扱わない。候補文書が主張する「いつセンシングするか」という要約は不正確 (実際はモダリティ重要度) だが、いずれにせよ慣性パラメータ同定の精度要求という核心主張とは別問題 |
| 2 | Chen, Javdani, Karbasi, Bagnell, Srinivasa, Krause, "Submodular Surrogates for Value of Information" (AAAI 2015) | VoI の劣モジュラ性を利用し、対話型意思決定 (物体認識のための質問選択等) における情報収集方策の近似保証付き貪欲アルゴリズムを与える | method (異) | VoI をロボティクスに持ち込んだ最も直接的な先行研究だが、対象は離散的な質問/観測選択の逐次方策であり、連続パラメータの事前分布に対する EVPPI 型のネスト評価やタスク×パラメータの精度要求表という問いには向かわない |
| 3 | Doran et al. (推定, 要著者確認), "Action-BED: Task-Driven Bayesian Experimental Design with Singly Intractable Objectives" (arXiv 2606.23662, 2026-06) | 下流タスクの期待将来損失 (expected future loss) を直接最小化する形にベイズ実験計画を再定式化し、勾配ベースで設計方策と行動方策を同時学習する | method (同型), problem (汎用 vs 特化で異) | 数学的構造 (下流タスク損失に基づく実験価値評価、EVPPI と同型の決定理論的定式化) は候補の中核主張と極めて近い。しかし (a) ロボット操作・慣性パラメータには一切適用されていない汎用フレームワーク論文、(b) EVPPI/医療経済学への系譜づけがなく "VoI" の語も明示的に使わない、(c) ネスト Monte Carlo ではなく singly-intractable な勾配ベース目的関数化が主眼で、候補が想定する「パラメータ×タスクの精度要求順位表」という出力形態を持たない |
| 4 | Rios Insua et al. の系譜 / "Amortized Bayesian Experimental Design for Decision-Making" (Transformer Neural Decision Process, arXiv 2411.02064) | 実験設計と下流意思決定を単一アーキテクチャで amortize し、決定に有用な設計を提案する | method (同型), evaluation (異) | Action-BED と同系統の「意思決定志向 BED」。医療診断を動機付けに挙げるが実験はロボティクスではなく、EVPPI への明示的系譜づけもない |
| 5 | Ramos, Möller, Song 系 (Information-theoretic Model Identification and Policy Search using Physics Engines, arXiv 1703.07822, ICRA 2017 相当) | 物理エンジンによるベイズ最適化で物体の慣性・摩擦パラメータを同定しつつ、同じ枠組みで方策探索を行う | method (異) | 情報理論的基準 (エントロピー最小化) でパラメータ同定を導くが、EVPPI 型の「特定パラメータを完全に知った場合の期待損失低減量」というタスク側からの精度要求の定量化ではなく、モデル不確実性そのものの縮小が目的関数 |
| 6 | Wu, Chua, Hausman et al. 系 / ASID: Active Exploration for System Identification in Robotic Manipulation (arXiv 2404.12308) | 不正確なシミュレータから設計した探索方策で実機データを収集し、シミュレータを校正して sim-to-real を改善する | method (異), evaluation (異) | 「制御性能に効くところを優先して同定する」という発想は共有するが、決定理論的な期待損失低減量の計算 (EVPPI) ではなく、タスク性能を直接の報酬とする強化学習的探索方策の学習であり、パラメータ×タスクの精度要求表という出力形態を持たない |
| 7 | Heath, Manolopoulou, Baio, "Estimating the EVPPI in health economic evaluations using INLA" (Statistics in Medicine, 2016) | EVPPI 計算を高次元ガウス過程回帰の低次元射影 + INLA で高速化する、医療経済学における標準的計算手法論文 | problem (異) | 候補が援用する EVPPI 計算手法の起点の一つ。ロボティクスには触れないが、候補の「動作原理スケッチ」が依拠するネスト Monte Carlo 高速化の系譜 (GAM 回帰、MLMC/QMC も同系統で multiple hit) が実在し成熟していることを裏付ける |
| 8 | Wang et al., "SwingBot" (IROS 2020, 既知サーベイ収載) | 触覚探索による自己教師あり物理特徴学習で、真値パラメータ入力ベースラインをタスク成功率で上回った | problem (同一の gap を指す), evaluation (先行して gap を実証) | 候補が自己申告する「非単調性リスク」の具体的先行証拠。既知サーベイの Gap 6 が既にこの論文を根拠に「タスクが要求する同定精度の理論の不在」を指摘しており、候補の中核主張はこの gap をそのまま継承したものである (gap 自体は候補のオリジナリティではなく、既存サーベイが特定済み) |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| VoSI (Krishna, Hu, Jayaraman, ICLR 2025) | Yes — ICLR 2025 proceedings, OpenReview (id: ikr5XomWHS) で確認 | プロジェクトページあり (著者サイト) | 候補文書の一行要約「いつセンシングするか」は不正確。正しくは「どのモダリティ/入力がタスク遂行に重要か」の経験的測定。中核主張の novelty 判定には影響しないが、提案書修正時に要約を訂正すべき |
| EVPPI (医療経済学の決定理論的枠組み) | Yes — Heath+2016 (Statistics in Medicine, DOI 確認済み URL 経由), Strong & Oakley 系, Jackson の `voi` R パッケージ等で標準確立 | R パッケージ `voi` (chjackson/voi, CRAN) で公開実装あり | 候補が前提とする「2010年代に計算手法が成熟」は正確。GAM 回帰、INLA、MLMC/QMC の 3 系統の高速化が複数論文で確認できた |
| MuJoCo MJX (微分可能シミュレーション) | 検証対象外 (本候補の baseline というより手段として言及。既存サーベイの Paper Catalogue 圏外) | — | 候補内で「使える」との言及のみで固有の先行研究として比較対象にしていないため実在確認は省略 |

## Verdict: incremental

**根拠**: 中核主張そのもの (「タスクごとのパラメータ要求精度を決定理論的に定量化する」問題設定) は、既知サーベイの Gap 6 で既に特定済みの空白であり、候補はその gap 記述をほぼそのまま継承している。EVPPI という具体的な決定理論ツールをこの gap に対応させる着想は検索範囲内で見つからなかった (method レベルで新規性がある)。しかし Action-BED (2026-06) および Amortized BED for Decision-Making (2024) が、EVPPI と数学的に同型の「下流タスク期待損失に基づく実験設計」を勾配ベースで定式化する枠組みを既に一般論として提示しており、候補が「why-now」で挙げる enabler (微分可能シミュレーションによるネスト評価の高速化) は、これら 2 本がロボティクス以外の一般設定で先に実現しつつある。したがって method レベルの独自性は「EVPPI の語彙・医療経済学からの系譜づけ」と「慣性パラメータ同定 × マニピュレーションタスクへの具体的適用」に限定され、決定理論的期待損失最小化という骨格自体は同時代に並行して立ち上がっている。distinct と言い切るには、Action-BED 系との差異 (ネスト Monte Carlo vs 勾配ベース singly-intractable 目的関数化、パラメータ×タスク精度要求表という具体的成果物) を提案書内で明示的に論じ切る必要がある。

**カバーできていない検索角度**: (1) OpenAlex のフレーズ検索が機能不全のため、"value of information" と "robot" の共起を持つ査読済み論文の網羅的な被引用ネットワーク探索ができていない (Semantic Scholar MCP が使えれば embedding 検索や引用グラフ探索で補完できたはずの角度)。(2) Action-BED (2606.23662) は 2026-06 提出のプレプリントで査読前・著者名も本ログでは未確定 (WebFetch の abstract 取得のみで full PDF 未読)。この論文が実験対象としてロボティクス・慣性パラメータ同定を含んでいないかどうかは abstract レベルの確認に留まり、本文中の実験セクションまでは検証できていない。(3) EVPPI のロボティクス応用について、query 系統を "value of information" や "EVPPI" という完全一致語に依存しており、ロボティクス分野で同じ概念に別名 (例えば "information value of calibration", "decision-relevant uncertainty quantification") を与えている論文群を横断的に拾えていない可能性がある。(4) 日本語圏・中国語圏の関連研究 (計測工学・実験計画分野での類似概念) は検索していない。
