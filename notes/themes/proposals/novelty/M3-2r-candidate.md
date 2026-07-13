# Novelty Log: M3-2r 解析的タスク感度写像 — 制御則のヤコビアンから慣性パラメータの許容誤差を事前予測する理論

## 環境縮退の記録

Semantic Scholar MCP は本セッションで不通。以下のカスケードで代替した:
OpenAlex script (`search_openalex.py`) → arXiv API (WebFetch/curl `export.arxiv.org`) → WebSearch。

- OpenAlex script は本クエリ群でも実用的なヒットを返さなかった (統計学・環境モデリング・疫学・医療統計等の「sensitivity analysis」という語の一般的用法が上位を占め、ロボティクス文脈のヒットはゼロに近い)。直接系・隣接系いずれのクエリでも同様の傾向であり、M3-2 の novelty-check で記録された OpenAlex クエリ設計の弱さがここでも再現した。
- arXiv API は `curl` 直叩き (`http://`) が 301 リダイレクトで空応答になる不具合があり (`http://export.arxiv.org` → `https://` へのリダイレクトを curl がフォローしない設定だった)、`-L` オプション追加、または `https://` を直接指定することで解消した。この技術的縮退はログに残す (以後同種の作業では `https://export.arxiv.org/api/query` を直接叩くこと)。
- 直近の arXiv (2026 年 1 月〜7 月投稿) は WebSearch 経由で FlyAware (2026-01)、Learning What Matters (2605.12084, 2026 年 5 月相当)、Sim-to-Real Humanoid perturbation injection の再投稿版 (2603.21853) を検出済み。直近 6 ヶ月圏内のカバーは行った。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `sensitivity analysis inertial parameter task manipulation robot` | OpenAlex | 20 (無関係、採用 0) |
| 直接系 | `"dynamic parameter" sensitivity "control performance" robot manipulator` | OpenAlex | 15 (無関係、採用 0) |
| 直接系 | `analytical sensitivity inertial parameter error task performance robot manipulation Jacobian` | WebSearch | 10 |
| 直接系 | `how much inertial parameter accuracy needed manipulation control task-specific tolerance` | WebSearch | 9 |
| 直接系 | `parametric sensitivity analysis robot control law payload mass inertia tolerance closed-form` | WebSearch | 9 (Dynamic accuracy of robotic mechanisms Part 1 を検出) |
| 直接系 | `abs:"inertial parameter" AND abs:sensitivity AND abs:task` | arXiv API | 0 |
| 直接系 | `abs:"inertial parameter" AND abs:sensitivity` | arXiv API | 3 (無関係: Skyrmion, 超伝導, FlyAware) |
| 直接系 | `abs:"how accurate" AND abs:"need to be" AND abs:robot` | arXiv API | 1 (無関係: tactile grasp refinement) |
| 直接系 | `abs:"sensitivity analysis" AND abs:manipulator AND abs:payload` | arXiv API | 1 (無関係: spacecraft simulator) |
| 構造系 | `"how accurate" system identification "need to be" task performance robot` | OpenAlex | 15 (無関係、採用 0) |
| 構造系 | `"model accuracy requirements" control performance robot dynamics analytical` | OpenAlex | 10 (無関係、採用 0) |
| 構造系 | `robust control theory structured singular value mu sensitivity parametric uncertainty margin robot arm inertial parameters` | WebSearch | 8 (μ-synthesis / SSV 関連の確立理論を検出) |
| 構造系 | `analytic gradient cost function inertial parameter differentiable simulation` | OpenAlex | 14 (Wiggle and Go 等の隣接候補を検出) |
| 構造系 | `abs:"differentiable" AND abs:"mass and inertia"` | arXiv API | 5 (Differentiable Simulation-Based System ID 等) |
| 隣接系 | `sensitivity of manipulation task performance to inertial parameters` (arXiv abs 全文検索相当) | arXiv API | 20 (SwingBot、Electrified HDMM Sensitivity 等を検出) |
| 隣接系 | `"mass and inertia" perturbation injection protocol quadrotor legged robot sim-to-real robustness evaluation` | WebSearch | 9 |
| 隣接系 | `analytic sensitivity of tracking error to dynamic parameter uncertainty robot manipulator closed loop derivative` | WebSearch | 9 |
| 隣接系 | `why explicit ground truth physics baseline underperforms learned task-specific representation manipulation explanation sensitivity subspace` | WebSearch | 9 (Learning What Matters を検出) |
| 検証 | `abs:mjx AND abs:"inertial"` | arXiv API | 0 |
| 検証 | `abs:"analytic gradient" AND abs:"dynamics parameters" AND abs:control` | arXiv API | 1 (無関係: contact-aware robot design) |
| 詳細確認 | System-Level Performance Metrics Sensitivity of an Electrified HDMM (要旨精読) | arXiv (WebFetch 相当、curl 抽出) | 1 |
| 詳細確認 | Learning What Matters: Adaptive Information-Theoretic Objectives for Robot Exploration (arXiv:2605.12084、要旨精読) | WebFetch | 1 |
| 詳細確認 | Dynamic accuracy of robotic mechanisms Part 1: Parametric sensitivity analysis (ScienceDirect) | WebFetch | 試行 (403 Forbidden、アクセス不可) |

直接系・構造系・隣接系の 3 系統をいずれも複数クエリで実行した (3 系統以上の要件を満たす)。直接系は arXiv API・OpenAlex では収穫がなく、WebSearch 経由の一般検索と要旨精読が主な情報源である。

## Nearest prior work (N=8)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | [[papers/Wang-IROS2020-SwingBot]] (Wang+ 2020, IROS) | 触覚探索による物理特徴埋め込みで動的スイングアップを解き、真値パラメータ入力ベースライン (PP) に勝った | problem (逆説の発生源) | 候補が「タスク特化埋め込みが暗黙的に感度の低い部分空間だけを使っている」と説明しようとする当の逆説の一次情報源。SwingBot 自体は感度の解析的機構を示さず現象の報告に留まるため、候補の説明装置 (感度ヤコビアン) を提供する点で problem レベルの差分を持つ |
| 2 | [[papers/Albee-RAL2022-RATTLE]] (Albee+ 2022, RA-L) | FIM 重み付き情報指向計画で、推定共分散がノイズフロアに達したら励起を打ち切る CovarWeight (手動閾値 σ_n) を実装し軌道上実証 | method | CovarWeight は経験的に指定された打ち切り閾値であり、タスクの制御則・コスト関数を慣性パラメータで微分した解析的感度から閾値を導出する候補の手続きとは method レベルで異なる。候補の why-now が「経験則の土壌は既にある」と述べる直接の根拠でもある |
| 3 | [[papers/Nadeau-ICRA2022-FastObjectInertial]] (Nadeau+ 2022, ICRA) | 低 SNR・短時間動作下での慣性パラメータ同定手法別の適用条件マップ (OLS/RTLS/GEO/PMD) を整理 | evaluation (部分 method) | 「手法ごとの適用条件」の地図であり、候補の「タスクの制御則を慣性パラメータで微分した感度行列」という解析的道具とは軸も生成過程も異なる。実測誤差率 (PMD-25K 29% 等) を候補の検証用ベースラインとして再利用可能 |
| 4 | M3-2 候補 (摂動注入による系統的ベンチマーク、同じ既知周辺文献サーベイの Gap 6 由来) | タスク×パラメータ軸の総当たり摂動注入によるタスク要求精度ヒートマップ | method | 本候補 (M3-2r) が中核主張で明示的に対比する当のベースライン。M3-2 は「摂動を実行し性能劣化を事後に測る」経験的手続きであり、M3-2r は「制御則を慣性パラメータで微分し劣化を事前に予測する」解析的手続きである。両者は同じ gap (Gap 6) から派生した姉妹候補であり、M3-2r の novelty はまさに M3-2 (および RATTLE の CovarWeight、Nadeau+2022 の適用条件マップ) が事後的・経験的アプローチに留まる点を明示的な対比軸として使う点にある。M3-2 の novelty-check ログが指摘した通り、脚・飛行ロボット分野で「摂動注入による感度評価」というプロトコル自体は確立済みであり、M3-2r はこの確立済みプロトコルとは異なる (微分による解析的予測という) 経路を取る点で M3-2 よりも method レベルで一段距離がある |
| 5 | μ-synthesis / Structured Singular Value (SSV) によるパラメトリックロバスト制御理論 (Doyle 1982 系譜、制御工学の確立分野) | 線形化されたプラントのパラメータ不確かさを LFT (線形分数変換) で構造化し、閉ループの安定・性能ロバストネス余裕を SSV の逆数として解析的に評価する | method (部分 problem) | 「制御則をパラメータ摂動に関して解析的に評価し許容誤差 (ロバストネス余裕) を事前予測する」という **問題設定そのもの**は、ロボティクス分野の外側 (制御工学) で 1980 年代から確立した理論体系として存在する。候補が「精度要求は測るものから予測するものになる」と述べる主張の骨格は、SSV/μ-synthesis が非線形性・タスク固有コスト関数への一般化なしに既に達成している。候補との差分は (a) 慣性パラメータという特定のパラメータクラスへの特化、(b) 安定性ロバストネスではなくタスク固有のコスト関数 (追従誤差・接触力誤差) への一次感度という評価軸の選択、(c) MuJoCo の自動微分による数値的実装、の 3 点に限定される。候補案には SSV/μ-synthesis との関係が一切記述されておらず、これは red-team A1 で追及されるべき重大な見落としである |
| 6 | "System-Level Performance Metrics Sensitivity of an Electrified Heavy-Duty Mobile Manipulator" (arXiv, 2024) | ペイロード質量に関する偏微分でアクチュエータの出力・エネルギー効率等のシステム性能指標の感度を評価 | domain | 「性能指標をペイロード質量で偏微分し感度を定量化する」という数式的操作は候補と同型だが、対象がアクチュエータ選定・電動化設計であり、タスクの制御則・コスト関数の感度でも慣性テンソル全体 (慣性主軸・重心オフセット含む) の感度でもない。方法の骨格 (偏微分による感度算出) が異なる分野で既に実践されていることを示す傍証 |
| 7 | "Learning What Matters: Adaptive Information-Theoretic Objectives for Robot Exploration" (arXiv:2605.12084, 2026) | Fisher 情報行列の固有空間分析で識別可能なパラメータ部分空間を特定し、探索目標を識別可能方向に集中させnuisance方向を抑制する | problem | 目的が異なる (観測可能性・識別可能性の最適化 vs タスク性能への感度予測)。ただし「パラメータ空間を臨界方向と非臨界(nuisance)方向に分解する」という数学的操作は、候補が SwingBot の逆説を「タスク特化表現が感度の低い部分空間だけを使う」と説明する仕組みと構造的に酷似しており、Fisher情報行列ベースの部分空間分解という既存の道具立てが候補の説明装置と独立に確立していることを示す。候補はこの関連を検討していない |
| 8 | "Sim-to-Real of Humanoid Locomotion Policies via Joint Torque Space Perturbation Injection" (arXiv:2504.06585 / 2603.21853) | ヒューマノイド歩行ポリシーに関節トルク空間で系統的摂動を注入し sim-to-real ギャップを測定 | domain | M3-2 の novelty-check で既出。摂動注入 (経験的手続き) であり候補 (解析的微分手続き) とは method レベルで対極にあることを再確認する参照点 |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| RATTLE / CovarWeight (Albee+ 2022, RA-L) | 確認済み (既存 survey で reference-verify 通過済み) | Astrobee 軌道上実証、公開実装未確認 | 候補が名指しで比較対象とする経験的手続きの一つ |
| Nadeau+ 2022 (Fast Object Inertial Parameter Identification) | 確認済み (既存 survey で reference-verify 通過済み) | [project](https://papers.starslab.ca/fast-inertial-identification/) | 候補が名指しで比較対象とする「手法別適用条件マップ」の原典 |
| SwingBot (Wang+ 2020, IROS) | 確認済み (既存 survey で reference-verify 通過済み) | [project](http://gelsight.csail.mit.edu/swingbot) | 候補が機構的説明を与えようとする逆説の原典 |
| MuJoCo mjx / 自動微分パイプライン | 確認済み (DeepMind 提供、広く知られたツール) | [mujoco.org](https://mujoco.org/), [mjx docs](https://mujoco.readthedocs.io/en/stable/mjx.html) | why-now の根拠として言及される基盤ツール。実在確認済み |
| UR5e | 確認済み (Universal Robots 製品) | — | ハードウェア製品、hallucination check 対象外 |
| GELLO テレオペ | 確認済み (Wu+ 2023, arXiv:2309.13037) | [GitHub](https://github.com/wuphilipp/gello) | ラボ適合節で言及。M3-2 の novelty-check で実在確認済み |

候補本文には「摂動注入による総当たり性能劣化曲線」との比較を「検証用のみ」と位置づける記述があるが、この摂動注入手続き自体を独立した baseline として名指ししているのは事実上 M3-2 (姉妹候補) であり、上表に含めた。6 本未満のため reference-verify skill は起動せず、inline で実施した。

## Verdict: incremental

**根拠**:
候補の中核である「制御則・コスト関数を慣性パラメータで解析的に微分し、タスク性能劣化への一次感度 (ヤコビアン) を事前予測する」という**問題設定と解法の骨格**は、ロボティクス分野の外側で既に確立している μ-synthesis / structured singular value によるパラメトリックロバスト制御理論 (Nearest prior #5) と本質的に同型である。SSV 理論は「線形化した閉ループ系がパラメータ摂動に対して安定・性能ロバストネスをどこまで保てるか」を解析的に (摂動注入なしに) 導出する理論であり、候補が「精度要求は測るものから予測するものになる」と主張する認識論的転換をすでに達成している。候補案はこの隣接理論との関係を一切論じておらず、これは method レベルで実質的な先行研究の見落としである。
一方、(a) 慣性パラメータ (質量・慣性主軸・重心オフセット) という特定のパラメータクラスへの特化、(b) 安定性ロバストネスではなくタスク固有のコスト関数 (追従誤差・接触力誤差) への一次感度という評価軸、(c) MuJoCo 自動微分による非線形システムでの数値的実装という 3 点は、ロボットマニピュレーション×操作物体の慣性同定という対象ドメイン (既知周辺文献サーベイ Gap 6) には確認された先行研究がなく、この点は problem レベルで実質的な差分を持つ。
また、SwingBot の逆説に対する機構的説明という応用先も、Nearest prior #7 (Fisher情報行列による部分空間分解) と構造的に類似した道具立てを使っているにもかかわらず候補内で検討されておらず、独自性の主張がやや先取り気味である。
方法の核 (パラメータ摂動への解析的感度評価という問題設定) が制御工学分野で既に確立済みであり、候補案がこれを踏まえた差分化を行っていないことを踏まえ、SKILL.md の判定規約 (迷う場合は incremental に倒す) に従い **incremental** と判定する。
再提出時は、(a) μ-synthesis/SSV との関係を明示的に論じ、線形ロバスト制御理論を非線形タスクコスト関数・慣性パラメータという設定にどう一般化するかを method レベルで具体化すること、(b) Nearest prior #7 の Fisher 情報行列ベースの部分空間分解との異同 (感度ヤコビアンと FIM 固有空間の関係) を整理すること、を推奨する。

**カバーできていない検索角度** (red-team A1 への引き継ぎ):
1. **制御工学の教科書・サーベイレベルの一次確認**: μ-synthesis / SSV との関連は WebSearch の要約からの推定であり、Doyle (1982) や Zhou & Doceul (Essentials of Robust Control) 等の一次資料・教科書に当たって「タスク固有の非線形コスト関数への一次感度」という定式化が制御工学側で既にどこまで扱われているか (LQ/LQG 感度解析、パラメトリック感度関数 S(s) の理論など) を精査できていない。この一次確認を怠ると Nearest prior #5 の重み付けを誤る可能性がある。
2. **ロボティクス分野の「感度解析」の別名義**: 「compliance error budget」「error propagation analysis」「tolerance stack-up」等、製造業・精密機械設計分野で確立した近接語での検索を実施していない。マニピュレータの位置決め誤差解析 (Jacobian-based error sensitivity、既に WebSearch で部分的に検出) の系譜がタスクコスト関数の慣性パラメータ感度に拡張されている可能性を排除できていない。
3. **中国語・日本語圏の学会発表**: CNKI、日本機械学会ロボティクス・メカトロニクス講演会等は検索対象に含めていない (M3-2 の novelty-check と同じ縮退)。
4. **Semantic Scholar MCP 不通による引用ネットワーク探索の欠如**: RATTLE・SwingBot・Nadeau+2022・SSV 理論の主要論文の "cited by" を辿った追随研究の特定ができておらず、WebSearch のキーワード一致に依存している。特に SSV/μ-synthesis 側から「非線形ロボティクスタスクへの応用」を引用検索で辿れば、候補と直接競合する論文が見つかる可能性が高い。
5. **姉妹候補 M3-2 との red-team 相互参照の不足**: 本ログは M3-2 の novelty-check ログを踏まえて差分を論じたが、M3-2r と M3-2 が同じ研究テーマ提案パイプライン内で並存する場合、どちらが採択されるべきかという横並び比較 (どちらがより gap 6 を実質的に埋めるか) は本 skill のスコープ外であり、上位の red-team フェーズでの判断が必要である。
