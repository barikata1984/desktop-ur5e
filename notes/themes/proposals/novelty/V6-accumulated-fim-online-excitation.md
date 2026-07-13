# Novelty Log: V6 蓄積型オンライン励振 (Accumulated FIM as Recursive Planning Cost for Grasped-Object Inertial Parameter Identification)

## 環境縮退の記録

Semantic Scholar MCP は本セッションで不通 (デプロイ済みツール一覧に存在せず)。
OpenAlex script (`search_openalex.py`) → arXiv API (`curl` 直叩き、後述の理由で HTTP 301
経由の失敗があり WebFetch/直接ダウンロード+Read で代替) → WebSearch のカスケードで代替した。
検索系統は 3 系統すべて実行済み (縮退規則の「3 系統未満」には該当しない)。

arXiv API は `http://export.arxiv.org/api/query` への `curl` が空応答を返すケースが複数発生した
(HTTP 301 → `https://export.arxiv.org` へのリダイレクトを `curl -s` が追跡しない場合に無出力になる
挙動を確認)。この場合は WebSearch でメタデータを取得し、本文確認が必要な論文は arXiv PDF を
scratchpad にダウンロードして Read ツールで直接読む方式に切り替えた (Hu+2025, Kim+2021,
Vantilborgh+2025 の 3 本をこの方式で全文確認済み)。WebFetch 単体は PDF バイナリを解釈できず
不正確な回答をブロックしたため、この場合も同様にダウンロード+Read に切り替えた。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 (蓄積FIM+MPC/NMPC統合) | `"Fisher information" "recursive" "experiment design" robot` | OpenAlex | 20 |
| 直接系 (蓄積FIM+MPC/NMPC統合、絞り込み) | `"Fisher information" recursive "model predictive control"` | arXiv API | 0 (ヒットなし) |
| 直接系 (Hu 2025 本体確認) | `arXiv 2502.20941 Hu Zachariah Wigren Stoica` | WebSearch + PDF全文 (Read) | 1 (全文確認) |
| 直接系 (accumulated FIM + MPC 一般) | `"accumulated Fisher information" recursive experiment design "model predictive control" robot` | WebSearch | 9 |
| 構造系 (dual control 系譜) | `"dual control" adaptive "information matrix" recursive` | OpenAlex | 38 (上位20件精査) |
| 構造系 (MPC+OED統合、非ロボット文脈) | `Model predictive control guided with optimal experimental design for pulse-based parallel cultivation` | WebSearch + PDF全文 (Read) | 1 (全文確認、Kim+2021) |
| 構造系 (recursive information matrix + OED) | `"recursive information matrix" "optimal experiment design" online` | OpenAlex | 0 (ヒットなし) |
| 隣接系 (アーム自己同定・online recursive FIM) | `robot arm self identification online recursive Fisher information trajectory planning accumulated covariance` | WebSearch | 10 |
| 隣接系 (active SLAM 蓄積情報行列) | `active SLAM "information matrix" accumulated planning` | OpenAlex | 20 (上位精査) |
| 隣接系 (active SLAM 蓄積情報行列、補完) | `"active SLAM" recursive Fisher information matrix planning cost accumulated exploration` | WebSearch | 8 |
| 隣接系 (ロボット把持物体 + dual control、決定的ヒット) | (上記 dual control 検索結果内で発見) `Dual Control Reference Generation for Optimal Pick-and-Place` | WebSearch + PDF全文 (Read) | 1 (全文確認、Vantilborgh+2025) |

直近 (2025-10 〜 2026-07) の arXiv は Vantilborgh+2025 (2510.20483, 2025-10) を通じてカバーした。
Sathyanarayan+2025 (Contact-Aware FIM Maximization, RSS 2025) は既存サーベイの Paper Catalogue に
既掲載 (オンライン・能動・情報駆動同定クラスタ #11) であり本ログでも近傍として参照する。

## 出発点: 既存サーベイの近傍文献リストアップ

`literature/surveys/inertial-parameter-identification-manipulated-objects.md` の「オンライン・能動・
情報駆動同定」クラスタ (Paper Catalogue) から、候補と直接競合しうる既知文献を先に確定した:

- Wilson+2015: FIM 最大化 + Sequential Action Control によるリアルタイム閉ループ励起軌道生成 (瞬時 FIM、蓄積漸化式なし)
- Albee+2019 / Ekal+2021 / Albee+2022 (RATTLE系): 情報獲得と目標指向の重み付き統合、EKF 共分散に基づく重みスケジューリング (Γ)
- Zhang+2025 (Provably-Safe): 条件数最小化による励起軌道生成 + バッチ再最適化による区間推定、両者は疎結合
- Hu+2025: レシーディングホライズンの適応的実験設計、非線形系一般、MLE要約統計量ベースの conservative FIM
- Sha+2025 (TAG-K): Kaczmarz法変種による高速推定器 (励起計画とは無関係)
- Sathyanarayan+2025: 接触考慮 FIM 最大化による行動合成

この時点で「FIM 蓄積漸化式そのものをリアルタイム計画コストに戻す」構造を明示的に持つ論文は
このクラスタ内には確認できず、より広い検索 (dual control, OED+MPC一般, active SLAM) に進んだ。

## Nearest prior work (N=7)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Kim, Krausch, Aizpuru et al., "Model predictive control guided with optimal experimental design for pulse-based parallel cultivation", IFAC 2021 (arXiv 2112.10548) | バイオプロセス (並列ミニバイオリアクター) の非線形 ODE モデルで、過去の FIM に新規測定分の感度行列項を加算する漸化式 `(C_[0,tp])^-1 ≈ (C_[0,t0])^-1 + Σ s(ti)^T Σ_i^-1 s(ti)` を A-最適性基準 (Tr) としてレシーディングホライズンの実験設計コストに直接用い、階層的 (低頻度OED + 高頻度auxiliary MPC) にオンライン実行する | **method レベルで実質同型、problem レベルで異なる** | 式(17)+(18a)+(21a) は候補の中核主張 (蓄積FIMをA最適性の漸化式としてレシーディングホライズン計画コストに戻す) と数学的に同じ構造 (蓄積FIM→スカラー化→計画コスト直接代入→階層的オンライン実行) を持つ。相違点は (i) 対象が非線形ODEの感度行列であり θ に依存する再線形化が必要 (候補は θ 非依存の厳密線形回帰行列)、(ii) 安全制約は単純な状態上下限のみで到達可能性解析や衝突回避は扱わない、(iii) パラメータ次元は最大 18 (θ_g) + 個別 θ_l で候補の 10 次元剛体慣性パラメータとは異なる、(iv) ロボットマニピュレータでも慣性パラメータでもない。パラダイムの数学的核 (蓄積漸化式→計画コスト直接反映) は先取りされているため、候補の新規性は「同じ数学的パラダイムの、把持物体慣性同定という異なる force/torque 線形回帰構造・安全制約・パラメータ空間への移植」に限定される |
| 2 | Vantilborgh, Sathyanarayan, Crevecoeur, Abraham, Lefebvre, "Dual Control Reference Generation for Optimal Pick-and-Place Execution under Payload Uncertainty", arXiv 2510.20483 (2025-10) | ロボットマニピュレータの把持物体 10 次元慣性パラメータ同定において、Feldbaum流 dual control の枠組みで、閉ループ適応則 ρ (RLS/natural adaptation law) をトラジェクトリ最適化に明示的に埋め込み、Fisher情報またはoptimality lossに基づく探索項を task cost と単一段階で統合する2つの手法 (Robust Optimization, Optimality Loss) を提案。Provably-Safe [Zhang+2025] を related work で明示的に引用 | **method レベルで異なる、problem レベルはほぼ同一** | 対象ドメイン (把持物体10次元慣性パラメータ、剛体動力学の線形回帰構造式(2)、FT/エンコーダによる推定、Provably-Safeとの直接の位置づけ) は候補と実質同一で、最近接の同一ドメイン競合。しかし手法は根本的に異なる: (i) 軌道全体を一括最適化するオフラインB-spline最適化 (式17/31) であり、リアルタイムNMPCのレシーディングホライズン再計画ではない、(ii) FIMは瞬時の感度共分散 (式8の積分形、または最終時刻の Σ_θθ(T)) として一度だけ評価され、蓄積FIMを逐次漸化式で計画コストに戻す構造は存在しない、(iii) 停止判断や適応的長さの機構がない (固定ホライズンT)。候補が明示する4本柱のうち柱1(実行可能領域のθ依存)・柱3(適応的停止)・柱4(タスク並行環境でのオフライン不成立)を、この論文のオフライン一括最適化設計は原理的に持たない。この論文の存在は、候補の新規性主張「把持物体同定という文脈で蓄積を計画コストに戻すのは初」の"文脈限定"を額面通りには支持しない一方、候補固有の「レシーディングホライズンNMPC + 厳密な逐次漸化式 (Woodbury) + 状態共有」という構造とは明確に method レベルで異なる |
| 3 | Hu, Zachariah, Wigren, Stoica, "Adaptive Experiment Design for Nonlinear System Identification with Operational Constraints", arXiv 2502.20941 v3 (2025-11 最終更新) | 非線形システム一般 (振り子モデル等) に対し、b個のサンプルブロックごとにMLEで θ, x_t, v を再推定し、conservative FIM (式13, ブロック単位のヤコビアン蓄積) をL-criterion (式8, 相対誤差改善) としてレシーディングホライズン実験設計 (式16) に用いる。UKFで状態を逐次予測 | **method レベルで異なる** | 既存サーベイ記載の通り「レシーディングホライズン戦略と適応入力設計基準・逐次推定器」を提案するが、Fisher情報の蓄積は式(13)のブロック単位の一括再構築 (`P^-1 + Σ_{i=1}^k E^T V^-1 E`、過去はP^-1という一つの共分散に集約済み) であり、候補が主張する「サンプルごとの厳密な漸化式 (Woodbury恒等式で6×6に畳める)」という計算構造上の主張とは異なる。対象も非線形系一般であり回帰行列のθ非依存性 (候補の閉形式性の根拠) を仮定しない。パラメータ推定は毎ブロックMLE再最適化 (非凸、Basin Hopping) であり、候補のRLS/情報フィルタ的な逐次更新とは推定器のクラスが異なる |
| 4 | Zhang, Zhou, Vasudevan, "Provably-Safe, Online System Identification", RSS 2025 (arXiv 2504.21486) | ARMOURベースの到達可能性解析による安全な励起軌道生成 (条件数最小化, 式30) と、モーメントベース回帰+log-Cholesky制約による頑健区間推定 (Theorem 13, バッチ最小二乗) を反復させる、疎結合な2コンポーネント構成。既存サーベイのhub論文 | **method レベルで異なる** | 「特に検証すべき点(1)」で原文確認済み (詳細は後述セクション参照)。計画コスト (Algorithm 2, ARMOURのcost関数式28) にFIMの逆行列や蓄積共分散は直接入らない。候補の「蓄積を計画コストに入れていない」という否定的引用主張は正確 |
| 5 | Albee, Ekal, Coltin, Ventura, Linares, Miller, "The RATTLE Motion Planning Algorithm for Robust Online Parametric Model Improvement with On-Orbit Validation", RA-L 2022 (arXiv 2203.01547) | 局所計画コスト (式5) に `Γ^T diag(F^-1)` を含み、Γ を現在の共分散水準に基づく指数減衰スケジューリング (CovarWeight, Fig.4) で自動調整。既存サーベイのhub論文 | **method レベルで異なる** | 「特に検証すべき点(1)」で原文確認済み (詳細は後述セクション参照)。共分散はΓのスケジューリングという形で計画コストに影響するが、蓄積FIM `F_{k-1}` を漸化式でトレース/行列式に反映する構造ではなく、各local plan window内で計算される瞬時FIMを使う。候補の主張は部分的に不正確 (「共分散をNMPCに渡していない」は言い過ぎ) だが、蓄積漸化式構造の不在という核心は成立する |
| 6 | Placed, Castellanos, "A General Relationship Between Optimality Criteria and Connectivity Indices for Active Graph-SLAM", RA-L 2022 (DOI 10.1109/lra.2022.3233230) | Active graph-SLAM において、ポーズグラフの情報行列 (蓄積されたエッジ制約の集合) とグラフ連結性指標の関係を一般化し、A/D/E最適性等の最適化基準を探索計画コストへ接続する理論的枠組み | **problem レベルで異なる** | 蓄積情報行列 (グラフ全体のFisher情報、これは構造的に加算的) を計画の意思決定 (次に訪れるべきエッジ/ループクロージャ候補) に戻すという設計思想は候補と同型だが、対象はSLAMのポーズ・ランドマーク推定であり剛体動力学の線形回帰ではない。「蓄積情報行列を計画コストに戻す」というパラダイム自体はactive SLAM分野で既に一般的であることを示す証拠として位置づける (個々の手法との method diff は個別評価していない) |
| 7 | Sathyanarayan, Abraham, "Behavior Synthesis via Contact-Aware Fisher Information Maximization", RSS 2025 (arXiv 2505.12214) | 接触を考慮したFIM最大化枠組みで、接触リッチなデータを能動的に生成するロボット行動を合成 | **problem レベルで異なる** | 既存サーベイのPaper Catalogueに既掲載。瞬時FIM最大化による行動合成であり、蓄積漸化式や停止判断の設計は主眼でない。Vantilborgh+2025の共著者 (Sathyanarayan) が両論文に関与しており、著者コミュニティとしての系譜的つながりを示す傍証 |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| Zhang+2025 (Provably-Safe) | Yes (RSS 2025, arXiv 2504.21486) | あり (https://github.com/roahmlab/OnlineSafeSysID、論文内記載を確認) | 既存サーベイで実在確認済み。本ログでもPDF全文を再確認 (後述) |
| Albee+2022 (RATTLE) | Yes (RA-L 2022, arXiv 2203.01547) | オープンソース化予定の記載あり (脚注1)、リポジトリURL明記なし | 既存サーベイで実在確認済み。本ログでもPDF全文を再確認 (後述) |
| Hu+2025 | Yes (arXiv 2502.20941 v3, 2025-11 最終更新) | https://github.com/jingwei91hu/adaptive-input-design (論文内記載) | 既存サーベイで実在確認済み。本ログでもPDF全文を確認 |
| Kim+2021 (pulse-based cultivation OED+MPC) | Yes (IFAC-PapersOnLine 2021, arXiv 2112.10548) | Do-mpc (CasADi ベース) を使用、専用リポジトリ記載なし | 新規発見。DOI/arXiv IDともに解決確認済み |
| Vantilborgh+2025 (Dual Control Pick-and-Place) | Yes (arXiv 2510.20483, 2025-10) | 記載なし (MuJoCo simulation実験のみ) | 新規発見。arXiv IDの解決を確認済み |
| Placed & Castellanos 2022 | Yes (RA-L 2022, DOI 10.1109/lra.2022.3233230) | 記載未確認 (アブストラクト・メタデータのみ確認、本文は未読) | OpenAlex経由で書誌確認のみ。本文未読のため method diff は控えめに評価 |

## Verdict: incremental

**根拠** (2-3文): Kim et al. 2021 (バイオプロセスOED+MPC) が、候補の中核的な数学構造 (蓄積FIM漸化式をA最適性基準としてレシーディングホライズン計画コストに直接戻し、階層的にオンライン実行する) と実質同型のフレームワークを、異なる工学分野 (非線形バイオプロセス、ロボットではない) で既に確立している。これにより、候補が新規性の防衛線として設定した「文脈限定 (ロボットの把持物体同定という文脈では初)」は、Vantilborgh et al. 2025 (同一ドメインでdual controlを扱うが手法はオフライン一括最適化) の存在と合わせて精査すると、「同じ数学的パラダイムの、異なる回帰構造・異なる安全制約への移植」という性格が強まり、method レベルでの差分 (θ非依存の厳密線形回帰行列によるWoodbury恒等式での6×6畳み込み、到達可能性解析ベースの安全制約との統合、状態共有構造) は残るものの、「両立されてこなかった」「初めて」という強い新規性主張を額面通り distinct と判定するには根拠が不足する。判定基準の「差分は evaluation レベルのみ、または method の表現替え」には該当しない (Kim+2021との差分は対象システムのクラス・安全制約の種別という実質的な method diff が複数残る) ため、distinct と duplicate の中間である incremental に倒す。

**カバーできていない検索角度**: (1) errors-in-variables (TLS/Van Huffel系) 文献の確認は、候補の宿題として明記されていたが本ノベルティチェックの主要検証事項ではないため実施していない (候補側の別タスクとして残る)。(2) 制御理論の教科書的系譜 (Feldbaum 1960, Åström & Wittenmark の dual control 理論そのもの、Fedorov 1972 の逐次D最適計画) は Hu+2025 / Vantilborgh+2025 の引用リストから間接的に存在を確認したが、原著に遡っての「蓄積漸化式をNMPCコストに戻す」という具体的定式化の有無は未検証。(3) 産業制御・化学プロセス工学分野でのadaptive/dual MPCの主要ジャーナル (Journal of Process Control, Automatica) を専門データベース (未接続) で網羅的に検索していないため、Kim+2021に類する先行研究がさらに存在する可能性が高い。特に "recursive OED" "closed-loop identification" のadaptive control分野での確立度は、本ログのカバレッジでは過小評価されている可能性がある。(4) 中国語圏・査読中会議の未索引プレプリント (CoRL 2026, ICRA 2026早期採録) は対象外。(5) 特許文献は対象外。

## log_path

`/home/ak/workspace/realtime_excitation/output/proposals/novelty/V6-accumulated-fim-online-excitation.md` (本ファイル自身)

## 使用した検索系統の内訳 (縮退運用の明記)

- **OpenAlex** (`search_openalex.py`): 4クエリ実行 (蓄積FIM+ロボット、dual control、recursive information matrix+OED、active SLAM)。うち2クエリはヒット0件またはノイズが大きく、WebSearchで補完
- **arXiv API**: `curl` 直叩きで実行を試みたが `http://export.arxiv.org` から `https://` へのHTTP 301リダイレクトを `curl -s`（`-L`なし）が追跡せず複数回空応答となった。この失敗を受けて、書誌確認はWebSearch、本文確認が必要な3論文 (Hu+2025, Kim+2021, Vantilborgh+2025) はarXiv PDFを直接ダウンロードしてReadツールで全文読解する方式に切り替えた。この切り替えは縮退運用の一部として本ログに明記する
- **WebSearch**: 6クエリ実行。Kim+2021とVantilborgh+2025という決定的な近接文献の発見はいずれもWebSearch経由 (前者は直接クエリ、後者はdual control検索の副産物)
- **PDF全文確認 (Read)**: RATTLE (Albee+2022, 既存literature/papers配置済み)、Provably-Safe (Zhang+2025, 既存配置済み、9ページ分)、Hu+2025 (新規ダウンロード)、Kim+2021 (新規ダウンロード)、Vantilborgh+2025 (新規ダウンロード) の計5本を全文で確認した
- 3系統 (OpenAlex / arXiv API相当 (代替方式含む) / WebSearch) すべてを実行しているため、SKILL.mdの縮退規則 (3系統未満でdistinct不可) には抵触しない。ただし今回はincremental判定のため、この規則の適用可否は判定に影響しない

## 特に検証すべき点: 結論

### (1) 否定的引用主張2件の原文確認

**主張A「Albee et al. (RATTLE) は共分散をNMPCに渡していない」**: **不正確 (部分的に誤り)**。
RATTLE論文 (arXiv 2203.01547) Section III-B, 式(5)で、局所計画のコスト関数は
`J = Σ [x^T Q x + u^T R u + Γ^T diag(F^-1)]` であり、FIMの逆行列 `F^-1` を明示的にコストに含む。
さらにΓ (情報重み) はSection III-B, Fig.4のCovarWeightアルゴリズムにより、現在の推定共分散 `Σ_k`
に基づいて指数関数的にスケジューリングされる (`γ_i ← γ_i,0 exp(-βσ_{n,i}/σ_i)`)。
したがって「共分散を計画に渡していない」は誤りであり、RATTLEは共分散水準を計画コストの重み調整に
明示的に使っている。

ただし候補が実際に主張したかった構造 (「過去の蓄積FIM `F_{k-1}` を漸化式でトレース/行列式として
計画コストのF^-1項に累積反映する」) は、RATTLEには存在しない。RATTLEの `F` は各local plan
window内 (式5のホライズンN) で新規に計算される瞬時FIMであり、過去windowの蓄積情報を漸化式で
現在の計画コストに畳み込む機構はない。EKF (Section III-D) は状態・パラメータの現在共分散 `Σ_θ` を
保持するが、これはΓのスケジューリングという間接的な形でのみ計画に影響し、FIM自体の蓄積漸化式
としては使われていない。

結論: 「共分散をNMPCに渡していない」という字義通りの主張は誤り。候補が示すべき正確な差分は
「RATTLEは現在共分散に基づく重みスケジューリングを行うが、蓄積FIMの漸化式をA/D最適性の
形で計画コストに直接畳み込む構造は持たない」である。候補側はこの主張を修正すべき。

**主張B「Provably-Safe (Zhang+2025) は蓄積を計画コストに入れていない」**: **正確**。
Provably-Safe論文 (arXiv 2504.21486) Section V-B, 式(30)で、励起軌道生成のコスト関数は
標準動力学レグレッサ `W(k)` の条件数最小化のみ (`min_k cond(W(k)^T W(k))`) であり、FIMの逆行列や
蓄積共分散は含まれない。Algorithm 2 (Provably-Safe Online System Identification) の構造は、
(i) ARMOURによる安全な励起軌道生成 (Line 7, 条件数最小化)、(ii) 収集データ全履歴からのバッチ
再最適化によるSysID (Line 8, Algorithm 1 = Theorem 13の局所最小化)、という2ステップの反復であり、
両者は疎結合 (計画コストにSysIDの出力である共分散や区間推定が直接入らない) である。
Section IV, Theorem 13の区間推定 `θ*_e(m) + ∂θ*_e/∂m ([m]-m)` は解析後の事後的な保証であり、
次回の計画コストにフィードバックされる項ではない。

結論: 「蓄積を計画コストに入れていない」という候補の主張は原文と整合する。ただしProvably-Safeが
「入れていない」ことは著者の見落としではなく、条件数最小化という別の最適性基準を意図的に選択した
結果であることに注意 (Related Work, Section IIで先行研究のFIM最大化アプローチ[27]に言及しつつ
条件数を採用した理由は明記されていないが、Section Vで到達可能性解析ベースの安全制約との
整合性を優先したと推察される)。

### (2) 蓄積FIM漸化式を計画コストに戻す先行研究の他分野での存在

**結論: 存在する。候補の「文脈限定」主張の根拠を実質的に弱める最重要の発見。**

Kim, Krausch, Aizpuru et al. (IFAC 2021, arXiv 2112.10548) が、バイオプロセス工学 (並列ミニ
バイオリアクターのパルス給餌制御) の文脈で、候補と数学的に同型の構造を確立している。
具体的には式(17) `(C_[0,tp](θ̂))^-1 ≈ (C_[0,t0](θ̂))^-1 + Σ_r Σ_{ti∈M+} s_r(ti)^T Σ_i^-1 s_r(ti)`
が蓄積FIM漸化式そのものであり (候補の `F_k = F_{k-1} + W_k^T Σ^-1 W_k` と対応関係は明確)、
これをA最適性基準 `ψ_A = Tr(C_[0,tp])/n_θ` (式18a) としてレシーディングホライズンの実験設計
最適化問題 (式21a, `min_u ψ_A`) に直接投入し、さらに計算複雑性を回避するための階層構造
(低頻度の非拘束OED + 高頻度のauxiliary MPCによる制約遵守、式22) でオンライン実行する。
この階層化構造は候補が言及していない追加の工夫だが、蓄積FIM→計画コスト直接投入という
中核パラダイムは候補と一致する。

さらにactive SLAM分野 (Placed & Castellanos 2022 RA-L 等) でも、蓄積情報行列 (グラフ全体の
Fisher情報) をA/D/E最適性等の基準で探索計画コストに接続する枠組みは確立した設計思想である
ことをOpenAlex検索で確認した (該当論文群20件超のヒット)。ロボット自己身体パラメータ同定
(dual control系譜、Feldbaum 1960に遡る) やadaptive experiment designの制御理論本流でも、
「逐次実験の蓄積情報を次の実験設計にフィードバックする」という発想自体はPronzato 2007
(Automatica, 被引用243) 等で長く確立されている。

したがって、「蓄積した実測FIMを計画コストの意思決定に戻す」という抽象化レベルでのパラダイムは
把持物体同定という文脈に限定されない。候補の新規性は、この確立したパラダイムを (a) θ非依存の
厳密線形回帰行列という特殊構造を持つ剛体動力学に適用し、(b) Woodbury恒等式による6×6への
厳密な畳み込みという計算上の具体的定理を導出し、(c) 到達可能性解析ベースの安全制約
(ARMOUR系) との統合を視野に入れる、という三点の具体化に存在する。これは method レベルの
新規性ではあるが、「パラダイムが両立されてこなかった」という候補の中核主張の強度を下げる。

### (3) Hu et al. 2025 (arXiv 2502.20941) との差分

**結論: method レベルで明確に異なる。距離は遠い。**

Hu+2025はロボットではなく非線形システム一般 (数値実験は振り子モデル) を対象とし、以下の点で
候補と異なる:

1. **蓄積の形式**: Hu+2025の式(13)は、過去データ `y_1:t` をMLE要約統計量 `θ̂, x̂_t, v̂` とその
   共分散 `P` (式11のブロック対角) に一括圧縮し、新規k個のサンプルのヤコビアン `E_{t+i}` を
   加算する。これは「毎ブロックでMLE再推定→そのMLEの誤差共分散を次の設計の起点にする」
   という構造であり、候補の「サンプルごとの厳密な閉形式漸化式 (Woodbury)」とは推定器の
   クラス自体が異なる (Hu+2025はBasin Hopping + BFGSによる非凸最適化を毎ブロック実行、
   候補はRLS/情報フィルタ的な逐次更新)。
2. **線形性の仮定**: Hu+2025は非線形系一般 `x_{t+1} = f_θ(x_t, u_t)` を対象とし、θに関する
   線形性を仮定しない。候補の中核的な数学的単純化 (Wがθ非依存だからFIM蓄積が厳密) は、
   Hu+2025のフレームワークでは成立しない (Hu+2025は式(4)の非線形再帰による近似的な
   ヤコビアン線形化に依拠する)。
3. **安全制約の種別**: Hu+2025の制約は単純な状態上下限 (式3, ペナルティ項式15) であり、
   衝突回避や到達可能性解析は扱わない。
4. **対象領域**: ロボットマニピュレータの把持物体同定という応用は一切扱わない。

両者の共通点は「オンライン実験設計」「レシーディングホライズン」という抽象度に留まり、
具体的な数式・推定器・対象システムは明確に異なる。既存サーベイのPaper Catalogueの記述
(「レシーディングホライズン戦略と新たな適応入力設計基準・逐次推定器」) は正確であり、
候補との差分は当初の想定通りmethodレベルで大きい。

## 参考文献

- Kim, J.W., Krausch, N., Aizpuru, J., Barz, T., Lucia, S., Martínez, E.C., Neubauer, P., Cruz Bournazou, M.N., "Model predictive control guided with optimal experimental design for pulse-based parallel cultivation", IFAC-PapersOnLine, 2021, arXiv:2112.10548
- Vantilborgh, V., Sathyanarayan, H., Crevecoeur, G., Abraham, I., Lefebvre, T., "Dual Control Reference Generation for Optimal Pick-and-Place Execution under Payload Uncertainty", arXiv:2510.20483
- Hu, J., Zachariah, D., Wigren, T., Stoica, P., "Adaptive Experiment Design for Nonlinear System Identification with Operational Constraints", arXiv:2502.20941
- Zhang, B., Zhou, Z., Vasudevan, R., "Provably-Safe, Online System Identification", RSS 2025, arXiv:2504.21486 (既存サーベイ hub 参照)
- Albee, K., Ekal, M., Coltin, B., Ventura, R., Linares, R., Miller, D.W., "The RATTLE Motion Planning Algorithm for Robust Online Parametric Model Improvement with On-Orbit Validation", RA-L 2022, arXiv:2203.01547 (既存サーベイ hub 参照)
- Placed, J.A., Castellanos, J.A., "A General Relationship Between Optimality Criteria and Connectivity Indices for Active Graph-SLAM", RA-L 2022, DOI 10.1109/lra.2022.3233230
- Sathyanarayan, H., Abraham, I., "Behavior Synthesis via Contact-Aware Fisher Information Maximization", RSS 2025, arXiv:2505.12214 (既存サーベイ Paper Catalogue 参照)
