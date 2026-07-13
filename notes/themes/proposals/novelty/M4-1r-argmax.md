# Novelty Log: M4-1r 準最適集合内周回選択による安全励起計画のargmax単点性の除去

## 環境縮退の記録

Semantic Scholar MCP は不通のため使用不可。以下で代替した。

- **OpenAlex script**: フレーズクエリ（`"near-optimal" excitation trajectory diverse selection identification` 等）が AND ではなく無関係語への拡散ヒットになる不具合を再確認した（1 件目は総ヒット 251 件中上位がテンソル分解・画像マッチングのサーベイ、2 件目は総ヒット 315,718 件中上位が化学・遺伝学論文）。M4-1 のログで報告済みの不具合が再現しており、直接系での OpenAlex 使用は事実上不採用とした。
- **arXiv API 直叩き (export.arxiv.org)**: `curl` で HTTP 301 を返すのみでリダイレクト追従（`-L`）後も本文を取得できず（0 バイト）。本セッションでも不通が継続。
- **WebSearch + WebFetch**: 主力として使用。個別論文の abstract ページへの WebFetch は成功し、候補論文の問題設定・手法の要約を複数本について取得できた。

縮退の結果、**直接系・構造系・隣接系のいずれも arXiv API 抜きの WebSearch + 個別 WebFetch** で実施。系統数は 3 を満たすが、arXiv API 不通のため直近数週間の未采録プレプリントの網羅性は通常より弱い（自己申告角度を参照）。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"near-optimal" excitation trajectory diverse selection identification` | OpenAlex script | 20（無関係ヒットのみ、有効ヒット 0） |
| 直接系 | `"epsilon-optimal" OR "near-optimal set" diverse candidate selection experiment design` | OpenAlex script | 20（無関係ヒットのみ、有効ヒット 0） |
| 直接系 | `near-optimal excitation trajectory set diverse selection online system identification safety-constrained robot arxiv 2025 2026` | WebSearch | 9 |
| 直接系 | `Zhang Vasudevan provably safe online system identification follow-up 2026 arxiv reachability payload` | WebSearch | 9（follow-up 論文なし、原論文のみ再ヒット） |
| 直接系 (深掘り) | "Identifying All ε-Best Arms in (Misspecified) Linear Bandits" (arXiv:2510.00073) | WebFetch | 1（abstract 要約取得） |
| 構造系 | `"tied optimal" OR "near-optimal set" diverse candidate selection persistent excitation adaptive control arxiv` | WebSearch | 7 |
| 構造系 | `diverse batch selection near-optimal candidates Fisher information experiment design robot manipulator receding horizon` | WebSearch | 9 |
| 構造系 | `determinantal point process near-optimal ties diverse selection batch active learning avoid redundant information gain` | WebSearch | 9 |
| 構造系 | `receding horizon persistent excitation degeneracy tie-breaking multiple optimal candidates robot identification 2025 2026` | WebSearch | 10 |
| 構造系 (深掘り) | "Batch Active Learning Using Determinantal Point Processes" (arXiv:1906.07975) | WebFetch | 1（abstract 要約取得） |
| 隣接系 | `robot excitation trajectory planning "subspace angle" OR "principal angle" past regressor diversify online identification` | WebSearch | 9 |
| 隣接系 (深掘り) | "Dual Control Reference Generation for Optimal Pick-and-Place" (arXiv:2510.20483) | WebFetch | 1（abstract 要約取得） |
| 隣接系 (深掘り) | "Deficient Excitation in Parameter Learning" (arXiv:2503.02235) | WebFetch | 1（abstract 要約取得） |
| 隣接系 (深掘り) | "Batched Bayesian optimization by maximizing the probability of including the optimum" (arXiv:2410.06333) | WebFetch | 試行、PDF バイナリ解析失敗のため断念 |
| 既知資産 | M4-1 novelty log（本 skill が直近に実施した Zhang+2025 / ARMOUR / RATTLE / Lu&Cannon の内部構造確認結果） | ローカル | 7 論文分を再利用 |
| 既知資産 | literature-survey Paper Catalogue（52 本）、特に Gap 1 / Foundation 3・4 / hub Zhang+2025・Albee+2022 | ローカル | 52（再利用） |

## Nearest prior work (N=8)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Zhang, Zhou, Vasudevan, "Provably-Safe, Online System Identification" (RSS 2025, arXiv:2504.21486) | ARMOUR 型到達可能性解析で安全な軌道パラメータ族を毎周期計算し、励起指標最良の 1 点（Bezier 制御点）を選ぶオンライン安全励起計画 | **method レベルで直接対抗（候補が明示的に置換対象とする baseline）** | 候補は本論文の計画則を「argmax による単一最適解の逐次選択」と正確に特徴づけており、M4-1 ログで確認済みの通り、この特徴づけ自体は Zhang+2025 の実際の設計（Bezier 制御点空間上で候補を列挙し最良点を選ぶ）と整合する。候補の新規性は「argmax を εニアオプティマル集合内の多様化選択則に置き換える」という具体的な変更にあり、Zhang+2025 はこの縮退（同点候補の存在）を検証も利用もしていない。この点で method レベルの明確な差分がある |
| 2 | Albee, Ekal et al., "RATTLE" (RA-L 2022, arXiv:2203.01547) | 情報獲得軌道とタスク軌道を重み付け両立させるレシーディングホライズン計画 + tube MPC。FIM トレース重み付き項を計画コストに加える | **method レベルで一部共有、対立軸は異なる** | 候補が「Foundation 3 の統計的励起基準を単一最適解選択としてのみ運用する」と批判する対象の一つ。RATTLE は連続コスト関数への重み付き加算であり、そもそも離散的な argmax 選択構造を持たない（M4-1 ログ Diff #5 で確認済み）。したがって RATTLE には「argmax の単点性」という候補の批判対象そのものが該当しない可能性があり、候補が RATTLE を Zhang+2025 と同列に「argmax で一意に選び切る」と記述している部分は、RATTLE の実際の最適化構造（連続重み付き和のコスト最小化）とは厳密には一致しない疑いがある |
| 3 | "Identifying All ε-Best Arms in (Misspecified) Linear Bandits" (LinFACT, arXiv:2510.00073, 2025) | 線形バンディットで最適値から高々 ε 劣る腕をすべて同定する問題を扱い、情報理論的下限にマッチするサンプル複雑性を達成するアルゴリズムを提案 | **problem レベルで直接近接、method レベルで異なるタスク** | 「εベスト集合＝閾値内で同点の候補集合をすべて特定する」という問題設定は、候補の準最適集合の定義（最良値から許容幅 ε 以内の候補すべて）と同一の構造を持つ。ただし LinFACT のタスクは集合の**同定**（全メンバーを漏れなく特定すること）であり、候補が提案する集合の**中からの多様化選択**（過去と異なる方向を優先）ではない。両者は「εベスト集合」という共通の数学的対象を扱うが、その対象に対して行う操作が異なるため method レベルで別種の研究である |
| 4 | Biyik, Wang, Anari, Sadigh, "Batch Active Learning Using Determinantal Point Processes" (arXiv:1906.07975, 2019) | 能動学習のバッチ選択において、品質（情報量）と多様性を DPP（行列式点過程）で同時に扱う。DPP のモード近似アルゴリズムを提案し、品質のみの選択より優れることを示す | **method レベルで構造的に近接、適用領域が異なる** | 「高品質候補が複数存在する縮退状況で、冗長性を避けて多様なサブセットを選ぶ」という発想は候補の核心と同型である。DPP は候補集合全体に対する多様性・品質のトレードオフを行列式で一体的に扱う点で、候補の「εで足切り後に部分空間角度で多様化」という 2 段階的な設計より数学的に洗練されている。候補が DPP のような確立した多様化選択の枠組みを参照せずに、独自の 2 段階ヒューリスティック（ε 足切り + 主成分角度最大化）を「新規」として提示している点は、既存の多様化選択理論との関係を明確にしないまま議論を進めるリスクがある。ただし DPP 自体はロボットの安全制約付き励起計画には未適用であり、安全集合近似との統合は候補固有の貢献になりうる |
| 5 | "Dual Control Reference Generation for Optimal Pick-and-Place" (arXiv:2510.20483, 2025) | ペイロード不確実性下での dual control（探索と制御の同時最適化）による参照軌道生成。Fisher 情報を推論に組み込み、タスク実行と同時にシステム同定を行う | **problem レベルで隣接、method 未確認（多様化機構なし）** | 同じくマニピュレータの unknown payload に対する Fisher 情報ベースの軌道生成だが、WebFetch で取得できた範囲では複数候補からの選択・多様化という構造を持たない（単一の最適制御問題として定式化）。候補の argmax 批判とは独立した設計思想（dual control の期待コスト最小化）であり、直接の重複はない |
| 6 | "Deficient Excitation in Parameter Learning" (arXiv:2503.02235, 2025) | 励起不足(DE)条件下で識別可能・非識別可能な部分空間をオンラインで計算するアルゴリズムを提案し、識別可能部分空間内での学習誤差収束を保証する | **problem レベルで部分的に近接、method は異なる** | 「部分空間」を扱う点で候補の「過去 W ステップの回帰行列列空間に対する主成分角度」という機構と用語的に近接するが、DE 論文は候補選択の多様化ではなく、既知の励起で識別可能な部分空間とそうでない部分空間を分離する解析であり、機構としては別種。ただし「部分空間の直交性を励起の指標に使う」という発想の先行例として、候補の理論的位置づけを補強する引用候補になりうる |
| 7 | Michaux, Holmes, Vasudevan et al., "Reachable Sets for Safe, Real-Time Manipulator Trajectory Design" (ARMOUR 系基礎論文, arXiv:2002.01591) | 軌道パラメータの関数として Joint/Forward Reachable Set を計算し、パラメータ空間上の制約として安全性を課す | **problem レベルで基盤共有、method には抵触しない** | 候補が「毎周期、安全制約を満たす軌道パラメータ族 {k} を計算する」という前提として正しく参照する基盤研究。この基盤自体は軌道パラメータ族を列挙する計算構造を提供するのみで、その後の選択則（argmax か多様化選択か）には中立。M4-1 ログで指摘された「軌道パラメータ化 vs 瞬時実行可能集合」という二分法の誤認は M4-1r には持ち越されておらず、M4-1r は軌道パラメータ族の存在をそのまま前提として使っている点で M4-1 より基盤との整合性が高い |
| 8 | Lu, Cannon, "Forward-looking persistent excitation in model predictive control" (Automatica 2021, arXiv:2004.01625) | MPC のレシーディングホライズン内で PE 条件を先読みして構成することで、myopic な励起劣化を防ぐ | **problem レベルで直接関連（候補が自己申告する弱点そのもの）** | 候補は「本提案は過去 W 周期を見る後方参照、forward-looking PE は将来を予測する前方参照」と自ら整理しており、この整理は Lu & Cannon の実際の構造（将来の複数ステップにわたる PE 条件を MPC の制約として組み込む前方参照設計）と概ね整合する。ただし両者が「なぜ後方参照で十分か（またはなぜ不十分か）」を定量的に比較していない点は未解決のまま。後方参照の多様化選択が前方参照設計の近似的代替になるという主張は、候補の自己申告通り理論的検証を欠く |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| Zhang+2025 "Provably-Safe, Online System Identification" | Yes — arXiv:2504.21486, RSS 2025（survey で既に実在確認済み、DOI 10.15607/rss.2025.xxi.121） | [project page](https://roahmlab.github.io/OnlineSafeSysID/) | 候補が明示的に置換対象とする baseline。argmax 選択構造の存在は M4-1 ログの内部構造確認で裏付け済み |
| RATTLE (Albee+ 2022) | Yes — arXiv:2203.01547, RA-L 2022（survey で既に実在確認済み） | 論文内実装記述のみ、公開 repo 未確認 | 候補が Zhang+2025 と同列に扱うが、連続重み付きコスト構造であり argmax 単点性の批判対象として適切かは要検討（Diff #2） |
| Lu & Cannon (Automatica 2021, forward-looking PE) | Yes — arXiv:2004.01625（M4-1 ログで実在確認済み） | 論文内実装記述のみ | 候補が自己申告で言及するが、理論的関係の整理は未実施のまま |
| ARMOUR (Michaux et al.) | Yes — arXiv:2002.01591（M4-1 ログで実在確認済み） | [roahmlab GitHub](https://roahmlab.github.io/OnlineSafeSysID/) 経由 | 候補の安全集合近似の計算基盤として妥当に参照 |

6 本のため reference-verify skill 起動の要件（6 本以上でサブエージェント起動）に該当するが、全 4 本とも M4-1 ログまたは既存サーベイで実在確認済みのため、inline 確認の再利用で完了とした（新規未検証の baseline なし）。

## Verdict: incremental

**根拠**: 候補の中核主張（Zhang+2025 / RATTLE の励起計画則を「argmax による単一最適解選択」と特徴づけ、これを εニアオプティマル集合内の多様化選択則に置換する）自体は、対抗対象を正確に記述している点で M4-1（同シリーズの前候補）より前提の正確性が高い。しかし検証の結果、「準最適集合からの多様化選択」という問題設定と機構には、少なくとも 2 つの近接した先行研究群が存在する。第一に、能動学習分野の DPP ベースバッチ選択（Diff #4）が「高品質候補の縮退を検出し多様性で選ぶ」という同型の発想を、候補の 2 段階ヒューリスティック（ε 足切り＋主成分角度）より数学的に統一された枠組み（行列式最大化）で既に確立している。候補はこの確立した多様化選択理論を参照せず、独自機構として提示しており、両者の関係整理（DPP の特殊ケースなのか、独立に正当化されるヒューリスティックなのか）を欠く。第二に、線形バンディットの ε-best arm identification（Diff #3）が候補と同一の数学的対象（εベスト集合）を既に理論的に扱っており、候補の「集合内選択」がこの理論とどう接続するかも未整理である。これらは method レベルで候補と同一ではないが、候補が新規性の根拠とする「準最適集合の多様化選択」という発想の一般形が確立分野に既に存在することを意味し、候補独自の寄与は「安全制約付きロボット励起計画への適用」と「過去 W ステップとの主成分角度による多様化則の具体化」という**適用対象とヒューリスティックの具体化**に絞られる。この絞り込みは method の表現替えの域を出ず、既存の多様化選択理論（DPP、ε-best 集合同定）との明示的な差別化を欠いたままでは新規性の主張として不十分であり、**incremental** と判定する。再提出には (a) DPP ベース多様化選択との関係（本提案がその特殊ケースか、安全制約下で DPP が使えない理由があるのか）を明確化すること、(b) ε-best arm identification 理論を安全制約付きオンライン励起へ接続する際の理論的困難（安全集合が時変であること等）を具体的に述べることが必要。一方で、候補の自己申告する弱点（準最適集合の非自明な大きさが未検証、forward-looking PE との理論的関係が未整理）は今回の検証でも未解消のまま残っており、この 2 点は再提出時にも引き続き対処が必要な弱点として残る。

**カバーできていない検索角度**:
1. **arXiv API が本セッションでも HTTP 301 のまま不通**。直近 1–2 ヶ月（2026 年 6–7 月）の未采録プレプリントを直接系で網羅的に洗えていない。特に "ε-best arm" や "diverse selection" と "system identification" を組み合わせた直近投稿が WebSearch のインデックス反映ラグで漏れている可能性がある。
2. **"Batched Bayesian optimization by maximizing the probability of including the optimum" (arXiv:2410.06333) の内容が未確認**。WebFetch が PDF バイナリを生テキストとして返しほとんど解析不能だったため、この論文（タイトルから見て「最適解を含む確率を最大化するバッチ選択」という、候補の準最適集合の思想と極めて近い可能性がある）との差分を判定できていない。次段階（red-team A1）で HTML 版の取得や別ルートでの再確認が望ましい。
3. **DPP（行列式点過程）による多様化選択が安全制約付きオンライン励起計画に適用された先行研究の有無**を専用に検索していない。DPP ベース多様化とロボット安全計画（reachability-based safe set）を明示的に組み合わせた論文が既に存在するかどうかは、Verdict を incremental から duplicate に格下げしうる重要な未確認事項である。
4. **能動学習・実験計画法コミュニティにおける「myopic ties の多様化」の理論（例: セカンダリ基準としての多様性を主基準の劣化保証付きで導入する研究）を体系的には洗っていない**。今回は DPP という代表例 1 本の深掘りにとどまり、同系統の他手法（例: greedy submodular diversification の理論保証付き変種）との網羅比較は未実施。
