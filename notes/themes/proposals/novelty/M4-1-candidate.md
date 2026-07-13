# Novelty Log: M4-1 実行可能集合形状駆動励起（軌道パラメータ化前提の除去）

## 環境縮退の記録

Semantic Scholar MCP は不通のため使用不可。以下で代替した:

- **OpenAlex script**: フレーズクエリ (`"instantaneous reachable set" excitation` 等) が期待通りに機能せず（AND ではなく無関係語への拡散ヒットが大半）、直接系の 1 系統は実質的に不採用とし WebSearch に切り替えた。
- **arXiv API (WebFetch 経由)**: `export.arxiv.org/api/query` が本セッションで一貫して HTTP 503 を返し不通。直接系の arXiv 直叩きクエリは実行できなかった。
- **WebSearch + WebFetch (個別論文ページ)**: 主力として使用。個々の論文の abs ページ・HTML full text (arxiv.org/html/*) への WebFetch は成功し、中核論文（Zhang+2025, ARMOUR 原論文）の内部構造をピンポイントで確認できた。

縮退の結果、**直接系は arXiv API 抜きの OpenAlex(限定的) + WebSearch**、**構造系・隣接系は WebSearch + 個別 WebFetch** で実施。系統数は 3 を満たすが、直接系のカバレッジは通常より弱い（自己申告角度を参照）。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"reachable set" excitation trajectory identification` | OpenAlex script | 20 (無関係ヒット多数、有効ヒット 0) |
| 直接系 | `instantaneous reachable set excitation trajectory online system identification manipulator 2025 2026` | WebSearch | 10 |
| 直接系 | `"feasible set" driven excitation OR "safe set" excitation trajectory-free online parameter identification robot` | WebSearch | 8 |
| 直接系 (深掘り) | Zhang+2025 (arxiv.org/html/2504.21486v1) 内部構造確認 | WebFetch | 1 (全文) |
| 直接系 (深掘り) | ARMOUR 原論文 (arxiv.org/abs/2002.01591) 内部構造確認 | WebFetch | 1 (abs+一部) |
| 構造系 | `Zhang Vasudevan online system identification follow-up 2026 reachability payload estimation arxiv` | WebSearch | 10 |
| 構造系 | `"myopic" OR "non-myopic" excitation trajectory receding horizon system identification robot arxiv 2025` | WebSearch | 10 |
| 構造系 (深掘り) | Hu+2025 (arxiv.org/abs/2502.20941) | WebFetch | 1 |
| 構造系 (深掘り) | Sathyanarayan+2025 (arxiv.org/abs/2505.12214) | WebFetch | 1 |
| 隣接系 | `"persistent excitation" reachable set OR feasible set geometry direct optimization without trajectory parameterization control` | WebSearch | 7 |
| 隣接系 | `"persistent excitation" adaptive control reachable set` | OpenAlex script | 15 |
| 既知資産 | literature-survey Paper Catalogue (52 本) 全体レビュー、特に Gap 1 / Foundation 4 / hub Zhang+2025・Albee+2022・Swevers+1997 | ローカル | 52 (再利用) |

## Nearest prior work (N=7)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Zhang, Zhou, Vasudevan, "Provably-Safe, Online System Identification" (RSS 2025, arXiv:2504.21486) | ARMOUR 型到達可能性解析で軌道パラメータ k の連続体に対する reachable set を毎周期計算し、その中から励起最適な k（Bezier 曲線の制御点）を選ぶオンライン安全励起計画 | **method レベルで部分的に重複、problem 定義に事実誤認あり** | 候補は「既存手法は軌道パラメータ化を経由してから安全性を課す」と主張するが、Zhang+2025 の到達可能集合そのものが軌道パラメータ k でインデックスされた族（"a prespecified continuum of trajectories" 上の reachable set）であり、候補が提案する「瞬時実行可能集合を軌道パラメータ化を経由せず直接使う」という対立軸は、ARMOUR の実際の計算構造とは合致しない。むしろ候補の提案は「軌道パラメータの次元を切り詰めて瞬時方向選択に retreat した」特殊ケースと解釈でき、Zhang+2025 が Bezier で保持している複数ステップ先の到達可能性を捨てる分だけ後退している疑いがある |
| 2 | Michaux, Holmes, Vasudevan et al., "Reachable Sets for Safe, Real-Time Manipulator Trajectory Design" (ARMOUR 系基礎論文, arXiv:2002.01591) | Joint Reachable Set (JRS) / Forward Reachable Set (FRS) を軌道パラメータの関数として計算し（"reachable set of parameterized trajectories for each joint"）、パラメータ空間上の制約として障害物回避を課す | **method レベルで直接抵触** | 候補の中核主張「実時間到達可能性解析が返すのは軌道ではなく瞬時実行可能集合であり、それを軌道パラメータへ変換する現行設計が情報を損失する」という前提そのものが、ARMOUR の定義（JRS/FRS は軌道パラメータでパラメータ化された族）と食い違う。到達可能性解析は最初から軌道パラメータの部分空間として計算されており、「軌道パラメータ化を経由しない reachable set」という二分法は ARMOUR 系内部では成立しない |
| 3 | Sathyanarayan et al., "Behavior Synthesis via Contact-Aware Fisher Information Maximization" (RSS 2025, arXiv:2505.12214) | 各時刻で接触を考慮した Fisher 情報量を最大化する行動を選び、創発的 (emergent) な接触探索行動を生成する | **problem 近接、method 未確認 (詳細非開示)** | Abstract レベルでは「瞬時の情報最大化方向を追う」という構造が候補の「瞬時最適化のみ」に近い可能性が高いが、full text の取得に失敗（WebFetch がメソッド詳細を返さず）、軌道パラメータ化の有無・myopic 性への対処法を確認できていない。**カバーできていない検索角度として持ち越す** |
| 4 | Hu et al., "Adaptive Experiment Design for Nonlinear System Identification with Operational Constraints" (arXiv:2502.20941) | レシーディングホライズン戦略 + 新規適応入力設計基準 + 逐次推定器の統合 | **method レベルで一部隣接、詳細未確認** | レシーディングホライズン構造自体は Zhang+2025 と同系統（局所ホライズンでの励起計画）。到達可能集合の幾何を直接使うか軌道パラメータを介するかの詳細は full text 未取得のため確認できず |
| 5 | Albee, Ekal et al., "RATTLE" (RA-L 2022, arXiv:2203.01547) | 情報獲得軌道とタスク軌道を重み付け両立させるレシーディングホライズン計画 + tube MPC | **method レベルで異なる（線形化 tube MPC、reachability ベースでない）** | 候補が批判する「軌道中心の計画構造」の代表例として妥当。ただし到達可能性解析ではなく線形化 + tube robust MPC を用いる点で候補の対抗軸（reachability 直結）とは技術的に別系統 |
| 6 | Lu, Cannon, "Forward-looking persistent excitation in model predictive control" (Automatica 2021 / arXiv:2004.01625) | MPC のレシーディングホライズン内で PE 条件を先読みして構成することで、myopic な励起劣化を防ぐ | **problem レベルで直接関連（隣接分野の解決策）** | 候補が自認する弱点「瞬時最適化は本質的に myopic」は、適応制御・MPC 分野では既に "forward-looking PE" として対処法が存在する。候補はこの隣接分野の解決策を参照しておらず、瞬時最適化から一歩も出ない設計のままでは、この隣接分野が既に超えた限界に留まるリスクがある |
| 7 | Swevers et al., "Optimal robot excitation and identification" (TRA 1997) | フーリエ級数パラメータ化 + 最尤推定 + 共分散行列式最小化のオフライン大域励起設計 | **problem レベルで対比対象（候補が乗り越えたいベースライン）** | 候補が「大域的励起性の基準」として暗黙に参照する古典。候補は Swevers の周期性による S/N 比改善効果を瞬時方式でどう再現するかの理論を持たない（gap_refs G1 の指摘通り） |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| ARMOUR (実時間到達可能性解析, Michaux/Vasudevan 系) | Yes — arXiv:2002.01591 (WebFetch で abs 確認、内容も一部確認) | [roahmlab GitHub](https://roahmlab.github.io/OnlineSafeSysID/) 経由で関連実装あり | 候補が「基盤が揃った」と主張する enabler そのもの。ただし JRS/FRS が軌道パラメータでインデックスされる点は候補の前提と矛盾（上記 Diff #2） |
| Zhang+2025 Bezier レシーディングホライズン | Yes — arXiv:2504.21486, RSS 2025 (survey で既に実在確認済み、DOI 10.15607/rss.2025.xxi.121) | [project page](https://roahmlab.github.io/OnlineSafeSysID/) | 候補が明示的に対抗する baseline。内部構造の詳細確認により、候補の対立軸設定に誤認がある可能性が判明（上記 Diff #1） |
| フーリエ級数 (Swevers+1997) | Yes — 既存サーベイで実在確認済み (DOI 10.1109/70.631234) | なし（1997 年論文） | オフライン基準として妥当な参照 |

6 本未満のため reference-verify skill の起動要件（6 本以上でサブエージェント起動）には該当せず、inline 確認で完了。

## Verdict: incremental

**根拠**: 候補の中核主張は「既存手法が軌道パラメータ化を経由してから安全性を課す」ことを問題視し、それを瞬時実行可能集合の直接利用に置き換える点にあるが、検証の結果、対抗対象である ARMOUR / Zhang+2025 の到達可能集合自体が軌道パラメータでインデックスされた族として定義されている（Diff #1, #2）。したがって候補が設定する「軌道パラメータ化 vs 瞬時実行可能集合」という二分法は、ARMOUR 系の実際の計算構造の記述として不正確であり、この二分法の上に立つ novelty 主張は根拠が揺らぐ。一方で、候補が提案する「軌道パラメータを一切保持せず、毎周期の実行可能集合内で貪欲に励起方向を選ぶ」という具体的な設計（Bezier 制御点や複数ステップ先の軌道パラメータを持たない、真に瞬時な射影ベース最適化）自体は、Zhang+2025 が保持する「数ステップ先を見る」構造を意図的に削ぎ落とす点で method レベルの具体的差分ではある。ただし候補の自己申告通りこれは非 myopic 化という分野の要請（Gap 1）と逆行する設計変更であり、かつ隣接分野（MPC の forward-looking PE, Diff #6）が既に対処した limitation を再導入するリスクが高い。以上より、method の表現替え・前提認識の誤りを含む差分にとどまり **incremental** と判定する。再提出には (a) ARMOUR の JRS/FRS が軌道パラメータ族であるという事実を踏まえて対立軸を再定義すること、(b) 非 myopic 化の理論的手当て（forward-looking PE 等の隣接知見の吸収）を最低限含めることが必要。

**カバーできていない検索角度**:
1. **arXiv API が本セッション全体で HTTP 503 のため不通**。直近 1–2 ヶ月（2026 年 6–7 月）の未采録プレプリントを直接系で網羅的に洗えていない。WebSearch のインデックス反映ラグにより、直近数週間の投稿が検索結果に出ない可能性がある。
2. **Sathyanarayan+2025 (Contact-Aware FIM) と Hu+2025 の method 詳細が未取得**（WebFetch が abstract 以上の情報を返さなかった）。特に Sathyanarayan+2025 の "emergent behavior" が瞬時最適化由来かどうかは、候補との method レベルの一致度を左右する重要な未確認事項であり、次段階（red-team A1）で PDF 直接取得による再確認が必要。
3. OpenAlex script のフレーズクエリが本セッションで機能不全（AND 条件が効かず無関係ヒットに希釈される）だったため、直接系のカバレッジを主に WebSearch のスニペット合成に依存した。Semantic Scholar MCP が復旧すれば、引用グラフベースでの ARMOUR 系 follow-up の系統的洗い出し（前方引用探索）を追加すべき。
4. 「瞬時実行可能集合の幾何（多面体/楕円体近似の形状そのもの）を励起性指標に直接結びつける」という定式化寄りの検索（例: 到達可能集合の特異値・体積を FIM や条件数に直結させる制御理論側の文献）は未実施。到達可能性解析コミュニティ（reachability + optimal control 理論、CORA ツールボックス系譜等）からの隣接系検索が手薄である。
