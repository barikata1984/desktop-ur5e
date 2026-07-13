# Novelty Log: M3-2 タスク要求精度地図 — 摂動注入によるパラメータ感度の系統的ベンチマーク

## 環境縮退の記録

Semantic Scholar MCP は本セッションで不通。以下のカスケードで代替した:
OpenAlex script (`search_openalex.py`) → arXiv API (WebFetch) → WebSearch。

- OpenAlex script は本クエリ群では実用的なヒットを返さなかった (関連度スコアリングが弱く、生態学・材料科学・経済学等の無関係な結果が上位を占めた。「直接系」「構造系」いずれのクエリでも同様)。結果として **直接系の一次情報源は実質 WebSearch + arXiv API の 2 経路のみで担保**しており、OpenAlex は探索を試みたが空振りに終わった旨を記録する。
- arXiv API (`export.arxiv.org`) は abs フィールド AND 検索で 2 クエリとも 0 件 (`"inertial parameter" AND "task performance"`, `"dynamics parameters" AND "task success" AND manipulation`)。これは母集団が小さいこと自体を示す弱い証拠だが、arXiv の abs フィールド完全一致 AND 検索は再現率が低い既知の制約があるため、0 件を「不在の証明」とは扱わない。
- 直近 6 ヶ月 (2026-01〜2026-07) の arXiv を明示的にカバーする検索は実施した (WebSearch 経由で 2026-06 submitted の "What Are We Actually Benchmarking in Robot Manipulation?" (2606.04233) を検出済み。既知周辺文献サーベイの Catalogue にある Wong+2026, Fujii+2026, Yokomizo+2026, Adami+2026 も直近 6 ヶ月圏内)。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 | `"parameter sensitivity" manipulation task benchmark inertial` | OpenAlex | 20 (無関係、採用 0) |
| 直接系 | `"parameter accuracy" required task success manipulation system identification` | OpenAlex | 20 (無関係、採用 0) |
| 直接系 | `benchmark task performance degradation inertial parameter error manipulation robot sensitivity map` | WebSearch | 9 |
| 直接系 | `how accurate does system identification need to be for manipulation task success benchmark` | WebSearch | 9 |
| 直接系 | `abs:"inertial parameter" AND abs:"task performance"` | arXiv API | 0 |
| 直接系 | `abs:"dynamics parameters" AND abs:"task success" AND abs:manipulation` | arXiv API | 0 |
| 直接系 | `task-conditioned accuracy requirements system identification benchmark MuJoCo perturbation grid manipulator 2025` | WebSearch | 6 |
| 直接系 | `RSS ICRA 2026 benchmark inertial parameter perturbation task accuracy map manipulation swing-up transport contact` | WebSearch | 9 |
| 構造系 | `sim-to-real dynamics parameter sensitivity manipulation policy robustness` | OpenAlex | 20 (SIMPLER 等、部分関連) |
| 構造系 | `tolerance sensitivity control-theoretic accuracy requirement dynamics model parameter error task-specific quantify` | WebSearch | 9 (制御理論一般の tolerance analysis、ロボティクス特化ではない) |
| 構造系 | `"What Are We Actually Benchmarking in Robot Manipulation" arxiv 2606.04233` | WebSearch + WebFetch(abs) | 1 (本文相当を確認) |
| 隣接系 | `systematic perturbation injection mass inertia benchmark reinforcement learning policy sensitivity robot arm` | WebSearch | 10 |
| 隣接系 | `reality gap sensitivity analysis simulation parameters legged locomotion mass inertia perturbation task performance curve` | WebSearch | 10 |
| 隣接系 | `inertial parameter uncertainty task success rate manipulation control degradation curve` | OpenAlex | 20 (無関係、採用 0) |
| 隣接系 | `"Embodiment-conditioned Generalist Control" multirotor sensitivity mass perturbation arxiv 2606.10857` | WebSearch | 1 |
| 検証 | `SwingBot ground truth physics baseline outperformed embedding follow-up citing paper` | WebSearch | 9 (追随研究の特定は不発) |
| 検証 | `CovarWeight RATTLE parameter accuracy threshold task requirement inertial identification follow-up 2026` | WebSearch | 8 |

3 系統 (直接・構造・隣接) すべてで検索を実行した。直接系は arXiv API・OpenAlex では収穫がなく WebSearch のみで支持されている点を割り引いて評価する。

## Nearest prior work (N=7)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | [[papers/Wang-IROS2020-SwingBot]] (Wang+ 2020, IROS) | 触覚探索による物理特徴埋め込みで動的スイングアップを解き、真値パラメータ入力ベースラインに勝った | problem (部分) | 候補が「個別事例のまま埋もれている」と名指す当の逆説の発生源そのもの。候補はこの逆説を単一タスクから汎用プロトコルへ一般化しようとする点で problem レベルの差分を持つが、SwingBot 自体が最近接の出発点であることに変わりはない |
| 2 | [[papers/Albee-RAL2022-RATTLE]] (Albee+ 2022, RA-L) | FIM 重み付き情報指向計画で、推定共分散がノイズフロアに達したら励起を打ち切る CovarWeight を実装し軌道上実証 | method | CovarWeight は「打ち切り基準」であり、候補が言う「タスクごとのパラメータ精度要求ヒートマップ」という体系的測定ではない。ただし候補の why-now が根拠とする「経験則的な精度要求の扱いが既に始まっている」という主張の直接証拠であり、候補が埋めるべき手動指定の閾値そのものを提供する先行研究 |
| 3 | [[papers/Nadeau-ICRA2022-FastObjectInertial]] (Nadeau+ 2022, ICRA) | 低 SNR・短時間動作下での慣性パラメータ同定手法別の適用条件マップ (OLS は高速動作向き、RTLS は高 SNR、GEO は高ノイズ、PMD は低SNR+形状既知) を整理 | evaluation (部分 method) | 「手法ごとにどの条件が適するか」の地図であり、候補の「タスクごとにどのパラメータをどの精度で要求するか」の地図とは軸が直交する (手法選択 vs タスク要求)。ただし推定精度の実測値 (PMD-25K 29% 等) を候補の設計に転用可能であり、意義の一部を先取りする |
| 4 | Zhang+ 2025, "Provably-Safe, Online System Identification" (RSS 2025, [arXiv:2504.21486](https://arxiv.org/abs/2504.21486)) | 到達可能性解析ベースの安全計画と保証付き区間推定を統合、区間推定幅とタスク成否を評価指標に採用 | evaluation | 「区間推定幅とタスク成否」を紐づける評価は候補の目的関数に近いが、単一システム・単一タスクでの実証に留まり、複数タスク×複数パラメータ軸の系統的グリッド探索ではない |
| 5 | Jiang, Tan, Wheeler, Sun, Ayalew, Walter, "What Are We Actually Benchmarking in Robot Manipulation?" (arXiv:2606.04233, 2026-06) | LIBERO/CALVIN/SimplerEnv/RoboCasa/RoboTwin 2.0 を対象に、ショートカット解法性・統計的有意性・過学習・データ依存性の 4 診断でベンチマークの妥当性を監査 | problem | 主題が異なる。ベンチマークスコアが「タスク遂行能力の代理指標として妥当か」を問う研究であり、候補が問う「タスクがどのパラメータをどの精度で要求するか」という物理パラメータ次元の感度地図ではない。ただし「ベンチマーク設計の恣意性が結果の解釈を歪める」という方法論的懸念は候補の自己申告の弱点 (代表タスク・代表物体群選定の恣意性) と同型であり、red-team A1 で参照すべき先行批判 |
| 6 | "Embodiment-conditioned Generalist Control for Multirotor Aerial Robots" (arXiv:2606.10857, 2026-06) | 質量・慣性で正規化した embodiment descriptor に条件づけたポリシーで任意のマルチローター構成を制御し、mass/inertia 摂動へのロバスト性を評価 | method | ロボット本体 (機体) の質量・慣性摂動に対するポリシーのロバスト性評価であり、操作物体の慣性パラメータでもタスク横断のヒートマップでもない。ただし「パラメータクラスごとに摂動を注入し評価時にポリシーへ知らせず感度を測る」という評価プロトコルの構造自体は候補の摂動注入設計と同型であり、隣接分野 (脚・飛行ロボットの sim-to-real) で既に確立した方法論であることを示す。候補の novelty は「この確立済み評価プロトコルを操作物体の慣性パラメータ×複数マニピュレーションタスクという未踏の組み合わせに適用する」点にある |
| 7 | "Sim-to-Real of Humanoid Locomotion Policies via Joint Torque Space Perturbation Injection" (arXiv:2504.06585 / 2603.21853) | ヒューマノイド歩行ポリシーに対し関節トルク空間で系統的摂動を注入し sim-to-real ギャップを測定 | domain (method 構造は近いが対象領域が別) | 「摂動注入によるギャップ測定」という手法構造は候補と同型だが、対象が歩行制御・トルク空内 (アクチュエータ特性) であり、把持物体の慣性パラメータ×操作タスクという候補のドメインとは非交差 |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| SwingBot (Wang+ 2020, IROS) | 確認済み (既存 survey で reference-verify 通過済み) | [project page](http://gelsight.csail.mit.edu/swingbot) | 候補の中核主張の直接引用元。実在・書誌情報は既存サーベイの Verify 工程 (52/52 通過) で担保済み |
| RATTLE / CovarWeight (Albee+ 2022, RA-L) | 確認済み (既存 survey で reference-verify 通過済み) | — (Astrobee 軌道上実証、公開実装は未確認) | 候補が「経験則的閾値指定の既存例」として引用する対象。実在確認済み |
| MuJoCo (物理エンジン) | 確認済み (広く知られたツール、DeepMind 提供) | [mujoco.org](https://mujoco.org/) | ツールであり論文ではないため hallucination check の対象外だが、動作確認目的で言及 |
| UR5e | 確認済み (Universal Robots 製品) | — | ハードウェア製品、hallucination check 対象外 |
| GELLO テレオペ | 確認済み (Wu+ 2023, "GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators") | [arXiv:2309.13037](https://arxiv.org/abs/2309.13037) | WebSearch で実在確認。候補の「ラボ適合」節で言及される既存ツールとして妥当 |

候補本文には baseline として named method の直接比較対象 (例:「〇〇 vs 提案手法」の対抗馬)は明示されておらず、上記は候補が依拠する先行研究・使用予定ツールの実在確認である。6 本未満のため reference-verify skill は起動せず、inline で実施した。

## Verdict: incremental

**根拠**:
候補の中核主張である「タスク×パラメータ軸の系統的摂動注入による精度要求ヒートマップ」という**評価プロトコルの構造そのもの**は、脚・飛行ロボットの sim-to-real 分野 (embodiment/mass/inertia 摂動によるポリシー感度評価、joint torque space perturbation injection) で既に確立した方法論であり (Nearest prior #6, #7)、方法レベルでの新規性は「確立済み手法の未踏ドメインへの適用」に限定される。
一方、**対象ドメイン (操作物体の慣性パラメータ × 複数マニピュレーションタスクカテゴリ) とその出力形式 (タスク×パラメータ軸のヒートマップとして精度要求を体系化すること)** は、既知周辺文献サーベイの Gap 6 が明示する通り確認された先行研究が存在せず、この点は problem レベルで実質的な差分を持つ。
しかし方法の核 (摂動注入 → 性能劣化曲線測定) が隣接分野で確立済みであること、および Nadeau+2022 の手法別適用条件マップと RATTLE の CovarWeight が精度要求の体系化に部分的に踏み込んでいることを踏まえ、「evaluation レベルのみ、または method の表現替え」に該当するリスクが残る。判定に迷う場合は incremental に倒す規約 (SKILL.md Step 5) に従い、**incremental** と判定する。
再提出時は、(a) Nearest prior #6/#7 との method レベルの差分 (摂動注入プロトコルの何が「新しい設計」なのか: 単一パラメータではなく質量・慣性主軸角度・重心オフセットを独立軸として扱う点、タスク成功率だけでなく力制御下の接触力誤差まで含む複数指標を横断する点、など) を明示的に論じること、(b) 「タスク要求精度地図」という出力物が Nadeau+2022 の適用条件マップや RATTLE の CovarWeight と何が非累積的に異なるかを一段具体化することを推奨する。

**カバーできていない検索角度** (red-team A1 への引き継ぎ):
1. **査読前カンファレンス投稿・ワークショップ論文**: RSS/ICRA/CoRL 2026 の accepted papers list や workshop proceedings を個別に巡回しておらず、直近数ヶ月の未インデックス論文 (arXiv 未投稿のワークショップ発表等) を見落としている可能性がある。
2. **制御工学・ロボティクス以外の「感度分析ベンチマーク」文献**: 化学プロセス工学・構造工学分野の "tolerance design" 文献 (WebSearch で部分的にヒットしたが深掘りしていない) に、タスク要求精度を体系化する数理的枠組みが既に存在し、ロボティクス分野が輸入すべき既存理論がある可能性を排除できていない。
3. **中国語・日本語圏の学会発表**: CNKI や国内ロボティクス学会 (日本機械学会ロボティクス・メカトロニクス講演会等) の発表は検索対象に含めておらず、同種のベンチマーク提案が非英語圏で先行している可能性を検証できていない。
4. **Semantic Scholar MCP 不通による定量的な引用ネットワーク探索の欠如**: 通常なら SwingBot・RATTLE・Nadeau+2022 の "cited by" を辿って追随研究を特定するが、本セッションでは実施できず、WebSearch のキーワード一致に依存した。追随研究の取りこぼしリスクは通常より高い。
5. **OpenAlex のクエリ設計自体の弱さ**: 本セッションで試した OpenAlex クエリは軒並み無関係な結果を返しており (生態学・材料科学等)、より良いクエリ構文 (filter句、concept ID 指定等) を用いれば追加のヒットが得られた可能性がある。この失敗は検索者側のクエリ設計の問題である可能性があり、「OpenAlex 上に存在しない」ことの証拠にはならない。
