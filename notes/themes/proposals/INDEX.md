# Research Theme Proposals — INDEX

生成: 2026-07-12 / research-theme-proposal (survey: `literature/surveys/inertial-parameter-identification-manipulated-objects.md`, 52 papers / 9 hubs / Gap 7 件)

## Accepted (human checkpoint 承認済み)

| ID | Title | Mechanism | Gap | Novelty | 経緯 | Kill criterion |
|---|---|---|---|---|---|---|
| [P4](P4-exact-recursive-safe-excitation.md) | Exact Recursive Information Accumulation as a Planning Cost | assumption-busting | G1, G3 | incremental (2 回) | パイプライン判定 (rejected) を human checkpoint が覆して承認 (2026-07-12)。「実機はおそらくどうにかなる」の裁定により A2 feasibility 懸念は de-risk 第 1 週の計算時間実測に委任。red-team 全 findings + cold-read 5 問への対応を提案書に反映済み | (1) Stage 1 sim で閾値精度到達時間が O2 中央水準比で中央値 20% 以上短縮できない、または (2) NMPC 1 ステップが 100 ms 超で 10 Hz 再計画が不成立なら撤退/縮小 (4 週目) |

## Screened (human checkpoint 待ち)

| ID | Title | Mechanism | Gap | Novelty | Red-team | Rubric | Kill criterion |
|---|---|---|---|---|---|---|---|
| [P1](P1-visual-uncertainty-guided-excitation.md) | Visual-Uncertainty-Guided Excitation | enabler-driven | G4 | distinct | needs-revision → 全 6 件 revised + CR 5 件対応 | 24/30, PASS (it.1/2) | sim de-risk で縮退方向成分の推定標準偏差の相対改善率が物体 5 種の中央値で 30% 未満なら撤退 (4 週目) |
| [P2](P2-split-estimator-discrepancy-test.md) | Split-Estimator Discrepancy Testing | cross-domain-transfer | G3 | distinct | needs-revision → 6 件 revised/conceded + CR 5 件対応 | 23/30, PASS (it.2/2 上限) | 中水準系統誤差 sim でカバレッジ 85% 未満 (目標 95%) or 区間幅が Zhang 2025 系の 3 倍超なら撤退 (4 週目) |
| [P3](P3-manipulated-object-id-benchmark.md) | Open Benchmark for Manipulated-Object Inertial ID | benchmark-definition | G7, G4 | distinct | needs-revision → 5 件 revised/conceded + CR 5 件対応 | 22/30, PASS (it.1/2) | GT の 95% 不確かさが手法間誤差差分の中央値 (45 点) の 50% 超なら 8 物体製作前に撤退 (4 週目) |

## Rejected

| 候補 | Mechanism | Gap | 落選理由 |
|---|---|---|---|
| M1-2r: log-Cholesky 学習推定 (劣決定・単一視点) | M1 | G5 | novelty: 差し戻し 1 回後も incremental (FeLaN/DNEA 系譜との差分が観測構造の限定に留まる) |
| M2-2r: Task-Driven Bayesian Experimental Design | M2 | G6 | novelty: 差し戻し 1 回後も incremental (task-driven BED の既存系譜の自然な次ステップ) |
| M3-2r: 解析的タスク感度写像 | M3 | G6 | novelty: 差し戻し 1 回後も incremental (制御則ヤコビアンの感度解析は既存資産で構成可能) |
| M4-1r: 準最適集合内周回選択 | M4 | G1 | novelty: 差し戻し 1 回後も incremental (argmax 単点性の除去は既存の正則化・多様化手法の変種) |
| M4-2r: 点質量状態表現の再帰推定器 | M4 | G2 | red-team kill: A8 還元攻撃 (sparse recovery / adaptive filtering の確立済み手続きの組合せに還元。IRLS / online reweighted NNLS 系の一般理論が中核更新則を先取り)。distinct 判定は接続様式の薄さに依存し防御不能と判断 |


## 事後検証: V6 (既存検討テーマ)

| 候補 | Novelty | Red-team | 判定 |
|---|---|---|---|
| V6: 蓄積型オンライン励振 (実測 FIM 蓄積を NMPC 計画コストに戻す) | **incremental** ([log](novelty/V6-accumulated-fim-online-excitation.md)) | **KILL** (A4 fatal + A1/A2/A3/A7/A8 major) | 差し戻し改訂を実施 → 下記 V6r |
| V6r: 改訂版 (method 差分への絞り込み: θ非依存厳密回帰の Woodbury 閉形式 + 停止判断 + 安全統合のフル 10 パラメータ実機実証) | **incremental** ([log](novelty/V6r-exact-recursive-excitation.md)) | 実施せず (novelty 上限到達で打ち切り) | パイプライン判定は rejected (iteration 2/2 上限) → **human checkpoint により P4 として accepted に昇格** (下記)。Fabbiani+ 2021 (arXiv 2003.06210, AC 電力網同定) の式(12c)(13) が「線形回帰構造での FIM 逆行列の閉形式逐次更新を D-最適オンライン励起設計コストへ直接組み込む」機構を先取り。中核機構 (a) はバイオプロセス (Kim+ 2021)・ロボット free-flyer (Ekal & Albee 2021)・電力系統 (Fabbiani+ 2021) の 3 分野で独立に確立済みで、残る差分は「把持物体の力覚回帰行列への初適用」の domain 移植と組合せのみ。単調性による停止判断も数学的に自明に近い |

- Novelty を崩した 3 本: Kim+ 2021 (IFAC, arXiv 2112.10548) が蓄積 FIM 漸化式→A-最適性→レシーディングホライズン計画コストの構造をバイオプロセスで確立 / Ekal & Albee IROS 2021 (arXiv 2112.05878) の式(9)(11)が総和 FIM→trace→計画コスト投入を free-flyer 把持ペイロード (4 パラメータ) で先行 / Vantilborgh+ 2025 (arXiv 2510.20483) が同一ドメイン (把持物体 10 次元) の dual control として近接
- 生き残った method 差分: θ非依存の厳密線形回帰 / Woodbury 6×6 閉形式漸化式と単調性 / 適応的停止判断 / 到達可能性ベース安全制約との統合
- 判明した誤り: v6 の否定的引用主張 A「RATTLE は共分散を NMPC に渡していない」は原文 (式5 + CovarWeight) と不一致。主張 B (Provably-Safe は蓄積を計画コストに入れない) は正確
- 主要な red-team findings: kill criterion の完全な不在 (fatal) / NMPC 計算コストのマニピュレータ規模実測なし + 到達可能性解析スキルのラボ内不在 / O2 の保守化設計の恣意性 / B3 の局所励起の弱さと蓄積優位性の交絡 / 柱2 の解析が O2 側データへの適用を明記せず比較の体をなさない懸念

## 経緯メモ

- 8 候補生成 (4 mechanism × 2) → novelty 層で 6 件 incremental (差し戻し 1 回) → 4 件が改訂後も distinct ならず落選、4 件 red-team へ → 1 件 kill、3 件 needs-revision → リーダー裁定で改訂・cold-read レビュー (各 5 問) 対応 → rubric 全軸 3 以上で 3 件 PASS
- 内部 prior art (蓄積型オンライン励振, v6) との直交性は P1 (スコープ限定で解決) / P2 (前提検証 vs 情報蓄積の役割分担) / P3 (G7 直交) の各提案書に明記
- 機械チェック: check_proposal.py PASS (3 screened)
- テーマ確定後は該当提案の status を accepted に変更すること (screened のまま放置すると全セッションで毎ターン検証される)
