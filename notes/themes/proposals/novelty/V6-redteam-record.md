# V6 Red-team Record (iteration 1, 2026-07-12)

overall: KILL

## Findings

| Axis | Severity | Finding (要約) | Evidence |
|---|---|---|---|
| A1 | major | RATTLE 原点論文 (Ekal & Albee, IROS 2021, arXiv:2112.05878) の式(9) `F = Σ H^T Σ^-1 H` と式(11) `J = Σ x^TQx + u^TRu + γ tr(F^-1)` が「総和 FIM → A-最適性 trace → レシーディングホライズン計画コスト」をロボット分野 (free-flyer 把持ペイロード, 4 パラメータ) で先行。method 差分 (θ非依存厳密回帰・Woodbury 6×6 逐次畳み込み・単調性・状態共有) は残るが「両立されてこなかった」の主張は死亡 | arXiv:2112.05878 Section III-C, 式(9)(11) 原文確認済み |
| A1 | major | 文脈限定「把持物体では初」も Vantilborgh+ 2025 (同一ドメイン dual control) と IROS 2021 版 RATTLE で浅くなる。CoRL/RA-L/ICRA 査読者はこれらを要求してくる | novelty ログ + 上記 |
| A2 | major | NMPC 1 ステップ計算時間のマニピュレータ規模での実測が皆無 (v6 自認)。Provably-Safe ですら Ipopt で t_p=1.5s。Woodbury + 到達可能性解析 + NMPC の統合は負荷増方向。GPU は NMPC 実時間性に直接効かない | v6 §5 / Zhang ノート |
| A2 | major (fatal-to-design 寄り) | 到達可能性解析 (ARMOUR 系) の実装スキル・実績がラボに無い。B3 (Provably-Safe 再現) は roahmlab 実装の移植を暗黙に要求するが v6 は依存を明記せず | research-context.md / v6 §6 |
| A3 | major | O2 (Swevers 流オフライン) の保守化戦略 (θ 想定分布・マージン) が未確定で、保守レベルの選び方次第で柱1 の結果が恣意的に操作可能 | v6 §5 (自己申告) |
| A3 | major | B3 の弱さ (Bezier 局所励起の条件数悪化、著者自認) と提案の蓄積優位性が交絡。分離設計が無い | Zhang ノート §VII Limitations |
| A4 | **fatal** | kill criterion (撤退基準) が v6 文書に一切存在しない。加えて柱3 (停止判断=単調性) は数式で証明済みの性質で実験による反証可能性が低い | v6 全文 |
| A5 | major | ラボ固有の先行優位が弱い (励起最適化+RTLS は分野で広く保有)。Vantilborgh+ 2025 の存在は競合の直接証拠。v6 の原典リストは同論文を把握していない | v6 §11 / research-context.md |
| A6 | major | 実機試行数・シード数の見積もりが無い (「物体2-3種×3条件」のみ)。Provably-Safe は 5 ペイロード × 5 試行 | v6 §6 |
| A6 | minor | 柱4 (タスク並行) が定性デモ 1 本のみで定量指標と未接続 | v6 §6 |
| A7 | major | 柱2 の解析 (計画 FIM vs 実現 FIM) を O2 側データにも適用するか未記載。P1 のみなら比較でなく自己整合確認に留まる | v6 §6 |
| A8 | major | 意地悪要約「RLS の一種を既知の NMPC コスト項に代入しただけ」が Kim+2021・RATTLE IROS2021 の存在下で的を外していない。貢献残存は (a) θ非依存構造の活用 (b) Woodbury 6×6 の計算複雑性 (c) 安全制約統合、の 3 点で、いずれも既存定理の適用・組合せ | v6 §7 |

## Defended (攻撃失敗)

- A3: B3 の再現可能性自体 (roahmlab 公開実装が実在、同一タスク・実機適用実績あり)
- A5: enabler (ARMOUR 系実時間到達可能性解析の成熟) の主張自体は survey G1 と整合
- A6: 物理制約 awareness (柱4 の障害物デモ、トルク飽和・制約違反率の指標化)
- A7: A/D 選択の内部整合性 (「数学的必然」から「構造との噛み合い」への修正済み)、B2 不在の式による防御、D への予備線

## Novelty 検証で判明した事実 (改訂時に必須反映)

- 否定的引用主張 A「RATTLE は共分散を NMPC に渡していない」は**誤り** (RA-L 2022 版 式5 Γ^T diag(F^-1) + CovarWeight)。撤回すること
- 主張 B「Provably-Safe は蓄積を計画コストに入れていない」は正確 (式30 は条件数のみ)
- Kim+ 2021 (arXiv 2112.10548) 式(17)(18a)(21a) が蓄積 FIM → A-最適性 → レシーディングホライズン投入をバイオプロセスで確立
- Vantilborgh+ 2025 (arXiv 2510.20483): 同一ドメイン、オフライン B-spline 一括最適化の dual control、Provably-Safe を引用
