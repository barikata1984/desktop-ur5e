---
proposal_id: P4
title: "Exact Recursive Information Accumulation as a Planning Cost: Safe Online Excitation for Full 10-Parameter Grasped-Object Identification"
mechanism: assumption-busting
survey_slug: inertial-parameter-identification-manipulated-objects
gap_refs: ["G1"]
status: accepted
iteration: 2
novelty_log: output/proposals/novelty/P4-exact-recursive-safe-excitation.md
novelty_verdict: incremental
baselines_verified: true
citations_total: 12
citations_recent_18mo: 3
kill_criterion_quantified: true
human_approved: true
---

# P4: Exact Recursive Information Accumulation as a Planning Cost: Safe Online Excitation for Full 10-Parameter Grasped-Object Identification

## Heilmeier Answers

### H1. What are you trying to do? (no jargon)
ロボットアームが未知の物体を把持したまま、その物体の重さ・重心・慣性テンソル (計10個の物理量) を、動かしながらその場で推定する。
従来は「同定用の専用動作」を安全性を無視して事前に設計するか、安全性を優先して動きを控えめにし推定精度を犠牲にするかの二択だった。
本提案は、動かしながら得られる情報の蓄積量を毎ステップの動作計画のコストそのものに組み込み、安全制約を満たしたまま同定精度を最大化する動作を実機でオンライン生成する。

### H2. How is it done today, and what are the limits?
現状は大きく二系統に分かれる。
一つは Swevers+ 1997 に始まるオフライン励起軌道設計で、フーリエ級数軌道を事前に最適化してから実行するため統計的に効率が良いが、把持物体の未知の慣性パラメータそのものを反映した安全制約 (トルク限界・衝突回避) を事前設計に組み込めない。
もう一つは Zhang+ 2025 (Provably-Safe, RSS) の到達可能性解析ベースのオンライン励起で、安全性を厳密に保証するが、計画コストは条件数最小化のみであり、局所的な励起 (Bezier 曲線) しか使えないためフーリエ級数ベースより条件数が悪化することを著者自身が認めている。
RATTLE 系譜 (Ekal & Albee, IROS 2021 / Albee+ 2022, RA-L) は情報指向の計画コストを持つが free-flyer の 4 パラメータに限定され、10 パラメータのマニピュレータ把持物体には未適用である。

### H3. What is new, and why now (not last year)?
「実測から蓄積した不確かさを計画コストに戻す」という設計思想自体は新しくない。
Kim+ 2021 (バイオプロセス OED+MPC, arXiv 2112.10548)、Ekal & Albee 2021 (free-flyer 4 パラメータ, arXiv 2112.05878)、Fabbiani+ 2021 (AC 電力網識別, arXiv 2003.06210) が、蓄積 Fisher 情報行列 (FIM) を A/D 最適性基準としてレシーディングホライズン計画コストに直接投入する構造を、それぞれ異なる分野で独立に確立している。
本提案の貢献はこの確立済み設計思想の新規適用ではなく、次の 3 点の組み合わせに限定される。
第一に、手首力覚センサ×把持物体の回帰行列 $W$ が θ 非依存の厳密線形であるという特殊構造を使うと、FIM 蓄積 $F_k = F_{k-1} + W_k^T\Sigma^{-1}W_k$ が線形化誤差を含まずに厳密に成立し、Woodbury 恒等式により毎ステップ 6×6 の閉形式・単調性保証付き計算に畳み込める。
Kim+ 2021 は非線形系のヤコビアン近似 (再線形化が必要) であり、Fabbiani+ 2021 は代数的に同一の閉形式更新 (RLS 行列反転補題) を電力網の複素 admittance モデルに適用しているが、ロボット動力学ではなく安全制約・単調性に基づく停止判断の議論も持たない。
Ekal & Albee 2021 はバッチ総和による FIM でパラメータ 4 個限定、閉形式性・単調性の議論はない。
第二に、この単調性を「実験で示す仮説」ではなく「実装で活用する既知性質」として適応的停止判断に用いる。
第三に、到達可能性ベース安全制約 (ARMOUR 系) との統合をフル 10 パラメータ・マニピュレータ規模の実機で実証した例が現時点で存在しない。
同一ドメインで最も近い Vantilborgh+ 2025 (arXiv 2510.20483) はオフライン B-spline 一括最適化の dual control であり、レシーディングホライズン再計画も逐次閉形式更新も持たない。
「今なぜか」は、ARMOUR 系の実時間到達可能性解析 (2023–2025) が短ホライズンの安全計画を実時間で回せるようになったことと、roahmlab の Provably-Safe 公開実装がコスト関数と安全制約層を分離した構成で存在すること (コスト関数のみの置換というスコープが技術的に現実的になったこと) の 2 点に基づく。

### H4. Who cares? What difference does it make?
学術的には CoRL/RA-L/ICRA の安全なオンラインシステム同定・励起計画コミュニティ (Zhang+ 2025, Albee+ 2022, Vantilborgh+ 2025 の著者群を含む) が直接の読者になる。
応用面では、協働ロボットが未知物体を把持搬送する際、動作しながら安全に慣性パラメータを同定できれば、事前の専用同定セッションを省略でき、タスク遂行と同定を同時に進められる運用が可能になる。

### H5. What are the risks?
最大のリスクは、NMPC 1 ステップ (Woodbury 更新 + A-最適性コスト評価 + 到達可能性制約下の求解) の計算時間がマニピュレータ規模で実時間性を満たさないことである。
Provably-Safe ですら Ipopt で 1.5 秒/ステップという報告があり、Woodbury 更新と到達可能性解析の統合は計算負荷を増やす方向に働く。
次に、蓄積型の優位性が O2 (Swevers 流オフライン) の保守化の選び方次第で消える可能性があり、また roahmlab 実装のコスト関数と安全制約層が実装上どこまで疎に分離されているかが未検証である。
これらは Mini Experiment Plan の kill criterion と de-risking 実験で早期に検知する設計にした。
また、実機系の慣性パラメータ推定には未解決の重心ズレ問題があり、系統誤差由来のまま Stage 3 まで残存すると final exam の精度評価を汚染するリスクがある (詳細は Mini Experiment Plan の Expected failure modes (5) を参照)。

### H6. Resource estimate
UR5e + FT300-S + Robotiq 2F-85 (ラボ既存機材)、MuJoCo (ラボ既存 sim 環境)、roahmlab 公開実装 (ARMOUR 制約層の流用)。
新規開発が必要なのは蓄積 FIM コスト関数の実装と NMPC への統合のみであり、到達可能性解析自体は自前実装しない。
GPU は RTX 3090 常用で十分 (NMPC の実時間性は CPU 側の求解速度に依存し GPU に律速されない)。

### H7. How long will the first de-risking take?
de-risking は 4 週間で完了する設計にした (詳細は Mini Experiment Plan 参照)。
第 1 週で計算時間の実測、第 2–4 週で Stage 1 シミュレーションでの精度比較を行い、4 週目に kill criterion を判定する。

### H8. What are the mid-term and final exams?
mid-term は de-risking 実験そのもの (Stage 1 sim での P4 vs O2 中央水準の閾値精度到達時間比較、および NMPC 1 ステップ計算時間の実測) であり、kill criterion がそのまま合否判定になる。
final exam は、物体 3 種 × 条件 3 (O2 中央水準 / P4 / B3) × 実機 5 試行の paired comparison で、P4 が O2・B3 の双方に対し閾値精度到達時間で優位を示し、かつ柱2 (計画 FIM vs 実現 FIM の方向別スペクトル解析) で O2・B3 にはない「次ウィンドウでの痩せた方向の補填」を実証することである。

## Gap Grounding

本提案は [[literature/surveys/inertial-parameter-identification-manipulated-objects|survey]] の Gap 1 (大域的な励起性と実時間安全計画の両立) に根差す。

Gap 1 は survey の記述通り、Zhang+ 2025 (Provably-Safe) が Bezier 曲線によるレシーディングホライズン計画は局所的な励起特徴しか捉えられずフーリエ級数ベースより条件数が悪化することを Limitations で自認しており、RATTLE も実時間性確保のためパラメータ 4 個への限定を明記している構造的空白である。
本提案は、条件数最小化ではなく蓄積型 A-最適性コストを到達可能性ベース安全制約に組み込むことで、この gap の一部 (大域的励起性の指標を蓄積 FIM に置き換えることによる部分解) に取り組む。
gap inventory の internal prior art (蓄積型オンライン励振の検討) はこの gap 自体を既にカバーしており、本提案はその検討テーマの精緻化 (V6 系譜) にあたる。

柱2 (追従誤差の系統的欠損) もこの Gap 1 の一断面として位置づけ直す。
トルク飽和・リミット減速・摩擦は計画された励起軌道のうち高加速度・高角速度の区間を選択的に削り、実現 FIM を計画 FIM に対し特定方向で系統的に痩せさせる。
これは信号に混入する誤差の問題ではなく、大域的励起性が実行時に目減りするという励起実現性の問題であり、Gap 1 が指す「両立」の実現側の断面にあたる。
オフライン事前計画ではこの欠損に事後的にしか気づけないのに対し、蓄積型オンライン計画は実現 FIM を毎ウィンドウ監視し次ウィンドウで補填する閉ループを持つ。
当初は柱2 を survey Foundation 7 (回帰行列側の信号がノイズ源として支配的とする議論) 経由で Gap 3 (系統誤差下での不確かさ定量化) にも接地していたが、UR5e + FT300-S の動作検証データに対する実測 SNR 解析 (errors-in-variables 枠組み、Fuller 1987) で W 側 (エンコーダ由来の角速度・角加速度) の観測ノイズ寄与が無視できる水準 (バイアス寄与 0.4%) と確認されたため、Foundation 7 経由の Gap 3 接地は本プラットフォームでは成立しないと判断し取り下げた。

## Approach Sketch

- **構成要素と動作原理**:
  1. **FIM 蓄積の厳密閉形式漸化式**: 各制御周期で直近ウィンドウの FT・エンコーダ計測から回帰行列 $W_k$ (6×10, θ非依存) を構成する。$W_k$ に必要な角速度・角加速度は関節エンコーダから平滑化微分 (Savitzky-Golay 型、窓幅は de-risk で確定) で導出する。$\Sigma$ はレンチ観測 (FT300-S) のノイズ共分散で、静止把持状態の実測標本共分散で事前較正し時間不変とする (窓ごとの再推定は未確定事項)。なお「厳密に閉形式」の主張はこのレンチ観測ノイズに関する厳密性に限定される: 平滑化微分に由来するノイズは $W$ 側に入る errors-in-variables であり、原理的には FIM を楽観方向に偏らせうる。UR5e + FT300-S の動作検証データに対する実測 SNR 解析では、加速度 (中央差分) のバイアス寄与は 0.4% に留まる一方、FT センサのレンチ (力 3.2%・トルク 3.4%) が支配的なノイズ源であることが確認されており、「レンチ観測ノイズのみ」という本項の想定は本プラットフォームで実測に裏づけられている。このため EIV による FIM 楽観バイアスは主要リスクからは外し、sim での安価な感度確認項目として扱う (Expected failure modes (4) 参照)。その上で $F_k = F_{k-1} + W_k^T\Sigma^{-1}W_k$ で FIM を加算する。A-最適性 $\mathrm{Tr}(F_k^{-1})$ は Woodbury 恒等式により $\mathrm{Tr}(P_{k-1}) - \mathrm{Tr}(S_k^{-1}W_kP_{k-1}^2W_k^T)$ ($S_k = \Sigma + W_kP_{k-1}W_k^T$、6×6) に閉形式で還元され、このスカラー値をレシーディングホライズン NMPC のコスト関数に直接投入する。
  1b. **NMPC 定式化の概観**: 状態は UR5e の関節位置・速度 (12 次元) + 推定器状態 (実装上は $P_k$ を保持し、コスト評価は 6×6 の $S_k$ 経由)。操作変数は関節加速度指令。ホライズンは 1–2 秒 (10–20 ステップ) を初期値とする。コストは $\Delta\mathrm{Tr}(P)$ (情報獲得項) + 制御入力の正則化で、Stage 2 以降は ARMOUR 到達可能性制約を制約条件として付加する。タスク遂行コストとの重み付けは未確定事項。kill criterion の計算時間実測 (100 ms / 10 Hz) はこの問題サイズに対して定義する。
  2. **単調性に基づく適応的停止判断**: $\mathrm{Tr}(P_{k-1})$ の単調減少性は上記の式から直接読める既知の性質であり、これを「証明すべき仮説」ではなく「実装に使う既知の道具」として、$\Sigma_k$ の監視による停止判断 (推定標準偏差が閾値に達したら励起を打ち切る) に用いる。実験で検証するのはこの停止判断の実用上の効果 (固定長励起に対して総励起時間を短縮するか) であり、単調性そのものではない。
  3. **到達可能性ベース安全制約との統合**: roahmlab (Zhang+ 2025) の公開実装 (github.com/roahmlab/OnlineSafeSysID) が持つ ARMOUR 到達可能性制約層をそのまま流用し、同実装のコスト関数 (条件数最小化) のみを上記の蓄積 FIM A-最適性コストに置換する。安全制約層自体は自前実装しない。
- **要素間の依存関係**: 要素 1 (閉形式漸化式) は独立に検証可能で、他要素なしにシミュレーションでコスト比較できる (de-risking 第 1 週・第 2–4 週で先行検証)。要素 2 (停止判断) は要素 1 の出力 ($\mathrm{Tr}(P_k)$ の時系列) に依存するが、要素 3 (安全制約統合) の成立とは独立。要素 3 は要素 1 が計算コスト予算内 (kill criterion 参照) に収まることを前提とする。循環依存はない。要素 3 が崩れた場合 (roahmlab 実装の疎結合性が実装段階で崩れる) でも、要素 1・2 は安全制約なしの sim 実験として単独で成立する。
- **統合方針**: Stage 1 (安全層なし sim) で要素 1 の効果を単独検証し、Stage 2 (ARMOUR 制約込み sim) で要素 3 を統合し、Stage 3 (実機) でフル統合する online / adaptive 則である。offline 設計 (O2) とは比較対象として扱うが、統合対象ではない。
- **対抗系統と比較方針**: survey の concept matrix でいう excitation-design × online-estimation クラスタに属する 3 系統を比較対象に含める。(i) オフライン統計的励起設計系統 (Swevers 1997 系譜) → O2 として含める、主敵。(ii) 到達可能性ベース安全オンライン励起系統 (Zhang+ 2025) → B3 として含める、現 SOTA。(iii) 情報指向オンライン計画系統 (RATTLE/Ekal & Albee) → 直接の baseline としては含めない (free-flyer 4 パラメータ限定で 10 パラメータ・マニピュレータへの移植は非自明な追加実装を要し、de-risking のスコープを超えるため)。ただし Related Work では正確に位置づける。(iv) 学習ベース物性推定系統 (SwingBot 等) → 比較対象に含めない (明示的パラメータ推定を放棄する別の問題設定であり、本提案の同定精度指標と直接比較不能なため)。
- **未確定事項**: roahmlab 実装のコスト関数と安全制約層が実装上どこまで疎に分離されているか (「コスト関数のみ置換」というスコープが実装段階で崩れないか) は de-risking 第 1 週で確認する。O2 の保守化水準 3 段階のうちどれを主比較に採用するかは中央水準で確定済みだが、感度分析の結果次第で追加検討が必要になりうる。柱4 (タスク並行・障害物環境でのデモ) を Mini Experiment Plan の主実験に含めるかは人間と議論したい (現時点では定性デモとして本提案のスコープ外に据え置いている)。

## Required Components & Readiness

| Component | Status | Detail (paper / lab capability mapping) |
|-----------|--------|------------------------------------------|
| 手首力覚センサ×把持物体の回帰行列構成・線形回帰同定 | Available | 研究者本人が励起軌道最適化・RTLS の実装経験を保有 (research-context.md)。UR5e + FT300-S で直接実行可能 |
| Woodbury 恒等式による FIM 蓄積漸化式の実装 | Available | 数学的導出は本検討 (v1–v6) で完了済み (inertial_parameter_excitation_session_summary_v6.md §4)。実装は線形代数ライブラリで完結し新規スキル不要 |
| レシーディングホライズン NMPC | Adaptable | ラボに NMPC 専用実装経験の明記はないが、励起軌道最適化スキルからの延長として扱う。CasADi 等の既存ツールチェーンを流用する想定 |
| ARMOUR 到達可能性制約層 | Adaptable | ラボに到達可能性解析の実装スキル・実績は無い (research-context.md に記載なし)。roahmlab 公開実装 (github.com/roahmlab/OnlineSafeSysID) の制約層を流用し、自前実装はしない前提でリスクを限定。ただし移植自体の工数は未見積もり |
| Swevers 流オフライン励起設計 (O2 baseline) | Available | フーリエ級数励起軌道設計はラボ既存スキル (励起軌道最適化) に含まれる |
| Provably-Safe 条件数最小化 (B3 baseline) | Adaptable | roahmlab 実装を同一制約層上でコストのみ元の条件数最小化に戻せば再現可能。実装自体は移植の一部 |
| 把持物体セット (軽・中・重、正解値較正) | New development required | 精密秤 + 吊り下げ法による正解慣性テンソル較正は未実施。物体の調達・3D プリント治具製作が必要 |
| MuJoCo シミュレーション環境 (Stage 1/2) | Available | ラボが好んで使う sim 環境。研究者本人が使用経験を保有 |

## Mini Experiment Plan

- **Task & embodiment**: UR5e + FT300-S + Robotiq 2F-85。把持物体 3 種 (軽 ~0.5kg / 中 ~1.5kg / 重 ~3kg)、正解値は精密秤 + 吊り下げ法で較正する。
- **Sim / Real**: Stage 1 = MuJoCo 簡易シミュレーション (安全層なし、コスト比較のみ)。Stage 2 = ARMOUR 制約層込みシミュレーション。Stage 3 = 実機 (human checkpoint 承認済み)。実機は励起 10–30 秒/試行 × 45 実行 (物体3×条件3×5試行) + セットアップで数日規模の評価コストを見込む。
- **Baselines**:

| Baseline | Public impl. | Verified | Why this baseline |
|----------|--------------|----------|-------------------|
| O2 (Swevers 流オフライン励起 + 3 水準保守化) | なし (自前実装、ラボ既存スキル) | yes (手法自体は Swevers+ 1997, IEEE TRA で実在確認済み) | 「オフラインで十分では」という批判の体現、主敵 |
| B3 (Provably-Safe 再現: 同一 ARMOUR 制約層 + 条件数コスト) | https://github.com/roahmlab/OnlineSafeSysID | yes | 現 SOTA。安全制約層を P4 と共有することで交絡を除去した比較 |
| B1 (蓄積なし・瞬時 A-最適性、アブレーション、sim のみ) | なし (自前実装) | yes (手法構成要素はいずれも実在確認済み概念の組み合わせ) | 蓄積の寄与そのものを切り分けるアブレーション |
| O1 (真値既知オラクル、sim 参照線) | なし (自前実装) | yes | シミュレーション限定のコスト上限参照線。実験条件としては数えない |

- **Metrics & trials**: 主指標は全 10 パラメータの推定標準偏差が閾値到達までの時間。閾値の初期値は真値比の推定標準偏差で質量 1% / 重心 5% / 慣性テンソル成分 15% とし、de-risk 第 2 週に O2 の到達水準を見て確定する (kill criterion は相対比較のため絶対閾値の選択に頑健だが、閾値を ±50% 振った感度も併せて報告する)。副指標は実現 FIM の方向別スペクトル (最悪方向併記)・固定時間打ち切り誤差・NMPC 1 ステップ計算時間・トルク飽和/制約違反率。実現 FIM は実行後に実測関節軌道とレンチから $W_k^{\mathrm{real}}$ を事後再構成して $F^{\mathrm{real}} = \sum_k (W_k^{\mathrm{real}})^T \Sigma^{-1} W_k^{\mathrm{real}}$ で計算し、計画 FIM (NMPC の計画軌道の $W_k$ から同式) と 10 次元固有値スペクトルを方向別に比較する。この解析は O2・B3 の走行データにも同一に適用する。物体 3 種 × 条件 3 × 5 試行 (実機) + シード 10 (sim) の paired comparison。主要対比較は P4 vs O2 / P4 vs B3 / P4 vs B1 の 3 つに事前限定する。
- **Data / compute budget**: シミュレーションは CPU 主体で GPU 不要。実機データ収集は励起 10–30 秒/試行 × 45 実行 + セットアップで数日規模。
- **De-risking experiment (first 2–4 weeks)**: 第 1 週 = Woodbury 更新 + A-最適性コスト評価 + NMPC 1 ステップの計算時間を、10 パラメータ・マニピュレータ規模で実測する。第 2–4 週 = Stage 1 シミュレーションで P4 vs O2 (中央水準) vs B3 のコストによる閾値精度到達時間を比較する (物体 3 種 × シード 10)。
- **Kill criterion**: (1) Stage 1 シミュレーションで P4 の閾値精度到達時間が O2 中央水準に対し中央値 20% 以上短縮できない、または (2) NMPC 1 ステップ (Woodbury 更新 + コスト評価 + 求解) が 100 ms を超え 10 Hz 再計画が成立しない、のいずれかが 4 週目の判定時点で該当した場合、撤退または実機スコープ縮小を判断する。
- **Expected failure modes**: (1) 蓄積の効果が O2 の適切な保守化で消える (柱1 が実験的に立たない) → 検知: Stage 1 の保守化水準感度分析。(2) NMPC の実時間性が不足する → 検知: 第 1 週の計算時間実測。(3) B3 との差が安全層の実装細部に埋もれる → 検知: 同一制約層設計 (交絡除去) + アブレーション B1。(4) 平滑化微分由来の $W$ 側ノイズ (errors-in-variables) により蓄積 FIM が楽観的になり、停止判断が早すぎる打ち切りを起こす可能性 → 実測 SNR 解析 (UR5e + FT300-S の動作検証データ、Fuller 1987 の EIV 枠組み) でバイアス寄与 0.4% と確認済みのため主要リスクとは見なさない。ただし励起軌道は検証データより高加速度・高ジャーク域を使うため、Stage 1 sim で微分ノイズ水準を振り、公称の推定標準偏差と実誤差のカバレッジ乖離を確認する (確認コストは低い)。TLS 系の対処が必要になる可能性は低いが、その場合はスコープ拡張として人間と協議する。 (5) 実機系の慣性パラメータ推定に残る未解決の重心ズレ問題が系統誤差由来のまま Stage 3 まで残存し、final exam の精度評価 (較正正解値との比較、重心閾値 5%) を汚染する → 検知: 既存の動作検証データに対しレンチ残差の負荷比例性検査と白色性検査を追加実験なしに実施する。対処: 重心ズレのデバッグを P4 の de-risking と並行して進め、Stage 3 開始前を解決デッドラインとする。

## Red-team Record

V6-redteam-record.md の全 findings と、その後のリーダー裁定・human checkpoint 裁定を反映した結果を以下に示す。

| Attack | Verdict | Resolution |
|--------|---------|------------|
| A1 (RATTLE 原点論文 (Ekal & Albee, IROS 2021) 先行、「両立されてこなかった」主張の死亡) | revised | 「新パラダイム」の主張を撤回し、Kim+2021・Ekal & Albee 2021・Fabbiani+2021 との共存を前提に新規性を method レベルの組み合わせ (θ非依存厳密性・単調性の停止判断への活用・安全制約統合・フル規模実機実証) に限定した |
| A1 (文脈限定「把持物体では初」も Vantilborgh+2025 で浅くなる) | revised | 「初」の主張範囲を (i)(ii)(iii) の組合せのフル規模実機実証のみに限定し、Vantilborgh+2025 は同一ドメイン最近接として Related Work で明示的に位置づけた (method 差分: レシーディングホライズン再計画 + 逐次閉形式更新 vs オフライン B-spline 一括最適化) |
| A2 (NMPC 1 ステップ計算時間のマニピュレータ規模実測が皆無) | revised | de-risking 第 1 週に Woodbury 更新 + NMPC 1 ステップの計算時間実測をスコープに追加し、kill criterion に数値 (100ms/10Hz) として組み込んだ |
| A2 (到達可能性解析スキル不在、B3 が roahmlab 実装移植を暗黙に要求) | revised | 安全制約層は roahmlab 公開実装 (ARMOUR 制約層) をそのまま流用し、コスト関数のみ蓄積型 A-最適性に置換するスコープに明示的に限定した。Required Components & Readiness で到達可能性解析を Adaptable (自前実装しない) と明記した |
| A3 (O2 の保守化戦略が未確定で恣意的操作が可能) | revised | O2 の保守化を楽観/中央/保守の 3 水準の感度分析として設計し、主比較は中央水準に固定。結果が保守化水準に依存する場合はその依存性ごと報告する |
| A3 (B3 の弱さと提案の蓄積優位性の交絡、分離設計なし) | revised | 同一の ARMOUR 制約層上でコストのみを差し替える設計とし、B3 = 同一制約層 + 条件数コスト、P4 = 同一制約層 + 蓄積 A-最適性コストとして「安全層の違い」と「コスト設計の違い」の交絡を除去した |
| A4 (kill criterion が文書に一切存在しない、fatal) | revised | Mini Experiment Plan に数値化された kill criterion (中央値 20% 短縮 / 100ms) を新設した |
| A4 (柱3=単調性が数式で証明済みで反証可能性が低い) | revised | 単調性を「実験で示す仮説」から「実装で活用する既知性質」に降格し、実験対象を「単調性に基づく停止判断が固定長励起に対して総励起時間を短縮するか」という反証可能な問いに置換した |
| A5 (ラボ固有の先行優位が弱い。Vantilborgh+2025 の存在が競合の直接証拠) | revised (部分) | H3 で正直に新規性を狭め、Related Work で Vantilborgh+2025 を明示的に位置づけることで対応。ラボ固有優位そのものの強化は行っていない (励起軌道最適化・RTLS の実装経験は分野内で広く保有されるスキルであることを認める) |
| A6 (実機試行数・シード数の見積もりが無い) | revised | 物体 3 種 × 条件 3 × 実機 5 試行 + sim シード 10 の paired comparison として具体化した |
| A6 (柱4=タスク並行デモが定性のみで定量指標と未接続) | 未解決 (Approach Sketch の未確定事項に記載) | 柱4 のデモを本提案の Mini Experiment Plan には含めず、人間との議論対象として明示的に留保した |
| A7 (柱2 の計画 FIM vs 実現 FIM 解析を O2 側データにも適用するか未記載) | revised | O2・B3 の走行データにも同一の方向別スペクトル解析を適用し、3 条件比較で「オフラインは痩せた方向を補填できず蓄積型のみ次ウィンドウで補填する」ことを示す設計に変更した |
| A8 (意地悪要約「RLS の一種を既知の NMPC コスト項に代入しただけ」が的を外していない) | conceded (部分) | 貢献が既存定理の適用・組み合わせであることを認め、価値の中心を「厳密性が成立する特殊構造でのフル規模実機実証と、その工学的設計知見 (計算予算・停止判断・安全統合)」に置き直した |
| CR-1: $\Sigma$ の較正手続き・$W$ 側微分ノイズの扱いが未定義 (cold-read) | revised | 静止把持実測による事前較正・時間不変の初期設計と、EIV による楽観バイアスのリスク (Expected failure modes (4)) を明記 |
| CR-2: 主指標の「閾値」が数値未定 (cold-read) | revised | 初期値 (質量 1% / 重心 5% / 慣性 15%) と確定手続き・感度報告を Metrics に明記 |
| CR-3: 実現 FIM の再構成手続きが未定義 (cold-read) | revised | 実測軌道からの $W^{real}$ 事後再構成と固有値スペクトル比較の手続きを Metrics に明記 |
| CR-4: NMPC の定式化が本文にない (cold-read) | revised | 構成要素 1b として状態・操作・ホライズン・コスト構成の概観を追加し、計算時間実測の問題サイズを確定 |
| CR-5: 角速度・角加速度の導出方法が未記載 (cold-read) | revised | 平滑化微分 (Savitzky-Golay 型) と、それが EIV ノイズ源である旨を構成要素 1 に明記 |
| CR (human checkpoint 裁定) | accepted (iteration には数えない) | novelty パイプラインは iteration 2 で incremental 判定・red-team KILL であったが、human checkpoint (研究者本人) が「V6 の精緻化に P4 を割り当て accepted とし、de-risking までの検討を進める。実機はおそらくどうにかなる」と判断し、承認した。ARMOUR 系スキル不在・NMPC 実時間性という feasibility 上の懸念は、de-risking 第 1 週の計算時間実測で早期に検証する設計とすることで、承認後もリスクを保持したまま前進する構成にした |
| EMP-1 (実測 SNR 付帯調査 (Fuller 1987 の errors-in-variables 枠組み) により W 側 EIV 懸念 (CR-1/CR-5, failure mode (4)) の妥当性を検証) | revised | UR5e + FT300-S の動作検証データで実測した結果、W 側 (角速度・角加速度) のバイアス寄与は 0.4% と無視できる水準である一方、FT センサのレンチ側が 3.2–3.4% と支配的であることを確認した。これにより Gap 3 (Foundation 7 経由) への接地を取り下げ Gap 1 に一本化し、EIV 楽観バイアスは主要リスクから sim での感度確認項目 (Expected failure modes (4)) に降格した |
| EMP-2 (実機系の重心ズレ問題が未解決のまま存在、上記 SNR 付帯調査の元となった問題) | open (並行デバッグ) | 原因究明は思いつく範囲で実施済みだが未解決であり、ランダムノイズでは説明できないことが判明している。Expected failure modes (5) として新設し、P4 の de-risking と並行してデバッグを進める。Stage 3 開始前を解決デッドラインとする |

## Rubric Scores

本提案は human checkpoint により accepted。参考採点は INDEX 参照 (novelty パイプライン上は iteration 2 で incremental 判定・red-team KILL のまま人間判断で承認されたものであり、リーダーによる通常の合否判定は経由していない)。

## References

- Kim, J.W., Krausch, N., Aizpuru, J., Barz, T., Lucia, S., Martínez, E.C., Neubauer, P., Cruz Bournazou, M.N., "Model predictive control guided with optimal experimental design for pulse-based parallel cultivation", IFAC-PapersOnLine, 2021, arXiv:2112.10548
- Ekal, M., Albee, K., Coltin, B., Ventura, R., Linares, R., Miller, D.W., "Online Information-Aware Motion Planning with Inertial Parameter Learning for Robotic Free-Flyers", IROS 2021, DOI: 10.1109/iros51168.2021.9636325, arXiv:2112.05878
- Albee, K., Ekal, M., Coltin, B., Ventura, R., Linares, R., Miller, D.W., "The RATTLE Motion Planning Algorithm for Robust Online Parametric Model Improvement with On-Orbit Validation", RA-L 2022, arXiv:2203.01547
- Fabbiani, E., Nahata, P., De Nicolao, G., Ferrari-Trecate, G., "Identification of AC Networks via Online Learning", arXiv:2003.06210
- Zhang, B., Zhou, Z., Vasudevan, R., "Provably-Safe, Online System Identification", RSS 2025, arXiv:2504.21486
- Vantilborgh, V., Sathyanarayan, H., Crevecoeur, G., Abraham, I., Lefebvre, T., "Dual Control Reference Generation for Optimal Pick-and-Place Execution under Payload Uncertainty", arXiv:2510.20483
- Hu, J., Zachariah, D., Wigren, T., Stoica, P., "Adaptive Experiment Design for Nonlinear System Identification with Operational Constraints", arXiv:2502.20941
- Swevers, J., Ganseman, C., Tükel, D.B., De Schutter, J., Van Brussel, H., "Optimal robot excitation and identification", IEEE Transactions on Robotics and Automation, 1997, DOI: 10.1109/70.631234
- Kubus, D., Kroger, T., Wahl, F.M., "On-line estimation of inertial parameters using a recursive total least-squares approach", IROS 2008, DOI: 10.1109/iros.2008.4650672
- Wilson, A.D., Schultz, J.A., Ansari, A.R., Murphey, T.D., "Real-time trajectory synthesis for information maximization using Sequential Action Control and least-squares estimation", IROS 2015, DOI: 10.1109/IROS.2015.7354071
- Sha, S., Bhakta, A., Jiang, Z., Qiu, K., Mahajan, I., et al., "TAG-K: Tail-Averaged Greedy Kaczmarz for Computationally Efficient and Performant Online Inertial Parameter Estimation", arXiv:2510.04839 (ICRA 2026 採択)
- Fuller, W.A., "Measurement Error Models", John Wiley & Sons, 1987, ISBN 978-0-471-86187-4
