# References

プロジェクト全体の文献データベース。引用規約は `~/.claude/rules/references.md` を参照。

### Gautier1992_exciting

**Exciting Trajectories for the Identification of Base Inertial Parameters of Robots**
M. Gautier, W. Khalil — The International Journal of Robotics Research, 1992
DOI: `10.1177/027836499201100408` | [URL](https://journals.sagepub.com/doi/10.1177/027836499201100408)

> 回帰行列の条件数最小化による励起軌道設計の原典。本プロジェクトの現行目的（列正規化条件数）の系譜であり、小振幅収束問題の出所。

### Swevers1997_optimal

**Optimal robot excitation and identification**
J. Swevers, C. Ganseman, D. B. Tükel, J. De Schutter, H. Van Brussel — IEEE Transactions on Robotics and Automation, 1997
[URL](https://www.semanticscholar.org/paper/Optimal-robot-excitation-and-identification-Swevers-Ganseman/9d9df2110ce50e484ce1574d5048890b05216e2a)

> 有限フーリエ級数励起と最尤推定を組み合わせ、推定不確かさを直接最小化する設計。以後の D-optimality 主流化の起点。本プロジェクトのフーリエ係数パラメータ化と同系。

### Calafiore2001_calibration

**Robot dynamic calibration: Optimal excitation trajectories and experimental parameter estimation**
G. Calafiore, M. Indri, B. Bona — Journal of Robotic Systems, 2001
DOI: `10.1002/1097-4563(200102)18:2<55::AID-ROB1005>3.0.CO;2-O` | [URL](https://staff.polito.it/giuseppe.calafiore/Documenti/Papers/Robot%20Calibration_JRS01.pdf)

> 条件数と logdet(FIM) を同一実験系で比較した数少ない研究。本プロジェクトの条件数 vs D-opt の A/B 比較の先行例。

### Lee2021_invariant

**Optimal excitation trajectories for mechanical systems identification**
T. Lee, B. D. Lee, F. C. Park — Automatica, 2021
DOI: `10.1016/j.automatica.2021.109773` | [URL](https://dl.acm.org/doi/10.1016/j.automatica.2021.109773)

> 座標依存な励起基準への批判と、座標・フレーム不変な幾何的励起基準の提案。基準のスケール・座標依存性を論じる際の現代的参照点。

### Wensing2024_observability

**A geometric characterization of observability in inertial parameter identification**
P. M. Wensing, G. Niemeyer, J.-J. E. Slotine — The International Journal of Robotics Research, 2024
DOI: `10.1177/02783649241258215` | [URL](https://journals.sagepub.com/doi/full/10.1177/02783649241258215)

> 慣性パラメータの構造的可観測性を有限個の条件で判定する手法。励起量最適化の前段となる「何が同定可能か」の判定。

### Lee2024_survey

**Robot Model Identification and Learning: A Modern Perspective**
T. Lee, J. Kwon, P. M. Wensing, F. C. Park — Annual Review of Control, Robotics, and Autonomous Systems, 2024
DOI: `10.1146/annurev-control-061523-102310` | [URL](https://www.annualreviews.org/content/journals/10.1146/annurev-control-061523-102310)

> ロボットモデル同定の最新サーベイ。励起設計基準の歴史的整理の裏付け。

### Pukelsheim2006_oed

**Optimal Design of Experiments**
F. Pukelsheim — SIAM Classics in Applied Mathematics 50, 2006
[URL](https://www.semanticscholar.org/paper/Optimal-Design-of-Experiments-Pukelsheim/39643dd7bdae0c623ecd1a18bad20e1db20d36cb)

> 最適実験計画の標準教科書。Kiefer の Φ_p 族による A/D/E 最適性の統一と情報行列の理論。Ds-optimality の一般化（部分空間への情報行列）を含む。
