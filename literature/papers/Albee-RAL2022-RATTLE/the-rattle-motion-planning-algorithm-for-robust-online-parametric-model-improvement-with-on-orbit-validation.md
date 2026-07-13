---
Title: The RATTLE Motion Planning Algorithm for Robust Online Parametric Model Improvement with On-Orbit Validation
Authors:
  - Albee, Keenan
  - Ekal, Monica
  - Coltin, Brian
  - Ventura, Rodrigo
  - Linares, Richard
  - Miller, David W.
Year: 2022
Venue: RAL
Tags:
  - "online-parameter-estimation"
  - "information-aware-motion-planning"
  - "fisher-information-matrix"
  - "receding-horizon-planning"
  - "tube-mpc"
  - "free-flyer-robotics"
PDF: "[[papers/Albee-RAL2022-RATTLE/main.pdf|📃]]"
Import Date: "2026-07-08"
Read Date: 2026-07-08
Executive Summary: 自由飛行ロボット(Astrobee)の6DOF剛体パラメータ(質量、慣性主対角3成分)をオンライン推定する枠組み。グローバルkino-RRT、情報重み付きreceding-horizon局所計画器、tube MPC、EKFの4要素からなり、局所計画器はコスト関数に重み付きtrace(F⁻¹)(Fは現在ホライズンのFisher情報行列)を加えて励振を導入する。情報重みΓはパラメータ共分散に基づき自動減衰させ、目標精度到達で励振を停止する。ISS上のAstrobee実機で検証し、リアルタイム性と推定精度向上を実証した。
Citekey: Albee-RAL2022-RATTLE
BibTeX Key: albee2022rattle
DOI: none (arXiv preprintのみ確認、出版版DOI未確認)
Relevance: 5
Repository: none (著者は将来のROSパッケージのオープンソース化を意図すると記載、URLは未提供)
Category: note
Template Version: v2.3
---

## Executive Summary
自由飛行ロボット(Astrobee)の6DOF剛体パラメータ(質量、慣性主対角3成分)をオンライン推定する枠組み。グローバルkino-RRT、情報重み付きreceding-horizon局所計画器、tube MPC、EKFの4要素からなり、局所計画器はコスト関数に重み付きtrace(F⁻¹)(Fは現在ホライズンのFisher情報行列)を加えて励振を導入する。情報重みΓはパラメータ共分散に基づき自動減衰させ、目標精度到達で励振を停止する。ISS上のAstrobee実機で検証し、リアルタイム性と推定精度向上を実証した。

---
## Summary

### この論文が答えた問い、あるいは解決した課題は何か？
微小重力環境で運用する自由飛行ロボットが、未知の質量・慣性パラメータをオンラインで推定しながら、安全性(ロバスト性)を保証した実時間モーション計画をどう行うか、という問い。特に、パラメータ推定に有効な励振軌道の生成と、障害物回避・ゴール到達という通常のタスク目的との両立が課題として扱われている。

### 提案手法のアプローチと、その根幹をなす要素は何か？
RATTLEは4つのモジュール(グローバルkino-RRT計画器、情報重み付きreceding-horizon局所計画器、tube MPCによる低レベル制御、EKFによるパラメータ推定)から構成され、各モジュールが最新のパラメータ推定値を用いてオンライン更新される。局所計画器のコスト関数(式5)に重み付きtrace(F⁻¹)の項を加えることで励振軌道を生成し、この重みΓをパラメータ共分散(EKFのΣθ)に基づいて自動的に減衰させる新手法(covariance-informed weighting)を提案している。

- グローバル計画: 並進動力学のみに基づくkinodynamic RRT。障害物は楕円体近似、オンラインリプランに対応(§III-A)
- 局所計画: 現在のホライズンNのみで評価されるFisher情報行列Fを用いた重み付きtrace(F⁻¹)の最小化(式5)により、receding horizonで励振軌道を生成する。Fはその都度のホライズンで計算され、過去分を厳密加算した蓄積行列ではない(§III-B)
- パラメータ推定: extended Kalman filter (EKF)によるオンライン推定。対象は θ=[m, Ixx, Iyy, Izz] の4パラメータ(質量+主慣性対角3成分のみ。慣性テンソルの非対角項・重心オフセットは「無視できる」と仮定し対象外、§II-A)
- 情報重みΓの自動調整: EKFの共分散σ_iがノイズ床ασ_{n,i}を下回るとγ_i=0にし、そうでなければγ_i = γ_{i,0}exp(−βσ_{n,i}/σ_i)で減衰させる(Fig.4の手続き、§III-B)
- 低レベル制御: tube MPCにより有界外乱下でのロバスト性保証を提供し、パラメータ共分散を外乱の95パーセンタイル評価に変換して不確かさ集合Wに取り込む(§III-C)

### 特に参考とした既存研究と、それらと比した提案手法の新規性は何か？
事前オフライン励振設計(Lampariello & Hirzinger 2005 [11]、Yoshida & Abiko 2002 [12])、POMDPによる共分散最小化(Webb et al. 2014 [14])、covariance steering(Okamoto & Tsiotras [15][16])と対比している。本論文自体は、著者らの先行研究RATTLE(Ekal et al., IROS 2021 [20])の拡張版であり、新規性として(a) tube MPCによるオンライン更新可能なロバスト性保証の追加、(b) 共分散に基づく情報重みの自動調整手法、(c) グローバルプランナーのオンラインリプランニング対応、(d) ISS実機での情報考慮型モーション計画の初の実証、の4点を挙げている(§I)。

### どのように訓練・最適化したのか？
- **損失関数 / 最適化目的**: 式(5)のreceding-horizon非線形計画問題 $J=\sum_{k=0}^{N-1}\left[x_{t+k}^\top Q x_{t+k}+u_{t+k}^\top R u_{t+k}+\Gamma^\top\mathrm{diag}(F^{-1})\right]$。$Q\succ0$、$R\succ0$は状態・入力の追従コスト、$F$は現ホライズンで評価したFisher情報行列。ホライズン内非線形計画はACADO toolkitで、tube MPCはCasADiで実装(§IV-A)。
- **データセット**: N/A: 学習ベース手法ではなくオンライン最適制御・フィルタリング手法であり、訓練データセットは存在しない。検証はAstrobee高忠実度シミュレータおよびISS実機実験によって行われた。

### どのように検証したか？指標と結果は？
シミュレーション(Astrobee高忠実度シム)とISS実機(Astrobee free-flyer)の両方で検証した。主要な比較は「情報重みあり(informative)」対「情報重みなし(non-informative)」のペア実験である。結果、質量推定精度は両条件でほぼ同等だったが、情報重みありの条件では慣性主対角成分($I_{xx}, I_{yy}, I_{zz}$)の推定精度・分散が明確に改善した(Fig.8, Fig.9)。オンラインのグローバルリプランニング(障害物出現時の再計画)も実証した(Fig.10)。計算周期は、グローバルプランナーが必要時0.5–2秒、ローカルプランナーが再計画周期12秒に対し実測2–7秒、コントローラが周期0.2秒に対し実測0.05–0.2秒であった(Fig.11、Table)。

### 検証結果に基づいた議論、明らかになった課題はあるか？
(§V Conclusion末尾より) 著者は「ロバストtube MPCのオンライン更新は線形性を仮定している」「情報考慮局所計画器で扱うパラメータは4個(質量+慣性対角3成分)に限られる」「グローバル計画は並進動力学のみを用いている」という3点を、実時間計算速度を確保するために必要な仮定として明示的に述べ、プロセッサ・アルゴリズムの向上に伴い今後より多くの未知パラメータやより難しい動力学へ拡張できるとしている。また(Fig.9キャプションより)実機のパラメータ推定結果の一部は、EKFノイズ値のハードウェアチューニング不足のため、微小重力実験で取得した測位データをオフラインでリプレイして得たものであると注記している。

---
## 自身の研究との関連
RATTLEは自由飛行ロボット自身の質量・慣性主対角3成分(計4パラメータ)を対象とし、把持物体ではなく本体パラメータを推定する点でP1提案(把持物体の慣性10パラメータ、固定基盤UR5e)とは対象・自由度が異なる。

P1提案の新規性主張(gap-1: 蓄積Fisher情報行列のリアルタイム励振への明示的統合)の検証に直接関わる点として、局所計画器のコスト関数(式5)は $\Gamma^\top\mathrm{diag}(F^{-1})$ という形で、その都度のホライズンで評価されるFisher情報行列 $F$ のみを扱っており、過去分を厳密加算した蓄積行列 $\Sigma_k^{-1}=\Sigma_0^{-1}+\sum_{j\le k}F_j$ を目的関数に組み込んではいない。蓄積された情報が現れるのはEKFの推定共分散 $\Sigma_\theta$ を介した情報重み $\Gamma$ の減衰スケジュール(Fig.4)のみであり、これは「蓄積推定共分散に基づく重み付けのゲーティング」であって「蓄積Fisher情報そのものを探索コストに厳密加算する」設計ではない。

この観察は、P1のRed-team記録(A7/A8)が「RATTLEの軌道目的関数は各ホライズンでの評価に留まり、蓄積FIMを目的関数に統合していない」とした主張を、一次ソースのレベルで支持する。

---
## 追加議論

---
## BibTex
<details>
<summary> Click to show/noshow the BibTex data </summary>

```bibtex
@article{albee2022rattle,
  title={The RATTLE Motion Planning Algorithm for Robust Online Parametric Model Improvement with On-Orbit Validation},
  author={Albee, Keenan and Ekal, Monica and Coltin, Brian and Ventura, Rodrigo and Linares, Richard and Miller, David W.},
  journal={IEEE Robotics and Automation Letters},
  year={2022},
  eprint={2203.01547},
  archivePrefix={arXiv}
}
```
</details>
