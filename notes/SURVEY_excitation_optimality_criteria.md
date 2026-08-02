# SURVEY: 励起軌道設計の最適化基準（条件数と A/D/E 最適性）

2026-08-02 調査。researcher エージェントによる一次ソース確認に基づく。動機は 2026-07-28 議事録の残件「D-opt 目的のスケーリング・ノイズ重み・restart 選定の整合」であり、openspec change `align-d-opt-objective` の設計根拠となる。

## 前提と記法

同定モデルを τ = Wθ + ε（W: 回帰行列、ε ~ N(0, Σ)）とすると、重み付き最小二乗の推定誤差共分散は **フィッシャー情報行列** I = WᵀΣ⁻¹W の逆である（ガウス誤差・線形モデルでは CRLB が等号達成）。各基準は、パラメータ空間の信頼楕円体（軸長が各方向の推定不確かさに対応）を決める I をどうスカラー化するかの違いである。

## 基準の定義と統計的解釈

| 基準 | 目的 | 楕円体での意味 | 弱点 |
|---|---|---|---|
| A-opt | min tr(I⁻¹) | 軸長二乗和（全パラメータ分散の総和）の最小化 | 単位の違う分散を加算するためスケール正規化なしでは無意味な和になる |
| D-opt | max logdet(I) | 体積（一般化分散）の最小化 | 1 方向の劣化を他方向で補償しうる |
| E-opt | max λ_min(I) | 最長軸（最悪方向の分散）の最小化 | 最悪方向以外を無視。固有値重複で微分不可能 |
| 条件数 | min cond(W) | 軸長比（歪み）のみ最小化。サイズ不問 | 情報の絶対量に不感。小振幅解を許す |

A/D/E は Kiefer の Φ_p 族として統一され、p→0 が D、p=−1 が A、p→−∞ が E に対応する（[[Pukelsheim2006_oed]](../literature/references/main.md#Pukelsheim2006_oed)）。条件数は FIM の統計的基準ではなく、「最小二乗解の誤差伝播が cond(W) で上から抑えられる」という数値線形代数由来の基準である（[[Gautier1992_exciting]](../literature/references/main.md#Gautier1992_exciting)）。

## 不変性

- **D-opt**: パラメータのスケール変更・再パラメータ化 θ→Tθ に対し logdet が定数シフトするだけで argmax 不変。ベースパラメータの基底の取り方に結果が依存しない。
- **A-opt / E-opt**: スケール依存。単位系を変えると最適軌道が変わるため、単位スケール正規化が前処理として必須（2026-07-28 議事録の情報量評価がスケール正規化を入れていたのはこの要請）。
- **条件数**: I の定数倍に不変。振幅を上げる勾配が存在せず、小振幅収束は基準の性質からの必然。
- 座標系（リンクフレーム）の取り方への不変性は別問題で、D-opt でも自動保証されない（[[Lee2021_invariant]](../literature/references/main.md#Lee2021_invariant)）。

## 最適化計算上の性質

- **D-opt**: I ≻ 0 なら滑らか。勾配は tr(I⁻¹ ∂I/∂x) の閉形式。Cholesky 分解のみで安定に評価でき SVD 不要。SLSQP と相性が良い。
- **A-opt**: 滑らか。逆行列または線形ソルブが必要。
- **E-opt / 条件数**: 固有値・特異値の重複点で微分不可能。勾配法と相性が悪く、歴史的に GA/PSO が併用された。
- いずれも軌道パラメータの関数としては非凸で多峰性は共通。
- logdet は I がほぼ特異のとき −∞ に発散するため、正則化 logdet(I + δId) などの手当てが要る。

## 文献の流れ

1990 年代前半は条件数（[[Gautier1992_exciting]](../literature/references/main.md#Gautier1992_exciting)）、1997 年以降はフーリエ級数励起＋最尤推定の [[Swevers1997_optimal]](../literature/references/main.md#Swevers1997_optimal) を起点に D-opt が主流化、2010 年代後半からは座標不変性・物理的整合性を組み込む方向（[[Lee2021_invariant]](../literature/references/main.md#Lee2021_invariant)、[[Wensing2024_observability]](../literature/references/main.md#Wensing2024_observability)、サーベイは [[Lee2024_survey]](../literature/references/main.md#Lee2024_survey)）。条件数と logdet の同一実験系での比較は [[Calafiore2001_calibration]](../literature/references/main.md#Calafiore2001_calibration) が数少ない例。条件数への批判は一貫して「情報の絶対量を無視する」「統計的最適性の根拠がない」の 2 点である。

## ノイズ重み付けと nuisance 周辺化

- **ノイズ重み**: 軸別分散が異なる FT センサでは I = WᵀΣ⁻¹W を用いる。実装は Σ^(−1/2)W を先に作り I = W̃ᵀW̃ とするのが安定。重みなしでは基準自体が誤った軌道を選ぶ。
- **Ds-optimality**: 関心パラメータ θ_i と nuisance θ_n（FT オフセット 6 変数）にブロック分割し、Schur complement I_s = I_ii − I_in I_nn⁻¹ I_ni を最大化する確立した定式化。恒等式 **logdet(I_s) = logdet(I) − logdet(I_nn)** により、Schur 補元を陽に作らず logdet 2 項の差で計算するのが最も安定。周辺化を入れると、オフセットと重力項の分離に必要な「姿勢を大きく変える」動きが自動的に高評価になる。

## 本プロジェクトへの含意

- 列正規化条件数の小振幅収束は基準の性質による必然であり、罰則の追加は対症療法。
- D-opt（Ds-opt）は振幅に単調で、関節速度・加速度制約を使い切る解へ誘導する。微分可能性の面でも SLSQP と整合。
- D-opt は最悪方向の劣化を許すため、λ_min 下限制約や条件数罰則とのハイブリッドは後日の検討余地として残す。
- 目的関数は logdet(W̃ᵀW̃) − logdet(I_nn) の形に一本化でき、Cholesky ベースで解析勾配が取れる。

## 未確認事項

- Swevers 1997 の目的関数が D-opt である点は検索スニペット由来の間接確認。原著の式は未確認。
- Bonnet et al. 2016（ヒューマノイド励起ダンス）は本文取得に失敗し目的関数が未確認のため、本データベースには未登録。
- Pukelsheim の Ds-optimality の正確な定義は二次ソース（[Druilhet 講義ノート](https://lmbp.uca.fr/~druilhet/criteria.pdf)）での確認に留まる。

## 参考文献

- [[Gautier1992_exciting]](../literature/references/main.md#Gautier1992_exciting) — 条件数基準の原典
- [[Swevers1997_optimal]](../literature/references/main.md#Swevers1997_optimal) — フーリエ励起と D-opt 主流化の起点
- [[Calafiore2001_calibration]](../literature/references/main.md#Calafiore2001_calibration) — 条件数 vs logdet の実験比較
- [[Lee2021_invariant]](../literature/references/main.md#Lee2021_invariant) — 座標不変な励起基準
- [[Wensing2024_observability]](../literature/references/main.md#Wensing2024_observability) — 構造的可観測性
- [[Lee2024_survey]](../literature/references/main.md#Lee2024_survey) — 現代的サーベイ
- [[Pukelsheim2006_oed]](../literature/references/main.md#Pukelsheim2006_oed) — 最適実験計画の理論
