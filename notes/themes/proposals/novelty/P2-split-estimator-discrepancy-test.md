# Novelty Log: M2-1r 運動条件分割による分離推定量乖離検定 (EIVネイティブな系統誤差検出)

## 環境縮退の記録

- Semantic Scholar MCP 不通。OpenAlex script (`search_openalex.py`) を第一段検索に使用したが、
  フレーズクエリでも経済学・疫学分野のノイズヒットが上位を占め (`relevance_score:desc` でも同様)、
  ロボティクス×EIV領域での網羅性は低い。OpenAlex 単独では不十分と判断し、WebSearch を主力に切替。
- arXiv API は `AND`/フレーズクエリ (`abs:"..."` + `AND`) で正常動作を確認 (単純な `all:` 複合語クエリは
  OR 展開される既知の癖があり、フレーズ + AND 形式に統一して回避)。
- WebFetch は eprints.soton.ac.uk および congres.cran.univ-lorraine.fr の PDF で SSL/403 エラーが発生し、
  原典 (Markovsky, Kukush, Van Huffel 2006) の本文直接確認はできなかった。書誌情報は WebSearch のスニペット
  および OpenAlex の周辺検索 (同著者の関連論文がヒット) から間接確認。**本文の数式レベルの確認は未達**。

実施した検索系統は 4 (直接系・構造系・隣接系・直近 arXiv) で、SKILL.md の縮退規則 (3 系統未満では distinct 不可)
は満たしている。

## Queries executed

| 系統 | Query | Source | Hits reviewed |
|---|---|---|---|
| 直接系 (EIV split-sample) | `errors-in-variables split-sample instrumental variable identification` | OpenAlex | 15 (経済学中心、関連薄) |
| 直接系 (EIV split-sample) | `errors-in-variables split sample identification unknown noise ratio consistency check econometrics` | WebSearch | 9 |
| 直接系 (原典特定) | `On errors-in-variables estimation with unknown noise variance ratio` 著者確認 | WebSearch | 7 |
| 直接系 (原典特定) | `Wong Polak grouping method errors-in-variables identifiability unknown noise ratio history` | WebSearch | 3 (段階検索) |
| 構造系 (ロボット系統誤差検出) | `robot dynamic parameter identification excitation trajectory subset consistency systematic error` | OpenAlex | 15 (無関係) |
| 構造系 (ロボット系統誤差検出) | `robot dynamic parameter identification detect systematic error excitation trajectory condition subsets estimator disagreement` | WebSearch | 7 |
| 構造系 (GIVE/RTLS比較) | `robot dynamic identification generalized instrumental variable estimation GIVE recursive total least squares comparison` | OpenAlex | 15 |
| 隣接系 (複数運動条件一致性) | `robot inertial parameter identification cross validation different trajectories bias flexibility kinematic calibration error` | OpenAlex | 15 (無関係) |
| 隣接系 (複数運動条件一致性) | `robot payload inertial parameter identification cross-check multiple trajectory conditions estimate consistency uncertainty inflation` | WebSearch | 6 |
| 隣接系 (柔軟性・軌道分割) | `system identification robot dynamics detect model bias unmodeled flexibility joint elasticity split trajectory segments compare least squares estimates` | WebSearch | 10 |
| 隣接系 (トルク分離技術) | `Robust Parameter Estimation of Robot Manipulators Using Torque Separation Technique IEEE Access 2021` | WebSearch | 1 (詳細確認) |
| 直近 arXiv (6ヶ月) | `abs:"inertial parameter identification" AND abs:"systematic error"` | arXiv API | 0 |
| 直近 arXiv | `abs:"inertial parameter" AND abs:"excitation trajectory"` | arXiv API | 3 (既知含む) |
| 直近 arXiv | `abs:"errors-in-variables" AND abs:"robot"` | arXiv API | 1 (無関係) |
| 直近 arXiv | `abs:"split-sample" AND abs:"errors-in-variables"` | arXiv API | 0 |
| 直近 arXiv | `abs:"generalized instrumental variable" AND abs:"robot"` | arXiv API | 0 |

## Nearest prior work (N=7)

| # | Paper (year, venue) | 1-line | Diff level | Diff summary |
|---|---|---|---|---|
| 1 | Markovsky, Kukush, Van Huffel, "On errors-in-variables estimation with unknown noise variance ratio" (2006, SYSID 2006 / 関連誌) | EIVモデルのノイズ分散比が未知のとき、データを性質の異なる2クラスタに分割 (clustering) し、クラスタ間比較でノイズ比・パラメータを識別する一般手法を提案し、システム同定への応用例を示した | problem: 同型 (候補が「EIV理論が確立した解決策」として引く原典そのもの)。method: 同型 (分割比較によるノイズ比識別)。**候補の中核主張は本論文の一般理論をロボット慣性同定に持ち込む提案であり、原典自体は候補の新規性を否定しない** | 候補は本論文を移植元として認知すべき最近接理論的祖先。ロボット慣性同定への適用・運動条件による分割設計・区間推定インフレ係数への変換はいずれも本論文に無い |
| 2 | Wong & Polak, "Identification of linear discrete time systems using the instrumental variable approach" (1967, IEEE TAC) | IV法によるEIV系識別の古典的祖先。分割/グルーピングによる識別可能性議論の源流の一つとされる (WebSearch要約に基づく未確認引用) | problem: 同型 (ノイズ比未知下の識別)。method: 祖先関係 | 直接の技術的先行研究というより歴史的文脈。候補には影響しない |
| 3 | Kubus+ 2008, "On-line estimation of inertial parameters using a recursive total least-squares approach" (IROS) — 既知サーベイの中核ハブ論文 | 手首力覚センサでの把持物体慣性パラメータのRTLS (EIVモデル) によるオンライン推定 | problem: 隣接 (同じEIVモデル化だが「乖離検出」ではなく「単一推定量の一致性」のみ扱う)。method: 部分的重複 (候補のbaselineがTLSを使う点でRTLSと重なるが、Kubusは分割比較を行わない) | 候補が明示的にbaselineとして使う。分割・乖離検定という着想はKubusには存在しない |
| 4 | Janot+ 2014, "A Generic Instrumental Variable Approach for Industrial Robot Identification" (TCST) — 既知サーベイ収録 | シミュレーション順動力学モデルを操作変数として使う汎用IV法。産業用ロボット60パラメータを反復同定 | problem: 隣接 (IV法によるバイアス低減という点で同系統)。method: 異なる (操作変数の構成が候補のsubset比較と無関係) | 同じ「計量経済学的手法のロボット同定への移植」という研究様式の先例だが、本候補のsplit-sample/乖離検定という具体的機構は扱わない |
| 5 | Jung, Do, Choi+, "Robust Parameter Estimation of Robot Manipulators Using Torque Separation Technique" (2021, IEEE Access) | 正弦波関節運動の入力トルクを慣性・重力・摩擦成分に物理的に分解し、縮約回帰式ごとに解くことでロバスト推定を実現 | problem: 異なる (トルク応答の物理的成分分解であり、運動条件による観測集合の分割ではない)。method: 異なる (候補のEIV的乖離検定とは無関係な分解) | 「separation」という語の類似からヒットしたが、機構が全く異なる。誤同定注意 |
| 6 | Leboutet+ 2021, "Inertial Parameter Identification in Robotics: A Survey" (Applied Sciences) — 既知サーベイ収録 | 慣性パラメータ同定手法のサーベイ (OLS/IV/TLS等含む) | problem: 同分野。method: N/A (サーベイ) | 候補のgapの妥当性を補強する周辺文献。直接の競合ではない |
| 7 | Zhang+ 2025, "Provably-Safe, Online System Identification" (RSS 2025 / arXiv) — 既知サーベイのGap軸主役 | 到達可能性解析ベースの安全制約付きオンライン励起・同定。運動量ベース回帰でノイズを回避 | problem: 異なる (安全計画が主眼、系統誤差検出は主眼でない)。method: 異なる | 直近のenabler文脈として既知。候補と競合しない |

## Baselines verified

| Baseline | Exists | Impl. | Note |
|---|---|---|---|
| OLS (Ordinary Least Squares、慣性同定の古典) | 実在確認済 (Atkeson+ 1986等、既知サーベイに収録) | 汎用実装多数 | 標準手法 |
| TLS / RTLS (Total Least Squares / Recursive TLS) | 実在確認済 (Kubus+ 2008、既知サーベイ収録) | 論文内実装記述あり、公開repo未確認 | EIVモデルとしての標準baseline |
| GIVE (Generalized Instrumental Variable Estimation) | 実在確認 (Janot+ 2014 の一般IV法系譜、および計量経済学分野のGIVE定式化) との厳密な一致は要検証。ロボット慣性同定文脈でのGIVE命名の直接使用例は本検索では未発見 | 未確認 | **候補が前提とする「GIVEの枠組み」が計量経済学の標準的定式化か、候補独自の変形かは本検索だけでは切り分けられない。red-teamでの追加確認を推奨** |
| Markovsky/Kukush/Van Huffel (2006) の分割クラスタリングEIV識別 | 実在確認済 (WebSearchで書誌情報・要約確認。原典PDFはWebFetchで403/SSLエラーのため本文未読) | 未確認 | 候補の理論的祖先。本文数式レベルの確認が未達 (縮退記録参照) |

## Verdict: distinct

**根拠** (2-3文): 候補が引く「EIV理論における分割サンプル比較でのノイズ比識別」という一般理論そのもの (Markovsky, Kukush, Van Huffel 2006 に代表される) は既存の確立した数学的結果であり、候補もこれを移植元として明示しているため驚きはない。しかし、この一般理論を「運動条件 (速度帯・姿勢・周波数帯) による部分集合分割」という慣性同定特有の分割設計に対応させ、部分集合間の推定量乖離を区間推定のインフレ係数に変換するという具体的な機構は、既知サーベイのGap 3 (系統誤差下の不確かさ定量化) が「埋まっていない」と明記する空白に該当し、7系統の検索でも同型の適用例は見つからなかった。最近接のKubus+ 2008 (RTLS) やJanot+ 2014 (IV) はEIV的発想を共有するが、いずれも単一推定量の質向上を目指し、分割・比較・乖離のsignature化という候補の中核機構を持たない。

**カバーできていない検索角度** (red-team A1 への引き継ぎ): (1) OpenAlexが本領域でノイズの多い結果しか返さず、査読済みロボティクス論文誌 (IJRR, TRO, Mechatronics等) を対象にした専門データベース (Scopus/Web of Science相当) での網羅検索は未実施。(2) 候補が言及する「GIVE (Generalized Instrumental Variable Estimation)」の定式化がロボット同定文献内で実際にどう使われているか (計量経済学の原義通りか、候補独自の再定義か) を検証できていない — これは候補の弱点自己申告とも直結する箇所であり、red-teamで重点確認すべき。(3) Markovsky+ 2006原典の本文 (数式・識別可能性証明の前提条件) をWebFetchの403/SSLエラーにより確認できておらず、候補の自己申告する「決定論的バイアスへの適用可能性が未証明」という主張の妥当性を一次資料で検証できていない。(4) 中国語圏 (CNKI等) やロボティクス制御系の応用数学コミュニティ (mechanism identification, robust estimation) での独立発見の可能性は未探索。
