# raw-d-opt-campaign Specification

## Purpose

UR5e の windowed Fourier 軌道を raw D-optimality で設計し、EE 速度制約の有無を同一条件で比較して、条件数と MuJoCo replay を通過した実行候補を選定する。

## Requirements

### Requirement: q0 を端点とする無次元軌道設計
campaign は解決済みの 6 関節姿勢 `q0` を数値として固定し、軌道の始端と終端を `q0`、両端の速度と加速度をゼロとしなければならない (SHALL)。solver の Fourier 係数は各関節 `pi` で無次元化し、保存軌道は物理単位へ戻さなければならない (SHALL)。

#### Scenario: 軌道端点
- **WHEN** 任意の campaign 候補をサンプリングする
- **THEN** `q(0)=q(T)=q0` かつ両端の `dq` と `ddq` が数値許容誤差内でゼロとなる

#### Scenario: 無次元化の同値性
- **WHEN** 同じ物理係数を物理座標と `pi` 無次元座標で評価する
- **THEN** 軌道、raw D-opt 目的値および全制約余裕が数値許容誤差内で一致する

### Requirement: campaign の公称制約と最適化余裕
campaign の公称関節制約は全 6 関節について `|q| <= pi`、`|dq| <= 2 pi rad/s`、`|ddq| <= 4 pi rad/s^2` とし、最適化時は各上限の 0.99 倍を適用しなければならない (SHALL)。payload workspace と修正版 collision 制約を常に有効化しなければならない (SHALL)。

#### Scenario: 最適化時の直接制約
- **WHEN** campaign の solver 制約を構築する
- **THEN** Fourier 係数 box ではなく、サンプルごとの q、dq、ddq に 0.99 倍した上限が適用される

#### Scenario: 公称制約での最終評価
- **WHEN** 最適化結果を密な時間グリッドで評価する
- **THEN** 0.99 倍前の公称関節制約、payload workspace および collision 余裕が個別に報告される

### Requirement: EE 速度条件の対比較
campaign は EE site の最大並進速度を 0.25 m/s とする条件と、EE 速度制約を無効にする条件を、その他が同一の設定で実行できなければならない (SHALL)。制約なし条件でも EE 速度を測定して結果へ記録しなければならない (SHALL)。

#### Scenario: 設定差分
- **WHEN** 2 条件の解決済み設定を比較する
- **THEN** EE 速度制約の有効性と上限値以外の最適化条件は一致する

### Requirement: seed、restart、反復予算の明示
campaign は seed 42、43、44、45 の各 seed について 6 restart を生成しなければならない (SHALL)。総反復上限は campaign 起動時の必須入力とし、暗黙の既定値で本実行を開始してはならない (SHALL NOT)。

#### Scenario: campaign dry run
- **WHEN** campaign を dry run する
- **THEN** 2 EE 条件、4 seed、各 6 restart の計 48 solve と、その初期点、反復上限、出力先が実行前に表示・保存される

#### Scenario: 反復上限未指定
- **WHEN** 総反復上限を指定せず本実行を要求する
- **THEN** campaign は optimizer を起動せずエラー終了する

### Requirement: campaign 全体の worker 上限
campaign runner は 8 run を直列に起動するのではなく、48 restart を単一の全体 worker pool へ投入しなければならない (SHALL)。`n_workers` は campaign 全体で同時実行できる restart 数の上限とし、run ごとの入れ子 ProcessPool を作ってはならない (SHALL NOT)。

#### Scenario: 16 worker での横断実行
- **WHEN** `n_workers=16` で未開始の48 restartを実行する
- **THEN** 最大16 restartが EE 条件や seed の run 境界を越えて同時実行され、各 run の6 restartだけに並列度が制限されない

#### Scenario: 一部完了状態からの全体再開
- **WHEN** 複数 run に完了・中断・未開始 restart が混在した campaign を再開する
- **THEN** 完了 restart は親プロセスで読み戻され、中断・未開始 restart だけが全体 worker pool に投入され、結果は元の run ごとに集約される

### Requirement: raw 条件数による候補 gate
各 EE 条件の候補は、100 Hz の clean regressor に対する列非正規化 `cond(F) < 10`、公称制約の密グリッド再評価、および可行性を満たすものだけを選定対象としなければならない (SHALL)。gate 通過候補の順位は raw D-opt 目的値で決定しなければならない (SHALL)。

#### Scenario: gate 通過候補あり
- **WHEN** raw 条件数と公称制約を満たす候補が複数ある
- **THEN** 各 EE 条件について raw D-opt 目的値が最小の候補が replay 対象として選ばれる

#### Scenario: gate 通過候補なし
- **WHEN** ある EE 条件で `cond(F) < 10` を満たす可行候補がない
- **THEN** campaign は条件緩和や候補採択を自動で行わず、その条件を不合格として報告する

### Requirement: MuJoCo replay 検証
選定候補は 500 Hz の MuJoCo 状態指定 replay とサーボ追従 replay の両方で検証されなければならない (SHALL)。検証結果には有限性、q/dq/ddq 最大値、workspace・collision 最小余裕、EE 速度、関節追従誤差の RMS と最大値、およびシミュレータ警告を含めなければならない (SHALL)。

#### Scenario: EE 速度制約あり候補
- **WHEN** 0.25 m/s 条件の候補を replay する
- **THEN** 状態指定・サーボ追従の各結果に EE 速度の最大値と 0.25 m/s に対する余裕が記録される

#### Scenario: EE 速度制約なし候補
- **WHEN** EE 速度制約なし条件の候補を replay する
- **THEN** EE 速度は合否制約に使わず、観測値として記録される

### Requirement: worker内thread上限の明示と記録
campaignは各restart worker内で使用する対応済み数値計算backendのthread上限を正の整数として設定でき、既定値を1としなければならない (SHALL)。解決済み設定と実行成果物には指定上限とworkerが観測したbackend別の実効thread数を記録しなければならない (SHALL)。worker thread上限は再開互換性を判定する意味的設定に含めなければならない (SHALL)。

#### Scenario: 1 thread・24 workerでのcampaign
- **WHEN** worker thread上限1、campaign worker上限24でcampaignを実行する
- **THEN** 同時restart数は最大24のまま、各restart成果物に指定上限1と観測したbackend別thread数が記録される

#### Scenario: 不正なthread上限
- **WHEN** worker thread上限に0以下の値を指定する
- **THEN** campaignはworkerを起動する前に設定エラーとして拒否する

#### Scenario: thread上限を変えた再開
- **WHEN** 保存済みmanifestと異なるworker thread上限でcampaignを再開する
- **THEN** campaignは既存runを変更せず再開互換性エラーとして拒否する
