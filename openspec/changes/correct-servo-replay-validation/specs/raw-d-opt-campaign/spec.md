## MODIFIED Requirements

### Requirement: MuJoCo replay 検証
選定候補は500 HzのMuJoCo状態指定replayとサーボ追従replayの両方で検証されなければならない (SHALL)。サーボ追従replayは500 Hzの指令周期より細かい物理刻みで積分し、制約判定用の実現加速度を記録速度の区間差分から求めなければならない (SHALL)。検証結果には有限性、q/dq/実現ddq最大値、瞬時`qacc`診断値、workspace・collision最小余裕、EE速度、関節追従誤差のRMSと最大値、およびシミュレータ警告を含めなければならない (SHALL)。MuJoCoサーボ追従結果はsimulation診断であり、実機妥当性のgateとして報告してはならない (SHALL NOT)。

#### Scenario: EE速度制約あり候補
- **WHEN** EE速度制約ありの候補をreplayする
- **THEN** 状態指定・サーボ追従の各結果にEE速度の最大値と設定上限に対する余裕が記録される

#### Scenario: EE速度制約なし候補
- **WHEN** EE速度制約なし条件の候補をreplayする
- **THEN** EE速度は合否制約に使わず、観測値として記録される

#### Scenario: サーボ実現加速度
- **WHEN** 500 Hzで記録されたサーボ追従速度系列を検証する
- **THEN** 隣接速度の差を記録間隔で除した実現加速度が関節加速度制約に使用され、瞬時`qacc`は別の診断値として記録される

## ADDED Requirements

### Requirement: 実機recordingによる追従基準
実機追従基準の校正は指定した複数recordingを校正集合とholdoutに分け、校正集合から固定TCP遅延を決定し、holdoutの遅延補正後TCP位置誤差をJSONへ記録しなければならない (SHALL)。MuJoCoサーボと実機recordingの指標は別に報告しなければならない (SHALL)。

#### Scenario: 3本校正・1本holdout
- **WHEN** 時系列順の4本のrecordingで追従基準を校正する
- **THEN** 最初の3本から固定TCP遅延が決定され、最後の1本についてRMS・最大TCP位置誤差が出力される

