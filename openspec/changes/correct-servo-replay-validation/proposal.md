## Why

現行のservo replayは500 Hz指令周期をMuJoCo物理刻みにも使用し、積分後の`qacc`を実現加速度として判定するため、物理刻みだけで最大加速度が12.34から4.72 rad/s²へ変わる。さらにMuJoCo位置servoの追従誤差は既存実機recordingより桁違いに大きく、実機gateとして扱えない。

## What Changes

- 500 Hz指令周期とMuJoCo物理刻みを分離し、servo replayを細かい物理substepで実行する。
- servo replayの制約判定用加速度を記録速度の区間差分から求め、瞬時`qacc`は診断値として分離する。
- MuJoCo servo結果をsimulation診断と明記し、実機妥当性を表す合否と混同しない。
- 既存4本の実機recordingを3本の遅延校正と1本のholdoutに分け、TCP追従誤差を再現可能なJSONとして出力する。
- 保存済みD-opt campaignを新validatorで再評価する。再最適化は行わない。

## Capabilities

### New Capabilities

なし。

### Modified Capabilities

- `raw-d-opt-campaign`: MuJoCo replayの時間刻み、実現加速度、実機妥当性の報告方法を修正する。

## Impact

- `src/ur5e_sim/identification/validation.py` のservo replayとreport
- 実機recordingのTCP遅延・holdout誤差を集計する小さなscript
- replayとcampaign validationの集中テスト
- 既存campaignの`campaign_summary.json`
