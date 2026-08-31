## 1. Servo replay数値検証

- [x] 1.1 servo replayを0.2 ms物理刻み・500 Hz指令周期で実行する
- [x] 1.2 記録速度の区間差分を制約判定用加速度とし、瞬時qaccと実機gate可否を別項目で報告する
- [x] 1.3 区間加速度と物理刻み収束を押さえる集中テストを追加する

## 2. 実機recording基準

- [x] 2.1 3本のrecordingから固定TCP遅延を校正し、1本のholdout誤差をJSON出力するscriptを追加する
- [x] 2.2 校正scriptの遅延推定を小さな合成データテストで確認し、実recordingで成果物を生成する

## 3. 保存campaign再評価

- [x] 3.1 0.25・無制限・0.5・1.0条件の保存済みcampaignを新validatorで再評価し、差分を集計する
- [x] 3.2 対象pytest、Ruff、OpenSpec strict validationを実行する
