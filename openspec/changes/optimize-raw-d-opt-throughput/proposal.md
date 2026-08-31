## Why

48 restart・1反復の基準計測は、既定の数値ライブラリ32 thread／16 workerで430秒、1 thread／24 workerで250–251秒だった。py-spyでは標本の69.6%が制約数値微分中のcollision評価にあり、100反復campaignを実行する前にworker内thread過剰並列と選択済み制約の全件再評価を除く必要がある。

## What Changes

- campaignにworkerごとの数値ライブラリthread上限を追加し、実行設定と検出したbackend thread数を成果物へ記録する。
- solverがactive working setを評価するとき、選択された時刻・対象だけを計算し、working-set更新、開始点検査、最終validationでは従来どおり全件scanを維持する。
- 部分評価と全件scanの値・key順序・可行判定の同値性テストを追加する。
- 同一48 restart・1反復条件で再benchmarkとprofileを実施し、100反復の所要時間を再推定する。本campaignはこのchangeでは起動しない。

## Capabilities

### New Capabilities

なし。

### Modified Capabilities

- `raw-d-opt-campaign`: worker内の数値ライブラリthread上限をcampaign設定として明示し、実効状態を成果物へ記録できるようにする。

## Impact

- `src/ur5e_sim/identification/campaign.py` とcampaign設定・CLI・persistence schema
- workspace、collision、EE速度の制約評価とactive working set
- campaign・working-set・constraint評価の単体／integration test
- `threadpoolctl`（導入済み）をworker内thread制御と観測に使用
