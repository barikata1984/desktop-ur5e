## 1. Worker thread制御

- [x] 1.1 campaign設定・YAML・CLIへ正の`worker_thread_limit`を追加し、既定値1、serialization、manifest fingerprint、再開互換性へ接続する
- [x] 1.2 各restart workerをthread上限制御contextで実行し、指定上限とbackend別の観測thread数をrestart成果物およびcampaign summaryへ保存する
- [x] 1.3 不正値の起動前拒否、worker内実効thread数、thread上限変更時のresume拒否をテストする

## 2. Active constraintの部分評価

- [x] 2.1 payload workspaceにselected keyを入力順で評価するAPIを追加し、full scanと低水準margin計算を共有する
- [x] 2.2 collisionにselected `(time, pair)` を時刻単位でgroup化して評価するAPIを追加し、同一時刻のkinematics更新を1回にする
- [x] 2.3 EE並進速度にselected time keyを入力順で評価するAPIを追加する
- [x] 2.4 SciPy向けactive constraintをselected APIへ切り替え、開始点検査・working-set更新・最終validationのfull scanを維持する

## 3. 同値性と性能検証

- [x] 3.1 workspace・collision・EE速度についてselected値、key順序、空集合をfull scan抽出値と比較する単体テストを追加する
- [x] 3.2 optimizer/campaignの短いA/B、関連pytest、Ruff、OpenSpec strict validationを実行する
- [x] 3.3 48 restart・1反復・24 worker・worker thread上限1でshort benchmarkとprofileを実施し、基準との差と100反復の暫定所要時間を報告する。本campaignは起動しない
