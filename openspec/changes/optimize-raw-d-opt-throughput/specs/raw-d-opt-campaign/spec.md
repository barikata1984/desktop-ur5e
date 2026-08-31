## ADDED Requirements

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
