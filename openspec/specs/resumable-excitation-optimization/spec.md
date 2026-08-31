# resumable-excitation-optimization Specification

## Purpose

長時間の multi-start 励起軌道最適化を反復単位で永続化し、プロセス停止後も既存成果と反復予算を失わずに安全な点から再開できるようにする。

## Requirements

### Requirement: 反復単位の永続ログ
システムは各 restart の各 solver 反復について、累積反復番号、目的値、評価条件数、solver 候補、最後の受理済み可行点、best-feasible incumbent、制約余裕および active working set を追記専用ログへ永続化しなければならない (SHALL)。ログ内では solver の無次元変数と物理単位の Fourier 係数を区別しなければならない (SHALL)。

#### Scenario: 反復直後の停止
- **WHEN** 任意の反復ログが書き込まれた直後にプロセスが停止する
- **THEN** 再開処理は少なくともその反復以前の受理済み可行点と incumbent を復元できる

#### Scenario: 並列 restart
- **WHEN** 複数 restart が並列実行される
- **THEN** 各 restart は他の restart と競合しない独立したログと checkpoint を更新する

### Requirement: crash-safe checkpoint
システムは各 restart の最新状態を atomic に置換される checkpoint として保存しなければならない (SHALL)。追記ログの最終行だけが不完全な場合、過去の正常な記録を失わずにその行を無視できなければならない (SHALL)。

#### Scenario: checkpoint 書き込み中の停止
- **WHEN** checkpoint の更新途中にプロセスが停止する
- **THEN** 再開処理は直前の完全な checkpoint または正常な追記ログから状態を復元する

### Requirement: warm restart による再開
システムは中断中の restart を最後の受理済み可行点から新しい solver segment として再初期化し、保存済み incumbent と累積反復数を引き継がなければならない (SHALL)。完了済み restart は再実行してはならない (SHALL NOT)。

#### Scenario: 一部 restart 完了後の再開
- **WHEN** 6 restart のうち 2 本が完了し 1 本が中断した campaign を再開する
- **THEN** 完了済み 2 本を保持し、中断した restart を checkpoint から再開し、未開始 restart のみ保存済み初期点から開始する

#### Scenario: 総反復上限の延長
- **WHEN** 保存済み上限より大きい総反復上限を指定して再開する
- **THEN** 各 restart は累積反復数との差分だけを新しい segment の予算として使用する

### Requirement: 再開互換性の検査
run manifest は解決済み設定、q0、初期点、seed、モデル・payload・コードの識別情報および checkpoint schema version を記録しなければならない (SHALL)。再開時は総反復上限と worker 数を除く意味的設定の不一致を拒否しなければならない (SHALL)。

#### Scenario: 設定が一致する再開
- **WHEN** 同じ manifest に対して総反復上限または worker 数だけを変更して再開する
- **THEN** システムは再開を許可し、変更を新しい segment に記録する

#### Scenario: 目的または制約の変更
- **WHEN** 目的関数、q0、軌道条件、制約またはモデルが manifest と異なる状態で再開する
- **THEN** システムは既存 run を変更せず再開を拒否する

### Requirement: 再開方式の明示
再開成果物は solver 内部状態を復元しない warm restart であることと、無中断実行との探索経路一致を保証しないことを記録しなければならない (SHALL)。

#### Scenario: 再開 segment の結果保存
- **WHEN** 中断 restart が再開後に完了する
- **THEN** 結果には segment 境界と各 segment の開始点・反復数が保存される
