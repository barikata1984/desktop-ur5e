## Context

現行servo replayはMuJoCo既定物理刻み2 msで1回だけ積分した後に`mj_forward`で`qacc`を再計算する。選択軌道のJ6最大`qacc`は物理刻み2 msで12.34 rad/s²、0.2 msで5.12 rad/s²となる一方、500 Hz記録速度の差分は約3.27 rad/s²で収束した。既存実機recording 4本にはTCP実測値と参照値があり、固定時間遅延を除いた追従誤差を独立に評価できる。

## Goals / Non-Goals

**Goals:**

- servo replayの数値積分と加速度判定を一貫させる。
- MuJoCo simulation診断と実機recording根拠を分離する。
- 保存済みcampaignを再最適化せず再評価する。

**Non-Goals:**

- 汎用controller abstraction、設定schemaの前方互換、旧summaryのmigrationは実装しない。
- MuJoCo XMLのservo gainを実機へ合わせ込まない。recordingに関節指令系列がないため、TCP遅延・残差以上の同定を行わない。
- 新しいD-opt最適化は起動しない。

## Decisions

### 1. 指令周期2 msと物理刻み0.2 msを分離する

servo replay時だけMuJoCo物理刻みを0.2 msとし、各500 Hz指令区間を10 substepで積分する。0.1 msとの差に対して記録速度が収束し、今回の誤判定を除ける最小の刻みである。全replayを0.1 msにする案は結果を変えず計算量だけを増やすため採用しない。

### 2. 合否には区間平均加速度を使う

servoの実現加速度は隣接する記録`qvel`の差を2 msで除して求める。`data.qacc`は連続系の瞬時診断値として保存するが、implicit積分後の速度変化と一致しないため制約判定に使わない。状態指定replayは解析軌道の加速度をそのまま使う。

### 3. MuJoCo servoを実機gateから外す

現行XMLは速度目標を持たない位置servoで、実機recordingより追従誤差が桁違いに大きい。simulation内の有限性・制約・追従誤差は報告するが、実機投入可否の根拠とは表示しない。

### 4. 実機基準は固定TCP遅延とholdout残差だけに限定する

`scale_dependency`の時系列順4 recordingについて、最初の3本で各runのTCP位置RMSを最小化する時間差を求め、その中央値を固定遅延とする。最後の1本へ固定遅延を適用し、RMS・最大位置誤差をholdout指標として保存する。関節指令系列がないため、joint servo gainや摩擦は推定しない。

## Risks / Trade-offs

- [区間平均加速度はsubstep内ピークを隠す] → 瞬時`qacc`最大値を診断値として併記するが、gateには使わない。
- [4 recordingだけでは新軌道の実機追従を保証できない] → empirical結果をholdout実績としてのみ表示し、新軌道への保証と表現しない。
- [既存summaryの`passed`と意味が変わる] → 新summaryへ加速度sourceとhardware gate可否を明記し、旧reportの互換処理は追加しない。

## Migration Plan

1. replay計算と集中テストを更新する。
2. 実機tracking基準JSONを生成する。
3. 保存済みcampaignのsummaryを新validatorで再生成する。
4. 問題があればsummaryを再生成前のGit非管理成果物から作り直し、コード変更だけを戻す。
