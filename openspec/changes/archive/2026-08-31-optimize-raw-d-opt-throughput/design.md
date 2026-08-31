## Context

現行campaignは48 restartを単一のprocess poolへ平坦化しているが、各process内のOpenBLASとOpenMPは既定で32 threadを使用する。1反復の基準値は次のとおりだった。

| 条件 | campaign経過時間 | restart中央値 | restart最大値 |
| --- | ---: | ---: | ---: |
| 既定32 thread、16 worker | 430.5 s | 127.8 s | 171.6 s |
| 1 thread、16 worker | 311.4 s | 90.0 s | 114.6 s |
| 1 thread、24 worker | 250.0 / 251.1 s | 111.7 / 112.4 s | 141.6 s |
| 1 thread、32 worker | 251.5 s | 136.0 s | 165.0 s |

py-spyの116,653標本では、数値微分83.7%、collision評価84.0%、制約数値微分中のcollision評価69.6%だった。永続化、payload workspace、EE速度の比率はそれぞれ無視可能、1.2%、0.7%だった。

active working setは選択keyだけをSciPyへ公開している一方、各制約関数が同じ全件scanを呼ぶため、60変数の有限差分ごとに全時刻・全collision pairを評価している。full scan自体はworking-set更新と安全確認に必要である。

## Goals / Non-Goals

**Goals:**

- process数と数値ライブラリthread数の二重並列を明示的に制御し、再現可能な実行設定として保存する。
- SciPyへ渡す制約値をactive keyだけから計算し、従来のfull scanと数値的に同値にする。
- full scanの安全上の役割を残し、選択keyの見落としをworking-set更新で検出する。
- 同一条件の再benchmarkから100反復の暫定時間を再推定する。

**Non-Goals:**

- analytic gradient/Jacobian、JAX/GPU化、solver変更は行わない。
- collision geometry、workspace、EE速度、margin、working-set選択規則は変更しない。
- 100反復campaignは起動しない。

## Decisions

### 1. campaign設定にworker thread上限を持たせる

既定値を1とし、workerのrestart実行全体をthread上限制御contextで包む。上限はresolved optimizer設定とmanifest fingerprintへ含め、再開途中の変更を拒否する。各restart結果にはcontext内で観測したbackend識別子とthread数を保存し、campaign summaryでも集約する。

環境変数だけをrunner起動時に設定する案は、import済みbackendへの適用と成果物への観測記録が弱いため採用しない。process pool数だけを16へ抑える案も、基準計測で1 thread化より遅く、24 workerへ拡張する余地を失うため採用しない。

### 2. full scanとselected evaluationを分離する

workspace、collision、EE速度の各評価器へ、key列を入力して同じ順序でmarginを返すselected APIを追加する。collisionはkeyを時刻ごとにgroup化し、各時刻のkinematicsを1回だけ更新して、その時刻で要求されたpairだけを評価する。

active working setのSciPy制約関数はselected APIだけを呼ぶ。full scanは開始点の最小margin、callbackのworking-set更新、最終validationで維持する。この境界により、有限差分中の未選択key評価だけを除き、安全確認の意味は変えない。

full scan結果をxごとに広くmemoizeする案は、有限差分点がほぼ全て一意であり、現在のlast-x cache以上の効果がないため採用しない。collisionだけを部分評価する案は、workspaceまたはEE制約関数がfull scanを呼べばcollision全件評価が残るため採用しない。

### 3. 参照経路との同値性を先に固定する

固定trajectoryとselected key集合について、selected値とfull scanから同じkeyを抽出した値を厳しい許容差で比較する。key順序、空集合、同時刻の複数collision pair、異なる時刻を含める。optimizerの短いA/Bでは、同一初期点の初回制約値と最終可行判定を比較する。

### 4. 性能判定は同一48 restart・1反復で行う

基準と同じseed 42–45、2 EE条件、各6 restart、100軌道sample、worker上限24、worker thread上限1を使う。wall timeとrestart分布を測り、py-spyで制約数値微分中のcollision比率が低下したことを確認する。改善後のwall timeを単純100倍した値と、反復数に比例しない固定費を明記した範囲の両方を報告する。

## Risks / Trade-offs

- [selected APIとfull scanが将来乖離する] → 同じ低水準margin計算を共有し、全familyの参照同値性テストを追加する。
- [thread上限に非対応のbackendが残る] → backend別の観測値を保存し、指定値を実効値と偽らない。
- [部分評価でworking set外の違反をsolver中に即時検出しない] → 従来のactive working-set方式どおりcallback更新でfull scanし、開始点と最終結果でもfull scanする。
- [1反復benchmarkを100反復へ線形外挿できない] → 外挿を暫定値と明記し、本実行前に少数restartの複数反復測定が必要か判断する。

## Migration Plan

1. 既存campaign設定にworker thread上限1を明示し、未指定設定も既定値1として解決する。
2. schemaを後方読込可能にしつつ、新しいfingerprintではthread上限を意味的設定として扱う。
3. 部分評価をfeature flagなしで置換するが、full scan参照とのテストをrollback基準にする。
4. 同値性または性能が悪化した場合はselected制約経路だけを戻し、thread上限制御は独立して維持できる構造にする。

## Verification Results

実装後の関連suiteは109 passed、2 skippedで、対象RuffとOpenSpec strict validationも通過した。workspace、collision、EE速度のselected値はfull scan抽出値と絶対誤差`1e-12`以内で一致し、入力key順序と空集合も保持した。

同じ48 restart・1反復・24 worker・worker thread上限1で、campaign wall timeは基準251.09秒から76.87秒へ短縮した。短縮率は69.4%、throughputは3.27倍である。restart時間は平均26.52秒、中央値26.50秒、p95 28.15秒、最大28.64秒だった。48成果物のOpenBLASとlibompはいずれも実効1 threadを記録した。

旧基準とのA/Bでは、48 restartすべてでfunction evaluation数とsolver statusが一致し、各condition・seedのbest restart indexも一致した。最終係数の最大絶対差は`1.69e-5`、目的値は`4.80e-4`、raw条件数は`1.12e-3`だった。

改善後profileは177,570標本で、制約数値微分中のcollision比率が69.64%から1.23%へ低下した。全collisionは84.03%から51.48%、raw目的評価は12.98%から44.19%へ移動した。残るfull collision 50.27%には、feasible-start 21.76%と可行区間へのprojection 20.90%が含まれる。これらは安全確認のfull scanを維持した結果である。

同一条件のfresh campaignを5反復と10反復でも実行し、wall timeはそれぞれ156.21秒と263.67秒だった。1・5・10反復の最小二乗回帰は`T(k) = 54.73 + 20.786 k`秒で、3点の最大絶対残差は2.45秒だった。5→10反復だけの後半傾きは1反復当たり21.492秒で、最初のworking-set更新境界を含めても大きな非線形化は観察されなかった。

100反復は全3点回帰で35.6分、後半傾きによる保守寄りの外挿で36.6分となる。計画値を37分、環境変動を含む運用枠を45分とする。300反復は同じ2方式で約105〜108分であり、運用枠は2時間15分とする。これはsolver経路が10反復以降も同程度の評価回数で進むという外挿であり、実runの早期終了を保証する値ではない。
