# Compact Prep State

## Active Plan

ROS コンテナ内で、実機慣性同定に使用される Pinocchio/URDF モデルの座標系を追跡し、Robotiq 2F-85 の公称慣性パラメータを差し引く際の基準原点が正しいか判定する。

中心課題は、ハンマーの物体単体推定で質量は妥当（約 0.613 kg）なのに、重心 `c_z` が期待値 0.16–0.18 m に対して約 0.1415 m と系統的に過小になる原因の検証である。

最重要仮説は、2F-85 の公称一次モーメント

\[
h_{g,z}=m_g c_{g,z}=0.921\times0.060=0.05526\ \mathrm{kg\,m}
\]

を、実際のレンチ／リグレッサ基準フレームへ正しく変換せずに差し引いていることである。

本資料は別エージェントへの引き継ぎ用であり、compact 処理の実行を指示するものではない。

## Current Phase

データと推定コードの主要な数値検証は完了している。次に ROS コンテナ内で、実機処理が読み込む URDF/xacro と Pinocchio フレームを直接調査する。

優先順位：

1. `excitation_identifier.py` が実際に読み込む robot description の出所と展開後 URDF を特定する。
2. `ft300s_measurement` の parent joint、fixed transform、最終的な world pose を特定する。
3. FT300-S の robot-side flange、tool contact flange、2F-85 mounting origin/base link の相対変換を連鎖的に求める。
4. 2F-85 の公称 `m=0.921 kg, c_z=60 mm` がどのリンク／取付面基準でコードに入るか確認する。
5. 実測レンチ、`twist_sen`、`dtwist_sen`、gravity、regressor がすべて同じ `ft300s_measurement` フレームで表現されているか確認する。
6. 正しいフレーム変換後のグリッパ一次モーメントで object-only 推定を再計算する。

## TaskList Summary

### A. 実体の robot description を確定

- ROS parameter `/robot_description` または該当 parameter/service から、実行時の展開済み URDF を保存する。
- launch、xacro、package overlay、install space/source space のどれが実際に使われたか記録する。
- 同名ファイルが複数ある場合、mtime や package prefix だけで推測せず、実行プロセス／parameter の実体を根拠にする。
- `excitation_identifier.py` またはその依存コードが `pin.buildModelFromUrdf` 等へ渡すファイル／XMLを確定する。

### B. フレーム連鎖を数値で出力

最低限、次のフレーム／リンクを検索する。

- `tool0` または UR flange link
- FT300-S robot-side mounting link/frame
- FT300-S tool-side mounting link/frame
- `ft300s_measurement`
- 2F-85 base/mount link
- 2F-85 の公称 CoM が定義されている link

各 fixed joint の `origin xyz/rpy` と、Pinocchioで得られる相対変換を両方記録する。特に以下を mm 単位で報告する。

\[
{}^{R}p_M,\quad {}^{M}p_G,\quad {}^{R}p_G
\]

- \(R\): FT300-S robot-side flange origin
- \(M\): `ft300s_measurement`
- \(G\): 2F-85 公称値の基準取付原点

Z軸の向きも明示し、単なる距離の絶対値ではなく符号付き変換を出す。

### C. レンチの表現点と表現座標を分離して確認

レンチには「どの姿勢の座標軸で成分を表現するか」と「どの点まわりのモーメントか」の二つがある。以下を別々に確定する。

- FT300-S raw wrench がどの frame axes で表現されるか。
- raw torque がどの原点まわりか。
- ドライバ／ROS node が `tf2`, adjoint, `pin.Force`, 独自式などで wrench shift をしているか。
- `ft300s_measurement` が単なる座標名なのか、実際に torque reference point を移しているのか。
- wrench shift が必要な場合、規約に沿って

\[
\tau_{B}=\tau_{A}+r_{BA}\times f
\]

が正しい符号で適用されるか。

### D. 2F-85 公称値の変換

Robotiq 公式一般仕様（Wrist Camera なし、coupling included）：

- mass: 921 g
- center of mass: `[0, 0, 60]` mm
- TCP: `[0, 0, 174]` mm

この 60 mm の基準面と URDF の \(G\) が一致するか確認する。一致する場合、measurement frame で使う重心は剛体変換により求める。

平行・同軸で回転がない簡単な場合は、

\[
c_{g,z}^{M}=({}^{M}p_G)_z+0.060
\]

であり、一次モーメントは

\[
h_{g,z}^{M}=0.921\,c_{g,z}^{M}
\]

となる。一般の場合は3次元の回転と並進を適用すること。

### E. 再計算と受入判定

- 現行値 `h_g=[0,0,0.05526] kg m` をそのまま引いた結果と比較する。
- 修正後グリッパパラメータで、gripper-only データが object mass/h に近いゼロを返すか確認する。
- 同じ修正を hammer データへ適用し、object-only の `m`, `h_z`, `c_z=h_z/m` を報告する。
- 期待されるハンマー値は mass 約 0.5–0.6 kg、`c_z` 約 +0.16–+0.18 m。
- フレーム修正だけでは説明できない場合、その残差を kg m と mm の両方で報告する。

## Session Decisions

- レンチ順序は `[Fx, Fy, Fz, Tx, Ty, Tz]` である。
- 16パラメータ推定は10慣性パラメータ＋6定数レンチバイアスで、バイアスブロックは `tile(I6, (N,1))`。配置ミスは確認されていない。
- `pipeline.py` は UR の関節速度を `np.gradient(vel, times)` で中央差分相当して関節加速度を作り、ゼロ位相 Butterworth LPF を適用する。
- Pinocchioでは `getFrameClassicalAcceleration(..., LOCAL)` を使い、`gravity_local = R.T @ gravity` を加えて proper acceleration を作っている。単純な重力欠落や classical/proper の取り違えは現時点で主因ではない。
- 力・トルク行の重み付けは、変換後データへのOLS、元の単位ではWLSである。実装上 OLS+bias に適用可能であり、今回の主要な質量問題の説明ではない。
- FT300-Sファームウェアの無負荷キャリブレーション問題はユーザーによれば解決済みで、主因候補から外す。
- `excitation_result_2026-07-17_07-52-16` はハンマーなし（グリッパのみ）データとみなす。
- `hammer-07-17-#2` がハンマーありデータで、保存済み object-only 結果をさらにグリッパ差し引きしてはならない。
- 質量 `0.921 kg` はユーザー確認済みで正しい。疑うべき中心はグリッパ `c_z=60 mm` の基準原点／measurement frameへの変換である。
- Robotiq公式図面ではFT300-Sの工具接触面は緑色の環状面。中央凹部の底は工具接触面ではない。
- 公式寸法は robot flange から tool flange/TCPまで37.5 mm、overall 41.5 mm。見た目の段差だけなら4 mmであり、観測された約12.2 mmを単独では説明しない。

## Constraints and Blockers

- 実機に使った ROS コンテナと robot description は、このデスクトップ側エージェントから直接確認できない。ROSコンテナ内エージェントが調査する必要がある。
- GitHub上の `omron-sinicx/osx_inertia_identification` はprivate。対象branchは `feat/per-lap-recording`。
- 公式マニュアルの図だけでは raw wrench の「モーメント基準点」を断定しにくい。URDFフレームだけでなく、FTドライバ／変換コードも確認すること。
- Robotiq仕様値はapproximateで、世代差がある。旧版では2F-85が約900 g/57 mm、別版では925 g/58 mm、新しい一般仕様は921 g/60 mm。ただしユーザー実機では0.921 kgを正とする。
- グリッパの開閉状態や実機カップリング／アダプタの差も残るが、まず座標原点を確定する。

## Worker Topology

- Current desktop agent: データ解析、公式仕様調査、数値仮説の構築を担当。ROSコンテナには未接続。
- Next ROS-container agent: 実行時URDF/xacro、Pinocchio frame placement、FT driver wrench reference、グリッパ差し引きコードを調査し、再推定する。
- tmux-bridge: Not used / current agentからは未確認。
- Sub-agents: Not used。

## Skills Invoked

- compact-plus repository conventions: ユーザー指定により、10見出し構成を引き継ぎ資料へ転用した。compact自体は実行していない。
- Codex built-in skills: None。
- Slash commands: None。

## Editing Files

- この引き継ぎ資料として `ros_agent_handoff_ft300s_frame.md` を新規作成。
- 既存のコード、データ、設定ファイルは変更していない。
- 参考となるデスクトップ側モデル：
  - `scenes/common/sensors/ft300s.xml`
  - `scenes/common/robots/ur5e_ft300s_gripper.xml`
  - `notes/LOGS/log_model_builder.md`
- ただし上記MuJoCoモデルは実機Pinocchioモデルの根拠として採用しないこと。実機側URDFを優先する。

## Failed Attempts

- 最初に `excitation_result_2026-07-17_07-52-16` をハンマーありとして扱い、nominal gripperを差し引いたため負のobject massになった。ユーザー確認によりこれはgripper-onlyデータと修正した。
- 初期再計算で行重み付けを省略したため保存済み推定値と一致しなかった。実装と同じ重みを適用すると約1e-14で一致した。
- wrench全体の符号反転だけでは物理的な推定値にならず、根本解決ではない。
- force-only推定はmassには比較的有用だが `h_z` が不合理。torque-only推定では `h_z` が安定しており、今回の `c_z` は主にトルク情報で決まる。
- FT300-Sのドーナツ上面と中央凹部だけに注目すると、公式寸法上の差は約4 mmで、必要な約12.2 mm補正に不足する。
- デスクトップ側MuJoCoモデルには42.2 mmや `42.2-6.5=35.7 mm` の独自配置があるが、これは実機ROS/Pinocchioモデルと同一とは確認できない。

## Recovery Notes

### 再現済みの主要数値

#### Gripper-only: `results/excitation_result_2026-07-17_07-52-16/result.json`

- 467 frames
- stored weighted OLS+bias total:
  - mass `0.798648866 kg`
  - `h_z = 0.043233539 kg m`
  - bias `[0.1254, -0.7511, -7.3761, 0.01351, 0.04396, 0.00103]`
- nominal gripper:
  - mass `0.921 kg`
  - `h_z = 0.05526 kg m`
- torque-only gripper estimate:
  - `h_z = 0.04399617 kg m`
- 公称との差：

\[
0.05526-0.04399617=0.01126383\ \mathrm{kg\,m}
\]

これを0.921 kgで距離換算すると、

\[
0.01126383/0.921=0.01223\ \mathrm{m}=12.23\ \mathrm{mm}
\]

#### Hammer: `results/hammer-07-17-#2`

- 300 frames
- stored `ols_bias` object-only:
  - mass `0.613198887 kg`
  - `h_x=-0.00372584 kg m`
  - `h_y=-0.05758968 kg m`
  - `h_z=0.086749766 kg m`
  - `c_z=0.14147 m`
- torque-only `h_z=0.08750685 kg m`
- グリッパの上記不足分を戻すと、

\[
c_{z,corrected}
=\frac{0.086749766+0.01126383}{0.613198887}
\approx0.15984\ \mathrm{m}
\]

となり、期待範囲の下限約0.16 mにほぼ一致する。

### 重み付け・チャンネル別結果

- Gripper-only group weight `k=22.857`。
- Hammer group weight `k=8.685`。
- Gripper-only force-only+bias:
  - mass `0.89181 kg`
  - `h_z≈-0.295 kg m`（不合理）
  - force R² `[0.663, 0.806, 0.719]`
- Gripper-only torque-only:
  - `h_z≈0.043996 kg m`
  - torque R² `[0.774, 0.641, -1.089]`
- Hammer force-only:
  - mass `0.66626 kg`
  - `h_z≈-0.35377 kg m`（不合理）
- Hammer torque-only:
  - `h_z≈0.087507 kg m`
  - torque R² `[0.904, 0.856, 0.925]`

### 公式資料

- Robotiq 2F-85/2F-140 General Manual:
  `https://assets.robotiq.com/website-assets/support_documents/document/2F-85_2F-140_General_PDF_20210623.pdf`
- Robotiq FT300-S Instruction Manual:
  `https://assets.robotiq.com/website-assets/support_documents/document/FT300-S_Sensor_Manual_general_PDF_20210831.pdf`
- Copilot manual（同じFT300-S寸法図を含む）:
  `https://blog.robotiq.com/hubfs/support-files/Robotiq_Copilot_Instruction_Manual_20210831.pdf`

### 次のエージェントが最初に返すべき成果物

1. 実行時に使われる展開済みURDFのパスまたは保存ファイル。
2. `ft300s_measurement` を含むjoint/frame chainの抜粋。
3. `tool0 -> ft300s_measurement -> 2F85 mount` の数値変換（xyz, rotation, Z軸向き）。
4. raw wrench torqueの基準点を示すドライバ／コード上の根拠。
5. 公称2F-85パラメータをmeasurement frameへ移した正しい `m`, `h=[h_x,h_y,h_z]`。
6. その値で再計算したgripper-onlyおよびhammer object-only結果。
7. 約`0.0113 kg m`／`12.2 mm`差を説明できたか、説明できなければ残差と次候補。
