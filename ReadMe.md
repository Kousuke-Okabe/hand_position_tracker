# hand_position_tracker

MediaPipeを使用した手姿勢追従型ロボットアーム制御システム

論文:伊藤康介,"Aerial Manipulationのための映像ベースボディトラッキングによるリーダフォロワ制御",和歌山工業高等専門学校卒業研究論文,2026年

論文内で用いた単眼深度推定モデルによる奥行き情報の補完機能は研究室pcの性能(2026年当時)では不足だったため、深度推定機能関連をオミットし、奥行きを固定した状態でコミットしています。

~~This ReadMe.md was written by Claude Sonnet4.5.~~

## 📋 目次

- [概要](#概要)
- [システムアーキテクチャ](#システムアーキテクチャ)
- [必要要件](#必要要件)
- [インストール](#インストール)
- [使用方法](#使用方法)
- [コンポーネント詳細](#コンポーネント詳細)
- [トピックとメッセージ](#トピックとメッセージ)
- [パラメータ設定](#パラメータ設定)
- [トラブルシューティング](#トラブルシューティング)
- [開発者向け情報](#開発者向け情報)

---

## 概要

このシステムは、Webカメラで撮影した人間の手の動きをリアルタイムで追従するロボットアーム制御システムです。MediaPipeによる高精度な手姿勢認識と、MoveIt Servoによる滑らかなロボット制御を組み合わせることで、直感的なテレオペレーションを実現します。

### 主な機能

- **リアルタイム手姿勢検出**: MediaPipeを使用した右手の3D位置・姿勢の追跡
- **手の開閉検出**: 高精度なグリッパー制御のための手の開閉状態判定
- **セーフティモード**: 緊急停止・再開機能による安全な操作
- **平面プランニング**: 特定のZ平面上での動作制約
- **座標変換**: ロボット座標系への変換と姿勢の補正制御

### 対応ロボット

- UFACTORY xArm6 / xArm7
- その他のMoveIt Servo対応ロボット（設定調整が必要）

---

## システムアーキテクチャ

本システムは4つの主要コンポーネントで構成されています：

```
┌───────┐
│  Webカメラ   │
└────┬──┘
          │ 映像
          ▼
┌──────────────────┐
│  mp_hand_pose_node                 │
│  (hand_pose_tracker)               │
│  - MediaPipe手姿勢検出             │
│  - 3D座標計算                      │
│  - 手の開閉判定                    │
└──┬──────────┬────┘
      │                    │
      │ target_pose        │ hand_control
      │ (Pose)             │ (MoveHand)
      ▼                    ▼
┌──────────┐  ┌──────────┐
│ servo_transformer  │  │ hand_control_node  │
│ (座標変換)         │  │ (グリッパー制御)   │
└──┬───────┘  └──┬───────┘
      │                        │
      │ delta_twist_cmds       │ Dynamixel
      │ (TwistStamped)         │ 通信
      ▼                        ▼
┌──────────┐  ┌─────────┐
│ xarm_moveit_servo  │  │ Dynamixelサーボ  │
│ (アーム制御)       │  │ (グリッパー)     │
└──┬───────┘  └─────────┘
      │
      ▼
┌─────────┐
│   xArm Robot     │
└─────────┘
```

### データフロー

1. **映像取得**: Webカメラから映像を取得
2. **手姿勢検出**: MediaPipeで手の3D位置と開閉状態を検出
3. **座標変換**: ロボット座標系への変換と姿勢制御
4. **速度指令生成**: 比例制御による速度指令の計算
5. **ロボット制御**: MoveIt Servoによる滑らかなアーム動作
6. **グリッパー制御**: Dynamixelサーボによる開閉動作

---

## 必要要件

### ハードウェア

- **ロボットアーム**: UFACTORY xArm6 または xArm7
- **グリッパー**: Dynamixelサーボ対応グリッパー（オプション）
- **Webカメラ**: USB接続カメラ（解像度: 640x480以上推奨）
- **PC**: Ubuntu 22.04、メモリ8GB以上推奨

### ソフトウェア

- **OS**: Ubuntu 22.04 LTS
- **ROS**: ROS2 Humble
- **Python**: 3.10以上
- **OpenCV**: 4.5以上
- **MediaPipe**: 0.10以上

### ROS2パッケージ依存関係

```bash
https://github.com/xArm-Developer/xarm_ros2.git
    # xArm関連
    xarm_moveit_servo
    xarm_api
    xarm_description

    # MoveIt2
    moveit_ros_planning
    moveit_servo

# その他
tf2_ros
geometry_msgs
std_msgs
```

### Pythonパッケージ依存関係

```bash
mediapipe
opencv-python
numpy
```

---

## インストール

### 1. ROS2ワークスペースの準備

```bash
# ワークスペースの作成
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# 本リポジトリのクローン
git clone <repository_url>

# xArm関連パッケージのクローン（まだの場合）
git clone https://github.com/xArm-Developer/xarm_ros2.git

# グリッパ開閉制御用カスタムメッセージのクローン（まだの場合）
git clone https://github.com/OKB-lab/openmanipulator_hand.git
```

### 2. Pythonパッケージのインストール

```bash
pip3 install mediapipe opencv-python numpy
```

### 3. カスタムメッセージのビルド

```bash
cd ~/ros2_ws
colcon build --packages-select hand_control_interfaces
source install/setup.bash
```

### 4. 全パッケージのビルド

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

### 5. 環境変数の設定

`.bashrc`に以下を追加：

```bash
source ~/ros2_ws/install/setup.bash
```

---

## 使用方法

### クイックスタート

最も簡単な起動方法は統合ランチファイルを使用することです：

```bash
#実機用
ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py 

#アームのパラメーター指定
ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py robot_ip:=192.168.1.203 dof:=6

#シミュレーターのみ
ros2 launch hand_pose_tracker hand_leader_follower_control_fake.launch.py 

#うまくいかないとき:
#
#   内蔵カメラが認識されない: 
#       研究室ノートpc(msi製)の場合
#       Fn + F6でwebカメラのオンオフ(F6のLEDが点灯していればON)
#
#   ポートが開けませんエラー: 
#       sudo chmod 666 /dev/ttyUSB0
#
#   fake版が動かない: 
#       初期姿勢から動かそうとすると、衝突判定でservoのプランニングがブロックされるため。
#       ros2 run xarm_moveit_servo xarm_keyboard_input 
#       の実行後、5キーを押して関節角度を変えてからやってみてください。
```

### 個別起動（デバッグ時）

各コンポーネントを個別に起動する場合：

```bash
# ターミナル1: xArm MoveIt Servo
ros2 launch xarm_moveit_servo xarm_moveit_servo_realmove.launch.py robot_ip:=192.168.1.203 dof:=6

# ターミナル2: 手姿勢検出ノード
ros2 run hand_pose_tracker mp_hand_pose_node

# ターミナル3: グリッパー制御ノード（オプション）
ros2 run hand_control_node hand_control_node

# ターミナル4: 座標変換ノード
ros2 run xarm_position_tracker servo_transformer
```

### パラメータ付き起動

```bash
# カスタムパラメータで起動
ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py \
    robot_ip:=192.168.1.203 \
    dof:=6 \
    plane_planning_x:=0.4 \　　#奥行きのx座標固定値
    coordinate_y_flip:=True \　#y軸(左右)反転の有無
    z_min:=3.0 \               #z軸(縦)の可動範囲最小値:床への接触防止用、たまに貫通するので注意
    camera_device:=0 \
    publish_rate:=60.0 \
    dynamixel_id:=1
```

### 操作方法

#### カメラビューの操作

システム起動後、カメラビューが表示されます：

- **Space キー**: セーフティモード有効化（トピック送信停止）
- **S キー**: セーフティモード解除（トピック送信再開）
- **ESC キー**: プログラム終了

#### セーフティモード

安全な操作のため、以下の手順で使用してください：

1. システム起動直後は**セーフティモード**が有効
2. ロボットとの衝突を確認
3. **S キー**でセーフティモード解除
4. 手を動かしてロボットを制御
5. 緊急時は**Space キー**で即座に停止

---

## コンポーネント詳細

### 1. mp_hand_pose_node

**パッケージ**: `hand_pose_tracker`  
**実行ファイル**: `mp_hand_pose_node`

#### 機能

- MediaPipe PoseモデルとHandsモデルを使用した右手の検出
- world_landmark座標系での手首位置の計算
- 手の開閉状態の高精度判定
- リアルタイム映像表示と情報オーバーレイ

#### 出力トピック

- `/target_pose` (geometry_msgs/Pose): 目標手首位置
- `/hand_control` (hand_control_interfaces/MoveHand): 手の開閉指令

#### 主要パラメータ

| パラメータ | デフォルト | 説明 |
|-----------|-----------|------|
| camera_device | 0 | カメラデバイス番号 |
| publish_rate | 60.0 | 公開レート (Hz) |
| hand_open_threshold | 0.4 | 手の開閉判定閾値 |
| plane_planning_x | 0.3 | 平面プランニングX座標 (m) |
| coordinate_y_flip | True | Y座標反転の有効化 |
| threshold_close_to_open | 0.1 | 閉→開の判定閾値 |
| threshold_open_to_close | 0.45 | 開→閉の判定閾値 |
| min_state_duration | 0.15 | 状態変化の最小持続時間 (秒) |

### 2. servo_transformer

**パッケージ**: `xarm_position_tracker`  
**実行ファイル**: `servo_transformer`

#### 機能

- ロボット座標系への座標変換
- 固定姿勢制御（エンドエフェクタを地面に対して垂直に維持）
- 比例制御による速度指令の計算
- TF2を使用した現在位置の取得

#### 入力トピック

- `/target_pose` (geometry_msgs/Pose): 目標位置

#### 出力トピック

- `/servo_server/delta_twist_cmds` (geometry_msgs/TwistStamped): 速度指令

#### 制御パラメータ

```python
K_linear = 3.0          # 並進速度の比例ゲイン
K_angular = 3.0         # 角速度の比例ゲイン
max_linear_vel = 3.0    # 最大並進速度 [m/s]
max_angular_vel = 1.5   # 最大角速度 [rad/s]
position_tolerance = 0.0025   # 位置到達判定閾値 [m]
orientation_tolerance = 0.05  # 姿勢到達判定閾値 [rad]
```

#### 固定姿勢

エンドエフェクタを常に地面に対して垂直（下向き）に保つため、以下の姿勢を維持：

```python
# Roll=180°, Pitch=0°, Yaw=0°
fixed_orientation = euler_to_quaternion(math.pi, 0, 0)
```

### 3. hand_control_node

**パッケージ**: `hand_control_node`  
**実行ファイル**: `hand_control_node`

#### 機能

- Dynamixelサーボの制御
- グリッパーの開閉動作
- 手の開閉状態に応じた指令実行

#### 入力トピック

- `/hand_control` (hand_control_interfaces/MoveHand): 開閉指令

#### メッセージフォーマット

```
uint8 id      # DynamixelサーボID
uint8 state   # 'O' (79) = Open, 'C' (67) = Close
```

### 4. xarm_moveit_servo

**パッケージ**: `xarm_moveit_servo`  
**ランチファイル**: `xarm_moveit_servo_realmove.launch.py`

#### 機能

- MoveIt Servoによるリアルタイム制御
- 速度指令からの軌道生成
- 衝突回避と動作制約の適用
- ロボットとの通信とコマンド送信

---

## トピックとメッセージ

### トピック一覧

| トピック名 | メッセージ型 | 方向 | 説明 |
|-----------|------------|------|------|
| `/target_pose` | geometry_msgs/Pose | mp_hand_pose_node → servo_transformer | 目標手首位置 |
| `/hand_control` | hand_control_interfaces/MoveHand | mp_hand_pose_node → hand_control_node | グリッパー開閉指令 |
| `/servo_server/delta_twist_cmds` | geometry_msgs/TwistStamped | servo_transformer → xarm_moveit_servo | 速度指令 |

### カスタムメッセージ定義

#### MoveHand.msg

```msg
uint8 id      # DynamixelサーボのID
uint8 state   # 状態: 'O' (79) = Open, 'C' (67) = Close
```

---

## パラメータ設定

### 統合ランチファイルのパラメータ

`hand_leader_follower_control_realmove.launch.py`で設定可能なパラメータ：

```bash
# ロボット設定
robot_ip:=192.168.1.203    # ロボットIPアドレス
dof:=6                     # 自由度 (6 or 7)

# 手姿勢検出設定
camera_device:=0           # カメラデバイス番号
publish_rate:=60.0         # 公開レート (Hz)
dynamixel_id:=1           # DynamixelサーボID

# 座標変換設定
plane_planning_x:=0.3      # 平面プランニングX座標 (m)
coordinate_y_flip:=True    # Y座標反転
```

### パラメータの調整方法

#### 1. 手の開閉感度の調整

`mp_hand_pose_node.py`内：

```python
# より敏感にする場合（小さい値）
self.declare_parameter('threshold_close_to_open', 0.05)
self.declare_parameter('threshold_open_to_close', 0.35)

# より鈍感にする場合（大きい値）
self.declare_parameter('threshold_close_to_open', 0.15)
self.declare_parameter('threshold_open_to_close', 0.55)
```

#### 2. ロボット速度の調整

`servo_transformer.py`内：

```python
# より速く動作させる場合
K_linear = 4.0
max_linear_vel = 4.0

# よりゆっくり動作させる場合
K_linear = 2.0
max_linear_vel = 2.0
```

#### 3. 作業平面の調整

ロボットの作業範囲に応じて調整：

```bash
# X=0.4mの平面で作業する場合
plane_planning_x:=0.4

# X=0.25mの平面で作業する場合（より手前）
plane_planning_x:=0.25
```

---

## トラブルシューティング

### よくある問題と解決策

#### 1. カメラが認識されない

**症状**: `フレーム取得に失敗しました`のエラーメッセージ

**解決策**:
```bash
# 接続されているカメラデバイスを確認
ls /dev/video*

# カメラデバイス番号を変更して起動
ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py camera_device:=2
```

#### 2. ロボットが動かない

**症状**: トピックは公開されているが、ロボットが応答しない

**チェック項目**:
1. セーフティモードが有効になっていないか確認（Sキーで解除）
2. ロボットのIPアドレスが正しいか確認
3. ロボットの電源とネットワーク接続を確認
4. ロボットがエラー状態でないか確認

```bash
# トピックが公開されているか確認
ros2 topic echo /servo_server/delta_twist_cmds

# TF変換が正しく行われているか確認
ros2 run tf2_ros tf2_echo link_base link_eef
```

#### 3. 手の検出が不安定

**症状**: 手が頻繁に見失われる、検出が遅い

**解決策**:
- 照明条件を改善（明るい環境、均一な照明）
- カメラの位置を調整（手全体が映るように）
- 背景をシンプルにする（単色の背景を推奨）
- カメラの解像度を上げる

#### 4. グリッパーが動作しない

**症状**: 手の開閉は検出されているが、グリッパーが反応しない

**チェック項目**:
```bash
# hand_control_nodeが起動しているか確認
ros2 node list | grep hand_control

# トピックが公開されているか確認
ros2 topic echo /hand_control

# Dynamixelの接続を確認
# （hand_control_nodeの実装に依存）
```

#### 5. 座標がおかしい

**症状**: ロボットが意図しない方向に動く

**解決策**:
```bash
# Y座標反転を切り替える
coordinate_y_flip:=False

# 平面プランニングのX座標を調整
plane_planning_x:=0.35
```

#### 6. 動作が遅い・カクカクする

**症状**: ロボットの動きが滑らかでない

**解決策**:
```python
# publish_rateを上げる
publish_rate:=90.0

# servo_transformer.pyの速度ゲインを調整
K_linear = 3.5  # より速く応答
```

### デバッグ用コマンド

```bash
# 全ノードの確認
ros2 node list

# トピックの確認
ros2 topic list

# トピックの詳細表示
ros2 topic info /target_pose

# メッセージの内容確認
ros2 topic echo /target_pose

# TFツリーの表示
ros2 run tf2_tools view_frames

# ログレベルの変更（詳細なログ出力）
ros2 run hand_pose_tracker mp_hand_pose_node --ros-args --log-level debug
```

---

## 開発者向け情報

### プロジェクト構造

```
.
├── hand_pose_tracker
│   ├── hand_pose_tracker
│   │   ├── mp_hand_pose_node.py    # メインノード
│   │   ├── pose_calculator.py      # 姿勢計算
│   │   ├── video_processor.py      # 映像処理
│   │   ├── visualizer.py           # 可視化
│   │   └── config.py               # 設定
│   ├── launch
│   │   ├── hand_leader_follower_control.launch.py
│   │   └── hand_leader_follower_control_fake.launch.py
│   ├── models
│   │   ├── hand_landmarker_float16.task
│   │   └── pose_landmarker_heavy_float16.task
│   ├── package.xml
│   └── setup.py
└── xarm_position_tracker
    ├── package.xml
    ├── setup.py
    └── xarm_position_tracker
        └── servo_transformer.py　　　#速度指令に変換
```

### コードの拡張

#### 新しい手のジェスチャーを追加

`video_processor.py`の`calculate_hand_openness`メソッドを拡張：

```python
def calculate_hand_openness(self, hand_landmarks, threshold=0.4):
    # 既存の開閉判定に加えて、新しいジェスチャーを追加
    
    # 例: ピンチジェスチャーの検出
    thumb_tip = hand_landmarks.landmark[4]
    index_tip = hand_landmarks.landmark[8]
    distance = self._calculate_distance(thumb_tip, index_tip)
    
    if distance < 0.05:
        return "P", 1.0  # Pinch
    
    # 既存の処理...
```

#### カスタム座標変換の追加

`servo_transformer.py`の`calc_cmd_vel`メソッドを修正：

```python
def calc_cmd_vel(self, target_pose, eef_pose):
    # カスタムの座標変換を追加
    # 例: 球面座標系での制御
    
    # 位置誤差の計算
    position_error = self._cartesian_to_spherical(
        target_pose.position, 
        eef_pose.position
    )
    
    # 以降の処理...
```

#### 新しいロボットへの対応

1. **MoveIt設定の作成**: 新しいロボット用のMoveIt設定を準備
2. **ランチファイルの修正**: `hand_leader_follower_control_realmove.launch.py`内のロボット起動部分を変更
3. **座標系の調整**: `servo_transformer.py`のframe名を新しいロボットに合わせる

```python
# servo_transformer.py内
from_frame = 'your_robot_base_link'  # ロボットのベースフレーム
to_frame = 'your_robot_eef_link'     # エンドエフェクタフレーム
```

### テスト

#### 単体テスト

```bash
# 手姿勢検出のテスト
ros2 run hand_pose_tracker mp_hand_pose_node

# 座標変換のテスト
ros2 run xarm_position_tracker servo_transformer

# 手動でテストトピックを公開
ros2 topic pub /target_pose geometry_msgs/Pose "{position: {x: 0.3, y: 0.0, z: 0.3}}"
```

#### 統合テスト

```bash
# 全システムの起動
ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py

# 別ターミナルでトピックの監視
ros2 topic echo /target_pose
ros2 topic echo /hand_control
ros2 topic echo /servo_server/delta_twist_cmds
```
---
### コーディング規約

- **Python**: PEP 8に準拠
- **C++**: Google C++ Style Guideに準拠
- **コメント**: 日本語または英語で記述
- **ノード名**: snake_caseを使用
- **トピック名**: `/`で始まるグローバル名を使用

---

## 謝辞
- 本プロジェクトの進捗管理、アドバイザーをしてくださった岡部弘佑准教授
- [MediaPipe](https://google.github.io/mediapipe/) - Googleによる機械学習フレームワーク
- [MoveIt2](https://moveit.ros.org/) - ROS2モーションプランニングフレームワーク
- [UFACTORY](https://www.ufactory.cc/) - xArmロボットアーム


---

**最終更新**: 2025年2月