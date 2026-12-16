# ros2_mpu6050_driver

English: [../README.md](../README.md)

Raspberry Pi から I2C 経由で MPU6050 IMU センサー（加速度計とジャイロスコープ）を使用するための ROS 2 ドライバーです。

自己位置推定と ROS 2 によるバランス制御の開発目標および検証マイルストーンは、[開発ロードマップ](../ROADMAP.md)を参照してください。

自己位置推定や ROS 2 のバランス制御の性能を評価する前に、対象のロボットと合格基準を[ハードウェア検証シート](hardware_validation.md)に記録してください。

CI は GitHub ホストの ARM64 ランナーで実行します。[CI の検証](ci_runner.md)を参照してください。

## 動作確認環境

| コンポーネント | バージョン |
|---|---|
| Raspberry Pi | 3B+, 4 |
| Ubuntu | 22.04 |
| ROS 2 | Humble |

## 前提条件

### WiringPi

ドライバーは I2C の初期化で返された各ハンドルを所有し、起動処理に失敗したとき、またはノードを破棄するときに一度だけ閉じます。カスタムバックエンドは `II2CInterface::close` をオーバーライドできます。デフォルトでは何もせず、ハンドルを所有しないバックエンドとの互換性を維持します。注入したバックエンドは借用されるため、ノードより長く存続する必要があります。ドライバーを executor に組み込む場合は、ノードやバックエンドを破棄する前に、コールバックを停止して終了を待ち、ノードを取り除いてください。タイマーのキャンセルは以降のコールバックを防ぎますが、実行中のコールバックの完了は待ちません。単体の実行ファイルはシャットダウンまでノードを spin し、その後ノードを破棄します。

Ubuntu 22.04 では WiringPi を apt で入手できないため、ソースからビルドします。

```sh
git clone https://github.com/WiringPi/WiringPi.git
cd WiringPi
./build
```

インストールを確認します。

```sh
gpio -v
```

### I2C の有効化

Ubuntu 22.04 では `raspi-config` が使えないため、起動設定を直接編集して I2C を有効にします。

```sh
sudo nano /boot/firmware/config.txt
```

次の行を追加します。

```
dtparam=i2c_arm=on
```

再起動します。

```sh
sudo reboot
```

i2c-tools をインストールし、コマンドのたびに `sudo` を使わずに済むよう、ユーザーを `i2c` グループに追加します。

```sh
sudo apt install i2c-tools
sudo usermod -aG i2c $USER
# Log out and back in for the group change to take effect
```

MPU6050 が検出されることを確認します（デフォルトアドレスは `0x68`）。

```sh
i2cdetect -y 1
```

## インストール

```sh
# Create a ROS2 workspace (skip if you already have one)
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Clone this repository
git clone https://github.com/1222-takeshi/ros2-mpu6050-driver.git

# Install dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# Build
colcon build --symlink-install

# Source the workspace
source install/setup.bash
```

## 使用方法

```sh
ros2 launch imu_driver mpu6050_driver.launch.xml
```

配信レートは `publish_rate_hz` パラメーターで設定します。デフォルトは `100.0` Hz です。

上書きする例です。

```sh
ros2 launch imu_driver mpu6050_driver.launch.xml publish_rate_hz:=200.0
```

`frame_id` のデフォルトは `imu` で、`output` と `roll_pitch` の両方に適用されます。ロボットの TF ツリーが別のセンサーフレームを使う場合は上書きしてください。

```sh
ros2 launch imu_driver mpu6050_driver.launch.xml frame_id:=imu_link
```

`publisher_qos` は `output` と `roll_pitch` の QoS を起動時に選択します（変更には再起動が必要）。デフォルトの `reliable` は従来の動作（`RELIABLE`、`KEEP_LAST` depth 10、`VOLATILE`）です。`sensor_data` を指定すると `rclcpp::SensorDataQoS()`（`BEST_EFFORT`、`KEEP_LAST` depth 5、`VOLATILE`）になります。`RELIABLE` の購読側は `sensor_data` の配信側とマッチしないため、購読側は `rclcpp::SensorDataQoS()`（C++）、`qos_profile_sensor_data`（`rclpy`）、`--qos-profile sensor_data`（`ros2 topic echo/hz`）を使用してください。`/diagnostics` は変更されません。実機での比較結果は未記録のため、デフォルトは `reliable` のままです。

```sh
ros2 launch imu_driver mpu6050_driver.launch.xml publisher_qos:=sensor_data
```

ドライバーは `output` を相対トピック名として配信します。標準の launch ファイルではデフォルトで `/imu/data_raw` にリマップします。実行ファイルを直接起動する場合は、ノードの名前空間または明示的なリマップで最終的なトピック名を選択します。`roll_pitch` も相対トピック名で、デフォルトの名前空間では通常 `/roll_pitch` になります。

### 配信トピック

| パブリッシャー名 | 標準 launch のトピック | 型 | 説明 |
|---|---|---|---|
| `output` | `/imu/data_raw` | `sensor_msgs/Imu` | ROS の SI 単位を使う IMU データ（角速度は `rad/s`、並進加速度は `m/s^2`） |
| `roll_pitch` | `/roll_pitch` | `geometry_msgs/Vector3Stamped` | 度単位のロール角とピッチ角（`x=roll`、`y=pitch`、`z=0`） |
| `/diagnostics` | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | ROS 診断ツール向けのドライバーの健全性情報 |

### IMU の単位

`output` トピックの単位は `sensor_msgs/Imu` の標準に従います。

| フィールド | 単位 |
|---|---|
| `angular_velocity` | `rad/s` |
| `angular_velocity_covariance` | `(rad/s)^2` |
| `linear_acceleration` | `m/s^2` |
| `linear_acceleration_covariance` | `(m/s^2)^2` |

MPU6050 は内部でジャイロの範囲を ±250 deg/s、加速度計の範囲を ±2g に設定します。ドライバーはセンサーの生の値を単位換算してから `sensor_msgs/Imu` を配信します。

`output` が deg/s と g を配信していた旧版を使用していた場合は、二重変換を避けるため、後段の単位変換アダプターを外すか、`gyro_in_degrees` や `accel_in_g` などの変換を無効にしてください。

ドライバーは `output` トピックで姿勢を推定しないため、`orientation_covariance[0]` は常に `-1.0` です。

### 診断

ドライバーは 2 つの診断ステータスを配信します。

| ステータス | OK | WARN | ERROR |
|---|---|---|---|
| `Hardware Status` | I2C が初期化済みで、温度が正常かつ全軸が有効 | チップ温度が 70°C を超える、または 1 軸以上がスタンバイ状態 | I2C が未初期化、I2C レジスターの読み取りに失敗、またはチップ温度が 85°C を超える |
| `Data Status` | IMU サンプルが新しく、範囲内で、所定の間隔で取得されている | サンプルが未配信、最新サンプルが古い、無効なサンプルが棄却された、またはサンプル間隔のジッターが大きい | I2C が未初期化、または最新サンプルの読み取りに失敗 |

診断は次のコマンドで確認できます。

```sh
ros2 topic echo /diagnostics
```

`Data Status` には実行時のタイミングを観測するフィールドがあります。

| フィールド | 意味 |
|---|---|
| `Configured publish_rate_hz` | 無効値をデフォルトに置き換えた後の要求配信レート |
| `Effective publish_rate_hz` | ミリ秒単位のタイマー分解能に合わせて制限した後の実効配信レート |
| `Expected sample interval sec` | 配信レートを制限した後の実効タイマー間隔 |
| `Latest sample interval sec` | 直近 2 件の配信済み IMU サンプルの時間間隔 |
| `Latest sample interval error sec` | 最新間隔と期待間隔の差の絶対値 |
| `Max sample interval error sec` | ノード起動以来に観測された最大の間隔誤差 |
| `Sample interval tolerance sec` | 間隔誤差の警告しきい値 |

実機上でタイミングを確認するには、想定されるロボットの負荷でノードを動かし、`/diagnostics` の `Latest sample interval error sec` と `Max sample interval error sec` を監視してください。

### 無効サンプルと復帰

SI 単位への変換とバイアス補正後、全軸の加速度は有限で既定の有効範囲 ±2.5g 以内、全軸の角速度は ±260 deg/s 以内である必要があります（比較には `m/s^2` と `rad/s` を使用）。境界値を含みます。

無効なサンプルは `output` と `roll_pitch` の両方から除外され、過去のサンプルの再配信も行いません。`Data Status` は `Invalid IMU sample rejected` とともに WARN を報告します。`Rejected invalid samples` は、起動後に読み取りに成功したものの棄却されたサンプルの数です。I2C 読み取り失敗は個別に ERROR として報告され、このカウンターには加算されません。

`Published samples`、最終配信タイムスタンプ、間隔フィールドは有効なサンプルでのみ更新されます。そのため、棄却が続く間は `Latest sample age sec` が増え続け、最初の有効な配信まではこのフィールドは存在しません。次の有効サンプルで直ちに配信を再開します。その間隔には欠測期間が含まれるため、次の通常間隔のサンプルまでジッターが WARN のままになることがあります。棄却カウンターは復帰後も保持されます。

利用側は欠測や古いデータを検出し、独自の停止・復帰方針を適用する必要があります。配信を止めるだけではロボットコントローラーは停止しません。

### 廃止した単体サンプル

旧 `src/mpu6050_sample.py` は #55 で廃止されました。ROS パッケージからインストールも使用もされず、インポート時に I2C を開き、ROS ドライバーの SI 出力とは別に deg/s と g を使うレジスター処理と単位変換を行っていました。ハードウェアを読み取る実装を二重に保守すると、計測値の仕様が曖昧になります。ROS ドライバーと、後述するキャリブレーション・診断手順を使用してください。

```sh
ros2 launch imu_driver mpu6050_driver.launch.xml
ros2 topic echo /imu/data_raw
```

これは旧来のバス直接読み取りサンプルに代わるものです。ROS の `roll_pitch` は、文書化されている運動時の制約を持つ、加速度計のみを使用した独立の診断で、値は度単位です。

### パラメーター

以下の 7 つのドライバーパラメーターは**起動時のみ**設定できます。launch 時の上書きには対応しますが、実行時の変更（アトミック更新を含む `ros2 param set`）は拒否されます。新しい設定の適用にはノードを再起動してください。ハードウェア診断に `Parameter lifecycle` が表示されます。既存の起動時検証とフォールバックの挙動、および実効配信レートの診断は従来どおりです。起動時に指定された無効値が、フォールバックで使われる値と異なることがあります。正の配信レートでも、ミリ秒単位のタイマー周期を安全に表現できない場合は、タイマーを構築する前にデフォルトに戻ります。

| パラメーター | 型 | デフォルト | 説明 |
|---|---|---|---|
| `publish_rate_hz` | double | `100.0` | IMU の配信レート（Hz） |
| `frame_id` | string | `imu` | `output` と `roll_pitch` の両メッセージのヘッダーに設定するフレーム ID |
| `publisher_qos` | string | `reliable` | `output` と `roll_pitch` の QoS プリセット。`reliable` または `sensor_data`。無効な値はエラーログを出して `reliable` にフォールバック |
| `angular_velocity_bias` | double[3] | `[0.0, 0.0, 0.0]` | `angular_velocity` から差し引くジャイロの静的バイアス（`rad/s`） |
| `linear_acceleration_bias` | double[3] | `[0.0, 0.0, 0.0]` | `linear_acceleration` から差し引く加速度計の静的バイアス（`m/s^2`） |
| `angular_velocity_covariance` | double[9] | `[0.0, ...]` | `angular_velocity` の行優先共分散。全要素が 0 なら不明 |
| `linear_acceleration_covariance` | double[9] | `[0.0, ...]` | `linear_acceleration` の行優先共分散。全要素が 0 なら不明 |

バイアスはセンサーの生の値をスケーリングして SI 単位に変換した後に適用します。

```text
published_value = scaled_sensor_value - configured_bias
```

補正済みの加速度サンプルは `roll_pitch` トピックにも使用されます。

静止時のバイアスの初期推定手順です。

1. IMU を通常の取り付け姿勢に置き、静止させます。
2. 起動後、`output` トピックのサンプルを短時間記録します。
3. 各軸の平均角速度を `angular_velocity_bias` に設定します。
4. 並進加速度は、測定平均値から取り付け姿勢に対応する期待重力ベクトルを差し引き、残差を `linear_acceleration_bias` に設定します。
5. すべての値は ROS の SI 単位（`rad/s` と `m/s^2`）で扱います。

この補正は静的なものです。センサー、取り付け、動作環境を変更したら、オフセットを再推定してください。

共分散パラメーターは `sensor_msgs/Imu` の 3×3 の行優先配列に直接対応します。対角成分のみを設定する場合は、非対角成分を `0.0` にします。

```sh
ros2 launch imu_driver mpu6050_driver.launch.xml \
  angular_velocity_covariance:="[0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0004]" \
  linear_acceleration_covariance:="[0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.04]"
```

EKF やフィルターに組み込む場合、例の値を計測値、データシートに基づく仮定、またはキャリブレーション手順から得た値に置き換えてください。デフォルトの全要素 0 は、共分散が不明であることを示す ROS の規約に従ったもので、推定器用に調整した値ではありません。

### 推定器の設定

後段の推定器や姿勢フィルターへの入力には、未フィルタリングの `output` ストリームを使います。付属の launch ファイルでは、デフォルトで `output` が `/imu/data_raw` にリマップされます。ドライバーは角速度と並進加速度を ROS の SI 単位で配信し、姿勢推定は行いません。利用側は `orientation_covariance[0] = -1.0` を、未フィルタリングのストリームでは姿勢を利用できないことを示す値として扱う必要があります。

推奨設定手順です。

1. `i2cdetect -y 1` で MPU6050 が I2C に現れることを確認します。
2. ドライバーを起動し、`/imu/data_raw` が `sensor_msgs/Imu` を配信することを確認します。
3. 通常負荷で `/diagnostics` の `Hardware Status` と `Data Status` が OK になることを確認します。
4. IMU を静止させて静的バイアスを推定し、設定します。
5. 計測した分散やデータシートに基づく仮定をもとに共分散を設定します。
6. ロボットが通常の処理を実行している状態で `/diagnostics` のタイミング項目を再確認します。
7. 後段のフィルターまたは推定器に `/imu/data_raw` を入力します。

#### キャリブレーション手順

IMU をロボットの通常の姿勢で取り付けた状態でキャリブレーションします。

1. 安定した面の上でロボットを静止させます。
2. ドライバーを起動し、起動時の過渡変動が収まるまで待ちます。
3. `/imu/data_raw` のサンプルを短時間記録します。
4. 各軸の `angular_velocity` の平均を求め、`angular_velocity_bias` に設定します。
5. `linear_acceleration` の平均を求め、取り付け姿勢に対応する期待重力ベクトルを差し引き、残差を `linear_acceleration_bias` に設定します。
6. そのバイアス値でドライバーを再起動し、静止時の角速度が 0 に近く、加速度が期待重力ベクトルに近いことを確認します。

静的バイアスと対角共分散を指定する起動例です。

```sh
ros2 launch imu_driver mpu6050_driver.launch.xml \
  angular_velocity_bias:="[0.001, -0.002, 0.0005]" \
  linear_acceleration_bias:="[0.05, -0.03, 0.10]" \
  angular_velocity_covariance:="[0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0004]" \
  linear_acceleration_covariance:="[0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.04]"
```

例の数値を、使用するセンサーと取り付け状態で計測した値に置き換えます。IMU、ブラケット、配線、防振、動作環境を変更した場合は再推定してください。

#### imu_filter_madgwick との連携

`imu_filter_madgwick` は角速度と加速度から姿勢を推定でき、オプションで磁気計データも使用できます。ROS 2 Humble では次のようにインストールします。

```sh
sudo apt install ros-humble-imu-tools
```

本ドライバーの launch ファイルは、デフォルトで `output` を `/imu/data_raw` にリマップします。これは `imu_filter_madgwick_node` が使う未フィルタリングの IMU 入力トピックに一致します。時刻同期された磁気計のトピックがなければ、磁気計の融合を無効にします。

```sh
ros2 run imu_filter_madgwick imu_filter_madgwick_node --ros-args \
  -p use_mag:=false \
  -p publish_tf:=false
```

フィルター処理済みの姿勢は `/imu/data` に配信されます。次のコマンドで確認します。

```sh
ros2 topic echo /imu/data
ros2 topic hz /imu/data
```

後段の推定器が重力補償済みの並進加速度を明示的に必要とする場合を除き、`remove_gravity_vector` は無効のままにします。状態推定器が未フィルタリングの `/imu/data_raw` とフィルター処理済みの `/imu/data` のどちらを使うか記録してください。姿勢推定値を含むのはフィルター処理済みのストリームのみです。

#### タイミングと診断のチェックリスト

EKF、SLAM、制御ループで IMU を使う前に、次の点を確認してください。

- `Latest sample age sec` がサンプルの有効期限のしきい値を下回る。
- `Latest sample interval sec` が `Expected sample interval sec` に近い。
- 通常の CPU と I2C の負荷で `Max sample interval error sec` が許容範囲内に収まる。
- 後段の推定器が共分散を必要とする場合は、共分散値が設定されている。
- `frame_id` がロボットの TF ツリー内のセンサーフレームに一致する。

### センサー設定

ドライバーは MPU6050 に次のデフォルト設定を使用します。

| パラメーター | 値 |
|---|---|
| ジャイロスコープの範囲 | ±250°/s |
| 加速度計の範囲 | ±2g |
| 出力レート | デフォルトは 100 Hz（`publish_rate_hz`） |
| I2C アドレス | 0x68 |

## 参考資料

- [sensor_msgs/Imu メッセージ定義](https://docs.ros2.org/foxy/api/sensor_msgs/msg/Imu.html)
- [imu_tools リポジトリ](https://github.com/CCNYRoboticsLab/imu_tools)
- [imu_filter_madgwick パッケージ](https://index.ros.org/p/imu_filter_madgwick/)
- [MPU6050 ROS 2 ドライバーの参考資料](https://shizenkarasuzon.hatenablog.com/entry/2019/03/06/163906)
