# IMU ベンチプレビュー（一時ビューア）

メイン基板ファームを一時的に差し替えて、GY-BNO055 の姿勢をベンチで確認するためのプレビューです。
`firmware/imu_preview/` のファームを焼いている間だけ使う一時構成で、常用ファームではありません。
確認が終わったらメイン基板ファームを書き戻してください。

## 配線

| BNO055 | ESP32-S3 |
|---|---|
| VIN | **3.3V**（5V を入れない） |
| GND | GND |
| SDA | GPIO8 |
| SCL | GPIO9 |
| ADR | GND（I2C アドレス `0x28`） |

## 焼き込み・起動

リポジトリルートから:

```bash
cd firmware/imu_preview
pio run -e esp32s3dev_usbcdc -t upload --upload-port /dev/ttyACM0
python3 serve.py --port /dev/ttyACM0 --http-port 8765
```

ブラウザで `http://127.0.0.1:8765/` を開く。API は `http://127.0.0.1:8765/api/imu`。

- `--port` 省略時は環境変数 `MSTE_IMU_PORT`、それも無ければ `/dev/ttyACM0` → `/dev/ttyACM1` → `/dev/ttyUSB0` → `/dev/ttyUSB1` のうち最初に存在するものを使う。
- 既定は `--baud 115200 --host 127.0.0.1 --http-port 8765 --mode auto`。
- シリアルは 1 秒ごとに再接続を試みる。ポートが無い・データが壊れている場合も HTTP は落ちない。
- 依存は Python 3 標準ライブラリ + `pyserial` のみ。

## メインファームへ戻す

サーバーを止めてから、リポジトリルートで:

```bash
cd firmware/main_board
pio run -e esp32s3dev_usbuart -t upload
```

メインファームの `FB_IMU`（0x83）は CH343/UART 側のポートに出る。yaw のみ（roll/pitch は `null`、`source="fb_imu"`）なので、
`python3 serve.py --mode fb_imu --port /dev/ttyUSB0` または既定の `auto` で表示できる。

## 入力データ

プレビューファームは USB CDC に 50 Hz で 1 行 JSON を出す。

```json
{"type":"imu","yaw":115.44,"roll":1.38,"pitch":177.81,"calib":{"sys":0,"gyro":3,"acc":0,"mag":0},"ok":true}
```

- `{"type":"boot",...}` は接続直後に 1 回、`{"type":"error","stage":"init",...}` は初期化失敗時に 1 Hz。
- `--mode auto` は JSON 行とメインファームのバイナリ `FB_IMU` フレーム（`A5 5A 83 ...`、8 バイト）を自動判別する。
- `--mode json` は JSON のみ、`--mode fb_imu` はバイナリのみを読む。
- バイナリは CRC-8/MAXIM（poly 0x31 / reflected 0x8C、init 0、type〜payload を計算）で検証し、既知サイズの他 FB 種別（0x81/0x82/0x84/0x85/0x86）は読み飛ばす。

## API 契約（`GET /api/imu`）

| フィールド | 型 | 内容 |
|---|---|---|
| `ok` | bool | ポートが開いていて直近エラーが無い |
| `connected` | bool | 直近サンプルの経過時間が 1000 ms 未満 |
| `source` | `"json"` / `"fb_imu"` / null | 直近サンプルの入力元 |
| `port` | string | 使用中（または待機中）のシリアルポート。不明時は `""` |
| `rate_hz` | number | 直近 2 秒のサンプル時刻から求めた到着レート |
| `age_ms` | number / null | 直近サンプルからの経過 ms |
| `yaw` / `roll` / `pitch` | number / null | 度。`fb_imu` では roll/pitch が `null` |
| `calib` | `{sys,gyro,acc,mag}` / null | 各 0〜3。BNO055 `CALIB_STAT` 由来 |
| `error` | string / null | ポート・ファームウェアの直近エラー |

追加フィールド: `port_open` (bool)、`mode` (string)、`timestamp` (直近サンプルの Unix 時刻 / null)。
