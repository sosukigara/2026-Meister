# PWM_SERVO 調整 ファームウェア

1ch の PWM サーボをベンチで調整するための ESP32 単体ファームウェアです。
押しボタン 1 個でプリセット切替 / スイープ、シリアル (115200) で角度・パルス幅・
リミットを直接調整できます。

- push ボタン: **GPIO19**（ユーザー指定。active LOW、内部 pull-up、押すと GND）
- サーボ信号出力: **GPIO4**（既定。`[NEEDS VERIFICATION]` ユーザー指定は push=19 のみなので、
  `main_board` のロッカー PWM と同じ GPIO4 を暫定既定にしています。`-DPWM_SERVO_PIN=<gpio>` で変更可）
- PWM: 50 Hz / 16 bit / 1000–2000 µs（neutral 1500 µs）

## 配線

| 信号 | ESP32 | 備考 |
|---|---|---|
| push ボタン | GPIO19 ↔ ボタン ↔ GND | 内部 pull-up、active LOW。デバウンス 30 ms |
| サーボ信号 | GPIO4 → サーボ信号線 | 既定値。`platformio.ini` の `PWM_SERVO_PIN` で変更 |
| サーボ電源 | 外部 5–6 V BEC → サーボ V+/GND | ESP32 の 3V3 / 5V ピンから給電しない |
| 共通 GND | ESP32 GND ↔ サーボ電源 GND | 必ず共通化 |

## ビルド・書き込み・テスト

```bash
cd firmware/pwm_servo_adjust
pio run -e esp32dev
pio run -e esp32dev -t upload      # 必要なら platformio.ini の upload_port を設定
pio test -e native
```

ネイティブテストは Arduino 非依存のロジック（パルス→デューティ変換、角度換算、ボタン
デバウンス、状態遷移、シリアルコマンド解析）を Unity で実行します。

## 操作方法

### 押しボタン (GPIO19)

- **短押し**: プリセットを循環 `neutral(1500 µs) → min(1000 µs) → max(2000 µs) → neutral ...`
  短押しは離した瞬間に確定します（押下中に長押し閾値を超えた場合は長押し扱い）。
- **長押し (≥800 ms)**: `min ↔ max` のスイープ開始 / 停止。停止時は現在位置を保持。
- スイープ中に短押しするとスイープを止めて neutral に戻ります。

### シリアルコンソール (115200, 1 行 1 コマンド)

| コマンド | 内容 |
|---|---|
| `a <deg>` | 角度指令 0–180°（例: `a 90`, `a 45.5`）。`mn`–`mx` の範囲に線形換算 |
| `<us>` | パルス幅を直接指定（µs、`mn`–`mx` にクランプ。例: `1500`） |
| `+ [n]` / `- [n]` | 現在位置から `n` ステップ移動（省略時 1、既定 1 step = 50 µs） |
| `c` | neutral に移動 |
| `s` | `min ↔ max` スイープ開始 / 停止 |
| `mn <us>` | 最小リミット設定（500–2500 µs、`mx` 未満であること） |
| `mx <us>` | 最大リミット設定（500–2500 µs、`mn` より大きいこと） |
| `nt <us>` | neutral パルス設定（`mn`–`mx` の範囲内） |
| `st <us>` | ジョグステップ設定（5–500 µs） |
| `o` / `on` | PWM 出力 OFF / ON（OFF は duty=0。目標パルス値は保持） |
| `i` | 現在状態を表示 |
| `?` | ヘルプ表示 |

状態は以下の形式で出力されます。

```
#PWM pulse=1500us angle=90.0deg min=1000us max=2000us neutral=1500us step=50us sweep=off out=on
```

角度は `mn` を 0°、`mx` を 180° とした公称値です（`EstimateAngleTenths`）。
スイープ中は 100 ms 間隔で `#PWM` を出力します。

## CLI（`./scripts/pwm_servo`）

[`scripts/pwm_servo`](../../scripts/pwm_servo) から、ビルド・書き込み・テスト・
角度指令・生コマンド送信・モニタを 1 コマンドで実行できます。

```bash
# ビルド / 書き込み / テスト / モニタ
./scripts/pwm_servo build
./scripts/pwm_servo upload                 # ポート指定可: ./scripts/pwm_servo upload /dev/ttyUSB0
./scripts/pwm_servo test
./scripts/pwm_servo monitor                # ポート指定可: ./scripts/pwm_servo monitor /dev/ttyUSB0

# 角度指令（0-180°）。ポートは PWM_SERVO_PORT か単一 USB シリアルから自動検出
./scripts/pwm_servo 90
./scripts/pwm_servo angle 45.5 --wait 0.5
./scripts/pwm_servo 90 --port /dev/ttyUSB0

# 生コマンド送信（c: neutral, s: sweep, i: status, mn 900, + 2, on ...）
./scripts/pwm_servo cmd "mn 900"
./scripts/pwm_servo cmd "s" --port /dev/ttyUSB0

# 対話モード
./scripts/pwm_servo cli
```

ポート解決順: `--port` → 環境変数 `PWM_SERVO_PORT` → `/dev/serial/by-id/*` が 1 台 →
`/dev/ttyUSB*` / `/dev/ttyACM*` が 1 台。複数ある場合は `--port` か `PWM_SERVO_PORT` を指定します。
スクリプト本体は [`tools/pwm_servo_adjust.py`](../../tools/pwm_servo_adjust.py) で、
`./scripts/pwm_servo` はその薄いラッパーです。`~/.local/bin` にシンボリックリンクを置けば
リポジトリ外からでも `pwm_servo ...` として実行できます（この環境では設定済み）。

```bash
ln -sfn "$PWD/scripts/pwm_servo" ~/.local/bin/pwm_servo
```

角度指令の出力例:

```
> a 90.0
< #PWM pulse=1500us angle=90.0deg min=1000us max=2000us neutral=1500us step=50us sweep=off out=on
```

対話モードの例:

```
angle> 90
> a 90.0
< #PWM pulse=1500us angle=90.0deg min=1000us max=2000us neutral=1500us step=50us sweep=off out=on
angle> 0
> a 0.0
< #PWM pulse=1000us angle=0.0deg ...
angle> q
```

依存は `pyserial` のみ（既存の `tools/foc_spin_test.py` と同じ）。

## 調整手順（例）

1. サーボホーンを外すか、可動範囲に余裕があることを確認してから通電する。
2. ボタン短押しで `neutral → min → max` を確認し、機械的に干渉しないか見る。
3. 干渉する場合はシリアルの `mn <us>` / `mx <us>` で安全な範囲に狭める
   （例: `mn 1100`, `mx 1900`）。
4. 角度指令やジョグで微調整する: `a 90`、`a 92.5`、`+ 2`、`- 1`。
5. 必要なら `nt <us>` で neutral をずらし、`i` で `#PWM` を確認する。
6. 終了時は `c` で neutral に戻すか、`o` で PWM 出力を切る。

## 設定値（`platformio.ini` の `build_flags`）

| マクロ | 既定値 | 意味 |
|---|---:|---|
| `PWM_SERVO_PIN` | 4 | サーボ PWM 出力 GPIO（暫定既定、要確認） |
| `PWM_SERVO_PUSH_PIN` | 19 | push ボタン GPIO（active LOW、内部 pull-up） |
| `PWM_SERVO_FREQ_HZ` | 50 | PWM 周波数 |
| `PWM_SERVO_RESOLUTION_BITS` | 16 | LEDC 分解能 |
| `PWM_SERVO_MIN_US` | 1000 | 初期 min パルス |
| `PWM_SERVO_MAX_US` | 2000 | 初期 max パルス |
| `PWM_SERVO_NEUTRAL_US` | 1500 | 初期 neutral パルス |
| `PWM_SERVO_STEP_US` | 50 | ジョグ 1 step の幅 |
| `PWM_SERVO_SWEEP_HALF_MS` | 1000 | スイープ min→max 片道時間 |
| `PUSH_DEBOUNCE_MS` | 30 | ボタンデバウンス |
| `PUSH_LONG_PRESS_MS` | 800 | 長押し判定 |
| `PWM_SERVO_BAUD` | 115200 | シリアル baud |

設定値は `include/servo_adjust_config.h` に集約し、`platformio.ini` の `-D` で上書きします。
`platformio.ini` は Arduino-ESP32 2.x 系（`espressif32@6.9.0`）を使用し、
`hal/ledc_pwm.cpp` は Arduino-ESP32 2.x / 3.x の両方の LEDC API を吸収します。

## ファイル構成

```
firmware/pwm_servo_adjust/
  platformio.ini
  include/
    servo_adjust_config.h      設定・ピン・静的検証
    servo_adjust_math.h        パルス/デューティ/角度換算（純粋）
    push_button_logic.h        デバウンス・短押し/長押し判定（純粋）
    servo_adjust_state.h       プリセット/ジョグ/スイープ/リミット状態（純粋）
    adjust_command.h           シリアル 1 行コマンド定義（純粋）
    serial_console.h           非ブロッキング行読み取り
    adjust_app.h               Arduino 側の統合
    hal/ledc_pwm.h             LEDC 2.x/3.x ラッパー
    hal/servo_output.h         PWM 出力
    hal/push_button.h          GPIO ボタン入力
  src/
    main.cpp                   setup/loop のみ
    adjust_app.cpp             イベント処理・応答出力
    servo_adjust_math.cpp
    push_button_logic.cpp
    servo_adjust_state.cpp
    adjust_command.cpp
    serial_console.cpp
    hal/ledc_pwm.cpp
    hal/servo_output.cpp
    hal/push_button.cpp
  test/test_servo_adjust/test_main.cpp   Unity ネイティブテスト
```

## 未確認事項

- `[NEEDS VERIFICATION]` サーボ信号出力ピンは GPIO4 暫定です（ユーザー指定は push=GPIO19 のみ）。
- `[NEEDS VERIFICATION]` 実サーボの機械的エンドポイント（`mn`/`mx` の実測値）。
- 実機での動作確認（PWM 出力・ボタン入力・PC スクリプトの実シリアル通信）は未実施です。
  このリポジトリ上ではネイティブテストと `pio run -e esp32dev` のビルドのみ確認済みです。
