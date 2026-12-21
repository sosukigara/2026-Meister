# Track 3: `main_board` 制御システム刷新（`0xA5 0x5A` v2 + STSバースト + 全系E-STOP）実装仕様書

> **親計画書**: [00-MASTER-PLAN.md](00-MASTER-PLAN.md)
> **対象**: `firmware/main_board/`, `ros/config/meister_robot.yaml`, `tools/gen_config.py`, `ros/src/umeonigiri_serial_bridge/`
> **基本方針**: **`0xA5 0x5A` プロトコル v2 へ一括刷新（R7厳守）**し、STS3235 全8軸のリアルタイム診断と、PC/FOC/MainBoard 全系 **≤ 50 ms 連動 E-STOP** を完成させる。

---

## 1. 一次情報ベースラインと課題

| ファイル | 確認済み現状（`file:line`） | 解決すべき課題 |
| :--- | :--- | :--- |
| `firmware/main_board/include/meister_protocol.h` | ヘッダ1B `0xA5`、1B単純XOR、Seqなし、`kNumSteeringServos = 6`（凍結）。 | ノイズ誤同期・欠落検知不能・実機4WSと不整合。 |
| `firmware/main_board/src/feedback.cpp:25` | `int16_t encoders[6] = {0};` を 100 Hz で毎回送信。 | 12 B × 100 Hz の帯域浪費。実舵角・STSヘルスが未送信。 |
| `firmware/main_board/include/hal/feetech_sts_registers.h:84-94` | SRAM レジスタ確認済み：`kPresentPosL(56)`〜`kRealTemp(63)`〜`kServoStatus(65)`、`kPresentCurrent(69)`。 | `bus_servo.cpp` は `PresentPos` (2B) の単発リードのみ実装。 |
| `firmware/main_board/src/command_dispatch.cpp:117-155` | 単体ソフト E-STOP（解除時現在位置ラッチ＆ロールバック）は堅牢。 | FOC 3基板・Web UI・ハードE-STOPピンとの全系連動が未実装。 |
| `ros/config/meister_robot.yaml:31,67,161` | ロッカー4軸並び・グリッパ台数・アームJ2モデル・バス応答マージンが `★要確認★`。 | 実機確認手順とフェイルクローズ維持を明文化する必要あり。 |

---

## 2. タスク詳細仕様

### T3.1 `0xA5 0x5A` プロトコル v2 バイト仕様 & R7 一括切替

#### 2.1 ワイヤーフォーマット（Little-Endian, CRC-8/MAXIM poly=`0x31`, init=`0x00`）
```text
+--------+--------+--------+--------+--------------------+--------+
|  0xA5  |  0x5A  | TypeId |  Seq   |  Payload (N bytes) | CRC-8  |
+--------+--------+--------+--------+--------------------+--------+
  byte 0   byte 1   byte 2   byte 3   byte 4 .. 4+N-1      4+N
  CRC-8 計算範囲: byte 2 .. byte 4+N-1 (TypeId, Seq, Payload)
```
- `StreamDecoder` は 2バイトヘッダ (`0xA5 0x5A`) 同期 + 未知 `TypeId` / CRC不一致時の1バイトスライド再同期（バッファ内に別の `0xA5 0x5A` が含まれる場合を取りこぼさない）を実装。
- 256バイト定数LUT `kCrc8Table[256]` により ESP32 / PC 双方で O(N) 高速計算（~2 µs/frame）。

#### 2.2 全 TypeId ペイロード定義（固定長）

| TypeId | 方向 | 名称 | Payload レイアウト (Little-Endian) | Payload | 全長 |
| :---: | :---: | :--- | :--- | :---: | :---: |
| `0x02` | PC→ESP | `kCmdSteeringAngle` | `steer_tenths[4]` (`int16 × 4`: FL, FR, RL, RR, `[-900, 900]`) | 8 B | 13 B |
| `0x03` | PC→ESP | `kCmdArmAngle` | `arm_tenths[4]` (`int16 × 4`: J1, J2, J3, J4) | 8 B | 13 B |
| `0x04` | PC→ESP | `kCmdGripper` | `cmd (u8: 0=close,1=open,2=stop,3=angle)`, `angle_tenths (i16)` | 3 B | 8 B |
| `0x05` | PC→ESP | `kCmdRockerAngle` | `rocker_tenths[4]` (`int16 × 4`, `[-600, 600]`) | 8 B | 13 B |
| `0x06` | PC→ESP | `kCmdEstop` | `engage (u8: 1=engage, 0=clear)`, `source_mask (u8)` | 2 B | 7 B |
| `0x07` | PC→ESP | `kCmdHeartbeat` | `pc_uptime_ms (u32)`, `flags (u8: bit0=armed_req)` | 5 B | 10 B |
| `0x81` | ESP→PC (100Hz) | `kFbState` | `state_flags (u8)`, `error_flags (u8)`, `estop_reason (u8)`, `last_rx_seq (u8)`, `rx_crc_err (u16)`, `bus_err_cnt (u16)`, `uptime_ms (u32)` | 12 B | 17 B |
| `0x82` | ESP→PC | `kFbError` | `error_code (u8)`, `detail_id (u8)`, `detail_val (i16)` | 4 B | 9 B |
| `0x84` | ESP→PC | `kFbArmAngle` | `arm_tenths[4]` (`int16 × 4`, `< 0` は開ループ軸 J2) | 8 B | 13 B |
| `0x85` | ESP→PC (25Hz) | `kFbSteerAngle` | `steer_tenths[4]` (`int16 × 4`, ID 1–4 実測舵角, `< -9000` は未読) | 8 B | 13 B |
| `0x86` | ESP→PC (25Hz RR) | `kFbServoHealth` | `servo_id (u8: 1..8)`, `pos_tenths (i16)`, `load_permille (i16)`, `volt_dv (u8)`, `temp_c (u8)`, `hw_error (u8)` | 8 B | 13 B |

- **廃止**: `kCmdMotorVelocity (0x01)`（FOC基板へ完全移行済み）、`kFbImu (0x83)`（M5Stack Tab5 へ移行済み。ただし `MSTE_ENABLE_IMU=1` のテストビルド互換が必要なら `#if MSTE_ENABLE_IMU` 内に隔離）。

#### 2.3 R7 一括更新チェックリスト（1つのマージ単位で同時更新）
1. `ros/config/meister_robot.yaml`: `protocol.axes.steering: 4`, `protocol.version: 2` へ更新。
2. `tools/gen_config.py`: `kProtocolVersion = 2`, `kNumSteeringServos = 4` を `hal/generated_config.h` へ出力、`--check` で検証。
3. `firmware/main_board/include/meister_protocol.h` & `src/meister_protocol.cpp`: v2 エンコーダ・デコーダ・CRC-8 LUT 実装。
4. `firmware/main_board/src/{command_dispatch,base_chassis,arm,feedback}.cpp`: 4chステア・Heartbeat・`kFbSteerAngle`・`kFbServoHealth` 対応。
5. `ros/src/umeonigiri_serial_bridge/src/{frames,bridge_core,serial_bridge_node,feedback_publisher,comm_check,feedback_hz_measure}.cpp`: v2 対応＋Seq欠落カウンタ＋`/esp32/steer_angles`・`/esp32/servo_health` 配信。
6. テスト同時更新: `firmware/main_board/test/test_protocol/`, `ros/src/umeonigiri_serial_bridge/test/{test_protocol,test_bridge_core,test_comm_check,test_hz_measure}.cpp`。

---

### T3.2 STS3235 バーストリード & 決定論的 100 Hz バススケジューラ

#### 2.1 1パケット・バーストリード実装（`hal/bus_servo.cpp`）
`feetech_sts_registers.h:84-94` の一次情報に基づき、SRAM アドレス `56 (0x38)` から連続 **10 バイト** を1回の `READ` パケットで一括取得する `StsBus::readServoTelemetry(uint8_t id, StsTelemetry* out, uint32_t timeoutUs)` を実装する：
- Offset 0–1 (`56-57`): `Present Position` (`uint16` LE, 0..4095)
- Offset 2–3 (`58-59`): `Present Speed` (`uint16` LE, bit 15 = 方向符号 — FEETECH STS 仕様書でビット位置を最終確認 `★要確認★`)
- Offset 4–5 (`60-61`): `Present Load` (`uint16` LE, bit 10 = 方向符号、下位10bit = 0..1000 — `★要確認★` 一次資料照合)
- Offset 6 (`62`): `Present Voltage` (`uint8`, 0.1 V 単位)
- Offset 7 (`63`): `Present Temperature` (`uint8`, °C)
- Offset 8 (`64`): `Async Write Flag`（読み飛ばし）
- Offset 9 (`65`): `Servo Status` (`uint8`, `ErrorBit` マスク)

#### 2.2 決定論的 10 ms（100 Hz）タイムバジェット設計
1 Mbps 半二重 UART（1 byte ≈ 10 µs）上での 1 周期（10,000 µs）の割当：
| 順番 | 処理 | パケット長 | 所要時間目安 | 頻度 |
| :---: | :--- | :---: | :---: | :---: |
| 1 | `SYNC_WRITE` ステア 4軸 (ID 1–4) | 19 B | ~200 µs + gap 200 µs | 100 Hz (変化時/周期) |
| 2 | `SYNC_WRITE` アーム+グリッパ 4軸 (ID 5–8) | 19 B | ~200 µs + gap 200 µs | 100 Hz (変化時/周期) |
| 3 | バーストリード 1台（ステア枠: ID 1→2→3→4） | TX 8B + RX 16B | ~240 µs + turnaround (~400 µs) | 毎周期1台 = 各軸 **25 Hz** |
| 4 | バーストリード 1台（アーム枠: ID 5→6→7→8） | TX 8B + RX 16B | ~240 µs + turnaround (~400 µs) | 毎周期1台 = 各軸 **25 Hz** |
| 5 | UART0/2 プロトコル送受信 + PWM更新 | — | ~300 µs | 100 Hz |
| **合計** | **通常時バス占有合計** | — | **≈ 2.4 ms / 10.0 ms（余裕 76%）** | — |

- タイムアウトしたサーボ ID は既存の指数バックオフ（3回連続失敗 → 200 ms スキップ）で隔離し、他7軸の制御周期を絶対に乱さない。

#### 2.3 サーボ異常保護ルール（FW 側自律保護）
| 条件 | 判定時間 | アクション |
| :--- | :---: | :--- |
| 温度 `>= 65 °C` | 1.0 s | `kFbServoHealth` 警告ビット + `kFbError` 通知 |
| 温度 `>= 70 °C` または `hw_error & kErrOverheat` | 即時 | 該当サーボのトルク制限または自動ソフト E-STOP 発火 |
| 電圧 `< 9.5 V` または `> 13.5 V` | 0.5 s | `kFbErrorServo` 通知（過放電/過電圧警告） |
| 負荷 `>= 800‰ (80%)` 連続 | 1.5 s | グリッパ(ID 8)は現在位置ホールド（潰し防止）、ステア/アームは過負荷警告→2.5 s 継続で保護停止 |

---

### T3.3 全系連動 E-STOP（`SafetySupervisor`）& ハードウェア拡張

#### 2.1 `SafetySupervisor` 状態機械（`umeonigiri_serial_bridge` 内軽量コンポーネント）
```text
[INIT] ──(全リンク確立 & Fault無し)──> [DISARMED]
                                           │ (オペレータ明示 ARM + 全系正常確認)
                                           ▼
                                        [ARMED] <────────────────────────┐
                                           │                             │ (全系クリア成功)
           (任意の異常トリガ: ≤ 50ms)        ▼                             │
                                    [ESTOP_LATCHED] ──(明示解除要求)──> [CLEARING]
                                           ▲                             │ (1軸でも復帰失敗)
                                           └─────────────────────────────┘ (即ロールバック)
```

#### 2.2 全系 E-STOP トリガマトリクス（すべてエンドツーエンド **≤ 50 ms**）
| トリガ発生源 | 検知経路 | `SafetySupervisor` の同時アクション |
| :--- | :--- | :--- |
| Web UI / Gamepad 停止 | `/api/estop` / ✕ボタン長押し | ① FOC 3基板へ `CMD_ESTOP(1)` ② `main_board` へ `kCmdEstop(1, SRC_OPERATOR)` ③ Nav2 ゴールキャンセル |
| FOC 1基板の `#FAULT` | `FB_FAULT_EVENT` (非同期×3) | ① 残2枚の FOC 基板へ `CMD_ESTOP(1)` ② `main_board` へ `kCmdEstop(1, SRC_FOC)` ③ Web UI 赤バナー |
| `main_board` リンク断 / 過熱 | Heartbeat/State 300ms途絶 or `kFbError` | ① FOC 3基板へ `CMD_ESTOP(1)` ② Nav2 キャンセル ③ Web UI 赤バナー |
| PC / ROS 2 クラッシュ | 各基板のデッドマン（FOC 500ms / Main 500ms） | FOC 3基板は独自に `GPIO12=LOW`、MainBoard はステア中立・アーム/グリッパ現在位置ホールド |
| 物理 E-STOP スイッチ（拡張） | `main_board` `MSTE_HW_ESTOP_PIN` (既定 `-1`) | ISR/10msデバウンスで `main_board` 即時遮断＋`kFbState(ESTOP_HW)` 即時送信 → PC が FOC 3基板へ連鎖停止 |

---

## 3. 検証コマンド＆異常注入テストゲート

```bash
cd /home/so/Meister/.worktrees/<topic>
python3 tools/gen_config.py --check
(cd firmware/main_board && pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart && pio test -e native)
(cd ros && colcon build --packages-select umeonigiri_serial_bridge && colcon test --packages-select umeonigiri_serial_bridge && colcon test-result --verbose)
```

### 異常注入結合テスト（4パターン全合格必須）
1. **FI-1（Web UI E-STOP）**: 走行中に停止ボタン → FOC 6輪＋MainBoard が `<= 50 ms` で停止、解除ボタン押下まで `/cmd_vel` がすべて無視されること。
2. **FI-2（FOC 1基板 USB 抜去）**: 走行中に FRONT 基板の USB を抜去 → MID/REAR と MainBoard が `<= 50 ms`（リンク断検知含む）で安全停止すること。
3. **FI-3（`main_board` USB 抜去）**: 走行中に MainBoard USB を抜去 → FOC 3基板が停止し、MainBoard 側も 500 ms でステア中立・アームホールドへ移行すること。
4. **FI-4（ROS プロセス `SIGKILL`）**: `nav2_container` を `kill -9` → FOC 3基板が 500 ms 以内に `GPIO12=LOW`、MainBoard が 500 ms 以内にフェイルセーフへ移行すること。

### 実機ゲート（`★要確認★` 解消リスト）
- [ ] `umeonigiri_comm_check` v2 全ステップ PASS（CRCエラー 0、Seq欠落 0）
- [ ] `umeonigiri_hz_measure --expect-hz 100` で 100 Hz ±2 Hz・欠落率 `< 0.01%`
- [ ] `MSTE_BUS_RESP_TIMEOUT_US` / `MSTE_BUS_INTER_FRAME_GAP_US` を Waveshare 25514 + 8台デイジーチェーンで実測確定
- [ ] FEETECH STS3235 の `Present Speed` / `Present Load` 符号ビットを公式SDK/実機で照合確定
- [ ] `meister_robot.yaml` のロッカー4軸並び・アームJ2実機モデル・グリッパ台数を実機照合して更新
