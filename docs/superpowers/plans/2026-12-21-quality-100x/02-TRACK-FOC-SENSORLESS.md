# Track 2: `foc_sensorless` 最強安全・高効率ハイブリッド駆動 実装仕様書

> **親計画書**: [00-MASTER-PLAN.md](00-MASTER-PLAN.md)
> **対象**: `firmware/foc_sensorless/`, `ros/src/umeonigiri_serial_bridge/` (`foc_bridge_core.*`, `foc_bridge_node.cpp`), `tools/foc_spin_test.py`
> **基本方針**: 現ハードウェア制約のまま **「絶対に壊れない・脱調しない安全保護」×「MTPA＋Active-Fluxによる最大効率」×「460800 bps バイナリCRC通信」** を実現する。

---

## 1. 不変のハードウェア制約（一次情報：`sl_config.h`, `docs/hardware-configuration.md`）

| 項目 | 仕様・制約値 | 設計上の絶対ルール |
| :--- | :--- | :--- |
| 制御基板 | **MKS ESP32 FOC V2.0** × 3（FRONT/MID/REAR） | M0 (`PWM 32,33,25`, `CS 39,36`, `I2C0 19/18`) / M1 (`PWM 26,27,14`, `CS 35,34`, `I2C1 23/5`) |
| 共有 ENABLE ピン | **`GPIO12`（M0 / M1 共有）** | 非使用チャネルのPWMをLOWパークしたまま `GPIO12=HIGH` にすると3相短絡ブレーキ。2ch同時起動時は両ch初期化後にのみENABLE。 |
| モータ | **Eaglepower LA8308 90KV**（36N40P = 20 PP） | 実測 `R_ph = 0.074 Ω`, `Ld = 45.0 µH`, `Lq = 72.2 µH`（突極比 `Lq/Ld ≈ 1.60`）。低抵抗ゆえ電圧誤差 0.2 V が 2.7 A に直結。 |
| 減速機 & センサ | **1:20 減速機 + ホイール軸 AS5600** (I2C 400 kHz) | モータ軸直結エンコーダなし。バックラッシュ反転時間 `★要確認★`（既定猶予 `300 ms`）。 |
| 電流検出 | **INA240A2 + 10 mΩ シャント（×50）** | **フルスケール `±3.30 A` でADCクリップ**。いかなる電源プロファイルでも相電流は `2.50 A` 上限 / Hard-OC `3.10 A / 5 ms` を絶対死守。 |
| 電源 | **ベンチ: 12 V 6 A 定電流 (72 W)** / **本番: 3S LiPo 直結 (9.9–12.6 V)** | ベンチ時は `0.85 A/輪` 上限（6輪 5.1 A < 6 A）。3S LiPo 本番時は `9.9 V` (3.3 V/cell) で過放電保護UVLO停止。 |

---

## 2. タスク詳細仕様

### T2.1 `sl_drive.cpp`（1,628行）の責務分割（R1 準拠）

現在の `firmware/foc_sensorless/src/sl_drive.cpp` の関数を以下の4ファイルへ機械的に分割する（機能変更は分割後に行い、R12の原則どおり純リファクタコミットを独立させる）。

| 分割先ファイル | 移設する関数（元 `sl_drive.cpp` 行番号） | 目安行数 |
| :--- | :--- | :---: |
| `sl_drive_core.cpp` | `resetObserver`(:30), `clearRuntimeOutputs`(:42), `setPeerSpeedScale`(:70), `needsPeerSlowdown`(:74), `currentDeadTimeVolts`(:80), `recomputeObserverFluxLinkage`(:103), `measuredLoopFocHz`(:109), `applyGains`(:114), `applyClosedLoopLimits`(:133), `applyOpenLoopLimits`(:178), `beginDriver`(:250), `alignIfPowered`(:338), `begin`(:347), `runStep3NoLoadMotorRps`(:617), `runStep4WheelRps`(:651), `runBridgeMotorRps`(:707), `stop`(:734), `poll`(:772) | ~380 |
| `sl_drive_safety.cpp` | `warnAs5600MagnetIfNeeded`(:88), `setSharedEnableForBenchOp`(:203), `readPhaseCurrentMax`(:387), `checkOverCurrent`(:392), `checkVinRun`(:407), `emergencyStop`(:748), `clearFault`(:763) + 新規 `PowerProfile` / `ThermalI2tGuard`（T2.2） | ~280 |
| `sl_drive_calib.cpp` | `autoTuneCurrentController`(:211), `ensureCurrentSenseAligned`(:352), `runStep1CurrentSenseCheck`(:434), `runStep2CharacteriseMotor`(:526), `calibrateCurrentSense`(:696), `runPulseIpd`(:1223), `runIdentifyFluxAndDeadTime`(:1286), `saveCalibrationToNvs`(:1458), `clearCalibrationNvs`(:1487) | ~360 |
| `sl_drive_proto.cpp` | `setPolePairs`〜`setOrtegaGain`(:1064–1209), `printStatus`(:1494), `printEncoderStatus`(:1526), `setTelemetryEnabled`(:1544), `resetOdometry`(:1549), `printTelemetryIfDue`(:1554), `printBridgeTelemetryIfDue`(:1601) + 新規バイナリCRC処理（T2.4） | ~300 |

- 純粋ロジック（`ThermalI2tGuard`, `PowerProfile`, `sl_protocol`）は Arduino 非依存ヘッダ/ソースに切り出し、`platformio.ini` の `[env:native]` `build_src_filter` に追加してホスト側 Unity で全検証する。

---

### T2.2 最強安全保護スタック & デュアル電源プロファイル

#### 2.1 デュアル電源プロファイル定義（`sl_power_profile.h` — Arduino非依存）
| パラメータ | `PROFILE_BENCH_12V_6A` (既定) | `PROFILE_LIPO_3S_PROD` (本番) | 根拠 |
| :--- | :---: | :---: | :--- |
| `max_bus_current_a` (1輪DC上限) | `0.85 A` (2ch) / `2.50 A` (1ch) | `2.00 A` | ベンチは 6×0.85=5.1 A < 6 A。LiPoは登坂ピーク許容。 |
| `phase_current_limit_a` (相電流上限) | `2.00 A` | `2.40 A` (硬上限 `2.50 A`) | INA240A2 `±3.3 A` クリップに対して ≥ 0.8 A 余裕。 |
| `oc_trip_a / hard_oc_trip_a` | `2.95 A (50ms)` / `3.10 A (5ms)` | `2.95 A (50ms)` / `3.10 A (5ms)` | 電源に依らず不変のハードウェア絶対保護。 |
| `vin_foldback_start_v / full_v` | `10.8 V / 9.5 V` (min 30%) | `10.5 V / 10.0 V` (min 25%) | 3S LiPo 3.50 V/cell から段階デレーティング。 |
| `vin_uvlo_trip_v` | `9.0 V (500 ms)` | `9.9 V (300 ms)` | **3S LiPo 3.30 V/cell で強制停止し過放電破壊を防止**。 |
| `vin_ovp_foldback_v / hard_v` | `13.0 V / 14.2 V (50 ms)` | `13.2 V / 14.5 V (50 ms)` | ベンチ電源の回生逆流トリップとFET保護。 |
| `decel_slew_rad_s2` | `35.0 rad/s²` | `55.0 rad/s²` | ベンチ電源は回生吸収不可のため緩やか、LiPoは機敏。 |

- NVS（`sl_storage.h` の `ChannelCalibration` に `uint8_t power_profile` を追加、バージョン番号管理で旧NVSから安全マイグレーション）に永続化し、`CMD_CONFIG` でオンライン切替可能とする。

#### 2.2 ソフトウェア $I^2 t$ 銅損サーマルガード（`sl_safety_math.h` — Arduino非依存）
LA8308 の低速 I/f 連続登坂による巻線・MOSFET過熱を防ぐため、100 Hz（$\Delta t = 0.01\text{ s}$）で熱蓄積量 $E$ [$\text{A}^2\text{s}$] を更新する：
$$E_{k+1} = \max\left(0,\; E_k + \left(I_{\text{phase,rms}}^2 - I_{\text{cont}}^2\right)\Delta t - \frac{E_k}{\tau_{\text{cool}}}\Delta t\right)$$
- 初期定数（`★要確認★` 実機サーモカメラ/温度計で最終調整、安全側設定）：
  - `I_cont = 1.30 A`（連続無制限電流）
  - `tau_cool = 60.0 s`（自然空冷時定数）
  - `E_warn = 45.0 A²s`（例：2.2 A 連続で約14秒）→ 電流上限を `I_cont` へ向けて線形デレーティング
  - `E_trip = 80.0 A²s`（例：2.2 A 連続で約25秒）→ `FaultReason::THERMAL_I2T` ラッチ停止

#### 2.3 共有 `GPIO12` 1-tick クロスストップ & AS5600 磁石ヘルス監視
- 2ch モードで `drive_[0]` または `drive_[1]` のいずれかが `FAULT` に入った瞬間、同一ループ内で **相手チャネルの `emergencyStop("PEER_FAULT")` と `guard_.disarm()`（直接レジスタで `GPIO12=LOW`）** を実行し、`FB_FAULT_EVENT` を3連送する。
- Core 0 の低優先タスクで AS5600 `STATUS` レジスタ（`0x0B`：`MD=0x20, ML=0x10, MH=0x08`）を **2 Hz** 読み出し、`FB_DUAL_STATE` の `state_flags` に載せる（制御は止めず Web UI に警告表示）。

---

### T2.3 最強効率 × 脱調ゼロ ハイブリッド制御（Plan A 本命化 ＋ 無衝撃 Plan B 縮退）

#### 2.1 MTPA（最大トルク/電流制御）の数式と実装検証
LA8308 は $L_d = 45.0\text{ }\mu\text{H} < L_q = 72.2\text{ }\mu\text{H}$（$\Delta L = L_q - L_d = 27.2\text{ }\mu\text{H}$）の突極機であるため、リラクタンストルクを活用する最適 d 軸電流指令を `CLOSEDLOOP_OBSERVER` モードで常時適用する：
$$i_d^* = \text{clamp}\left(\frac{\psi_m - \sqrt{\psi_m^2 + 8(\Delta L)^2 i_q^{*2}}}{4\,\Delta L},\; -I_{d,\max},\; 0\right)$$
- `kMtpaMaxNegIdA = 0.80 A`、合成電流制約 $\sqrt{i_d^{*2} + i_q^{*2}} \le I_{\text{limit,eff}}$ を厳守し、同一トルク発生時の銅損 $I_s^2 R_{\text{ph}}$ を最小化する。

#### 2.2 低速登坂の再起動バグ修正（`docs/experiment-plan.md` §2-C / §2-D）
1. **F1 修正（`sl_state_machine.cpp`）**: `OPENLOOP_RAMP` での登坂進捗判定 `climbing_progress` の閾値を `0.15 wheel rad/s` から **`0.04 wheel rad/s`**（≈ 0.38 wheel RPM）へ引き下げ、重負荷低速登坂中に4秒ごとに `ALIGN_LOCK` 再起動する現象を解消する。
2. **F2 検証（`sl_state_machine.cpp`）**: `ALIGN_LOCK → OPENLOOP_RAMP` 遷移直後の1ティック目に `motor_target_rad_s = 0.0f` で停滞しないよう、`enterState(OPENLOOP_RAMP)` 直後から `ramp_vel_rad_s_` の立ち上げを開始する。

#### 2.3 Plan A ↔ Plan B 無衝撃ハイブリッド遷移と 7.0+ rps 安定化
- **自動同定フロー（`J` コマンド）**: 無負荷 `3.0 rps` / `6.0 rps` の2点定常電圧差から、`v_deadtime_v`（EG2133 デッドタイム誤差）と `psi_m`（実効磁束鎖交数）を同時推定して NVS に保存。これにより `R_ph = 0.074 Ω` の低電圧域でも Active-Flux Ortega 観測器の積分ドリフトを排除する。
- **無衝撃ハンドオフ (`OPENLOOP_RAMP → CLOSEDLOOP_OBS`)**:
  - 条件: `|obs_rad_s| >= 12.0 rad/s`, `flux_norm_ratio ∈ [0.75, 1.25]`, `|obs - wheel*20| <= max(4.0, 0.25*|obs|)`, 位相ジッタ `<= ±15°` が `200 ms` 継続。
  - 遷移瞬間に `computeHandoffCurrentFf()` で $I_{\text{ol}}\cos(\theta_{\text{err}})$ を q 軸フィードフォワードし、`300 ms` かけて速度 PI 積分器へ滑らかに引き渡す。
- **無衝撃ソフト縮退 (`CLOSEDLOOP_OBS → OPENLOOP_RAMP`)**:
  - 脱調予兆（`|id| > 1.60 A` または `|obs - wheel*20| > 12.0 rad/s` が `80 ms` 継続）または低速域（`< 0.50 wheel rad/s` が `100 ms` 継続）を検知したら、**`OC_HARD` に至る前に** `theta_ol = theta_obs - pi/2 + dir * 35°` へ位相接続して I/f 駆動へ即座に縮退する。
- **2ch Core 0/1 分離 & 協調減速の非発振設計**:
  - Core 0: AS5600 I2C (100 Hz) + VIN ADC (50 Hz) + バイナリUART送受信。共有状態はダブルバッファ＋`portMUX` クリティカルセクション（< 5 µs）のみで受け渡し、Core 1 の `loopFOC()`（目標 ≥ 5,000 Hz/ch、最低 ≥ 3,000 Hz/ch）を一切ブロックしない。
  - 協調減速の二重発振防止: FW側 `kDualPeerFallbackScale` は **即時スルー降下（100 ms）・緩やか復帰（500 ms）**、PC側 `ComputeCooperativeSyncScaleLocked` は **ヒステリシス帯（開始 0.65 / 解除 0.80）** を持たせ、速度ハンチングを防止する。

---

### T2.4 PC↔FOC 3基板 460800 bps 固定長バイナリ＋CRC-8 通信刷新

#### 2.1 単一ソース共有ファイル（R2 / R7）
- `firmware/foc_sensorless/include/sl_protocol.h` + `firmware/foc_sensorless/src/sl_protocol.cpp`
- `ros/src/umeonigiri_serial_bridge/CMakeLists.txt` から上記 `.cpp` を直接コンパイルし、FW・PC バイト完全一致を保証する。
- ボーレート: **460800 bps**（CH340 / CP2102N 両対応の安定高速帯。921600 bps はオプション）。
- **CLI デバッグ互換**: 起動直後またはバイナリ無通信時に ASCII 文字列 `+++CLI\n` を受信したら既存テキストベンチCLIモードへ切替可能とし、単体デバッグ性を維持。

#### 2.2 ワイヤーフォーマット（Little-Endian, CRC-8/MAXIM poly=`0x31`, init=`0x00`）
```text
+--------+--------+--------+--------+--------------------+--------+
|  0xAA  |  0x55  | TypeId |  Seq   |  Payload (N bytes) | CRC-8  |
+--------+--------+--------+--------+--------------------+--------+
  byte 0   byte 1   byte 2   byte 3   byte 4 .. 4+N-1      4+N
  CRC-8 計算範囲: byte 2 .. byte 4+N-1 (TypeId, Seq, Payload)
```

| TypeId | 方向 | 名称 | Payload 構造 (Little-Endian) | Payload長 | 全長 | 送信時間 @460800 |
| :---: | :---: | :--- | :--- | :---: | :---: | :---: |
| `0x01` | PC→FOC | `CMD_DUAL_VEL` | `m0_rps_x100 (i16)`, `m1_rps_x100 (i16)`, `flags (u8: bit0=arm, bit1=sync_en, bit2=profile_lipo)` | 5 B | 10 B | 0.22 ms |
| `0x02` | PC→FOC | `CMD_CONFIG` | `phase_lim_ma (u16)`, `bus_lim_ma (u16)`, `power_profile (u8)`, `mode_req (u8: 0=auto,1=planB)` | 6 B | 11 B | 0.24 ms |
| `0x03` | PC→FOC | `CMD_ESTOP` | `engage (u8: 1=stop, 0=clear)`, `reason (u8)` | 2 B | 7 B | 0.15 ms |
| `0x04` | PC→FOC | `CMD_CALIB` | `op (u8: 1=cs_align, 2=step2, 3=id_flux, 4=save_nvs)`, `ch_mask (u8)` | 2 B | 7 B | 0.15 ms |
| `0x81` | FOC→PC (100Hz) | `FB_DUAL_STATE` | M0:`[wheel_mrad(i32), vel_rps_x100(i16), iq_ma(i16), id_ma(i16), st_flags(u8)]`(11B) + M1:`[同11B]` + 共通:`[vin_mv(u16), ibus_ma(u16), thermal_pct(u8), fault_code(u8), rx_crc_err(u8)]`(7B) | 29 B | 34 B | 0.74 ms |
| `0x82` | FOC→PC (即時×3) | `FB_FAULT_EVENT` | `ch (u8)`, `fault_code (u8)`, `peak_ma (u16)`, `vin_mv (u16)`, `uptime_ms (u32)` | 10 B | 15 B | 0.33 ms |
| `0x83` | FOC→PC | `FB_CALIB_ACK` | `op (u8)`, `ch (u8)`, `status (u8: 0=ok)`, `val0_x1000 (i32)`, `val1_x1000 (i32)` | 11 B | 16 B | 0.35 ms |

#### 2.3 `umeonigiri_foc_bridge` 刷新
- `foc_bridge_core.cpp`: テキスト行パーサを `sl_proto::StreamDecoder` に置換し、`StepControl()` を **100 Hz** 化。
- `FB_FAULT_EVENT` または `250 ms` 連続リンク断を検知した瞬間、**20 ms 以内** に全3基板へ `CMD_ESTOP(1)` を送信し、`/system/estop_trigger` へイベントを発行（Track 3 `SafetySupervisor` と連動）。
- 新規トピック `/foc/health`（6輪の `DriveState`, `iq/id`, `vin_v`, `ibus_a`, `thermal_pct`, `as5600_md_ml_mh`, `crc_err_count`）を 10 Hz で配信。

---

## 3. 実機ベンチ検証自動化＆受け入れゲート

新規ツール `tools/foc_bench_suite.py` を作成し、以下の全項目を自動実行・CSV記録・合否判定する：

| ゲートID | テスト内容 | 合格基準 | 現状 |
| :---: | :--- | :--- | :---: |
| **P1 / M9** | `GPIO12` ENABLE 極性確認（相リード外し→`S`→30秒放置） | 無発熱・ドライバ停止確認 | `★要確認★` |
| **M10–M11** | `J` 自動同定→`CLOSEDLOOP_OBS` 2.0–2.5 rps 30秒連続保持 | `|id| < 0.25 A`, 速度誤差 `< 2%`, `OC_HARD` 0回 | `★要確認★` |
| **M12** | 7.0–10.0 rps 動作 + MTPA ON/OFF 比較 | 振動・脱調なし、Plan B 比で消費電流大幅低減 | `★要確認★` |
| **M7** | 1:20 減速機組付後 `0.25 ↔ -0.25 wheel rps` 反転 | 反転遅れ `< 300 ms`、`#RESYNC` 誤爆 0回 | `★要確認★` |
| **M8 / M13–M14** | `PROFILE_BENCH_12V_6A` (`B 0.85`) & `PROFILE_LIPO_3S_PROD` 手負荷試験 | 無衝撃ソフト縮退→負荷解除後自動再ロック、VIN > UVLO | `★要確認★` |
| **M15** | 2ch同時駆動 (`sensorless_front`) `loopFOC()` + 460800 bps 10分連続 | 各ch `loopFOC >= 3,000 Hz`, CRCエラー 0, 往復遅延 `< 5 ms` | `★要確認★` |
| **S-I2T** | 擬似高電流連続印加による I²t デレーティング＆停止確認 | 警告帯で電流制限、危険帯で `THERMAL_I2T` 安全停止 | `★要確認★` |

```bash
# ホスト単体テスト＆全ターゲットビルド
cd /home/so/Meister/.worktrees/<topic>/firmware/foc_sensorless
pio test -e native
pio run -e openloop_m0 -e sensorless_m0 -e openloop_front -e sensorless_front -e sensorless_mid -e sensorless_rear
```
