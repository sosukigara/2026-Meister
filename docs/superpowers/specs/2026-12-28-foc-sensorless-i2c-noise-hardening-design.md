# foc_sensorless AS5600 I2C ノイズ堅牢化 設計書（ソフトウェアのみ）

> 対象: `firmware/foc_sensorless`（v0.6.0, MKS ESP32 FOC V2.0 + AS5600）
> 決定: 2026-12-28。AS5600 の I2C ケーブルが約 20 cm になる前提で、**制御側ファームウェアのみ**でノイズ耐性を上げる（案1採用）。基板変更・プルアップ追加は本設計の対象外。

## 意図と背景

AS5600 は 1/20 減速後のホイール軸に付き、MKS ESP32 FOC V2.0 から約 20 cm の I2C で読む。
現状コードの弱点（`src/sl_board.cpp`）:

- I2C 400 kHz・2 バイト読みのみ。AS5600 の raw angle には CRC がない。
- hi バイト上位 4 bit を `& 0x0F` で捨てており、化けた上位ビットを検出しない。
- `diff > 2048` を 1 回転の巻き戻しとみなすため、ノイズによる角度飛びがオドメトリの 1 回転ずれ・速度スパイクになる。
- 読み値の二重確認・妥当性ゲート・バス復旧・エラー計測がない。

## ゴール / 非ゴール

- ゴール: 20 cm I2C で単発の化け・NACK・タイムアウトを「外れ値として捨てる／短時間で復旧する／計測できる」ようにする。
- ゴール: 既存の制御則（100 Hz 外ループ、AlphaBeta 係数、`kAs5600LostFaultMs=200`、テレメトリ CSV）を変えない。
- 非ゴール: プルアップ抵抗・直列抵抗・シールド等のハードウェア変更（案2）、エンコーダ方式変更（案3）。
- 非ゴール: 実機 20 cm ケーブルでの閾値確定（`★要確認★`。エラーカウンタで計測して詰める）。

## 採用アプローチ

案1: ソフトウェアのみ。
- I2C クロックを 400 kHz → **100 kHz** に下げる（20 cm の立ち上がり余裕とノイズ耐性を優先。2 バイト読みで約 0.45 ms、100 Hz 周期に収まる）。
- 読み値の **2-of-3 一致確認**（最大 3 回、最短角度差 ±4 counts 以内を一致とみなす。回転中の 1 tick 間の変化を許容）。
- hi バイト上位 4 bit が非ゼロなら破棄。
- **角度差分の妥当性ゲート**を巻き戻し計算の前に実施。最大追従速度 8192 counts/s（2.0 wheel rps、運用最大 0.6 rps の約 3.3 倍）+ 8 counts 余裕を超える飛びを棄却。
- **AlphaBeta 予測残差ゲート**（0.10 rad ≈ 65 counts）で、速度飛びを生む外れ値を棄却。予測はフィルタ位置ではなく最後に採用した正確な角度 `angleRad()` を基準にし、`seed`/`reseed`/`resetOdometry` 後の最初の有効差分で速度をブートストラップ（反転設定時は符号も反転）してから残差ゲートを有効にする。0.6 wheel rps（運用最大）ステップの過渡残差ピーク ~0.079 rad を許容し、10 ms で +80 counts のスパイク（残差 ~0.127 rad）は棄却する。
- 棄却・I2C 失敗は **tick 単位**で連続 3 回（100 Hz で約 30 ms）で `as5600_ok=false`、フィルタ速度クリア、速度 0（既存挙動維持）。復帰時は `reseed` で速度 0・ゲート迂回し、次の有効差分で速度を再獲得する。
- バスエラーが 3 tick 連続したら **I2C バス復旧**: SCL 9 パルス（5 µs 半周期）+ STOP → `Wire.end()` / `begin(100 kHz)`。バス応答がある失敗（corrupt/inconsistent 読み）では連続バスエラー数をリセットする。AS5600 CONF ファストモード再設定は次の正常読みで実施し、復旧 tick のミューテックス保持を延ばさない。CONF は 2 回読みが一致したときだけ更新し、ノイズで化けた 1 バイトを書き戻さない。`Wire` 操作は Core 0 タスク内・既存ミューテックス保持で行う。
- `#AS5600` 行末尾にエラーカウンタを追加: `nack= corrupt= mismatch= jump= resid= rec=`（既存トークンは変更しない）。`corrupt` は上位ニブル不正の読取り回数、`mismatch` は一致ペアが取れなかった tick 数。

## 構造

- 新規 `include/sl_encoder_guard.h` / `src/sl_encoder_guard.cpp`（Arduino 非依存・native テスト可能）:
  - `bool as5600BytesValid(uint8_t hi, uint8_t lo)`
  - `int16_t as5600ShortestDeltaCounts(uint16_t from, uint16_t to)`
  - `int findConsistentAngleSample(const uint16_t* samples, int count, int tolerance_counts)`
  - `class As5600Tracker`: 生 raw 値の検証済み系列から、巻き戻し・角度・AlphaBeta 速度・残差ゲートを担当。`seed` / `update` / `reseed`（I2C 断後の再同期、ゲート迂回・速度 0）/ `resetOdometry` / `setInvert`。
- `src/sl_board.cpp`: I2C 読み・一致確認・リトライ・バス復旧・カウンタ・アトミック公開を担当。既存のオドメトリ計算は `As5600Tracker` に移す。
- `include/sl_config.h`: 上記定数を 1 箇所に集約（R2）。`kI2cClockHz=100000`。
- `src/sl_drive.cpp` の `printEncoderStatus()` にカウンタ出力を追加。

## 決定事項（実装者へ）

| 項目 | 値 | 根拠 |
|---|---|---|
| `kI2cClockHz` | 100000 | 20 cm・ノイズ余裕優先。100 Hz 周期に十分 |
| `kAs5600ReadAttempts` | 3 | 2-of-3 一致（最初の 2 回一致で早期採用） |
| `kAs5600ReadMatchToleranceCounts` | 4 | 100 kHz で 2 回読みの間の最大変化 ~1.1 counts（0.6 rps 時）+ 余裕 |
| `kAs5600MaxTrackCountsPerSec` | 8192.0 | 2.0 wheel rps × 4096 counts/rev。運用最大 0.6 rps の約 3.3 倍 |
| `kAs5600TrackSlackCounts` | 8.0 | 量子化・読み間隔の余裕 |
| `kAs5600ResidualGateRad` | 0.10 | 約 65 counts。0.6 wheel rps ステップの AlphaBeta 過渡残差ピーク ~0.079 rad を許容し、10 ms で +80 counts のスパイク（残差 ~0.127 rad）は棄却する |
| `kAs5600FailStreak` | 3 | 100 Hz で 30 ms。既存挙動維持 |
| `kAs5600BusRecoveryFailStreak` | 3 | 3 tick 連続 NACK/タイムアウトで復旧 |
| `kI2cTimeoutMs` | 5 | 既存 `setTimeOut(5)` を維持 |
| `kI2cRecoverSclPulses` | 9 | I2C バス復旧の標準（最大 9 ビット） |
| `kI2cRecoverHalfPeriodUs` | 5 | 100 kHz 相当 |

数値の一部は物理計測前の仮値。実機 20 cm ケーブルでエラーカウンタを確認して確定する（`★要確認★`）。

## 未決定・実装者に残すこと

- なし（ファイル名・公開 API・テスト観点は上記で固定）。
