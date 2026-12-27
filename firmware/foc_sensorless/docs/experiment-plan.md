# Sensorless FOC 実機計測 実験計画 (LA8308 90KV + MKS ESP32 FOC V2.0)

> 作成: 2026-12-03。対象ファーム: `firmware/foc_sensorless` v0.2.0 (`4a977fb`)。
> 数値の正本は `include/sl_config.h` / `src/sl_state_machine.cpp`。本書は手順と判定基準のみ。
> 判定語彙は AGENTS.md §7 に従う（**要確認** / **✗未検証** / **実測** / **一次情報で確認**）。

---

## 0. 前提（今回の制約）

| 装置 | 状態 |
|---|---|
| MKS ESP32 FOC V2.0 + LA8308 90KV | 実機 ✓ |
| 12 V 6 A 定電流ベンチ電源 | 前提（`sl_config.h` の全ガードがこの前提） |
| AS5600 (1/20 減速後ホイール軸) | 前提 |
| USB シリアル | **未接続**（`/dev/ttyACM*` `/dev/ttyUSB*` なし, 2026-12-03 17:07） |
| 電流プローブ / オシロ | **無しで進められるよう設計**（全判定値をファーム内蔵センサで取得） |

**安全の絶対条件**: Step 4 に入るまで**ホイールを浮かせ、非使用チャネルのモータ 3 相リードを外す**。
`GPIO12` ENABLE は M0/M1 共有で、非使用チャネルの PWM が LOW パークされると、その側の 3 相が
短絡ブレーキになる（`README.md` の注意、`sl_config.h:37-41`）。

---

## 1. 計測対象（README「Hardware Measurements Required」の 9 項目）

README の表をそのまま並べ、本計画での**取得方法**と**現在のコードで取れるか**を示す。

| # | 項目 | コマンド | 合格基準 | コードで取れる? |
|---|---|---|---|---|
| M1 | 1ch `loopFOC()` 周波数 | `3 5.0` → `?` | **≥ 3,000 Hz**（20PP@12rps=240Hz電気） | ✓ `#BOOT ... loopFOC=NNNNNHz` |
| M2 | INA240A2 ゼロ点・3相分配 | `1` | zero ≈ 0.00 A、駆動相 ≈ 2×帰還相、peak < 3.3 A | ✓ `#STEP1 ...` 直列 |
| M3 | `R_ph` `Ld` `Lq` 極対数 | `2 0.22` | R_ph 0.08–0.18 Ω、Lq 0.040–0.100 mH、PP=20 か 21 | ✓ `#STEP2 OK` に R_ll/R_ph/Ld/Lq |
| M4 | 電流 PI 自動調整 `Pq Iq Tf` | `3 5.0` → `A` | bw = loopFOC の 6%、鳴り無し | ✓ `#TUNE_CUR OK` |
| M5 | ハンドオフ `phase_deg` とトルク連続性 | `3 5.0` → CSV | 速度ディップ・チャタ無し | ✓ CSV `phase_deg`（20 Hz） |
| M6 | AS5600 磁石状態と符号 | `E` → `3 3.0` | `MD=1 ML=0 MH=0`、`wheel_rps` 符号一致 | ✓ `#AS5600 ...` |
| M7 | 1/20 ギア バックラッシュ反転時間 | `4 0.25`→`4 -0.25` CSV | `cmd_m_rps` 反転→`wheel_rps` 反転 < 300 ms | ✓ CSV（20 Hz 分解能 50 ms） |
| M8 | 負荷時 soft fallback + 6WD 電力上限 | `4 0.30` `B 0.85` + 手で負荷 | fallback 後も滑らず保持、供給 < 0.85 A/輪、VIN > 10.0 V | ✓ CSV `ibus_a` `ilim_a` |
| M9 | *（README 表外）* 実機配線の安全化 | — | EN ピン → GND で安全停止 | 手動 |

★ **M9 は README に無いが、配線する前に必ず確認する**（§4 に記載）。

---

## 2. コードを読んで確認した「計測前に直すべき / 注意すべき」点

すべて `file:line` 付きで一次情報を確認済み。★印は**実機で危険になりうる**もの。

### ★A. Step 3 の `#STATE` 待ち（`3` 押した → `ALIGN_LOCK`）を手順書にしてはいけない

`src/sl_drive.cpp:521-527` は `state_changed` のときだけ `#STATE` を出すが、
`722` 付近の `stop()` が `sm_.reset()` で `state_ = IDLE` にする。
すると最初の `sm.step()` が `IDLE → ALIGN_LOCK` を出し、直後に `state_changed` で
1 回だけ出る。**コード上は出る**。ただし 20 Hz CSV の `state` 列のほうが確実なので、
**判定は CSV の `state` 列で行う**（`driveToClosedLoop()` 相当のシーケンスは `test_main.cpp:12-25` にも明記）。

→ 修正不要（README の手順 3 の読み方を CSV 基準に確定する場合のみ）。

### ★B. `4 <w_rps>` を 0.35 以下で打つとスタートしない（危険な落とし穴）

`src/sl_state_machine.cpp:13` `kCmdZeroEpsRadS = 0.5f`（**motor** rad/s）で、
`4` のコマンドは `wheel_rps × 20 × 2π` に変換される（`src/sl_drive.cpp:444`）。
したがって **`4 0.0039` rps 未満 = 止まったまま扱い**。`4 0` は IDLE のまま無反応に見える。

| コマンド | motor rad/s | 動作 |
|---|---|---|
| `4 0.10` | 12.6 | OPENLOOP_RAMP（I/f）→ 7.5 RPM 未満なので閉ループ禁止 |
| `4 0.30` | 37.7 | I/f → 11.5 wheel RPM 付近でハンドオフ → CLOSEDLOOP_OBS |
| `4 1.00` | 125.7 | 起動時からハンドオフ目標、閉ループ入る |

→ **M7 の反転テストは `4 0.25` → `4 -0.25` で行う**（README どおり）。`4 0` は使わない。

### ★C. 重い負荷で I/f が 15 s 続くと、**起動失敗で再起動**する（ちらつき・急加速）

`src/sl_state_machine.cpp:392-418`:
`state_ == OPENLOOP_RAMP` かつ
(a) 閉ループ条件（observer 速度 ≥18 rad/s, wheel ≥0.95 rad/s, 位相収束）が満たされない、
(b) `state_enter_ms_` から `kStartupTimeoutMs` (4000 ms) 経過、
→ `resync_count_++`、`ALIGN_LOCK` へ落ちる。4 回で
`FaultReason::STARTUP_TIMEOUT`（FAULT ラッチ）。

`state_enter_ms_` の更新条件は `wheel_meas ≥ 0.15 wheel rad/s`（`climbing_progress`）なので、
ホイールが 1.4 wheel RPM 相当で回っていれば延命される。**逆に、重くて実質 1.4 RPM 未満しか出ない
負荷では 4 秒ごとに ALIGN_LOCK（= I/f 停止）/再加速を繰り返す。**

→ **M8 の手負荷は「実質 1.5 RPM 以上回し続けられる」強さ**に留める。
  それ以上の負荷をかけたい場合は、先にコード修正（§5 の F1）が必要。

### ★D. Step 3（M1/M4/M5）が仕様上スピンしない（`3 5.0` の前提が崩れる）

`src/sl_state_machine.cpp:322-329`（ALIGN_LOCK）と `:355-360`（OPENLOOP_RAMP への遷移時）は
どちらも `out.motor_target_rad_s = 0.0f` を返す。状態機械の外で `last_out_` から `motor_.move()` する
ので、**`kAlignLockMs`(100 ms) + 最初の 20 ms ポーリングの間は速度 0、つまり I/f の電気角が進まず
ロータは回らない**。その後 `openloop_total` は来るが、`3 5.0` が「即スピン」を期待する README の手順 3 と
ずれる。

→ 実機で `#STATE OPENLOOP_RAMP` が出た直後に回るか確認が必要（§4 の P1）。回らないなら F2。

### E. `#STEP2 OK` の `L_ph(Lq)` は `axis_inductance.q` のコピー（独立 2 回の計測ではない）

`src/sl_drive.cpp:382-398`。Ld と Lq が同じ値として出るのは仕様どおり（`Ld = Lq` の初期化）。
**Ld ≠ Lq の判定には使えない**。M3 は「R_ph と Lq の妥当性」止まりにする。

### F. 電流 PI の帯域幅は loopFOC < 500 Hz だと既定 250 Hz に固定される

`src/sl_drive.cpp:112-117`: `loop_hz > 500` のときのみ 6% 比例。M1 で 3 kHz を下回った場合でも
自動調整は 250 Hz で走るので、**`#TUNE_CUR OK bw=250Hz` という出力は「正しく調整された」意味ではない**。
M4 の判定は `loopFOC=` の値とセットで読む。

### G. `kStartupTimeoutMs = 4000` に対し README は 15 s 警告前提

`kMaxClimbingOpenLoopMs = 15000`（`sl_config.h:152`）はクランプ中でも
`climbing_progress`（wheel ≥ 0.15 rad/s）が成立している間しか時計が進まない。
そのため `#WARN observer not locked after 15s` は**実質ほぼ出ない**。M5 の判定にこの WARN を使わない。

---

## 3. 計測の順序（1 回のサイクル）

```text
P0 配線チェック（電源OFF、目視+テスタ）
  └ P1 ENピン安全確認（★ 最重要、M9）
      └ S1 ファーム書き込み + 起動ログ確認
          └ M1  loopFOC 周波数       ← ここが 3 kHz 未満なら後続の意味が変わる
              └ M2  電流ゼロ点・3相
                  └ M3  R/Lq 自動計測
                      └ M4  電流PI 自動調整
                          └ M6  AS5600 状態・符号
                              └ M5  ハンドオフ位相・トルク連続性（3 5.0）
                                  └ M7  バックラッシュ反転（4 0.25 ↔ -0.25）
                                      └ M8  負荷時 fallback + 6WD 電力（4 0.30, B 0.85）
```

各 Step の前に必ず `S`（停止 & フォルトクリア）。**全 Step 中、片手は電源スイッチに置く**
（ファームのウォッチドッグは 500 ms、`sl_config.h:194`、最大値ではない）。

---

## 4. 各ステップ詳細

### P0 配線（電源 OFF）

1. M0/M1 どちらで測るか決定（既定 `sensorless_m0` = M0 側）
2. **非使用チャネルのモータ 3 相リードを基板から外す**（★B/README 注意）
3. ホイールを浮かせる（ジャッキ等）
4. 12 V 電源は**定電流 6 A**に設定し、**ON 前に**この制限を確認
5. AS5600 を I2C（SDA 19 / SCL 18）、磁石の同心を確認
6. VIN 分圧（GPIO13、比率 8.5）配線確認

### P1 EN ピン安全確認（★M9・電源 ON 前）

`SlGuard` は `GPIO12` を OUTPUT・LOW にし、`armed_` のときだけ 10 ms ごとにカウントを進める。
**armed でない限り LOW を維持し、トリップ時は直接レジスタで LOW**（`src/sl_guard.cpp:13-23`）。
MKS ESP32 FOC V2.0 のドライバ EN の論理を**実測で決着**する。

判定手順:
1. モータ相リードを**外した状態**で電源 ON、`S` を送る
2. GPIO12 = LOW のとき、ドライバが**停止**であることを目視確認（LED / 反発なし）
3. 30 秒放置して何も温まらないことを確認

→ **ドライバ EN が active-LOW（LOW で駆動）なら、このファームは反転が必要（F3）**。
  モータリード接続前に必ず決着させる。★要実機★

### S1 書き込み

```bash
cd firmware/foc_sensorless
pio run -e sensorless_m0                                  # ビルド（本セッションで確認済み）
ls /dev/serial/by-id/                                     # ★ USB 接続後に確認
pio run -e sensorless_m0 -t upload --upload-port /dev/serial/by-id/<ID>
pio device monitor -b 115200                              # もしくは別端末で minicom
```

起動ログの確認項目:
- `#BOOT foc_sensorless v0.2.0 ch=M0 mode=HYBRID_OBS vin=..V loopFOC=..Hz` が出る
- `#PARAMS PP=20 R=0.1100ohm L=0.0631mH KV=90.0 Ilim=2.00A Vlim=5.50V OLi=2.00A Ibus=2.50A`
- `#CS_ALIGN OK`（VIN<10 V なら `#NOTE VIN < 10V ... CS alignment deferred`）

### M1 loopFOC 周波数

```
3 5.0     ← なぜ Step3 か: CLOSEDLOOP か OPENLOOP かで ADC 読み数が変わる（sl_drive.cpp:622-624 直下）
?         ← #BOOT ... loopFOC=NNNNNHz
```

判定: **≥ 3000 Hz**。未満なら §5 F4（二重励磁削減）を検討、それでも駄目なら Plan B（`openloop_m0`）へ。
**2ch 同時（M0+M1）は 8× ADC/tick になるので 1ch の 3 kHz 到達が前提条件**。

### M2 電流ゼロ点・3 相

```
1
```

- `#STEP1 ZERO_OFFSET ia=.. ib=..` → |値を 0.05 A 以内？
- `#STEP1 DRIVE_A/B/C @0.22V ia=.. ib=.. ic_est=.. ratio=..`
  → 駆動相 ≈ 2×帰還相（ratio ≈ 2.0）、peak < 3.15 A
- 1 相だけ値が著しく低い → その相の FET かシャント配線を疑う

### M3 R/Lq 自動計測

```
2 0.22     ← ロータを手（またはクランプ）で固定
```

- `#STEP2 OK R_ll=.. -> R_ph=.., L_ph(Lq)=.. mH (Ld=.. Lq=..)`
- R_ph が 0.08–0.18 Ω にあるか。0.030 Ω 以下なら**接触抵抗を疑う**（`characteriseMotor` は
  2×している。`sl_drive.cpp:377-381`）
- `#WARN STEP2 outside LA8308 ...` が出たら**既定値のままのほうが安全**。`R`/`H` 手動設定は
  計測が信用できないときのみ

### M4 電流 PI 自動調整

```
3 5.0      ← 回した状態で
A          ← 実測 loopFOC で再調整（sl_drive.cpp:107-145）
```

- `#TUNE_CUR OK bw=NNN Hz (loopFOC=NNNN Hz) Pq=.. Iq=.. Tf=..`
- 判定: `bw = 0.06 × loopFOC`（120–400 Hz クランプ）。`loopFOC` と整合しているかが肝（§2-F）
- 耳で鳴き（キーキー/ヒュイ）が無いか。あれば `bw` を手で下げる (`A <Hz>`)

### M6 AS5600

```
E          ← #AS5600 i2c=1 MD=1 ML=0 MH=0 raw=NNNN wheel_rad=.. wheel_rps=.. nack=0 corrupt=0 mismatch=0 jump=0 resid=0 rec=0
3 3.0      ← ゆっくり回す
F          ← 符号が逆だった場合に反転
```

判定: `MD=1`（磁石検出）、`ML=0`（弱くない）、`MH=0`（強すぎない）。
`wheel_rps` 正負が `cmd_m_rps` と同符号になること。逆なら `F` で反転し、その後 **必ず再起動**
（`kInvertWheelEncoderDefault` はコンパイル時定数なので永続化されない。`sl_config.h:120`）。

### M5 ハンドオフ位相・トルク連続性

```
3 5.0
```

CSV（20 Hz）`t_s,state,cmd_m_rps,obs_m_rps,wheel_rad,wheel_rps,iq,id,vq,ipeak,trim,phase_deg,ibus_a,ilim_a`
を 30 秒録る。

判定:
- `state` 列が `ALIGN_LOCK → OPENLOOP_RAMP → CLOSEDLOOP_OBS` と進む（`#STATE` ではなく CSV で）
- 遷移前後で `obs_m_rps` と `wheel_rps` が**落ちない**（ディップ < 10%）
- 遷移直後に `#SOFT_FALLBACK -> I/f` が連発しない
- `phase_deg` が +15〜+110°（正転帯、`sl_config.h:138-139`）で安定

→ 遷移時に**速度ゼロ固定 120 ms があるか**（§2-D の F2 判定）。あれば `#STATE OPENLOOP_RAMP`
  直後の `wheel_rps` が 0 のまま 100 ms 以上続く。

### M7 バックラッシュ反転

```
4 0.25     ← 30 秒回す
4 -0.25    ← 反転
```

判定: CSV で `cmd_m_rps` の符号反転時刻から `wheel_rps` の符号反転時刻までが **< 300 ms**
（`kReversalGraceMs`、`sl_config.h:164`）。300 ms を超えると `#RESYNC` 誤爆 → `ALIGN_LOCK` →
4 秒タイマ扱いで `STARTUP_TIMEOUT` リスク（§2-C）。

### M8 負荷時 fallback + 6WD 電力

```
B 0.85     ← 6WD 共有 12V 6A を想定したバス電流上限
4 0.30
```

- 手で軽く押さえ、`wheel_rps` が 0.78 rad/s（≈7.5 wheel RPM）を下回るまで負荷をかける
- `#SOFT_FALLBACK -> I/f` が出て**止まらずに持ちこたえる**こと
- **注意**: 実質 1.5 wheel RPM 未満の強い負荷を 4 秒以上続けると §2-C で再起動する
- CSV の `ibus_a` が 0.85 A 以下、`ilim_a` が絞られていること、`?` の `vin=` が 10.0 V 以上

---

## 5. 事前に直す候補（実験の前後どちらでも。★の順に対応）

| # | 問題 | 影響 | 対応 | 判断 |
|---|---|---|---|---|
| **F1** | 重負荷で I/f 4 秒 → `ALIGN_LOCK` → 再加速（§2-C） | M8 の実質上限が「1.5 wheel RPM 以上回せる負荷」に制限される | `climbing_progress` のしきい値 0.15 rad/s を 0.04 rad/s に下げ、`state_enter_ms_` を延命する | **必須ではない**。負荷を弱くすれば回避可能 |
| **F2** | ALIGN_LOCK/遷移で 120 ms のゼロ速度（§2-D） | `3 5.0` の立ち上がり遅延。I/f の電気角が進まない | `motor_target_rad_s` を `ramp_vel_rad_s_` に置き換える | 実機で P1 判定後に決める |
| **F3** | EN 極性が不明（§4 P1） | **active-LOW ならドライバ常時 ON = 危険** | 実測で決定し `SlGuard` の出力極性を合わせる | ★**配線前に必須** |
| **F4** | `loopFOC` が 3 kHz 未満の場合 | 電流 PI の帯域や観測器の精度 | Plan B（`openloop_m0`）へ、または 2ch を分ける | M1 の実測次第 |

F1–F2 は**計測を阻害しない**。F3 だけは配線前のゲート。

---

## 6. 記録フォーマット

実測ごとに 1 行。空欄は `★要確認★` のまま残す（値を推測で埋めない、AGENTS.md R4）。

| ID | 実施日 | 生ログ（ファイル名） | 生値 | 判定 | メモ |
|---|---|---|---|---|---|
| P1 | | | `★要確認★` | `★要確認★` | 12V 投入時 `#CS_ALIGN OK`、実測 EN 極性は active-HIGH として動作中 |
| M1 | 2026-12-03 | シリアル | `loopFOC = 6,536 / 10,870 Hz`（Plan A）、`11,765 Hz`（Plan B） | ✓ 合格 | 3,000 Hz 基準を大きく上回る。1 ボード 2ch Plan B にも余裕あり |
| M2 | 2026-12-03 | シリアル | zero `-0.001 / -0.000 A`、DRIVE_A 1.568 A / 比 2.21、peak 1.57 A | ✓ 合格 | INA240A2 配線・シャント正常 |
| M3 | 2026-12-03 | シリアル | `R_ll 0.1519 → R_ph 0.0760 Ω`、`0.1467 → 0.0734 Ω`、`Ld 0.0450 / Lq 0.0722 mH` | ✓ 確定 | 2 回再現。`sl_config.h` 既定値を `0.075 Ω / 0.071 mH` へ更新 |
| M4 | 2026-12-03 | シリアル | `bw = 120–400 Hz` 動作。ただし `U >= 1.8 A` で `OC_HARD` | △ 制約あり | `R_ph = 0.074 Ω` でマージンが狭いため `U <= 1.5 A` を既定化 |
| M5 | 2026-12-03 | シリアル | Plan A: `CLOSEDLOOP_OBS` 到達するが保持不可（`id=4.65 A → OC_HARD`） | ✗ Plan A 不成立 → **Plan B 採用** | `kMotionDownsample=0` で到達したが 2–8 rps 全域で発散。Plan B はハンドオフ不要 |
| M6 | 2026-12-03 | シリアル | `i2c=1 MD=0 ML=1 MH=0`、符号反転（cmd +3.00 vs wheel -3.70） | ✓ 符号確定（ギャップ `★要確認★`） | `kInvertWheelEncoderDefault = true` 反映済。本番時は磁石ギャップ 1–2 mm に詰める |
| M7 | | | `★要確認★` | `★要確認★` | 1/20 減速機組み付け後に Step 4 で実施 |
| M8 | | | `★要確認★`（無負荷 6.5 rps で DC 0.97 A） | `★要確認★` | 1/20 減速機組み付け後に `4 0.30` + `B 0.85` で実施 |

---

## 7. 実機で確認したこと（2026-12-03 の計測セッション）

### 7.1 書き込みと起動（実測）

| 項目 | 結果 | 出所 |
|---|---|---|
| 書き込み先 | `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`（CH340, `1a86:7522`） | `udevadm info` |
| 書き込み | `Wrote 414368 bytes ... Hash of data verified.` | `pio run -t upload` |
| ビルド | `sensorless_m0` SUCCESS、Flash 31.6% / RAM 7.7% | `pio run -e sensorless_m0` |
| native テスト | 11/11 PASS | `pio test -e native` |
| 起動（12V 未投入） | `vin=4.73V loopFOC=0Hz`、`#NOTE VIN < 10V ... CS alignment deferred` | シリアル |
| 起動（12V 投入後） | `vin=12.16V`、**`#CS_ALIGN OK`** | シリアル |
| 電源投入時のリセット | `rst:0x1 (POWERON_RESET)` — 12V 投入で ESP32 がリセットする（正常動作） | シリアル |

**`#CS_ALIGN OK` は「INA240A2 → ADC 経路とシャント配線が生きている」ことの実測証拠**。
起動時の `MOT:Enable driver.` は `sl_drive.cpp:190-197` の `motor_.init()` 由来。

### 7.2 AS5600 の状態（★重要: MD=0 でも角度は読める）

実測（2026-12-03、M0 側、磁石を近くに置いた状態）:

```text
#AS5600 i2c=1 MD=0 ML=1 MH=0 raw=2558 wheel_rad=4.763 wheel_rps=0.455 nack=0 corrupt=0 mismatch=0 jump=0 resid=0 rec=0
```

| 判定項目 | 実測値 | 解釈 |
|---|---|---|
| I2C | `i2c=1` | SDA 19 / SCL 18 配線は正常 |
| 磁石検出フラグ | `MD=0` | 磁界が AS5600 の「検出」しきい値に達していない |
| 弱磁界フラグ | `ML=1` | 磁界が弱い側に振れている |
| **角度データ** | `raw` が `3556 → 380 → 137 → 1387 → 2558` と 3425 counts 変化 | **回転を正しく追従している** |

**結論**: `MD=0 ML=1` は「磁石が無い」ではなく「磁界の強さがフラグしきい値を下回っている」。
角度値は正常に読めているので、**Step 3 / Step 4 の速度制御の入力としては使える**。

**`MD` は制御経路のどこにも入っていない（コードで確認済み）**:
- `runStep4WheelRps()` は `as5600Ok()` / `as5600Alive()` を見る（`sl_drive.cpp:437`）
- `as5600Ok()` は `as5600_ok_` を返すだけ（`sl_board.h:35`）
- `as5600_ok_` は `readRawAngle()` の成功/失敗で更新される（`sl_board.cpp:83-94`）。**`STATUS` レジスタは読んでいない**
- `MD/ML/MH` は `readMagnetStatus()` → `printEncoderStatus()`（`E` コマンド）の**表示専用**

→ **`MD=0` のまま Step 4 まで実行できる。** 計測を止める理由にならない。

**`foc_rover` と同じレジスタ・同じビット（`0x0B`, MD=0x20, ML=0x10, MH=0x08）** を使っており、
`foc_rover/include/foc_config.h:94-97` と一致する。新規のバグではない。

**「前は `MD=1` だった」との差は、磁界の強さのみ**。磁石ギャップ（AS5600 表面から磁石まで
1〜2 mm が目安）と軸同心が原因の候補。

### 7.3 配線の実態（計測開始時点）

| チャネル | モータ | エンコーダ | 備考 |
|---|---|---|---|
| **M0** | 3 相接続あり | AS5600 あり（`i2c=1`） | 今回の計測対象 |
| **M1** | 無し | 無し | 空き |

**M1 が空いている間は、`sensorless_m0` の LOW パーク（`sl_drive.cpp:150-156`）による三相短絡ブレーキは無害**。
M1 にモータを繋ぐと、`GPIO12` 共有 ENABLE（`sl_config.h:41`）で M0 の Step 実行と同時に
M1 のドライバも ON になり、M1 側が短絡ブレーキのまま発熱する。
→ **2ch 同時駆動の実装前に M1 へモータを繋がないこと。**

### 7.4 2ch 同時駆動の現状（将来要件）

ユーザー要求: 「1 枚の基板で M0/M1 を同時に回したい」。

`firmware/foc_sensorless` は **`FOC_ACTIVE_CHANNEL` で 1ch を選ぶ前提**（`sl_config.h:11-17`）で、
- 非選択チャネルは PWM を LOW パーク
- 状態機械・電流ループ・観測器は 1 つだけ

→ **現状では 2ch 同時は不可**。先例は `firmware/foc_rover/`（`foc_config.h:50`
「Simultaneous dual-channel drive is enabled」）で、2ch 同時の保護ロジックがある。

推奨順序: **先に 1ch の計測を完了 → その後 2ch 化**。理由は、`R_ph`・`Lq`・極対数・`loopFOC()`
周波数は 1 モータで測れば両方に使え、2ch 化のバグと計測ミスを切り分けられるから。

### 7.5 Plan A vs. Plan B 評価結果と対策（2026-12-03）

#### 1. `kMotionDownsample = 4 → 0` の効果と Plan A の見切り

- `FOCMotor::move()` の早期リターンにより、`kMotionDownsample = 4` では開ループ電気角が `loopFOC / 5 = 1,307 Hz` でしか更新されず、76.4 Hz 電気角で **21.0° の段差** が発生していた（`kPhaseJitterMaxRad = 15°` を原理的に超過）。
- `kMotionDownsample = 0`（段差 4.2°）へ変更した結果、`CLOSEDLOOP_OBS` への遷移自体は成立した。
- しかし閉ループ保持は **2.0〜8.0 rps・`bw` 120/250/400 Hz の全条件で不成立**（`obs: 3.90 → 1.60 → 0.34`、`id = 4.65 A` → `OC_HARD`）。
  - 主因①: `3 3.0` では `OPENLOOP_RAMP` が `3.82 rps` まで上げた直後に目標 `3.00 rps` へ落ちるため、切替瞬間に負トルク（ブレーキ）が掛かり低 BEMF 領域へ失速する。
  - 主因②: `MXLEMMINGObserverSensor` の積分器（`flux = ∫(Uα − R·Iα)dt`、±`flux_linkage` クリップのみ）にドリフト補正がなく、`R_ph = 0.074 Ω` の低電圧域では EG2133 デッドタイム誤差（約 0.2 V）が支配的になる。
- **結論**: このハード構成では **Plan A を不採用とし、Plan B（`openloop_m0` / `openloop_m1`）を本番候補に確定**。

#### 2. Plan B（`openloop_m0`, `V 8.0`, `U 1.5`）の実測エンベロープ

| モータ速度 | 結果 | 速度誤差 | 直流供給電流（1輪） | 備考 |
|---|---|---|---|---|
| 2.0 rps | **OK** (1/1) | +0.1% | 0.18 A | |
| 3.0 rps | **OK** | +0.1% | 0.28 A | 25 秒連続安定（`wheel_rps` 2.94–2.97） |
| 4.0 rps | **OK** | +0.1% | 0.47 A | |
| 5.0 rps | **OK** | +0.5% | 0.76 A | `U 1.8` に上げると `OC_HARD` |
| 6.0 rps | **OK** (3/3) | +0.4% | — | 6WD 運用上限の推奨値（車輪 ~18 RPM） |
| 6.5 rps | **OK** (2/2) | +0.2% | 0.97 A | 6 輪合計 `5.8 A` で 12 V 6 A 電源の上限付近 |
| 7.0+ rps | **不安定 / 不可** | — | — | 電気角 140–160 Hz での電流リップル・同期振動（8 rps 相電圧ピーク BEMF は 3.08 V / 線間 5.33 V） |

#### 3. 反映した対策と運用上の注意

- **既定値を Plan B + 安全電流へ更新**: `platformio.ini` の `default_envs = openloop_m0`、`sl_config.h` の `kOpenLoopCurrentDefaultA = 1.5f`、`kCurrentBwDefaultHz = 150.0f` に変更（`U >= 1.8 A` でのオーバーシュート `OC_HARD` を防止）。
- **CH340 DTR リセット対策**: シリアル再接続ごとに ESP32 がリセットされ RAM 設定が消えるため、実測値（`R_ph=0.075 Ω`, `Lq=0.071 mH`, `kInvertWheelEncoderDefault=true`, `kMotionDownsample=0`, `U=1.5 A`）はすべて `sl_config.h` に永続化済み。
- **次のステップ**: 1/20 減速機を組み付けた状態で M7（バックラッシュ反転時間）・M8（手負荷＋`B 0.85` 6WD 電力上限）を計測し、その後 `umeonigiri_foc_bridge` 向け 2ch 化へ進む。

## 8. 未検証のまま残すこと

- 1/20 ギアの実減速比（20 は仕様値。`kGearRatio` の一次情報は社内仕様のみ）
- AS5600 の実際の取付向き・磁石ギャップ
- MKS 基板の INA240A2 実装（シャント 10 mΩ ×50 → ±3.3 A は基板仕様。`sl_config.h:67-69`）
- LA8308 極対数が 20 か 21 か（36N40P=20 が一次情報。実機個体が 40P かは未確認）

---

## 9. v0.4.0（Active-Flux Ortega + 適応 I/f + AS5600 融合）追加実機計測項目（`★要確認★`）

> 追加: 2026-12-07。対象ファーム: `firmware/foc_sensorless` v0.4.0（`ab2a0e3`）。
> native 単体テスト（16/16）および ESP32 5 環境ビルドは通過済み。実機ベンチ計測は **✗ 未検証**。

### 9.1 計測項目一覧（M10–M15）

| ID | 計測・チューニング項目 | コマンド / 手順 | 合格基準 | 現状 |
|---|---|---|---|---|
| **M10** | EG2133 実効デッドタイム補償電圧 `D <V>` & 寄生抵抗 `kExtraResistanceOhms` | `sensorless_m0` で `3 3.0` / `3 5.0` を回し、`D 0.10`〜`D 0.30` を 0.05 V 刻みで探索 | `CLOSEDLOOP_OBS` を 30 秒以上保持し、`id` が 0 A 付近（`|id| < 0.25 A`）、`obs_m_rps` と実速度の差 < 2% | `★要確認★`（仮既定 `D=0.20 V`, `R_extra=0.025 Ω`） |
| **M11** | Active-Flux Ortega ゲイン `G <rad/s>` & 低速ロック下限 | `sensorless_m0` で `3 3.0` → `3 2.5` → `3 2.0`（必要に応じ `G 600`〜`2000` 調整） | 2.5 rps で段差なく `CLOSEDLOOP_OBS` へ遷移・保持。2.0 rps まで発散・チャタ無し | `★要確認★`（仮既定 `G=1200 rad/s`） |
| **M12** | Plan B 強化版（アクティブダンピング + 非干渉 FF）の 7.0+ rps 上限 & 過電流余裕 | `openloop_m0` で `3 6.5` → `3 7.0` → `3 8.0` → `3 9.0`（および `U 1.8` 短時間確認） | 7.0+ rps で同期共振・`OC_HARD` が出ないこと。速度精度 ±0.5% 以内 | `★要確認★`（v0.3.0 は 7.0 rps で不安定） |
| **M13** | 100 Hz AS5600 $alpha	ext{-}eta$ フィルタ + 外ループ低帯域 PI トリム | 1/20 減速機組み付け後、`sensorless_m0` で `4 0.15`（3.0 motor rps）→ `4 0.30` | `wheel_rps` の定常誤差 ≈ 0、`trim` にバックラッシュ起因の周期ハンチング無し | `★要確認★`（仮既定 `kOuterVelP=1.2`, `I=3.0`） |
| **M14** | 急負荷時の高トルク追従・適応 I/f 先読み・ソフトフォールバック | `4 0.20` + `B 0.85` で手負荷をかけ減速 → 負荷除去 | ①閉ループ保持中は脱調せず高トルク維持、②`wheel_rps < 0.50 rad/s` で滑らかに `#SOFT_FALLBACK -> I/f`、③負荷除去後に再ロック | `★要確認★` |
| **M15** | Core 0 I2C 分離 + ADC キャッシュ後の `loopFOC()` 実測周波数 | `sensorless_m0`（`3 5.0`）および `sensorless_front` / `openloop_front` 実行中に `?` | 1ch **≥ 8,000 Hz**（2ch ≥ 4,000 Hz）、I2C 読み取りによる音鳴り・電流スパイク無し | `★要確認★` |
| **M16** | パルス IPD（0 rpm 初期磁極推定）& NVS 保存・OVP 保護（v0.5.0） | 停止状態で `X` を実行（角度再現性確認）、調整後に `Q` → 再起動して `#NVS_LOADED` 確認 | `#IPD valid=1 conf>=0.05` で 6 ベクトルに明瞭な突極差が出ること。発進時の逆転ガクつき減少。`Q` 後に再起動しても `R/L/D/G` が保持されること | `★要確認★` |

### 9.2 実施順序（推奨）

1. **M15（周波数確認）→ M12（Plan B 高速域）**: 先に `openloop_m0` で 7〜9 rps の安定化と FF・アクティブダンピングの効きを確認（安全・再現性高）。
2. **M10 → M11（Active-Flux Ortega 閉ループ同定）**: `sensorless_m0` を書き込み、無負荷 `3 3.0` / `3 5.0` で `D <V>` と `G <rad/s>` の最適値を確定し、`sl_config.h` の既定値へ反映する。
3. **M7 → M13 → M14（1/20 ギア組み付け後）**: ギア後のバックラッシュ反転時間（M7）を測ったうえで、外ループ PI（M13）と負荷時トルク・フォールバック（M14）を仕上げる。

### 9.3 v0.4.0 実測記録表

| ID | 実施日 | 生ログ（ファイル名） | 生値 | 判定 | メモ |
|---|---|---|---|---|---|
| M10 | | | `★要確認★` | `★要確認★` | 最適 `D` [V] と `R_extra` [Ω] を確定後 `sl_config.h` 反映 |
| M11 | | | `★要確認★` | `★要確認★` | 最適 `G` [rad/s] と閉ループ下限 rps |
| M12 | | | `★要確認★` | `★要確認★` | 7.0 / 8.0 / 9.0 rps の成否と `ipeak` |
| M13 | | | `★要確認★` | `★要確認★` | 1/20 ギア後の `wheel_rps` 誤差・ハンチング有無 |
| M14 | | | `★要確認★` | `★要確認★` | 手負荷時の `iq`・`ibus_a`・fallback/再ロック挙動 |
| M15 | | | `★要確認★` | `★要確認★` | `sensorless_m0` / `sensorless_front` の `loopFOC` Hz |
| M16 | | | `★要確認★` | `★要確認★` | `X` の `peaks/conf/deg` と `Q` 再起動保持確認 |
