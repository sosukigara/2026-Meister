# 詳細データ表示 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** うめおにぎり音声認識変換AI に、実測済みの精度・速度・セッション統計を表示する「詳細データ」パネルを追加する。

**Architecture:** 集計を純粋関数 `js/metrics.js` に切り出し、Node の標準テストで検証する。`stt_engine.js` は既に測っている `elapsedMs` と `totalSamples` を callback に渡し、`app.js` が保持・描画する。DOM は既存の `.section` / `.field-label` と DESIGN.md のトークンだけを使い、指令 JSON のスキーマは変更しない。

**Tech Stack:** 素の HTML/CSS/ES modules、Node 標準テストランナー (`node --test`)、検証用 Playwright（リポジトリ外の一時スクリプト）。新規依存なし。

**Spec:** `docs/superpowers/specs/2026-11-30-voice-detailed-data-design.md`

## Global Constraints

- 指令 JSON の `schema_version` は `1.0` のまま変化させない。JSON 出力に計測値を混ぜない。
- 外部ライブラリ・npm 依存を追加しない。オフライン動作を維持する。
- 既存の JS が参照する 21 個の ID を維持する。新規 ID はすべて `detail-` で始める。
- 色・角丸・余白・フォントは `DESIGN.md` / 既存 `style.css` のトークンを流用する。新規の色リテラルを追加しない。
- 音声サンプルレートは `CONFIG.targetSampleRate = 16000` 固定。録音時間は `totalSamples / 16000`。
- 履歴上限は `CONFIG.maxHistoryItems = 30` のまま。
- コメントは WHY のみ（R9）。設定値は 1 か所に定義する（R2）。

## Review Focus

- 音声なし／短すぎる録音: `elapsedMs = 0` や `sampleCount = 0` を「0ms / 0サンプル」と出さず `—` にする → Task 1 の `formatMetric` テスト。
- 手入力（音声経路なし）: 音声由来の数値が 0 として表示されない → Task 1 の `formatMetric` テストと Task 2 のブラウザ検証。
- 履歴 30 件超過: 平均 confidence と unknown 率が件数で壊れない → Task 1 の `summarizeHistory` 31 件テスト。
- フラグが無いコマンド: `inferred` / `clamped` が無い場合に「なし」と表示する → Task 1 の `describeFlags` テスト。
- 履歴クリア後: 統計と詳細値が初期状態 (`—` / 0件) に戻る → Task 2 のブラウザ検証。

---

### Task 1: 集計モジュールと単体テスト

**Files:**
- Create: `tools/voice_cmd_proto/js/metrics.js`
- Create: `tools/voice_cmd_proto/test/test_metrics.mjs`

**Interfaces:**
- Produces: `summarizeHistory(items)` → `{ count: number, byIntent: Object<string,number>, unknownRate: number, avgConfidence: number }`。`unknownRate` と `avgConfidence` は 0〜100 の数値（未変換時は 0）。
- Produces: `formatMs(value)` / `formatCount(value)` → `string`。有限かつ `> 0` なら整数文字列（`formatMs` は `ms` 后缀付き）、それ以外は `—`。
- Produces: `formatPercent(value)` → `string`。有限なら整数 + `%`、非空なら `—`。
- Produces: `describeFlags(command)` → `string`。`command` が null またはフラグ無しなら `なし`。`distance_inferred` / `angle_inferred` は `推定`、`clamped` は `クランプ` を `・` で連結。

- [ ] **Step 1: 失敗するテストを書く**

`tools/voice_cmd_proto/test/test_metrics.mjs` に Node 標準テストを書く。最低限この4ケース:
  - `formatMs(0)` と `formatMs(Number.NaN)` が `—`、`formatMs(812)` が `812ms`
  - `formatCount(0)` が `—`、`formatCount(16000)` が `16000`
  - `summarizeHistory` に 31 件（intent: `unknown` 1 件、confidence 0.5 と 1.0 を含む）を渡し、`count === 30`、`unknownRate` と `avgConfidence` が 0〜100 の有限数になること
  - `describeFlags(null)` が `なし`、`describeFlags({ distance_inferred: true, clamped: true })` が `推定・クランプ`

- [ ] **Step 2: テストが失敗することを確認**

Run: `cd tools/voice_cmd_proto && node --test test/test_metrics.mjs`
Expected: FAIL（モジュールが存在しない）

- [ ] **Step 3: `tools/voice_cmd_proto/js/metrics.js` を実装する**

上記 Interfaces の4関数を export する。集計は `items` の `result.intent` と `result.confidence` だけを読み、`items` を破壊しない。

- [ ] **Step 4: テストが通ることを確認**

Run: `cd tools/voice_cmd_proto && node --test test/test_metrics.mjs`
Expected: PASS（4 テスト以上）

- [ ] **Step 5: 既存回帰テストも通ることを確認**

Run: `cd tools/voice_cmd_proto && node --test test/test_nlu.mjs test/test_metrics.mjs`
Expected: PASS

- [ ] **Step 6: コミット**

```bash
git add tools/voice_cmd_proto/js/metrics.js tools/voice_cmd_proto/test/test_metrics.mjs
git commit -m "feat(voice): add pure metrics aggregation module"
```

### Task 2:計測値の受け渡しと詳細データ UI

**Files:**
- Modify: `tools/voice_cmd_proto/js/stt_engine.js`（final callback と `pendingFinalSamples`）
- Modify: `tools/voice_cmd_proto/js/app.js`（計測状態・描画・履歴行）
- Modify: `tools/voice_cmd_proto/index.html`（詳細データセクション）
- Modify: `tools/voice_cmd_proto/style.css`（`.detail-grid` / `.history-metric`）

**Interfaces:**
- Consumes: Task 1 の `summarizeHistory` / `formatMs` / `formatCount` / `formatPercent` / `describeFlags`。
- Produces: `onFinal(text, elapsedMs, sampleCount)`（`OfflineSttEngine` の callback 第3引数を追加）。
- Produces DOM IDs: `detail-final-ms`, `detail-partial-ms`, `detail-request`, `detail-duration`, `detail-samples`, `detail-peak-rms`, `detail-confidence`, `detail-intent`, `detail-reason`, `detail-flags`, `detail-count`, `detail-intents`, `detail-unknown-rate`, `detail-avg-confidence`, `detail-model`, `detail-wasm`, `detail-schema`。

- [ ] **Step 1: 失敗するブラウザ検証スクリプトを一時領域に書く**

`/tmp/verify-detail.cjs` に Playwright スクリプトを書く。アサーションは次のとおり:
  - 上記17個の `detail-*` ID がすべて存在する
  - 初期状態で `#detail-final-ms` / `#detail-partial-ms` / `#detail-samples` が `—`、`#detail-count` が `0`
  - `ストップ` プリセット click 後: `#detail-intent === 'STOP'`、`#detail-confidence === '100%'`、`#detail-count === '1'`、`#detail-final-ms === '—'`（手入力経路）
  - `2メートル前に進んで` を手入力 submit 後: `#detail-flags` に `なし`、履歴行に `95%` が含まれる
  - `#clear-history-btn` click 後: `#detail-count === '0'`、`#detail-final-ms === '—'`
  - 1440px と 390px で横スクロールが 0

Run: `python3 -m http.server 8811 --bind 127.0.0.1 --directory tools/voice_cmd_proto & node /tmp/verify-detail.cjs`
Expected: FAIL（`detail-*` 要素が存在しない）

- [ ] **Step 2: `stt_engine.js` にサンプル数を受け渡す**

`constructor` に `this.pendingFinalSamples = 0` を追加。`stopListening()` で `concatChunks` の前に `this.pendingFinalSamples = this.totalSamples` を保存し、音声なしの早期 return では `this.onFinal('', 0, this.totalSamples)` を呼ぶ。`_handleWorkerMessage` の `final` 分支で保存値を取り出し、`this.onFinal(msg.text, msg.elapsedMs, sampleCount)` を呼んでから 0 に戻す。

- [ ] **Step 3: `index.html` に詳細データセクションを追加する**

右列の「指令 JSON」と「変換履歴」の間に `<section class="section">` を追加。見出しは「詳細データ」、`<dl class="detail-grid">` の中に17個の `<dd id="detail-*">—</dd>` を配置。ラベルは `<dt class="field-label">` を使う。既存の21 ID は変更しない。

- [ ] **Step 4: `style.css` にスタイルを追加する**

`.detail-grid` は2列グリッド、各項目はラベルと値を `justify-content: space-between` で並べ、`--line` のヘアラインを引く。値は等幅 + `tabular-nums`。`#detail-final-ms` だけ `--accent` 文字色。`.history-metric` は `--fs-meta` / `--ink-3`。新しい色リテラルは追加しない。

- [ ] **Step 5: `app.js` を配線する**

`el` に17個の ID を追加。`metrics` 状態（lastFinalMs / lastPartialMs / lastSamples / requestSeq / peakRms）を追加。`onPartial(text, elapsedMs)` と `onFinal(text, elapsedMs, sampleCount)` で値を保持し、`handleUtterance` に timing を渡す。`updateMicLevel` で peakRms を追跡、`beginPtt` でリセット。`historyItems` の各項目に `elapsedMs` / `sampleCount` / `rms` を保存。`renderHistory()` の各行に `.history-metric` を追加。`renderDetail()` を新設し、`summarizeHistory` と各 `format*` で17個の値を描画。`detail-intent` は `result.intent.toUpperCase()`、`detail-duration` は `sampleCount / 16000` を小数第2位 + ` s` で表示する。初期化・変換時・履歴クリア時に `renderDetail()` を呼ぶ。

- [ ] **Step 6: ブラウザ検証が通ることを確認**

Run: 同じ `/tmp/verify-detail.cjs`（サーバーは Step 1 のものを使うか、再起動する）
Expected: PASS（全アサーション）

- [ ] **Step 7: 単体テストとデザインスキャンを確認**

Run: `cd tools/voice_cmd_proto && node --test test/test_nlu.mjs test/test_metrics.mjs`
Expected: PASS

Run: `node .dsh/skills/avoid-ai-design/scripts/detect.mjs tools/voice_cmd_proto/index.html tools/voice_cmd_proto/style.css`
Expected: 0 findings

- [ ] **Step 8: コミット**

```bash
git add tools/voice_cmd_proto/js/stt_engine.js tools/voice_cmd_proto/js/app.js tools/voice_cmd_proto/index.html tools/voice_cmd_proto/style.css
git commit -m "feat(voice): show measured inference, audio and session metrics"
```
