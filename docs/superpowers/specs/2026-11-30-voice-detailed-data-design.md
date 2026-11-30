# 音声認識ツールの詳細データ表示 — 短期設計

- 日付: 2026-11-30
- 対象: `tools/voice_cmd_proto/`（うめおにぎり音声認識変換AI）
- 種別: 小さな変更（short design）

## 目的と理由

実験用ツールなので、認識結果の「なぜこの値になったか」と「どれだけかかったか」を画面上で読めるようにする。利用者は精度系・速度系・セッション統計のすべてを同じ画面で見比べたいと述べた。

## 目標

- すでに計測・保持されている値を、新たな推測なしに画面へ表示する。
- 変換のたびに数値が更新され、過去の変換との比較ができる。
- 既存のダークテーマ契約（DESIGN.md）と既存 DOM 契約（JS が参照する ID）を壊さない。

## 非目標 / アンチゴール

- 指令 JSON のスキーマを変更しない。これはロボット側へ渡す契約であり、計測値を混ぜると下流を壊す。
- 新しい計測手法や外部依存を導入しない。worker が既に測っている `elapsedMs` と engine が既に持つ `totalSamples` を使う。
- グラフ・スパークライン・装飾的なゲージは作らない。数値の読み取りが目的。

## 制約

- `parseCommand()` の返す JSON は変更しない（schema_version 1.0 を維持）。
- ブラウザのみ・完全オフライン・ROS サーバー不要という既存の性质を維持。
- 16 kHz 固定（`CONFIG.targetSampleRate`）。録音時間は `totalSamples / 16000` で求める。
- 履歴は `CONFIG.maxHistoryItems`（30 件）の上限を維持。

## 検討した方式

1. **右列に「詳細データ」パネルを追加し、履歴各行にも数値を添える**（採用）
   - 指令 JSON をそのままに、直近値と履歴を同じ画面で見比べられる。変更は4ファイルで完結する。
2. 指令 JSON 内に計測オブジェクトを追加
   - 実装は最も軽いが、ロボット側の契約を壊すため採用しない。
3. 別ページ／モーダルにまとめる
   - 情報量は増えるが、実験中に認識結果と並べて見られないため採用しない。

## 決定した作り方

### 表示する数値（すべて実測値または既存データ）

| 群 | 項目 | 出所 |
|---|---|---|
| 推論 | 直近 final の推論 ms / 直近 partial の推論 ms / リクエスト番号 | worker の `elapsedMs`、engine の `requestSeq` |
| 音声 | 録音時間 s / サンプル数 / ピーク RMS | engine の `totalSamples`、`updateMicLevel` で追跡した最大 RMS |
| 判定 | confidence % / intent / reason / `inferred` と `clamped` の有無 | `parseCommand()` の結果 |
| セッション | 変換回数 / intent 内訳 / unknown 率 / 平均 confidence | `historyItems` から集計 |
| 環境 | モデル ID / WASM モード / schema version | engine の状態と `CONFIG` |

### 変更箇所

- `js/metrics.js`（新規）: 履歴からセッション統計を集計する純粋関数。`test/test_metrics.mjs` で Node の標準テストランナーで検証する。
- `stt_engine.js`: final callback にサンプル数を渡す（`totalSamples` が0に戻る前に取得）。
- `app.js`: `onPartial` / `onFinal` の第2引数 `elapsedMs` を受け取って保持。`updateMicLevel` でピーク RMS を追跡。履歴アイテムに計測値を追加し、詳細データと履歴行を描画する。`historyItems` からセッション統計を集計する。
- `index.html`: 右列の「指令 JSON」と「変換履歴」の間に「詳細データ」セクションを追加。すべての数値要素に `id="detail-*"` を付ける。
- `style.css`: 2列の key/value 行、等幅数字、`--line` のヘアライン。amber は「直近推論 ms」の1箇所だけ。DESIGN.md のトークンを流用。

### 見た目の契約

- パネルは既存の `.section` / `.section-head` / `.field-label` を使い、新規の視覚言語を作らない。
- 数値は `font-variant-numeric: tabular-nums`。小さなラベルには等幅を使わない。
- 新しい ID は既存 ID と衝突させない。既存の 21 個の ID はそのまま維持する。

## 残された判断（ビルダーに委ねる）

- 数値の丸め桁（推論 ms は整数、録音時間は小数第2位、confidence は整数%）は、画面の読みやすさに合わせて決めてよい。
- 初期状態（変換前）の表示は `—` とする。
- 実装中の軽微な DOM 構造の調整は、既存 ID を壊さない範囲で行ってよい。
