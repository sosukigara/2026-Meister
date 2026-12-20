# Phase 1: 完全オフライン ブラウザ単体・Whisper 音声認識＆指令変換プロトタイプ

PC の Web ブラウザ（Google Chrome 推奨）単体で、外部ネットワークやサーバー計算を一切使わずに
**音声入力（Push-to-Talk） → オフライン Whisper 文字起こし（ONNX Runtime Web WASM） → 軽量 NLU → ロボット向け指令 JSON 表示**
までを完結して検証する Phase 1 プロトタイプです。

語彙リスト制約を持たない Whisper 系モデルのため、未知の物体名や自然な話し言葉もそのまま文字起こしできます。

## 構成

| ファイル | 役割 |
|---|---|
| `fetch_assets.sh` | 初回のみオンラインで Transformers.js (`4.3.2`)・ONNX Runtime Web WASM・量子化 Whisper ONNX モデルを `assets/` に配置 |
| `launch.sh` | サーバー起動 → ブラウザ自動オープン → `Ctrl-C` でサーバー停止まで一括実行（ポートは引数で変更可、使用中なら空きポートを自動選択） |
| `serve.sh` | `127.0.0.1:8000` で静的配信（COOP/COEP ヘッダ付きでマルチスレッド WASM を有効化。推論時のサーバー負荷はゼロ） |
| `index.html` / `style.css` | 外部 CDN 不使用のフロントエンド UI（音声／テキスト入力・モデル切替・マイクゲイン・音量計・リアルタイム予測付き） |
| `js/config.js` | モデル設定・16kHz チャンク長・部分推論間隔・無音閾値・安全上限距離/角度の単一定義 |
| `js/audio_worklet.js` | メインスレッド外で 16kHz ダウンサンプリング・ソフトリミッタ付きゲイン・RMS 音量計測を実行 |
| `js/whisper_worker.js` | Web Worker 内でローカル Whisper ONNX を推論（`allowRemoteModels = false`、無音ハルシネーション除去付き） |
| `js/stt_engine.js` | Push-to-Talk 録音・発話中の定期部分推論・ボタン離し後の確定推論を制御 |
| `js/nlu_dict.js` / `js/nlu.js` | 誤変換・漢数字・かな数字・口語・フィラーを吸収し、ROS REP-103 準拠の符号付き SI 単位 JSON を出力 |
| `js/app.js` | UI 配線（Push-to-Talk / Space 長押し / モデル選択 / テキスト入力 / 履歴） |
| `test/*.mjs` | Node.js 標準 `assert` / `node:test` で動く NLU・音声前処理・計測の単体テスト |

## セットアップ（初回のみオンライン）

```bash
# 既定: whisper-base (高精度・約73MB)
./tools/voice_cmd_proto/fetch_assets.sh

# より高速・軽量な whisper-tiny (約41MB) も試す場合
./tools/voice_cmd_proto/fetch_assets.sh --tiny

# 全モデル (base / small / kotoba / tiny / ruri) をまとめて取得する場合
./tools/voice_cmd_proto/fetch_assets.sh --all
```

取得元（いずれも `.gitignore` 対象）:
- [@huggingface/transformers@4.3.2](https://www.npmjs.com/package/@huggingface/transformers) (`transformers.min.js` — 依存を含む単一バンドル)
- `onnxruntime-web` (`ort-wasm-simd-threaded.asyncify.{mjs,wasm}`)
- [onnx-community/whisper-base](https://huggingface.co/onnx-community/whisper-base) / [onnx-community/whisper-tiny](https://huggingface.co/onnx-community/whisper-tiny) (`q8` 量子化 ONNX)

## 完全オフライン起動・動作確認

1. PC の Wi-Fi / インターネット接続を切断する。
2. 起動スクリプトを実行する（サーバー起動 + ブラウザ自動オープン）:
   ```bash
   ./tools/voice_cmd_proto/launch.sh
   ```
   - ポートを変える場合: `./tools/voice_cmd_proto/launch.sh 8011`
   - 指定ポートが使用中の場合は後続の空きポートを自動選択します（表示された URL を確認してください）。
   - 終了は `Ctrl-C`。スクリプトが止まるとサーバーも停止します。
   - サーバーだけを起動する場合: `./tools/voice_cmd_proto/serve.sh`（COOP/COEP ヘッダ付き）。通常の `python3 -m http.server` でもシングルスレッド WASM に自動フォールバックします。
3. ステータスが **`準備完了`** になったら、Push-to-Talk ボタン（または `Space` キー）を押しながら発話し、離して確定する。
4. マイクを使わない場合は **テキスト入力** 欄に発話文を入力して `Enter`（または「変換」）を押す。音声と同じ JSON・履歴に反映されます（モデル読込前でも利用可）。

### 受け入れ確認フレーズ

| 発話例 | 期待される `intent` | 期待される主要パラメータ |
|---|---|---|
| `2メートル前に進んで` | `move` | `direction: "forward"`, `distance_m: 2`, `linear_x_m: 2` |
| `あそこにあるもの取って` | `work` | `action: "grasp"`, `target_region: "there"` |
| `ストップ` | `stop` | `action: "emergency_stop"`, `priority: "immediate"` |

## 単体テスト

```bash
node tools/voice_cmd_proto/test/test_nlu.mjs
node --test tools/voice_cmd_proto/test/test_*.mjs
```
