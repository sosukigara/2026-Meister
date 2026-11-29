# Phase 1: 完全オフライン ブラウザ単体・音声認識＆指令変換プロトタイプ

PC の Web ブラウザ（Google Chrome 推奨）単体で、外部ネットワークやサーバー計算を一切使わずに
**音声入力（Push-to-Talk） → オフライン文字起こし（Vosk WASM） → 軽量 NLU → ロボット向け指令 JSON 表示**
までを完結して検証する Phase 1 プロトタイプです。

## 構成

| ファイル | 役割 |
|---|---|
| `fetch_assets.sh` | 初回のみオンラインで `vosk.js` (`vosk-browser@0.0.8`) と `vosk-model-small-ja-0.22.tar.gz` を `assets/` に配置 |
| `launch.sh` | サーバー起動 → ブラウザ自動オープン → `Ctrl-C` でサーバー停止まで一括実行（ポートは引数で変更可、使用中なら空きポートを自動選択） |
| `serve.sh` | `127.0.0.1:8000` で静的配信（`localhost` でマイク権限を有効化。推論時はサーバー負荷ゼロ） |
| `index.html` / `style.css` | 外部 CDN 不使用のフロントエンド UI（音声／テキスト入力・語彙制約切替・マイクゲイン・音量計・リアルタイム予測付き） |
| `js/config.js` | モデルパス・16kHz チャンク長・ゲイン・安全上限距離/角度の単一定義 |
| `js/grammar.js` | `vosk-model-small-ja-0.22/graph/words.txt` 実在確認済みのロボット指令語彙制約リスト |
| `js/audio_worklet.js` | メインスレッド外で 16kHz ダウンサンプリング・ソフトリミッタ付きゲイン・RMS 音量計測を実行 |
| `js/stt_engine.js` | `Vosk.Model` / `KaldiRecognizer` と Push-to-Talk 制御（Worklet 非対応時は自動でフォールバック） |
| `js/nlu_dict.js` / `js/nlu.js` | 誤変換・漢数字・かな数字・口語・フィラーを吸収し、ROS REP-103 準拠の符号付き SI 単位 JSON を出力 |
| `js/app.js` | UI 配線（Push-to-Talk / Space 長押し / テキスト入力 / 履歴） |
| `test/test_nlu.mjs` | Node.js 標準 `assert` のみで動く NLU・語彙リスト単体テスト |

## セットアップ（初回のみオンライン）

```bash
./tools/voice_cmd_proto/fetch_assets.sh
```

完了後、`tools/voice_cmd_proto/assets/` に以下が配置されます（`.gitignore` 対象）:
- `vosk.js` ([vosk-browser@0.0.8](https://www.npmjs.com/package/vosk-browser))
- `vosk-model-small-ja-0.22.tar.gz` ([Alpha Cephei Vosk Models](https://alphacephei.com/vosk/models) の `.zip` を `.tar.gz` へ再梱包)

## 完全オフライン起動・動作確認

1. PC の Wi-Fi / インターネット接続を切断する。
2. 起動スクリプトを実行する（サーバー起動 + ブラウザ自動オープン）:
   ```bash
   ./tools/voice_cmd_proto/launch.sh
   ```
   - ポートを変える場合: `./tools/voice_cmd_proto/launch.sh 8011`
   - 指定ポートが使用中の場合は後続の空きポートを自動選択します（表示された URL を確認してください）。
   - 終了は `Ctrl-C`。スクリプトが止まるとサーバーも停止します。
   - ブラウザを自動で開けない環境では、表示された URL を手動で開いてください。
   - サーバーだけを起動する従来の方法: `./tools/voice_cmd_proto/serve.sh`（その後 Chrome で `http://localhost:8000/` を開く）
3. ステータスが **`準備完了`** になったら、Push-to-Talk ボタン（または `Space` キー）を押しながら発話し、離して確定する。
   - 既定で **ロボット語彙制約モード** が ON になっており、誤変換を抑えつつ高速に認識します。自由発話を試す場合はチェックを外してください。
   - 声量やマイク感度が合わない場合は、音量計を見ながら **マイクゲイン** スライダーを調整できます。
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
```
