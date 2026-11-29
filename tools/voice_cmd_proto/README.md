# Phase 1: 完全オフライン ブラウザ単体・音声認識＆指令変換プロトタイプ

PC の Web ブラウザ（Google Chrome 推奨）単体で、外部ネットワークやサーバー計算を一切使わずに
**音声入力（Push-to-Talk） → オフライン文字起こし（Vosk WASM） → 軽量 NLU → ロボット向け指令 JSON 表示**
までを完結して検証する Phase 1 プロトタイプです。

## 構成

| ファイル | 役割 |
|---|---|
| `fetch_assets.sh` | 初回のみオンラインで `vosk.js` (`vosk-browser@0.0.8`) と `vosk-model-small-ja-0.22.tar.gz` を `assets/` に配置 |
| `serve.sh` | `127.0.0.1:8000` でローカル配信（`localhost` でマイク権限を有効化） |
| `index.html` / `style.css` | 外部 CDN 不使用のフロントエンド UI |
| `js/config.js` | モデルパス・サンプルレート・デフォルト距離/角度の単一定義 |
| `js/stt_engine.js` | `Vosk.Model` / `KaldiRecognizer` と Push-to-Talk マイク制御 |
| `js/nlu.js` | 誤変換・漢数字・口語表現を吸収する軽量 NLU（ES Module） |
| `js/app.js` | UI 配線（Push-to-Talk / Space 長押し / 手動テスト入力 / 履歴） |
| `test/test_nlu.mjs` | Node.js 標準 `assert` のみで動く NLU 単体テスト |

## セットアップ（初回のみオンライン）

```bash
./tools/voice_cmd_proto/fetch_assets.sh
```

完了後、`tools/voice_cmd_proto/assets/` に以下が配置されます（`.gitignore` 対象）:
- `vosk.js` ([vosk-browser@0.0.8](https://www.npmjs.com/package/vosk-browser))
- `vosk-model-small-ja-0.22.tar.gz` ([Alpha Cephei Vosk Models](https://alphacephei.com/vosk/models) の `.zip` を `.tar.gz` へ再梱包)

## 完全オフライン起動・動作確認

1. PC の Wi-Fi / インターネット接続を切断する。
2. ローカル HTTP サーバーを起動する:
   ```bash
   ./tools/voice_cmd_proto/serve.sh
   # または
   python3 -m http.server 8000 --bind 127.0.0.1 --directory tools/voice_cmd_proto
   ```
3. Google Chrome で `http://localhost:8000/` を開く。
4. ステータスが **`準備完了`** になったら、Push-to-Talk ボタン（または `Space` キー）を押しながら発話し、離して確定する。

### 受け入れ確認フレーズ

| 発話例 | 期待される `intent` | 期待される主要パラメータ |
|---|---|---|
| `2メートル前に進んで` | `move` | `direction: "forward"`, `distance_m: 2` |
| `あそこにあるもの取って` | `work` | `action: "grasp"`, `target_region: "there"` |
| `ストップ` | `stop` | `action: "emergency_stop"`, `priority: "immediate"` |

## NLU 単体テスト

```bash
node tools/voice_cmd_proto/test/test_nlu.mjs
```
