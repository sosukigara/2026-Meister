# ドキュメントハブ (`docs/`)

Meister（`sosukigara/2026-Meister`）のドキュメント全体の入口です。

- ルートの [../README.md](../README.md) は意図的に最小限のリポジトリ紹介のみです。
- 開発ルールの一次情報（SSOT）は [../AGENTS.md](../AGENTS.md) です。本書はその索引を補助する読み順ガイドであり、規範の重複は持ちません。

## コアドキュメント

| ファイル | 内容 |
|---|---|
| [architecture.md](architecture.md) | 全体設計、モジュール責務、データフロー、設計パターン |
| [code-map.md](code-map.md) | ファイル単位のコードマップ — 各振る舞いの所在 |
| [coding-standards.md](coding-standards.md) | 命名、禁止事項、ライブラリ、コメント、テスト配置 |
| [commands.md](commands.md) | 実行・テスト・検証コマンド |
| [pitfalls.md](pitfalls.md) | AI が過去に踏んだ罠とプロジェクト固有の制約（P1〜） |
| [hardware-configuration.md](hardware-configuration.md) | ハードウェア構成・アクチュエータ・配線・CAD 由来寸法 |
| [DESIGN.md](DESIGN.md) | Web UI 運行コンソールのビジュアル仕様（Meister Field Instrument Console：工業用無彩色計器コンソール） |
| [PRODUCT.md](PRODUCT.md) | 運行コンソールのプロダクト定義（DESIGN.md と対になる） |

## 目的別の読み順

- **新規参加者 / AI エージェント**: [../AGENTS.md](../AGENTS.md) → [architecture.md](architecture.md) → [coding-standards.md](coding-standards.md) → [code-map.md](code-map.md) → [pitfalls.md](pitfalls.md) → [commands.md](commands.md)
- **ハードウェア・実機**: [hardware-configuration.md](hardware-configuration.md) → [datasheets/README.md](datasheets/README.md) → [appendix/cad-urdf-import-guide.md](appendix/cad-urdf-import-guide.md) → [appendix/moveit-setup.md](appendix/moveit-setup.md) → [appendix/migrated-comment-knowledge.md](appendix/migrated-comment-knowledge.md)
- **Web UI**: [DESIGN.md](DESIGN.md) → [PRODUCT.md](PRODUCT.md) → [code-map.md](code-map.md) → [coding-standards.md](coding-standards.md)
- **性能チューニング**: [perf/README.md](perf/README.md) → 個別の計測レポート（例: [perf/2026-12-29-sim-bottleneck.md](perf/2026-12-29-sim-bottleneck.md)）→ [commands.md](commands.md)

## 付録・アーカイブ

| 場所 | 内容 |
|---|---|
| [appendix/README.md](appendix/README.md) | 参照資料・過去の検証記録・移行メモの付録インデックス |
| [datasheets/README.md](datasheets/README.md) | 部品の一次情報（PDF）と物理値の出所 |
| [perf/README.md](perf/README.md) | 性能・精度ベンチマーク記録（`perf/logs/` に実測ログ） |
| [superpowers/README.md](superpowers/README.md) | 個別機能の短期設計書（specs）・実装計画（plans）アーカイブ |
| [images/](images/) | URDF・キネマティクス確認用の画像（PNG 3 点） |

## ファイル数（2027-01-01 時点）

| 場所 | Markdown | 全ファイル |
|---|---:|---:|
| `docs/`（直下） | 9 | 9 |
| `docs/appendix/` | 4 | 4 |
| `docs/datasheets/` | 2 | 6 |
| `docs/perf/` | 14 | 171（うち `logs/` 145） |
| `docs/superpowers/` | 21 | 21 |
| `docs/images/` | 0 | 3 |
| `docs/` 合計 | 50 | 214 |

## メンテナンスルール

- 1 トピック 1 ファイル。同じ内容を複数文書に重複させず、規範は [../AGENTS.md](../AGENTS.md) とコア文書の一箇所に置く。
- ファイルの追加・移動・削除時は、同じ変更内でこの `docs/README.md` と該当サブディレクトリの `README.md` の索引・リンク・ファイル数を更新する。
- 外部から参照される移動済み文書のリンクはリポジトリ全体で `docs/appendix/...` 等の新しいパスへ張り替える。
