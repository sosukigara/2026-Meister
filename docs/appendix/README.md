# 付録・参照記録インデックス (`docs/appendix/`)

参照資料・過去の検証記録・移行メモの置き場です。規範となるルールの出典は [AGENTS.md](../../AGENTS.md) とコア文書（[architecture.md](../architecture.md) / [coding-standards.md](../coding-standards.md) など）にあり、ここにある文書はそれらを補助する参照記録として扱います。

## 収録ファイル

| ファイル | 内容 |
|---|---|
| [migrated-comment-knowledge.md](migrated-comment-knowledge.md) | ソースコメントから移行した設計根拠・ハードウェア/モデル契約・ベンチマーク実測値（§1 視覚・モデル契約 / §2 Web UI・HTTP サーバ / §3 シリアルブリッジ・キネマティクス・LiDAR・自律走行・MoveIt / §4 ファームウェア / §5 起動スクリプト・ツール） |
| [moveit-setup.md](moveit-setup.md) | MoveIt 2 導入と仮想アーム構成の検証記録（パッケージ実測・URDF 差し替え契約・検証結果・既知の警告） |
| [cad-urdf-import-guide.md](cad-urdf-import-guide.md) | STEP CAD 寸法の検証値、URDF/STL メッシュ対応、リンク・ジョイント命名契約 |

## 関連インデックス

| 場所 | 内容 |
|---|---|
| [../datasheets/README.md](../datasheets/README.md) | 部品の一次情報（PDF）と物理値の出所。数値の一次ソースはここを参照 |
| [../perf/README.md](../perf/README.md) | 性能・精度ベンチマーク記録と計測スクリプト（`perf/logs/` に実測ログ） |
| [../superpowers/README.md](../superpowers/README.md) | 個別機能の短期設計書（specs）・実装計画（plans）アーカイブ |
