---
version: alpha
name: Meister
description: 夜間の運用席で 1 人が使うロボット操作コンソール。計器の前板のように静かで、操作と観測が一見で読める。
colors:
  ground: "#0a0d11"
  ink: "#e9edf2"
  muted: "#8a94a1"
  signal: "#e0a83f"
typography:
  display:
    fontFamily: '"Noto Sans CJK JP", "Noto Sans JP", "Hiragino Sans", "Yu Gothic UI", system-ui, sans-serif'
    fontSize: 20px
    fontWeight: 500
    letterSpacing: 0
  body:
    fontFamily: '"Noto Sans CJK JP", "Noto Sans JP", "Hiragino Sans", "Yu Gothic UI", system-ui, sans-serif'
    fontSize: 13px
    lineHeight: 1.5
rounded:
  sm: 4px
  md: 8px
spacing:
  sm: 4px
  md: 16px
  lg: 32px
components:
  button-primary:
    backgroundColor: "{colors.signal}"
    textColor: "#1a1305"
    rounded: "{rounded.md}"
    padding: "0 20px"
---

## Overview

Meister は自律移動ロボットの運行コンソールと、その隣で指令を組み立てる音声入力ツールからなる。利用者は夜間の運用席に 1 人で座り、地図と認識映像を見ながらルートを送る。画面は計器の前板に準える: 面はグラファイト、文字は 3 役だけ、色は「操作者が引いたルート」(amber) と「生きているロボット」(cyan) と「異常」(red) だけに置く。地図と認識映像が唯一明るい面で、それ以外は黙る。

音声入力ツールの名称は 2026-11-30 に利用者指示で「うめおにぎり音声認識変換AI」へ変更した。

この方向は `ros/src/umeonigiri_webnav/webui/style.css` に既にあった設計を合同の契約に引き上げたもので、新しく流行りの配色を選んだわけではない。ダークテーマは依頼要件であり、amber / cyan / red は装飾ではなく意味を持つ信号色である。

## Colors

- **Ground `#0a0d11`:** 青みをほぼ持たないグラファイト 1 本。面は `#0e1218` / `#141a22` / `#1b232e` と段階だけを足し、色相は足さない。
- **Ink `#e9edf2`:** 本文。ground に対して 16.56:1。
- **Muted `#8a94a1`:** 補助文字。ground に対して 6.33:1 (AA を満たす)。
- **Signal `#e0a83f`:** 主操作・選択・ルート。装飾には使わない。ground に対して 9.13:1。ボタン上の文字は `#1a1305`。
- **Telemetry `#6fd0de`:** 生きているテレメトリだけ。 Error `#e2685c` は異常だけ。

## Typography

本文と見出しは Noto Sans CJK JP を基幹に 1 ファミリ。太さは 400 / 500 のみで、700 以上の見出しは使わない。等幅 (JetBrains Mono / ui-monospace) は JSON・コード・数値・キーキャップにだけ置き、小さなラベルには使わない。すべての数値は `tabular-nums`。小さな文字に負のトラッキングは付けない。

## Layout

コンソールはヘッダ + 2 列 (命令する側 / 観測する側)。音声ツールは 1160px  capped の 2 列ワークベンチ (入力 / 設定と出力)。どちらも中央に寄せたヒーローや 3 枚カードは作らない。画面はウィンドウいっぱいを使い、情報量で高さが決まる。

## Elevation & Depth

ダークテーマでは影で奥行きを作らず、面の段階と 6〜10% のヘアラインだけで作る。浮かぶカードにだけ柔らかいニュートラルの影を許す。色相のグラデーション、グロー、ラジアルウォッシュは使わない。

## Shapes

角丸は 4 / 6 / 8 / 12。入れ子の角丸は「外側の半径 − 余白」で決める。ピルは操作_switch_ とステータスドットだけに許す。

## Components

- 共通: 四角いステータスピップ (6px、ヘアライン枠、信号がある時だけ塗る)、12px のクワイエットラベル、ヘアライン区切り。
- ボタン: 主操作だけ amber 塗り + 暗い文字。副操作は透明 + ヘアライン。アイコンは 14/16px の線画 1 セット、現在の文字色を継承。
- 入力: 面は `--sunken`、境界はヘアライン、フォーカスは 2px の amber の輪 (形は変えない)。
- 両ページでトークン、ナビ、タイポグラフィの段階を共有し、ページごとに再考しない。

## Do's and Don'ts

- Do: トークンを先にこのファイルへ追加し、それからページで使う。
- Do: 数値は等幅数字で揃え、状態色は `data-tone` / `data-state` の 1 か所で決める。
- Don't change: 既存の `Meister` の名前とおにぎりのマーク、日本語の文言、amber の意味 (ルートと主操作)。
- Don't use: 紫〜青のグラデーション、Inter の多用、中央ヒーロー + 3 枚カード、装飾的な 01/02/03、 cream + terracotta、near-black + acid green、パステル調の「やさしい AI」配色、絵文字アイコン、グロー、ガラス調。
- `avoid-ai-design-ignore: SD2, SD9` — ダーク面とamber/cyan の信号色は依頼要件かつ計器としての意味色なので保持する (運用コンソールの CSS に記載)。
