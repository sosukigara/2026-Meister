#!/usr/bin/env python3
"""Train a compact sparse multinomial logistic regression NLU model for mobile browsers.

Outputs an ES module (nlu_linear_model.js) with pruned sparse weights (<80 KB) that runs
in <0.3 ms per utterance in smartphone JS with zero runtime dependencies.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import re
import numpy as np

CLASSES = [
    "ood",
    "stop",
    "move_forward",
    "move_backward",
    "turn_left",
    "turn_right",
    "turn_around",
    "strafe_left",
    "strafe_right",
    "diag_front_left",
    "diag_front_right",
    "wait",
    "navigate_origin",
    "work_grasp",
    "work_release",
    "work_place",
    "history_repeat",
    "history_undo",
]

# Mirror SYNONYM_CANONICAL_RULES in nlu_dict.js so train & runtime features stay identical.
SYNONYM_RULES = [
    (re.compile(r"リバース|バック|後ずさり|引き返|後進|後ろに引"), "後退"),
    (re.compile(r"ユーターン|Uターン|半回転|真後ろ|逆向き|反対向き|180度|反転|くるっと回"), "半回転"),
    (re.compile(r"カニ歩き|スライド|平行移動|横ずらし|よこずらし|横にずれ|横に避"), "横移動"),
    (re.compile(r"スタート地点|初期位置|最初の場所|元の場所|ホームポジション|ホーム|ベース"), "原点"),
    (re.compile(r"じわっと|そっと|慎重に|低速|ゆっくりめ|微速|遅く"), "ゆっくり"),
    (re.compile(r"全速|ダッシュ|素早く|急いで|高速|早めに|速く"), "速く"),
    (re.compile(r"もう一度|もう1回|もう一回|繰り返して|リピート|同じこと"), "もう一回"),
    (re.compile(r"さっきの逆|元に戻して|やり直して|アンドゥ|今の逆"), "さっきの逆"),
    (re.compile(r"キープ|ポーズ|待機"), "待機"),
]

SLOT_PATTERNS = [
    ("__HAS_DIST__", re.compile(r"<DIST>|\d+(?:\.\d+)?\s*(?:メートル|センチ|ミリ|m|cm|mm|歩)", re.IGNORECASE)),
    ("__HAS_ANGLE__", re.compile(r"<ANGLE>|\d+(?:\.\d+)?\s*(?:度|°)")),
    ("__HAS_TIME__", re.compile(r"<TIME>|\d+(?:\.\d+)?\s*(?:秒|分)")),
    ("__HAS_PLACE__", re.compile(r"<PLACE>|原点|目的地\d+|\d+番目")),
    ("__HAS_SPEED__", re.compile(r"<SPEED>|ゆっくり|速く")),
]


def to_hiragana_clean(text: str) -> str:
    s = text
    for pat, rep in SYNONYM_RULES:
        s = pat.sub(rep, s)
    # Strip slot tags before char n-gram extraction so only intent skeleton remains.
    s = re.sub(r"<(?:DIST|ANGLE|TIME|PLACE|SPEED)>", "", s)
    out = []
    for ch in s:
        code = ord(ch)
        if 0x30A1 <= code <= 0x30F6:
            code -= 0x60
        if code <= 0x7F or code in (0x3000, 0x3001, 0x3002, 0xFF01, 0xFF1F):
            continue
        out.append(chr(code))
    return "".join(out)


def extract_features(text: str) -> dict[str, float]:
    feats: dict[str, float] = {}
    for flag, pat in SLOT_PATTERNS:
        if pat.search(text):
            feats[flag] = 1.0
    clean = to_hiragana_clean(text)
    n_len = len(clean)
    if n_len >= 1:
        feats["^" + clean[0]] = 1.0
        feats[clean[-1] + "$"] = 1.0
    for n in (2, 3):
        for i in range(0, n_len - n + 1):
            g = clean[i : i + n]
            feats[g] = feats.get(g, 0.0) + 1.0
    norm = math.sqrt(sum(v * v for v in feats.values())) or 1.0
    return {k: v / norm for k, v in feats.items()}


CORPUS: dict[str, list[str]] = {
    "ood": [
        "今日の天気はどうですか", "明日は晴れるかな", "おはよう", "こんにちは", "こんばんは",
        "ありがとう", "ありがとうございます", "お疲れ様でした", "了解しました", "わかったよ",
        "お腹すいたなあ", "昼ごはん何にしよう", "今何時ですか", "カメラの調子はどう",
        "バッテリー残量どのくらい", "ロボットの名前は何ですか", "すごいね", "いいね",
        "ちょっと待って考えさせて", "うーんどうしようかな", "テストテスト", "マイクのテストです",
        "あいうえお", "ハローワールド", "これは何ですか", "写真を見て", "音楽かけて",
        "ニュースを教えて", "眠いなあ", "今日は寒いね", "暑いですね", "頑張れ",
        "失敗したかも", "うまくいった", "確認お願いします", "なるほどね", "たしかに",
        "まあいいか", "とりあえずこれで", "問題なさそう", "ちょっと休憩しよう", "コーヒー飲みたい",
        "パソコン重いね", "ネットワーク繋がってる", "wi-fiの調子が悪い", "電源入ってる",
        "メモを取って", "スケジュール確認して", "メール送って", "検索して", "翻訳して",
        "計算して", "1足す1は", "何センチくらいあるかな", "どれくらい離れてる",
        "そっちは壁だよ", "そこに机があるね", "赤い色だね", "青い箱が見える",
        "ロボットが動いてる", "ちゃんと走ってるね", "いい感じ", "おやすみ", "さようなら",
        "また明日", "よろしくね", "すいませんでした", "ごめんなさい", "大丈夫です",
        "気にしないで", "何でもないよ", "間違えただけ", "雑談してるだけ", "独り言です",
    ],
    "stop": [
        "ストップ", "止まって", "止まれ", "止めて", "緊急停止", "非常停止", "ブレーキ",
        "ブレーキかけて", "すぐ止めて", "今すぐ止まって", "一旦停止", "停止して",
        "危ない", "あぶない", "動くな", "やめて", "中止して", "キャンセル", "取り消して",
        "そのまま止まって", "ぶつかる止まって", "ストップお願い", "完全停止", "中断して",
    ],
    "move_forward": [
        "前に進んで", "<DIST>前に進んで", "まっすぐ進んで", "前進して", "<DIST>前進",
        "直進して", "そのまま前へ", "もう少し近づいて", "そっちに行って", "前方へ移動して",
        "一歩前へ出て", "奥のほうへ進んで", "そのまま直進して", "ちょっと前に詰めて",
        "前へ出てきて", "<SPEED>前に進んで", "前の方に移動", "突き進んで", "前へ<DIST>",
        "もっと前に出て", "正面に進んで", "前の壁の方へ進んで", "12時の方向に進んで",
        "このまま前に", "前へ少し寄って", "一歩前進", "少し前に出て",
    ],
    "move_backward": [
        "後ろに下がって", "<DIST>後ろに下がって", "後退して", "<DIST>後退", "バックして",
        "<DIST>バック", "少し下がって", "こっちに戻ってきて", "壁から離れて", "手前に引いて",
        "一歩後ろへ下がって", "少し離れてください", "後方に下がって", "後方に引いて",
        "リバースして", "<SPEED>後ろに下がって", "ちょっと引いて", "下がれ", "後ろへ<DIST>",
        "もう少し離れて", "後ずさりして", "手前に戻って", "こっちに来て", "引き返して",
    ],
    "turn_left": [
        "左に回って", "左に<ANGLE>回って", "左旋回して", "左のほうを向いて",
        "反時計回りに回転して", "左へ曲がって", "少し左を向いて", "左方向へ向きを変えて",
        "左を見て", "左折して", "左へ<ANGLE>", "左に振って", "左向きにして",
        "9時の方向を向いて", "<SPEED>左に回って", "頭を左に向けて", "少し左へ旋回",
    ],
    "turn_right": [
        "右に回って", "右に<ANGLE>回って", "右旋回して", "右のほうを向いて",
        "時計回りに回転して", "右へ曲がって", "少し右を向いて", "右方向へ向きを変えて",
        "右を見て", "右折して", "右へ<ANGLE>", "右に振って", "右向きにして",
        "3時の方向を向いて", "<SPEED>右に回って", "頭を右に向けて", "少し右へ旋回",
    ],
    "turn_around": [
        "後ろを向いて", "真後ろに反転して", "半回転して", "反対側を向いて",
        "Uターンして", "180度回って", "逆を向いて", "後ろ向いて", "くるっと回って",
        "反転して", "振り返って", "振り向いて", "6時の方向を向いて", "逆向きになって",
        "ぐるっと後ろ向いて", "反対方向を向いて",
    ],
    "strafe_left": [
        "左に横移動して", "左へスライドして", "左側に寄せて", "左に避けて",
        "左へカニ歩きして", "左に平行移動して", "ちょっと左にずれて", "左へ<DIST>横移動",
        "左に少し寄って", "左へかわして", "左側にスライド", "左横にずれて",
        "少し左に寄せて", "左に<DIST>避けて", "左へ横ずらし",
    ],
    "strafe_right": [
        "右に横移動して", "右へスライドして", "右側に寄せて", "右に避けて",
        "右へカニ歩きして", "右に平行移動して", "ちょっと右にずれて", "右へ<DIST>横移動",
        "右に少し寄って", "右へかわして", "右側にスライド", "右横にずれて",
        "少し右に寄せて", "右に<DIST>避けて", "右へ横ずらし",
    ],
    "diag_front_left": [
        "斜め左前に進んで", "左斜め前に<DIST>進んで", "左前に出て", "斜め左前へ移動",
        "左斜め前に寄って", "北西に進んで", "斜め左前に<DIST>",
    ],
    "diag_front_right": [
        "斜め右前に進んで", "右斜め前に<DIST>進んで", "右前に出て", "斜め右前へ移動",
        "右斜め前に寄って", "北東に進んで", "斜め右前に<DIST>",
    ],
    "wait": [
        "<TIME>待って", "<TIME>待機して", "<TIME>止まって", "待機して", "一時待機",
        "<TIME>キープして", "<TIME>ほど待って", "ポーズして", "少し待ってて",
        "<TIME>そのまま待機", "ちょっとだけ待機して", "<TIME>停止して",
    ],
    "navigate_origin": [
        "原点に戻って", "スタート地点に戻って", "ホームに戻って", "初期位置へ移動して",
        "最初の場所に帰って", "元の位置に戻って", "ホームへ帰還して", "<PLACE>に行って",
        "<PLACE>へ移動して", "<PLACE>まで行って", "<PLACE>に戻って", "ベースに戻って",
        "原点へ行って", "スタートへ帰って",
    ],
    "work_grasp": [
        "あそこの物を取って", "目の前の箱を掴んで", "それを拾って持ってきて",
        "ボトルを持ち上げて", "グリッパーを閉じて掴んで", "対象物を回収して",
        "テーブルの上のやつ取って", "それをキャッチして", "掴み上げて",
        "赤い箱を掴んで", "ペットボトル取って", "目の前のやつ拾って", "確保して",
        "ピックアップして", "つまんで持ち上げて", "それを握って",
    ],
    "work_release": [
        "手を離して", "グリッパーを開いて", "持っているものを放して",
        "リリースして開いて", "今掴んでいるやつ離して", "パッと放して",
        "離せ", "手放して", "開いて離して", "グリッパー開放して",
    ],
    "work_place": [
        "そこに置いて", "床に下ろして", "テーブルの上に降ろして",
        "静かにセットして置いて", "邪魔だからどかして置いて", "片付けて置いて",
        "下に置いて", "ここに下ろして", "荷物を置いて", "そっと降ろして",
    ],
    "history_repeat": [
        "もう一回", "もう一度やって", "同じことをやって", "繰り返して", "リピートして",
        "さっきのもう一回", "同じ動きをもう一回", "もう一丁", "今のをもう一回",
    ],
    "history_undo": [
        "さっきの逆をやって", "元に戻して", "今の逆にして", "前の動きを戻して",
        "アンドゥして", "やり直して", "逆に戻って", "さっきの取り消して戻って",
    ],
}


def validate_corpus() -> None:
    expected = set(CLASSES)
    actual = set(CORPUS.keys())
    if actual != expected:
        missing = sorted(expected - actual)
        extra = sorted(actual - expected)
        raise ValueError(f"CORPUS keys mismatch CLASSES: missing={missing}, extra={extra}")
    for cls_name in CLASSES:
        phrases = CORPUS[cls_name]
        if not phrases or any(not p.strip() for p in phrases):
            raise ValueError(f"CORPUS[{cls_name!r}] must contain non-empty phrases")


def _atomic_write_text(path: pathlib.Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        tmp.write_text(content, encoding="utf-8")
        os.replace(tmp, path)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise


def train(out_file: pathlib.Path | None = None, dry_run: bool = False) -> tuple[float, float]:
    validate_corpus()
    samples: list[tuple[dict[str, float], int]] = []
    vocab_freq: dict[str, int] = {}
    for cls_idx, cls_name in enumerate(CLASSES):
        for phrase in CORPUS[cls_name]:
            feats = extract_features(phrase)
            samples.append((feats, cls_idx))
            for k in feats:
                vocab_freq[k] = vocab_freq.get(k, 0) + 1

    vocab = sorted(vocab_freq.keys())
    feat_to_idx = {f: i for i, f in enumerate(vocab)}

    n_samples = len(samples)
    n_feats = len(vocab)
    n_classes = len(CLASSES)

    X = np.zeros((n_samples, n_feats), dtype=np.float64)
    y = np.zeros(n_samples, dtype=np.int64)
    for row, (feats, cls_idx) in enumerate(samples):
        y[row] = cls_idx
        for k, v in feats.items():
            X[row, feat_to_idx[k]] = v

    Y_onehot = np.zeros((n_samples, n_classes), dtype=np.float64)
    Y_onehot[np.arange(n_samples), y] = 1.0

    counts = np.bincount(y, minlength=n_classes).astype(np.float64)
    sample_w = (n_samples / (n_classes * np.maximum(counts, 1.0)))[y]
    sample_w = sample_w / np.mean(sample_w)

    W = np.zeros((n_feats, n_classes), dtype=np.float64)
    b = np.zeros(n_classes, dtype=np.float64)

    lr = 0.08
    l2 = 2e-4
    mW = np.zeros_like(W)
    vW = np.zeros_like(W)
    mb = np.zeros_like(b)
    vb = np.zeros_like(b)
    beta1, beta2, eps = 0.9, 0.999, 1e-8

    for step in range(1, 701):
        logits = X @ W + b
        logits -= logits.max(axis=1, keepdims=True)
        exp_l = np.exp(logits)
        probs = exp_l / exp_l.sum(axis=1, keepdims=True)

        diff = (probs - Y_onehot) * sample_w[:, None] / n_samples
        gW = X.T @ diff + l2 * W
        gb = diff.sum(axis=0)

        mW = beta1 * mW + (1 - beta1) * gW
        vW = beta2 * vW + (1 - beta2) * (gW * gW)
        mb = beta1 * mb + (1 - beta1) * gb
        vb = beta2 * vb + (1 - beta2) * (gb * gb)

        mW_hat = mW / (1 - beta1**step)
        vW_hat = vW / (1 - beta2**step)
        mb_hat = mb / (1 - beta1**step)
        vb_hat = vb / (1 - beta2**step)

        W -= lr * mW_hat / (np.sqrt(vW_hat) + eps)
        b -= lr * mb_hat / (np.sqrt(vb_hat) + eps)

    preds = (X @ W + b).argmax(axis=1)
    acc = float((preds == y).mean())

    sparse_weights: dict[str, list[int | float]] = {}
    nnz = 0
    for f_idx, feat in enumerate(vocab):
        row = W[f_idx]
        entries: list[int | float] = []
        for c_idx in range(n_classes):
            val = float(row[c_idx])
            if abs(val) >= 0.08:
                entries.append(c_idx)
                entries.append(round(val, 3))
                nnz += 1
        if entries:
            sparse_weights[feat] = entries

    W_pruned = np.zeros_like(W)
    for feat, entries in sparse_weights.items():
        f_idx = feat_to_idx[feat]
        for i in range(0, len(entries), 2):
            W_pruned[f_idx, int(entries[i])] = float(entries[i + 1])
    b_rounded = np.array([round(float(x), 4) for x in b], dtype=np.float64)
    pruned_acc = float(((X @ W_pruned + b_rounded).argmax(axis=1) == y).mean())

    target = out_file or (
        pathlib.Path(__file__).resolve().parents[2]
        / "ros/src/umeonigiri_webnav/webui/js/nlu/nlu_linear_model.js"
    )
    model_obj = {
        "classes": CLASSES,
        "bias": b_rounded.tolist(),
        "weights": sparse_weights,
    }
    header = "// Auto-generated by tools/nlu_train/train_nlu_model.py (do not hand-edit)."
    sub = "// Compact L2-regularized sparse linear classifier for <0.3 ms mobile NLU."
    body = f"export const LINEAR_MODEL = Object.freeze({json.dumps(model_obj, ensure_ascii=False, separators=(',', ':'))});"
    js = chr(10).join([header, sub, body, ""])
    if not dry_run:
        _atomic_write_text(target, js)
    print(
        f"Trained on {n_samples} samples, {n_feats} features, {n_classes} classes | "
        f"full_acc={acc:.4f}, pruned_acc={pruned_acc:.4f}, nnz={nnz}, "
        f"size={len(js.encode('utf-8'))/1024:.1f} KB"
    )
    return acc, pruned_acc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, default=None, help="Output ES module path")
    parser.add_argument("--dry-run", action="store_true", help="Train and report metrics without writing")
    args = parser.parse_args()
    train(out_file=args.output, dry_run=args.dry_run)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
