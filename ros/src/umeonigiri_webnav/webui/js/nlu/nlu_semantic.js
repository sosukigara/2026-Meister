// Tier 2: Smartphone-fast hybrid semantic classifier fusing:
// (a) Offline-trained sparse L2 logistic regression (nlu_linear_model.js, <0.2 ms)
// (b) Synonym-canonicalized char 2/3-gram TF-IDF inverted index (<0.1 ms)
// Includes explicit OOD rejection and top-2 margin gating for zero-false-positive safety.

import { CONFIG } from './config.js';
import { SYNONYM_CANONICAL_RULES } from './nlu_dict.js';
import { LINEAR_MODEL } from './nlu_linear_model.js';

const SLOT_TAG_RE = /<(?:DIST|ANGLE|TIME|PLACE|SPEED)>/g;
const SLOT_FLAGS = Object.freeze([
  ['__HAS_DIST__', /<DIST>|\d+(?:\.\d+)?\s*(?:メートル|センチ|ミリ|m|cm|mm|歩)/i],
  ['__HAS_ANGLE__', /<ANGLE>|\d+(?:\.\d+)?\s*(?:度|°)/],
  ['__HAS_TIME__', /<TIME>|\d+(?:\.\d+)?\s*(?:秒|分)/],
  ['__HAS_PLACE__', /<PLACE>|原点|目的地\d+|\d+番目/],
  ['__HAS_SPEED__', /<SPEED>|ゆっくり|速く/],
]);

export function canonicalizeSynonyms(text) {
  let s = text;
  for (let i = 0; i < SYNONYM_CANONICAL_RULES.length; i += 1) {
    const rule = SYNONYM_CANONICAL_RULES[i];
    s = s.replace(rule[0], rule[1]);
  }
  return s;
}

function normalizeForNgram(text) {
  const s = canonicalizeSynonyms(text).replace(SLOT_TAG_RE, '');
  let out = '';
  for (let i = 0; i < s.length; i += 1) {
    let code = s.charCodeAt(i);
    if (code >= 0x30a1 && code <= 0x30f6) code -= 0x60;
    if (
      code <= 0x7f ||
      code === 0x3000 ||
      code === 0x3001 ||
      code === 0x3002 ||
      code === 0xff01 ||
      code === 0xff1f
    ) {
      continue;
    }
    out += String.fromCharCode(code);
  }
  return out;
}

const PROTOTYPES = [
  {
    id: 'stop',
    intent: 'stop',
    action: 'emergency_stop',
    canonicalText: 'ストップ',
    phrases: [
      'ストップ', '止まって', '緊急停止', '非常停止', 'ブレーキかけて',
      'すぐ止めて', '動かないで', '危ないから止めて', '一旦停止して', '停止お願いします',
      '中止して', 'キャンセル', '取り消して', '完全停止',
    ],
  },
  {
    id: 'move_forward',
    intent: 'move',
    direction: 'forward',
    canonicalText: '前に進んで',
    phrases: [
      '前に進んで', 'まっすぐ前進して', 'もう少し近づいて', 'そっちに行って',
      '前方へ移動して', '一歩前へ出て', '奥のほうへ進んで', 'そのまま直進して',
      'ちょっと前に詰めて', '前へ出てきて', '正面に進んで', '突き進んで',
    ],
  },
  {
    id: 'move_backward',
    intent: 'move',
    direction: 'backward',
    canonicalText: '後ろに下がって',
    phrases: [
      '後ろに下がって', '少し後退して', 'こっちに戻ってきて', '壁から離れて',
      'バックして', '手前に引いて', '一歩後ろへ下がって', '少し離れてください',
      '後方に下がって', '後方に引いて', 'リバースして', '引き返して', '後ずさりして',
    ],
  },
  {
    id: 'turn_left',
    intent: 'move',
    direction: 'turn_left',
    canonicalText: '左に90度回って',
    phrases: [
      '左に回って', '左旋回して', '左のほうを向いて', '反時計回りに回転して',
      '左へ曲がって', '少し左を向いて', '左方向へ向きを変えて', '左を見て',
      '左折して', '左に振って', '左向きにして', '9時の方向を向いて',
    ],
  },
  {
    id: 'turn_right',
    intent: 'move',
    direction: 'turn_right',
    canonicalText: '右に90度回って',
    phrases: [
      '右に回って', '右旋回して', '右のほうを向いて', '時計回りに回転して',
      '右へ曲がって', '少し右を向いて', '右方向へ向きを変えて', '右を見て',
      '右折して', '右に振って', '右向きにして', '3時の方向を向いて',
    ],
  },
  {
    id: 'turn_around',
    intent: 'move',
    direction: 'turn_around',
    canonicalText: '半回転して',
    phrases: [
      '後ろを向いて', '真後ろに反転して', '半回転して', '反対側を向いて',
      'ユーターンして', '180度回って', '逆を向いて', 'くるっと回って',
      '振り返って', '振り向いて', '6時の方向を向いて', '逆向きになって',
    ],
  },
  {
    id: 'strafe_left',
    intent: 'move',
    direction: 'strafe_left',
    canonicalText: '左に横移動して',
    phrases: [
      '左に横移動して', '左へスライドして', '左側に寄せて', '左に避けて',
      '左へカニ歩きして', '左に平行移動して', 'ちょっと左にずれて', '左へかわして',
      '左横にずれて', '左側に寄って',
    ],
  },
  {
    id: 'strafe_right',
    intent: 'move',
    direction: 'strafe_right',
    canonicalText: '右に横移動して',
    phrases: [
      '右に横移動して', '右へスライドして', '右側に寄せて', '右に避けて',
      '右へカニ歩きして', '右に平行移動して', 'ちょっと右にずれて', '右へかわして',
      '右横にずれて', '右側に寄って',
    ],
  },
  {
    id: 'diag_front_left',
    intent: 'move',
    direction: 'diag_front_left',
    canonicalText: '斜め左前に進んで',
    phrases: [
      '斜め左前に進んで', '左斜め前に進んで', '左前に出て', '斜め左前へ移動', '左斜め前に寄って',
    ],
  },
  {
    id: 'diag_front_right',
    intent: 'move',
    direction: 'diag_front_right',
    canonicalText: '斜め右前に進んで',
    phrases: [
      '斜め右前に進んで', '右斜め前に進んで', '右前に出て', '斜め右前へ移動', '右斜め前に寄って',
    ],
  },
  {
    id: 'wait',
    intent: 'wait',
    action: 'wait',
    canonicalText: '3秒待機して',
    phrases: [
      '3秒待って', '待機して', '一時待機', '少し待ってて', 'そのまま待機', 'ポーズして', 'キープして',
    ],
  },
  {
    id: 'navigate_origin',
    intent: 'navigate',
    action: 'goto_waypoint',
    targetKind: 'origin',
    canonicalText: '原点に戻って',
    phrases: [
      '原点に戻って', 'スタート地点に戻って', 'ホームに戻って', '初期位置へ移動して',
      '最初の場所に帰って', '元の位置に戻って', 'ベースに戻って', '原点へ行って',
    ],
  },
  {
    id: 'work_grasp',
    intent: 'work',
    action: 'grasp',
    canonicalText: '目の前の物を掴んで',
    phrases: [
      'あそこの物を取って', '目の前の箱を掴んで', 'それを拾って持ってきて',
      'ボトルを持ち上げて', 'グリッパーを閉じて掴んで', '対象物を回収して',
      'テーブルの上のやつ取って', 'それをキャッチして', '掴み上げて', 'ピックアップして',
    ],
  },
  {
    id: 'work_release',
    intent: 'work',
    action: 'release',
    canonicalText: '手を離して',
    phrases: [
      '手を離して', 'グリッパーを開いて', '持っているものを放して',
      'リリースして開いて', '今掴んでいるやつ離して', 'パッと放して',
    ],
  },
  {
    id: 'work_place',
    intent: 'work',
    action: 'place',
    canonicalText: 'そこに置いて',
    phrases: [
      'そこに置いて', '床に下ろして', 'テーブルの上に降ろして',
      '静かにセットして置いて', '邪魔だからどかして置いて', '片付けて置いて',
    ],
  },
  {
    id: 'history_repeat',
    intent: 'history',
    action: 'repeat',
    canonicalText: 'もう一回',
    phrases: [
      'もう一回', 'もう一度やって', '同じことをやって', '繰り返して', 'リピートして', 'もう一丁',
    ],
  },
  {
    id: 'history_undo',
    intent: 'history',
    action: 'undo',
    canonicalText: 'さっきの逆',
    phrases: [
      'さっきの逆をやって', '元に戻して', '今の逆にして', 'アンドゥして', 'やり直して',
    ],
  },
];

const PROTO_BY_ID = new Map(PROTOTYPES.map((p) => [p.id, p]));

function buildInvertedIndex() {
  const docFreq = new Map();
  const docs = [];

  for (let pIdx = 0; pIdx < PROTOTYPES.length; pIdx += 1) {
    const proto = PROTOTYPES[pIdx];
    for (const phrase of proto.phrases) {
      const clean = normalizeForNgram(phrase);
      const counts = new Map();
      for (let n = 2; n <= 3; n += 1) {
        for (let i = 0; i <= clean.length - n; i += 1) {
          const g = clean.slice(i, i + n);
          counts.set(g, (counts.get(g) || 0) + 1);
        }
      }
      docs.push({ pIdx, counts });
      for (const g of counts.keys()) {
        docFreq.set(g, (docFreq.get(g) || 0) + 1);
      }
    }
  }

  const totalDocs = docs.length;
  const docClass = new Uint8Array(totalDocs);
  const idf = new Map();
  for (const [g, df] of docFreq.entries()) {
    idf.set(g, Math.log((totalDocs + 1) / (df + 1)) + 1);
  }

  const postingsRaw = new Map();
  for (let dIdx = 0; dIdx < totalDocs; dIdx += 1) {
    const { pIdx, counts } = docs[dIdx];
    docClass[dIdx] = pIdx;
    let normSq = 0;
    for (const [g, tf] of counts.entries()) {
      const w = tf * idf.get(g);
      normSq += w * w;
    }
    const invNorm = 1 / (Math.sqrt(normSq) || 1);
    for (const [g, tf] of counts.entries()) {
      const w = tf * idf.get(g) * invNorm;
      let list = postingsRaw.get(g);
      if (!list) {
        list = [];
        postingsRaw.set(g, list);
      }
      list.push(dIdx, w);
    }
  }

  const postings = new Map();
  for (const [g, list] of postingsRaw.entries()) {
    postings.set(g, Float32Array.from(list));
  }

  return { idf, postings, docClass, totalDocs, numClasses: PROTOTYPES.length };
}

const INDEX = buildInvertedIndex();
const docDots = new Float32Array(INDEX.totalDocs);
const touchedDocs = new Uint16Array(INDEX.totalDocs);
const tfidfScores = new Float32Array(INDEX.numClasses);

const LIN_CLASSES = LINEAR_MODEL.classes;
const LIN_BIAS = Float32Array.from(LINEAR_MODEL.bias);
const LIN_WEIGHTS = new Map(
  Object.entries(LINEAR_MODEL.weights).map(([k, arr]) => [k, Float32Array.from(arr)])
);
const linLogits = new Float32Array(LIN_CLASSES.length);
const linProbs = new Float32Array(LIN_CLASSES.length);

function scoreTfidf(maskedText) {
  tfidfScores.fill(0);
  const clean = normalizeForNgram(maskedText);
  const len = clean.length;
  if (len < 2) return 0;

  const qCounts = new Map();
  for (let n = 2; n <= 3; n += 1) {
    const end = len - n;
    for (let i = 0; i <= end; i += 1) {
      const g = clean.slice(i, i + n);
      if (!INDEX.idf.has(g)) continue;
      qCounts.set(g, (qCounts.get(g) || 0) + 1);
    }
  }
  let qNormSq = 0;
  let touchedCount = 0;
  for (const [g, tf] of qCounts) {
    const w = tf * INDEX.idf.get(g);
    qNormSq += w * w;
    const post = INDEX.postings.get(g);
    if (!post) continue;
    for (let p = 0; p < post.length; p += 2) {
      const dIdx = post[p] | 0;
      if (docDots[dIdx] === 0) touchedDocs[touchedCount++] = dIdx;
      docDots[dIdx] += w * post[p + 1];
    }
  }
  if (qNormSq === 0 || touchedCount === 0) return 0;

  const invQNorm = 1 / Math.sqrt(qNormSq);
  let maxSim = 0;
  for (let t = 0; t < touchedCount; t += 1) {
    const dIdx = touchedDocs[t];
    const sim = docDots[dIdx] * invQNorm;
    docDots[dIdx] = 0;
    const cIdx = INDEX.docClass[dIdx];
    if (sim > tfidfScores[cIdx]) tfidfScores[cIdx] = sim;
    if (sim > maxSim) maxSim = sim;
  }
  return maxSim;
}

function scoreLinear(maskedText) {
  const feats = new Map();
  for (let i = 0; i < SLOT_FLAGS.length; i += 1) {
    if (SLOT_FLAGS[i][1].test(maskedText)) {
      feats.set(SLOT_FLAGS[i][0], 1);
    }
  }
  const clean = normalizeForNgram(maskedText);
  const len = clean.length;
  if (len >= 1) {
    feats.set('^' + clean[0], 1);
    feats.set(clean[len - 1] + '$', 1);
  }
  for (let n = 2; n <= 3; n += 1) {
    for (let i = 0; i <= len - n; i += 1) {
      const g = clean.slice(i, i + n);
      feats.set(g, (feats.get(g) || 0) + 1);
    }
  }
  if (feats.size === 0) {
    linProbs.fill(0);
    linProbs[0] = 1;
    return 1;
  }

  let normSq = 0;
  for (const v of feats.values()) normSq += v * v;
  const invNorm = 1 / (Math.sqrt(normSq) || 1);

  for (let c = 0; c < LIN_CLASSES.length; c += 1) {
    linLogits[c] = LIN_BIAS[c];
  }
  for (const [k, v] of feats.entries()) {
    const row = LIN_WEIGHTS.get(k);
    if (!row) continue;
    const fv = v * invNorm;
    for (let p = 0; p < row.length; p += 2) {
      linLogits[row[p] | 0] += fv * row[p + 1];
    }
  }

  let maxLogit = -Infinity;
  for (let c = 0; c < LIN_CLASSES.length; c += 1) {
    if (linLogits[c] > maxLogit) maxLogit = linLogits[c];
  }
  let sumExp = 0;
  for (let c = 0; c < LIN_CLASSES.length; c += 1) {
    const e = Math.exp(linLogits[c] - maxLogit);
    linProbs[c] = e;
    sumExp += e;
  }
  const invSum = 1 / (sumExp || 1);
  for (let c = 0; c < LIN_CLASSES.length; c += 1) {
    linProbs[c] *= invSum;
  }
  return linProbs[0]; // index 0 is 'ood'
}

export function classifySemanticEnsemble(maskedText, opts = {}) {
  const minAuto = opts.minAuto ?? CONFIG.minAutoConfidence;
  const minCandidate = opts.minCandidate ?? CONFIG.minCandidateConfidence;
  const minMargin = opts.minMargin ?? CONFIG.minScoreMargin;

  const clean = normalizeForNgram(maskedText);
  if (clean.length < 2) return null;

  const tfidfMax = scoreTfidf(maskedText);
  const oodProb = scoreLinear(maskedText);

  // Reject chatter / out-of-domain phrases cleanly when OOD dominates and TF-IDF is weak.
  if (oodProb >= 0.45 && tfidfMax < 0.55) {
    return null;
  }

  const ranked = [];
  for (let pIdx = 0; pIdx < PROTOTYPES.length; pIdx += 1) {
    const proto = PROTOTYPES[pIdx];
    const linIdx = LIN_CLASSES.indexOf(proto.id);
    const pLin = linIdx >= 0 ? linProbs[linIdx] : 0;
    const pTf = tfidfScores[pIdx];
    const fused = 0.62 * pLin + 0.38 * pTf;
    if (fused >= minCandidate * 0.85) {
      ranked.push({
        ...proto,
        score: Math.round(fused * 1000) / 1000,
        similarity: Math.round(fused * 1000) / 1000,
        linear_prob: Math.round(pLin * 1000) / 1000,
        tfidf_sim: Math.round(pTf * 1000) / 1000,
      });
    }
  }

  if (ranked.length === 0) return null;
  ranked.sort((a, b) => b.score - a.score);

  const best = ranked[0];
  const second = ranked[1] || null;
  const margin = Math.round((best.score - (second ? second.score : 0)) * 1000) / 1000;

  if (best.score < minCandidate) return null;
  // Require minimum TF-IDF or strong linear evidence so random unseen tokens cannot fire.
  if (best.tfidf_sim < 0.12 && best.linear_prob < 0.72) return null;

  const confident = best.score >= minAuto && best.tfidf_sim >= 0.35 && margin >= minMargin && oodProb < 0.25;
  return {
    best,
    candidates: ranked.slice(0, 2),
    margin,
    oodProb: Math.round(oodProb * 1000) / 1000,
    confident,
  };
}

export function classifySemanticIntent(text, minScore = 0.36) {
  const res = classifySemanticEnsemble(text, { minAuto: minScore, minCandidate: minScore });
  if (!res || !res.confident) return null;
  return res.best;
}
