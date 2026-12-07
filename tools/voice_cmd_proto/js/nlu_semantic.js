// Tier 2: High-speed inverted-index Japanese char n-gram TF-IDF semantic classifier.
// Uses pre-allocated Float32Array accumulators for O(nnz) sparse cosine scoring (<2us/call).

function normalizeForNgram(text) {
  let out = '';
  for (let i = 0; i < text.length; i += 1) {
    let code = text.charCodeAt(i);
    // Katakana -> Hiragana
    if (code >= 0x30a1 && code <= 0x30f6) code -= 0x60;
    // Skip ASCII spaces, digits, Latin letters, and Japanese punctuation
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
    phrases: [
      'ストップ', '止まって', '緊急停止', '非常停止', 'ブレーキかけて',
      'すぐ止めて', '動かないで', '危ないから止めて', '一旦停止して', '停止お願いします',
    ],
  },
  {
    id: 'move_forward',
    intent: 'move',
    direction: 'forward',
    phrases: [
      '前に進んで', 'まっすぐ前進して', 'もう少し近づいて', 'そっちに行って',
      '前方へ移動して', '一歩前へ出て', '奥のほうへ進んで', 'そのまま直進して',
      'ちょっと前に詰めて', '前へ出てきて',
    ],
  },
  {
    id: 'move_backward',
    intent: 'move',
    direction: 'backward',
    phrases: [
      '後ろに下がって', '少し後退して', 'こっちに戻ってきて', '壁から離れて',
      'バックして', '手前に引いて', '一歩後ろへ下がって', '少し離れてください',
      '元の位置に戻って', '後方に下がって',
    ],
  },
  {
    id: 'turn_left',
    intent: 'move',
    direction: 'turn_left',
    phrases: [
      '左に回って', '左旋回して', '左のほうを向いて', '反時計回りに回転して',
      '左へ曲がって', '少し左を向いて', '左方向へ向きを変えて', '左を見て',
    ],
  },
  {
    id: 'turn_right',
    intent: 'move',
    direction: 'turn_right',
    phrases: [
      '右に回って', '右旋回して', '右のほうを向いて', '時計回りに回転して',
      '右へ曲がって', '少し右を向いて', '右方向へ向きを変えて', '右を見て',
    ],
  },
  {
    id: 'turn_around',
    intent: 'move',
    direction: 'turn_around',
    phrases: [
      '後ろを向いて', '真後ろに反転して', '半回転して', '反対側を向いて',
      'ユーターンして', '180度回って', 'こっちを向いて', '逆を向いて',
    ],
  },
  {
    id: 'strafe_left',
    intent: 'move',
    direction: 'strafe_left',
    phrases: [
      '左に横移動して', '左へスライドして', '左側に寄せて', '左に避けて',
      '左へカニ歩きして', '左に平行移動して', 'ちょっと左にずれて',
    ],
  },
  {
    id: 'strafe_right',
    intent: 'move',
    direction: 'strafe_right',
    phrases: [
      '右に横移動して', '右へスライドして', '右側に寄せて', '右に避けて',
      '右へカニ歩きして', '右に平行移動して', 'ちょっと右にずれて',
    ],
  },
  {
    id: 'work_grasp',
    intent: 'work',
    action: 'grasp',
    phrases: [
      'あそこの物を取って', '目の前の箱を掴んで', 'それを拾って持ってきて',
      'ボトルを持ち上げて', 'グリッパーを閉じて掴んで', '対象物を回収して',
      'テーブルの上のやつ取って', 'それをキャッチして', '掴み上げて',
    ],
  },
  {
    id: 'work_release',
    intent: 'work',
    action: 'release',
    phrases: [
      '手を離して', 'グリッパーを開いて', '持っているものを放して',
      'リリースして開いて', '今掴んでいるやつ離して', 'パッと放して',
    ],
  },
  {
    id: 'work_place',
    intent: 'work',
    action: 'place',
    phrases: [
      'そこに置いて', '床に下ろして', 'テーブルの上に降ろして',
      '静かにセットして置いて', '邪魔だからどかして置いて', '片付けて置いて',
    ],
  },
];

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

  // Build inverted postings: ngram -> flat [docIdx, normalizedWeight, ...]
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

  // Convert postings to compact Float32Array (even=docIdx, odd=weight) for cache-friendly inner loop.
  const postings = new Map();
  for (const [g, list] of postingsRaw.entries()) {
    postings.set(g, Float32Array.from(list));
  }

  return { idf, postings, docClass, totalDocs, numClasses: PROTOTYPES.length };
}

const INDEX = buildInvertedIndex();
const docDots = new Float32Array(INDEX.totalDocs);
const touchedDocs = new Uint16Array(INDEX.totalDocs);
const classBest = new Float32Array(INDEX.numClasses);

export function classifySemanticIntent(text, minScore = 0.36) {
  const clean = normalizeForNgram(text);
  const len = clean.length;
  if (len < 2) return null;

  let qNormSq = 0;
  let touchedCount = 0;

  // Aggregate query n-gram term frequencies so repeated n-grams normalize accurately.
  const qCounts = new Map();
  for (let n = 2; n <= 3; n += 1) {
    const end = len - n;
    for (let i = 0; i <= end; i += 1) {
      const g = clean.slice(i, i + n);
      if (!INDEX.idf.has(g)) continue;
      qCounts.set(g, (qCounts.get(g) || 0) + 1);
    }
  }

  // Accumulate sparse dot products directly via inverted postings.
  for (const [g, tf] of qCounts.entries()) {
    const idfW = INDEX.idf.get(g);
    const qW = tf * idfW;
    qNormSq += qW * qW;
    const post = INDEX.postings.get(g);
    if (!post) continue;
    for (let p = 0; p < post.length; p += 2) {
      const dIdx = post[p] | 0;
      if (docDots[dIdx] === 0) {
        touchedDocs[touchedCount++] = dIdx;
      }
      docDots[dIdx] += qW * post[p + 1];
    }
  }

  if (qNormSq === 0 || touchedCount === 0) return null;
  const invQNorm = 1 / Math.sqrt(qNormSq);

  classBest.fill(0);
  for (let t = 0; t < touchedCount; t += 1) {
    const dIdx = touchedDocs[t];
    const sim = docDots[dIdx] * invQNorm;
    docDots[dIdx] = 0; // Reset only touched entries: O(touched) instead of O(totalDocs).
    const cIdx = INDEX.docClass[dIdx];
    if (sim > classBest[cIdx]) classBest[cIdx] = sim;
  }

  let bestIdx = -1;
  let bestScore = 0;
  let secondScore = 0;
  for (let c = 0; c < INDEX.numClasses; c += 1) {
    const s = classBest[c];
    if (s > bestScore) {
      secondScore = bestScore;
      bestScore = s;
      bestIdx = c;
    } else if (s > secondScore) {
      secondScore = s;
    }
  }

  if (bestIdx === -1 || bestScore < minScore) return null;
  if (bestScore < 0.5 && bestScore - secondScore < 0.06) return null;

  return {
    ...PROTOTYPES[bestIdx],
    similarity: Math.round(bestScore * 1000) / 1000,
  };
}
