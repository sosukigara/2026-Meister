// Ultra-fast flat Float32Array 4x-unrolled dot-product classifier for normalized ruri-v3 embeddings.
// Zero per-call allocations; classifies against ~30 prototypes in <10us.

import { RURI_CLASSES } from './ruri_prototypes.js';

export function l2NormalizeInPlace(vec, offset = 0, dim = vec.length) {
  let sumSq = 0;
  const end = offset + dim;
  for (let i = offset; i < end; i += 1) {
    const v = vec[i];
    sumSq += v * v;
  }
  const norm = Math.sqrt(sumSq);
  if (norm > 1e-8) {
    const inv = 1 / norm;
    for (let i = offset; i < end; i += 1) vec[i] *= inv;
  }
  return vec;
}

export class RuriVectorScorer {
  constructor(protoMatrix, dim, classIndices, numClasses = RURI_CLASSES.length) {
    this.matrix = protoMatrix; // flat normalized Float32Array [numProtos * dim]
    this.dim = dim;
    this.classIndices = classIndices; // Uint8Array [numProtos]
    this.numProtos = classIndices.length;
    this.numClasses = numClasses;
    this.classScores = new Float32Array(numClasses);
  }

  classify(queryVec, options = {}) {
    const minScore = options.minScore ?? 0.52;
    const minMargin = options.minMargin ?? 0.03;
    const dim = this.dim;
    const matrix = this.matrix;
    const classIndices = this.classIndices;
    const classScores = this.classScores;

    classScores.fill(-1);

    // 4x unrolled dot product across pre-normalized flat Float32Array rows.
    const dim4 = dim - (dim & 3);
    for (let p = 0; p < this.numProtos; p += 1) {
      const base = p * dim;
      let s0 = 0;
      let s1 = 0;
      let s2 = 0;
      let s3 = 0;
      let j = 0;
      for (; j < dim4; j += 4) {
        s0 += queryVec[j] * matrix[base + j];
        s1 += queryVec[j + 1] * matrix[base + j + 1];
        s2 += queryVec[j + 2] * matrix[base + j + 2];
        s3 += queryVec[j + 3] * matrix[base + j + 3];
      }
      let dot = s0 + s1 + s2 + s3;
      for (; j < dim; j += 1) {
        dot += queryVec[j] * matrix[base + j];
      }
      const cIdx = classIndices[p];
      if (dot > classScores[cIdx]) classScores[cIdx] = dot;
    }

    let bestIdx = -1;
    let bestScore = -1;
    let secondScore = -1;
    let negativeScore = -1;

    for (let c = 0; c < this.numClasses; c += 1) {
      const score = classScores[c];
      if (RURI_CLASSES[c].isNegative) {
        if (score > negativeScore) negativeScore = score;
        continue;
      }
      if (score > bestScore) {
        secondScore = bestScore;
        bestScore = score;
        bestIdx = c;
      } else if (score > secondScore) {
        secondScore = score;
      }
    }

    // Reject if closer to chatter/negative class, below threshold, or ambiguous margin.
    if (bestIdx === -1 || bestScore < minScore) return null;
    if (negativeScore >= bestScore - 0.01) return null;
    if (bestScore < 0.72 && bestScore - secondScore < minMargin) return null;

    return {
      ...RURI_CLASSES[bestIdx],
      similarity: Math.round(bestScore * 1000) / 1000,
    };
  }
}
