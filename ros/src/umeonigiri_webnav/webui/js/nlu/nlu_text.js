import { CONFIG } from './config.js';
import {
  ASR_REPLACEMENTS,
  FILLER_PATTERNS,
  FUZZY_KEYWORDS,
  KANA_NUM_TOKENS,
  KANJI_DIGITS,
  KANJI_SMALL_UNITS,
  SPEED_HINTS,
} from './nlu_dict.js';

// Pre-compiled unit extraction regexes (avoids new RegExp() on every parseCommand call).
const NUM_SRC =
  '(\\d+(?:\\.\\d+)?|[〇零一二三四五六七八九十百千]+(?:[点・.]?[〇零一二三四五六七八九]+)?|[ぁ-んゼロ]+|半)';
const RE_METER_HALF = new RegExp(`${NUM_SRC}\\s*(?:メートル|m)半`, 'i');
const RE_METER = new RegExp(`${NUM_SRC}\\s*(?:メートル|m(?![a-z]))`, 'i');
const RE_CM = new RegExp(`${NUM_SRC}\\s*(?:センチ|cm)`, 'i');
const RE_MM = new RegExp(`${NUM_SRC}\\s*(?:ミリ|mm)`, 'i');
const RE_STEP = new RegExp(`${NUM_SRC}\\s*歩`, 'i');
const RE_DEG = new RegExp(`${NUM_SRC}\\s*(?:度|°|ど)`, 'i');
const RE_SEC = new RegExp(`${NUM_SRC}\\s*(?:秒|sec|s(?![a-z]))`, 'i');
const RE_MIN = new RegExp(`${NUM_SRC}\\s*分`, 'i');

// Global variants for slot masking so repeated units in one utterance are all masked.
const RE_METER_HALF_G = new RegExp(RE_METER_HALF.source, 'gi');
const RE_METER_G = new RegExp(RE_METER.source, 'gi');
const RE_CM_G = new RegExp(RE_CM.source, 'gi');
const RE_MM_G = new RegExp(RE_MM.source, 'gi');
const RE_STEP_G = new RegExp(RE_STEP.source, 'gi');
const RE_DEG_G = new RegExp(RE_DEG.source, 'gi');
const RE_SEC_G = new RegExp(RE_SEC.source, 'gi');
const RE_MIN_G = new RegExp(RE_MIN.source, 'gi');
const SPEED_HINT_MASK_PATTERNS = SPEED_HINTS.map(
  (entry) => new RegExp(entry.pattern.source, entry.pattern.flags.includes('g') ? entry.pattern.flags : `${entry.pattern.flags}g`)
);
const RE_SELF_CORRECTION =
  /^(?:.+?)(?:じゃなくて|ではなくて|じゃなく|ではなく|いや、?|やっぱり|やっぱ|違う、?|ちがう、?)(.+)$/;
const RE_NEGATION_CONTRAST =
  /^(?:.+?)(?:進ま|動か|曲がら|回ら|下がら|戻ら|行か|近づか|離れ|寄ら|避け|し|せ)ないで[、,\s]*(.+)$/;
const RE_POLITE_TAIL_ONLY = /^(?:ください|くれ|お願い(?:します|いたします|ね)?|ね|よ|ほしい|欲しい)[。.!！?？]*$/;

const RE_KANA_ONLY = /^[\u3041-\u3096ー]+$/;
const VAGUE_DIST_ENTRIES = Object.entries(CONFIG.vagueDistancesM);
const VAGUE_ANG_ENTRIES = Object.entries(CONFIG.vagueAnglesDeg);

// Reusable Levenshtein scratch buffers (zero per-call typed array allocations).
let levPrev = new Int16Array(32);
let levCurr = new Int16Array(32);

export function toHiragana(str) {
  let out = '';
  let changed = false;
  for (let i = 0; i < str.length; i += 1) {
    const code = str.charCodeAt(i);
    if (code >= 0x30a1 && code <= 0x30f6) {
      out += String.fromCharCode(code - 0x60);
      changed = true;
    } else {
      out += str[i];
    }
  }
  return changed ? out : str;
}

function boundedLevenshtein(a, b, maxDist) {
  const la = a.length;
  const lb = b.length;
  if (Math.abs(la - lb) > maxDist) return maxDist + 1;
  if (a === b) return 0;

  if (levPrev.length <= lb) {
    levPrev = new Int16Array(lb + 8);
    levCurr = new Int16Array(lb + 8);
  }
  let prev = levPrev;
  let curr = levCurr;
  for (let j = 0; j <= lb; j += 1) prev[j] = j;

  for (let i = 1; i <= la; i += 1) {
    curr[0] = i;
    let rowMin = i;
    const ca = a.charCodeAt(i - 1);
    for (let j = 1; j <= lb; j += 1) {
      const cost = ca === b.charCodeAt(j - 1) ? 0 : 1;
      const d1 = prev[j] + 1;
      const d2 = curr[j - 1] + 1;
      const d3 = prev[j - 1] + cost;
      const val = d1 < d2 ? (d1 < d3 ? d1 : d3) : (d2 < d3 ? d2 : d3);
      curr[j] = val;
      if (val < rowMin) rowMin = val;
    }
    if (rowMin > maxDist) return maxDist + 1;
    const tmp = prev;
    prev = curr;
    curr = tmp;
  }
  return prev[lb];
}

export function applyFuzzyKanaRecovery(text) {
  const hira = toHiragana(text);
  let out = text;
  let repaired = false;

  for (let k = 0; k < FUZZY_KEYWORDS.length; k += 1) {
    const { kana, replace, maxDist } = FUZZY_KEYWORDS[k];
    if (out.includes(replace)) continue;
    const kLen = kana.length;
    let bestStart = -1;
    let bestEnd = -1;
    let bestDist = maxDist + 1;

    // For short 3-4 char keywords, disallow length-shrinking deletions that match unrelated verb endings (e.g. 繋がって -> さがって).
    const minWin = kLen <= 4 ? kLen : (kLen - maxDist > 2 ? kLen - maxDist : 2);
    const maxWin = kLen + maxDist < hira.length ? kLen + maxDist : hira.length;
    for (let winLen = minWin; winLen <= maxWin; winLen += 1) {
      const limit = hira.length - winLen;
      for (let i = 0; i <= limit; i += 1) {
        const sub = hira.slice(i, i + winLen);
        if (!RE_KANA_ONLY.test(sub)) continue;
        const d = boundedLevenshtein(sub, kana, maxDist);
        if (d > 0 && d < bestDist) {
          bestDist = d;
          bestStart = i;
          bestEnd = i + winLen;
        }
      }
    }

    if (bestStart !== -1) {
      out = out.slice(0, bestStart) + replace + out.slice(bestEnd);
      repaired = true;
      break;
    }
  }
  return { text: out, repaired };
}

export function resolveSelfCorrection(text) {
  const replaceMatch = text.match(RE_SELF_CORRECTION);
  if (replaceMatch) {
    const tail = replaceMatch[1].trim();
    if (tail.length >= 2) return tail;
  }
  // Handle "前に行かないで後ろに下がって" while leaving standalone "前に行かないでください" negated.
  const contrastMatch = text.match(RE_NEGATION_CONTRAST);
  if (contrastMatch) {
    const tail = contrastMatch[1].trim();
    if (tail.length >= 2 && !RE_POLITE_TAIL_ONLY.test(tail)) return tail;
  }
  return text;
}

export function normalizeText(raw) {
  if (typeof raw !== 'string') return '';
  let text = raw.trim();
  if (!text) return '';
  text = text.replace(/[０-９Ａ-Ｚａ-ｚ．]/g, (ch) =>
    String.fromCharCode(ch.charCodeAt(0) - 0xfee0)
  );
  if (text.includes(' ') || text.includes('\u3000') || text.includes('、') || text.includes('。') || text.includes(',')) {
    text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[^\x00-\x7F])/g, '');
    text = text.replace(/(?<=[0-9.])\s+(?=[^\x00-\x7F])/g, '');
    text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[0-9.])/g, '');
    text = text.replace(/[、,。\u3000]+/g, ' ').replace(/\s+/g, ' ').trim();
    text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[^\x00-\x7F])/g, '');
  }

  for (let i = 0; i < ASR_REPLACEMENTS.length; i += 1) {
    const entry = ASR_REPLACEMENTS[i];
    text = text.replace(entry[0], entry[1]);
  }
  return text;
}

export function stripFillers(text) {
  let out = text;
  for (let i = 0; i < FILLER_PATTERNS.length; i += 1) {
    out = out.replace(FILLER_PATTERNS[i], '');
  }
  return out.trim();
}

export function parseKanaNumber(str) {
  if (typeof str !== 'string' || !str) return null;
  const decIdx = str.indexOf('てん');
  if (decIdx !== -1 && str.indexOf('てん', decIdx + 2) === -1) {
    const intVal = parseKanaInteger(str.slice(0, decIdx));
    const fracVal = parseKanaFraction(str.slice(decIdx + 2));
    if (intVal !== null && fracVal !== null) {
      return Number.parseFloat(`${intVal}.${fracVal}`);
    }
    return null;
  }
  return parseKanaInteger(str);
}

function parseKanaFraction(str) {
  let rem = str;
  let digits = '';
  while (rem.length > 0) {
    let matched = null;
    for (let i = 0; i < KANA_NUM_TOKENS.length; i += 1) {
      const tok = KANA_NUM_TOKENS[i];
      if (tok[1] < 10 && rem.startsWith(tok[0])) {
        matched = tok;
        break;
      }
    }
    if (!matched) return null;
    digits += String(matched[1]);
    rem = rem.slice(matched[0].length);
  }
  return digits.length > 0 ? digits : null;
}

function parseKanaInteger(str) {
  if (!str) return null;
  let rem = str;
  let total = 0;
  let matchedAny = false;
  let maxAllowedPlace = 1000;
  while (rem.length > 0) {
    let matched = null;
    for (let i = 0; i < KANA_NUM_TOKENS.length; i += 1) {
      const tok = KANA_NUM_TOKENS[i];
      if (rem.startsWith(tok[0])) {
        matched = tok;
        break;
      }
    }
    if (!matched) return null;
    const val = matched[1];
    const place = val >= 100 ? 100 : val >= 10 ? 10 : 1;
    if (place >= maxAllowedPlace) return null;
    maxAllowedPlace = place;
    total += val;
    rem = rem.slice(matched[0].length);
    matchedAny = true;
  }
  return matchedAny ? total : null;
}

export function parseJapaneseNumber(token) {
  if (typeof token !== 'string' || token.length === 0) return null;
  if (/^\d+(?:\.\d+)?$/.test(token)) return Number.parseFloat(token);
  if (token === '半' || token === 'はん') return 0.5;

  const decParts = token.split(/[点・.]/);
  if (decParts.length === 2) {
    const intPart = parseKanjiInteger(decParts[0]);
    if (intPart === null) return null;
    let frac = '';
    for (let i = 0; i < decParts[1].length; i += 1) {
      const ch = decParts[1][i];
      if (ch in KANJI_DIGITS) frac += String(KANJI_DIGITS[ch]);
      else if (ch >= '0' && ch <= '9') frac += ch;
      else return null;
    }
    return frac.length > 0 ? Number.parseFloat(`${intPart}.${frac}`) : null;
  }

  const kanji = parseKanjiInteger(token);
  if (kanji !== null) return kanji;
  return parseKanaNumber(token);
}

function parseKanjiInteger(str) {
  if (!str) return null;
  if (/^\d+$/.test(str)) return Number.parseInt(str, 10);

  let total = 0;
  let current = 0;
  let matchedAny = false;
  for (let i = 0; i < str.length; i += 1) {
    const ch = str[i];
    if (ch in KANJI_DIGITS) {
      current = current * 10 + KANJI_DIGITS[ch];
      matchedAny = true;
    } else if (ch in KANJI_SMALL_UNITS) {
      const unit = KANJI_SMALL_UNITS[ch];
      total += (current === 0 ? 1 : current) * unit;
      current = 0;
      matchedAny = true;
    } else {
      return null;
    }
  }
  return matchedAny ? total + current : null;
}

export function roundMetric(value) {
  if (!Number.isFinite(value)) return 0;
  return Math.round(value * 1000) / 1000;
}

export function clampMetric(value, maxVal) {
  if (!Number.isFinite(value)) return { value: 0, clamped: true };
  if (value > maxVal) return { value: maxVal, clamped: true };
  if (value < 0) return { value: 0, clamped: true };
  return { value, clamped: false };
}

function matchCompiledUnit(text, regex) {
  const m = regex.exec(text);
  if (!m) return null;
  const rawToken = m[1];
  const direct = parseJapaneseNumber(rawToken);
  if (direct !== null) return direct;

  for (let i = 1; i < rawToken.length; i += 1) {
    const suffixVal = parseKanaNumber(rawToken.slice(i));
    if (suffixVal !== null) return suffixVal;
  }
  return null;
}

export function extractDistanceM(text) {
  const meterHalf = matchCompiledUnit(text, RE_METER_HALF);
  if (meterHalf !== null) {
    return { distanceM: roundMetric(meterHalf + 0.5), inferred: false, source: 'explicit' };
  }
  const meters = matchCompiledUnit(text, RE_METER);
  if (meters !== null) {
    return { distanceM: roundMetric(meters), inferred: false, source: 'explicit' };
  }
  const cm = matchCompiledUnit(text, RE_CM);
  if (cm !== null) {
    return { distanceM: roundMetric(cm / 100), inferred: false, source: 'explicit' };
  }
  const mm = matchCompiledUnit(text, RE_MM);
  if (mm !== null) {
    return { distanceM: roundMetric(mm / 1000), inferred: false, source: 'explicit' };
  }
  const steps = matchCompiledUnit(text, RE_STEP);
  if (steps !== null) {
    return { distanceM: roundMetric(steps * 0.3), inferred: false, source: 'vague' };
  }
  for (let i = 0; i < VAGUE_DIST_ENTRIES.length; i += 1) {
    if (text.includes(VAGUE_DIST_ENTRIES[i][0])) {
      return { distanceM: VAGUE_DIST_ENTRIES[i][1], inferred: false, source: 'vague' };
    }
  }
  return { distanceM: CONFIG.defaultDistanceM, inferred: true, source: 'default' };
}

export function extractAngleDeg(text, direction) {
  if (direction === 'turn_around') {
    return { angleDeg: 180, inferred: false, source: 'explicit' };
  }
  if (direction === 'spin_left' || direction === 'spin_right') {
    return { angleDeg: 360, inferred: false, source: 'explicit' };
  }
  if (text.includes('直角') || text.includes('3時の方向') || text.includes('9時の方向')) {
    return { angleDeg: 90, inferred: false, source: 'explicit' };
  }
  if (text.includes('一回転') || text.includes('1回転') || text.includes('一周')) {
    return { angleDeg: 360, inferred: false, source: 'explicit' };
  }
  const deg = matchCompiledUnit(text, RE_DEG);
  if (deg !== null) {
    return { angleDeg: roundMetric(deg), inferred: false, source: 'explicit' };
  }
  for (let i = 0; i < VAGUE_ANG_ENTRIES.length; i += 1) {
    if (text.includes(VAGUE_ANG_ENTRIES[i][0])) {
      return { angleDeg: VAGUE_ANG_ENTRIES[i][1], inferred: false, source: 'vague' };
    }
  }
  return { angleDeg: CONFIG.defaultTurnDeg, inferred: true, source: 'default' };
}

export function extractDurationSec(text) {
  const sec = matchCompiledUnit(text, RE_SEC);
  if (sec !== null) {
    const bounded = clampMetric(sec, CONFIG.maxWaitSec);
    return { durationS: Math.max(0.1, roundMetric(bounded.value)), inferred: false, clamped: bounded.clamped };
  }
  const min = matchCompiledUnit(text, RE_MIN);
  if (min !== null) {
    const bounded = clampMetric(min * 60, CONFIG.maxWaitSec);
    return { durationS: Math.max(0.1, roundMetric(bounded.value)), inferred: false, clamped: bounded.clamped };
  }
  if (text.includes('しばらく')) return { durationS: 5.0, inferred: false, clamped: false };
  if (text.includes('ちょっと') || text.includes('少し')) return { durationS: 2.0, inferred: false, clamped: false };
  return { durationS: CONFIG.defaultWaitSec, inferred: true, clamped: false };
}

export function extractSpeedHint(text) {
  for (let i = 0; i < SPEED_HINTS.length; i += 1) {
    if (SPEED_HINTS[i].pattern.test(text)) return SPEED_HINTS[i].speed;
  }
  return null;
}

// Mask concrete numbers/units/places/speed before semantic classification so
// arbitrary numbers or waypoint labels never dilute the intent skeleton.
export function maskSlotsForClassifier(text) {
  if (typeof text !== 'string') return '';
  let out = text;
  out = out.replace(RE_METER_HALF_G, '<DIST>');
  out = out.replace(RE_METER_G, '<DIST>');
  out = out.replace(RE_CM_G, '<DIST>');
  out = out.replace(RE_MM_G, '<DIST>');
  out = out.replace(RE_STEP_G, '<DIST>');
  out = out.replace(RE_DEG_G, '<ANGLE>');
  out = out.replace(RE_SEC_G, '<TIME>');
  out = out.replace(RE_MIN_G, '<TIME>');
  out = out.replace(/(?:目的地|ポイント|地点)\s*[0-9〇零一二三四五六七八九十]+|[0-9〇零一二三四五六七八九十]+\s*(?:番目|番)/g, '<PLACE>');
  for (let i = 0; i < SPEED_HINT_MASK_PATTERNS.length; i += 1) {
    out = out.replace(SPEED_HINT_MASK_PATTERNS[i], '<SPEED>');
  }
  return out;
}
