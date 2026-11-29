import { CONFIG } from './config.js';
import {
  ASR_REPLACEMENTS,
  FILLER_PATTERNS,
  KANA_NUM_TOKENS,
  KANJI_DIGITS,
  KANJI_SMALL_UNITS,
  MOVE_DIRECTIONS,
  OBJECT_HINTS,
  STOP_PATTERNS,
  TARGET_REGIONS,
  WORK_ACTIONS,
} from './nlu_dict.js';

export function normalizeText(raw) {
  if (typeof raw !== 'string') return '';
  let text = raw.trim();
  // Convert full-width ASCII alphanumerics and decimal point to half-width.
  text = text.replace(/[０-９Ａ-Ｚａ-ｚ．]/g, (ch) =>
    String.fromCharCode(ch.charCodeAt(0) - 0xfee0)
  );
  // Vosk Japanese models insert spaces between subwords; collapse them while keeping ASCII word boundaries.
  text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[^\x00-\x7F])/g, '');
  text = text.replace(/(?<=[0-9.])\s+(?=[^\x00-\x7F])/g, '');
  text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[0-9.])/g, '');
  text = text.replace(/[、,。\u3000]+/g, ' ').replace(/\s+/g, ' ').trim();
  text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[^\x00-\x7F])/g, '');

  for (const [pattern, replacement] of ASR_REPLACEMENTS) {
    text = text.replace(pattern, replacement);
  }
  return text;
}

function stripFillers(text) {
  let out = text;
  for (const pattern of FILLER_PATTERNS) {
    out = out.replace(pattern, '');
  }
  return out.trim();
}

export function parseKanaNumber(str) {
  if (typeof str !== 'string' || !str) return null;
  const decParts = str.split('てん');
  if (decParts.length === 2) {
    const intVal = parseKanaInteger(decParts[0]);
    const fracVal = parseKanaFraction(decParts[1]);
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
    const match = KANA_NUM_TOKENS.find(([k, v]) => v < 10 && rem.startsWith(k));
    if (!match) return null;
    digits += String(match[1]);
    rem = rem.slice(match[0].length);
  }
  return digits.length > 0 ? digits : null;
}

function parseKanaInteger(str) {
  if (!str) return null;
  let rem = str;
  let total = 0;
  let matched = false;
  // Enforce strictly descending place values (100 -> 10 -> 1) so particle "に" before "きゅうじゅう" isn't parsed as 2+90.
  let maxAllowedPlace = 1000;
  while (rem.length > 0) {
    const match = KANA_NUM_TOKENS.find(([k]) => rem.startsWith(k));
    if (!match) return null;
    const val = match[1];
    const place = val >= 100 ? 100 : val >= 10 ? 10 : 1;
    if (place >= maxAllowedPlace) return null;
    maxAllowedPlace = place;
    total += val;
    rem = rem.slice(match[0].length);
    matched = true;
  }
  return matched ? total : null;
}

export function parseJapaneseNumber(token) {
  if (typeof token !== 'string' || token.length === 0) return null;
  if (/^\d+(?:\.\d+)?$/.test(token)) return Number.parseFloat(token);
  if (token === '半' || token === 'はん') return 0.5;

  const decParts = token.split(/[点・.]/);
  if (decParts.length === 2) {
    const intPart = parseKanjiInteger(decParts[0]);
    const fracDigits = [...decParts[1]].map((ch) =>
      ch in KANJI_DIGITS ? String(KANJI_DIGITS[ch]) : /\d/.test(ch) ? ch : null
    );
    if (intPart !== null && fracDigits.length > 0 && fracDigits.every((d) => d !== null)) {
      return Number.parseFloat(`${intPart}.${fracDigits.join('')}`);
    }
    return null;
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
  for (const ch of str) {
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

function roundMetric(value) {
  return Math.round(value * 1000) / 1000;
}

function clampMetric(value, maxVal) {
  if (value > maxVal) return { value: maxVal, clamped: true };
  if (value < 0) return { value: 0, clamped: true };
  return { value, clamped: false };
}

// Extract numeric token (Arabic, Kanji, or Kana) immediately preceding a unit regex.
function matchNumberBeforeUnit(text, unitRegexSrc) {
  const numSrc =
    '(\\d+(?:\\.\\d+)?|[〇零一二三四五六七八九十百千]+(?:[点・.]?[〇零一二三四五六七八九]+)?|[ぁ-んゼロ]+|半)';
  const m = text.match(new RegExp(`${numSrc}\\s*${unitRegexSrc}`, 'i'));
  if (!m) return null;
  const rawToken = m[1];
  const direct = parseJapaneseNumber(rawToken);
  if (direct !== null) return direct;

  // If kana capture absorbed a preceding word (e.g. "まえにさんじゅうご"), try suffixes.
  for (let i = 1; i < rawToken.length; i += 1) {
    const suffixVal = parseKanaNumber(rawToken.slice(i));
    if (suffixVal !== null) return suffixVal;
  }
  return null;
}

function extractDistanceM(text) {
  const meterHalf = matchNumberBeforeUnit(text, '(?:メートル|m)半');
  if (meterHalf !== null) {
    return { distanceM: roundMetric(meterHalf + 0.5), inferred: false, source: 'explicit' };
  }

  const meters = matchNumberBeforeUnit(text, '(?:メートル|m(?![a-z]))');
  if (meters !== null) {
    return { distanceM: roundMetric(meters), inferred: false, source: 'explicit' };
  }

  const cm = matchNumberBeforeUnit(text, '(?:センチ|cm)');
  if (cm !== null) {
    return { distanceM: roundMetric(cm / 100), inferred: false, source: 'explicit' };
  }

  const mm = matchNumberBeforeUnit(text, '(?:ミリ|mm)');
  if (mm !== null) {
    return { distanceM: roundMetric(mm / 1000), inferred: false, source: 'explicit' };
  }

  for (const [word, val] of Object.entries(CONFIG.vagueDistancesM)) {
    if (text.includes(word)) {
      return { distanceM: val, inferred: false, source: 'vague' };
    }
  }

  return { distanceM: CONFIG.defaultDistanceM, inferred: true, source: 'default' };
}

function extractAngleDeg(text, direction) {
  if (direction === 'turn_around') {
    return { angleDeg: 180, inferred: false, source: 'explicit' };
  }
  const deg = matchNumberBeforeUnit(text, '(?:度|°|ど)');
  if (deg !== null) {
    return { angleDeg: roundMetric(deg), inferred: false, source: 'explicit' };
  }
  for (const [word, val] of Object.entries(CONFIG.vagueAnglesDeg)) {
    if (text.includes(word)) {
      return { angleDeg: val, inferred: false, source: 'vague' };
    }
  }
  return { angleDeg: CONFIG.defaultTurnDeg, inferred: true, source: 'default' };
}

function extractWorkCommand(text) {
  const actionEntry = WORK_ACTIONS.find((item) => item.pattern.test(text));
  if (!actionEntry) return null;

  const regionEntry = TARGET_REGIONS.find((item) => item.pattern.test(text));
  const objectEntry = OBJECT_HINTS.find((item) => item.pattern.test(text));

  const targetMatch = text.match(
    /(.+?)(?:を|の)?(?:取って|取れ|取る|掴んで|掴め|掴む|拾って|拾え|拾う|持って|持ち上げて|離して|放して|置いて|下ろして|降ろして)/
  );
  const targetText = targetMatch ? targetMatch[1].replace(/[をにへ]$/, '').trim() : '';

  return {
    intent: 'work',
    command: {
      action: actionEntry.action,
      target_region: regionEntry ? regionEntry.region : 'unspecified',
      target_label: objectEntry ? objectEntry.label : 'object',
      ...(targetText ? { target_text: targetText } : {}),
    },
    confidence: regionEntry || objectEntry ? 0.92 : 0.8,
  };
}

function extractMoveCommand(text) {
  const dirEntry = MOVE_DIRECTIONS.find((item) => item.pattern.test(text));
  if (!dirEntry) return null;

  const isTurn = dirEntry.direction.startsWith('turn_');
  const dist = extractDistanceM(text);

  if (isTurn) {
    const ang = extractAngleDeg(text, dirEntry.direction);
    const boundedAng = clampMetric(ang.angleDeg, CONFIG.maxTurnDeg);
    // ROS REP-103 right-hand rule: +Z is counter-clockwise (left), -Z is clockwise (right).
    const sign = dirEntry.direction === 'turn_right' ? -1 : 1;
    const command = {
      action: 'move',
      direction: dirEntry.direction,
      angle_deg: boundedAng.value,
      angular_z_deg: roundMetric(sign * boundedAng.value),
      linear_x_m: 0,
      angle_inferred: ang.inferred,
      ...(boundedAng.clamped ? { clamped: true } : {}),
    };
    if (dist.source === 'explicit') {
      const boundedDist = clampMetric(dist.distanceM, CONFIG.maxDistanceM);
      command.distance_m = boundedDist.value;
      if (boundedDist.clamped) command.clamped = true;
    }
    return {
      intent: 'move',
      command,
      confidence: ang.inferred ? 0.82 : 0.95,
    };
  }

  const boundedDist = clampMetric(dist.distanceM, CONFIG.maxDistanceM);
  const sign = dirEntry.direction === 'backward' ? -1 : 1;
  return {
    intent: 'move',
    command: {
      action: 'move',
      direction: dirEntry.direction,
      distance_m: boundedDist.value,
      linear_x_m: roundMetric(sign * boundedDist.value),
      angular_z_deg: 0,
      distance_inferred: dist.inferred,
      ...(boundedDist.clamped ? { clamped: true } : {}),
    },
    confidence: dist.inferred ? 0.8 : 0.95,
  };
}

export function parseCommand(rawText, now = new Date()) {
  const timestamp = now instanceof Date ? now.toISOString() : new Date().toISOString();
  const normalized = normalizeText(rawText);

  if (!normalized) {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      intent: 'unknown',
      command: null,
      raw_text: typeof rawText === 'string' ? rawText : '',
      normalized_text: '',
      confidence: 0,
      reason: 'empty_input',
    };
  }

  // Safety first: emergency stop runs before filler stripping so "ちょっと待って" always stops.
  if (STOP_PATTERNS.some((pat) => pat.test(normalized))) {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      intent: 'stop',
      command: {
        action: 'emergency_stop',
        priority: 'immediate',
        linear_x_m: 0,
        angular_z_deg: 0,
      },
      raw_text: rawText,
      normalized_text: normalized,
      confidence: 1.0,
    };
  }

  const cleaned = stripFillers(normalized);

  // Evaluate work intent before move so "目の前のもの取って" doesn't get misclassified as forward move.
  const work = extractWorkCommand(cleaned);
  if (work) {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      ...work,
      raw_text: rawText,
      normalized_text: cleaned,
    };
  }

  const move = extractMoveCommand(cleaned);
  if (move) {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      ...move,
      raw_text: rawText,
      normalized_text: cleaned,
    };
  }

  return {
    schema_version: CONFIG.schemaVersion,
    timestamp,
    intent: 'unknown',
    command: null,
    raw_text: rawText,
    normalized_text: cleaned,
    confidence: 0,
    reason: 'no_matching_intent',
  };
}
