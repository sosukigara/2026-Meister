import { CONFIG } from './config.js';

const KANJI_DIGITS = Object.freeze({
  〇: 0, 零: 0, 一: 1, 二: 2, 三: 3, 四: 4, 五: 5, 六: 6, 七: 7, 八: 8, 九: 9,
});

const KANJI_SMALL_UNITS = Object.freeze({
  十: 10, 百: 100, 千: 1000,
});

// Vosk small-ja frequently mishears unit words or outputs kana; order matters (longer first).
const ASR_REPLACEMENTS = [
  [/名取る/g, 'メートル'],
  [/メトル/g, 'メートル'],
  [/メーター/g, 'メートル'],
  [/メータ/g, 'メートル'],
  [/めーとる/g, 'メートル'],
  [/線地/g, 'センチ'],
  [/戦地/g, 'センチ'],
  [/専知/g, 'センチ'],
  [/せんち/g, 'センチ'],
  [/ミリメートル/g, 'ミリ'],
  [/みりめーとる/g, 'ミリ'],
  [/みり/g, 'ミリ'],
  [/すとっぷ/g, 'ストップ'],
  [/ストプ/g, 'ストップ'],
  [/とまれ/g, '止まれ'],
  [/とまって/g, '止まって'],
  [/とめて/g, '止めて'],
  [/すすんで/g, '進んで'],
  [/すすむ/g, '進む'],
  [/さがって/g, '下がって'],
  [/さがる/g, '下がる'],
  [/まがって/g, '曲がって'],
  [/まわって/g, '回って'],
  [/うしろ/g, '後ろ'],
  [/まえ/g, '前'],
  [/ひだり/g, '左'],
  [/みぎ/g, '右'],
  [/とって/g, '取って'],
  [/つかんで/g, '掴んで'],
  [/ひろって/g, '拾って'],
  [/はなして/g, '離して'],
  [/おいて/g, '置いて'],
  [/いってんご/g, '1.5'],
  [/れいてんご/g, '0.5'],
  [/にめーとる|にメートル/g, '2メートル'],
  [/いちめーとる|いちメートル/g, '1メートル'],
  [/さんめーとる|さんメートル/g, '3メートル'],
  [/ごじゅうセンチ/g, '50センチ'],
  [/ひゃくセンチ/g, '100センチ'],
];

const STOP_PATTERNS = [
  /緊急停止/,
  /ストップ/,
  /止まれ/,
  /止まって/,
  /止めて/,
  /停止/,
  /動くな/,
  /やめて/,
  /待って/,
  /ブレーキ/,
  /\bstop\b/i,
];

const WORK_ACTIONS = [
  { action: 'grasp', pattern: /取って|取れ|取る|掴んで|掴め|掴む|拾って|拾え|拾う|持って|キャッチ|回収/ },
  { action: 'release', pattern: /離して|離せ|放して|手放して|リリース/ },
  { action: 'place', pattern: /置いて|置け|下ろして|降ろして/ },
];

const TARGET_REGIONS = [
  { region: 'there', pattern: /あそこ|向こう|あっち|そっち|あれ/ },
  { region: 'front', pattern: /目の前|手前|近く|ここ|これ|前の/ },
  { region: 'left', pattern: /左側|左の|左にある/ },
  { region: 'right', pattern: /右側|右の|右にある/ },
];

const OBJECT_HINTS = [
  { label: 'bottle', pattern: /ペットボトル|ボトル|水筒/ },
  { label: 'box', pattern: /箱|ボックス|段ボール/ },
  { label: 'ball', pattern: /ボール|玉/ },
  { label: 'cup', pattern: /カップ|コップ|マグ/ },
  { label: 'can', pattern: /缶|カン/ },
];

const MOVE_DIRECTIONS = [
  { direction: 'turn_around', pattern: /半回転|後ろ向いて|後ろを向|反転|Uターン|180度/ },
  { direction: 'backward', pattern: /後ろ|後退|バック|下がって|下がれ|戻って|戻れ/ },
  { direction: 'turn_left', pattern: /左旋回|左折|左に回|左に曲|左へ回|左へ曲|左向いて|左を向|左/ },
  { direction: 'turn_right', pattern: /右旋回|右折|右に回|右に曲|右へ回|右へ曲|右向いて|右を向|右/ },
  { direction: 'forward', pattern: /前進|直進|まっすぐ|真っ直ぐ|前|進んで|進め/ },
];

export function normalizeText(raw) {
  if (typeof raw !== 'string') return '';
  let text = raw.trim();
  text = text.replace(/[０-９Ａ-Ｚａ-ｚ．]/g, (ch) =>
    String.fromCharCode(ch.charCodeAt(0) - 0xfee0)
  );
  // Vosk Japanese models insert spaces between subwords; collapse them while keeping ASCII word boundaries.
  text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[^\x00-\x7F])/g, '');
  text = text.replace(/(?<=[0-9.])\s+(?=[^\x00-\x7F])/g, '');
  text = text.replace(/(?<=[^\x00-\x7F])\s+(?=[0-9.])/g, '');
  text = text.replace(/\s+/g, ' ').trim();

  for (const [pattern, replacement] of ASR_REPLACEMENTS) {
    text = text.replace(pattern, replacement);
  }
  return text;
}

export function parseJapaneseNumber(token) {
  if (typeof token !== 'string' || token.length === 0) return null;
  if (/^\d+(?:\.\d+)?$/.test(token)) {
    return Number.parseFloat(token);
  }
  if (token === '半') return 0.5;

  const decParts = token.split(/[点・.]/);
  if (decParts.length === 2) {
    const intPart = parseKanjiInteger(decParts[0]);
    const fracDigits = [...decParts[1]]
      .map((ch) => (ch in KANJI_DIGITS ? String(KANJI_DIGITS[ch]) : /\d/.test(ch) ? ch : null));
    if (intPart !== null && fracDigits.length > 0 && fracDigits.every((d) => d !== null)) {
      return Number.parseFloat(`${intPart}.${fracDigits.join('')}`);
    }
    return null;
  }

  return parseKanjiInteger(token);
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

function extractDistanceM(text) {
  const numPattern = '(\\d+(?:\\.\\d+)?|[〇零一二三四五六七八九十百千]+(?:[点・.]?[〇零一二三四五六七八九]+)?|半)';

  // Check "<num>メートル半" first (e.g., "1メートル半" -> 1.5m).
  const meterHalf = text.match(new RegExp(`${numPattern}\\s*(?:メートル|m)半`, 'i'));
  if (meterHalf) {
    const base = parseJapaneseNumber(meterHalf[1]);
    if (base !== null) return { distanceM: roundMetric(base + 0.5), inferred: false, source: 'explicit' };
  }

  const meterMatch = text.match(new RegExp(`${numPattern}\\s*(?:メートル|m(?![a-z]))`, 'i'));
  if (meterMatch) {
    const val = parseJapaneseNumber(meterMatch[1]);
    if (val !== null) return { distanceM: roundMetric(val), inferred: false, source: 'explicit' };
  }

  const cmMatch = text.match(new RegExp(`${numPattern}\\s*(?:センチメートル|センチ|cm)`, 'i'));
  if (cmMatch) {
    const val = parseJapaneseNumber(cmMatch[1]);
    if (val !== null) return { distanceM: roundMetric(val / 100), inferred: false, source: 'explicit' };
  }

  const mmMatch = text.match(new RegExp(`${numPattern}\\s*(?:ミリ|mm)`, 'i'));
  if (mmMatch) {
    const val = parseJapaneseNumber(mmMatch[1]);
    if (val !== null) return { distanceM: roundMetric(val / 1000), inferred: false, source: 'explicit' };
  }

  for (const [word, meters] of Object.entries(CONFIG.vagueDistancesM)) {
    if (text.includes(word)) {
      return { distanceM: meters, inferred: false, source: 'vague' };
    }
  }

  return { distanceM: CONFIG.defaultDistanceM, inferred: true, source: 'default' };
}

function extractAngleDeg(text, direction) {
  if (direction === 'turn_around') {
    return { angleDeg: 180, inferred: false };
  }
  const numPattern = '(\\d+(?:\\.\\d+)?|[〇零一二三四五六七八九十百千]+)';
  const degMatch = text.match(new RegExp(`${numPattern}\\s*(?:度|°)`));
  if (degMatch) {
    const val = parseJapaneseNumber(degMatch[1]);
    if (val !== null) return { angleDeg: roundMetric(val), inferred: false };
  }
  for (const [word, deg] of Object.entries(CONFIG.vagueAnglesDeg)) {
    if (text.includes(word)) {
      return { angleDeg: deg, inferred: false };
    }
  }
  return { angleDeg: CONFIG.defaultTurnDeg, inferred: true };
}

function extractWorkCommand(text) {
  const actionEntry = WORK_ACTIONS.find((item) => item.pattern.test(text));
  if (!actionEntry) return null;

  const regionEntry = TARGET_REGIONS.find((item) => item.pattern.test(text));
  const objectEntry = OBJECT_HINTS.find((item) => item.pattern.test(text));

  const targetMatch = text.match(/(.+?)(?:を|の)?(?:取って|取れ|取る|掴んで|掴め|掴む|拾って|拾え|拾う|持って|離して|放して|置いて|下ろして|降ろして)/);
  const targetText = targetMatch ? targetMatch[1].replace(/[をにへ]$/, '').trim() : '';

  return {
    intent: 'work',
    command: {
      action: actionEntry.action,
      target_region: regionEntry ? regionEntry.region : 'unspecified',
      target_label: objectEntry ? objectEntry.label : 'object',
      ...(targetText ? { target_text: targetText } : {}),
    },
    confidence: regionEntry || objectEntry ? 0.9 : 0.78,
  };
}

function extractMoveCommand(text) {
  const dirEntry = MOVE_DIRECTIONS.find((item) => item.pattern.test(text));
  if (!dirEntry) return null;

  const isTurn = dirEntry.direction.startsWith('turn_');
  const dist = extractDistanceM(text);

  if (isTurn) {
    const ang = extractAngleDeg(text, dirEntry.direction);
    const command = {
      action: 'move',
      direction: dirEntry.direction,
      angle_deg: ang.angleDeg,
      angle_inferred: ang.inferred,
    };
    // Attach distance to turns only when an explicit length unit was spoken (e.g., "左に2メートル").
    if (dist.source === 'explicit') {
      command.distance_m = dist.distanceM;
    }
    return {
      intent: 'move',
      command,
      confidence: ang.inferred ? 0.82 : 0.95,
    };
  }

  return {
    intent: 'move',
    command: {
      action: 'move',
      direction: dirEntry.direction,
      distance_m: dist.distanceM,
      distance_inferred: dist.inferred,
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

  // Safety first: emergency stop always overrides movement or work phrases.
  if (STOP_PATTERNS.some((pat) => pat.test(normalized))) {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      intent: 'stop',
      command: {
        action: 'emergency_stop',
        priority: 'immediate',
      },
      raw_text: rawText,
      normalized_text: normalized,
      confidence: 1.0,
    };
  }

  // Evaluate work intent before move so "目の前のもの取って" doesn't get misclassified as forward move.
  const work = extractWorkCommand(normalized);
  if (work) {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      ...work,
      raw_text: rawText,
      normalized_text: normalized,
    };
  }

  const move = extractMoveCommand(normalized);
  if (move) {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      ...move,
      raw_text: rawText,
      normalized_text: normalized,
    };
  }

  return {
    schema_version: CONFIG.schemaVersion,
    timestamp,
    intent: 'unknown',
    command: null,
    raw_text: rawText,
    normalized_text: normalized,
    confidence: 0,
    reason: 'no_matching_intent',
  };
}
