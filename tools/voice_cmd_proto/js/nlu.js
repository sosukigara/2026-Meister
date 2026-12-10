import { CONFIG } from './config.js';
import {
  ASR_REPLACEMENTS,
  FILLER_PATTERNS,
  FUZZY_KEYWORDS,
  KANA_NUM_TOKENS,
  KANJI_DIGITS,
  KANJI_SMALL_UNITS,
  MOVE_DIRECTIONS,
  NEGATION_PATTERNS,
  OBJECT_HINTS,
  SPEED_HINTS,
  STOP_PATTERNS,
  TARGET_COLORS,
  TARGET_REGIONS,
  WORK_ACTIONS,
} from './nlu_dict.js';
import { classifySemanticIntent } from './nlu_semantic.js';

// Pre-compiled unit extraction regexes (avoids new RegExp() on every parseCommand call).
const NUM_SRC =
  '(\\d+(?:\\.\\d+)?|[〇零一二三四五六七八九十百千]+(?:[点・.]?[〇零一二三四五六七八九]+)?|[ぁ-んゼロ]+|半)';
const RE_METER_HALF = new RegExp(`${NUM_SRC}\\s*(?:メートル|m)半`, 'i');
const RE_METER = new RegExp(`${NUM_SRC}\\s*(?:メートル|m(?![a-z]))`, 'i');
const RE_CM = new RegExp(`${NUM_SRC}\\s*(?:センチ|cm)`, 'i');
const RE_MM = new RegExp(`${NUM_SRC}\\s*(?:ミリ|mm)`, 'i');
const RE_STEP = new RegExp(`${NUM_SRC}\\s*歩`, 'i');
const RE_DEG = new RegExp(`${NUM_SRC}\\s*(?:度|°|ど)`, 'i');
const RE_SELF_CORRECTION =
  /^(?:.+?)(?:じゃなくて|ではなくて|じゃなく|ではなく|いや、?|やっぱり|やっぱ|違う、?|ちがう、?)(.+)$/;
const RE_TARGET_TEXT =
  /(.+?)(?:を|の)?(?:取って|取れ|取る|掴んで|掴め|掴む|握って|拾って|拾え|拾う|持ってきて|持って|持ち上げて|離して|放して|置いて|下ろして|降ろして|片付けて|どかして)/;
const RE_COMPOUND_CONNECTOR = /(?:それから|その後|そのあと|次に|つぎに|そして)/g;
const RE_COMPOUND_VERB =
  /(進んで|下がって|戻って|回って|曲がって|近づいて|離れて|避けて|前進して|後退して|旋回して|横移動して|スライドして|取って|掴んで|拾って|置いて|離して|下ろして)(?:から|、|\s+)?(?=\S)/g;
const RE_KANA_ONLY = /^[\u3041-\u3096ー]+$/;
const VAGUE_DIST_ENTRIES = Object.entries(CONFIG.vagueDistancesM);
const VAGUE_ANG_ENTRIES = Object.entries(CONFIG.vagueAnglesDeg);

// Reusable Levenshtein scratch buffers (zero per-call typed array allocations).
let levPrev = new Int16Array(32);
let levCurr = new Int16Array(32);

// Small LRU cache for O(1) repeated partial/voice command parsing.
const CACHE_LIMIT = 256;
const parseCache = new Map();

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

// Recover minor 1-2 char kana ASR typos when exact rules don't match.
function applyFuzzyKanaRecovery(text) {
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

    const minWin = kLen - maxDist > 2 ? kLen - maxDist : 2;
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

function resolveSelfCorrection(text) {
  const replaceMatch = text.match(RE_SELF_CORRECTION);
  if (!replaceMatch) return text;
  const tail = replaceMatch[1].trim();
  return tail.length >= 2 ? tail : text;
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

function stripFillers(text) {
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

function roundMetric(value) {
  return Math.round(value * 1000) / 1000;
}

function clampMetric(value, maxVal) {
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

function extractDistanceM(text) {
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

function extractAngleDeg(text, direction) {
  if (direction === 'turn_around') {
    return { angleDeg: 180, inferred: false, source: 'explicit' };
  }
  if (text.includes('直角')) {
    return { angleDeg: 90, inferred: false, source: 'explicit' };
  }
  if (text.includes('一回転') || text.includes('1回転')) {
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

function extractSpeedHint(text) {
  for (let i = 0; i < SPEED_HINTS.length; i += 1) {
    if (SPEED_HINTS[i].pattern.test(text)) return SPEED_HINTS[i].speed;
  }
  return null;
}

function buildWorkCommandFromAction(action, text) {
  let regionEntry = null;
  for (let i = 0; i < TARGET_REGIONS.length; i += 1) {
    if (TARGET_REGIONS[i].pattern.test(text)) { regionEntry = TARGET_REGIONS[i]; break; }
  }
  let objectEntry = null;
  for (let i = 0; i < OBJECT_HINTS.length; i += 1) {
    if (OBJECT_HINTS[i].pattern.test(text)) { objectEntry = OBJECT_HINTS[i]; break; }
  }
  let colorEntry = null;
  for (let i = 0; i < TARGET_COLORS.length; i += 1) {
    if (TARGET_COLORS[i].pattern.test(text)) { colorEntry = TARGET_COLORS[i]; break; }
  }

  const targetMatch = RE_TARGET_TEXT.exec(text);
  const targetText = targetMatch ? targetMatch[1].replace(/[をにへ]$/, '').trim() : '';

  return {
    intent: 'work',
    command: {
      action,
      target_region: regionEntry ? regionEntry.region : 'unspecified',
      target_label: objectEntry ? objectEntry.label : 'object',
      ...(colorEntry ? { target_color: colorEntry.color } : {}),
      ...(targetText ? { target_text: targetText } : {}),
    },
    confidence: regionEntry || objectEntry || colorEntry ? 0.92 : 0.8,
  };
}

function extractWorkCommand(text) {
  for (let i = 0; i < WORK_ACTIONS.length; i += 1) {
    if (WORK_ACTIONS[i].pattern.test(text)) {
      return buildWorkCommandFromAction(WORK_ACTIONS[i].action, text);
    }
  }
  return null;
}

function buildMoveCommandFromDirection(direction, text) {
  const speed = extractSpeedHint(text);
  const isTurn = direction.startsWith('turn_');
  const isStrafe = direction.startsWith('strafe_');
  const dist = extractDistanceM(text);

  if (isTurn) {
    const ang = extractAngleDeg(text, direction);
    const boundedAng = clampMetric(ang.angleDeg, CONFIG.maxTurnDeg);
    const sign = direction === 'turn_right' ? -1 : 1;
    const command = {
      action: 'move',
      direction,
      angle_deg: boundedAng.value,
      angular_z_deg: roundMetric(sign * boundedAng.value),
      linear_x_m: 0,
      angle_inferred: ang.inferred,
      ...(speed ? { speed } : {}),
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
  if (isStrafe) {
    const signY = direction === 'strafe_right' ? -1 : 1;
    return {
      intent: 'move',
      command: {
        action: 'move',
        direction,
        distance_m: boundedDist.value,
        linear_x_m: 0,
        linear_y_m: roundMetric(signY * boundedDist.value),
        angular_z_deg: 0,
        distance_inferred: dist.inferred,
        ...(speed ? { speed } : {}),
        ...(boundedDist.clamped ? { clamped: true } : {}),
      },
      confidence: dist.inferred ? 0.8 : 0.94,
    };
  }

  const sign = direction === 'backward' ? -1 : 1;
  return {
    intent: 'move',
    command: {
      action: 'move',
      direction,
      distance_m: boundedDist.value,
      linear_x_m: roundMetric(sign * boundedDist.value),
      angular_z_deg: 0,
      distance_inferred: dist.inferred,
      ...(speed ? { speed } : {}),
      ...(boundedDist.clamped ? { clamped: true } : {}),
    },
    confidence: dist.inferred ? 0.8 : 0.95,
  };
}

function extractMoveCommand(text) {
  for (let i = 0; i < MOVE_DIRECTIONS.length; i += 1) {
    if (MOVE_DIRECTIONS[i].pattern.test(text)) {
      return buildMoveCommandFromDirection(MOVE_DIRECTIONS[i].direction, text);
    }
  }
  return null;
}

function splitCompoundClauses(text) {
  const marked = text
    .replace(RE_COMPOUND_CONNECTOR, '\n')
    .replace(RE_COMPOUND_VERB, '$1\n');
  if (!marked.includes('\n')) return [text];
  const parts = marked.split('\n');
  const out = [];
  for (let i = 0; i < parts.length; i += 1) {
    const cleaned = stripFillers(parts[i]);
    if (cleaned.length > 0) out.push(cleaned);
  }
  return out;
}

function matchesAny(patterns, text) {
  for (let i = 0; i < patterns.length; i += 1) {
    if (patterns[i].test(text)) return true;
  }
  return false;
}

function parseSingleClause(clause) {
  if (matchesAny(NEGATION_PATTERNS, clause)) {
    return { negated: true };
  }

  const work = extractWorkCommand(clause);
  if (work) return { ...work, nlu_tier: 'rule' };

  const move = extractMoveCommand(clause);
  if (move) return { ...move, nlu_tier: 'rule' };

  const fuzzy = applyFuzzyKanaRecovery(clause);
  if (fuzzy.repaired) {
    if (matchesAny(STOP_PATTERNS, fuzzy.text)) {
      return {
        intent: 'stop',
        command: {
          action: 'emergency_stop',
          priority: 'immediate',
          linear_x_m: 0,
          angular_z_deg: 0,
        },
        confidence: 0.95,
        fuzzy_repaired: true,
        nlu_tier: 'rule',
      };
    }
    const fWork = extractWorkCommand(fuzzy.text);
    if (fWork) {
      return { ...fWork, confidence: roundMetric(fWork.confidence * 0.92), fuzzy_repaired: true, nlu_tier: 'rule' };
    }
    const fMove = extractMoveCommand(fuzzy.text);
    if (fMove) {
      return { ...fMove, confidence: roundMetric(fMove.confidence * 0.92), fuzzy_repaired: true, nlu_tier: 'rule' };
    }
  }

  const sem = classifySemanticIntent(clause);
  if (sem) {
    if (sem.intent === 'stop') {
      return {
        intent: 'stop',
        command: {
          action: 'emergency_stop',
          priority: 'immediate',
          linear_x_m: 0,
          angular_z_deg: 0,
        },
        confidence: roundMetric(Math.min(0.92, 0.55 + sem.similarity * 0.45)),
        nlu_tier: 'semantic',
      };
    }
    if (sem.intent === 'work') {
      const w = buildWorkCommandFromAction(sem.action, clause);
      return {
        ...w,
        confidence: roundMetric(Math.min(0.88, 0.5 + sem.similarity * 0.45)),
        nlu_tier: 'semantic',
      };
    }
    if (sem.intent === 'move') {
      const m = buildMoveCommandFromDirection(sem.direction, clause);
      return {
        ...m,
        confidence: roundMetric(Math.min(0.88, 0.5 + sem.similarity * 0.45)),
        nlu_tier: 'semantic',
      };
    }
  }

  return null;
}

function parseCommandUncached(rawText) {
  const normalized = normalizeText(rawText);

  if (!normalized) {
    return {
      schema_version: CONFIG.schemaVersion,
      intent: 'unknown',
      command: null,
      raw_text: typeof rawText === 'string' ? rawText : '',
      normalized_text: '',
      confidence: 0,
      reason: 'empty_input',
      nlu_tier: 'rule',
    };
  }

  if (matchesAny(STOP_PATTERNS, normalized)) {
    return {
      schema_version: CONFIG.schemaVersion,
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
      nlu_tier: 'rule',
    };
  }

  const repairedSelf = resolveSelfCorrection(normalized);
  const cleaned = stripFillers(repairedSelf);

  if (matchesAny(NEGATION_PATTERNS, cleaned)) {
    return {
      schema_version: CONFIG.schemaVersion,
      intent: 'unknown',
      command: null,
      raw_text: rawText,
      normalized_text: cleaned,
      confidence: 0,
      reason: 'negated_command',
      nlu_tier: 'rule',
    };
  }

  const clauses = splitCompoundClauses(cleaned);
  if (clauses.length > 1) {
    const parsedSteps = [];
    for (let i = 0; i < clauses.length; i += 1) {
      const step = parseSingleClause(clauses[i]);
      if (step && step.negated) {
        return {
          schema_version: CONFIG.schemaVersion,
          intent: 'unknown',
          command: null,
          raw_text: rawText,
          normalized_text: cleaned,
          confidence: 0,
          reason: 'negated_command',
          nlu_tier: 'rule',
        };
      }
      if (step && step.intent === 'stop') {
        return {
          schema_version: CONFIG.schemaVersion,
          ...step,
          raw_text: rawText,
          normalized_text: cleaned,
        };
      }
      if (step) parsedSteps.push(step);
    }
    if (parsedSteps.length >= 2) {
      let minConf = 1;
      let anyFuzzy = false;
      let tier = 'rule';
      const stepCmds = new Array(parsedSteps.length);
      for (let i = 0; i < parsedSteps.length; i += 1) {
        const s = parsedSteps[i];
        stepCmds[i] = s.command;
        if (s.confidence < minConf) minConf = s.confidence;
        if (s.fuzzy_repaired) anyFuzzy = true;
        if (s.nlu_tier === 'semantic') tier = 'semantic';
      }
      return {
        schema_version: CONFIG.schemaVersion,
        intent: 'sequence',
        command: {
          action: 'sequence',
          step_count: parsedSteps.length,
          steps: stepCmds,
          ...(anyFuzzy ? { fuzzy_repaired: true } : {}),
        },
        commands: stepCmds,
        raw_text: rawText,
        normalized_text: cleaned,
        confidence: roundMetric(minConf),
        nlu_tier: tier,
      };
    }
  }

  const single = parseSingleClause(cleaned);
  if (single && !single.negated) {
    const { fuzzy_repaired: fuzzyRepaired, ...rest } = single;
    if (fuzzyRepaired && rest.command) {
      rest.command = { ...rest.command, fuzzy_repaired: true };
    }
    return {
      schema_version: CONFIG.schemaVersion,
      ...rest,
      raw_text: rawText,
      normalized_text: cleaned,
    };
  }

  return {
    schema_version: CONFIG.schemaVersion,
    intent: 'unknown',
    command: null,
    raw_text: rawText,
    normalized_text: cleaned,
    confidence: 0,
    reason: 'no_matching_intent',
    nlu_tier: 'rule',
  };
}

function cloneParseResult(parsed, timestamp) {
  let command = null;
  if (parsed.command) {
    command = { ...parsed.command };
    if (Array.isArray(parsed.command.steps)) {
      command.steps = parsed.command.steps.map((step) => (step ? { ...step } : step));
    }
  }
  const cloned = { ...parsed, command, timestamp };
  if (Array.isArray(parsed.commands)) {
    cloned.commands = command && Array.isArray(command.steps)
      ? command.steps
      : parsed.commands.map((step) => (step ? { ...step } : step));
  }
  return cloned;
}

export function parseCommand(rawText, now = new Date()) {
  const timestamp = now instanceof Date ? now.toISOString() : new Date().toISOString();
  const key = typeof rawText === 'string' ? rawText : '';

  const cached = parseCache.get(key);
  if (cached !== undefined) {
    // Refresh LRU order.
    parseCache.delete(key);
    parseCache.set(key, cached);
    return cloneParseResult(cached, timestamp);
  }

  const parsed = parseCommandUncached(rawText);
  if (parseCache.size >= CACHE_LIMIT) {
    const oldestKey = parseCache.keys().next().value;
    parseCache.delete(oldestKey);
  }
  parseCache.set(key, parsed);
  return cloneParseResult(parsed, timestamp);
}

export function buildCommandForResolvedIntent(
  resolved,
  rawText,
  normalizedText,
  now = new Date(),
  tierLabel = 'ruri-v3-30m'
) {
  const timestamp = now instanceof Date ? now.toISOString() : new Date().toISOString();
  const sim = Number(resolved?.similarity) || 0.7;
  const conf = roundMetric(Math.min(0.94, Math.max(0.6, sim)));

  if (resolved.intent === 'stop') {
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
      normalized_text: normalizedText,
      confidence: Math.max(0.9, conf),
      nlu_tier: tierLabel,
    };
  }
  if (resolved.intent === 'work') {
    const w = buildWorkCommandFromAction(resolved.action, normalizedText);
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      ...w,
      raw_text: rawText,
      normalized_text: normalizedText,
      confidence: conf,
      nlu_tier: tierLabel,
    };
  }
  if (resolved.intent === 'move') {
    const m = buildMoveCommandFromDirection(resolved.direction, normalizedText);
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      ...m,
      raw_text: rawText,
      normalized_text: normalizedText,
      confidence: conf,
      nlu_tier: tierLabel,
    };
  }
  return {
    schema_version: CONFIG.schemaVersion,
    timestamp,
    intent: 'unknown',
    command: null,
    raw_text: rawText,
    normalized_text: normalizedText,
    confidence: 0,
    reason: 'no_matching_intent',
    nlu_tier: tierLabel,
  };
}
