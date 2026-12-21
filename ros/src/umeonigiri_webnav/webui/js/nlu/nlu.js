import { CONFIG } from './config.js';
import { lookupAlias } from './nlu_aliases.js';
import {
  EXPLICIT_WAIT_PATTERN,
  HISTORY_PATTERNS,
  MOVE_DIRECTIONS,
  NEGATION_PATTERNS,
  OBJECT_HINTS,
  STOP_PATTERNS,
  TARGET_COLORS,
  TARGET_REGIONS,
  TIMED_WAIT_PATTERN,
  WAYPOINT_NAV_PATTERNS,
  WORK_ACTIONS,
} from './nlu_dict.js';
import { classifySemanticEnsemble } from './nlu_semantic.js';
import {
  applyFuzzyKanaRecovery,
  clampMetric,
  extractAngleDeg,
  extractDistanceM,
  extractDurationSec,
  extractSpeedHint,
  maskSlotsForClassifier,
  normalizeText,
  parseJapaneseNumber,
  parseKanaNumber,
  resolveSelfCorrection,
  roundMetric,
  stripFillers,
  toHiragana,
} from './nlu_text.js';

export {
  maskSlotsForClassifier,
  normalizeText,
  parseJapaneseNumber,
  parseKanaNumber,
  toHiragana,
};

const RE_TARGET_TEXT =
  /(.+?)(?:を|の)?(?:取って|取れ|取る|掴んで|掴め|掴む|握って|拾って|拾え|拾う|持ってきて|持って|持ち上げて|離して|放して|置いて|下ろして|降ろして|片付けて|どかして)/;
const RE_COMPOUND_CONNECTOR = /(?:それから|その後|そのあと|次に|つぎに|そして|そしたら|ついでに)/g;
const RE_COMPOUND_VERB =
  /(進んで|下がって|戻って|回って|曲がって|近づいて|離れて|避けて|前進して|後退して|旋回して|横移動して|スライドして|待機して|待って|取って|掴んで|拾って|置いて|離して|下ろして|行って)(?:から|、|\s+)(?=\S)/g;

const CACHE_LIMIT = 256;
const parseCache = new Map();

function buildWaitCommand(text) {
  const dur = extractDurationSec(text);
  return {
    intent: 'wait',
    command: {
      action: 'wait',
      duration_s: dur.durationS,
      ...(dur.inferred ? { duration_inferred: true } : {}),
      ...(dur.clamped ? { clamped: true } : {}),
    },
    confidence: dur.inferred ? 0.85 : 0.96,
  };
}

function extractWaitCommand(text) {
  if (TIMED_WAIT_PATTERN.test(text) || EXPLICIT_WAIT_PATTERN.test(text)) {
    return buildWaitCommand(text);
  }
  return null;
}

function buildWaypointCommand(target, label) {
  return {
    intent: 'navigate',
    command: {
      action: 'goto_waypoint',
      x: roundMetric(target.x),
      y: roundMetric(target.y),
      yaw_rad: roundMetric(target.yaw || 0),
      label,
    },
    confidence: 0.94,
  };
}

function extractWaypointCommand(text, waypoints = []) {
  for (let i = 0; i < WAYPOINT_NAV_PATTERNS.length; i += 1) {
    const entry = WAYPOINT_NAV_PATTERNS[i];
    const m = entry.pattern.exec(text);
    if (!m) continue;
    if (entry.kind === 'origin') {
      return buildWaypointCommand({ x: 0, y: 0, yaw: 0 }, '原点');
    }
    if (entry.kind === 'first' && waypoints.length > 0) {
      return buildWaypointCommand(waypoints[0], '目的地1');
    }
    if (entry.kind === 'last' && waypoints.length > 0) {
      return buildWaypointCommand(waypoints[waypoints.length - 1], `目的地${waypoints.length}`);
    }
    if (entry.kind === 'indexed') {
      const numTok = m[1] || m[2] || '';
      const idx = parseJapaneseNumber(numTok);
      if (idx !== null && Number.isInteger(idx) && idx >= 1 && idx <= waypoints.length) {
        return buildWaypointCommand(waypoints[idx - 1], `目的地${idx}`);
      }
      if (idx !== null && idx >= 1) {
        return { missingWaypoint: idx };
      }
    }
  }
  return null;
}

function invertCommandForUndo(cmd) {
  if (!cmd || typeof cmd !== 'object') return null;
  if (cmd.action === 'sequence' && Array.isArray(cmd.steps)) {
    const invSteps = [];
    for (let i = cmd.steps.length - 1; i >= 0; i -= 1) {
      const inv = invertCommandForUndo(cmd.steps[i]);
      if (!inv) return null;
      invSteps.push(inv);
    }
    return { action: 'sequence', step_count: invSteps.length, steps: invSteps };
  }
  if (cmd.action !== 'move') return null;
  const dist = Number.isFinite(cmd.linear_x_m) && Math.abs(cmd.linear_x_m) > 1e-4
    ? cmd.linear_x_m
    : Number.isFinite(cmd.distance_m) && Math.abs(cmd.distance_m) > 1e-4 && cmd.angular_z_deg
      ? cmd.distance_m
      : 0;
  // Compound single-object moves (diag_* or turn + forward distance) must invert
  // in reverse order: undo translation first, then undo rotation.
  if (cmd.angular_z_deg && dist) {
    const revLinear = {
      action: 'move',
      direction: dist > 0 ? 'backward' : 'forward',
      distance_m: roundMetric(Math.abs(dist)),
      linear_x_m: roundMetric(-dist),
      angular_z_deg: 0,
      ...(cmd.speed ? { speed: cmd.speed } : {}),
    };
    const revTurn = {
      action: 'move',
      direction: cmd.angular_z_deg > 0 ? 'turn_right' : 'turn_left',
      angle_deg: roundMetric(Math.abs(cmd.angular_z_deg)),
      angular_z_deg: roundMetric(-cmd.angular_z_deg),
      linear_x_m: 0,
      ...(cmd.speed ? { speed: cmd.speed } : {}),
    };
    return { action: 'sequence', step_count: 2, steps: [revLinear, revTurn] };
  }
  const out = { ...cmd };
  if (out.linear_x_m) out.linear_x_m = roundMetric(-out.linear_x_m);
  if (out.linear_y_m) out.linear_y_m = roundMetric(-out.linear_y_m);
  if (out.angular_z_deg) out.angular_z_deg = roundMetric(-out.angular_z_deg);
  if (out.direction === 'forward') out.direction = 'backward';
  else if (out.direction === 'backward') out.direction = 'forward';
  else if (out.direction === 'turn_left') out.direction = 'turn_right';
  else if (out.direction === 'turn_right') out.direction = 'turn_left';
  else if (out.direction === 'spin_left') out.direction = 'spin_right';
  else if (out.direction === 'spin_right') out.direction = 'spin_left';
  else if (out.direction === 'strafe_left') out.direction = 'strafe_right';
  else if (out.direction === 'strafe_right') out.direction = 'strafe_left';
  return out;
}

function buildMoreCommand(lastParsed) {
  const prev = lastParsed?.command;
  if (!prev || prev.action !== 'move') return null;
  if (prev.angular_z_deg && !prev.linear_x_m && !prev.linear_y_m) {
    const sign = prev.angular_z_deg >= 0 ? 1 : -1;
    return {
      intent: 'move',
      command: {
        action: 'move',
        direction: sign > 0 ? 'turn_left' : 'turn_right',
        angle_deg: 15,
        angular_z_deg: sign * 15,
        linear_x_m: 0,
        ...(prev.speed ? { speed: prev.speed } : {}),
      },
      confidence: 0.9,
    };
  }
  if (prev.linear_y_m) {
    const sign = prev.linear_y_m >= 0 ? 1 : -1;
    return {
      intent: 'move',
      command: {
        action: 'move',
        direction: sign > 0 ? 'strafe_left' : 'strafe_right',
        distance_m: 0.2,
        linear_x_m: 0,
        linear_y_m: roundMetric(sign * 0.2),
        angular_z_deg: 0,
        ...(prev.speed ? { speed: prev.speed } : {}),
      },
      confidence: 0.9,
    };
  }
  const sign = (prev.linear_x_m || 1) >= 0 ? 1 : -1;
  return {
    intent: 'move',
    command: {
      action: 'move',
      direction: sign > 0 ? 'forward' : 'backward',
      distance_m: 0.2,
      linear_x_m: roundMetric(sign * 0.2),
      angular_z_deg: 0,
      ...(prev.speed ? { speed: prev.speed } : {}),
    },
    confidence: 0.9,
  };
}

function extractHistoryCommand(text, lastCommand) {
  for (let i = 0; i < HISTORY_PATTERNS.length; i += 1) {
    const entry = HISTORY_PATTERNS[i];
    if (!entry.pattern.test(text)) continue;
    if (!lastCommand || !lastCommand.command) {
      return { missingHistory: entry.action };
    }
    if (entry.action === 'repeat') {
      return {
        intent: lastCommand.intent,
        command: lastCommand.command,
        ...(Array.isArray(lastCommand.commands) ? { commands: lastCommand.commands } : {}),
        confidence: 0.95,
        history_action: 'repeat',
      };
    }
    if (entry.action === 'undo') {
      const inv = invertCommandForUndo(lastCommand.command);
      if (!inv) return { missingHistory: 'undo_unsupported' };
      return {
        intent: inv.action === 'sequence' ? 'sequence' : 'move',
        command: inv,
        ...(inv.action === 'sequence' ? { commands: inv.steps } : {}),
        confidence: 0.94,
        history_action: 'undo',
      };
    }
    if (entry.action === 'more') {
      const more = buildMoreCommand(lastCommand);
      if (!more) return { missingHistory: 'more_unsupported' };
      return { ...more, history_action: 'more' };
    }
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
    confidence: regionEntry || objectEntry || colorEntry ? 0.92 : 0.82,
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
  const dist = extractDistanceM(text);

  if (direction.startsWith('diag_')) {
    const boundedDist = clampMetric(dist.distanceM, CONFIG.maxDistanceM);
    const isLeft = direction.endsWith('_left');
    const isBack = direction.includes('_back_');
    const yawDeg = isBack ? (isLeft ? -45 : 45) : (isLeft ? 45 : -45);
    const signedDist = isBack ? -boundedDist.value : boundedDist.value;
    return {
      intent: 'move',
      command: {
        action: 'move',
        direction,
        angle_deg: 45,
        angular_z_deg: yawDeg,
        linear_x_m: roundMetric(signedDist),
        distance_inferred: dist.inferred,
        ...(speed ? { speed } : {}),
        ...(boundedDist.clamped ? { clamped: true } : {}),
      },
      confidence: dist.inferred ? 0.86 : 0.95,
    };
  }

  const isTurn = direction.startsWith('turn_') || direction.startsWith('spin_');
  const isStrafe = direction.startsWith('strafe_');

  if (isTurn) {
    const ang = extractAngleDeg(text, direction);
    const boundedAng = clampMetric(ang.angleDeg, CONFIG.maxTurnDeg);
    const sign = (direction === 'turn_right' || direction === 'spin_right') ? -1 : 1;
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
      confidence: ang.inferred ? 0.84 : 0.95,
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
      confidence: dist.inferred ? 0.82 : 0.94,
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
    confidence: dist.inferred ? 0.82 : 0.95,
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

function buildFromSemanticEntry(entry, clause, context) {
  if (entry.intent === 'stop') {
    return {
      intent: 'stop',
      command: { action: 'emergency_stop', priority: 'immediate', linear_x_m: 0, angular_z_deg: 0 },
      confidence: roundMetric(Math.min(0.94, 0.55 + entry.score * 0.45)),
    };
  }
  if (entry.intent === 'wait') {
    const w = buildWaitCommand(clause);
    return { ...w, confidence: roundMetric(Math.min(0.90, 0.5 + entry.score * 0.45)) };
  }
  if (entry.intent === 'navigate') {
    return {
      ...buildWaypointCommand({ x: 0, y: 0, yaw: 0 }, '原点'),
      confidence: roundMetric(Math.min(0.90, 0.5 + entry.score * 0.45)),
    };
  }
  if (entry.intent === 'history') {
    const h = extractHistoryCommand(entry.canonicalText, context.lastCommand);
    if (h && !h.missingHistory) return { ...h, confidence: roundMetric(Math.min(0.90, 0.5 + entry.score * 0.45)) };
    return null;
  }
  if (entry.intent === 'work') {
    const w = buildWorkCommandFromAction(entry.action, clause);
    return { ...w, confidence: roundMetric(Math.min(0.90, 0.5 + entry.score * 0.45)) };
  }
  if (entry.intent === 'move') {
    const m = buildMoveCommandFromDirection(entry.direction, clause);
    return { ...m, confidence: roundMetric(Math.min(0.90, 0.5 + entry.score * 0.45)) };
  }
  return null;
}

function parseSingleClause(clause, context) {
  if (matchesAny(NEGATION_PATTERNS, clause)) {
    return { negated: true };
  }

  const waitCmd = extractWaitCommand(clause);
  if (waitCmd) return { ...waitCmd, nlu_tier: 'rule' };

  if (matchesAny(STOP_PATTERNS, clause)) {
    return {
      intent: 'stop',
      command: { action: 'emergency_stop', priority: 'immediate', linear_x_m: 0, angular_z_deg: 0 },
      confidence: 1.0,
      nlu_tier: 'rule',
    };
  }

  const hist = extractHistoryCommand(clause, context.lastCommand);
  if (hist) return { ...hist, nlu_tier: 'rule' };

  const wp = extractWaypointCommand(clause, context.waypoints);
  if (wp) return { ...wp, nlu_tier: 'rule' };

  const work = extractWorkCommand(clause);
  if (work) return { ...work, nlu_tier: 'rule' };

  const move = extractMoveCommand(clause);
  if (move) return { ...move, nlu_tier: 'rule' };

  const fuzzy = applyFuzzyKanaRecovery(clause);
  if (fuzzy.repaired) {
    if (matchesAny(STOP_PATTERNS, fuzzy.text)) {
      return {
        intent: 'stop',
        command: { action: 'emergency_stop', priority: 'immediate', linear_x_m: 0, angular_z_deg: 0 },
        confidence: 0.95,
        fuzzy_repaired: true,
        nlu_tier: 'rule',
      };
    }
    const fWp = extractWaypointCommand(fuzzy.text, context.waypoints);
    if (fWp && !fWp.missingWaypoint) {
      return { ...fWp, confidence: roundMetric(fWp.confidence * 0.92), fuzzy_repaired: true, nlu_tier: 'rule' };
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

  const masked = maskSlotsForClassifier(clause);
  const ens = classifySemanticEnsemble(masked);
  if (ens) {
    if (ens.confident) {
      const built = buildFromSemanticEntry(ens.best, clause, context);
      if (built) {
        return {
          ...built,
          nlu_tier: 'semantic',
          margin: ens.margin,
        };
      }
    }
    // Low-margin or medium-confidence match: surface safe Top-2 confirmation chips instead of firing.
    const candidates = [];
    for (let i = 0; i < ens.candidates.length; i += 1) {
      const c = ens.candidates[i];
      const built = buildFromSemanticEntry(c, clause, context);
      if (built && built.command) {
        candidates.push({
          id: c.id,
          canonical_text: c.canonicalText,
          intent: built.intent,
          command: built.command,
          score: c.score,
        });
      }
    }
    if (candidates.length > 0) {
      return { ambiguous: true, candidates, margin: ens.margin };
    }
  }

  return null;
}

function parseCommandUncached(rawText, context) {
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

  // Emergency stop bypass runs before everything else (including user aliases).
  // Explicit high-priority emergency stop words always win even if a wait phrase is also present.
  const HIGH_PRIORITY_STOP_RE = /緊急停止|非常停止|ストップ|\b(?:stop|halt|abort|emergency|e-?stop)\b/i;
  if (
    HIGH_PRIORITY_STOP_RE.test(normalized) ||
    (!TIMED_WAIT_PATTERN.test(normalized) && !EXPLICIT_WAIT_PATTERN.test(normalized) && matchesAny(STOP_PATTERNS, normalized))
  ) {
    return {
      schema_version: CONFIG.schemaVersion,
      intent: 'stop',
      command: { action: 'emergency_stop', priority: 'immediate', linear_x_m: 0, angular_z_deg: 0 },
      raw_text: rawText,
      normalized_text: normalized,
      confidence: 1.0,
      nlu_tier: 'rule',
    };
  }

  const aliasTarget = lookupAlias(rawText, context.aliases);
  if (aliasTarget) {
    const resolved = parseCommandUncached(aliasTarget, { ...context, aliases: {} });
    return {
      ...resolved,
      raw_text: rawText,
      nlu_tier: 'alias',
      alias_target: aliasTarget,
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
    let allParsed = true;
    for (let i = 0; i < clauses.length; i += 1) {
      const step = parseSingleClause(clauses[i], context);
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
      if (step && step.missingWaypoint) {
        return {
          schema_version: CONFIG.schemaVersion,
          intent: 'unknown',
          command: null,
          raw_text: rawText,
          normalized_text: cleaned,
          confidence: 0,
          reason: 'missing_waypoint',
          missing_waypoint: step.missingWaypoint,
          nlu_tier: 'rule',
        };
      }
      if (step && step.missingHistory) {
        return {
          schema_version: CONFIG.schemaVersion,
          intent: 'unknown',
          command: null,
          raw_text: rawText,
          normalized_text: cleaned,
          confidence: 0,
          reason: 'no_previous_command',
          nlu_tier: 'rule',
        };
      }
      if (step && step.command) {
        parsedSteps.push(step);
      } else {
        allParsed = false;
      }
    }
    if (allParsed && parsedSteps.length >= 2) {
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

  const single = parseSingleClause(cleaned, context);
  if (single && single.missingWaypoint) {
    return {
      schema_version: CONFIG.schemaVersion,
      intent: 'unknown',
      command: null,
      raw_text: rawText,
      normalized_text: cleaned,
      confidence: 0,
      reason: 'missing_waypoint',
      missing_waypoint: single.missingWaypoint,
      nlu_tier: 'rule',
    };
  }
  if (single && single.missingHistory) {
    return {
      schema_version: CONFIG.schemaVersion,
      intent: 'unknown',
      command: null,
      raw_text: rawText,
      normalized_text: cleaned,
      confidence: 0,
      reason: 'no_previous_command',
      nlu_tier: 'rule',
    };
  }
  if (single && single.ambiguous) {
    return {
      schema_version: CONFIG.schemaVersion,
      intent: 'unknown',
      command: null,
      raw_text: rawText,
      normalized_text: cleaned,
      confidence: single.candidates[0]?.score || 0,
      reason: 'ambiguous_command',
      needs_confirmation: true,
      candidates: single.candidates,
      margin: single.margin,
      nlu_tier: 'semantic',
    };
  }
  if (single && !single.negated && single.command) {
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

function safeIsoTimestamp(value) {
  if (value instanceof Date && !Number.isNaN(value.getTime())) {
    return value.toISOString();
  }
  return new Date().toISOString();
}

function cloneParseResult(parsed, timestamp) {
  const copy = { ...parsed, timestamp };
  if (parsed.command && typeof parsed.command === 'object') {
    copy.command = { ...parsed.command };
  }
  if (Array.isArray(parsed.commands)) {
    copy.commands = parsed.commands.map((step) => (step && typeof step === 'object' ? { ...step } : step));
  }
  if (Array.isArray(parsed.candidates)) {
    copy.candidates = parsed.candidates.map((cand) => ({
      ...cand,
      command: cand?.command && typeof cand.command === 'object' ? { ...cand.command } : cand?.command,
    }));
  }
  return copy;
}

export function parseCommand(rawText, nowOrOptions = new Date()) {
  const isDate = nowOrOptions instanceof Date;
  const options = isDate ? {} : (nowOrOptions && typeof nowOrOptions === 'object' ? nowOrOptions : {});
  const timestamp = safeIsoTimestamp(isDate ? nowOrOptions : options.now);
  const key = typeof rawText === 'string' ? rawText : '';

  const hasDynamicCtx = Boolean(
    (Array.isArray(options.waypoints) && options.waypoints.length > 0) ||
    options.lastCommand ||
    options.aliases
  );

  if (!hasDynamicCtx) {
    const cached = parseCache.get(key);
    if (cached !== undefined) {
      parseCache.delete(key);
      parseCache.set(key, cached);
      return cloneParseResult(cached, timestamp);
    }
  }

  const parsed = parseCommandUncached(rawText, {
    waypoints: Array.isArray(options.waypoints) ? options.waypoints : [],
    lastCommand: options.lastCommand || null,
    aliases: options.aliases || null,
  });

  if (!hasDynamicCtx) {
    if (parseCache.size >= CACHE_LIMIT) {
      const oldestKey = parseCache.keys().next().value;
      parseCache.delete(oldestKey);
    }
    parseCache.set(key, parsed);
    return cloneParseResult(parsed, timestamp);
  }
  return { ...parsed, timestamp };
}

export function clearParseCache() {
  parseCache.clear();
}

export function buildCommandForResolvedIntent(
  resolved,
  rawText,
  normalizedText,
  now = new Date(),
  tierLabel = 'ruri-v3-30m'
) {
  const timestamp = safeIsoTimestamp(now);
  const sim = Number(resolved?.similarity) || 0.7;
  const conf = roundMetric(Math.min(0.94, Math.max(0.6, sim)));

  if (resolved.intent === 'stop') {
    return {
      schema_version: CONFIG.schemaVersion,
      timestamp,
      intent: 'stop',
      command: { action: 'emergency_stop', priority: 'immediate', linear_x_m: 0, angular_z_deg: 0 },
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
