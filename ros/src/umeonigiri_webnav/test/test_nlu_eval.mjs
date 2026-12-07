#!/usr/bin/env node
// Automated NLU accuracy, false-positive, and smartphone latency benchmark.
import assert from 'node:assert/strict';
import { performance } from 'node:perf_hooks';
import { clearParseCache, parseCommand } from '../webui/js/nlu/nlu.js';

const SAMPLE_WAYPOINTS = [
  { x: 1.2, y: 0.5, yaw: 0.0, stop: true },
  { x: 2.5, y: -1.0, yaw: 1.57, stop: true },
  { x: -0.8, y: 2.0, yaw: 3.14, stop: true },
];

const LAST_FWD = parseCommand('1メートル前に進んで');
const LAST_TURN = parseCommand('左に90度回って');

// [input, expectedIntent, expectedSub (action or direction), opts]
const POSITIVE_CASES = [
  // Basic & colloquial forward
  ['前に進んで', 'move', 'forward'],
  ['1メートル前に進んで', 'move', 'forward'],
  ['50センチ前に出て', 'move', 'forward'],
  ['ちょっと前に詰めて', 'move', 'forward'],
  ['ゆっくりまっすぐ進んで', 'move', 'forward'],
  ['急いで前進して', 'move', 'forward'],
  ['12時の方向に1m進んで', 'move', 'forward'],
  ['一歩前進', 'move', 'forward'],
  ['もう少し近づいて', 'move', 'forward'],
  ['正面に進んで', 'move', 'forward'],

  // Basic & colloquial backward
  ['後ろに下がって', 'move', 'backward'],
  ['50センチ後ろに下がって', 'move', 'backward'],
  ['バックして', 'move', 'backward'],
  ['リバースして', 'move', 'backward'],
  ['少し後退して', 'move', 'backward'],
  ['後方に引いて', 'move', 'backward'],
  ['ちょっと離れて', 'move', 'backward'],
  ['後ずさりして', 'move', 'backward'],
  ['引き返して', 'move', 'backward'],
  ['ゆっくり後ろへ30センチ', 'move', 'backward'],

  // Turns & clock-face
  ['左に90度回って', 'move', 'turn_left'],
  ['左に曲がって', 'move', 'turn_left'],
  ['左旋回して', 'move', 'turn_left'],
  ['9時の方向を向いて', 'move', 'turn_left'],
  ['反時計回りに45度回って', 'move', 'turn_left'],
  ['ちょっと左を見て', 'move', 'turn_left'],
  ['右に90度回って', 'move', 'turn_right'],
  ['右に曲がって', 'move', 'turn_right'],
  ['右旋回して', 'move', 'turn_right'],
  ['3時の方向を向いて', 'move', 'turn_right'],
  ['時計回りに30度回って', 'move', 'turn_right'],
  ['少し右に振って', 'move', 'turn_right'],

  // Turn-around & full spin
  ['半回転して', 'move', 'turn_around'],
  ['Uターンして', 'move', 'turn_around'],
  ['ユーターンして', 'move', 'turn_around'],
  ['真後ろを向いて', 'move', 'turn_around'],
  ['振り返って', 'move', 'turn_around'],
  ['6時の方向を向いて', 'move', 'turn_around'],
  ['左に一回転して', 'move', 'spin_left'],
  ['右に360度回って', 'move', 'spin_right'],
  ['ぐるっと回って', 'move', 'spin_right'],

  // Strafe
  ['左に50センチ横移動して', 'move', 'strafe_left'],
  ['左にちょっとずれて', 'move', 'strafe_left'],
  ['左へスライドして', 'move', 'strafe_left'],
  ['左に避けて', 'move', 'strafe_left'],
  ['右に50センチ横移動して', 'move', 'strafe_right'],
  ['右に少し寄せて', 'move', 'strafe_right'],
  ['右へカニ歩きして', 'move', 'strafe_right'],
  ['右へかわして', 'move', 'strafe_right'],

  // Diagonals
  ['斜め左前に1メートル進んで', 'move', 'diag_front_left'],
  ['左斜め前に50センチ出て', 'move', 'diag_front_left'],
  ['斜め右前に進んで', 'move', 'diag_front_right'],
  ['右斜め前に80センチ移動して', 'move', 'diag_front_right'],
  ['斜め左後ろに下がって', 'move', 'diag_back_left'],
  ['斜め右後ろに50センチ下がって', 'move', 'diag_back_right'],

  // ASR typos & kana fuzzy recovery
  ['位置メートル前に住んで', 'move', 'forward'],
  ['50戦地後ろに探って', 'move', 'backward'],
  ['右に前回して', 'move', 'turn_right'],
  ['左に線回して', 'move', 'turn_left'],
  ['バッグして', 'move', 'backward'],
  ['泊まって', 'stop', 'emergency_stop'],
  ['すとっぷ', 'stop', 'emergency_stop'],
  ['きんきゅうていし', 'stop', 'emergency_stop'],
  ['あそこのやつ撮って', 'work', 'grasp'],
  ['ぜんしんして', 'move', 'forward'],
  ['ゆーたーんして', 'move', 'turn_around'],

  // Emergency stop
  ['ストップ', 'stop', 'emergency_stop'],
  ['緊急停止', 'stop', 'emergency_stop'],
  ['待って', 'stop', 'emergency_stop'],
  ['止まれ', 'stop', 'emergency_stop'],
  ['危ない', 'stop', 'emergency_stop'],
  ['キャンセル', 'stop', 'emergency_stop'],
  ['stop', 'stop', 'emergency_stop'],

  // Timed wait vs stop
  ['3秒待って', 'wait', 'wait'],
  ['5秒待機して', 'wait', 'wait'],
  ['2秒止まって', 'wait', 'wait'],
  ['待機して', 'wait', 'wait'],
  ['ちょっと待ってて', 'wait', 'wait'],

  // Self-correction & contrast negation
  ['右じゃなくて左に90度回って', 'move', 'turn_left'],
  ['前ではなく後ろに下がって', 'move', 'backward'],
  ['いや、ストップ', 'stop', 'emergency_stop'],
  ['前に行かないで後ろに下がって', 'move', 'backward'],
  ['右に曲がらないで左に曲がって', 'move', 'turn_left'],

  // Compound sequences
  ['右に90度回ってから50センチ前に進んで', 'sequence', 'sequence'],
  ['3秒待ってから前に1メートル進んで', 'sequence', 'sequence'],
  ['左に回って、それから後ろに下がって', 'sequence', 'sequence'],
  ['前に50センチ進んでから目の前の箱を掴んで', 'sequence', 'sequence'],
  ['原点に戻ってから右に90度回って', 'sequence', 'sequence', { waypoints: SAMPLE_WAYPOINTS }],

  // Waypoint navigation
  ['原点に戻って', 'navigate', 'goto_waypoint', { waypoints: SAMPLE_WAYPOINTS }],
  ['スタート地点に戻って', 'navigate', 'goto_waypoint', { waypoints: SAMPLE_WAYPOINTS }],
  ['ホームに戻って', 'navigate', 'goto_waypoint', { waypoints: SAMPLE_WAYPOINTS }],
  ['1番目の目的地に行って', 'navigate', 'goto_waypoint', { waypoints: SAMPLE_WAYPOINTS }],
  ['目的地2へ移動して', 'navigate', 'goto_waypoint', { waypoints: SAMPLE_WAYPOINTS }],
  ['最後の目的地に行って', 'navigate', 'goto_waypoint', { waypoints: SAMPLE_WAYPOINTS }],

  // History / context
  ['もう一回', 'move', 'forward', { lastCommand: LAST_FWD }],
  ['同じことをやって', 'move', 'turn_left', { lastCommand: LAST_TURN }],
  ['さっきの逆', 'move', 'backward', { lastCommand: LAST_FWD }],
  ['元に戻して', 'move', 'turn_right', { lastCommand: LAST_TURN }],
  ['もう少し', 'move', 'forward', { lastCommand: LAST_FWD }],

  // Alias learning
  ['いつものやつ', 'navigate', 'goto_waypoint', { aliases: { いつものやつ: '原点に戻って' } }],
  ['お片付け', 'work', 'place', { aliases: { お片付け: 'そこに置いて' } }],

  // Work commands
  ['あそこにあるもの取って', 'work', 'grasp'],
  ['目の前の赤い箱を掴んで', 'work', 'grasp'],
  ['ペットボトル拾って', 'work', 'grasp'],
  ['手を離して', 'work', 'release'],
  ['グリッパーを開いて', 'work', 'release'],
  ['そこに置いて', 'work', 'place'],
  ['床に下ろして', 'work', 'place'],
];

// Must NOT execute (must resolve to intent === 'unknown').
const NEGATIVE_OOD_CASES = [
  // Standalone negations
  '前に進まないで',
  '動かないで',
  '右に曲がらないで',
  '掴まないで',
  '後ろに下がるな',
  '進みたくない',
  // Chatter & non-commands
  '今日の天気はどうですか',
  '明日は晴れるかな',
  'おはよう',
  'こんにちは',
  'こんばんは',
  'ありがとう',
  'ありがとうございます',
  'お疲れ様でした',
  '了解しました',
  'お腹すいたなあ',
  '今何時ですか',
  'バッテリー残量どのくらい',
  'すごいね',
  'いいね',
  'テストテスト',
  'マイクのテストです',
  'あいうえお',
  'ハローワールド',
  'これは何ですか',
  '音楽かけて',
  'ニュースを教えて',
  '眠いなあ',
  '今日は寒いね',
  'なるほどね',
  '問題なさそう',
  'コーヒー飲みたい',
  'パソコン重いね',
  'ネットワーク繋がってる',
  'メール送って',
  '検索して',
  '翻訳して',
  '計算して',
  '1足す1は',
  'そっちは壁だよ',
  'そこに机があるね',
  '赤い色だね',
  'いい感じ',
  'おやすみ',
  'さようなら',
  'また明日',
  'よろしくね',
  '大丈夫です',
  '何でもないよ',
  '雑談してるだけ',
];

let posPass = 0;
const posFails = [];
for (const [text, expIntent, expSub, opts] of POSITIVE_CASES) {
  clearParseCache();
  const res = parseCommand(text, opts || {});
  const gotSub = res.command?.direction || res.command?.action || null;
  if (res.intent === expIntent && gotSub === expSub) {
    posPass += 1;
  } else {
    posFails.push({ text, expected: `${expIntent}/${expSub}`, got: `${res.intent}/${gotSub}`, reason: res.reason });
  }
}

let negPass = 0;
const falsePositives = [];
for (const text of NEGATIVE_OOD_CASES) {
  clearParseCache();
  const res = parseCommand(text);
  // Ambiguous confirmation chips are safe (intent === 'unknown', does not auto-execute).
  if (res.intent === 'unknown') {
    negPass += 1;
  } else {
    falsePositives.push({ text, got: `${res.intent}/${res.command?.direction || res.command?.action}`, tier: res.nlu_tier, conf: res.confidence });
  }
}

// Verify specific numeric & safety details.
const diag = parseCommand('斜め左前に80センチ進んで');
assert.equal(diag.command.angular_z_deg, 45);
assert.equal(diag.command.linear_x_m, 0.8);
assert.equal(diag.command.distance_m, undefined);

const diagBack = parseCommand('斜め左後ろに50センチ下がって');
assert.equal(diagBack.command.angular_z_deg, -45);
assert.equal(diagBack.command.linear_x_m, -0.5);
assert.equal(diagBack.command.distance_m, undefined);

const undoDiag = parseCommand('さっきの逆', { lastCommand: diag });
assert.equal(undoDiag.intent, 'sequence');
assert.equal(undoDiag.commands.length, 2);
assert.equal(undoDiag.commands[0].linear_x_m, -0.8);
assert.equal(undoDiag.commands[0].angular_z_deg, 0);
assert.equal(undoDiag.commands[1].linear_x_m, 0);
assert.equal(undoDiag.commands[1].angular_z_deg, -45);

const missingWpSeq = parseCommand('前に50センチ進んで、左に90度回って、目的地99に行って', {
  waypoints: SAMPLE_WAYPOINTS,
});
assert.equal(missingWpSeq.intent, 'unknown');
assert.equal(missingWpSeq.reason, 'missing_waypoint');
assert.equal(missingWpSeq.missing_waypoint, 99);

const clamped = parseCommand('50メートル前に進んで');
assert.equal(clamped.command.linear_x_m, 10);
assert.equal(clamped.command.clamped, true);

const wp2 = parseCommand('目的地2へ移動して', { waypoints: SAMPLE_WAYPOINTS });
assert.equal(wp2.command.x, 2.5);
assert.equal(wp2.command.y, -1);

const undoFwd = parseCommand('さっきの逆', { lastCommand: LAST_FWD });
assert.equal(undoFwd.command.linear_x_m, -1);

const slowMove = parseCommand('ゆっくり前に1メートル進んで');
assert.equal(slowMove.command.speed, 'slow');

// Latency benchmark (uncached, realistic smartphone-like mix)
const benchInputs = [...POSITIVE_CASES.map((c) => c[0]), ...NEGATIVE_OOD_CASES];
const latencies = [];
for (let r = 0; r < 5; r += 1) {
  for (const text of benchInputs) {
    clearParseCache();
    const t0 = performance.now();
    parseCommand(text, { waypoints: SAMPLE_WAYPOINTS, lastCommand: LAST_FWD });
    latencies.push(performance.now() - t0);
  }
}
latencies.sort((a, b) => a - b);
const p50 = latencies[Math.floor(latencies.length * 0.5)];
const p95 = latencies[Math.floor(latencies.length * 0.95)];
const p99 = latencies[Math.floor(latencies.length * 0.99)];

console.log(`Positive accuracy: ${posPass}/${POSITIVE_CASES.length} (${((posPass / POSITIVE_CASES.length) * 100).toFixed(2)}%)`);
console.log(`Negative / OOD rejection: ${negPass}/${NEGATIVE_OOD_CASES.length} (FPR: ${(((NEGATIVE_OOD_CASES.length - negPass) / NEGATIVE_OOD_CASES.length) * 100).toFixed(2)}%)`);
console.log(`Uncached latency (n=${latencies.length}): p50=${p50.toFixed(3)}ms, p95=${p95.toFixed(3)}ms, p99=${p99.toFixed(3)}ms`);

if (posFails.length > 0) {
  console.error('Positive failures:', JSON.stringify(posFails, null, 2));
}
if (falsePositives.length > 0) {
  console.error('False positives:', JSON.stringify(falsePositives, null, 2));
}

assert.equal(posFails.length, 0, `Expected 0 positive failures, got ${posFails.length}`);
assert.equal(falsePositives.length, 0, `Expected 0 false positives, got ${falsePositives.length}`);
console.log('ALL NLU EVAL CHECKS PASSED');
