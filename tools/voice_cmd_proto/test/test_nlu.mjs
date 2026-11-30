import assert from 'node:assert/strict';
import { normalizeText, parseCommand, parseJapaneseNumber, parseKanaNumber } from '../js/nlu.js';

const cases = [
  {
    name: '受け入れ基準1: 2メートル前に進んで',
    input: '2メートル前に進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.action, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2);
      assert.equal(res.command.linear_x_m, 2);
      assert.equal(res.command.angular_z_deg, 0);
      assert.equal(res.command.distance_inferred, false);
    },
  },
  {
    name: '受け入れ基準1 (分かち書き + 漢数字): 二 メートル 前 に 進ん で',
    input: '二 メートル 前 に 進ん で',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2);
      assert.equal(res.command.linear_x_m, 2);
    },
  },
  {
    name: '誤変換吸収 (名取る + 住んで): 二 名取る 前 に 住ん で',
    input: '二 名取る 前 に 住ん で',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2);
    },
  },
  {
    name: 'ASCII単位の空白付き: 2 m 前に進んで',
    input: '2 m 前に進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2);
    },
  },
  {
    name: 'かな数字 + センチ + 後退 (ROS負方向): さんじゅうごセンチ後ろに下がって',
    input: 'さんじゅうごセンチ後ろに下がって',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'backward');
      assert.equal(res.command.distance_m, 0.35);
      assert.equal(res.command.linear_x_m, -0.35);
    },
  },
  {
    name: 'かな小数: にてんごメートル前進',
    input: 'にてんごメートル前進',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2.5);
    },
  },
  {
    name: '誤変換吸収 (線地 + 探って): 五十 線地 うしろ に 探って',
    input: '五十 線地 うしろ に 探って',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'backward');
      assert.equal(res.command.distance_m, 0.5);
      assert.equal(res.command.linear_x_m, -0.5);
    },
  },
  {
    name: '口語・フィラー付き: えーと、もうちょい前に行ってください',
    input: 'えーと、もうちょい前に行ってください',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 0.2);
    },
  },
  {
    name: '小数・半表現: 1メートル半前に進んで',
    input: '1メートル半前に進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 1.5);
    },
  },
  {
    name: '漢数字小数: 二点五メートル前進',
    input: '二点五メートル前進',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2.5);
    },
  },
  {
    name: '右旋回 (ROS REP-103 負のZ回転): 右に45度回って',
    input: '右に45度回って',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_right');
      assert.equal(res.command.angle_deg, 45);
      assert.equal(res.command.angular_z_deg, -45);
      assert.equal('distance_m' in res.command, false);
    },
  },
  {
    name: '左旋回 (かな角度 + ROS正のZ回転): 反時計回りにきゅうじゅうど',
    input: '反時計回りにきゅうじゅうど',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_left');
      assert.equal(res.command.angle_deg, 90);
      assert.equal(res.command.angular_z_deg, 90);
    },
  },
  {
    name: '旋回 (曖昧角度・距離漏れなし): もう少し左に回って',
    input: 'もう少し左に回って',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_left');
      assert.equal(res.command.angle_deg, 15);
      assert.equal(res.command.angular_z_deg, 15);
      assert.equal('distance_m' in res.command, false);
    },
  },
  {
    name: '反転: 後ろ向いて',
    input: '後ろ向いて',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_around');
      assert.equal(res.command.angle_deg, 180);
    },
  },
  {
    name: '安全クランプ (異常距離): 500メートル前に進んで',
    input: '500メートル前に進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.distance_m, 10);
      assert.equal(res.command.linear_x_m, 10);
      assert.equal(res.command.clamped, true);
    },
  },
  {
    name: '受け入れ基準2: あそこにあるもの取って',
    input: 'あそこにあるもの取って',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'grasp');
      assert.equal(res.command.target_region, 'there');
      assert.equal(res.command.target_label, 'object');
    },
  },
  {
    name: '受け入れ基準2 (誤変換 撮って): あそこ に ある もの 撮っ て',
    input: 'あそこ に ある もの 撮っ て',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'grasp');
      assert.equal(res.command.target_region, 'there');
    },
  },
  {
    name: '作業指令 (目の前 + 物体ヒント): 目の前のペットボトルを掴んで',
    input: '目の前のペットボトルを掴んで',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'grasp');
      assert.equal(res.command.target_region, 'front');
      assert.equal(res.command.target_label, 'bottle');
    },
  },
  {
    name: '作業指令 (足元 + 拾う): 足元の箱を拾ってお願いします',
    input: '足元の箱を拾ってお願いします',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'grasp');
      assert.equal(res.command.target_region, 'front');
      assert.equal(res.command.target_label, 'box');
    },
  },
  {
    name: '作業指令 (自由発話 + 色 + 工具): 赤いドライバーを取って',
    input: '赤いドライバーを取って',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'grasp');
      assert.equal(res.command.target_color, 'red');
      assert.equal(res.command.target_label, 'tool');
      assert.equal(res.command.target_text, '赤いドライバー');
    },
  },
  {
    name: '作業指令 (離す): 離して',
    input: '離して',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'release');
    },
  },
  {
    name: '作業指令 (置く): そこに置いて',
    input: 'そこに置いて',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'place');
    },
  },
  {
    name: '受け入れ基準3: ストップ',
    input: 'ストップ',
    check(res) {
      assert.equal(res.intent, 'stop');
      assert.equal(res.command.action, 'emergency_stop');
      assert.equal(res.command.priority, 'immediate');
      assert.equal(res.command.linear_x_m, 0);
      assert.equal(res.command.angular_z_deg, 0);
      assert.equal(res.confidence, 1.0);
    },
  },
  {
    name: '停止指令 (誤変換 ストプ / 泊まれ / ちょっと待って / 危ない / キャンセル)',
    input: 'ストプ',
    check(res) {
      assert.equal(res.intent, 'stop');
      assert.equal(parseCommand('泊まれ').intent, 'stop');
      assert.equal(parseCommand('ちょっと待って').intent, 'stop');
      assert.equal(parseCommand('危ない').intent, 'stop');
      assert.equal(parseCommand('キャンセル').intent, 'stop');
    },
  },
  {
    name: '安全最優先 (移動語句と混在しても停止優先): 前に進んであ止まれ',
    input: '前に進んであ止まれ',
    check(res) {
      assert.equal(res.intent, 'stop');
      assert.equal(res.command.action, 'emergency_stop');
    },
  },
  {
    name: '全角数字の正規化: ２．５メートル前',
    input: '２．５メートル前',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2.5);
    },
  },
  {
    name: '空入力: unknown を返す',
    input: '   ',
    check(res) {
      assert.equal(res.intent, 'unknown');
      assert.equal(res.command, null);
      assert.equal(res.reason, 'empty_input');
    },
  },
  {
    name: '無関係な発話: unknown を返す',
    input: '今日はいい天気ですね',
    check(res) {
      assert.equal(res.intent, 'unknown');
      assert.equal(res.command, null);
      assert.equal(res.reason, 'no_matching_intent');
    },
  },
  // --- Safety, compound, 4WS, colloquial, self-correction & Tier 2 semantic tests ---
  {
    name: '否定ガード (移動抑止): 前に進まないで',
    input: '前に進まないで',
    check(res) {
      assert.equal(res.intent, 'unknown');
      assert.equal(res.command, null);
      assert.equal(res.reason, 'negated_command');
    },
  },
  {
    name: '否定ガード (作業抑止): あそこの箱を取らないで',
    input: 'あそこの箱を取らないで',
    check(res) {
      assert.equal(res.intent, 'unknown');
      assert.equal(res.command, null);
      assert.equal(res.reason, 'negated_command');
    },
  },
  {
    name: '言い直し補正 (方向訂正): 前じゃなくて後ろに1メートル下がって',
    input: '前じゃなくて後ろに1メートル下がって',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'backward');
      assert.equal(res.command.linear_x_m, -1);
    },
  },
  {
    name: '言い直し補正 (角度訂正): 右じゃなくて左に30度回って',
    input: '右じゃなくて左に30度回って',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_left');
      assert.equal(res.command.angular_z_deg, 30);
    },
  },
  {
    name: '言い直し補正 (いや〜): いや、2メートル前に進んで',
    input: 'いや、2メートル前に進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2);
    },
  },
  {
    name: '複合指令 (移動 + 旋回): 2メートル前に進んでから右に90度回って',
    input: '2メートル前に進んでから右に90度回って',
    check(res) {
      assert.equal(res.intent, 'sequence');
      assert.equal(res.commands.length, 2);
      assert.equal(res.commands[0].direction, 'forward');
      assert.equal(res.commands[0].distance_m, 2);
      assert.equal(res.commands[1].direction, 'turn_right');
      assert.equal(res.commands[1].angular_z_deg, -90);
    },
  },
  {
    name: '複合指令 (移動 + 作業): 50センチ前進して目の前のオレンジの箱を掴んで',
    input: '50センチ前進して目の前のオレンジの箱を掴んで',
    check(res) {
      assert.equal(res.intent, 'sequence');
      assert.equal(res.commands.length, 2);
      assert.equal(res.commands[0].direction, 'forward');
      assert.equal(res.commands[0].distance_m, 0.5);
      assert.equal(res.commands[1].action, 'grasp');
      assert.equal(res.commands[1].target_color, 'orange');
      assert.equal(res.commands[1].target_label, 'box');
    },
  },
  {
    name: '4WS横移動 (右スライド -Y): 右に30センチ横移動',
    input: '右に30センチ横移動',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'strafe_right');
      assert.equal(res.command.linear_y_m, -0.3);
      assert.equal(res.command.linear_x_m, 0);
    },
  },
  {
    name: '4WS横移動 (左スライド +Y): 左に50センチスライド',
    input: '左に50センチスライド',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'strafe_left');
      assert.equal(res.command.linear_y_m, 0.5);
    },
  },
  {
    name: '口語移動 (接近 + 歩数): 2歩近づいて',
    input: '2歩近づいて',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 0.6);
    },
  },
  {
    name: '口語移動 (回避): 少し右に避けて',
    input: '少し右に避けて',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'strafe_right');
      assert.equal(res.command.linear_y_m, -0.3);
    },
  },
  {
    name: 'グリッパー操作: グリッパーを開いて',
    input: 'グリッパーを開いて',
    check(res) {
      assert.equal(res.intent, 'work');
      assert.equal(res.command.action, 'release');
    },
  },
  {
    name: '速度ヒント付き移動: ゆっくり前に1メートル進んで',
    input: 'ゆっくり前に1メートル進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 1);
      assert.equal(res.command.speed, 'slow');
    },
  },
  {
    name: 'Whisperカタカナ・誤変換吸収: ミギに90ドまわって',
    input: 'ミギに90ドまわって',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_right');
      assert.equal(res.command.angular_z_deg, -90);
    },
  },
  {
    name: 'ファジー音韻リカバリ (1文字崩れ): すすんて',
    input: 'すすんて',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.fuzzy_repaired, true);
    },
  },
  {
    name: 'ファジー音韻リカバリ (緊急停止崩れ): きんきゅうてし',
    input: 'きんきゅうてし',
    check(res) {
      assert.equal(res.intent, 'stop');
      assert.equal(res.command.action, 'emergency_stop');
    },
  },
  {
    name: 'Tier 2 意味照合フォールバック (未知言い回し): 元の位置へもどって',
    input: '元の位置へもどって',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'backward');
      assert.equal(res.nlu_tier, 'semantic');
    },
  },
  {
    name: '雑談リジェクト (誤爆防止): 明日の会議は何時からですか',
    input: '明日の会議は何時からですか',
    check(res) {
      assert.equal(res.intent, 'unknown');
      assert.equal(res.command, null);
    },
  },
];

assert.equal(parseJapaneseNumber('二百五十'), 250);
assert.equal(parseJapaneseNumber('一点五'), 1.5);
assert.equal(parseJapaneseNumber('半'), 0.5);
assert.equal(parseKanaNumber('さんじゅうご'), 35);
assert.equal(parseKanaNumber('いってんご'), 1.5);
assert.equal(normalizeText('二 メートル 前 に 進ん で'), '二メートル前に進んで');

let passed = 0;
for (const tc of cases) {
  const result = parseCommand(tc.input, new Date('2026-11-29T00:00:00Z'));
  tc.check(result);
  passed += 1;
}

console.log(`PASS: ${passed}/${cases.length} NLU test cases succeeded.`);
