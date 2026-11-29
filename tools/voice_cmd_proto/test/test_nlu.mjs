import assert from 'node:assert/strict';
import { normalizeText, parseCommand, parseJapaneseNumber } from '../js/nlu.js';

const cases = [
  {
    name: '受け入れ基準1: 2メートル前に進んで',
    input: '2メートル前に進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.action, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2);
      assert.equal(res.command.distance_inferred, false);
    },
  },
  {
    name: '受け入れ基準1 (Vosk分かち書き + 漢数字): 二 メートル 前 に 進ん で',
    input: '二 メートル 前 に 進ん で',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 2);
      assert.equal(res.command.distance_inferred, false);
    },
  },
  {
    name: '誤変換吸収 (名取る -> メートル): 二 名取る 前 に 進ん で',
    input: '二 名取る 前 に 進ん で',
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
    name: 'センチ指定 + 後退: 50センチ後ろに下がって',
    input: '50センチ後ろに下がって',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'backward');
      assert.equal(res.command.distance_m, 0.5);
      assert.equal(res.command.distance_inferred, false);
    },
  },
  {
    name: '誤変換吸収 (線地 -> センチ) + 漢数字: 五十 線地 うしろ に さがって',
    input: '五十 線地 うしろ に さがって',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'backward');
      assert.equal(res.command.distance_m, 0.5);
    },
  },
  {
    name: '曖昧距離: ちょっと前に進んで',
    input: 'ちょっと前に進んで',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'forward');
      assert.equal(res.command.distance_m, 0.3);
      assert.equal(res.command.distance_inferred, false);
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
    name: '旋回 (角度指定): 右に45度回って',
    input: '右に45度回って',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_right');
      assert.equal(res.command.angle_deg, 45);
      assert.equal(res.command.angle_inferred, false);
      assert.equal('distance_m' in res.command, false);
    },
  },
  {
    name: '旋回 (曖昧角度・距離漏れなし): もう少し左に回って',
    input: 'もう少し左に回って',
    check(res) {
      assert.equal(res.intent, 'move');
      assert.equal(res.command.direction, 'turn_left');
      assert.equal(res.command.angle_deg, 15);
      assert.equal(res.command.angle_inferred, false);
      assert.equal('distance_m' in res.command, false);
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
    name: '受け入れ基準2 (Vosk分かち書き): あそこ に ある もの 取っ て',
    input: 'あそこ に ある もの 取っ て',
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
    name: '作業指令 (離す/置く): そこに置いて',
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
      assert.equal(res.confidence, 1.0);
    },
  },
  {
    name: '停止指令 (ひらがな・口語): とまれ',
    input: 'とまれ',
    check(res) {
      assert.equal(res.intent, 'stop');
      assert.equal(res.command.action, 'emergency_stop');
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
];

// Direct helper unit assertions
assert.equal(parseJapaneseNumber('二百五十'), 250);
assert.equal(parseJapaneseNumber('一点五'), 1.5);
assert.equal(parseJapaneseNumber('半'), 0.5);
assert.equal(normalizeText('二 メートル 前 に 進ん で'), '二メートル前に進んで');

let passed = 0;
for (const tc of cases) {
  const result = parseCommand(tc.input, new Date('2026-11-29T00:00:00Z'));
  tc.check(result);
  passed += 1;
}

console.log(`PASS: ${passed}/${cases.length} NLU test cases succeeded.`);
