// Curated Japanese robot command + negative chatter prototypes for ruri-v3-30m-ONNX.
// Uses ruri-v3 asymmetric retrieval prefixes ("検索文書: " for prototypes, "検索クエリ: " for user utterances).

export const RURI_QUERY_PREFIX = '検索クエリ: ';
export const RURI_DOC_PREFIX = '検索文書: ';

export const RURI_CLASSES = Object.freeze([
  {
    id: 'stop',
    intent: 'stop',
    action: 'emergency_stop',
    docs: [
      'ロボットを今すぐ緊急停止して動きをすべて止める',
      '危ないからブレーキをかけて止まって待ってほしい',
      '作業をキャンセルして中止し、その場で停止する',
    ],
  },
  {
    id: 'move_forward',
    intent: 'move',
    direction: 'forward',
    docs: [
      '前へまっすぐ前進して距離を詰める、近づく',
      '正面の方向へ進んで奥のほうへ移動する',
      'もう少し前へ出て対象物に接近する',
    ],
  },
  {
    id: 'move_backward',
    intent: 'move',
    direction: 'backward',
    docs: [
      '後ろへ下がって後退する、バックする',
      'もう少し距離をとって壁や人から離れる',
      '元の位置や手前側へ戻ってきて下がる',
    ],
  },
  {
    id: 'turn_left',
    intent: 'move',
    direction: 'turn_left',
    docs: [
      '左に旋回して反時計回りに回転する',
      '左方向を向いて左へ曲がる、左を見る',
    ],
  },
  {
    id: 'turn_right',
    intent: 'move',
    direction: 'turn_right',
    docs: [
      '右に旋回して時計回りに回転する',
      '右方向を向いて右へ曲がる、右を見る',
    ],
  },
  {
    id: 'turn_around',
    intent: 'move',
    direction: 'turn_around',
    docs: [
      '180度半回転して真後ろを向く、反転してユーターンする',
      '反対側や逆方向を向く、こちらを振り向く',
    ],
  },
  {
    id: 'strafe_left',
    intent: 'move',
    direction: 'strafe_left',
    docs: [
      '左へ横移動して平行移動する、左にスライドする',
      '邪魔だから左側へ避けて少し左にずれる、寄せる',
    ],
  },
  {
    id: 'strafe_right',
    intent: 'move',
    direction: 'strafe_right',
    docs: [
      '右へ横移動して平行移動する、右にスライドする',
      '邪魔だから右側へ避けて少し右にずれる、寄せる',
    ],
  },
  {
    id: 'work_grasp',
    intent: 'work',
    action: 'grasp',
    docs: [
      '対象物を掴んで取る、拾って持ち上げて持ってくる',
      'ロボットアームのグリッパーを閉じて物体をキャッチ・回収する',
      '机の上や目の前にある箱やボトルを手で掴み上げる',
    ],
  },
  {
    id: 'work_release',
    intent: 'work',
    action: 'release',
    docs: [
      '今掴んでいる物を離して放す、グリッパーを開く',
      '手を開いて持っている対象物をリリースして手放す',
    ],
  },
  {
    id: 'work_place',
    intent: 'work',
    action: 'place',
    docs: [
      '持っている物をそこに置く、床やテーブルに静かに下ろす',
      '邪魔な物を別の場所へどかして片付ける、セットする',
    ],
  },
  {
    id: 'unknown',
    intent: 'unknown',
    isNegative: true,
    docs: [
      '今日はいい天気ですね、明日は雨が降るかなという天気の雑談',
      '明日の会議や授業は何時からですかという日常会話の質問',
      'なるほど分かりました、お腹がすいたなという独り言や相槌',
    ],
  },
]);

export function flattenRuriPrototypes() {
  const texts = [];
  const classIndices = [];
  for (let c = 0; c < RURI_CLASSES.length; c += 1) {
    const docs = RURI_CLASSES[c].docs;
    for (let i = 0; i < docs.length; i += 1) {
      texts.push(RURI_DOC_PREFIX + docs[i]);
      classIndices.push(c);
    }
  }
  return {
    texts,
    classIndices: new Uint8Array(classIndices),
    numClasses: RURI_CLASSES.length,
  };
}
