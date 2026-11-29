// Every token below was verified to exist verbatim in vosk-model-small-ja-0.22/graph/words.txt.
// Keeping grammar restricted to in-vocabulary robot tokens reduces both misrecognition and CPU load.
export const ROBOT_GRAMMAR_TOKENS = Object.freeze([
  // Stop / Emergency
  'ストップ', '止まれ', '止まっ', '止め', '停止', '緊急', '非常', 'やめ', '待っ',
  '動く', 'ブレーキ', '危ない', 'とまれ',

  // Move / Directions / Turns
  '前', 'まえ', '後ろ', 'うしろ', '左', 'ひだり', '右', 'みぎ',
  '進ん', 'すすん', '進め', '進む', '前進', '直進', 'まっすぐ', '真っ直ぐ',
  '下がっ', 'さがっ', '下がれ', '後退', 'バック', '戻っ', '戻れ',
  '回っ', '回れ', '曲がっ', '曲がれ', '旋回', '向い', '向き',
  '反転', '回転', '左折', '右折', '反', '時計', '回り', 'ターン',
  '行っ', '行く', '移動', '動い', '来', '来て', 'きて',

  // Units & Vague Modifiers
  'メートル', 'メーター', 'センチ', 'センチメートル', 'ミリ', '度', '半',
  'ちょっと', '少し', 'すこし', 'もう', 'もう少し', '大きく', 'かなり', 'いっぱい', 'わずか',

  // Numbers (vosk-model-small-ja-0.22 uses Kanji & Kana tokens rather than ASCII digits)
  '一', '二', '三', '四', '五', '六', '七', '八', '九', '十', '百', '千', '零', '点',
  'いち', 'いっ', 'に', 'にっ', 'さん', 'よん', 'し', 'ご', 'ろく', 'なな', 'はち', 'きゅう',
  'じゅう', 'さんじゅう', 'ごじゅう', 'ひゃく', 'れい', 'ゼロ',

  // Work / Manipulation
  '取っ', 'とっ', '取れ', '取る', '撮っ', '掴ん', 'つかん', '掴め', '掴む',
  '拾っ', '拾え', '拾う', '持っ', '持つ', '持ち上げ', 'キャッチ', '回収', '確保',
  '離し', '放し', '手放し', 'リリース', '開い',
  '置い', '置け', '置く', '下ろし', '降ろし',

  // Targets & Objects
  'あそこ', 'そこ', 'ここ', '向こう', 'あっち', 'そっち', 'こっち', 'あれ', 'それ', 'これ',
  '目', '目の前', '手前', '近く', '正面', '奥', '足元', '側', '方',
  'もの', '物', 'やつ', 'ペット', 'ボトル', 'ペットボトル', '水筒',
  '箱', 'ボックス', 'ボール', 'カップ', 'コップ', '缶', '手', 'アーム', 'ロボット',

  // Common Japanese particles and polite endings ('に' and 'し' are already listed above)
  'へ', 'を', 'の', 'は', 'が', 'と', 'も', 'ある', 'て', 'で',
  'くれ', 'ください', 'お願い', 'して', 'ます', 'な', 'よ', 'ね',
  'から', 'まで', 'くらい', 'ぐらい', 'ほど', 'だけ',

  // Catch-all for out-of-vocabulary speech
  '[unk]',
]);

export function buildGrammarJson() {
  return JSON.stringify(ROBOT_GRAMMAR_TOKENS);
}
