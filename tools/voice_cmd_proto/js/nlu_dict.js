// Japanese NLU dictionaries: ASR misrecognition fixes, kana/kanji numerals, and intent patterns.

export const KANJI_DIGITS = Object.freeze({
  〇: 0, 零: 0, 一: 1, 二: 2, 三: 3, 四: 4, 五: 5, 六: 6, 七: 7, 八: 8, 九: 9,
});

export const KANJI_SMALL_UNITS = Object.freeze({
  十: 10, 百: 100, 千: 1000,
});

// Kana-to-digit/unit tokens ordered longest-first for greedy kana numeral parsing.
export const KANA_NUM_TOKENS = Object.freeze([
  ['きゅうひゃく', 900], ['はっぴゃく', 800], ['ななひゃく', 700], ['ろっぴゃく', 600],
  ['ごひゃく', 500], ['よんひゃく', 400], ['さんびゃく', 300], ['にひゃく', 200], ['ひゃく', 100],
  ['きゅうじゅう', 90], ['はちじゅう', 80], ['ななじゅう', 70], ['ろくじゅう', 60],
  ['ごじゅう', 50], ['よんじゅう', 40], ['さんじゅう', 30], ['にじゅう', 20], ['じゅう', 10],
  ['きゅう', 9], ['はち', 8], ['なな', 7], ['しち', 7], ['ろく', 6],
  ['ご', 5], ['よん', 4], ['さん', 3], ['にっ', 2], ['に', 2],
  ['いち', 1], ['いっ', 1], ['ひと', 1], ['ぜろ', 0], ['ゼロ', 0], ['れい', 0],
]);

// Order matters: longer and context-specific misrecognitions run before shorter rules.
export const ASR_REPLACEMENTS = Object.freeze([
  // Unit misrecognitions common in Vosk small-ja
  [/名取る|目取る|面取る|メトル|メートる|メーター|メータ|めーとる|めとる/g, 'メートル'],
  [/センチメートル|線地|戦地|専知|先知|産地|せんち/g, 'センチ'],
  [/ミリメートル|みりめーとる|見り|みり/g, 'ミリ'],

  // Stop misrecognitions
  [/すとっぷ|ストプ|ストブ|すトップ|ストッ(?![プ])/g, 'ストップ'],
  [/とまれ|泊まれ|留まれ/g, '止まれ'],
  [/とまって|泊まって|留まって/g, '止まって'],
  [/とめて|留めて/g, '止めて'],

  // Context-scoped motion homophones (avoid corrupting unrelated words)
  [/(前|後ろ|メートル|センチ|ちょっと|少し)(?:に|へ)?(?:住んで|済んで)/g, '$1に進んで'],
  [/(後ろ|センチ|メートル|ちょっと|少し)(?:に|へ)?探って/g, '$1に下がって'],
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
  [/まっすぐ/g, '真っ直ぐ'],

  // Grasp / work homophones ("撮って" is the most frequent Vosk homophone for "取って")
  [/とって|撮って|採って|獲って|捕って/g, '取って'],
  [/とれ|撮れ/g, '取れ'],
  [/つかんで|捕んで/g, '掴んで'],
  [/ひろって/g, '拾って'],
  [/はなして/g, '離して'],
  [/おいて/g, '置いて'],
  [/おろして/g, '下ろして'],
  [/めのまえ|目のまえ/g, '目の前'],
  [/アソコ/g, 'あそこ'],
  [/ど(?=\b|$|回|曲|旋)/g, '度'],
]);

// Conversational fillers stripped after safety-stop check so "ちょっと待って" still triggers stop.
export const FILLER_PATTERNS = Object.freeze([
  /^(?:えーと|えっと|あのー|あの|そのー|うーん|ロボット(?:さん)?|ねえ|おい)[、,。.\s]*/g,
  /(?:お願い(?:します|いたします)?|してください|してくれ|ください|なさい|ね|よ)[。.!！?？]*$/g,
]);

export const STOP_PATTERNS = Object.freeze([
  /緊急停止|非常停止/,
  /ストップ/,
  /止まれ|止まって|止めて|停止/,
  /動くな|やめて|待って|ブレーキ|危ない|あぶない|ホールド/,
  /\b(?:stop|halt|abort|emergency)\b/i,
]);

export const WORK_ACTIONS = Object.freeze([
  {
    action: 'grasp',
    pattern: /取って|取れ|取る|掴んで|掴め|掴む|拾って|拾え|拾う|持って|持ち上げて|キャッチ|回収|確保|ピックアップ/,
  },
  { action: 'release', pattern: /離して|離せ|放して|手放して|リリース|開いて/ },
  { action: 'place', pattern: /置いて|置け|下ろして|降ろして/ },
]);

export const TARGET_REGIONS = Object.freeze([
  { region: 'there', pattern: /あそこ|向こう|あっち|そっち|あれ|奥の|遠くの|そこの/ },
  { region: 'front', pattern: /目の前|手前|近く|足元|正面|ここ|これ|前の/ },
  { region: 'left', pattern: /左側|左の|左にある|左の方/ },
  { region: 'right', pattern: /右側|右の|右にある|右の方/ },
]);

export const OBJECT_HINTS = Object.freeze([
  { label: 'bottle', pattern: /ペットボトル|ボトル|水筒/ },
  { label: 'box', pattern: /箱|ボックス|段ボール/ },
  { label: 'ball', pattern: /ボール|玉/ },
  { label: 'cup', pattern: /カップ|コップ|マグ/ },
  { label: 'can', pattern: /缶|カン/ },
]);

export const MOVE_DIRECTIONS = Object.freeze([
  { direction: 'turn_around', pattern: /半回転|後ろ向いて|後ろを向|反転|Uターン|ユーターン|180度/ },
  { direction: 'backward', pattern: /後ろ|後退|バック|下がって|下がれ|戻って|戻れ|手前に来/ },
  { direction: 'turn_left', pattern: /反時計回り|左旋回|左折|左に回|左に曲|左へ回|左へ曲|左向いて|左を向|左/ },
  { direction: 'turn_right', pattern: /時計回り|右旋回|右折|右に回|右に曲|右へ回|右へ曲|右向いて|右を向|右/ },
  { direction: 'forward', pattern: /前進|直進|真っ直ぐ|前|進んで|進め|行って|行け|奥に|フロント/ },
]);
