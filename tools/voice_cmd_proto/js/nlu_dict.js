export const KANJI_DIGITS = Object.freeze({
  〇: 0, 零: 0, 一: 1, 二: 2, 三: 3, 四: 4, 五: 5, 六: 6, 七: 7, 八: 8, 九: 9,
});

export const KANJI_SMALL_UNITS = Object.freeze({
  十: 10, 百: 100, 千: 1000,
});

// Ordered longest-first for greedy kana numeral parsing.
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
  // Unit misrecognitions (Vosk + Whisper Japanese quirks)
  [/名取る|目取る|面取る|メードル|メートール|メトル|メートる|メーター|メータ|めーとる|めとる/g, 'メートル'],
  [/センチメートル|センヂ|線地|戦地|専知|先知|産地|せんち/g, 'センチ'],
  [/ミリメートル|みりめーとる|見り|みり/g, 'ミリ'],

  // Stop misrecognitions
  [/すとっぷ|ストッブ|ストプ|ストブ|すトップ|ストッ(?![プ])/g, 'ストップ'],
  [/とまれ|泊まれ|留まれ/g, '止まれ'],
  [/とまって|泊まって|留まって/g, '止まって'],
  [/とめて|留めて/g, '止めて'],
  [/きんきゅうていし/g, '緊急停止'],
  [/ひじょうていし/g, '非常停止'],

  // Context-scoped motion homophones (avoid corrupting unrelated words)
  [/(前|後ろ|メートル|センチ|ちょっと|少し)(?:に|へ)?(?:住んで|済んで)/g, '$1に進んで'],
  [/(後ろ|センチ|メートル|ちょっと|少し)(?:に|へ)?探って/g, '$1に下がって'],
  [/全進|前身|ぜんしん|ゼンシン/g, '前進'],
  [/こうたい|コウタイ/g, '後退'],
  [/ちょくしん|チョクシン/g, '直進'],
  [/せんかい|センカイ/g, '旋回'],
  [/(右|左|みぎ|ひだり)(?:に|へ)?(?:前回|線回|千回)/g, '$1旋回'],
  [/すすんで|ススンデ/g, '進んで'],
  [/すすむ|ススム/g, '進む'],
  [/さがって|サガッテ/g, '下がって'],
  [/さがる|サガル/g, '下がる'],
  [/まがって|マガッテ/g, '曲がって'],
  [/まわって|マワッテ/g, '回って'],
  [/うしろ|ウシロ/g, '後ろ'],
  [/まえ|マエ/g, '前'],
  [/ひだり|ヒダリ/g, '左'],
  [/みぎ|ミギ/g, '右'],
  [/まっすぐ|マッスグ/g, '真っ直ぐ'],
  [/よこいどう|ヨコイドウ/g, '横移動'],

  // Grasp / work homophones
  [/とって|トッテ|撮って|採って|獲って|捕って/g, '取って'],
  [/とれ|トレ|撮れ/g, '取れ'],
  [/つかんで|ツカンデ|捕んで|掴んて/g, '掴んで'],
  [/ひろって|ヒロッテ/g, '拾って'],
  [/はなして|ハナシテ/g, '離して'],
  [/おいて|オイテ/g, '置いて'],
  [/おろして|オロシテ/g, '下ろして'],
  [/めのまえ|目のまえ/g, '目の前'],
  [/アソコ/g, 'あそこ'],
  [/ど(?=\b|$|回|曲|旋)/g, '度'],
  [/(?<=[0-9〇零一二三四五六七八九十百千])ド(?=\b|$|回|曲|旋)/g, '度'],
]);

export const FILLER_PATTERNS = Object.freeze([
  /^(?:えーと|えっと|あのー|あの|そのー|うーん|ロボット(?:さん)?|ねえ|おい|すみません|すいません)[、,。.\s]*/g,
  /(?:お願い(?:します|いたします)?|してください|してくれ|ください|なさい|ね|よ)[。.!！?？]*$/g,
]);

export const STOP_PATTERNS = Object.freeze([
  /緊急停止|非常停止/,
  /ストップ/,
  /止まれ|止まって|止めて|停止/,
  /動くな|やめて|待って|ブレーキ|危ない|あぶない|ホールド/,
  /キャンセル|取り消し|取り消して|中止/,
  /\b(?:stop|halt|abort|emergency|cancel)\b/i,
]);

// Negated action patterns that must NOT execute motion/work commands.
export const NEGATION_PATTERNS = Object.freeze([
  /(?:進ま|動か|曲がら|回ら|下がら|戻ら|行か|近づか|離れ|取ら|掴ま|拾わ|持た|置か|離さ|放さ|下ろさ|降ろさ)ないで/,
  /(?:進み|動き|曲がり|回り|下がり|戻り|行き|取り|掴み|拾い|持ち|置き|離し|放し|下ろし)たくない/,
  /(?:進む|動く|曲がる|回る|下がる|戻る|行く|取る|掴む|拾う|持つ|置く|離す|放す|下ろす)な(?:$|[\s。!！])/,
  /(?:じゃなく|ではなく)て(?:$|[\s。])/,
]);

export const WORK_ACTIONS = Object.freeze([
  {
    action: 'grasp',
    pattern: /取って|取れ|取る|掴んで|掴め|掴む|握って|拾って|拾え|拾う|持ってきて|持って|持ち上げて|キャッチ|回収|確保|ピックアップ|グリッパー閉じ|手(?:を)?閉じ/,
  },
  { action: 'release', pattern: /離して|離せ|放して|手放して|リリース|グリッパー開|手(?:を)?開|開いて/ },
  { action: 'place', pattern: /置いて|置け|下ろして|降ろして|セットして|片付けて|どかして/ },
]);

export const TARGET_REGIONS = Object.freeze([
  { region: 'there', pattern: /あそこ|向こう|あっち|そっち|あれ|奥の|遠くの|そこの/ },
  { region: 'front', pattern: /目の前|手前|近く|足元|正面|ここ|これ|前の/ },
  { region: 'left', pattern: /左側|左の|左にある|左の方/ },
  { region: 'right', pattern: /右側|右の|右にある|右の方/ },
]);

export const TARGET_COLORS = Object.freeze([
  { color: 'red', pattern: /赤い|赤色|赤の|レッド/ },
  { color: 'blue', pattern: /青い|青色|青の|ブルー/ },
  { color: 'green', pattern: /緑の|緑色|みどり|グリーン/ },
  { color: 'yellow', pattern: /黄色い|黄色の|黄色|イエロー/ },
  { color: 'orange', pattern: /オレンジ|橙/ },
  { color: 'white', pattern: /白い|白色|白の|ホワイト/ },
  { color: 'black', pattern: /黒い|黒色|黒の|ブラック/ },
]);

export const OBJECT_HINTS = Object.freeze([
  { label: 'bottle', pattern: /ペットボトル|ボトル|水筒/ },
  { label: 'box', pattern: /箱|ボックス|段ボール/ },
  { label: 'ball', pattern: /ボール|玉/ },
  { label: 'cup', pattern: /カップ|コップ|マグ/ },
  { label: 'can', pattern: /缶|カン/ },
  { label: 'tool', pattern: /ドライバー|レンチ|ペンチ|工具/ },
  { label: 'block', pattern: /ブロック|積み木|キューブ/ },
]);

export const SPEED_HINTS = Object.freeze([
  { speed: 'slow', pattern: /ゆっくり|慎重に|そっと|低速|遅く/ },
  { speed: 'fast', pattern: /速く|早く|急いで|高速|素早く/ },
]);

export const MOVE_DIRECTIONS = Object.freeze([
  { direction: 'turn_around', pattern: /半回転|真後ろ|後ろ向いて|後ろを向|反転|Uターン|ユーターン|180度|逆(?:を)?向|反対(?:を)?向/ },
  { direction: 'strafe_left', pattern: /左.*(?:横移動|スライド|カニ歩き|平行移動|寄って|寄せ|避けて|ずれて)|(?:横移動|スライド|カニ歩き|平行移動|避けて|ずれて).*左/ },
  { direction: 'strafe_right', pattern: /右.*(?:横移動|スライド|カニ歩き|平行移動|寄って|寄せ|避けて|ずれて)|(?:横移動|スライド|カニ歩き|平行移動|避けて|ずれて).*右/ },
  { direction: 'backward', pattern: /後ろ|後退|バック|下がって|下がれ|戻って|戻れ|手前に来|こっち(?:に|へ)?来|離れて/ },
  { direction: 'turn_left', pattern: /反時計回り|左旋回|左折|左に回|左に曲|左へ回|左へ曲|左向いて|左を向|左(?:を)?見て|左/ },
  { direction: 'turn_right', pattern: /時計回り|右旋回|右折|右に回|右に曲|右へ回|右へ曲|右向いて|右を向|右(?:を)?見て|右/ },
  { direction: 'forward', pattern: /前進|直進|真っ直ぐ|前|進んで|進め|行って|行け|奥に|フロント|近づいて|そっち(?:に|へ)?行/ },
]);

// Phonetic hiragana keywords used only as bounded-edit-distance fallback when exact regex fails.
export const FUZZY_KEYWORDS = Object.freeze([
  { kana: 'すとっぷ', replace: 'ストップ', maxDist: 1 },
  { kana: 'きんきゅうていし', replace: '緊急停止', maxDist: 2 },
  { kana: 'めーとる', replace: 'メートル', maxDist: 1 },
  { kana: 'せんち', replace: 'センチ', maxDist: 1 },
  { kana: 'ぜんしん', replace: '前進', maxDist: 1 },
  { kana: 'こうたい', replace: '後退', maxDist: 1 },
  { kana: 'すすんで', replace: '進んで', maxDist: 1 },
  { kana: 'さがって', replace: '下がって', maxDist: 1 },
  { kana: 'まがって', replace: '曲がって', maxDist: 1 },
  { kana: 'まわって', replace: '回って', maxDist: 1 },
  { kana: 'つかんで', replace: '掴んで', maxDist: 1 },
  { kana: 'はなして', replace: '離して', maxDist: 1 },
  { kana: 'おろして', replace: '下ろして', maxDist: 1 },
]);
