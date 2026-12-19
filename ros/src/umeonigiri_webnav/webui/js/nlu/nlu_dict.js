// Japanese numeral tables, ASR typo fixes, synonym rules, and slot/intent dictionaries.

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
  ['ご', 5], ['よん', 4], ['し', 4], ['さん', 3], ['にっ', 2], ['に', 2],
  ['いち', 1], ['いっ', 1], ['ひと', 1], ['ぜろ', 0], ['ゼロ', 0], ['れい', 0],
]);

// Order matters: longer and context-specific misrecognitions run before shorter rules.
export const ASR_REPLACEMENTS = Object.freeze([
  // Unit misrecognitions (Web Speech API / Whisper Japanese quirks)
  [/位置(?:メートル|m(?![a-z]))/gi, '1メートル'],
  [/名取る|目取る|面取る|メードル|メートール|メトル|メートる|メーター|メータ|めーとる|めとる/g, 'メートル'],
  [/センチメートル|センヂ|線地|戦地|専知|先知|産地|せんち/g, 'センチ'],
  [/ミリメートル|みりめーとる|見り|みり/g, 'ミリ'],
  [/びょう|ビョウ/g, '秒'],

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
  [/(右|左|みぎ|ひだり)(?:に|へ)?(?:前回|線回|千回|繊細)/g, '$1旋回'],
  [/バッグ(?:して|しろ|する|お願い)/g, 'バック$1'],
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
  [/ゆーたーん|ユーターン|Uターン|uターン/g, 'Uターン'],
  [/ななめ|ナナメ/g, '斜め'],
  [/すたーと|スタート/g, 'スタート'],
  [/ほーむ|ホーム/g, 'ホーム'],
  [/げんてん|原点/g, '原点'],
  [/もくてきち/g, '目的地'],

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

// Canonical synonym compression applied before semantic/linear scoring so zero-overlap
// paraphrases map onto shared features on both Python trainer and mobile JS runtime.
export const SYNONYM_CANONICAL_RULES = Object.freeze([
  [/リバース|バック|後ずさり|引き返|後進|後ろに引/g, '後退'],
  [/ユーターン|Uターン|半回転|真後ろ|逆向き|反対向き|180度|反転|くるっと回/g, '半回転'],
  [/カニ歩き|スライド|平行移動|横ずらし|よこずらし|横にずれ|横に避/g, '横移動'],
  [/スタート地点|初期位置|最初の場所|元の場所|ホームポジション|ホーム|ベース/g, '原点'],
  [/じわっと|そっと|慎重に|低速|ゆっくりめ|微速|遅く/g, 'ゆっくり'],
  [/全速|ダッシュ|素早く|急いで|高速|早めに|速く/g, '速く'],
  [/もう一度|もう1回|もう一回|繰り返して|リピート|同じこと/g, 'もう一回'],
  [/さっきの逆|元に戻して|やり直して|アンドゥ|今の逆/g, 'さっきの逆'],
  [/キープ|ポーズ|待機/g, '待機'],
]);

export const FILLER_PATTERNS = Object.freeze([
  /^(?:えーと|えっと|あのー|あの|そのー|うーん|えー|まあ|ロボット(?:さん)?|マイスター|ねえ|おい|すみません|すいません|ちょっと聞いて)[、,。.\s]*/g,
  /(?:お願い(?:します|いたします|ね)?|してください|してくれ|ください|なさい|ちょうだい|てみて|みて|ね|よ)[。.!！?？]*$/g,
]);

// Explicit timed wait (e.g. "3秒待って") must be checked BEFORE STOP_PATTERNS.
export const TIMED_WAIT_PATTERN =
  /(?:\d+(?:\.\d+)?|[〇零一二三四五六七八九十百]+|少し|ちょっと|しばらく)\s*(?:秒|びょう|分|s(?:ec)?)\s*(?:ほど|くらい|ぐらい|間)?\s*(?:待って|待て|待機|止まって|停止|キープ|ホールド)/i;

export const EXPLICIT_WAIT_PATTERN =
  /(?:待機(?:して|しろ)?|少し待ってて|ちょっと待ってて|一時待機|ポーズ(?:して)?)/;

export const STOP_PATTERNS = Object.freeze([
  /緊急停止|非常停止/,
  /ストップ/,
  /止まれ|止まって|止めて|停止/,
  /動くな|やめて|待って|ブレーキ|危ない|あぶない|ホールド|ストップして/,
  /キャンセル|取り消し|取り消して|中止|中断/,
  /\b(?:stop|halt|abort|emergency|cancel|freeze)\b/i,
]);

// Negated action patterns that must NOT execute motion/work commands.
export const NEGATION_PATTERNS = Object.freeze([
  /(?:進ま|動か|曲がら|回ら|下がら|戻ら|行か|近づか|離れ|取ら|掴ま|拾わ|持た|置か|離さ|放さ|下ろさ|降ろさ|寄ら|避け)ないで/,
  /(?:前進|後退|直進|旋回|横移動|スライド|バック|リバース|Uターン|半回転|移動|回収|確保|キャッチ|リリース|開放|セット)しないで/,
  /(?:前進|後退|直進|旋回|横移動|スライド|バック|リバース|Uターン|半回転|移動|回収|確保|キャッチ|リリース|開放|セット)するな(?:$|[\s。!！])/,
  /(?:進み|動き|曲がり|回り|下がり|戻り|行き|取り|掴み|拾い|持ち|置き|離し|放し|下ろし)たくない/,
  /(?:進む|動く|曲がる|回る|下がる|戻る|行く|取る|掴む|拾う|持つ|置く|離す|放す|下ろす)な(?:$|[\s。!！])/,
  /(?:しては|しちゃ|やったら)(?:ダメ|だめ|いけない|いかん)/,
  /(?:じゃなく|ではなく)て(?:$|[\s。])/,
]);

export const HISTORY_PATTERNS = Object.freeze([
  { action: 'undo', pattern: /さっきの逆|今の逆|元に戻して|前の逆|逆に戻|アンドゥ|undo|やり直して/i },
  { action: 'repeat', pattern: /もう一回|もう1回|もう一度|もう1度|同じこと|同じ動き|繰り返して|リピート|repeat|もう一丁/i },
  { action: 'more', pattern: /^(?:もう少し|もうちょっと|もうちょい|もうすこし|もっと|さらに|もう一歩|あと少し|あとちょっと)$/ },
]);

export const WAYPOINT_NAV_PATTERNS = Object.freeze([
  { kind: 'origin', pattern: /(?:原点|スタート(?:地点|位置)?|ホーム(?:ポジション)?|初期位置|最初の(?:場所|位置|地点)|ベース)(?:に|へ|まで)?(?:戻|帰|行|移動|向か)/ },
  { kind: 'origin', pattern: /^(?:原点|スタート地点|ホーム|帰還|帰宅)$/ },
  { kind: 'indexed', pattern: /(?:目的地|ポイント|地点|ウェイポイント|waypoint)\s*([0-9〇零一二三四五六七八九十]+)|([0-9〇零一二三四五六七八九十]+)\s*(?:番目|番)(?:の(?:目的地|地点|ポイント))?(?:に|へ|まで)?(?:行|移動|向か|戻)/i },
  { kind: 'last', pattern: /(?:最後|最終)(?:の)?(?:目的地|地点|ポイント)(?:に|へ|まで)?(?:行|移動|向か)/ },
  { kind: 'first', pattern: /(?:最初|1つ目|一つ目)(?:の)?(?:目的地|地点|ポイント)(?:に|へ|まで)?(?:行|移動|向か)/ },
]);

export const WORK_ACTIONS = Object.freeze([
  {
    action: 'grasp',
    pattern: /取って|取れ|取る|掴んで|掴め|掴む|握って|拾って|拾え|拾う|持ってきて|持って|持ち上げて|キャッチ|回収|確保|ピックアップ|グリッパー閉じ|手(?:を)?閉じ|つまんで|つかまえ/,
  },
  { action: 'release', pattern: /離して|離せ|放して|手放して|リリース|グリッパー開|手(?:を)?開|開いて/ },
  { action: 'place', pattern: /置いて|置け|下ろして|降ろして|セットして|片付けて|どかして|降ろし|おいて/ },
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
  { speed: 'slow', pattern: /ゆっくり|慎重に|そっと|低速|遅く|じわっと|微速|丁寧/ },
  { speed: 'fast', pattern: /速く|早く|急いで|高速|素早く|全速|ダッシュ|サッと/ },
]);

// Ordered most-specific first (diagonals, clock-face, full spin, turn-around, strafe, cardinal).
export const MOVE_DIRECTIONS = Object.freeze([
  { direction: 'diag_front_left', pattern: /(?:斜め左前|左斜め前|左前(?:に|へ)|北西)/ },
  { direction: 'diag_front_right', pattern: /(?:斜め右前|右斜め前|右前(?:に|へ)|北東)/ },
  { direction: 'diag_back_left', pattern: /(?:斜め左後ろ|左斜め後ろ|左後ろ(?:に|へ)|南西)/ },
  { direction: 'diag_back_right', pattern: /(?:斜め右後ろ|右斜め後ろ|右後ろ(?:に|へ)|南東)/ },
  { direction: 'spin_left', pattern: /左(?:に|へ)?(?:一回転|1回転|360度|ぐるっと回|一周)|反時計回り.*(?:一回転|1回転|360度)/ },
  { direction: 'spin_right', pattern: /右(?:に|へ)?(?:一回転|1回転|360度|ぐるっと回|一周)|時計回り.*(?:一回転|1回転|360度)|(?:一回転|1回転|ぐるっと回|一周回)/ },
  { direction: 'turn_around', pattern: /半回転|真後ろ|後ろ向いて|後ろを向|反転|Uターン|180度|逆(?:を)?向|反対(?:を)?向|6時の方向|振り返っ|振り向い/ },
  { direction: 'strafe_left', pattern: /左.*(?:横移動|スライド|カニ歩き|平行移動|寄って|寄せ|避けて|ずれて|かわして)|(?:横移動|スライド|カニ歩き|平行移動|避けて|ずれて|かわして).*左/ },
  { direction: 'strafe_right', pattern: /右.*(?:横移動|スライド|カニ歩き|平行移動|寄って|寄せ|避けて|ずれて|かわして)|(?:横移動|スライド|カニ歩き|平行移動|避けて|ずれて|かわして).*右/ },
  { direction: 'backward', pattern: /(?:^後ろ(?:に|へ)?$|後ろ(?:に|へ)(?:進|動|下|戻|寄|ず|避)|後退|バック|リバース|下がって|下がれ|下がる|戻って|戻れ|手前に来|こっち(?:に|へ)?来|離れて|後ずさり|引いて|引き返)/ },
  { direction: 'turn_left', pattern: /反時計回り|左旋回|左折|左に回|左に曲|左へ回|左へ曲|左向いて|左を向|左(?:を)?見て|左(?:に|へ)?振|9時の方向|^(?:左|左に|左へ)$/ },
  { direction: 'turn_right', pattern: /時計回り|右旋回|右折|右に回|右に曲|右へ回|右へ曲|右向いて|右を向|右(?:を)?見て|右(?:に|へ)?振|3時の方向|^(?:右|右に|右へ)$/ },
  { direction: 'forward', pattern: /(?:前進|直進|真っ直ぐ|^(?:前|前に|前へ)$|前(?:に|へ)(?:進|動|行|出|詰)|進んで|進め|進む|行って|行け|奥に|フロント|近づいて|そっち(?:に|へ)?行|12時の方向|詰めて|出てきて|前に出|突き進)/ },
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
  { kana: 'ゆーたーん', replace: 'Uターン', maxDist: 1 },
  { kana: 'げんてん', replace: '原点', maxDist: 1 },
]);
