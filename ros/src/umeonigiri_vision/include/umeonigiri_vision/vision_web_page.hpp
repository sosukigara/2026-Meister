// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_VISION_WEB_PAGE_HPP_
#define MEISTER_VISION_VISION_WEB_PAGE_HPP_

namespace umeonigiri_vision {

// Single-page viewer for /detection_image. Kept as one blob so the node has no
// static file lookup at runtime (the page ships with the binary).
inline constexpr char kVisionWebPage[] = R"HTML(<!doctype html>
<html lang="ja">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>umeonigiri vision</title>
<style>
  :root { color-scheme: dark; --bg:#0f1113; --panel:#171a1d; --line:#2a2f34;
          --fg:#e8eaec; --dim:#8d959c; }
  * { box-sizing: border-box; }
  body { margin:0; background:var(--bg); color:var(--fg);
         font:14px/1.5 ui-sans-serif, system-ui, "Noto Sans JP", sans-serif; }
  main { max-width:1100px; margin:0 auto; padding:24px 20px 40px; }
  h1 { font-size:15px; font-weight:600; letter-spacing:.02em; margin:0 0 4px; }
  .sub { color:var(--dim); font-size:12px; margin-bottom:16px; }
  .stats { display:flex; gap:10px; flex-wrap:wrap; margin-bottom:14px; }
  .stat { background:var(--panel); border:1px solid var(--line); border-radius:8px;
          padding:8px 12px; min-width:110px; }
  .stat b { display:block; font-size:18px; font-variant-numeric:tabular-nums; }
  .stat span { color:var(--dim); font-size:11px; }
  .stage { background:var(--panel); border:1px solid var(--line);
           border-radius:10px; padding:8px; }
  img { display:block; width:100%; height:auto; border-radius:6px; }
  table { width:100%; border-collapse:collapse; margin-top:14px; }
  th, td { text-align:left; padding:6px 10px; border-bottom:1px solid var(--line);
           font-variant-numeric:tabular-nums; }
  th { color:var(--dim); font-weight:500; font-size:11px;
       text-transform:uppercase; letter-spacing:.04em; }
  .empty { color:var(--dim); padding:8px 10px; }
</style>
<main>
  <h1>画像認識 / vision — live</h1>
  <div class="sub">/camera/image_raw → YOLOv8n (ONNX) → /detection_image</div>
  <div class="stats">
    <div class="stat"><b id="rate">–</b><span>処理レート [Hz]</span></div>
    <div class="stat"><b id="lat">–</b><span>撮像→配信 [ms]</span></div>
    <div class="stat"><b id="count">–</b><span>検出数</span></div>
    <div class="stat"><b id="size">–</b><span>入力解像度</span></div>
  </div>
  <div class="stage"><img id="feed" alt="detection stream"></div>
  <table>
    <thead><tr><th>クラス</th><th>score</th><th>中心 x, y</th><th>サイズ w×h</th></tr></thead>
    <tbody id="rows"><tr><td colspan="4" class="empty">待機中…</td></tr></tbody>
  </table>
</main>
<script>
const img = document.getElementById('feed');
function escHtml(s) {
  return String(s).replace(/[&<>"']/g, c => (
    {'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}
let fails = 0;
function attach() { img.src = '/mjpeg?t=' + Date.now(); }
img.onerror = () => { fails++; setTimeout(attach, Math.min(1000 * fails, 5000)); };
attach();
let wasDown = false;
async function tick() {
  try {
    const s = await (await fetch('/stats', { cache: 'no-store' })).json();
    // The <img> stream dies with the server; reattach once it is back.
    if (wasDown) { wasDown = false; fails = 0; attach(); }
    document.getElementById('rate').textContent = s.rate.toFixed(1);
    document.getElementById('lat').textContent = s.latency_ms.toFixed(0);
    document.getElementById('count').textContent = s.detections.length;
    document.getElementById('size').textContent =
      s.size[0] ? s.size[0] + '×' + s.size[1] : '–';
    const body = document.getElementById('rows');
    if (!s.detections.length) {
      body.innerHTML = s.has_frame
        ? '<tr><td colspan="4" class="empty">検出なし</td></tr>'
        : '<tr><td colspan="4" class="empty">映像を待っています…</td></tr>';
    } else {
      body.innerHTML = s.detections.map(d =>
        `<tr><td>${escHtml(d.label)}</td><td>${Number(d.score).toFixed(2)}</td>` +
        `<td>${Number(d.cx)}, ${Number(d.cy)}</td><td>${Number(d.w)}×${Number(d.h)}</td></tr>`).join('');
    }
  } catch (e) { wasDown = true; /* keep polling while the server restarts */ }
  setTimeout(tick, 500);
}
tick();
</script>
</html>
)HTML";

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_VISION_WEB_PAGE_HPP_
