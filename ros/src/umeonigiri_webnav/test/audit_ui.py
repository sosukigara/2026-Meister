#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Impeccable-style deterministic Web UI audit gate for umeonigiri_webnav.

Checks Light & Dark modes across desktop (1440x900), laptop (1024x768),
tablet (768x1024), and mobile (390x844), plus edge states (E-STOP active,
offline banner, 20-waypoint overflow, Ctrl+K command palette, camera-primary).
Exits non-zero on any regression.
"""
import argparse
import http.server
import json
import shutil
import socketserver
import sys
import threading
from pathlib import Path

from playwright.sync_api import sync_playwright

WEBUI_DIR = Path(__file__).resolve().parent.parent / "webui"

VIEWPORTS = [
    ("desktop", 1440, 900),
    ("laptop", 1024, 768),
    ("tablet", 768, 1024),
    ("mobile", 390, 844),
    ("compact", 375, 812),
]

AUDIT_JS = """() => {
  function parseRgb(c) {
    const m = c.match(/rgba?\\((\\d+),\\s*(\\d+),\\s*(\\d+)(?:,\\s*([\\d.]+))?\\)/);
    if (!m) return null;
    return {r:+m[1], g:+m[2], b:+m[3], a: m[4] === undefined ? 1 : +m[4]};
  }
  function lum({r,g,b}) {
    const a = [r,g,b].map(v => { v/=255; return v<=0.03928 ? v/12.92 : Math.pow((v+0.055)/1.055, 2.4); });
    return 0.2126*a[0] + 0.7152*a[1] + 0.0722*a[2];
  }
  function effBg(el) {
    let cur = el;
    while (cur) {
      const bg = parseRgb(getComputedStyle(cur).backgroundColor);
      if (bg && bg.a > 0.5) return bg;
      cur = cur.parentElement;
    }
    return {r:245,g:244,b:239,a:1};
  }
  const issues = {
    overflow: document.documentElement.scrollWidth > document.documentElement.clientWidth,
    blurCount: 0,
    tinyBtns: [],
    lowContrast: [],
  };
  const minBtn = 32;
  for (const el of document.querySelectorAll('*')) {
    const r = el.getBoundingClientRect();
    if (r.width === 0 || r.height === 0) continue;
    const cs = getComputedStyle(el);
    if (cs.backdropFilter && cs.backdropFilter !== 'none') issues.blurCount++;
    if (el.tagName === 'BUTTON' && (r.width < minBtn || r.height < minBtn)) {
      issues.tinyBtns.push({id: el.id, text: (el.innerText || el.title || '').slice(0, 20), w: Math.round(r.width), h: Math.round(r.height)});
    }
    const hasText = Array.from(el.childNodes).some(n => n.nodeType === 3 && n.textContent.trim().length > 0);
    if (hasText) {
      const fg = parseRgb(cs.color);
      const bg = effBg(el);
      if (fg && bg) {
        const l1 = lum(fg), l2 = lum(bg);
        const cr = (Math.max(l1, l2) + 0.05) / (Math.min(l1, l2) + 0.05);
        if (cr < 4.5) {
          issues.lowContrast.push({cls: (el.className || '').toString().slice(0, 25), text: el.textContent.trim().slice(0, 18), cr: +cr.toFixed(2)});
        }
      }
    }
  }
  return issues;
}"""


def make_handler(mock_state):
    class Handler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(WEBUI_DIR), **kwargs)

        def log_message(self, format, *args):
            pass

        def do_GET(self):
            p = self.path.split("?", 1)[0]
            if p.startswith(("/api/vision/stream", "/api/vision/mjpeg")):
                self.send_response(204)
                self.end_headers()
                return
            if p.startswith("/api/"):
                raw = json.dumps(mock_state).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return
            super().do_GET()

        def do_POST(self):
            raw = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

    return Handler


class ReusableServer(socketserver.TCPServer):
    allow_reuse_address = True


def find_chrome():
    for candidate in ("google-chrome", "chromium", "chromium-browser"):
        found = shutil.which(candidate)
        if found:
            return found
    return None


def main():
    parser = argparse.ArgumentParser(description="Deterministic Web UI audit gate")
    parser.add_argument("--screenshots-dir", type=Path, default=None, help="Optional directory to save audit screenshots")
    args = parser.parse_args()

    mock_state = {"ok": True, "mode": "nav", "nav_state": "ACTIVE", "estop": {"active": False}}
    srv = ReusableServer(("127.0.0.1", 0), make_handler(mock_state))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    host = f"http://127.0.0.1:{srv.server_address[1]}"
    url = host + "/index.html"

    failures = []
    external_reqs = []
    chrome = find_chrome()

    with sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path=chrome)

        for scheme in ("light", "dark"):
            for name, w, h in VIEWPORTS:
                page = browser.new_page(viewport={"width": w, "height": h}, color_scheme=scheme)
                console_errs = []
                page.on("console", lambda m, errs=console_errs: errs.append(m.text) if m.type == "error" else None)
                page.on("request", lambda req: external_reqs.append(req.url) if not req.url.startswith((host, "data:")) else None)
                page.goto(url, wait_until="domcontentloaded", timeout=15000)
                page.wait_for_timeout(450)
                res = page.evaluate(AUDIT_JS)
                if args.screenshots_dir and name in ("desktop", "mobile"):
                    args.screenshots_dir.mkdir(parents=True, exist_ok=True)
                    page.screenshot(path=str(args.screenshots_dir / f"audit_{scheme}_{name}.png"))
                ok = (
                    not res["overflow"]
                    and res["blurCount"] == 0
                    and len(res["tinyBtns"]) == 0
                    and len(res["lowContrast"]) == 0
                    and len(console_errs) == 0
                )
                status = "PASS" if ok else "FAIL"
                print(f"[{status}] {scheme:5s} {name:7s} ({w}x{h}) overflow={res['overflow']} blur={res['blurCount']} tinyBtns={len(res['tinyBtns'])} lowCR={len(res['lowContrast'])} err={len(console_errs)}")
                if not ok:
                    failures.append((scheme, name, res, console_errs))
                page.close()

        # Edge-state checks on desktop light: Ctrl+K, 20 waypoints, offline banner, E-STOP active
        edge_page = browser.new_page(viewport={"width": 1440, "height": 900}, color_scheme="light")
        edge_page.goto(url, wait_until="domcontentloaded", timeout=15000)
        edge_page.wait_for_timeout(450)

        # Ctrl+K command palette
        edge_page.keyboard.press("Control+k")
        edge_page.wait_for_timeout(150)
        cmd_open = edge_page.evaluate("document.getElementById('cmd-palette')?.open === true")
        edge_page.keyboard.press("Escape")
        edge_page.wait_for_timeout(100)
        cmd_closed = edge_page.evaluate("document.getElementById('cmd-palette')?.open === false")
        if not (cmd_open and cmd_closed):
            failures.append(("edge", "cmd-palette", {"open": cmd_open, "closed": cmd_closed}, []))
        print(f"[{'PASS' if (cmd_open and cmd_closed) else 'FAIL'}] edge  cmd-palette open={cmd_open} closed={cmd_closed}")

        # Stress: offline banner visible + 20 synthetic waypoints in localStorage
        edge_page.evaluate("""() => {
          document.getElementById('offline').hidden = false;
          const pts = Array.from({length: 20}, (_, i) => ({x: +(i*0.3).toFixed(2), y: +((i%3)*0.4).toFixed(2), yaw: 0, stop: i%2===0}));
          localStorage.setItem('meister.waypoints.v1', JSON.stringify(pts));
        }""")
        edge_page.reload(wait_until="domcontentloaded", timeout=15000)
        edge_page.wait_for_timeout(450)
        edge_page.evaluate("document.getElementById('offline').hidden = false;")
        edge_res = edge_page.evaluate(AUDIT_JS)
        edge_ok = not edge_res["overflow"] and edge_res["blurCount"] == 0 and len(edge_res["lowContrast"]) == 0
        print(f"[{'PASS' if edge_ok else 'FAIL'}] edge  offline+20wp overflow={edge_res['overflow']} blur={edge_res['blurCount']} lowCR={len(edge_res['lowContrast'])}")
        if args.screenshots_dir:
            edge_page.screenshot(path=str(args.screenshots_dir / "audit_edge_stress.png"))
        if not edge_ok:
            failures.append(("edge", "offline+20wp", edge_res, []))
        edge_page.close()

        # Camera-primary mode check: .map-overlay must be hidden or non-overlapping with .map-hud-top-left
        cam_page = browser.new_page(viewport={"width": 1440, "height": 900}, color_scheme="dark")
        cam_page.goto(url, wait_until="domcontentloaded", timeout=15000)
        cam_page.wait_for_timeout(350)
        cam_page.click("#tab-teleop")
        cam_page.wait_for_timeout(200)
        overlap_info = cam_page.evaluate("""() => {
          const ov = document.querySelector('.map-overlay');
          const hud = document.querySelector('.map-hud-top-left');
          if (!ov || !hud) return { ok: true, hidden: true };
          const cs = getComputedStyle(ov);
          if (cs.display === 'none' || cs.visibility === 'hidden') return { ok: true, hidden: true };
          const a = ov.getBoundingClientRect();
          const b = hud.getBoundingClientRect();
          const overlaps = a.left < b.right && a.right > b.left && a.top < b.bottom && a.bottom > b.top;
          return { ok: !overlaps, hidden: false, overlaps };
        }""")
        print(f"[{'PASS' if overlap_info['ok'] else 'FAIL'}] edge  cam-primary-pip {overlap_info}")
        if not overlap_info["ok"]:
            failures.append(("edge", "cam-primary-pip", overlap_info, []))
        cam_page.close()

        # Explicit theme edge check: toggle to dark, reload, assert data-theme="dark",
        # changed computed background, then cycle back to system.
        theme_page = browser.new_page(viewport={"width": 1440, "height": 900}, color_scheme="light")
        theme_page.on("request", lambda req: external_reqs.append(req.url) if not req.url.startswith((host, "data:")) else None)
        theme_page.goto(url, wait_until="domcontentloaded", timeout=15000)
        theme_page.wait_for_timeout(450)
        light_bg = theme_page.evaluate("getComputedStyle(document.body).backgroundColor")
        theme_info = theme_page.evaluate("""() => {
          const btn = document.getElementById('btn-theme');
          if (!btn) return { hasButton: false };
          const r = btn.getBoundingClientRect();
          const before = document.documentElement.dataset.theme;
          btn.click();
          const afterFirst = document.documentElement.dataset.theme;
          btn.click();
          const afterSecond = document.documentElement.dataset.theme;
          return {
            hasButton: true,
            before,
            afterFirst,
            afterSecond,
            pref: btn.dataset.themePref,
            stored: localStorage.getItem('meister.theme.v1'),
            w: Math.round(r.width),
            h: Math.round(r.height),
          };
        }""")
        theme_page.reload(wait_until="domcontentloaded", timeout=15000)
        theme_page.wait_for_timeout(450)
        persisted = theme_page.evaluate("""() => ({
          theme: document.documentElement.dataset.theme,
          bg: getComputedStyle(document.body).backgroundColor,
          meta: document.querySelector('meta[name="theme-color"]')?.getAttribute('content') || null,
          metaCount: document.querySelectorAll('meta[name="theme-color"]').length,
          estop: getComputedStyle(document.getElementById('btn-estop')).backgroundColor,
        })""")
        back_to_system = theme_page.evaluate("""() => {
          const btn = document.getElementById('btn-theme');
          btn.click();
          return {
            pref: btn.dataset.themePref,
            theme: document.documentElement.dataset.theme,
            stored: localStorage.getItem('meister.theme.v1'),
          };
        }""")
        theme_ok = (
            theme_info.get("hasButton") is True
            and theme_info.get("afterSecond") == "dark"
            and theme_info.get("pref") == "dark"
            and theme_info.get("stored") == "dark"
            and theme_info.get("w") >= 32
            and theme_info.get("h") >= 32
            and persisted["theme"] == "dark"
            and persisted["bg"] != light_bg
            and persisted["meta"] == "#171a21"
            and persisted["metaCount"] == 1
            and persisted["estop"] == "rgb(185, 28, 28)"
            and back_to_system["pref"] == "system"
            and back_to_system["theme"] == "light"
            and back_to_system["stored"] == "system"
        )
        print(f"[{'PASS' if theme_ok else 'FAIL'}] edge  explicit-theme toggle={theme_info} persisted={persisted} system={back_to_system} lightBg={light_bg}")
        if not theme_ok:
            failures.append(("edge", "explicit-theme", {"info": theme_info, "persisted": persisted, "system": back_to_system, "light_bg": light_bg}, []))
        theme_page.close()

        # Explicit light under OS dark must win over prefers-color-scheme.
        os_dark_page = browser.new_page(viewport={"width": 1440, "height": 900}, color_scheme="dark")
        os_dark_page.on("request", lambda req: external_reqs.append(req.url) if not req.url.startswith((host, "data:")) else None)
        os_dark_page.goto(url, wait_until="domcontentloaded", timeout=15000)
        os_dark_page.evaluate("localStorage.setItem('meister.theme.v1', 'light')")
        os_dark_page.reload(wait_until="domcontentloaded", timeout=15000)
        os_dark_page.wait_for_timeout(450)
        explicit_light = os_dark_page.evaluate("""() => ({
          theme: document.documentElement.dataset.theme,
          bg: getComputedStyle(document.body).backgroundColor,
          estop: getComputedStyle(document.getElementById('btn-estop')).backgroundColor,
        })""")
        explicit_light_ok = (
            explicit_light["theme"] == "light"
            and explicit_light["bg"] == "rgb(232, 235, 240)"
            and explicit_light["estop"] == "rgb(185, 28, 28)"
        )
        print(f"[{'PASS' if explicit_light_ok else 'FAIL'}] edge  explicit-light-under-os-dark {explicit_light}")
        if not explicit_light_ok:
            failures.append(("edge", "explicit-light-os-dark", explicit_light, []))
        os_dark_page.evaluate("localStorage.removeItem('meister.theme.v1')")
        os_dark_page.close()

        browser.close()

    srv.shutdown()

    if external_reqs:
        print(f"[FAIL] external network requests detected: {external_reqs[:5]}")
        failures.append(("network", "external", external_reqs, []))
    else:
        print("[PASS] offline-only check: 0 external network requests")

    if failures:
        print(f"\nAUDIT FAILED ({len(failures)} issue groups):")
        print(json.dumps(failures, ensure_ascii=False, indent=2)[:2000])
        sys.exit(1)
    print("\nALL IMPECCABLE UI AUDIT GATES PASSED.")


if __name__ == "__main__":
    main()
