// SPDX-License-Identifier: MIT

import { meters } from './format.js';
import { isDarkTheme } from './theme.js';

const DRAG_THRESHOLD_PX = 6;
const TRAIL_MAX_POINTS = 450;
const TRAIL_MIN_SPACING = 0.05; // meters
const ZOOM_MIN = 0.15;
const ZOOM_MAX = 16;
const MARKER_RADIUS = 9;
const MARKER_HIT_RADIUS = 14;
const KEY_PAN_STEP = 44;
const SCALE_CHOICES = [0.25, 0.5, 1, 2, 5, 10, 20, 50];
const ROBOT_SMOOTH_TAU_S = 0.12;
const ROBOT_SNAP_DIST_M = 2.0;
const ROBOT_PREDICT_MAX_S = 0.25;
const ROBOT_EPS_DIST_M = 0.0005;
const ROBOT_EPS_YAW_RAD = 0.001;

function shortestAngleDiff(from, to) {
  return Math.atan2(Math.sin(to - from), Math.cos(to - from));
}

export function createMapView({
  canvas,
  stage,
  onPlace,
  onPose,
  onSelectWaypoint,
  onNotice,
  onCursor,
  onZoom,
  onScale,
  onFollowChange,
  onDisplayPose,
  isArrowKeyBlocked,
}) {
  const ctx = canvas.getContext('2d');
  const readPalette = () => {
    const rootStyle = getComputedStyle(document.documentElement);
    const token = (name) => rootStyle.getPropertyValue(name).trim();
    return {
      accent: token('--accent') || '#0a84ff',
      accentStrong: token('--accent-strong') || '#409cff',
      cyan: token('--cyan') || '#64d2ff',
      green: token('--green') || '#30d158',
      amber: token('--amber') || '#ff9f0a',
      red: token('--red') || '#ff453a',
      ink: token('--ink') || '#f5f5f7',
      surface: token('--surface') || '#1c1c1e',
      bg: token('--bg') || '#000000',
      monoFont: token('--font-mono') || 'ui-monospace, "SF Mono", Menlo, monospace',
    };
  };
  let palette = readPalette();
  const colorSchemeMql =
    typeof window !== 'undefined' && typeof window.matchMedia === 'function'
      ? window.matchMedia('(prefers-color-scheme: light)')
      : null;
  // Explicit `data-theme` (theme.js) wins over the OS scheme; falls back to
  // prefers-color-scheme when no explicit preference is applied yet.
  const isLightTheme = () => {
    const explicit = typeof document !== 'undefined' && document.documentElement?.dataset
      ? document.documentElement.dataset.theme
      : undefined;
    if (explicit === 'light' || explicit === 'dark') { return explicit === 'light'; }
    return !isDarkTheme();
  };

  // Precomputed 256-entry packed ABGR LUT (little-endian) for zero-float map retheming.
  const rethemeLut = new Uint32Array(256);
  function rebuildRethemeLut() {
    const light = isLightTheme();
    for (let g = 0; g < 256; g += 1) {
      let r;
      let gr;
      let b;
      if (g >= 198 && g <= 212) {
        // Unknown space: industrial achromatic neutral (#e6e6e2 light / #1c1c1a dark).
        r = light ? 230 : 28;
        gr = light ? 230 : 28;
        b = light ? 226 : 26;
      } else {
        const t = g / 255;
        if (light) {
          // Wall (#141413) -> Free (#ffffff)
          r = Math.round(20 + (255 - 20) * t);
          gr = Math.round(20 + (255 - 20) * t);
          b = Math.round(19 + (255 - 19) * t);
        } else {
          // Wall (#f0f0ee) -> Free (#111110)
          r = Math.round(240 + (17 - 240) * t);
          gr = Math.round(240 + (17 - 240) * t);
          b = Math.round(238 + (16 - 238) * t);
        }
      }
      rethemeLut[g] = (255 << 24) | (b << 16) | (gr << 8) | r;
    }
  }
  rebuildRethemeLut();

  let rawGrayMap = null; // { width, height, gray: Uint8Array }

  function renderLutToCanvas(gray, w, h) {
    const off = document.createElement('canvas');
    off.width = w;
    off.height = h;
    const octx = off.getContext('2d', { willReadFrequently: true });
    const imgData = octx.createImageData(w, h);
    const pixels = new Uint32Array(imgData.data.buffer);
    for (let i = 0; i < gray.length; i += 1) {
      pixels[i] = rethemeLut[gray[i]];
    }
    octx.putImageData(imgData, 0, 0);
    return off;
  }

  // Remap ROS grayscale OccupancyGrid (unknown=205, free=255, wall=0) to Apple HIG
  // light/dark map tones once per ETag update so runtime canvas draws stay zero-overhead.
  function rethemeMapImage(source) {
    const w = source.width || source.naturalWidth;
    const h = source.height || source.naturalHeight;
    if (!w || !h) { return source; }
    const off = document.createElement('canvas');
    off.width = w;
    off.height = h;
    const octx = off.getContext('2d', { willReadFrequently: true });
    octx.drawImage(source, 0, 0);
    const imgData = octx.getImageData(0, 0, w, h);
    const pixels = new Uint32Array(imgData.data.buffer);
    const gray = new Uint8Array(pixels.length);
    for (let i = 0; i < pixels.length; i += 1) {
      const v = pixels[i] & 0xff;
      gray[i] = v;
      pixels[i] = rethemeLut[v];
    }
    rawGrayMap = { width: w, height: h, gray };
    octx.putImageData(imgData, 0, 0);
    return off;
  }
  const labelFont = (size) => `500 ${size}px ${palette.monoFont}`;

  const onAppearanceChange = () => {
    palette = readPalette();
    rebuildRethemeLut();
    if (rawGrayMap) {
      image = renderLutToCanvas(rawGrayMap.gray, rawGrayMap.width, rawGrayMap.height);
    }
    requestDraw();
  };
  if (colorSchemeMql && typeof colorSchemeMql.addEventListener === 'function') {
    colorSchemeMql.addEventListener('change', onAppearanceChange);
  }
  if (typeof window !== 'undefined' && typeof window.addEventListener === 'function') {
    window.addEventListener('meister:themechange', onAppearanceChange);
  }

  let meta = null; // {resolution, origin:{x,y}, width, height}
  let image = null;
  let fitScale = 1;
  let view = { scale: 1, x: 0, y: 0 };
  let waypoints = [];
  let robot = null;
  let displayRobot = null;
  let robotReceivedMs = 0;
  let lastFrameMs = 0;
  let trail = [];
  let hovered = null;
  let panMode = false;
  let followRobot = false;
  let showGrid = true;
  let activeWaypoint = null;
  let completedWaypoints = 0;
  let nextResumeWaypoint = null;
  let drag = null;
  let dpr = 1;
  let userAdjusted = false;
  let size = { width: 1, height: 1 };
  let frame = 0;

  const worldToMapPixels = (x, y) => ({
    x: (x - meta.origin.x) / meta.resolution,
    y: meta.height - (y - meta.origin.y) / meta.resolution,
  });
  const mapPixelsToWorld = (x, y) => ({
    x: meta.origin.x + x * meta.resolution,
    y: meta.origin.y + (meta.height - y) * meta.resolution,
  });
  const toScreen = (x, y) => ({ x: x * view.scale + view.x, y: y * view.scale + view.y });
  const toMapPixels = (x, y) => ({ x: (x - view.x) / view.scale, y: (y - view.y) / view.scale });
  const mapToScreen = (x, y) => {
    const pixels = worldToMapPixels(x, y);
    return { x: pixels.x * view.scale + view.x, y: pixels.y * view.scale + view.y };
  };

  function emitZoom() {
    if (!onZoom || fitScale <= 0) { return; }
    onZoom((view.scale / fitScale) * 100);
  }

  function setFollowInternal(next, notify = false) {
    const flag = Boolean(next);
    if (flag === followRobot) { return; }
    followRobot = flag;
    if (notify) { onFollowChange?.(followRobot); }
  }

  function activeRobotPose() {
    return displayRobot ?? robot;
  }

  function centerOnRobot() {
    const pose = activeRobotPose();
    if (!meta || !pose) { return; }
    const mp = worldToMapPixels(pose.x, pose.y);
    view.x = size.width * 0.5 - mp.x * view.scale;
    view.y = size.height * 0.5 - mp.y * view.scale;
  }

  function stepRobotSmoothing(now) {
    if (!robot) { return false; }
    if (!displayRobot) {
      displayRobot = { x: robot.x, y: robot.y, yaw: robot.yaw };
      lastFrameMs = now;
      return false;
    }
    const dt = lastFrameMs > 0 ? Math.min(0.1, Math.max(0, (now - lastFrameMs) / 1000)) : 0;
    lastFrameMs = now;

    // Extrapolate briefly with body velocity so Gazebo/TF jitter gaps glide instead of stepping.
    const vx = Number.isFinite(robot.vx) ? robot.vx : 0;
    const vy = Number.isFinite(robot.vy) ? robot.vy : 0;
    const wz = Number.isFinite(robot.wz) ? robot.wz : 0;
    const moving = Math.hypot(vx, vy) > 0.005 || Math.abs(wz) > 0.01;
    const elapsed = moving && robotReceivedMs > 0
      ? Math.min(ROBOT_PREDICT_MAX_S, Math.max(0, (now - robotReceivedMs) / 1000))
      : 0;
    const c = Math.cos(robot.yaw);
    const s = Math.sin(robot.yaw);
    const targetX = robot.x + (vx * c - vy * s) * elapsed;
    const targetY = robot.y + (vx * s + vy * c) * elapsed;
    const targetYaw = Math.atan2(
      Math.sin(robot.yaw + wz * elapsed),
      Math.cos(robot.yaw + wz * elapsed),
    );

    const dx = targetX - displayRobot.x;
    const dy = targetY - displayRobot.y;
    const dyaw = shortestAngleDiff(displayRobot.yaw, targetYaw);
    if (!moving && Math.hypot(dx, dy) < ROBOT_EPS_DIST_M && Math.abs(dyaw) < ROBOT_EPS_YAW_RAD) {
      displayRobot = { x: robot.x, y: robot.y, yaw: robot.yaw };
      onDisplayPose?.(displayRobot);
      return false;
    }
    const alpha = dt > 0 ? 1 - Math.exp(-dt / ROBOT_SMOOTH_TAU_S) : 0;
    if (alpha > 0) {
      displayRobot.x += dx * alpha;
      displayRobot.y += dy * alpha;
      const nextYaw = displayRobot.yaw + dyaw * alpha;
      displayRobot.yaw = Math.atan2(Math.sin(nextYaw), Math.cos(nextYaw));
    }
    onDisplayPose?.(displayRobot);
    return moving ? elapsed < ROBOT_PREDICT_MAX_S : true;
  }

  function requestDraw() {
    if (frame !== 0) { return; }
    frame = requestAnimationFrame((now) => {
      frame = 0;
      draw(now);
    });
  }

  function screenPoint(event) {
    const rect = canvas.getBoundingClientRect();
    return { x: event.clientX - rect.left, y: event.clientY - rect.top };
  }

  function insideMap(mapPoint) {
    return (
      mapPoint.x >= 0 &&
      mapPoint.y >= 0 &&
      mapPoint.x <= meta.width &&
      mapPoint.y <= meta.height
    );
  }

  function hitTestWaypoint(sx, sy) {
    if (!meta || waypoints.length === 0) { return null; }
    for (let i = waypoints.length - 1; i >= 0; i -= 1) {
      const p = mapToScreen(waypoints[i].x, waypoints[i].y);
      if (Math.hypot(sx - p.x, sy - p.y) <= MARKER_HIT_RADIUS) { return i; }
    }
    return null;
  }

  function emitCursor(screenX, screenY, yaw) {
    if (!onCursor) { return; }
    if (!meta) {
      onCursor(null);
      return;
    }
    const mapPoint = toMapPixels(screenX, screenY);
    const world = mapPixelsToWorld(mapPoint.x, mapPoint.y);
    const robotDistance = robot ? Math.hypot(world.x - robot.x, world.y - robot.y) : null;
    onCursor({ x: world.x, y: world.y, yaw, robotDistance, outside: !insideMap(mapPoint) });
  }

  function resize() {
    const rect = stage.getBoundingClientRect();
    size = { width: Math.max(1, rect.width), height: Math.max(1, rect.height) };
    dpr = window.devicePixelRatio || 1;
    const width = Math.round(size.width * dpr);
    const height = Math.round(size.height * dpr);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    if (meta) {
      fitScale = Math.min(size.width / meta.width, size.height / meta.height) * 0.92;
      if (!userAdjusted) {
        fit();
        return;
      }
      if (followRobot && robot) { centerOnRobot(); }
      emitZoom();
    }
    requestDraw();
  }

  function fit() {
    if (!meta) { return; }
    fitScale = Math.min(size.width / meta.width, size.height / meta.height) * 0.92;
    view = {
      scale: fitScale,
      x: (size.width - meta.width * fitScale) / 2,
      y: (size.height - meta.height * fitScale) / 2,
    };
    userAdjusted = false;
    setFollowInternal(false, true);
    emitZoom();
    requestDraw();
  }

  function zoomAt(factor, anchor) {
    if (!meta) { return; }
    const center = anchor ?? { x: size.width / 2, y: size.height / 2 };
    const next = Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, view.scale * factor));
    if (next === view.scale) { return; }
    const before = toMapPixels(center.x, center.y);
    view.scale = next;
    view.x = center.x - before.x * view.scale;
    view.y = center.y - before.y * view.scale;
    userAdjusted = true;
    if (followRobot && robot) { centerOnRobot(); }
    emitZoom();
    requestDraw();
  }

  function drawGrid() {
    if (!showGrid || !meta) { return; }
    const pxPerMeter = view.scale / meta.resolution;
    if (pxPerMeter < 8) { return; }
    let step = 1;
    if (pxPerMeter < 20) { step = 5; }
    else if (pxPerMeter < 42) { step = 2; }

    const tlPx = toMapPixels(0, 0);
    const brPx = toMapPixels(size.width, size.height);
    const topLeft = mapPixelsToWorld(tlPx.x, tlPx.y);
    const botRight = mapPixelsToWorld(brPx.x, brPx.y);
    const minX = Math.floor(Math.min(topLeft.x, botRight.x) / step) * step;
    const maxX = Math.ceil(Math.max(topLeft.x, botRight.x) / step) * step;
    const minY = Math.floor(Math.min(topLeft.y, botRight.y) / step) * step;
    const maxY = Math.ceil(Math.max(topLeft.y, botRight.y) / step) * step;
    if (
      !Number.isFinite(minX) ||
      !Number.isFinite(maxX) ||
      !Number.isFinite(minY) ||
      !Number.isFinite(maxY) ||
      (maxX - minX) / step > 400 ||
      (maxY - minY) / step > 400
    ) {
      return;
    }

    ctx.save();
    ctx.strokeStyle = palette.ink;
    ctx.globalAlpha = 0.065;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = minX; x <= maxX; x += step) {
      const sx = Math.round(mapToScreen(x, 0).x) + 0.5;
      ctx.moveTo(sx, 0);
      ctx.lineTo(sx, size.height);
    }
    for (let y = minY; y <= maxY; y += step) {
      const sy = Math.round(mapToScreen(0, y).y) + 0.5;
      ctx.moveTo(0, sy);
      ctx.lineTo(size.width, sy);
    }
    ctx.stroke();

    // Subtle world origin (0, 0) axis crosshair.
    const o = mapToScreen(0, 0);
    if (o.x >= -20 && o.x <= size.width + 20 && o.y >= -20 && o.y <= size.height + 20) {
      ctx.globalAlpha = 0.55;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(o.x, o.y);
      ctx.lineTo(o.x + 16, o.y);
      ctx.strokeStyle = palette.red;
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(o.x, o.y);
      ctx.lineTo(o.x, o.y - 16);
      ctx.strokeStyle = palette.green;
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawTrail() {
    const pose = activeRobotPose();
    const hasTip = Boolean(pose && trail.length >= 1);
    if (trail.length < 2 && !hasTip) { return; }
    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    const n = trail.length;

    // Light casing beneath the traveled path keeps it legible across white, gray, and black cells.
    ctx.beginPath();
    const p0 = mapToScreen(trail[0].x, trail[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < n; i += 1) {
      const p = mapToScreen(trail[i].x, trail[i].y);
      ctx.lineTo(p.x, p.y);
    }
    if (hasTip) {
      const cur = mapToScreen(pose.x, pose.y);
      ctx.lineTo(cur.x, cur.y);
    }
    ctx.strokeStyle = palette.surface;
    ctx.globalAlpha = 0.85;
    ctx.lineWidth = 5.0;
    ctx.stroke();

    ctx.strokeStyle = palette.cyan;
    ctx.lineWidth = 2.75;
    const kBuckets = 8;
    const step = Math.max(1, Math.ceil((n - 1) / kBuckets));
    let prevPt = p0;
    for (let start = 1; start < n; start += step) {
      const end = Math.min(n - 1, start + step - 1);
      ctx.beginPath();
      ctx.moveTo(prevPt.x, prevPt.y);
      for (let i = start; i <= end; i += 1) {
        const pt = mapToScreen(trail[i].x, trail[i].y);
        ctx.lineTo(pt.x, pt.y);
        prevPt = pt;
      }
      ctx.globalAlpha = 0.60 + 0.40 * (end / n);
      ctx.stroke();
    }
    if (hasTip) {
      const cur = mapToScreen(pose.x, pose.y);
      ctx.beginPath();
      ctx.moveTo(prevPt.x, prevPt.y);
      ctx.lineTo(cur.x, cur.y);
      ctx.globalAlpha = 1.0;
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawTour() {
    if (waypoints.length === 0) { return; }
    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    // Dashed approach line from robot to active (or next resume / first) waypoint.
    const pose = activeRobotPose();
    if (pose) {
      const targetIdx =
        activeWaypoint !== null
          ? activeWaypoint
          : nextResumeWaypoint !== null
            ? nextResumeWaypoint
            : 0;
      const target = waypoints[targetIdx];
      if (target) {
        const rp = mapToScreen(pose.x, pose.y);
        const tp = mapToScreen(target.x, target.y);
        ctx.beginPath();
        ctx.moveTo(rp.x, rp.y);
        ctx.lineTo(tp.x, tp.y);
        ctx.setLineDash([6, 6]);
        ctx.strokeStyle = palette.surface;
        ctx.globalAlpha = 0.88;
        ctx.lineWidth = 4.5;
        ctx.stroke();
        ctx.strokeStyle = palette.cyan;
        ctx.globalAlpha = 0.95;
        ctx.lineWidth = 2.5;
        ctx.stroke();
      }
    }

    if (waypoints.length >= 2) {
      ctx.beginPath();
      waypoints.forEach((point, index) => {
        const p = mapToScreen(point.x, point.y);
        if (index === 0) { ctx.moveTo(p.x, p.y); }
        else { ctx.lineTo(p.x, p.y); }
      });
      ctx.setLineDash([10, 8]);
      ctx.strokeStyle = palette.surface;
      ctx.globalAlpha = 0.92;
      ctx.lineWidth = 6.0;
      ctx.stroke();
      ctx.strokeStyle = palette.accent;
      ctx.globalAlpha = 1.0;
      ctx.lineWidth = 3.5;
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawArrow(from, to, color, width = 2) {
    const angle = Math.atan2(to.y - from.y, to.x - from.x);
    const head = 6;
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(from.x, from.y);
    ctx.lineTo(to.x, to.y);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(to.x, to.y);
    ctx.lineTo(to.x - head * Math.cos(angle - 0.45), to.y - head * Math.sin(angle - 0.45));
    ctx.moveTo(to.x, to.y);
    ctx.lineTo(to.x - head * Math.cos(angle + 0.45), to.y - head * Math.sin(angle + 0.45));
    ctx.stroke();
    ctx.restore();
  }

  function drawWaypoints() {
    if (waypoints.length === 0) { return; }
    const cullMargin = 48;
    ctx.save();
    ctx.font = labelFont(10);
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    for (let index = 0; index < waypoints.length; index += 1) {
      const point = waypoints[index];
      const p = mapToScreen(point.x, point.y);
      if (
        p.x < -cullMargin ||
        p.x > size.width + cullMargin ||
        p.y < -cullMargin ||
        p.y > size.height + cullMargin
      ) {
        continue;
      }
      const isPass = point.stop === false;
      const length = isPass ? 15 : 22;
      const highlighted = hovered === index;
      const isRunningActive = activeWaypoint === index;
      const isResumeTarget = activeWaypoint === null && nextResumeWaypoint === index;
      const current = isRunningActive || isResumeTarget;
      const done =
        (activeWaypoint !== null && index < activeWaypoint) ||
        (index < completedWaypoints && !current);
      const baseColor = isPass ? palette.cyan : palette.accent;
      let activeColor = palette.accentStrong;
      if (isResumeTarget) { activeColor = palette.amber; }
      else if (isRunningActive) { activeColor = palette.cyan; }
      let color = baseColor;
      if (done) { color = palette.green; }
      else if (highlighted || current) { color = activeColor; }

      drawArrow(
        p,
        { x: p.x + Math.cos(point.yaw) * length, y: p.y - Math.sin(point.yaw) * length },
        color,
        highlighted || current ? 2 : 1.5,
      );
      if (current) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, MARKER_RADIUS + 5, 0, Math.PI * 2);
        ctx.strokeStyle = activeColor;
        ctx.globalAlpha = 0.55;
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.globalAlpha = 1;
      }
      ctx.beginPath();
      if (isPass) {
        const r = MARKER_RADIUS + 1;
        ctx.moveTo(p.x, p.y - r);
        ctx.lineTo(p.x + r, p.y);
        ctx.lineTo(p.x, p.y + r);
        ctx.lineTo(p.x - r, p.y);
        ctx.closePath();
      } else {
        ctx.arc(p.x, p.y, MARKER_RADIUS, 0, Math.PI * 2);
      }
      ctx.fillStyle = highlighted || current ? activeColor : palette.surface;
      ctx.fill();
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = color;
      ctx.globalAlpha = highlighted || current ? 1 : 0.92;
      ctx.stroke();
      ctx.globalAlpha = 1;
      ctx.fillStyle = highlighted || current ? palette.bg : palette.ink;
      ctx.fillText(String(index + 1), p.x, p.y + 0.5);
    }
    ctx.restore();
  }

  function drawPreview() {
    if (!drag || drag.mode !== 'place') { return; }
    const distance = Math.hypot(drag.currentX - drag.startX, drag.currentY - drag.startY);
    if (distance < DRAG_THRESHOLD_PX) { return; }
    drawArrow(
      { x: drag.startX, y: drag.startY },
      { x: drag.currentX, y: drag.currentY },
      drag.shiftKey ? palette.cyan : palette.accentStrong,
      2,
    );
  }

  function drawRobot() {
    const pose = activeRobotPose();
    if (!pose) { return; }
    const p = mapToScreen(pose.x, pose.y);
    const pxPerMeter = view.scale / meta.resolution;
    const bodyL = Math.max(14, 0.48 * pxPerMeter);
    const bodyW = Math.max(10, 0.42 * pxPerMeter);

    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-pose.yaw);

    // 6-wheel chassis footprint outline at true scale (minimum visible size).
    ctx.beginPath();
    ctx.rect(-bodyL * 0.5, -bodyW * 0.5, bodyL, bodyW);
    ctx.fillStyle = palette.cyan;
    ctx.globalAlpha = 0.14;
    ctx.fill();
    ctx.globalAlpha = 0.8;
    ctx.strokeStyle = palette.cyan;
    ctx.lineWidth = 1.25;
    ctx.stroke();

    // Subtle 6-wheel marks (front, mid, rear axles) when zoomed in enough to read.
    if (bodyL >= 20) {
      const wLen = Math.max(3, bodyL * 0.18);
      const wThick = Math.max(1.5, bodyW * 0.09);
      ctx.fillStyle = palette.ink;
      ctx.globalAlpha = 0.7;
      for (const fx of [-0.34, 0, 0.34]) {
        const wx = fx * bodyL - wLen * 0.5;
        ctx.fillRect(wx, -bodyW * 0.5 - wThick, wLen, wThick);
        ctx.fillRect(wx, bodyW * 0.5, wLen, wThick);
      }
    }

    // Forward chevron / heading pointer.
    ctx.globalAlpha = 1;
    ctx.beginPath();
    ctx.moveTo(bodyL * 0.5 + 8, 0);
    ctx.lineTo(-4, -5);
    ctx.lineTo(-1, 0);
    ctx.lineTo(-4, 5);
    ctx.closePath();
    ctx.fillStyle = palette.cyan;
    ctx.fill();
    ctx.strokeStyle = palette.bg;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.restore();
  }

  function emitScale(distance, widthPx) {
    if (!onScale) { return; }
    if (!meta || !Number.isFinite(widthPx) || widthPx <= 0) {
      onScale(null);
      return;
    }
    const label = `${meters(distance, distance < 1 ? 1 : 0)} m`;
    onScale({ widthPx: Math.round(widthPx), label });
  }

  function drawScaleBar() {
    if (!meta) {
      emitScale(0, 0);
      return;
    }
    const target = (120 / view.scale) * meta.resolution;
    const distance = SCALE_CHOICES.find((value) => value >= target) ?? SCALE_CHOICES.at(-1);
    const width = (distance / meta.resolution) * view.scale;
    if (onScale) {
      emitScale(distance, width);
      return;
    }
    const x = size.width - 16 - width;
    const y = size.height - 16;
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + width, y);
    ctx.moveTo(x, y - 4);
    ctx.lineTo(x, y + 4);
    ctx.moveTo(x + width, y - 4);
    ctx.lineTo(x + width, y + 4);
    ctx.strokeStyle = palette.bg;
    ctx.globalAlpha = 0.85;
    ctx.lineWidth = 3;
    ctx.stroke();
    ctx.strokeStyle = palette.ink;
    ctx.globalAlpha = 0.78;
    ctx.lineWidth = 1.25;
    ctx.stroke();
    const label = `${meters(distance, distance < 1 ? 1 : 0)} m`;
    ctx.font = labelFont(11);
    ctx.textAlign = 'right';
    ctx.textBaseline = 'bottom';
    ctx.strokeStyle = palette.bg;
    ctx.globalAlpha = 0.85;
    ctx.lineWidth = 3;
    ctx.strokeText(label, x + width, y - 6);
    ctx.fillStyle = palette.ink;
    ctx.globalAlpha = 0.82;
    ctx.fillText(label, x + width, y - 6);
    ctx.restore();
  }

  function draw(now = performance.now()) {
    const animating = stepRobotSmoothing(now);
    if (followRobot && meta && displayRobot) { centerOnRobot(); }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, size.width, size.height);
    if (!meta || !image) { return; }
    const origin = toScreen(0, 0);
    ctx.save();
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(image, origin.x, origin.y, meta.width * view.scale, meta.height * view.scale);
    ctx.restore();
    drawGrid();
    drawTrail();
    drawTour();
    drawWaypoints();
    drawPreview();
    drawRobot();
    drawScaleBar();
    if (animating) { requestDraw(); }
  }

  canvas.addEventListener('pointerdown', (event) => {
    if (panMode || event.button === 1 || event.button === 2 || event.altKey) {
      drag = { mode: 'pan', clientX: event.clientX, clientY: event.clientY, x: view.x, y: view.y };
      try {
        canvas.setPointerCapture(event.pointerId);
      } catch {
      }
      canvas.classList.add('is-panning');
      return;
    }
    if (event.button !== 0) { return; }
    const point = screenPoint(event);
    drag = {
      mode: 'place',
      shiftKey: event.shiftKey,
      hitWaypoint: event.shiftKey ? null : hitTestWaypoint(point.x, point.y),
      startX: point.x,
      startY: point.y,
      currentX: point.x,
      currentY: point.y,
    };
    try {
      canvas.setPointerCapture(event.pointerId);
    } catch {
    }
  });

  canvas.addEventListener('pointermove', (event) => {
    const point = screenPoint(event);
    if (!drag) {
      const hit = hitTestWaypoint(point.x, point.y);
      if (hit !== hovered) {
        hovered = hit;
        canvas.classList.toggle('is-over-wp', hit !== null);
        requestDraw();
      }
      emitCursor(point.x, point.y);
      return;
    }
    if (drag.mode === 'pan') {
      view.x = drag.x + (event.clientX - drag.clientX);
      view.y = drag.y + (event.clientY - drag.clientY);
      userAdjusted = true;
      setFollowInternal(false, true);
      emitCursor(point.x, point.y);
      requestDraw();
      return;
    }
    drag.currentX = point.x;
    drag.currentY = point.y;
    const dx = drag.currentX - drag.startX;
    const dy = drag.currentY - drag.startY;
    const distance = Math.hypot(dx, dy);
    emitCursor(point.x, point.y, distance < DRAG_THRESHOLD_PX ? undefined : Math.atan2(-dy, dx));
    requestDraw();
  });

  function endDrag(event) {
    if (!drag) { return; }
    const finished = drag;
    drag = null;
    canvas.classList.remove('is-panning');
    if (canvas.hasPointerCapture?.(event.pointerId)) {
      canvas.releasePointerCapture(event.pointerId);
    }
    if (finished.mode !== 'place') {
      requestDraw();
      return;
    }
    if (!meta || !image) {
      onNotice('地図がまだ届いていません');
      requestDraw();
      return;
    }
    const dx = finished.currentX - finished.startX;
    const dy = finished.currentY - finished.startY;
    const distance = Math.hypot(dx, dy);
    // Short click directly on an existing waypoint opens its editor.
    if (distance < DRAG_THRESHOLD_PX && finished.hitWaypoint !== null && onSelectWaypoint) {
      onSelectWaypoint(finished.hitWaypoint);
      requestDraw();
      return;
    }
    const yaw = distance < DRAG_THRESHOLD_PX ? 0 : Math.atan2(-dy, dx);
    const mapPoint = toMapPixels(finished.startX, finished.startY);
    if (!insideMap(mapPoint)) {
      onNotice('地図の範囲外です');
      requestDraw();
      return;
    }
    const world = mapPixelsToWorld(mapPoint.x, mapPoint.y);
    if (finished.shiftKey) {
      onPose(world, yaw);
    } else {
      onPlace(world, yaw);
    }
    requestDraw();
  }

  function cancelDrag(event) {
    if (!drag) { return; }
    drag = null;
    canvas.classList.remove('is-panning');
    if (canvas.hasPointerCapture?.(event.pointerId)) {
      canvas.releasePointerCapture(event.pointerId);
    }
    requestDraw();
  }

  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', cancelDrag);
  canvas.addEventListener('pointerleave', () => {
    if (!drag) {
      if (hovered !== null) {
        hovered = null;
        canvas.classList.remove('is-over-wp');
        requestDraw();
      }
      onCursor?.(null);
    }
  });
  canvas.addEventListener('contextmenu', (event) => event.preventDefault());

  canvas.addEventListener(
    'wheel',
    (event) => {
      if (!meta) { return; }
      event.preventDefault();
      const point = screenPoint(event);
      zoomAt(event.deltaY < 0 ? 1.12 : 1 / 1.12, point);
      emitCursor(point.x, point.y);
    },
    { passive: false },
  );

  canvas.addEventListener('keydown', (event) => {
    if (event.defaultPrevented || isArrowKeyBlocked?.()) { return; }
    const step = KEY_PAN_STEP;
    let dx = 0;
    let dy = 0;
    if (event.key === 'ArrowLeft') { dx = step; }
    else if (event.key === 'ArrowRight') { dx = -step; }
    else if (event.key === 'ArrowUp') { dy = step; }
    else if (event.key === 'ArrowDown') { dy = -step; }
    else { return; }
    view.x += dx;
    view.y += dy;
    userAdjusted = true;
    setFollowInternal(false, true);
    requestDraw();
    event.preventDefault();
  });

  function setPoseMode(on) {
    canvas.classList.toggle('is-pose-mode', on);
  }
  window.addEventListener('keydown', (event) => {
    if (event.key === 'Shift') { setPoseMode(true); }
  });
  window.addEventListener('keyup', (event) => {
    if (event.key === 'Shift') { setPoseMode(false); }
  });
  window.addEventListener('blur', () => setPoseMode(false));

  if (typeof ResizeObserver === 'function') {
    new ResizeObserver(resize).observe(stage);
  } else {
    window.addEventListener('resize', resize);
  }
  resize();

  return {
    fit,
    zoomBy: (factor) => zoomAt(factor),
    setMapMeta(next) {
      if (
        !next ||
        !Number.isFinite(next.width) ||
        !Number.isFinite(next.height) ||
        !Number.isFinite(next.resolution) ||
        next.width <= 0 ||
        next.height <= 0 ||
        next.resolution <= 0 ||
        !next.origin ||
        !Number.isFinite(next.origin.x) ||
        !Number.isFinite(next.origin.y)
      ) {
        return;
      }
      const prev = meta;
      meta = next;
      fitScale = Math.min(size.width / meta.width, size.height / meta.height) * 0.92;
      if (!prev) {
        fit();
        return;
      }
      // When SLAM expands the OccupancyGrid, compensate view pan in world coordinates
      // so the camera stays rock-steady and the robot trail is NOT wiped.
      if (prev.resolution !== next.resolution) {
        trail = [];
        fit();
        return;
      }
      if (!userAdjusted) {
        fit();
        return;
      }
      const dxPx = (next.origin.x - prev.origin.x) / next.resolution;
      const dyPx =
        (next.height - prev.height) + (next.origin.y - prev.origin.y) / next.resolution;
      view.x += dxPx * view.scale;
      view.y -= dyPx * view.scale;
      if (followRobot && robot) { centerOnRobot(); }
      emitZoom();
      requestDraw();
    },
    setImage(next) {
      if (image && image !== next && typeof image.close === 'function') {
        image.close();
      }
      if (!next) { rawGrayMap = null; }
      const themed = next ? rethemeMapImage(next) : null;
      if (next && themed !== next && typeof next.close === 'function') {
        next.close();
      }
      image = themed;
      requestDraw();
    },
    setWaypoints(list) {
      waypoints = list;
      if (activeWaypoint !== null && activeWaypoint >= list.length) { activeWaypoint = null; }
      requestDraw();
    },
    setRobot(pose) {
      robot = pose;
      robotReceivedMs = performance.now();
      if (
        !displayRobot ||
        Math.hypot(pose.x - displayRobot.x, pose.y - displayRobot.y) > ROBOT_SNAP_DIST_M
      ) {
        displayRobot = { x: pose.x, y: pose.y, yaw: pose.yaw };
        lastFrameMs = performance.now();
        onDisplayPose?.(displayRobot);
      } else if (frame === 0) {
        // Anchor frame delta so idle-to-moving transitions do not jump on the first frame.
        lastFrameMs = performance.now();
      }
      const last = trail[trail.length - 1];
      if (!last || Math.hypot(robot.x - last.x, robot.y - last.y) >= TRAIL_MIN_SPACING) {
        trail.push({ x: robot.x, y: robot.y });
        if (trail.length > TRAIL_MAX_POINTS) { trail.shift(); }
      }
      if (followRobot && meta) { centerOnRobot(); }
      requestDraw();
    },
    clearTrail() {
      trail = [];
      requestDraw();
    },
    highlight(index) {
      if (hovered === index) { return; }
      hovered = index;
      requestDraw();
    },
    setProgress({ active = null, completed = 0, nextResume = null } = {}) {
      const a = Number.isInteger(active) ? active : null;
      const c = Number.isInteger(completed) ? Math.max(0, completed) : 0;
      const n = Number.isInteger(nextResume) ? nextResume : null;
      if (a === activeWaypoint && c === completedWaypoints && n === nextResumeWaypoint) { return; }
      activeWaypoint = a;
      completedWaypoints = c;
      nextResumeWaypoint = n;
      requestDraw();
    },
    setActiveWaypoint(index) {
      const next = Number.isInteger(index) ? index : null;
      if (next === activeWaypoint) { return; }
      activeWaypoint = next;
      requestDraw();
    },
    setPanMode(on) {
      panMode = Boolean(on);
      canvas.classList.toggle('is-pan-mode', panMode);
    },
    setFollowRobot(on) {
      const next = Boolean(on);
      setFollowInternal(next, false);
      if (next && meta && robot) {
        userAdjusted = true;
        centerOnRobot();
      }
      requestDraw();
    },
    setShowGrid(on) {
      showGrid = Boolean(on);
      requestDraw();
    },
    getRobot: () => (robot ? { ...robot } : null),
    contains(x, y) {
      if (!meta) { return false; }
      return insideMap(worldToMapPixels(x, y));
    },
    hasMap: () => Boolean(meta && image),
    resize,
  };
}
