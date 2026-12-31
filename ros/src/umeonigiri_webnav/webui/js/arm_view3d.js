// SPDX-License-Identifier: MIT

import * as THREE from '../vendor/three/three.module.min.js';
import { clampToWorkspace } from './arm_kinematics.js';
import { isDarkTheme } from './theme.js';
import { loadRobotDescription } from './urdf_loader.js';

const AXIS_COLORS = { x: '--red', y: '--green', z: '--cyan' };
const AXIS_VECTORS = {
  x: new THREE.Vector3(1, 0, 0),
  y: new THREE.Vector3(0, 1, 0),
  z: new THREE.Vector3(0, 0, 1),
};
const Y_AXIS = new THREE.Vector3(0, 1, 0);

function readColor(token, fallback) {
  const value = getComputedStyle(document.documentElement).getPropertyValue(token).trim();
  return value || fallback;
}

function setCylinderBetween(mesh, a, b, radius) {
  const start = new THREE.Vector3(a[0], a[1], a[2]);
  const end = new THREE.Vector3(b[0], b[1], b[2]);
  const delta = end.clone().sub(start);
  const length = delta.length();
  if (length < 1e-6) {
    mesh.visible = false;
    return;
  }
  mesh.visible = true;
  mesh.position.copy(start).add(end).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(Y_AXIS, delta.clone().normalize());
  mesh.scale.set(radius, length, radius);
}

export function createArmView({ canvas, onTargetChange }) {
  const view = {
    geometry: null,
    measuredJoints: [0, 0, 0, 0],
    measuredGripper: 0,
    target: null,
    previewJoints: null,
    targetGripper: 0,
    targetValid: true,
    showGhost: false,
    interactive: false,
    disposed: false,
    robotModel: null,
    modelLoading: false,
  };

  const orbit = {
    center: new THREE.Vector3(0, 0, 0.1),
    radius: 1.55,
    azimuth: -1.05,
    elevation: 0.42,
  };
  const initialState = { ...orbit };

  let renderer = null;
  let scene = null;
  let camera = null;
  let grid = null;
  let baseMesh = null;
  let measured = null;
  let ghost = null;
  let targetGroup = null;
  let handleMeshes = [];
  let raycaster = null;
  let pointer = new THREE.Vector2();
  let renderQueued = false;
  let resizeObserver = null;
  let drag = null;
  let targetMaterials = {};

  function readPalette() {
    return {
      ink: readColor('--ink', '#222222'),
      accent: readColor('--accent', '#d9480f'),
      line: readColor('--line', '#cccccc'),
      red: readColor('--red', '#c92a2a'),
      green: readColor('--green', '#2b8a3e'),
      cyan: readColor('--cyan', '#1971c2'),
      amber: readColor('--amber', '#b35c00'),
      surface: readColor('--surface', '#f5f4ef'),
    };
  }

  function makeLinkMaterial(color) {
    return new THREE.MeshStandardMaterial({ color, roughness: 0.82, metalness: 0.05 });
  }

  function buildArmRig(transparent) {
    const group = new THREE.Group();
    const links = [];
    const joints = [];
    const material = transparent
      ? new THREE.MeshBasicMaterial({ color: readPalette().accent, transparent: true, opacity: 0.38, depthWrite: false })
      : makeLinkMaterial(readPalette().ink);
    const jointMaterial = transparent
      ? new THREE.MeshBasicMaterial({ color: readPalette().accent, transparent: true, opacity: 0.5, depthWrite: false })
      : makeLinkMaterial(readPalette().accent);
    const linkGeometry = new THREE.CylinderGeometry(1, 1, 1, 10);
    const jointGeometry = new THREE.SphereGeometry(1, 14, 10);
    for (let i = 0; i < 4; i += 1) {
      const link = new THREE.Mesh(linkGeometry, material);
      group.add(link);
      links.push(link);
    }
    for (let i = 0; i < 4; i += 1) {
      const joint = new THREE.Mesh(jointGeometry, jointMaterial);
      group.add(joint);
      joints.push(joint);
    }
    const fingerGeometry = new THREE.BoxGeometry(1, 1, 1);
    const fingers = [new THREE.Mesh(fingerGeometry, material), new THREE.Mesh(fingerGeometry, material)];
    group.add(fingers[0], fingers[1]);
    return { group, links, joints, fingers, material, jointMaterial, fingerGeometry, linkGeometry, jointGeometry };
  }

  function buildScene() {
    const palette = readPalette();
    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(42, 1, 0.02, 20);
    camera.up.set(0, 0, 1);

    const hemi = new THREE.HemisphereLight(0xffffff, 0x777777, 2.4);
    hemi.position.set(0, 0, 1);
    scene.add(hemi);
    const key = new THREE.DirectionalLight(0xffffff, 2.2);
    key.position.set(1.2, -1.4, 2.0);
    scene.add(key);
    const fill = new THREE.DirectionalLight(0xffffff, 1.0);
    fill.position.set(-1.2, 1.0, 0.8);
    scene.add(fill);

    const gridPositions = [];
    const extent = 0.7;
    for (let i = -7; i <= 7; i += 1) {
      const offset = (i / 10);
      gridPositions.push(-extent, offset, 0, extent, offset, 0);
      gridPositions.push(offset, -extent, 0, offset, extent, 0);
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(gridPositions, 3));
    grid = new THREE.LineSegments(
      gridGeometry,
      new THREE.LineBasicMaterial({ color: palette.line, transparent: true, opacity: 0.65 }),
    );
    scene.add(grid);

    measured = buildArmRig(false);
    const baseGeometry = new THREE.CylinderGeometry(0.075, 0.085, 1, 16);
    baseMesh = new THREE.Mesh(baseGeometry, makeLinkMaterial(palette.ink));
    // CylinderGeometry is Y-up; rotate into Z-up and attach to the fallback rig
    // so it hides once the URDF mesh loads.
    baseMesh.rotation.x = Math.PI / 2;
    baseMesh.position.set(0, 0, 0.04);
    baseMesh.scale.set(1, 0.08, 1);
    measured.group.add(baseMesh);
    scene.add(measured.group);
    ghost = buildArmRig(true);
    scene.add(ghost.group);

    targetGroup = new THREE.Group();
    scene.add(targetGroup);
    const hitGeometry = new THREE.SphereGeometry(1, 10, 8);
    const axisDefs = [
      { axis: 'free', color: palette.accent, hitRadius: 0.043, visibleRadius: 0.028 },
      { axis: 'x', color: palette.red, hitRadius: 0.04, visibleRadius: 0.022 },
      { axis: 'y', color: palette.green, hitRadius: 0.04, visibleRadius: 0.022 },
      { axis: 'z', color: palette.cyan, hitRadius: 0.04, visibleRadius: 0.022 },
    ];
    targetMaterials = { axisDefs };
    for (const def of axisDefs) {
      const material = new THREE.MeshBasicMaterial({ color: def.color });
      const sphere = new THREE.Mesh(hitGeometry, material);
      sphere.userData.axis = def.axis;
      sphere.scale.setScalar(def.visibleRadius);
      targetGroup.add(sphere);
      const hitMaterial = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false });
      const hit = new THREE.Mesh(hitGeometry, hitMaterial);
      hit.userData.axis = def.axis;
      hit.scale.setScalar(def.hitRadius);
      targetGroup.add(hit);
      handleMeshes.push(hit);
      def.sphere = sphere;
      def.hit = hit;
      if (def.axis !== 'free') {
        const rodMaterial = new THREE.MeshBasicMaterial({ color: def.color });
        const rod = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 6), rodMaterial);
        targetGroup.add(rod);
        def.rod = rod;
      }
    }
    raycaster = new THREE.Raycaster();
    updateCamera();
    applyState();
    startRobotModelLoad();
  }

  function startRobotModelLoad() {
    if (view.modelLoading || view.robotModel || view.disposed) { return; }
    view.modelLoading = true;
    loadRobotDescription()
      .then((model) => {
        if (view.disposed) {
          model.dispose();
          return;
        }
        view.robotModel = model;
        scene.add(model.root);
        if (grid) { grid.position.z = model.groundZ + 0.0005; }
        model.setDarkMode(isDarkTheme());
        applyState();
      })
      .catch(() => {
        // Keep the procedural arm when the URDF/meshes are unavailable.
      })
      .finally(() => {
        view.modelLoading = false;
      });
  }

  function ensureRenderer() {
    if (renderer || view.disposed) { return renderer !== null; }
    const width = canvas.clientWidth || canvas.parentElement?.clientWidth || 0;
    const height = canvas.clientHeight || canvas.parentElement?.clientHeight || 0;
    if (width <= 0 || height <= 0) { return false; }
    try {
      renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    } catch {
      renderer = null;
      canvas.dataset.error = 'webgl';
      return false;
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setClearColor(0x000000, 0);
    buildScene();
    resize();
    return true;
  }

  function resize() {
    if (!renderer || !camera) { return; }
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (width <= 0 || height <= 0) { return; }
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    requestRender();
  }

  function updateCamera() {
    if (!camera) { return; }
    const cosEl = Math.cos(orbit.elevation);
    camera.position.set(
      orbit.center.x + orbit.radius * cosEl * Math.cos(orbit.azimuth),
      orbit.center.y + orbit.radius * cosEl * Math.sin(orbit.azimuth),
      orbit.center.z + orbit.radius * Math.sin(orbit.elevation),
    );
    camera.lookAt(orbit.center);
    camera.updateMatrixWorld();
  }

  function requestRender() {
    if (renderQueued || view.disposed) { return; }
    renderQueued = true;
    requestAnimationFrame(() => {
      renderQueued = false;
      if (!renderer || !scene || !camera) { return; }
      renderer.render(scene, camera);
    });
  }

  function updateRig(rig, joints, gripper, geometry) {
    if (!rig || !geometry || !Array.isArray(joints) || joints.length < 4) { return; }
    const [q0, q1, q2, q3] = joints;
    const cos0 = Math.cos(q0);
    const sin0 = Math.sin(q0);
    const point = (r, z) => [r * cos0, r * sin0, z];
    const p0 = [0, 0, geometry.z0];
    const r1 = geometry.l1 * Math.sin(q1);
    const z1 = geometry.z0 + geometry.l1 * Math.cos(q1);
    const r2 = r1 + geometry.l2 * Math.sin(q1 + q2);
    const z2 = z1 + geometry.l2 * Math.cos(q1 + q2);
    const r3 = r2 + geometry.l3 * Math.sin(q1 + q2 + q3);
    const z3 = z2 + geometry.l3 * Math.cos(q1 + q2 + q3);
    const points = [[0, 0, 0.08], p0, point(r1, z1), point(r2, z2), point(r3, z3)];
    const radii = [0.02, 0.018, 0.015, 0.012];
    for (let i = 0; i < 4; i += 1) {
      setCylinderBetween(rig.links[i], points[i], points[i + 1], radii[i]);
    }
    const jointPoints = [p0, points[2], points[3], points[4]];
    const jointRadii = [0.03, 0.026, 0.022, 0.018];
    for (let i = 0; i < 4; i += 1) {
      rig.joints[i].position.set(jointPoints[i][0], jointPoints[i][1], jointPoints[i][2]);
      rig.joints[i].scale.setScalar(jointRadii[i]);
    }
    const tcp = new THREE.Vector3(points[4][0], points[4][1], points[4][2]);
    const wristDir = new THREE.Vector3(r3 - r2, 0, z3 - z2);
    wristDir.set(r3 - r2, 0, z3 - z2);
    const dir = new THREE.Vector3(
      Math.sin(q1 + q2 + q3) * cos0,
      Math.sin(q1 + q2 + q3) * sin0,
      Math.cos(q1 + q2 + q3),
    ).normalize();
    const lateral = new THREE.Vector3(-sin0, cos0, 0);
    const opening = Number.isFinite(gripper) ? Math.min(0.08, Math.max(0, gripper)) : 0;
    const halfGap = opening / 2 + 0.008;
    for (let side = 0; side < 2; side += 1) {
      const sign = side === 0 ? 1 : -1;
      const finger = rig.fingers[side];
      finger.position.copy(tcp).addScaledVector(lateral, sign * halfGap).addScaledVector(dir, 0.024);
      finger.quaternion.setFromUnitVectors(Y_AXIS, dir);
      finger.scale.set(0.008, 0.05, 0.012);
    }
    void wristDir;
  }

  function updateTargetGroup() {
    if (!targetGroup || !view.target) {
      if (targetGroup) { targetGroup.visible = false; }
      return;
    }
    const geometry = view.geometry;
    if (!geometry) {
      targetGroup.visible = false;
      return;
    }
    targetGroup.visible = true;
    const [tx, ty, tz] = view.target;
    const baseColor = view.targetValid
      ? readColor('--accent', '#d9480f')
      : readColor('--red', '#c92a2a');
    const defs = targetMaterials.axisDefs || [];
    const axisLen = 0.095;
    for (const def of defs) {
      if (def.axis === 'free') {
        def.sphere.position.set(tx, ty, tz);
        def.hit.position.set(tx, ty, tz);
        def.sphere.material.color.set(baseColor);
        continue;
      }
      const vector = AXIS_VECTORS[def.axis];
      const end = new THREE.Vector3(tx, ty, tz).addScaledVector(vector, axisLen);
      def.sphere.position.copy(end);
      def.hit.position.copy(end);
      def.sphere.material.color.set(view.targetValid ? readColor(AXIS_COLORS[def.axis], '#1971c2') : baseColor);
      setCylinderBetween(def.rod, [tx, ty, tz], [end.x, end.y, end.z], 0.005);
      def.rod.material.color.set(view.targetValid ? readColor(AXIS_COLORS[def.axis], '#1971c2') : baseColor);
    }
  }

  function applyState() {
    if (!renderer) { return; }
    if (view.robotModel) {
      view.robotModel.applyJoints(view.measuredJoints, view.measuredGripper);
      measured.group.visible = false;
      if (view.geometry) { updateRig(ghost, view.previewJoints, view.targetGripper, view.geometry); }
      const showGhost = Boolean(view.geometry && view.showGhost && view.previewJoints && view.targetValid);
      ghost.group.visible = showGhost;
    } else if (view.geometry) {
      measured.group.visible = true;
      updateRig(measured, view.measuredJoints, view.measuredGripper, view.geometry);
      const showGhost = ghost && view.showGhost && view.previewJoints && view.targetValid;
      ghost.group.visible = Boolean(showGhost);
      if (showGhost) {
        updateRig(ghost, view.previewJoints, view.targetGripper, view.geometry);
      }
    } else {
      measured.group.visible = false;
      ghost.group.visible = false;
    }
    updateTargetGroup();
    requestRender();
  }

  function refreshColors() {
    if (!renderer || !scene) { return; }
    const palette = readPalette();
    view.robotModel?.setDarkMode(isDarkTheme());
    if (grid) { grid.material.color.set(palette.line); }
    if (baseMesh?.material) { baseMesh.material.color.set(palette.ink); }
    if (measured) {
      measured.material.color.set(palette.ink);
      measured.jointMaterial.color.set(palette.accent);
    }
    if (ghost) {
      ghost.material.color.set(palette.accent);
      ghost.jointMaterial.color.set(palette.accent);
    }
    applyState();
  }

  function setPointerFromEvent(event) {
    const rect = canvas.getBoundingClientRect();
    pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
  }

  function hitHandle(event) {
    if (!raycaster || !camera || !targetGroup?.visible) { return null; }
    setPointerFromEvent(event);
    raycaster.setFromCamera(pointer, camera);
    const hits = raycaster.intersectObjects(handleMeshes, false);
    return hits.length > 0 ? hits[0].object.userData.axis : null;
  }

  function onPointerDown(event) {
    if (event.button !== undefined && event.button !== 0 && event.pointerType === 'mouse') { return; }
    ensureRenderer();
    if (!renderer) { return; }
    canvas.focus?.();
    canvas.setPointerCapture?.(event.pointerId);
    const axis = view.interactive ? hitHandle(event) : null;
    if (axis && view.target) {
      drag = { type: 'target', axis, pointerId: event.pointerId };
      if (axis === 'free') {
        setPointerFromEvent(event);
        raycaster.setFromCamera(pointer, camera);
        const normal = new THREE.Vector3();
        camera.getWorldDirection(normal);
        drag.planePoint = new THREE.Vector3(...view.target);
        drag.planeNormal = normal;
      }
    } else {
      drag = { type: 'orbit', pointerId: event.pointerId, x: event.clientX, y: event.clientY };
    }
    canvas.style.cursor = 'grabbing';
    event.preventDefault();
  }

  function onPointerMove(event) {
    if (!drag || event.pointerId !== drag.pointerId) { return; }
    if (drag.type === 'orbit') {
      const dx = event.clientX - drag.x;
      const dy = event.clientY - drag.y;
      drag.x = event.clientX;
      drag.y = event.clientY;
      orbit.azimuth -= dx * 0.008;
      orbit.elevation = Math.min(1.45, Math.max(0.06, orbit.elevation + dy * 0.006));
      updateCamera();
      requestRender();
      return;
    }
    if (!view.target || !view.geometry) { return; }
    setPointerFromEvent(event);
    raycaster.setFromCamera(pointer, camera);
    if (drag.axis === 'free') {
      const denom = raycaster.ray.direction.dot(drag.planeNormal);
      if (Math.abs(denom) < 1e-6) { return; }
      const t = drag.planePoint.clone().sub(raycaster.ray.origin).dot(drag.planeNormal) / denom;
      if (!Number.isFinite(t)) { return; }
      const next = raycaster.ray.origin.clone().addScaledVector(raycaster.ray.direction, t);
      const clamped = clampToWorkspace(view.geometry, [next.x, next.y, next.z]);
      onTargetChange?.(clamped);
      return;
    }
    const vector = AXIS_VECTORS[drag.axis];
    if (!vector) { return; }
    const origin = new THREE.Vector3(...view.target);
    const w0 = raycaster.ray.origin.clone().sub(origin);
    const b = raycaster.ray.direction.dot(vector);
    const d = raycaster.ray.direction.dot(w0);
    const e = vector.dot(w0);
    const denom = 1 - b * b;
    if (Math.abs(denom) < 1e-6) { return; }
    const s = (b * e - d) / denom;
    const t = s * b + e;
    if (!Number.isFinite(t)) { return; }
    const next = origin.addScaledVector(vector, t);
    const clamped = clampToWorkspace(view.geometry, [next.x, next.y, next.z]);
    onTargetChange?.(clamped);
  }

  function onPointerUp(event) {
    if (!drag || (event.pointerId !== undefined && event.pointerId !== drag.pointerId)) { return; }
    drag = null;
    canvas.releasePointerCapture?.(event.pointerId);
    canvas.style.cursor = view.interactive && view.target ? 'grab' : 'default';
    requestRender();
  }

  function onWheel(event) {
    if (!ensureRenderer()) { return; }
    event.preventDefault();
    const factor = Math.exp(event.deltaY * 0.0012);
    orbit.radius = Math.min(2.8, Math.max(0.55, orbit.radius * factor));
    updateCamera();
    requestRender();
  }

  canvas.addEventListener('pointerdown', onPointerDown);
  canvas.addEventListener('pointermove', onPointerMove);
  canvas.addEventListener('pointerup', onPointerUp);
  canvas.addEventListener('pointercancel', onPointerUp);
  canvas.addEventListener('wheel', onWheel, { passive: false });
  canvas.style.touchAction = 'none';
  canvas.style.cursor = 'default';

  if (typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(() => {
      if (!ensureRenderer()) { return; }
      resize();
    });
    resizeObserver.observe(canvas);
  } else {
    window.addEventListener('resize', resize);
  }
  const themeMedia = window.matchMedia?.('(prefers-color-scheme: dark)');
  themeMedia?.addEventListener?.('change', refreshColors);
  window.addEventListener?.('meister:themechange', refreshColors);

  function applyGeometryCenter() {
    if (!view.geometry) { return; }
    if (camera) { updateCamera(); }
  }

  return {
    setGeometry(geometry) {
      view.geometry = geometry;
      applyGeometryCenter();
      if (ensureRenderer()) {
        measured.group.visible = true;
        updateRig(measured, view.measuredJoints, view.measuredGripper, geometry);
        applyState();
      }
    },
    updateMeasured(joints, gripper) {
      if (Array.isArray(joints) && joints.length >= 4 && joints.slice(0, 4).every(Number.isFinite)) {
        view.measuredJoints = joints.slice(0, 4);
      }
      if (Number.isFinite(gripper)) { view.measuredGripper = gripper; }
      applyState();
    },
    updateTarget({ target, previewJoints, gripper, valid, showGhost }) {
      view.target = Array.isArray(target) && target.length >= 3 ? target : null;
      view.previewJoints = previewJoints || null;
      view.targetGripper = Number.isFinite(gripper) ? gripper : 0;
      view.targetValid = Boolean(valid);
      view.showGhost = Boolean(showGhost);
      applyState();
    },
    setInteractive(interactive) {
      view.interactive = Boolean(interactive);
      canvas.style.cursor = view.interactive && view.target ? 'grab' : 'default';
      if (!view.interactive && drag?.type === 'target') { drag = null; }
    },
    resetView() {
      orbit.center.set(0, 0, 0.1);
      orbit.radius = initialState.radius;
      orbit.azimuth = initialState.azimuth;
      orbit.elevation = initialState.elevation;
      if (camera) { updateCamera(); }
      requestRender();
    },
    resize,
    dispose() {
      view.disposed = true;
      resizeObserver?.disconnect?.();
      window.removeEventListener('resize', resize);
      themeMedia?.removeEventListener?.('change', refreshColors);
      window.removeEventListener?.('meister:themechange', refreshColors);
      canvas.removeEventListener('pointerdown', onPointerDown);
      canvas.removeEventListener('pointermove', onPointerMove);
      canvas.removeEventListener('pointerup', onPointerUp);
      canvas.removeEventListener('pointercancel', onPointerUp);
      canvas.removeEventListener('wheel', onWheel);
      if (view.robotModel) {
        scene?.remove(view.robotModel.root);
        view.robotModel.dispose();
        view.robotModel = null;
      }
      renderer?.dispose?.();
    },
  };
}
