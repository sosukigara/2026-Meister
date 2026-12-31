// SPDX-License-Identifier: MIT
'use strict';

import * as THREE from '../vendor/three/three.module.min.js';

const DEG = Math.PI / 180;
const geometryCache = new Map();
let asciiWarned = false;

function parseVec3(text, fallback) {
  if (typeof text !== 'string') return fallback.slice();
  const parts = text.trim().split(/\s+/).map(Number);
  if (parts.length < 3 || !parts.slice(0, 3).every(Number.isFinite)) return fallback.slice();
  return parts.slice(0, 3);
}

function parseOrigin(el) {
  const origin = el?.querySelector(':scope > origin');
  const xyz = parseVec3(origin?.getAttribute('xyz'), [0, 0, 0]);
  const rpy = parseVec3(origin?.getAttribute('rpy'), [0, 0, 0]);
  const quat = new THREE.Quaternion().setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'XYZ'));
  return { position: new THREE.Vector3(xyz[0], xyz[1], xyz[2]), quaternion: quat };
}

function parseColor(rgbaText) {
  if (typeof rgbaText !== 'string') return null;
  const parts = rgbaText.trim().split(/\s+/).map(Number);
  if (parts.length < 3 || !parts.slice(0, 3).every(Number.isFinite)) return null;
  return new THREE.Color().setRGB(parts[0], parts[1], parts[2], THREE.SRGBColorSpace);
}

export function parseStl(arrayBuffer) {
  const view = new DataView(arrayBuffer);
  if (arrayBuffer.byteLength >= 84) {
    const count = view.getUint32(80, true);
    if (84 + count * 50 === arrayBuffer.byteLength) {
      const positions = new Float32Array(count * 9);
      const normals = new Float32Array(count * 9);
      let offset = 84;
      for (let tri = 0; tri < count; tri += 1) {
        const nx = view.getFloat32(offset, true);
        const ny = view.getFloat32(offset + 4, true);
        const nz = view.getFloat32(offset + 8, true);
        offset += 12;
        for (let v = 0; v < 3; v += 1) {
          const base = tri * 9 + v * 3;
          normals[base] = nx;
          normals[base + 1] = ny;
          normals[base + 2] = nz;
          positions[base] = view.getFloat32(offset, true);
          positions[base + 1] = view.getFloat32(offset + 4, true);
          positions[base + 2] = view.getFloat32(offset + 8, true);
          offset += 12;
        }
        offset += 2;
      }
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
      geometry.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
      geometry.computeBoundingSphere();
      return geometry;
    }
  }
  // ASCII STL fallback.
  const text = new TextDecoder().decode(arrayBuffer);
  const positions = [];
  const normals = [];
  let normal = [0, 0, 1];
  for (const rawLine of text.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (line.startsWith('facet normal')) {
      const parts = line.split(/\s+/).slice(2, 5).map(Number);
      if (parts.length === 3 && parts.every(Number.isFinite)) normal = parts;
    } else if (line.startsWith('vertex')) {
      const parts = line.split(/\s+/).slice(1, 4).map(Number);
      if (parts.length === 3 && parts.every(Number.isFinite)) {
        positions.push(parts[0], parts[1], parts[2]);
        normals.push(normal[0], normal[1], normal[2]);
      }
    }
  }
  if (positions.length === 0 && !asciiWarned) {
    asciiWarned = true;
    console.warn('STL parse produced no triangles');
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geometry.computeBoundingSphere();
  return geometry;
}

async function loadMeshGeometry(meshBase, filename) {
  const base = filename.split('/').pop();
  const url = meshBase + base;
  if (!geometryCache.has(url)) {
    const promise = fetch(url)
      .then((res) => {
        if (!res.ok) throw new Error('mesh ' + res.status + ': ' + url);
        return res.arrayBuffer();
      })
      .then(parseStl);
    geometryCache.set(url, promise);
  }
  return geometryCache.get(url);
}

function materialFor(visual, namedMaterials) {
  const matEl = visual.querySelector(':scope > material');
  let color = null;
  if (matEl) {
    const inlineColor = matEl.querySelector(':scope > color');
    if (inlineColor) color = parseColor(inlineColor.getAttribute('rgba'));
    else if (matEl.getAttribute('name')) color = namedMaterials.get(matEl.getAttribute('name')) || null;
  }
  return new THREE.MeshStandardMaterial({
    color: color || new THREE.Color(0x8a8f98),
    roughness: 0.72,
    metalness: 0.12,
    side: THREE.DoubleSide,
  });
}

async function loadVisuals(linkEl, namedMaterials, meshBase) {
  const group = new THREE.Group();
  for (const visual of linkEl.querySelectorAll(':scope > visual')) {
    const origin = parseOrigin(visual);
    const holder = new THREE.Group();
    holder.position.copy(origin.position);
    holder.quaternion.copy(origin.quaternion);
    const material = materialFor(visual, namedMaterials);
    const geometryEl = visual.querySelector(':scope > geometry');
    if (!geometryEl) continue;
    const meshEl = geometryEl.querySelector(':scope > mesh');
    let added = false;
    if (meshEl) {
      const filename = meshEl.getAttribute('filename') || '';
      try {
        const geometry = await loadMeshGeometry(meshBase, filename);
        const mesh = new THREE.Mesh(geometry, material);
        holder.add(mesh);
        added = true;
      } catch {
        // Missing mesh silently falls back to the procedural arm.
      }
    } else {
      const box = geometryEl.querySelector(':scope > box');
      const cylinder = geometryEl.querySelector(':scope > cylinder');
      const sphere = geometryEl.querySelector(':scope > sphere');
      let geometry = null;
      if (box) {
        const size = parseVec3(box.getAttribute('size'), [0.01, 0.01, 0.01]);
        geometry = new THREE.BoxGeometry(size[0], size[1], size[2]);
      } else if (cylinder) {
        const radius = Number(cylinder.getAttribute('radius')) || 0.01;
        const length = Number(cylinder.getAttribute('length')) || 0.01;
        geometry = new THREE.CylinderGeometry(radius, radius, length, 20);
        // URDF cylinders are Z-aligned; Three.js CylinderGeometry is Y-aligned.
        geometry.rotateX(Math.PI / 2);
      } else if (sphere) {
        const radius = Number(sphere.getAttribute('radius')) || 0.01;
        geometry = new THREE.SphereGeometry(radius, 20, 14);
      }
      if (geometry) {
        holder.add(new THREE.Mesh(geometry, material));
        added = true;
      }
    }
    if (added) group.add(holder);
  }
  return group;
}

function parseXml(text) {
  const doc = new DOMParser().parseFromString(text, 'application/xml');
  if (doc.querySelector('parsererror')) throw new Error('invalid robot description XML');
  const robot = doc.documentElement;
  if (!robot || robot.tagName !== 'robot') throw new Error('robot description root missing');
  return robot;
}

function parseLimits(jointEl) {
  const limit = jointEl.querySelector(':scope > limit');
  if (!limit) return null;
  const lower = limit.getAttribute('lower');
  const upper = limit.getAttribute('upper');
  return {
    lower: lower === null ? null : Number(lower),
    upper: upper === null ? null : Number(upper),
  };
}

export async function parseRobotDescription(xmlText, meshBase = '/api/robot/meshes/') {
  const robot = parseXml(xmlText);
  const namedMaterials = new Map();
  for (const el of robot.children) {
    if (el.tagName !== 'material') continue;
    const name = el.getAttribute('name');
    const color = parseColor(el.querySelector(':scope > color')?.getAttribute('rgba'));
    if (name && color) namedMaterials.set(name, color);
  }

  const linkEls = new Map();
  const visualsByLink = new Map();
  for (const el of robot.children) {
    if (el.tagName !== 'link') continue;
    const name = el.getAttribute('name');
    if (!name) continue;
    linkEls.set(name, el);
    visualsByLink.set(name, []);
  }

  const jointDefs = [];
  const childLinks = new Set();
  for (const el of robot.children) {
    if (el.tagName !== 'joint') continue;
    const name = el.getAttribute('name');
    const type = el.getAttribute('type');
    const parent = el.querySelector(':scope > parent')?.getAttribute('link');
    const child = el.querySelector(':scope > child')?.getAttribute('link');
    if (!name || !parent || !child) continue;
    childLinks.add(child);
    const origin = parseOrigin(el);
    const axisAttr = parseVec3(el.querySelector(':scope > axis')?.getAttribute('xyz'), [1, 0, 0]);
    const axis = new THREE.Vector3(axisAttr[0], axisAttr[1], axisAttr[2]);
    if (axis.lengthSq() < 1e-12) axis.set(1, 0, 0);
    axis.normalize();
    jointDefs.push({ name, type, parent, child, origin, axis, limits: parseLimits(el) });
  }

  const linkGroups = new Map();
  await Promise.all([...linkEls.keys()].map(async (name) => {
    const group = new THREE.Group();
    group.name = name;
    const visuals = await loadVisuals(linkEls.get(name), namedMaterials, meshBase);
    group.add(visuals);
    linkGroups.set(name, group);
  }));

  const rootLinks = [...linkEls.keys()].filter((name) => !childLinks.has(name));
  const rootLink = linkGroups.has('base_footprint') ? 'base_footprint' : (rootLinks[0] || linkEls.keys().next().value);
  if (!rootLink || !linkGroups.has(rootLink)) throw new Error('robot root link not found');

  const joints = new Map();
  for (const def of jointDefs) {
    const parentGroup = linkGroups.get(def.parent);
    const childGroup = linkGroups.get(def.child);
    if (!parentGroup || !childGroup) continue;
    const pivot = new THREE.Group();
    pivot.name = 'joint:' + def.name;
    pivot.position.copy(def.origin.position);
    pivot.quaternion.copy(def.origin.quaternion);
    parentGroup.add(pivot);
    pivot.add(childGroup);
    joints.set(def.name, {
      pivot,
      type: def.type,
      axis: def.axis,
      originPosition: def.origin.position.clone(),
      originQuaternion: def.origin.quaternion.clone(),
      limits: def.limits,
    });
  }

  const root = linkGroups.get(rootLink);
  root.updateMatrixWorld(true);
  const armBase = linkGroups.get('virtual_arm_base_link');
  if (armBase) {
    const armBasePos = new THREE.Vector3();
    armBase.getWorldPosition(armBasePos);
    root.position.sub(armBasePos);
  }
  root.updateMatrixWorld(true);
  const groundZ = root.position.z;

  function applyJoints(jointsRad, gripperM) {
    if (Array.isArray(jointsRad)) {
      for (let i = 0; i < 4; i += 1) {
        const value = jointsRad[i];
        const entry = joints.get('virtual_joint' + (i + 1));
        if (!entry || !Number.isFinite(value)) continue;
        const spin = new THREE.Quaternion().setFromAxisAngle(entry.axis, value);
        entry.pivot.quaternion.copy(entry.originQuaternion).multiply(spin);
      }
    }
    if (Number.isFinite(gripperM)) {
      for (const name of ['virtual_gripper_joint', 'virtual_gripper_right_joint']) {
        const entry = joints.get(name);
        if (!entry || entry.type !== 'prismatic') continue;
        let value = gripperM;
        if (entry.limits) {
          if (Number.isFinite(entry.limits.lower)) value = Math.max(entry.limits.lower, value);
          if (Number.isFinite(entry.limits.upper)) value = Math.min(entry.limits.upper, value);
        }
        entry.pivot.position.copy(entry.originPosition).addScaledVector(entry.axis, value);
      }
    }
  }

  function setDarkMode(dark) {
    root.traverse((obj) => {
      if (!obj.isMesh || !obj.material) return;
      for (const material of Array.isArray(obj.material) ? obj.material : [obj.material]) {
        if (!material.color) continue;
        if (!material.userData.baseColor) material.userData.baseColor = material.color.clone();
        if (dark) {
          material.color.copy(material.userData.baseColor).lerp(new THREE.Color(0xffffff), 0.4);
          if (material.emissive) material.emissive.copy(material.userData.baseColor).multiplyScalar(0.8);
        } else {
          material.color.copy(material.userData.baseColor);
          if (material.emissive) material.emissive.setRGB(0, 0, 0);
        }
      }
    });
  }

  function dispose() {
    root.traverse((obj) => {
      if (obj.isMesh && obj.material) obj.material.dispose?.();
    });
  }

  return { root, joints, groundZ, applyJoints, setDarkMode, dispose };
}

export async function loadRobotDescription(urdfUrl = '/api/robot/urdf', meshBase = '/api/robot/meshes/') {
  const res = await fetch(urdfUrl, { cache: 'no-cache' });
  if (!res.ok) throw new Error('robot description unavailable: ' + res.status);
  const xmlText = await res.text();
  return parseRobotDescription(xmlText, meshBase);
}
