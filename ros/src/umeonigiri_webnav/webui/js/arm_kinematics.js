// SPDX-License-Identifier: MIT
'use strict';

// Mirrors umeonigiri_webnav/arm_manual.hpp (fixed-J4 position IK).
const POSITION_TOLERANCE_M = 2e-4;
const PI = Math.PI;

export function wrapAnglePi(angle) {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

export function clampGripper(geometry, openingM) {
  const min = Number.isFinite(geometry?.gripper_min_m) ? geometry.gripper_min_m : 0.0;
  const max = Number.isFinite(geometry?.gripper_max_m) ? geometry.gripper_max_m : 0.04;
  if (!Number.isFinite(openingM)) return min;
  return Math.min(max, Math.max(min, openingM));
}

export function workspaceBounds(geometry) {
  const ws = geometry?.workspace;
  if (ws && ['min_x', 'max_x', 'min_y', 'max_y', 'min_z', 'max_z', 'max_reach'].every(
    (key) => Number.isFinite(ws[key]),
  )) {
    return ws;
  }
  const reach = geometry.l1 + geometry.l2 + geometry.l3;
  return {
    min_x: -reach,
    max_x: reach,
    min_y: -reach,
    max_y: reach,
    min_z: geometry.z0 - reach,
    max_z: geometry.z0 + reach,
    max_reach: reach,
  };
}

export function insideWorkspace(geometry, target) {
  if (!Array.isArray(target) || target.length < 3 || !target.slice(0, 3).every(Number.isFinite)) {
    return false;
  }
  const dx = target[0];
  const dy = target[1];
  const dz = target[2] - geometry.z0;
  const maxReach = geometry.l1 + geometry.l2 + geometry.l3;
  const minReach = Math.max(0, geometry.l1 - geometry.l2 - geometry.l3);
  const radiusSq = dx * dx + dy * dy + dz * dz;
  return radiusSq <= maxReach * maxReach + 1e-9 && radiusSq >= minReach * minReach - 1e-9;
}

export function clampToWorkspace(geometry, target) {
  const bounds = workspaceBounds(geometry);
  const clamp = (value, lo, hi) => Math.min(hi, Math.max(lo, value));
  let x = Number.isFinite(target?.[0]) ? target[0] : 0;
  let y = Number.isFinite(target?.[1]) ? target[1] : 0;
  let z = Number.isFinite(target?.[2]) ? target[2] : geometry.z0;
  x = clamp(x, bounds.min_x, bounds.max_x);
  y = clamp(y, bounds.min_y, bounds.max_y);
  z = clamp(z, bounds.min_z, bounds.max_z);
  const dz = z - geometry.z0;
  const radius = Math.hypot(x, y, dz);
  const maxReach = geometry.l1 + geometry.l2 + geometry.l3;
  const minReach = Math.max(0, geometry.l1 - geometry.l2 - geometry.l3);
  if (radius > maxReach && radius > 1e-9) {
    const scale = maxReach / radius;
    x *= scale;
    y *= scale;
    z = geometry.z0 + dz * scale;
  } else if (radius < minReach && radius > 1e-9) {
    const scale = minReach / radius;
    x *= scale;
    y *= scale;
    z = geometry.z0 + dz * scale;
  }
  return [x, y, z];
}

export function forwardKinematics(geometry, joints) {
  const [q0, q1, q2, q3] = joints;
  const q23 = q1 + q2;
  const q234 = q23 + q3;
  const r = geometry.l1 * Math.sin(q1)
    + geometry.l2 * Math.sin(q23)
    + geometry.l3 * Math.sin(q234);
  const z = geometry.z0
    + geometry.l1 * Math.cos(q1)
    + geometry.l2 * Math.cos(q23)
    + geometry.l3 * Math.cos(q234);
  return {
    x: r * Math.cos(q0),
    y: r * Math.sin(q0),
    z,
    pitch: wrapAnglePi(q234),
  };
}

export function solvePositionIkFixedJ4(geometry, target, q4, reference) {
  if (!geometry || !Array.isArray(target) || target.length < 3) return null;
  const [tx, ty, tz] = target;
  if (![tx, ty, tz, q4, geometry.z0, geometry.l1, geometry.l2, geometry.l3].every(Number.isFinite)
    || geometry.l1 <= 0 || geometry.l2 <= 0 || geometry.l3 < 0) {
    return null;
  }
  const limits = geometry.limits;
  if (!Array.isArray(limits) || limits.length < 4) return null;
  const q4Lo = limits[3][0];
  const q4Hi = limits[3][1];
  if (q4 < q4Lo - 1e-9 || q4 > q4Hi + 1e-9) return null;
  const j4 = Math.min(q4Hi, Math.max(q4Lo, q4));
  const rawR = Math.hypot(tx, ty);
  const hasRef = Array.isArray(reference) && reference.length >= 4
    && reference.slice(0, 4).every(Number.isFinite);
  const baseYaw = rawR < 1e-9 ? (hasRef ? reference[0] : 0.0) : Math.atan2(ty, tx);
  const yawCandidates = [
    [baseYaw, rawR],
    [wrapAnglePi(baseYaw + PI), -rawR],
  ];
  const dz = tz - geometry.z0;
  const A = geometry.l2 + geometry.l3 * Math.cos(j4);
  const B = geometry.l3 * Math.sin(j4);
  const Rsq = A * A + B * B;
  const [j1Lo, j1Hi] = limits[0];
  const [j2Lo, j2Hi] = limits[1];
  const [j3Lo, j3Hi] = limits[2];
  let best = null;
  let bestCost = Infinity;

  for (const [ycJ1, ycR] of yawCandidates) {
    if (ycJ1 < j1Lo - 1e-7 || ycJ1 > j1Hi + 1e-7) continue;
    const ps = ycR;
    const pz = dz;
    const P = ps * A - pz * B;
    const Q = ps * B + pz * A;
    const M = Math.hypot(P, Q);
    if (M < 1e-9) continue;
    const C = 0.5 * (ps * ps + pz * pz + Rsq - geometry.l1 * geometry.l1);
    const ratio = C / M;
    if (!Number.isFinite(ratio) || ratio < -1 - 1e-7 || ratio > 1 + 1e-7) continue;
    const alpha = Math.asin(Math.min(1, Math.max(-1, ratio)));
    const phi = Math.atan2(Q, P);
    const baseThetas = [alpha - phi, PI - alpha - phi];
    for (const baseTheta of baseThetas) {
      for (let k = -1; k <= 1; k += 1) {
        const theta = baseTheta + 2 * PI * k;
        const Rs = A * Math.sin(theta) + B * Math.cos(theta);
        const Rz = A * Math.cos(theta) - B * Math.sin(theta);
        const vs = ps - Rs;
        const vz = pz - Rz;
        const q2 = Math.atan2(vs, vz);
        const q3 = theta - q2;
        if (q2 < j2Lo - 1e-7 || q2 > j2Hi + 1e-7) continue;
        if (q3 < j3Lo - 1e-7 || q3 > j3Hi + 1e-7) continue;
        const candidate = [
          Math.min(j1Hi, Math.max(j1Lo, ycJ1)),
          Math.min(j2Hi, Math.max(j2Lo, q2)),
          Math.min(j3Hi, Math.max(j3Lo, q3)),
          j4,
        ];
        const fk = forwardKinematics(geometry, candidate);
        const err = Math.hypot(fk.x - tx, fk.y - ty, fk.z - tz);
        if (err > POSITION_TOLERANCE_M) continue;
        let cost = 0;
        if (hasRef) {
          for (let i = 0; i < 4; i += 1) {
            const d = candidate[i] - reference[i];
            cost += d * d;
          }
        } else {
          for (let i = 0; i < 4; i += 1) cost += candidate[i] * candidate[i];
        }
        if (cost < bestCost) {
          bestCost = cost;
          best = candidate;
        }
      }
    }
  }
  return best;
}

export function armJointPositions(geometry, joints) {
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
  return {
    points: [p0, point(r1, z1), point(r2, z2), point(r3, z3)],
    yaw: q0,
    wristAngle: q1 + q2 + q3,
  };
}
