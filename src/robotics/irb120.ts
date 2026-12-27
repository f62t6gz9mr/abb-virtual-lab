import type { JointAngles, Quat, Vec3 } from '../rapid/types';

/**
 * Exact ABB IRB 120-3/0.58 kinematic model (dimensions in millimeters, angles in degrees).
 *
 * Robot Base frame (standard ABB Z-up convention):
 *   +X: forward (toward front of workstation)
 *   +Y: left
 *   +Z: up
 *
 * At zero pose J = [0, 0, 0, 0, 0, 0]:
 *   - J1 at (0, 0, 0), rotates around +Z
 *   - J2 at (0, 0, 290), rotates around +Y (positive leans forward toward +X)
 *   - J3 at (0, 0, 560), rotates around +Y (positive pitches forearm down)
 *   - J4 axis at Z = 630 along +X, rotates around +X
 *   - J5 (wrist center) at (302, 0, 630), rotates around +Y (positive pitches flange down)
 *   - J6 flange (tool0) at (374, 0, 630), rotates around +X
 *   - tool0 frame at zero pose: +Z_tool = +X_base, +Y_tool = +Y_base, +X_tool = -Z_base
 *     So at J = [0, 0, 0, 0, 90, 0], tool0 points straight down (-Z_base).
 */

export const IRB120_PARAMS = {
  d1: 290, // Base to J2 height (mm)
  a2: 270, // J2 to J3 upper arm length (mm)
  a3: 70, // J3 to J4 vertical offset (mm)
  d4: 302, // J3 to J5 forearm length (mm)
  d6: 72, // J5 to tool0 flange length (mm)
  limits: [
    [-165, 165], // J1
    [-110, 110], // J2
    [-110, 70], // J3
    [-160, 160], // J4
    [-120, 120], // J5
    [-400, 400], // J6
  ] as Array<[number, number]>,
  maxSpeedDegS: [250, 250, 250, 320, 320, 420],
};

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

export type Mat3 = [
  number, number, number,
  number, number, number,
  number, number, number,
];

export interface Pose {
  pos: Vec3;
  rot: Mat3; // Row-major 3x3 rotation matrix
}

export function rotX(rad: number): Mat3 {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [1, 0, 0, 0, c, -s, 0, s, c];
}

export function rotY(rad: number): Mat3 {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [c, 0, s, 0, 1, 0, -s, 0, c];
}

export function rotZ(rad: number): Mat3 {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [c, -s, 0, s, c, 0, 0, 0, 1];
}

export function mulMat3(a: Mat3, b: Mat3): Mat3 {
  return [
    a[0] * b[0] + a[1] * b[3] + a[2] * b[6],
    a[0] * b[1] + a[1] * b[4] + a[2] * b[7],
    a[0] * b[2] + a[1] * b[5] + a[2] * b[8],
    a[3] * b[0] + a[4] * b[3] + a[5] * b[6],
    a[3] * b[1] + a[4] * b[4] + a[5] * b[7],
    a[3] * b[2] + a[4] * b[5] + a[5] * b[8],
    a[6] * b[0] + a[7] * b[3] + a[8] * b[6],
    a[6] * b[1] + a[7] * b[4] + a[8] * b[7],
    a[6] * b[2] + a[7] * b[5] + a[8] * b[8],
  ];
}

export function transposeMat3(m: Mat3): Mat3 {
  return [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];
}

export function mulMat3Vec(m: Mat3, v: Vec3): Vec3 {
  return {
    x: m[0] * v.x + m[1] * v.y + m[2] * v.z,
    y: m[3] * v.x + m[4] * v.y + m[5] * v.z,
    z: m[6] * v.x + m[7] * v.y + m[8] * v.z,
  };
}

export function quatToMat3(q: Quat): Mat3 {
  const n = Math.hypot(q.w, q.x, q.y, q.z) || 1;
  const w = q.w / n;
  const x = q.x / n;
  const y = q.y / n;
  const z = q.z / n;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
  ];
}

export function mat3ToQuat(m: Mat3): Quat {
  const tr = m[0] + m[4] + m[8];
  let w: number, x: number, y: number, z: number;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1.0) * 2;
    w = 0.25 * s;
    x = (m[7] - m[5]) / s;
    y = (m[2] - m[6]) / s;
    z = (m[3] - m[1]) / s;
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const s = Math.sqrt(1.0 + m[0] - m[4] - m[8]) * 2;
    w = (m[7] - m[5]) / s;
    x = 0.25 * s;
    y = (m[1] + m[3]) / s;
    z = (m[2] + m[6]) / s;
  } else if (m[4] > m[8]) {
    const s = Math.sqrt(1.0 + m[4] - m[0] - m[8]) * 2;
    w = (m[2] - m[6]) / s;
    x = (m[1] + m[3]) / s;
    y = 0.25 * s;
    z = (m[5] + m[7]) / s;
  } else {
    const s = Math.sqrt(1.0 + m[8] - m[0] - m[4]) * 2;
    w = (m[3] - m[1]) / s;
    x = (m[2] + m[6]) / s;
    y = (m[5] + m[7]) / s;
    z = 0.25 * s;
  }
  return { w, x, y, z };
}

export function slerpQuat(a: Quat, b: Quat, t: number): Quat {
  let dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  let bw = b.w, bx = b.x, by = b.y, bz = b.z;
  if (dot < 0) {
    dot = -dot;
    bw = -bw; bx = -bx; by = -by; bz = -bz;
  }
  if (dot > 0.9995) {
    const w = a.w + t * (bw - a.w);
    const x = a.x + t * (bx - a.x);
    const y = a.y + t * (by - a.y);
    const z = a.z + t * (bz - a.z);
    const n = Math.hypot(w, x, y, z) || 1;
    return { w: w / n, x: x / n, y: y / n, z: z / n };
  }
  const theta0 = Math.acos(Math.min(1, Math.max(-1, dot)));
  const sin0 = Math.sin(theta0);
  const s0 = Math.sin((1 - t) * theta0) / sin0;
  const s1 = Math.sin(t * theta0) / sin0;
  return {
    w: s0 * a.w + s1 * bw,
    x: s0 * a.x + s1 * bx,
    y: s0 * a.y + s1 * by,
    z: s0 * a.z + s1 * bz,
  };
}

/**
 * Forward Kinematics for ABB IRB 120:
 * Returns tool0 pose in Robot Base frame, or with optional tool TCP offset in tool0 frame.
 */
export function forwardKinematics(
  jointsDeg: JointAngles,
  toolOffset?: { trans: Vec3; rot: Quat }
): Pose {
  const [j1, j2, j3, j4, j5, j6] = jointsDeg.map((d) => d * DEG2RAD);
  const { d1, a2, a3, d4, d6 } = IRB120_PARAMS;

  const R1 = rotZ(j1);
  const R12 = mulMat3(R1, rotY(j2));
  const R123 = mulMat3(R12, rotY(j3));
  const R1234 = mulMat3(R123, rotX(j4));
  const R12345 = mulMat3(R1234, rotY(j5));
  const R123456 = mulMat3(R12345, rotX(j6));

  // Positions
  const pJ2: Vec3 = { x: 0, y: 0, z: d1 };
  const v23 = mulMat3Vec(R12, { x: 0, y: 0, z: a2 });
  const pJ3: Vec3 = { x: pJ2.x + v23.x, y: pJ2.y + v23.y, z: pJ2.z + v23.z };
  const v35 = mulMat3Vec(R123, { x: d4, y: 0, z: a3 });
  const pWC: Vec3 = { x: pJ3.x + v35.x, y: pJ3.y + v35.y, z: pJ3.z + v35.z };
  const v56 = mulMat3Vec(R12345, { x: d6, y: 0, z: 0 });
  const pFlange: Vec3 = { x: pWC.x + v56.x, y: pWC.y + v56.y, z: pWC.z + v56.z };

  // tool0 orientation: R123456 * Ry(+90 deg), so +Z_tool0 = +X_flange
  const Rtool0 = mulMat3(R123456, rotY(Math.PI / 2));

  if (!toolOffset) {
    return { pos: pFlange, rot: Rtool0 };
  }

  const tcpDelta = mulMat3Vec(Rtool0, toolOffset.trans);
  const tcpPos: Vec3 = {
    x: pFlange.x + tcpDelta.x,
    y: pFlange.y + tcpDelta.y,
    z: pFlange.z + tcpDelta.z,
  };
  const tcpRot = mulMat3(Rtool0, quatToMat3(toolOffset.rot));
  return { pos: tcpPos, rot: tcpRot };
}

export interface IKResult {
  ok: boolean;
  joints: JointAngles;
  reason?: 'out_of_reach' | 'joint_limit' | 'singularity';
  detail?: string;
  limitViolations?: Array<{ axis: number; value: number; min: number; max: number }>;
  nearSingularity?: boolean;
}

function wrapDeg(deg: number): number {
  let d = ((deg + 180) % 360 + 360) % 360 - 180;
  return d;
}

function nearestEquivalent(angleDeg: number, refDeg: number, min: number, max: number): number {
  let best = angleDeg;
  let bestDist = Infinity;
  for (const k of [-2, -1, 0, 1, 2]) {
    const cand = angleDeg + k * 360;
    if (cand >= min && cand <= max) {
      const dist = Math.abs(cand - refDeg);
      if (dist < bestDist) {
        bestDist = dist;
        best = cand;
      }
    }
  }
  return best;
}

/**
 * Exact Analytical Inverse Kinematics for ABB IRB 120 (spherical wrist decoupling).
 * Chooses the valid solution closest to `seedJoints` while checking all joint limits & singularities.
 */
export function inverseKinematics(
  targetPos: Vec3,
  targetRotQuat: Quat,
  seedJoints: JointAngles = [0, 0, 0, 0, 90, 0],
  toolOffset?: { trans: Vec3; rot: Quat }
): IKResult {
  const { d1, a2, a3, d4, d6, limits } = IRB120_PARAMS;

  const R_tcp = quatToMat3(targetRotQuat);

  // Convert TCP target to tool0 target
  let R_tool0: Mat3;
  let pFlange: Vec3;
  if (toolOffset) {
    const R_t = quatToMat3(toolOffset.rot);
    R_tool0 = mulMat3(R_tcp, transposeMat3(R_t));
    const offsetBase = mulMat3Vec(R_tool0, toolOffset.trans);
    pFlange = {
      x: targetPos.x - offsetBase.x,
      y: targetPos.y - offsetBase.y,
      z: targetPos.z - offsetBase.z,
    };
  } else {
    R_tool0 = R_tcp;
    pFlange = { ...targetPos };
  }

  // R_flange (R123456) = R_tool0 * Ry(-90 deg)
  const R_flange = mulMat3(R_tool0, rotY(-Math.PI / 2));

  // Wrist center: pWC = pFlange - d6 * X_flange (first column of R_flange)
  const pWC: Vec3 = {
    x: pFlange.x - d6 * R_flange[0],
    y: pFlange.y - d6 * R_flange[3],
    z: pFlange.z - d6 * R_flange[6],
  };

  // Forearm effective length & offset angle
  const L3 = Math.hypot(d4, a3); // ~310.006 mm
  const phi = Math.atan2(a3, d4); // ~13.05 deg

  const rXY = Math.hypot(pWC.x, pWC.y);
  const zRel = pWC.z - d1;
  const distWC = Math.hypot(rXY, zRel);
  const maxReach = a2 + L3;
  const minReach = Math.abs(a2 - L3);

  if (distWC > maxReach - 1e-4 || distWC < minReach + 1e-4) {
    return {
      ok: false,
      joints: seedJoints,
      reason: 'out_of_reach',
      detail: `目标点腕部中心距离 ${distWC.toFixed(1)} mm，超出 IRB 120 有效工作半径（${minReach.toFixed(0)}~${maxReach.toFixed(0)} mm）`,
    };
  }

  const candidates: JointAngles[] = [];
  const j1Base = rXY < 1e-4 ? seedJoints[0] * DEG2RAD : Math.atan2(pWC.y, pWC.x);

  // Two shoulder configurations: normal (r > 0) and flipped (j1 + pi, r < 0)
  for (const shoulderFlip of [false, true]) {
    const j1Rad = shoulderFlip ? j1Base + Math.PI : j1Base;
    const r = shoulderFlip ? -rXY : rXY;
    const s = zRel;

    const cosGamma = (r * r + s * s - a2 * a2 - L3 * L3) / (2 * a2 * L3);
    if (cosGamma < -1 - 1e-6 || cosGamma > 1 + 1e-6) continue;
    const clampedCos = Math.max(-1, Math.min(1, cosGamma));
    const gamma = Math.acos(clampedCos);

    // Two elbow configurations: elbow-up & elbow-down
    for (const elbowSign of [1, -1]) {
      // With our convention:
      // r = a2 * sin(j2) + L3 * cos(j2 + j3 - phi)
      // s = a2 * cos(j2) - L3 * sin(j2 + j3 - phi)
      // Let alpha = j2 + j3 - phi = j2 + (j3 - phi).
      // Notice cos(alpha) = sin(j2 + (pi/2 + j3 - phi)), -sin(alpha) = cos(j2 + (pi/2 + j3 - phi)).
      // Let beta = pi/2 + j3 - phi:
      // r = a2*sin(j2) + L3*sin(j2 + beta)
      // s = a2*cos(j2) + L3*cos(j2 + beta)
      // Therefore: r^2 + s^2 = a2^2 + L3^2 + 2*a2*L3*cos(beta) => beta = elbowSign * gamma!
      const beta = elbowSign * gamma;
      const j3Rad = beta - Math.PI / 2 + phi;

      const k1 = a2 + L3 * Math.cos(beta);
      const k2 = L3 * Math.sin(beta);
      // r = k1*sin(j2) + k2*cos(j2), s = k1*cos(j2) - k2*sin(j2)
      const j2Rad = Math.atan2(r, s) - Math.atan2(k2, k1);

      // Compute R123^T * R_flange = Rx(j4) * Ry(j5) * Rx(j6)
      const R123 = mulMat3(mulMat3(rotZ(j1Rad), rotY(j2Rad)), rotY(j3Rad));
      const Rw = mulMat3(transposeMat3(R123), R_flange);

      // Rx(j4)*Ry(j5)*Rx(j6):
      // [ c5,          s5*s6,               s5*c6              ]
      // [ s4*s5,       c4*c6 - s4*c5*s6,   -c4*s6 - s4*c5*c6  ]
      // [-c4*s5,       s4*c6 + c4*c5*s6,   -s4*s6 + c4*c5*c6  ]
      const c5 = Math.max(-1, Math.min(1, Rw[0]));
      const sin5Mag = Math.hypot(Rw[1], Rw[2]);

      for (const wristSign of [1, -1]) {
        let j4Rad: number;
        let j5Rad: number;
        let j6Rad: number;

        if (sin5Mag < 1e-4) {
          // Wrist singularity: J5 ≈ 0 (or 180)
          j5Rad = c5 >= 0 ? 0 : Math.PI;
          j4Rad = seedJoints[3] * DEG2RAD;
          // At j5 = 0: Rx(j4 + j6) = Rw => Rw[4] = cos(j4+j6), Rw[7] = sin(j4+j6)
          const sum46 = Math.atan2(Rw[7], Rw[4]);
          j6Rad = c5 >= 0 ? sum46 - j4Rad : j4Rad - sum46;
        } else {
          j5Rad = wristSign * Math.atan2(sin5Mag, c5);
          if (wristSign > 0) {
            j4Rad = Math.atan2(Rw[3], -Rw[6]);
            j6Rad = Math.atan2(Rw[1], Rw[2]);
          } else {
            j4Rad = Math.atan2(-Rw[3], Rw[6]);
            j6Rad = Math.atan2(-Rw[1], -Rw[2]);
          }
        }

        const q: JointAngles = [
          wrapDeg(j1Rad * RAD2DEG),
          wrapDeg(j2Rad * RAD2DEG),
          wrapDeg(j3Rad * RAD2DEG),
          wrapDeg(j4Rad * RAD2DEG),
          wrapDeg(j5Rad * RAD2DEG),
          nearestEquivalent(wrapDeg(j6Rad * RAD2DEG), seedJoints[5], limits[5][0], limits[5][1]),
        ];
        candidates.push(q);
      }
    }
  }

  let bestValid: JointAngles | null = null;
  let bestValidCost = Infinity;
  let closestInvalid: JointAngles | null = null;
  let closestInvalidCost = Infinity;

  const weights = [1.2, 1.5, 1.5, 0.7, 0.8, 0.4];

  for (const cand of candidates) {
    const violations = checkJointLimits(cand);
    const cost = cand.reduce((acc, v, i) => acc + weights[i] * Math.abs(v - seedJoints[i]), 0);
    if (violations.length === 0) {
      if (cost < bestValidCost) {
        bestValidCost = cost;
        bestValid = cand;
      }
    } else if (cost < closestInvalidCost) {
      closestInvalidCost = cost;
      closestInvalid = cand;
    }
  }

  if (bestValid) {
    const nearSingularity = Math.abs(bestValid[4]) < 3.0;
    return {
      ok: true,
      joints: bestValid,
      nearSingularity,
    };
  }

  if (closestInvalid) {
    const violations = checkJointLimits(closestInvalid);
    const desc = violations
      .map((v) => `J${v.axis}=${v.value.toFixed(1)}°(限位 ${v.min}°~${v.max}°)`)
      .join('、');
    return {
      ok: false,
      joints: closestInvalid,
      reason: 'joint_limit',
      detail: `目标点逆解超出关节限位：${desc}`,
      limitViolations: violations,
    };
  }

  return {
    ok: false,
    joints: seedJoints,
    reason: 'out_of_reach',
    detail: '目标点无法求解有效逆运动学姿态',
  };
}

export function checkJointLimits(
  joints: JointAngles
): Array<{ axis: number; value: number; min: number; max: number }> {
  const out: Array<{ axis: number; value: number; min: number; max: number }> = [];
  for (let i = 0; i < 6; i++) {
    const [min, max] = IRB120_PARAMS.limits[i];
    if (joints[i] < min - 0.01 || joints[i] > max + 0.01) {
      out.push({ axis: i + 1, value: joints[i], min, max });
    }
  }
  return out;
}

export interface LinkSkeletonPoints {
  j2: Vec3;
  j3: Vec3;
  j4: Vec3;
  forearmMid: Vec3;
  j5: Vec3;
  j6: Vec3;
  tcp: Vec3;
}

/**
 * Computes 3D positions (robot base frame, mm) of every major IRB 120 link node
 * for real-time anti-clipping collision checks (tabletop, fixtures, self-collision).
 */
export function computeLinkPositions(
  joints: JointAngles,
  toolOffset?: { trans: Vec3; rot: Quat }
): LinkSkeletonPoints {
  const { d1, a2, a3, d4, d6 } = IRB120_PARAMS;
  const r = joints.map((d) => d * DEG2RAD);

  const R1 = rotZ(r[0]);
  const R12 = mulMat3(R1, rotY(r[1]));
  const R123 = mulMat3(R12, rotY(r[2]));
  const R1234 = mulMat3(R123, rotX(r[3]));
  const R12345 = mulMat3(R1234, rotY(r[4]));

  const add = (a: Vec3, b: Vec3): Vec3 => ({ x: a.x + b.x, y: a.y + b.y, z: a.z + b.z });

  const j2: Vec3 = { x: 0, y: 0, z: d1 };
  const j3 = add(j2, mulMat3Vec(R12, { x: 0, y: 0, z: a2 }));
  const j4 = add(j3, mulMat3Vec(R123, { x: 0, y: 0, z: a3 }));
  const forearmMid = add(j4, mulMat3Vec(R123, { x: d4 * 0.5, y: 0, z: 0 }));
  const j5 = add(j4, mulMat3Vec(R123, { x: d4, y: 0, z: 0 }));
  const j6 = add(j5, mulMat3Vec(R12345, { x: d6, y: 0, z: 0 }));
  const fk = forwardKinematics(joints, toolOffset);

  return { j2, j3, j4, forearmMid, j5, j6, tcp: fk.pos };
}

function pointToSegmentDist(p: Vec3, a: Vec3, b: Vec3): number {
  const abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
  const apx = p.x - a.x, apy = p.y - a.y, apz = p.z - a.z;
  const abLenSq = abx * abx + aby * aby + abz * abz;
  const t = abLenSq > 1e-6 ? Math.max(0, Math.min(1, (apx * abx + apy * aby + apz * abz) / abLenSq)) : 0;
  return Math.hypot(p.x - (a.x + abx * t), p.y - (a.y + aby * t), p.z - (a.z + abz * t));
}

export interface PoseCollisionCheck {
  collided: boolean;
  reason?: string;
  point?: Vec3;
}

/**
 * Real-time anti-clipping collision check for manual jogging and 3D direct arm dragging.
 * Checks full link chain against workbench tabletop, robot base column, upper-arm self-collision,
 * and raised workstation fixture surfaces (glue learning board & pallet table).
 */
export function checkPoseCollision(
  joints: JointAngles,
  toolOffset?: { trans: Vec3; rot: Quat },
  tableSurfaceZ = -12
): PoseCollisionCheck {
  const pts = computeLinkPositions(joints, toolOffset);

  // 1. Tabletop surface clearance for all moving links & TCP
  const linkChecks: Array<{ name: string; p: Vec3; clearance: number }> = [
    { name: '大臂肘部 (J3)', p: pts.j3, clearance: 62 },
    { name: '小臂肩部 (J4)', p: pts.j4, clearance: 56 },
    { name: '小臂中段', p: pts.forearmMid, clearance: 52 },
    { name: '手腕 (J5)', p: pts.j5, clearance: 48 },
    { name: '末端法兰 (J6)', p: pts.j6, clearance: 34 },
    { name: '末端工具 TCP', p: pts.tcp, clearance: 4 },
  ];

  for (const item of linkChecks) {
    if (item.p.z < tableSurfaceZ + item.clearance) {
      return {
        collided: true,
        reason: `${item.name} 即将触碰工作台面（已防穿模拦截）`,
        point: item.p,
      };
    }
  }

  // 2. Robot base cylinder self-collision check
  const baseChecks: Array<{ name: string; p: Vec3; rad: number; maxZ: number }> = [
    { name: '手腕 (J5)', p: pts.j5, rad: 112, maxZ: 285 },
    { name: '末端法兰 (J6)', p: pts.j6, rad: 108, maxZ: 270 },
    { name: '末端工具 TCP', p: pts.tcp, rad: 105, maxZ: 255 },
  ];
  for (const item of baseChecks) {
    if (Math.hypot(item.p.x, item.p.y) < item.rad && item.p.z < item.maxZ) {
      return {
        collided: true,
        reason: `${item.name} 即将与机器人底座发生自干涉（已防穿模拦截）`,
        point: item.p,
      };
    }
  }

  // 3. Upper-arm fold self-collision (tool/flange hitting J2-J3 upper arm)
  if (
    pointToSegmentDist(pts.tcp, pts.j2, pts.j3) < 72 ||
    pointToSegmentDist(pts.j6, pts.j2, pts.j3) < 76
  ) {
    return {
      collided: true,
      reason: '末端即将与机械臂大臂发生自碰撞（已防穿模拦截）',
      point: pts.tcp,
    };
  }

  // 4. Raised workstation fixtures (calibrated from MK-RKH01-00-00 STEP)
  const checkFixture = (
    label: string,
    xMin: number,
    xMax: number,
    yMin: number,
    yMax: number,
    topZ: number
  ): PoseCollisionCheck | null => {
    const tests: Array<{ p: Vec3; pad: number }> = [
      { p: pts.tcp, pad: -3 },
      { p: pts.j6, pad: 14 },
      { p: pts.j5, pad: 32 },
    ];
    for (const t of tests) {
      if (t.p.x >= xMin && t.p.x <= xMax && t.p.y >= yMin && t.p.y <= yMax && t.p.z < topZ + t.pad) {
        return {
          collided: true,
          reason: `机械臂即将触碰「${label}」表面（已防穿模拦截）`,
          point: t.p,
        };
      }
    }
    return null;
  };

  // Glue learning board (RKH01-03-01) & Pallet table (RKH01-04-03)
  const boardHit = checkFixture('涂胶学习板 RKH01-03', -172, 72, 238, 628, 130);
  if (boardHit) return boardHit;

  const palletHit = checkFixture('码垛台 RKH01-04', 120, 206, -448, -268, 126);
  if (palletHit) return palletHit;

  return { collided: false };
}

/**
 * Finds the farthest collision-free joint pose along [fromJoints -> toJoints] via binary search,
 * so sliders and drag handles stop smoothly right on the physical surface instead of clipping through.
 */
export function clampJointsToSafeBoundary(
  fromJoints: JointAngles,
  toJoints: JointAngles,
  toolOffset?: { trans: Vec3; rot: Quat },
  tableSurfaceZ = -12
): { joints: JointAngles; hitReason?: string } {
  const direct = checkPoseCollision(toJoints, toolOffset, tableSurfaceZ);
  if (!direct.collided) {
    return { joints: toJoints };
  }

  // If starting pose was already invalid, keep safe fallback
  if (checkPoseCollision(fromJoints, toolOffset, tableSurfaceZ).collided) {
    return { joints: fromJoints, hitReason: direct.reason };
  }

  let lo = 0;
  let hi = 1;
  let best: JointAngles = fromJoints;
  for (let i = 0; i < 8; i++) {
    const mid = (lo + hi) * 0.5;
    const cand = fromJoints.map((v, idx) => v + (toJoints[idx] - v) * mid) as JointAngles;
    if (!checkPoseCollision(cand, toolOffset, tableSurfaceZ).collided) {
      best = cand;
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return { joints: best, hitReason: direct.reason };
}
