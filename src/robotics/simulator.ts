import type {
  Diagnostic,
  ExecutionCommand,
  IOState,
  JointAngles,
  MotionCommand,
  RobTarget,
  SimulationResult,
  TaskEvaluation,
  ToolData,
  TrajectorySample,
  Vec3,
  WObjData,
} from '../rapid/types';
import {
  checkJointLimits,
  forwardKinematics,
  inverseKinematics,
  mat3ToQuat,
  mulMat3,
  mulMat3Vec,
  quatToMat3,
  slerpQuat,
} from './irb120';

export interface WorkpieceInit {
  id: string;
  label: string;
  pos: Vec3; // Robot base frame (mm) at cylinderStroke = 0
  color: string;
  shape:
    | 'box'
    | 'cylinder'
    | 'h_block'
    | 'shape_circle'
    | 'shape_rect_wide'
    | 'shape_square'
    | 'shape_rect_tall'
    | 'shape_triangle';
  onCylinderRack?: boolean;
}

export interface SimulatorSceneConfig {
  tableSurfaceZ: number; // Robot base frame Z (mm) below which TCP collides with bench
  boardCenter: Vec3;
  boardArrayOrigin: Vec3;
  tcpNeedleTip: Vec3;
  palletPickPos: Vec3;
  chuteDropPos: Vec3;
  palletPlaceOrigin: Vec3;
  cylinderPickOrigin: Vec3;
  cylinderStrokeMm: number;
  toolRackSlots?: Partial<Record<ToolData['toolType'], Vec3>>;
  workpieces: WorkpieceInit[];
}

export interface TaskEvaluator {
  evaluate: (samples: TrajectorySample[], diagnostics: Diagnostic[], cfg: SimulatorSceneConfig) => TaskEvaluation;
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

function lerpVec3(a: Vec3, b: Vec3, t: number): Vec3 {
  return {
    x: a.x + (b.x - a.x) * t,
    y: a.y + (b.y - a.y) * t,
    z: a.z + (b.z - a.z) * t,
  };
}

function lerpJoints(a: JointAngles, b: JointAngles, t: number): JointAngles {
  return [
    a[0] + (b[0] - a[0]) * t,
    a[1] + (b[1] - a[1]) * t,
    a[2] + (b[2] - a[2]) * t,
    a[3] + (b[3] - a[3]) * t,
    a[4] + (b[4] - a[4]) * t,
    a[5] + (b[5] - a[5]) * t,
  ];
}

function transformTargetToBase(rt: RobTarget, wobj?: WObjData): { pos: Vec3; rot: RobTarget['rot'] } {
  if (!wobj) return { pos: { ...rt.trans }, rot: { ...rt.rot } };
  const Ru = quatToMat3(wobj.uframe.rot);
  const Ro = quatToMat3(wobj.oframe.rot);
  const Rw = mulMat3(Ru, Ro);

  const oInU = mulMat3Vec(Ru, wobj.oframe.trans);
  const pW: Vec3 = {
    x: wobj.uframe.trans.x + oInU.x,
    y: wobj.uframe.trans.y + oInU.y,
    z: wobj.uframe.trans.z + oInU.z,
  };

  const pInBase = mulMat3Vec(Rw, rt.trans);
  return {
    pos: { x: pW.x + pInBase.x, y: pW.y + pInBase.y, z: pW.z + pInBase.z },
    rot: mat3ToQuat(mulMat3(Rw, quatToMat3(rt.rot))),
  };
}

/**
 * Sample circular arc through p0 -> p1 (via) -> p2 (end).
 * Returns null if points are collinear or degenerate.
 */
function buildArcSampler(p0: Vec3, p1: Vec3, p2: Vec3): ((t: number) => Vec3) | null {
  const ux = p1.x - p0.x, uy = p1.y - p0.y, uz = p1.z - p0.z;
  const vx = p2.x - p0.x, vy = p2.y - p0.y, vz = p2.z - p0.z;

  const uLen = Math.hypot(ux, uy, uz);
  if (uLen < 1e-3) return null;
  const ex = ux / uLen, ey = uy / uLen, ez = uz / uLen;

  // Normal n = u x v
  const nx = uy * vz - uz * vy;
  const ny = uz * vx - ux * vz;
  const nz = ux * vy - uy * vx;
  const nLen = Math.hypot(nx, ny, nz);
  if (nLen < 1e-2) return null; // collinear

  const zx = nx / nLen, zy = ny / nLen, zz = nz / nLen;
  // Local Y axis = z x e
  const yx = zy * ez - zz * ey;
  const yy = zz * ex - zx * ez;
  const yz = zx * ey - zy * ex;

  // 2D coords of p0=(0,0), p1=(x1,0), p2=(x2,y2)
  const x1 = uLen;
  const x2 = vx * ex + vy * ey + vz * ez;
  const y2 = vx * yx + vy * yy + vz * yz;
  if (Math.abs(y2) < 1e-3) return null;

  const cx = x1 / 2;
  const cy = (x2 * x2 + y2 * y2 - x1 * x2) / (2 * y2);
  const R = Math.hypot(cx, cy);
  if (R > 5000) return null;

  const a0 = Math.atan2(0 - cy, 0 - cx);
  let a1 = Math.atan2(0 - cy, x1 - cx);
  let a2 = Math.atan2(y2 - cy, x2 - cx);

  // Unwrap angles so a0 -> a1 -> a2 goes monotonically through a1
  const normAngle = (a: number, ref: number) => {
    while (a - ref > Math.PI) a -= 2 * Math.PI;
    while (a - ref < -Math.PI) a += 2 * Math.PI;
    return a;
  };
  a1 = normAngle(a1, a0);
  a2 = normAngle(a2, a1);

  return (t: number) => {
    const a = a0 + (a2 - a0) * t;
    const lx = cx + R * Math.cos(a);
    const ly = cy + R * Math.sin(a);
    return {
      x: p0.x + lx * ex + ly * yx,
      y: p0.y + lx * ey + ly * yy,
      z: p0.z + lx * ez + ly * yz,
    };
  };
}

export function simulateCommands(
  commands: ExecutionCommand[],
  initialDiagnostics: Diagnostic[],
  tools: Map<string, ToolData>,
  wobjs: Map<string, WObjData>,
  sceneCfg: SimulatorSceneConfig,
  initialJoints: JointAngles = [0, 0, 0, 0, 90, 0],
  evaluator?: TaskEvaluator,
  initialTool: ToolData['toolType'] = 'none'
): SimulationResult {
  const diagnostics: Diagnostic[] = [...initialDiagnostics];
  const samples: TrajectorySample[] = [];
  const logs: Array<{ line: number; text: string }> = [];

  const hasFatalStaticError = diagnostics.some((d) => d.severity === 'error');
  const io: IOState = {
    do_suction: false,
    do_gripper: false,
    do_glue: false,
    do_drill: false,
    do_clamp: false,
    do_tool_lock: initialTool !== 'none',
    do_cylinder: false,
  };

  const initialToolVarMap: Record<ToolData['toolType'], string> = {
    none: 'tool0',
    glue_pen: 'tool_pen',
    suction: 'tool_suction',
    gripper: 'tool_gripper',
    drill: 'tool_drill',
  };

  let curJoints: JointAngles = [...initialJoints] as JointAngles;
  let activeToolName = initialToolVarMap[initialTool] || 'tool0';
  let activeToolType: ToolData['toolType'] = initialTool;
  const rackToolsPresent: Record<ToolData['toolType'], boolean> = {
    none: false,
    glue_pen: initialTool !== 'glue_pen',
    suction: initialTool !== 'suction',
    gripper: initialTool !== 'gripper',
    drill: initialTool !== 'drill',
  };
  let curTime = 0;
  let prevSampleTime = 0;
  let cylinderStroke = 0; // 0 = retracted right, 1 = pulled left by cylinderStrokeMm

  const wpPos: Record<string, Vec3> = {};
  const wpBasePos: Record<string, Vec3> = {};
  const wpShapes: Record<string, WorkpieceInit['shape']> = {};
  const onRackIds = new Set<string>();
  const slidingOnChute = new Map<string, { targetY: number; vy: number }>();
  const physicsBodies = new Map<string, { vx: number; vy: number; vz: number; bounces: number }>();

  const getWorkpieceDims = (id: string): { halfHeight: number; halfFootprint: number } => {
    const shape = wpShapes[id] ?? 'box';
    if (shape.startsWith('shape_')) {
      return { halfHeight: 4.0, halfFootprint: 8.0 };
    }
    if (shape === 'h_block') {
      // Matches createHBlockGeometry() in scene.ts: depth 11mm + 2*0.8mm bevel = 12.6mm tall, 31.6x31.6mm footprint
      return { halfHeight: 6.3, halfFootprint: 15.8 };
    }
    if (shape === 'cylinder') {
      // Matches CylinderGeometry(0.017, 0.017, 0.018): D=34mm, H=18mm
      return { halfHeight: 9.0, halfFootprint: 17.0 };
    }
    // Matches BoxGeometry(0.032, 0.018, 0.032): 32x32x18mm
    return { halfHeight: 9.0, halfFootprint: 16.0 };
  };

  // Exact world-plane transform for Tray B (bare aluminum plate top after stripping baked blocks, tilted +9.564° around world Z):
  // Y_plate = 0.168495 * X_w + 0.000205 * Z_w + 0.715523
  const TRAY_B_TILT_RAD = Math.atan(0.168495); // +0.16693 rad (+9.564°)
  const isOverTrayA = (p: Vec3): boolean =>
    p.x >= 299 && p.x <= 400 && p.y >= 239 && p.y <= 340;
  const isOverTrayB = (p: Vec3): boolean =>
    p.x >= 231 && p.x <= 467 && p.y >= 355 && p.y <= 468;
  const trayBSurfaceZ = (p: Vec3): number =>
    (0.168495 * (p.y * 0.001 + 0.1395) + 0.000205 * (p.x * 0.001 - 0.1195) + 0.715523 - 0.7165) * 1000;

  const isOnChuteZone = (p: Vec3): boolean =>
    Math.abs(p.x - 71.3) < 42 && p.y >= -485 && p.y <= -225;

  const isOverBoard = (p: Vec3): boolean =>
    p.x >= -180 && p.x <= 80 && p.y >= 230 && p.y <= 640;

  const isOverPallet = (p: Vec3): boolean =>
    p.x >= 115 && p.x <= 225 && p.y >= -455 && p.y <= -260;

  const isOverCylinderRackDeck = (p: Vec3, stroke: number): boolean => {
    const rackCenterY = sceneCfg.cylinderPickOrigin.y + sceneCfg.cylinderStrokeMm * (1 - stroke);
    return (
      p.x >= sceneCfg.cylinderPickOrigin.x - 24 &&
      p.x <= sceneCfg.cylinderPickOrigin.x + 275 &&
      Math.abs(p.y - rackCenterY) <= 26
    );
  };

  const computeBaseSurfaceZ = (p: Vec3): number => {
    if (isOverBoard(p)) return sceneCfg.boardCenter.z; // 132.0 mm
    if (isOverPallet(p)) return 128.0; // Exact CAD palletTableBounds max Y_w = 0.8445 -> z_r = 128.0 mm
    if (isOverTrayA(p)) return 49.5; // Exact Tray A inner floor Y_w = 0.7660 -> z_r = 49.5 mm
    if (isOverTrayB(p)) return trayBSurfaceZ(p); // Exact Tray B 8.99° tilted top plane
    if (isOverCylinderRackDeck(p, cylinderStroke)) return 166.0; // Deck plate top (H-block center = 172.3 mm)
    return 0.0; // Workbench aluminum extrusion top plane (z_r = 0.0 mm)
  };

  interface SupportInfo {
    surfaceZ: number;
    supportId: string | null;
    supportDx: number;
    supportDy: number;
    supportThresh: number;
    onStationBase: boolean;
  }

  const computeSupportInfo = (id: string, pos: Vec3, useCurrentZ = false): SupportInfo => {
    const myDims = getWorkpieceDims(id);
    const baseZ = computeBaseSurfaceZ(pos);
    let surfaceZ = baseZ;
    let supportId: string | null = null;
    let supportDx = 0;
    let supportDy = 0;
    let supportThresh = 1;

    for (const [oid, opos] of Object.entries(wpPos)) {
      if (oid === id || oid === heldWorkpieceId || slidingOnChute.has(oid)) continue;
      if (isOnChuteZone(opos)) continue;
      const oDims = getWorkpieceDims(oid);
      const overlapThresh = (myDims.halfFootprint + oDims.halfFootprint) * 0.84;
      const dx = pos.x - opos.x;
      const dy = pos.y - opos.y;
      if (Math.abs(dx) < overlapThresh && Math.abs(dy) < overlapThresh) {
        const oZ = useCurrentZ ? opos.z : (physicsBodies.has(oid) ? opos.z : opos.z);
        // Only treat as supporting surface if the lower block sits below this block (allow slight overlap lift)
        if (oZ <= pos.z + 10) {
          const topZ = oZ + oDims.halfHeight;
          if (topZ > surfaceZ) {
            surfaceZ = topZ;
            supportId = oid;
            supportDx = dx;
            supportDy = dy;
            supportThresh = overlapThresh;
          }
        }
      }
    }

    return {
      surfaceZ,
      supportId,
      supportDx,
      supportDy,
      supportThresh,
      onStationBase: isOverBoard(pos) || isOverPallet(pos),
    };
  };

  const wakeWorkpiecesAbove = (removedId: string, removedPos: Vec3) => {
    const rDims = getWorkpieceDims(removedId);
    for (const [oid, opos] of Object.entries(wpPos)) {
      if (oid === removedId || oid === heldWorkpieceId || onRackIds.has(oid) || slidingOnChute.has(oid)) continue;
      if (isOnChuteZone(opos)) continue;
      const oDims = getWorkpieceDims(oid);
      const thresh = (rDims.halfFootprint + oDims.halfFootprint) * 0.92;
      if (
        Math.abs(opos.x - removedPos.x) < thresh &&
        Math.abs(opos.y - removedPos.y) < thresh &&
        opos.z > removedPos.z - 2
      ) {
        if (!physicsBodies.has(oid)) {
          physicsBodies.set(oid, { vx: 0, vy: 0, vz: 0, bounces: 0 });
        }
      }
    }
  };

  for (const w of sceneCfg.workpieces) {
    wpPos[w.id] = { ...w.pos };
    wpBasePos[w.id] = { ...w.pos };
    wpShapes[w.id] = w.shape;
    if (w.onCylinderRack) onRackIds.add(w.id);
  }
  let heldWorkpieceId: string | null = null;
  let lastSuctionOnTime = -999;
  let suctionWaitWarned = false;
  let glueAirDragWarned = false;

  // Chute surface Z height (mm in robot base frame) as a function of robot Y (mm)
  // Exact CAD floor: y=-469.5 -> z=246.0, y=-239.5 -> z=88.0 (slope ≈ 34.5°, ramp floor sits cleanly below top rail)
  const CHUTE_TILT_RAD = -0.56; // -32.1° around world Z (flush with inclined chute ramp)
  const chuteSurfaceZ = (yMm: number): number => {
    const t = Math.max(0, Math.min(1, (-239.5 - yMm) / (-239.5 - -469.5)));
    return 88.0 + t * (246.0 - 88.0);
  };

  const wpTilts: Record<string, number> = {};
  for (const w of sceneCfg.workpieces) {
    // Any workpiece starting on the left chute starts tilted flush with the ramp!
    const onChute = Math.abs(w.pos.x - 71.3) < 35 && w.pos.y >= -480 && w.pos.y <= -230;
    wpTilts[w.id] = onChute ? CHUTE_TILT_RAD : 0;
  }

  const advancePhysics = (rawDt: number) => {
    if (rawDt <= 0) return;
    // Fixed-timestep substepping keeps drops, bounces, overhang slides, and stacking rock-solid & jitter-free
    const totalDt = Math.min(rawDt, 0.25);
    const subSteps = Math.max(1, Math.ceil(totalDt / (1 / 120)));
    const dt = totalDt / subSteps;

    const gravity = 5200; // mm/s^2 (weighty, realistic, crisp settling)
    const chuteAccel = 2400; // g * sin(32°) scaled for crisp chute feed
    const chuteMaxSpeed = 280;

    for (let step = 0; step < subSteps; step++) {
      // 1. Smooth pneumatic cylinder motion (~0.45s full stroke)
      const targetStroke = io.do_cylinder ? 1 : 0;
      const maxStep = dt * 2.25;
      if (Math.abs(targetStroke - cylinderStroke) <= maxStep) {
        cylinderStroke = targetStroke;
      } else {
        cylinderStroke += Math.sign(targetStroke - cylinderStroke) * maxStep;
      }

      // Move all workpieces resting on the sliding cylinder rack
      for (const id of onRackIds) {
        const base = wpBasePos[id];
        if (base) {
          wpPos[id] = {
            x: base.x,
            y: base.y - sceneCfg.cylinderStrokeMm * cylinderStroke,
            z: base.z,
          };
          wpTilts[id] = 0;
        }
      }

      // 2. Gravity-accelerated slide for workpieces moving down the inclined chute
      for (const [id, slide] of slidingOnChute.entries()) {
        const p = wpPos[id];
        if (!p) {
          slidingOnChute.delete(id);
          continue;
        }
        slide.vy = Math.min(chuteMaxSpeed, slide.vy + chuteAccel * dt);
        const nextY = Math.min(slide.targetY, p.y + slide.vy * dt);
        p.y = nextY;
        p.x = 71.3;
        p.z = chuteSurfaceZ(nextY) + 12;
        const curTilt = wpTilts[id] ?? CHUTE_TILT_RAD;
        wpTilts[id] = curTilt + (CHUTE_TILT_RAD - curTilt) * Math.min(1, dt * 16);
        if (nextY >= slide.targetY - 0.1) {
          p.y = slide.targetY;
          p.z = chuteSurfaceZ(slide.targetY) + 12;
          wpTilts[id] = CHUTE_TILT_RAD;
          slidingOnChute.delete(id);
        }
      }

      // 3. Stable rigid-body settling physics (gravity + single micro-bounce + overhang tip-off + self-leveling)
      for (const [id, body] of physicsBodies.entries()) {
        const p = wpPos[id];
        if (!p || id === heldWorkpieceId || onRackIds.has(id) || slidingOnChute.has(id)) {
          physicsBodies.delete(id);
          continue;
        }
        const dims = getWorkpieceDims(id);
        const sup = computeSupportInfo(id, p, true);
        const targetZ = sup.surfaceZ + dims.halfHeight;

        // Vertical integration under gravity
        body.vz -= gravity * dt;
        p.x += body.vx * dt;
        p.y += body.vy * dt;
        p.z += body.vz * dt;

        // Smoothly align tilt toward surface normal (0 for flat surfaces, +8.99° for Tray B)
        const targetTilt = sup.supportId === null && isOverTrayB(p) ? TRAY_B_TILT_RAD : 0;
        const curTilt = wpTilts[id] ?? 0;
        if (Math.abs(curTilt - targetTilt) > 0.002) {
          wpTilts[id] = targetTilt + (curTilt - targetTilt) * Math.exp(-14 * dt);
        } else {
          wpTilts[id] = targetTilt;
        }

        // Check support contact (board, pallet table, workbench floor, or lower block)
        let grounded = false;
        if (p.z <= targetZ) {
          p.z = targetZ;
          if (body.vz < -145 && body.bounces < 1) {
            // Single subtle realistic micro-bounce on impact (no endless jitter!)
            body.vz = -body.vz * 0.14;
            body.vx *= 0.35;
            body.vy *= 0.35;
            body.bounces++;
          } else {
            body.vz = 0;
            grounded = true;
          }
        }

        // Realistic overhang slide-off when dropped off-center on the edge of a lower workpiece
        let overhanging = false;
        if (grounded && sup.supportId !== null) {
          const ratio = Math.max(Math.abs(sup.supportDx), Math.abs(sup.supportDy)) / sup.supportThresh;
          if (ratio > 0.68) {
            overhanging = true;
            const len = Math.hypot(sup.supportDx, sup.supportDy) || 1;
            const dirX = sup.supportDx / len;
            const dirY = sup.supportDy / len;
            const pushAccel = 950;
            body.vx = Math.max(-165, Math.min(165, body.vx + dirX * pushAccel * dt));
            body.vy = Math.max(-165, Math.min(165, body.vy + dirY * pushAccel * dt));
            // Subtle tilt while tipping over the edge (clamped so it looks natural, never flips wildly)
            wpTilts[id] = Math.max(-0.28, Math.min(0.28, dirY * 0.24));
          }
        }

        // Ground friction damping
        if (grounded && !overhanging) {
          const damp = Math.exp(-20 * dt);
          body.vx *= damp;
          body.vy *= damp;
          wpTilts[id] = sup.supportId === null && isOverTrayB(p) ? TRAY_B_TILT_RAD : 0;
        }

        // Sleep when completely settled (zero trembling/drift!)
        const speedXY = Math.hypot(body.vx, body.vy);
        if (grounded && !overhanging && speedXY < 4 && Math.abs(body.vz) < 4) {
          body.vx = 0;
          body.vy = 0;
          body.vz = 0;
          wpTilts[id] = sup.supportId === null && isOverTrayB(p) ? TRAY_B_TILT_RAD : 0;
          // If resting back on the retracted/extended cylinder rack deck, re-lock cleanly to the rack carriage
          if (sup.supportId === null && isOverCylinderRackDeck(p, cylinderStroke) && Math.abs(p.z - 172.3) < 2) {
            onRackIds.add(id);
            wpBasePos[id] = { x: p.x, y: p.y + sceneCfg.cylinderStrokeMm * cylinderStroke, z: 172.3 };
          }
          physicsBodies.delete(id);
        }
      }

      // 4. Same-layer XY non-penetration resolution (prevents two workpieces from merging side-by-side)
      const activeIds = Object.keys(wpPos).filter(
        (id) => id !== heldWorkpieceId && !slidingOnChute.has(id) && !isOnChuteZone(wpPos[id])
      );
      for (let i = 0; i < activeIds.length; i++) {
        for (let j = i + 1; j < activeIds.length; j++) {
          const idA = activeIds[i];
          const idB = activeIds[j];
          const aOnRack = onRackIds.has(idA);
          const bOnRack = onRackIds.has(idB);
          if (aOnRack && bOnRack) continue;
          const a = wpPos[idA];
          const b = wpPos[idB];
          const dA = getWorkpieceDims(idA);
          const dB = getWorkpieceDims(idB);
          const zDiff = Math.abs(a.z - b.z);
          if (zDiff >= (dA.halfHeight + dB.halfHeight) * 0.72) continue;
          const dx = a.x - b.x;
          const dy = a.y - b.y;
          const dist = Math.hypot(dx, dy);
          const minSep = (dA.halfFootprint + dB.halfFootprint) * 0.96;
          if (dist < minSep) {
            const nx = dist > 1e-3 ? dx / dist : 1;
            const ny = dist > 1e-3 ? dy / dist : 0;
            const overlap = Math.min(5.0, minSep - dist);
            // If only one is a moving physics body (or not on rack), push the free one cleanly away
            const aMovable = !aOnRack && (physicsBodies.has(idA) || bOnRack || !physicsBodies.has(idB));
            const bMovable = !bOnRack && (physicsBodies.has(idB) || aOnRack || !physicsBodies.has(idA));
            if (aMovable && bMovable) {
              a.x += nx * overlap * 0.5;
              a.y += ny * overlap * 0.5;
              b.x -= nx * overlap * 0.5;
              b.y -= ny * overlap * 0.5;
            } else if (aMovable) {
              a.x += nx * overlap;
              a.y += ny * overlap;
            } else if (bMovable) {
              b.x -= nx * overlap;
              b.y -= ny * overlap;
            }
          }
        }
      }
    }
  };

  const getTool = (name: string): ToolData =>
    tools.get(name.toLowerCase()) || {
      name: 'tool0',
      robhold: true,
      tframe: { trans: { x: 0, y: 0, z: 0 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
      toolType: 'none',
    };

  const pushSample = (line: number, statusText: string, motionType?: MotionCommand['motionType'], errorFlag = false) => {
    const dt = Math.max(0, curTime - prevSampleTime);
    prevSampleTime = curTime;
    advancePhysics(dt);

    const tool = getTool(activeToolName);
    const fk = forwardKinematics(curJoints, tool.tframe);
    const tcpQ = mat3ToQuat(fk.rot);
    if (heldWorkpieceId && wpPos[heldWorkpieceId]) {
      // Offset held workpiece by its exact half-height along tool +Z so tilted cups/grippers hold it flush with zero jump!
      const heldHalfH = getWorkpieceDims(heldWorkpieceId).halfHeight;
      const zAxisX = fk.rot[2];
      const zAxisY = fk.rot[5];
      const zAxisZ = fk.rot[8];
      wpPos[heldWorkpieceId] = {
        x: fk.pos.x + zAxisX * heldHalfH,
        y: fk.pos.y + zAxisY * heldHalfH,
        z: fk.pos.z + zAxisZ * heldHalfH,
      };
      // Tilt held block cleanly with the gripper's Y-Z inclination!
      wpTilts[heldWorkpieceId] = Math.atan2(zAxisY, -zAxisZ);
    }
    const wpSnapshot: Record<string, Vec3> = {};
    for (const [k, v] of Object.entries(wpPos)) wpSnapshot[k] = { ...v };
    samples.push({
      time: curTime,
      line,
      joints: [...curJoints] as JointAngles,
      tcpBase: { ...fk.pos },
      tcpQuat: tcpQ,
      motionType,
      io: { ...io },
      cylinderStroke,
      activeTool: activeToolType,
      rackToolsPresent: { ...rackToolsPresent },
      glueDrawing: io.do_glue && activeToolType === 'glue_pen' && Math.abs(fk.pos.z - sceneCfg.boardCenter.z) < 20,
      heldWorkpieceId,
      workpiecePositions: wpSnapshot,
      workpieceTilts: { ...wpTilts },
      statusText,
      errorFlag,
    });
  };

  // Push initial pose
  pushSample(1, '就绪');

  if (hasFatalStaticError) {
    return {
      success: false,
      diagnostics,
      samples,
      totalDuration: 0,
      logs,
      evaluation: evaluator?.evaluate(samples, diagnostics, sceneCfg),
    };
  }

  // Strict RAPID motion controller state (VelSet / AccSet / zonedata corner blending)
  let velOverridePct = 100;
  let velMaxMmS = 5000;
  let accPct = 100;
  let rampPct = 100;

  let incomingBlend = false;
  interface ArcOrigin {
    pos: Vec3;
    quat: RobTarget['rot'];
    startFrac: number;
  }
  const motionArcState: { pending: ArcOrigin | null } = { pending: null };

  const getEffectiveSpeed = (speedMmS: number): number =>
    Math.max(1, Math.min(speedMmS * (velOverridePct / 100), velMaxMmS));

  const formatMotionTag = (cmd: MotionCommand): string => {
    const sp = cmd.speedName || `v${Math.round(cmd.speedMmS)}`;
    const zn = cmd.zoneName || (cmd.zoneMm <= 0 ? 'fine' : `z${Math.round(cmd.zoneMm)}`);
    return `(${sp} ${zn})`;
  };

  /**
   * Velocity profile factor v(u) in [0.18, 1.0] honoring AccSet (accPct, rampPct)
   * and whether the segment starts from rest or stops at a `fine` point.
   * Blended (`z*`) endpoints maintain cruise speed through the corner arc!
   */
  const computeProfileSpeedFactor = (
    u: number,
    startsBlended: boolean,
    endsBlended: boolean
  ): number => {
    const accScale = Math.max(0.2, Math.min(1.5, accPct / 100));
    const rampLen = Math.max(0.06, Math.min(0.42, 0.22 / accScale));
    const sBlend = Math.max(0, Math.min(1, rampPct / 100)); // 0=linear ramp, 1=smooth cosine S-curve
    const shape = (x: number) => {
      const clamped = Math.max(0, Math.min(1, x));
      const cosCurve = 0.5 * (1 - Math.cos(Math.PI * clamped));
      return clamped * (1 - sBlend) + cosCurve * sBlend;
    };

    let factor = 1.0;
    if (!startsBlended && u < rampLen) {
      factor = Math.min(factor, 0.18 + 0.82 * shape(u / rampLen));
    }
    if (!endsBlended && u > 1 - rampLen) {
      factor = Math.min(factor, 0.18 + 0.82 * shape((1 - u) / rampLen));
    }
    return factor;
  };

  const evalQuadBezierVec3 = (p0: Vec3, p1: Vec3, p2: Vec3, u: number): Vec3 => {
    const om = 1 - u;
    return {
      x: om * om * p0.x + 2 * om * u * p1.x + u * u * p2.x,
      y: om * om * p0.y + 2 * om * u * p1.y + u * u * p2.y,
      z: om * om * p0.z + 2 * om * u * p1.z + u * u * p2.z,
    };
  };

  const evalQuadBezierJoints = (j0: JointAngles, j1: JointAngles, j2: JointAngles, u: number): JointAngles => {
    const om = 1 - u;
    return [
      om * om * j0[0] + 2 * om * u * j1[0] + u * u * j2[0],
      om * om * j0[1] + 2 * om * u * j1[1] + u * u * j2[1],
      om * om * j0[2] + 2 * om * u * j1[2] + u * u * j2[2],
      om * om * j0[3] + 2 * om * u * j1[3] + u * u * j2[3],
      om * om * j0[4] + 2 * om * u * j1[4] + u * u * j2[4],
      om * om * j0[5] + 2 * om * u * j1[5] + u * u * j2[5],
    ];
  };

  interface NextBlendPlan {
    cartesian: boolean;
    entryFrac: number;
    exitFrac: number;
    nextArcStartFrac: number;
    nextEndPos: Vec3;
    nextEndQuat: RobTarget['rot'];
    nextEndJoints: JointAngles;
    blendRadiusMm: number;
  }

  /**
   * Peek the immediately following motion command to compute a faithful ABB zonedata
   * corner-path blend (`z1`..`z200`). Returns null when `fine`, followed by non-motion
   * (IO/WaitTime/TPWrite), tool change, or unreachable next target.
   */
  const planOutgoingBlend = (
    cmd: MotionCommand,
    cmdIdx: number,
    curTool: ToolData,
    segLenMm: number,
    segEndPos: Vec3,
    segEndJoints: JointAngles
  ): NextBlendPlan | null => {
    if (cmd.zoneMm < 0.5) return null;
    const nextCmd = commands[cmdIdx + 1];
    if (!nextCmd || nextCmd.kind !== 'motion') return null;
    if (nextCmd.toolName.toLowerCase() !== cmd.toolName.toLowerCase()) return null;

    const nextWobj = wobjs.get(nextCmd.wobjName.toLowerCase());
    let nextEndPos: Vec3;
    let nextEndQuat: RobTarget['rot'];
    let nextEndJoints: JointAngles;
    let nextSegLenMm = 0;

    if (nextCmd.motionType === 'MoveAbsJ' && nextCmd.jointTarget) {
      if (checkJointLimits(nextCmd.jointTarget).length > 0) return null;
      nextEndJoints = nextCmd.jointTarget;
      const nextFk = forwardKinematics(nextEndJoints, curTool.tframe);
      nextEndPos = nextFk.pos;
      nextEndQuat = mat3ToQuat(nextFk.rot);
      nextSegLenMm = dist3(segEndPos, nextEndPos);
    } else if ((nextCmd.motionType === 'MoveJ' || nextCmd.motionType === 'MoveL') && nextCmd.target) {
      const nextBase = transformTargetToBase(nextCmd.target, nextWobj);
      const nextIK = inverseKinematics(nextBase.pos, nextBase.rot, segEndJoints, curTool.tframe);
      if (!nextIK.ok) return null;
      nextEndPos = nextBase.pos;
      nextEndQuat = nextBase.rot;
      nextEndJoints = nextIK.joints;
      nextSegLenMm = dist3(segEndPos, nextEndPos);
    } else if (nextCmd.motionType === 'MoveC' && nextCmd.viaTarget && nextCmd.target) {
      const viaBase = transformTargetToBase(nextCmd.viaTarget, nextWobj);
      const endBase = transformTargetToBase(nextCmd.target, nextWobj);
      const nextArcFn = buildArcSampler(segEndPos, viaBase.pos, endBase.pos);
      if (!nextArcFn) return null;
      const approxNextLen = dist3(segEndPos, viaBase.pos) + dist3(viaBase.pos, endBase.pos);
      const rTry = Math.min(cmd.zoneMm, segLenMm * 0.4, approxNextLen * 0.4);
      if (rTry < 0.5) return null;
      const fOut = Math.min(0.4, rTry / Math.max(1, approxNextLen));
      const pOut = nextArcFn(fOut);
      const qOut = slerpQuat(mat3ToQuat(forwardKinematics(segEndJoints, curTool.tframe).rot), endBase.rot, fOut);
      const outIK = inverseKinematics(pOut, qOut, segEndJoints, curTool.tframe);
      if (!outIK.ok) return null;
      return {
        cartesian: cmd.motionType === 'MoveL' || cmd.motionType === 'MoveC',
        entryFrac: Math.min(0.4, rTry / Math.max(1, segLenMm)),
        exitFrac: fOut,
        nextArcStartFrac: fOut,
        nextEndPos: pOut,
        nextEndQuat: qOut,
        nextEndJoints: outIK.joints,
        blendRadiusMm: rTry,
      };
    } else {
      return null;
    }

    const r = Math.min(cmd.zoneMm, segLenMm * 0.4, nextSegLenMm * 0.4);
    if (r < 0.5) return null;
    const entryFrac = Math.min(0.4, r / Math.max(1, segLenMm));
    const exitFrac = Math.min(0.4, r / Math.max(1, nextSegLenMm));
    const cartesian =
      (cmd.motionType === 'MoveL' || cmd.motionType === 'MoveC') &&
      nextCmd.motionType === 'MoveL';

    return {
      cartesian,
      entryFrac,
      exitFrac,
      nextArcStartFrac: 0,
      nextEndPos,
      nextEndQuat,
      nextEndJoints,
      blendRadiusMm: r,
    };
  };

  const checkSafety = (tcp: Vec3, line: number, motionType: string): boolean => {
    // 1. Tabletop collision check
    if (tcp.z < sceneCfg.tableSurfaceZ - 8) {
      diagnostics.push({
        id: `err-collision-table-${line}-${samples.length}`,
        line,
        severity: 'error',
        category: 'collision',
        code: '50204',
        message: `安全碰撞报警！${motionType} 路径中 TCP 高度 Z=${tcp.z.toFixed(1)} mm 低于工作台安全面（${sceneCfg.tableSurfaceZ.toFixed(0)} mm），发生撞台！`,
        hint: '请检查目标点 Z 坐标是否正确，或在接近/离开工位前后插入 Offs(pTarget, 0, 0, 60) 安全过渡点',
        worldPos: [tcp.x, tcp.y, tcp.z],
        joints: [...curJoints] as JointAngles,
      });
      return false;
    }

    // 2. Self-collision with base column (too close to Z axis at low height)
    const rXY = Math.hypot(tcp.x, tcp.y);
    if (rXY < 115 && tcp.z < 260) {
      diagnostics.push({
        id: `err-collision-base-${line}-${samples.length}`,
        line,
        severity: 'error',
        category: 'collision',
        code: '50205',
        message: `干涉碰撞报警！末端过于靠近机器人底座（水平半径 ${rXY.toFixed(1)} mm，高度 ${tcp.z.toFixed(1)} mm），可能与基座碰撞`,
        hint: '请增大目标点的 X/Y 半径或提高 Z 轴过渡高度',
        worldPos: [tcp.x, tcp.y, tcp.z],
        joints: [...curJoints] as JointAngles,
      });
      return false;
    }
    return true;
  };

  let haltedByError = false;
  let haltCmdIndex = -1;

  for (let cmdIdx = 0; cmdIdx < commands.length; cmdIdx++) {
    const cmd = commands[cmdIdx];
    if (haltedByError) {
      haltCmdIndex = cmdIdx;
      break;
    }

    if (cmd.kind === 'velset') {
      velOverridePct = cmd.overridePct;
      velMaxMmS = cmd.maxMmS;
      incomingBlend = false;
      motionArcState.pending = null;
      logs.push({ line: cmd.line, text: `VelSet ${cmd.overridePct}%, ${cmd.maxMmS} mm/s` });
      pushSample(cmd.line, `VelSet ${cmd.overridePct}% / ${cmd.maxMmS}mm/s`);
      continue;
    }

    if (cmd.kind === 'accset') {
      accPct = cmd.accPct;
      rampPct = cmd.rampPct;
      incomingBlend = false;
      motionArcState.pending = null;
      logs.push({ line: cmd.line, text: `AccSet ${cmd.accPct}%, ${cmd.rampPct}%` });
      pushSample(cmd.line, `AccSet ${cmd.accPct}% / ${cmd.rampPct}%`);
      continue;
    }

    if (cmd.kind === 'log') {
      incomingBlend = false;
      motionArcState.pending = null;
      logs.push({ line: cmd.line, text: cmd.text });
      pushSample(cmd.line, `TPWrite: ${cmd.text}`);
      continue;
    }

    if (cmd.kind === 'wait') {
      incomingBlend = false;
      motionArcState.pending = null;
      const steps = Math.max(2, Math.ceil(cmd.seconds * 15));
      const dt = cmd.seconds / steps;
      for (let i = 0; i < steps; i++) {
        curTime += dt;
        pushSample(cmd.line, `等待 ${cmd.seconds.toFixed(2)}s`);
      }
      continue;
    }

    if (cmd.kind === 'io') {
      incomingBlend = false;
      motionArcState.pending = null;
      const prevVal = io[cmd.signal];
      io[cmd.signal] = cmd.value;
      const tool = getTool(activeToolName);
      const tcp = forwardKinematics(curJoints, tool.tframe).pos;

      // Real programmatic Quick-Change Tool Rack docking (do_tool_lock = 1 mounts slot tool, 0 returns it!)
      if (cmd.signal === 'do_tool_lock' && sceneCfg.toolRackSlots) {
        const flangePos = forwardKinematics(curJoints, {
          trans: { x: 0, y: 0, z: 0 },
          rot: { w: 1, x: 0, y: 0, z: 0 },
        }).pos;

        let nearestSlot: ToolData['toolType'] | null = null;
        let nearestDist = 78;
        for (const [tKey, slotPos] of Object.entries(sceneCfg.toolRackSlots)) {
          if (!slotPos) continue;
          const d = dist3(flangePos, slotPos);
          if (d < nearestDist) {
            nearestDist = d;
            nearestSlot = tKey as ToolData['toolType'];
          }
        }

        const toolCnNames: Record<ToolData['toolType'], string> = {
          none: '裸法兰 tool0',
          gripper: '气动手指夹爪 tool_gripper',
          suction: '真空吸盘 tool_suction',
          glue_pen: '涂胶描图笔 tool_pen',
          drill: '电钻工具 tool_drill',
        };
        const toolVarNames: Record<ToolData['toolType'], string> = {
          none: 'tool0',
          gripper: 'tool_gripper',
          suction: 'tool_suction',
          glue_pen: 'tool_pen',
          drill: 'tool_drill',
        };

        if (cmd.value && nearestSlot && nearestSlot !== 'none') {
          // Return previously mounted tool if switching cleanly
          if (activeToolType !== 'none' && activeToolType !== nearestSlot) {
            rackToolsPresent[activeToolType] = true;
          }
          activeToolType = nearestSlot;
          activeToolName = toolVarNames[nearestSlot];
          rackToolsPresent[nearestSlot] = false;
          logs.push({
            line: cmd.line,
            text: `[快换] do_tool_lock=1：已从快换架锁紧安装【${toolCnNames[nearestSlot]}】`,
          });
        } else if (!cmd.value && activeToolType !== 'none') {
          const prevTool = activeToolType;
          const prevSlotPos = sceneCfg.toolRackSlots[prevTool];
          const nearPrevSlot = prevSlotPos ? dist3(flangePos, prevSlotPos) < 90 : false;
          // If unlocking flange in mid-air (away from rack), drop any held workpiece immediately with physics!
          if (heldWorkpieceId) {
            const dropId = heldWorkpieceId;
            heldWorkpieceId = null;
            if (wpPos[dropId]) {
              physicsBodies.set(dropId, { vx: 0, vy: 0, vz: 0, bounces: 0 });
            }
            logs.push({
              line: cmd.line,
              text: `[快换] ⚠️ 半空解锁导致工件 ${dropId} 脱落自由下落！`,
            });
          }
          activeToolType = 'none';
          activeToolName = 'tool0';
          if (nearPrevSlot) {
            rackToolsPresent[prevTool] = true;
            logs.push({
              line: cmd.line,
              text: `[快换] do_tool_lock=0：已解锁并将【${toolCnNames[prevTool]}】放回快换工具架`,
            });
          } else {
            rackToolsPresent[prevTool] = false;
            logs.push({
              line: cmd.line,
              text: `[快换] ⚠️ do_tool_lock=0：法兰盘在半空解锁，【${toolCnNames[prevTool]}】脱落掉向工作台！`,
            });
          }
        }
      }

      // Pneumatic cylinder actuation log
      if (cmd.signal === 'do_cylinder' && cmd.value !== prevVal) {
        logs.push({
          line: cmd.line,
          text: cmd.value
            ? '[I/O] do_cylinder=1：气缸拉动滑台向左送至取料位'
            : '[I/O] do_cylinder=0：气缸复位，滑台返回右侧待机位',
        });
      }
      if (cmd.signal === 'do_clamp' && cmd.value !== prevVal) {
        logs.push({
          line: cmd.line,
          text: cmd.value
            ? '[I/O] do_clamp=1：压紧气缸动作，摆臂夹紧工件'
            : '[I/O] do_clamp=0：压紧气缸泄压，摆臂松开工件',
        });
      }

      // Suction / Gripper pickup & drop logic
      if (cmd.signal === 'do_suction' || cmd.signal === 'do_gripper') {
        if (cmd.value && !prevVal) {
          lastSuctionOnTime = curTime;
          // Try to pick up nearest available workpiece within 55 mm
          let bestId: string | null = null;
          let bestD = 55;
          for (const [id, pos] of Object.entries(wpPos)) {
            const d = dist3(tcp, pos);
            if (d < bestD) {
              bestD = d;
              bestId = id;
            }
          }
          if (bestId) {
            const pickedWasOnChute =
              Math.abs(wpPos[bestId].x - 71.3) < 38 &&
              wpPos[bestId].y >= -480 &&
              wpPos[bestId].y <= -240;
            const pickedPosSnapshot = { ...wpPos[bestId] };
            heldWorkpieceId = bestId;
            onRackIds.delete(bestId);
            slidingOnChute.delete(bestId);
            physicsBodies.delete(bestId);
            logs.push({ line: cmd.line, text: `[I/O] ${cmd.signal}=1：成功抓取工件 ${bestId}` });

            // Cascade physics: wake any workpieces stacked on top of the removed block so they drop naturally!
            if (!pickedWasOnChute) {
              wakeWorkpiecesAbove(bestId, pickedPosSnapshot);
            }

            // Gravity-feed: slide remaining queued workpieces on the chute forward one slot to the pick exit!
            if (pickedWasOnChute) {
              const remainingOnChute = Object.entries(wpPos)
                .filter(
                  ([oid, opos]) =>
                    oid !== bestId &&
                    Math.abs(opos.x - 71.3) < 35 &&
                    opos.y >= -480 &&
                    opos.y <= -245
                )
                .sort((a, b) => b[1].y - a[1].y); // frontmost first (largest y)
              remainingOnChute.forEach(([oid], idx) => {
                const slotY = sceneCfg.palletPickPos.y - idx * 46;
                if (wpPos[oid].y < slotY - 2) {
                  slidingOnChute.set(oid, { targetY: slotY, vy: 0 });
                }
              });
            }
          } else {
            diagnostics.push({
              id: `warn-empty-pick-${cmd.line}`,
              line: cmd.line,
              severity: 'warning',
              category: 'process',
              code: '60011',
              message: `第 ${cmd.line} 行开启 ${cmd.signal} 时末端附近（55mm 内）未检测到工件，发生“空抓”`,
              hint: `请检查取料点坐标是否对准工件（码垛滑道 [${sceneCfg.palletPickPos.x.toFixed(0)}, ${sceneCfg.palletPickPos.y.toFixed(0)}, ${sceneCfg.palletPickPos.z.toFixed(0)}] 或气缸滑台开启 do_cylinder=1 后 [${sceneCfg.cylinderPickOrigin.x.toFixed(0)}, ${sceneCfg.cylinderPickOrigin.y.toFixed(0)}, ${sceneCfg.cylinderPickOrigin.z.toFixed(0)}]）`,
              worldPos: [tcp.x, tcp.y, tcp.z],
            });
          }
        } else if (!cmd.value && prevVal) {
          if (heldWorkpieceId) {
            const droppedPos = wpPos[heldWorkpieceId];
            const myDims = getWorkpieceDims(heldWorkpieceId);
            // Detect which station surface is underneath the drop position
            const overChute = isOnChuteZone(droppedPos);
            const overBoard = isOverBoard(droppedPos);
            const overPallet = isOverPallet(droppedPos);

            const supInfo = overChute ? null : computeSupportInfo(heldWorkpieceId, droppedPos);
            const targetRestZ = supInfo ? supInfo.surfaceZ + myDims.halfHeight : null;

            let expectedSurfaceZ = sceneCfg.palletPlaceOrigin.z;
            if (overChute) {
              expectedSurfaceZ = chuteSurfaceZ(droppedPos.y) + 8;
            } else if (targetRestZ !== null) {
              expectedSurfaceZ = targetRestZ;
            }

            const isHighDrop = droppedPos.z > expectedSurfaceZ + 38;
            if (isHighDrop) {
              diagnostics.push({
                id: `warn-high-drop-${cmd.line}`,
                line: cmd.line,
                severity: 'warning',
                category: 'process',
                code: '60014',
                message: `第 ${cmd.line} 行释放工件时高度偏高（Z=${droppedPos.z.toFixed(1)} mm），工件会高空坠落`,
                hint: '请先用 MoveL 下降到放料点高度再关闭吸盘/夹爪',
                worldPos: [tcp.x, tcp.y, tcp.z],
              });
            }

            if (overChute) {
              // Snap onto chute channel, tilt flush with the 32° ramp, and accelerate down to next free queue slot!
              let existingOnChute = 0;
              for (const [oid, opos] of Object.entries(wpPos)) {
                if (oid === heldWorkpieceId) continue;
                if (
                  Math.abs(opos.x - 71.3) < 35 &&
                  opos.y >= -485 &&
                  opos.y <= -235
                ) {
                  existingOnChute++;
                }
              }
              const targetY = Math.max(droppedPos.y, -264 - existingOnChute * 44);
              droppedPos.x = 71.3;
              droppedPos.z = chuteSurfaceZ(droppedPos.y) + 12;
              wpTilts[heldWorkpieceId] = CHUTE_TILT_RAD;
              if (targetY > droppedPos.y + 4) {
                slidingOnChute.set(heldWorkpieceId, { targetY, vy: 0 });
              }
              logs.push({
                line: cmd.line,
                text: `[I/O] ${cmd.signal}=0：释放工件 ${heldWorkpieceId} 至码垛滑道（沿斜面滑落排队）`,
              });
            } else if (supInfo && targetRestZ !== null) {
              // Launch real stable rigid-body settling physics (gravity + micro-bounce + overhang tip-off + self-leveling)
              const stackedOnBlock = supInfo.supportId !== null;
              const releasingId = heldWorkpieceId;
              heldWorkpieceId = null;

              if (droppedPos.z < targetRestZ) {
                droppedPos.z = targetRestZ;
              }
              physicsBodies.set(releasingId, { vx: 0, vy: 0, vz: 0, bounces: 0 });

              if (stackedOnBlock) {
                logs.push({
                  line: cmd.line,
                  text: `[I/O] ${cmd.signal}=0：已释放工件 ${releasingId}（重力落位于 [${droppedPos.x.toFixed(0)}, ${droppedPos.y.toFixed(0)}, ${targetRestZ.toFixed(1)}] mm）`,
                });
              } else if (overBoard) {
                logs.push({
                  line: cmd.line,
                  text: `[I/O] ${cmd.signal}=0：已将工件 ${releasingId} 放置于学习板 [${droppedPos.x.toFixed(0)}, ${droppedPos.y.toFixed(0)}]`,
                });
              } else if (overPallet) {
                logs.push({
                  line: cmd.line,
                  text: isHighDrop
                    ? `[I/O] ${cmd.signal}=0：工件 ${releasingId} 高空坠落于码垛台 [${droppedPos.x.toFixed(0)}, ${droppedPos.y.toFixed(0)}]`
                    : `[I/O] ${cmd.signal}=0：已将工件 ${releasingId} 放置于码垛台 [${droppedPos.x.toFixed(0)}, ${droppedPos.y.toFixed(0)}]`,
                });
              } else {
                logs.push({
                  line: cmd.line,
                  text: `[I/O] ${cmd.signal}=0：释放工件 ${releasingId}（重力落位仿真中）`,
                });
              }
            }
            heldWorkpieceId = null;
          }
        }
      }

      pushSample(cmd.line, `I/O ${cmd.signal} := ${cmd.value ? 1 : 0}`);
      continue;
    }

    if (cmd.kind === 'motion') {
      activeToolName = cmd.toolName;
      const tool = getTool(activeToolName);
      if (tool.toolType !== 'none') {
        if (activeToolType !== 'none' && activeToolType !== tool.toolType) {
          rackToolsPresent[activeToolType] = true;
        }
        activeToolType = tool.toolType;
        rackToolsPresent[tool.toolType] = false;
      }
      const wobj = wobjs.get(cmd.wobjName.toLowerCase());

      // Check process rule: lifting immediately after suction ON without WaitTime
      if (heldWorkpieceId && curTime - lastSuctionOnTime < 0.12 && !suctionWaitWarned) {
        suctionWaitWarned = true;
        diagnostics.push({
          id: `warn-no-wait-suction-${cmd.line}`,
          line: cmd.line,
          severity: 'warning',
          category: 'process',
          code: '60012',
          message: `第 ${cmd.line} 行在开启吸盘/夹爪后未插入 WaitTime 延时即立刻运动，工业现场容易导致真空未建压而掉件`,
          hint: '建议在 SetDO do_suction, 1; 后增加 WaitTime 0.3; 或 WaitTime 0.4;',
        });
      }

      // Check glue dragging during rapid MoveJ
      if (io.do_glue && cmd.motionType === 'MoveJ' && !glueAirDragWarned) {
        glueAirDragWarned = true;
        diagnostics.push({
          id: `warn-glue-movej-${cmd.line}`,
          line: cmd.line,
          severity: 'warning',
          category: 'process',
          code: '60015',
          message: `第 ${cmd.line} 行涂胶信号 do_glue 仍处于开启状态就执行 MoveJ 空移，会造成“拉丝/拖胶”缺陷`,
          hint: '请在抬笔空移前先执行 SetDO do_glue, 0; 或 Reset do_glue;',
        });
      }

      const startPose = forwardKinematics(curJoints, tool.tframe);
      const startQuat = mat3ToQuat(startPose.rot);
      const effSpeed = getEffectiveSpeed(cmd.speedMmS);
      const motionTag = formatMotionTag(cmd);
      const startsBlended = incomingBlend;
      const arcOriginOverride: ArcOrigin | null = motionArcState.pending;
      incomingBlend = false;
      motionArcState.pending = null;

      if (cmd.motionType === 'MoveAbsJ' && cmd.jointTarget) {
        const violations = checkJointLimits(cmd.jointTarget);
        if (violations.length > 0) {
          const desc = violations.map((v) => `J${v.axis}=${v.value.toFixed(1)}°(限位 ${v.min}°~${v.max}°)`).join('、');
          diagnostics.push({
            id: `err-absj-limit-${cmd.line}`,
            line: cmd.line,
            severity: 'error',
            category: 'limit',
            code: '50050',
            message: `第 ${cmd.line} 行 MoveAbsJ 目标超出 ABB IRB 120 关节限位：${desc}`,
            hint: '请修改 jointtarget 角度到允许范围内',
            joints: cmd.jointTarget,
          });
          pushSample(cmd.line, '错误：关节超限', 'MoveAbsJ', true);
          haltedByError = true;
          break;
        }
        const qStart: JointAngles = [...curJoints] as JointAngles;
        const endFk = forwardKinematics(cmd.jointTarget, tool.tframe);
        const linearDist = dist3(startPose.pos, endFk.pos);
        const maxDelta = Math.max(...cmd.jointTarget.map((v, i) => Math.abs(v - qStart[i])));
        const blend = planOutgoingBlend(cmd, cmdIdx, tool, linearDist, endFk.pos, cmd.jointTarget);
        const tEndMain = blend ? 1 - blend.entryFrac : 1;
        const mainDuration = Math.max(0.14, (maxDelta * tEndMain) / Math.min(200, Math.max(20, effSpeed * 0.45)));
        const steps = Math.max(6, Math.min(50, Math.ceil(mainDuration * 30)));
        const baseStepDt = mainDuration / steps;

        for (let s = 1; s <= steps; s++) {
          const u = s / steps;
          const t = u * tEndMain;
          curJoints = lerpJoints(qStart, cmd.jointTarget, t);
          const vFactor = computeProfileSpeedFactor(u, startsBlended, Boolean(blend));
          curTime += baseStepDt / vFactor;
          pushSample(cmd.line, `MoveAbsJ ${motionTag}`, 'MoveAbsJ');
        }

        if (blend) {
          const jEntry = lerpJoints(qStart, cmd.jointTarget, 1 - blend.entryFrac);
          const jExit = lerpJoints(cmd.jointTarget, blend.nextEndJoints, blend.exitFrac);
          const bSteps = Math.max(4, Math.min(12, Math.ceil((blend.blendRadiusMm * 2) / Math.max(2, effSpeed * 0.04))));
          const bStepDt = Math.max(0.015, (blend.blendRadiusMm * 2) / Math.max(20, effSpeed)) / bSteps;
          for (let bs = 1; bs <= bSteps; bs++) {
            const bu = bs / bSteps;
            curJoints = evalQuadBezierJoints(jEntry, cmd.jointTarget, jExit, bu);
            curTime += bStepDt;
            pushSample(cmd.line, `MoveAbsJ 转弯过渡 ${cmd.zoneName || `z${Math.round(cmd.zoneMm)}`}`, 'MoveAbsJ');
          }
          incomingBlend = true;
          if (blend.nextArcStartFrac > 0) {
            motionArcState.pending = { pos: endFk.pos, quat: mat3ToQuat(endFk.rot), startFrac: blend.nextArcStartFrac };
          }
        }
        continue;
      }

      if ((cmd.motionType === 'MoveJ' || cmd.motionType === 'MoveL') && cmd.target) {
        const endBase = transformTargetToBase(cmd.target, wobj);
        const endIK = inverseKinematics(endBase.pos, endBase.rot, curJoints, tool.tframe);

        if (!endIK.ok) {
          diagnostics.push({
            id: `err-ik-${cmd.line}`,
            line: cmd.line,
            severity: 'error',
            category: endIK.reason === 'joint_limit' ? 'limit' : 'kinematics',
            code: endIK.reason === 'joint_limit' ? '50050' : '50056',
            message: `第 ${cmd.line} 行 ${cmd.motionType}${cmd.targetName ? ` ${cmd.targetName}` : ''} 不可达：${endIK.detail}`,
            hint: 'ABB IRB 120 最大臂展 580mm，请检查目标点 [X,Y,Z] 坐标是否在工作站有效范围内，或姿态四元数是否合理',
            worldPos: [endBase.pos.x, endBase.pos.y, endBase.pos.z],
          });
          pushSample(cmd.line, `错误：${cmd.motionType} 不可达`, cmd.motionType, true);
          haltedByError = true;
          break;
        }

        const qStart: JointAngles = [...curJoints] as JointAngles;
        const linearDist = dist3(startPose.pos, endBase.pos);
        const maxJDelta = Math.max(...endIK.joints.map((v, i) => Math.abs(v - qStart[i])));
        const blend = planOutgoingBlend(cmd, cmdIdx, tool, linearDist, endBase.pos, endIK.joints);
        const tEndMain = blend ? 1 - blend.entryFrac : 1;

        const duration =
          cmd.motionType === 'MoveL'
            ? Math.max(0.08, (linearDist * tEndMain) / effSpeed)
            : Math.max(0.12, Math.max((linearDist * tEndMain) / Math.max(10, effSpeed), (maxJDelta * tEndMain) / 180));
        const steps = Math.max(6, Math.min(72, Math.ceil(duration * 30)));
        const baseStepDt = duration / steps;

        let singularityWarned = false;

        for (let s = 1; s <= steps; s++) {
          const u = s / steps;
          const t = u * tEndMain;
          const vFactor = computeProfileSpeedFactor(u, startsBlended, Boolean(blend));
          curTime += baseStepDt / vFactor;

          if (cmd.motionType === 'MoveJ') {
            curJoints = lerpJoints(qStart, endIK.joints, t);
            const curTcp = forwardKinematics(curJoints, tool.tframe).pos;
            if (!checkSafety(curTcp, cmd.line, 'MoveJ')) {
              pushSample(cmd.line, '碰撞报警！', 'MoveJ', true);
              haltedByError = true;
              break;
            }
            pushSample(cmd.line, `MoveJ ${cmd.targetName || ''} ${motionTag}`, 'MoveJ');
          } else {
            // MoveL: straight line in Cartesian space with IK per step
            const pInterp = lerpVec3(startPose.pos, endBase.pos, t);
            const qInterp = slerpQuat(startQuat, endBase.rot, t);
            const stepIK = inverseKinematics(pInterp, qInterp, curJoints, tool.tframe);
            if (!stepIK.ok) {
              diagnostics.push({
                id: `err-movel-path-${cmd.line}`,
                line: cmd.line,
                severity: 'error',
                category: stepIK.reason === 'joint_limit' ? 'limit' : 'kinematics',
                code: stepIK.reason === 'joint_limit' ? '50050' : '50056',
                message: `第 ${cmd.line} 行 MoveL 直线路径途中（${Math.round(t * 100)}%）出现逆解失败：${stepIK.detail}`,
                hint: '长距离直线移动容易途经工作空间死区或关节超限，建议改用 MoveJ 或增加中间过渡点',
                worldPos: [pInterp.x, pInterp.y, pInterp.z],
              });
              pushSample(cmd.line, '错误：MoveL 路径奇异/超限', 'MoveL', true);
              haltedByError = true;
              break;
            }
            if (stepIK.nearSingularity && !singularityWarned) {
              singularityWarned = true;
              diagnostics.push({
                id: `warn-sing-${cmd.line}`,
                line: cmd.line,
                severity: 'warning',
                category: 'singularity',
                code: '50063',
                message: `第 ${cmd.line} 行 MoveL 途径腕部奇异点附近（J5=${stepIK.joints[4].toFixed(1)}° 接近 0°），可能导致 J4/J6 高速甩动`,
                hint: '可微调工具姿态角或改为 MoveJ 避开奇异区',
                worldPos: [pInterp.x, pInterp.y, pInterp.z],
              });
            }
            curJoints = stepIK.joints;
            if (!checkSafety(pInterp, cmd.line, 'MoveL')) {
              pushSample(cmd.line, '碰撞报警！', 'MoveL', true);
              haltedByError = true;
              break;
            }
            pushSample(cmd.line, `MoveL ${cmd.targetName || ''} ${motionTag}`, 'MoveL');
          }
        }

        if (!haltedByError && blend) {
          const bSteps = Math.max(4, Math.min(12, Math.ceil((blend.blendRadiusMm * 2) / Math.max(2, effSpeed * 0.04))));
          const bStepDt = Math.max(0.012, (blend.blendRadiusMm * 2) / Math.max(10, effSpeed)) / bSteps;
          const zoneLabel = cmd.zoneName || `z${Math.round(cmd.zoneMm)}`;

          if (blend.cartesian) {
            const pEntry = lerpVec3(startPose.pos, endBase.pos, 1 - blend.entryFrac);
            const qEntry = slerpQuat(startQuat, endBase.rot, 1 - blend.entryFrac);
            const pExit =
              blend.nextArcStartFrac > 0
                ? blend.nextEndPos
                : lerpVec3(endBase.pos, blend.nextEndPos, blend.exitFrac);
            const qExit =
              blend.nextArcStartFrac > 0
                ? blend.nextEndQuat
                : slerpQuat(endBase.rot, blend.nextEndQuat, blend.exitFrac);

            for (let bs = 1; bs <= bSteps; bs++) {
              const bu = bs / bSteps;
              const pB = evalQuadBezierVec3(pEntry, endBase.pos, pExit, bu);
              const qB = slerpQuat(qEntry, qExit, bu);
              const bIK = inverseKinematics(pB, qB, curJoints, tool.tframe);
              if (!bIK.ok) {
                diagnostics.push({
                  id: `err-zone-ik-${cmd.line}`,
                  line: cmd.line,
                  severity: 'error',
                  category: bIK.reason === 'joint_limit' ? 'limit' : 'kinematics',
                  code: bIK.reason === 'joint_limit' ? '50050' : '50056',
                  message: `第 ${cmd.line} 行 ${zoneLabel} 转弯过渡逆解失败：${bIK.detail}`,
                  hint: '请减小转弯半径（例如改为 z1 或 fine）',
                  worldPos: [pB.x, pB.y, pB.z],
                });
                pushSample(cmd.line, '错误：转弯过渡不可达', cmd.motionType, true);
                haltedByError = true;
                break;
              }
              curJoints = bIK.joints;
              curTime += bStepDt;
              if (!checkSafety(pB, cmd.line, cmd.motionType)) {
                pushSample(cmd.line, '碰撞报警！', cmd.motionType, true);
                haltedByError = true;
                break;
              }
              pushSample(cmd.line, `${cmd.motionType} 转弯过渡 ${zoneLabel}`, cmd.motionType);
            }
          } else {
            const jEntry = lerpJoints(qStart, endIK.joints, 1 - blend.entryFrac);
            const jExit =
              blend.nextArcStartFrac > 0
                ? blend.nextEndJoints
                : lerpJoints(endIK.joints, blend.nextEndJoints, blend.exitFrac);

            for (let bs = 1; bs <= bSteps; bs++) {
              const bu = bs / bSteps;
              curJoints = evalQuadBezierJoints(jEntry, endIK.joints, jExit, bu);
              const bTcp = forwardKinematics(curJoints, tool.tframe).pos;
              curTime += bStepDt;
              if (!checkSafety(bTcp, cmd.line, cmd.motionType)) {
                pushSample(cmd.line, '碰撞报警！', cmd.motionType, true);
                haltedByError = true;
                break;
              }
              pushSample(cmd.line, `${cmd.motionType} 转弯过渡 ${zoneLabel}`, cmd.motionType);
            }
          }

          if (!haltedByError) {
            incomingBlend = true;
            if (blend.nextArcStartFrac > 0) {
              motionArcState.pending = { pos: endBase.pos, quat: endBase.rot, startFrac: blend.nextArcStartFrac };
            }
          }
        }
        continue;
      }

      if (cmd.motionType === 'MoveC' && cmd.viaTarget && cmd.target) {
        const arcP0: Vec3 = arcOriginOverride ? arcOriginOverride.pos : startPose.pos;
        const arcQ0: RobTarget['rot'] = arcOriginOverride ? arcOriginOverride.quat : startQuat;
        const tStartArc: number = arcOriginOverride ? arcOriginOverride.startFrac : 0;
        const viaBase = transformTargetToBase(cmd.viaTarget, wobj);
        const endBase = transformTargetToBase(cmd.target, wobj);
        const arcFn = buildArcSampler(arcP0, viaBase.pos, endBase.pos);
        if (!arcFn) {
          diagnostics.push({
            id: `err-movec-collinear-${cmd.line}`,
            line: cmd.line,
            severity: 'error',
            category: 'kinematics',
            code: '50062',
            message: `第 ${cmd.line} 行 MoveC 圆弧三点共线或两点重合，无法确定唯一圆弧`,
            hint: '请确保起点、中间点 pVia、终点 pTo 不在同一直线上且间距大于 5mm',
          });
          pushSample(cmd.line, '错误：圆弧三点共线', 'MoveC', true);
          haltedByError = true;
          break;
        }
        const approxLen = dist3(arcP0, viaBase.pos) + dist3(viaBase.pos, endBase.pos);
        const endIK = inverseKinematics(endBase.pos, endBase.rot, curJoints, tool.tframe);
        const blend = endIK.ok ? planOutgoingBlend(cmd, cmdIdx, tool, approxLen, endBase.pos, endIK.joints) : null;
        const tEndArc = blend ? 1 - blend.entryFrac : 1;
        const arcSpan = Math.max(0.05, tEndArc - tStartArc);
        const duration = Math.max(0.14, (approxLen * arcSpan) / effSpeed);
        const steps = Math.max(12, Math.min(72, Math.ceil(duration * 35)));
        const baseStepDt = duration / steps;

        for (let s = 1; s <= steps; s++) {
          const u = s / steps;
          const t = tStartArc + u * arcSpan;
          const pInterp = arcFn(t);
          const qInterp = slerpQuat(arcQ0, endBase.rot, t);
          const stepIK = inverseKinematics(pInterp, qInterp, curJoints, tool.tframe);
          if (!stepIK.ok) {
            diagnostics.push({
              id: `err-movec-ik-${cmd.line}`,
              line: cmd.line,
              severity: 'error',
              category: 'kinematics',
              code: '50056',
              message: `第 ${cmd.line} 行 MoveC 圆弧路径（${Math.round(t * 100)}%）逆解失败：${stepIK.detail}`,
              worldPos: [pInterp.x, pInterp.y, pInterp.z],
            });
            pushSample(cmd.line, '错误：MoveC 路径不可达', 'MoveC', true);
            haltedByError = true;
            break;
          }
          curJoints = stepIK.joints;
          const vFactor = computeProfileSpeedFactor(u, startsBlended, Boolean(blend));
          curTime += baseStepDt / vFactor;
          if (!checkSafety(pInterp, cmd.line, 'MoveC')) {
            pushSample(cmd.line, '碰撞报警！', 'MoveC', true);
            haltedByError = true;
            break;
          }
          pushSample(cmd.line, `MoveC 圆弧插补 ${motionTag}`, 'MoveC');
        }

        if (!haltedByError && blend && endIK.ok) {
          const pEntry = arcFn(tEndArc);
          const qEntry = slerpQuat(arcQ0, endBase.rot, tEndArc);
          const pExit =
            blend.nextArcStartFrac > 0
              ? blend.nextEndPos
              : lerpVec3(endBase.pos, blend.nextEndPos, blend.exitFrac);
          const qExit =
            blend.nextArcStartFrac > 0
              ? blend.nextEndQuat
              : slerpQuat(endBase.rot, blend.nextEndQuat, blend.exitFrac);
          const bSteps = Math.max(4, Math.min(12, Math.ceil((blend.blendRadiusMm * 2) / Math.max(2, effSpeed * 0.04))));
          const bStepDt = Math.max(0.012, (blend.blendRadiusMm * 2) / Math.max(10, effSpeed)) / bSteps;
          const zoneLabel = cmd.zoneName || `z${Math.round(cmd.zoneMm)}`;

          if (blend.cartesian) {
            for (let bs = 1; bs <= bSteps; bs++) {
              const bu = bs / bSteps;
              const pB = evalQuadBezierVec3(pEntry, endBase.pos, pExit, bu);
              const qB = slerpQuat(qEntry, qExit, bu);
              const bIK = inverseKinematics(pB, qB, curJoints, tool.tframe);
              if (!bIK.ok) {
                haltedByError = true;
                diagnostics.push({
                  id: `err-movec-zone-${cmd.line}`,
                  line: cmd.line,
                  severity: 'error',
                  category: 'kinematics',
                  code: '50056',
                  message: `第 ${cmd.line} 行 MoveC ${zoneLabel} 转弯过渡逆解失败：${bIK.detail}`,
                  worldPos: [pB.x, pB.y, pB.z],
                });
                pushSample(cmd.line, '错误：转弯过渡不可达', 'MoveC', true);
                break;
              }
              curJoints = bIK.joints;
              curTime += bStepDt;
              if (!checkSafety(pB, cmd.line, 'MoveC')) {
                pushSample(cmd.line, '碰撞报警！', 'MoveC', true);
                haltedByError = true;
                break;
              }
              pushSample(cmd.line, `MoveC 转弯过渡 ${zoneLabel}`, 'MoveC');
            }
          } else {
            const jEntry = [...curJoints] as JointAngles;
            const jExit =
              blend.nextArcStartFrac > 0
                ? blend.nextEndJoints
                : lerpJoints(endIK.joints, blend.nextEndJoints, blend.exitFrac);
            for (let bs = 1; bs <= bSteps; bs++) {
              const bu = bs / bSteps;
              curJoints = evalQuadBezierJoints(jEntry, endIK.joints, jExit, bu);
              curTime += bStepDt;
              const bTcp = forwardKinematics(curJoints, tool.tframe).pos;
              if (!checkSafety(bTcp, cmd.line, 'MoveC')) {
                pushSample(cmd.line, '碰撞报警！', 'MoveC', true);
                haltedByError = true;
                break;
              }
              pushSample(cmd.line, `MoveC 转弯过渡 ${zoneLabel}`, 'MoveC');
            }
          }
          if (!haltedByError) {
            incomingBlend = true;
            if (blend.nextArcStartFrac > 0) {
              motionArcState.pending = { pos: endBase.pos, quat: endBase.rot, startFrac: blend.nextArcStartFrac };
            }
          }
        }
      }
    }
  }

  // If trajectory halted early on a runtime error (e.g. collision), still statically check remaining motion targets
  // for out-of-reach / joint-limit errors so students see ALL kinematics bugs in one pass!
  if (haltedByError && haltCmdIndex >= 0) {
    for (let i = haltCmdIndex; i < commands.length; i++) {
      const rem = commands[i];
      if (rem.kind !== 'motion') continue;
      const tool = getTool(rem.toolName);
      const wobj = wobjs.get(rem.wobjName.toLowerCase());
      if ((rem.motionType === 'MoveJ' || rem.motionType === 'MoveL') && rem.target) {
        const endBase = transformTargetToBase(rem.target, wobj);
        const endIK = inverseKinematics(endBase.pos, endBase.rot, curJoints, tool.tframe);
        if (!endIK.ok) {
          diagnostics.push({
            id: `err-ik-static-${rem.line}`,
            line: rem.line,
            severity: 'error',
            category: endIK.reason === 'joint_limit' ? 'limit' : 'kinematics',
            code: endIK.reason === 'joint_limit' ? '50050' : '50056',
            message: `第 ${rem.line} 行 ${rem.motionType}${rem.targetName ? ` ${rem.targetName}` : ''} 不可达：${endIK.detail}`,
            hint: 'ABB IRB 120 最大臂展 580mm，请检查目标点 [X,Y,Z] 坐标是否在工作站有效范围内',
            worldPos: [endBase.pos.x, endBase.pos.y, endBase.pos.z],
          });
        }
      }
    }
  }

  // Let any still-falling or sliding workpieces finish settling cleanly before the simulation ends
  if (!haltedByError && (physicsBodies.size > 0 || slidingOnChute.size > 0)) {
    const lastLine = samples.length > 0 ? samples[samples.length - 1].line : 1;
    let settleSteps = 0;
    while ((physicsBodies.size > 0 || slidingOnChute.size > 0) && settleSteps < 24) {
      curTime += 0.03;
      pushSample(lastLine, '物料重力落位稳定中');
      settleSteps++;
    }
  }

  const hasError = diagnostics.some((d) => d.severity === 'error');
  const evaluation = evaluator?.evaluate(samples, diagnostics, sceneCfg);

  return {
    success: !hasError,
    diagnostics,
    samples,
    totalDuration: curTime,
    logs,
    evaluation,
  };
}
