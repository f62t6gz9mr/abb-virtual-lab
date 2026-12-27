import { findClosestName, type RapidDecl, type RapidExpr, type RapidProgram, type RapidStmt } from './parser';
import type {
  Diagnostic,
  ExecutionCommand,
  JointAngles,
  Quat,
  RobTarget,
  ToolData,
  Vec3,
  WObjData,
} from './types';
import { mat3ToQuat, mulMat3, mulMat3Vec, quatToMat3 } from '../robotics/irb120';

type RuntimeValue =
  | number
  | boolean
  | string
  | RobTarget
  | JointAngles
  | ToolData
  | WObjData
  | RuntimeValue[];

const SPEED_MAP: Record<string, number> = {
  v5: 5,
  v10: 10,
  v20: 20,
  v30: 30,
  v40: 40,
  v50: 50,
  v60: 60,
  v80: 80,
  v100: 100,
  v150: 150,
  v200: 200,
  v300: 300,
  v400: 400,
  v500: 500,
  v600: 600,
  v800: 800,
  v1000: 1000,
  v1500: 1500,
  v2000: 2000,
  vmax: 1800,
};

const ZONE_MAP: Record<string, number> = {
  fine: 0,
  z0: 0.3,
  z1: 1,
  z5: 5,
  z10: 10,
  z15: 15,
  z20: 20,
  z30: 30,
  z40: 40,
  z50: 50,
  z60: 60,
  z80: 80,
  z100: 100,
  z150: 150,
  z200: 200,
};

export interface BuiltinEnv {
  tools: Record<string, ToolData>;
  wobjs: Record<string, WObjData>;
  presetTargets?: Record<string, RobTarget>;
  presetJoints?: Record<string, JointAngles>;
}

export interface InterpretOutput {
  commands: ExecutionCommand[];
  diagnostics: Diagnostic[];
  tools: Map<string, ToolData>;
  wobjs: Map<string, WObjData>;
}

function isRobTarget(v: unknown): v is RobTarget {
  return typeof v === 'object' && v !== null && 'trans' in v && 'rot' in v;
}

function isJointTarget(v: unknown): v is JointAngles {
  return Array.isArray(v) && v.length === 6 && typeof v[0] === 'number';
}

function parseRobTargetFromArray(arr: RuntimeValue, line: number, diagnostics: Diagnostic[]): RobTarget | null {
  if (!Array.isArray(arr) || arr.length < 2) {
    diagnostics.push({
      id: `err-rt-fmt-${line}`,
      line,
      severity: 'error',
      category: 'semantic',
      code: '40008',
      message: 'robtarget 格式错误，应为 [[x,y,z],[q1,q2,q3,q4],[cf1,cf4,cf6,cfx],[9E9,...]]',
    });
    return null;
  }
  const transArr = arr[0];
  const rotArr = arr[1];
  if (!Array.isArray(transArr) || transArr.length !== 3 || !Array.isArray(rotArr) || rotArr.length !== 4) {
    diagnostics.push({
      id: `err-rt-dim-${line}`,
      line,
      severity: 'error',
      category: 'semantic',
      code: '40008',
      message: 'robtarget 坐标必须为 3 个数值 [x,y,z]，姿态四元数必须为 4 个数值 [q1,q2,q3,q4]',
    });
    return null;
  }
  const x = Number(transArr[0]);
  const y = Number(transArr[1]);
  const z = Number(transArr[2]);
  const w = Number(rotArr[0]);
  const qx = Number(rotArr[1]);
  const qy = Number(rotArr[2]);
  const qz = Number(rotArr[3]);
  const norm = Math.hypot(w, qx, qy, qz);
  if (norm < 1e-4) {
    diagnostics.push({
      id: `err-quat-zero-${line}`,
      line,
      severity: 'error',
      category: 'semantic',
      code: '40008',
      message: '四元数 [q1,q2,q3,q4] 模长为 0（无效姿态），例如垂直向下可用 [0,0,1,0]',
    });
    return null;
  }
  if (Math.abs(norm - 1) > 0.05) {
    diagnostics.push({
      id: `warn-quat-norm-${line}`,
      line,
      severity: 'warning',
      category: 'semantic',
      code: '40012',
      message: `四元数模长为 ${norm.toFixed(3)}（标准值应为 1.0），仿真器已自动归一化`,
      hint: 'ABB 控制器要求四元数满足 q1²+q2²+q3²+q4² = 1',
    });
  }
  const cfArr = Array.isArray(arr[2]) && arr[2].length === 4 ? arr[2].map(Number) : [0, 0, 0, 0];
  const exArr = Array.isArray(arr[3]) ? arr[3].map(Number) : [9e9, 9e9, 9e9, 9e9, 9e9, 9e9];
  return {
    trans: { x, y, z },
    rot: { w: w / norm, x: qx / norm, y: qy / norm, z: qz / norm },
    robconf: [cfArr[0], cfArr[1], cfArr[2], cfArr[3]],
    extax: exArr,
  };
}

function parseJointTargetFromArray(arr: RuntimeValue, line: number, diagnostics: Diagnostic[]): JointAngles | null {
  if (!Array.isArray(arr)) return null;
  // jointtarget is [[j1,j2,j3,j4,j5,j6],[9E9,...]] or shorthand [j1,j2,j3,j4,j5,j6]
  const inner = Array.isArray(arr[0]) ? arr[0] : arr;
  if (inner.length !== 6) {
    diagnostics.push({
      id: `err-jt-dim-${line}`,
      line,
      severity: 'error',
      category: 'semantic',
      code: '40008',
      message: 'jointtarget 必须包含 6 个关节角度 [J1,J2,J3,J4,J5,J6]',
    });
    return null;
  }
  return inner.map(Number) as JointAngles;
}

function parseToolDataFromArray(name: string, arr: RuntimeValue): ToolData {
  // [TRUE, [[x,y,z],[q1,q2,q3,q4]], [mass, ...]]
  let trans: Vec3 = { x: 0, y: 0, z: 0 };
  let rot: Quat = { w: 1, x: 0, y: 0, z: 0 };
  if (Array.isArray(arr) && Array.isArray(arr[1])) {
    const tf = arr[1] as RuntimeValue[];
    if (Array.isArray(tf[0]) && tf[0].length === 3) {
      trans = { x: Number(tf[0][0]), y: Number(tf[0][1]), z: Number(tf[0][2]) };
    }
    if (Array.isArray(tf[1]) && tf[1].length === 4) {
      rot = { w: Number(tf[1][0]), x: Number(tf[1][1]), y: Number(tf[1][2]), z: Number(tf[1][3]) };
    }
  }
  const low = name.toLowerCase();
  let toolType: ToolData['toolType'] = 'none';
  if (low.includes('pen') || low.includes('glue') || low.includes('tujiao')) toolType = 'glue_pen';
  else if (low.includes('suction') || low.includes('vac') || low.includes('xipan')) toolType = 'suction';
  else if (low.includes('grip') || low.includes('jiazhua')) toolType = 'gripper';
  else if (low.includes('drill') || low.includes('zuan') || low.includes('spindle')) toolType = 'drill';
  return { name, robhold: true, tframe: { trans, rot }, toolType };
}

function parseWObjDataFromArray(name: string, arr: RuntimeValue): WObjData {
  // [FALSE, TRUE, "", [[ux,uy,uz],[uq1..4]], [[ox,oy,oz],[oq1..4]]]
  const idFrame = { trans: { x: 0, y: 0, z: 0 }, rot: { w: 1, x: 0, y: 0, z: 0 } };
  const parseFrame = (f: unknown) => {
    if (!Array.isArray(f) || !Array.isArray(f[0]) || !Array.isArray(f[1])) return idFrame;
    return {
      trans: { x: Number(f[0][0]), y: Number(f[0][1]), z: Number(f[0][2]) },
      rot: { w: Number(f[1][0]), x: Number(f[1][1]), y: Number(f[1][2]), z: Number(f[1][3]) },
    };
  };
  if (Array.isArray(arr)) {
    return {
      name,
      uframe: parseFrame(arr[3]),
      oframe: parseFrame(arr[4]),
    };
  }
  return { name, uframe: idFrame, oframe: idFrame };
}

export function interpretRapid(program: RapidProgram, env: BuiltinEnv): InterpretOutput {
  const diagnostics: Diagnostic[] = [...program.diagnostics];
  const commands: ExecutionCommand[] = [];
  const tools = new Map<string, ToolData>();
  const wobjs = new Map<string, WObjData>();
  const vars = new Map<string, RuntimeValue>();

  // Load built-in tools, wobjs, preset targets
  for (const [k, v] of Object.entries(env.tools)) {
    tools.set(k.toLowerCase(), v);
    vars.set(k.toLowerCase(), v);
  }
  for (const [k, v] of Object.entries(env.wobjs)) {
    wobjs.set(k.toLowerCase(), v);
    vars.set(k.toLowerCase(), v);
  }
  if (env.presetTargets) {
    for (const [k, v] of Object.entries(env.presetTargets)) {
      vars.set(k.toLowerCase(), v);
    }
  }
  if (env.presetJoints) {
    for (const [k, v] of Object.entries(env.presetJoints)) {
      vars.set(k.toLowerCase(), v);
    }
  }

  // Built-in standard speed/zone identifiers
  for (const [k, v] of Object.entries(SPEED_MAP)) vars.set(k, v);
  for (const [k, v] of Object.entries(ZONE_MAP)) vars.set(k, v);

  // Continue semantic analysis even if parse errors occurred so undefined targets/vars are reported in one pass.
  const hadParseErrors = diagnostics.some((d) => d.severity === 'error');

  const MAX_STEPS = 4000;
  let stepCount = 0;

  function evalExpr(expr: RapidExpr, localScope: Map<string, RuntimeValue>): RuntimeValue {
    switch (expr.kind) {
      case 'number':
        return expr.value as number;
      case 'string':
        return expr.value as string;
      case 'bool':
        return expr.value as boolean;
      case 'array':
        return (expr.elements || []).map((e) => evalExpr(e, localScope));
      case 'ident': {
        const key = (expr.name || '').toLowerCase();
        if (localScope.has(key)) return localScope.get(key)!;
        if (vars.has(key)) return vars.get(key)!;
        // Support any standard ABB speeddata (v5..v7000) and zonedata (z0..z200)
        const speedMatch = /^v(\d+)$/i.exec(key);
        if (speedMatch) return Number(speedMatch[1]);
        const zoneMatch = /^z(\d+)$/i.exec(key);
        if (zoneMatch) return Number(zoneMatch[1]);
        // IO signals used as identifiers
        if (key.startsWith('do_') || key.startsWith('di_')) return expr.name!;
        const knownNames = [...localScope.keys(), ...vars.keys()];
        const suggestion = findClosestName(expr.name || '', knownNames);
        diagnostics.push({
          id: `err-undef-${expr.line}-${key}`,
          line: expr.line,
          severity: 'error',
          category: 'semantic',
          code: '40003',
          message: `未定义的点位或变量 "${expr.name}"`,
          hint: suggestion
            ? `请检查拼写，你是不是想用 "${suggestion}"？`
            : `请先在 MODULE 顶部使用 CONST robtarget ${expr.name} := ...; 或 VAR num ${expr.name} := 0; 定义它`,
        });
        return 0;
      }
      case 'unary': {
        const r = evalExpr(expr.right!, localScope);
        if (expr.op === '-') return -Number(r);
        if (expr.op === '+') return +Number(r);
        if (expr.op === 'NOT') return !Boolean(r);
        return r;
      }
      case 'binary': {
        const l = evalExpr(expr.left!, localScope);
        const r = evalExpr(expr.right!, localScope);
        switch (expr.op) {
          case '+':
            return typeof l === 'string' || typeof r === 'string' ? `${l}${r}` : Number(l) + Number(r);
          case '-':
            return Number(l) - Number(r);
          case '*':
            return Number(l) * Number(r);
          case '/':
            return Number(r) === 0 ? 0 : Number(l) / Number(r);
          case 'DIV':
            return Number(r) === 0 ? 0 : Math.trunc(Number(l) / Number(r));
          case 'MOD':
            return Number(r) === 0 ? 0 : Number(l) % Number(r);
          case '=':
            return l === r;
          case '<>':
            return l !== r;
          case '<':
            return Number(l) < Number(r);
          case '>':
            return Number(l) > Number(r);
          case '<=':
            return Number(l) <= Number(r);
          case '>=':
            return Number(l) >= Number(r);
          case 'AND':
            return Boolean(l) && Boolean(r);
          case 'OR':
            return Boolean(l) || Boolean(r);
          default:
            return 0;
        }
      }
      case 'call': {
        const fn = (expr.name || '').toLowerCase();
        const args = (expr.args || []).map((a) => evalExpr(a, localScope));
        if (fn === 'offs') {
          if (args.length !== 4 || !isRobTarget(args[0])) {
            diagnostics.push({
              id: `err-offs-${expr.line}`,
              line: expr.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: 'Offs() 参数错误，格式应为 Offs(点位, dx, dy, dz)',
              hint: '例如：Offs(pPick, 0, 0, 60) 表示沿工件坐标系 Z 轴偏移 +60 mm',
            });
            return args[0] || 0;
          }
          const base = args[0];
          return {
            ...base,
            trans: {
              x: base.trans.x + Number(args[1]),
              y: base.trans.y + Number(args[2]),
              z: base.trans.z + Number(args[3]),
            },
          };
        }
        if (fn === 'reltool') {
          if (args.length < 4 || !isRobTarget(args[0])) {
            diagnostics.push({
              id: `err-reltool-${expr.line}`,
              line: expr.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: 'RelTool() 参数错误，格式应为 RelTool(点位, dx, dy, dz)',
            });
            return args[0] || 0;
          }
          const base = args[0];
          const R = quatToMat3(base.rot);
          const delta = mulMat3Vec(R, { x: Number(args[1]), y: Number(args[2]), z: Number(args[3]) });
          let rot = base.rot;
          if (expr.namedArgs?.rz) {
            const rzRad = (Number(evalExpr(expr.namedArgs.rz, localScope)) * Math.PI) / 180;
            const c = Math.cos(rzRad);
            const s = Math.sin(rzRad);
            rot = mat3ToQuat(mulMat3(R, [c, -s, 0, s, c, 0, 0, 0, 1]));
          }
          return {
            ...base,
            trans: {
              x: base.trans.x + delta.x,
              y: base.trans.y + delta.y,
              z: base.trans.z + delta.z,
            },
            rot,
          };
        }
        if (fn === 'abs') return Math.abs(Number(args[0]));
        if (fn === 'sqrt') return Math.sqrt(Math.max(0, Number(args[0])));
        if (fn === 'sin') return Math.sin((Number(args[0]) * Math.PI) / 180);
        if (fn === 'cos') return Math.cos((Number(args[0]) * Math.PI) / 180);
        if (fn === 'numtostr') return Number(args[0]).toFixed(Number(args[1] ?? 0));
        return 0;
      }
    }
  }

  function registerDecl(decl: RapidDecl, scope: Map<string, RuntimeValue>) {
    const key = decl.name.toLowerCase();
    const rawVal = decl.init ? evalExpr(decl.init, scope) : 0;
    if (decl.dataType === 'robtarget') {
      const rt = isRobTarget(rawVal) ? rawVal : parseRobTargetFromArray(rawVal, decl.line, diagnostics);
      if (rt) scope.set(key, rt);
    } else if (decl.dataType === 'jointtarget') {
      const jt = isJointTarget(rawVal) ? rawVal : parseJointTargetFromArray(rawVal, decl.line, diagnostics);
      if (jt) scope.set(key, jt);
    } else if (decl.dataType === 'tooldata') {
      const td = parseToolDataFromArray(decl.name, rawVal);
      tools.set(key, td);
      scope.set(key, td);
    } else if (decl.dataType === 'wobjdata') {
      const wd = parseWObjDataFromArray(decl.name, rawVal);
      wobjs.set(key, wd);
      scope.set(key, wd);
    } else if (decl.dataType === 'num') {
      scope.set(key, Number(rawVal));
    } else if (decl.dataType === 'bool') {
      scope.set(key, Boolean(rawVal));
    } else if (decl.dataType === 'string') {
      scope.set(key, String(rawVal));
    } else {
      scope.set(key, rawVal);
    }
  }

  for (const d of program.decls) {
    registerDecl(d, vars);
  }

  function resolveSpeed(expr: RapidExpr | undefined, scope: Map<string, RuntimeValue>): { speedMmS: number; speedName?: string } {
    if (!expr) return { speedMmS: 200, speedName: 'v200' };
    if (expr.kind === 'ident') {
      const k = (expr.name || '').toLowerCase();
      if (SPEED_MAP[k] !== undefined) return { speedMmS: SPEED_MAP[k], speedName: k };
    }
    const v = evalExpr(expr, scope);
    if (Array.isArray(v) && typeof v[0] === 'number') {
      const s = Math.max(1, v[0]);
      return { speedMmS: s, speedName: `v${Math.round(s)}` };
    }
    const s = Math.max(1, Number(v) || 200);
    return { speedMmS: s, speedName: `v${Math.round(s)}` };
  }

  function resolveZone(expr: RapidExpr | undefined, scope: Map<string, RuntimeValue>): { zoneMm: number; zoneName?: string } {
    if (!expr) return { zoneMm: 0, zoneName: 'fine' };
    if (expr.kind === 'ident') {
      const k = (expr.name || '').toLowerCase();
      if (ZONE_MAP[k] !== undefined) return { zoneMm: ZONE_MAP[k], zoneName: k };
    }
    const v = evalExpr(expr, scope);
    const z = Math.max(0, Number(v) || 0);
    return { zoneMm: z, zoneName: z <= 0 ? 'fine' : `z${Math.round(z)}` };
  }

  function resolveToolName(expr: RapidExpr | undefined, line: number): string {
    if (!expr) return 'tool0';
    if (expr.kind === 'ident') {
      const k = (expr.name || '').toLowerCase();
      if (tools.has(k)) return k;
      diagnostics.push({
        id: `err-tool-${line}`,
        line,
        severity: 'error',
        category: 'semantic',
        code: '40003',
        message: `未定义的工具坐标系 "${expr.name}"`,
        hint: `可用工具：${Array.from(tools.keys()).join(', ')}`,
      });
    }
    return 'tool0';
  }

  function resolveWObjName(namedArgs: Record<string, RapidExpr>, line: number): string {
    const wobjExpr = namedArgs['wobj'];
    if (!wobjExpr) return 'wobj0';
    if (wobjExpr.kind === 'ident') {
      const k = (wobjExpr.name || '').toLowerCase();
      if (wobjs.has(k)) return k;
      diagnostics.push({
        id: `err-wobj-${line}`,
        line,
        severity: 'error',
        category: 'semantic',
        code: '40003',
        message: `未定义的工件坐标系 "${wobjExpr.name}"`,
        hint: `可用工件坐标系：${Array.from(wobjs.keys()).join(', ')}`,
      });
    }
    return 'wobj0';
  }

  function execStmts(stmts: RapidStmt[], localScope: Map<string, RuntimeValue>, callDepth: number): boolean {
    for (const stmt of stmts) {
      if (++stepCount > MAX_STEPS) {
        diagnostics.push({
          id: `err-loop-limit-${stmt.line}`,
          line: stmt.line,
          severity: 'error',
          category: 'semantic',
          code: '40007',
          message: `程序执行步数超过上限（${MAX_STEPS} 步），可能存在死循环`,
          hint: '请检查 FOR / WHILE 循环终止条件或递归调用',
        });
        return true;
      }

      if (stmt.kind === 'return') return true;

      if (stmt.kind === 'assign') {
        const key = stmt.target.toLowerCase();
        const val = evalExpr(stmt.expr, localScope);
        if (localScope.has(key)) localScope.set(key, val);
        else vars.set(key, val);
        continue;
      }

      if (stmt.kind === 'for') {
        const from = Math.round(Number(evalExpr(stmt.from, localScope)));
        const to = Math.round(Number(evalExpr(stmt.to, localScope)));
        const step = stmt.step ? Math.round(Number(evalExpr(stmt.step, localScope))) : from <= to ? 1 : -1;
        if (step === 0) continue;
        const key = stmt.varName.toLowerCase();
        const useModuleVar = !localScope.has(key) && vars.has(key);
        for (let i = from; step > 0 ? i <= to : i >= to; i += step) {
          if (useModuleVar) vars.set(key, i);
          else localScope.set(key, i);
          if (execStmts(stmt.body, localScope, callDepth)) return true;
        }
        continue;
      }

      if (stmt.kind === 'while') {
        while (Boolean(evalExpr(stmt.cond, localScope))) {
          if (execStmts(stmt.body, localScope, callDepth)) return true;
          if (++stepCount > MAX_STEPS) {
            diagnostics.push({
              id: `err-while-inf-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40007',
              message: `第 ${stmt.line} 行 WHILE 循环可能为死循环，已中止执行`,
            });
            return true;
          }
        }
        continue;
      }

      if (stmt.kind === 'if') {
        let matched = false;
        for (const br of stmt.branches) {
          if (Boolean(evalExpr(br.cond, localScope))) {
            matched = true;
            if (execStmts(br.body, localScope, callDepth)) return true;
            break;
          }
        }
        if (!matched && stmt.elseBody) {
          if (execStmts(stmt.elseBody, localScope, callDepth)) return true;
        }
        continue;
      }

      if (stmt.kind === 'call_stmt') {
        const cmd = stmt.name.toLowerCase();

        if (cmd === 'movej' || cmd === 'movel') {
          if (stmt.args.length < 4) {
            diagnostics.push({
              id: `err-move-args-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: `${stmt.name} 至少需要 4 个参数：目标点, 速度, 转弯半径, 工具（当前仅 ${stmt.args.length} 个）`,
              hint: `正确格式：${stmt.name} p1, v200, z10, tool_pen\\WObj:=wobj0;`,
            });
            continue;
          }
          const targetVal = evalExpr(stmt.args[0], localScope);
          if (!isRobTarget(targetVal)) {
            diagnostics.push({
              id: `err-move-type-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: `${stmt.name} 的第 1 个参数必须是 robtarget 点位类型`,
              hint: isJointTarget(targetVal)
                ? '你传入的是 jointtarget（关节目标），应改用 MoveAbsJ 指令！'
                : '请检查该点位是否使用 CONST robtarget 定义',
            });
            continue;
          }
          const sp = resolveSpeed(stmt.args[1], localScope);
          const zn = resolveZone(stmt.args[2], localScope);
          commands.push({
            kind: 'motion',
            motionType: cmd === 'movej' ? 'MoveJ' : 'MoveL',
            line: stmt.line,
            targetName: stmt.args[0].kind === 'ident' ? stmt.args[0].name : undefined,
            target: targetVal,
            speedMmS: sp.speedMmS,
            speedName: sp.speedName,
            zoneMm: zn.zoneMm,
            zoneName: zn.zoneName,
            toolName: resolveToolName(stmt.args[3], stmt.line),
            wobjName: resolveWObjName(stmt.namedArgs, stmt.line),
          });
          continue;
        }

        if (cmd === 'movec') {
          if (stmt.args.length < 5) {
            diagnostics.push({
              id: `err-movec-args-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: `MoveC 圆弧指令需要 5 个参数：中间点, 终点, 速度, 转弯半径, 工具（当前仅 ${stmt.args.length} 个）`,
              hint: '正确格式：MoveC pVia, pTo, v100, z1, tool_pen\\WObj:=wobj0;',
            });
            continue;
          }
          const viaVal = evalExpr(stmt.args[0], localScope);
          const toVal = evalExpr(stmt.args[1], localScope);
          if (!isRobTarget(viaVal) || !isRobTarget(toVal)) {
            diagnostics.push({
              id: `err-movec-type-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: 'MoveC 的前两个参数（圆弧中间点与终点）都必须是 robtarget 类型',
            });
            continue;
          }
          const sp = resolveSpeed(stmt.args[2], localScope);
          const zn = resolveZone(stmt.args[3], localScope);
          commands.push({
            kind: 'motion',
            motionType: 'MoveC',
            line: stmt.line,
            viaTarget: viaVal,
            target: toVal,
            speedMmS: sp.speedMmS,
            speedName: sp.speedName,
            zoneMm: zn.zoneMm,
            zoneName: zn.zoneName,
            toolName: resolveToolName(stmt.args[4], stmt.line),
            wobjName: resolveWObjName(stmt.namedArgs, stmt.line),
          });
          continue;
        }

        if (cmd === 'moveabsj') {
          if (stmt.args.length < 4) {
            diagnostics.push({
              id: `err-moveabsj-args-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: `MoveAbsJ 需要 4 个参数：关节目标, 速度, 转弯半径, 工具（当前仅 ${stmt.args.length} 个）`,
              hint: '正确格式：MoveAbsJ jHome, v500, fine, tool0;',
            });
            continue;
          }
          const jtVal = evalExpr(stmt.args[0], localScope);
          if (!isJointTarget(jtVal)) {
            diagnostics.push({
              id: `err-moveabsj-type-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: 'MoveAbsJ 的第 1 个参数必须是 jointtarget（6轴角度），不能传 robtarget',
              hint: '如果要运动到笛卡尔坐标点位，请改用 MoveJ 或 MoveL',
            });
            continue;
          }
          const sp = resolveSpeed(stmt.args[1], localScope);
          const zn = resolveZone(stmt.args[2], localScope);
          commands.push({
            kind: 'motion',
            motionType: 'MoveAbsJ',
            line: stmt.line,
            jointTarget: jtVal,
            speedMmS: sp.speedMmS,
            speedName: sp.speedName,
            zoneMm: zn.zoneMm,
            zoneName: zn.zoneName,
            toolName: resolveToolName(stmt.args[3], stmt.line),
            wobjName: resolveWObjName(stmt.namedArgs, stmt.line),
          });
          continue;
        }

        if (cmd === 'setdo') {
          if (stmt.args.length < 2) {
            diagnostics.push({
              id: `err-setdo-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: 'SetDO 需要 2 个参数：信号名, 0或1（例如：SetDO do_suction, 1;）',
            });
            continue;
          }
          const sig = stmt.args[0].kind === 'ident' ? stmt.args[0].name! : String(evalExpr(stmt.args[0], localScope));
          const val = Number(evalExpr(stmt.args[1], localScope)) !== 0;
          commands.push({ kind: 'io', line: stmt.line, signal: sig.toLowerCase(), value: val });
          continue;
        }

        if (cmd === 'set' || cmd === 'reset') {
          if (stmt.args.length < 1) {
            diagnostics.push({
              id: `err-setreset-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: `${stmt.name} 需要 1 个数字输出信号名（例如：${stmt.name} do_suction;）`,
            });
            continue;
          }
          const sig = stmt.args[0].kind === 'ident' ? stmt.args[0].name! : String(evalExpr(stmt.args[0], localScope));
          commands.push({ kind: 'io', line: stmt.line, signal: sig.toLowerCase(), value: cmd === 'set' });
          continue;
        }

        if (cmd === 'waittime') {
          const secs = stmt.args.length > 0 ? Number(evalExpr(stmt.args[0], localScope)) : 0.5;
          if (secs < 0 || Number.isNaN(secs)) {
            diagnostics.push({
              id: `err-wait-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40004',
              message: 'WaitTime 的等待时间必须为非负数（单位：秒）',
            });
            continue;
          }
          commands.push({ kind: 'wait', line: stmt.line, seconds: Math.min(secs, 10) });
          continue;
        }

        if (cmd === 'tpwrite') {
          const text = stmt.args.length > 0 ? String(evalExpr(stmt.args[0], localScope)) : '';
          commands.push({ kind: 'log', line: stmt.line, text });
          continue;
        }

        if (cmd === 'incr' || cmd === 'decr') {
          if (stmt.args[0]?.kind === 'ident') {
            const k = stmt.args[0].name!.toLowerCase();
            const cur = Number(localScope.has(k) ? localScope.get(k) : vars.get(k) ?? 0);
            const next = cmd === 'incr' ? cur + 1 : cur - 1;
            if (localScope.has(k)) localScope.set(k, next);
            else vars.set(k, next);
          }
          continue;
        }

        if (cmd === 'add') {
          if (stmt.args[0]?.kind === 'ident' && stmt.args[1]) {
            const k = stmt.args[0].name!.toLowerCase();
            const cur = Number(localScope.has(k) ? localScope.get(k) : vars.get(k) ?? 0);
            const delta = Number(evalExpr(stmt.args[1], localScope));
            if (localScope.has(k)) localScope.set(k, cur + delta);
            else vars.set(k, cur + delta);
          }
          continue;
        }

        if (cmd === 'velset') {
          const overridePct = stmt.args.length >= 1 ? Math.max(1, Math.min(100, Number(evalExpr(stmt.args[0], localScope)) || 100)) : 100;
          const maxMmS = stmt.args.length >= 2 ? Math.max(5, Number(evalExpr(stmt.args[1], localScope)) || 5000) : 5000;
          commands.push({ kind: 'velset', line: stmt.line, overridePct, maxMmS });
          continue;
        }

        if (cmd === 'accset') {
          const accPct = stmt.args.length >= 1 ? Math.max(20, Math.min(100, Number(evalExpr(stmt.args[0], localScope)) || 100)) : 100;
          const rampPct = stmt.args.length >= 2 ? Math.max(10, Math.min(100, Number(evalExpr(stmt.args[1], localScope)) || 100)) : 100;
          commands.push({ kind: 'accset', line: stmt.line, accPct, rampPct });
          continue;
        }

        if (cmd === 'confl' || cmd === 'confj' || cmd === 'waitdi') {
          // Valid ABB controller directives accepted silently
          continue;
        }

        if (cmd === 'stop') {
          commands.push({ kind: 'log', line: stmt.line, text: '程序遇到 Stop 指令暂停' });
          return true;
        }

        // User-defined PROC call
        const proc = program.procs.get(cmd);
        if (proc) {
          if (callDepth > 16) {
            diagnostics.push({
              id: `err-recursion-${stmt.line}`,
              line: stmt.line,
              severity: 'error',
              category: 'semantic',
              code: '40007',
              message: `子程序 ${proc.name}() 嵌套调用深度超限，请检查是否存在无限递归`,
            });
            return true;
          }
          const subScope = new Map<string, RuntimeValue>();
          for (const d of proc.decls) registerDecl(d, subScope);
          execStmts(proc.body, subScope, callDepth + 1);
        }
      }
    }
    return false;
  }

  const mainProc = program.procs.get('main');
  if (mainProc) {
    const mainScope = new Map<string, RuntimeValue>();
    for (const d of mainProc.decls) registerDecl(d, mainScope);
    execStmts(mainProc.body, mainScope, 0);
  }

  if (hadParseErrors || diagnostics.some((d) => d.severity === 'error')) {
    return { commands: [], diagnostics, tools, wobjs };
  }
  return { commands, diagnostics, tools, wobjs };
}
