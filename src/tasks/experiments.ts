import sceneMeta from '../assets/scene-meta.json';
import type { BuiltinEnv } from '../rapid/interpreter';
import type { Diagnostic, JointAngles, ToolData, TrajectorySample, Vec3, WObjData } from '../rapid/types';
import type { SimulatorSceneConfig, TaskEvaluator, WorkpieceInit } from '../robotics/simulator';
import type { DynamicWorkstationKnowledge } from '../ai/knowledgeBase';

const [bx, by, bz] = sceneMeta.stationsRobotMm.boardCenter;
const [bax, bay, baz] = sceneMeta.stationsRobotMm.boardArrayOrigin;
const [nx, ny, nz] = sceneMeta.stationsRobotMm.tcpNeedleTip;
const [pkx, pky, pkz] = sceneMeta.stationsRobotMm.palletPickPos;
const [cdx, cdy, cdz] = sceneMeta.stationsRobotMm.chuteDropPos;
const [plx, ply, plz] = sceneMeta.stationsRobotMm.palletPlaceOrigin;
const [cylx, cyly, cylz] = sceneMeta.stationsRobotMm.cylinderPickOrigin;
const cylinderStrokeMm = sceneMeta.stationsRobotMm.cylinderStrokeMm;
const rackGripper = sceneMeta.stationsRobotMm.toolRackSlots.gripper;
const rackSuction = sceneMeta.stationsRobotMm.toolRackSlots.suction;
const rackPen = sceneMeta.stationsRobotMm.toolRackSlots.glue_pen;
const rackDrill = sceneMeta.stationsRobotMm.toolRackSlots.drill;
const tableSurfaceZ = sceneMeta.stationsRobotMm.tableSurfaceZ;

export const BUILTIN_TOOLS: Record<string, ToolData> = {
  tool0: {
    name: 'tool0',
    robhold: true,
    tframe: { trans: { x: 0, y: 0, z: 0 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    toolType: 'none',
  },
  tool_pen: {
    name: 'tool_pen',
    robhold: true,
    tframe: { trans: { x: -0.1, y: 0, z: 208.9 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    toolType: 'glue_pen',
  },
  tool_suction: {
    name: 'tool_suction',
    robhold: true,
    tframe: { trans: { x: 0, y: 0, z: 178.1 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    toolType: 'suction',
  },
  tool_gripper: {
    name: 'tool_gripper',
    robhold: true,
    tframe: { trans: { x: 0, y: 0, z: 190.8 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    toolType: 'gripper',
  },
  tool_drill: {
    name: 'tool_drill',
    robhold: true,
    tframe: { trans: { x: -41.1, y: 0, z: 211.1 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    toolType: 'drill',
  },
};

export const BUILTIN_WOBJS: Record<string, WObjData> = {
  wobj0: {
    name: 'wobj0',
    uframe: { trans: { x: 0, y: 0, z: 0 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    oframe: { trans: { x: 0, y: 0, z: 0 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
  },
  wobj_board: {
    name: 'wobj_board',
    uframe: { trans: { x: bx, y: by, z: bz }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    oframe: { trans: { x: 0, y: 0, z: 0 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
  },
  wobj_pallet: {
    name: 'wobj_pallet',
    uframe: { trans: { x: plx, y: ply, z: plz }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    oframe: { trans: { x: 0, y: 0, z: 0 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
  },
};

export const HOME_JOINTS: JointAngles = [0, 0, 0, 0, 90, 0];

/** Single source of truth for the tool mounted on the flange at each task's initial state */
export function getTaskInitialTool(taskId: string): string {
  if (taskId.startsWith('exp-toolchange-') || taskId === 'exp-drill-polish') return 'tool0';
  if (taskId.includes('cylinder')) return 'tool_gripper';
  if (taskId.includes('pallet') || taskId.includes('shape-sorting') || taskId.includes('process')) {
    return 'tool_suction';
  }
  return 'tool_pen';
}

export function createDefaultWorkpieces(taskId?: string): WorkpieceInit[] {
  // 6 H-shaped blocks seated flush on top of the sliding rack deck plate (Y_w = 0.8833 -> center z_r = 172.3 mm)
  const hColors = ['#f43f5e', '#f59e0b', '#10b981', '#0ea5e9', '#8b5cf6', '#64748b'];
  const hBlocks: WorkpieceInit[] = hColors.map((color, idx) => ({
    id: `H_${idx + 1}`,
    label: `H形工件#${idx + 1}`,
    pos: {
      x: cylx + idx * 50,
      y: cyly + cylinderStrokeMm,
      z: 172.3,
    },
    color,
    shape: 'h_block',
    onCylinderRack: true,
  }));

  // 5 colored suctionable shape blocks seated on Tray A (square stack, inner floor Y_w = 0.7660 -> z_r = 49.5, center = 53.5 mm)
  const w2rShape = (xw: number, yw: number, zw: number) => ({
    x: Number(((zw + 0.1195) * 1000).toFixed(1)),
    y: Number(((xw - 0.1395) * 1000).toFixed(1)),
    z: Number(((yw - 0.7165) * 1000).toFixed(1)),
  });
  const shapeBlocks: WorkpieceInit[] = [
    { id: 'SH_TRI',    label: '红色三角形工件', pos: w2rShape(0.4590, 0.7700, 0.2148), color: '#ef4444', shape: 'shape_triangle' },
    { id: 'SH_RECT_T', label: '橙色竖矩形工件', pos: w2rShape(0.4359, 0.7700, 0.2420), color: '#f97316', shape: 'shape_rect_tall' },
    { id: 'SH_SQUARE', label: '绿色正方形工件', pos: w2rShape(0.4020, 0.7700, 0.2300), color: '#10b981', shape: 'shape_square' },
    { id: 'SH_RECT_W', label: '蓝色扁矩形工件', pos: w2rShape(0.4259, 0.7700, 0.1960), color: '#3b82f6', shape: 'shape_rect_wide' },
    { id: 'SH_CIRCLE', label: '紫色圆形工件',   pos: w2rShape(0.4022, 0.7700, 0.2610), color: '#a855f7', shape: 'shape_circle' },
  ];

  // Only spawn pallet workpieces on the left inclined chute for tasks that actually pick from the chute
  const chuteZ = (yMm: number) => {
    const t = Math.max(0, Math.min(1, (-239.5 - yMm) / (-239.5 - -469.5)));
    return 88.0 + t * (246.0 - 88.0) + 12;
  };
  const allPalletWps: WorkpieceInit[] = [
    { id: 'WP_1', label: '方形工件#1', pos: { x: pkx, y: pky, z: chuteZ(pky) }, color: '#f59e0b', shape: 'box' },
    { id: 'WP_2', label: '圆形工件#2', pos: { x: pkx, y: pky - 46, z: chuteZ(pky - 46) }, color: '#ef4444', shape: 'cylinder' },
    { id: 'WP_3', label: '方形工件#3', pos: { x: pkx, y: pky - 92, z: chuteZ(pky - 92) }, color: '#3b82f6', shape: 'box' },
    { id: 'WP_4', label: '圆形工件#4', pos: { x: pkx, y: pky - 138, z: chuteZ(pky - 138) }, color: '#10b981', shape: 'cylinder' },
  ];

  if (taskId === 'exp-palletizing') {
    return [...allPalletWps, ...hBlocks, ...shapeBlocks];
  }
  if (
    taskId === 'exp-toolchange-gripper' ||
    taskId === 'exp-toolchange-multi' ||
    taskId === 'debug-process' ||
    taskId === 'free-training'
  ) {
    return [...allPalletWps.slice(0, 2), ...hBlocks, ...shapeBlocks];
  }

  // Startup / glue / TCP / welder / cylinder / shape tasks: keep the left chute clean & uncluttered
  return [...hBlocks, ...shapeBlocks];
}

export function getSceneConfig(taskId?: string): SimulatorSceneConfig {
  return {
    tableSurfaceZ,
    boardCenter: { x: bx, y: by, z: bz },
    boardArrayOrigin: { x: bax, y: bay, z: baz },
    tcpNeedleTip: { x: nx, y: ny, z: nz },
    palletPickPos: { x: pkx, y: pky, z: pkz },
    chuteDropPos: { x: cdx, y: cdy, z: cdz },
    palletPlaceOrigin: { x: plx, y: ply, z: plz },
    cylinderPickOrigin: { x: cylx, y: cyly, z: cylz },
    cylinderStrokeMm,
    toolRackSlots: {
      gripper: { x: rackGripper[0], y: rackGripper[1], z: rackGripper[2] },
      suction: { x: rackSuction[0], y: rackSuction[1], z: rackSuction[2] },
      glue_pen: { x: rackPen[0], y: rackPen[1], z: rackPen[2] },
      drill: { x: rackDrill[0], y: rackDrill[1], z: rackDrill[2] },
    },
    workpieces: createDefaultWorkpieces(taskId),
  };
}

export function getBuiltinEnv(): BuiltinEnv {
  return {
    tools: BUILTIN_TOOLS,
    wobjs: BUILTIN_WOBJS,
    presetJoints: {
      jhome: HOME_JOINTS,
    },
  };
}

export function getWorkstationKnowledge(): DynamicWorkstationKnowledge {
  return {
    robotModel: 'ABB IRB 120-3/0.58 (IRC5 Compact)',
    workstationModel: 'MK-RKH01-00-00 工业机器人操作与运维工作站',
    boardCenter: [bx, by, bz],
    boardArrayOrigin: [bax, bay, baz],
    tcpNeedleTip: [nx, ny, nz],
    palletPickPos: [pkx, pky, pkz],
    chuteDropPos: [cdx, cdy, cdz],
    palletPlaceOrigin: [plx, ply, plz],
    cylinderPickOrigin: [cylx, cyly, cylz],
    toolRackSlots: {
      gripper: [rackGripper[0], rackGripper[1], rackGripper[2]],
      suction: [rackSuction[0], rackSuction[1], rackSuction[2]],
      glue_pen: [rackPen[0], rackPen[1], rackPen[2]],
      drill: [rackDrill[0], rackDrill[1], rackDrill[2]],
    },
    tableSurfaceZ,
    tools: [
      { name: 'tool_pen', desc: 'RKH01-02-02 涂胶/TCP描图笔工具（后排2号位，直筒尖嘴）', tcpOffset: [-0.1, 0, 208.9] },
      { name: 'tool_suction', desc: 'RKH01-02 真空吸盘工具（后排3号位，波纹硅胶吸盘）', tcpOffset: [0, 0, 178.1] },
      { name: 'tool_gripper', desc: 'RKH01-02-03 气动手指夹爪工具（后排1号位）', tcpOffset: [0, 0, 190.8] },
      { name: 'tool_drill', desc: '电钻/主轴工具（前方独立支架，滚花夹头钻头）', tcpOffset: [-41.1, 0, 211.1] },
    ],
    signals: [
      { name: 'do_glue', desc: '涂胶/描图出胶控制（1=出胶/画线，0=停止）' },
      { name: 'do_suction', desc: '真空吸盘吸附控制（1=吸取工件，0=释放工件）' },
      { name: 'do_gripper', desc: '气动夹爪控制（1=闭合夹取，0=张开释放）' },
      { name: 'do_cylinder', desc: '气缸送料滑台控制（1=向左送出至取料位，0=缩回待机位）' },
      { name: 'do_drill', desc: '电钻主轴启停控制（1=启动钻孔/打磨，0=停止）' },
      { name: 'do_clamp', desc: '前方夹紧气缸压杆控制（1=摆臂夹紧工件，0=摆臂松开工件）' },
      { name: 'do_tool_lock', desc: '快换盘锁紧电磁阀（1=锁紧，0=解锁）' },
    ],
  };
}

export interface ExperimentTask {
  id: string;
  group: 'free' | 'curriculum' | 'debug';
  badge: string;
  title: string;
  summary: string;
  objective: string;
  cameraPreset: 'overview' | 'glue' | 'tcp' | 'pallet' | 'cylinder' | 'toolrack' | 'grind' | 'robot';
  defaultCode: string;
  evaluator?: TaskEvaluator;
}

function distXY(a: Vec3, b: Vec3): number {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

export const EXPERIMENTS: ExperimentTask[] = [
  {
    id: 'free-training',
    group: 'free',
    badge: '自由训练',
    title: '自由编程与全工位自主实训',
    summary: '无考核限制，自由编写 RAPID、切换 4 套快换工具、配合拟真示教器与 AI 助教探索工作站',
    objective:
      '自由实训沙盒：无固定考核条件，已预置涂胶学习板、TCP下针、码垛取料与码垛台标定基准点。你可以自由编写轨迹、用示教器示教取点，或直接让 AI 助教按你的想法生成程序并运行。',
    cameraPreset: 'overview',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 自由训练模式：MK-RKH01 全工位开放实训沙盒 (ABB IRB 120)
  ! 提示：可直接修改下方程序、使用「拟真示教器」示教取点，
  !       或在右侧用「AI 助教」/「3D 点选提问」生成自定义动作！
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 已标定工位基准点（单位 mm，基坐标系 wobj0）
  CONST robtarget pBoardCenter := [[${bx.toFixed(1)}, ${by.toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pTcpNeedle   := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${(nz + 3).toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPick        := [[${pkx.toFixed(1)}, ${pky.toFixed(1)}, ${pkz.toFixed(1)}], [0.1954, 0.6796, 0.6796, -0.1954], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPlace0      := [[${plx.toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    ! 初始化：关闭所有输出并回安全原点
    SetDO do_glue, 0;
    SetDO do_suction, 0;
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "进入自由训练模式...";

    ! 示例：移动到学习板中心上方 50mm 悬停（可自由替换为你自己的轨迹）
    MoveJ Offs(pBoardCenter, 0, 0, 50), v400, z10, tool_pen\\WObj:=wobj0;
    MoveL pBoardCenter, v150, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.3;
    MoveL Offs(pBoardCenter, 0, 0, 50), v300, z10, tool_pen\\WObj:=wobj0;

    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "自由训练程序执行完成！";
  ENDPROC
ENDMODULE`,
  },
  {
    id: 'exp-glue-trace',
    group: 'curriculum',
    badge: '实验一',
    title: '涂胶单元·编程学习板轨迹描图',
    summary: '掌握 MoveJ/MoveL/MoveC、Offs 安全抬升与涂胶 I/O 控制',
    objective:
      '使用 tool_pen 在涂胶单元编程学习板（RKH01-03-01）上完成一段“直线 + 圆弧”闭合涂胶轨迹，并做到：空移前关闭 do_glue、起止点使用 Offs 安全抬升、无碰撞且无语法错误。',
    cameraPreset: 'glue',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验一：MK-RKH01 涂胶单元编程学习板轨迹描图 (ABB IRB 120)
  ! 核心指令：MoveAbsJ / MoveJ / MoveL / MoveC / Offs / SetDO
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 编程学习板表面关键点位（基坐标系 wobj0，单位 mm）
  CONST robtarget p1 := [[${(bx - 42).toFixed(1)}, ${(by - 38).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget p2 := [[${(bx + 42).toFixed(1)}, ${(by - 38).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget p3 := [[${(bx + 42).toFixed(1)}, ${(by + 32).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pArcMid := [[${bx.toFixed(1)}, ${(by + 54).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget p4 := [[${(bx - 42).toFixed(1)}, ${(by + 32).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    ! 1. 初始化复位
    SetDO do_glue, 0;
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "开始涂胶单元轨迹演示...";

    ! 2. 关节快移至起点上方 55mm 安全过渡点
    MoveJ Offs(p1, 0, 0, 55), v500, z10, tool_pen\\WObj:=wobj0;
    ! 3. 直线垂直落笔并开启涂胶信号
    MoveL p1, v120, fine, tool_pen\\WObj:=wobj0;
    SetDO do_glue, 1;
    WaitTime 0.25;

    ! 4. 沿学习板描图：直线 -> 直线 -> 圆弧 -> 直线闭合
    MoveL p2, v150, z1, tool_pen\\WObj:=wobj0;
    MoveL p3, v150, z1, tool_pen\\WObj:=wobj0;
    MoveC pArcMid, p4, v120, z1, tool_pen\\WObj:=wobj0;
    MoveL p1, v150, fine, tool_pen\\WObj:=wobj0;

    ! 5. 关闭涂胶，垂直抬笔，返回安全原点
    SetDO do_glue, 0;
    WaitTime 0.2;
    MoveL Offs(p1, 0, 0, 55), v300, z10, tool_pen\\WObj:=wobj0;
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "实验一涂胶描图完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[], cfg: SimulatorSceneConfig) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const gluePoints = samples.filter((s) => s.glueDrawing);
        const usedArc = samples.some((s) => s.motionType === 'MoveC');
        const noDragWarn = !diagnostics.some((d) => d.code === '60015');
        const onBoard = gluePoints.some((s) => distXY(s.tcpBase, cfg.boardCenter) < 95);
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在程序或安全报错' },
          {
            name: '在编程学习板有效区域涂胶',
            passed: onBoard && gluePoints.length >= 15,
            detail: onBoard ? `已绘制 ${gluePoints.length} 个有效轨迹采样点` : '未在学习板表面检测到有效涂胶轨迹',
          },
          { name: '使用 MoveC 圆弧插补', passed: usedArc, detail: usedArc ? '包含 MoveC 圆弧段' : '尚未使用 MoveC 圆弧指令' },
          { name: '规范关胶无拖胶缺陷', passed: noDragWarn, detail: noDragWarn ? '空移前已规范关闭 do_glue' : '存在开胶空移拖胶警告' },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-palletizing',
    group: 'curriculum',
    badge: '实验二',
    title: '码垛单元·2×2 自动循环搬运码垛',
    summary: '掌握 FOR 双重循环、Offs 阵列计算、真空吸盘 I/O 与安全过渡',
    objective:
      '使用 tool_suction 真空吸盘，通过 FOR 双重循环与 Offs() 偏移函数，从码垛滑道（RKH01-04-07）依次吸取 4 个工件并整齐码放到码垛台（RKH01-04-03）2×2 阵位上。',
    cameraPreset: 'pallet',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验二：MK-RKH01 码垛单元 2x2 自动循环码垛 (ABB IRB 120)
  ! 核心指令：FOR 循环 / Offs 阵列计算 / SetDO / WaitTime / PROC
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPick := [[${pkx.toFixed(1)}, ${pky.toFixed(1)}, ${pkz.toFixed(1)}], [0.1954, 0.6796, 0.6796, -0.1954], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPlace0 := [[${plx.toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  VAR num row := 0;
  VAR num col := 0;
  VAR num count := 0;

  PROC PickPart()
    ! 从滑道上方安全点垂直下降吸取工件
    MoveJ Offs(pPick, 0, 0, 65), v500, z10, tool_suction\\WObj:=wobj0;
    MoveL pPick, v150, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    WaitTime 0.35;
    MoveL Offs(pPick, 0, 0, 65), v300, z10, tool_suction\\WObj:=wobj0;
  ENDPROC

  PROC PlacePart()
    ! 根据行列号计算目标偏移（行沿+X间距38mm，列沿-Y间距48mm）
    MoveJ Offs(pPlace0, row * 38, -col * 48, 65), v500, z10, tool_suction\\WObj:=wobj0;
    MoveL Offs(pPlace0, row * 38, -col * 48, 0), v150, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;
    WaitTime 0.3;
    MoveL Offs(pPlace0, row * 38, -col * 48, 65), v300, z10, tool_suction\\WObj:=wobj0;
  ENDPROC

  PROC main()
    SetDO do_suction, 0;
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "开始 2x2 自动码垛任务...";

    FOR row FROM 0 TO 1 DO
      FOR col FROM 0 TO 1 DO
        Incr count;
        PickPart;
        PlacePart;
        TPWrite "已完成第 " + NumToStr(count, 0) + " 个工件码垛";
      ENDFOR
    ENDFOR

    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "2x2 码垛实训全部完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[], cfg: SimulatorSceneConfig) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const last = samples[samples.length - 1];
        const placedPositions: Vec3[] = [];
        if (last) {
          for (const pos of Object.values(last.workpiecePositions)) {
            if (distXY(pos, cfg.palletPlaceOrigin) < 110 && distXY(pos, cfg.palletPickPos) > 35) {
              // Ensure each workpiece is at a distinct grid slot (pairwise distance >= 20 mm)
              const isDistinct = placedPositions.every((p) => distXY(p, pos) >= 20);
              if (isDistinct) placedPositions.push(pos);
            }
          }
        }
        const placed = placedPositions.length;
        const noProcessWarn = !diagnostics.some((d) => d.category === 'process');
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在程序或安全报错' },
          { name: '成功搬运并按 2×2 阵列码放 4 个工件', passed: placed >= 4, detail: `已在码垛台不同阵位码放 ${placed}/4 个工件` },
          { name: '吸盘建压等待与放料工艺规范', passed: noProcessWarn, detail: noProcessWarn ? '无空抓/掉件工艺警告' : '存在吸盘工艺逻辑警告' },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-tcp-check',
    group: 'curriculum',
    badge: '实验三',
    title: 'TCP 标定·多姿态对针精度验证',
    summary: '完整 ABB 四象限倾角 + 对角 + Z 轴自转 TCP 定点精度验证',
    objective:
      '使用 tool_pen 对准 TCP 标定下针（RKH01-03-02）尖端，依次完成垂直基准、四象限倾斜（±Y 25° / ±X 20°）、对角倾斜及绕工具 Z 轴 ±45° 自转共 9 姿态定点验证，检验笔尖在姿态大幅变化时始终锁定针尖不动（误差 < 3mm）。',
    cameraPreset: 'tcp',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验三：TCP 标定验证 —— 完整多姿态定点对针 (RKH01-03-02)
  ! 已按 CAD 实测校准：
  !   tool_pen TCP = [-0.1, 0, 208.9] mm
  !   下针尖端 wobj0 = [${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}] mm
  ! 流程：安全接近 -> 垂直基准 -> ±Y 25° -> ±X 20° -> 对角 22°
  !       -> Z 轴自转 ±45° -> 复位复检 -> 安全抬离
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 1. 垂直基准对针（笔尖与下针尖端严格重合）
  CONST robtarget pTcpBase   := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 2. Y 向正负 25° 倾角验证
  CONST robtarget pTcpTiltYP := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [-0.2164, 0, 0.9763, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pTcpTiltYN := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [0.2164, 0, 0.9763, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 3. X 向正负 20° 倾角验证
  CONST robtarget pTcpTiltXP := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [0, 0, 0.9848, 0.1736], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pTcpTiltXN := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [0, 0, 0.9848, -0.1736], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 4. 对角合成 22° 倾角验证
  CONST robtarget pTcpDiag1  := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [-0.1349, 0, 0.9816, 0.1349], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pTcpDiag2  := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [0.1349, 0, 0.9816, 0.1349], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 5. 绕工具 Z 轴 ±45° 自转验证（检验 TCP X/Y 偏心误差）
  CONST robtarget pTcpSpinP  := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [0, -0.3827, 0.9239, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pTcpSpinN  := [[${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}], [0, 0.3827, 0.9239, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "快速接近 TCP 标定下针上方 55mm...";
    MoveJ Offs(pTcpBase, 0, 0, 55), v400, z10, tool_pen\\WObj:=wobj0;
    MoveL Offs(pTcpBase, 0, 0, 15), v120, fine, tool_pen\\WObj:=wobj0;

    ! 1. 垂直基准对针
    TPWrite "[1/9] 垂直基准对针";
    MoveL pTcpBase, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    ! 2. 四象限倾角重定向验证
    TPWrite "[2/9] Y 向倾斜 +25°";
    MoveL pTcpTiltYP, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    TPWrite "[3/9] Y 向倾斜 -25°";
    MoveL pTcpTiltYN, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    TPWrite "[4/9] X 向倾斜 +20°";
    MoveL pTcpTiltXP, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    TPWrite "[5/9] X 向倾斜 -20°";
    MoveL pTcpTiltXN, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    ! 3. 对角合成倾角验证
    TPWrite "[6/9] 对角倾角 (+Y/+X 22°)";
    MoveL pTcpDiag1, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    TPWrite "[7/9] 对角倾角 (-Y/+X 22°)";
    MoveL pTcpDiag2, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    ! 4. Z 轴自转偏心验证
    TPWrite "回到垂直基准准备自转...";
    MoveL pTcpBase, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.3;

    TPWrite "[8/9] 绕工具 Z 轴 +45° 自转";
    MoveL pTcpSpinP, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    TPWrite "[9/9] 绕工具 Z 轴 -45° 自转";
    MoveL pTcpSpinN, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;

    ! 5. 复检并安全抬离返回原点
    TPWrite "复检：笔尖锁定误差 < 0.2mm";
    MoveL pTcpBase, v70, fine, tool_pen\\WObj:=wobj0;
    WaitTime 0.45;
    MoveL Offs(pTcpBase, 0, 0, 55), v260, z10, tool_pen\\WObj:=wobj0;
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "实验三：9 姿态 TCP 定点重定向验证完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[], cfg: SimulatorSceneConfig) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const tipHits = samples.filter(
          (s) =>
            Math.hypot(
              s.tcpBase.x - cfg.tcpNeedleTip.x,
              s.tcpBase.y - cfg.tcpNeedleTip.y,
              s.tcpBase.z - cfg.tcpNeedleTip.z
            ) < 3.0
        );
        // Count distinct orientations held right on the needle apex (angular clustering > 10 deg)
        const distinctQuats: Array<{ w: number; x: number; y: number; z: number }> = [];
        const minDot = Math.cos((10 * Math.PI) / 180 / 2);
        for (const s of tipHits) {
          const q = s.tcpQuat;
          if (!q) continue;
          const isDup = distinctQuats.some(
            (d) => Math.abs(d.w * q.w + d.x * q.x + d.y * q.y + d.z * q.z) > minDot
          );
          if (!isDup) distinctQuats.push(q);
        }
        const uniqueQuats = { size: distinctQuats.length };
        const minErr = tipHits.length
          ? Math.min(
              ...tipHits.map((s) =>
                Math.hypot(
                  s.tcpBase.x - cfg.tcpNeedleTip.x,
                  s.tcpBase.y - cfg.tcpNeedleTip.y,
                  s.tcpBase.z - cfg.tcpNeedleTip.z
                )
              )
            )
          : Infinity;
        const multiPoseOk = uniqueQuats.size >= 5;
        const hasSpin = tipHits.some((s) => s.tcpQuat && Math.abs(s.tcpQuat.x) > 0.25);
        const checks = [
          { name: '无报错且全姿态逆解正常', passed: noErr, detail: noErr ? '全姿态无超限/碰撞' : '存在程序或安全报错' },
          {
            name: '精准对准 TCP 下针尖端（误差 < 3mm）',
            passed: tipHits.length >= 15,
            detail: tipHits.length >= 15 ? `最小对针误差 ${minErr.toFixed(2)} mm` : '末端未精确抵达下针尖端',
          },
          {
            name: '多象限倾角重定向验证（≥5 种姿态）',
            passed: multiPoseOk,
            detail: `已验证 ${uniqueQuats.size} 种独立姿态锁定针尖`,
          },
          {
            name: '含 Z 轴自转偏心验证',
            passed: hasSpin,
            detail: hasSpin ? '已完成 Z 轴自转验证' : '缺少绕工具 Z 轴自转姿态',
          },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-toolchange-gripper',
    group: 'curriculum',
    badge: '实验四',
    title: '快换工具·编写程序从工具架换取气动夹爪',
    summary: '真实前往工作站后方快换工具架 1 号位对接，锁紧取下气动夹爪搬运后再自动归还工具架',
    objective:
      '控制机器人裸法兰 (tool0) 前往真实快换工具架 1 号位 (pRackGripper)，通过 SetDO do_tool_lock, 1 锁紧拾取气动夹爪 (tool_gripper)，搬运 2 个工件后再将夹爪归还回工具架！',
    cameraPreset: 'toolrack',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验四：编程自动换夹爪 —— 真实快换工具架对接与归还 (RKH01-02)
  ! 核心流程：裸法兰下探对接 -> do_tool_lock=1 锁紧 -> 沿 +X 水平抽出叉口
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 真实快换工具架 1 号位：气动夹爪 (tool_gripper) 标定对接坐标（旋转 180° [0, 1, 0, 0] 对齐黄色电接点模块）
  CONST robtarget pRackGripper := [[${rackGripper[0].toFixed(1)}, ${rackGripper[1].toFixed(1)}, ${rackGripper[2].toFixed(1)}], [0, 1, 0, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPick        := [[${pkx.toFixed(1)}, ${pky.toFixed(1)}, ${pkz.toFixed(1)}], [0.1954, 0.6796, 0.6796, -0.1954], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPlace0      := [[${plx.toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  VAR num idx := 0;

  PROC PickGripperFromRack()
    TPWrite "前往快换工具架 1 号位拾取【气动夹爪】...";
    SetDO do_tool_lock, 0;
    MoveJ Offs(pRackGripper, 0, 0, 55), v500, z10, tool0\\WObj:=wobj0;
    MoveL pRackGripper, v140, fine, tool0\\WObj:=wobj0;
    ! 锁紧快换盘：仿真器自动将 1 号位气动夹爪装配到机器人末端！
    SetDO do_tool_lock, 1;
    WaitTime 0.35;
    ! 微抬 11mm 将两根锥形定位销刚好拔出定位孔（不可抬太高以免下法兰撞挂板底面！）
    MoveL Offs(pRackGripper, 0, 0, 11), v120, fine, tool0\\WObj:=wobj0;
    ! 保持微抬高度沿 +X 水平滑出工具架 U 型叉口
    MoveL Offs(pRackGripper, 75, 0, 11), v220, z5, tool0\\WObj:=wobj0;
    ! 完全脱出后再抬升至安全高度
    MoveL Offs(pRackGripper, 75, 0, 55), v300, z10, tool0\\WObj:=wobj0;
    SetDO do_gripper, 0;
    TPWrite "气动夹爪快换锁紧完成！";
  ENDPROC

  PROC ReturnGripperToRack()
    TPWrite "将【气动夹爪】经安全过渡点归还至快换工具架 1 号位...";
    MoveAbsJ jHome, v500, z20, tool0;
    MoveJ Offs(pRackGripper, 75, 0, 55), v450, z10, tool0\\WObj:=wobj0;
    MoveL Offs(pRackGripper, 75, 0, 11), v220, fine, tool0\\WObj:=wobj0;
    ! 保持微抬 11mm 沿 -X 水平滑入 U 型叉口，再垂直下插 11mm 入定位孔
    MoveL Offs(pRackGripper, 0, 0, 11), v140, fine, tool0\\WObj:=wobj0;
    MoveL pRackGripper, v100, fine, tool0\\WObj:=wobj0;
    ! 解锁快换盘：气动夹爪重新挂回 1 号工具架！
    SetDO do_tool_lock, 0;
    WaitTime 0.35;
    MoveL Offs(pRackGripper, 0, 0, 55), v260, z10, tool0\\WObj:=wobj0;
    TPWrite "气动夹爪已安全放回工具架！";
  ENDPROC

  PROC main()
    SetDO do_gripper, 0;
    MoveAbsJ jHome, v500, fine, tool0;
    PickGripperFromRack;
    ! 安全过渡点绕行上方，避免低空横穿前方电钻支架穿模
    MoveAbsJ jHome, v500, z20, tool0;

    ! 使用气动夹爪连续夹取 2 个工件并码放
    FOR idx FROM 0 TO 1 DO
      MoveJ Offs(pPick, 0, 0, 65), v500, z10, tool_gripper\\WObj:=wobj0;
      MoveL pPick, v150, fine, tool_gripper\\WObj:=wobj0;
      SetDO do_gripper, 1;
      WaitTime 0.35;
      MoveL Offs(pPick, 0, 0, 65), v300, z10, tool_gripper\\WObj:=wobj0;

      MoveJ Offs(pPlace0, idx * 42, 0, 65), v500, z10, tool_gripper\\WObj:=wobj0;
      MoveL Offs(pPlace0, idx * 42, 0, 0), v150, fine, tool_gripper\\WObj:=wobj0;
      SetDO do_gripper, 0;
      WaitTime 0.3;
      MoveL Offs(pPlace0, idx * 42, 0, 65), v300, z10, tool_gripper\\WObj:=wobj0;
    ENDFOR

    ReturnGripperToRack;
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "实验四：编程自动换夹爪与归还全部完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[], cfg: SimulatorSceneConfig) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const usedGripper = samples.some((s) => s.activeTool === 'gripper');
        const last = samples[samples.length - 1];
        let placed = 0;
        if (last) {
          for (const pos of Object.values(last.workpiecePositions)) {
            if (distXY(pos, cfg.palletPlaceOrigin) < 110 && distXY(pos, cfg.palletPickPos) > 35) {
              placed++;
            }
          }
        }
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在程序或安全报错' },
          { name: '成功从快换架锁紧拾取气动夹爪 (tool_gripper)', passed: usedGripper, detail: usedGripper ? '已完成真实工具架快换' : '未检测到 tool_gripper 切换' },
          { name: '夹爪搬运至少 2 个工件至码垛台', passed: placed >= 2, detail: `已搬运 ${placed} 个工件` },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-toolchange-multi',
    group: 'curriculum',
    badge: '实验五',
    title: '多工具快换·夹爪 ↔ 描图笔 ↔ 真空吸盘联合作业',
    summary: '程序自动前往真实快换架 1/2/3 号位依次取放 3 种工具：气动夹爪 → 涂胶描图笔 → 真空吸盘',
    objective:
      '体验 MK-RKH01 综合工作站的全自动多工具快换：程序依次在真实工具架 1 号位换取 tool_gripper、归还后在 2 号位换取 tool_pen 划线、归还后在 3 号位换取 tool_suction 吸附搬运，全程零报错！',
    cameraPreset: 'overview',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验五：真实快换工具架多工具自动联合作业 (1/2/3 号工位)
  ! 顺序：1号位气动夹爪 -> 2号位涂胶描图笔 -> 3号位真空吸盘
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 后排快换架 1/2/3 号位旋转 180°（[0, 1, 0, 0]）使主盘与工具盘黄色电接点盒同向对齐
  CONST robtarget pRackGripper := [[${rackGripper[0].toFixed(1)}, ${rackGripper[1].toFixed(1)}, ${rackGripper[2].toFixed(1)}], [0, 1, 0, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pRackPen     := [[${rackPen[0].toFixed(1)}, ${rackPen[1].toFixed(1)}, ${rackPen[2].toFixed(1)}], [0, 1, 0, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pRackSuction := [[${rackSuction[0].toFixed(1)}, ${rackSuction[1].toFixed(1)}, ${rackSuction[2].toFixed(1)}], [0, 1, 0, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  CONST robtarget pPick   := [[${pkx.toFixed(1)}, ${pky.toFixed(1)}, ${pkz.toFixed(1)}], [0.1954, 0.6796, 0.6796, -0.1954], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPlace1 := [[${plx.toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pMark1  := [[${(bx - 30).toFixed(1)}, ${by.toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pMark2  := [[${(bx + 30).toFixed(1)}, ${by.toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPlace2 := [[${(plx + 38).toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    SetDO do_tool_lock, 0;
    MoveAbsJ jHome, v500, fine, tool0;

    ! --- 第 1 阶段：从 1 号位快换【气动夹爪】搬运工件 #1 ---
    TPWrite "阶段1：前往 1 号架拾取气动夹爪";
    MoveJ Offs(pRackGripper, 0, 0, 55), v500, z10, tool0\\WObj:=wobj0;
    MoveL pRackGripper, v150, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 1;
    WaitTime 0.25;
    MoveL Offs(pRackGripper, 0, 0, 11), v120, fine, tool0\\WObj:=wobj0;
    MoveL Offs(pRackGripper, 75, 0, 11), v240, z5, tool0\\WObj:=wobj0;
    MoveL Offs(pRackGripper, 75, 0, 55), v300, z10, tool0\\WObj:=wobj0;
    MoveAbsJ jHome, v500, z20, tool0;

    MoveJ Offs(pPick, 0, 0, 65), v500, z10, tool_gripper\\WObj:=wobj0;
    MoveL pPick, v150, fine, tool_gripper\\WObj:=wobj0;
    SetDO do_gripper, 1;
    WaitTime 0.35;
    MoveL Offs(pPick, 0, 0, 65), v300, z10, tool_gripper\\WObj:=wobj0;
    MoveJ Offs(pPlace1, 0, 0, 65), v500, z10, tool_gripper\\WObj:=wobj0;
    MoveL pPlace1, v150, fine, tool_gripper\\WObj:=wobj0;
    SetDO do_gripper, 0;
    WaitTime 0.3;
    MoveL Offs(pPlace1, 0, 0, 65), v300, z10, tool_gripper\\WObj:=wobj0;

    ! 归还气动夹爪到 1 号位
    MoveAbsJ jHome, v500, z20, tool0;
    MoveJ Offs(pRackGripper, 75, 0, 55), v450, z10, tool0\\WObj:=wobj0;
    MoveL Offs(pRackGripper, 75, 0, 11), v220, fine, tool0\\WObj:=wobj0;
    MoveL Offs(pRackGripper, 0, 0, 11), v150, fine, tool0\\WObj:=wobj0;
    MoveL pRackGripper, v100, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 0;
    WaitTime 0.25;
    MoveL Offs(pRackGripper, 0, 0, 55), v300, z10, tool0\\WObj:=wobj0;

    ! --- 第 2 阶段：从 2 号位快换【涂胶/TCP描图笔】在学习板划线 ---
    TPWrite "阶段2：前往 2 号架拾取涂胶描图笔";
    MoveJ Offs(pRackPen, 0, 0, 55), v500, z10, tool0\\WObj:=wobj0;
    MoveL pRackPen, v150, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 1;
    WaitTime 0.25;
    MoveL Offs(pRackPen, 0, 0, 11), v120, fine, tool0\\WObj:=wobj0;
    MoveL Offs(pRackPen, 75, 0, 11), v240, z5, tool0\\WObj:=wobj0;
    MoveL Offs(pRackPen, 75, 0, 55), v300, z10, tool0\\WObj:=wobj0;
    MoveAbsJ jHome, v500, z20, tool0;

    MoveJ Offs(pMark1, 0, 0, 55), v500, z10, tool_pen\\WObj:=wobj0;
    MoveL pMark1, v140, fine, tool_pen\\WObj:=wobj0;
    SetDO do_glue, 1;
    WaitTime 0.2;
    MoveL pMark2, v140, fine, tool_pen\\WObj:=wobj0;
    SetDO do_glue, 0;
    MoveL Offs(pMark2, 0, 0, 55), v300, z10, tool_pen\\WObj:=wobj0;

    ! 归还涂胶描图笔到 2 号位
    MoveAbsJ jHome, v500, z20, tool0;
    MoveJ Offs(pRackPen, 75, 0, 55), v450, z10, tool0\\WObj:=wobj0;
    MoveL Offs(pRackPen, 75, 0, 11), v220, fine, tool0\\WObj:=wobj0;
    MoveL Offs(pRackPen, 0, 0, 11), v150, fine, tool0\\WObj:=wobj0;
    MoveL pRackPen, v100, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 0;
    WaitTime 0.25;
    MoveL Offs(pRackPen, 0, 0, 55), v300, z10, tool0\\WObj:=wobj0;

    ! --- 第 3 阶段：从 3 号位快换【真空吸盘】搬运工件 #2（3号位偏外缘，安全悬停高度取 25mm 保证在 580mm 臂展内）---
    TPWrite "阶段3：前往 3 号架拾取真空吸盘";
    MoveJ Offs(pRackSuction, 0, 0, 25), v500, z10, tool0\\WObj:=wobj0;
    MoveL pRackSuction, v150, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 1;
    WaitTime 0.25;
    MoveL Offs(pRackSuction, 0, 0, 11), v120, fine, tool0\\WObj:=wobj0;
    MoveL Offs(pRackSuction, 75, 0, 11), v240, z5, tool0\\WObj:=wobj0;
    MoveL Offs(pRackSuction, 75, 0, 45), v300, z10, tool0\\WObj:=wobj0;
    MoveAbsJ jHome, v500, z20, tool0;

    MoveJ Offs(pPick, 0, 0, 65), v500, z10, tool_suction\\WObj:=wobj0;
    MoveL pPick, v150, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    WaitTime 0.35;
    MoveL Offs(pPick, 0, 0, 65), v300, z10, tool_suction\\WObj:=wobj0;
    MoveJ Offs(pPlace2, 0, 0, 65), v500, z10, tool_suction\\WObj:=wobj0;
    MoveL pPlace2, v150, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;
    WaitTime 0.3;
    MoveL Offs(pPlace2, 0, 0, 65), v300, z10, tool_suction\\WObj:=wobj0;

    ! 归还真空吸盘到 3 号位并回原点
    MoveAbsJ jHome, v500, z20, tool0;
    MoveJ Offs(pRackSuction, 75, 0, 45), v450, z10, tool0\\WObj:=wobj0;
    MoveL Offs(pRackSuction, 75, 0, 11), v220, fine, tool0\\WObj:=wobj0;
    MoveL Offs(pRackSuction, 0, 0, 11), v150, fine, tool0\\WObj:=wobj0;
    MoveL pRackSuction, v100, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 0;
    WaitTime 0.25;
    MoveL Offs(pRackSuction, 0, 0, 25), v300, z10, tool0\\WObj:=wobj0;

    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "多工具自动快换联合作业完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[]) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const usedTools = new Set(samples.map((s) => s.activeTool).filter((t) => t !== 'none'));
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '全程零报错' : '存在报错' },
          {
            name: '完成 3 种工具自动快换',
            passed: usedTools.has('gripper') && usedTools.has('glue_pen') && usedTools.has('suction'),
            detail: `已切换工具：${Array.from(usedTools).join(', ') || '无'}`,
          },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-toolchange-drill',
    group: 'curriculum',
    badge: '实验六',
    title: '快换电钻·学习板多点位钻孔定位实训',
    summary: '前往前方独立支架拾取 tool_drill 电钻工具，控制 do_drill 启停完成学习板 3 点位钻孔加工',
    objective:
      '控制机器人裸法兰 (tool0) 前往前方独立支架 (pRackDrill) 锁紧拾取电钻工具 (tool_drill)，在编程学习板上依次完成 3 个孔位的下探与 do_drill 钻孔动作，完成后归还电钻！',
    cameraPreset: 'toolrack',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验六：快换电钻 (tool_drill) 多点位钻孔定位实训
  ! 核心指令：pRackDrill 对接 / do_tool_lock / tool_drill / do_drill
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 前方独立支架：电钻工具 (tool_drill) 标定对接坐标
  CONST robtarget pRackDrill := [[${rackDrill[0].toFixed(1)}, ${rackDrill[1].toFixed(1)}, ${rackDrill[2].toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  CONST robtarget pD1 := [[${(bx - 35).toFixed(1)}, ${(by - 25).toFixed(1)}, ${(bz + 4).toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pD2 := [[${(bx + 35).toFixed(1)}, ${(by - 25).toFixed(1)}, ${(bz + 4).toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pD3 := [[${bx.toFixed(1)}, ${(by + 25).toFixed(1)}, ${(bz + 4).toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    SetDO do_drill, 0;
    SetDO do_tool_lock, 0;
    MoveAbsJ jHome, v500, fine, tool0;

    TPWrite "前往前方独立支架安装【电钻 tool_drill】...";
    MoveJ Offs(pRackDrill, 0, 0, 75), v500, z10, tool0\\WObj:=wobj0;
    MoveL pRackDrill, v150, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 1;
    WaitTime 0.3;
    MoveL Offs(pRackDrill, 0, 0, 75), v260, z10, tool0\\WObj:=wobj0;
    MoveAbsJ jHome, v500, z20, tool0;

    ! 第 1 孔位
    MoveJ Offs(pD1, 0, 0, 60), v400, z10, tool_drill\\WObj:=wobj0;
    MoveL pD1, v120, fine, tool_drill\\WObj:=wobj0;
    SetDO do_drill, 1;
    WaitTime 0.4;
    SetDO do_drill, 0;
    MoveL Offs(pD1, 0, 0, 60), v260, z10, tool_drill\\WObj:=wobj0;

    ! 第 2 孔位
    MoveJ Offs(pD2, 0, 0, 60), v400, z10, tool_drill\\WObj:=wobj0;
    MoveL pD2, v120, fine, tool_drill\\WObj:=wobj0;
    SetDO do_drill, 1;
    WaitTime 0.4;
    SetDO do_drill, 0;
    MoveL Offs(pD2, 0, 0, 60), v260, z10, tool_drill\\WObj:=wobj0;

    ! 第 3 孔位
    MoveJ Offs(pD3, 0, 0, 60), v400, z10, tool_drill\\WObj:=wobj0;
    MoveL pD3, v120, fine, tool_drill\\WObj:=wobj0;
    SetDO do_drill, 1;
    WaitTime 0.4;
    SetDO do_drill, 0;
    MoveL Offs(pD3, 0, 0, 60), v260, z10, tool_drill\\WObj:=wobj0;

    ! 归还电钻至前方独立支架
    MoveAbsJ jHome, v500, z20, tool0;
    MoveJ Offs(pRackDrill, 0, 0, 75), v450, z10, tool0\\WObj:=wobj0;
    MoveL pRackDrill, v140, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 0;
    WaitTime 0.3;
    MoveL Offs(pRackDrill, 0, 0, 75), v260, z10, tool0\\WObj:=wobj0;

    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "电钻多点位钻孔定位实训完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[]) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const usedDrill = samples.some((s) => s.activeTool === 'drill');
        const drilled = samples.some((s) => s.io.do_drill && s.activeTool === 'drill');
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在报错' },
          { name: '成功快换电钻工具 (tool_drill)', passed: usedDrill, detail: usedDrill ? '已启用电钻工具' : '未检测到 tool_drill' },
          { name: '规范控制 do_drill 钻孔加工', passed: drilled, detail: drilled ? '已完成多点位钻孔路径' : '未开启 do_drill 电钻信号' },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-cylinder-chute',
    group: 'curriculum',
    badge: '实验七',
    title: '气缸送料·夹爪抓取 H 形工件投放滑道',
    summary: '控制气缸滑台 (do_cylinder) 送出料仓，用气动夹爪 (tool_gripper) 夹起 H 形工件放入左侧滑道',
    objective:
      '控制气缸信号 do_cylinder=1 将料仓滑台拉至取料位，使用气动夹爪 (tool_gripper) 依次夹取 2 个 H 形工件并放置到左侧码垛滑道上端，观察工件沿斜坡滑落排队，完成后缩回气缸。',
    cameraPreset: 'overview',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验七：气缸送料滑台 + 气动夹爪夹取 H 形工件投放滑道
  ! 核心指令：SetDO do_cylinder / tool_gripper / SetDO do_gripper / FOR
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 气缸送出后（do_cylinder=1）H形工件#1 基准取料位（夹爪旋转 90° 对准 H 形腰部凹槽，相邻工件沿 +X 间隔 50mm）
  CONST robtarget pCylPick0  := [[${cylx.toFixed(1)}, ${cyly.toFixed(1)}, ${cylz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 左侧码垛滑道上端投放位（夹爪保持 90° 顺滑道槽内方向，且末端顺滑道倾角倾斜 31° 贴合释放）
  CONST robtarget pChuteDrop := [[${cdx.toFixed(1)}, ${cdy.toFixed(1)}, ${cdz.toFixed(1)}], [0.1954, 0.6796, 0.6796, -0.1954], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  VAR num i := 0;

  PROC main()
    SetDO do_gripper, 0;
    SetDO do_cylinder, 0;
    MoveAbsJ jHome, v500, fine, tool_gripper;

    ! 1. 启动气缸将滑台向左拉至机器人可达取料区
    TPWrite "启动气缸送料滑台 (do_cylinder = 1)...";
    SetDO do_cylinder, 1;
    WaitTime 0.6;

    ! 2. 使用气动夹爪循环夹取 2 个 H 形工件放到左侧滑道
    FOR i FROM 0 TO 1 DO
      MoveJ Offs(pCylPick0, i * 50, 0, 60), v500, z10, tool_gripper\\WObj:=wobj0;
      MoveL Offs(pCylPick0, i * 50, 0, 0), v150, fine, tool_gripper\\WObj:=wobj0;
      SetDO do_gripper, 1;
      WaitTime 0.35;
      MoveL Offs(pCylPick0, i * 50, 0, 65), v300, z10, tool_gripper\\WObj:=wobj0;

      ! 搬运至左侧码垛滑道上端并释放
      MoveJ Offs(pChuteDrop, 0, 0, 55), v500, z10, tool_gripper\\WObj:=wobj0;
      MoveL pChuteDrop, v150, fine, tool_gripper\\WObj:=wobj0;
      SetDO do_gripper, 0;
      WaitTime 0.35;
      MoveL Offs(pChuteDrop, 0, 0, 55), v300, z10, tool_gripper\\WObj:=wobj0;
      TPWrite "已将第 " + NumToStr(i + 1, 0) + " 个 H 形工件投放至滑道";
    ENDFOR

    ! 3. 机器人回安全原点，气缸缩回待机位
    MoveAbsJ jHome, v500, fine, tool_gripper;
    SetDO do_cylinder, 0;
    WaitTime 0.5;
    TPWrite "实验七：气缸送料与滑道投放完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[]) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const usedCylinder = samples.some((s) => s.cylinderStroke > 0.85);
        const usedGripper = samples.some((s) => s.activeTool === 'gripper');
        const last = samples[samples.length - 1];
        let onChute = 0;
        if (last) {
          for (const [id, pos] of Object.entries(last.workpiecePositions)) {
            if (id.startsWith('H_') && Math.abs(pos.x - 71.3) < 40 && pos.y >= -480 && pos.y <= -225) {
              onChute++;
            }
          }
        }
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在报错' },
          { name: '驱动气缸滑台送出 (do_cylinder = 1)', passed: usedCylinder, detail: usedCylinder ? '气缸滑台已送出到位' : '未检测到 do_cylinder 动作' },
          { name: '使用气动夹爪 (tool_gripper) 抓取', passed: usedGripper, detail: usedGripper ? '已启用气动夹爪' : '未使用 tool_gripper' },
          { name: '至少投放 2 个 H 形工件至左侧滑道', passed: onChute >= 2, detail: `已投放 ${onChute}/2 个 H 形工件到滑道` },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-cylinder-for-array',
    group: 'curriculum',
    badge: '实验八',
    title: '气缸送料·FOR 循环排列 H 形工件至学习板',
    summary: '综合练习气缸控制 + 双重 FOR 循环 + Offs 偏移，在涂胶学习板左侧矩形区整齐码放 2×2 阵列',
    objective:
      '控制气缸 do_cylinder=1 送出料仓，使用气动夹爪 (tool_gripper) 编写双重 FOR 循环（row/col），依次夹取 4 个 H 形工件并按 2×2 阵列整齐排列到涂胶学习板（RKH01-03）左侧矩形区域内。',
    cameraPreset: 'cylinder',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验八：气缸送料 + 夹爪 FOR 双重循环阵列排列实训
  ! 任务：从气缸滑台依次夹取 4 个 H 形工件，按 2x2 排列到学习板左侧矩形区
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 气缸送出后 H 形工件#1 基准位（夹爪旋转 90° 夹持 H 形工件两侧腰部，沿 +X 每隔 50mm 一个工件）
  CONST robtarget pCylPick0  := [[${cylx.toFixed(1)}, ${cyly.toFixed(1)}, ${cylz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 涂胶学习板左侧矩形区 2x2 阵列首件放置点 [row=0, col=0]（保持 90° 夹爪姿态）
  CONST robtarget pBoardArr0 := [[${bax.toFixed(1)}, ${bay.toFixed(1)}, ${baz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  VAR num row := 0;
  VAR num col := 0;
  VAR num idx := 0;

  PROC main()
    SetDO do_gripper, 0;
    SetDO do_cylinder, 0;
    MoveAbsJ jHome, v500, fine, tool_gripper;

    ! 1. 驱动气缸拉出滑台
    TPWrite "启动气缸送料，准备 2x2 FOR 阵列排布...";
    SetDO do_cylinder, 1;
    WaitTime 0.6;

    ! 2. 双重 FOR 循环：沿学习板矩形区按 2行×2列（间距 40×42mm）排列
    FOR row FROM 0 TO 1 DO
      FOR col FROM 0 TO 1 DO
        ! 从气缸滑台夹取第 idx 号 H 形工件
        MoveJ Offs(pCylPick0, idx * 50, 0, 60), v500, z10, tool_gripper\\WObj:=wobj0;
        MoveL Offs(pCylPick0, idx * 50, 0, 0), v150, fine, tool_gripper\\WObj:=wobj0;
        SetDO do_gripper, 1;
        WaitTime 0.3;
        MoveL Offs(pCylPick0, idx * 50, 0, 65), v300, z10, tool_gripper\\WObj:=wobj0;

        ! 放入学习板左侧矩形阵列位 [row, col]
        MoveJ Offs(pBoardArr0, row * 40, col * 42, 60), v500, z10, tool_gripper\\WObj:=wobj0;
        MoveL Offs(pBoardArr0, row * 40, col * 42, 0), v150, fine, tool_gripper\\WObj:=wobj0;
        SetDO do_gripper, 0;
        WaitTime 0.25;
        MoveL Offs(pBoardArr0, row * 40, col * 42, 60), v300, z10, tool_gripper\\WObj:=wobj0;

        Incr idx;
        TPWrite "已排列第 " + NumToStr(idx, 0) + " 个 H 形工件 -> [" + NumToStr(row, 0) + "," + NumToStr(col, 0) + "]";
      ENDFOR
    ENDFOR

    ! 3. 回原点并缩回气缸
    MoveAbsJ jHome, v500, fine, tool_gripper;
    SetDO do_cylinder, 0;
    WaitTime 0.5;
    TPWrite "2x2 学习板 FOR 循环排列实训完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[], cfg: SimulatorSceneConfig) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const usedCylinder = samples.some((s) => s.cylinderStroke > 0.85);
        const last = samples[samples.length - 1];
        const placed: Vec3[] = [];
        if (last) {
          for (const [id, pos] of Object.entries(last.workpiecePositions)) {
            if (
              id.startsWith('H_') &&
              pos.x >= -45 &&
              pos.x <= 75 &&
              pos.y >= 250 &&
              pos.y <= 395 &&
              Math.abs(pos.z - cfg.boardCenter.z) < 25
            ) {
              if (placed.every((p) => distXY(p, pos) >= 24)) {
                placed.push(pos);
              }
            }
          }
        }
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在报错' },
          { name: '驱动气缸滑台送出 (do_cylinder = 1)', passed: usedCylinder, detail: usedCylinder ? '气缸滑台动作正常' : '未开启 do_cylinder' },
          { name: '在学习板左侧矩形区整齐排列 4 个 H 形工件', passed: placed.length >= 4, detail: `已排列 ${placed.length}/4 个不同阵位工件` },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-shape-sorting',
    group: 'curriculum',
    badge: '实验九',
    title: '五色形状吸盘分拣（料盘 → 倾斜分类盘）',
    summary: '用真空吸盘从方形五色料盘依次吸取 5 种颜色形状块，放置到右侧 5×5 倾斜分类盘对应色槽',
    objective:
      '控制真空吸盘 tool_suction 依次从方形取料盘吸取红/橙/绿/蓝/紫 5 种几何形状工件，平稳放入右侧 9° 倾斜五色分类盘对应的颜色与形状凹槽内（5 对角工位）。',
    cameraPreset: 'cylinder',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验九：五色形状吸盘分拣（方形取料盘 -> 5x5 倾斜分类盘）
  ! 对应颜色与槽位：
  !   红 三角形 -> 第1列(Z=0.150)   橙 竖矩形 -> 第2列(Z=0.190)
  !   绿 正方形 -> 第3列(Z=0.230)   蓝 扁矩形 -> 第4列(Z=0.270)
  !   紫 圆形   -> 第5列(Z=0.310)
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 方形取料盘 5 个形状取料位（吸盘尖端距盘底 8mm = 工件顶面）
  CONST robtarget pSrcRed    := [[334.3, 319.5, 57.5], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pSrcOrange := [[361.5, 296.4, 57.5], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pSrcGreen  := [[349.5, 262.5, 57.5], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pSrcBlue   := [[315.5, 286.4, 57.5], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pSrcPurple := [[380.5, 262.7, 57.5], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 倾斜分类盘 5 色对角目标槽位（已精确对齐 9.564° 盘面顶面高度）
  CONST robtarget pDstRed    := [[270.1, 453.0, 110.8], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pDstOrange := [[309.6, 433.2, 107.5], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pDstGreen  := [[349.5, 408.7, 103.4], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pDstBlue   := [[389.5, 384.9,  99.4], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pDstPurple := [[429.6, 365.3,  96.1], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    SetDO do_suction, 0;
    MoveAbsJ jHome, v500, fine, tool_suction;
    TPWrite "开始五色形状吸盘分拣...";

    ! 1. 红色三角形 -> 第1列红槽
    MoveJ Offs(pSrcRed, 0, 0, 55), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL pSrcRed, v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    WaitTime 0.3;
    MoveL Offs(pSrcRed, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    MoveJ Offs(pDstRed, 0, 0, 65), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL Offs(pDstRed, 0, 0, 2), v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;
    WaitTime 0.25;
    MoveL Offs(pDstRed, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    TPWrite "已完成：红色三角形 -> 第1列红槽";

    ! 2. 橙色竖矩形 -> 第2列橙槽
    MoveJ Offs(pSrcOrange, 0, 0, 55), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL pSrcOrange, v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    WaitTime 0.3;
    MoveL Offs(pSrcOrange, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    MoveJ Offs(pDstOrange, 0, 0, 65), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL Offs(pDstOrange, 0, 0, 2), v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;
    WaitTime 0.25;
    MoveL Offs(pDstOrange, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    TPWrite "已完成：橙色竖矩形 -> 第2列橙槽";

    ! 3. 绿色正方形 -> 第3列绿槽
    MoveJ Offs(pSrcGreen, 0, 0, 55), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL pSrcGreen, v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    WaitTime 0.3;
    MoveL Offs(pSrcGreen, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    MoveJ Offs(pDstGreen, 0, 0, 65), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL Offs(pDstGreen, 0, 0, 2), v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;
    WaitTime 0.25;
    MoveL Offs(pDstGreen, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    TPWrite "已完成：绿色正方形 -> 第3列绿槽";

    ! 4. 蓝色扁矩形 -> 第4列蓝槽
    MoveJ Offs(pSrcBlue, 0, 0, 55), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL pSrcBlue, v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    WaitTime 0.3;
    MoveL Offs(pSrcBlue, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    MoveJ Offs(pDstBlue, 0, 0, 65), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL Offs(pDstBlue, 0, 0, 2), v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;
    WaitTime 0.25;
    MoveL Offs(pDstBlue, 0, 0, 65), v260, z10, tool_suction\\WObj:=wobj0;
    TPWrite "已完成：蓝色扁矩形 -> 第4列蓝槽";

    ! 5. 紫色圆形 -> 第5列紫槽（第5列偏外缘，安全悬停高度调整为 35mm 保证在 580mm 臂展内）
    MoveJ Offs(pSrcPurple, 0, 0, 55), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL pSrcPurple, v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    WaitTime 0.3;
    MoveL Offs(pSrcPurple, 0, 0, 55), v260, z10, tool_suction\\WObj:=wobj0;
    MoveJ Offs(pDstPurple, 0, 0, 35), v450, z10, tool_suction\\WObj:=wobj0;
    MoveL Offs(pDstPurple, 0, 0, 2), v140, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;
    WaitTime 0.25;
    MoveL Offs(pDstPurple, 0, 0, 35), v260, z10, tool_suction\\WObj:=wobj0;
    TPWrite "已完成：紫色圆形 -> 第5列紫槽";

    MoveAbsJ jHome, v500, fine, tool_suction;
    TPWrite "五色形状吸盘分拣全部完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[]) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const last = samples[samples.length - 1];
        let placed = 0;
        if (last) {
          for (const [id, pos] of Object.entries(last.workpiecePositions)) {
            if (id.startsWith('SH_') && pos.y >= 355 && pos.y <= 468 && pos.x >= 231 && pos.x <= 467) {
              placed++;
            }
          }
        }
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在报错' },
          { name: '将 5 种颜色形状块吸取放入右侧分类盘', passed: placed >= 5, detail: `已分拣 ${placed}/5 个形状工件` },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'exp-drill-polish',
    group: 'curriculum',
    badge: '实验十',
    title: '电钻打磨·去毛刺工件三道精磨实训',
    summary: '控制前方夹紧气缸 do_clamp=1 夹紧工件，拾取电钻工具沿去毛刺工件顶面完成 3 道往复打磨后松开复位',
    objective:
      '控制前方夹紧气缸 do_clamp=1 锁紧工件，从前方独立支架拾取电钻工具 (tool_drill)，沿去毛刺工件顶面（3 条棱边路径）匀速开启 do_drill 进行打磨去毛刺，完成后归还电钻并松开夹紧气缸。',
    cameraPreset: 'grind',
    defaultCode: `MODULE MainModule
  ! =========================================================
  ! 实验十：电钻打磨与去毛刺三道精磨实训 (tool_drill + do_clamp)
  ! 流程：夹紧气缸锁紧 -> 快换电钻 -> 顶面3道往复精磨 -> 归还电钻 -> 气缸松开
  ! =========================================================
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pRackDrill := [[${rackDrill[0].toFixed(1)}, ${rackDrill[1].toFixed(1)}, ${rackDrill[2].toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  ! 去毛刺打磨工件顶面 3 条精磨路径（左棱 / 中槽 / 右棱）
  CONST robtarget pGrindL1 := [[436.5, 25.5, 211.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pGrindL2 := [[505.0, 25.5, 211.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pGrindC1 := [[436.5, 35.5, 211.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pGrindC2 := [[505.0, 35.5, 211.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pGrindR1 := [[436.5, 45.5, 211.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pGrindR2 := [[505.0, 45.5, 211.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    SetDO do_drill, 0;
    SetDO do_clamp, 0;
    SetDO do_tool_lock, 0;
    MoveAbsJ jHome, v500, fine, tool0;

    ! 1. 启动夹紧气缸锁紧打磨工件
    TPWrite "夹紧气缸锁紧工件 (do_clamp = 1)...";
    SetDO do_clamp, 1;
    WaitTime 0.45;

    ! 2. 前往前方独立支架拾取电钻工具
    TPWrite "前往前方支架拾取【电钻 tool_drill】...";
    MoveJ Offs(pRackDrill, 0, 0, 75), v500, z10, tool0\\WObj:=wobj0;
    MoveL pRackDrill, v150, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 1;
    WaitTime 0.3;
    MoveL Offs(pRackDrill, 0, 0, 75), v260, z10, tool0\\WObj:=wobj0;
    MoveAbsJ jHome, v500, z20, tool0;

    ! 3. 沿打磨工件顶面执行 3 道往复精磨去毛刺
    TPWrite "开始 3 道往复打磨去毛刺 (do_drill = 1)...";
    MoveJ Offs(pGrindL1, 0, 0, 45), v400, z10, tool_drill\\WObj:=wobj0;
    MoveL pGrindL1, v120, fine, tool_drill\\WObj:=wobj0;
    SetDO do_drill, 1;
    WaitTime 0.2;
    MoveL pGrindL2, v80, z1, tool_drill\\WObj:=wobj0;
    MoveL pGrindC2, v80, z1, tool_drill\\WObj:=wobj0;
    MoveL pGrindC1, v80, z1, tool_drill\\WObj:=wobj0;
    MoveL pGrindR1, v80, z1, tool_drill\\WObj:=wobj0;
    MoveL pGrindR2, v80, fine, tool_drill\\WObj:=wobj0;
    SetDO do_drill, 0;
    WaitTime 0.2;
    MoveL Offs(pGrindR2, 0, 0, 45), v260, z10, tool_drill\\WObj:=wobj0;

    ! 4. 归还电钻并松开夹紧气缸
    MoveAbsJ jHome, v500, z20, tool0;
    MoveJ Offs(pRackDrill, 0, 0, 75), v450, z10, tool0\\WObj:=wobj0;
    MoveL pRackDrill, v140, fine, tool0\\WObj:=wobj0;
    SetDO do_tool_lock, 0;
    WaitTime 0.3;
    MoveL Offs(pRackDrill, 0, 0, 75), v260, z10, tool0\\WObj:=wobj0;
    TPWrite "松开夹紧气缸 (do_clamp = 0)...";
    SetDO do_clamp, 0;
    WaitTime 0.4;

    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "实验十：电钻打磨去毛刺实训完成！";
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[]) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const usedDrill = samples.some((s) => s.activeTool === 'drill');
        const clamped = samples.some((s) => s.io.do_clamp && s.io.do_drill);
        const grindPts = samples.filter((s) => s.io.do_drill && s.activeTool === 'drill' && s.tcpBase.x >= 430 && s.tcpBase.x <= 510).length;
        const checks = [
          { name: '无语法/运动学/碰撞错误', passed: noErr, detail: noErr ? '运行无报错' : '存在报错' },
          { name: '夹紧气缸先锁紧再打磨 (do_clamp=1)', passed: clamped, detail: clamped ? '加工前已夹紧工件' : '打磨期间未开启 do_clamp' },
          { name: '成功快换电钻完成 3 道精磨路径', passed: usedDrill && grindPts >= 20, detail: `已采集 ${grindPts} 个有效打磨轨迹点` },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'debug-syntax',
    group: 'debug',
    badge: '排错一',
    title: '故障排查：RAPID 常见语法错误',
    summary: '找出缺少分号、误用 = 赋值、指令拼写错与点位未定义',
    objective:
      '本程序包含 4 处初学者高频语法错误。请点击「编译并运行仿真」查看精确行号报错（或点击「AI 诊断报错」获取启发式辅导），逐一修复直至机器人完整画出三角形！',
    cameraPreset: 'glue',
    defaultCode: `MODULE MainModule
  ! 排错实训 1：本程序隐藏了 4 处典型 RAPID 语法错误，请找出并修复！
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pA = [[${(bx - 35).toFixed(1)}, ${(by - 25).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pB := [[${(bx + 35).toFixed(1)}, ${(by - 25).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]]
  CONST robtarget pC := [[${bx.toFixed(1)}, ${(by + 35).toFixed(1)}, ${bz.toFixed(1)}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    MoveAbsJ jHome, v500, fine, tool0;
    MoveJ Offs(pA, 0, 0, 50), v400, z10, tool_pen\\WObj:=wobj0;
    MoveLin pA, v120, fine, tool_pen\\WObj:=wobj0;
    SetDO do_glue, 1;
    MoveL pB, v150, z1, tool_pen\\WObj:=wobj0;
    MoveL pD, v150, z1, tool_pen\\WObj:=wobj0;
    MoveL pA, v150, fine, tool_pen\\WObj:=wobj0;
    SetDO do_glue, 0;
    MoveL Offs(pA, 0, 0, 50), v300, z10, tool_pen\\WObj:=wobj0;
    MoveAbsJ jHome, v500, fine, tool0;
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[]) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const drew = samples.filter((s) => s.glueDrawing).length >= 15;
        const checks = [
          { name: '修复全部语法与语义错误', passed: noErr, detail: noErr ? '零报错通过编译' : `仍有 ${diagnostics.filter((d) => d.severity === 'error').length} 处错误待修复` },
          { name: '成功绘制闭合三角形轨迹', passed: drew, detail: drew ? '轨迹绘制完成' : '尚未成功执行绘制动作' },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'debug-kinematics',
    group: 'debug',
    badge: '排错二',
    title: '故障排查：工作空间超限与撞台事故',
    summary: '诊断 50056 不可达报警与 50204 桌面碰撞事故',
    objective:
      '运行本程序观察 3D 视图中的红色报警点：先解决 pFar 超出 IRB 120 臂展（580mm）的问题，再解决 pCrash 的 Z 轴坐标低于桌面导致的撞台事故！',
    cameraPreset: 'overview',
    defaultCode: `MODULE MainModule
  ! 排错实训 2：运动学超限与安全碰撞排查
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 故障点1：pCrash 的 Z=-45 低于工作台面，会触发 50204 撞台报警！
  CONST robtarget pCrash := [[${bx.toFixed(1)}, ${by.toFixed(1)}, -45.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  ! 故障点2：pFar 距离底座超过 750mm，超出 IRB 120 580mm 臂展！
  CONST robtarget pFar := [[450.0, 620.0, 200.0], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    MoveAbsJ jHome, v500, fine, tool0;
    MoveJ Offs(pCrash, 0, 0, 180), v400, z10, tool_pen\\WObj:=wobj0;
    MoveL pCrash, v150, fine, tool_pen\\WObj:=wobj0;
    MoveJ pFar, v400, fine, tool_pen\\WObj:=wobj0;
    MoveAbsJ jHome, v500, fine, tool0;
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(_samples: TrajectorySample[], diagnostics: Diagnostic[]) {
        const noColl = !diagnostics.some((d) => d.category === 'collision');
        const noKin = !diagnostics.some((d) => d.category === 'kinematics' || d.category === 'limit');
        const checks = [
          { name: '消除 50204 撞台安全碰撞', passed: noColl, detail: noColl ? '路径高度安全' : '仍存在撞台风险' },
          { name: '消除 50056/50050 不可达与超限', passed: noKin, detail: noKin ? '全部点位在工作空间内' : '仍存在超出臂展或关节限位的点位' },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
  {
    id: 'debug-process',
    group: 'debug',
    badge: '排错三',
    title: '故障排查：搬运工艺逻辑缺陷（掉件/空抓）',
    summary: '诊断未加 WaitTime、高空松爪与空抓等隐性工艺错误',
    objective:
      '本程序语法完全正确、机器人也能动，但暗藏 2 处典型工业现场工艺 Bug（吸盘开启后未加 WaitTime 延时即抬升、高空直接松爪未下降放料）。请运行仿真根据警告提示逐项修复！',
    cameraPreset: 'pallet',
    defaultCode: `MODULE MainModule
  ! 排错实训 3：语法没错，但工艺逻辑暗藏隐患！
  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPick := [[${pkx.toFixed(1)}, ${pky.toFixed(1)}, ${pkz.toFixed(1)}], [0.1954, 0.6796, 0.6796, -0.1954], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPlace := [[${plx.toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}], [0, 0.7071, 0.7071, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    SetDO do_suction, 0;
    MoveAbsJ jHome, v500, fine, tool0;

    ! 隐患1：开启吸盘后未加 WaitTime 延时就立刻高速抬升！
    MoveJ Offs(pPick, 0, 0, 65), v500, z10, tool_suction\\WObj:=wobj0;
    MoveL pPick, v150, fine, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 1;
    MoveL Offs(pPick, 0, 0, 65), v400, z10, tool_suction\\WObj:=wobj0;

    ! 隐患2：在上方 65mm 高空直接关闭吸盘松开工件，未下降到放料位！
    MoveJ Offs(pPlace, 0, 0, 65), v500, z10, tool_suction\\WObj:=wobj0;
    SetDO do_suction, 0;

    MoveAbsJ jHome, v500, fine, tool0;
  ENDPROC
ENDMODULE`,
    evaluator: {
      evaluate(samples: TrajectorySample[], diagnostics: Diagnostic[], cfg: SimulatorSceneConfig) {
        const noErr = !diagnostics.some((d) => d.severity === 'error');
        const noWarn = !diagnostics.some((d) => d.category === 'process');
        const hasHighDrop = diagnostics.some((d) => d.code === '60014');
        const last = samples[samples.length - 1];
        const placed =
          last &&
          Object.values(last.workpiecePositions).some(
            (p) => distXY(p, cfg.palletPlaceOrigin) < 55 && Math.abs(p.z - cfg.palletPlaceOrigin.z) < 25
          );
        const placedSmooth = Boolean(placed) && !hasHighDrop;
        const checks = [
          { name: '无工艺警告（建压等待 + 低位放料）', passed: noErr && noWarn, detail: noWarn ? '工艺逻辑规范' : '仍存在工艺警告，请查看诊断列表' },
          {
            name: '工件平稳放置到码垛台目标位',
            passed: placedSmooth,
            detail: placedSmooth
              ? '工件已平稳放妥'
              : hasHighDrop
                ? '高空释放导致工件坠落，未平稳放料'
                : '工件未平稳到达目标高度',
          },
        ];
        const passedCount = checks.filter((c) => c.passed).length;
        return { passed: passedCount === checks.length, score: Math.round((passedCount / checks.length) * 100), checks };
      },
    },
  },
];
