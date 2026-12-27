export type DiagnosticSeverity = 'error' | 'warning' | 'info';

export type DiagnosticCategory =
  | 'syntax'
  | 'semantic'
  | 'kinematics'
  | 'limit'
  | 'singularity'
  | 'collision'
  | 'process';

export interface Diagnostic {
  id: string;
  line: number; // 1-indexed
  column?: number;
  severity: DiagnosticSeverity;
  category: DiagnosticCategory;
  code: string;
  message: string;
  hint?: string;
  worldPos?: [number, number, number]; // Robot base frame (mm) where error occurred
  joints?: JointAngles;
}

export type JointAngles = [number, number, number, number, number, number]; // degrees [J1..J6]

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Quat {
  w: number; // ABB q1
  x: number; // ABB q2
  y: number; // ABB q3
  z: number; // ABB q4
}

export interface RobTarget {
  trans: Vec3; // mm in active wobj frame
  rot: Quat; // ABB [q1, q2, q3, q4]
  robconf: [number, number, number, number];
  extax: number[];
}

export interface ToolData {
  name: string;
  robhold: boolean;
  tframe: {
    trans: Vec3; // mm in tool0 frame
    rot: Quat;
  };
  toolType: 'none' | 'glue_pen' | 'gripper' | 'suction' | 'drill';
}

export interface WObjData {
  name: string;
  uframe: {
    trans: Vec3;
    rot: Quat;
  };
  oframe: {
    trans: Vec3;
    rot: Quat;
  };
}

export interface IOState {
  do_suction: boolean; // 真空吸盘
  do_gripper: boolean; // 夹爪闭合
  do_glue: boolean; // 涂胶/描图笔出胶信号
  do_drill: boolean; // 电钻主轴信号
  do_clamp: boolean; // 夹紧气缸压杆（1=夹紧，0=松开）
  do_tool_lock: boolean; // 快换锁紧
  do_cylinder: boolean; // 气缸送料滑台（1=拉出至取料位，0=缩回待机位）
  [key: string]: boolean;
}

export type MotionType = 'MoveJ' | 'MoveL' | 'MoveC' | 'MoveAbsJ';

export interface MotionCommand {
  kind: 'motion';
  motionType: MotionType;
  line: number;
  targetName?: string;
  target?: RobTarget;
  viaTarget?: RobTarget; // For MoveC
  jointTarget?: JointAngles; // For MoveAbsJ
  speedMmS: number;
  speedName?: string;
  zoneMm: number;
  zoneName?: string;
  toolName: string;
  wobjName: string;
}

export interface VelSetCommand {
  kind: 'velset';
  line: number;
  overridePct: number;
  maxMmS: number;
}

export interface AccSetCommand {
  kind: 'accset';
  line: number;
  accPct: number;
  rampPct: number;
}

export interface IOCommand {
  kind: 'io';
  line: number;
  signal: string;
  value: boolean;
}

export interface WaitCommand {
  kind: 'wait';
  line: number;
  seconds: number;
}

export interface ToolSwitchCommand {
  kind: 'tool_switch';
  line: number;
  toolType: ToolData['toolType'];
}

export interface LogCommand {
  kind: 'log';
  line: number;
  text: string;
}

export type ExecutionCommand =
  | MotionCommand
  | IOCommand
  | WaitCommand
  | ToolSwitchCommand
  | LogCommand
  | VelSetCommand
  | AccSetCommand;

export interface TrajectorySample {
  time: number; // seconds
  line: number; // source RAPID line
  joints: JointAngles; // degrees
  tcpBase: Vec3; // mm in robot base frame
  motionType?: MotionType;
  io: IOState;
  cylinderStroke: number; // 0 = retracted right (home), 1 = pulled left into robot reach (-230 mm along Y)
  activeTool: ToolData['toolType'];
  rackToolsPresent?: Partial<Record<ToolData['toolType'], boolean>>;
  glueDrawing: boolean;
  heldWorkpieceId: string | null;
  workpiecePositions: Record<string, Vec3>; // Robot base frame (mm)
  workpieceTilts?: Record<string, number>; // Optional tilt angle (rad) around world Z (e.g. chute slope)
  tcpQuat?: Quat; // Current TCP orientation quaternion in robot base frame
  statusText: string;
  errorFlag?: boolean;
}

export interface TaskEvaluation {
  passed: boolean;
  score: number; // 0..100
  checks: Array<{
    name: string;
    passed: boolean;
    detail: string;
  }>;
}

export interface SimulationResult {
  success: boolean;
  diagnostics: Diagnostic[];
  samples: TrajectorySample[];
  totalDuration: number;
  logs: Array<{ line: number; text: string }>;
  evaluation?: TaskEvaluation;
}
