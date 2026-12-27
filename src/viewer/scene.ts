import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import workstationUrl from '../assets/workstation.glb?url';
import sceneMeta from '../assets/scene-meta.json';
import type { IOState, JointAngles, Quat, ToolData, TrajectorySample, Vec3 } from '../rapid/types';
import type { SceneBgMode } from '../ui/settings';
import {
  IRB120_PARAMS,
  clampJointsToSafeBoundary,
  forwardKinematics,
  inverseKinematics,
  mat3ToQuat,
  type Mat3,
} from '../robotics/irb120';
import type { WorkpieceInit } from '../robotics/simulator';

const DEG2RAD = Math.PI / 180;

/**
 * Robot Base -> glTF World transform (exact from MK-RKH01-00-00 STEP):
 *   X_w = 0.1395 + y_r
 *   Y_w = 0.7165 + z_r
 *   Z_w = -0.1195 + x_r
 */
const [BX, BY, BZ] = sceneMeta.robotBaseWorld.position;

export function robotMmToWorld(v: Vec3): THREE.Vector3 {
  return new THREE.Vector3(BX + v.y * 0.001, BY + v.z * 0.001, BZ + v.x * 0.001);
}

export function worldToRobotMm(v: THREE.Vector3): Vec3 {
  return {
    x: (v.z - BZ) * 1000,
    y: (v.x - BX) * 1000,
    z: (v.y - BY) * 1000,
  };
}

/** Convert ABB Robot Base rotation Mat3 (row-major) into glTF World Quaternion (X_w=y_r, Y_w=z_r, Z_w=x_r) */
function robotRotToWorldQuat(m: Mat3): THREE.Quaternion {
  const m4 = new THREE.Matrix4().set(
    m[3], m[4], m[5], 0,
    m[6], m[7], m[8], 0,
    m[0], m[1], m[2], 0,
    0, 0, 0, 1
  );
  return new THREE.Quaternion().setFromRotationMatrix(m4);
}

/** Convert glTF World Quaternion back into ABB Robot Base Quat */
function worldQuatToRobotQuat(q: THREE.Quaternion): Quat {
  const m4 = new THREE.Matrix4().makeRotationFromQuaternion(q);
  const e = m4.elements; // column-major
  const mBase: Mat3 = [
    e[2], e[6], e[10],
    e[0], e[4], e[8],
    e[1], e[5], e[9],
  ];
  return mat3ToQuat(mBase);
}

export type CameraPresetName = 'overview' | 'glue' | 'tcp' | 'pallet' | 'chute' | 'cylinder' | 'toolrack' | 'grind' | 'robot' | 'top';

export type ArmDragMode = 'joint' | 'translate' | 'rotate';

interface JointSpec {
  index: number;
  label: string;
  partName: string;
  axis: 'X' | 'Y' | 'Z';
  axisVec: THREE.Vector3;
  color: string;
  minDeg: number;
  maxDeg: number;
}

const JOINT_SPECS: JointSpec[] = [
  { index: 0, label: 'J1', partName: '腰部转台', axis: 'Z', axisVec: new THREE.Vector3(0, 0, 1), color: '#3b82f6', minDeg: -165, maxDeg: 165 },
  { index: 1, label: 'J2', partName: '大臂', axis: 'Y', axisVec: new THREE.Vector3(0, 1, 0), color: '#22c55e', minDeg: -110, maxDeg: 110 },
  { index: 2, label: 'J3', partName: '肘部', axis: 'Y', axisVec: new THREE.Vector3(0, 1, 0), color: '#22c55e', minDeg: -110, maxDeg: 70 },
  { index: 3, label: 'J4', partName: '小臂滚转', axis: 'X', axisVec: new THREE.Vector3(1, 0, 0), color: '#ef4444', minDeg: -160, maxDeg: 160 },
  { index: 4, label: 'J5', partName: '手腕俯仰', axis: 'Y', axisVec: new THREE.Vector3(0, 1, 0), color: '#22c55e', minDeg: -120, maxDeg: 120 },
  { index: 5, label: 'J6', partName: '末端法兰', axis: 'X', axisVec: new THREE.Vector3(1, 0, 0), color: '#ef4444', minDeg: -400, maxDeg: 400 },
];

export interface ScenePickResult {
  partName: string;
  meshName: string;
  robotPosMm: [number, number, number];
  screenshotDataUrl: string;
  screenX: number;
  screenY: number;
}

export class WorkstationViewer {
  private container: HTMLElement;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private renderer: THREE.WebGLRenderer;
  private controls: OrbitControls;

  // Rigged IRB 120 joint pivots (inside robotRoot which is in ABB Z-up meters!)
  private robotRoot: THREE.Group;
  private j1Pivot: THREE.Group;
  private j2Pivot: THREE.Group;
  private j3Pivot: THREE.Group;
  private j4Pivot: THREE.Group;
  private j5Pivot: THREE.Group;
  private j6Pivot: THREE.Group;
  private toolMount: THREE.Group;

  // Mounted tool models
  private toolGroups: Record<ToolData['toolType'], THREE.Group>;
  private glueGlowMat!: THREE.MeshStandardMaterial;
  private suctionGlowMat!: THREE.MeshStandardMaterial;
  private drillGlowMat!: THREE.MeshStandardMaterial;
  private gripperFingerL!: THREE.Mesh;
  private gripperFingerR!: THREE.Mesh;

  // Environment references for dynamic daylight/dark theme switching
  private floorMesh!: THREE.Mesh;
  private floorMat!: THREE.MeshStandardMaterial;
  private gridHelper!: THREE.GridHelper;
  private hemiLight!: THREE.HemisphereLight;
  private dirLight1!: THREE.DirectionalLight;
  private collisionGuardEnabled = true;

  // Dynamic overlays
  private trajectoryGroup: THREE.Group;
  private glueTraceGroup: THREE.Group;
  private errorMarkerGroup: THREE.Group;
  private workpieceMeshes = new Map<string, THREE.Mesh>();
  private workpieceInitMap = new Map<string, WorkpieceInit>();
  private tcpAxes: THREE.AxesHelper;
  private labelElements: Array<{ el: HTMLDivElement; worldPos: THREE.Vector3 }> = [];
  private labelOverlay: HTMLDivElement;

  // Pneumatic cylinder + sliding magazine rack animation state
  private cylinderCarriageGroup: THREE.Group;
  private cylinderRodMesh: THREE.Mesh;
  private cylinderLedMat: THREE.MeshStandardMaterial;
  private cylinderStroke = 0; // 0 = home right, 1 = pulled left by cylinderStrokeMm
  private cylinderManualTarget: number | null = null;
  private readonly cylinderStrokeM = (sceneMeta.stationsRobotMm.cylinderStrokeMm ?? 230) * 0.001;

  // Front-left pneumatic toggle clamp cylinder animation state (do_clamp)
  private clampArmPivot: THREE.Group;
  private clampLedMat!: THREE.MeshStandardMaterial;
  private clampArmCurRad = -0.72; // -0.72 rad = open (松开抬起), +0.10 rad = clamped (下压夹紧)
  private clampArmTargetRad = -0.72;

  // Quick-change tool rack detachable tool groups (split from real GLB meshes!)
  private rackToolGroups: Record<Exclude<ToolData['toolType'], 'none'>, THREE.Group>;
  private cadToolGroups: Partial<Record<Exclude<ToolData['toolType'], 'none'>, THREE.Group>> = {};
  private cadGripperJawL: THREE.Group | null = null;
  private cadGripperJawR: THREE.Group | null = null;
  private cadJawShiftCur = 0.004;
  private cadJawShiftTarget = 0.004;
  private drillSpinnerGroups: THREE.Group[] = [];
  private drillSpinning = false;

  // Interactive 3D Cabinet HMI Touchscreen + 4 Physical Push Buttons
  private hmiScreenMesh!: THREE.Mesh;
  private hmiCanvas!: HTMLCanvasElement;
  private hmiCtx!: CanvasRenderingContext2D;
  private hmiTexture!: THREE.CanvasTexture;
  private hmiPage: 'status' | 'io' = 'status';
  private hmiState = {
    eStop: false,
    motorsOn: true,
    mode: 'manual' as 'manual' | 'auto',
    playing: false,
    toolName: 'tool_pen',
    statusText: '就绪 · 电机已开启',
    execLine: 1,
    joints: [0, 0, 0, 0, 90, 0] as JointAngles,
    tcpPos: { x: 302.1, y: 0, z: 349.1 },
    io: {
      do_suction: false,
      do_gripper: false,
      do_glue: false,
      do_drill: false,
      do_clamp: false,
      do_tool_lock: true,
      do_cylinder: false,
    } as IOState,
  };
  private hmiDirty = true;
  private hmiLastDrawMs = 0;
  private hmiHitZones: Array<{ u0: number; v0: number; u1: number; v1: number; action: string; payload?: string }> = [];
  private hmiButtons: Record<'estop' | 'stop' | 'reset' | 'start', THREE.Group> = {
    estop: new THREE.Group(),
    stop: new THREE.Group(),
    reset: new THREE.Group(),
    start: new THREE.Group(),
  };
  private hmiButtonPivots: Record<'estop' | 'stop' | 'reset' | 'start', THREE.Vector3> = {
    estop: new THREE.Vector3(-0.4332, 0.9291, 0.4872),
    stop: new THREE.Vector3(-0.4319, 0.8812, 0.5023),
    reset: new THREE.Vector3(-0.4327, 0.8342, 0.5204),
    start: new THREE.Vector3(-0.4321, 0.7872, 0.5380),
  };
  private readonly hmiPanelNormal = new THREE.Vector3(0, Math.sin(0.3644), Math.cos(0.3644)).normalize();
  private hmiBtnDepth = { estop: 0, stop: 0, reset: 0, start: 0 };
  private hmiBtnTargetDepth = { estop: 0, stop: 0, reset: 0, start: 0 };
  private hmiBtnReleaseAt = { stop: 0, reset: 0, start: 0 };
  private hmiEStopTwistRad = 0;
  private hmiEStopResetAnimMs = 0;
  private hmiEStopHaloMat!: THREE.MeshBasicMaterial;
  private onHMIActionCb: ((action: string, payload?: string) => void) | null = null;
  private hmiHoverTooltip: HTMLDivElement;

  private animId = 0;
  private startTimeMs = performance.now();
  private pulseRing?: THREE.Mesh;

  // Smooth camera flight state
  private cameraAnim: {
    startMs: number;
    durationMs: number;
    fromPos: THREE.Vector3;
    toPos: THREE.Vector3;
    fromTarget: THREE.Vector3;
    toTarget: THREE.Vector3;
  } | null = null;

  // 3D visual pick-to-ask state
  private pickMode = false;
  private onPickCallback: ((res: ScenePickResult) => void) | null = null;
  private onPickCancelCallback: (() => void) | null = null;
  private pickRaycaster = new THREE.Raycaster();
  private pickPointerDown: { x: number; y: number } | null = null;
  private pickHoverTooltip: HTMLDivElement;
  private pickBanner: HTMLDivElement;
  private pickReticle: THREE.Mesh;
  private staticGroup: THREE.Group | null = null;

  // Interactive 3D Robot Arm Dragging (Single-Joint Axis Drag + IK Translate & Rotate Gizmo)
  private transformControls: TransformControls;
  private transformHelper: THREE.Object3D;
  private dragAnchor: THREE.Object3D;
  private armDragEnabled = false;
  private armDragMode: ArmDragMode = 'translate';
  private selectedJointIndex = 1; // Default to J2 (大臂) when switching to joint mode
  private armDirectDragging = false;
  private armDragPlane = new THREE.Plane();
  private armDragOffset = new THREE.Vector3();
  private jointDragState: {
    jointIdx: number;
    pivotWorld: THREE.Vector3;
    axisWorld: THREE.Vector3;
    plane: THREE.Plane;
    pivotOnPlane: THREE.Vector3;
    useRadial: boolean;
    prevRadial: THREE.Vector3;
    screenTangent: THREE.Vector2;
    degPerPx: number;
    lastClientX: number;
    lastClientY: number;
  } | null = null;
  private gizmoJointStartDeg = 0;
  private linkMeshes: THREE.Mesh[][] = [[], [], [], [], [], []];
  private origLinkMats = new Map<THREE.Mesh, THREE.Material | THREE.Material[]>();
  private highlightLinkMats = new Map<THREE.Mesh, THREE.Material | THREE.Material[]>();
  private currentJoints: JointAngles = [0, 0, 0, 0, 90, 0];
  private activeToolData: ToolData = {
    name: 'tool_pen',
    robhold: true,
    tframe: { trans: { x: -0.1, y: 0, z: 208.9 }, rot: { w: 1, x: 0, y: 0, z: 0 } },
    toolType: 'glue_pen',
  };
  private dragOrientQuat: Quat = { w: 0, x: 0, y: 1, z: 0 };
  private dragFixedPosMm: Vec3 = { x: 0, y: 0, z: 300 };
  private onArmDraggedCb: ((joints: JointAngles, info?: string) => void) | null = null;
  private onArmDragStateCb: ((enabled: boolean, mode: ArmDragMode, selectedJoint: number) => void) | null = null;
  private armClickDown: { x: number; y: number } | null = null;
  private isGizmoDragging = false;
  private jointAnim: {
    jointIdx: number;
    startDeg: number;
    targetDeg: number;
    startMs: number;
    durationMs: number;
  } | null = null;
  private gripperFingerCur = 0.017;
  private gripperFingerTarget = 0.017;

  // Live Interactive Physics Sandbox (for manual FlexPendant / 3D Arm-Drag mid-air drop, bounce & stacking!)
  private liveWpState = new Map<
    string,
    {
      pos: Vec3;
      tilt: number;
      vx: number;
      vy: number;
      vz: number;
      bounces: number;
      onRack: boolean;
      slidingTargetY: number | null;
      chuteVy: number;
      awake: boolean;
    }
  >();
  private liveHeldId: string | null = null;
  private livePrevGrip = false;
  private livePrevSuc = false;
  private livePrevToolLock = true;
  private livePhysicsActive = false;
  private lastAnimTs = performance.now();

  // Direct Sandbox Prop Drag & Drop (any workpiece or quick-change rack tool, anti-clipping physics)
  private rackToolState = new Map<
    Exclude<ToolData['toolType'], 'none'>,
    {
      homeCenterMm: Vec3;
      halfHeight: number;
      halfFootprint: number;
      pos: Vec3;
      vx: number;
      vy: number;
      vz: number;
      bounces: number;
      inRack: boolean;
      snapBack: boolean;
      awake: boolean;
    }
  >();
  private propDragState: {
    kind: 'workpiece' | 'tool';
    id: string;
    plane: THREE.Plane;
    offsetW: THREE.Vector3;
    velSamples: Array<{ pos: Vec3; tMs: number }>;
    halfHeight: number;
    halfFootprint: number;
    startPos: Vec3;
    movedMm: number;
    startedInRack: boolean;
    leftRackZone: boolean;
    snappedToHome: boolean;
  } | null = null;
  private propDropRing: THREE.Mesh;
  private toolDockRing: THREE.Mesh;

  constructor(container: HTMLElement) {
    this.container = container;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#0c121e');
    this.scene.fog = new THREE.FogExp2('#0c121e', 0.12);

    const w = container.clientWidth || 800;
    const h = container.clientHeight || 600;
    this.camera = new THREE.PerspectiveCamera(42, w / h, 0.02, 25);
    this.camera.position.set(0.95, 1.72, 1.85);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.15;
    container.appendChild(this.renderer.domElement);

    // Floating 3D station labels overlay
    this.labelOverlay = document.createElement('div');
    this.labelOverlay.className = 'viewer-labels-layer';
    container.appendChild(this.labelOverlay);

    // 3D Pick-to-Ask HUD banner & hover tooltip
    this.pickBanner = document.createElement('div');
    this.pickBanner.className = 'pick-mode-banner';
    this.pickBanner.innerHTML =
      '<span>🎯 <b>3D 点选提问模式</b>：点击机器人或任意工位部件，自动截图并识别坐标发送给 AI</span><button type="button" class="pick-cancel-btn">取消 (ESC)</button>';
    container.appendChild(this.pickBanner);
    this.pickBanner.querySelector('.pick-cancel-btn')!.addEventListener('click', () => {
      this.setPickMode(false);
      this.onPickCancelCallback?.();
    });

    this.pickHoverTooltip = document.createElement('div');
    this.pickHoverTooltip.className = 'pick-hover-tooltip';
    container.appendChild(this.pickHoverTooltip);

    this.hmiHoverTooltip = document.createElement('div');
    this.hmiHoverTooltip.className = 'pick-hover-tooltip';
    this.hmiHoverTooltip.style.display = 'none';
    container.appendChild(this.hmiHoverTooltip);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.target.set(0.05, 0.85, -0.05);
    this.controls.minDistance = 0.25;
    this.controls.maxDistance = 6.0;
    // Cancel camera fly-to immediately if user grabs the scene
    this.controls.addEventListener('start', () => {
      this.cameraAnim = null;
    });

    // Industrial studio lighting (default clean daylight laboratory)
    this.hemiLight = new THREE.HemisphereLight('#ffffff', '#cbd5e1', 1.35);
    this.scene.add(this.hemiLight);

    this.dirLight1 = new THREE.DirectionalLight('#ffffff', 1.45);
    this.dirLight1.position.set(2.2, 3.8, 2.0);
    this.dirLight1.castShadow = true;
    this.dirLight1.shadow.mapSize.set(1024, 1024);
    this.dirLight1.shadow.camera.near = 0.5;
    this.dirLight1.shadow.camera.far = 10;
    this.scene.add(this.dirLight1);

    const dir2 = new THREE.DirectionalLight('#93c5fd', 0.55);
    dir2.position.set(-2.5, 2.0, -1.8);
    this.scene.add(dir2);

    // Clean lab floor grid
    this.gridHelper = new THREE.GridHelper(6, 30, '#cbd5e1', '#e2e8f0');
    this.gridHelper.position.y = 0.001;
    this.scene.add(this.gridHelper);

    const floorGeo = new THREE.PlaneGeometry(12, 12);
    this.floorMat = new THREE.MeshStandardMaterial({ color: '#e2e8f0', roughness: 0.9, metalness: 0.05 });
    this.floorMesh = new THREE.Mesh(floorGeo, this.floorMat);
    this.floorMesh.rotation.x = -Math.PI / 2;
    this.floorMesh.receiveShadow = true;
    this.scene.add(this.floorMesh);

    this.setBackgroundTheme('auto', false);

    // Build ABB IRB 120 kinematic hierarchy root
    // Transformation matrix R_base: X_w=y_r, Y_w=z_r, Z_w=x_r
    this.robotRoot = new THREE.Group();
    this.robotRoot.name = 'IRB120_BaseRoot';
    const baseMat = new THREE.Matrix4().set(
      0, 1, 0, BX,
      0, 0, 1, BY,
      1, 0, 0, BZ,
      0, 0, 0, 1
    );
    this.robotRoot.matrixAutoUpdate = false;
    this.robotRoot.matrix.copy(baseMat);
    this.scene.add(this.robotRoot);

    // Robot Base XYZ Axes indicator (in robot base frame!)
    const baseAxes = new THREE.AxesHelper(0.16);
    this.robotRoot.add(baseAxes);

    // Kinematic pivot chain (exact IRB 120 dimensions in meters)
    this.j1Pivot = new THREE.Group();
    this.robotRoot.add(this.j1Pivot);

    this.j2Pivot = new THREE.Group();
    this.j2Pivot.position.set(0, 0, 0.290);
    this.j1Pivot.add(this.j2Pivot);

    this.j3Pivot = new THREE.Group();
    this.j3Pivot.position.set(0, 0, 0.270);
    this.j2Pivot.add(this.j3Pivot);

    this.j4Pivot = new THREE.Group();
    this.j4Pivot.position.set(0, 0, 0.070);
    this.j3Pivot.add(this.j4Pivot);

    this.j5Pivot = new THREE.Group();
    this.j5Pivot.position.set(0.302, 0, 0);
    this.j4Pivot.add(this.j5Pivot);

    this.j6Pivot = new THREE.Group();
    this.j6Pivot.position.set(0.072, 0, 0);
    this.j5Pivot.add(this.j6Pivot);

    // tool0 frame: +Z_tool0 = +X_flange, +Y_tool0 = +Y_flange, +X_tool0 = -Z_flange => Ry(+90 deg)
    this.toolMount = new THREE.Group();
    this.toolMount.rotation.y = Math.PI / 2;
    this.j6Pivot.add(this.toolMount);

    this.tcpAxes = new THREE.AxesHelper(0.065);
    this.toolMount.add(this.tcpAxes);

    this.toolGroups = this.createToolModels();
    for (const grp of Object.values(this.toolGroups)) {
      this.toolMount.add(grp);
    }
    this.setActiveTool('glue_pen');

    // Overlays in glTF world space
    this.trajectoryGroup = new THREE.Group();
    this.glueTraceGroup = new THREE.Group();
    this.errorMarkerGroup = new THREE.Group();
    this.scene.add(this.trajectoryGroup);
    this.scene.add(this.glueTraceGroup);
    this.scene.add(this.errorMarkerGroup);
    this.initTrayColorOverlays();

    // Pneumatic cylinder sliding carriage group + telescoping chrome piston rod + status LED
    this.cylinderCarriageGroup = new THREE.Group();
    this.cylinderCarriageGroup.name = 'CylinderSlidingRack';
    this.scene.add(this.cylinderCarriageGroup);

    // Front-left pneumatic toggle clamp arm pivot centered at exact CAD hinge pin (-0.1550, 0.9204, 0.2745)
    this.clampArmPivot = new THREE.Group();
    this.clampArmPivot.name = 'PneumaticToggleClampArm';
    this.clampArmPivot.position.set(-0.1550, 0.9204, 0.2745);
    this.clampArmPivot.rotation.x = this.clampArmCurRad;
    // Add high-contrast procedural toggle clamp bar, red grip handle, rubber pad & LED so do_clamp motion is unmistakably clear
    const clampBar = new THREE.Mesh(
      new THREE.BoxGeometry(0.012, 0.010, 0.082),
      new THREE.MeshStandardMaterial({ color: '#cbd5e1', metalness: 0.65, roughness: 0.3 })
    );
    clampBar.position.set(0, 0.008, 0.032);
    clampBar.castShadow = true;
    this.clampArmPivot.add(clampBar);
    const clampHandle = new THREE.Mesh(
      new THREE.BoxGeometry(0.016, 0.014, 0.042),
      new THREE.MeshStandardMaterial({ color: '#dc2626', roughness: 0.4, metalness: 0.1 })
    );
    clampHandle.position.set(0, 0.022, -0.024);
    clampHandle.rotation.x = -0.45;
    clampHandle.castShadow = true;
    this.clampArmPivot.add(clampHandle);
    const clampPad = new THREE.Mesh(
      new THREE.CylinderGeometry(0.008, 0.009, 0.018, 12),
      new THREE.MeshStandardMaterial({ color: '#1e293b', roughness: 0.85, metalness: 0.05 })
    );
    clampPad.position.set(0, -0.004, 0.068);
    this.clampArmPivot.add(clampPad);
    this.clampLedMat = new THREE.MeshStandardMaterial({
      color: '#64748b',
      emissive: '#000000',
      emissiveIntensity: 0,
      roughness: 0.3,
    });
    const clampLed = new THREE.Mesh(new THREE.SphereGeometry(0.0045, 10, 10), this.clampLedMat);
    clampLed.position.set(0, 0.016, 0.010);
    this.clampArmPivot.add(clampLed);
    this.scene.add(this.clampArmPivot);

    // Solid machined deck backing plate under the H-block row so the sliding rack has zero hollow gaps
    const rackDeckPlate = new THREE.Mesh(
      new THREE.BoxGeometry(0.052, 0.008, 0.300),
      new THREE.MeshStandardMaterial({
        color: '#d4d9e0',
        roughness: 0.45,
        metalness: 0.25,
      })
    );
    rackDeckPlate.position.set(0.720, 0.8792, 0.230);
    rackDeckPlate.castShadow = true;
    rackDeckPlate.receiveShadow = true;
    this.cylinderCarriageGroup.add(rackDeckPlate);

    // Quick-change tool rack detachable tool meshes (hide slot when mounted on robot!)
    this.rackToolGroups = {
      gripper: new THREE.Group(),
      suction: new THREE.Group(),
      glue_pen: new THREE.Group(),
      drill: new THREE.Group(),
    };
    this.rackToolGroups.gripper.name = 'RackTool_Gripper';
    this.rackToolGroups.suction.name = 'RackTool_Suction';
    this.rackToolGroups.glue_pen.name = 'RackTool_GluePen';
    this.rackToolGroups.drill.name = 'RackTool_Drill';
    for (const grp of Object.values(this.rackToolGroups)) {
      this.scene.add(grp);
    }

    const rodGeo = new THREE.CylinderGeometry(0.0055, 0.0055, 0.28, 16);
    rodGeo.rotateZ(Math.PI / 2); // align cylinder rod along world X_w
    const rodMat = new THREE.MeshStandardMaterial({
      color: '#e2e8f0',
      metalness: 0.88,
      roughness: 0.18,
    });
    this.cylinderRodMesh = new THREE.Mesh(rodGeo, rodMat);
    this.cylinderRodMesh.position.set(0.515, 0.761, 0.066);
    this.cylinderRodMesh.castShadow = true;
    this.scene.add(this.cylinderRodMesh);

    this.cylinderLedMat = new THREE.MeshStandardMaterial({
      color: '#64748b',
      emissive: '#000000',
      roughness: 0.3,
    });
    const ledMesh = new THREE.Mesh(new THREE.SphereGeometry(0.007, 14, 14), this.cylinderLedMat);
    ledMesh.position.set(0.386, 0.778, 0.066);
    this.scene.add(ledMesh);

    // 3D Pick reticle marker (hidden unless hovering in pick mode)
    this.pickReticle = new THREE.Mesh(
      new THREE.SphereGeometry(0.012, 16, 16),
      new THREE.MeshBasicMaterial({
        color: '#f43f5e',
        transparent: true,
        opacity: 0.9,
        depthTest: false,
      })
    );
    this.pickReticle.visible = false;
    this.pickReticle.renderOrder = 1000;
    this.scene.add(this.pickReticle);

    // Translucent landing indicator ring beneath any dragged sandbox prop
    this.propDropRing = new THREE.Mesh(
      new THREE.RingGeometry(0.014, 0.021, 28),
      new THREE.MeshBasicMaterial({
        color: '#38bdf8',
        transparent: true,
        opacity: 0.72,
        side: THREE.DoubleSide,
        depthWrite: false,
      })
    );
    this.propDropRing.rotation.x = -Math.PI / 2;
    this.propDropRing.visible = false;
    this.propDropRing.renderOrder = 50;
    this.scene.add(this.propDropRing);

    // Glowing docking target ring shown at a tool's original quick-change rack slot while dragging
    this.toolDockRing = new THREE.Mesh(
      new THREE.RingGeometry(0.026, 0.036, 36),
      new THREE.MeshBasicMaterial({
        color: '#f59e0b',
        transparent: true,
        opacity: 0.9,
        side: THREE.DoubleSide,
        depthWrite: false,
        depthTest: false,
      })
    );
    this.toolDockRing.rotation.x = -Math.PI / 2;
    this.toolDockRing.visible = false;
    this.toolDockRing.renderOrder = 120;
    this.scene.add(this.toolDockRing);

    // Interactive 3D Robot Arm Dragging Gizmo (TransformControls)
    this.dragAnchor = new THREE.Object3D();
    this.scene.add(this.dragAnchor);

    this.transformControls = new TransformControls(this.camera, this.renderer.domElement);
    this.transformControls.setMode('translate');
    this.transformControls.setSize(0.68);
    this.transformControls.attach(this.dragAnchor);
    this.transformControls.enabled = false;

    this.transformHelper = this.transformControls.getHelper();
    this.transformHelper.visible = false;
    this.scene.add(this.transformHelper);

    this.transformControls.addEventListener('dragging-changed', (event) => {
      const dragging = Boolean((event as { value: unknown }).value);
      this.isGizmoDragging = dragging;
      this.controls.enabled = !dragging;
      if (dragging) {
        if (this.armDragMode === 'joint') {
          this.gizmoJointStartDeg = this.currentJoints[this.selectedJointIndex];
        } else {
          const fk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
          this.dragOrientQuat = mat3ToQuat(fk.rot);
          this.dragFixedPosMm = { ...fk.pos };
        }
      } else if (this.armDragEnabled) {
        this.syncDragAnchor();
      }
    });

    this.transformControls.addEventListener('objectChange', () => {
      if (!this.armDragEnabled || !this.isGizmoDragging) return;
      if (this.armDragMode === 'joint') {
        this.solveGizmoSingleJointDrag();
      } else if (this.armDragMode === 'rotate') {
        this.solveDragToWorldQuat(this.dragAnchor.quaternion);
      } else {
        this.solveDragToWorldPos(this.dragAnchor.position);
      }
    });

    this.initStationLabels();
    this.initCabinetHMI();
    this.bindPickEvents();
    this.bindArmDragEvents();

    const ro = new ResizeObserver(() => this.resize());
    ro.observe(container);

    this.animate();
  }

  private createToolModels(): Record<ToolData['toolType'], THREE.Group> {
    const metalMat = new THREE.MeshStandardMaterial({ color: '#cbd5e1', metalness: 0.7, roughness: 0.3 });
    const darkMat = new THREE.MeshStandardMaterial({ color: '#1e293b', metalness: 0.4, roughness: 0.5 });

    // 1. None (bare flange)
    const noneGrp = new THREE.Group();

    // 2. Glue / TCP Pen (TCP at Z = +0.085 m)
    const penGrp = new THREE.Group();
    const penBody = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 0.055, 16), metalMat);
    penBody.rotation.x = Math.PI / 2;
    penBody.position.z = 0.032;
    penGrp.add(penBody);

    this.glueGlowMat = new THREE.MeshStandardMaterial({
      color: '#f97316',
      emissive: '#000000',
      metalness: 0.3,
      roughness: 0.35,
    });
    const penTip = new THREE.Mesh(new THREE.ConeGeometry(0.008, 0.028, 16), this.glueGlowMat);
    penTip.rotation.x = Math.PI / 2;
    penTip.position.z = 0.071;
    penGrp.add(penTip);

    // 3. Vacuum Suction Cup (TCP at Z = +0.088 m)
    const sucGrp = new THREE.Group();
    const sucStem = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.014, 0.064, 16), metalMat);
    sucStem.rotation.x = Math.PI / 2;
    sucStem.position.z = 0.036;
    sucGrp.add(sucStem);

    this.suctionGlowMat = new THREE.MeshStandardMaterial({
      color: '#38bdf8',
      emissive: '#000000',
      roughness: 0.4,
    });
    const cup = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.009, 0.02, 20), this.suctionGlowMat);
    cup.rotation.x = Math.PI / 2;
    cup.position.z = 0.078;
    sucGrp.add(cup);

    // 4. Pneumatic Gripper (TCP at Z = +0.095 m)
    const gripGrp = new THREE.Group();
    const gripBase = new THREE.Mesh(new THREE.BoxGeometry(0.048, 0.026, 0.036), darkMat);
    gripBase.position.z = 0.028;
    gripGrp.add(gripBase);
    this.gripperFingerL = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.016, 0.048), metalMat);
    this.gripperFingerL.position.set(-0.016, 0, 0.071);
    this.gripperFingerR = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.016, 0.048), metalMat);
    this.gripperFingerR.position.set(0.016, 0, 0.071);
    gripGrp.add(this.gripperFingerL, this.gripperFingerR);

    // 5. Electric Drill / Spindle (TCP at [-41.1, 0, 211.1] mm, fallback visual)
    const drillGrp = new THREE.Group();
    const drillBody = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.09, 18), metalMat);
    drillBody.rotation.x = Math.PI / 2;
    drillBody.position.z = 0.068;
    drillGrp.add(drillBody);
    const drillChuck = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.008, 0.036, 18), darkMat);
    drillChuck.rotation.x = Math.PI / 2;
    drillChuck.position.z = 0.130;
    drillGrp.add(drillChuck);
    this.drillGlowMat = new THREE.MeshStandardMaterial({ color: '#06b6d4', emissive: '#000000' });
    const drillBit = new THREE.Mesh(new THREE.CylinderGeometry(0.0022, 0.0022, 0.056, 12), this.drillGlowMat);
    drillBit.rotation.x = Math.PI / 2;
    drillBit.position.z = 0.175;
    drillGrp.add(drillBit);

    return {
      none: noneGrp,
      glue_pen: penGrp,
      suction: sucGrp,
      gripper: gripGrp,
      drill: drillGrp,
    };
  }

  private initStationLabels() {
    const stations: Array<{
      text: string;
      pos: Vec3;
      color: string;
      preset: CameraPresetName;
    }> = [
      {
        text: '涂胶学习板 RKH01-03',
        pos: {
          x: sceneMeta.stationsRobotMm.boardCenter[0] + 45,
          y: sceneMeta.stationsRobotMm.boardCenter[1] - 40,
          z: sceneMeta.stationsRobotMm.boardCenter[2] + 90,
        },
        color: '#f97316',
        preset: 'glue',
      },
      {
        text: '码垛台 RKH01-04',
        pos: {
          x: sceneMeta.stationsRobotMm.palletPlaceOrigin[0] + 30,
          y: sceneMeta.stationsRobotMm.palletPlaceOrigin[1] - 45,
          z: sceneMeta.stationsRobotMm.palletPlaceOrigin[2] + 105,
        },
        color: '#38bdf8',
        preset: 'pallet',
      },
      {
        text: '码垛取料滑道',
        pos: {
          x: sceneMeta.stationsRobotMm.palletPickPos[0] - 25,
          y: sceneMeta.stationsRobotMm.palletPickPos[1] + 30,
          z: sceneMeta.stationsRobotMm.palletPickPos[2] + 45,
        },
        color: '#10b981',
        preset: 'chute',
      },
      {
        text: '快换工具架 RKH01-02',
        pos: {
          x: sceneMeta.stationsRobotMm.toolRackSlots.gripper[0] - 10,
          y: sceneMeta.stationsRobotMm.toolRackSlots.suction[1],
          z: sceneMeta.stationsRobotMm.toolRackSlots.gripper[2] + 55,
        },
        color: '#eab308',
        preset: 'toolrack',
      },
      {
        text: '气缸送料滑台 RKH01-05',
        pos: {
          x: sceneMeta.stationsRobotMm.cylinderPickOrigin[0] + 95,
          y: sceneMeta.stationsRobotMm.cylinderPickOrigin[1] + 155,
          z: sceneMeta.stationsRobotMm.cylinderPickOrigin[2] + 55,
        },
        color: '#ec4899',
        preset: 'cylinder',
      },
      {
        text: 'ABB IRB 120',
        pos: { x: 0, y: 0, z: 685 },
        color: '#e2e8f0',
        preset: 'robot',
      },
    ];

    for (const st of stations) {
      const el = document.createElement('div');
      el.className = 'station-3d-tag';
      el.innerHTML = `<span class="tag-dot" style="background:${st.color}"></span><span>${st.text}</span>`;
      el.style.borderColor = st.color;
      el.title = `点击平滑跳转至「${st.text}」视角`;
      el.addEventListener('click', (e) => {
        e.stopPropagation();
        if (this.pickMode) return;
        this.setCameraPreset(st.preset);
      });
      this.labelOverlay.appendChild(el);
      this.labelElements.push({ el, worldPos: robotMmToWorld(st.pos) });
    }
  }

  public setPickMode(
    enabled: boolean,
    onPick?: (res: ScenePickResult) => void,
    onCancel?: () => void
  ) {
    this.pickMode = enabled;
    this.onPickCallback = enabled ? onPick ?? null : null;
    this.onPickCancelCallback = enabled ? onCancel ?? null : null;
    this.container.classList.toggle('pick-mode-active', enabled);
    this.pickBanner.classList.toggle('visible', enabled);
    if (!enabled) {
      this.pickHoverTooltip.style.display = 'none';
      this.pickReticle.visible = false;
      this.pickPointerDown = null;
    }
  }

  public isPickMode(): boolean {
    return this.pickMode;
  }

  private bindPickEvents() {
    const canvas = this.renderer.domElement;

    canvas.addEventListener('pointerdown', (e) => {
      if (!this.pickMode) return;
      this.pickPointerDown = { x: e.clientX, y: e.clientY };
    });

    canvas.addEventListener('pointermove', (e) => {
      if (!this.pickMode) return;
      const hit = this.raycastFromClient(e.clientX, e.clientY);
      if (hit) {
        const rect = this.container.getBoundingClientRect();
        const lx = e.clientX - rect.left;
        const ly = e.clientY - rect.top;
        this.pickReticle.position.copy(hit.point);
        this.pickReticle.visible = true;
        this.pickHoverTooltip.style.display = 'block';
        this.pickHoverTooltip.style.left = `${Math.min(rect.width - 210, lx + 14)}px`;
        this.pickHoverTooltip.style.top = `${Math.max(46, ly - 10)}px`;
        this.pickHoverTooltip.innerHTML = `<div class="pick-tt-name">${hit.partName}</div><div class="pick-tt-coord">基坐标 [${hit.robotPosMm.map((n) => n.toFixed(1)).join(', ')}] mm</div>`;
      } else {
        this.pickReticle.visible = false;
        this.pickHoverTooltip.style.display = 'none';
      }
    });

    canvas.addEventListener('pointerleave', () => {
      if (!this.pickMode) return;
      this.pickReticle.visible = false;
      this.pickHoverTooltip.style.display = 'none';
    });

    canvas.addEventListener('pointerup', (e) => {
      if (!this.pickMode || !this.pickPointerDown) return;
      const dx = e.clientX - this.pickPointerDown.x;
      const dy = e.clientY - this.pickPointerDown.y;
      this.pickPointerDown = null;
      // Ignore orbit drag (> 6px movement)
      if (Math.hypot(dx, dy) > 6) return;

      const hit = this.raycastFromClient(e.clientX, e.clientY);
      const rect = canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left;
      const sy = e.clientY - rect.top;

      const partName = hit ? hit.partName : 'MK-RKH01 综合工作站视角';
      const meshName = hit ? hit.meshName : 'scene';
      const robotPosMm: [number, number, number] = hit
        ? hit.robotPosMm
        : [0, 0, 0];

      // Hide hover reticle right before clean render + annotated capture
      this.pickReticle.visible = false;
      this.pickHoverTooltip.style.display = 'none';

      const screenshotDataUrl = this.captureAnnotatedScreenshot(
        sx,
        sy,
        partName,
        hit ? robotPosMm : undefined
      );

      const cb = this.onPickCallback;
      this.setPickMode(false);
      cb?.({
        partName,
        meshName,
        robotPosMm,
        screenshotDataUrl,
        screenX: sx,
        screenY: sy,
      });
    });

    window.addEventListener('keydown', (e) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      const inInput = tag === 'INPUT' || tag === 'TEXTAREA' || (e.target as HTMLElement | null)?.isContentEditable;
      if (e.key === 'Escape' && this.pickMode) {
        this.setPickMode(false);
        this.onPickCancelCallback?.();
      } else if (e.key === 'Escape' && this.armDragEnabled) {
        this.setArmDragEnabled(false);
      } else if (this.armDragEnabled && !inInput && !e.metaKey && !e.ctrlKey && !e.altKey) {
        if (e.key === 'j' || e.key === 'J') {
          this.setArmDragMode('joint');
        } else if (e.key === 'w' || e.key === 'W') {
          this.setArmDragMode('translate');
        } else if (e.key === 'e' || e.key === 'E' || e.key === 'r' || e.key === 'R') {
          this.setArmDragMode('rotate');
        } else if (e.key >= '1' && e.key <= '6') {
          this.selectDragJoint(Number(e.key) - 1);
        }
      }
    });
  }

  public setArmDragCallbacks(
    onDragged: (joints: JointAngles, info?: string) => void,
    onStateChange?: (enabled: boolean, mode: ArmDragMode, selectedJoint: number) => void
  ) {
    this.onArmDraggedCb = onDragged;
    this.onArmDragStateCb = onStateChange ?? null;
  }

  public setActiveToolData(tool: ToolData) {
    this.activeToolData = tool;
    this.livePrevToolLock = tool.toolType !== 'none';
    this.setActiveTool(tool.toolType);
    this.syncDragAnchor();
  }

  public isArmDragEnabled(): boolean {
    return this.armDragEnabled;
  }

  public getArmDragMode(): ArmDragMode {
    return this.armDragMode;
  }

  public getSelectedJointIndex(): number {
    return this.selectedJointIndex;
  }

  public selectDragJoint(jointIdx: number) {
    const clamped = Math.max(0, Math.min(5, Math.round(jointIdx)));
    this.selectedJointIndex = clamped;
    this.armDragMode = 'joint';
    if (!this.armDragEnabled) {
      this.setArmDragEnabled(true);
      return;
    }
    this.configureTransformGizmo();
    this.syncLinkHighlight();
    this.syncDragAnchor();
    this.onArmDragStateCb?.(this.armDragEnabled, this.armDragMode, this.selectedJointIndex);
  }

  public setArmDragMode(mode: ArmDragMode) {
    this.armDragMode = mode;
    this.configureTransformGizmo();
    this.syncLinkHighlight();
    if (this.armDragEnabled) {
      this.syncDragAnchor();
    }
    this.onArmDragStateCb?.(this.armDragEnabled, this.armDragMode, this.selectedJointIndex);
  }

  public rotateWristByDeg(deltaDeg: number) {
    const idx = this.armDragMode === 'joint' ? this.selectedJointIndex : 5;
    const spec = JOINT_SPECS[idx];
    const baseDeg =
      this.jointAnim && this.jointAnim.jointIdx === idx
        ? this.jointAnim.targetDeg
        : this.currentJoints[idx];
    let targetDeg = baseDeg + deltaDeg;
    const startDeg = this.currentJoints[idx];
    if (idx === 5) {
      // Allow smooth wrapping inside IRB 120 J6 range (-400..400°)
      if (targetDeg > 360) targetDeg -= 360;
      if (targetDeg < -360) targetDeg += 360;
      let diff = targetDeg - startDeg;
      if (deltaDeg > 0 && diff < 0) diff += 360;
      if (deltaDeg < 0 && diff > 0) diff -= 360;
      targetDeg = startDeg + diff;
    } else {
      targetDeg = Math.max(spec.minDeg, Math.min(spec.maxDeg, targetDeg));
    }
    if (Math.abs(targetDeg - startDeg) < 0.05) return;
    this.jointAnim = {
      jointIdx: idx,
      startDeg,
      targetDeg,
      startMs: performance.now(),
      durationMs: 360,
    };
  }

  public setArmDragEnabled(enabled: boolean) {
    if (enabled && this.pickMode) {
      this.setPickMode(false);
      this.onPickCancelCallback?.();
    }
    this.armDragEnabled = enabled;
    this.transformControls.enabled = enabled;
    this.transformHelper.visible = enabled;
    this.container.classList.toggle('arm-drag-active', enabled);
    if (enabled) {
      this.configureTransformGizmo();
      this.syncDragAnchor();
    } else {
      this.armDirectDragging = false;
      this.jointDragState = null;
      this.jointAnim = null;
      this.isGizmoDragging = false;
      this.controls.enabled = true;
    }
    this.syncLinkHighlight();
    this.onArmDragStateCb?.(enabled, this.armDragMode, this.selectedJointIndex);
  }

  private getJointPivot(jointIdx: number): THREE.Group {
    const pivots = [this.j1Pivot, this.j2Pivot, this.j3Pivot, this.j4Pivot, this.j5Pivot, this.j6Pivot];
    return pivots[Math.max(0, Math.min(5, jointIdx))];
  }

  private configureTransformGizmo() {
    if (this.armDragMode === 'joint') {
      const spec = JOINT_SPECS[this.selectedJointIndex];
      this.transformControls.setMode('rotate');
      this.transformControls.setSpace('local');
      this.transformControls.showX = spec.axis === 'X';
      this.transformControls.showY = spec.axis === 'Y';
      this.transformControls.showZ = spec.axis === 'Z';
      this.transformControls.showE = false;
      this.transformControls.showXYZE = false;
      this.transformControls.setSize(this.selectedJointIndex >= 4 ? 0.54 : 0.64);
    } else if (this.armDragMode === 'rotate') {
      this.transformControls.setMode('rotate');
      this.transformControls.setSpace('local');
      this.transformControls.showX = true;
      this.transformControls.showY = true;
      this.transformControls.showZ = true;
      this.transformControls.showE = true;
      this.transformControls.showXYZE = true;
      this.transformControls.setSize(0.72);
    } else {
      this.transformControls.setMode('translate');
      this.transformControls.setSpace('world');
      this.transformControls.showX = true;
      this.transformControls.showY = true;
      this.transformControls.showZ = true;
      this.transformControls.showE = true;
      this.transformControls.showXYZE = true;
      this.transformControls.setSize(0.68);
    }
  }

  private syncLinkHighlight() {
    // First restore all previously highlighted link meshes cleanly
    for (const [mesh, origMat] of this.origLinkMats.entries()) {
      mesh.material = origMat;
    }
    if (!this.armDragEnabled || this.armDragMode !== 'joint') return;

    const spec = JOINT_SPECS[this.selectedJointIndex];
    const tint = new THREE.Color(spec.color);
    const meshes = this.linkMeshes[this.selectedJointIndex] || [];
    for (const mesh of meshes) {
      if (!this.origLinkMats.has(mesh)) {
        this.origLinkMats.set(mesh, mesh.material);
      }
      let hiMat = this.highlightLinkMats.get(mesh);
      if (!hiMat) {
        const cloneOne = (m: THREE.Material): THREE.Material => {
          const c = m.clone();
          if (c instanceof THREE.MeshStandardMaterial) {
            c.emissive.copy(tint);
            c.emissiveIntensity = 0.24;
          }
          return c;
        };
        const orig = this.origLinkMats.get(mesh)!;
        hiMat = Array.isArray(orig) ? orig.map(cloneOne) : cloneOne(orig);
        this.highlightLinkMats.set(mesh, hiMat);
      } else {
        const applyTint = (m: THREE.Material) => {
          if (m instanceof THREE.MeshStandardMaterial) {
            m.emissive.copy(tint);
            m.emissiveIntensity = 0.24;
          }
        };
        if (Array.isArray(hiMat)) hiMat.forEach(applyTint);
        else applyTint(hiMat);
      }
      mesh.material = hiMat;
    }
  }

  private syncDragAnchor() {
    if (this.armDragMode === 'joint') {
      this.robotRoot.updateMatrixWorld(true);
      const pivot = this.getJointPivot(this.selectedJointIndex);
      pivot.getWorldPosition(this.dragAnchor.position);
      pivot.getWorldQuaternion(this.dragAnchor.quaternion);
    } else {
      this.syncDragAnchorToCurrentTCP();
    }
  }

  private syncDragAnchorToCurrentTCP() {
    const fk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
    this.dragAnchor.position.copy(robotMmToWorld(fk.pos));
    this.dragAnchor.quaternion.copy(robotRotToWorldQuat(fk.rot));
    this.dragOrientQuat = mat3ToQuat(fk.rot);
    this.dragFixedPosMm = { ...fk.pos };
  }

  private applySingleJointAngle(jointIdx: number, rawDeg: number): boolean {
    const spec = JOINT_SPECS[jointIdx];
    const clampedDeg = Math.max(spec.minDeg, Math.min(spec.maxDeg, rawDeg));
    const next: JointAngles = [...this.currentJoints] as JointAngles;
    next[jointIdx] = clampedDeg;

    let finalJoints: JointAngles = next;
    if (this.collisionGuardEnabled) {
      const safe = clampJointsToSafeBoundary(
        this.currentJoints,
        next,
        this.activeToolData.tframe,
        sceneMeta.stationsRobotMm.tableSurfaceZ
      );
      finalJoints = [...safe.joints] as JointAngles;
      // Guarantee strictly zero drift on all non-selected joints
      for (let i = 0; i < 6; i++) {
        if (i !== jointIdx) finalJoints[i] = this.currentJoints[i];
      }
    }

    const changed = Math.abs(finalJoints[jointIdx] - this.currentJoints[jointIdx]) > 1e-4;
    if (changed) {
      this.setJoints(finalJoints);
      const info = `单轴拖拽：${spec.label} ${spec.partName} (${spec.axis}轴) = ${finalJoints[jointIdx].toFixed(1)}°`;
      this.onArmDraggedCb?.([...finalJoints] as JointAngles, info);
    }
    return changed;
  }

  private solveGizmoSingleJointDrag() {
    const idx = this.selectedJointIndex;
    const spec = JOINT_SPECS[idx];
    const pivot = this.getJointPivot(idx);
    const tc = this.transformControls as TransformControls & {
      rotationAngle: number;
      rotationAxis: THREE.Vector3;
    };
    let angleRad = tc.rotationAngle;

    // Handle exact eye-parallel fallback sign if TransformControls rotated around eye vector
    if (pivot.parent) {
      const parentQuat = new THREE.Quaternion();
      pivot.parent.getWorldQuaternion(parentQuat);
      const axisWorld = spec.axisVec.clone().applyQuaternion(parentQuat).normalize();
      if (tc.rotationAxis.distanceTo(spec.axisVec) > 0.05) {
        if (tc.rotationAxis.dot(axisWorld) < 0) {
          angleRad = -angleRad;
        }
      }
    }

    const targetDeg = this.gizmoJointStartDeg + angleRad * (180 / Math.PI);
    this.applySingleJointAngle(idx, targetDeg);

    // Keep ring locked to the actual (limit/collision-clamped) pivot orientation & position
    this.robotRoot.updateMatrixWorld(true);
    pivot.getWorldPosition(this.dragAnchor.position);
    pivot.getWorldQuaternion(this.dragAnchor.quaternion);
  }

  private solveDragToWorldQuat(worldQuat: THREE.Quaternion) {
    const targetQuat = worldQuatToRobotQuat(worldQuat);
    const ik = inverseKinematics(
      this.dragFixedPosMm,
      targetQuat,
      this.currentJoints,
      this.activeToolData.tframe
    );

    if (ik.ok) {
      if (this.collisionGuardEnabled) {
        const safe = clampJointsToSafeBoundary(
          this.currentJoints,
          ik.joints,
          this.activeToolData.tframe,
          sceneMeta.stationsRobotMm.tableSurfaceZ
        );
        this.currentJoints = [...safe.joints] as JointAngles;
      } else {
        this.currentJoints = [...ik.joints] as JointAngles;
      }
      this.setJoints(this.currentJoints);
      const actualFk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
      this.dragAnchor.position.copy(robotMmToWorld(actualFk.pos));
      this.dragAnchor.quaternion.copy(robotRotToWorldQuat(actualFk.rot));
      this.dragOrientQuat = mat3ToQuat(actualFk.rot);
      this.onArmDraggedCb?.([...this.currentJoints] as JointAngles);
    } else {
      const actualFk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
      this.dragAnchor.quaternion.copy(robotRotToWorldQuat(actualFk.rot));
    }
  }

  private solveDragToWorldPos(worldPos: THREE.Vector3) {
    const rPos = worldToRobotMm(worldPos);
    const minZ = sceneMeta.stationsRobotMm.tableSurfaceZ + 4;
    const clampedPos: Vec3 = {
      x: rPos.x,
      y: rPos.y,
      z: Math.max(minZ, rPos.z),
    };

    const ik = inverseKinematics(
      clampedPos,
      this.dragOrientQuat,
      this.currentJoints,
      this.activeToolData.tframe
    );

    if (ik.ok) {
      if (this.collisionGuardEnabled) {
        const safe = clampJointsToSafeBoundary(
          this.currentJoints,
          ik.joints,
          this.activeToolData.tframe,
          sceneMeta.stationsRobotMm.tableSurfaceZ
        );
        this.currentJoints = [...safe.joints] as JointAngles;
      } else {
        this.currentJoints = [...ik.joints] as JointAngles;
      }
      this.setJoints(this.currentJoints);
      const actualFk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
      this.dragAnchor.position.copy(robotMmToWorld(actualFk.pos));
      this.onArmDraggedCb?.([...this.currentJoints] as JointAngles);
    } else {
      // Keep gizmo anchored to reachable TCP tip
      const actualFk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
      this.dragAnchor.position.copy(robotMmToWorld(actualFk.pos));
    }
  }

  private classifyRobotJoint(obj: THREE.Object3D): number | null {
    let cur: THREE.Object3D | null = obj;
    while (cur) {
      if (cur === this.toolMount || cur === this.j6Pivot) return 5;
      if (cur === this.j5Pivot) return 4;
      if (cur === this.j4Pivot) return 3;
      if (cur === this.j3Pivot) return 2;
      if (cur === this.j2Pivot) return 1;
      if (cur === this.j1Pivot) return 0;
      if (cur === this.robotRoot) return null; // Fixed base bolted to workbench
      cur = cur.parent;
    }
    return null;
  }

  private raycastRobotArm(clientX: number, clientY: number): THREE.Intersection | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return null;
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    this.pickRaycaster.setFromCamera(ndc, this.camera);
    const hits = this.pickRaycaster.intersectObject(this.robotRoot, true);
    return hits.find((h) => h.object.visible && (h.object as THREE.Mesh).isMesh) ?? null;
  }

  private startDirectJointDrag(jointIdx: number, hitWorld: THREE.Vector3, clientX: number, clientY: number) {
    this.robotRoot.updateMatrixWorld(true);
    const spec = JOINT_SPECS[jointIdx];
    const pivot = this.getJointPivot(jointIdx);
    const pivotWorld = new THREE.Vector3();
    pivot.getWorldPosition(pivotWorld);

    const parentQuat = new THREE.Quaternion();
    if (pivot.parent) pivot.parent.getWorldQuaternion(parentQuat);
    const axisWorld = spec.axisVec.clone().applyQuaternion(parentQuat).normalize();

    const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(axisWorld, hitWorld);
    const toHit = hitWorld.clone().sub(pivotWorld);
    const axialOffset = toHit.dot(axisWorld);
    const pivotOnPlane = hitWorld.clone().sub(toHit).addScaledVector(axisWorld, axialOffset);
    const radial = hitWorld.clone().sub(pivotOnPlane);
    const radialLen = radial.length();

    const facingRatio = Math.abs(this.pickRaycaster.ray.direction.dot(axisWorld));
    const useRadial = facingRatio >= 0.25 && radialLen >= 0.018;

    // Build screen-space tangent fallback for edge-on views or grabbing right near the axis centerline
    const rect = this.renderer.domElement.getBoundingClientRect();
    const camDir = new THREE.Vector3();
    this.camera.getWorldDirection(camDir);
    let tangent = axisWorld.clone().cross(radialLen >= 0.015 ? radial : camDir);
    if (tangent.lengthSq() < 1e-6) {
      const camUp = new THREE.Vector3(0, 1, 0).applyQuaternion(this.camera.quaternion);
      tangent = axisWorld.clone().cross(camUp);
    }
    tangent.normalize();

    const p0 = hitWorld.clone().project(this.camera);
    const p1 = hitWorld.clone().addScaledVector(tangent, 0.05).project(this.camera);
    const sx = (p1.x - p0.x) * 0.5 * rect.width;
    const sy = -(p1.y - p0.y) * 0.5 * rect.height;
    const sLen = Math.hypot(sx, sy);
    const screenTangent = sLen > 0.5 ? new THREE.Vector2(sx / sLen, sy / sLen) : new THREE.Vector2(1, 0);
    // Natural arc sensitivity: moving pointer by 0.05m projected distance rotates 0.05 / r radians
    const effectiveR = Math.max(0.055, radialLen);
    const degPerPx = sLen > 2 ? Math.min(1.2, (0.05 / effectiveR) * (180 / Math.PI) / sLen) : 0.45;

    this.jointDragState = {
      jointIdx,
      pivotWorld,
      axisWorld,
      plane,
      pivotOnPlane,
      useRadial,
      prevRadial: radial.normalize(),
      screenTangent,
      degPerPx,
      lastClientX: clientX,
      lastClientY: clientY,
    };
  }

  private bindArmDragEvents() {
    const canvas = this.renderer.domElement;

    canvas.addEventListener('pointerdown', (e) => {
      if (this.pickMode || e.button !== 0) return;
      this.armClickDown = { x: e.clientX, y: e.clientY };

      if (!this.isGizmoDragging && !this.transformControls.axis) {
        const propHit = this.raycastDraggableProp(e.clientX, e.clientY);
        const armHit = this.raycastRobotArm(e.clientX, e.clientY);

        // Prioritize loose sandbox props (workpieces / rack tools) whenever closer than the robot arm
        if (propHit && (!armHit || propHit.distance < armHit.distance - 0.002)) {
          this.armClickDown = null;
          this.startPropDrag(propHit, e.clientX, e.clientY, e.pointerId);
          return;
        }

        // When arm-drag mode is already active and user grabs a link directly (not the gizmo handle):
        // - In 'joint' mode: immediately select THAT link's joint and rotate ONLY its single axis!
        // - In 'translate' / 'rotate' mode: drag the whole arm TCP via IK.
        if (this.armDragEnabled && armHit) {
          this.armDirectDragging = true;
          this.controls.enabled = false;
          if (this.armDragMode === 'joint') {
            const hitJoint = this.classifyRobotJoint(armHit.object);
            const targetJoint = hitJoint ?? this.selectedJointIndex;
            if (targetJoint !== this.selectedJointIndex) {
              this.selectedJointIndex = targetJoint;
              this.configureTransformGizmo();
              this.syncLinkHighlight();
              this.syncDragAnchor();
              this.onArmDragStateCb?.(this.armDragEnabled, this.armDragMode, this.selectedJointIndex);
            }
            this.startDirectJointDrag(targetJoint, armHit.point.clone(), e.clientX, e.clientY);
          } else {
            this.jointDragState = null;
            const fk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
            const tcpWorld = robotMmToWorld(fk.pos);
            this.dragOrientQuat = mat3ToQuat(fk.rot);

            const camDir = new THREE.Vector3();
            this.camera.getWorldDirection(camDir);
            this.armDragPlane.setFromNormalAndCoplanarPoint(camDir.negate(), tcpWorld);

            const planeHit = new THREE.Vector3();
            if (this.pickRaycaster.ray.intersectPlane(this.armDragPlane, planeHit)) {
              this.armDragOffset.copy(tcpWorld).sub(planeHit);
            } else {
              this.armDragOffset.set(0, 0, 0);
            }
          }
          canvas.setPointerCapture(e.pointerId);
        }
      }
    });

    canvas.addEventListener('pointermove', (e) => {
      if (this.pickMode) return;
      if (this.propDragState) {
        this.updatePropDrag(e.clientX, e.clientY);
        return;
      }
      if (this.armDirectDragging) {
        if (this.jointDragState) {
          const jd = this.jointDragState;
          let deltaDeg = 0;
          if (jd.useRadial) {
            const rect = canvas.getBoundingClientRect();
            const ndc = new THREE.Vector2(
              ((e.clientX - rect.left) / rect.width) * 2 - 1,
              -((e.clientY - rect.top) / rect.height) * 2 + 1
            );
            this.pickRaycaster.setFromCamera(ndc, this.camera);
            const planeHit = new THREE.Vector3();
            if (this.pickRaycaster.ray.intersectPlane(jd.plane, planeHit)) {
              const curR = planeHit.sub(jd.pivotOnPlane);
              if (curR.length() > 0.01) {
                curR.normalize();
                const sinTerm = jd.axisWorld.dot(jd.prevRadial.clone().cross(curR));
                const cosTerm = jd.prevRadial.dot(curR);
                const dRad = Math.atan2(sinTerm, cosTerm);
                deltaDeg = dRad * (180 / Math.PI);
                jd.prevRadial.copy(curR);
              }
            }
          } else {
            const dx = e.clientX - jd.lastClientX;
            const dy = e.clientY - jd.lastClientY;
            const proj = dx * jd.screenTangent.x + dy * jd.screenTangent.y;
            deltaDeg = proj * jd.degPerPx;
          }
          jd.lastClientX = e.clientX;
          jd.lastClientY = e.clientY;
          if (Math.abs(deltaDeg) > 1e-4) {
            this.applySingleJointAngle(jd.jointIdx, this.currentJoints[jd.jointIdx] + deltaDeg);
            this.syncDragAnchor();
          }
        } else {
          const rect = canvas.getBoundingClientRect();
          const ndc = new THREE.Vector2(
            ((e.clientX - rect.left) / rect.width) * 2 - 1,
            -((e.clientY - rect.top) / rect.height) * 2 + 1
          );
          this.pickRaycaster.setFromCamera(ndc, this.camera);
          const planeHit = new THREE.Vector3();
          if (this.pickRaycaster.ray.intersectPlane(this.armDragPlane, planeHit)) {
            planeHit.add(this.armDragOffset);
            this.solveDragToWorldPos(planeHit);
          }
        }
        return;
      }

      // Subtle grab cursor hint when hovering over draggable props or robot arm
      if (!this.isGizmoDragging && !this.transformControls.axis) {
        const propHit = this.raycastDraggableProp(e.clientX, e.clientY);
        const armHit = this.raycastRobotArm(e.clientX, e.clientY);
        if (propHit && (!armHit || propHit.distance < armHit.distance - 0.002)) {
          canvas.style.cursor = 'grab';
        } else {
          canvas.style.cursor = armHit ? (this.armDragEnabled ? 'grab' : 'pointer') : '';
        }
      }
    });

    const endDirectDrag = () => {
      if (this.propDragState) {
        this.releasePropDrag();
      }
      if (this.armDirectDragging) {
        this.armDirectDragging = false;
        this.jointDragState = null;
        this.controls.enabled = true;
      }
    };

    // Interactive 3D cabinet HMI & physical buttons check on hover/click
    canvas.addEventListener('pointermove', (e) => {
      if (this.pickMode || this.propDragState || this.armDirectDragging || this.isGizmoDragging) return;
      const hmiHit = this.raycastCabinetHMI(e.clientX, e.clientY);
      if (hmiHit) {
        const rect = this.container.getBoundingClientRect();
        this.hmiHoverTooltip.style.display = 'block';
        this.hmiHoverTooltip.style.left = `${Math.min(rect.width - 200, e.clientX - rect.left + 12)}px`;
        this.hmiHoverTooltip.style.top = `${Math.max(46, e.clientY - rect.top - 12)}px`;
        this.hmiHoverTooltip.innerHTML = `<div class="pick-tt-name">${hmiHit.label}</div>`;
        canvas.style.cursor = 'pointer';
      } else {
        this.hmiHoverTooltip.style.display = 'none';
      }
    });
    canvas.addEventListener('pointerleave', () => {
      this.hmiHoverTooltip.style.display = 'none';
    });

    canvas.addEventListener('pointerup', (e) => {
      if (this.propDragState) {
        this.releasePropDrag();
        this.armClickDown = null;
        return;
      }
      const wasDirectDragging = this.armDirectDragging;
      const clickDown = this.armClickDown;
      endDirectDrag();
      this.armClickDown = null;
      if (this.pickMode || !clickDown || this.isGizmoDragging) {
        return;
      }
      const dx = e.clientX - clickDown.x;
      const dy = e.clientY - clickDown.y;

      // Single click on the 3D Cabinet HMI touchscreen or 4 physical push buttons!
      if (Math.hypot(dx, dy) <= 5 && !this.transformControls.axis) {
        const hmiHit = this.raycastCabinetHMI(e.clientX, e.clientY);
        if (hmiHit) {
          this.handleCabinetHMIClick(hmiHit);
          return;
        }
      }

      // Single click on the robot arm:
      // - When drag mode is OFF: activate drag mode in default 'translate' (平移), remembering clicked joint.
      // - When already in 'joint' (单轴) mode: switch to the clicked joint so only its axis rotates.
      // - When in 'translate' / 'rotate' mode: stay in that mode (silently remember clicked joint).
      if (Math.hypot(dx, dy) <= 5 && !this.transformControls.axis) {
        const hit = this.raycastRobotArm(e.clientX, e.clientY);
        if (hit) {
          const hitJoint = this.classifyRobotJoint(hit.object);
          if (hitJoint !== null) {
            this.selectedJointIndex = hitJoint;
          }
          if (!this.armDragEnabled) {
            this.armDragMode = 'translate';
            this.setArmDragEnabled(true);
          } else if (this.armDragMode === 'joint' && hitJoint !== null) {
            this.selectDragJoint(hitJoint);
          }
        }
      } else if (wasDirectDragging) {
        this.syncDragAnchor();
      }
    });

    canvas.addEventListener('pointercancel', endDirectDrag);
  }

  private raycastFromClient(
    clientX: number,
    clientY: number
  ): { point: THREE.Vector3; partName: string; meshName: string; robotPosMm: [number, number, number] } | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return null;
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    this.pickRaycaster.setFromCamera(ndc, this.camera);

    const targets: THREE.Object3D[] = [
      this.robotRoot,
      this.cylinderCarriageGroup,
      ...Object.values(this.rackToolGroups),
    ];
    if (this.staticGroup) targets.push(this.staticGroup);
    for (const m of this.workpieceMeshes.values()) targets.push(m);

    const hits = this.pickRaycaster.intersectObjects(targets, true);
    const validHit = hits.find((h) => h.object.visible && (h.object as THREE.Mesh).isMesh);
    if (!validHit) return null;

    const rPos = worldToRobotMm(validHit.point);
    const robotPosMm: [number, number, number] = [
      Number(rPos.x.toFixed(1)),
      Number(rPos.y.toFixed(1)),
      Number(rPos.z.toFixed(1)),
    ];
    const partName = this.classifyPickedObject(validHit.object, rPos);
    return {
      point: validHit.point,
      partName,
      meshName: validHit.object.name || validHit.object.parent?.name || 'mesh',
      robotPosMm,
    };
  }

  private classifyPickedObject(obj: THREE.Object3D, rPos: Vec3): string {
    // Check workpieces first
    for (const [id, mesh] of this.workpieceMeshes.entries()) {
      if (obj === mesh) {
        const info = this.workpieceInitMap.get(id);
        return info ? `${info.label} (${id})` : `码垛工件 (${id})`;
      }
    }

    // Check sliding cylinder carriage & tool rack ancestry
    let cur: THREE.Object3D | null = obj;
    while (cur) {
      if (cur === this.rackToolGroups.gripper) return '快换工具架1号位·气动夹爪 (tool_gripper [-304.7, 285.0, 283.6])';
      if (cur === this.rackToolGroups.glue_pen) return '快换工具架2号位·涂胶/TCP描图笔 (tool_pen [-304.7, 385.0, 283.6])';
      if (cur === this.rackToolGroups.suction) return '快换工具架3号位·真空吸盘 (tool_suction [-304.7, 485.0, 283.6])';
      if (cur === this.rackToolGroups.drill) return '前方独立支架·电钻工具 (tool_drill [412.4, -130.0, 241.6])';
      if (cur === this.cylinderCarriageGroup || cur === this.cylinderRodMesh) {
        return '气缸送料滑台 (RKH01-05 · do_cylinder)';
      }
      if (cur === this.toolMount) {
        const visibleTool = Object.entries(this.toolGroups).find(([, g]) => g.visible)?.[0];
        const toolLabels: Record<string, string> = {
          glue_pen: '末端工具 · 涂胶/描图笔 (tool_pen)',
          suction: '末端工具 · 真空吸盘 (tool_suction)',
          gripper: '末端工具 · 气动夹爪 (tool_gripper)',
          drill: '末端工具 · 电钻 (tool_drill)',
          none: 'ABB IRB 120 法兰盘 (tool0)',
        };
        return toolLabels[visibleTool || 'none'] || '末端执行器工具';
      }
      if (cur === this.j6Pivot) return 'ABB IRB 120 第6轴法兰 (J6)';
      if (cur === this.j5Pivot) return 'ABB IRB 120 第5轴手腕 (J5)';
      if (cur === this.j4Pivot) return 'ABB IRB 120 第4轴小臂 (J4)';
      if (cur === this.j3Pivot) return 'ABB IRB 120 第3轴肘部 (J3)';
      if (cur === this.j2Pivot) return 'ABB IRB 120 第2轴大臂 (J2)';
      if (cur === this.j1Pivot) return 'ABB IRB 120 第1轴腰部转台 (J1)';
      if (cur === this.robotRoot) return 'ABB IRB 120 机器人底座 (Base)';
      cur = cur.parent;
    }

    // Classify static workstation modules by proximity to calibrated coordinates
    const [bx, by, bz] = sceneMeta.stationsRobotMm.boardCenter;
    const [nx, ny, nz] = sceneMeta.stationsRobotMm.tcpNeedleTip;
    const [pkx, pky, pkz] = sceneMeta.stationsRobotMm.palletPickPos;
    const [plx, ply, plz] = sceneMeta.stationsRobotMm.palletPlaceOrigin;

    if (Math.hypot(rPos.x - nx, rPos.y - ny, rPos.z - nz) < 55) {
      return 'TCP 标定下针 (RKH01-03-02)';
    }
    if (rPos.x >= -30 && rPos.x <= 60 && rPos.y >= 260 && rPos.y <= 375 && Math.abs(rPos.z - bz) < 80) {
      return '涂胶学习板 · 左侧矩形阵列区 (FOR 练习区)';
    }
    if (
      rPos.x >= -176 &&
      rPos.x <= 75 &&
      rPos.y >= 234 &&
      rPos.y <= 635 &&
      Math.abs(rPos.z - bz) < 40
    ) {
      return '涂胶学习板 (RKH01-03-01)';
    }
    if (rPos.x >= 299 && rPos.x <= 400 && rPos.y >= 239 && rPos.y <= 340 && rPos.z >= 25 && rPos.z <= 85) {
      return '五色形状取料盘 (5种形状 · 吸盘取料区)';
    }
    if (rPos.x >= 231 && rPos.x <= 467 && rPos.y >= 355 && rPos.y <= 468 && rPos.z >= 55 && rPos.z <= 125) {
      return '五色形状分类盘 (5色×5形状倾斜托盘)';
    }
    if (rPos.x >= 130 && rPos.x <= 540 && rPos.y >= 240 && rPos.y <= 680) {
      return '气缸送料与分拣单元 (RKH01-05)';
    }
    if (Math.hypot(rPos.x - pkx, rPos.y - pky) < 90 && Math.abs(rPos.z - pkz) < 110) {
      return '码垛取料滑道 (RKH01-04-07)';
    }
    if (Math.hypot(rPos.x - plx, rPos.y - ply) < 120 && Math.abs(rPos.z - plz) < 110) {
      return '码垛台 (RKH01-04-03)';
    }
    return 'MK-RKH01 工作站台面/机架';
  }

  private captureAnnotatedScreenshot(
    screenX: number,
    screenY: number,
    partName: string,
    robotPosMm?: [number, number, number]
  ): string {
    // Force a fresh WebGL frame immediately before drawing onto 2D canvas
    this.renderer.render(this.scene, this.camera);
    const src = this.renderer.domElement;
    const maxW = 960;
    const scale = Math.min(1, maxW / Math.max(1, src.width));
    const outW = Math.max(1, Math.round(src.width * scale));
    const outH = Math.max(1, Math.round(src.height * scale));

    const canvas = document.createElement('canvas');
    canvas.width = outW;
    canvas.height = outH;
    const ctx = canvas.getContext('2d')!;
    ctx.drawImage(src, 0, 0, outW, outH);

    // Map CSS pixel click coordinates to output canvas coordinates
    const rect = src.getBoundingClientRect();
    const px = (screenX / Math.max(1, rect.width)) * outW;
    const py = (screenY / Math.max(1, rect.height)) * outH;

    // Draw high-contrast target reticle
    ctx.save();
    ctx.beginPath();
    ctx.arc(px, py, 16, 0, Math.PI * 2);
    ctx.strokeStyle = '#f43f5e';
    ctx.lineWidth = 3;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(px, py, 4, 0, Math.PI * 2);
    ctx.fillStyle = '#f43f5e';
    ctx.fill();

    // Draw crosshair ticks
    ctx.strokeStyle = '#fda4af';
    ctx.lineWidth = 1.5;
    for (const [dx1, dy1, dx2, dy2] of [
      [-24, 0, -10, 0],
      [10, 0, 24, 0],
      [0, -24, 0, -10],
      [0, 10, 0, 24],
    ]) {
      ctx.beginPath();
      ctx.moveTo(px + dx1, py + dy1);
      ctx.lineTo(px + dx2, py + dy2);
      ctx.stroke();
    }

    // Draw compact callout pill
    const label = robotPosMm
      ? `${partName}  [${robotPosMm.map((n) => n.toFixed(0)).join(', ')}]`
      : partName;
    ctx.font = '600 13px -apple-system, BlinkMacSystemFont, "PingFang SC", sans-serif';
    const textW = ctx.measureText(label).width;
    const boxW = textW + 18;
    const boxH = 26;
    const boxX = Math.max(8, Math.min(outW - boxW - 8, px + 22));
    const boxY = Math.max(8, Math.min(outH - boxH - 8, py - 32));

    ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
    ctx.strokeStyle = '#f43f5e';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(boxX, boxY, boxW, boxH, 6);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#f8fafc';
    ctx.fillText(label, boxX + 9, boxY + 17);
    ctx.restore();

    return canvas.toDataURL('image/jpeg', 0.86);
  }

  public setCollisionGuardEnabled(enabled: boolean) {
    this.collisionGuardEnabled = enabled;
  }

  public setBackgroundTheme(bgMode: SceneBgMode, isDark: boolean) {
    const effective =
      bgMode === 'auto' ? (isDark ? 'studio-dark' : 'studio-light') : bgMode;

    const palette: Record<
      Exclude<SceneBgMode, 'auto'>,
      { bg: string; fogDensity: number; floor: string; grid1: string; grid2: string; hemiSky: string; hemiGround: string; hemiInt: number; exposure: number }
    > = {
      'studio-light': {
        bg: '#eef3f9',
        fogDensity: 0.055,
        floor: '#e2e8f0',
        grid1: '#94a3b8',
        grid2: '#cbd5e1',
        hemiSky: '#ffffff',
        hemiGround: '#cbd5e1',
        hemiInt: 1.38,
        exposure: 1.08,
      },
      'soft-gray': {
        bg: '#e5e7eb',
        fogDensity: 0.05,
        floor: '#d1d5db',
        grid1: '#9ca3af',
        grid2: '#cbd5e1',
        hemiSky: '#f8fafc',
        hemiGround: '#9ca3af',
        hemiInt: 1.3,
        exposure: 1.05,
      },
      'pure-white': {
        bg: '#f8fafc',
        fogDensity: 0.04,
        floor: '#f1f5f9',
        grid1: '#cbd5e1',
        grid2: '#e2e8f0',
        hemiSky: '#ffffff',
        hemiGround: '#e2e8f0',
        hemiInt: 1.45,
        exposure: 1.1,
      },
      'studio-dark': {
        bg: '#0c121e',
        fogDensity: 0.11,
        floor: '#0f172a',
        grid1: '#334155',
        grid2: '#1e293b',
        hemiSky: '#dbeafe',
        hemiGround: '#1e293b',
        hemiInt: 1.15,
        exposure: 1.15,
      },
    };

    const p = palette[effective];
    this.scene.background = new THREE.Color(p.bg);
    this.scene.fog = new THREE.FogExp2(p.bg, p.fogDensity);
    this.floorMat.color.set(p.floor);
    this.hemiLight.color.set(p.hemiSky);
    this.hemiLight.groundColor.set(p.hemiGround);
    this.hemiLight.intensity = p.hemiInt;
    this.renderer.toneMappingExposure = p.exposure;

    // Rebuild grid with matching contrast colors
    this.scene.remove(this.gridHelper);
    this.gridHelper.geometry.dispose();
    this.gridHelper = new THREE.GridHelper(6, 30, p.grid1, p.grid2);
    this.gridHelper.position.y = 0.001;
    this.scene.add(this.gridHelper);
  }

  public raycastClientPoint(clientX: number, clientY: number) {
    const hit = this.raycastFromClient(clientX, clientY);
    if (!hit) return null;
    return {
      partName: hit.partName,
      meshName: hit.meshName,
      robotPosMm: hit.robotPosMm,
    };
  }

  public captureBaseFrame(targetCanvas: HTMLCanvasElement, maxW = 960) {
    this.renderer.render(this.scene, this.camera);
    const src = this.renderer.domElement;
    const scale = Math.min(1, maxW / Math.max(1, src.width));
    targetCanvas.width = Math.max(1, Math.round(src.width * scale));
    targetCanvas.height = Math.max(1, Math.round(src.height * scale));
    const ctx = targetCanvas.getContext('2d')!;
    ctx.drawImage(src, 0, 0, targetCanvas.width, targetCanvas.height);
  }

  public setLabelsVisible(visible: boolean) {
    this.labelOverlay.style.display = visible ? 'block' : 'none';
  }

  public async loadWorkstation(onProgress?: (pct: number) => void): Promise<void> {
    const loader = new GLTFLoader();
    return new Promise((resolve, reject) => {
      loader.load(
        workstationUrl,
        (gltf) => {
          const root = gltf.scene;
          const staticGroup = new THREE.Group();
          staticGroup.name = 'WorkstationStatic';

          // Collect child meshes first (mutating parent during traversal is unsafe)
          const objects: THREE.Object3D[] = [];
          root.traverse((obj) => {
            if ((obj as THREE.Mesh).isMesh) {
              objects.push(obj);
            }
          });

          // Exact negative offsets to align each ABB IRB 120 link mesh to its joint pivot!
          const linkConfig: Record<string, { pivot: THREE.Group; offset: [number, number, number] }> = {
            robot_base: { pivot: this.robotRoot, offset: [0, 0, 0] },
            robot_link1: { pivot: this.j1Pivot, offset: [0, 0, 0] },
            robot_link2: { pivot: this.j2Pivot, offset: [0, 0, -0.29] },
            robot_link3: { pivot: this.j3Pivot, offset: [0, 0, -0.56] },
            robot_link4: { pivot: this.j4Pivot, offset: [0, 0, -0.63] },
            robot_link5: { pivot: this.j5Pivot, offset: [-0.302, 0, -0.63] },
            robot_link6: { pivot: this.j6Pivot, offset: [-0.374, 0, -0.63] },
          };

          // Ensure world matrices are computed before re-parenting (quantize() stores pos/scale on mesh nodes!)
          root.updateMatrixWorld(true);

          for (const obj of objects) {
            const mesh = obj as THREE.Mesh;
            mesh.castShadow = true;
            mesh.receiveShadow = true;

            const name = mesh.name || mesh.parent?.name || '';
            const prefix = name.split('__')[0];

            // Capture exact node transform relative to GLB root (critical for KHR_mesh_quantization!)
            const worldMat = mesh.matrixWorld.clone();

            if (prefix === 'robot_link6' && /__(100_83_8|100_91_50|100_100_0)$/.test(name)) {
              mesh.visible = false;
            }
            if (linkConfig[prefix]) {
              const { pivot, offset } = linkConfig[prefix];
              const holder = new THREE.Group();
              holder.position.set(offset[0], offset[1], offset[2]);
              // Preserve the exact quantized node position/rotation/scale!
              mesh.matrixAutoUpdate = true;
              worldMat.decompose(mesh.position, mesh.quaternion, mesh.scale);
              holder.add(mesh);
              pivot.add(holder);
              const linkMatch = /^robot_link([1-6])$/.exec(prefix);
              if (linkMatch) {
                this.linkMeshes[Number(linkMatch[1]) - 1].push(mesh);
              }
            } else {
              this.splitStaticAndCylinderMesh(mesh, worldMat, staticGroup);
            }
          }

          this.toolMount.add(this.buildCouplerHalf('master'));
          this.staticGroup = staticGroup;
          this.scene.add(staticGroup);
          // Immediately swap from fallback toy mesh to the newly extracted 1:1 REAL CAD tool mesh!
          this.setActiveTool(this.activeToolData.toolType);
          onProgress?.(100);
          resolve();
        },
        (evt) => {
          if (evt.total > 0) {
            onProgress?.(Math.min(99, Math.round((evt.loaded / evt.total) * 100)));
          }
        },
        (err) => reject(err)
      );
    });
  }

  /**
   * Split triangles belonging to the pneumatic cylinder's sliding magazine rack out of static GLB meshes
   * so the real CAD rack smoothly slides along the linear rail, while excluding the static gray H-block
   * meshes (which are replaced by 6 independently pickable 3D extruded H-blocks).
   */
  private splitStaticAndCylinderMesh(
    mesh: THREE.Mesh,
    worldMat: THREE.Matrix4,
    staticGroup: THREE.Group
  ) {
    const geom = mesh.geometry as THREE.BufferGeometry;
    const posAttr = geom.getAttribute('position');
    if (!posAttr) {
      mesh.matrixAutoUpdate = true;
      worldMat.decompose(mesh.position, mesh.quaternion, mesh.scale);
      staticGroup.add(mesh);
      return;
    }

    // Fast AABB check in world space: skip splitting if mesh doesn't intersect cylinder rack or tool rack regions
    geom.computeBoundingBox();
    const worldBox = geom.boundingBox!.clone().applyMatrix4(worldMat);
    const rackRegion = new THREE.Box3(
      new THREE.Vector3(0.625, 0.742, 0.032),
      new THREE.Vector3(0.810, 0.905, 0.465)
    );
    const backToolRackRegion = new THREE.Box3(
      new THREE.Vector3(0.375, 0.770, -0.535),
      new THREE.Vector3(0.790, 0.980, -0.325)
    );
    const frontToolStandRegion = new THREE.Box3(
      new THREE.Vector3(-0.055, 0.730, 0.200),
      new THREE.Vector3(0.070, 0.945, 0.365)
    );
    const hmiButtonsRegion = new THREE.Box3(
      new THREE.Vector3(-0.460, 0.760, 0.460),
      new THREE.Vector3(-0.405, 0.955, 0.555)
    );
    const chuteStaticBlocksRegion = new THREE.Box3(
      new THREE.Vector3(-0.350, 0.810, -0.068),
      new THREE.Vector3(-0.090, 0.990, -0.030)
    );
    const clampArmRegion = new THREE.Box3(
      new THREE.Vector3(-0.166, 0.884, 0.260),
      new THREE.Vector3(-0.144, 0.962, 0.312)
    );
    const trayBRegion = new THREE.Box3(
      new THREE.Vector3(0.495, 0.790, 0.136),
      new THREE.Vector3(0.602, 0.840, 0.324)
    );
    const cabinetBrandRegion = new THREE.Box3(
      new THREE.Vector3(-0.17, 0.55, 0.6002),
      new THREE.Vector3(0.84, 0.645, 0.605)
    );
    const meshFullName = mesh.name || mesh.parent?.name || '';
    const isChuteBakedBlockMesh =
      meshFullName.includes('100_0_8') || meshFullName.includes('100_100_0');
    const isClampArmMesh = meshFullName.includes('50_50_50');
    const isTrayBMesh = meshFullName.includes('75_75_75');
    const isCabinetBrandMesh =
      meshFullName === 'workstation_static__8_8_8' ||
      meshFullName === 'workstation_static__100_0_0';
    const isHmiBtnMesh =
      meshFullName.includes('100_0_0') ||
      meshFullName.includes('50_50_0') ||
      meshFullName.includes('0_100_0');
    if (
      !worldBox.intersectsBox(rackRegion) &&
      !worldBox.intersectsBox(backToolRackRegion) &&
      !worldBox.intersectsBox(frontToolStandRegion) &&
      !(isHmiBtnMesh && worldBox.intersectsBox(hmiButtonsRegion)) &&
      !(isClampArmMesh && worldBox.intersectsBox(clampArmRegion)) &&
      !(isTrayBMesh && worldBox.intersectsBox(trayBRegion)) &&
      !(isCabinetBrandMesh && worldBox.intersectsBox(cabinetBrandRegion)) &&
      !(isChuteBakedBlockMesh && worldBox.intersectsBox(chuteStaticBlocksRegion))
    ) {
      mesh.matrixAutoUpdate = true;
      worldMat.decompose(mesh.position, mesh.quaternion, mesh.scale);
      staticGroup.add(mesh);
      return;
    }

    const indexAttr = geom.getIndex();
    const triCount = indexAttr ? indexAttr.count / 3 : posAttr.count / 3;
    const staticIndices: number[] = [];
    const carriageIndices: number[] = [];
    const clampArmIndices: number[] = [];
    const hmiBtnIndices: Record<'estop' | 'stop' | 'reset' | 'start', number[]> = {
      estop: [],
      stop: [],
      reset: [],
      start: [],
    };
    const rackToolIndices: Record<Exclude<ToolData['toolType'], 'none'>, number[]> = {
      gripper: [],
      suction: [],
      glue_pen: [],
      drill: [],
    };

    const v0 = new THREE.Vector3();
    const v1 = new THREE.Vector3();
    const v2 = new THREE.Vector3();

    // Remove the 25 baked raised CAD blocks on tilted Tray B so only the real empty recessed pockets remain
    const isBakedTrayBBlock = (
      a: THREE.Vector3,
      b: THREE.Vector3,
      c: THREE.Vector3,
      cx: number,
      cy: number,
      cz: number
    ) => {
      if (!isTrayBMesh) return false;
      if (cx < 0.495 || cx > 0.602 || cz < 0.136 || cz > 0.324 || cy < 0.79 || cy > 0.84) return false;
      const diffMm = (p: THREE.Vector3) =>
        (p.y - (0.168495 * p.x + 0.000205 * p.z + 0.717653)) * 1000;
      const d0 = diffMm(a);
      const d1 = diffMm(b);
      const d2 = diffMm(c);
      if (Math.max(d0, d1, d2) > -1.92) return true;
      if (Math.min(d0, d1, d2) > -3.6) {
        // Remove the underside flat cap of each baked block sitting inside the empty pocket (~-3.1 mm)
        const ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
        const wx = c.x - a.x, wy = c.y - a.y, wz = c.z - a.z;
        const nx = uy * wz - uz * wy;
        const ny = uz * wx - ux * wz;
        const nz = ux * wy - uy * wx;
        const len = Math.hypot(nx, ny, nz);
        if (len > 1e-12 && ny / len < -0.5) return true;
      }
      return false;
    };

    // Remove the engraved "MOKE 宁波摩科机器人" logo & rounded frame recessed into the front-right edge of the glue learning board
    let strippedGlueBoardLogo = false;
    const isGlueBoardLogo = (
      a: THREE.Vector3,
      b: THREE.Vector3,
      c: THREE.Vector3,
      minY: number,
      maxY: number
    ) => {
      if (!isShelfPlateMesh) return false;
      if (minY < 0.8465 || maxY > 0.8486) return false;
      const minX = Math.min(a.x, b.x, c.x);
      const maxX = Math.max(a.x, b.x, c.x);
      const minZ = Math.min(a.z, b.z, c.z);
      const maxZ = Math.max(a.z, b.z, c.z);
      return minX >= 0.653 && maxX <= 0.756 && minZ >= -0.0695 && maxZ <= -0.0515;
    };

    // Remove the "MOKE 摩科" logo (dark text in __8_8_8 + orange swirl O in __100_0_0)
    // and "工业机器人操作与运维工作站" text (__8_8_8) mounted on the flat cabinet fascia plate
    // (workstation_static__33_33_41 at z = 0.6000..0.6006, left completely intact).
    const isCabinetBrand = (cx: number, cy: number, cz: number) =>
      isCabinetBrandMesh &&
      cx >= -0.17 && cx <= 0.84 &&
      cy >= 0.55 && cy <= 0.645 &&
      cz > 0.6003;

    const isStaticHBlock = (cx: number, cy: number, cz: number) =>
      cx >= 0.695 && cx <= 0.743 && cy >= 0.8848 && cz >= 0.088 && cz <= 0.373;

    // Remove static red/yellow CAD workpieces baked inside the left inclined chute (replaced by dynamic workpieces)
    const isStaticChuteBlock = (cx: number, cy: number, cz: number) =>
      isChuteBakedBlockMesh &&
      cx >= -0.350 &&
      cx <= -0.090 &&
      cy >= 0.810 &&
      cy <= 0.990 &&
      cz >= -0.068 &&
      cz <= -0.030;

    // Remove archived unused 4th slot bracket + ALL jagged diagonal hanging plate residue below the shelf
    // while keeping the white shelf plate (75_75_75, Y 0.9160..0.9289) and right support pillar (X >= 0.780) 100% intact!
    const isArchivedRackSlot4 = (cx: number, cy: number, cz: number, minY: number, maxY: number) => {
      if (cz < -0.530 || cz > -0.348 || cy < 0.775 || cy > 0.972) return false;
      // Archived 4th tool coupler/collar above the shelf
      if (cx >= 0.678 && cx <= 0.778 && (isShelfPlateMesh ? maxY > 0.9296 : maxY >= 0.9158)) {
        return true;
      }
      // Entire diagonal hanging plate & brackets below the shelf (clean gap before right pillar at X >= 0.780!)
      if (cx >= 0.665 && cx <= 0.778 && maxY < 0.9160 && minY >= 0.775) {
        return true;
      }
      return false;
    };

    const isSlidingCarriage = (cx: number, cy: number, cz: number, spanX: number, spanY: number, spanZ: number) => {
      // Guard against tearing large static table/rail/frame triangles whose centroids fall in carriage boxes
      if (spanX > 0.16 || spanY > 0.18 || spanZ > 0.34) return false;
      // 1. Upper sliding rack deck (T-row, H-row tray, circular row)
      if (cx >= 0.635 && cx <= 0.805 && cy >= 0.822 && cz >= 0.055 && cz <= 0.405) return true;
      // 2. Front leg, limit flag & linear rail slider block
      if (cx >= 0.665 && cx <= 0.805 && cy >= 0.750 && cz >= 0.362 && cz <= 0.460) return true;
      // 3. Back leg & pneumatic cylinder eye-bolt clevis
      if (cx >= 0.645 && cx <= 0.805 && cy >= 0.746 && cz >= 0.038 && cz <= 0.095) return true;
      return false;
    };

    // Match detachable hanging tools on the yellow quick-change tool rack
    // Exact CAD shelf plate thickness: bottom Y_w = 0.9164, top Y_w = 0.9290
    const isShelfPlateMesh = meshFullName.includes('75_75_75');
    const isCouplerColorMesh = /__(100_83_8|100_91_50|100_100_0)/.test(meshFullName);
    const backSlots: Array<{ key: Exclude<ToolData['toolType'], 'none'>; x: number; couplerOnly?: boolean }> = [
      { key: 'gripper', x: 0.4245 },                        // 1号位: RKH01-02-03 气动夹爪
      { key: 'glue_pen', x: 0.5245 },                       // 2号位: RKH01-02-02 涂胶/TCP描图笔
      { key: 'suction', x: 0.6245, couplerOnly: true },     // 3号位: 保留真实黄色快换盘 + 自定义建模真空吸盘（移除旧橙色焊枪）
    ];
    const matchRackTool = (
      cx: number,
      cy: number,
      cz: number,
      minY: number,
      maxY: number
    ): Exclude<ToolData['toolType'], 'none'> | '__skip__' | null => {
      if (cz >= -0.460 && cz <= -0.330 && cy >= 0.775 && cy <= 0.980) {
        for (const sl of backSlots) {
          if (sl.couplerOnly) {
            if (Math.abs(cx - sl.x) <= 0.042) {
              // Discard the old curved orange welder body below the shelf plate
              if (cy < 0.9158) return '__skip__';
              if (isShelfPlateMesh) {
                if (maxY > 0.9290) return sl.key;
              } else if (cy >= 0.9294 || (Math.abs(cx - sl.x) <= 0.028 && cz >= -0.470 && cz <= -0.330)) {
                return sl.key;
              }
            }
            continue;
          }
          if (isShelfPlateMesh) {
            // Preserve the ENTIRE white shelf plate AND both locating holes intact (Y_w 0.9164..0.9287)!
            // Only extract tool flange rings strictly above (maxY > 0.9290) or tool shafts/bodies below (minY < 0.9158).
            if (Math.abs(cx - sl.x) <= 0.042 && (maxY > 0.9290 || minY < 0.9158)) {
              return sl.key;
            }
          } else {
            const outsideShelfBand = cy >= 0.9294 || cy <= 0.9158;
            if (outsideShelfBand) {
              if (Math.abs(cx - sl.x) <= 0.042) return sl.key;
            } else if (Math.abs(cx - sl.x) <= 0.028 && cz >= -0.470 && cz <= -0.330) {
              // Inside shelf plate thickness band: extract detachable tool shaft/collar/locating pins
              return sl.key;
            }
          }
        }
      }
      // Front-center independent quick-change tool stand: strip ALL rough CAD drill & yellow coupler scraps
      // (replaced cleanly by procedural buildCouplerHalf('slave') + high-detail buildCustomDrillAssembly!)
      const dxDrill = cx - 0.0095;
      const rDrill = Math.hypot(dxDrill, cz - 0.2929);
      const isDrillHardwareMesh = /__(0_8_0|33_33_33|33_41_41|41_33_33)$/.test(meshFullName);
      if (isCouplerColorMesh && Math.abs(dxDrill) <= 0.052 && cz >= 0.228 && cz <= 0.345 && cy >= 0.880 && cy <= 0.942) {
        return '__skip__';
      }
      if (isDrillHardwareMesh && Math.abs(dxDrill) <= 0.044 && cz >= 0.230 && cz <= 0.326 && cy >= 0.876 && cy <= 0.935) {
        return '__skip__';
      }
      if (Math.abs(dxDrill) <= 0.044 && cz >= 0.232 && cz <= 0.340 && cy >= 0.8868 && cy <= 0.940) {
        return '__skip__';
      }
      // Remove rough chopped CAD drill motor body + chuck + bit below the stand top plate
      if (Math.abs(dxDrill) <= 0.025 && cz >= 0.205 && cz <= 0.348 && cy >= 0.736 && cy < 0.8868) {
        if (isShelfPlateMesh && cy >= 0.866 && cy <= 0.8868 && rDrill > 0.021) {
          return null; // Keep the silver stand top plate 100% intact!
        }
        return '__skip__';
      }
      return null;
    };

    for (let t = 0; t < triCount; t++) {
      const i0 = indexAttr ? indexAttr.getX(t * 3) : t * 3;
      const i1 = indexAttr ? indexAttr.getX(t * 3 + 1) : t * 3 + 1;
      const i2 = indexAttr ? indexAttr.getX(t * 3 + 2) : t * 3 + 2;

      v0.fromBufferAttribute(posAttr, i0).applyMatrix4(worldMat);
      v1.fromBufferAttribute(posAttr, i1).applyMatrix4(worldMat);
      v2.fromBufferAttribute(posAttr, i2).applyMatrix4(worldMat);

      const cx = (v0.x + v1.x + v2.x) / 3;
      const cy = (v0.y + v1.y + v2.y) / 3;
      const cz = (v0.z + v1.z + v2.z) / 3;
      const minY = Math.min(v0.y, v1.y, v2.y);
      const maxY = Math.max(v0.y, v1.y, v2.y);
      const spanX = Math.max(v0.x, v1.x, v2.x) - Math.min(v0.x, v1.x, v2.x);
      const spanZ = Math.max(v0.z, v1.z, v2.z) - Math.min(v0.z, v1.z, v2.z);

      if (isGlueBoardLogo(v0, v1, v2, minY, maxY)) {
        strippedGlueBoardLogo = true;
        continue;
      }
      if (isCabinetBrand(cx, cy, cz)) {
        // Embossed brand on the cabinet front panel — drop it, the flat panel underneath stays.
        continue;
      }
      if (
        isStaticHBlock(cx, cy, cz) ||
        isStaticChuteBlock(cx, cy, cz) ||
        isArchivedRackSlot4(cx, cy, cz, minY, maxY) ||
        isBakedTrayBBlock(v0, v1, v2, cx, cy, cz)
      ) {
        // Omitted from static meshes so dynamic workpieces / empty archived slot stay clean without clipping
        continue;
      }
      // Never steal huge structural frame triangles whose centroid happens to fall near the rack
      const rackTool =
        spanX < 0.14 && maxY - minY < 0.25 && spanZ < 0.14
          ? matchRackTool(cx, cy, cz, minY, maxY)
          : null;
      if (rackTool === '__skip__') {
        continue;
      }
      if (rackTool && isCouplerColorMesh && (cy >= 0.9158 || (rackTool === 'drill' && cy >= 0.8875 && cy <= 0.939))) {
        continue; // procedurally re-modelled slave coupler replaces the faceted CAD one
      }
      const isToggleClampArm =
        isClampArmMesh &&
        cx >= -0.165 &&
        cx <= -0.145 &&
        cz >= 0.262 &&
        cz <= 0.3085 &&
        cy >= 0.885 &&
        cy <= 0.960;
      if (isToggleClampArm) {
        clampArmIndices.push(i0, i1, i2);
      } else if (
        isHmiBtnMesh &&
        cx >= -0.456 &&
        cx <= -0.410 &&
        cz >= 0.465 &&
        cz <= 0.548 &&
        cy >= 0.766 &&
        cy <= 0.950
      ) {
        if (meshFullName.includes('100_0_0')) {
          if (cy > 0.902) hmiBtnIndices.estop.push(i0, i1, i2);
          else hmiBtnIndices.stop.push(i0, i1, i2);
        } else if (meshFullName.includes('50_50_0')) {
          hmiBtnIndices.reset.push(i0, i1, i2);
        } else if (meshFullName.includes('0_100_0')) {
          hmiBtnIndices.start.push(i0, i1, i2);
        }
      } else if (rackTool) {
        rackToolIndices[rackTool].push(i0, i1, i2);
      } else if (isSlidingCarriage(cx, cy, cz, spanX, maxY - minY, spanZ)) {
        carriageIndices.push(i0, i1, i2);
      } else {
        staticIndices.push(i0, i1, i2);
      }
    }

    const anyExtracted =
      carriageIndices.length > 0 ||
      clampArmIndices.length > 0 ||
      Object.values(hmiBtnIndices).some((arr) => arr.length > 0) ||
      Object.values(rackToolIndices).some((arr) => arr.length > 0) ||
      staticIndices.length !== triCount * 3;

    if (!anyExtracted) {
      mesh.matrixAutoUpdate = true;
      worldMat.decompose(mesh.position, mesh.quaternion, mesh.scale);
      staticGroup.add(mesh);
      return;
    }

    const buildPartMesh = (indices: number[], suffix: string): THREE.Mesh | null => {
      if (indices.length === 0) return null;
      const partGeom = geom.clone();
      partGeom.setIndex(indices);
      const partMesh = new THREE.Mesh(partGeom, mesh.material);
      partMesh.name = `${mesh.name}${suffix}`;
      partMesh.castShadow = true;
      partMesh.receiveShadow = true;
      partMesh.matrixAutoUpdate = true;
      worldMat.decompose(partMesh.position, partMesh.quaternion, partMesh.scale);
      return partMesh;
    };

    const sMesh = buildPartMesh(staticIndices, '');
    if (sMesh) staticGroup.add(sMesh);

    if (strippedGlueBoardLogo) {
      const patchMat = (mesh.material as THREE.Material).clone();
      patchMat.polygonOffset = true;
      patchMat.polygonOffsetFactor = -1;
      patchMat.polygonOffsetUnits = -1;
      const logoPatch = new THREE.Mesh(new THREE.PlaneGeometry(0.103, 0.018), patchMat);
      logoPatch.name = 'glue_board_logo_patch';
      logoPatch.rotation.x = -Math.PI / 2;
      logoPatch.position.set(0.7045, 0.848525, -0.0605);
      logoPatch.castShadow = false;
      logoPatch.receiveShadow = true;
      staticGroup.add(logoPatch);
    }

    const cMesh = buildPartMesh(carriageIndices, '__carriage');
    if (cMesh) this.cylinderCarriageGroup.add(cMesh);

    const clampMesh = buildPartMesh(clampArmIndices, '__clampArm');
    if (clampMesh) {
      // Shift by negative hinge pin position so clampArmPivot rotates around exact pin axis (-0.1550, 0.9204, 0.2745)
      clampMesh.position.x += 0.1550;
      clampMesh.position.y -= 0.9204;
      clampMesh.position.z -= 0.2745;
      this.clampArmPivot.add(clampMesh);
    }

    for (const bk of ['estop', 'stop', 'reset', 'start'] as const) {
      const bm = buildPartMesh(hmiBtnIndices[bk], `__hmiBtn_${bk}`);
      if (bm) {
        const pv = this.hmiButtonPivots[bk];
        bm.position.x -= pv.x;
        bm.position.y -= pv.y;
        bm.position.z -= pv.z;
        this.hmiButtons[bk].add(bm);
      }
    }

    const slotMeta: Record<
      Exclude<ToolData['toolType'], 'none'>,
      { x: number; y: number; z: number; isFront: boolean }
    > = {
      gripper: { x: 0.4245, y: 0.9634, z: -0.4242, isFront: false },
      glue_pen: { x: 0.5245, y: 0.9634, z: -0.4242, isFront: false },
      suction: { x: 0.6245, y: 0.9634, z: -0.4242, isFront: false },
      drill: { x: 0.0095, y: 0.9214, z: 0.2929, isFront: true },
    };

    const ensureCadToolGroup = (key: Exclude<ToolData['toolType'], 'none'>): THREE.Group => {
      if (!this.cadToolGroups[key]) {
        const grp = new THREE.Group();
        grp.name = `CADMounted_${key}`;
        grp.visible = false;
        // Exact rigid transform from rack world space -> toolMount local space
        // 0.0340m = exact bottom face of master quick-change coupler cream ring (ZERO gap seam!)
        const sm = slotMeta[key];
        const m = new THREE.Matrix4();
        if (sm.isFront) {
          // x_t = -(z_w - sz), y_t = +(x_w - sx), z_t = -(y_w - sy) + 0.0340
          m.set(
            0, 0, -1, sm.z,
            1, 0, 0, -sm.x,
            0, -1, 0, sm.y + 0.0340,
            0, 0, 0, 1
          );
        } else {
          // x_t = +(z_w - sz), y_t = -(x_w - sx), z_t = -(y_w - sy) + 0.0340
          m.set(
            0, 0, 1, -sm.z,
            -1, 0, 0, sm.x,
            0, -1, 0, sm.y + 0.0340,
            0, 0, 0, 1
          );
        }
        grp.matrixAutoUpdate = false;
        grp.matrix.copy(m);
        this.toolMount.add(grp);
        {
          const inv = m.clone().invert();
          for (const parent of [grp, this.rackToolGroups[key]]) {
            const sl = this.buildCouplerHalf('slave');
            sl.matrixAutoUpdate = false;
            sl.matrix.copy(inv);
            parent.add(sl);
          }
        }

        // Attach subtle glowing I/O indicator beads right at the real CAD tool tips
        if (key === 'glue_pen') {
          const glow = new THREE.Mesh(new THREE.SphereGeometry(0.0032, 14, 14), this.glueGlowMat);
          glow.position.set(0.52449, 0.78851, -0.42429);
          grp.add(glow);
        } else if (key === 'drill') {
          // High-detail procedural industrial electric drill / servo spindle (exact bit tip Y=0.7443, Z=0.3340 -> TCP [-41.1, 0, 211.1] mm!)
          const mountedDrill = this.buildCustomDrillAssembly(sm.x, sm.z, true);
          grp.add(mountedDrill);
          const rackDrill = this.buildCustomDrillAssembly(sm.x, sm.z, false);
          this.rackToolGroups.drill.add(rackDrill);
        } else if (key === 'suction') {
          // Custom-modeled industrial bellows vacuum suction cup assembly (Slot 3: bottom tip Y=0.8220 -> exact TCP z=178.1 mm!)
          grp.add(this.buildCustomSuctionAssembly(sm.x, sm.z, true));
          this.rackToolGroups.suction.add(this.buildCustomSuctionAssembly(sm.x, sm.z, false));
        }

        if (key === 'gripper') {
          this.cadGripperJawL = new THREE.Group();
          this.cadGripperJawR = new THREE.Group();
          grp.add(this.cadGripperJawL, this.cadGripperJawR);
        }

        this.cadToolGroups[key] = grp;
      }
      return this.cadToolGroups[key]!;
    };

    for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
      const idxs = rackToolIndices[key];
      if (idxs.length === 0) continue;

      const rMesh = buildPartMesh(idxs, `__rack_${key}`);
      if (rMesh) this.rackToolGroups[key].add(rMesh);

      // Clone the EXACT 1:1 CAD tool meshes onto the robot flange (keep gripper mesh intact — NEVER slice solid connected jaws!)
      const cadGrp = ensureCadToolGroup(key);
      const mMesh = buildPartMesh(idxs, `__cad_${key}`);
      if (mMesh) cadGrp.add(mMesh);
    }
    // Drill uses 100% crisp procedural geometry (zero sliced CAD scraps!), so ensure it exists once loaded
    if (isTrayBMesh && !this.cadToolGroups.drill) {
      ensureCadToolGroup('drill');
    }
  }

  /**
   * Procedurally modelled ISO-style quick-change coupler half in tool0 frame (axis = +Z_tool, mating plane z = 0.034).
   * master: robot side (z -0.005 .. 0.034), slave: tool side (z 0.034 .. 0.0634). Smooth, clean geometry replaces the faceted CAD scan.
   */
  private buildCouplerHalf(kind: 'master' | 'slave'): THREE.Group {
    const g = new THREE.Group();
    g.name = `Coupler_${kind}`;
    const yellow = new THREE.MeshStandardMaterial({ color: '#f5c518', metalness: 0.25, roughness: 0.38 });
    const steel = new THREE.MeshStandardMaterial({ color: '#d5dae0', metalness: 0.85, roughness: 0.28 });
    const dark = new THREE.MeshStandardMaterial({ color: '#1f2630', metalness: 0.3, roughness: 0.5 });
    const cyl = (r: number, z0: number, z1: number, mat: THREE.Material, seg = 64) => {
      const geo = new THREE.CylinderGeometry(r, r, z1 - z0, seg);
      geo.rotateX(Math.PI / 2);
      const m = new THREE.Mesh(geo, mat);
      m.position.z = (z0 + z1) / 2;
      m.castShadow = m.receiveShadow = true;
      g.add(m);
      return m;
    };
    const [yz0, yz1, cz0, cz1] = kind === 'master' ? [0.0145, 0.034, -0.005, 0.0145] : [0.034, 0.0525, 0.0525, 0.0634];
    cyl(0.0236, yz0, yz1, yellow);
    cyl(0.0240, cz0, cz1, steel);
    // locating / bolt heads around the yellow band
    for (let i = 0; i < 8; i++) {
      const a = (i / 8) * Math.PI * 2 + Math.PI / 8;
      const bolt = cyl(0.0016, yz0 + 0.0065, yz1 - 0.0065, dark, 20);
      bolt.scale.set(1, 1, 1);
      bolt.position.x = Math.cos(a) * 0.0233;
      bolt.position.y = Math.sin(a) * 0.0233;
      (bolt.geometry as THREE.BufferGeometry).scale(1, 1, 1);
      bolt.geometry.rotateX(0);
    }
    // yellow I/O signal block on +X_tool side with dark 12-pin connector face
    const [bz0, bz1] = kind === 'master' ? [0.0125, 0.034] : [0.034, 0.0555];
    const blk = new THREE.Mesh(new THREE.BoxGeometry(0.0375, 0.033, bz1 - bz0), yellow);
    blk.position.set(0.0355, 0, (bz0 + bz1) / 2);
    blk.castShadow = blk.receiveShadow = true;
    g.add(blk);
    const pad = new THREE.Mesh(new THREE.BoxGeometry(0.0006, 0.018, 0.011), dark);
    pad.position.set(0.0355 + 0.01875, 0, (bz0 + bz1) / 2);
    g.add(pad);
    return g;
  }

  /**
   * Build a compact, realistic industrial mini bellows vacuum suction cup assembly (Ø10.4 mm sealing lip,
   * fits cleanly inside the small five-color shape blocks including Ø11.2 mm purple circle!)
   * Anchored beneath Slot 3's yellow quick-change coupler down to Y=0.8193 (exact TCP z=178.1 mm with 0.0340 coupler mate).
   */
  private buildCustomSuctionAssembly(cx: number, cz: number, withLiveLed: boolean): THREE.Group {
    const grp = new THREE.Group();
    grp.name = withLiveLed ? 'CustomSuction_Mounted' : 'CustomSuction_Rack';
    grp.position.set(cx, 0, cz);

    const aluMat = new THREE.MeshStandardMaterial({ color: '#cbd5e1', metalness: 0.78, roughness: 0.28 });
    const slateMat = new THREE.MeshStandardMaterial({ color: '#334155', metalness: 0.48, roughness: 0.42 });
    const chromeMat = new THREE.MeshStandardMaterial({ color: '#e2e8f0', metalness: 0.9, roughness: 0.16 });
    const brassMat = new THREE.MeshStandardMaterial({ color: '#d97706', metalness: 0.75, roughness: 0.3 });
    const tubeMat = new THREE.MeshStandardMaterial({ color: '#0284c7', roughness: 0.35, metalness: 0.1 });
    const cupMat = withLiveLed
      ? new THREE.MeshStandardMaterial({
          color: '#38bdf8',
          emissive: '#000000',
          roughness: 0.38,
          metalness: 0.05,
          side: THREE.DoubleSide,
        })
      : new THREE.MeshStandardMaterial({
          color: '#38bdf8',
          roughness: 0.42,
          metalness: 0.05,
          side: THREE.DoubleSide,
        });
    if (withLiveLed) {
      // Reuse live suctionGlowMat on the cup so do_suction lights up the cup & LED together
      this.suctionGlowMat.side = THREE.DoubleSide;
    }

    // 1. Machined mounting stem & flange (bridges coupler bottom Y=0.9386 -> shelf Y=0.9164 -> manifold Y=0.899)
    const upperCollar = new THREE.Mesh(new THREE.CylinderGeometry(0.0145, 0.0145, 0.022, 24), slateMat);
    upperCollar.position.y = 0.9276;
    upperCollar.castShadow = true;
    grp.add(upperCollar);

    const flange = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.0145, 0.007, 24), aluMat);
    flange.position.y = 0.9130;
    flange.castShadow = true;
    grp.add(flange);

    const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.0085, 0.0085, 0.014, 20), aluMat);
    neck.position.y = 0.9035;
    grp.add(neck);

    // 2. Sleek compact vacuum generator manifold block (Y=0.876..0.897)
    const block = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.021, 0.022), slateMat);
    block.position.y = 0.8865;
    block.castShadow = true;
    block.receiveShadow = true;
    grp.add(block);

    const band = new THREE.Mesh(new THREE.BoxGeometry(0.023, 0.0035, 0.023), aluMat);
    band.position.y = 0.892;
    grp.add(band);

    // Side pneumatic push-in elbow fitting + blue air tube stub
    const fitting = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.0085, 14), brassMat);
    fitting.rotation.x = Math.PI / 2;
    fitting.position.set(0, 0.885, 0.0155);
    grp.add(fitting);
    const tubeRing = new THREE.Mesh(new THREE.CylinderGeometry(0.0044, 0.0044, 0.003, 14), tubeMat);
    tubeRing.rotation.x = Math.PI / 2;
    tubeRing.position.set(0, 0.885, 0.020);
    grp.add(tubeRing);
    const tubeUp = new THREE.Mesh(new THREE.CylinderGeometry(0.0028, 0.0028, 0.018, 12), tubeMat);
    tubeUp.position.set(0, 0.894, 0.020);
    grp.add(tubeUp);

    // Side vacuum indicator LED bead
    const led = new THREE.Mesh(
      new THREE.SphereGeometry(0.0024, 12, 12),
      withLiveLed
        ? this.suctionGlowMat
        : new THREE.MeshStandardMaterial({ color: '#0ea5e9', roughness: 0.3 })
    );
    led.position.set(0, 0.885, -0.0115);
    grp.add(led);

    // 3. Long slim spring-loaded chrome plunger shaft + brass hex locking nut (Y=0.838..0.876)
    const nut = new THREE.Mesh(new THREE.CylinderGeometry(0.0072, 0.0072, 0.005, 6), brassMat);
    nut.position.y = 0.8735;
    grp.add(nut);

    const plunger = new THREE.Mesh(new THREE.CylinderGeometry(0.0036, 0.0036, 0.032, 16), chromeMat);
    plunger.position.y = 0.8555;
    plunger.castShadow = true;
    grp.add(plunger);

    const cupCollar = new THREE.Mesh(new THREE.CylinderGeometry(0.0052, 0.0048, 0.0045, 18), aluMat);
    cupCollar.position.y = 0.8390;
    grp.add(cupCollar);

    // 4. Mini smooth 2-pleat silicone bellows vacuum suction cup (Ø10.4 mm lip, Y=0.838 down to Y=0.8193!)
    // Proper bottom-to-top CCW outer profile so normals always point cleanly OUTWARD (zero inside-out shading!)
    const profile = [
      new THREE.Vector2(0.0022, 0.0012), // inner lip edge
      new THREE.Vector2(0.0044, 0.0000), // flat bottom sealing contact
      new THREE.Vector2(0.0052, 0.0004), // outer lip rim (Ø10.4 mm -> fits Ø11.2 mm purple circle!)
      new THREE.Vector2(0.0049, 0.0022), // lower skirt
      new THREE.Vector2(0.0064, 0.0046), // pleat 1 crest (rounded)
      new THREE.Vector2(0.0066, 0.0054),
      new THREE.Vector2(0.0044, 0.0076), // pleat 1 valley
      new THREE.Vector2(0.0044, 0.0086),
      new THREE.Vector2(0.0060, 0.0108), // pleat 2 crest
      new THREE.Vector2(0.0060, 0.0116),
      new THREE.Vector2(0.0041, 0.0138), // pleat 2 valley
      new THREE.Vector2(0.0042, 0.0178), // top stem
      new THREE.Vector2(0.0048, 0.0185), // collar seat
    ];
    const bellowsGeo = new THREE.LatheGeometry(profile, 32);
    bellowsGeo.computeVertexNormals();
    const bellows = new THREE.Mesh(bellowsGeo, withLiveLed ? this.suctionGlowMat : cupMat);
    bellows.position.y = 0.8193;
    bellows.castShadow = true;
    bellows.receiveShadow = true;
    grp.add(bellows);

    return grp;
  }

  /**
   * Build a high-detail procedural industrial electric drill / servo spindle assembly for the front stand (tool_drill).
   * Eliminates jagged CAD scraps & clipping while matching the exact coupler mate (Y=0.8965) and bit tip TCP (Y=0.7443, Z=0.3340 -> [-41.1, 0, 211.1] mm).
   */
  private buildCustomDrillAssembly(cx: number, cz: number, withLiveLed: boolean): THREE.Group {
    const grp = new THREE.Group();
    grp.name = withLiveLed ? 'CustomDrill_Mounted' : 'CustomDrill_Rack';
    grp.position.set(cx, 0, cz);

    const aluMat = new THREE.MeshStandardMaterial({ color: '#cbd5e1', metalness: 0.82, roughness: 0.26 });
    const housingMat = new THREE.MeshStandardMaterial({ color: '#334155', metalness: 0.52, roughness: 0.36 });
    const darkMat = new THREE.MeshStandardMaterial({ color: '#1e293b', metalness: 0.45, roughness: 0.48 });
    const steelMat = new THREE.MeshStandardMaterial({ color: '#e2e8f0', metalness: 0.92, roughness: 0.16 });
    const bitMat = new THREE.MeshStandardMaterial({ color: '#94a3b8', metalness: 0.9, roughness: 0.22 });
    const accentMat = new THREE.MeshStandardMaterial({ color: '#0284c7', metalness: 0.3, roughness: 0.4 });

    // 1. Machined coupler base flange & vertical collar seated cleanly in the U-slot (Y=0.8784..0.8965)
    const topFlange = new THREE.Mesh(new THREE.CylinderGeometry(0.0225, 0.0225, 0.0085, 32), darkMat);
    topFlange.position.y = 0.8923;
    topFlange.castShadow = topFlange.receiveShadow = true;
    grp.add(topFlange);

    for (let i = 0; i < 4; i++) {
      const a = (i / 4) * Math.PI * 2 + Math.PI / 4;
      const bolt = new THREE.Mesh(new THREE.CylinderGeometry(0.0022, 0.0022, 0.004, 12), steelMat);
      bolt.position.set(Math.cos(a) * 0.017, 0.887, Math.sin(a) * 0.017);
      grp.add(bolt);
    }

    const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.015, 0.022, 24), aluMat);
    neck.position.y = 0.877;
    neck.castShadow = true;
    grp.add(neck);

    // 2. Angled spindle yoke & motor axis from yoke pivot (0, 0.858, -0.029) straight to bit tip (0, 0.7443, +0.0411)
    const pStart = new THREE.Vector3(0, 0.858, -0.029);
    const pTip = new THREE.Vector3(0, 0.7443, 0.0411);
    const axis = pTip.clone().sub(pStart);
    const totalLen = axis.length();
    const axisDir = axis.clone().normalize();

    const spindle = new THREE.Group();
    spindle.position.copy(pStart);
    spindle.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), axisDir);
    grp.add(spindle);

    // Mounting saddle block connecting vertical neck to angled motor body
    const saddle = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.018, 0.034), darkMat);
    saddle.position.set(0, 0.864, -0.012);
    saddle.rotation.x = -0.35;
    saddle.castShadow = true;
    grp.add(saddle);

    // Rear cooling end-cap (above pStart along -axis)
    const cap = new THREE.Mesh(new THREE.CylinderGeometry(0.0195, 0.0225, 0.018, 28), darkMat);
    cap.position.y = 0.014;
    cap.castShadow = true;
    spindle.add(cap);

    // Finned brushless servo motor body
    const body = new THREE.Mesh(new THREE.CylinderGeometry(0.0225, 0.0225, 0.052, 32), housingMat);
    body.position.y = -0.020;
    body.castShadow = body.receiveShadow = true;
    spindle.add(body);

    for (let f = 0; f < 4; f++) {
      const fin = new THREE.Mesh(new THREE.CylinderGeometry(0.0242, 0.0242, 0.0028, 32), aluMat);
      fin.position.y = -0.006 - f * 0.009;
      spindle.add(fin);
    }

    // Accent status band & live LED ring
    const ring = new THREE.Mesh(
      new THREE.CylinderGeometry(0.0232, 0.0232, 0.005, 32),
      withLiveLed ? this.drillGlowMat : accentMat
    );
    ring.position.y = -0.044;
    spindle.add(ring);

    // Tapered machined gearbox nose
    const nose = new THREE.Mesh(new THREE.CylinderGeometry(0.0205, 0.0125, 0.018, 28), aluMat);
    nose.position.y = -0.056;
    nose.castShadow = true;
    spindle.add(nose);

    // Rotating chuck + twist drill bit assembly
    const spinner = new THREE.Group();
    spinner.position.y = -0.065;
    spindle.add(spinner);

    const chuckBase = new THREE.Mesh(new THREE.CylinderGeometry(0.0128, 0.0128, 0.016, 20), darkMat);
    chuckBase.position.y = -0.008;
    chuckBase.castShadow = true;
    spinner.add(chuckBase);

    for (let k = 0; k < 12; k++) {
      const a = (k / 12) * Math.PI * 2;
      const rib = new THREE.Mesh(new THREE.BoxGeometry(0.0018, 0.012, 0.0018), steelMat);
      rib.position.set(Math.cos(a) * 0.0129, -0.008, Math.sin(a) * 0.0129);
      rib.rotation.y = -a;
      spinner.add(rib);
    }

    const chuckCone = new THREE.Mesh(new THREE.CylinderGeometry(0.0115, 0.0062, 0.014, 24), steelMat);
    chuckCone.position.y = -0.023;
    spinner.add(chuckCone);

    // Remaining distance straight to exact TCP tip (pTip = -totalLen)
    const bitStart = -0.095;
    const bitLen = Math.max(0.024, totalLen - 0.095);
    const bitShank = new THREE.Mesh(new THREE.CylinderGeometry(0.0028, 0.0028, bitLen * 0.72, 16), bitMat);
    bitShank.position.y = -0.030 - bitLen * 0.36;
    bitShank.castShadow = true;
    spinner.add(bitShank);

    const bitTip = new THREE.Mesh(new THREE.ConeGeometry(0.0028, bitLen * 0.28, 16), steelMat);
    bitTip.rotation.x = Math.PI;
    bitTip.position.y = bitStart + 0.065 - bitLen * 0.86;
    spinner.add(bitTip);

    // Subtle glowing tip bead right at the exact TCP drill point
    if (withLiveLed) {
      const glow = new THREE.Mesh(new THREE.SphereGeometry(0.003, 12, 12), this.drillGlowMat);
      glow.position.y = -(totalLen - 0.065);
      spinner.add(glow);
      this.drillSpinnerGroups.push(spinner);
    }

    return grp;
  }

  private initCabinetHMI() {
    // Anchor all 4 physical buttons at their exact CAD centers for realistic linear press & E-Stop twist-reset
    for (const bk of ['estop', 'stop', 'reset', 'start'] as const) {
      const grp = this.hmiButtons[bk];
      grp.name = `CabinetButton_${bk}`;
      grp.position.copy(this.hmiButtonPivots[bk]);
      this.scene.add(grp);
    }

    // Subtle glowing status halo around the E-Stop mushroom collar
    this.hmiEStopHaloMat = new THREE.MeshBasicMaterial({
      color: '#10b981',
      transparent: true,
      opacity: 0.45,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const halo = new THREE.Mesh(new THREE.RingGeometry(0.0205, 0.0255, 32), this.hmiEStopHaloMat);
    halo.position.copy(this.hmiButtonPivots.estop).addScaledVector(this.hmiPanelNormal, -0.004);
    halo.rotation.x = -0.3644;
    this.scene.add(halo);

    // Live interactive CanvasTexture touchscreen mounted flush (+1.2 mm) on the 3D cabinet glass opening
    this.hmiCanvas = document.createElement('canvas');
    this.hmiCanvas.width = 640;
    this.hmiCanvas.height = 528;
    this.hmiCtx = this.hmiCanvas.getContext('2d')!;
    this.hmiTexture = new THREE.CanvasTexture(this.hmiCanvas);
    this.hmiTexture.colorSpace = THREE.SRGBColorSpace;
    this.hmiTexture.anisotropy = 4;

    const screenGeo = new THREE.PlaneGeometry(0.2205, 0.1825);
    const screenMat = new THREE.MeshBasicMaterial({
      map: this.hmiTexture,
      toneMapped: false,
    });
    this.hmiScreenMesh = new THREE.Mesh(screenGeo, screenMat);
    this.hmiScreenMesh.name = 'CabinetHMI_Screen';
    this.hmiScreenMesh.position.set(-0.6009, 0.85425, 0.50253).addScaledVector(this.hmiPanelNormal, 0.0012);
    this.hmiScreenMesh.rotation.x = -0.3644;
    this.scene.add(this.hmiScreenMesh);

    this.drawCabinetHMICanvas();
  }

  public setCabinetHMICallback(cb: (action: string, payload?: string) => void) {
    this.onHMIActionCb = cb;
  }

  public syncCabinetHMIState(patch: Partial<typeof this.hmiState>) {
    if (patch.joints) {
      this.hmiState.joints = [...patch.joints] as JointAngles;
      const tool = this.activeToolData;
      const fk = forwardKinematics(this.hmiState.joints, tool.tframe);
      this.hmiState.tcpPos = { ...fk.pos };
    }
    if (patch.io) this.hmiState.io = { ...patch.io };
    if (patch.eStop !== undefined) {
      const wasTriggered = this.hmiState.eStop;
      this.hmiState.eStop = patch.eStop;
      this.hmiBtnTargetDepth.estop = patch.eStop ? 0.0095 : 0;
      if (wasTriggered && !patch.eStop) {
        this.hmiEStopResetAnimMs = performance.now();
      }
    }
    if (patch.motorsOn !== undefined) this.hmiState.motorsOn = patch.motorsOn;
    if (patch.mode !== undefined) this.hmiState.mode = patch.mode;
    if (patch.playing !== undefined) this.hmiState.playing = patch.playing;
    if (patch.toolName !== undefined) this.hmiState.toolName = patch.toolName;
    if (patch.statusText !== undefined) this.hmiState.statusText = patch.statusText;
    if (patch.execLine !== undefined) this.hmiState.execLine = patch.execLine;
    this.hmiDirty = true;
  }

  private drawCabinetHMICanvas() {
    const ctx = this.hmiCtx;
    const W = this.hmiCanvas.width;
    const H = this.hmiCanvas.height;
    const st = this.hmiState;
    this.hmiHitZones = [];

    // Classic ABB IRC5 FlexPendant Windows-CE industrial slate theme
    ctx.fillStyle = '#dde5ee';
    ctx.fillRect(0, 0, W, H);

    // Top ABB status bar
    ctx.fillStyle = '#1e3a5f';
    ctx.fillRect(0, 0, W, 56);
    ctx.fillStyle = '#dc2626';
    ctx.fillRect(14, 12, 68, 32);
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 20px sans-serif';
    ctx.fillText('ABB', 28, 35);

    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 17px sans-serif';
    ctx.fillText('IRC5 · IRB 120', 96, 34);

    // Status pills on top bar
    const pill = (x: number, w: number, text: string, bg: string, fg = '#fff') => {
      ctx.fillStyle = bg;
      ctx.beginPath();
      ctx.roundRect(x, 12, w, 32, 6);
      ctx.fill();
      ctx.fillStyle = fg;
      ctx.font = 'bold 14px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(text, x + w / 2, 33);
      ctx.textAlign = 'left';
    };

    const motorLabel = st.eStop ? '急停 E-STOP' : st.motorsOn ? '电机 ON' : '电机 OFF';
    const motorColor = st.eStop ? '#dc2626' : st.motorsOn ? '#16a34a' : '#64748b';
    pill(304, 118, motorLabel, motorColor);
    this.hmiHitZones.push({ u0: 304 / W, v0: 1 - 44 / H, u1: 422 / W, v1: 1 - 12 / H, action: 'toggle-motors' });

    pill(432, 74, st.mode === 'manual' ? '手动' : '自动', '#0284c7');
    this.hmiHitZones.push({ u0: 432 / W, v0: 1 - 44 / H, u1: 506 / W, v1: 1 - 12 / H, action: 'toggle-mode' });

    pill(516, 110, st.toolName.replace('tool_', ''), '#334155');

    // Page tabs
    const tab = (x: number, w: number, label: string, active: boolean, page: 'status' | 'io') => {
      ctx.fillStyle = active ? '#ffffff' : '#cbd5e1';
      ctx.fillRect(x, 60, w, 38);
      if (active) {
        ctx.fillStyle = '#0284c7';
        ctx.fillRect(x, 94, w, 4);
      }
      ctx.fillStyle = active ? '#0f172a' : '#475569';
      ctx.font = 'bold 15px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(label, x + w / 2, 84);
      ctx.textAlign = 'left';
      this.hmiHitZones.push({ u0: x / W, v0: 1 - 98 / H, u1: (x + w) / W, v1: 1 - 60 / H, action: `page-${page}` });
    };
    tab(14, 146, '运行与坐标', this.hmiPage === 'status', 'status');
    tab(166, 128, '输入输出 I/O', this.hmiPage === 'io', 'io');

    // Popout full pendant button
    ctx.fillStyle = '#0f172a';
    ctx.beginPath();
    ctx.roundRect(458, 63, 168, 32, 6);
    ctx.fill();
    ctx.fillStyle = '#38bdf8';
    ctx.font = 'bold 14px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('打开悬浮示教器 ↗', 542, 84);
    ctx.textAlign = 'left';
    this.hmiHitZones.push({ u0: 458 / W, v0: 1 - 95 / H, u1: 626 / W, v1: 1 - 63 / H, action: 'open-pendant' });

    // Body white panel
    ctx.fillStyle = '#ffffff';
    ctx.beginPath();
    ctx.roundRect(14, 108, W - 28, 300, 8);
    ctx.fill();

    if (this.hmiPage === 'status') {
      // TCP readouts
      const tcpVals = [
        ['X', st.tcpPos.x.toFixed(1)],
        ['Y', st.tcpPos.y.toFixed(1)],
        ['Z', st.tcpPos.z.toFixed(1)],
      ];
      tcpVals.forEach(([lbl, val], i) => {
        const bx = 30 + i * 196;
        ctx.fillStyle = '#f1f5f9';
        ctx.beginPath();
        ctx.roundRect(bx, 124, 184, 62, 6);
        ctx.fill();
        ctx.fillStyle = '#64748b';
        ctx.font = 'bold 15px sans-serif';
        ctx.fillText(lbl, bx + 14, 152);
        ctx.fillStyle = '#0f172a';
        ctx.font = 'bold 28px monospace';
        ctx.fillText(val, bx + 42, 166);
      });

      // Joint angle bars
      const limits = IRB120_PARAMS.limits;
      for (let i = 0; i < 6; i++) {
        const col = i < 3 ? 0 : 1;
        const row = i % 3;
        const x = 32 + col * 292;
        const y = 212 + row * 46;
        ctx.fillStyle = '#334155';
        ctx.font = 'bold 16px sans-serif';
        ctx.fillText(`J${i + 1}`, x, y + 18);

        ctx.fillStyle = '#e2e8f0';
        ctx.fillRect(x + 36, y + 6, 170, 14);
        const [mn, mx] = limits[i];
        const frac = Math.max(0, Math.min(1, (st.joints[i] - mn) / (mx - mn)));
        ctx.fillStyle = '#0284c7';
        ctx.fillRect(x + 36, y + 6, 170 * frac, 14);

        ctx.fillStyle = '#0f172a';
        ctx.font = 'bold 15px monospace';
        ctx.fillText(`${st.joints[i].toFixed(1)}°`, x + 216, y + 18);
      }

      // Status message box
      ctx.fillStyle = st.eStop ? '#fee2e2' : '#f0f9ff';
      ctx.beginPath();
      ctx.roundRect(30, 356, W - 60, 38, 6);
      ctx.fill();
      ctx.fillStyle = st.eStop ? '#991b1b' : '#0369a1';
      ctx.font = 'bold 14px sans-serif';
      const msg = st.statusText.length > 34 ? `${st.statusText.slice(0, 34)}…` : st.statusText;
      ctx.fillText(`行 ${st.execLine} · ${msg}`, 44, 380);
    } else {
      // Quick I/O toggle grid directly on the 3D cabinet touchscreen!
      const sigs: Array<[keyof IOState, string]> = [
        ['do_glue', '涂胶 do_glue'],
        ['do_suction', '吸盘 do_suction'],
        ['do_gripper', '夹爪 do_gripper'],
        ['do_cylinder', '气缸 do_cylinder'],
        ['do_drill', '电钻 do_drill'],
        ['do_clamp', '夹紧 do_clamp'],
        ['do_tool_lock', '快换锁 do_tool_lock'],
      ];
      sigs.forEach(([key, label], idx) => {
        const col = idx % 2;
        const row = Math.floor(idx / 2);
        const bx = 30 + col * 292;
        const by = 124 + row * 68;
        const on = Boolean(st.io[key]);
        ctx.fillStyle = on ? '#dcfce7' : '#f1f5f9';
        ctx.strokeStyle = on ? '#16a34a' : '#cbd5e1';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.roundRect(bx, by, 276, 54, 8);
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = on ? '#16a34a' : '#94a3b8';
        ctx.beginPath();
        ctx.arc(bx + 24, by + 27, 9, 0, Math.PI * 2);
        ctx.fill();

        ctx.fillStyle = '#0f172a';
        ctx.font = 'bold 15px sans-serif';
        ctx.fillText(label, bx + 44, by + 32);

        ctx.fillStyle = on ? '#15803d' : '#64748b';
        ctx.font = 'bold 15px monospace';
        ctx.fillText(on ? 'ON' : 'OFF', bx + 226, by + 32);

        this.hmiHitZones.push({
          u0: bx / W,
          v0: 1 - (by + 54) / H,
          u1: (bx + 276) / W,
          v1: 1 - by / H,
          action: 'io-toggle',
          payload: String(key),
        });
      });
    }

    // Bottom Quick Action Strip (Start / Pause / Stop / PP->Main)
    const btns: Array<[string, string, string]> = [
      ['start', st.playing ? '运行中' : '▶ 启动', '#16a34a'],
      ['pause', '❚❚ 暂停', '#d97706'],
      ['stop', '■ 停止', '#dc2626'],
      ['reset', '↺ 复位/Main', '#0284c7'],
    ];
    btns.forEach(([act, label, bg], i) => {
      const bx = 14 + i * 155;
      const by = 424;
      ctx.fillStyle = bg;
      ctx.beginPath();
      ctx.roundRect(bx, by, 146, 52, 8);
      ctx.fill();
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 18px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(label, bx + 73, by + 33);
      ctx.textAlign = 'left';
      this.hmiHitZones.push({
        u0: bx / W,
        v0: 1 - (by + 52) / H,
        u1: (bx + 146) / W,
        v1: 1 - by / H,
        action: act,
      });
    });

    // Bottom bar caption
    ctx.fillStyle = '#334155';
    ctx.font = '13px sans-serif';
    ctx.fillText('点击屏幕按钮或右侧 4 个实体按钮可直接操控工作站 · 急停支持按下锁定与旋转复位', 16, 506);

    this.hmiTexture.needsUpdate = true;
    this.hmiDirty = false;
    this.hmiLastDrawMs = performance.now();
  }

  private raycastCabinetHMI(
    clientX: number,
    clientY: number
  ): { kind: 'button'; button: 'estop' | 'stop' | 'reset' | 'start'; label: string } | { kind: 'screen'; uv: THREE.Vector2; label: string } | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return null;
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    this.pickRaycaster.setFromCamera(ndc, this.camera);

    const targets: THREE.Object3D[] = [
      this.hmiButtons.estop,
      this.hmiButtons.stop,
      this.hmiButtons.reset,
      this.hmiButtons.start,
      this.hmiScreenMesh,
    ];
    const hits = this.pickRaycaster.intersectObjects(targets, true);
    const valid = hits.find((h) => h.object.visible && (h.object as THREE.Mesh).isMesh);
    if (!valid) return null;

    if (valid.object === this.hmiScreenMesh && valid.uv) {
      return { kind: 'screen', uv: valid.uv.clone(), label: '柜面示教器触控屏（点击按钮交互）' };
    }
    let cur: THREE.Object3D | null = valid.object;
    while (cur) {
      if (cur === this.hmiButtons.estop) {
        return {
          kind: 'button',
          button: 'estop',
          label: this.hmiState.eStop ? '红色急停按钮（点击旋转复位）' : '红色急停按钮（点击按下急停）',
        };
      }
      if (cur === this.hmiButtons.stop) return { kind: 'button', button: 'stop', label: '停止按钮 (STOP)' };
      if (cur === this.hmiButtons.reset) return { kind: 'button', button: 'reset', label: '复位按钮 (RESET)' };
      if (cur === this.hmiButtons.start) return { kind: 'button', button: 'start', label: '启动按钮 (START)' };
      cur = cur.parent;
    }
    return null;
  }

  private handleCabinetHMIClick(
    hit: { kind: 'button'; button: 'estop' | 'stop' | 'reset' | 'start'; label: string } | { kind: 'screen'; uv: THREE.Vector2; label: string }
  ) {
    const now = performance.now();
    if (hit.kind === 'button') {
      if (hit.button === 'estop') {
        const nextEStop = !this.hmiState.eStop;
        this.hmiState.eStop = nextEStop;
        this.hmiBtnTargetDepth.estop = nextEStop ? 0.0095 : 0;
        if (!nextEStop) {
          this.hmiEStopResetAnimMs = now;
        }
        this.hmiDirty = true;
        this.onHMIActionCb?.('estop-toggle', nextEStop ? '1' : '0');
      } else {
        this.hmiBtnTargetDepth[hit.button] = 0.0055;
        this.hmiBtnReleaseAt[hit.button] = now + 180;
        this.onHMIActionCb?.(hit.button);
      }
      return;
    }

    // Screen UV hit-testing
    const { x: u, y: v } = hit.uv;
    for (const z of this.hmiHitZones) {
      if (u >= z.u0 && u <= z.u1 && v >= z.v0 && v <= z.v1) {
        if (z.action === 'page-status') {
          this.hmiPage = 'status';
          this.hmiDirty = true;
        } else if (z.action === 'page-io') {
          this.hmiPage = 'io';
          this.hmiDirty = true;
        } else {
          this.onHMIActionCb?.(z.action, z.payload);
        }
        return;
      }
    }
    // Clicking blank screen space gently opens/focuses the floating FlexPendant
    this.onHMIActionCb?.('open-pendant');
  }

  private createHBlockGeometry(): THREE.BufferGeometry {
    // 1:1 H-shaped (工字形) workpiece: 30mm x 30mm footprint, 12mm height, centered at origin
    const w = 0.015; // half-width (30mm total)
    const h = 0.015; // half-length (30mm total)
    const flange = 0.0075; // 7.5mm top/bottom bar thickness
    const web = 0.0055; // half-width of center web (11mm wide)

    const shape = new THREE.Shape();
    shape.moveTo(-w, -h);
    shape.lineTo(w, -h);
    shape.lineTo(w, -h + flange);
    shape.lineTo(web, -h + flange);
    shape.lineTo(web, h - flange);
    shape.lineTo(w, h - flange);
    shape.lineTo(w, h);
    shape.lineTo(-w, h);
    shape.lineTo(-w, h - flange);
    shape.lineTo(-web, h - flange);
    shape.lineTo(-web, -h + flange);
    shape.lineTo(-w, -h + flange);
    shape.closePath();

    const geo = new THREE.ExtrudeGeometry(shape, {
      depth: 0.011,
      bevelEnabled: true,
      bevelThickness: 0.0008,
      bevelSize: 0.0008,
      bevelSegments: 2,
    });
    // Lay flat on XZ plane (Y up) and center vertically
    geo.rotateX(-Math.PI / 2);
    geo.translate(0, -0.0055, 0);
    geo.computeVertexNormals();
    return geo;
  }

  private createShapeGeometry(
    shape: Extract<WorkpieceInit['shape'], `shape_${string}`>,
    height = 0.008,
    variant: 'trayA' | 'trayB' = 'trayA'
  ): THREE.BufferGeometry {
    const bevel = height > 0.004;
    if (shape === 'shape_circle') {
      return new THREE.CylinderGeometry(0.0056, 0.0056, height, 28);
    }
    if (shape === 'shape_rect_wide') {
      // Tray A RectTop (blue): 16.6mm X x 8.6mm Z; Tray B Row2: 8.2mm X x 15.6mm Z
      return variant === 'trayB'
        ? new THREE.BoxGeometry(0.0082, height, 0.0156)
        : new THREE.BoxGeometry(0.0164, height, 0.0086);
    }
    if (shape === 'shape_square') {
      return new THREE.BoxGeometry(0.0192, height, 0.0196);
    }
    if (shape === 'shape_rect_tall') {
      return new THREE.BoxGeometry(0.0098, height, 0.0196);
    }
    // shape_triangle: pointing toward +X_w (base ~12.4mm along Z, height ~10.2mm along X)
    const tri = new THREE.Shape();
    tri.moveTo(-0.0048, -0.0062);
    tri.lineTo(0.0054, 0);
    tri.lineTo(-0.0048, 0.0062);
    tri.closePath();
    const geo = new THREE.ExtrudeGeometry(tri, {
      depth: bevel ? height - 0.001 : height,
      bevelEnabled: bevel,
      bevelThickness: bevel ? 0.0005 : 0,
      bevelSize: bevel ? 0.0004 : 0,
      bevelSegments: bevel ? 1 : 0,
    });
    geo.rotateX(-Math.PI / 2);
    geo.translate(0, -(bevel ? height - 0.001 : height) / 2, 0);
    geo.computeVertexNormals();
    return geo;
  }

  private createShapeOutlinePoints(
    shape: Extract<WorkpieceInit['shape'], `shape_${string}`>,
    variant: 'trayA' | 'trayB' = 'trayB'
  ): THREE.Vector3[] {
    if (shape === 'shape_circle') {
      const r = 0.0061;
      const segs = 28;
      const pts: THREE.Vector3[] = [];
      for (let i = 0; i < segs; i++) {
        const a = (i / segs) * Math.PI * 2;
        pts.push(new THREE.Vector3(Math.cos(a) * r, 0, Math.sin(a) * r));
      }
      return pts;
    }
    if (shape === 'shape_rect_wide') {
      const hx = variant === 'trayB' ? 0.0046 : 0.0087;
      const hz = variant === 'trayB' ? 0.0083 : 0.0048;
      return [
        new THREE.Vector3(-hx, 0, -hz),
        new THREE.Vector3(hx, 0, -hz),
        new THREE.Vector3(hx, 0, hz),
        new THREE.Vector3(-hx, 0, hz),
      ];
    }
    if (shape === 'shape_square') {
      const hx = 0.0101;
      const hz = 0.0103;
      return [
        new THREE.Vector3(-hx, 0, -hz),
        new THREE.Vector3(hx, 0, -hz),
        new THREE.Vector3(hx, 0, hz),
        new THREE.Vector3(-hx, 0, hz),
      ];
    }
    if (shape === 'shape_rect_tall') {
      const hx = 0.0054;
      const hz = 0.0103;
      return [
        new THREE.Vector3(-hx, 0, -hz),
        new THREE.Vector3(hx, 0, -hz),
        new THREE.Vector3(hx, 0, hz),
        new THREE.Vector3(-hx, 0, hz),
      ];
    }
    // shape_triangle (matching createShapeGeometry after rotateX(-PI/2): local y -> -z)
    return [
      new THREE.Vector3(-0.0052, 0, 0.0067),
      new THREE.Vector3(0.0060, 0, 0),
      new THREE.Vector3(-0.0052, 0, -0.0067),
    ];
  }

  /**
   * Add 5 vivid color-coded shape pocket liners on Tray A (source stack) and
   * 5 color-coded columns x 5 shapes = 25 clean EMPTY recessed sorting slots on Tray B (exact 9.564° top plane).
   */
  private initTrayColorOverlays() {
    const group = new THREE.Group();
    group.name = 'TrayColorOverlays';

    // Exact 5 colors aligned 1-to-1 between Tray A pieces & Tray B columns (reachable diagonal sorting!)
    const colColors = ['#ef4444', '#f97316', '#10b981', '#3b82f6', '#a855f7'];
    // Exact CAD plate plane after stripping baked raised blocks:
    // Old block-top plane was 0.717653; bare aluminum plate top is 2.13 mm lower (0.715523),
    // and empty recessed pocket floors lie ~0.90..1.09 mm deeper (-3.03..-3.22 mm from old block top).
    const trayBPlateY = (xw: number, zw: number) => 0.168495 * xw + 0.000205 * zw + 0.715523;
    const trayBTiltZ = Math.atan(0.168495); // +0.16693 rad (+9.564 deg)

    // 1. Tray A (flat square stack): 5 colored recess pads flush on inner floor Y_w = 0.7660 m
    const trayASlots: Array<{
      shape: Extract<WorkpieceInit['shape'], `shape_${string}`>;
      x: number;
      z: number;
      color: string;
    }> = [
      { shape: 'shape_triangle', x: 0.4590, z: 0.2148, color: '#ef4444' },  // 红 → Tray B Col 1
      { shape: 'shape_rect_tall', x: 0.4359, z: 0.2420, color: '#f97316' }, // 橙 → Tray B Col 2
      { shape: 'shape_square', x: 0.4020, z: 0.2300, color: '#10b981' },    // 绿 → Tray B Col 3
      { shape: 'shape_rect_wide', x: 0.4259, z: 0.1960, color: '#3b82f6' }, // 蓝 → Tray B Col 4
      { shape: 'shape_circle', x: 0.4022, z: 0.2610, color: '#a855f7' },    // 紫 → Tray B Col 5
    ];
    for (const s of trayASlots) {
      // Subtle recessed translucent liner + thin color rim so empty Tray A slots clearly read as empty once picked up
      const linerGeo = this.createShapeGeometry(s.shape, 0.00018, 'trayA');
      const linerMat = new THREE.MeshStandardMaterial({
        color: s.color,
        transparent: true,
        opacity: 0.24,
        roughness: 0.78,
        metalness: 0.04,
        depthWrite: false,
      });
      const liner = new THREE.Mesh(linerGeo, linerMat);
      liner.position.set(s.x, 0.7660, s.z);
      liner.scale.set(0.92, 1, 0.92);
      liner.receiveShadow = true;
      group.add(liner);

      const outlinePts = this.createShapeOutlinePoints(s.shape, 'trayA');
      const outlineGeo = new THREE.BufferGeometry().setFromPoints(outlinePts);
      const outlineMat = new THREE.LineBasicMaterial({
        color: s.color,
        transparent: true,
        opacity: 0.78,
      });
      const outline = new THREE.LineLoop(outlineGeo, outlineMat);
      outline.position.set(s.x, 0.7662, s.z);
      group.add(outline);
    }

    // 2. Tray B (5 shapes x 5 color columns, exact 9.564° top plane):
    //    Show ONLY clean empty recessed slot floors + crisp thin color outlines (no protruding 3D blocks!)
    const trayBRows: Array<{
      shape: Extract<WorkpieceInit['shape'], `shape_${string}`>;
      x: number;
    }> = [
      { shape: 'shape_circle', x: 0.5048 },
      { shape: 'shape_rect_wide', x: 0.5244 },
      { shape: 'shape_square', x: 0.5482 },
      { shape: 'shape_rect_tall', x: 0.5727 },
      { shape: 'shape_triangle', x: 0.5925 },
    ];
    const colZs = [0.1506, 0.1901, 0.2300, 0.2700, 0.3101];

    for (let c = 0; c < 5; c++) {
      const zw = colZs[c];
      const color = colColors[c];
      for (let r = 0; r < 5; r++) {
        const row = trayBRows[r];
        const isDiagonalTarget = r + c === 4; // C1:tri, C2:rect_tall, C3:square, C4:rect_wide, C5:circle
        const plateY = trayBPlateY(row.x, zw);

        // Flat recessed pocket bottom liner (0.77 mm BELOW the plate surface, never protrudes!)
        const linerGeo = this.createShapeGeometry(row.shape, 0.00018, 'trayB');
        const linerMat = new THREE.MeshStandardMaterial({
          color,
          emissive: isDiagonalTarget ? color : '#000000',
          emissiveIntensity: isDiagonalTarget ? 0.18 : 0,
          transparent: true,
          opacity: isDiagonalTarget ? 0.52 : 0.22,
          roughness: 0.78,
          metalness: 0.04,
          depthWrite: false,
        });
        const liner = new THREE.Mesh(linerGeo, linerMat);
        liner.position.set(row.x, plateY - 0.00077, zw);
        liner.rotation.z = trayBTiltZ;
        liner.scale.set(0.92, 1, 0.92);
        liner.receiveShadow = true;
        group.add(liner);

        // Crisp thin color-coded rim outline tracing the empty slot opening on the plate
        const outlinePts = this.createShapeOutlinePoints(row.shape, 'trayB');
        const outlineGeo = new THREE.BufferGeometry().setFromPoints(outlinePts);
        const outlineMat = new THREE.LineBasicMaterial({
          color,
          transparent: true,
          opacity: isDiagonalTarget ? 0.95 : 0.52,
        });
        const outline = new THREE.LineLoop(outlineGeo, outlineMat);
        outline.position.set(row.x, plateY + 0.00018, zw);
        outline.rotation.z = trayBTiltZ;
        group.add(outline);
      }
    }

    this.scene.add(group);
  }

  public initWorkpieces(items: WorkpieceInit[]) {
    for (const mesh of this.workpieceMeshes.values()) {
      this.scene.remove(mesh);
      mesh.geometry.dispose();
    }
    this.workpieceMeshes.clear();
    this.workpieceInitMap.clear();

    for (const item of items) {
      const geo = item.shape.startsWith('shape_')
        ? this.createShapeGeometry(item.shape as Extract<WorkpieceInit['shape'], `shape_${string}`>, 0.008)
        : item.shape === 'h_block'
          ? this.createHBlockGeometry()
          : item.shape === 'box'
            ? new THREE.BoxGeometry(0.032, 0.018, 0.032)
            : new THREE.CylinderGeometry(0.017, 0.017, 0.018, 20);
      const mat = new THREE.MeshStandardMaterial({
        color: item.color,
        roughness: item.shape === 'h_block' || item.shape.startsWith('shape_') ? 0.28 : 0.35,
        metalness: item.shape === 'h_block' ? 0.22 : 0.16,
      });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      const wp = robotMmToWorld(item.pos);
      mesh.position.copy(wp);
      // Tilt workpieces resting on the inclined left chute flush with the 32° ramp
      const onChute = Math.abs(item.pos.x - 71.3) < 35 && item.pos.y >= -480 && item.pos.y <= -230;
      mesh.rotation.z = onChute ? -0.56 : 0;
      this.scene.add(mesh);
      this.workpieceMeshes.set(item.id, mesh);
      this.workpieceInitMap.set(item.id, item);
      this.liveWpState.set(item.id, {
        pos: { ...item.pos },
        tilt: onChute ? -0.56 : 0,
        vx: 0,
        vy: 0,
        vz: 0,
        bounces: 0,
        onRack: Boolean(item.onCylinderRack),
        slidingTargetY: null,
        chuteVy: 0,
        awake: false,
      });
    }
    this.liveHeldId = null;
    this.propDragState = null;
    this.propDropRing.visible = false;
    this.toolDockRing.visible = false;
    this.resetRackToolPhysics();
    this.livePhysicsActive = false;

    // Re-apply current cylinder stroke so rack-mounted H-blocks match rack position
    this.setCylinderStroke(this.cylinderStroke);
  }

  public setCylinderStroke(stroke: number, syncRackWorkpieces = false) {
    this.cylinderStroke = Math.max(0, Math.min(1, stroke));
    const offsetX = -this.cylinderStrokeM * this.cylinderStroke;
    this.cylinderCarriageGroup.position.x = offsetX;

    // Update chrome piston rod position/length between barrel end (0.39) and moving clevis (0.655 + offsetX)
    const rodStart = 0.392;
    const rodEnd = 0.655 + offsetX;
    const rodLen = Math.max(0.02, rodEnd - rodStart);
    this.cylinderRodMesh.scale.set(rodLen / 0.28, 1, 1);
    this.cylinderRodMesh.position.x = (rodStart + rodEnd) / 2;

    const active = this.cylinderStroke > 0.05;
    this.cylinderLedMat.color.set(active ? '#10b981' : '#64748b');
    this.cylinderLedMat.emissive.set(active ? '#10b981' : '#000000');
    this.cylinderLedMat.emissiveIntensity = active ? 1.5 : 0;

    if (syncRackWorkpieces) {
      const strokeMm = this.cylinderStrokeM * 1000 * this.cylinderStroke;
      for (const [id, init] of this.workpieceInitMap.entries()) {
        const st = this.liveWpState.get(id);
        if (st ? !st.onRack : !init.onCylinderRack) continue;
        const pos = {
          x: init.pos.x,
          y: init.pos.y - strokeMm,
          z: init.pos.z,
        };
        if (st) st.pos = { ...pos };
        const mesh = this.workpieceMeshes.get(id);
        if (mesh) {
          mesh.position.copy(robotMmToWorld(pos));
        }
      }
    }
  }

  public setCylinderManualTarget(extended: boolean) {
    this.cylinderManualTarget = extended ? 1 : 0;
  }

  public getCylinderExtended(): boolean {
    return this.cylinderManualTarget !== null
      ? this.cylinderManualTarget > 0.5
      : this.cylinderStroke > 0.5;
  }

  public setJoints(jointsDeg: JointAngles) {
    this.currentJoints = [...jointsDeg] as JointAngles;
    this.j1Pivot.rotation.z = jointsDeg[0] * DEG2RAD;
    this.j2Pivot.rotation.y = jointsDeg[1] * DEG2RAD;
    this.j3Pivot.rotation.y = jointsDeg[2] * DEG2RAD;
    this.j4Pivot.rotation.x = jointsDeg[3] * DEG2RAD;
    this.j5Pivot.rotation.y = jointsDeg[4] * DEG2RAD;
    this.j6Pivot.rotation.x = jointsDeg[5] * DEG2RAD;
    if (this.armDragEnabled && !this.isGizmoDragging && !this.armDirectDragging) {
      this.syncDragAnchor();
    }
  }

  public setActiveTool(
    toolType: ToolData['toolType'],
    rackToolsPresent?: Partial<Record<ToolData['toolType'], boolean>>
  ) {
    // Prefer the 1:1 REAL CAD mounted tool groups (identical to the rack tools!) once loaded
    for (const [k, grp] of Object.entries(this.toolGroups)) {
      const hasCad = k !== 'none' && Boolean(this.cadToolGroups[k as Exclude<ToolData['toolType'], 'none'>]);
      grp.visible = k === toolType && !hasCad;
    }
    for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
      const cad = this.cadToolGroups[key];
      if (cad) cad.visible = key === toolType;
    }
    if (this.rackToolGroups) {
      for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
        const present =
          rackToolsPresent && rackToolsPresent[key] !== undefined
            ? Boolean(rackToolsPresent[key])
            : toolType !== key;
        this.rackToolGroups[key].visible = present;
      }
    }
    const tcpPos: Record<ToolData['toolType'], [number, number, number]> = {
      none: [0, 0, 0],
      glue_pen: [-0.0001, 0, 0.2089],
      suction: [0, 0, 0.1781],
      gripper: [0, 0, 0.1908],
      drill: [-0.0411, 0, 0.2111],
    };
    const toolNameMap: Record<ToolData['toolType'], string> = {
      none: 'tool0',
      glue_pen: 'tool_pen',
      suction: 'tool_suction',
      gripper: 'tool_gripper',
      drill: 'tool_drill',
    };
    const tp = tcpPos[toolType] ?? [0, 0, 0];
    this.tcpAxes.position.set(tp[0], tp[1], tp[2]);
    // Keep activeToolData synced with the actually mounted tool (including bare flange tool0!)
    // so the 3D drag gizmo NEVER floats at a stale tool offset!
    this.activeToolData = {
      name: toolNameMap[toolType],
      robhold: true,
      tframe: {
        trans: { x: tp[0] * 1000, y: tp[1] * 1000, z: tp[2] * 1000 },
        rot: { w: 1, x: 0, y: 0, z: 0 },
      },
      toolType,
    };
    if (this.armDragEnabled && !this.isGizmoDragging && !this.armDirectDragging) {
      this.syncDragAnchor();
    }
  }

  public setIOVisuals(io: IOState) {
    this.glueGlowMat.emissive.set(io.do_glue ? '#ea580c' : '#000000');
    this.glueGlowMat.emissiveIntensity = io.do_glue ? 1.6 : 0;

    this.suctionGlowMat.emissive.set(io.do_suction ? '#0284c7' : '#000000');
    this.suctionGlowMat.emissiveIntensity = io.do_suction ? 1.5 : 0;

    this.drillGlowMat.emissive.set(io.do_drill ? '#06b6d4' : '#000000');
    this.drillGlowMat.emissiveIntensity = io.do_drill ? 2.2 : 0;
    this.drillSpinning = Boolean(io.do_drill);

    // Drive front-left pneumatic toggle clamp arm (0 = open/松开抬起 -0.72 rad, 1 = clamped/下压夹紧 +0.10 rad)
    this.clampArmTargetRad = io.do_clamp ? 0.10 : -0.72;
    if (this.clampLedMat) {
      this.clampLedMat.color.set(io.do_clamp ? '#10b981' : '#64748b');
      this.clampLedMat.emissive.set(io.do_clamp ? '#10b981' : '#000000');
      this.clampLedMat.emissiveIntensity = io.do_clamp ? 1.8 : 0;
    }

    // Animate gripper finger opening/closing smoothly in animate() (both CAD twin jaws & fallback)
    this.gripperFingerTarget = io.do_gripper ? 0.008 : 0.017;
    this.cadJawShiftTarget = io.do_gripper ? -0.0025 : 0.0045;

    // When toggled manually (outside trajectory playback), smoothly drive the pneumatic cylinder
    if (io.do_cylinder !== undefined && this.cylinderManualTarget !== null) {
      this.cylinderManualTarget = io.do_cylinder ? 1 : 0;
    }
  }

  private getLiveWorkpieceDims(id: string): { halfHeight: number; halfFootprint: number } {
    const shape = this.workpieceInitMap.get(id)?.shape ?? 'box';
    if (shape.startsWith('shape_')) return { halfHeight: 4.0, halfFootprint: 8.0 };
    if (shape === 'h_block') return { halfHeight: 6.3, halfFootprint: 15.8 };
    if (shape === 'cylinder') return { halfHeight: 9.0, halfFootprint: 17.0 };
    return { halfHeight: 9.0, halfFootprint: 16.0 };
  }

  private chuteSurfaceZMm(yMm: number): number {
    const t = Math.max(0, Math.min(1, (-239.5 - yMm) / (-239.5 - -469.5)));
    return 88.0 + t * (246.0 - 88.0);
  }

  public handleManualIOToggle(
    io: IOState
  ): { toolName?: string; statusText?: string } | null {
    const gripNow = Boolean(io.do_gripper);
    const sucNow = Boolean(io.do_suction);
    const lockNow = Boolean(io.do_tool_lock);
    const gripRising = gripNow && !this.livePrevGrip;
    const sucRising = sucNow && !this.livePrevSuc;
    const gripFalling = !gripNow && this.livePrevGrip;
    const sucFalling = !sucNow && this.livePrevSuc;
    const lockFalling = !lockNow && this.livePrevToolLock;
    const lockRising = lockNow && !this.livePrevToolLock;
    this.livePrevGrip = gripNow;
    this.livePrevSuc = sucNow;
    this.livePrevToolLock = lockNow;

    let result: { toolName?: string; statusText?: string } | null = null;
    const toolVarMap: Record<ToolData['toolType'], string> = {
      none: 'tool0',
      glue_pen: 'tool_pen',
      suction: 'tool_suction',
      gripper: 'tool_gripper',
      drill: 'tool_drill',
    };
    const releaseHeldWorkpiece = () => {
      if (!this.liveHeldId) return;
      const id = this.liveHeldId;
      const st = this.liveWpState.get(id);
      this.liveHeldId = null;
      if (st) {
        if (this.isOverChuteZone(st.pos)) {
          let cnt = 0;
          for (const [oid, ost] of this.liveWpState.entries()) {
            if (oid === id) continue;
            if (Math.abs(ost.pos.x - 71.3) < 35 && ost.pos.y >= -485 && ost.pos.y <= -235) cnt++;
          }
          const targetY = Math.max(st.pos.y, -264 - cnt * 44);
          st.pos.x = 71.3;
          st.pos.z = this.chuteSurfaceZMm(st.pos.y) + 12;
          st.tilt = -0.56;
          if (targetY > st.pos.y + 4) {
            st.slidingTargetY = targetY;
            st.chuteVy = 0;
          }
        } else {
          st.vx = 0;
          st.vy = 0;
          st.vz = 0;
          st.bounces = 0;
          st.awake = true;
        }
      }
      this.livePhysicsActive = true;
    };

    // 1. Mid-air flange unlock (do_tool_lock = 0):
    //    - Near its rack slot => docks back onto rack cleanly
    //    - Away from rack => entire tool DETACHES from flange & DROPS with gravity onto workbench!
    if (lockFalling && this.activeToolData.toolType !== 'none') {
      const prevTool = this.activeToolData.toolType;
      const prevToolVar = toolVarMap[prevTool];
      const flangeFk = forwardKinematics(this.currentJoints, {
        trans: { x: 0, y: 0, z: 0 },
        rot: { w: 1, x: 0, y: 0, z: 0 },
      });
      const rackSlot = sceneMeta.stationsRobotMm.toolRackSlots[prevTool] as [number, number, number] | undefined;
      const nearRack =
        rackSlot &&
        Math.hypot(
          flangeFk.pos.x - rackSlot[0],
          flangeFk.pos.y - rackSlot[1],
          flangeFk.pos.z - rackSlot[2]
        ) < 105;

      // Drop any workpiece held by the unlocking tool so both fall cleanly
      if (this.liveHeldId) {
        releaseHeldWorkpiece();
      }

      const ts = this.ensureRackToolState(prevTool);
      this.setActiveTool('none');

      if (nearRack && ts) {
        ts.pos = { ...ts.homeCenterMm };
        ts.inRack = true;
        ts.snapBack = false;
        ts.awake = false;
        ts.vx = 0;
        ts.vy = 0;
        ts.vz = 0;
        this.syncRackToolGroupPos(prevTool);
        result = {
          toolName: 'tool0',
          statusText: `快换解锁：${prevToolVar} 已放回快换架`,
        };
      } else if (ts) {
        // Place dropped tool directly beneath the current flange orientation & let gravity take over!
        const zAx = flangeFk.rot[2];
        const zAy = flangeFk.rot[5];
        const zAz = flangeFk.rot[8];
        const dropOffset = ts.halfHeight + 12;
        const dropPos: Vec3 = {
          x: flangeFk.pos.x + zAx * dropOffset,
          y: flangeFk.pos.y + zAy * dropOffset,
          z: flangeFk.pos.z + zAz * dropOffset,
        };
        this.enforceStaticSolidCollision(dropPos, ts.halfFootprint, ts.halfHeight, false);
        ts.pos = dropPos;
        ts.inRack = false;
        ts.snapBack = false;
        ts.vx = 0;
        ts.vy = 0;
        ts.vz = 0;
        ts.bounces = 0;
        ts.awake = true;
        this.syncRackToolGroupPos(prevTool);
        this.livePhysicsActive = true;
        result = {
          toolName: 'tool0',
          statusText: `⚠️ 半空解锁法兰盘：${prevToolVar} 已脱落并掉向工作台！（可鼠标拖回快换架）`,
        };
      } else {
        result = {
          toolName: 'tool0',
          statusText: `快换解锁：已切换为裸法兰 tool0`,
        };
      }
    }

    // 2. Manual flange lock (do_tool_lock = 1): mount nearest tool if flange is close to rack or dropped tool
    if (lockRising && this.activeToolData.toolType === 'none') {
      const flangeFk = forwardKinematics(this.currentJoints, {
        trans: { x: 0, y: 0, z: 0 },
        rot: { w: 1, x: 0, y: 0, z: 0 },
      });
      let bestTool: Exclude<ToolData['toolType'], 'none'> | null = null;
      let bestDist = 92;
      for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
        const slot = sceneMeta.stationsRobotMm.toolRackSlots[key] as [number, number, number] | undefined;
        const ts = this.rackToolState.get(key);
        const candidates: Vec3[] = [];
        if (slot && (!ts || ts.inRack)) {
          candidates.push({ x: slot[0], y: slot[1], z: slot[2] });
        }
        if (ts && !ts.inRack) {
          candidates.push({ x: ts.pos.x, y: ts.pos.y, z: ts.pos.z + ts.halfHeight });
        }
        for (const c of candidates) {
          const d = Math.hypot(flangeFk.pos.x - c.x, flangeFk.pos.y - c.y, flangeFk.pos.z - c.z);
          if (d < bestDist) {
            bestDist = d;
            bestTool = key;
          }
        }
      }
      if (bestTool) {
        const ts = this.rackToolState.get(bestTool);
        if (ts) {
          ts.pos = { ...ts.homeCenterMm };
          ts.inRack = true;
          ts.snapBack = false;
          ts.awake = false;
          this.syncRackToolGroupPos(bestTool);
        }
        this.setActiveTool(bestTool);
        result = {
          toolName: toolVarMap[bestTool],
          statusText: `快换锁紧：已安装 ${toolVarMap[bestTool]}`,
        };
      }
    }

    // 3. Suction / Gripper mid-air pick & drop for workpieces
    const shouldRelease = (gripFalling || sucFalling || (!gripNow && !sucNow)) && this.liveHeldId !== null;
    if (!gripRising && !sucRising && !shouldRelease) return result;

    this.livePhysicsActive = true;
    const fk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);

    if ((gripRising || sucRising) && !this.liveHeldId && this.activeToolData.toolType !== 'none') {
      let bestId: string | null = null;
      let bestD = 58;
      for (const [id, st] of this.liveWpState.entries()) {
        const d = Math.hypot(fk.pos.x - st.pos.x, fk.pos.y - st.pos.y, fk.pos.z - st.pos.z);
        if (d < bestD) {
          bestD = d;
          bestId = id;
        }
      }
      if (bestId) {
        const st = this.liveWpState.get(bestId)!;
        const wasOnChute = Math.abs(st.pos.x - 71.3) < 42 && st.pos.y >= -485 && st.pos.y <= -225;
        const removedPos = { ...st.pos };
        this.liveHeldId = bestId;
        st.onRack = false;
        st.slidingTargetY = null;
        st.awake = false;
        st.vx = 0;
        st.vy = 0;
        st.vz = 0;

        // Cascade wake workpieces resting above removed block
        const rDims = this.getLiveWorkpieceDims(bestId);
        if (!wasOnChute) {
          for (const [oid, ost] of this.liveWpState.entries()) {
            if (oid === bestId || ost.onRack || ost.slidingTargetY !== null) continue;
            const oDims = this.getLiveWorkpieceDims(oid);
            const thresh = (rDims.halfFootprint + oDims.halfFootprint) * 0.92;
            if (
              Math.abs(ost.pos.x - removedPos.x) < thresh &&
              Math.abs(ost.pos.y - removedPos.y) < thresh &&
              ost.pos.z > removedPos.z - 2
            ) {
              ost.awake = true;
              ost.bounces = 0;
            }
          }
        } else {
          // Gravity feed remaining queued chute blocks forward
          const rem = Array.from(this.liveWpState.entries())
            .filter(
              ([oid, ost]) =>
                oid !== bestId &&
                Math.abs(ost.pos.x - 71.3) < 35 &&
                ost.pos.y >= -480 &&
                ost.pos.y <= -245
            )
            .sort((a, b) => b[1].pos.y - a[1].pos.y);
          rem.forEach(([, ost], idx) => {
            const slotY = sceneMeta.stationsRobotMm.palletPickPos[1] - idx * 46;
            if (ost.pos.y < slotY - 2) {
              ost.slidingTargetY = slotY;
              ost.chuteVy = 0;
            }
          });
        }
        if (!result) {
          result = { statusText: `已抓取工件 ${bestId}` };
        }
      }
    } else if (shouldRelease && this.liveHeldId) {
      const releasedId = this.liveHeldId;
      releaseHeldWorkpiece();
      if (!result) {
        result = { statusText: `半空松开：工件 ${releasedId} 自由掉落` };
      }
    }
    return result;
  }

  /**
   * Compute exact world-space AABB strictly from referenced triangle indices.
   * Needed because split GLB part meshes share the parent BufferGeometry's full position buffer
   * (with only setIndex(indices) narrowed), so THREE.Box3.setFromObject() would return the entire table!
   */
  private computeExactIndexedBounds(root: THREE.Object3D): THREE.Box3 {
    const box = new THREE.Box3();
    const v = new THREE.Vector3();
    root.updateMatrixWorld(true);
    root.traverse((obj) => {
      if (!(obj as THREE.Mesh).isMesh) return;
      const mesh = obj as THREE.Mesh;
      const geom = mesh.geometry as THREE.BufferGeometry;
      const posAttr = geom.getAttribute('position');
      if (!posAttr) return;
      const idx = geom.getIndex();
      if (idx) {
        const len = idx.count;
        for (let i = 0; i < len; i++) {
          v.fromBufferAttribute(posAttr, idx.getX(i)).applyMatrix4(mesh.matrixWorld);
          box.expandByPoint(v);
        }
      } else {
        const len = posAttr.count;
        for (let i = 0; i < len; i++) {
          v.fromBufferAttribute(posAttr, i).applyMatrix4(mesh.matrixWorld);
          box.expandByPoint(v);
        }
      }
    });
    return box;
  }

  private ensureRackToolState(key: Exclude<ToolData['toolType'], 'none'>) {
    const existing = this.rackToolState.get(key);
    if (existing) return existing;
    const grp = this.rackToolGroups[key];
    if (!grp || grp.children.length === 0) return null;

    const savedPos = grp.position.clone();
    grp.position.set(0, 0, 0);
    const box = this.computeExactIndexedBounds(grp);
    grp.position.copy(savedPos);
    if (box.isEmpty()) return null;

    const centerW = box.getCenter(new THREE.Vector3());
    const sizeW = box.getSize(new THREE.Vector3());
    const homeCenterMm = worldToRobotMm(centerW);
    const state = {
      homeCenterMm,
      halfHeight: Math.max(12, Math.min(115, sizeW.y * 500)),
      halfFootprint: Math.max(16, Math.min(60, Math.max(sizeW.x, sizeW.z) * 500)),
      pos: { ...homeCenterMm },
      vx: 0,
      vy: 0,
      vz: 0,
      bounces: 0,
      inRack: true,
      snapBack: false,
      awake: false,
    };
    this.rackToolState.set(key, state);
    return state;
  }

  private resetRackToolPhysics() {
    for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
      const grp = this.rackToolGroups[key];
      if (grp) grp.position.set(0, 0, 0);
      const st = this.rackToolState.get(key);
      if (st) {
        st.pos = { ...st.homeCenterMm };
        st.vx = 0;
        st.vy = 0;
        st.vz = 0;
        st.bounces = 0;
        st.inRack = true;
        st.snapBack = false;
        st.awake = false;
      }
    }
  }

  private syncRackToolGroupPos(key: Exclude<ToolData['toolType'], 'none'>) {
    const grp = this.rackToolGroups[key];
    const st = this.rackToolState.get(key);
    if (!grp || !st) return;
    if (st.inRack) {
      grp.position.set(0, 0, 0);
      return;
    }
    const curW = robotMmToWorld(st.pos);
    const homeW = robotMmToWorld(st.homeCenterMm);
    grp.position.copy(curW).sub(homeW);
  }

  private isOverBoardZone(p: Vec3): boolean {
    return p.x >= -180 && p.x <= 80 && p.y >= 230 && p.y <= 640;
  }

  private isOverPalletZone(p: Vec3): boolean {
    return p.x >= 115 && p.x <= 225 && p.y >= -455 && p.y <= -260;
  }

  private isOverTrayAZone(p: Vec3): boolean {
    return p.x >= 299 && p.x <= 400 && p.y >= 239 && p.y <= 340;
  }

  private isOverTrayBZone(p: Vec3): boolean {
    return p.x >= 231 && p.x <= 467 && p.y >= 355 && p.y <= 468;
  }

  private trayBSurfaceZMm(p: Vec3): number {
    return (0.168495 * (p.y * 0.001 + 0.1395) + 0.000205 * (p.x * 0.001 - 0.1195) + 0.715523 - 0.7165) * 1000;
  }

  private isOverChuteZone(p: Vec3): boolean {
    return Math.abs(p.x - 71.3) < 42 && p.y >= -485 && p.y <= -225;
  }

  private isOverRackDeckZone(p: Vec3): boolean {
    const rackOrigin = sceneMeta.stationsRobotMm.cylinderPickOrigin;
    const cylStrokeMm = this.cylinderStrokeM * 1000;
    const rackY = rackOrigin[1] + cylStrokeMm * (1 - this.cylinderStroke);
    return p.x >= rackOrigin[0] - 24 && p.x <= rackOrigin[0] + 275 && Math.abs(p.y - rackY) <= 26;
  }

  private computeSandboxBaseSurfaceZ(p: Vec3): number {
    if (this.isOverBoardZone(p)) return sceneMeta.stationsRobotMm.boardCenter[2];
    if (this.isOverPalletZone(p)) return 128.0;
    if (this.isOverTrayAZone(p)) return 49.5;
    if (this.isOverTrayBZone(p)) return this.trayBSurfaceZMm(p);
    if (this.isOverRackDeckZone(p)) return 166.0;
    if (this.isOverChuteZone(p)) return this.chuteSurfaceZMm(p.y) + 3.0;
    return 0.0;
  }

  /**
   * Anti-clipping boundary enforcement for any dragged or falling sandbox prop (robot base mm):
   * workbench bounds, robot base cylinder, raised board/pallet side walls, tool rack shelf, and top surface floor.
   */
  private enforceStaticSolidCollision(
    pos: Vec3,
    halfFootprint: number,
    halfHeight: number,
    skipRackShelf = false
  ): number {
    // 1. Keep inside workbench perimeter so props cannot vanish into empty space
    pos.x = Math.max(-500 + halfFootprint, Math.min(600 - halfFootprint, pos.x));
    pos.y = Math.max(-600 + halfFootprint, Math.min(700 - halfFootprint, pos.y));

    // 2. Push horizontally out of bolted robot base column (r <= 105 mm, z <= 258 mm)
    if (pos.z - halfHeight < 258) {
      const r = Math.hypot(pos.x, pos.y);
      const minR = 105 + halfFootprint;
      if (r < minR) {
        if (r > 1e-3) {
          pos.x = (pos.x / r) * minR;
          pos.y = (pos.y / r) * minR;
        } else {
          pos.x = minR;
        }
      }
    }

    // 3. Raised solid side walls (glue learning board & pallet table): push out if below top edge
    const sideFixtures = [
      { xMin: -180, xMax: 80, yMin: 230, yMax: 640, topZ: sceneMeta.stationsRobotMm.boardCenter[2] },
      { xMin: 115, xMax: 225, yMin: -455, yMax: -260, topZ: 128.0 },
    ];
    for (const fx of sideFixtures) {
      if (pos.z - halfHeight < fx.topZ - 6) {
        const exMin = fx.xMin - halfFootprint;
        const exMax = fx.xMax + halfFootprint;
        const eyMin = fx.yMin - halfFootprint;
        const eyMax = fx.yMax + halfFootprint;
        if (pos.x > exMin && pos.x < exMax && pos.y > eyMin && pos.y < eyMax) {
          const dLeft = pos.x - exMin;
          const dRight = exMax - pos.x;
          const dBack = pos.y - eyMin;
          const dFront = eyMax - pos.y;
          const m = Math.min(dLeft, dRight, dBack, dFront);
          if (m === dLeft) pos.x = exMin;
          else if (m === dRight) pos.x = exMax;
          else if (m === dBack) pos.y = eyMin;
          else pos.y = eyMax;
        }
      }
    }

    // 4. Back quick-change tool rack horizontal shelf plate (robot frame mm: z 199.5..212.5)
    if (!skipRackShelf) {
      const sXMin = -352 - halfFootprint;
      const sXMax = -226 + halfFootprint;
      const sYMin = 232 - halfFootprint;
      const sYMax = 652 + halfFootprint;
      if (pos.x > sXMin && pos.x < sXMax && pos.y > sYMin && pos.y < sYMax) {
        const sBot = 199.5;
        const sTop = 212.5;
        if (pos.z + halfHeight > sBot && pos.z - halfHeight < sTop) {
          const distUp = sTop + halfHeight - pos.z;
          const distDown = pos.z - (sBot - halfHeight);
          if (distUp <= distDown) pos.z = sTop + halfHeight;
          else pos.z = sBot - halfHeight;
        }
      }
    }

    // 5. Never sink below the supporting surface directly beneath pos
    const surfaceZ = this.computeSandboxBaseSurfaceZ(pos);
    if (pos.z < surfaceZ + halfHeight) {
      pos.z = surfaceZ + halfHeight;
    }
    return surfaceZ;
  }

  private wakeWorkpiecesAboveArea(center: Vec3, halfFootprint: number, bottomZ: number, excludeWpId?: string) {
    for (const [oid, ost] of this.liveWpState.entries()) {
      if (oid === excludeWpId || ost.onRack || ost.slidingTargetY !== null) continue;
      const oDims = this.getLiveWorkpieceDims(oid);
      const thresh = (halfFootprint + oDims.halfFootprint) * 0.94;
      if (
        Math.abs(ost.pos.x - center.x) < thresh &&
        Math.abs(ost.pos.y - center.y) < thresh &&
        ost.pos.z > bottomZ - 2
      ) {
        ost.awake = true;
        ost.bounces = 0;
      }
    }
    for (const [tk, ts] of this.rackToolState.entries()) {
      if (ts.inRack || ts.snapBack) continue;
      const thresh = (halfFootprint + ts.halfFootprint) * 0.94;
      if (
        Math.abs(ts.pos.x - center.x) < thresh &&
        Math.abs(ts.pos.y - center.y) < thresh &&
        ts.pos.z > bottomZ - 2
      ) {
        ts.awake = true;
        ts.bounces = 0;
      }
    }
  }

  private raycastDraggableProp(
    clientX: number,
    clientY: number
  ): { kind: 'workpiece' | 'tool'; id: string; point: THREE.Vector3; distance: number } | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return null;
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    this.pickRaycaster.setFromCamera(ndc, this.camera);

    const candidates: THREE.Object3D[] = [];
    for (const mesh of this.workpieceMeshes.values()) {
      if (mesh.visible) candidates.push(mesh);
    }
    for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
      const grp = this.rackToolGroups[key];
      if (grp && grp.visible && grp.children.length > 0) {
        candidates.push(grp);
      }
    }
    if (candidates.length === 0) return null;

    const hits = this.pickRaycaster.intersectObjects(candidates, true);
    const valid = hits.find((h) => h.object.visible && (h.object as THREE.Mesh).isMesh);
    if (!valid) return null;

    // Identify whether hit belongs to a workpiece mesh or a rack tool group
    for (const [id, mesh] of this.workpieceMeshes.entries()) {
      if (valid.object === mesh) {
        return { kind: 'workpiece', id, point: valid.point.clone(), distance: valid.distance };
      }
    }
    let cur: THREE.Object3D | null = valid.object;
    while (cur) {
      for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
        if (cur === this.rackToolGroups[key]) {
          return { kind: 'tool', id: key, point: valid.point.clone(), distance: valid.distance };
        }
      }
      cur = cur.parent;
    }
    return null;
  }

  private startPropDrag(
    hit: { kind: 'workpiece' | 'tool'; id: string; point: THREE.Vector3 },
    _clientX: number,
    _clientY: number,
    pointerId: number
  ) {
    const canvas = this.renderer.domElement;
    let centerMm: Vec3;
    let halfHeight = 9;
    let halfFootprint = 16;
    let startedInRack = false;

    if (hit.kind === 'workpiece') {
      const st = this.liveWpState.get(hit.id);
      if (!st) return;
      const dims = this.getLiveWorkpieceDims(hit.id);
      halfHeight = dims.halfHeight;
      halfFootprint = dims.halfFootprint;
      const removedPos = { ...st.pos };
      st.onRack = false;
      st.slidingTargetY = null;
      st.awake = false;
      st.vx = 0;
      st.vy = 0;
      st.vz = 0;
      this.wakeWorkpiecesAboveArea(removedPos, halfFootprint, removedPos.z, hit.id);
      // Slight lift on pickup for crisp tactile feel
      st.pos.z += 4;
      centerMm = { ...st.pos };
      const mesh = this.workpieceMeshes.get(hit.id);
      if (mesh) mesh.position.copy(robotMmToWorld(st.pos));
    } else {
      const key = hit.id as Exclude<ToolData['toolType'], 'none'>;
      const ts = this.ensureRackToolState(key);
      if (!ts) return;
      halfHeight = ts.halfHeight;
      halfFootprint = ts.halfFootprint;
      startedInRack = ts.inRack;
      const removedPos = { ...ts.pos };
      ts.inRack = false;
      ts.snapBack = false;
      ts.awake = false;
      ts.vx = 0;
      ts.vy = 0;
      ts.vz = 0;
      this.wakeWorkpiecesAboveArea(removedPos, halfFootprint, removedPos.z);
      centerMm = { ...ts.pos };
    }

    const centerW = robotMmToWorld(centerMm);
    const camDir = new THREE.Vector3();
    this.camera.getWorldDirection(camDir);
    const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(camDir.negate(), centerW);
    const planeHit = new THREE.Vector3();
    const offsetW = new THREE.Vector3();
    if (this.pickRaycaster.ray.intersectPlane(plane, planeHit)) {
      offsetW.copy(centerW).sub(planeHit);
    }

    this.propDragState = {
      kind: hit.kind,
      id: hit.id,
      plane,
      offsetW,
      velSamples: [{ pos: centerMm, tMs: performance.now() }],
      halfHeight,
      halfFootprint,
      startPos: { ...centerMm },
      movedMm: 0,
      startedInRack,
      leftRackZone: !startedInRack,
      snappedToHome: false,
    };
    this.livePhysicsActive = true;
    this.controls.enabled = false;
    canvas.style.cursor = 'grabbing';
    canvas.setPointerCapture(pointerId);
    this.updateDropRing(centerMm, halfFootprint);
    if (hit.kind === 'tool') {
      const ts = this.rackToolState.get(hit.id as Exclude<ToolData['toolType'], 'none'>);
      if (ts) {
        this.updateToolDockRing(ts, false);
      }
    } else {
      this.toolDockRing.visible = false;
    }
  }

  private getToolDockAnchorWorld(ts: { homeCenterMm: Vec3; halfHeight: number }): THREE.Vector3 {
    return robotMmToWorld({
      x: ts.homeCenterMm.x,
      y: ts.homeCenterMm.y,
      z: ts.homeCenterMm.z + ts.halfHeight - 18,
    });
  }

  private getToolSlotScreenDistPx(
    ts: { homeCenterMm: Vec3; halfHeight: number },
    clientX: number,
    clientY: number
  ): number {
    const rect = this.renderer.domElement.getBoundingClientRect();
    const anchorW = this.getToolDockAnchorWorld(ts);
    const proj = anchorW.clone().project(this.camera);
    if (proj.z > 1) return Infinity;
    const sx = rect.left + (proj.x * 0.5 + 0.5) * rect.width;
    const sy = rect.top + (-proj.y * 0.5 + 0.5) * rect.height;
    return Math.hypot(clientX - sx, clientY - sy);
  }

  private updateToolDockRing(ts: { homeCenterMm: Vec3; halfHeight: number }, snapped: boolean) {
    const anchorW = this.getToolDockAnchorWorld(ts);
    this.toolDockRing.position.copy(anchorW);
    const mat = this.toolDockRing.material as THREE.MeshBasicMaterial;
    mat.color.set(snapped ? '#10b981' : '#f59e0b');
    mat.opacity = snapped ? 0.96 : 0.72;
    const s = snapped ? 1.15 : 1.0;
    this.toolDockRing.scale.set(s, s, 1);
    this.toolDockRing.visible = true;
  }

  private updatePropDrag(clientX: number, clientY: number) {
    const pd = this.propDragState;
    if (!pd) return;
    const canvas = this.renderer.domElement;
    const rect = canvas.getBoundingClientRect();
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    this.pickRaycaster.setFromCamera(ndc, this.camera);
    const planeHit = new THREE.Vector3();
    if (!this.pickRaycaster.ray.intersectPlane(pd.plane, planeHit)) return;

    const targetW = planeHit.add(pd.offsetW);
    const rawPos = worldToRobotMm(targetW);
    const nextPos: Vec3 = { ...rawPos };
    pd.movedMm = Math.max(
      pd.movedMm,
      Math.hypot(
        rawPos.x - pd.startPos.x,
        rawPos.y - pd.startPos.y,
        rawPos.z - pd.startPos.z
      )
    );

    let skipRackShelf = false;
    if (pd.kind === 'tool') {
      const ts = this.rackToolState.get(pd.id as Exclude<ToolData['toolType'], 'none'>);
      if (ts) {
        const distXY = Math.hypot(nextPos.x - ts.homeCenterMm.x, nextPos.y - ts.homeCenterMm.y);
        const dist3D = Math.hypot(
          rawPos.x - ts.homeCenterMm.x,
          rawPos.y - ts.homeCenterMm.y,
          rawPos.z - ts.homeCenterMm.z
        );
        const screenPx = this.getToolSlotScreenDistPx(ts, clientX, clientY);
        const wasSnapped = pd.snappedToHome;
        if (pd.startedInRack && !pd.leftRackZone && dist3D > 52) {
          pd.leftRackZone = true;
        }
        // Magnetic slot docking with both 3D AND screen-space alignment (works from ANY camera angle!)
        // When pulling a tool off the rack, don't fight the user until they clearly leave the slot first.
        const canDock = pd.leftRackZone || (pd.startedInRack && pd.movedMm > 4 && dist3D < 36);
        const enterSnap =
          canDock &&
          (pd.startedInRack && !pd.leftRackZone
            ? false
            : dist3D < 88 || (screenPx < 58 && rawPos.z > ts.halfHeight + 18));
        const staySnap = wasSnapped && (dist3D < 118 || screenPx < 74);
        pd.snappedToHome = enterSnap || staySnap;

        if (pd.snappedToHome) {
          nextPos.x = ts.homeCenterMm.x;
          nextPos.y = ts.homeCenterMm.y;
          nextPos.z = ts.homeCenterMm.z;
          skipRackShelf = true;
          this.updateToolDockRing(ts, true);
        } else {
          this.updateToolDockRing(ts, false);
          // Let hanging tools slide freely out of / back into their U-fork slot without shelf teleporting!
          if (distXY < 135 || screenPx < 90) {
            skipRackShelf = true;
          }
        }
      }
    }

    if (!pd.snappedToHome) {
      // Hard anti-clipping against table, board/pallet walls, tool shelf & robot base
      this.enforceStaticSolidCollision(nextPos, pd.halfFootprint, pd.halfHeight, skipRackShelf);

      // Prevent held prop from passing through other loose workpieces / tools (push them cleanly instead!)
      this.resolveHeldPropAgainstOthers(pd, nextPos);

      // Keep resting strictly on top of any lower workpiece underneath
      const supportTopZ = this.getMaxOtherPropTopZ(pd.kind, pd.id, nextPos, pd.halfFootprint);
      if (nextPos.z < supportTopZ + pd.halfHeight) {
        nextPos.z = supportTopZ + pd.halfHeight;
      }
    }

    if (pd.kind === 'workpiece') {
      const st = this.liveWpState.get(pd.id);
      if (!st) return;
      st.pos = { ...nextPos };
      st.tilt = this.isOverTrayBZone(nextPos)
        ? Math.atan(0.168495)
        : this.isOverChuteZone(nextPos)
          ? -0.56
          : 0;
      const mesh = this.workpieceMeshes.get(pd.id);
      if (mesh) {
        mesh.position.copy(robotMmToWorld(st.pos));
        mesh.rotation.set(0, 0, st.tilt);
      }
    } else {
      const key = pd.id as Exclude<ToolData['toolType'], 'none'>;
      const ts = this.rackToolState.get(key);
      if (!ts) return;
      ts.pos = { ...nextPos };
      this.syncRackToolGroupPos(key);
    }

    // Track UNCLAMPED pointer motion for throw velocity so wall/shelf snaps NEVER inject fake launch speed!
    const nowMs = performance.now();
    pd.velSamples.push({ pos: { ...rawPos }, tMs: nowMs });
    while (pd.velSamples.length > 2 && nowMs - pd.velSamples[0].tMs > 90) {
      pd.velSamples.shift();
    }
    if (pd.snappedToHome) {
      this.propDropRing.visible = false;
    } else {
      this.updateDropRing(nextPos, pd.halfFootprint);
    }
  }

  private getMaxOtherPropTopZ(
    selfKind: 'workpiece' | 'tool',
    selfId: string,
    pos: Vec3,
    halfFootprint: number
  ): number {
    let topZ = -Infinity;
    for (const [oid, ost] of this.liveWpState.entries()) {
      if (selfKind === 'workpiece' && oid === selfId) continue;
      if (oid === this.liveHeldId || ost.slidingTargetY !== null || this.isOverChuteZone(ost.pos)) continue;
      const oD = this.getLiveWorkpieceDims(oid);
      const th = (halfFootprint + oD.halfFootprint) * 0.85;
      if (Math.abs(pos.x - ost.pos.x) < th && Math.abs(pos.y - ost.pos.y) < th && ost.pos.z <= pos.z + 6) {
        topZ = Math.max(topZ, ost.pos.z + oD.halfHeight);
      }
    }
    for (const [tk, ts] of this.rackToolState.entries()) {
      if (selfKind === 'tool' && tk === selfId) continue;
      if (ts.inRack || ts.snapBack) continue;
      const th = (halfFootprint + ts.halfFootprint) * 0.85;
      if (Math.abs(pos.x - ts.pos.x) < th && Math.abs(pos.y - ts.pos.y) < th && ts.pos.z <= pos.z + 6) {
        topZ = Math.max(topZ, ts.pos.z + ts.halfHeight);
      }
    }
    return topZ;
  }

  private resolveHeldPropAgainstOthers(
    pd: { kind: 'workpiece' | 'tool'; id: string; halfHeight: number; halfFootprint: number },
    pos: Vec3
  ) {
    // Push other loose workpieces horizontally when colliding side-by-side (zero clipping!)
    for (const [oid, ost] of this.liveWpState.entries()) {
      if (pd.kind === 'workpiece' && oid === pd.id) continue;
      if (oid === this.liveHeldId || ost.slidingTargetY !== null || this.isOverChuteZone(ost.pos)) continue;
      const oD = this.getLiveWorkpieceDims(oid);
      if (Math.abs(pos.z - ost.pos.z) >= pd.halfHeight + oD.halfHeight - 1.5) continue;
      const dx = ost.pos.x - pos.x;
      const dy = ost.pos.y - pos.y;
      const dist = Math.hypot(dx, dy);
      const minSep = (pd.halfFootprint + oD.halfFootprint) * 0.98;
      if (dist < minSep) {
        const nx = dist > 1e-3 ? dx / dist : 1;
        const ny = dist > 1e-3 ? dy / dist : 0;
        const push = minSep - dist;
        if (ost.onRack) {
          // Block sitting on rack still detaches cleanly when bumped hard by a dragged prop
          ost.onRack = false;
        }
        ost.pos.x += nx * push;
        ost.pos.y += ny * push;
        ost.vx = nx * Math.min(75, push * 5);
        ost.vy = ny * Math.min(75, push * 5);
        ost.awake = true;
        ost.bounces = 0;
        this.enforceStaticSolidCollision(ost.pos, oD.halfFootprint, oD.halfHeight);
        this.wakeWorkpiecesAboveArea(ost.pos, oD.halfFootprint, ost.pos.z, oid);
      }
    }

    // Push other loose dropped tools horizontally as well
    for (const [tk, ts] of this.rackToolState.entries()) {
      if (pd.kind === 'tool' && tk === pd.id) continue;
      if (ts.inRack || ts.snapBack) continue;
      if (Math.abs(pos.z - ts.pos.z) >= pd.halfHeight + ts.halfHeight - 1.5) continue;
      const dx = ts.pos.x - pos.x;
      const dy = ts.pos.y - pos.y;
      const dist = Math.hypot(dx, dy);
      const minSep = (pd.halfFootprint + ts.halfFootprint) * 0.96;
      if (dist < minSep) {
        const nx = dist > 1e-3 ? dx / dist : 1;
        const ny = dist > 1e-3 ? dy / dist : 0;
        const push = minSep - dist;
        ts.pos.x += nx * push;
        ts.pos.y += ny * push;
        ts.vx = nx * Math.min(70, push * 5);
        ts.vy = ny * Math.min(70, push * 5);
        ts.awake = true;
        ts.bounces = 0;
        this.enforceStaticSolidCollision(ts.pos, ts.halfFootprint, ts.halfHeight);
      }
    }
  }

  private updateDropRing(pos: Vec3, halfFootprint: number) {
    let groundZ = this.computeSandboxBaseSurfaceZ(pos);
    const pd = this.propDragState;
    if (pd) {
      const otherTop = this.getMaxOtherPropTopZ(pd.kind, pd.id, pos, halfFootprint);
      if (otherTop > groundZ) groundZ = otherTop;
    }
    const worldP = robotMmToWorld({ x: pos.x, y: pos.y, z: groundZ + 1.5 });
    const s = Math.max(0.7, halfFootprint / 16);
    this.propDropRing.position.copy(worldP);
    this.propDropRing.scale.set(s, s, 1);
    this.propDropRing.visible = true;
  }

  private releasePropDrag() {
    const pd = this.propDragState;
    if (!pd) return;
    this.propDragState = null;
    this.propDropRing.visible = false;
    this.toolDockRing.visible = false;
    this.controls.enabled = true;
    this.renderer.domElement.style.cursor = '';

    // Compute gentle, clamped throw velocity from UNCLAMPED drag samples (ignore tiny clicks!)
    let vx = 0, vy = 0, vz = 0;
    if (pd.velSamples.length >= 2) {
      const first = pd.velSamples[0];
      const last = pd.velSamples[pd.velSamples.length - 1];
      const dtS = (last.tMs - first.tMs) * 0.001;
      const movedMm = Math.hypot(last.pos.x - first.pos.x, last.pos.y - first.pos.y, last.pos.z - first.pos.z);
      if (dtS > 0.012 && movedMm > 5 && performance.now() - last.tMs < 110) {
        vx = Math.max(-460, Math.min(460, (last.pos.x - first.pos.x) / dtS));
        vy = Math.max(-460, Math.min(460, (last.pos.y - first.pos.y) / dtS));
        vz = Math.max(-300, Math.min(320, (last.pos.z - first.pos.z) / dtS));
      }
    }

    if (pd.kind === 'workpiece') {
      const st = this.liveWpState.get(pd.id);
      if (st) {
        if (this.isOverChuteZone(st.pos)) {
          let cnt = 0;
          for (const [oid, ost] of this.liveWpState.entries()) {
            if (oid === pd.id) continue;
            if (Math.abs(ost.pos.x - 71.3) < 35 && ost.pos.y >= -485 && ost.pos.y <= -235) cnt++;
          }
          const targetY = Math.max(st.pos.y, -264 - cnt * 44);
          st.pos.x = 71.3;
          st.pos.z = this.chuteSurfaceZMm(st.pos.y) + 12;
          st.tilt = -0.56;
          if (targetY > st.pos.y + 4) {
            st.slidingTargetY = targetY;
            st.chuteVy = 0;
          }
        } else {
          st.vx = vx;
          st.vy = vy;
          st.vz = vz;
          st.bounces = 0;
          st.awake = true;
        }
      }
    } else {
      const key = pd.id as Exclude<ToolData['toolType'], 'none'>;
      const ts = this.rackToolState.get(key);
      if (ts) {
        const distHome = Math.hypot(
          ts.pos.x - ts.homeCenterMm.x,
          ts.pos.y - ts.homeCenterMm.y,
          ts.pos.z - ts.homeCenterMm.z
        );
        if (
          pd.snappedToHome ||
          (pd.startedInRack && !pd.leftRackZone && distHome < 48) ||
          (pd.leftRackZone && distHome < 75 && ts.pos.z > ts.halfHeight + 20)
        ) {
          // Magnetic snap back onto exact CAD quick-change rack slot
          ts.snapBack = true;
          ts.awake = false;
          ts.vx = 0;
          ts.vy = 0;
          ts.vz = 0;
        } else {
          ts.snapBack = false;
          ts.vx = vx;
          ts.vy = vy;
          ts.vz = vz;
          ts.bounces = 0;
          ts.awake = true;
        }
      }
    }
    this.livePhysicsActive = true;
  }

  private stepLiveSandboxPhysics(rawDt: number) {
    if (!this.livePhysicsActive) return;

    // Carry held block cleanly with the moving robot arm / FlexPendant jog
    if (this.liveHeldId) {
      const st = this.liveWpState.get(this.liveHeldId);
      if (st) {
        const fk = forwardKinematics(this.currentJoints, this.activeToolData.tframe);
        const halfH = this.getLiveWorkpieceDims(this.liveHeldId).halfHeight;
        st.pos.x = fk.pos.x + fk.rot[2] * halfH;
        st.pos.y = fk.pos.y + fk.rot[5] * halfH;
        st.pos.z = fk.pos.z + fk.rot[8] * halfH;
        st.tilt = Math.atan2(fk.rot[5], -fk.rot[8]);
        const mesh = this.workpieceMeshes.get(this.liveHeldId);
        if (mesh) {
          mesh.position.copy(robotMmToWorld(st.pos));
          mesh.rotation.set(0, 0, st.tilt);
        }
      }
    }

    const totalDt = Math.min(rawDt, 0.05);
    if (totalDt <= 0) return;
    const subSteps = Math.max(1, Math.ceil(totalDt / (1 / 120)));
    const dt = totalDt / subSteps;
    const gravity = 5200;
    const chuteAccel = 2400;
    const chuteMaxSpeed = 280;
    const TRAY_B_TILT_RAD = Math.atan(0.168495);

    const getSupport = (
      selfKind: 'workpiece' | 'tool',
      selfId: string,
      pos: Vec3,
      halfFootprint: number
    ) => {
      let surfaceZ = this.computeSandboxBaseSurfaceZ(pos);
      let supportId: string | null = null;
      let sdx = 0;
      let sdy = 0;
      let sth = 1;
      for (const [oid, ost] of this.liveWpState.entries()) {
        if (selfKind === 'workpiece' && oid === selfId) continue;
        if (oid === this.liveHeldId || ost.slidingTargetY !== null || this.isOverChuteZone(ost.pos)) continue;
        if (this.propDragState?.kind === 'workpiece' && this.propDragState.id === oid) continue;
        const oD = this.getLiveWorkpieceDims(oid);
        const th = (halfFootprint + oD.halfFootprint) * 0.84;
        const dx = pos.x - ost.pos.x;
        const dy = pos.y - ost.pos.y;
        if (Math.abs(dx) < th && Math.abs(dy) < th && ost.pos.z <= pos.z + 10) {
          const topZ = ost.pos.z + oD.halfHeight;
          if (topZ > surfaceZ) {
            surfaceZ = topZ;
            supportId = oid;
            sdx = dx;
            sdy = dy;
            sth = th;
          }
        }
      }
      for (const [tk, ts] of this.rackToolState.entries()) {
        if (selfKind === 'tool' && tk === selfId) continue;
        if (ts.inRack || ts.snapBack) continue;
        if (this.propDragState?.kind === 'tool' && this.propDragState.id === tk) continue;
        const th = (halfFootprint + ts.halfFootprint) * 0.84;
        const dx = pos.x - ts.pos.x;
        const dy = pos.y - ts.pos.y;
        if (Math.abs(dx) < th && Math.abs(dy) < th && ts.pos.z <= pos.z + 10) {
          const topZ = ts.pos.z + ts.halfHeight;
          if (topZ > surfaceZ) {
            surfaceZ = topZ;
            supportId = `tool:${tk}`;
            sdx = dx;
            sdy = dy;
            sth = th;
          }
        }
      }
      return { surfaceZ, supportId, sdx, sdy, sth };
    };

    for (let s = 0; s < subSteps; s++) {
      // 1. Chute gravity feed
      for (const [, st] of this.liveWpState.entries()) {
        if (st.slidingTargetY === null) continue;
        st.chuteVy = Math.min(chuteMaxSpeed, st.chuteVy + chuteAccel * dt);
        const nextY = Math.min(st.slidingTargetY, st.pos.y + st.chuteVy * dt);
        st.pos.y = nextY;
        st.pos.x = 71.3;
        st.pos.z = this.chuteSurfaceZMm(nextY) + 12;
        st.tilt += (-0.56 - st.tilt) * Math.min(1, dt * 16);
        if (nextY >= st.slidingTargetY - 0.1) {
          st.pos.y = st.slidingTargetY;
          st.pos.z = this.chuteSurfaceZMm(st.slidingTargetY) + 12;
          st.tilt = -0.56;
          st.slidingTargetY = null;
        }
      }

      // 2. Workpiece free-fall, damped bounce, overhang slide-off, leveling & anti-clipping walls
      for (const [id, st] of this.liveWpState.entries()) {
        if (
          !st.awake ||
          id === this.liveHeldId ||
          st.onRack ||
          st.slidingTargetY !== null ||
          (this.propDragState?.kind === 'workpiece' && this.propDragState.id === id)
        ) {
          continue;
        }
        const dims = this.getLiveWorkpieceDims(id);
        const sup = getSupport('workpiece', id, st.pos, dims.halfFootprint);
        const targetZ = sup.surfaceZ + dims.halfHeight;

        const prevX = st.pos.x;
        const prevY = st.pos.y;
        st.vz -= gravity * dt;
        st.pos.x += st.vx * dt;
        st.pos.y += st.vy * dt;
        st.pos.z += st.vz * dt;
        this.enforceStaticSolidCollision(st.pos, dims.halfFootprint, dims.halfHeight);
        // Zero out velocity into walls if clamped horizontally
        if (Math.abs(st.pos.x - (prevX + st.vx * dt)) > 0.2) st.vx *= -0.25;
        if (Math.abs(st.pos.y - (prevY + st.vy * dt)) > 0.2) st.vy *= -0.25;

        const targetTilt = sup.supportId === null && this.isOverTrayBZone(st.pos) ? TRAY_B_TILT_RAD : 0;
        st.tilt =
          Math.abs(st.tilt - targetTilt) > 0.002
            ? targetTilt + (st.tilt - targetTilt) * Math.exp(-14 * dt)
            : targetTilt;

        let grounded = false;
        if (st.pos.z <= targetZ) {
          st.pos.z = targetZ;
          if (st.vz < -140 && st.bounces < 2) {
            const e = st.bounces === 0 ? 0.26 : 0.12;
            st.vz = -st.vz * e;
            st.vx *= 0.62;
            st.vy *= 0.62;
            st.bounces++;
          } else {
            st.vz = 0;
            grounded = true;
          }
        }

        let overhanging = false;
        if (grounded && sup.supportId !== null) {
          const ratio = Math.max(Math.abs(sup.sdx), Math.abs(sup.sdy)) / sup.sth;
          if (ratio > 0.68) {
            overhanging = true;
            const len = Math.hypot(sup.sdx, sup.sdy) || 1;
            const dx = sup.sdx / len;
            const dy = sup.sdy / len;
            st.vx = Math.max(-180, Math.min(180, st.vx + dx * 950 * dt));
            st.vy = Math.max(-180, Math.min(180, st.vy + dy * 950 * dt));
            st.tilt = Math.max(-0.28, Math.min(0.28, dy * 0.24));
          }
        }

        if (grounded && !overhanging) {
          const damp = Math.exp(-14 * dt);
          st.vx *= damp;
          st.vy *= damp;
          st.tilt = targetTilt;
        }

        if (grounded && !overhanging && Math.hypot(st.vx, st.vy) < 4 && Math.abs(st.vz) < 4) {
          st.vx = 0;
          st.vy = 0;
          st.vz = 0;
          st.tilt = targetTilt;
          st.awake = false;
          if (sup.supportId === null && this.isOverRackDeckZone(st.pos) && Math.abs(st.pos.z - 172.3) < 2) {
            st.onRack = true;
          }
        }
      }

      // 3. Quick-change rack tool gravity, bounce & magnetic rack snap-back
      for (const [key, ts] of this.rackToolState.entries()) {
        if (ts.inRack) continue;
        if (ts.snapBack) {
          const lerp = Math.min(1, dt * 16);
          ts.pos.x += (ts.homeCenterMm.x - ts.pos.x) * lerp;
          ts.pos.y += (ts.homeCenterMm.y - ts.pos.y) * lerp;
          ts.pos.z += (ts.homeCenterMm.z - ts.pos.z) * lerp;
          if (
            Math.hypot(
              ts.pos.x - ts.homeCenterMm.x,
              ts.pos.y - ts.homeCenterMm.y,
              ts.pos.z - ts.homeCenterMm.z
            ) < 1.2
          ) {
            ts.pos = { ...ts.homeCenterMm };
            ts.inRack = true;
            ts.snapBack = false;
          }
          continue;
        }
        if (!ts.awake) continue;

        const sup = getSupport('tool', key, ts.pos, ts.halfFootprint);
        const targetZ = sup.surfaceZ + ts.halfHeight;
        const prevX = ts.pos.x;
        const prevY = ts.pos.y;
        ts.vz -= gravity * dt;
        ts.pos.x += ts.vx * dt;
        ts.pos.y += ts.vy * dt;
        ts.pos.z += ts.vz * dt;
        // Skip rack shelf plate if tool is still dropping cleanly out of its own U-fork slot
        const nearOwnSlot =
          Math.abs(ts.pos.x - ts.homeCenterMm.x) < 68 &&
          Math.abs(ts.pos.y - ts.homeCenterMm.y) < 68;
        this.enforceStaticSolidCollision(ts.pos, ts.halfFootprint, ts.halfHeight, nearOwnSlot);
        if (Math.abs(ts.pos.x - (prevX + ts.vx * dt)) > 0.2) ts.vx *= -0.2;
        if (Math.abs(ts.pos.y - (prevY + ts.vy * dt)) > 0.2) ts.vy *= -0.2;

        let grounded = false;
        if (ts.pos.z <= targetZ) {
          ts.pos.z = targetZ;
          if (ts.vz < -150 && ts.bounces < 2) {
            const e = ts.bounces === 0 ? 0.2 : 0.1;
            ts.vz = -ts.vz * e;
            ts.vx *= 0.55;
            ts.vy *= 0.55;
            ts.bounces++;
          } else {
            ts.vz = 0;
            grounded = true;
          }
        }
        if (grounded) {
          const damp = Math.exp(-16 * dt);
          ts.vx *= damp;
          ts.vy *= damp;
        }
        if (grounded && Math.hypot(ts.vx, ts.vy) < 4 && Math.abs(ts.vz) < 4) {
          ts.vx = 0;
          ts.vy = 0;
          ts.vz = 0;
          ts.awake = false;
        }
      }

      // 4. Unified same-layer XY non-penetration across ALL workpieces AND dropped rack tools
      type BodyRef = {
        kind: 'workpiece' | 'tool';
        id: string;
        pos: Vec3;
        halfH: number;
        halfF: number;
        locked: boolean;
        awake: boolean;
        onRack: boolean;
      };
      const bodies: BodyRef[] = [];
      for (const [id, st] of this.liveWpState.entries()) {
        if (id === this.liveHeldId || st.slidingTargetY !== null || this.isOverChuteZone(st.pos)) continue;
        if (this.propDragState?.kind === 'workpiece' && this.propDragState.id === id) continue;
        const d = this.getLiveWorkpieceDims(id);
        bodies.push({
          kind: 'workpiece',
          id,
          pos: st.pos,
          halfH: d.halfHeight,
          halfF: d.halfFootprint,
          locked: st.onRack,
          awake: st.awake,
          onRack: st.onRack,
        });
      }
      for (const [tk, ts] of this.rackToolState.entries()) {
        if (ts.inRack || ts.snapBack) continue;
        if (this.propDragState?.kind === 'tool' && this.propDragState.id === tk) continue;
        bodies.push({
          kind: 'tool',
          id: tk,
          pos: ts.pos,
          halfH: ts.halfHeight,
          halfF: ts.halfFootprint,
          locked: false,
          awake: ts.awake,
          onRack: false,
        });
      }

      for (let i = 0; i < bodies.length; i++) {
        for (let j = i + 1; j < bodies.length; j++) {
          const a = bodies[i];
          const b = bodies[j];
          if (a.onRack && b.onRack) continue;
          if (Math.abs(a.pos.z - b.pos.z) >= (a.halfH + b.halfH) * 0.78) continue;
          const dx = a.pos.x - b.pos.x;
          const dy = a.pos.y - b.pos.y;
          const dist = Math.hypot(dx, dy);
          const minSep = (a.halfF + b.halfF) * 0.96;
          if (dist < minSep) {
            const nx = dist > 1e-3 ? dx / dist : 1;
            const ny = dist > 1e-3 ? dy / dist : 0;
            const ov = Math.min(6.0, minSep - dist);
            const aMov = !a.locked && (a.awake || b.locked || !b.awake);
            const bMov = !b.locked && (b.awake || a.locked || !a.awake);
            const markAwake = (ref: BodyRef) => {
              if (ref.kind === 'workpiece') {
                const ws = this.liveWpState.get(ref.id);
                if (ws) {
                  ws.awake = true;
                  ws.onRack = false;
                }
              } else {
                const ts = this.rackToolState.get(ref.id as Exclude<ToolData['toolType'], 'none'>);
                if (ts) ts.awake = true;
              }
            };
            if (aMov && bMov) {
              a.pos.x += nx * ov * 0.5;
              a.pos.y += ny * ov * 0.5;
              b.pos.x -= nx * ov * 0.5;
              b.pos.y -= ny * ov * 0.5;
              this.enforceStaticSolidCollision(a.pos, a.halfF, a.halfH);
              this.enforceStaticSolidCollision(b.pos, b.halfF, b.halfH);
              if (ov > 0.25) {
                markAwake(a);
                markAwake(b);
              }
            } else if (aMov) {
              a.pos.x += nx * ov;
              a.pos.y += ny * ov;
              this.enforceStaticSolidCollision(a.pos, a.halfF, a.halfH);
              if (ov > 0.25) markAwake(a);
            } else if (bMov) {
              b.pos.x -= nx * ov;
              b.pos.y -= ny * ov;
              this.enforceStaticSolidCollision(b.pos, b.halfF, b.halfH);
              if (ov > 0.25) markAwake(b);
            }
          }
        }
      }
    }

    // Sync updated poses to Three.js meshes
    let anyActive = this.liveHeldId !== null || this.propDragState !== null;
    for (const [id, st] of this.liveWpState.entries()) {
      if (id === this.liveHeldId) continue;
      if (st.awake || st.slidingTargetY !== null) anyActive = true;
      const mesh = this.workpieceMeshes.get(id);
      if (mesh) {
        mesh.position.copy(robotMmToWorld(st.pos));
        mesh.rotation.set(0, 0, st.tilt);
      }
    }
    for (const key of ['gripper', 'suction', 'glue_pen', 'drill'] as const) {
      const ts = this.rackToolState.get(key);
      if (!ts) continue;
      if (ts.awake || ts.snapBack) anyActive = true;
      this.syncRackToolGroupPos(key);
    }
    if (!anyActive) {
      this.livePhysicsActive = false;
    }
  }

  public applySample(sample: TrajectorySample, allSamples?: TrajectorySample[], currentIndex?: number) {
    this.cylinderManualTarget = null;
    this.propDragState = null;
    this.propDropRing.visible = false;
    this.toolDockRing.visible = false;
    this.resetRackToolPhysics();
    this.livePhysicsActive = false;
    this.liveHeldId = sample.heldWorkpieceId;
    this.livePrevGrip = Boolean(sample.io.do_gripper);
    this.livePrevSuc = Boolean(sample.io.do_suction);
    this.livePrevToolLock = Boolean(sample.io.do_tool_lock);
    this.setJoints(sample.joints);
    this.setActiveTool(sample.activeTool, sample.rackToolsPresent);
    this.setIOVisuals(sample.io);
    const stroke = sample.cylinderStroke ?? (sample.io.do_cylinder ? 1 : 0);
    this.setCylinderStroke(stroke, false);

    const cylOrigin = sceneMeta.stationsRobotMm.cylinderPickOrigin;
    const cylStrokeMm = this.cylinderStrokeM * 1000;
    const rackY = cylOrigin[1] + cylStrokeMm * (1 - stroke);

    for (const [id, pos] of Object.entries(sample.workpiecePositions)) {
      const tilt = sample.workpieceTilts?.[id] ?? 0;
      const mesh = this.workpieceMeshes.get(id);
      if (mesh) {
        mesh.position.copy(robotMmToWorld(pos));
        mesh.rotation.set(0, 0, tilt);
      }
      const st = this.liveWpState.get(id);
      if (st) {
        st.pos = { ...pos };
        st.tilt = tilt;
        st.vx = 0;
        st.vy = 0;
        st.vz = 0;
        st.bounces = 0;
        st.awake = false;
        st.slidingTargetY = null;
        st.onRack =
          id !== sample.heldWorkpieceId &&
          Math.abs(pos.z - 172.3) < 2 &&
          pos.x >= cylOrigin[0] - 24 &&
          pos.x <= cylOrigin[0] + 275 &&
          Math.abs(pos.y - rackY) <= 26;
      }
    }

    if (allSamples && currentIndex !== undefined) {
      this.renderGlueTrace(allSamples, currentIndex);
    }
  }

  public renderFullTrajectoryPreview(samples: TrajectorySample[]) {
    this.clearGroup(this.trajectoryGroup);
    if (samples.length < 2) return;

    const pts: THREE.Vector3[] = [];
    const colors: number[] = [];
    const cMoveJ = new THREE.Color('#38bdf8');
    const cMoveL = new THREE.Color('#22c55e');
    const cMoveC = new THREE.Color('#a855f7');

    for (const s of samples) {
      pts.push(robotMmToWorld(s.tcpBase));
      const c = s.motionType === 'MoveL' ? cMoveL : s.motionType === 'MoveC' ? cMoveC : cMoveJ;
      colors.push(c.r, c.g, c.b);
    }

    const geo = new THREE.BufferGeometry().setFromPoints(pts);
    geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
    const mat = new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.72 });
    const line = new THREE.Line(geo, mat);
    this.trajectoryGroup.add(line);
  }

  public renderGlueTrace(samples: TrajectorySample[], upToIdx: number) {
    this.clearGroup(this.glueTraceGroup);
    const segments: THREE.Vector3[][] = [];
    let current: THREE.Vector3[] = [];

    for (let i = 0; i <= Math.min(upToIdx, samples.length - 1); i++) {
      const s = samples[i];
      if (s.glueDrawing) {
        const p = robotMmToWorld(s.tcpBase);
        p.y += 0.0025; // slightly above board so it never z-fights
        current.push(p);
      } else if (current.length > 1) {
        segments.push(current);
        current = [];
      } else {
        current = [];
      }
    }
    if (current.length > 1) segments.push(current);

    const mat = new THREE.MeshStandardMaterial({
      color: '#ff6b00',
      emissive: '#f97316',
      emissiveIntensity: 0.7,
      roughness: 0.3,
    });

    for (const seg of segments) {
      if (seg.length < 2) continue;
      // Deduplicate closely spaced points
      const filtered: THREE.Vector3[] = [seg[0]];
      for (let i = 1; i < seg.length; i++) {
        if (seg[i].distanceTo(filtered[filtered.length - 1]) > 0.0015) {
          filtered.push(seg[i]);
        }
      }
      if (filtered.length < 2) continue;
      const curve = new THREE.CatmullRomCurve3(filtered);
      const tubeGeo = new THREE.TubeGeometry(curve, Math.max(8, filtered.length * 2), 0.0028, 6, false);
      const tube = new THREE.Mesh(tubeGeo, mat);
      this.glueTraceGroup.add(tube);
    }
  }

  public setErrorMarker(robotPosMm?: [number, number, number]) {
    this.clearGroup(this.errorMarkerGroup);
    this.pulseRing = undefined;
    if (!robotPosMm) return;

    // Render with depthTest:false + vertical warning beacon so collisions under the tabletop remain clearly visible!
    const wPos = robotMmToWorld({ x: robotPosMm[0], y: robotPosMm[1], z: robotPosMm[2] });
    const sphereMat = new THREE.MeshBasicMaterial({
      color: '#ef4444',
      transparent: true,
      opacity: 0.92,
      depthTest: false,
    });
    const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.026, 20, 20), sphereMat);
    sphere.position.copy(wPos);
    sphere.renderOrder = 999;
    this.errorMarkerGroup.add(sphere);

    // Vertical laser pillar rising above tabletop for unmistakable visibility
    const pillar = new THREE.Mesh(
      new THREE.CylinderGeometry(0.005, 0.005, 0.28, 12),
      new THREE.MeshBasicMaterial({ color: '#f87171', transparent: true, opacity: 0.78, depthTest: false })
    );
    pillar.position.set(wPos.x, wPos.y + 0.14, wPos.z);
    pillar.renderOrder = 998;
    this.errorMarkerGroup.add(pillar);

    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.032, 0.052, 28),
      new THREE.MeshBasicMaterial({
        color: '#fca5a5',
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.9,
        depthTest: false,
      })
    );
    ring.position.set(wPos.x, Math.max(wPos.y, BY + 0.14), wPos.z);
    ring.rotation.x = -Math.PI / 2;
    ring.renderOrder = 999;
    this.pulseRing = ring;
    this.errorMarkerGroup.add(ring);
  }

  public clearOverlays() {
    this.clearGroup(this.trajectoryGroup);
    this.clearGroup(this.glueTraceGroup);
    this.setErrorMarker(undefined);
  }

  public flyTo(pos: [number, number, number], target: [number, number, number], durationMs = 520) {
    this.cameraAnim = {
      startMs: performance.now(),
      durationMs,
      fromPos: this.camera.position.clone(),
      toPos: new THREE.Vector3(...pos),
      fromTarget: this.controls.target.clone(),
      toTarget: new THREE.Vector3(...target),
    };
  }

  public setCameraPreset(preset: CameraPresetName) {
    const [bx, by, bz] = sceneMeta.stationsRobotMm.boardCenter;
    const [nx, ny, nz] = sceneMeta.stationsRobotMm.tcpNeedleTip;
    const [pkx, pky, pkz] = sceneMeta.stationsRobotMm.palletPickPos;
    const [plx, ply, plz] = sceneMeta.stationsRobotMm.palletPlaceOrigin;
    const [cx, cy, cz] = sceneMeta.stationsRobotMm.cylinderPickOrigin;

    const boardW = robotMmToWorld({ x: bx, y: by, z: bz });
    const needleW = robotMmToWorld({ x: nx, y: ny, z: nz });
    const pickW = robotMmToWorld({ x: pkx, y: pky, z: pkz });
    const placeW = robotMmToWorld({ x: plx, y: ply, z: plz });
    const cylW = robotMmToWorld({ x: cx + 70, y: cy + 80, z: cz });
    const [rx, ry, rz] = sceneMeta.stationsRobotMm.toolRackSlots.suction;
    const rackW = robotMmToWorld({ x: rx, y: ry, z: rz });

    const presets: Record<CameraPresetName, { pos: [number, number, number]; target: [number, number, number] }> = {
      overview: { pos: [0.95, 1.72, 1.85], target: [0.05, 0.85, -0.05] },
      glue: {
        pos: [boardW.x + 0.34, boardW.y + 0.48, boardW.z + 0.42],
        target: [boardW.x, boardW.y, boardW.z],
      },
      tcp: {
        pos: [needleW.x + 0.22, needleW.y + 0.28, needleW.z + 0.32],
        target: [needleW.x, needleW.y, needleW.z],
      },
      pallet: {
        pos: [placeW.x - 0.28, placeW.y + 0.48, placeW.z + 0.56],
        target: [placeW.x, placeW.y, placeW.z],
      },
      chute: {
        pos: [pickW.x - 0.28, pickW.y + 0.42, pickW.z + 0.46],
        target: [pickW.x, pickW.y, pickW.z],
      },
      cylinder: {
        pos: [cylW.x + 0.16, cylW.y + 0.52, cylW.z + 0.58],
        target: [cylW.x - 0.08, cylW.y - 0.04, cylW.z - 0.04],
      },
      toolrack: {
        pos: [rackW.x + 0.10, rackW.y + 0.32, rackW.z + 0.54],
        target: [rackW.x - 0.02, rackW.y - 0.06, rackW.z],
      },
      grind: {
        pos: [0.06, 1.18, 0.76],
        target: [-0.02, 0.88, 0.30],
      },
      robot: { pos: [0.16, 1.38, 1.15], target: [0.14, 1.04, -0.10] },
      top: { pos: [0.10, 2.35, 0.20], target: [0.10, 0.84, -0.10] },
    };
    const p = presets[preset] || presets.overview;
    this.flyTo(p.pos, p.target, 520);
  }

  private clearGroup(g: THREE.Group) {
    while (g.children.length > 0) {
      const child = g.children[0];
      g.remove(child);
      const m = child as THREE.Mesh;
      if (m.geometry) m.geometry.dispose();
      if (m.material) {
        if (Array.isArray(m.material)) m.material.forEach((mat) => mat.dispose());
        else m.material.dispose();
      }
    }
  }

  private resize() {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    if (w === 0 || h === 0) return;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  private updateLabels() {
    if (this.labelOverlay.style.display === 'none') return;
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    const tmp = new THREE.Vector3();

    for (const item of this.labelElements) {
      tmp.copy(item.worldPos).project(this.camera);
      if (tmp.z > 1) {
        item.el.style.opacity = '0';
      } else {
        const sx = (tmp.x * 0.5 + 0.5) * w;
        const sy = (-tmp.y * 0.5 + 0.5) * h;
        item.el.style.opacity = '1';
        item.el.style.transform = `translate(-50%, -100%) translate(${sx.toFixed(0)}px, ${sy.toFixed(0)}px)`;
      }
    }
  }

  private animate = () => {
    this.animId = requestAnimationFrame(this.animate);
    const nowMs = performance.now();
    const frameDt = Math.min(0.05, Math.max(0.001, (nowMs - this.lastAnimTs) * 0.001));
    this.lastAnimTs = nowMs;
    if (this.cameraAnim) {
      const elapsed = performance.now() - this.cameraAnim.startMs;
      const rawT = Math.min(1, elapsed / this.cameraAnim.durationMs);
      // Cubic ease-out
      const t = 1 - Math.pow(1 - rawT, 3);
      this.camera.position.lerpVectors(this.cameraAnim.fromPos, this.cameraAnim.toPos, t);
      this.controls.target.lerpVectors(this.cameraAnim.fromTarget, this.cameraAnim.toTarget, t);
      if (rawT >= 1) {
        this.cameraAnim = null;
      }
    }
    if (this.jointAnim) {
      const ja = this.jointAnim;
      const elapsed = performance.now() - ja.startMs;
      const rawT = Math.min(1, elapsed / ja.durationMs);
      // Smooth cubic ease-in-out for single-joint +90° rotation
      const t = rawT < 0.5 ? 4 * rawT * rawT * rawT : 1 - Math.pow(-2 * rawT + 2, 3) / 2;
      const curDeg = ja.startDeg + (ja.targetDeg - ja.startDeg) * t;
      const next: JointAngles = [...this.currentJoints] as JointAngles;
      next[ja.jointIdx] = curDeg;
      this.setJoints(next);
      this.syncDragAnchor();
      if (rawT >= 1) {
        let finalDeg = ja.targetDeg;
        if (ja.jointIdx === 5) {
          if (finalDeg > 360) finalDeg -= 360;
          if (finalDeg < -360) finalDeg += 360;
        }
        next[ja.jointIdx] = finalDeg;
        this.jointAnim = null;
        this.setJoints(next);
        this.syncDragAnchor();
        const spec = JOINT_SPECS[ja.jointIdx];
        const info = `单轴旋转：${spec.label} ${spec.partName} (${spec.axis}轴) = ${finalDeg.toFixed(1)}°`;
        this.onArmDraggedCb?.([...this.currentJoints] as JointAngles, info);
      }
    }
    // Smooth pneumatic gripper jaw slide animation (both fallback & 1:1 REAL CAD twin jaws!)
    const gDiff = this.gripperFingerTarget - this.gripperFingerCur;
    if (Math.abs(gDiff) > 0.00015) {
      this.gripperFingerCur += gDiff * 0.24;
      this.gripperFingerL.position.x = -this.gripperFingerCur;
      this.gripperFingerR.position.x = this.gripperFingerCur;
    } else if (this.gripperFingerCur !== this.gripperFingerTarget) {
      this.gripperFingerCur = this.gripperFingerTarget;
      this.gripperFingerL.position.x = -this.gripperFingerCur;
      this.gripperFingerR.position.x = this.gripperFingerCur;
    }
    const jDiff = this.cadJawShiftTarget - this.cadJawShiftCur;
    if (this.cadGripperJawL && this.cadGripperJawR) {
      if (Math.abs(jDiff) > 0.0001) {
        this.cadJawShiftCur += jDiff * 0.24;
      } else {
        this.cadJawShiftCur = this.cadJawShiftTarget;
      }
      // Shift along world X_w (twin jaws lie symmetric across X_w = 0.4245)
      this.cadGripperJawL.position.x = -this.cadJawShiftCur;
      this.cadGripperJawR.position.x = this.cadJawShiftCur;
    }
    // Smooth pneumatic toggle clamp arm rotation (do_clamp)
    const cDiff = this.clampArmTargetRad - this.clampArmCurRad;
    if (Math.abs(cDiff) > 0.002) {
      this.clampArmCurRad += cDiff * 0.18;
      this.clampArmPivot.rotation.x = this.clampArmCurRad;
    } else if (this.clampArmCurRad !== this.clampArmTargetRad) {
      this.clampArmCurRad = this.clampArmTargetRad;
      this.clampArmPivot.rotation.x = this.clampArmCurRad;
    }
    // Spin mounted electric drill chuck & bit when do_drill = 1
    if (this.drillSpinning) {
      for (const sp of this.drillSpinnerGroups) {
        sp.rotation.y += frameDt * 24;
      }
    }
    // Physical 3D cabinet push button press-in / spring-back & E-Stop twist-to-reset animation
    for (const bk of ['stop', 'reset', 'start'] as const) {
      if (this.hmiBtnReleaseAt[bk] > 0 && nowMs >= this.hmiBtnReleaseAt[bk]) {
        this.hmiBtnTargetDepth[bk] = 0;
        this.hmiBtnReleaseAt[bk] = 0;
      }
    }
    for (const bk of ['estop', 'stop', 'reset', 'start'] as const) {
      const diff = this.hmiBtnTargetDepth[bk] - this.hmiBtnDepth[bk];
      if (Math.abs(diff) > 0.0001) {
        this.hmiBtnDepth[bk] += diff * 0.28;
      } else {
        this.hmiBtnDepth[bk] = this.hmiBtnTargetDepth[bk];
      }
      const pv = this.hmiButtonPivots[bk];
      this.hmiButtons[bk].position
        .copy(pv)
        .addScaledVector(this.hmiPanelNormal, -this.hmiBtnDepth[bk]);
    }
    if (this.hmiEStopResetAnimMs > 0) {
      const t = (nowMs - this.hmiEStopResetAnimMs) / 420;
      if (t >= 1) {
        this.hmiEStopTwistRad = 0;
        this.hmiEStopResetAnimMs = 0;
      } else {
        this.hmiEStopTwistRad = Math.sin(t * Math.PI) * 0.78;
      }
      this.hmiButtons.estop.setRotationFromAxisAngle(this.hmiPanelNormal, this.hmiEStopTwistRad);
    } else if (this.hmiEStopTwistRad !== 0) {
      this.hmiEStopTwistRad = 0;
      this.hmiButtons.estop.quaternion.identity();
    }
    if (this.hmiEStopHaloMat) {
      this.hmiEStopHaloMat.color.set(this.hmiState.eStop ? '#ef4444' : '#10b981');
      this.hmiEStopHaloMat.opacity = this.hmiState.eStop
        ? 0.55 + 0.35 * Math.sin(nowMs * 0.009)
        : 0.32;
    }
    if (this.hmiDirty && nowMs - this.hmiLastDrawMs > 60) {
      this.drawCabinetHMICanvas();
    }
    this.controls.update();
    if (this.cylinderManualTarget !== null) {
      const diff = this.cylinderManualTarget - this.cylinderStroke;
      if (Math.abs(diff) <= 0.04) {
        this.setCylinderStroke(this.cylinderManualTarget, true);
      } else {
        this.setCylinderStroke(this.cylinderStroke + Math.sign(diff) * 0.04, true);
      }
    }
    this.stepLiveSandboxPhysics(frameDt);
    if (this.pulseRing) {
      const t = (performance.now() - this.startTimeMs) * 0.001;
      const s = 1 + 0.45 * Math.sin(t * 6);
      this.pulseRing.scale.set(s, s, 1);
    }
    this.renderer.render(this.scene, this.camera);
    this.updateLabels();
  };

  public dispose() {
    cancelAnimationFrame(this.animId);
    this.renderer.dispose();
  }
}
