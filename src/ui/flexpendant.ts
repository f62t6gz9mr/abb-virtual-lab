import type { Diagnostic, IOState, JointAngles, ToolData } from '../rapid/types';
import {
  IRB120_PARAMS,
  checkPoseCollision,
  clampJointsToSafeBoundary,
  forwardKinematics,
  inverseKinematics,
  mat3ToQuat,
  mulMat3,
  quatToMat3,
  rotX,
  rotY,
  rotZ,
} from '../robotics/irb120';
import { BUILTIN_TOOLS, HOME_JOINTS } from '../tasks/experiments';

export interface FlexPendantCallbacks {
  onJointsChanged: (joints: JointAngles) => void;
  onToolChanged: (toolName: string, tool: ToolData) => void;
  onIOChanged: (io: IOState) => void;
  onInsertCode: (snippet: string, isTargetDecl?: boolean) => void;
  onRunProgram: () => void;
  onStopProgram: () => void;
  onPauseProgram: () => void;
  onStepForward: () => void;
  onStepBackward: () => void;
  onPPToMain: () => void;
  onSelectDiagnostic: (diag: Diagnostic) => void;
  onControlStateChanged?: (state: { eStop: boolean; motorsOn: boolean; mode: 'manual' | 'auto'; statusText: string }) => void;
  onClosePendant?: () => void;
}

export class FlexPendantUI {
  private root: HTMLElement;
  private cb: FlexPendantCallbacks;

  private joints: JointAngles = [...HOME_JOINTS] as JointAngles;
  private activeToolName = 'tool_pen';
  private io: IOState = {
    do_suction: false,
    do_gripper: false,
    do_glue: false,
    do_drill: false,
    do_clamp: false,
    do_tool_lock: true,
    do_cylinder: false,
  };

  private mode: 'manual' | 'auto' = 'manual';
  private motorsOn = true;
  private eStop = false;
  private jogMode: 'joint' | 'linear' = 'joint';
  private jointGroup: '1-3' | '4-6' = '1-3';
  private stepMm = 10;
  private stepDeg = 5;
  private speedPct = 100;
  private activeScreen: 'prod' | 'jog' | 'io' | 'log' | 'instr' = 'jog';
  private pendantStyle: 'simple' | 'irc5' = 'simple';
  private abbMenuOpen = false;
  private quicksetOpen = false;
  private coordFrame: 'Base' | 'World' | 'Tool' = 'Base';
  private teachCounter = 1;
  private statusBanner = '就绪 · 电机已开启 (IRB 120)';
  private statusError = false;
  private diagnostics: Diagnostic[] = [];
  private tpLogs: Array<{ line: number; text: string }> = [];
  private execLine = 1;
  private execProgressText = 'PP 在 main() 第 1 行';
  private collisionGuardEnabled = true;

  private jogInterval: number | null = null;
  private joyDragging = false;
  private joyVec = { x: 0, y: 0 };
  private joyRafTimer: number | null = null;

  constructor(container: HTMLElement, callbacks: FlexPendantCallbacks) {
    this.root = container;
    this.cb = callbacks;
    this.render();
  }

  public syncState(state: {
    joints?: JointAngles;
    toolName?: string;
    io?: IOState;
    execLine?: number;
    statusText?: string;
  }) {
    if (state.joints) this.joints = [...state.joints] as JointAngles;
    if (state.toolName && BUILTIN_TOOLS[state.toolName]) this.activeToolName = state.toolName;
    if (state.io) this.io = { ...state.io };
    if (state.execLine !== undefined) this.execLine = state.execLine;
    if (state.statusText) this.execProgressText = state.statusText;
    this.updateLiveReadouts();
  }

  public setDiagnosticsAndLogs(diags: Diagnostic[], logs: Array<{ line: number; text: string }>) {
    this.diagnostics = diags;
    this.tpLogs = logs;
    const firstErr = diags.find((d) => d.severity === 'error');
    if (firstErr) {
      this.statusBanner = `[${firstErr.code}] 第${firstErr.line}行：${firstErr.message}`;
      this.statusError = true;
    } else if (diags.length > 0) {
      this.statusBanner = `通过（含 ${diags.length} 条工艺/安全警告）`;
      this.statusError = false;
    } else {
      this.statusBanner = '仿真通过 · 无报警';
      this.statusError = false;
    }
    this.renderScreenContent();
    this.updateHeaderBar();
  }

  public setCollisionGuardEnabled(enabled: boolean) {
    this.collisionGuardEnabled = enabled;
  }

  public setPendantStyle(style: 'simple' | 'irc5') {
    if (this.pendantStyle === style) return;
    this.pendantStyle = style;
    this.abbMenuOpen = false;
    this.quicksetOpen = false;
    if (style === 'irc5') {
      this.activeScreen = 'prod';
    } else if (this.activeScreen === 'prod') {
      this.activeScreen = 'jog';
    }
    this.render();
  }

  public getControlState() {
    return {
      eStop: this.eStop,
      motorsOn: this.motorsOn,
      mode: this.mode,
      statusText: this.statusBanner,
    };
  }

  public setEStop(triggered: boolean) {
    if (this.eStop === triggered) return;
    this.eStop = triggered;
    if (triggered) {
      this.motorsOn = false;
      this.statusBanner = '[10011] 急停按钮已按下！机器人停止运动，电机断电';
      this.statusError = true;
      this.cb.onStopProgram();
    } else {
      this.motorsOn = true;
      this.statusBanner = '急停已旋转复位 · 电机已重新使能';
      this.statusError = false;
    }
    this.updateHardwareButtons();
    this.updateHeaderBar();
    this.emitControlState();
  }

  public setMotorsOn(on: boolean) {
    if (this.eStop && on) {
      this.flashAlert('请先旋转复位红色急停按钮再开启电机！');
      this.emitControlState();
      return;
    }
    this.motorsOn = on;
    this.statusBanner = on ? '电机已使能 (Motors ON)' : '电机已关闭 (Motors OFF)';
    this.statusError = false;
    this.updateHardwareButtons();
    this.updateHeaderBar();
    this.emitControlState();
  }

  public toggleMode() {
    this.mode = this.mode === 'manual' ? 'auto' : 'manual';
    this.statusBanner = this.mode === 'manual' ? '操作模式：手动 (Manual <250mm/s)' : '操作模式：自动 (Auto 100%)';
    this.statusError = false;
    this.updateHardwareButtons();
    this.updateHeaderBar();
    this.emitControlState();
  }

  private emitControlState() {
    this.cb.onControlStateChanged?.(this.getControlState());
  }

  public getJoints(): JointAngles {
    return [...this.joints] as JointAngles;
  }

  public getActiveTool(): ToolData {
    return BUILTIN_TOOLS[this.activeToolName] || BUILTIN_TOOLS.tool_pen;
  }

  private getCurrentPose() {
    const tool = this.getActiveTool();
    const fk = forwardKinematics(this.joints, tool.tframe);
    const quat = mat3ToQuat(fk.rot);
    return { pos: fk.pos, rot: fk.rot, quat };
  }

  private guardMotion(): boolean {
    if (this.eStop) {
      this.flashAlert('急停已触发！请先旋开红色急停按钮复位。');
      return false;
    }
    if (!this.motorsOn) {
      this.flashAlert('电机未使能！请先按下使能开关（Motors ON）。');
      return false;
    }
    return true;
  }

  private flashAlert(msg: string) {
    this.statusBanner = msg;
    this.statusError = true;
    this.updateHeaderBar();
  }

  private jogJoint(axisIdx: number, deltaDeg: number) {
    if (!this.guardMotion()) return;
    const [min, max] = IRB120_PARAMS.limits[axisIdx];
    const clampedTarget = Math.max(min, Math.min(max, this.joints[axisIdx] + deltaDeg));
    const hitLimit = this.joints[axisIdx] + deltaDeg < min || this.joints[axisIdx] + deltaDeg > max;

    const candidate = [...this.joints] as JointAngles;
    candidate[axisIdx] = Number(clampedTarget.toFixed(2));

    if (this.collisionGuardEnabled) {
      const safe = clampJointsToSafeBoundary(this.joints, candidate, this.getActiveTool().tframe);
      this.joints = safe.joints.map((v) => Number(v.toFixed(2))) as JointAngles;
      if (safe.hitReason) {
        this.flashAlert(`[50204] ${safe.hitReason}`);
      } else if (hitLimit) {
        this.flashAlert(`[50050] 轴 J${axisIdx + 1} 达到软限位 (${min}° ~ ${max}°)`);
      } else {
        this.statusBanner = `手动单轴点动 J${axisIdx + 1} = ${this.joints[axisIdx].toFixed(1)}°`;
        this.statusError = false;
      }
    } else {
      this.joints = candidate;
      if (hitLimit) {
        this.flashAlert(`[50050] 轴 J${axisIdx + 1} 达到软限位 (${min}° ~ ${max}°)`);
      } else {
        this.statusBanner = `手动单轴点动 J${axisIdx + 1} = ${this.joints[axisIdx].toFixed(1)}°`;
        this.statusError = false;
      }
    }
    this.cb.onJointsChanged([...this.joints] as JointAngles);
    this.updateLiveReadouts();
    this.updateHeaderBar();
  }

  private jogLinear(axis: 'x' | 'y' | 'z' | 'rx' | 'ry' | 'rz', sign: 1 | -1) {
    if (!this.guardMotion()) return;
    const tool = this.getActiveTool();
    const fk = forwardKinematics(this.joints, tool.tframe);
    const targetPos = { ...fk.pos };
    let targetRotMat = fk.rot;

    if (axis === 'x' || axis === 'y' || axis === 'z') {
      targetPos[axis] += sign * this.stepMm;
    } else {
      const rad = (sign * this.stepDeg * Math.PI) / 180;
      const dR = axis === 'rx' ? rotX(rad) : axis === 'ry' ? rotY(rad) : rotZ(rad);
      targetRotMat = mulMat3(dR, fk.rot);
    }

    const ik = inverseKinematics(targetPos, mat3ToQuat(targetRotMat), this.joints, tool.tframe);
    if (!ik.ok) {
      this.flashAlert(`[${ik.reason === 'joint_limit' ? '50050' : '50056'}] ${ik.detail}`);
      return;
    }

    if (this.collisionGuardEnabled) {
      const col = checkPoseCollision(ik.joints, tool.tframe);
      if (col.collided) {
        const safe = clampJointsToSafeBoundary(this.joints, ik.joints, tool.tframe);
        this.joints = safe.joints;
        this.flashAlert(`[50204] ${col.reason}`);
        this.cb.onJointsChanged([...this.joints] as JointAngles);
        this.updateLiveReadouts();
        return;
      }
    }

    this.joints = ik.joints;
    this.statusBanner = `线性点动 ${axis.toUpperCase()}${sign > 0 ? '+' : '-'} → (${targetPos.x.toFixed(1)}, ${targetPos.y.toFixed(1)}, ${targetPos.z.toFixed(1)})`;
    this.statusError = false;
    this.cb.onJointsChanged([...this.joints] as JointAngles);
    this.updateLiveReadouts();
    this.updateHeaderBar();
  }

  private teachCurrentTarget() {
    const { pos, quat } = this.getCurrentPose();
    const name = `pTeach${this.teachCounter++}`;
    const decl = `  CONST robtarget ${name} := [[${pos.x.toFixed(1)}, ${pos.y.toFixed(1)}, ${pos.z.toFixed(1)}], [${quat.w.toFixed(4)}, ${quat.x.toFixed(4)}, ${quat.y.toFixed(4)}, ${quat.z.toFixed(4)}], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];`;
    const moveStmt = `    MoveL ${name}, v200, fine, ${this.activeToolName}\\WObj:=wobj0;`;
    this.cb.onInsertCode(`${decl}\n! 已记录示教点 ${name}，可在 PROC main() 中调用：\n! ${moveStmt}`, true);
    this.statusBanner = `已示教取点 ${name} [${pos.x.toFixed(1)}, ${pos.y.toFixed(1)}, ${pos.z.toFixed(1)}] 并插入编辑器`;
    this.statusError = false;
    this.updateHeaderBar();
  }

  private startHoldJog(fn: () => void) {
    fn();
    this.stopHoldJog();
    this.jogInterval = window.setInterval(fn, 90);
  }

  private stopHoldJog() {
    if (this.jogInterval !== null) {
      clearInterval(this.jogInterval);
      this.jogInterval = null;
    }
  }

  private bindPanelDrag() {
    const shell = this.root.querySelector<HTMLElement>('.fp-irc5-shell');
    const topbar = this.root.querySelector<HTMLElement>('#fp-topbar');
    if (!shell || !topbar) return;

    topbar.title = '按住拖动示教器位置（双击恢复右下角默认位置）';

    let dragging = false;
    let startX = 0;
    let startY = 0;
    let origLeft = 0;
    let origTop = 0;
    let hasCustomPos = false;

    const clampToStage = (left: number, top: number) => {
      const parent = this.root.offsetParent as HTMLElement | null;
      const pw = parent ? parent.clientWidth : window.innerWidth;
      const ph = parent ? parent.clientHeight : window.innerHeight;
      const w = this.root.offsetWidth || 616;
      const h = this.root.offsetHeight || 420;
      // Keep the pendant safely reachable inside the viewport stage (allow slight side overhang on narrow screens)
      const minLeft = Math.min(8, pw - 160);
      const maxLeft = Math.max(minLeft, pw - Math.min(w, pw - 16));
      const minTop = 16;
      const maxTop = Math.max(minTop, ph - Math.min(h, ph - 24));
      return {
        left: Math.max(minLeft, Math.min(maxLeft, left)),
        top: Math.max(minTop, Math.min(maxTop, top)),
      };
    };

    const startDrag = (e: PointerEvent) => {
      if (e.button !== 0) return;
      const target = e.target as HTMLElement | null;
      if (!target) return;
      // Allow dragging from #fp-topbar OR empty bezel/shell area, never hijacking buttons/inputs/joystick/screen scroll
      const onTopbar = topbar.contains(target);
      const interactive = target.closest(
        'button, input, select, textarea, option, label, .fp-screen-body, .fp-nav, .fp-joy-well, .fp-prog-cluster, .fp-diamond-pad, .fp-mode-strip, .fp-joy-twist-row, .fp-bottom-status'
      );
      if (interactive && !onTopbar) return;
      if (onTopbar && target.closest('button, input, select, textarea')) return;

      const parent = this.root.offsetParent as HTMLElement | null;
      const parentRect = parent ? parent.getBoundingClientRect() : { left: 0, top: 0 };
      const rect = this.root.getBoundingClientRect();

      dragging = true;
      hasCustomPos = true;
      startX = e.clientX;
      startY = e.clientY;
      origLeft = rect.left - parentRect.left;
      origTop = rect.top - parentRect.top;

      this.root.style.left = `${origLeft}px`;
      this.root.style.top = `${origTop}px`;
      this.root.style.right = 'auto';
      this.root.style.bottom = 'auto';
      this.root.classList.add('is-dragging');
      e.preventDefault();
      shell.setPointerCapture(e.pointerId);
    };

    const onMove = (e: PointerEvent) => {
      if (!dragging) return;
      const clamped = clampToStage(origLeft + (e.clientX - startX), origTop + (e.clientY - startY));
      this.root.style.left = `${clamped.left}px`;
      this.root.style.top = `${clamped.top}px`;
    };

    const onUp = (e: PointerEvent) => {
      if (!dragging) return;
      dragging = false;
      this.root.classList.remove('is-dragging');
      if (shell.hasPointerCapture(e.pointerId)) {
        shell.releasePointerCapture(e.pointerId);
      }
    };

    shell.addEventListener('pointerdown', startDrag);
    shell.addEventListener('pointermove', onMove);
    shell.addEventListener('pointerup', onUp);
    shell.addEventListener('pointercancel', onUp);

    // Double-click title bar to snap back to default bottom-right dock position
    topbar.addEventListener('dblclick', () => {
      hasCustomPos = false;
      this.root.style.left = '';
      this.root.style.top = '';
      this.root.style.right = '';
      this.root.style.bottom = '';
    });

    window.addEventListener('resize', () => {
      if (!hasCustomPos || !this.root.classList.contains('open')) return;
      const curLeft = parseFloat(this.root.style.left) || 0;
      const curTop = parseFloat(this.root.style.top) || 0;
      const clamped = clampToStage(curLeft, curTop);
      this.root.style.left = `${clamped.left}px`;
      this.root.style.top = `${clamped.top}px`;
    });
  }

  private render() {
    const isIrc5 = this.pendantStyle === 'irc5';
    this.root.innerHTML = `
      <div class="fp-shell fp-irc5-shell ${isIrc5 ? 'style-irc5' : 'style-simple'}">
        <button type="button" class="fp-top-estop" id="fp-estop" title="急停按钮 (E-Stop)">
          <span>E-STOP</span>
        </button>

        <div class="fp-screen-bezel ${isIrc5 ? 'irc5-authentic rw6' : ''}">
          <div class="fp-topbar" id="fp-topbar"></div>
          ${
            isIrc5
              ? `<div class="fp-rw6-titlebar" id="fp-rw6-titlebar"></div>
                 <div class="fp-irc5-menu-wrap">
                   <div class="fp-irc5-dropdown rw6-menu ${this.abbMenuOpen ? 'open' : ''}" id="fp-abb-menu">
                     <button type="button" class="fp-abb-item" data-tab="prod"><span class="rw6-m-ico">▣</span> 自动生产窗口</button>
                     <button type="button" class="fp-abb-item" data-tab="jog"><span class="rw6-m-ico">✛</span> 手动操纵</button>
                     <button type="button" class="fp-abb-item" data-tab="instr"><span class="rw6-m-ico">▤</span> 程序编辑器</button>
                     <button type="button" class="fp-abb-item" data-tab="io"><span class="rw6-m-ico">⇄</span> 输入和输出</button>
                     <button type="button" class="fp-abb-item" data-tab="log"><span class="rw6-m-ico">ⓘ</span> 事件日志</button>
                   </div>
                 </div>`
              : `<div class="fp-nav">
                   <button class="fp-nav-btn ${this.activeScreen === 'jog' ? 'active' : ''}" data-tab="jog">手动操纵</button>
                   <button class="fp-nav-btn ${this.activeScreen === 'io' ? 'active' : ''}" data-tab="io">输入输出 I/O</button>
                   <button class="fp-nav-btn ${this.activeScreen === 'instr' ? 'active' : ''}" data-tab="instr">添加指令</button>
                   <button class="fp-nav-btn ${this.activeScreen === 'log' ? 'active' : ''}" data-tab="log">事件日志</button>
                 </div>`
          }
          <div class="fp-screen-body" id="fp-screen-body"></div>
          ${isIrc5 ? `<div class="fp-rw6-softkeys" id="fp-rw6-softkeys"></div>` : ''}
          ${isIrc5 ? `<div class="fp-rw6-qs-pop ${this.quicksetOpen ? 'open' : ''}" id="fp-irc5-quickset"></div>` : ''}
          <div class="fp-bottom-status" id="fp-bottom-status"></div>
        </div>

        <!-- 1:1 ABB IRC5 FlexPendant (DSQC 679) Right Hardware Panel -->
        <div class="fp-hardware-side fp-irc5-right">
          <!-- Top-right 4 Programmable Shortcut Keys (-, =, ≡, ≣) -->
          <div class="fp-prog-cluster">
            <button type="button" class="fp-round-key dark k1 active-led" id="fp-motors" title="快捷键 1 (-)：电机使能 ON/OFF">
              <span class="k-bars"><i></i></span>
            </button>
            <button type="button" class="fp-round-key dark k2" id="fp-mode" title="快捷键 2 (=)：切换 手动 / 自动 模式">
              <span class="k-bars"><i></i><i></i></span>
            </button>
            <button type="button" class="fp-round-key dark k3" id="fp-pp" title="快捷键 3 (≡)：程序指针 PP 回零">
              <span class="k-bars"><i></i><i></i><i></i></span>
            </button>
            <button type="button" class="fp-round-key dark k4" id="fp-quick-home" title="快捷键 4 (≣)：快速回安全原点 jHome">
              <span class="k-bars"><i></i><i></i><i></i><i></i></span>
            </button>
          </div>

          <!-- Middle: Ice-blue curved Motion Strip + Recessed 3D Concentric Joystick -->
          <div class="fp-mid-hardware">
            <div class="fp-mode-strip">
              <button type="button" class="fp-round-key dark" id="fp-key-unit" title="机械单元 · 快速切换末端工具">
                <svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M5 19h14"/><path d="M7 19v-5l4-5 5 2 3-2"/><circle cx="11" cy="9" r="1.5"/></svg>
              </button>
              <button type="button" class="fp-round-key light" id="fp-key-linear" title="线性点动 (XYZ)">
                <svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 4v16"/><path d="M4 12h16"/><path d="M9 7l3-3 3 3"/><path d="M17 9l3 3-3 3"/></svg>
              </button>
              <button type="button" class="fp-round-key light active-mode" id="fp-key-axes" title="单轴点动：点击切换 1-3 轴 / 4-6 轴">
                <span class="fp-axes-glyph" id="fp-axes-glyph">1-3</span>
              </button>
              <button type="button" class="fp-round-key dark" id="fp-key-inc" title="增量步进切换 (细微 / 中速 / 快速)">
                <span class="fp-inc-dots"><i></i><i></i><i></i></span>
              </button>
            </div>

            <div class="fp-joystick-well-wrap">
              <div class="fp-joy-well" id="fp-joy-well" title="按住向任意方向拖动摇杆连续点动机械臂">
                <div class="fp-joy-ring-guide"></div>
                <div class="fp-joy-stick" id="fp-joy-stick">
                  <div class="fp-joy-cap"></div>
                </div>
              </div>
              <div class="fp-joy-twist-row">
                <button type="button" class="fp-twist-btn" data-joy="zdown" title="摇杆左旋 / Z- / J3-">↺</button>
                <span class="fp-joy-axis-tag" id="fp-joy-label">J1-3</span>
                <button type="button" class="fp-twist-btn" data-joy="zup" title="摇杆右旋 / Z+ / J3+">↻</button>
              </div>
            </div>
          </div>

          <!-- Bottom 4 Diamond Program Control Keys (▶, ⏮, ⏭, ■) -->
          <div class="fp-diamond-pad">
            <button type="button" class="fp-round-key light d-top" id="fp-play" title="启动程序 (Start)">▶</button>
            <button type="button" class="fp-round-key light d-left" id="fp-stepb" title="单步后退 (Step Back)">⏮</button>
            <button type="button" class="fp-round-key light d-right" id="fp-stepf" title="单步前进 (Step Forward)">⏭</button>
            <button type="button" class="fp-round-key dark d-bottom" id="fp-stop" title="停止程序 (Stop)">■</button>
          </div>
        </div>
      </div>
    `;

    this.bindPanelDrag();

    // Bind tabs (simple nav OR authentic ABB IRC5 dropdown menu)
    this.root.querySelectorAll<HTMLButtonElement>('[data-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.activeScreen = btn.dataset.tab as typeof this.activeScreen;
        this.abbMenuOpen = false;
        this.root.querySelector('#fp-abb-menu')?.classList.remove('open');
        this.root.querySelectorAll('.fp-nav-btn').forEach((b) => {
          b.classList.toggle('active', b === btn);
        });
        this.renderScreenContent();
        this.updateHeaderBar();
      });
    });

    // Hardware buttons
    const estopBtn = this.root.querySelector<HTMLButtonElement>('#fp-estop')!;
    estopBtn.addEventListener('click', () => {
      this.setEStop(!this.eStop);
    });

    this.root.querySelector<HTMLButtonElement>('#fp-motors')!.addEventListener('click', () => {
      this.setMotorsOn(!this.motorsOn);
    });

    this.root.querySelector<HTMLButtonElement>('#fp-mode')!.addEventListener('click', () => {
      this.toggleMode();
    });

    this.root.querySelector<HTMLButtonElement>('#fp-quick-home')!.addEventListener('click', () => {
      if (!this.guardMotion()) return;
      this.joints = [...HOME_JOINTS] as JointAngles;
      this.statusBanner = '已返回安全原点 jHome';
      this.statusError = false;
      this.cb.onJointsChanged([...this.joints] as JointAngles);
      this.updateLiveReadouts();
      this.updateHeaderBar();
    });

    this.root.querySelector<HTMLButtonElement>('#fp-key-unit')!.addEventListener('click', () => {
      const toolKeys = Object.keys(BUILTIN_TOOLS);
      const nextIdx = (toolKeys.indexOf(this.activeToolName) + 1) % toolKeys.length;
      this.activeToolName = toolKeys[nextIdx];
      this.statusBanner = `机械单元快换工具：${this.activeToolName}`;
      this.statusError = false;
      this.cb.onToolChanged(this.activeToolName, this.getActiveTool());
      this.updateLiveReadouts();
      this.updateHeaderBar();
    });

    this.root.querySelector<HTMLButtonElement>('#fp-key-linear')!.addEventListener('click', () => {
      this.jogMode = 'linear';
      this.statusBanner = '动作模式：线性点动 (XYZ)';
      this.statusError = false;
      this.updateHardwareButtons();
      this.updateHeaderBar();
      this.renderScreenContent();
    });

    this.root.querySelector<HTMLButtonElement>('#fp-key-axes')!.addEventListener('click', () => {
      if (this.jogMode === 'joint') {
        this.jointGroup = this.jointGroup === '1-3' ? '4-6' : '1-3';
      } else {
        this.jogMode = 'joint';
      }
      this.statusBanner = `动作模式：单轴点动 (${this.jointGroup === '1-3' ? 'J1~J3' : 'J4~J6'})`;
      this.statusError = false;
      this.updateHardwareButtons();
      this.updateHeaderBar();
      this.renderScreenContent();
    });

    this.root.querySelector<HTMLButtonElement>('#fp-key-inc')!.addEventListener('click', () => {
      const steps = [
        { mm: 2, deg: 1, label: '细微 (2mm / 1°)' },
        { mm: 10, deg: 5, label: '中速 (10mm / 5°)' },
        { mm: 25, deg: 10, label: '快速 (25mm / 10°)' },
      ];
      const curIdx = steps.findIndex((s) => s.mm === this.stepMm);
      const next = steps[(curIdx + 1) % steps.length];
      this.stepMm = next.mm;
      this.stepDeg = next.deg;
      this.statusBanner = `增量步进：${next.label}`;
      this.statusError = false;
      this.updateHeaderBar();
      this.renderScreenContent();
    });

    // Interactive draggable 3D analog joystick
    const well = this.root.querySelector<HTMLElement>('#fp-joy-well')!;
    const stick = this.root.querySelector<HTMLElement>('#fp-joy-stick')!;
    const maxRadius = 22;

    const updateStickPos = (clientX: number, clientY: number) => {
      const rect = well.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      let dx = clientX - cx;
      let dy = clientY - cy;
      const dist = Math.hypot(dx, dy);
      if (dist > maxRadius) {
        dx = (dx / dist) * maxRadius;
        dy = (dy / dist) * maxRadius;
      }
      stick.style.transform = `translate(${dx.toFixed(1)}px, ${dy.toFixed(1)}px)`;
      this.joyVec = { x: dx / maxRadius, y: dy / maxRadius };
    };

    const tickJoystick = () => {
      if (!this.joyDragging) return;
      const { x, y } = this.joyVec;
      if (Math.abs(x) > 0.28 || Math.abs(y) > 0.28) {
        if (this.jogMode === 'linear') {
          if (Math.abs(x) >= Math.abs(y)) this.jogLinear('y', x > 0 ? -1 : 1);
          else this.jogLinear('x', y < 0 ? 1 : -1);
        } else if (this.jointGroup === '1-3') {
          if (Math.abs(x) >= Math.abs(y)) this.jogJoint(0, (x > 0 ? -1 : 1) * this.stepDeg * 0.7);
          else this.jogJoint(1, (y < 0 ? 1 : -1) * this.stepDeg * 0.7);
        } else {
          if (Math.abs(x) >= Math.abs(y)) this.jogJoint(3, (x > 0 ? 1 : -1) * this.stepDeg * 0.8);
          else this.jogJoint(4, (y < 0 ? 1 : -1) * this.stepDeg * 0.8);
        }
      }
    };

    const releaseStick = () => {
      if (!this.joyDragging) return;
      this.joyDragging = false;
      this.joyVec = { x: 0, y: 0 };
      stick.style.transform = 'translate(0px, 0px)';
      stick.classList.remove('grabbed');
      if (this.joyRafTimer !== null) {
        clearInterval(this.joyRafTimer);
        this.joyRafTimer = null;
      }
    };

    well.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (!this.guardMotion()) return;
      this.joyDragging = true;
      stick.classList.add('grabbed');
      well.setPointerCapture(e.pointerId);
      updateStickPos(e.clientX, e.clientY);
      tickJoystick();
      this.joyRafTimer = window.setInterval(tickJoystick, 85);
    });
    well.addEventListener('pointermove', (e) => {
      if (!this.joyDragging) return;
      updateStickPos(e.clientX, e.clientY);
    });
    well.addEventListener('pointerup', releaseStick);
    well.addEventListener('pointercancel', releaseStick);

    // Twist Z / J3 / J6 buttons
    this.root.querySelectorAll<HTMLButtonElement>('[data-joy]').forEach((btn) => {
      const dir = btn.dataset.joy!;
      const doStep = () => {
        if (this.jogMode === 'linear') {
          if (dir === 'zup') this.jogLinear('z', 1);
          if (dir === 'zdown') this.jogLinear('z', -1);
        } else {
          const ax = this.jointGroup === '1-3' ? 2 : 5;
          if (dir === 'zup') this.jogJoint(ax, this.stepDeg);
          if (dir === 'zdown') this.jogJoint(ax, -this.stepDeg);
        }
      };
      btn.addEventListener('mousedown', () => this.startHoldJog(doStep));
      btn.addEventListener('mouseup', () => this.stopHoldJog());
      btn.addEventListener('mouseleave', () => this.stopHoldJog());
    });

    this.root.querySelector('#fp-play')!.addEventListener('click', () => {
      if (!this.guardMotion()) return;
      this.cb.onRunProgram();
    });
    this.root.querySelector('#fp-stop')!.addEventListener('click', () => this.cb.onStopProgram());
    this.root.querySelector('#fp-stepf')!.addEventListener('click', () => this.cb.onStepForward());
    this.root.querySelector('#fp-stepb')!.addEventListener('click', () => this.cb.onStepBackward());
    this.root.querySelector('#fp-pp')!.addEventListener('click', () => {
      this.statusBanner = '程序指针 PP 已复位至 main() 第 1 行';
      this.statusError = false;
      this.cb.onPPToMain();
      this.updateHeaderBar();
    });

    this.updateHardwareButtons();
    this.updateHeaderBar();
    this.renderScreenContent();
  }

  private updateHardwareButtons() {
    this.root.querySelector('#fp-estop')?.classList.toggle('triggered', this.eStop);
    this.root.querySelector('#fp-motors')?.classList.toggle('active-led', this.motorsOn && !this.eStop);
    this.root.querySelector('#fp-mode')?.classList.toggle('active-led', this.mode === 'auto');
    this.root.querySelector('#fp-key-linear')?.classList.toggle('active-mode', this.jogMode === 'linear');
    this.root.querySelector('#fp-key-axes')?.classList.toggle('active-mode', this.jogMode === 'joint');
    const axesGlyph = this.root.querySelector<HTMLElement>('#fp-axes-glyph');
    if (axesGlyph) axesGlyph.textContent = this.jointGroup;
    const joyLabel = this.root.querySelector<HTMLElement>('#fp-joy-label');
    if (joyLabel) {
      joyLabel.textContent =
        this.jogMode === 'linear' ? 'XYZ' : this.jointGroup === '1-3' ? 'J1-3' : 'J4-6';
    }
  }

  private updateHeaderBar() {
    const bar = this.root.querySelector<HTMLElement>('#fp-topbar');
    const isIrc5 = this.pendantStyle === 'irc5';
    const pageTitleMap: Record<typeof this.activeScreen, string> = {
      prod: '自动生产窗口 : T_ROB1 内的<MainModule>',
      jog: '手动操纵 : ROB_1',
      instr: '程序编辑器 : T_ROB1 / MainModule',
      io: '输入和输出 : 全部信号',
      log: '事件日志 : 全部',
    };
    const tabShortMap: Record<typeof this.activeScreen, string> = {
      prod: '自动生...',
      jog: '手动操...',
      instr: '程序编...',
      io: '输入输...',
      log: '事件日...',
    };

    if (bar) {
      if (isIrc5) {
        const motorText = this.eStop ? '急停触发' : this.motorsOn ? '电机开启' : '电机关闭';
        const runSub = this.eStop
          ? '已急停 (请旋转复位)'
          : `已停止 (速度 ${this.speedPct}%)`;
        bar.innerHTML = `
          <div class="rw6-topbar">
            <button type="button" class="rw6-menu-btn" id="fp-abb-btn" title="ABB 主菜单">
              <svg width="20" height="16" viewBox="0 0 24 18" fill="none"><path d="M2 3h13M2 9h13M2 15h13" stroke="#1f5f68" stroke-width="2.6" stroke-linecap="square"/><path d="M17.5 6.5l3 3.5 3-3.5" stroke="#1f5f68" stroke-width="2" fill="none" stroke-linecap="round" stroke-linejoin="round"/></svg>
            </button>
            <button type="button" class="rw6-info-btn" id="fp-rw6-info" title="查看事件日志">
              <svg width="22" height="22" viewBox="0 0 24 24" fill="none"><rect x="2" y="2" width="12" height="10" rx="2" stroke="#7c2d3a" stroke-width="1.6" fill="#fff"/><text x="8" y="10" font-size="8" font-weight="800" text-anchor="middle" fill="#7c2d3a">i</text><circle cx="15" cy="12" r="3.2" stroke="#7c2d3a" stroke-width="1.4" fill="#fff"/><path d="M9.5 21c.6-3.2 2.8-5 5.5-5s4.9 1.8 5.5 5" stroke="#7c2d3a" stroke-width="1.4" fill="#fff"/></svg>
            </button>
            <div class="rw6-status-box">
              <div class="rw6-status-col" id="fp-rw6-mode" title="点击切换 手动/自动">
                <div class="rw6-s-top">${this.mode === 'manual' ? '手动' : '自动'}</div>
                <div class="rw6-s-sub">ADMIN</div>
              </div>
              <div class="rw6-status-col right ${this.eStop ? 'is-estop' : ''}" id="fp-pill-motor" title="点击切换电机使能">
                <div class="rw6-s-top">${motorText}</div>
                <div class="rw6-s-sub">${runSub}</div>
              </div>
              <span class="rw6-pp-glyph" title="程序指针">⇳</span>
            </div>
            <button type="button" class="rw6-close-btn" id="fp-rw6-close" title="关闭示教器窗口">
              <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="#1f5f68" stroke-width="2.6" stroke-linecap="square"><path d="M5 5l14 14M19 5L5 19"/></svg>
            </button>
          </div>
        `;
        bar.querySelector('#fp-abb-btn')?.addEventListener('click', (e) => {
          e.stopPropagation();
          this.quicksetOpen = false;
          this.root.querySelector('#fp-irc5-quickset')?.classList.remove('open');
          this.abbMenuOpen = !this.abbMenuOpen;
          this.root.querySelector('#fp-abb-menu')?.classList.toggle('open', this.abbMenuOpen);
        });
        bar.querySelector('#fp-rw6-info')?.addEventListener('click', () => {
          this.activeScreen = 'log';
          this.updateHeaderBar();
          this.renderScreenContent();
        });
        bar.querySelector('#fp-rw6-mode')?.addEventListener('click', () => this.toggleMode());
        bar.querySelector('#fp-pill-motor')?.addEventListener('click', () => this.setMotorsOn(!this.motorsOn));
        bar.querySelector('#fp-rw6-close')?.addEventListener('click', () => this.cb.onClosePendant?.());
      } else {
        bar.innerHTML = `
          <div class="fp-brand"><span class="abb-red">ABB</span> IRC5 FlexPendant</div>
          <div class="fp-pills">
            <span class="fp-pill ${this.motorsOn && !this.eStop ? 'ok' : 'err'}">${this.eStop ? 'E-STOP' : this.motorsOn ? '电机 ON' : '电机 OFF'}</span>
            <span class="fp-pill">${this.mode === 'manual' ? '手动' : '自动'}</span>
            <span class="fp-pill">${this.activeToolName}</span>
          </div>
        `;
      }
    }

    const titleEl = this.root.querySelector<HTMLElement>('#fp-rw6-titlebar');
    if (titleEl && isIrc5) {
      titleEl.innerHTML = `<span class="rw6-win-ico">▣</span><span>${pageTitleMap[this.activeScreen]}</span>`;
    }

    const softEl = this.root.querySelector<HTMLElement>('#fp-rw6-softkeys');
    if (softEl && isIrc5) {
      const keysHtml =
        this.activeScreen === 'prod'
          ? `<button type="button" class="rw6-sk" data-sk="load">加载程序...</button>
             <button type="button" class="rw6-sk" data-sk="pp">PP 移至 Main</button>
             <span class="rw6-sk-spacer"></span>
             <button type="button" class="rw6-sk muted" data-sk="debug">调试</button>
             <span class="rw6-sk-up">▲</span>`
          : this.activeScreen === 'jog'
            ? `<button type="button" class="rw6-sk" data-sk="teach">示教位置</button>
               <button type="button" class="rw6-sk" data-sk="home">转到原点</button>
               <span class="rw6-sk-spacer"></span>
               <button type="button" class="rw6-sk muted" data-sk="debug">调试</button>
               <span class="rw6-sk-up">▲</span>`
            : this.activeScreen === 'io'
              ? `<button type="button" class="rw6-sk" data-sk="refresh">刷新</button>
                 <span class="rw6-sk-spacer"></span>
                 <button type="button" class="rw6-sk muted" data-sk="prod">返回生产</button>
                 <span class="rw6-sk-up">▲</span>`
              : `<button type="button" class="rw6-sk" data-sk="prod">自动生产窗口</button>
                 <span class="rw6-sk-spacer"></span>
                 <button type="button" class="rw6-sk muted" data-sk="pp">PP 移至 Main</button>
                 <span class="rw6-sk-up">▲</span>`;
      softEl.innerHTML = keysHtml;
      softEl.querySelectorAll<HTMLButtonElement>('[data-sk]').forEach((b) => {
        b.addEventListener('click', () => {
          const sk = b.dataset.sk;
          if (sk === 'pp') {
            this.cb.onPPToMain();
            this.statusBanner = '程序指针 PP 已移至 Main';
            this.updateHeaderBar();
            this.renderScreenContent();
          } else if (sk === 'load') {
            if (!this.guardMotion()) return;
            this.cb.onRunProgram();
          } else if (sk === 'debug') {
            this.activeScreen = 'instr';
            this.updateHeaderBar();
            this.renderScreenContent();
          } else if (sk === 'prod') {
            this.activeScreen = 'prod';
            this.updateHeaderBar();
            this.renderScreenContent();
          } else if (sk === 'teach') {
            this.teachCurrentTarget();
          } else if (sk === 'home') {
            if (!this.guardMotion()) return;
            this.joints = [...HOME_JOINTS] as JointAngles;
            this.cb.onJointsChanged([...this.joints] as JointAngles);
            this.updateLiveReadouts();
          } else if (sk === 'refresh') {
            this.renderScreenContent();
          }
        });
      });
    }

    const qs = this.root.querySelector<HTMLElement>('#fp-irc5-quickset');
    if (qs && isIrc5) {
      qs.innerHTML = `
        <div class="rw6-qs-title">快速设置 (Quickset)</div>
        <button type="button" class="rw6-qs-row" data-qs="mode"><span>运动模式</span><b>${this.jogMode === 'linear' ? '线性 XYZ' : this.jointGroup === '1-3' ? '轴 1-3' : '轴 4-6'}</b></button>
        <button type="button" class="rw6-qs-row" data-qs="coord"><span>坐标系</span><b>${this.coordFrame}</b></button>
        <button type="button" class="rw6-qs-row" data-qs="tool"><span>工具</span><b>${this.activeToolName}</b></button>
        <button type="button" class="rw6-qs-row" data-qs="inc"><span>增量</span><b>${this.stepMm} mm / ${this.stepDeg}°</b></button>
        <button type="button" class="rw6-qs-row" data-qs="speed"><span>速度倍率</span><b>${this.speedPct}%</b></button>
      `;
      qs.querySelectorAll<HTMLButtonElement>('[data-qs]').forEach((b) => {
        b.addEventListener('click', () => {
          const act = b.dataset.qs;
          if (act === 'mode') {
            if (this.jogMode === 'joint' && this.jointGroup === '1-3') this.jointGroup = '4-6';
            else if (this.jogMode === 'joint' && this.jointGroup === '4-6') this.jogMode = 'linear';
            else {
              this.jogMode = 'joint';
              this.jointGroup = '1-3';
            }
          } else if (act === 'coord') {
            const order: Array<typeof this.coordFrame> = ['Base', 'World', 'Tool'];
            this.coordFrame = order[(order.indexOf(this.coordFrame) + 1) % order.length];
          } else if (act === 'tool') {
            const toolKeys = Object.keys(BUILTIN_TOOLS);
            this.activeToolName = toolKeys[(toolKeys.indexOf(this.activeToolName) + 1) % toolKeys.length];
            this.cb.onToolChanged(this.activeToolName, this.getActiveTool());
          } else if (act === 'inc') {
            const nextMm = this.stepMm === 2 ? 10 : this.stepMm === 10 ? 25 : 2;
            this.stepMm = nextMm;
            this.stepDeg = nextMm === 2 ? 1 : nextMm === 10 ? 5 : 10;
          } else if (act === 'speed') {
            this.speedPct = this.speedPct === 100 ? 50 : this.speedPct === 50 ? 25 : 100;
          }
          this.updateHardwareButtons();
          this.updateHeaderBar();
          this.renderScreenContent();
        });
      });
    }

    const bottom = this.root.querySelector<HTMLElement>('#fp-bottom-status');
    if (bottom) {
      bottom.className = `fp-bottom-status ${this.statusError ? 'is-error' : ''} ${isIrc5 ? 'rw6-taskbar' : ''}`;
      if (isIrc5) {
        bottom.innerHTML = `
          <button type="button" class="rw6-win-tab" id="fp-rw6-tab" title="当前活动窗口">
            <span class="rw6-win-ico">▣</span>
            <span>${tabShortMap[this.activeScreen]}</span>
          </button>
          <span class="rw6-task-spacer"></span>
          <button type="button" class="rw6-gears-btn" id="fp-rw6-gears" title="快速设置 (Quickset)">
            <svg width="24" height="18" viewBox="0 0 28 20" fill="none" stroke="#2d7b85" stroke-width="1.7"><circle cx="10" cy="11" r="4.2"/><path d="M10 4.5v2M10 15.5v2M3.5 11h2M14.5 11h2M5.4 6.4l1.4 1.4M13.2 14.2l1.4 1.4M14.6 6.4l-1.4 1.4M6.8 14.2l-1.4 1.4"/><circle cx="20.5" cy="7.5" r="3"/><path d="M20.5 3v1.4M20.5 10.6V12M16 7.5h1.4M23.6 7.5H25"/></svg>
          </button>
        `;
        bottom.querySelector('#fp-rw6-tab')?.addEventListener('click', () => {
          this.activeScreen = this.activeScreen === 'prod' ? 'jog' : 'prod';
          this.updateHeaderBar();
          this.renderScreenContent();
        });
        bottom.querySelector('#fp-rw6-gears')?.addEventListener('click', (e) => {
          e.stopPropagation();
          this.abbMenuOpen = false;
          this.root.querySelector('#fp-abb-menu')?.classList.remove('open');
          this.quicksetOpen = !this.quicksetOpen;
          this.root.querySelector('#fp-irc5-quickset')?.classList.toggle('open', this.quicksetOpen);
        });
      } else {
        bottom.innerHTML = `
          <span class="fp-status-msg" title="${this.statusBanner}">${this.statusBanner}</span>
          <span class="fp-pp-info">行 ${this.execLine}</span>
        `;
      }
    }
  }

  private renderScreenContent() {
    const body = this.root.querySelector<HTMLElement>('#fp-screen-body');
    if (!body) return;

    if (this.activeScreen === 'prod') {
      const hasPP = this.execLine >= 1 && Boolean(this.execProgressText);
      const { pos } = this.getCurrentPose();
      body.innerHTML = `
        <div class="rw6-prod-canvas">
          ${
            !hasPP
              ? `<div class="rw6-no-pp">程序指针不可用</div>`
              : `<div class="rw6-pp-hint">▶ 当前行 ${this.execLine} · ${this.execProgressText || this.statusBanner}</div>
                 <div class="rw6-prod-meta">
                   <div><span>任务</span><b>T_ROB1</b></div>
                   <div><span>工具</span><b>${this.activeToolName}</b></div>
                   <div><span>TCP (mm)</span><b>${pos.x.toFixed(1)}, ${pos.y.toFixed(1)}, ${pos.z.toFixed(1)}</b></div>
                 </div>`
          }
        </div>
      `;
      return;
    }

    if (this.activeScreen === 'jog') {
      const { pos, quat } = this.getCurrentPose();
      body.innerHTML = `
        <div class="fp-jog-controls">
          <div class="fp-row-inline">
            <label>当前工具
              <select id="fp-tool-select">
                ${Object.values(BUILTIN_TOOLS)
                  .map((t) => `<option value="${t.name}" ${t.name === this.activeToolName ? 'selected' : ''}>${t.name}</option>`)
                  .join('')}
              </select>
            </label>
            <label>步进增量
              <select id="fp-step-select">
                <option value="2" ${this.stepMm === 2 ? 'selected' : ''}>微动 (2mm / 1°)</option>
                <option value="10" ${this.stepMm === 10 ? 'selected' : ''}>中速 (10mm / 5°)</option>
                <option value="25" ${this.stepMm === 25 ? 'selected' : ''}>快速 (25mm / 10°)</option>
              </select>
            </label>
          </div>

          <div class="fp-tcp-card" id="fp-tcp-readout">
            <div><span>X</span><b>${pos.x.toFixed(1)}</b></div>
            <div><span>Y</span><b>${pos.y.toFixed(1)}</b></div>
            <div><span>Z</span><b>${pos.z.toFixed(1)}</b></div>
            <div><span>q1..4</span><b class="small">${quat.w.toFixed(2)}, ${quat.x.toFixed(2)}, ${quat.y.toFixed(2)}, ${quat.z.toFixed(2)}</b></div>
          </div>

          <div class="fp-subtabs">
            <button class="fp-subtab ${this.jogMode === 'joint' ? 'active' : ''}" id="fp-mode-joint">单轴点动 (J1~J6)</button>
            <button class="fp-subtab ${this.jogMode === 'linear' ? 'active' : ''}" id="fp-mode-linear">线性点动 (XYZ / 姿态)</button>
          </div>

          ${
            this.jogMode === 'joint'
              ? `<div class="fp-joints-list">
                  ${IRB120_PARAMS.limits
                    .map(
                      ([min, max], i) => `
                    <div class="fp-joint-row">
                      <span class="fp-jname">J${i + 1}</span>
                      <button class="fp-jbtn" data-jaxis="${i}" data-dir="-1">−</button>
                      <input type="range" class="fp-jslider" data-jslider="${i}" min="${min}" max="${max}" step="0.5" value="${this.joints[i].toFixed(1)}" />
                      <button class="fp-jbtn" data-jaxis="${i}" data-dir="1">+</button>
                      <span class="fp-jval" id="fp-jval-${i}">${this.joints[i].toFixed(1)}°</span>
                    </div>`
                    )
                    .join('')}
                </div>`
              : `<div class="fp-linear-grid">
                  ${(['x', 'y', 'z', 'rx', 'ry', 'rz'] as const)
                    .map(
                      (ax) => `
                    <div class="fp-lin-item">
                      <span>${ax.toUpperCase()}</span>
                      <button class="fp-lin-btn" data-lin="${ax}" data-sign="-1">−</button>
                      <button class="fp-lin-btn" data-lin="${ax}" data-sign="1">+</button>
                    </div>`
                    )
                    .join('')}
                </div>`
          }

          <div class="fp-action-bar">
            <button class="fp-act-btn primary" id="fp-teach-btn"><svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.1" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="3"/><path d="M12 2v3"/><path d="M12 19v3"/><path d="M2 12h3"/><path d="M19 12h3"/></svg> 示教取点 (Teach)</button>
            <button class="fp-act-btn" id="fp-home-btn"><svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="m3 9 9-7 9 7v11a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2z"/><polyline points="9 22 9 12 15 12 15 22"/></svg> 回原点 jHome</button>
          </div>
        </div>
      `;

      body.querySelector<HTMLSelectElement>('#fp-tool-select')!.addEventListener('change', (e) => {
        this.activeToolName = (e.target as HTMLSelectElement).value;
        this.cb.onToolChanged(this.activeToolName, this.getActiveTool());
        this.updateLiveReadouts();
        this.updateHeaderBar();
      });

      body.querySelector<HTMLSelectElement>('#fp-step-select')!.addEventListener('change', (e) => {
        const v = Number((e.target as HTMLSelectElement).value);
        this.stepMm = v;
        this.stepDeg = v === 2 ? 1 : v === 10 ? 5 : 10;
      });

      body.querySelector('#fp-mode-joint')!.addEventListener('click', () => {
        this.jogMode = 'joint';
        this.updateHardwareButtons();
        this.renderScreenContent();
      });
      body.querySelector('#fp-mode-linear')!.addEventListener('click', () => {
        this.jogMode = 'linear';
        this.updateHardwareButtons();
        this.renderScreenContent();
      });

      body.querySelectorAll<HTMLInputElement>('[data-jslider]').forEach((slider) => {
        const axis = Number(slider.dataset.jslider);
        slider.addEventListener('input', () => {
          if (!this.guardMotion()) {
            slider.value = this.joints[axis].toFixed(1);
            return;
          }
          const candidate = [...this.joints] as JointAngles;
          candidate[axis] = Number(slider.value);
          if (this.collisionGuardEnabled) {
            const safe = clampJointsToSafeBoundary(this.joints, candidate, this.getActiveTool().tframe);
            this.joints = safe.joints.map((v) => Number(v.toFixed(1))) as JointAngles;
            slider.value = this.joints[axis].toFixed(1);
            if (safe.hitReason) {
              this.flashAlert(`[50204] ${safe.hitReason}`);
            } else {
              this.statusBanner = `手动单轴点动 J${axis + 1} = ${this.joints[axis].toFixed(1)}°`;
              this.statusError = false;
              this.updateHeaderBar();
            }
          } else {
            this.joints = candidate;
            this.statusBanner = `手动单轴点动 J${axis + 1} = ${this.joints[axis].toFixed(1)}°`;
            this.statusError = false;
            this.updateHeaderBar();
          }
          this.cb.onJointsChanged([...this.joints] as JointAngles);
          this.updateLiveReadouts();
        });
      });

      body.querySelectorAll<HTMLButtonElement>('[data-jaxis]').forEach((btn) => {
        const axis = Number(btn.dataset.jaxis);
        const dir = Number(btn.dataset.dir);
        btn.addEventListener('mousedown', () => this.startHoldJog(() => this.jogJoint(axis, dir * this.stepDeg)));
        btn.addEventListener('mouseup', () => this.stopHoldJog());
        btn.addEventListener('mouseleave', () => this.stopHoldJog());
      });

      body.querySelectorAll<HTMLButtonElement>('[data-lin]').forEach((btn) => {
        const axis = btn.dataset.lin as 'x' | 'y' | 'z' | 'rx' | 'ry' | 'rz';
        const sign = Number(btn.dataset.sign) as 1 | -1;
        btn.addEventListener('mousedown', () => this.startHoldJog(() => this.jogLinear(axis, sign)));
        btn.addEventListener('mouseup', () => this.stopHoldJog());
        btn.addEventListener('mouseleave', () => this.stopHoldJog());
      });

      body.querySelector('#fp-teach-btn')!.addEventListener('click', () => this.teachCurrentTarget());
      body.querySelector('#fp-home-btn')!.addEventListener('click', () => {
        if (!this.guardMotion()) return;
        this.joints = [...HOME_JOINTS] as JointAngles;
        this.cb.onJointsChanged([...this.joints] as JointAngles);
        this.statusBanner = '已返回安全原点 jHome [0, 0, 0, 0, 90, 0]';
        this.statusError = false;
        this.updateLiveReadouts();
        this.updateHeaderBar();
      });
      return;
    }

    if (this.activeScreen === 'io') {
      const signals: Array<{ key: keyof IOState; name: string; desc: string }> = [
        { key: 'do_glue', name: 'do_glue', desc: '涂胶 / 描图笔开关' },
        { key: 'do_suction', name: 'do_suction', desc: '真空吸盘电磁阀' },
        { key: 'do_gripper', name: 'do_gripper', desc: '气动手指夹爪闭合' },
        { key: 'do_cylinder', name: 'do_cylinder', desc: '气缸送料滑台伸缩 (1=送出)' },
        { key: 'do_drill', name: 'do_drill', desc: '电钻主轴启停信号' },
        { key: 'do_clamp', name: 'do_clamp', desc: '夹紧气缸压杆 (1=夹紧, 0=松开)' },
        { key: 'do_tool_lock', name: 'do_tool_lock', desc: '快换盘锁紧气阀' },
      ];
      body.innerHTML = `
        <div class="fp-io-list">
          ${signals
            .map(
              (s) => `
            <div class="fp-io-row">
              <div class="fp-io-info">
                <span class="fp-io-led ${this.io[s.key] ? 'on' : ''}"></span>
                <div>
                  <div class="fp-io-name">${s.name}</div>
                  <div class="fp-io-desc">${s.desc}</div>
                </div>
              </div>
              <div class="fp-io-btns">
                <button class="fp-io-btn ${!this.io[s.key] ? 'active' : ''}" data-io="${String(s.key)}" data-val="0">0</button>
                <button class="fp-io-btn on-btn ${this.io[s.key] ? 'active' : ''}" data-io="${String(s.key)}" data-val="1">1</button>
              </div>
            </div>`
            )
            .join('')}
        </div>
      `;

      body.querySelectorAll<HTMLButtonElement>('[data-io]').forEach((btn) => {
        btn.addEventListener('click', () => {
          const sig = btn.dataset.io!;
          const val = btn.dataset.val === '1';
          this.io[sig] = val;
          this.cb.onIOChanged({ ...this.io });
          this.statusBanner = `手动强制 I/O: ${sig} := ${val ? 1 : 0}`;
          this.statusError = false;
          this.renderScreenContent();
          this.updateHeaderBar();
        });
      });
      return;
    }

    if (this.activeScreen === 'instr') {
      const quickInstrs = [
        { label: 'MoveJ 关节移动', code: `    MoveJ Offs(p1, 0, 0, 55), v500, z10, ${this.activeToolName}\\WObj:=wobj0;` },
        { label: 'MoveL 直线移动', code: `    MoveL p1, v150, fine, ${this.activeToolName}\\WObj:=wobj0;` },
        { label: 'MoveC 圆弧插补', code: `    MoveC pArcMid, pArcEnd, v120, z1, ${this.activeToolName}\\WObj:=wobj0;` },
        { label: 'MoveAbsJ 回原点', code: `    MoveAbsJ jHome, v500, fine, tool0;` },
        { label: 'SetDO 吸盘开', code: `    SetDO do_suction, 1;\n    WaitTime 0.35;` },
        { label: 'SetDO 吸盘关', code: `    SetDO do_suction, 0;\n    WaitTime 0.3;` },
        { label: 'SetDO 涂胶开/关', code: `    SetDO do_glue, 1;\n    ! ...轨迹段...\n    SetDO do_glue, 0;` },
        { label: 'FOR 循环框架', code: `    FOR i FROM 0 TO 3 DO\n      ! 在此编写循环体\n    ENDFOR` },
        { label: 'TPWrite 示教器提示', code: `    TPWrite "当前工步已完成";` },
      ];
      body.innerHTML = `
        <div class="fp-instr-tip">点击指令即可插入到左侧 RAPID 编辑器光标处：</div>
        <div class="fp-instr-grid">
          ${quickInstrs.map((q, idx) => `<button class="fp-instr-btn" data-qidx="${idx}">${q.label}</button>`).join('')}
        </div>
      `;
      body.querySelectorAll<HTMLButtonElement>('[data-qidx]').forEach((btn) => {
        const item = quickInstrs[Number(btn.dataset.qidx)];
        btn.addEventListener('click', () => {
          this.cb.onInsertCode(item.code, false);
          this.statusBanner = `已插入指令：${item.label}`;
          this.statusError = false;
          this.updateHeaderBar();
        });
      });
      return;
    }

    if (this.activeScreen === 'log') {
      const itemsHtml: string[] = [];
      for (let i = 0; i < this.diagnostics.length; i++) {
        const d = this.diagnostics[i];
        itemsHtml.push(`
          <div class="fp-log-item ${d.severity}" data-didx="${i}">
            <div class="fp-log-head">
              <span class="fp-log-code">${d.code}</span>
              <span>第 ${d.line} 行 · ${d.category}</span>
            </div>
            <div class="fp-log-msg">${d.message}</div>
          </div>
        `);
      }
      for (const l of this.tpLogs) {
        itemsHtml.push(`
          <div class="fp-log-item info">
            <div class="fp-log-head"><span>TPWrite</span><span>第 ${l.line} 行</span></div>
            <div class="fp-log-msg">${l.text}</div>
          </div>
        `);
      }
      body.innerHTML = `<div class="fp-log-list">${itemsHtml.length ? itemsHtml.join('') : '<div class="fp-empty">暂无报警与运行日志</div>'}</div>`;
      body.querySelectorAll<HTMLElement>('[data-didx]').forEach((el) => {
        el.addEventListener('click', () => {
          const d = this.diagnostics[Number(el.dataset.didx)];
          if (d) this.cb.onSelectDiagnostic(d);
        });
      });
    }
  }

  private updateLiveReadouts() {
    const toolSelect = this.root.querySelector<HTMLSelectElement>('#fp-tool-select');
    if (toolSelect && toolSelect.value !== this.activeToolName) {
      toolSelect.value = this.activeToolName;
    }
    const { pos, quat } = this.getCurrentPose();
    const tcpEl = this.root.querySelector<HTMLElement>('#fp-tcp-readout');
    if (tcpEl) {
      tcpEl.innerHTML = `
        <div><span>X</span><b>${pos.x.toFixed(1)}</b></div>
        <div><span>Y</span><b>${pos.y.toFixed(1)}</b></div>
        <div><span>Z</span><b>${pos.z.toFixed(1)}</b></div>
        <div><span>q1..4</span><b class="small">${quat.w.toFixed(2)}, ${quat.x.toFixed(2)}, ${quat.y.toFixed(2)}, ${quat.z.toFixed(2)}</b></div>
      `;
    }
    for (let i = 0; i < 6; i++) {
      const valEl = this.root.querySelector<HTMLElement>(`#fp-jval-${i}`);
      const slider = this.root.querySelector<HTMLInputElement>(`[data-jslider="${i}"]`);
      if (valEl) valEl.textContent = `${this.joints[i].toFixed(1)}°`;
      if (slider) slider.value = this.joints[i].toFixed(1);
    }
    if (this.activeScreen === 'io') {
      this.renderScreenContent();
    }
    this.updateHeaderBar();
  }
}
