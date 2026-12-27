import './styles.css';
import { parseRapid } from './rapid/parser';
import { interpretRapid } from './rapid/interpreter';
import type { Diagnostic, IOState, JointAngles, SimulationResult, ToolData } from './rapid/types';
import { forwardKinematics, inverseKinematics, mat3ToQuat, mulMat3, mulMat3Vec, quatToMat3 } from './robotics/irb120';
import { simulateCommands } from './robotics/simulator';
import {
  BUILTIN_TOOLS,
  EXPERIMENTS,
  HOME_JOINTS,
  createDefaultWorkpieces,
  getBuiltinEnv,
  getSceneConfig,
  getTaskInitialTool,
  getWorkstationKnowledge,
  type ExperimentTask,
} from './tasks/experiments';
import { WorkstationViewer, type CameraPresetName } from './viewer/scene';
import { SceneAnnotator, type AnnotationSubmitPayload } from './viewer/annotator';
import { FlexPendantUI } from './ui/flexpendant';
import { RapidCodeEditor } from './ui/rapidEditor';
import {
  DEFAULT_APP_SETTINGS,
  applyThemeToDOM,
  loadAppSettings,
  saveAppSettings,
  type AppSettings,
} from './ui/settings';
import { SettingsModalUI } from './ui/settingsModal';
import { RAPID_SNIPPETS } from './ai/knowledgeBase';
import {
  FALLBACK_MODELS,
  askAITutor,
  extractRapidCodeBlock,
  fetchAvailableModels,
  predictNextUserMessage,
  type AIConfig,
  type AvailableModelInfo,
  type ChatMessage,
  type VisualPickAttachment,
} from './ai/tutor';

function escapeHtml(str: string): string {
  return str
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

/** Lightweight safe Markdown renderer for AI tutor replies */
function renderMarkdown(md: string): string {
  const codeBlocks: string[] = [];
  let text = md.replace(/```(\w*)\s*\n([\s\S]*?)```/g, (_m, _lang, code) => {
    const idx = codeBlocks.length;
    codeBlocks.push(`<pre><code>${escapeHtml(code.trim())}</code></pre>`);
    return `__CODE_BLOCK_${idx}__`;
  });

  text = escapeHtml(text);
  text = text.replace(/^###\s+(.+)$/gm, '<strong class="md-h3">$1</strong>');
  text = text.replace(/^##\s+(.+)$/gm, '<strong class="md-h2">$1</strong>');
  text = text.replace(/\*\*(.+?)\*\*/g, '<strong>$1</strong>');
  text = text.replace(/`([^`]+)`/g, '<code>$1</code>');
  text = text.replace(/^&gt;\s*(.+)$/gm, '<div class="md-quote">$1</div>');
  text = text.replace(/\n/g, '<br/>');

  for (let i = 0; i < codeBlocks.length; i++) {
    text = text.replace(`__CODE_BLOCK_${i}__`, codeBlocks[i]);
  }
  return text;
}

const ANNOT_CURSOR_SVG = `<svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M9 9l5 12 1.8-5.2L21 14 9 9z"/><path d="M7.2 2.2L8 5.1"/><path d="M5.1 8l-2.9-.8"/><path d="M14 4.1L12 6"/><path d="M6 12l-1.9 2"/></svg>`;

type KBCategoryFilter = 'all' | 'coords' | 'tools' | 'motion' | 'logic';

class VirtualLabApp {
  private viewer!: WorkstationViewer;
  private annotator!: SceneAnnotator;
  private flexPendant!: FlexPendantUI;
  private editor!: RapidCodeEditor;
  private settingsModal!: SettingsModalUI;

  private settings: AppSettings = loadAppSettings();
  private isDark = false;
  private availableModels: AvailableModelInfo[] = [...FALLBACK_MODELS];
  private modelsLastChecked = '未拉取';
  private modelPickerOpen = false;
  private modelPickerSearch = '';

  private currentTask: ExperimentTask =
    EXPERIMENTS.find((e) => e.id === 'exp-glue-trace') || EXPERIMENTS[0];
  private autoCheckTimer: number | null = null;
  private isApplyingAutoDiagnostics = false;
  private codeDirtyForPlay = false;
  private simResult: SimulationResult | null = null;
  private sampleIndex = 0;
  private isPlaying = false;
  private playbackSpeed = 1.0;
  private lastFrameTs = 0;
  private playTime = 0;
  private labelsVisible = true;
  private lastIo: IOState = {
    do_glue: false,
    do_suction: false,
    do_gripper: false,
    do_drill: false,
    do_clamp: false,
    do_tool_lock: true,
    do_cylinder: false,
  };
  private flexOpen = false;
  private currentJoints: JointAngles = [...HOME_JOINTS] as JointAngles;
  private activeToolName = 'tool_pen';
  private dragTeachCounter = 1;
  private resetAnim: {
    startMs: number;
    durationMs: number;
    fromJoints: JointAngles;
    fromCyl: number;
  } | null = null;
  private lastResetClickMs = 0;

  // Sidebar layout state
  private leftCollapsed = false;
  private rightCollapsed = false;
  private leftWidth = 430;
  private rightWidth = 360;
  private diagHeight = 195;

  // AI & 3D Annotation state
  private chatHistory: ChatMessage[] = [];
  private isAIStreaming = false;
  private pendingPick: VisualPickAttachment | null = null;
  private composerFocused = false;
  private isComposingInput = false;
  private predictedNextPrompt = '';
  private predictAbort: AbortController | null = null;
  private predictSeq = 0;

  // Knowledge base filter state
  private kbFilter: KBCategoryFilter = 'all';
  private kbSearch = '';

  // DOM refs
  private leftPanelEl!: HTMLElement;
  private rightPanelEl!: HTMLElement;
  private diagPanelEl!: HTMLElement;
  private resizerLeftEl!: HTMLElement;
  private resizerRightEl!: HTMLElement;
  private resizerDiagEl!: HTMLElement;
  private toggleLeftBtn!: HTMLButtonElement;
  private toggleRightBtn!: HTMLButtonElement;
  private diagListEl!: HTMLElement;
  private diagBadgesEl!: HTMLElement;
  private editorCursorEl!: HTMLElement;
  private editorLintBadgeEl!: HTMLElement;
  private updateTargetBtnEl!: HTMLButtonElement;
  private selectedTarget: { name: string; kind: 'robtarget' | 'jointtarget'; lineNum: number } | null = null;
  private hudEl!: HTMLElement;
  private timelineEl!: HTMLInputElement;
  private timeLabelEl!: HTMLElement;
  private playBtnEl!: HTMLButtonElement;
  private chatListEl!: HTMLElement;
  private scrollToBottomBtnEl!: HTMLButtonElement;
  private chatPinnedToBottom = true;
  private chatInputEl!: HTMLTextAreaElement;
  private chatGhostLayerEl!: HTMLElement;
  private chatGhostTextEl!: HTMLElement;
  private acceptPredictionBtnEl!: HTMLButtonElement;
  private aiQuickBarEl!: HTMLElement;
  private pickPreviewEl!: HTMLElement;
  private annotBtnEl!: HTMLButtonElement;
  private composerAnnotBtnEl!: HTMLButtonElement;
  private modelPickerBtnEl!: HTMLButtonElement;
  private modelPickerMenuEl!: HTMLElement;
  private armDragBtn!: HTMLButtonElement;
  private armDragBarEl!: HTMLElement;
  private dragModeJointBtn!: HTMLButtonElement;
  private dragModeMoveBtn!: HTMLButtonElement;
  private dragModeRotBtn!: HTMLButtonElement;
  private dragJointBtns: HTMLButtonElement[] = [];
  private dragRot90Btn!: HTMLButtonElement;
  private toolChangeBannerEl!: HTMLElement;
  private pendingToolChangeCode = '';
  // Smart quick-change rack slot map (index 0..2 = real CAD back slots 1..3: gripper, glue_pen, suction; front stand = drill)
  private rackSlotOccupants: Array<string | null> = ['tool_gripper', 'tool_pen', 'tool_suction'];
  private toolQuickSelectEl!: HTMLSelectElement;
  private settingsModalHost!: HTMLElement;
  private flexDockEl!: HTMLElement;
  private flexToggleBtn!: HTMLButtonElement;

  constructor() {
    this.isDark = applyThemeToDOM(this.settings);
    this.playbackSpeed = this.settings.defaultSpeed;
    this.labelsVisible = this.settings.showLabels;

    this.mountShell();
    this.initEditor();
    this.init3DAndPendant();
    this.initSettingsModal();
    this.initSidebarResizers();
    this.applyAllSettings();
    this.loadTask(this.currentTask, false);
    this.renderKnowledgeBasePane();
    this.addWelcomeMessage();
    this.startPlaybackLoop();

    // Watch OS color scheme changes when set to 'system'
    window.matchMedia?.('(prefers-color-scheme: dark)').addEventListener('change', () => {
      if (this.settings.colorMode === 'system') {
        this.applyAllSettings();
      }
    });

    // Silently fetch live model list in background
    this.refreshAvailableModels();
  }

  private getAIConfig(): AIConfig {
    return {
      baseUrl: this.settings.aiBaseUrl,
      apiKey: this.settings.aiApiKey,
      model: this.settings.aiModel,
      teachingMode: this.settings.aiTeachingMode,
    };
  }

  private mountShell() {
    const app = document.getElementById('app')!;
    const freeTasks = EXPERIMENTS.filter((e) => e.group === 'free');
    const curriculumTasks = EXPERIMENTS.filter((e) => e.group === 'curriculum');
    const debugTasks = EXPERIMENTS.filter((e) => e.group === 'debug');

    app.innerHTML = `
      <div class="app-layout">
        <header class="app-header">
          <div class="header-left">
            <span class="brand-badge">ABB</span>
            <span class="header-title">IRB 120 综合工作站 AI 虚拟仿真实验平台</span>
            <span class="header-disclaimer">仅供教学模拟，仿真结果可能存在误差</span>
          </div>
          <div class="header-actions">
            <button class="btn primary" id="btn-run-sim">▶ 编译并运行仿真</button>
            <button class="btn ghost" id="btn-toggle-fp">📱 拟真示教器</button>
            <button class="btn ghost" id="btn-open-settings" title="外观主题、AI 模型与仿真设置">⚙ 设置</button>
          </div>
        </header>

        <main class="workspace" id="workspace" data-mobile-pane="center">
          <!-- Left: Experiment & VS Code-style RAPID Editor & Diagnostics -->
          <section class="left-panel" id="left-panel" style="width:${this.leftWidth}px;">
            <div class="task-bar">
              <div class="task-select-row">
                <select class="task-select" id="task-select">
                  <optgroup label="🚀 自由训练（无限制自主编程）">
                    ${freeTasks
                      .map((e) => `<option value="${e.id}">[${e.badge}] ${e.title}</option>`)
                      .join('')}
                  </optgroup>
                  <optgroup label="📘 标准实训实验库（一键体验）">
                    ${curriculumTasks
                      .map((e) => `<option value="${e.id}">[${e.badge}] ${e.title}</option>`)
                      .join('')}
                  </optgroup>
                  <optgroup label="🔧 典型故障排错实训（找错 + AI辅导）">
                    ${debugTasks
                      .map((e) => `<option value="${e.id}">[${e.badge}] ${e.title}</option>`)
                      .join('')}
                  </optgroup>
                </select>
                <button class="btn ghost small" id="btn-reset-code" title="恢复本实验初始模板代码">↺ 重置</button>
              </div>
              <div class="task-objective" id="task-objective"></div>
            </div>

            <div class="editor-header">
              <div class="editor-header-left">
                <span class="editor-file-tab">
                  <span class="editor-file-dot"></span>
                  MainModule.mod
                </span>
                <span class="editor-lint-pill" id="editor-lint-badge"></span>
              </div>
              <div class="editor-toolbar-actions">
                <button class="btn ghost small btn-update-target hidden" id="btn-update-target" title="用当前机械臂位姿覆盖更新该点位声明">更新点位</button>
                <button class="btn ghost small" id="btn-editor-find" title="查找与替换 (Ctrl/⌘+F)">查找</button>
                <button class="btn ghost small" id="btn-editor-wrap" title="切换自动换行">换行</button>
                <button class="btn ghost small" id="btn-editor-format" title="格式化代码缩进 (Shift+Alt+F)">格式化</button>
              </div>
            </div>

            <div class="editor-wrap" id="code-editor-host"></div>

            <div class="editor-statusbar">
              <div class="editor-status-left" id="editor-cursor-info">行 1, 列 1</div>
              <div class="editor-status-right">
                <span>RAPID</span>
                <span>·</span>
                <span>Ctrl/⌘+/ 注释</span>
                <span>·</span>
                <span>Ctrl/⌘+Enter 运行</span>
              </div>
            </div>

            <div class="resizer-h" id="resizer-diag" title="上下拖动调整诊断面板高度（双击复位）"></div>

            <div class="diag-panel" id="diag-panel" style="height:${this.diagHeight}px;">
              <div class="diag-header">
                <span>仿真诊断与任务考核</span>
                <div class="diag-badges" id="diag-badges">
                  <span class="badge ok">就绪</span>
                </div>
              </div>
              <div class="diag-list" id="diag-list"></div>
            </div>
          </section>

          <div class="resizer-v" id="resizer-left" title="左右拖动缩放左侧代码栏（双击复位）"></div>

          <!-- Center: 3D Workstation Viewport + Playback + FlexPendant -->
          <section class="center-panel">
            <div class="viewport-toolbar">
              <div class="viewport-toolbar-left">
                <button class="btn ghost icon-only" id="btn-toggle-left" title="收起/展开左侧代码编辑器">◧</button>
                <div class="cam-presets">
                  <button class="btn ghost small" data-cam="overview">全局</button>
                  <button class="btn ghost small" data-cam="glue">涂胶/TCP</button>
                  <button class="btn ghost small" data-cam="pallet">码垛</button>
                  <button class="btn ghost small" data-cam="cylinder">气缸滑台</button>
                  <button class="btn ghost small" data-cam="robot">正面</button>
                  <button class="btn ghost small" data-cam="top">俯视</button>
                </div>
              </div>
              <div class="viewport-toolbar-right">
                <select class="tool-quick-select" id="tool-quick-select" title="智能快换末端工具：自动识别空位并归还/取用，可一键写入换刀 RAPID 程序">
                  <option value="tool_pen">涂胶/描图笔</option>
                  <option value="tool_suction">真空吸盘</option>
                  <option value="tool_gripper">气动夹爪</option>
                  <option value="tool_drill">电钻工具</option>
                  <option value="tool0">裸法兰 tool0</option>
                </select>
                <button class="btn ghost small" id="btn-arm-drag" title="点击机械臂任意连杆/关节即可单轴拖拽该关节；也可切换 TCP 平移/转向逆解">🖐 拖动机械臂</button>
                <button class="btn ghost small" id="btn-3d-pick" title="开启 3D 标注模式（点选 / 框选 / 画笔 / 橡皮），自动截图并识别坐标发给 AI">
                  ${ANNOT_CURSOR_SVG}
                  <span>标注</span>
                </button>
                <button class="btn ghost small active-toggle" id="btn-toggle-labels">标签</button>
                <button class="btn ghost small" id="btn-clear-trace">清轨迹</button>
                <button class="btn ghost icon-only" id="btn-toggle-right" title="收起/展开右侧 AI 与知识库">◨</button>
              </div>
            </div>

            <div class="viewport-stage" id="viewport-stage">
              <div class="viewer-canvas-host" id="viewer-host"></div>

              <div class="loading-overlay" id="loading-overlay">
                <div class="loading-title">正在加载 MK-RKH01-00-00 工作站 3D 模型...</div>
                <div class="loading-bar-bg"><div class="loading-bar-fill" id="loading-bar"></div></div>
                <div class="loading-sub" id="loading-text">初始化 WebGL 与 IRB 120 运动学骨架</div>
              </div>

              <div class="hud-overlay" id="telemetry-hud"></div>

              <div class="tool-change-banner" id="tool-change-banner">
                <span class="tcb-text" id="tcb-text"></span>
                <button type="button" class="btn primary small" id="btn-insert-tc-code">写入换刀程序</button>
                <button type="button" class="btn ghost small" id="btn-close-tc-banner">×</button>
              </div>

              <div class="arm-drag-bar" id="arm-drag-bar">
                <div class="arm-drag-seg">
                  <button type="button" class="btn small active-toggle" id="btn-drag-mode-move" title="TCP 平移模式：末端整体逆解平移 (快捷键 W)">平移</button>
                  <button type="button" class="btn small" id="btn-drag-mode-rot" title="TCP 转向模式：末端整体姿态旋转 (快捷键 E)">转向</button>
                  <button type="button" class="btn small" id="btn-drag-mode-joint" title="单轴关节模式：只旋转选中关节的单一轴 (快捷键 J)">单轴</button>
                </div>
                <div class="arm-drag-seg arm-drag-joints" id="arm-drag-joints">
                  <button type="button" class="btn small" data-drag-joint="0" title="选中 J1 腰部转台（仅转 Z 轴，快捷键 1）">J1</button>
                  <button type="button" class="btn small" data-drag-joint="1" title="选中 J2 大臂（仅转 Y 轴，快捷键 2）">J2</button>
                  <button type="button" class="btn small" data-drag-joint="2" title="选中 J3 肘部（仅转 Y 轴，快捷键 3）">J3</button>
                  <button type="button" class="btn small" data-drag-joint="3" title="选中 J4 小臂滚转（仅转 X 轴，快捷键 4）">J4</button>
                  <button type="button" class="btn small" data-drag-joint="4" title="选中 J5 手腕俯仰（仅转 Y 轴，快捷键 5）">J5</button>
                  <button type="button" class="btn small" data-drag-joint="5" title="选中 J6 末端法兰（仅转 X 轴，快捷键 6）">J6</button>
                </div>
                <button type="button" class="btn small" id="btn-drag-rot90" title="当前选中轴平滑旋转 +90°">↻ +90°</button>
                <button type="button" class="btn ghost small" id="btn-stop" title="单击：沿轨迹平滑回原点；双击/连击：瞬间强制复位">■ 复位</button>
                <button type="button" class="btn primary small" id="btn-drag-teach">示教插入当前点</button>
                <button type="button" class="btn small" id="btn-drag-done">完成</button>
              </div>

              <div class="flexpendant-dock" id="flexpendant-dock"></div>
            </div>

            <div class="playback-bar">
              <button class="btn ghost small pb-step-prev" id="btn-step-prev" title="退回上一条 RAPID 指令并选中该行">
                <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><line x1="6" y1="5" x2="6" y2="19"/><polygon points="18 5 9 12 18 19 18 5" fill="currentColor"/></svg>
                <span>上一步</span>
              </button>
              <button class="btn primary small pb-play" id="btn-play" title="连续播放/暂停（若代码已修改，会自动重新计算最新轨迹）">▶ 播放</button>
              <button class="btn small pb-single-step" id="btn-step-next" title="单段执行：只走下一条 RAPID 指令并停在该行">
                <span>单段</span>
                <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><polygon points="6 5 15 12 6 19 6 5" fill="currentColor"/><line x1="18" y1="5" x2="18" y2="19"/></svg>
              </button>
              <button class="btn ghost small pb-reset" id="btn-playback-stop" title="复位至开头 / 原点 jHome">
                <svg width="11" height="11" viewBox="0 0 24 24" fill="currentColor"><rect x="4" y="4" width="16" height="16" rx="2"/></svg>
                <span>复位</span>
              </button>
              <input type="range" class="timeline-slider" id="timeline" min="0" max="0" value="0" />
              <select class="tool-quick-select" id="speed-select">
                <option value="0.5">0.5x</option>
                <option value="1" selected>1.0x</option>
                <option value="2">2.0x</option>
                <option value="4">4.0x</option>
              </select>
              <span class="time-label" id="time-label">0.0s / 0.0s</span>
            </div>
          </section>

          <div class="resizer-v" id="resizer-right" title="左右拖动缩放右侧 AI/知识库栏（双击复位）"></div>

          <!-- Right: T3-style AI Teaching Agent + Knowledge Base -->
          <section class="right-panel" id="right-panel" style="width:${this.rightWidth}px;">
            <div class="right-tabs">
              <button class="right-tab active" data-rtab="ai">AI 助教 / 写程序</button>
              <button class="right-tab" data-rtab="kb">知识库与速查</button>
            </div>

            <div class="right-tab-pane active" id="pane-ai">
              <div class="chat-feed-wrap">
                <div class="chat-messages" id="chat-messages"></div>
                <button type="button" class="chat-scroll-bottom-btn" id="btn-chat-scroll-bottom" aria-label="滚动到底部">
                  <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="m6 9 6 6 6-6"/></svg>
                  <span>滚动到底部</span>
                </button>
              </div>

              <div class="ai-quick-bar" id="ai-quick-bar" aria-hidden="true">
                <div class="ai-quick-bar-inner">
                  <div class="ai-quick-grid">
                    <button type="button" class="chip-btn chip-diag hidden" id="chip-ai-diag" data-prompt="请帮我分析当前程序的报错或工艺隐患，告诉我错在哪一行以及怎么改。">
                      <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="11" cy="11" r="8"/><path d="m21 21-4.3-4.3"/></svg>
                      <span id="chip-ai-diag-label">诊断当前报错</span>
                    </button>
                    <button type="button" class="chip-btn" data-prompt="请逐行讲解当前编辑器里的这段 RAPID 程序每一步在做什么。">
                      <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M2 3h6a4 4 0 0 1 4 4v14a3 3 0 0 0-3-3H2z"/><path d="M22 3h-6a4 4 0 0 0-4 4v14a3 3 0 0 1 3-3h7z"/></svg>
                      <span>讲解当前代码</span>
                    </button>
                    <button type="button" class="chip-btn" data-prompt="请基于工作站知识库，帮我写一段在编程学习板上走正方形加圆弧的涂胶 RAPID 程序，要求可直接运行。">
                      <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 20h9"/><path d="M16.5 3.5a2.12 2.12 0 0 1 3 3L7 19l-4 1 1-4Z"/></svg>
                      <span>AI 写涂胶程序</span>
                    </button>
                    <button type="button" class="chip-btn" data-prompt="请基于工作站知识库，帮我写一段从气缸滑台抓取 H 形工件并用 FOR 循环在学习板 2x2 排列的 RAPID 程序。">
                      <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><rect width="7" height="7" x="3" y="3" rx="1"/><rect width="7" height="7" x="14" y="3" rx="1"/><rect width="7" height="7" x="14" y="14" rx="1"/><rect width="7" height="7" x="3" y="14" rx="1"/></svg>
                      <span>AI 写 FOR 阵列</span>
                    </button>
                  </div>
                </div>
              </div>

              <!-- T3 Code-style Floating Rounded Chat Composer -->
              <div class="chat-composer-wrap">
                <div class="chat-composer-card">
                  <div class="pick-attachment-preview" id="pick-attachment-preview"></div>
                  <div class="chat-input-stage">
                    <div class="chat-ghost-layer" id="chat-ghost-layer" aria-hidden="true">
                      <span class="chat-ghost-text" id="chat-ghost-text"></span>
                      <button type="button" class="chat-tab-pill" id="btn-accept-prediction" title="按 Tab 键一键填入预测问题">Tab</button>
                    </div>
                    <textarea class="chat-input" id="chat-input" placeholder="想问什么都可以，按 Enter 发送（Shift+Enter 换行）"></textarea>
                  </div>
                  <div class="composer-footer">
                    <div class="composer-footer-left">
                      <button type="button" class="btn ghost icon-only composer-annot-btn" id="btn-composer-annot" title="3D 点选 / 框选 / 画笔标注截图提问">
                        ${ANNOT_CURSOR_SVG}
                      </button>
                    </div>
                    <div class="composer-footer-right">
                      <div class="model-picker-wrap">
                        <button type="button" class="btn ghost small model-picker-trigger" id="btn-model-picker" title="点击切换 AI 模型">
                          <span class="model-dot">✦</span>
                          <span id="model-picker-label">${escapeHtml(this.settings.aiModel)}</span>
                          <span class="model-caret">▾</span>
                        </button>
                        <div class="model-picker-menu" id="model-picker-menu"></div>
                      </div>
                      <button type="button" class="composer-send-circle" id="btn-send-chat" title="发送 (Enter)">
                        <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round"><path d="M12 19V5"/><path d="m5 12 7-7 7 7"/></svg>
                      </button>
                    </div>
                  </div>
                </div>
              </div>
            </div>

            <div class="right-tab-pane" id="pane-kb">
              <div class="kb-toolbar">
                <div class="kb-search-wrap">
                  <span class="kb-search-icon">🔍</span>
                  <input type="text" class="kb-search-input" id="kb-search" placeholder="搜索 RAPID 指令、标定坐标、I/O 信号..." />
                </div>
                <div class="kb-filter-tabs" id="kb-filter-tabs">
                  <button class="kb-pill active" data-kbcat="all">全部</button>
                  <button class="kb-pill" data-kbcat="coords">工位坐标</button>
                  <button class="kb-pill" data-kbcat="tools">工具/IO</button>
                  <button class="kb-pill" data-kbcat="motion">运动指令</button>
                  <button class="kb-pill" data-kbcat="logic">流程/数据</button>
                </div>
              </div>
              <div class="kb-list" id="kb-list"></div>
            </div>
          </section>
        </main>

        <!-- Mobile-only bottom tab bar (hidden on desktop > 900px) -->
        <nav class="mobile-nav-bar" id="mobile-nav-bar" aria-label="移动端视图切换">
          <button type="button" class="mobile-nav-btn active" data-mpane="center">
            <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M21 16V8a2 2 0 0 0-1-1.73l-7-4a2 2 0 0 0-2 0l-7 4A2 2 0 0 0 3 8v8a2 2 0 0 0 1 1.73l7 4a2 2 0 0 0 2 0l7-4A2 2 0 0 0 21 16z"/><polyline points="3.27 6.96 12 12.01 20.73 6.96"/><line x1="12" y1="22.08" x2="12" y2="12"/></svg>
            <span>3D 仿真</span>
          </button>
          <button type="button" class="mobile-nav-btn" data-mpane="left">
            <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><polyline points="16 18 22 12 16 6"/><polyline points="8 6 2 12 8 18"/></svg>
            <span>代码/诊断</span>
          </button>
          <button type="button" class="mobile-nav-btn" data-mpane="right">
            <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M21 15a2 2 0 0 1-2 2H7l-4 4V5a2 2 0 0 1 2-2h14a2 2 0 0 1 2 2z"/></svg>
            <span>AI / 知识</span>
          </button>
        </nav>
      </div>

      <!-- Unified T3-Style Settings Modal -->
      <div class="modal-backdrop" id="settings-modal-host"></div>

      <!-- Lightbox for full-size 3D screenshot inspection -->
      <div class="img-lightbox" id="img-lightbox">
        <img id="img-lightbox-target" alt="3D 标注截图" />
      </div>
    `;

    this.leftPanelEl = document.getElementById('left-panel')!;
    this.rightPanelEl = document.getElementById('right-panel')!;
    this.diagPanelEl = document.getElementById('diag-panel')!;
    this.resizerLeftEl = document.getElementById('resizer-left')!;
    this.resizerRightEl = document.getElementById('resizer-right')!;
    this.resizerDiagEl = document.getElementById('resizer-diag')!;
    this.toggleLeftBtn = document.getElementById('btn-toggle-left') as HTMLButtonElement;
    this.toggleRightBtn = document.getElementById('btn-toggle-right') as HTMLButtonElement;
    this.diagListEl = document.getElementById('diag-list')!;
    this.diagBadgesEl = document.getElementById('diag-badges')!;
    this.editorCursorEl = document.getElementById('editor-cursor-info')!;
    this.editorLintBadgeEl = document.getElementById('editor-lint-badge')!;
    this.updateTargetBtnEl = document.getElementById('btn-update-target') as HTMLButtonElement;
    this.updateTargetBtnEl.addEventListener('click', () => this.updateSelectedTargetFromCurrentPose());
    this.hudEl = document.getElementById('telemetry-hud')!;
    this.timelineEl = document.getElementById('timeline') as HTMLInputElement;
    this.timeLabelEl = document.getElementById('time-label')!;
    this.playBtnEl = document.getElementById('btn-play') as HTMLButtonElement;
    this.chatListEl = document.getElementById('chat-messages')!;
    this.scrollToBottomBtnEl = document.getElementById('btn-chat-scroll-bottom') as HTMLButtonElement;
    this.chatInputEl = document.getElementById('chat-input') as HTMLTextAreaElement;
    this.chatGhostLayerEl = document.getElementById('chat-ghost-layer')!;
    this.chatGhostTextEl = document.getElementById('chat-ghost-text')!;
    this.acceptPredictionBtnEl = document.getElementById('btn-accept-prediction') as HTMLButtonElement;
    this.aiQuickBarEl = document.getElementById('ai-quick-bar')!;
    this.pickPreviewEl = document.getElementById('pick-attachment-preview')!;
    this.annotBtnEl = document.getElementById('btn-3d-pick') as HTMLButtonElement;
    this.composerAnnotBtnEl = document.getElementById('btn-composer-annot') as HTMLButtonElement;
    this.modelPickerBtnEl = document.getElementById('btn-model-picker') as HTMLButtonElement;
    this.modelPickerMenuEl = document.getElementById('model-picker-menu')!;
    this.armDragBtn = document.getElementById('btn-arm-drag') as HTMLButtonElement;
    this.armDragBarEl = document.getElementById('arm-drag-bar')!;
    this.dragModeJointBtn = document.getElementById('btn-drag-mode-joint') as HTMLButtonElement;
    this.dragModeMoveBtn = document.getElementById('btn-drag-mode-move') as HTMLButtonElement;
    this.dragModeRotBtn = document.getElementById('btn-drag-mode-rot') as HTMLButtonElement;
    this.dragJointBtns = Array.from(document.querySelectorAll<HTMLButtonElement>('[data-drag-joint]'));
    this.dragRot90Btn = document.getElementById('btn-drag-rot90') as HTMLButtonElement;
    this.toolChangeBannerEl = document.getElementById('tool-change-banner')!;
    this.toolQuickSelectEl = document.getElementById('tool-quick-select') as HTMLSelectElement;
    this.settingsModalHost = document.getElementById('settings-modal-host')!;
    this.flexDockEl = document.getElementById('flexpendant-dock')!;
    this.flexToggleBtn = document.getElementById('btn-toggle-fp') as HTMLButtonElement;

    this.bindEvents();
  }

  private initEditor() {
    const host = document.getElementById('code-editor-host')!;
    this.editor = new RapidCodeEditor({
      parent: host,
      initialDoc: this.currentTask.defaultCode,
      isDark: this.isDark,
      fontSize: this.settings.editorFontSize,
      onRunShortcut: () => this.runSimulation(true),
      onLineDoubleClick: (lineNum, lineText) => this.jumpRobotToEditorLine(lineNum, lineText),
      onCursorChange: (line, col, selectedChars) => {
        this.editorCursorEl.textContent =
          selectedChars > 0
            ? `行 ${line}, 列 ${col} (已选 ${selectedChars})`
            : `行 ${line}, 列 ${col}`;
        this.syncSelectedTargetFromLine(line);
      },
      onLiveDiagnosticCount: (errs, warns) => {
        if (errs > 0) {
          this.editorLintBadgeEl.className = 'editor-lint-pill err';
          this.editorLintBadgeEl.textContent = `✕ ${errs}${warns > 0 ? `  ⚠ ${warns}` : ''}`;
        } else if (warns > 0) {
          this.editorLintBadgeEl.className = 'editor-lint-pill warn';
          this.editorLintBadgeEl.textContent = `⚠ ${warns}`;
        } else {
          this.editorLintBadgeEl.className = 'editor-lint-pill ok';
          this.editorLintBadgeEl.textContent = '✓ 语法正常';
        }
        this.updateAIQuickDiagButton(errs, warns);
        if (!this.isApplyingAutoDiagnostics) {
          this.codeDirtyForPlay = true;
          this.scheduleAutoCheck();
        }
      },
    });
  }

  private syncSelectedTargetFromLine(lineNum: number) {
    const text = this.editor?.getLineText(lineNum);
    if (!text) return;

    // Direct declaration: CONST robtarget pArcMid := ... / CONST jointtarget jHome := ...
    const declMatch = /^\s*(?:CONST|VAR|PERS)\s+(robtarget|jointtarget)\s+([A-Za-z_]\w*)\b/i.exec(text);
    if (declMatch) {
      this.setSelectedTarget({
        name: declMatch[2],
        kind: declMatch[1].toLowerCase() as 'robtarget' | 'jointtarget',
        lineNum,
      });
      return;
    }

    // Motion line referencing a declared target: MoveL pArcMid / MoveL Offs(p1, ...) / MoveAbsJ jHome
    const motionOffsMatch = /^\s*(?:MoveJ|MoveL|MoveC)\s+Offs\s*\(\s*([A-Za-z_]\w*)\b/i.exec(text);
    const motionDirectMatch = /^\s*(?:MoveJ|MoveL|MoveC|MoveAbsJ)\s+([A-Za-z_]\w*)\b/i.exec(text);
    const refName = motionOffsMatch?.[1] ?? motionDirectMatch?.[1];
    if (refName) {
      const decl = this.editor.findDeclarationLine(refName);
      if (decl) {
        this.setSelectedTarget({
          name: refName,
          kind: decl.kind,
          lineNum: decl.lineNum,
        });
      }
    }
  }

  private setSelectedTarget(target: { name: string; kind: 'robtarget' | 'jointtarget'; lineNum: number } | null) {
    this.selectedTarget = target;
    if (!this.updateTargetBtnEl) return;
    if (target) {
      this.updateTargetBtnEl.textContent = `↺ 更新 ${target.name}`;
      this.updateTargetBtnEl.title = `用当前机械臂位姿直接更新第 ${target.lineNum} 行的 ${target.kind} ${target.name}`;
      this.updateTargetBtnEl.classList.remove('hidden');
    } else {
      this.updateTargetBtnEl.classList.add('hidden');
    }
  }

  private updateSelectedTargetFromCurrentPose() {
    if (!this.selectedTarget) return;
    const decl = this.editor.findDeclarationLine(this.selectedTarget.name);
    if (!decl) {
      this.setSelectedTarget(null);
      return;
    }
    const lineText = decl.text;

    if (decl.kind === 'jointtarget') {
      const jStr = this.currentJoints.map((v) => v.toFixed(1)).join(', ');
      const updated = lineText.replace(
        /\[\[\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*\]/,
        `[[${jStr}]`
      );
      if (updated === lineText) return;
      this.editor.replaceLine(decl.lineNum, updated);
      this.flexPendant.syncState({
        execLine: decl.lineNum,
        statusText: `已更新关节目标 ${this.selectedTarget.name}：[${jStr}]`,
      });
      return;
    }

    const tool = this.flexPendant.getActiveTool();
    const fk = forwardKinematics(this.currentJoints, tool.tframe);
    const q = mat3ToQuat(fk.rot);
    const posStr = `${fk.pos.x.toFixed(1)}, ${fk.pos.y.toFixed(1)}, ${fk.pos.z.toFixed(1)}`;
    const rotStr = `${q.w.toFixed(4)}, ${q.x.toFixed(4)}, ${q.y.toFixed(4)}, ${q.z.toFixed(4)}`;
    const updated = lineText.replace(
      /\[\[\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*\]\s*,\s*\[\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*,\s*[-\d.eE+]+\s*\]/,
      `[[${posStr}], [${rotStr}]`
    );
    if (updated === lineText) return;
    this.editor.replaceLine(decl.lineNum, updated);
    this.flexPendant.syncState({
      execLine: decl.lineNum,
      statusText: `已更新点位 ${this.selectedTarget.name}：[${posStr}]`,
    });
  }

  private jumpRobotToEditorLine(lineNum: number, lineText: string): boolean {
    const trimmed = lineText.trim();
    if (!trimmed || trimmed.startsWith('!')) return false;

    const isMotionLine = /^\s*(MoveJ|MoveL|MoveC|MoveAbsJ)\b/i.test(lineText);
    const isJointDecl = /^\s*(CONST|VAR|PERS)\s+jointtarget\b/i.test(lineText);
    const isRobDecl = /^\s*(CONST|VAR|PERS)\s+robtarget\b/i.test(lineText);
    if (!isMotionLine && !isJointDecl && !isRobDecl) return false;
    this.syncSelectedTargetFromLine(lineNum);

    this.resetAnim = null;
    this.isPlaying = false;
    this.playBtnEl.textContent = '▶ 播放';

    // 1. If we already have simulation samples covering this line, jump straight to the last sample on that line
    // (preserves exact FOR loop values, tool state, and workpiece positions!)
    if (isMotionLine && this.simResult && this.simResult.samples.length > 0) {
      let matchedIdx = -1;
      for (let i = 0; i < this.simResult.samples.length; i++) {
        if (this.simResult.samples[i].line === lineNum) {
          matchedIdx = i;
        }
      }
      if (matchedIdx >= 0) {
        this.sampleIndex = matchedIdx;
        this.playTime = this.simResult.samples[matchedIdx].time;
        this.applySampleToUI(matchedIdx);
        this.editor.setActiveExecLine(lineNum);
        this.flexPendant.syncState({
          execLine: lineNum,
          statusText: `已双击跳转至第 ${lineNum} 行点位`,
        });
        return true;
      }
    }

    // 2. Otherwise interpret the current editor code on the fly (handles Offs(), unrun edits, and target declarations)
    const code = this.editor.getValue();
    const parsed = parseRapid(code);
    const interp = interpretRapid(parsed, getBuiltinEnv());

    if (isMotionLine) {
      const cmd = interp.commands.find((c) => c.kind === 'motion' && c.line === lineNum);
      if (!cmd || cmd.kind !== 'motion') return false;

      const tool = interp.tools.get(cmd.toolName.toLowerCase()) || BUILTIN_TOOLS[cmd.toolName] || BUILTIN_TOOLS.tool0;
      let targetJoints: JointAngles | null = null;

      if (cmd.motionType === 'MoveAbsJ' && cmd.jointTarget) {
        targetJoints = [...cmd.jointTarget] as JointAngles;
      } else if (cmd.target) {
        const wobj = interp.wobjs.get(cmd.wobjName.toLowerCase());
        let pos = { ...cmd.target.trans };
        let rot = { ...cmd.target.rot };
        if (wobj) {
          const Ru = quatToMat3(wobj.uframe.rot);
          const Ro = quatToMat3(wobj.oframe.rot);
          const Rw = mulMat3(Ru, Ro);
          const oInU = mulMat3Vec(Ru, wobj.oframe.trans);
          const pInBase = mulMat3Vec(Rw, cmd.target.trans);
          pos = {
            x: wobj.uframe.trans.x + oInU.x + pInBase.x,
            y: wobj.uframe.trans.y + oInU.y + pInBase.y,
            z: wobj.uframe.trans.z + oInU.z + pInBase.z,
          };
          rot = mat3ToQuat(mulMat3(Rw, quatToMat3(cmd.target.rot)));
        }
        const ik = inverseKinematics(pos, rot, this.currentJoints, tool.tframe);
        if (!ik.ok) {
          this.flexPendant.syncState({
            execLine: lineNum,
            statusText: `第 ${lineNum} 行点位不可达：${ik.detail}`,
          });
          return true;
        }
        targetJoints = ik.joints;
      }

      if (!targetJoints) return false;
      this.activeToolName = tool.name;
      this.toolQuickSelectEl.value = tool.name;
      this.currentJoints = [...targetJoints] as JointAngles;
      this.viewer.setActiveToolData(tool);
      this.viewer.setJoints(this.currentJoints);
      this.editor.setActiveExecLine(lineNum);
      this.updateTelemetryHUD(this.currentJoints, tool, undefined);
      this.flexPendant.syncState({
        joints: this.currentJoints,
        toolName: tool.name,
        execLine: lineNum,
        statusText: `已双击移动至第 ${lineNum} 行：${cmd.motionType}`,
      });
      return true;
    }

    // 3. Direct CONST/VAR/PERS jointtarget or robtarget declaration line
    const declMatch = /\[\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)(?:\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+))?\s*\](?:\s*,\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\])?/.exec(lineText);
    if (!declMatch) return false;

    if (isJointDecl && declMatch[6] !== undefined) {
      const joints: JointAngles = [
        Number(declMatch[1]),
        Number(declMatch[2]),
        Number(declMatch[3]),
        Number(declMatch[4]),
        Number(declMatch[5]),
        Number(declMatch[6]),
      ];
      this.currentJoints = joints;
      this.viewer.setJoints(joints);
      this.editor.setActiveExecLine(lineNum);
      this.updateTelemetryHUD(joints, this.flexPendant.getActiveTool(), undefined);
      this.flexPendant.syncState({
        joints,
        execLine: lineNum,
        statusText: `已双击移动至关节目标（第 ${lineNum} 行）`,
      });
      return true;
    }

    if (isRobDecl && declMatch[10] !== undefined) {
      const pos = { x: Number(declMatch[1]), y: Number(declMatch[2]), z: Number(declMatch[3]) };
      const rot = {
        w: Number(declMatch[7]),
        x: Number(declMatch[8]),
        y: Number(declMatch[9]),
        z: Number(declMatch[10]),
      };
      const tool = this.flexPendant.getActiveTool();
      const ik = inverseKinematics(pos, rot, this.currentJoints, tool.tframe);
      if (!ik.ok) {
        this.flexPendant.syncState({
          execLine: lineNum,
          statusText: `第 ${lineNum} 行目标点不可达：${ik.detail}`,
        });
        return true;
      }
      this.currentJoints = [...ik.joints] as JointAngles;
      this.viewer.setJoints(this.currentJoints);
      this.editor.setActiveExecLine(lineNum);
      this.updateTelemetryHUD(this.currentJoints, tool, undefined);
      this.flexPendant.syncState({
        joints: this.currentJoints,
        execLine: lineNum,
        statusText: `已双击移动至目标点（第 ${lineNum} 行）`,
      });
      return true;
    }

    return false;
  }

  private initSettingsModal() {
    this.settingsModal = new SettingsModalUI({
      host: this.settingsModalHost,
      getSettings: () => this.settings,
      getModels: () => this.availableModels,
      getLastCheckedLabel: () => this.modelsLastChecked,
      onUpdate: (patch) => {
        this.settings = { ...this.settings, ...patch };
        saveAppSettings(this.settings);
        this.applyAllSettings();
      },
      onResetAll: () => {
        this.settings = {
          ...DEFAULT_APP_SETTINGS,
          customModels: [...DEFAULT_APP_SETTINGS.customModels],
          starredModels: [...DEFAULT_APP_SETTINGS.starredModels],
          hiddenModels: [...DEFAULT_APP_SETTINGS.hiddenModels],
        };
        saveAppSettings(this.settings);
        this.applyAllSettings();
      },
      onRefreshModels: () => this.refreshAvailableModels(),
    });
  }

  private applyAllSettings() {
    this.isDark = applyThemeToDOM(this.settings);
    this.editor?.setTheme(this.isDark);
    this.editor?.setFontSize(this.settings.editorFontSize);
    this.viewer?.setBackgroundTheme(this.settings.sceneBg, this.isDark);
    this.viewer?.setCollisionGuardEnabled(this.settings.antiClipping);
    this.flexPendant?.setCollisionGuardEnabled(this.settings.antiClipping);
    this.flexPendant?.setPendantStyle(this.settings.pendantStyle);

    this.labelsVisible = this.settings.showLabels;
    this.viewer?.setLabelsVisible(this.labelsVisible);
    document.getElementById('btn-toggle-labels')?.classList.toggle('active-toggle', this.labelsVisible);

    this.playbackSpeed = this.settings.defaultSpeed;
    const speedSel = document.getElementById('speed-select') as HTMLSelectElement | null;
    if (speedSel) speedSel.value = String(this.settings.defaultSpeed);

    const modelLabel = document.getElementById('model-picker-label');
    if (modelLabel) modelLabel.textContent = this.settings.aiModel;
    if (this.modelPickerOpen) this.renderModelPickerMenu();
  }

  private async refreshAvailableModels() {
    try {
      const list = await fetchAvailableModels(this.settings.aiBaseUrl, this.settings.aiApiKey);
      if (list.length > 0) {
        this.availableModels = list;
        this.modelsLastChecked = '刚刚';
      }
    } catch {
      this.modelsLastChecked = '离线预设';
      if (this.availableModels.length === 0) {
        this.availableModels = [...FALLBACK_MODELS];
      }
    }
    if (this.modelPickerOpen) this.renderModelPickerMenu();
    if (this.settingsModal?.isOpen()) this.settingsModal.render();
  }

  private initSidebarResizers() {
    const startHorizontalResize = (resizer: HTMLElement, side: 'left' | 'right') => {
      resizer.addEventListener('pointerdown', (e) => {
        e.preventDefault();
        resizer.setPointerCapture(e.pointerId);
        resizer.classList.add('dragging');
        document.body.classList.add('is-resizing-col');

        const startX = e.clientX;
        const startW = side === 'left' ? this.leftPanelEl.offsetWidth : this.rightPanelEl.offsetWidth;

        const onMove = (ev: PointerEvent) => {
          const dx = ev.clientX - startX;
          const maxW = Math.max(320, Math.floor(window.innerWidth * 0.56));
          if (side === 'left') {
            this.leftWidth = Math.max(280, Math.min(maxW, startW + dx));
            this.leftPanelEl.style.width = `${this.leftWidth}px`;
          } else {
            this.rightWidth = Math.max(270, Math.min(560, startW - dx));
            this.rightPanelEl.style.width = `${this.rightWidth}px`;
          }
        };

        const onUp = () => {
          resizer.classList.remove('dragging');
          document.body.classList.remove('is-resizing-col');
          resizer.removeEventListener('pointermove', onMove);
          resizer.removeEventListener('pointerup', onUp);
          resizer.removeEventListener('pointercancel', onUp);
        };

        resizer.addEventListener('pointermove', onMove);
        resizer.addEventListener('pointerup', onUp);
        resizer.addEventListener('pointercancel', onUp);
      });

      resizer.addEventListener('dblclick', () => {
        if (side === 'left') {
          this.leftWidth = 430;
          this.leftPanelEl.style.width = `${this.leftWidth}px`;
        } else {
          this.rightWidth = 360;
          this.rightPanelEl.style.width = `${this.rightWidth}px`;
        }
      });
    };

    startHorizontalResize(this.resizerLeftEl, 'left');
    startHorizontalResize(this.resizerRightEl, 'right');

    this.resizerDiagEl.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      this.resizerDiagEl.setPointerCapture(e.pointerId);
      this.resizerDiagEl.classList.add('dragging');
      document.body.classList.add('is-resizing-row');

      const startY = e.clientY;
      const startH = this.diagPanelEl.offsetHeight;

      const onMove = (ev: PointerEvent) => {
        const dy = ev.clientY - startY;
        const maxH = Math.max(180, Math.floor(this.leftPanelEl.offsetHeight * 0.55));
        this.diagHeight = Math.max(96, Math.min(maxH, startH - dy));
        this.diagPanelEl.style.height = `${this.diagHeight}px`;
      };

      const onUp = () => {
        this.resizerDiagEl.classList.remove('dragging');
        document.body.classList.remove('is-resizing-row');
        this.resizerDiagEl.removeEventListener('pointermove', onMove);
        this.resizerDiagEl.removeEventListener('pointerup', onUp);
        this.resizerDiagEl.removeEventListener('pointercancel', onUp);
      };

      this.resizerDiagEl.addEventListener('pointermove', onMove);
      this.resizerDiagEl.addEventListener('pointerup', onUp);
      this.resizerDiagEl.addEventListener('pointercancel', onUp);
    });

    this.resizerDiagEl.addEventListener('dblclick', () => {
      this.diagHeight = 195;
      this.diagPanelEl.style.height = `${this.diagHeight}px`;
    });

    this.toggleLeftBtn.addEventListener('click', () => this.setLeftSidebarCollapsed(!this.leftCollapsed));
    this.toggleRightBtn.addEventListener('click', () => this.setRightSidebarCollapsed(!this.rightCollapsed));

    const workspaceEl = document.getElementById('workspace');
    const mobileNavEl = document.getElementById('mobile-nav-bar');
    if (workspaceEl && mobileNavEl) {
      const mBtns = Array.from(mobileNavEl.querySelectorAll<HTMLButtonElement>('.mobile-nav-btn'));
      mBtns.forEach((btn) => {
        btn.addEventListener('click', () => {
          const pane = btn.dataset.mpane || 'center';
          this.setMobilePane(pane);
        });
      });
    }
  }

  private setMobilePane(pane: string) {
    const workspaceEl = document.getElementById('workspace');
    const mobileNavEl = document.getElementById('mobile-nav-bar');
    if (!workspaceEl) return;
    workspaceEl.dataset.mobilePane = pane;
    if (mobileNavEl) {
      mobileNavEl.querySelectorAll<HTMLButtonElement>('.mobile-nav-btn').forEach((b) => {
        b.classList.toggle('active', b.dataset.mpane === pane);
      });
    }
    if (pane === 'center') {
      requestAnimationFrame(() => window.dispatchEvent(new Event('resize')));
    }
  }

  private setLeftSidebarCollapsed(collapsed: boolean) {
    this.leftCollapsed = collapsed;
    this.leftPanelEl.classList.toggle('collapsed', collapsed);
    this.resizerLeftEl.classList.toggle('hidden', collapsed);
    this.toggleLeftBtn.classList.toggle('active-toggle', collapsed);
    this.toggleLeftBtn.title = collapsed ? '展开左侧代码编辑器' : '收起左侧代码编辑器';
  }

  private setRightSidebarCollapsed(collapsed: boolean) {
    this.rightCollapsed = collapsed;
    this.rightPanelEl.classList.toggle('collapsed', collapsed);
    this.resizerRightEl.classList.toggle('hidden', collapsed);
    this.toggleRightBtn.classList.toggle('active-toggle', collapsed);
    this.toggleRightBtn.title = collapsed ? '展开右侧 AI 与知识库' : '收起右侧 AI 与知识库';
  }

  private init3DAndPendant() {
    const host = document.getElementById('viewer-host')!;
    const stage = document.getElementById('viewport-stage')!;
    this.viewer = new WorkstationViewer(host);
    this.viewer.initWorkpieces(createDefaultWorkpieces(this.currentTask.id));
    this.viewer.setJoints(HOME_JOINTS);

    const loadingOverlay = document.getElementById('loading-overlay')!;
    const loadingBar = document.getElementById('loading-bar')!;
    const loadingText = document.getElementById('loading-text')!;

    this.viewer
      .loadWorkstation((pct) => {
        loadingBar.style.width = `${pct}%`;
        loadingText.textContent = `加载 3D 工作站网格 ${pct}% ...`;
      })
      .then(() => {
        loadingOverlay.style.display = 'none';
        this.viewer.setJoints(HOME_JOINTS);
        const initTool = BUILTIN_TOOLS[this.activeToolName] || BUILTIN_TOOLS.tool0;
        this.updateTelemetryHUD(HOME_JOINTS, initTool, {
          do_suction: false,
          do_gripper: false,
          do_glue: false,
          do_drill: false,
          do_clamp: false,
          do_tool_lock: initTool.name !== 'tool0',
          do_cylinder: false,
        });
      })
      .catch((err) => {
        loadingText.textContent = `模型加载失败：${String(err)}`;
      });

    // Mount T3-style 3D Visual Annotator (Select / Region / Draw / Erase + Inline Popover)
    this.annotator = new SceneAnnotator({
      container: stage,
      raycastClientPoint: (cx, cy) => this.viewer.raycastClientPoint(cx, cy),
      captureBaseFrame: (canvas) => this.viewer.captureBaseFrame(canvas),
      onAttach: (payload) => this.handleAnnotationAttached(payload),
      onStateChange: (active) => {
        this.annotBtnEl.classList.toggle('active-toggle', active);
        this.composerAnnotBtnEl.classList.toggle('active-toggle', active);
        if (active) this.viewer.setArmDragEnabled(false);
      },
    });

    // Wire interactive 3D robot arm dragging (single-joint axis drag + TCP IK)
    this.viewer.setArmDragCallbacks(
      (joints, info) => {
        this.resetAnim = null;
        this.isPlaying = false;
        this.playBtnEl.textContent = '▶ 播放';
        this.currentJoints = [...joints] as JointAngles;
        const tool = BUILTIN_TOOLS[this.activeToolName] || BUILTIN_TOOLS.tool_pen;
        this.flexPendant.syncState({
          joints: this.currentJoints,
          toolName: this.activeToolName,
          statusText: info || '3D 拖动示教中',
        });
        this.updateTelemetryHUD(this.currentJoints, tool, undefined, undefined, info);
      },
      (enabled, mode, selectedJoint) => {
        this.armDragBtn.classList.toggle('active-toggle', enabled);
        this.armDragBarEl.classList.toggle('visible', enabled);
        this.dragModeJointBtn.classList.toggle('active-toggle', mode === 'joint');
        this.dragModeMoveBtn.classList.toggle('active-toggle', mode === 'translate');
        this.dragModeRotBtn.classList.toggle('active-toggle', mode === 'rotate');
        this.dragJointBtns.forEach((btn, idx) => {
          btn.classList.toggle('active-toggle', mode === 'joint' && idx === selectedJoint);
        });
        const jName = `J${selectedJoint + 1}`;
        this.dragRot90Btn.title =
          mode === 'joint' ? `${jName} 轴平滑旋转 +90°（受限位保护）` : '末端法兰绕 J6 轴平滑旋转 +90°';
      }
    );

    // Mount 1:1 ABB IRC5 FlexPendant
    this.flexPendant = new FlexPendantUI(this.flexDockEl, {
      onJointsChanged: (joints) => {
        this.resetAnim = null;
        this.isPlaying = false;
        this.playBtnEl.textContent = '▶ 播放';
        this.currentJoints = [...joints] as JointAngles;
        this.viewer.setJoints(joints);
        this.updateTelemetryHUD(joints, this.flexPendant.getActiveTool(), undefined);
      },
      onToolChanged: (toolName, tool) => {
        this.activeToolName = toolName;
        this.toolQuickSelectEl.value = toolName;
        this.viewer.setActiveToolData(tool);
        this.updateTelemetryHUD(this.flexPendant.getJoints(), tool, undefined);
      },
      onIOChanged: (io) => {
        this.viewer.setIOVisuals(io);
        const ev = this.viewer.handleManualIOToggle(io);
        this.viewer.setCylinderManualTarget(Boolean(io.do_cylinder));
        if (ev?.toolName) {
          this.activeToolName = ev.toolName;
          this.toolQuickSelectEl.value = ev.toolName;
          this.flexPendant.syncState({
            toolName: ev.toolName,
            statusText: ev.statusText,
          });
        } else if (ev?.statusText) {
          this.flexPendant.syncState({ statusText: ev.statusText });
        }
        this.updateTelemetryHUD(
          this.flexPendant.getJoints(),
          BUILTIN_TOOLS[this.activeToolName] || this.flexPendant.getActiveTool(),
          io,
          undefined,
          ev?.statusText
        );
      },
      onInsertCode: (snippet, isTargetDecl) => this.insertCodeSnippet(snippet, isTargetDecl),
      onRunProgram: () => this.runSimulation(true),
      onStopProgram: () => this.stopSimulation(),
      onPauseProgram: () => {
        this.isPlaying = false;
        this.playBtnEl.textContent = '▶ 播放';
      },
      onStepForward: () => this.stepSample(1),
      onStepBackward: () => this.stepSample(-1),
      onPPToMain: () => this.stopSimulation(),
      onSelectDiagnostic: (diag) => this.focusDiagnostic(diag),
      onClosePendant: () => {
        this.flexOpen = false;
        this.flexDockEl.classList.remove('open');
        this.flexToggleBtn.classList.remove('active-toggle');
      },
      onControlStateChanged: (cs) => {
        this.viewer.syncCabinetHMIState({
          eStop: cs.eStop,
          motorsOn: cs.motorsOn,
          mode: cs.mode,
          statusText: cs.statusText,
          playing: this.isPlaying,
        });
      },
    });
    this.flexPendant.setPendantStyle(this.settings.pendantStyle);

    // Connect 3D Workstation Cabinet HMI Touchscreen & 4 Physical Push Buttons bidirectionally!
    this.viewer.setCabinetHMICallback((action, payload) => {
      if (action === 'estop-toggle') {
        this.flexPendant.setEStop(payload === '1');
      } else if (action === 'stop') {
        this.stopSimulation();
        this.viewer.syncCabinetHMIState({ playing: false, statusText: '程序已停止 / 复位回原点' });
      } else if (action === 'reset') {
        if (this.flexPendant.getControlState().eStop) {
          this.flexPendant.setEStop(false);
        } else {
          this.stopSimulation();
          this.viewer.syncCabinetHMIState({ playing: false, statusText: '已复位报警 · PP 回到 Main' });
        }
      } else if (action === 'start') {
        const cs = this.flexPendant.getControlState();
        if (cs.eStop) {
          this.viewer.syncCabinetHMIState({ statusText: '急停已锁定！请先点击红色急停按钮旋转复位' });
          return;
        }
        if (!cs.motorsOn) this.flexPendant.setMotorsOn(true);
        this.runSimulation(true);
        this.viewer.syncCabinetHMIState({ playing: true, statusText: '程序运行中...' });
      } else if (action === 'pause') {
        this.isPlaying = false;
        this.playBtnEl.textContent = '▶ 播放';
        this.viewer.syncCabinetHMIState({ playing: false, statusText: '程序已暂停' });
      } else if (action === 'toggle-motors') {
        const cs = this.flexPendant.getControlState();
        this.flexPendant.setMotorsOn(!cs.motorsOn);
      } else if (action === 'toggle-mode') {
        this.flexPendant.toggleMode();
      } else if (action === 'open-pendant') {
        this.flexOpen = true;
        this.flexDockEl.classList.add('open');
        this.flexToggleBtn.classList.add('active-toggle');
      } else if (action === 'io-toggle' && payload) {
        const key = payload as keyof IOState;
        const nextIo: IOState = { ...this.lastIo, [key]: !this.lastIo[key] };
        this.lastIo = nextIo;
        this.viewer.setIOVisuals(nextIo);
        const ev = this.viewer.handleManualIOToggle(nextIo);
        this.viewer.setCylinderManualTarget(Boolean(nextIo.do_cylinder));
        if (ev?.toolName) {
          this.activeToolName = ev.toolName;
          this.toolQuickSelectEl.value = ev.toolName;
        }
        this.flexPendant.syncState({
          io: nextIo,
          toolName: ev?.toolName,
          statusText: ev?.statusText ?? `柜面屏切换 ${String(key)} := ${nextIo[key] ? 1 : 0}`,
        });
        this.updateTelemetryHUD(
          this.flexPendant.getJoints(),
          BUILTIN_TOOLS[this.activeToolName] || this.flexPendant.getActiveTool(),
          nextIo,
          undefined,
          ev?.statusText ?? `柜面屏切换 ${String(key)} := ${nextIo[key] ? 1 : 0}`
        );
      }
    });
  }

  private bindEvents() {
    // Task switcher
    const taskSel = document.getElementById('task-select') as HTMLSelectElement;
    taskSel.value = this.currentTask.id;
    taskSel.addEventListener('change', () => {
      const found = EXPERIMENTS.find((e) => e.id === taskSel.value);
      if (found) this.loadTask(found, true);
    });

    document.getElementById('btn-reset-code')!.addEventListener('click', () => {
      this.loadTask(this.currentTask, false);
    });

    // Editor toolbar buttons
    document.getElementById('btn-editor-find')!.addEventListener('click', () => this.editor.openFind());
    document.getElementById('btn-editor-format')!.addEventListener('click', () => this.editor.formatCode());
    document.getElementById('btn-editor-wrap')!.addEventListener('click', (e) => {
      const wrapped = this.editor.toggleWordWrap();
      (e.currentTarget as HTMLElement).classList.toggle('active-toggle', wrapped);
    });

    // Run button (static syntax & kinematics checking now runs automatically!)
    document.getElementById('btn-run-sim')!.addEventListener('click', () => {
      this.runSimulation(true);
      if (window.innerWidth <= 900) this.setMobilePane('center');
    });

    // Unified Settings button
    document.getElementById('btn-open-settings')!.addEventListener('click', () => {
      this.settingsModal.open();
    });

    // FlexPendant toggle
    this.flexToggleBtn.addEventListener('click', () => {
      this.flexOpen = !this.flexOpen;
      this.flexDockEl.classList.toggle('open', this.flexOpen);
      this.flexToggleBtn.classList.toggle('active-toggle', this.flexOpen);
      if (this.flexOpen && window.innerWidth <= 900) this.setMobilePane('center');
    });

    // Physical quick tool/gripper switcher: robot physically travels to the real tool rack to swap heads!
    this.toolQuickSelectEl.addEventListener('change', () => {
      const targetName = this.toolQuickSelectEl.value;
      const targetTool = BUILTIN_TOOLS[targetName];
      if (!targetTool) return;
      const prevName = this.activeToolName;
      if (prevName === targetName) return;
      this.performPhysicalToolChange(prevName, targetName);
    });

    document.getElementById('btn-insert-tc-code')!.addEventListener('click', () => {
      if (!this.pendingToolChangeCode) return;
      this.editor.setValue(this.pendingToolChangeCode);
      this.toolChangeBannerEl.classList.remove('visible');
      this.runSimulation(false);
    });

    document.getElementById('btn-close-tc-banner')!.addEventListener('click', () => {
      this.toolChangeBannerEl.classList.remove('visible');
    });

    // Direct 3D arm drag toggle + translate/rotate mode + +90° spin + drag-to-teach button
    this.armDragBtn.addEventListener('click', () => {
      if (this.annotator.isActive()) this.annotator.close();
      this.viewer.setArmDragEnabled(!this.viewer.isArmDragEnabled());
    });

    this.dragModeJointBtn.addEventListener('click', () => {
      this.viewer.setArmDragMode('joint');
    });

    this.dragModeMoveBtn.addEventListener('click', () => {
      this.viewer.setArmDragMode('translate');
    });

    this.dragModeRotBtn.addEventListener('click', () => {
      this.viewer.setArmDragMode('rotate');
    });

    this.dragJointBtns.forEach((btn) => {
      btn.addEventListener('click', () => {
        const idx = Number(btn.dataset.dragJoint);
        if (!Number.isNaN(idx)) this.viewer.selectDragJoint(idx);
      });
    });

    document.getElementById('btn-drag-rot90')!.addEventListener('click', () => {
      this.viewer.rotateWristByDeg(90);
    });

    document.getElementById('btn-drag-done')!.addEventListener('click', () => {
      this.viewer.setArmDragEnabled(false);
    });

    document.getElementById('btn-drag-teach')!.addEventListener('click', () => {
      const tool = BUILTIN_TOOLS[this.activeToolName] || BUILTIN_TOOLS.tool_pen;
      const fk = forwardKinematics(this.currentJoints, tool.tframe);
      const q = mat3ToQuat(fk.rot);
      const pName = `pDrag${this.dragTeachCounter++}`;
      const decl = `  CONST robtarget ${pName} := [[${fk.pos.x.toFixed(1)}, ${fk.pos.y.toFixed(1)}, ${fk.pos.z.toFixed(1)}], [${q.w.toFixed(4)}, ${q.x.toFixed(4)}, ${q.y.toFixed(4)}, ${q.z.toFixed(4)}], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];`;
      this.insertCodeSnippet(decl, true);
      this.insertCodeSnippet(`    MoveL ${pName}, v150, fine, ${tool.name}\\WObj:=wobj0;`, false);
    });

    // 3D Annotator trigger buttons (in viewport toolbar & inside chat composer)
    const toggleAnnot = () => this.annotator.toggle('select');
    this.annotBtnEl.addEventListener('click', toggleAnnot);
    this.composerAnnotBtnEl.addEventListener('click', toggleAnnot);

    // Camera presets
    document.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.viewer.setCameraPreset(btn.dataset.cam as CameraPresetName);
      });
    });

    document.getElementById('btn-toggle-labels')!.addEventListener('click', () => {
      this.settings = { ...this.settings, showLabels: !this.settings.showLabels };
      saveAppSettings(this.settings);
      this.applyAllSettings();
    });

    document.getElementById('btn-clear-trace')!.addEventListener('click', () => {
      this.viewer.clearOverlays();
    });

    // Playback controls (always recompute trajectory when program code was edited!)
    this.playBtnEl.addEventListener('click', () => {
      this.resetAnim = null;
      if (this.codeDirtyForPlay || !this.simResult || this.simResult.samples.length <= 1) {
        this.runSimulation(true);
        return;
      }
      if (this.sampleIndex >= this.simResult.samples.length - 1) {
        this.sampleIndex = 0;
        this.playTime = 0;
      }
      this.isPlaying = !this.isPlaying;
      this.playBtnEl.textContent = this.isPlaying ? '❚❚ 暂停' : '▶ 播放';
    });

    document.getElementById('btn-stop')!.addEventListener('click', () => this.stopSimulation(false));
    document.getElementById('btn-playback-stop')?.addEventListener('click', () => this.stopSimulation(false));
    document.getElementById('btn-step-prev')!.addEventListener('click', () => this.stepSample(-1));
    document.getElementById('btn-step-next')!.addEventListener('click', () => this.stepSample(1));

    this.timelineEl.addEventListener('input', () => {
      if (!this.simResult) return;
      this.resetAnim = null;
      this.isPlaying = false;
      this.playBtnEl.textContent = '▶ 播放';
      this.sampleIndex = Number(this.timelineEl.value);
      const s = this.simResult.samples[this.sampleIndex];
      if (s) {
        this.playTime = s.time;
        this.applySampleToUI(this.sampleIndex);
      }
    });

    (document.getElementById('speed-select') as HTMLSelectElement).addEventListener('change', (e) => {
      this.playbackSpeed = Number((e.target as HTMLSelectElement).value);
    });

    // Right Tabs
    document.querySelectorAll<HTMLButtonElement>('[data-rtab]').forEach((btn) => {
      btn.addEventListener('click', () => this.switchRightTab(btn.dataset.rtab as 'ai' | 'kb'));
    });

    // Knowledge Base Search & Filter
    const kbSearchEl = document.getElementById('kb-search') as HTMLInputElement;
    kbSearchEl.addEventListener('input', () => {
      this.kbSearch = kbSearchEl.value.trim().toLowerCase();
      this.renderKnowledgeBasePane();
    });

    document.querySelectorAll<HTMLButtonElement>('[data-kbcat]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.kbFilter = btn.dataset.kbcat as KBCategoryFilter;
        document.querySelectorAll<HTMLButtonElement>('[data-kbcat]').forEach((b) => {
          b.classList.toggle('active', b === btn);
        });
        this.renderKnowledgeBasePane();
      });
    });

    // Prevent quick-bar clicks from blurring the input before click handler fires
    this.aiQuickBarEl.addEventListener('mousedown', (e) => {
      e.preventDefault();
    });

    // Quick AI prompts
    document.querySelectorAll<HTMLButtonElement>('[data-prompt]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.composerFocused = false;
        this.chatInputEl.blur();
        this.syncComposerUX();
        this.sendChatMessage(btn.dataset.prompt!);
      });
    });

    // Accept Tab ghost prediction by clicking the Tab badge pill
    this.acceptPredictionBtnEl.addEventListener('mousedown', (e) => {
      e.preventDefault();
    });
    this.acceptPredictionBtnEl.addEventListener('click', () => {
      this.acceptPredictedPrompt();
    });

    // Composer Model Picker Popover
    this.modelPickerBtnEl.addEventListener('click', (e) => {
      e.stopPropagation();
      this.modelPickerOpen = !this.modelPickerOpen;
      this.modelPickerMenuEl.classList.toggle('open', this.modelPickerOpen);
      if (this.modelPickerOpen) {
        this.modelPickerSearch = '';
        this.renderModelPickerMenu();
      }
    });

    document.addEventListener('click', (e) => {
      if (
        this.modelPickerOpen &&
        !this.modelPickerMenuEl.contains(e.target as Node) &&
        !this.modelPickerBtnEl.contains(e.target as Node)
      ) {
        this.modelPickerOpen = false;
        this.modelPickerMenuEl.classList.remove('open');
      }
    });

    const submitChat = () => {
      const txt = this.chatInputEl.value.trim();
      const attachment = this.pendingPick;
      if (!txt && !attachment) return;

      const finalPrompt =
        txt ||
        `我刚才在 3D 场景中标注了「${attachment!.partName}」（机器人基坐标 [${attachment!.robotPosMm.join(', ')}] mm），请结合标注截图帮我分析或给出对应的 RAPID 程序。`;

      this.chatInputEl.value = '';
      this.clearPredictedPrompt();
      this.composerFocused = false;
      this.chatInputEl.blur();
      this.syncComposerUX();
      this.setPendingPick(null);
      this.sendChatMessage(finalPrompt, attachment || undefined);
    };

    document.getElementById('btn-send-chat')!.addEventListener('click', submitChat);

    // Focus/input/IME animation controller for quick-bar & Tab prediction ghost text
    this.chatListEl.addEventListener('scroll', () => {
      this.syncChatScrollPin();
    });

    this.chatListEl.addEventListener(
      'wheel',
      (e) => {
        if (e.deltaY < 0) {
          this.chatPinnedToBottom = false;
          this.updateScrollToBottomBtn();
        }
      },
      { passive: true }
    );

    this.scrollToBottomBtnEl.addEventListener('click', () => {
      this.chatPinnedToBottom = true;
      this.chatListEl.scrollTo({
        top: this.chatListEl.scrollHeight,
        behavior: 'smooth',
      });
      this.updateScrollToBottomBtn();
    });

    this.chatInputEl.addEventListener('focus', () => {
      this.composerFocused = true;
      this.syncComposerUX();
    });

    this.chatInputEl.addEventListener('pointerdown', () => {
      this.composerFocused = true;
      this.syncComposerUX();
    });

    this.chatInputEl.addEventListener('blur', (e) => {
      const nextTarget = e.relatedTarget as Node | null;
      if (nextTarget && this.aiQuickBarEl.contains(nextTarget)) return;
      this.composerFocused = false;
      this.syncComposerUX();
    });

    this.chatInputEl.addEventListener('compositionstart', () => {
      this.isComposingInput = true;
      this.syncComposerUX();
    });

    this.chatInputEl.addEventListener('compositionend', () => {
      this.isComposingInput = false;
      this.syncComposerUX();
    });

    this.chatInputEl.addEventListener('input', () => {
      this.syncComposerUX();
    });

    // Enter to send, Shift+Enter for newline, Tab to accept predicted next prompt
    this.chatInputEl.addEventListener('keydown', (e) => {
      if (e.isComposing || e.keyCode === 229) return;
      if (e.key === 'Tab' && this.predictedNextPrompt && this.chatInputEl.value.length === 0) {
        e.preventDefault();
        this.acceptPredictedPrompt();
        return;
      }
      if (e.key === 'Enter' && !e.shiftKey) {
        e.preventDefault();
        submitChat();
      }
    });

    // Lightbox close
    const lightbox = document.getElementById('img-lightbox')!;
    lightbox.addEventListener('click', () => lightbox.classList.remove('open'));
  }

  private renderModelPickerMenu() {
    const allMap = new Map<string, AvailableModelInfo>();
    for (const m of this.availableModels) allMap.set(m.id, m);
    for (const cid of this.settings.customModels) {
      if (!allMap.has(cid)) allMap.set(cid, { id: cid, label: cid });
    }
    if (this.settings.aiModel && !allMap.has(this.settings.aiModel)) {
      allMap.set(this.settings.aiModel, { id: this.settings.aiModel, label: this.settings.aiModel });
    }

    const q = this.modelPickerSearch.trim().toLowerCase();
    const visible = Array.from(allMap.values()).filter(
      (m) => !this.settings.hiddenModels.includes(m.id) && (!q || `${m.id} ${m.label}`.toLowerCase().includes(q))
    );
    const starred = visible.filter((m) => this.settings.starredModels.includes(m.id));
    const others = visible.filter((m) => !this.settings.starredModels.includes(m.id));

    const renderItem = (m: AvailableModelInfo) => `
      <button type="button" class="mp-item ${this.settings.aiModel === m.id ? 'active' : ''}" data-select-model="${escapeHtml(m.id)}">
        <span class="mp-item-star">${this.settings.starredModels.includes(m.id) ? '★' : '✦'}</span>
        <span class="mp-item-text">
          <span class="mp-item-label">${escapeHtml(m.label)}</span>
          ${m.label !== m.id ? `<span class="mp-item-id">${escapeHtml(m.id)}</span>` : ''}
        </span>
        ${this.settings.aiModel === m.id ? '<span class="mp-item-check">✓</span>' : ''}
      </button>
    `;

    this.modelPickerMenuEl.innerHTML = `
      <div class="mp-search-box">
        <input type="text" class="mp-search-input" id="mp-search-input" value="${escapeHtml(this.modelPickerSearch)}" placeholder="搜索模型..." />
      </div>
      <div class="mp-items-scroll">
        ${starred.length > 0 ? `<div class="mp-group-head">收藏</div>${starred.map(renderItem).join('')}` : ''}
        ${others.length > 0 ? `${starred.length > 0 ? '<div class="mp-group-head">可用模型</div>' : ''}${others.map(renderItem).join('')}` : ''}
        ${visible.length === 0 ? '<div class="mp-empty">无匹配模型</div>' : ''}
      </div>
      <div class="mp-footer">
        <button type="button" class="mp-manage-btn" id="mp-open-settings">⚙ 管理模型与 API...</button>
      </div>
    `;

    const searchInput = this.modelPickerMenuEl.querySelector<HTMLInputElement>('#mp-search-input');
    searchInput?.addEventListener('click', (e) => e.stopPropagation());
    searchInput?.addEventListener('input', () => {
      const pos = searchInput.selectionStart ?? searchInput.value.length;
      this.modelPickerSearch = searchInput.value;
      this.renderModelPickerMenu();
      const next = this.modelPickerMenuEl.querySelector<HTMLInputElement>('#mp-search-input');
      if (next) {
        next.focus();
        next.setSelectionRange(pos, pos);
      }
    });

    this.modelPickerMenuEl.querySelectorAll<HTMLButtonElement>('[data-select-model]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const id = btn.dataset.selectModel!;
        this.settings = { ...this.settings, aiModel: id };
        saveAppSettings(this.settings);
        this.applyAllSettings();
        this.modelPickerOpen = false;
        this.modelPickerMenuEl.classList.remove('open');
      });
    });

    this.modelPickerMenuEl.querySelector('#mp-open-settings')?.addEventListener('click', (e) => {
      e.stopPropagation();
      this.modelPickerOpen = false;
      this.modelPickerMenuEl.classList.remove('open');
      this.settingsModal.open('models');
    });
  }

  private handleAnnotationAttached(payload: AnnotationSubmitPayload) {
    this.setRightSidebarCollapsed(false);
    this.switchRightTab('ai');
    this.setPendingPick({
      partName: payload.partName,
      meshName: payload.meshName,
      robotPosMm: payload.robotPosMm,
      regionCornersMm: payload.regionCornersMm,
      annotationTool: payload.tool,
      screenshotDataUrl: payload.screenshotDataUrl,
    });
    if (payload.comment) {
      const existing = this.chatInputEl.value.trim();
      this.chatInputEl.value = existing ? `${existing}\n${payload.comment}` : payload.comment;
    }
    this.chatInputEl.focus();
    this.syncComposerUX();
  }

  private setPendingPick(att: VisualPickAttachment | null) {
    this.pendingPick = att;
    if (!att) {
      this.pickPreviewEl.classList.remove('visible');
      this.pickPreviewEl.innerHTML = '';
      this.chatInputEl.placeholder = '想问什么都可以，按 Enter 发送（Shift+Enter 换行）';
      return;
    }

    const modeTag =
      att.annotationTool === 'region' ? '框选' : att.annotationTool === 'draw' ? '画笔' : '点选';

    this.pickPreviewEl.classList.add('visible');
    this.pickPreviewEl.innerHTML = `
      <img class="pick-thumb" src="${att.screenshotDataUrl}" alt="3D 标注截图" title="点击放大查看" />
      <div class="pick-meta">
        <div class="pick-meta-title"><span class="pick-mode-chip">${modeTag}</span> ${escapeHtml(att.partName)}</div>
        <div class="pick-meta-coord">基坐标 [${att.robotPosMm.join(', ')}] mm</div>
      </div>
      <button type="button" class="pick-remove-btn" title="移除截图附件">✕</button>
    `;

    this.pickPreviewEl.querySelector('.pick-thumb')!.addEventListener('click', () => {
      this.openImageLightbox(att.screenshotDataUrl);
    });
    this.pickPreviewEl.querySelector('.pick-remove-btn')!.addEventListener('click', () => {
      this.setPendingPick(null);
    });
    this.chatInputEl.placeholder = `已附加「${att.partName}」标注截图，输入问题按 Enter 发送...`;
  }

  private openImageLightbox(src: string) {
    const lightbox = document.getElementById('img-lightbox')!;
    const img = document.getElementById('img-lightbox-target') as HTMLImageElement;
    img.src = src;
    lightbox.classList.add('open');
  }

  private switchRightTab(tab: 'ai' | 'kb') {
    document.querySelectorAll<HTMLButtonElement>('[data-rtab]').forEach((b) => {
      b.classList.toggle('active', b.dataset.rtab === tab);
    });
    document.getElementById('pane-ai')!.classList.toggle('active', tab === 'ai');
    document.getElementById('pane-kb')!.classList.toggle('active', tab === 'kb');
  }

  private loadTask(task: ExperimentTask, switchCamera: boolean) {
    this.currentTask = task;
    const taskSel = document.getElementById('task-select') as HTMLSelectElement;
    if (taskSel.value !== task.id) taskSel.value = task.id;
    document.getElementById('task-objective')!.innerHTML =
      task.group === 'free'
        ? `<strong>自由模式：</strong>${escapeHtml(task.objective)}`
        : `<strong>任务目标：</strong>${escapeHtml(task.objective)}`;
    this.editor.setValue(task.defaultCode);
    this.simResult = null;
    this.resetAnim = null;
    this.isPlaying = false;
    this.playBtnEl.textContent = '▶ 播放';
    this.sampleIndex = 0;
    this.playTime = 0;
    this.timelineEl.max = '0';
    this.timelineEl.value = '0';
    this.timeLabelEl.textContent = '0.0s / 0.0s';

    this.viewer.clearOverlays();
    this.viewer.setArmDragEnabled(false);
    this.viewer.setCylinderManualTarget(false);
    this.viewer.setCylinderStroke(0, false);
    this.viewer.initWorkpieces(createDefaultWorkpieces(task.id));
    this.currentJoints = [...HOME_JOINTS] as JointAngles;
    this.viewer.setJoints(HOME_JOINTS);
    const defaultTool = getTaskInitialTool(task.id);
    this.activeToolName = defaultTool;
    this.toolQuickSelectEl.value = defaultTool;
    this.rackSlotOccupants = [
      defaultTool === 'tool_gripper' ? null : 'tool_gripper',
      defaultTool === 'tool_pen' ? null : 'tool_pen',
      defaultTool === 'tool_suction' ? null : 'tool_suction',
    ];
    const resetIo: IOState = {
      do_suction: false,
      do_gripper: false,
      do_glue: false,
      do_drill: false,
      do_clamp: false,
      do_tool_lock: defaultTool !== 'tool0',
      do_cylinder: false,
    };
    this.viewer.setActiveToolData(BUILTIN_TOOLS[defaultTool]);
    this.viewer.setIOVisuals(resetIo);
    this.flexPendant.syncState({
      joints: HOME_JOINTS,
      toolName: defaultTool,
      io: resetIo,
      execLine: 1,
      statusText: `已切换任务：${task.title}`,
    });
    this.flexPendant.setDiagnosticsAndLogs([], []);
    this.updateTelemetryHUD(HOME_JOINTS, BUILTIN_TOOLS[defaultTool], resetIo);
    if (switchCamera) {
      this.viewer.setCameraPreset(task.cameraPreset);
    }
    this.renderDiagnostics();
    this.scheduleAutoCheck(120);
  }

  private scheduleAutoCheck(delayMs = 450) {
    if (this.autoCheckTimer !== null) {
      window.clearTimeout(this.autoCheckTimer);
    }
    this.autoCheckTimer = window.setTimeout(() => {
      this.autoCheckTimer = null;
      this.runAutoStaticCheck();
    }, delayMs);
  }

  private runAutoStaticCheck() {
    if (!this.editor || this.isPlaying) return;
    const code = this.editor.getValue();
    const ast = parseRapid(code);
    const env = getBuiltinEnv();
    const interpreted = interpretRapid(ast, env);
    const sceneCfg = getSceneConfig(this.currentTask.id);
    const initialToolName = getTaskInitialTool(this.currentTask.id);
    const initialToolType = BUILTIN_TOOLS[initialToolName]?.toolType ?? 'none';
    const result = simulateCommands(
      interpreted.commands,
      interpreted.diagnostics,
      interpreted.tools,
      interpreted.wobjs,
      sceneCfg,
      HOME_JOINTS,
      this.currentTask.evaluator,
      initialToolType
    );

    this.simResult = result;
    this.isApplyingAutoDiagnostics = true;
    try {
      this.editor.setSimDiagnostics(result.diagnostics);
    } finally {
      this.isApplyingAutoDiagnostics = false;
    }

    const firstPosErr = result.diagnostics.find((d) => d.severity === 'error' && d.worldPos);
    this.viewer.setErrorMarker(firstPosErr?.worldPos);
    this.renderDiagnostics();
    this.flexPendant.setDiagnosticsAndLogs(result.diagnostics, result.logs);
  }

  private updateAIQuickDiagButton(errs: number, warns: number) {
    const btn = document.getElementById('chip-ai-diag');
    const label = document.getElementById('chip-ai-diag-label');
    if (!btn || !label) return;
    if (errs === 0 && warns === 0) {
      btn.classList.add('hidden');
      btn.classList.remove('is-err', 'is-warn');
      return;
    }
    btn.classList.remove('hidden');
    btn.classList.toggle('is-err', errs > 0);
    btn.classList.toggle('is-warn', errs === 0 && warns > 0);
    label.textContent = errs > 0 ? `诊断 ${errs} 个报错` : `检查 ${warns} 条警告`;
  }

  private insertCodeSnippet(snippet: string, isTargetDecl = false) {
    this.setLeftSidebarCollapsed(false);
    this.editor.insertSnippet(snippet, isTargetDecl);
  }

  private runSimulation(autoPlay: boolean) {
    this.resetAnim = null;
    const code = this.editor.getValue();
    const ast = parseRapid(code);
    const env = getBuiltinEnv();
    const interpreted = interpretRapid(ast, env);
    const sceneCfg = getSceneConfig(this.currentTask.id);

    this.viewer.initWorkpieces(sceneCfg.workpieces);
    const initialToolName = getTaskInitialTool(this.currentTask.id);
    const initialToolType = BUILTIN_TOOLS[initialToolName]?.toolType ?? 'none';
    const result = simulateCommands(
      interpreted.commands,
      interpreted.diagnostics,
      interpreted.tools,
      interpreted.wobjs,
      sceneCfg,
      HOME_JOINTS,
      this.currentTask.evaluator,
      initialToolType
    );

    this.simResult = result;
    this.codeDirtyForPlay = false;
    this.sampleIndex = 0;
    this.playTime = 0;

    this.timelineEl.max = String(Math.max(0, result.samples.length - 1));
    this.timelineEl.value = '0';

    this.viewer.renderFullTrajectoryPreview(result.samples);

    const firstPosErr = result.diagnostics.find((d) => d.severity === 'error' && d.worldPos);
    this.viewer.setErrorMarker(firstPosErr?.worldPos);

    this.editor.setSimDiagnostics(result.diagnostics);
    this.renderDiagnostics();
    this.flexPendant.setDiagnosticsAndLogs(result.diagnostics, result.logs);

    if (result.samples.length > 0) {
      this.applySampleToUI(0);
    }

    if (autoPlay && result.samples.length > 1) {
      this.isPlaying = true;
      this.playBtnEl.textContent = '❚❚ 暂停';
    } else {
      this.isPlaying = false;
      this.playBtnEl.textContent = '▶ 播放';
    }
  }

  private finishResetInstant() {
    this.resetAnim = null;
    this.isPlaying = false;
    this.playBtnEl.textContent = '▶ 播放';
    this.sampleIndex = 0;
    this.playTime = 0;
    this.timelineEl.value = '0';
    this.viewer.setCylinderManualTarget(false);
    this.viewer.setCylinderStroke(0, false);
    this.viewer.initWorkpieces(createDefaultWorkpieces(this.currentTask.id));
    this.currentJoints = [...HOME_JOINTS] as JointAngles;
    this.viewer.setJoints(HOME_JOINTS);
    this.viewer.renderGlueTrace([], 0);
    this.editor.setActiveExecLine(undefined);
    if (this.simResult && this.simResult.samples.length > 0) {
      this.applySampleToUI(0);
    } else {
      const tool = BUILTIN_TOOLS[this.activeToolName] || BUILTIN_TOOLS.tool_pen;
      this.flexPendant.syncState({ joints: HOME_JOINTS, execLine: 1, statusText: '已复位至原点 jHome' });
      this.updateTelemetryHUD(HOME_JOINTS, tool, undefined, undefined, '已复位');
    }
  }

  private stopSimulation(forceInstant = false) {
    const now = performance.now();
    const isRapidClick = now - this.lastResetClickMs < 480;
    this.lastResetClickMs = now;

    this.isPlaying = false;
    this.playBtnEl.textContent = '▶ 播放';

    // Rapid second click / clicking while already homing => instant forced teleport reset!
    if (forceInstant || this.resetAnim !== null || isRapidClick) {
      this.finishResetInstant();
      return;
    }

    const maxDeg = Math.max(...this.currentJoints.map((v, i) => Math.abs(v - HOME_JOINTS[i])));
    const cylExtended = this.viewer.getCylinderExtended();
    if (maxDeg < 0.8 && !cylExtended) {
      this.finishResetInstant();
      return;
    }

    // Smooth joint-space return trajectory back to jHome
    this.resetAnim = {
      startMs: now,
      durationMs: Math.max(480, Math.min(1150, maxDeg * 8.5)),
      fromJoints: [...this.currentJoints] as JointAngles,
      fromCyl: cylExtended ? 1 : 0,
    };
    this.flexPendant.syncState({ statusText: '正在沿轨迹复位回原点...（连击可瞬间复位）' });
  }

  private stepSample(delta: number) {
    if (this.codeDirtyForPlay || !this.simResult || this.simResult.samples.length === 0) {
      this.runSimulation(false);
      if (!this.simResult || this.simResult.samples.length === 0) return;
      if (delta < 0) return;
    }
    this.isPlaying = false;
    this.playBtnEl.textContent = '▶ 播放';
    const curLine = this.simResult.samples[this.sampleIndex]?.line;
    let nextIdx = this.sampleIndex + delta;
    while (
      nextIdx > 0 &&
      nextIdx < this.simResult.samples.length - 1 &&
      this.simResult.samples[nextIdx].line === curLine
    ) {
      nextIdx += delta;
    }
    this.sampleIndex = Math.max(0, Math.min(this.simResult.samples.length - 1, nextIdx));
    this.playTime = this.simResult.samples[this.sampleIndex].time;
    this.applySampleToUI(this.sampleIndex);
  }

  private applySampleToUI(idx: number) {
    if (!this.simResult) return;
    const sample = this.simResult.samples[idx];
    if (!sample) return;

    this.viewer.applySample(sample, this.simResult.samples, idx);
    this.currentJoints = [...sample.joints] as JointAngles;
    this.timelineEl.value = String(idx);
    this.timeLabelEl.textContent = `${sample.time.toFixed(1)}s / ${this.simResult.totalDuration.toFixed(1)}s`;

    const toolName =
      sample.activeTool === 'glue_pen'
        ? 'tool_pen'
        : sample.activeTool === 'suction'
          ? 'tool_suction'
          : sample.activeTool === 'gripper'
            ? 'tool_gripper'
            : sample.activeTool === 'drill'
              ? 'tool_drill'
              : 'tool0';

    this.activeToolName = toolName;
    this.toolQuickSelectEl.value = toolName;

    this.flexPendant.syncState({
      joints: sample.joints,
      toolName,
      io: sample.io,
      execLine: sample.line,
      statusText: sample.statusText,
    });
    this.updateTelemetryHUD(sample.joints, BUILTIN_TOOLS[toolName], sample.io, sample.line, sample.statusText);
    this.editor.setActiveExecLine(sample.line, { scroll: true, selectLine: true });
  }

  private updateTelemetryHUD(
    joints: JointAngles,
    tool: ToolData,
    io?: IOState,
    line?: number,
    status?: string
  ) {
    const fk = forwardKinematics(joints, tool.tframe);
    const activeIo = io || {
      do_glue: false,
      do_suction: false,
      do_gripper: false,
      do_drill: false,
      do_clamp: false,
      do_tool_lock: true,
      do_cylinder: false,
    };
    const toolLabelMap: Record<string, string> = {
      tool0: '裸法兰',
      tool_pen: '描图笔',
      tool_suction: '真空吸盘',
      tool_gripper: '气动夹爪',
      tool_drill: '电钻工具',
    };
    const toolLabel = toolLabelMap[tool.name] || tool.name;
    this.lastIo = { ...activeIo };
    this.viewer?.syncCabinetHMIState({
      joints,
      toolName: tool.name,
      io: activeIo,
      execLine: line,
      statusText: status,
      playing: this.isPlaying,
    });
    this.hudEl.innerHTML = `
      <div class="hud-row"><span>末端坐标 (${toolLabel})</span><b>${fk.pos.x.toFixed(1)}, ${fk.pos.y.toFixed(1)}, ${fk.pos.z.toFixed(1)} mm</b></div>
      <div class="hud-row"><span>关节 1~3</span><b>${joints[0].toFixed(1)}° / ${joints[1].toFixed(1)}° / ${joints[2].toFixed(1)}°</b></div>
      <div class="hud-row"><span>关节 4~6</span><b>${joints[3].toFixed(1)}° / ${joints[4].toFixed(1)}° / ${joints[5].toFixed(1)}°</b></div>
      ${line !== undefined ? `<div class="hud-row"><span>执行第 ${line} 行</span><b class="hud-status-txt">${escapeHtml(status || '')}</b></div>` : ''}
      <div class="hud-io-strip">
        <span class="hud-io-pill ${activeIo.do_glue ? 'on' : ''}">出胶</span>
        <span class="hud-io-pill ${activeIo.do_suction ? 'on' : ''}">吸盘</span>
        <span class="hud-io-pill ${activeIo.do_gripper ? 'on' : ''}">夹爪</span>
        <span class="hud-io-pill ${activeIo.do_cylinder ? 'on' : ''}">气缸</span>
        <span class="hud-io-pill ${activeIo.do_drill ? 'on' : ''}">电钻</span>
        <span class="hud-io-pill ${activeIo.do_clamp ? 'on' : ''}">夹紧</span>
      </div>
    `;
  }

  private startPlaybackLoop() {
    const tick = (now: number) => {
      requestAnimationFrame(tick);
      if (!this.lastFrameTs) this.lastFrameTs = now;
      const dt = Math.min(0.1, (now - this.lastFrameTs) / 1000);
      this.lastFrameTs = now;

      if (this.resetAnim) {
        const rawT = Math.min(1, (now - this.resetAnim.startMs) / this.resetAnim.durationMs);
        // Smooth cubic ease-in-out return trajectory
        const t = rawT < 0.5 ? 4 * rawT * rawT * rawT : 1 - Math.pow(-2 * rawT + 2, 3) / 2;
        const j: JointAngles = [
          this.resetAnim.fromJoints[0] + (HOME_JOINTS[0] - this.resetAnim.fromJoints[0]) * t,
          this.resetAnim.fromJoints[1] + (HOME_JOINTS[1] - this.resetAnim.fromJoints[1]) * t,
          this.resetAnim.fromJoints[2] + (HOME_JOINTS[2] - this.resetAnim.fromJoints[2]) * t,
          this.resetAnim.fromJoints[3] + (HOME_JOINTS[3] - this.resetAnim.fromJoints[3]) * t,
          this.resetAnim.fromJoints[4] + (HOME_JOINTS[4] - this.resetAnim.fromJoints[4]) * t,
          this.resetAnim.fromJoints[5] + (HOME_JOINTS[5] - this.resetAnim.fromJoints[5]) * t,
        ];
        this.currentJoints = j;
        this.viewer.setJoints(j);
        if (this.resetAnim.fromCyl > 0) {
          this.viewer.setCylinderStroke(this.resetAnim.fromCyl * (1 - t), true);
        }
        const tool = BUILTIN_TOOLS[this.activeToolName] || BUILTIN_TOOLS.tool_pen;
        this.flexPendant.syncState({
          joints: j,
          statusText: `走轨迹复位中 ${Math.round(t * 100)}%（连击可瞬间归位）`,
        });
        this.updateTelemetryHUD(j, tool, undefined, undefined, `走轨迹复位 ${Math.round(t * 100)}%`);
        if (rawT >= 1) {
          this.finishResetInstant();
        }
        return;
      }

      if (this.isPlaying && this.simResult && this.simResult.samples.length > 1) {
        this.playTime += dt * this.playbackSpeed;
        const samples = this.simResult.samples;
        while (this.sampleIndex < samples.length - 1 && samples[this.sampleIndex + 1].time <= this.playTime) {
          this.sampleIndex++;
        }
        this.applySampleToUI(this.sampleIndex);

        if (this.sampleIndex >= samples.length - 1) {
          this.isPlaying = false;
          this.playBtnEl.textContent = '▶ 重播';
        }
      }
    };
    requestAnimationFrame(tick);
  }

  private focusDiagnostic(diag: Diagnostic) {
    this.setLeftSidebarCollapsed(false);
    this.editor.focusLine(diag.line, diag.column);
    if (diag.worldPos) {
      this.viewer.setErrorMarker(diag.worldPos);
    }
  }

  private buildToolChangeProgram(
    fromToolName: string,
    toToolName: string
  ): { code: string; summary: string } {
    const kb = getWorkstationKnowledge();
    const backCoords: Array<[number, number, number]> = [
      kb.toolRackSlots.gripper,
      kb.toolRackSlots.glue_pen,
      kb.toolRackSlots.suction,
    ];
    const cnMap: Record<string, string> = {
      tool_pen: '涂胶/描图笔',
      tool_suction: '真空吸盘',
      tool_gripper: '气动夹爪',
      tool_drill: '电钻工具',
      tool0: '裸法兰 tool0',
    };
    const homeSlotIdxMap: Record<string, number> = {
      tool_gripper: 0,
      tool_pen: 1,
      tool_suction: 2,
    };

    const getSlotInfo = (slotIdx: number) => ({
      varName: `pRackSlot${slotIdx + 1}`,
      cn: `${slotIdx + 1}号位`,
      pos: backCoords[slotIdx],
      isFront: false,
      hoverZ: slotIdx === 2 ? 25 : 55,
      exitHoverZ: slotIdx === 2 ? 45 : 55,
    });

    // Ensure currently mounted tool is not mistakenly marked still occupying a rack slot
    if (fromToolName !== 'tool0' && fromToolName !== 'tool_drill') {
      const staleIdx = this.rackSlotOccupants.indexOf(fromToolName);
      if (staleIdx >= 0) this.rackSlotOccupants[staleIdx] = null;
    }

    // Smart lookup: find where `toToolName` currently rests (or fall back to its home slot)
    let pickSlotIdx = this.rackSlotOccupants.indexOf(toToolName);
    if (pickSlotIdx < 0 && toToolName in homeSlotIdxMap) {
      pickSlotIdx = homeSlotIdxMap[toToolName];
    }

    // Smart return: prefer tool's own home slot if empty; otherwise auto-fill the nearest empty reachable slot!
    let returnSlotIdx = -1;
    if (fromToolName !== 'tool0' && fromToolName !== 'tool_drill') {
      const homeIdx = homeSlotIdxMap[fromToolName] ?? -1;
      if (homeIdx >= 0 && this.rackSlotOccupants[homeIdx] === null) {
        returnSlotIdx = homeIdx;
      } else {
        const emptyIdx = this.rackSlotOccupants.findIndex((o) => o === null);
        if (emptyIdx >= 0) {
          returnSlotIdx = emptyIdx;
        } else if (homeIdx >= 0) {
          returnSlotIdx = homeIdx;
        }
      }
      if (returnSlotIdx >= 0) {
        this.rackSlotOccupants[returnSlotIdx] = fromToolName;
      }
    }
    if (pickSlotIdx >= 0 && toToolName !== 'tool0' && toToolName !== 'tool_drill') {
      this.rackSlotOccupants[pickSlotIdx] = null;
    }

    const fromSlot =
      fromToolName === 'tool_drill'
        ? { varName: 'pRackDrill', cn: '前方独立支架', pos: kb.toolRackSlots.drill, isFront: true, hoverZ: 75, exitHoverZ: 75 }
        : returnSlotIdx >= 0
          ? getSlotInfo(returnSlotIdx)
          : null;
    const toSlot =
      toToolName === 'tool_drill'
        ? { varName: 'pRackDrill', cn: '前方独立支架', pos: kb.toolRackSlots.drill, isFront: true, hoverZ: 75, exitHoverZ: 75 }
        : pickSlotIdx >= 0
          ? getSlotInfo(pickSlotIdx)
          : null;

    const decls: string[] = [
      '  CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];',
    ];
    if (fromSlot) {
      const qStr = fromSlot.isFront ? '[0, 0, 1, 0]' : '[0, 1, 0, 0]';
      decls.push(
        `  CONST robtarget ${fromSlot.varName} := [[${fromSlot.pos[0].toFixed(1)}, ${fromSlot.pos[1].toFixed(1)}, ${fromSlot.pos[2].toFixed(1)}], ${qStr}, [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];`
      );
    }
    if (toSlot && (!fromSlot || toSlot.varName !== fromSlot.varName)) {
      const qStr = toSlot.isFront ? '[0, 0, 1, 0]' : '[0, 1, 0, 0]';
      decls.push(
        `  CONST robtarget ${toSlot.varName} := [[${toSlot.pos[0].toFixed(1)}, ${toSlot.pos[1].toFixed(1)}, ${toSlot.pos[2].toFixed(1)}], ${qStr}, [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];`
      );
    }

    const steps: string[] = [];
    if (fromSlot) {
      steps.push(`    ! 1. 智能归还「${cnMap[fromToolName] || fromToolName}」至空位：${fromSlot.cn}`);
      if (fromSlot.isFront) {
        // 电钻前方独立支架多段归还轨迹：先到开口外侧 (-X) -> 降至插槽高度 -> 沿 +X 滑入 U 型开口（避免撞板）-> 下落入定位销 -> 解锁抬起
        steps.push(`    MoveJ Offs(${fromSlot.varName}, -85, 0, 65), v500, z10, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${fromSlot.varName}, -85, 0, 14), v240, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${fromSlot.varName}, 0, 0, 14), v160, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL ${fromSlot.varName}, v100, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    SetDO do_tool_lock, 0;`);
        steps.push(`    WaitTime 0.25;`);
        steps.push(`    MoveL Offs(${fromSlot.varName}, 0, 0, 75), v300, z10, tool0\\WObj:=wobj0;`);
      } else {
        // 真实挂架归还轨迹：保持微抬 11mm 沿 -X 滑入叉口（避开下法兰撞板）-> 垂直下插 11mm 入定位孔（孔深 8.3mm）-> 解锁抬起
        steps.push(`    MoveJ Offs(${fromSlot.varName}, 75, 0, ${fromSlot.exitHoverZ}), v500, z10, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${fromSlot.varName}, 75, 0, 11), v240, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${fromSlot.varName}, 0, 0, 11), v160, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL ${fromSlot.varName}, v100, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    SetDO do_tool_lock, 0;`);
        steps.push(`    WaitTime 0.25;`);
        steps.push(`    MoveL Offs(${fromSlot.varName}, 0, 0, ${fromSlot.hoverZ}), v300, z10, tool0\\WObj:=wobj0;`);
      }
    }

    if (toSlot) {
      steps.push(`    ! ${fromSlot ? '2' : '1'}. 智能前往 ${toSlot.cn} 拾取「${cnMap[toToolName] || toToolName}」`);
      steps.push(`    MoveJ Offs(${toSlot.varName}, 0, 0, ${toSlot.hoverZ}), v500, z10, tool0\\WObj:=wobj0;`);
      steps.push(`    MoveL ${toSlot.varName}, v160, fine, tool0\\WObj:=wobj0;`);
      steps.push(`    SetDO do_tool_lock, 1;`);
      steps.push(`    WaitTime 0.25;`);
      if (toSlot.isFront) {
        // 电钻前方独立支架多段取出轨迹：垂直微抬 14mm 拔出定位销 -> 沿 -X 平移出 U 型开口（防穿模）-> 抬升离开
        steps.push(`    MoveL Offs(${toSlot.varName}, 0, 0, 14), v120, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${toSlot.varName}, -85, 0, 14), v240, z5, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${toSlot.varName}, -85, 0, 65), v300, z10, tool0\\WObj:=wobj0;`);
      } else {
        // 真实挂架取出轨迹：微抬 11mm 拔出两根锥形定位销（8.3mm深，同时留出下法兰与挂板间余隙）-> 沿 +X 退出 U 型叉口 -> 抬升离开
        steps.push(`    MoveL Offs(${toSlot.varName}, 0, 0, 11), v120, fine, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${toSlot.varName}, 75, 0, 11), v240, z5, tool0\\WObj:=wobj0;`);
        steps.push(`    MoveL Offs(${toSlot.varName}, 75, 0, ${toSlot.exitHoverZ}), v300, z10, tool0\\WObj:=wobj0;`);
      }
    }

    const emptyNums = this.rackSlotOccupants
      .map((occ, idx) => (occ === null ? `${idx + 1}号` : null))
      .filter((v): v is string => Boolean(v));
    if (toToolName === 'tool_drill') {
      emptyNums.push('前方独立支架');
    }
    const parts: string[] = [];
    if (fromSlot && fromToolName !== 'tool0') {
      parts.push(`「${cnMap[fromToolName] || fromToolName}」→补入${fromSlot.cn}`);
    }
    if (toSlot && toToolName !== 'tool0') {
      parts.push(`从${toSlot.cn}取「${cnMap[toToolName] || toToolName}」`);
    } else if (toToolName === 'tool0') {
      parts.push('切换为裸法兰 tool0');
    }
    const emptyLabel = emptyNums.length > 0 ? emptyNums.join('、') : '无';
    const summary = `智能快换：${parts.join('，')}（当前空位：${emptyLabel}）`;

    steps.push(`    MoveAbsJ jHome, v500, fine, ${toToolName};`);
    steps.push(`    TPWrite "${summary}";`);

    return {
      code: `MODULE MainModule
  ! =========================================================
  ! 智能自动快换末端工具程序（RKH01-02 · 哪里空补哪里）
  ! =========================================================
${decls.join('\n')}

  PROC main()
${steps.join('\n')}
  ENDPROC
ENDMODULE`,
      summary,
    };
  }

  private performPhysicalToolChange(fromToolName: string, toToolName: string) {
    this.resetAnim = null;
    if (this.viewer.isArmDragEnabled()) {
      this.viewer.setArmDragEnabled(false);
    }

    const fromTool = BUILTIN_TOOLS[fromToolName] || BUILTIN_TOOLS.tool0;
    const toTool = BUILTIN_TOOLS[toToolName] || BUILTIN_TOOLS.tool0;
    const { code, summary } = this.buildToolChangeProgram(fromToolName, toToolName);
    this.pendingToolChangeCode = code;

    const parsed = parseRapid(code);
    const interp = interpretRapid(parsed, getBuiltinEnv());
    const sim = simulateCommands(
      interp.commands,
      interp.diagnostics,
      interp.tools,
      interp.wobjs,
      getSceneConfig(this.currentTask.id),
      this.currentJoints,
      undefined,
      fromTool.toolType
    );

    if (sim.samples.length > 1) {
      this.simResult = sim;
      this.viewer.clearOverlays();
      this.viewer.renderFullTrajectoryPreview(sim.samples);
      this.timelineEl.max = String(sim.samples.length - 1);
      this.sampleIndex = 0;
      this.playTime = 0;
      this.isPlaying = true;
      this.lastFrameTs = performance.now();
      this.playBtnEl.textContent = '⏸ 暂停';
      this.applySampleToUI(0);
      // Preserve user's selected target tool in dropdown during physical tool-change animation
      this.toolQuickSelectEl.value = toToolName;
    } else {
      this.activeToolName = toToolName;
      this.toolQuickSelectEl.value = toToolName;
      this.viewer.setActiveToolData(toTool);
      this.flexPendant.syncState({ toolName: toToolName, statusText: `已切换工具：${toToolName}` });
      this.updateTelemetryHUD(this.currentJoints, toTool, undefined);
    }

    const txtEl = document.getElementById('tcb-text');
    if (txtEl) {
      txtEl.textContent = summary;
    }
    this.toolChangeBannerEl.classList.add('visible');
  }

  private renderDiagnostics() {
    if (!this.simResult) {
      this.updateAIQuickDiagButton(0, 0);
      this.diagBadgesEl.innerHTML = '<span class="badge ok">就绪</span>';
      this.diagListEl.innerHTML =
        '<div class="diag-empty-tip">按 <b>Ctrl/Cmd + Enter</b> 运行仿真；编辑器支持代码补全、悬停文档、<b>Ctrl/Cmd+F</b> 查找、<b>Ctrl/Cmd+/</b> 注释。</div>';
      return;
    }

    const errs = this.simResult.diagnostics.filter((d) => d.severity === 'error');
    const warns = this.simResult.diagnostics.filter((d) => d.severity === 'warning');
    this.updateAIQuickDiagButton(errs.length, warns.length);

    const badges: string[] = [];
    if (errs.length > 0) badges.push(`<span class="badge err">${errs.length} 错误</span>`);
    if (warns.length > 0) badges.push(`<span class="badge warn">${warns.length} 警告</span>`);
    if (errs.length === 0 && warns.length === 0) badges.push(`<span class="badge ok">✓ 0 错误</span>`);
    if (this.simResult.evaluation) {
      const ev = this.simResult.evaluation;
      badges.push(`<span class="badge ${ev.passed ? 'ok' : 'warn'}">${ev.score}分</span>`);
    } else if (this.currentTask.group === 'free') {
      badges.push(`<span class="badge ok">自由模式 · ${this.simResult.totalDuration.toFixed(1)}s</span>`);
    }
    this.diagBadgesEl.innerHTML = badges.join('');

    const blocks: string[] = [];

    if (this.simResult.evaluation) {
      const ev = this.simResult.evaluation;
      blocks.push(`
        <div class="eval-card">
          <div class="eval-score-row">
            <span>实验考核判定：${ev.passed ? '✅ 已通过' : '⚠ 未完全达标'}</span>
            <span class="eval-score ${ev.passed ? 'pass' : 'fail'}">${ev.score} / 100</span>
          </div>
          ${ev.checks
            .map(
              (c) =>
                `<div class="eval-check"><span>${c.passed ? '✅' : '❌'}</span><span><b>${escapeHtml(c.name)}</b>：${escapeHtml(c.detail)}</span></div>`
            )
            .join('')}
        </div>
      `);
    } else if (this.currentTask.group === 'free' && errs.length === 0) {
      blocks.push(`
        <div class="eval-card">
          <div class="eval-score-row">
            <span>🚀 自由训练仿真通过</span>
            <span class="eval-score pass">耗时 ${this.simResult.totalDuration.toFixed(2)}s</span>
          </div>
          <div class="eval-check"><span>✅</span><span>无语法、逆解超限或桌面碰撞错误，可拖动下方时间轴回放轨迹。</span></div>
        </div>
      `);
    }

    this.simResult.diagnostics.forEach((d, idx) => {
      blocks.push(`
        <div class="diag-item ${d.severity}" data-diag-idx="${idx}">
          <div class="diag-item-head">
            <span><b>[${d.code}] 第 ${d.line} 行</b> · ${d.category}</span>
            <span>定位 ↗</span>
          </div>
          <div class="diag-item-msg">${escapeHtml(d.message)}</div>
          ${d.hint ? `<div class="diag-item-hint">💡 ${escapeHtml(d.hint)}</div>` : ''}
        </div>
      `);
    });

    if (this.simResult.logs.length > 0) {
      blocks.push(`
        <div class="diag-tp-logs">
          <b>示教器 TPWrite / I/O 日志：</b><br/>
          ${this.simResult.logs.map((l) => `· [L${l.line}] ${escapeHtml(l.text)}`).join('<br/>')}
        </div>
      `);
    }

    this.diagListEl.innerHTML = blocks.join('');
    this.diagListEl.querySelectorAll<HTMLElement>('[data-diag-idx]').forEach((el) => {
      el.addEventListener('click', () => {
        const d = this.simResult?.diagnostics[Number(el.dataset.diagIdx)];
        if (d) this.focusDiagnostic(d);
      });
    });
  }

  private copyWithFeedback(text: string, btn: HTMLButtonElement) {
    const orig = btn.textContent;
    navigator.clipboard?.writeText(text).catch(() => {});
    btn.textContent = '✓ 已复制';
    btn.classList.add('copied');
    setTimeout(() => {
      btn.textContent = orig;
      btn.classList.remove('copied');
    }, 1100);
  }

  private renderKnowledgeBasePane() {
    const kb = getWorkstationKnowledge();
    const host = document.getElementById('kb-list')!;
    const q = this.kbSearch;
    const cat = this.kbFilter;

    const sections: string[] = [];

    const coordRows: Array<{
      name: string;
      code: string;
      color: string;
      xyz: [number, number, number];
      coords: string;
      preset: CameraPresetName;
    }> = [
      {
        name: '涂胶学习板中心',
        code: 'RKH01-03-01',
        color: '#f97316',
        xyz: kb.boardCenter,
        coords: `[${kb.boardCenter.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'glue',
      },
      {
        name: '学习板左侧阵列首件',
        code: 'FOR 2×2 练习区',
        color: '#f43f5e',
        xyz: kb.boardArrayOrigin,
        coords: `[${kb.boardArrayOrigin.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'glue',
      },
      {
        name: '快换工具架 · 1号气动夹爪',
        code: 'RKH01-02 (tool_gripper)',
        color: '#eab308',
        xyz: kb.toolRackSlots.gripper,
        coords: `[${kb.toolRackSlots.gripper.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'toolrack',
      },
      {
        name: '快换工具架 · 2号涂胶/描图笔',
        code: 'RKH01-02 (tool_pen)',
        color: '#f97316',
        xyz: kb.toolRackSlots.glue_pen,
        coords: `[${kb.toolRackSlots.glue_pen.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'toolrack',
      },
      {
        name: '快换工具架 · 3号真空吸盘',
        code: 'RKH01-02 (tool_suction)',
        color: '#38bdf8',
        xyz: kb.toolRackSlots.suction,
        coords: `[${kb.toolRackSlots.suction.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'toolrack',
      },
      {
        name: '前方独立支架 · 电钻工具',
        code: 'tool_drill (主轴钻头)',
        color: '#06b6d4',
        xyz: kb.toolRackSlots.drill,
        coords: `[${kb.toolRackSlots.drill.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'toolrack',
      },
      {
        name: '气缸滑台 H形件#1',
        code: 'RKH01-05 (do_cylinder=1)',
        color: '#ec4899',
        xyz: kb.cylinderPickOrigin,
        coords: `[${kb.cylinderPickOrigin.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'cylinder',
      },
      {
        name: 'TCP 标定下针',
        code: 'RKH01-03-02',
        color: '#eab308',
        xyz: kb.tcpNeedleTip,
        coords: `[${kb.tcpNeedleTip.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'tcp',
      },
      {
        name: '码垛滑道上端投放位',
        code: 'RKH01-04-07',
        color: '#14b8a6',
        xyz: kb.chuteDropPos,
        coords: `[${kb.chuteDropPos.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'chute',
      },
      {
        name: '码垛取料滑道出口',
        code: 'RKH01-04-07',
        color: '#10b981',
        xyz: kb.palletPickPos,
        coords: `[${kb.palletPickPos.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'chute',
      },
      {
        name: '码垛台放置基准',
        code: 'RKH01-04-03',
        color: '#0284c7',
        xyz: kb.palletPlaceOrigin,
        coords: `[${kb.palletPlaceOrigin.map((n) => n.toFixed(1)).join(', ')}]`,
        preset: 'pallet',
      },
    ];

    const matchedCoords = coordRows.filter(
      (r) => !q || `${r.name} ${r.code} ${r.coords}`.toLowerCase().includes(q)
    );

    if ((cat === 'all' || cat === 'coords') && matchedCoords.length > 0) {
      sections.push(`
        <div class="kb-section-header">
          <span class="kb-section-label">工位标定坐标 · 点击定位 3D</span>
          <span class="kb-section-unit">wobj0 · mm</span>
        </div>
        <div class="kb-coord-grid">
          ${matchedCoords
            .map(
              (r) => `
            <div class="kb-coord-row" data-kb-cam="${r.preset}" style="--station-color:${r.color}" title="点击平滑定位 3D 视角至「${escapeHtml(r.name)}」">
              <div class="kb-coord-top">
                <div class="kb-coord-info">
                  <div class="kb-coord-name">
                    <span class="kb-dot" style="background:${r.color}"></span>
                    <span class="kb-coord-title" title="${escapeHtml(r.name)}">${escapeHtml(r.name)}</span>
                  </div>
                  <div class="kb-sub-code" title="${escapeHtml(r.code)}">${escapeHtml(r.code)}</div>
                </div>
                <div class="kb-coord-actions">
                  <button type="button" class="kb-locate-btn" data-kb-cam="${r.preset}" title="定位 3D 视角">定位 ↗</button>
                  <button type="button" class="kb-mini-btn" data-kb-copy="${escapeHtml(r.coords)}" title="复制坐标数组">复制</button>
                </div>
              </div>
              <div class="kb-xyz-strip">
                <span class="kb-xyz-chip"><b>X</b>${r.xyz[0].toFixed(1)}</span>
                <span class="kb-xyz-chip"><b>Y</b>${r.xyz[1].toFixed(1)}</span>
                <span class="kb-xyz-chip"><b>Z</b>${r.xyz[2].toFixed(1)}</span>
              </div>
            </div>`
            )
            .join('')}
          <div class="kb-safety-note">
            安全底面 <code>Z ≥ ${kb.tableSurfaceZ} mm</code> · 向下姿态 <code>[0, 0, 1, 0]</code>
          </div>
        </div>
      `);
    }

    const matchedTools = kb.tools.filter(
      (t) => !q || `${t.name} ${t.desc}`.toLowerCase().includes(q)
    );
    const matchedSignals = kb.signals.filter(
      (s) => !q || `${s.name} ${s.desc}`.toLowerCase().includes(q)
    );

    if ((cat === 'all' || cat === 'tools') && (matchedTools.length > 0 || matchedSignals.length > 0)) {
      sections.push(`
        <div class="kb-section-label">🔧 快换工具 TCP 与数字量 I/O</div>
        <div class="kb-ref-card">
          ${
            matchedTools.length > 0
              ? `<div class="kb-ref-group">
                  <div class="kb-ref-subtitle">末端工具 (tooldata)</div>
                  ${matchedTools
                    .map(
                      (t) => `
                    <div class="kb-kv-row">
                      <code class="kb-code-chip" data-kb-copy="${escapeHtml(t.name)}" title="点击复制">${escapeHtml(t.name)}</code>
                      <span class="kb-kv-desc">${escapeHtml(t.desc)}</span>
                      <span class="kb-kv-tag">Z+${t.tcpOffset[2]}</span>
                    </div>`
                    )
                    .join('')}
                </div>`
              : ''
          }
          ${
            matchedSignals.length > 0
              ? `<div class="kb-ref-group">
                  <div class="kb-ref-subtitle">数字量输出 (signaldo)</div>
                  ${matchedSignals
                    .map(
                      (s) => `
                    <div class="kb-kv-row">
                      <code class="kb-code-chip io" data-kb-copy="${escapeHtml(s.name)}" title="点击复制">${escapeHtml(s.name)}</code>
                      <span class="kb-kv-desc">${escapeHtml(s.desc)}</span>
                    </div>`
                    )
                    .join('')}
                </div>`
              : ''
          }
        </div>
      `);
    }

    const catLabels: Record<string, { label: string; cls: string }> = {
      motion: { label: '运动', cls: 'cat-motion' },
      io: { label: 'I/O', cls: 'cat-io' },
      control: { label: '控制', cls: 'cat-control' },
      data: { label: '函数', cls: 'cat-data' },
      process: { label: '工艺', cls: 'cat-process' },
    };

    const matchedSnippets = RAPID_SNIPPETS.map((s, idx) => ({ s, idx })).filter(({ s }) => {
      const catOk =
        cat === 'all' ||
        (cat === 'motion' && s.category === 'motion') ||
        (cat === 'tools' && s.category === 'io') ||
        (cat === 'logic' && (s.category === 'control' || s.category === 'data' || s.category === 'process'));
      if (!catOk) return false;
      if (!q) return true;
      return `${s.title} ${s.syntax} ${s.description} ${s.example}`.toLowerCase().includes(q);
    });

    if (matchedSnippets.length > 0) {
      sections.push(`<div class="kb-section-label">📘 RAPID 常用指令速查（${matchedSnippets.length}）</div>`);
      for (const { s, idx } of matchedSnippets) {
        const badge = catLabels[s.category] || { label: '指令', cls: 'cat-data' };
        const [shortName, ...restTitle] = s.title.split('—').map((p) => p.trim());
        sections.push(`
          <div class="kb-card">
            <div class="kb-card-head">
              <div class="kb-card-title-wrap">
                <span class="kb-cat-tag ${badge.cls}">${badge.label}</span>
                <span class="kb-card-name">${escapeHtml(shortName)}</span>
                ${restTitle.length ? `<span class="kb-card-subtitle">${escapeHtml(restTitle.join(' — '))}</span>` : ''}
              </div>
              <div class="kb-card-actions">
                <button type="button" class="kb-mini-btn" data-kb-copy="${escapeHtml(s.example)}" title="复制示例代码">复制</button>
                <button type="button" class="kb-mini-btn primary" data-insert-kb="${idx}" title="插入到编辑器光标处">+ 插入</button>
              </div>
            </div>
            <div class="kb-syntax-bar">${escapeHtml(s.syntax)}</div>
            <div class="kb-card-desc">${escapeHtml(s.description)}</div>
            <pre class="kb-code-block"><code>${escapeHtml(s.example)}</code></pre>
          </div>
        `);
      }
    }

    if (sections.length === 0) {
      host.innerHTML = `<div class="kb-empty">未找到包含「${escapeHtml(this.kbSearch)}」的知识条目</div>`;
      return;
    }

    host.innerHTML = sections.join('');

    host.querySelectorAll<HTMLButtonElement>('[data-insert-kb]').forEach((btn) => {
      const snip = RAPID_SNIPPETS[Number(btn.dataset.insertKb)];
      btn.addEventListener('click', () => {
        this.insertCodeSnippet('    ' + snip.example.replace(/\n/g, '\n    '), false);
        const orig = btn.textContent;
        btn.textContent = '✓ 已插入';
        setTimeout(() => (btn.textContent = orig), 900);
      });
    });

    host.querySelectorAll<HTMLElement>('[data-kb-copy]').forEach((el) => {
      el.addEventListener('click', (e) => {
        e.stopPropagation();
        const val = el.dataset.kbCopy || '';
        if (el.tagName === 'BUTTON') {
          this.copyWithFeedback(val, el as HTMLButtonElement);
        } else {
          navigator.clipboard?.writeText(val).catch(() => {});
          el.classList.add('copied');
          setTimeout(() => el.classList.remove('copied'), 800);
        }
      });
    });

    host.querySelectorAll<HTMLElement>('[data-kb-cam]').forEach((el) => {
      el.addEventListener('click', (e) => {
        e.stopPropagation();
        this.viewer.setCameraPreset(el.dataset.kbCam as CameraPresetName);
      });
    });
  }

  private addWelcomeMessage() {
    this.chatHistory.push({
      role: 'assistant',
      content: `你好！我是 **MK-RKH01-00-00 工作站（ABB IRB 120）AI 教学智能体**。

你可以直接开始：
- **3D 标注提问**：点击输入框左下角的光标图标（或顶部 **标注**），支持 **点选 / 框选 / 画笔 / 橡皮**，在 3D 画面框选目标即可连同精确坐标发给我；
- **自由拖动示教**：单击 3D 机械臂或点击 **拖动机械臂** 即可直接拖拽机械臂实时逆解；
- **快捷交互**：按 **Enter** 发送（**Shift+Enter** 换行），生成代码支持一键载入运行！`,
    });
    this.renderChatMessages();
  }

  private clearPredictedPrompt() {
    this.predictAbort?.abort();
    this.predictAbort = null;
    this.predictedNextPrompt = '';
  }

  private acceptPredictedPrompt() {
    if (!this.predictedNextPrompt) return;
    const text = this.predictedNextPrompt;
    this.clearPredictedPrompt();
    this.chatInputEl.value = text;
    this.chatInputEl.focus();
    this.chatInputEl.setSelectionRange(text.length, text.length);
    this.composerFocused = true;
    this.syncComposerUX();
  }

  private syncComposerUX() {
    const hasText = this.chatInputEl.value.length > 0 || this.isComposingInput;
    const showQuickBar = this.composerFocused && !hasText;
    this.aiQuickBarEl.classList.toggle('open', showQuickBar);
    this.aiQuickBarEl.setAttribute('aria-hidden', showQuickBar ? 'false' : 'true');

    const showGhost = Boolean(this.predictedNextPrompt) && !hasText && !this.isAIStreaming;
    this.chatGhostTextEl.textContent = showGhost ? this.predictedNextPrompt : '';
    this.chatGhostLayerEl.classList.toggle('visible', showGhost);
    this.chatGhostLayerEl.setAttribute('aria-hidden', showGhost ? 'false' : 'true');
    this.chatInputEl.classList.toggle('has-ghost', showGhost);
  }

  private async triggerNextPromptPrediction() {
    this.clearPredictedPrompt();
    const seq = ++this.predictSeq;
    const ctrl = new AbortController();
    this.predictAbort = ctrl;

    const predicted = await predictNextUserMessage(
      this.getAIConfig(),
      this.chatHistory,
      {
        taskTitle: this.currentTask.title,
        taskObjective: this.currentTask.objective,
        code: this.editor.getValue(),
        simResult: this.simResult,
        knowledge: getWorkstationKnowledge(),
      },
      ctrl.signal
    );

    if (seq !== this.predictSeq || ctrl.signal.aborted || !predicted) return;
    this.predictedNextPrompt = predicted;
    this.syncComposerUX();
  }

  private async sendChatMessage(prompt: string, attachment?: VisualPickAttachment) {
    if (this.isAIStreaming) return;
    this.clearPredictedPrompt();
    this.syncComposerUX();
    this.switchRightTab('ai');
    this.chatHistory.push({ role: 'user', content: prompt, attachment });

    const assistantMsg: ChatMessage = { role: 'assistant', content: '正在结合工作站知识库与仿真结果思考中...' };
    this.chatHistory.push(assistantMsg);
    this.chatPinnedToBottom = true;
    this.renderChatMessages(true);

    this.isAIStreaming = true;
    let succeeded = false;
    try {
      const fullText = await askAITutor(
        this.getAIConfig(),
        this.chatHistory.slice(0, -2),
        prompt,
        {
          taskTitle: this.currentTask.title,
          taskObjective: this.currentTask.objective,
          code: this.editor.getValue(),
          simResult: this.simResult,
          knowledge: getWorkstationKnowledge(),
        },
        (partial) => {
          assistantMsg.content = partial;
          this.renderChatMessages(true);
        },
        attachment
      );
      assistantMsg.content = fullText;
      assistantMsg.codeBlock = extractRapidCodeBlock(fullText);
      succeeded = true;
    } catch (err) {
      assistantMsg.content = `❌ 请求 AI 模型接口失败：${String(err)}\n\n请检查右上角「⚙ 设置 → AI 模型与 API」中的配置是否正确。`;
    } finally {
      this.isAIStreaming = false;
      this.renderChatMessages(true);
      this.syncComposerUX();
    }

    // Fire secondary API call to predict the user's likely next follow-up prompt (Tab to accept)
    if (succeeded) {
      this.triggerNextPromptPrediction();
    }
  }

  private syncChatScrollPin() {
    const dist =
      this.chatListEl.scrollHeight - this.chatListEl.scrollTop - this.chatListEl.clientHeight;
    this.chatPinnedToBottom = dist <= 40;
    this.updateScrollToBottomBtn();
  }

  private updateScrollToBottomBtn() {
    const dist =
      this.chatListEl.scrollHeight - this.chatListEl.scrollTop - this.chatListEl.clientHeight;
    const shouldShow = dist > 48 && this.chatListEl.scrollHeight > this.chatListEl.clientHeight + 24;
    this.scrollToBottomBtnEl.classList.toggle('visible', shouldShow);
  }

  private renderChatMessages(autoFollow = true) {
    this.syncComposerUX();
    const prevScrollTop = this.chatListEl.scrollTop;
    const shouldFollow = autoFollow && this.chatPinnedToBottom;

    this.chatListEl.innerHTML = this.chatHistory
      .map((m, idx) => {
        const attachmentHtml = m.attachment
          ? `<div class="chat-msg-attachment">
              <img class="chat-att-img" data-lightbox-src="${m.attachment.screenshotDataUrl}" src="${m.attachment.screenshotDataUrl}" alt="3D 标注截图" />
              <div class="chat-att-meta">${m.attachment.annotationTool === 'region' ? '框选' : m.attachment.annotationTool === 'draw' ? '画笔' : '点选'} · ${escapeHtml(m.attachment.partName)} · [${m.attachment.robotPosMm.join(', ')}] mm</div>
            </div>`
          : '';
        const applyBtn =
          m.role === 'assistant' && m.codeBlock
            ? `<div class="apply-code-bar">
                <button class="btn primary small" data-apply-run="${idx}">▶ 一键载入并运行</button>
                <button class="btn ghost small" data-apply-only="${idx}">📋 仅载入编辑器</button>
              </div>`
            : '';
        return `<div class="chat-msg ${m.role}">${attachmentHtml}${renderMarkdown(m.content)}${applyBtn}</div>`;
      })
      .join('');

    this.chatListEl.querySelectorAll<HTMLImageElement>('[data-lightbox-src]').forEach((img) => {
      img.addEventListener('click', () => {
        const src = img.dataset.lightboxSrc;
        if (src) this.openImageLightbox(src);
      });
    });

    this.chatListEl.querySelectorAll<HTMLButtonElement>('[data-apply-run]').forEach((btn) => {
      const msg = this.chatHistory[Number(btn.dataset.applyRun)];
      btn.addEventListener('click', () => {
        if (msg?.codeBlock) {
          this.editor.setValue(msg.codeBlock);
          this.runSimulation(true);
        }
      });
    });

    this.chatListEl.querySelectorAll<HTMLButtonElement>('[data-apply-only]').forEach((btn) => {
      const msg = this.chatHistory[Number(btn.dataset.applyOnly)];
      btn.addEventListener('click', () => {
        if (msg?.codeBlock) {
          this.editor.setValue(msg.codeBlock);
        }
      });
    });

    if (shouldFollow) {
      this.chatListEl.scrollTop = this.chatListEl.scrollHeight;
    } else {
      this.chatListEl.scrollTop = prevScrollTop;
    }
    this.updateScrollToBottomBtn();
  }
}

new VirtualLabApp();
