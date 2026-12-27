import type { AvailableModelInfo } from '../ai/tutor';
import {
  DEFAULT_APP_SETTINGS,
  getAllThemePresets,
  hasAnyNonDefaultSetting,
  isSettingDefault,
  resolveEffectiveDark,
  type AppSettings,
  type ColorMode,
  type CustomThemeSpec,
  type SceneBgMode,
  type ThemeId,
} from './settings';

function escapeHtml(str: string): string {
  return str
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

const RESET_ICON_SVG = `<svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.1" stroke-linecap="round" stroke-linejoin="round"><path d="M9 14 4 9l5-5"/><path d="M4 9h10.5a5.5 5.5 0 0 1 0 11H11"/></svg>`;

const ICON_APPEARANCE_SVG = `<svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.85" stroke-linecap="round" stroke-linejoin="round"><circle cx="13.5" cy="6.5" r=".75" fill="currentColor"/><circle cx="17.5" cy="10.5" r=".75" fill="currentColor"/><circle cx="8.5" cy="7.5" r=".75" fill="currentColor"/><circle cx="6.5" cy="12.5" r=".75" fill="currentColor"/><path d="M12 2C6.5 2 2 6.5 2 12s4.5 10 10 10c.93 0 1.5-.75 1.5-1.5 0-.39-.15-.74-.39-1.01-.23-.26-.38-.61-.38-.99 0-.83.67-1.5 1.5-1.5H16c2.76 0 5-2.24 5-5 0-4.42-4.03-8-9-8Z"/></svg>`;

const ICON_MODELS_SVG = `<svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.85" stroke-linecap="round" stroke-linejoin="round"><rect x="4" y="4" width="16" height="16" rx="2"/><rect x="9" y="9" width="6" height="6" rx="1"/><path d="M9 1v3"/><path d="M15 1v3"/><path d="M9 20v3"/><path d="M15 20v3"/><path d="M20 9h3"/><path d="M20 14h3"/><path d="M1 9h3"/><path d="M1 14h3"/></svg>`;

const ICON_SIM_SVG = `<svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.85" stroke-linecap="round" stroke-linejoin="round"><line x1="21" x2="14" y1="4" y2="4"/><line x1="10" x2="3" y1="4" y2="4"/><line x1="21" x2="12" y1="12" y2="12"/><line x1="8" x2="3" y1="12" y2="12"/><line x1="21" x2="16" y1="20" y2="20"/><line x1="12" x2="3" y1="20" y2="20"/><line x1="14" x2="14" y1="2" y2="6"/><line x1="8" x2="8" y1="10" y2="14"/><line x1="16" x2="16" y1="18" y2="22"/></svg>`;

const ICON_BRUSH_SVG = `<svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="m9.06 11.9 8.07-8.06a2.85 2.85 0 1 1 4.03 4.03l-8.06 8.08"/><path d="M7.07 14.94c-1.66 0-3 1.35-3 3.02 0 1.33-2.5 1.52-2 2.02 1.08 1.1 2.49 2.02 4 2.02 2.2 0 4-1.8 4-4.04a3.01 3.01 0 0 0-3-3.02z"/></svg>`;

const ICON_COPY_SVG = `<svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.9" stroke-linecap="round" stroke-linejoin="round"><rect width="13" height="13" x="9" y="9" rx="2"/><path d="M5 15H4a2 2 0 0 1-2-2V4a2 2 0 0 1 2-2h9a2 2 0 0 1 2 2v1"/></svg>`;

const ICON_SUN_MINI = `<svg width="9" height="9" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="4"/><path d="M12 2v2"/><path d="M12 20v2"/><path d="m4.93 4.93 1.41 1.41"/><path d="m17.66 17.66 1.41 1.41"/><path d="M2 12h2"/><path d="M20 12h2"/><path d="m6.34 17.66-1.41 1.41"/><path d="m19.07 4.93-1.41 1.41"/></svg>`;

const ICON_MOON_MINI = `<svg width="9" height="9" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"><path d="M12 3a6 6 0 0 0 9 9 9 9 0 1 1-9-9Z"/></svg>`;

const MINI_ROBOT_SVG = `<svg width="30" height="28" viewBox="0 0 36 34" fill="none"><rect x="11" y="27" width="14" height="4" rx="1.5" fill="currentColor" opacity="0.45"/><rect x="15" y="21" width="6" height="6" rx="1" fill="currentColor" opacity="0.65"/><path d="M18 22 L12 13 L21 8 L26 12" stroke="currentColor" stroke-width="3.2" stroke-linecap="round" stroke-linejoin="round"/><circle cx="12" cy="13" r="2.2" fill="var(--accent)"/><circle cx="21" cy="8" r="2.1" fill="var(--accent)"/><path d="M26 12 L26 16" stroke="#f97316" stroke-width="2" stroke-linecap="round"/></svg>`;

export type SettingsTab = 'appearance' | 'models' | 'simulation';

export interface SettingsModalOptions {
  host: HTMLElement;
  getSettings: () => AppSettings;
  getModels: () => AvailableModelInfo[];
  getLastCheckedLabel: () => string;
  onUpdate: (patch: Partial<AppSettings>) => void;
  onResetAll: () => void;
  onRefreshModels: () => Promise<void>;
}

/**
 * T3 Code-styled unified Settings Modal:
 * - Appearance & 6 color themes + Light/Dark/System preview cards + 3D background + sliders
 * - AI Model API config + searchable/star-able/hideable live model manager
 * - Simulation & Editor preferences
 * - Automatic curved reset arrow (↩) beside EVERY non-default setting!
 */
export class SettingsModalUI {
  private opts: SettingsModalOptions;
  private activeTab: SettingsTab = 'appearance';
  private modelFilter = '';
  private refreshing = false;
  private addingCustom = false;
  private themeEditorMode: 'none' | 'create' | 'import' = 'none';
  private draftTheme: { name: string; accent: string; lightBg: string; darkBg: string } = {
    name: '自定义实验室',
    accent: '#0284c7',
    lightBg: '#f4f9fd',
    darkBg: '#0c1622',
  };
  private importError = '';

  constructor(opts: SettingsModalOptions) {
    this.opts = opts;
    opts.host.addEventListener('click', (e) => {
      if (e.target === opts.host) this.close();
    });
    window.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && opts.host.classList.contains('open')) {
        this.close();
      }
    });
  }

  public open(tab?: SettingsTab) {
    if (tab) this.activeTab = tab;
    this.opts.host.classList.add('open');
    this.render();
  }

  public close() {
    this.opts.host.classList.remove('open');
  }

  public isOpen(): boolean {
    return this.opts.host.classList.contains('open');
  }

  public render() {
    const s = this.opts.getSettings();
    const anyModified = hasAnyNonDefaultSetting(s);

    const resetBtn = <K extends keyof AppSettings>(key: K, label = '恢复默认设置'): string =>
      isSettingDefault(s, key)
        ? ''
        : `<button type="button" class="setting-reset-btn" data-reset-key="${String(key)}" title="${label}">${RESET_ICON_SVG}</button>`;

    const contentHtml =
      this.activeTab === 'appearance'
        ? this.renderAppearanceTab(s, resetBtn)
        : this.activeTab === 'models'
          ? this.renderModelsTab(s, resetBtn)
          : this.renderSimulationTab(s, resetBtn);

    this.opts.host.innerHTML = `
      <div class="t3-settings-dialog">
        <aside class="t3-settings-nav">
          <div class="t3-settings-brand">设置</div>
          <button type="button" class="t3-snav-item ${this.activeTab === 'appearance' ? 'active' : ''}" data-stab="appearance">
            <span class="t3-snav-icon">${ICON_APPEARANCE_SVG}</span><span>外观与主题</span>
          </button>
          <button type="button" class="t3-snav-item ${this.activeTab === 'models' ? 'active' : ''}" data-stab="models">
            <span class="t3-snav-icon">${ICON_MODELS_SVG}</span><span>AI 模型与 API</span>
          </button>
          <button type="button" class="t3-snav-item ${this.activeTab === 'simulation' ? 'active' : ''}" data-stab="simulation">
            <span class="t3-snav-icon">${ICON_SIM_SVG}</span><span>仿真与编辑器</span>
          </button>
          <div class="t3-snav-spacer"></div>
          ${
            anyModified
              ? `<button type="button" class="t3-reset-all-btn" id="btn-reset-all-settings">${RESET_ICON_SVG} 恢复全部默认</button>`
              : ''
          }
        </aside>

        <div class="t3-settings-main">
          <div class="t3-settings-topbar">
            <div class="t3-settings-heading">
              ${
                this.activeTab === 'appearance'
                  ? '外观与主题'
                  : this.activeTab === 'models'
                    ? 'AI 模型与 API'
                    : '仿真与编辑器'
              }
            </div>
            <button type="button" class="t3-icon-close" id="btn-close-settings" title="关闭">✕</button>
          </div>
          <div class="t3-settings-scroll">${contentHtml}</div>
        </div>
      </div>
    `;

    this.bindModalEvents();
  }

  private renderAbbMiniUI(variant: 'light' | 'dark'): string {
    return `
      <div class="abb-mini-ui ${variant}">
        <div class="abb-mini-header">
          <span class="abb-mini-logo"></span>
          <span class="abb-mini-title"></span>
          <span class="abb-mini-run"></span>
        </div>
        <div class="abb-mini-body">
          <div class="abb-mini-code">
            <span class="l1"></span><span class="l2"></span><span class="l3"></span><span class="l2"></span>
            <div class="abb-mini-diag"></div>
          </div>
          <div class="abb-mini-stage">
            ${MINI_ROBOT_SVG}
            <div class="abb-mini-playbar"><i></i></div>
          </div>
          <div class="abb-mini-ai">
            <span class="a1"></span><span class="a2"></span>
            <div class="abb-mini-composer"><i></i></div>
          </div>
        </div>
      </div>
    `;
  }

  private renderAppearanceTab(
    s: AppSettings,
    resetBtn: <K extends keyof AppSettings>(key: K, label?: string) => string
  ): string {
    const isDarkNow = resolveEffectiveDark(s.colorMode);
    const allThemes = getAllThemePresets(s);

    return `
      <div class="t3-sec-block">
        <div class="t3-sec-title-row">
          <span>配色模式</span>
          ${resetBtn('colorMode')}
        </div>
        <div class="t3-mode-grid">
          <button type="button" class="t3-mode-card ${s.colorMode === 'system' ? 'active' : ''}" data-color-mode="system">
            <div class="t3-mode-preview split">
              <div class="abb-split-half left">${this.renderAbbMiniUI('light')}</div>
              <div class="abb-split-half right">${this.renderAbbMiniUI('dark')}</div>
            </div>
            <div class="t3-mode-label">跟随系统</div>
          </button>

          <button type="button" class="t3-mode-card ${s.colorMode === 'light' ? 'active' : ''}" data-color-mode="light">
            <div class="t3-mode-preview light">${this.renderAbbMiniUI('light')}</div>
            <div class="t3-mode-label">浅色</div>
          </button>

          <button type="button" class="t3-mode-card ${s.colorMode === 'dark' ? 'active' : ''}" data-color-mode="dark">
            <div class="t3-mode-preview dark">${this.renderAbbMiniUI('dark')}</div>
            <div class="t3-mode-label">深色</div>
          </button>
        </div>
      </div>

      <div class="t3-sec-block">
        <div class="t3-sec-title-row t3-sec-split">
          <div class="t3-sec-title-left">
            <span>主题</span>
            ${resetBtn('themeId')}
          </div>
          <div class="t3-theme-header-btns">
            <button type="button" class="t3-pill-btn ${this.themeEditorMode === 'create' ? 'active' : ''}" id="btn-create-theme">
              ${ICON_BRUSH_SVG}<span>创建主题</span>
            </button>
            <button type="button" class="t3-pill-btn ${this.themeEditorMode === 'import' ? 'active' : ''}" id="btn-import-theme">
              <span>+ 添加主题</span>
            </button>
          </div>
        </div>

        ${
          this.themeEditorMode === 'create'
            ? `<div class="t3-theme-creator-card">
                <div class="t3-creator-row">
                  <label>主题名称
                    <input type="text" class="t3-text-input" id="draft-theme-name" value="${escapeHtml(this.draftTheme.name)}" placeholder="例如：工业青蓝" />
                  </label>
                  <label>主强调色
                    <div class="t3-color-pick-wrap">
                      <input type="color" id="draft-theme-accent" value="${this.draftTheme.accent}" />
                      <code>${this.draftTheme.accent}</code>
                    </div>
                  </label>
                  <label>浅色背景
                    <div class="t3-color-pick-wrap">
                      <input type="color" id="draft-theme-light" value="${this.draftTheme.lightBg}" />
                      <code>${this.draftTheme.lightBg}</code>
                    </div>
                  </label>
                  <label>深色背景
                    <div class="t3-color-pick-wrap">
                      <input type="color" id="draft-theme-dark" value="${this.draftTheme.darkBg}" />
                      <code>${this.draftTheme.darkBg}</code>
                    </div>
                  </label>
                </div>
                <div class="t3-creator-footer">
                  <span class="t3-creator-hint">支持浅色 / 深色双模式自动适配并保存在本地</span>
                  <div class="t3-creator-actions">
                    <button type="button" class="btn ghost small" id="btn-cancel-theme-edit">取消</button>
                    <button type="button" class="btn primary small" id="btn-save-custom-theme">保存并应用</button>
                  </div>
                </div>
              </div>`
            : this.themeEditorMode === 'import'
              ? `<div class="t3-theme-creator-card">
                  <textarea class="t3-import-textarea" id="input-import-theme" placeholder='粘贴主题 JSON，例如：{"name":"极光青","accent":"#0d9488","lightBg":"#f2fbfa","darkBg":"#0b1918"}'></textarea>
                  ${this.importError ? `<div class="t3-import-err">${escapeHtml(this.importError)}</div>` : ''}
                  <div class="t3-creator-footer">
                    <span class="t3-creator-hint">点击任意主题卡片右下角按钮可复制其 JSON 配置</span>
                    <div class="t3-creator-actions">
                      <button type="button" class="btn ghost small" id="btn-cancel-theme-edit">取消</button>
                      <button type="button" class="btn primary small" id="btn-confirm-import-theme">导入并应用</button>
                    </div>
                  </div>
                </div>`
              : ''
        }

        <div class="t3-theme-grid">
          ${allThemes
            .map((th) => {
              const isAct = s.themeId === th.id;
              return `
            <div class="t3-theme-card ${isAct ? 'active' : ''}" data-theme-id="${escapeHtml(th.id)}">
              <div class="t3-theme-swatches">
                <button type="button" class="t3-swatch-wrap ${isAct && !isDarkNow ? 'picked' : ''}" data-pick-theme="${escapeHtml(th.id)}" data-pick-mode="light" title="以浅色模式应用「${escapeHtml(th.name)}」">
                  <span class="t3-swatch light" style="background:${th.lightSwatch}"></span>
                  ${isAct && !isDarkNow ? `<span class="t3-swatch-badge">${ICON_SUN_MINI}</span>` : ''}
                </button>
                <button type="button" class="t3-swatch-wrap ${isAct && isDarkNow ? 'picked' : ''}" data-pick-theme="${escapeHtml(th.id)}" data-pick-mode="dark" title="以深色模式应用「${escapeHtml(th.name)}」">
                  <span class="t3-swatch dark" style="background:${th.darkSwatch}"></span>
                  ${isAct && isDarkNow ? `<span class="t3-swatch-badge">${ICON_MOON_MINI}</span>` : ''}
                </button>
              </div>
              <div class="t3-theme-foot">
                <span class="t3-theme-name">${escapeHtml(th.name)}</span>
                <div class="t3-theme-card-ops">
                  ${
                    th.isCustom
                      ? `<button type="button" class="t3-theme-op-btn danger" data-del-theme="${escapeHtml(th.id)}" title="删除自定义主题">✕</button>`
                      : ''
                  }
                  <button type="button" class="t3-theme-op-btn" data-copy-theme="${escapeHtml(th.id)}" title="复制主题 JSON 配置">${ICON_COPY_SVG}</button>
                </div>
              </div>
            </div>`;
            })
            .join('')}
        </div>
      </div>

      <div class="t3-sec-block">
        <div class="t3-sec-title-row"><span>界面与 3D 背景</span></div>
        <div class="t3-card-list">
          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">3D 场景背景色调 ${resetBtn('sceneBg')}</div>
              <div class="t3-setting-desc">控制中间 3D 实验室画布的背景与棚拍光照风格。</div>
            </div>
            <select class="t3-select" id="set-scene-bg">
              <option value="auto" ${s.sceneBg === 'auto' ? 'selected' : ''}>跟随配色模式</option>
              <option value="studio-light" ${s.sceneBg === 'studio-light' ? 'selected' : ''}>明亮实验室</option>
              <option value="pure-white" ${s.sceneBg === 'pure-white' ? 'selected' : ''}>纯白棚拍</option>
              <option value="soft-gray" ${s.sceneBg === 'soft-gray' ? 'selected' : ''}>柔和工业灰</option>
              <option value="studio-dark" ${s.sceneBg === 'studio-dark' ? 'selected' : ''}>深邃暗夜蓝</option>
            </select>
          </div>

          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">对比度 ${resetBtn('contrast')}</div>
              <div class="t3-setting-desc">调整界面颜色和边框的整体对比度。</div>
            </div>
            <div class="t3-slider-ctrl">
              <span class="t3-val-pill" id="val-contrast">${s.contrast}%</span>
              <input type="range" class="t3-range" id="set-contrast" min="85" max="120" step="5" value="${s.contrast}" />
            </div>
          </div>

          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">毛玻璃不透明度 ${resetBtn('glassOpacity')}</div>
              <div class="t3-setting-desc">数值越高，浮窗、标签和 3D 标注工具条越不透明。</div>
            </div>
            <div class="t3-slider-ctrl">
              <span class="t3-val-pill" id="val-glass">${s.glassOpacity}%</span>
              <input type="range" class="t3-range" id="set-glass" min="45" max="100" step="5" value="${s.glassOpacity}" />
            </div>
          </div>
        </div>
      </div>
    `;
  }

  private renderModelsTab(
    s: AppSettings,
    resetBtn: <K extends keyof AppSettings>(key: K, label?: string) => string
  ): string {
    const fetched = this.opts.getModels();
    const allIds = new Map<string, AvailableModelInfo>();
    for (const m of fetched) allIds.set(m.id, m);
    for (const cid of s.customModels) {
      if (!allIds.has(cid)) allIds.set(cid, { id: cid, label: cid });
    }
    if (s.aiModel && !allIds.has(s.aiModel)) {
      allIds.set(s.aiModel, { id: s.aiModel, label: s.aiModel });
    }

    const q = this.modelFilter.trim().toLowerCase();
    const allList = Array.from(allIds.values());
    const visibleModels = allList.filter((m) => !s.hiddenModels.includes(m.id));
    const hiddenModels = allList.filter((m) => s.hiddenModels.includes(m.id));
    const starredVisible = visibleModels.filter((m) => s.starredModels.includes(m.id));
    const unstarredVisible = visibleModels.filter((m) => !s.starredModels.includes(m.id));

    const match = (m: AvailableModelInfo) =>
      !q || `${m.id} ${m.label}`.toLowerCase().includes(q);

    const renderModelRow = (m: AvailableModelInfo, isHidden: boolean) => {
      const isSelected = s.aiModel === m.id;
      const isStarred = s.starredModels.includes(m.id);
      return `
        <div class="t3-model-row ${isSelected ? 'selected' : ''}" data-pick-model="${escapeHtml(m.id)}">
          <div class="t3-model-main">
            <span class="t3-model-check">${isSelected ? '✓' : ''}</span>
            <span class="t3-model-label">${escapeHtml(m.label)}</span>
            ${m.label !== m.id ? `<span class="t3-model-id">${escapeHtml(m.id)}</span>` : ''}
          </div>
          <div class="t3-model-actions">
            <button type="button" class="t3-star-btn ${isStarred ? 'starred' : ''}" data-star-model="${escapeHtml(m.id)}" title="${isStarred ? '取消收藏' : '收藏到顶部'}">${isStarred ? '★' : '☆'}</button>
            <label class="t3-switch" title="${isHidden ? '在选择器中显示' : '在选择器中隐藏'}">
              <input type="checkbox" data-toggle-model="${escapeHtml(m.id)}" ${isHidden ? '' : 'checked'} />
              <span class="t3-switch-track"></span>
            </label>
          </div>
        </div>
      `;
    };

    const filteredStarred = starredVisible.filter(match);
    const filteredOther = unstarredVisible.filter(match);
    const filteredHidden = hiddenModels.filter(match);

    return `
      <div class="t3-sec-block">
        <div class="t3-sec-title-row"><span>API 接口配置</span></div>
        <div class="t3-card-list">
          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">当前默认模型 ${resetBtn('aiModel')}</div>
              <div class="t3-setting-desc">新对话默认使用的模型，也可在右侧聊天框底部随时切换。</div>
            </div>
            <span class="t3-val-pill strong">${escapeHtml(s.aiModel)}</span>
          </div>

          <div class="t3-setting-row vertical">
            <div class="t3-setting-name">API Base URL ${resetBtn('aiBaseUrl')}</div>
            <input type="text" class="t3-input" id="set-ai-url" value="${escapeHtml(s.aiBaseUrl)}" placeholder="https://api.openai.com/v1" />
          </div>

          <div class="t3-setting-row vertical">
            <div class="t3-setting-name">API Key ${resetBtn('aiApiKey')}</div>
            <input type="password" class="t3-input" id="set-ai-key" value="${escapeHtml(s.aiApiKey)}" placeholder="sk-..." />
            <div class="t3-setting-desc">仅保存在本地浏览器 localStorage；留空时自动切换离线内置诊断。</div>
          </div>

          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">AI 教学风格 ${resetBtn('aiTeachingMode')}</div>
              <div class="t3-setting-desc">控制 AI 排错时优先启发式引导还是直接给出完整修复代码。</div>
            </div>
            <select class="t3-select" id="set-ai-mode">
              <option value="socratic" ${s.aiTeachingMode === 'socratic' ? 'selected' : ''}>启发式教学</option>
              <option value="direct" ${s.aiTeachingMode === 'direct' ? 'selected' : ''}>直接编程模式</option>
            </select>
          </div>
        </div>
      </div>

      <div class="t3-sec-block">
        <div class="t3-models-head">
          <div>
            <div class="t3-sec-title-row">
              <span>可用模型列表</span>
              ${resetBtn('hiddenModels', '恢复模型显示默认')}
            </div>
            <div class="t3-setting-desc">点击行设为当前模型；关闭开关后将不在聊天框模型选择器中显示。</div>
          </div>
          <div class="t3-models-head-btns">
            <span class="t3-checked-at">检查：${escapeHtml(this.opts.getLastCheckedLabel())}</span>
            <button type="button" class="t3-pill-btn" id="btn-refresh-models">${this.refreshing ? '刷新中...' : '↻ 刷新'}</button>
            <button type="button" class="t3-pill-btn" id="btn-add-custom-model">+ 添加自定义模型</button>
          </div>
        </div>

        ${
          this.addingCustom
            ? `<div class="t3-custom-model-bar">
                <input type="text" class="t3-input" id="input-custom-model" placeholder="输入 Model ID，例如 gpt-4o / deepseek-reasoner / qwen3-coder" />
                <button type="button" class="t3-pill-btn accent" id="btn-confirm-custom-model">添加并选用</button>
                <button type="button" class="t3-pill-btn" id="btn-cancel-custom-model">取消</button>
              </div>`
            : ''
        }

        <div class="t3-model-filter-bar">
          <input type="text" class="t3-input compact" id="input-filter-models" value="${escapeHtml(this.modelFilter)}" placeholder="筛选模型..." />
          <span class="t3-model-stats">${allList.length} 个模型 · ${starredVisible.length} 个收藏 · ${hiddenModels.length} 个已隐藏</span>
        </div>

        <div class="t3-card-list t3-models-list">
          ${
            filteredStarred.length > 0
              ? `<div class="t3-model-group-label">收藏</div>${filteredStarred.map((m) => renderModelRow(m, false)).join('')}`
              : ''
          }
          ${
            filteredOther.length > 0
              ? `<div class="t3-model-group-label">${filteredStarred.length > 0 ? '全部可用模型' : '可用模型'}</div>${filteredOther.map((m) => renderModelRow(m, false)).join('')}`
              : ''
          }
          ${
            filteredHidden.length > 0
              ? `<div class="t3-model-group-label">已在选择器中隐藏</div>${filteredHidden.map((m) => renderModelRow(m, true)).join('')}`
              : ''
          }
          ${
            filteredStarred.length + filteredOther.length + filteredHidden.length === 0
              ? `<div class="t3-empty-models">未找到匹配的模型</div>`
              : ''
          }
        </div>
      </div>
    `;
  }

  private renderSimulationTab(
    s: AppSettings,
    resetBtn: <K extends keyof AppSettings>(key: K, label?: string) => string
  ): string {
    return `
      <div class="t3-sec-block">
        <div class="t3-sec-title-row"><span>编辑器与 3D 仿真偏好</span></div>
        <div class="t3-card-list">
          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">编辑器字体大小 ${resetBtn('editorFontSize')}</div>
              <div class="t3-setting-desc">调整左侧 RAPID 代码编辑器的等宽字体字号。</div>
            </div>
            <div class="t3-slider-ctrl">
              <span class="t3-val-pill" id="val-fontsize">${s.editorFontSize}px</span>
              <input type="range" class="t3-range" id="set-fontsize" min="11" max="16" step="0.5" value="${s.editorFontSize}" />
            </div>
          </div>

          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">默认仿真回放倍速 ${resetBtn('defaultSpeed')}</div>
              <div class="t3-setting-desc">控制 3D 轨迹动画播放的默认速度倍率。</div>
            </div>
            <select class="t3-select" id="set-default-speed">
              <option value="0.5" ${s.defaultSpeed === 0.5 ? 'selected' : ''}>0.5x</option>
              <option value="1" ${s.defaultSpeed === 1 ? 'selected' : ''}>1.0x</option>
              <option value="2" ${s.defaultSpeed === 2 ? 'selected' : ''}>2.0x</option>
              <option value="4" ${s.defaultSpeed === 4 ? 'selected' : ''}>4.0x</option>
            </select>
          </div>

          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">全连杆防穿模碰撞拦截 ${resetBtn('antiClipping')}</div>
              <div class="t3-setting-desc">在示教器滑块点动与 3D 拖动机械臂时，自动贴面停住防止穿模。</div>
            </div>
            <label class="t3-switch">
              <input type="checkbox" id="set-anti-clipping" ${s.antiClipping ? 'checked' : ''} />
              <span class="t3-switch-track"></span>
            </label>
          </div>

          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">示教器界面风格 ${resetBtn('pendantStyle')}</div>
              <div class="t3-setting-desc">在简洁教学面板与 1:1 真实 ABB IRC5 示教器界面（ABB 菜单、Quickset、生产窗口、手动操纵、I/O 表）间切换。</div>
            </div>
            <select class="t3-select" id="set-pendant-style">
              <option value="simple" ${s.pendantStyle === 'simple' ? 'selected' : ''}>简洁教学版</option>
              <option value="irc5" ${s.pendantStyle === 'irc5' ? 'selected' : ''}>真实 IRC5 版</option>
            </select>
          </div>

          <div class="t3-setting-row">
            <div class="t3-setting-info">
              <div class="t3-setting-name">显示 3D 工位浮动标签 ${resetBtn('showLabels')}</div>
              <div class="t3-setting-desc">在 3D 视图中显示可点击飞镜定位的工位标签。</div>
            </div>
            <label class="t3-switch">
              <input type="checkbox" id="set-show-labels" ${s.showLabels ? 'checked' : ''} />
              <span class="t3-switch-track"></span>
            </label>
          </div>
        </div>
      </div>
    `;
  }

  private bindModalEvents() {
    const root = this.opts.host;
    root.querySelector('#btn-close-settings')?.addEventListener('click', () => this.close());
    root.querySelector('#btn-reset-all-settings')?.addEventListener('click', () => {
      this.opts.onResetAll();
      this.render();
    });

    root.querySelectorAll<HTMLButtonElement>('[data-stab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.activeTab = btn.dataset.stab as SettingsTab;
        this.render();
      });
    });

    // Per-setting curved reset arrow (↩)
    root.querySelectorAll<HTMLButtonElement>('[data-reset-key]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const key = btn.dataset.resetKey as keyof AppSettings;
        const defVal = DEFAULT_APP_SETTINGS[key];
        const cloned = Array.isArray(defVal) ? [...defVal] : defVal;
        this.opts.onUpdate({ [key]: cloned } as Partial<AppSettings>);
        this.render();
      });
    });

    // Appearance controls
    root.querySelectorAll<HTMLButtonElement>('[data-color-mode]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.opts.onUpdate({ colorMode: btn.dataset.colorMode as ColorMode });
        this.render();
      });
    });

    root.querySelectorAll<HTMLElement>('[data-theme-id]').forEach((card) => {
      card.addEventListener('click', () => {
        this.opts.onUpdate({ themeId: card.dataset.themeId as ThemeId });
        this.render();
      });
    });

    root.querySelectorAll<HTMLButtonElement>('[data-pick-theme]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const tid = btn.dataset.pickTheme!;
        const mode = btn.dataset.pickMode as ColorMode;
        this.opts.onUpdate({ themeId: tid, colorMode: mode });
        this.render();
      });
    });

    root.querySelector('#btn-create-theme')?.addEventListener('click', () => {
      this.themeEditorMode = this.themeEditorMode === 'create' ? 'none' : 'create';
      this.importError = '';
      this.render();
    });

    root.querySelector('#btn-import-theme')?.addEventListener('click', () => {
      this.themeEditorMode = this.themeEditorMode === 'import' ? 'none' : 'import';
      this.importError = '';
      this.render();
    });

    root.querySelector('#btn-cancel-theme-edit')?.addEventListener('click', () => {
      this.themeEditorMode = 'none';
      this.importError = '';
      this.render();
    });

    const syncDraft = () => {
      const nameEl = root.querySelector<HTMLInputElement>('#draft-theme-name');
      const accEl = root.querySelector<HTMLInputElement>('#draft-theme-accent');
      const lEl = root.querySelector<HTMLInputElement>('#draft-theme-light');
      const dEl = root.querySelector<HTMLInputElement>('#draft-theme-dark');
      if (nameEl) this.draftTheme.name = nameEl.value;
      if (accEl) {
        this.draftTheme.accent = accEl.value;
        const c = accEl.parentElement?.querySelector('code');
        if (c) c.textContent = accEl.value;
      }
      if (lEl) {
        this.draftTheme.lightBg = lEl.value;
        const c = lEl.parentElement?.querySelector('code');
        if (c) c.textContent = lEl.value;
      }
      if (dEl) {
        this.draftTheme.darkBg = dEl.value;
        const c = dEl.parentElement?.querySelector('code');
        if (c) c.textContent = dEl.value;
      }
    };
    ['#draft-theme-name', '#draft-theme-accent', '#draft-theme-light', '#draft-theme-dark'].forEach((sel) => {
      root.querySelector(sel)?.addEventListener('input', syncDraft);
    });

    root.querySelector('#btn-save-custom-theme')?.addEventListener('click', () => {
      syncDraft();
      const s = this.opts.getSettings();
      const newTheme: CustomThemeSpec = {
        id: `custom-${Date.now().toString(36)}`,
        name: this.draftTheme.name.trim() || '自定义主题',
        accent: this.draftTheme.accent,
        lightBg: this.draftTheme.lightBg,
        darkBg: this.draftTheme.darkBg,
      };
      this.themeEditorMode = 'none';
      this.opts.onUpdate({
        customThemes: [...s.customThemes, newTheme],
        themeId: newTheme.id,
      });
      this.render();
    });

    root.querySelector('#btn-confirm-import-theme')?.addEventListener('click', () => {
      const raw = root.querySelector<HTMLTextAreaElement>('#input-import-theme')?.value.trim() || '';
      try {
        const parsed = JSON.parse(raw) as Partial<CustomThemeSpec>;
        if (!parsed.name || !parsed.accent) {
          this.importError = 'JSON 需至少包含 name 和 accent（如 "#0284c7"）';
          this.render();
          return;
        }
        const s = this.opts.getSettings();
        const newTheme: CustomThemeSpec = {
          id: `custom-${Date.now().toString(36)}`,
          name: String(parsed.name).slice(0, 24),
          accent: String(parsed.accent),
          lightBg: typeof parsed.lightBg === 'string' ? parsed.lightBg : '#f8fafc',
          darkBg: typeof parsed.darkBg === 'string' ? parsed.darkBg : '#0f172a',
        };
        this.themeEditorMode = 'none';
        this.importError = '';
        this.opts.onUpdate({
          customThemes: [...s.customThemes, newTheme],
          themeId: newTheme.id,
        });
        this.render();
      } catch {
        this.importError = 'JSON 格式解析失败，请检查引号与括号是否完整';
        this.render();
      }
    });

    root.querySelectorAll<HTMLButtonElement>('[data-del-theme]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const tid = btn.dataset.delTheme!;
        const s = this.opts.getSettings();
        const nextCustom = s.customThemes.filter((t) => t.id !== tid);
        const nextThemeId = s.themeId === tid ? DEFAULT_APP_SETTINGS.themeId : s.themeId;
        this.opts.onUpdate({ customThemes: nextCustom, themeId: nextThemeId });
        this.render();
      });
    });

    root.querySelectorAll<HTMLButtonElement>('[data-copy-theme]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const tid = btn.dataset.copyTheme!;
        const s = this.opts.getSettings();
        const found = getAllThemePresets(s).find((t) => t.id === tid);
        if (!found) return;
        const payload = JSON.stringify(
          {
            name: found.name,
            accent: found.accentLight,
            lightBg: found.lightBg || '#f8fafc',
            darkBg: found.darkBg || '#0f172a',
          },
          null,
          0
        );
        navigator.clipboard?.writeText(payload).catch(() => {});
        btn.classList.add('copied');
        setTimeout(() => btn.classList.remove('copied'), 900);
      });
    });

    root.querySelector<HTMLSelectElement>('#set-scene-bg')?.addEventListener('change', (e) => {
      this.opts.onUpdate({ sceneBg: (e.target as HTMLSelectElement).value as SceneBgMode });
      this.render();
    });

    const contrastSlider = root.querySelector<HTMLInputElement>('#set-contrast');
    contrastSlider?.addEventListener('input', () => {
      const val = Number(contrastSlider.value);
      const pill = root.querySelector('#val-contrast');
      if (pill) pill.textContent = `${val}%`;
      this.opts.onUpdate({ contrast: val });
    });
    contrastSlider?.addEventListener('change', () => this.render());

    const glassSlider = root.querySelector<HTMLInputElement>('#set-glass');
    glassSlider?.addEventListener('input', () => {
      const val = Number(glassSlider.value);
      const pill = root.querySelector('#val-glass');
      if (pill) pill.textContent = `${val}%`;
      this.opts.onUpdate({ glassOpacity: val });
    });
    glassSlider?.addEventListener('change', () => this.render());

    // AI API controls
    root.querySelector<HTMLInputElement>('#set-ai-url')?.addEventListener('change', (e) => {
      this.opts.onUpdate({
        aiBaseUrl: (e.target as HTMLInputElement).value.trim() || DEFAULT_APP_SETTINGS.aiBaseUrl,
      });
      this.render();
    });

    root.querySelector<HTMLInputElement>('#set-ai-key')?.addEventListener('change', (e) => {
      this.opts.onUpdate({ aiApiKey: (e.target as HTMLInputElement).value.trim() });
      this.render();
    });

    root.querySelector<HTMLSelectElement>('#set-ai-mode')?.addEventListener('change', (e) => {
      this.opts.onUpdate({
        aiTeachingMode: (e.target as HTMLSelectElement).value as 'socratic' | 'direct',
      });
      this.render();
    });

    root.querySelector('#btn-refresh-models')?.addEventListener('click', async () => {
      if (this.refreshing) return;
      this.refreshing = true;
      this.render();
      try {
        await this.opts.onRefreshModels();
      } finally {
        this.refreshing = false;
        if (this.isOpen()) this.render();
      }
    });

    root.querySelector('#btn-add-custom-model')?.addEventListener('click', () => {
      this.addingCustom = !this.addingCustom;
      this.render();
      root.querySelector<HTMLInputElement>('#input-custom-model')?.focus();
    });

    root.querySelector('#btn-cancel-custom-model')?.addEventListener('click', () => {
      this.addingCustom = false;
      this.render();
    });

    const addCustomAction = () => {
      const input = root.querySelector<HTMLInputElement>('#input-custom-model');
      const id = input?.value.trim();
      if (!id) return;
      const s = this.opts.getSettings();
      const nextCustom = s.customModels.includes(id) ? s.customModels : [...s.customModels, id];
      const nextHidden = s.hiddenModels.filter((h) => h !== id);
      this.addingCustom = false;
      this.opts.onUpdate({ customModels: nextCustom, hiddenModels: nextHidden, aiModel: id });
      this.render();
    };
    root.querySelector('#btn-confirm-custom-model')?.addEventListener('click', addCustomAction);
    root.querySelector<HTMLInputElement>('#input-custom-model')?.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') {
        e.preventDefault();
        addCustomAction();
      }
    });

    const filterInput = root.querySelector<HTMLInputElement>('#input-filter-models');
    filterInput?.addEventListener('input', () => {
      const pos = filterInput.selectionStart ?? filterInput.value.length;
      this.modelFilter = filterInput.value;
      this.render();
      const nextInput = this.opts.host.querySelector<HTMLInputElement>('#input-filter-models');
      if (nextInput) {
        nextInput.focus();
        nextInput.setSelectionRange(pos, pos);
      }
    });

    root.querySelectorAll<HTMLElement>('[data-pick-model]').forEach((row) => {
      row.addEventListener('click', () => {
        const id = row.dataset.pickModel!;
        const s = this.opts.getSettings();
        this.opts.onUpdate({
          aiModel: id,
          hiddenModels: s.hiddenModels.filter((h) => h !== id),
        });
        this.render();
      });
    });

    root.querySelectorAll<HTMLButtonElement>('[data-star-model]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const id = btn.dataset.starModel!;
        const s = this.opts.getSettings();
        const nextStarred = s.starredModels.includes(id)
          ? s.starredModels.filter((x) => x !== id)
          : [...s.starredModels, id];
        this.opts.onUpdate({ starredModels: nextStarred });
        this.render();
      });
    });

    root.querySelectorAll<HTMLInputElement>('[data-toggle-model]').forEach((chk) => {
      chk.addEventListener('click', (e) => e.stopPropagation());
      chk.addEventListener('change', () => {
        const id = chk.dataset.toggleModel!;
        const s = this.opts.getSettings();
        const nextHidden = chk.checked
          ? s.hiddenModels.filter((x) => x !== id)
          : s.hiddenModels.includes(id)
            ? s.hiddenModels
            : [...s.hiddenModels, id];
        this.opts.onUpdate({ hiddenModels: nextHidden });
        this.render();
      });
    });

    // Simulation controls
    const fontSlider = root.querySelector<HTMLInputElement>('#set-fontsize');
    fontSlider?.addEventListener('input', () => {
      const val = Number(fontSlider.value);
      const pill = root.querySelector('#val-fontsize');
      if (pill) pill.textContent = `${val}px`;
      this.opts.onUpdate({ editorFontSize: val });
    });
    fontSlider?.addEventListener('change', () => this.render());

    root.querySelector<HTMLSelectElement>('#set-default-speed')?.addEventListener('change', (e) => {
      this.opts.onUpdate({ defaultSpeed: Number((e.target as HTMLSelectElement).value) });
      this.render();
    });

    root.querySelector<HTMLInputElement>('#set-anti-clipping')?.addEventListener('change', (e) => {
      this.opts.onUpdate({ antiClipping: (e.target as HTMLInputElement).checked });
      this.render();
    });

    root.querySelector<HTMLSelectElement>('#set-pendant-style')?.addEventListener('change', (e) => {
      this.opts.onUpdate({
        pendantStyle: (e.target as HTMLSelectElement).value === 'irc5' ? 'irc5' : 'simple',
      });
      this.render();
    });
    root.querySelector<HTMLInputElement>('#set-show-labels')?.addEventListener('change', (e) => {
      this.opts.onUpdate({ showLabels: (e.target as HTMLInputElement).checked });
      this.render();
    });
  }
}
