import { DEFAULT_AI_CONFIG, loadAIConfig, saveAIConfig, type AIConfig } from '../ai/tutor';

export type ColorMode = 'system' | 'light' | 'dark';
export type BuiltinThemeId = 'lab-blue' | 'rose' | 'grove' | 'ocean' | 'ember' | 'iris';
export type ThemeId = BuiltinThemeId | string;
export type SceneBgMode = 'auto' | 'studio-light' | 'soft-gray' | 'pure-white' | 'studio-dark';

export interface CustomThemeSpec {
  id: string;
  name: string;
  accent: string;
  lightBg: string;
  darkBg: string;
}

export interface AppSettings {
  // Appearance
  colorMode: ColorMode;
  themeId: ThemeId;
  customThemes: CustomThemeSpec[];
  sceneBg: SceneBgMode;
  contrast: number; // 85..120 (%)
  glassOpacity: number; // 45..100 (%)

  // AI Model API
  aiBaseUrl: string;
  aiApiKey: string;
  aiModel: string;
  aiTeachingMode: 'socratic' | 'direct';
  customModels: string[];
  starredModels: string[];
  hiddenModels: string[];

  // Simulation & Editor
  editorFontSize: number; // 11..16 (px)
  defaultSpeed: number; // 0.5 | 1 | 2 | 4
  antiClipping: boolean;
  showLabels: boolean;
  pendantStyle: 'simple' | 'irc5';
}

export const DEFAULT_APP_SETTINGS: AppSettings = {
  colorMode: 'light',
  themeId: 'rose',
  customThemes: [],
  sceneBg: 'auto',
  contrast: 100,
  glassOpacity: 85,

  aiBaseUrl: DEFAULT_AI_CONFIG.baseUrl,
  aiApiKey: DEFAULT_AI_CONFIG.apiKey,
  aiModel: DEFAULT_AI_CONFIG.model,
  aiTeachingMode: DEFAULT_AI_CONFIG.teachingMode,
  customModels: [],
  starredModels: ['auto'],
  hiddenModels: [],

  editorFontSize: 12.5,
  defaultSpeed: 1,
  antiClipping: true,
  showLabels: true,
  pendantStyle: 'simple',
};

export interface ThemePresetMeta {
  id: ThemeId;
  name: string;
  lightSwatch: string;
  darkSwatch: string;
  accentLight: string;
  accentDark: string;
  lightBg?: string;
  darkBg?: string;
  isCustom?: boolean;
}

function hexToRgb(hex: string): [number, number, number] {
  const clean = hex.replace('#', '').trim();
  const full = clean.length === 3 ? clean.split('').map((c) => c + c).join('') : clean;
  const num = parseInt(full, 16);
  if (Number.isNaN(num)) return [190, 24, 93];
  return [(num >> 16) & 255, (num >> 8) & 255, num & 255];
}

function mixHex(hexA: string, hexB: string, weightB: number): string {
  const [r1, g1, b1] = hexToRgb(hexA);
  const [r2, g2, b2] = hexToRgb(hexB);
  const w = Math.max(0, Math.min(1, weightB));
  const r = Math.round(r1 * (1 - w) + r2 * w);
  const g = Math.round(g1 * (1 - w) + g2 * w);
  const b = Math.round(b1 * (1 - w) + b2 * w);
  return `#${[r, g, b].map((v) => v.toString(16).padStart(2, '0')).join('')}`;
}

export function customThemeToMeta(ct: CustomThemeSpec): ThemePresetMeta {
  const lightMid = mixHex(ct.lightBg, ct.accent, 0.35);
  const darkMid = mixHex(ct.darkBg, ct.accent, 0.35);
  return {
    id: ct.id,
    name: ct.name,
    lightSwatch: `radial-gradient(circle at 35% 35%, ${ct.lightBg} 0%, ${lightMid} 54%, ${ct.accent} 100%)`,
    darkSwatch: `radial-gradient(circle at 35% 35%, ${ct.accent} 0%, ${darkMid} 58%, ${ct.darkBg} 100%)`,
    accentLight: ct.accent,
    accentDark: mixHex(ct.accent, '#ffffff', 0.28),
    lightBg: ct.lightBg,
    darkBg: ct.darkBg,
    isCustom: true,
  };
}

export function getAllThemePresets(settings: AppSettings): ThemePresetMeta[] {
  return [...THEME_PRESETS, ...settings.customThemes.map(customThemeToMeta)];
}

export const THEME_PRESETS: ThemePresetMeta[] = [
  {
    id: 'lab-blue',
    name: '极简云灰',
    lightSwatch: 'radial-gradient(circle at 35% 35%, #ffffff 0%, #e0e7ff 55%, #818cf8 100%)',
    darkSwatch: 'radial-gradient(circle at 35% 35%, #3b82f6 0%, #1e293b 60%, #090e1a 100%)',
    accentLight: '#2563eb',
    accentDark: '#60a5fa',
  },
  {
    id: 'rose',
    name: '蔷薇浅粉',
    lightSwatch: 'radial-gradient(circle at 35% 35%, #fff5f8 0%, #f9a8d4 52%, #db2777 100%)',
    darkSwatch: 'radial-gradient(circle at 35% 35%, #be185d 0%, #500724 60%, #190710 100%)',
    accentLight: '#be185d',
    accentDark: '#f472b6',
  },
  {
    id: 'grove',
    name: '青林翠绿',
    lightSwatch: 'radial-gradient(circle at 35% 35%, #f7fee7 0%, #bbf7d0 55%, #16a34a 100%)',
    darkSwatch: 'radial-gradient(circle at 35% 35%, #15803d 0%, #143624 60%, #07140d 100%)',
    accentLight: '#15803d',
    accentDark: '#4ade80',
  },
  {
    id: 'ocean',
    name: '晴空蔚蓝',
    lightSwatch: 'radial-gradient(circle at 35% 35%, #f0f9ff 0%, #93c5fd 55%, #0284c7 100%)',
    darkSwatch: 'radial-gradient(circle at 35% 35%, #0369a1 0%, #0f2942 60%, #061321 100%)',
    accentLight: '#0369a1',
    accentDark: '#38bdf8',
  },
  {
    id: 'ember',
    name: '暖阳琥珀',
    lightSwatch: 'radial-gradient(circle at 35% 35%, #fffbeb 0%, #fdba74 55%, #ea580c 100%)',
    darkSwatch: 'radial-gradient(circle at 35% 35%, #c2410c 0%, #3b1d10 60%, #160b06 100%)',
    accentLight: '#c2410c',
    accentDark: '#fb923c',
  },
  {
    id: 'iris',
    name: '暮光鸢尾',
    lightSwatch: 'radial-gradient(circle at 35% 35%, #faf5ff 0%, #c4b5fd 55%, #7c3aed 100%)',
    darkSwatch: 'radial-gradient(circle at 35% 35%, #6d28d9 0%, #271a4a 60%, #0f0a1e 100%)',
    accentLight: '#6d28d9',
    accentDark: '#a78bfa',
  },
];

const SETTINGS_STORAGE_KEY = 'abb_virtual_lab_settings_v1';

export function loadAppSettings(): AppSettings {
  const existingAi = loadAIConfig();
  const base: AppSettings = {
    ...DEFAULT_APP_SETTINGS,
    aiBaseUrl: existingAi.baseUrl,
    aiApiKey: existingAi.apiKey,
    aiModel: existingAi.model,
    aiTeachingMode: existingAi.teachingMode,
  };

  try {
    const raw = localStorage.getItem(SETTINGS_STORAGE_KEY);
    if (!raw) return base;
    const parsed = JSON.parse(raw) as Partial<AppSettings>;
    const customThemes: CustomThemeSpec[] = Array.isArray(parsed.customThemes)
      ? parsed.customThemes
          .filter((t): t is CustomThemeSpec => Boolean(t && typeof t.id === 'string' && typeof t.name === 'string'))
          .map((t) => ({
            id: String(t.id),
            name: String(t.name),
            accent: typeof t.accent === 'string' ? t.accent : '#2563eb',
            lightBg: typeof t.lightBg === 'string' ? t.lightBg : '#f8fafc',
            darkBg: typeof t.darkBg === 'string' ? t.darkBg : '#0f172a',
          }))
      : base.customThemes;
    const validThemeIds = new Set<string>([
      ...THEME_PRESETS.map((t) => t.id),
      ...customThemes.map((t) => t.id),
    ]);
    return {
      colorMode:
        parsed.colorMode === 'system' || parsed.colorMode === 'light' || parsed.colorMode === 'dark'
          ? parsed.colorMode
          : base.colorMode,
      themeId:
        typeof parsed.themeId === 'string' && validThemeIds.has(parsed.themeId)
          ? parsed.themeId
          : base.themeId,
      customThemes,
      sceneBg:
        parsed.sceneBg === 'auto' ||
        parsed.sceneBg === 'studio-light' ||
        parsed.sceneBg === 'soft-gray' ||
        parsed.sceneBg === 'pure-white' ||
        parsed.sceneBg === 'studio-dark'
          ? parsed.sceneBg
          : base.sceneBg,
      contrast:
        typeof parsed.contrast === 'number'
          ? Math.max(85, Math.min(120, Math.round(parsed.contrast)))
          : base.contrast,
      glassOpacity:
        typeof parsed.glassOpacity === 'number'
          ? Math.max(45, Math.min(100, Math.round(parsed.glassOpacity)))
          : base.glassOpacity,
      aiBaseUrl: typeof parsed.aiBaseUrl === 'string' && parsed.aiBaseUrl.trim() ? parsed.aiBaseUrl : base.aiBaseUrl,
      aiApiKey: typeof parsed.aiApiKey === 'string' ? parsed.aiApiKey : base.aiApiKey,
      aiModel: typeof parsed.aiModel === 'string' && parsed.aiModel.trim() ? parsed.aiModel : base.aiModel,
      aiTeachingMode: parsed.aiTeachingMode === 'direct' ? 'direct' : 'socratic',
      customModels: Array.isArray(parsed.customModels) ? parsed.customModels.map(String) : base.customModels,
      starredModels: Array.isArray(parsed.starredModels) ? parsed.starredModels.map(String) : base.starredModels,
      hiddenModels: Array.isArray(parsed.hiddenModels) ? parsed.hiddenModels.map(String) : base.hiddenModels,
      editorFontSize:
        typeof parsed.editorFontSize === 'number'
          ? Math.max(11, Math.min(16, parsed.editorFontSize))
          : base.editorFontSize,
      defaultSpeed:
        parsed.defaultSpeed === 0.5 ||
        parsed.defaultSpeed === 1 ||
        parsed.defaultSpeed === 2 ||
        parsed.defaultSpeed === 4
          ? parsed.defaultSpeed
          : base.defaultSpeed,
      antiClipping: typeof parsed.antiClipping === 'boolean' ? parsed.antiClipping : base.antiClipping,
      showLabels: typeof parsed.showLabels === 'boolean' ? parsed.showLabels : base.showLabels,
      pendantStyle: parsed.pendantStyle === 'irc5' ? 'irc5' : 'simple',
    };
  } catch {
    return base;
  }
}

export function saveAppSettings(settings: AppSettings): void {
  try {
    localStorage.setItem(SETTINGS_STORAGE_KEY, JSON.stringify(settings));
  } catch {
    // ignore storage errors
  }
  const aiCfg: AIConfig = {
    baseUrl: settings.aiBaseUrl,
    apiKey: settings.aiApiKey,
    model: settings.aiModel,
    teachingMode: settings.aiTeachingMode,
  };
  saveAIConfig(aiCfg);
}

export function resolveEffectiveDark(colorMode: ColorMode): boolean {
  if (colorMode === 'dark') return true;
  if (colorMode === 'light') return false;
  return window.matchMedia?.('(prefers-color-scheme: dark)').matches ?? false;
}

export function isSettingDefault<K extends keyof AppSettings>(settings: AppSettings, key: K): boolean {
  const cur = settings[key];
  const def = DEFAULT_APP_SETTINGS[key];
  if (Array.isArray(cur) && Array.isArray(def)) {
    return cur.length === def.length && cur.every((v, i) => v === def[i]);
  }
  return cur === def;
}

export function hasAnyNonDefaultSetting(settings: AppSettings): boolean {
  return (Object.keys(DEFAULT_APP_SETTINGS) as Array<keyof AppSettings>).some(
    (k) => !isSettingDefault(settings, k)
  );
}

const CUSTOM_CSS_KEYS = [
  '--bg-page',
  '--bg-surface',
  '--bg-elevated',
  '--bg-subtle',
  '--border',
  '--border-strong',
  '--accent',
  '--accent-hover',
  '--accent-soft',
];

export function applyThemeToDOM(settings: AppSettings): boolean {
  const isDark = resolveEffectiveDark(settings.colorMode);
  const root = document.documentElement;
  root.dataset.colorMode = isDark ? 'dark' : 'light';

  const custom = settings.customThemes.find((t) => t.id === settings.themeId);
  if (custom) {
    root.dataset.theme = 'lab-blue';
    const [ar, ag, ab] = hexToRgb(custom.accent);
    if (!isDark) {
      root.style.setProperty('--bg-page', custom.lightBg);
      root.style.setProperty('--bg-surface', mixHex(custom.lightBg, '#ffffff', 0.65));
      root.style.setProperty('--bg-elevated', '#ffffff');
      root.style.setProperty('--bg-subtle', mixHex(custom.lightBg, custom.accent, 0.08));
      root.style.setProperty('--border', mixHex(custom.lightBg, custom.accent, 0.16));
      root.style.setProperty('--border-strong', mixHex(custom.lightBg, custom.accent, 0.28));
      root.style.setProperty('--accent', custom.accent);
      root.style.setProperty('--accent-hover', mixHex(custom.accent, '#000000', 0.16));
      root.style.setProperty('--accent-soft', `rgba(${ar}, ${ag}, ${ab}, 0.12)`);
    } else {
      const darkAccent = mixHex(custom.accent, '#ffffff', 0.22);
      const [dr, dg, db] = hexToRgb(darkAccent);
      root.style.setProperty('--bg-page', custom.darkBg);
      root.style.setProperty('--bg-surface', mixHex(custom.darkBg, '#ffffff', 0.06));
      root.style.setProperty('--bg-elevated', mixHex(custom.darkBg, '#ffffff', 0.11));
      root.style.setProperty('--bg-subtle', mixHex(custom.darkBg, custom.accent, 0.14));
      root.style.setProperty('--border', mixHex(custom.darkBg, '#ffffff', 0.14));
      root.style.setProperty('--border-strong', mixHex(custom.darkBg, '#ffffff', 0.24));
      root.style.setProperty('--accent', darkAccent);
      root.style.setProperty('--accent-hover', mixHex(darkAccent, '#ffffff', 0.18));
      root.style.setProperty('--accent-soft', `rgba(${dr}, ${dg}, ${db}, 0.18)`);
    }
  } else {
    for (const k of CUSTOM_CSS_KEYS) root.style.removeProperty(k);
    root.dataset.theme = settings.themeId;
  }

  root.style.setProperty('--ui-contrast', `${settings.contrast}%`);
  root.style.setProperty('--ui-glass-alpha', `${(settings.glassOpacity / 100).toFixed(2)}`);
  return isDark;
}
