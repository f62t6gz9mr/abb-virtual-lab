import type { Diagnostic, SimulationResult } from '../rapid/types';
import { buildKnowledgeBasePrompt, type DynamicWorkstationKnowledge } from './knowledgeBase';

export interface AIConfig {
  baseUrl: string;
  apiKey: string;
  model: string;
  teachingMode: 'socratic' | 'direct'; // 启发式教学 vs 直接给代码
}

export interface VisualPickAttachment {
  partName: string;
  meshName: string;
  robotPosMm: [number, number, number];
  regionCornersMm?: Array<[number, number, number]>;
  annotationTool?: 'select' | 'region' | 'draw';
  screenshotDataUrl: string;
}

export interface AvailableModelInfo {
  id: string;
  label: string;
  ownedBy?: string;
}

export const FALLBACK_MODELS: AvailableModelInfo[] = [
  { id: 'auto', label: 'Auto (智能路由)' },
  { id: 'gpt-4o-mini', label: 'GPT-4o mini' },
  { id: 'deepseek-chat', label: 'DeepSeek Chat' },
  { id: 'qwen-plus', label: 'Qwen Plus' },
];

export async function fetchAvailableModels(
  baseUrl: string,
  apiKey: string
): Promise<AvailableModelInfo[]> {
  const endpoint = `${baseUrl.replace(/\/+$/, '')}/models`;
  const headers: Record<string, string> = {};
  if (apiKey.trim()) {
    headers.Authorization = `Bearer ${apiKey.trim()}`;
  }
  const resp = await fetch(endpoint, { headers });
  if (!resp.ok) {
    throw new Error(`HTTP ${resp.status}`);
  }
  const data = (await resp.json()) as { data?: Array<{ id?: string; name?: string; owned_by?: string }> };
  const rawList = Array.isArray(data?.data) ? data.data : [];
  const seen = new Set<string>();
  const out: AvailableModelInfo[] = [];
  for (const item of rawList) {
    const id = String(item?.id || '').trim();
    if (!id || seen.has(id)) continue;
    seen.add(id);
    out.push({
      id,
      label: item.name && item.name !== id ? item.name : id === 'auto' ? 'Auto (智能路由)' : id,
      ownedBy: item.owned_by,
    });
  }
  if (!seen.has('auto')) {
    out.unshift({ id: 'auto', label: 'Auto (智能路由)' });
  }
  return out;
}

export interface ChatMessage {
  role: 'system' | 'user' | 'assistant';
  content: string;
  codeBlock?: string;
  attachment?: VisualPickAttachment;
  timestamp?: number;
}

const STORAGE_KEY = 'abb_virtual_lab_ai_config_v2';

export const DEFAULT_AI_CONFIG: AIConfig = {
  baseUrl: 'https://llm.472915.xyz/v1',
  apiKey: '',
  model: 'auto',
  teachingMode: 'socratic',
};

export function loadAIConfig(): AIConfig {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (raw) {
      const parsed = JSON.parse(raw);
      return {
        baseUrl: parsed.baseUrl || DEFAULT_AI_CONFIG.baseUrl,
        apiKey: parsed.apiKey || DEFAULT_AI_CONFIG.apiKey,
        model: parsed.model || DEFAULT_AI_CONFIG.model,
        teachingMode: parsed.teachingMode === 'direct' ? 'direct' : 'socratic',
      };
    }
  } catch {
    // ignore storage errors
  }
  return { ...DEFAULT_AI_CONFIG };
}

export function saveAIConfig(cfg: AIConfig): void {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(cfg));
  } catch {
    // ignore
  }
}

export function extractRapidCodeBlock(text: string): string | undefined {
  const m = text.match(/```(?:rapid|abb|text)?\s*\n([\s\S]*?MODULE[\s\S]*?ENDMODULE[\s\S]*?)```/i);
  if (m) return m[1].trim();
  const m2 = text.match(/```(?:rapid|abb)?\s*\n([\s\S]*?PROC\s+main[\s\S]*?ENDPROC[\s\S]*?)```/i);
  if (m2) return m2[1].trim();
  return undefined;
}

export interface TutorContext {
  taskTitle: string;
  taskObjective: string;
  code: string;
  simResult: SimulationResult | null;
  knowledge: DynamicWorkstationKnowledge;
}

function buildSystemPrompt(ctx: TutorContext, teachingMode: AIConfig['teachingMode']): string {
  const kbText = buildKnowledgeBasePrompt(ctx.knowledge);
  const modeRule =
    teachingMode === 'socratic'
      ? '【教学模式：启发式助教】当学生在排错时，先明确指出错误行号、错误本质与工业现场后果，给出修改思路；只有在学生明确要求“帮我写程序 / 给出完整修复代码”时，再输出完整可运行的 ```rapid 代码块。'
      : '【教学模式：直接编程辅助】给出清晰原理解析的同时，直接提供完整、严谨、可直接运行的 ```rapid 代码块（包含 MODULE ... ENDMODULE），方便学生一键导入运行。';

  return `你是“ABB 工业机器人虚拟仿真实验平台”的专属 AI 教学智能体与 RAPID 编程专家，负责指导学生操作 MK-RKH01-00-00 综合实训工作站（ABB IRB 120 机器人）。

${kbText}

## 你的职责与回答规则
1. ${modeRule}
2. 严禁胡编不存在的坐标或工具名！凡是生成可运行程序，必须严格基于上面知识库里的标定坐标、工具名（tool_pen / tool_suction / tool_gripper / tool_drill / tool0）、信号名（do_suction / do_gripper / do_cylinder / do_clamp / do_glue / do_drill）和语法规范。
3. 当收到仿真引擎的诊断报错时，以引擎测出的**真实行号、坐标、关节角度、碰撞/限位结果**为唯一事实依据，不要编造与引擎报告矛盾的结论。
4. 如输出完整可执行的 RAPID 程序，请务必使用 \`\`\`rapid ... \`\`\` 包裹，包含完整的 MODULE MainModule ... PROC main() ... ENDPROC ... ENDMODULE，这样系统会自动为学生显示「一键导入编辑器并运行」按钮。
5. 回答简洁、结构清晰，使用中文，适合高校/职业院校实训教学场景。`;
}

function buildContextSummary(ctx: TutorContext): string {
  const numberedCode = ctx.code
    .split('\n')
    .map((line, idx) => `${String(idx + 1).padStart(3, ' ')} | ${line}`)
    .join('\n');

  let diagSummary = '尚未运行仿真。';
  if (ctx.simResult) {
    if (ctx.simResult.diagnostics.length === 0) {
      diagSummary = `仿真运行成功，无错误。总耗时 ${ctx.simResult.totalDuration.toFixed(2)}s。`;
    } else {
      diagSummary = ctx.simResult.diagnostics
        .map(
          (d) =>
            `- [${d.severity.toUpperCase()}][${d.code}][第${d.line}行][${d.category}] ${d.message}${d.hint ? `（提示：${d.hint}）` : ''}`
        )
        .join('\n');
    }
    if (ctx.simResult.evaluation) {
      const ev = ctx.simResult.evaluation;
      diagSummary += `\n任务考核得分：${ev.score}/100（${ev.passed ? '通过' : '未通过'}）\n`;
      diagSummary += ev.checks
        .map((c) => `  ${c.passed ? '✓' : '✗'} ${c.name}: ${c.detail}`)
        .join('\n');
    }
  }

  return `【当前实验任务】${ctx.taskTitle}
【任务目标】${ctx.taskObjective}

【学生当前 RAPID 代码】
\`\`\`rapid
${numberedCode}
\`\`\`

【确定性仿真引擎诊断结果】
${diagSummary}`;
}

/**
 * 离线兜底智能诊断（当尚未配置中转站 API Key 时也能清晰解释报错、给出模板）
 */
export function buildOfflineTutorReply(userPrompt: string, ctx: TutorContext): string {
  const diags = ctx.simResult?.diagnostics || [];
  const errors = diags.filter((d) => d.severity === 'error');
  const warnings = diags.filter((d) => d.severity === 'warning');

  if (/写|生成|涂胶|描图|正方形|圆弧/.test(userPrompt) && !/码垛|搬运/.test(userPrompt)) {
    const [bx, by, bz] = ctx.knowledge.boardCenter;
    return `（当前未配置 AI 模型 API Key，已由内置知识库为你生成标准 **编程学习板矩形+圆弧涂胶** 示例程序；配置 API Key 后可按任意自然语言需求动态生成。）

\`\`\`rapid
MODULE MainModule
  ! 涂胶单元编程学习板：矩形 + 圆弧演示程序
  CONST jointtarget jHome := [[0,0,0,0,90,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget p1 := [[${(bx - 35).toFixed(1)}, ${(by - 35).toFixed(1)}, ${bz.toFixed(1)}],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget p2 := [[${(bx + 35).toFixed(1)}, ${(by - 35).toFixed(1)}, ${bz.toFixed(1)}],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget p3 := [[${(bx + 35).toFixed(1)}, ${(by + 35).toFixed(1)}, ${bz.toFixed(1)}],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pArcMid := [[${bx.toFixed(1)}, ${(by + 48).toFixed(1)}, ${bz.toFixed(1)}],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget p4 := [[${(bx - 35).toFixed(1)}, ${(by + 35).toFixed(1)}, ${bz.toFixed(1)}],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    Reset do_glue;
    MoveAbsJ jHome, v500, fine, tool0;
    ! 1. 快速移动到起点上方安全高度
    MoveJ Offs(p1, 0, 0, 50), v500, z10, tool_pen\\WObj:=wobj0;
    ! 2. 垂直落笔并开启涂胶
    MoveL p1, v120, fine, tool_pen\\WObj:=wobj0;
    SetDO do_glue, 1;
    WaitTime 0.2;
    ! 3. 直线 + 圆弧轨迹
    MoveL p2, v120, z1, tool_pen\\WObj:=wobj0;
    MoveL p3, v120, z1, tool_pen\\WObj:=wobj0;
    MoveC pArcMid, p4, v100, z1, tool_pen\\WObj:=wobj0;
    MoveL p1, v120, fine, tool_pen\\WObj:=wobj0;
    ! 4. 关胶并安全抬升回原点
    SetDO do_glue, 0;
    MoveL Offs(p1, 0, 0, 50), v300, z10, tool_pen\\WObj:=wobj0;
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "涂胶轨迹演示完成！";
  ENDPROC
ENDMODULE
\`\`\``;
  }

  if (/写|生成|码垛|搬运/.test(userPrompt)) {
    const [pkx, pky, pkz] = ctx.knowledge.palletPickPos;
    const [plx, ply, plz] = ctx.knowledge.palletPlaceOrigin;
    return `（当前未配置 AI 模型 API Key，已由内置知识库为你生成标准 **2×2 码垛自动搬运** 示例程序。）

\`\`\`rapid
MODULE MainModule
  ! 码垛单元 2x2 自动搬运循环程序
  CONST jointtarget jHome := [[0,0,0,0,90,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPick := [[${pkx.toFixed(1)}, ${pky.toFixed(1)}, ${pkz.toFixed(1)}],[0.1954,0.6796,0.6796,-0.1954],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pPlace0 := [[${plx.toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}],[0,0.7071,0.7071,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  VAR num row := 0;
  VAR num col := 0;

  PROC main()
    SetDO do_suction, 0;
    MoveAbsJ jHome, v500, fine, tool0;
    FOR row FROM 0 TO 1 DO
      FOR col FROM 0 TO 1 DO
        ! 1. 取料
        MoveJ Offs(pPick, 0, 0, 65), v500, z10, tool_suction\\WObj:=wobj0;
        MoveL pPick, v150, fine, tool_suction\\WObj:=wobj0;
        SetDO do_suction, 1;
        WaitTime 0.4;
        MoveL Offs(pPick, 0, 0, 65), v300, z10, tool_suction\\WObj:=wobj0;

        ! 2. 计算行列偏移并码垛放置
        MoveJ Offs(pPlace0, col*48, row*48, 65), v500, z10, tool_suction\\WObj:=wobj0;
        MoveL Offs(pPlace0, col*48, row*48, 0), v150, fine, tool_suction\\WObj:=wobj0;
        SetDO do_suction, 0;
        WaitTime 0.3;
        MoveL Offs(pPlace0, col*48, row*48, 65), v300, z10, tool_suction\\WObj:=wobj0;
      ENDFOR
    ENDFOR
    MoveAbsJ jHome, v500, fine, tool0;
    TPWrite "2x2 码垛任务全部完成！";
  ENDPROC
ENDMODULE
\`\`\``;
  }

  if (errors.length > 0 || warnings.length > 0) {
    const lines = [
      `### 本地仿真诊断解读（共 ${errors.length} 个错误，${warnings.length} 个警告）`,
      '',
      ...diags.map(
        (d: Diagnostic, idx: number) =>
          `${idx + 1}. **第 ${d.line} 行** \`[${d.code}]\`（${d.severity === 'error' ? '错误' : '警告'}）：${d.message}${d.hint ? `\n   - 💡 建议：${d.hint}` : ''}`
      ),
      '',
      '> 点击右上角「⚙ AI 模型设置」填入 API URL 与 Key，即可解锁大模型交互式答疑、按自然语言自动生成 RAPID 代码和深度排错指导。',
    ];
    return lines.join('\n');
  }

  return `当前程序仿真通过，未发现语法或运动学错误！
你可以：
1. 点击上方「⚙ AI 模型设置」配置 OpenAI 兼容接口（如 DeepSeek / OpenAI 等），让我帮你**按中文需求写 RAPID 程序**或做**代码优化点评**；
2. 或者在左侧切换「故障排错实训」体验错误定位与诊断。`;
}

export async function askAITutor(
  cfg: AIConfig,
  history: ChatMessage[],
  userPrompt: string,
  ctx: TutorContext,
  onChunk?: (partialText: string) => void,
  attachment?: VisualPickAttachment
): Promise<string> {
  if (!cfg.apiKey.trim()) {
    const fallback = buildOfflineTutorReply(userPrompt, ctx);
    onChunk?.(fallback);
    return fallback;
  }

  const endpoint = `${cfg.baseUrl.replace(/\/+$/, '')}/chat/completions`;
  const systemPrompt = buildSystemPrompt(ctx, cfg.teachingMode);
  const contextBlock = buildContextSummary(ctx);

  const recentHistory = history
    .filter((m) => m.role === 'user' || m.role === 'assistant')
    .slice(-8)
    .map((m) => ({ role: m.role, content: m.content }));

  const pickNote = attachment
    ? `\n\n【学生在 3D 场景中进行了可视化标注并附带标注截图】
- 标注方式：${attachment.annotationTool === 'region' ? '框选区域 (Region)' : attachment.annotationTool === 'draw' ? '画笔圈注 (Draw)' : '点选部件 (Select)'}
- 命中部件：${attachment.partName}（3D 网格：${attachment.meshName}）
- 标注中心机器人基坐标系位置 (wobj0)：[${attachment.robotPosMm.join(', ')}] mm${
        attachment.regionCornersMm && attachment.regionCornersMm.length >= 2
          ? `\n- 框选区域四角 3D 基坐标 (wobj0 mm)：${attachment.regionCornersMm.map((c, i) => `角${i + 1}=[${c.join(', ')}]`).join('，')}`
          : ''
      }
- 请结合标注截图中的红框/圈注位置与上述精确坐标回答学生问题。如果学生要求让机械臂沿画笔/框选路径运动，请直接基于上述真实 3D 坐标生成安全可运行的 RAPID 程序（必要时用当前机械臂工具先移动到目标点上方验证/贴面定位；切勿误判学习板 Y∈[234.9, 634.9] mm 区域为板外）。`
    : '';

  const textPayload = `${contextBlock}${pickNote}\n\n【学生提问/指令】\n${userPrompt}`;

  const sendRequest = async (includeImage: boolean): Promise<Response> => {
    const userContent =
      includeImage && attachment?.screenshotDataUrl
        ? [
            { type: 'text', text: textPayload },
            { type: 'image_url', image_url: { url: attachment.screenshotDataUrl } },
          ]
        : textPayload;

    const messages = [
      { role: 'system', content: systemPrompt },
      ...recentHistory,
      { role: 'user', content: userContent },
    ];

    return fetch(endpoint, {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        Authorization: `Bearer ${cfg.apiKey.trim()}`,
      },
      body: JSON.stringify({
        model: cfg.model.trim() || 'gpt-4o-mini',
        messages,
        temperature: 0.3,
        stream: Boolean(onChunk),
      }),
    });
  };

  let resp = await sendRequest(Boolean(attachment?.screenshotDataUrl));
  // Graceful fallback if the configured model does not support multimodal image_url
  if (!resp.ok && attachment?.screenshotDataUrl && (resp.status === 400 || resp.status === 415 || resp.status === 422)) {
    resp = await sendRequest(false);
  }

  if (!resp.ok) {
    const errBody = await resp.text().catch(() => '');
    throw new Error(`AI 模型接口返回 HTTP ${resp.status}：${errBody.slice(0, 200) || resp.statusText}`);
  }

  if (onChunk && resp.body) {
    const reader = resp.body.getReader();
    const decoder = new TextDecoder('utf-8');
    let fullText = '';
    let buffer = '';

    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      buffer += decoder.decode(value, { stream: true });
      const lines = buffer.split('\n');
      buffer = lines.pop() || '';
      for (const line of lines) {
        const trimmed = line.trim();
        if (!trimmed.startsWith('data:')) continue;
        const payload = trimmed.slice(5).trim();
        if (payload === '[DONE]') continue;
        try {
          const parsed = JSON.parse(payload);
          const delta = parsed.choices?.[0]?.delta?.content;
          if (delta) {
            fullText += delta;
            onChunk(fullText);
          }
        } catch {
          // ignore keepalive / partial json
        }
      }
    }
    if (fullText) return fullText;
  }

  const data = await resp.json();
  const content = data.choices?.[0]?.message?.content || '（模型未返回内容）';
  onChunk?.(content);
  return content;
}

function buildFallbackPrediction(history: ChatMessage[], ctx: TutorContext): string {
  const lastAssistant = [...history].reverse().find((m) => m.role === 'assistant');
  const hasErr = Boolean(ctx.simResult?.diagnostics.some((d) => d.severity === 'error'));
  const hasWarn = Boolean(ctx.simResult?.diagnostics.some((d) => d.severity === 'warning'));

  if (hasErr) {
    return '帮我修复这些报错并给出完整可运行的 RAPID 代码';
  }
  if (hasWarn) {
    return '如何消除当前的工艺警告让程序拿到满分？';
  }
  if (lastAssistant?.codeBlock) {
    return '帮我解释一下刚才这段程序里的关键坐标和速度参数';
  }
  if (ctx.taskTitle.includes('气缸')) {
    return '帮我把这段程序改成抓取 3 个 H 形工件并自动复位';
  }
  if (ctx.taskTitle.includes('码垛')) {
    return '能改成 2×3 阵列码垛并加快一点节拍速度吗？';
  }
  if (ctx.taskTitle.includes('快换')) {
    return '怎么在换完夹爪后再自动换回涂胶笔划线？';
  }
  return '帮我把当前涂胶轨迹改成一个带圆角的正方形';
}

/**
 * Call the LLM API right after an assistant reply to predict the single most likely
 * next sentence the user will type (for Tab ghost-text completion).
 */
export async function predictNextUserMessage(
  cfg: AIConfig,
  history: ChatMessage[],
  ctx: TutorContext,
  signal?: AbortSignal
): Promise<string> {
  if (!cfg.apiKey.trim()) {
    return buildFallbackPrediction(history, ctx);
  }

  const endpoint = `${cfg.baseUrl.replace(/\/+$/, '')}/chat/completions`;
  const recent = history
    .filter((m) => m.role === 'user' || m.role === 'assistant')
    .slice(-4)
    .map((m) => `${m.role === 'user' ? '学生' : 'AI助教'}：${m.content.slice(0, 420)}`)
    .join('\n\n');

  const errCount = ctx.simResult?.diagnostics.filter((d) => d.severity === 'error').length ?? 0;
  const warnCount = ctx.simResult?.diagnostics.filter((d) => d.severity === 'warning').length ?? 0;

  try {
    const resp = await fetch(endpoint, {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        Authorization: `Bearer ${cfg.apiKey.trim()}`,
      },
      signal,
      body: JSON.stringify({
        model: cfg.model.trim() || 'gpt-4o-mini',
        temperature: 0.45,
        max_tokens: 48,
        stream: false,
        messages: [
          {
            role: 'system',
            content:
              '你是工业机器人仿真实验平台的输入法自动补全预测器。根据学生与 AI 助教的最近对话，预测学生下一句最可能输入的中文提问或修改指令。严格要求：只输出一句简短自然的中文（8~26个字），不要加引号、不要序号、不要解释、不要换行。',
          },
          {
            role: 'user',
            content: `当前实验：${ctx.taskTitle}（仿真错误 ${errCount} 个，警告 ${warnCount} 个）\n\n最近对话：\n${recent}\n\n请预测学生下一句最可能输入的话：`,
          },
        ],
      }),
    });

    if (!resp.ok) {
      return buildFallbackPrediction(history, ctx);
    }

    const data = await resp.json();
    const raw = String(data.choices?.[0]?.message?.content || '').trim();
    const cleaned = raw
      .split(/\r?\n/)[0]
      .replace(/^[\d.\-*•\s]+/, '')
      .replace(/^[「“"'『]+|[」”"'』]+$/g, '')
      .trim()
      .slice(0, 38);

    return cleaned || buildFallbackPrediction(history, ctx);
  } catch (err) {
    if ((err as { name?: string })?.name === 'AbortError') {
      return '';
    }
    return buildFallbackPrediction(history, ctx);
  }
}
