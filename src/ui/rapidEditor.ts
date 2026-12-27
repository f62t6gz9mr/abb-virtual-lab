import { Compartment, EditorSelection, EditorState, StateEffect, StateField } from '@codemirror/state';
import {
  Decoration,
  type DecorationSet,
  EditorView,
  crosshairCursor,
  drawSelection,
  dropCursor,
  highlightActiveLine,
  highlightActiveLineGutter,
  highlightSpecialChars,
  hoverTooltip,
  keymap,
  lineNumbers,
  rectangularSelection,
} from '@codemirror/view';
import {
  HighlightStyle,
  StreamLanguage,
  bracketMatching,
  foldGutter,
  foldKeymap,
  foldService,
  indentOnInput,
  syntaxHighlighting,
} from '@codemirror/language';
import { defaultKeymap, history, historyKeymap, indentWithTab } from '@codemirror/commands';
import {
  type Completion,
  type CompletionContext,
  type CompletionResult,
  autocompletion,
  closeBrackets,
  closeBracketsKeymap,
  completionKeymap,
  snippetCompletion,
} from '@codemirror/autocomplete';
import { highlightSelectionMatches, openSearchPanel, search, searchKeymap } from '@codemirror/search';
import { type Diagnostic as CMDiagnostic, lintGutter, linter, setDiagnostics } from '@codemirror/lint';
import { tags as t } from '@lezer/highlight';
import { parseRapid } from '../rapid/parser';
import { interpretRapid } from '../rapid/interpreter';
import type { Diagnostic } from '../rapid/types';
import { getBuiltinEnv } from '../tasks/experiments';

// ============================================================
// 1. ABB RAPID Syntax Tokenizer (StreamLanguage)
// ============================================================
const CONTROL_KEYWORDS = new Set([
  'module',
  'endmodule',
  'proc',
  'endproc',
  'func',
  'endfunc',
  'for',
  'from',
  'to',
  'step',
  'do',
  'endfor',
  'if',
  'then',
  'elseif',
  'else',
  'endif',
  'while',
  'endwhile',
  'return',
]);

const DECL_KEYWORDS = new Set([
  'const',
  'var',
  'pers',
  'true',
  'false',
  'and',
  'or',
  'not',
  'div',
  'mod',
  'xor',
]);

const DATA_TYPES = new Set([
  'robtarget',
  'jointtarget',
  'tooldata',
  'wobjdata',
  'speeddata',
  'zonedata',
  'num',
  'bool',
  'string',
  'signaldo',
  'signaldi',
  'pos',
  'orient',
]);

const BUILTIN_INSTRUCTIONS = new Set([
  'movej',
  'movel',
  'movec',
  'moveabsj',
  'setdo',
  'set',
  'reset',
  'pulsedo',
  'waittime',
  'waitdi',
  'tpwrite',
  'stop',
  'incr',
  'decr',
  'add',
  'accset',
  'velset',
  'confl',
  'confj',
  'offs',
  'reltool',
  'numtostr',
  'abs',
  'sin',
  'cos',
  'sqrt',
  'round',
]);

const BUILTIN_VARS = new Set([
  'tool0',
  'tool_pen',
  'tool_suction',
  'tool_gripper',
  'tool_drill',
  'wobj0',
  'wobj_board',
  'wobj_pallet',
  'do_glue',
  'do_suction',
  'do_gripper',
  'do_cylinder',
  'do_drill',
  'do_clamp',
  'do_tool_lock',
  'wobj',
  'fine',
  'z0',
  'z1',
  'z5',
  'z10',
  'z15',
  'z20',
  'z30',
  'z50',
  'z100',
  'v5',
  'v10',
  'v20',
  'v30',
  'v40',
  'v50',
  'v60',
  'v80',
  'v100',
  'v120',
  'v150',
  'v200',
  'v300',
  'v400',
  'v500',
  'v600',
  'v800',
  'v1000',
  'v1500',
  'v2000',
  'vmax',
]);

const rapidLanguage = StreamLanguage.define({
  name: 'rapid',
  token(stream) {
    if (stream.eatSpace()) return null;

    // RAPID comment: ! to end of line
    if (stream.peek() === '!') {
      stream.skipToEnd();
      return 'comment';
    }

    // String literal
    if (stream.peek() === '"') {
      stream.next();
      while (!stream.eol()) {
        if (stream.next() === '"') break;
      }
      return 'string';
    }

    // Numbers including scientific notation (e.g. 9E9, -42.5, 0.25)
    if (stream.match(/^[0-9]+(\.[0-9]+)?([eE][+-]?[0-9]+)?/)) {
      return 'number';
    }

    // Assignment & multi-char operators
    if (stream.match(/^(:=|<>|<=|>=|\\)/)) {
      return 'operator';
    }

    // Single-char operators
    if (stream.match(/^[+\-*/=<>]/)) {
      return 'operator';
    }

    // Brackets & punctuation
    if (stream.match(/^[\[\](),;]/)) {
      return 'punctuation';
    }

    // Identifiers & keywords (RAPID is case-insensitive)
    if (stream.match(/^[A-Za-z_][A-Za-z0-9_]*/)) {
      const word = stream.current().toLowerCase();
      if (CONTROL_KEYWORDS.has(word)) return 'controlKeyword';
      if (DECL_KEYWORDS.has(word)) return 'keyword';
      if (DATA_TYPES.has(word)) return 'typeName';
      if (BUILTIN_INSTRUCTIONS.has(word)) return 'function';
      if (BUILTIN_VARS.has(word)) return 'variableName.special';
      return 'variableName';
    }

    stream.next();
    return null;
  },
  languageData: {
    commentTokens: { line: '!' },
  },
});

// VS Code Dark+ inspired highlight palette
const vscodeRapidHighlight = HighlightStyle.define([
  { tag: t.controlKeyword, color: '#c586c0', fontWeight: '600' },
  { tag: t.keyword, color: '#569cd6', fontWeight: '600' },
  { tag: t.typeName, color: '#4ec9b0' },
  { tag: t.function(t.variableName), color: '#dcdcaa' },
  { tag: t.special(t.variableName), color: '#9cdcfe' },
  { tag: t.variableName, color: '#d4e4f7' },
  { tag: t.number, color: '#b5cea8' },
  { tag: t.string, color: '#ce9178' },
  { tag: t.comment, color: '#6a9955', fontStyle: 'italic' },
  { tag: t.operator, color: '#d4d4d4' },
  { tag: t.punctuation, color: '#94a3b8' },
]);

// ============================================================
// 2. Block Folding (MODULE / PROC / FOR / IF / WHILE)
// ============================================================
const FOLD_OPEN_RE = /^\s*(MODULE|PROC|FUNC|FOR|IF|WHILE)\b/i;
const FOLD_CLOSE_MAP: Record<string, RegExp> = {
  MODULE: /^\s*ENDMODULE\b/i,
  PROC: /^\s*ENDPROC\b/i,
  FUNC: /^\s*ENDFUNC\b/i,
  FOR: /^\s*ENDFOR\b/i,
  IF: /^\s*ENDIF\b/i,
  WHILE: /^\s*ENDWHILE\b/i,
};

const rapidFoldService = foldService.of((state, lineStart) => {
  const line = state.doc.lineAt(lineStart);
  const openMatch = line.text.match(FOLD_OPEN_RE);
  if (!openMatch) return null;
  const kw = openMatch[1].toUpperCase();
  const closeRe = FOLD_CLOSE_MAP[kw];
  const nestedOpenRe = new RegExp(`^\\s*${kw}\\b`, 'i');

  let depth = 1;
  for (let ln = line.number + 1; ln <= state.doc.lines; ln++) {
    const cur = state.doc.line(ln);
    const txt = cur.text.replace(/!.*$/, '');
    if (nestedOpenRe.test(txt)) depth++;
    if (closeRe.test(txt)) {
      depth--;
      if (depth === 0) {
        if (cur.number > line.number + 1) {
          return { from: line.to, to: state.doc.line(cur.number - 1).to };
        }
        return null;
      }
    }
  }
  return null;
});

// ============================================================
// 3. Hover Documentation & IntelliSense Autocomplete
// ============================================================
interface RapidDocEntry {
  sig: string;
  desc: string;
  example?: string;
}

const RAPID_DOCS: Record<string, RapidDocEntry> = {
  movej: {
    sig: 'MoveJ ToPoint, Speed, Zone, Tool [\\WObj:=wobj0];',
    desc: '关节空间快速移动：各轴独立插补，速度最快、不易遇奇异点，适合空移与接近过渡点。',
    example: 'MoveJ Offs(p1, 0, 0, 55), v500, z10, tool_pen\\WObj:=wobj0;',
  },
  movel: {
    sig: 'MoveL ToPoint, Speed, Zone, Tool [\\WObj:=wobj0];',
    desc: '空间直线精确移动：TCP 沿严格直线轨迹运动，适合涂胶、焊接及垂直抓取/抬升。',
    example: 'MoveL p1, v150, fine, tool_pen\\WObj:=wobj0;',
  },
  movec: {
    sig: 'MoveC CirPoint, ToPoint, Speed, Zone, Tool [\\WObj:=wobj0];',
    desc: '空间圆弧插补：从当前点经由中间点 CirPoint 走圆弧至终点 ToPoint（三点不能共线）。',
    example: 'MoveC pArcMid, p4, v120, z1, tool_pen\\WObj:=wobj0;',
  },
  moveabsj: {
    sig: 'MoveAbsJ ToJointPos, Speed, Zone, Tool;',
    desc: '绝对关节角度运动：直接驱动 J1~J6 到目标角度，消除逆解多解与奇异态，常用于回安全原点 jHome。',
    example: 'MoveAbsJ jHome, v500, fine, tool0;',
  },
  offs: {
    sig: 'Offs(Point, XOffset, YOffset, ZOffset)',
    desc: '工件坐标系线性偏移函数（单位 mm），常用于安全抬升（Z=+55）或码垛行列阵列计算。',
    example: 'MoveL Offs(pPlace0, row * 38, -col * 48, 65), v300, z10, tool_suction\\WObj:=wobj0;',
  },
  reltool: {
    sig: 'RelTool(Point, Dx, Dy, Dz)',
    desc: '工具坐标系相对偏移函数（单位 mm），沿当前工具坐标系 X/Y/Z 轴偏移。',
    example: 'MoveL RelTool(p1, 0, 0, -40), v200, z10, tool_pen\\WObj:=wobj0;',
  },
  setdo: {
    sig: 'SetDO Signal, Value;',
    desc: '设置数字量输出信号（1=开启，0=关闭）。可用信号：do_glue, do_suction, do_gripper, do_cylinder, do_clamp, do_drill。',
    example: 'SetDO do_suction, 1;\nWaitTime 0.35;',
  },
  set: {
    sig: 'Set Signal;',
    desc: '将指定数字量输出信号置为 1（等价于 SetDO Signal, 1;）。',
    example: 'Set do_glue;',
  },
  reset: {
    sig: 'Reset Signal;',
    desc: '将指定数字量输出信号置为 0（等价于 SetDO Signal, 0;）。',
    example: 'Reset do_glue;',
  },
  waittime: {
    sig: 'WaitTime TimeSec;',
    desc: '程序延时等待（单位秒）。吸盘建压、夹爪闭合或开胶后建议等待 0.25~0.5s 防止工艺缺陷。',
    example: 'WaitTime 0.35;',
  },
  tpwrite: {
    sig: 'TPWrite String;',
    desc: '向示教器（FlexPendant）事件日志输出一条提示信息，可用 NumToStr() 拼接数字。',
    example: 'TPWrite "已完成第 " + NumToStr(count, 0) + " 个工件";',
  },
  incr: {
    sig: 'Incr Variable;',
    desc: '将数值变量自增 1（等价于 count := count + 1;）。',
    example: 'Incr count;',
  },
  decr: {
    sig: 'Decr Variable;',
    desc: '将数值变量自减 1。',
    example: 'Decr count;',
  },
  tool_pen: {
    sig: 'tooldata tool_pen  (TCP: [0, 0, 207.6] mm)',
    desc: 'RKH01-02-02 涂胶/TCP 描图笔工具，用于学习板描图与 TCP 对针标定。',
  },
  tool_suction: {
    sig: 'tooldata tool_suction  (TCP: [0, 0, 178.1] mm)',
    desc: '后排 3 号位真空吸盘工具（波纹硅胶吸盘），配合 do_suction 用于码垛单元工件搬运。',
  },
  tool_gripper: {
    sig: 'tooldata tool_gripper  (TCP: [0, 0, 190.8] mm)',
    desc: 'RKH01-02-03 气动手指夹爪工具，配合 do_gripper 控制夹爪开合。',
  },
  tool_drill: {
    sig: 'tooldata tool_drill  (TCP: [-41.1, 0, 211.1] mm)',
    desc: '前方独立支架电钻/主轴工具，配合 do_drill 控制钻孔启停。',
  },
  tool0: {
    sig: 'tooldata tool0  (TCP: [0, 0, 0] mm)',
    desc: 'ABB 机械臂原始 6 轴法兰中心坐标系，常用于 MoveAbsJ 回原点。',
  },
  wobj0: {
    sig: 'wobjdata wobj0',
    desc: '机器人默认基坐标系（原点位于 IRB 120 底座安装面中心，+X 前，+Y 左，+Z 上）。',
  },
  do_glue: { sig: 'signaldo do_glue', desc: '涂胶/描图笔出胶控制信号（1=出胶画线，0=关闭）。' },
  do_suction: { sig: 'signaldo do_suction', desc: '真空吸盘吸附信号（1=抽真空吸取，0=破真空释放）。' },
  do_gripper: { sig: 'signaldo do_gripper', desc: '气动夹爪信号（1=闭合夹紧，0=张开释放）。' },
  do_cylinder: { sig: 'signaldo do_cylinder', desc: '气缸送料滑台信号（1=向左送出至取料位，0=缩回右侧待机位）。' },
  do_drill: { sig: 'signaldo do_drill', desc: '电钻主轴启停控制信号（1=启动钻孔/打磨，0=停止）。' },
  do_clamp: { sig: 'signaldo do_clamp', desc: '前方夹紧气缸压杆信号（1=摆臂夹紧工件，0=摆臂松开工件）。' },
};

const rapidHoverTooltip = hoverTooltip((view, pos) => {
  const { from, to, text } = view.state.doc.lineAt(pos);
  let start = pos;
  let end = pos;
  while (start > from && /[A-Za-z0-9_]/.test(text[start - from - 1])) start--;
  while (end < to && /[A-Za-z0-9_]/.test(text[end - from])) end++;
  if (start === end) return null;

  const word = text.slice(start - from, end - from);
  const doc = RAPID_DOCS[word.toLowerCase()];
  if (!doc) return null;

  return {
    pos: start,
    end,
    above: true,
    create() {
      const dom = document.createElement('div');
      dom.className = 'cm-rapid-hover';
      dom.innerHTML = `
        <div class="cm-hover-sig">${escapeHtml(doc.sig)}</div>
        <div class="cm-hover-desc">${escapeHtml(doc.desc)}</div>
        ${doc.example ? `<pre class="cm-hover-ex">${escapeHtml(doc.example)}</pre>` : ''}
      `;
      return { dom };
    },
  };
});

const STATIC_COMPLETIONS: Completion[] = [
  snippetCompletion('MoveJ ${pTarget}, ${v500}, ${z10}, ${tool_pen}\\WObj:=${wobj0};', {
    label: 'MoveJ',
    type: 'function',
    detail: '关节快速移动',
    info: '各轴独立插补，适合空移与接近安全点',
    boost: 20,
  }),
  snippetCompletion('MoveL ${pTarget}, ${v150}, ${fine}, ${tool_pen}\\WObj:=${wobj0};', {
    label: 'MoveL',
    type: 'function',
    detail: '空间直线移动',
    info: 'TCP 严格沿直线移动，适合涂胶与垂直抓取',
    boost: 20,
  }),
  snippetCompletion('MoveC ${pVia}, ${pTo}, ${v120}, ${z1}, ${tool_pen}\\WObj:=${wobj0};', {
    label: 'MoveC',
    type: 'function',
    detail: '空间圆弧插补',
    info: '经由中间点 pVia 走圆弧到达终点 pTo',
    boost: 18,
  }),
  snippetCompletion('MoveAbsJ ${jHome}, ${v500}, ${fine}, ${tool0};', {
    label: 'MoveAbsJ',
    type: 'function',
    detail: '绝对关节角度回零',
    info: '直接控制 J1~J6 关节角，常用于回安全原点',
    boost: 18,
  }),
  snippetCompletion('Offs(${pBase}, ${0}, ${0}, ${55})', {
    label: 'Offs',
    type: 'function',
    detail: '工件坐标系偏移 (mm)',
    info: 'Offs(基准点, dx, dy, dz)',
    boost: 18,
  }),
  snippetCompletion('RelTool(${pBase}, ${0}, ${0}, ${-40})', {
    label: 'RelTool',
    type: 'function',
    detail: '工具坐标系偏移 (mm)',
    boost: 12,
  }),
  snippetCompletion('SetDO ${do_glue}, ${1};', {
    label: 'SetDO',
    type: 'function',
    detail: '设置数字量输出 I/O',
    boost: 16,
  }),
  snippetCompletion('WaitTime ${0.35};', {
    label: 'WaitTime',
    type: 'function',
    detail: '工艺延时等待 (秒)',
    boost: 15,
  }),
  snippetCompletion('TPWrite "${消息内容}";', {
    label: 'TPWrite',
    type: 'function',
    detail: '示教器打印日志',
    boost: 12,
  }),
  snippetCompletion('FOR ${i} FROM ${0} TO ${3} DO\n  ${}\nENDFOR', {
    label: 'FOR',
    type: 'keyword',
    detail: 'FOR 循环块',
    boost: 14,
  }),
  snippetCompletion('IF ${cond} THEN\n  ${}\nENDIF', {
    label: 'IF',
    type: 'keyword',
    detail: 'IF 条件分支',
    boost: 12,
  }),
  snippetCompletion('PROC ${SubRoutine}()\n  ${}\nENDPROC', {
    label: 'PROC',
    type: 'keyword',
    detail: '子程序例程定义',
    boost: 12,
  }),
  snippetCompletion('CONST robtarget ${pNew} := [[${x}, ${y}, ${z}], [0, 0, 1, 0], [0,0,0,0], [9E9,9E9,9E9,9E9,9E9,9E9]];', {
    label: 'CONST robtarget',
    type: 'snippet',
    detail: '定义笛卡尔目标点',
    boost: 14,
  }),
  snippetCompletion('CONST jointtarget ${jPos} := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];', {
    label: 'CONST jointtarget',
    type: 'snippet',
    detail: '定义关节目标点',
    boost: 10,
  }),
  snippetCompletion('VAR num ${count} := 0;', {
    label: 'VAR num',
    type: 'snippet',
    detail: '定义数值变量',
    boost: 10,
  }),
  // Built-in tools, wobjs, signals, speeds, zones
  { label: 'tool_pen', type: 'variable', detail: '涂胶/描图笔 TCP[0,0,207.6]' },
  { label: 'tool_suction', type: 'variable', detail: '真空吸盘 TCP[0,0,178.1]' },
  { label: 'tool_gripper', type: 'variable', detail: '气动夹爪 TCP[0,0,190.8]' },
  { label: 'tool_drill', type: 'variable', detail: '电钻工具 TCP[-41.1,0,211.1]' },
  { label: 'tool0', type: 'variable', detail: '法兰原点 TCP[0,0,0]' },
  { label: 'wobj0', type: 'variable', detail: '机器人基坐标系' },
  { label: 'wobj_board', type: 'variable', detail: '学习板工件坐标系' },
  { label: 'wobj_pallet', type: 'variable', detail: '码垛台工件坐标系' },
  { label: 'do_glue', type: 'constant', detail: '涂胶出胶开关' },
  { label: 'do_suction', type: 'constant', detail: '真空吸盘开关' },
  { label: 'do_gripper', type: 'constant', detail: '气动夹爪开关' },
  { label: 'do_cylinder', type: 'constant', detail: '气缸送料滑台开关 (1=送出)' },
  { label: 'do_drill', type: 'constant', detail: '电钻主轴开关' },
  { label: 'do_clamp', type: 'constant', detail: '夹紧气缸压杆 (1=夹紧)' },
  { label: 'do_tool_lock', type: 'constant', detail: '快换盘锁紧阀' },
  { label: 'fine', type: 'enum', detail: '精确到位 (无转弯)' },
  { label: 'z1', type: 'enum', detail: '转弯半径 1mm' },
  { label: 'z5', type: 'enum', detail: '转弯半径 5mm' },
  { label: 'z10', type: 'enum', detail: '转弯半径 10mm' },
  { label: 'z50', type: 'enum', detail: '转弯半径 50mm' },
  { label: 'v80', type: 'enum', detail: '速度 80 mm/s' },
  { label: 'v100', type: 'enum', detail: '速度 100 mm/s' },
  { label: 'v120', type: 'enum', detail: '速度 120 mm/s' },
  { label: 'v150', type: 'enum', detail: '速度 150 mm/s' },
  { label: 'v200', type: 'enum', detail: '速度 200 mm/s' },
  { label: 'v300', type: 'enum', detail: '速度 300 mm/s' },
  { label: 'v400', type: 'enum', detail: '速度 400 mm/s' },
  { label: 'v500', type: 'enum', detail: '速度 500 mm/s' },
  { label: 'v1000', type: 'enum', detail: '速度 1000 mm/s' },
  { label: 'Set', type: 'function', detail: '置位数字量输出为 1' },
  { label: 'Reset', type: 'function', detail: '复位数字量输出为 0' },
  { label: 'Incr', type: 'function', detail: '变量自增 1' },
  { label: 'Decr', type: 'function', detail: '变量自减 1' },
  { label: 'NumToStr', type: 'function', detail: '数字转字符串 NumToStr(n, dec)' },
];

function rapidCompletionSource(context: CompletionContext): CompletionResult | null {
  const word = context.matchBefore(/[A-Za-z_][A-Za-z0-9_]*/);
  if (!word && !context.explicit) return null;

  // Dynamically scan document for declared targets, vars, and procedures
  const docText = context.state.doc.toString();
  const dynamicOptions: Completion[] = [];
  const seen = new Set<string>(STATIC_COMPLETIONS.map((c) => c.label.toLowerCase()));

  const declRe = /^\s*(?:CONST|VAR|PERS)\s+(\w+)\s+([A-Za-z_][A-Za-z0-9_]*)/gim;
  let m: RegExpExecArray | null;
  while ((m = declRe.exec(docText)) !== null) {
    const typeName = m[1];
    const name = m[2];
    if (!seen.has(name.toLowerCase())) {
      seen.add(name.toLowerCase());
      dynamicOptions.push({
        label: name,
        type: 'variable',
        detail: `${typeName} (当前模块)`,
        boost: 25,
      });
    }
  }

  const procRe = /^\s*PROC\s+([A-Za-z_][A-Za-z0-9_]*)\s*\(/gim;
  while ((m = procRe.exec(docText)) !== null) {
    const name = m[1];
    if (!seen.has(name.toLowerCase())) {
      seen.add(name.toLowerCase());
      dynamicOptions.push({
        label: name,
        type: 'method',
        detail: 'PROC 子程序',
        boost: 22,
      });
    }
  }

  return {
    from: word ? word.from : context.pos,
    options: [...dynamicOptions, ...STATIC_COMPLETIONS],
    validFor: /^[A-Za-z0-9_]*$/,
  };
}

// ============================================================
// 4. Custom RAPID Line Comment Toggle (Mod-/)
// ============================================================
function toggleRapidComment(view: EditorView): boolean {
  const { state } = view;
  const lineNumbersSet = new Set<number>();
  for (const range of state.selection.ranges) {
    const fromLine = state.doc.lineAt(range.from).number;
    const toLine = state.doc.lineAt(range.to).number;
    for (let ln = fromLine; ln <= toLine; ln++) {
      lineNumbersSet.add(ln);
    }
  }
  const sortedLines = Array.from(lineNumbersSet).sort((a, b) => a - b);
  const allCommented = sortedLines.every((ln) => {
    const txt = state.doc.line(ln).text;
    return txt.trim().length === 0 || /^\s*!/.test(txt);
  });

  const changes: Array<{ from: number; to: number; insert: string }> = [];
  for (const ln of sortedLines) {
    const line = state.doc.line(ln);
    if (line.text.trim().length === 0) continue;
    if (allCommented) {
      const match = line.text.match(/^(\s*)!\s?/);
      if (match) {
        changes.push({
          from: line.from + match[1].length,
          to: line.from + match[0].length,
          insert: '',
        });
      }
    } else {
      const indentMatch = line.text.match(/^(\s*)/);
      const indentLen = indentMatch ? indentMatch[1].length : 0;
      changes.push({
        from: line.from + indentLen,
        to: line.from + indentLen,
        insert: '! ',
      });
    }
  }

  if (changes.length > 0) {
    view.dispatch({ changes });
  }
  return true;
}

// ============================================================
// 5. RAPID Code Formatter (Shift-Alt-F or toolbar button)
// ============================================================
export function formatRapidCode(source: string): string {
  const lines = source.replace(/\r\n/g, '\n').split('\n');
  let indent = 0;
  const out: string[] = [];

  for (const raw of lines) {
    const trimmed = raw.trim();
    if (!trimmed) {
      out.push('');
      continue;
    }

    const codeOnly = trimmed.replace(/!.*$/, '').trim();
    const isDedent =
      /^(ENDMODULE|ENDPROC|ENDFUNC|ENDFOR|ENDIF|ENDWHILE|ELSEIF|ELSE)\b/i.test(codeOnly);

    if (isDedent) {
      indent = Math.max(0, indent - 1);
    }

    out.push('  '.repeat(indent) + trimmed);

    const isIndent =
      /^(MODULE|PROC|FUNC|FOR|WHILE|ELSEIF|ELSE)\b/i.test(codeOnly) ||
      (/^IF\b/i.test(codeOnly) && /\bTHEN\b/i.test(codeOnly) && !/\bENDIF\b/i.test(codeOnly));

    if (isIndent) {
      indent++;
    }
  }

  return out.join('\n');
}

// ============================================================
// 6. Active Execution Line Highlight (Playback sync)
// ============================================================
const setActiveExecLineEffect = StateEffect.define<number | null>();

const activeExecLineDeco = Decoration.line({ class: 'cm-rapid-exec-line' });

const activeExecLineField = StateField.define<DecorationSet>({
  create() {
    return Decoration.none;
  },
  update(decos, tr) {
    decos = decos.map(tr.changes);
    for (const eff of tr.effects) {
      if (eff.is(setActiveExecLineEffect)) {
        const lineNum = eff.value;
        if (lineNum && lineNum >= 1 && lineNum <= tr.state.doc.lines) {
          const line = tr.state.doc.line(lineNum);
          decos = Decoration.set([activeExecLineDeco.range(line.from)]);
        } else {
          decos = Decoration.none;
        }
      }
    }
    return decos;
  },
  provide: (f) => EditorView.decorations.from(f),
});

// ============================================================
// 7. Diagnostics Mapping (Parser/Interpreter + Simulation)
// ============================================================
function mapToCMDiagnostics(state: EditorState, diags: Diagnostic[]): CMDiagnostic[] {
  const result: CMDiagnostic[] = [];
  for (const d of diags) {
    const lineNum = Math.max(1, Math.min(state.doc.lines, d.line || 1));
    const line = state.doc.line(lineNum);
    const trimmedStart = line.text.search(/\S/);
    const colOffset = d.column && d.column > 0 ? Math.min(d.column - 1, line.length) : trimmedStart >= 0 ? trimmedStart : 0;
    const from = line.from + colOffset;
    const to = Math.max(from, line.to);
    result.push({
      from,
      to,
      severity: d.severity === 'error' ? 'error' : d.severity === 'warning' ? 'warning' : 'info',
      source: `ABB ${d.code}`,
      message: d.hint ? `${d.message}\n💡 ${d.hint}` : d.message,
    });
  }
  return result;
}

// ============================================================
// 8. VS Code Dark Theme for CodeMirror 6
// ============================================================
const vscodeDarkTheme = EditorView.theme(
  {
    '&': {
      height: '100%',
      backgroundColor: '#0b1120',
      color: '#e2e8f0',
      fontSize: '12.5px',
      fontFamily: "var(--font-mono, 'JetBrains Mono', Menlo, Monaco, Consolas, monospace)",
    },
    '.cm-scroller': {
      overflow: 'auto',
      lineHeight: '1.6',
      fontFamily: 'inherit',
    },
    '.cm-content': {
      padding: '8px 0 24px 0',
      caretColor: '#38bdf8',
    },
    '.cm-cursor, .cm-dropCursor': {
      borderLeftColor: '#38bdf8',
      borderLeftWidth: '2px',
    },
    '&.cm-focused .cm-selectionBackground, .cm-selectionBackground, .cm-content ::selection': {
      backgroundColor: 'rgba(56, 189, 248, 0.24)',
    },
    '.cm-selectionMatch': {
      backgroundColor: 'rgba(250, 204, 21, 0.16)',
      outline: '1px solid rgba(250, 204, 21, 0.35)',
      borderRadius: '2px',
    },
    '.cm-gutters': {
      backgroundColor: '#090e1a',
      color: '#52627a',
      borderRight: '1px solid #1e293b',
      paddingRight: '4px',
      userSelect: 'none',
    },
    '.cm-activeLine': {
      backgroundColor: 'rgba(30, 41, 59, 0.45)',
    },
    '.cm-activeLineGutter': {
      backgroundColor: 'rgba(30, 41, 59, 0.65)',
      color: '#cbd5e1',
    },
    '.cm-lineNumbers .cm-gutterElement': {
      minWidth: '34px',
      padding: '0 6px 0 4px',
      fontSize: '11.5px',
    },
    '.cm-foldGutter .cm-gutterElement': {
      padding: '0 3px',
      color: '#64748b',
      cursor: 'pointer',
    },
    '.cm-foldGutter .cm-gutterElement:hover': {
      color: '#e2e8f0',
    },
    '.cm-foldPlaceholder': {
      backgroundColor: '#1e293b',
      border: '1px solid #334155',
      color: '#94a3b8',
      borderRadius: '3px',
      padding: '0 5px',
      margin: '0 4px',
    },
    '&.cm-focused .cm-matchingBracket, &.cm-focused .cm-nonmatchingBracket': {
      backgroundColor: 'rgba(56, 189, 248, 0.22)',
      outline: '1px solid rgba(56, 189, 248, 0.65)',
      borderRadius: '2px',
    },
    '.cm-rapid-exec-line': {
      backgroundColor: 'rgba(56, 189, 248, 0.18) !important',
      boxShadow: 'inset 3px 0 0 #38bdf8',
    },
    '.cm-tooltip': {
      backgroundColor: '#111c33',
      border: '1px solid #334155',
      borderRadius: '7px',
      boxShadow: '0 10px 28px rgba(0, 0, 0, 0.65)',
      color: '#e2e8f0',
      overflow: 'hidden',
    },
    '.cm-tooltip.cm-tooltip-autocomplete > ul': {
      fontFamily: 'var(--font-mono)',
      fontSize: '12px',
      maxHeight: '220px',
    },
    '.cm-tooltip.cm-tooltip-autocomplete > ul > li': {
      padding: '4px 9px',
      display: 'flex',
      alignItems: 'center',
      gap: '6px',
    },
    '.cm-tooltip-autocomplete ul li[aria-selected]': {
      backgroundColor: '#1d4ed8',
      color: '#ffffff',
    },
    '.cm-completionLabel': {
      fontWeight: '600',
    },
    '.cm-completionDetail': {
      marginLeft: 'auto',
      fontSize: '11px',
      color: '#94a3b8',
      fontStyle: 'normal',
      fontFamily: 'inherit',
    },
    '.cm-tooltip-autocomplete ul li[aria-selected] .cm-completionDetail': {
      color: '#dbeafe',
    },
    '.cm-panels': {
      backgroundColor: '#0f172a',
      color: '#e2e8f0',
      borderBottom: '1px solid #293548',
    },
    '.cm-search': {
      padding: '6px 8px',
      fontSize: '12px',
      display: 'flex',
      flexWrap: 'wrap',
      alignItems: 'center',
      gap: '5px',
    },
    '.cm-search input.cm-textfield': {
      backgroundColor: '#090e1a',
      color: '#f1f5f9',
      border: '1px solid #334155',
      borderRadius: '4px',
      padding: '3px 7px',
      fontSize: '12px',
      outline: 'none',
    },
    '.cm-search input.cm-textfield:focus': {
      borderColor: '#38bdf8',
    },
    '.cm-search button.cm-button': {
      backgroundImage: 'none',
      backgroundColor: '#1e293b',
      color: '#e2e8f0',
      border: '1px solid #334155',
      borderRadius: '4px',
      padding: '2px 8px',
      fontSize: '11.5px',
      cursor: 'pointer',
    },
    '.cm-search button.cm-button:hover': {
      backgroundColor: '#28354b',
      borderColor: '#475569',
    },
    '.cm-search label': {
      fontSize: '11px',
      color: '#94a3b8',
      display: 'inline-flex',
      alignItems: 'center',
      gap: '3px',
    },
    '.cm-lintRange-error': {
      backgroundImage: 'none',
      textDecoration: 'underline wavy #ef4444',
      textUnderlineOffset: '2px',
    },
    '.cm-lintRange-warning': {
      backgroundImage: 'none',
      textDecoration: 'underline wavy #eab308',
      textUnderlineOffset: '2px',
    },
    '.cm-diagnostic': {
      padding: '6px 10px',
      fontSize: '12px',
      lineHeight: '1.45',
      whiteSpace: 'pre-wrap',
    },
    '.cm-diagnostic-error': {
      borderLeft: '3px solid #ef4444',
    },
    '.cm-diagnostic-warning': {
      borderLeft: '3px solid #eab308',
    },
    '.cm-gutter-lint': {
      width: '14px',
    },
  },
  { dark: true }
);

function escapeHtml(str: string): string {
  return str
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

// VS Code Light+ inspired highlight palette
const vscodeLightRapidHighlight = HighlightStyle.define([
  { tag: t.controlKeyword, color: '#af00db', fontWeight: '600' },
  { tag: t.keyword, color: '#0000ff', fontWeight: '600' },
  { tag: t.typeName, color: '#267f99' },
  { tag: t.function(t.variableName), color: '#795e26', fontWeight: '600' },
  { tag: t.special(t.variableName), color: '#0070c1' },
  { tag: t.variableName, color: '#001080' },
  { tag: t.number, color: '#098658' },
  { tag: t.string, color: '#a31515' },
  { tag: t.comment, color: '#008000', fontStyle: 'italic' },
  { tag: t.operator, color: '#334155' },
  { tag: t.punctuation, color: '#64748b' },
]);

// VS Code Light Theme for CodeMirror 6
const vscodeLightTheme = EditorView.theme(
  {
    '&': {
      height: '100%',
      backgroundColor: '#ffffff',
      color: '#1e293b',
      fontFamily: "var(--font-mono, 'JetBrains Mono', Menlo, Monaco, Consolas, monospace)",
    },
    '.cm-scroller': {
      overflow: 'auto',
      lineHeight: '1.6',
      fontFamily: 'inherit',
    },
    '.cm-content': {
      padding: '8px 0 24px 0',
      caretColor: 'var(--accent, #2563eb)',
    },
    '.cm-cursor, .cm-dropCursor': {
      borderLeftColor: 'var(--accent, #2563eb)',
      borderLeftWidth: '2px',
    },
    '&.cm-focused .cm-selectionBackground, .cm-selectionBackground, .cm-content ::selection': {
      backgroundColor: 'rgba(37, 99, 235, 0.16)',
    },
    '.cm-selectionMatch': {
      backgroundColor: 'rgba(234, 179, 8, 0.22)',
      outline: '1px solid rgba(202, 138, 4, 0.45)',
      borderRadius: '2px',
    },
    '.cm-gutters': {
      backgroundColor: '#f8fafc',
      color: '#94a3b8',
      borderRight: '1px solid #e2e8f0',
      paddingRight: '4px',
      userSelect: 'none',
    },
    '.cm-activeLine': {
      backgroundColor: 'rgba(241, 245, 249, 0.85)',
    },
    '.cm-activeLineGutter': {
      backgroundColor: '#eef2f7',
      color: '#334155',
      fontWeight: '600',
    },
    '.cm-lineNumbers .cm-gutterElement': {
      minWidth: '34px',
      padding: '0 6px 0 4px',
      fontSize: '11.5px',
    },
    '.cm-foldGutter .cm-gutterElement': {
      padding: '0 3px',
      color: '#94a3b8',
      cursor: 'pointer',
    },
    '.cm-foldGutter .cm-gutterElement:hover': {
      color: '#0f172a',
    },
    '.cm-foldPlaceholder': {
      backgroundColor: '#f1f5f9',
      border: '1px solid #cbd5e1',
      color: '#475569',
      borderRadius: '3px',
      padding: '0 5px',
      margin: '0 4px',
    },
    '&.cm-focused .cm-matchingBracket, &.cm-focused .cm-nonmatchingBracket': {
      backgroundColor: 'rgba(37, 99, 235, 0.14)',
      outline: '1px solid rgba(37, 99, 235, 0.45)',
      borderRadius: '2px',
    },
    '.cm-rapid-exec-line': {
      backgroundColor: 'rgba(37, 99, 235, 0.12) !important',
      boxShadow: 'inset 3px 0 0 var(--accent, #2563eb)',
    },
    '.cm-tooltip': {
      backgroundColor: '#ffffff',
      border: '1px solid #cbd5e1',
      borderRadius: '8px',
      boxShadow: '0 10px 28px rgba(15, 23, 42, 0.14)',
      color: '#1e293b',
      overflow: 'hidden',
    },
    '.cm-tooltip.cm-tooltip-autocomplete > ul': {
      fontFamily: 'var(--font-mono)',
      fontSize: '12px',
      maxHeight: '220px',
    },
    '.cm-tooltip.cm-tooltip-autocomplete > ul > li': {
      padding: '4px 9px',
      display: 'flex',
      alignItems: 'center',
      gap: '6px',
    },
    '.cm-tooltip-autocomplete ul li[aria-selected]': {
      backgroundColor: 'var(--accent, #2563eb)',
      color: '#ffffff',
    },
    '.cm-completionLabel': {
      fontWeight: '600',
    },
    '.cm-completionDetail': {
      marginLeft: 'auto',
      fontSize: '11px',
      color: '#64748b',
      fontStyle: 'normal',
      fontFamily: 'inherit',
    },
    '.cm-tooltip-autocomplete ul li[aria-selected] .cm-completionDetail': {
      color: '#f1f5f9',
    },
    '.cm-panels': {
      backgroundColor: '#f8fafc',
      color: '#1e293b',
      borderBottom: '1px solid #e2e8f0',
    },
    '.cm-search': {
      padding: '6px 8px',
      fontSize: '12px',
      display: 'flex',
      flexWrap: 'wrap',
      alignItems: 'center',
      gap: '5px',
    },
    '.cm-search input.cm-textfield': {
      backgroundColor: '#ffffff',
      color: '#0f172a',
      border: '1px solid #cbd5e1',
      borderRadius: '5px',
      padding: '3px 7px',
      fontSize: '12px',
      outline: 'none',
    },
    '.cm-search input.cm-textfield:focus': {
      borderColor: 'var(--accent, #2563eb)',
    },
    '.cm-search button.cm-button': {
      backgroundImage: 'none',
      backgroundColor: '#ffffff',
      color: '#334155',
      border: '1px solid #cbd5e1',
      borderRadius: '5px',
      padding: '2px 8px',
      fontSize: '11.5px',
      cursor: 'pointer',
    },
    '.cm-search button.cm-button:hover': {
      backgroundColor: '#f1f5f9',
      borderColor: '#94a3b8',
    },
    '.cm-search label': {
      fontSize: '11px',
      color: '#64748b',
      display: 'inline-flex',
      alignItems: 'center',
      gap: '3px',
    },
    '.cm-lintRange-error': {
      backgroundImage: 'none',
      textDecoration: 'underline wavy #dc2626',
      textUnderlineOffset: '2px',
    },
    '.cm-lintRange-warning': {
      backgroundImage: 'none',
      textDecoration: 'underline wavy #d97706',
      textUnderlineOffset: '2px',
    },
    '.cm-diagnostic': {
      padding: '6px 10px',
      fontSize: '12px',
      lineHeight: '1.45',
      whiteSpace: 'pre-wrap',
    },
    '.cm-diagnostic-error': {
      borderLeft: '3px solid #dc2626',
    },
    '.cm-diagnostic-warning': {
      borderLeft: '3px solid #d97706',
    },
    '.cm-gutter-lint': {
      width: '14px',
    },
  },
  { dark: false }
);

function buildFontSizeTheme(px: number) {
  return EditorView.theme({
    '&': { fontSize: `${px}px` },
  });
}

// ============================================================
// 9. Public Wrapper Class: RapidCodeEditor
// ============================================================
export interface RapidEditorOptions {
  parent: HTMLElement;
  initialDoc?: string;
  isDark?: boolean;
  fontSize?: number;
  onRunShortcut?: () => void;
  onCursorChange?: (line: number, col: number, selectedChars: number) => void;
  onLiveDiagnosticCount?: (errors: number, warnings: number) => void;
  onLineDoubleClick?: (line: number, lineText: string) => boolean | void;
}

export class RapidCodeEditor {
  private view: EditorView;
  private wrapCompartment = new Compartment();
  private themeCompartment = new Compartment();
  private fontCompartment = new Compartment();
  private wordWrapEnabled = false;
  private simDiagnostics: Diagnostic[] = [];

  constructor(opts: RapidEditorOptions) {
    const liveLinter = linter(
      (view) => {
        const code = view.state.doc.toString();
        const ast = parseRapid(code);
        const interpreted = interpretRapid(ast, getBuiltinEnv());
        const combined = [...interpreted.diagnostics];

        // Keep any runtime/kinematics/collision diagnostics from the latest simulation
        // that aren't already duplicated by syntax/semantic checks
        for (const sd of this.simDiagnostics) {
          if (sd.category !== 'syntax' && sd.category !== 'semantic') {
            combined.push(sd);
          }
        }

        const errCount = combined.filter((d) => d.severity === 'error').length;
        const warnCount = combined.filter((d) => d.severity === 'warning').length;
        opts.onLiveDiagnosticCount?.(errCount, warnCount);
        return mapToCMDiagnostics(view.state, combined);
      },
      { delay: 320 }
    );

    const state = EditorState.create({
      doc: opts.initialDoc ?? '',
      extensions: [
        lineNumbers(),
        highlightActiveLineGutter(),
        highlightSpecialChars(),
        history(),
        foldGutter({ openText: '▾', closedText: '▸' }),
        drawSelection(),
        dropCursor(),
        EditorState.allowMultipleSelections.of(true),
        indentOnInput(),
        bracketMatching(),
        closeBrackets(),
        autocompletion({
          override: [rapidCompletionSource],
          activateOnTyping: true,
          maxRenderedOptions: 14,
        }),
        rectangularSelection(),
        crosshairCursor(),
        highlightActiveLine(),
        highlightSelectionMatches(),
        search({ top: true }),
        EditorState.phrases.of({
          Find: '查找内容...',
          Replace: '替换为...',
          next: '下一个',
          previous: '上一个',
          all: '全选',
          'match case': '区分大小写',
          regexp: '正则',
          'by word': '全字匹配',
          replace: '替换',
          'replace all': '全部替换',
          close: '关闭',
          'Go to line': '跳转到行',
          go: '跳转',
        }),
        rapidLanguage,
        rapidFoldService,
        rapidHoverTooltip,
        activeExecLineField,
        liveLinter,
        lintGutter(),
        this.wrapCompartment.of([]),
        this.themeCompartment.of(
          opts.isDark
            ? [vscodeDarkTheme, syntaxHighlighting(vscodeRapidHighlight)]
            : [vscodeLightTheme, syntaxHighlighting(vscodeLightRapidHighlight)]
        ),
        this.fontCompartment.of(buildFontSizeTheme(opts.fontSize ?? 12.5)),
        keymap.of([
          {
            key: 'Mod-Enter',
            run: () => {
              opts.onRunShortcut?.();
              return true;
            },
          },
          {
            key: 'Mod-/',
            run: toggleRapidComment,
          },
          {
            key: 'Shift-Alt-f',
            run: () => {
              this.formatCode();
              return true;
            },
          },
          ...closeBracketsKeymap,
          ...completionKeymap,
          ...searchKeymap,
          ...historyKeymap,
          ...foldKeymap,
          indentWithTab,
          ...defaultKeymap,
        ]),
        EditorView.domEventHandlers({
          dblclick: (event, view) => {
            if (!opts.onLineDoubleClick) return false;
            const pos = view.posAtCoords({ x: event.clientX, y: event.clientY });
            if (pos === null) return false;
            const line = view.state.doc.lineAt(pos);
            const handled = opts.onLineDoubleClick(line.number, line.text);
            if (handled) {
              event.preventDefault();
              return true;
            }
            return false;
          },
        }),
        EditorView.updateListener.of((update) => {
          if (update.docChanged) {
            // Clear stale runtime diagnostics once user edits code
            this.simDiagnostics = [];
          }
          if (update.selectionSet || update.docChanged) {
            const sel = update.state.selection.main;
            const line = update.state.doc.lineAt(sel.head);
            const col = sel.head - line.from + 1;
            const selectedChars = Math.abs(sel.to - sel.from);
            opts.onCursorChange?.(line.number, col, selectedChars);
          }
        }),
      ],
    });

    this.view = new EditorView({
      state,
      parent: opts.parent,
    });
  }

  public getValue(): string {
    return this.view.state.doc.toString();
  }

  public setValue(code: string): void {
    this.simDiagnostics = [];
    this.view.dispatch({
      changes: { from: 0, to: this.view.state.doc.length, insert: code },
      effects: setActiveExecLineEffect.of(null),
    });
  }

  public insertSnippet(snippet: string, isTargetDecl = false): void {
    const val = this.getValue();
    if (isTargetDecl) {
      const procIdx = val.search(/\bPROC\s+main\b/i);
      if (procIdx >= 0) {
        const insertText = snippet + '\n\n  ';
        this.view.dispatch({
          changes: { from: procIdx, to: procIdx, insert: insertText },
          selection: EditorSelection.cursor(procIdx + snippet.length),
          scrollIntoView: true,
        });
      } else {
        const pos = val.length;
        this.view.dispatch({
          changes: { from: pos, to: pos, insert: '\n' + snippet + '\n' },
          scrollIntoView: true,
        });
      }
    } else {
      const sel = this.view.state.selection.main;
      const insertText = '\n' + snippet + '\n';
      this.view.dispatch({
        changes: { from: sel.from, to: sel.to, insert: insertText },
        selection: EditorSelection.cursor(sel.from + insertText.length),
        scrollIntoView: true,
      });
    }
    this.view.focus();
  }

  public setActiveExecLine(
    line?: number,
    opts?: { scroll?: boolean; selectLine?: boolean }
  ): void {
    if (!line || line < 1 || line > this.view.state.doc.lines) {
      this.view.dispatch({
        effects: setActiveExecLineEffect.of(null),
      });
      return;
    }
    const lineObj = this.view.state.doc.line(line);
    const effects = [setActiveExecLineEffect.of(line)];
    if (opts?.scroll) {
      effects.push(EditorView.scrollIntoView(lineObj.from, { y: 'nearest' }) as unknown as typeof effects[0]);
    }
    if (opts?.selectLine) {
      this.view.dispatch({
        selection: EditorSelection.range(lineObj.from, lineObj.to),
        effects,
      });
    } else {
      this.view.dispatch({ effects });
    }
  }

  public getLineText(lineNum: number): string | null {
    if (lineNum < 1 || lineNum > this.view.state.doc.lines) return null;
    return this.view.state.doc.line(lineNum).text;
  }

  public findDeclarationLine(varName: string): { lineNum: number; kind: 'robtarget' | 'jointtarget'; text: string } | null {
    const escaped = varName.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
    const re = new RegExp(`^\\s*(?:CONST|VAR|PERS)\\s+(robtarget|jointtarget)\\s+${escaped}\\b`, 'i');
    for (let i = 1; i <= this.view.state.doc.lines; i++) {
      const text = this.view.state.doc.line(i).text;
      const m = re.exec(text);
      if (m) {
        return {
          lineNum: i,
          kind: m[1].toLowerCase() as 'robtarget' | 'jointtarget',
          text,
        };
      }
    }
    return null;
  }

  public replaceLine(lineNum: number, newText: string): void {
    if (lineNum < 1 || lineNum > this.view.state.doc.lines) return;
    const line = this.view.state.doc.line(lineNum);
    this.view.dispatch({
      changes: { from: line.from, to: line.to, insert: newText },
      selection: EditorSelection.cursor(line.from + newText.length),
      effects: [setActiveExecLineEffect.of(lineNum), EditorView.scrollIntoView(line.from, { y: 'center' })],
    });
    this.view.focus();
  }

  public setSimDiagnostics(diags: Diagnostic[]): void {
    this.simDiagnostics = diags;
    const cmDiags = mapToCMDiagnostics(this.view.state, diags);
    this.view.dispatch(setDiagnostics(this.view.state, cmDiags));
  }

  public focusLine(lineNum: number, col?: number): void {
    const clamped = Math.max(1, Math.min(this.view.state.doc.lines, lineNum));
    const line = this.view.state.doc.line(clamped);
    const start = col && col > 0 ? Math.min(line.from + col - 1, line.to) : line.from;
    this.view.dispatch({
      selection: EditorSelection.range(start, line.to),
      effects: EditorView.scrollIntoView(line.from, { y: 'center' }),
    });
    this.view.focus();
  }

  public formatCode(): void {
    const formatted = formatRapidCode(this.getValue());
    if (formatted !== this.getValue()) {
      this.view.dispatch({
        changes: { from: 0, to: this.view.state.doc.length, insert: formatted },
      });
    }
    this.view.focus();
  }

  public openFind(): void {
    openSearchPanel(this.view);
    this.view.focus();
  }

  public toggleWordWrap(): boolean {
    this.wordWrapEnabled = !this.wordWrapEnabled;
    this.view.dispatch({
      effects: this.wrapCompartment.reconfigure(this.wordWrapEnabled ? EditorView.lineWrapping : []),
    });
    return this.wordWrapEnabled;
  }

  public setTheme(isDark: boolean): void {
    this.view.dispatch({
      effects: this.themeCompartment.reconfigure(
        isDark
          ? [vscodeDarkTheme, syntaxHighlighting(vscodeRapidHighlight)]
          : [vscodeLightTheme, syntaxHighlighting(vscodeLightRapidHighlight)]
      ),
    });
  }

  public setFontSize(px: number): void {
    this.view.dispatch({
      effects: this.fontCompartment.reconfigure(buildFontSizeTheme(px)),
    });
  }

  public focus(): void {
    this.view.focus();
  }

  public destroy(): void {
    this.view.destroy();
  }
}
