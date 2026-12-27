import type { Diagnostic } from './types';

export interface RapidExpr {
  kind: 'number' | 'string' | 'bool' | 'ident' | 'array' | 'binary' | 'unary' | 'call';
  line: number;
  value?: number | string | boolean;
  name?: string;
  elements?: RapidExpr[];
  op?: string;
  left?: RapidExpr;
  right?: RapidExpr;
  args?: RapidExpr[];
  namedArgs?: Record<string, RapidExpr>;
}

export interface RapidDecl {
  kind: 'decl';
  line: number;
  storage: 'CONST' | 'VAR' | 'PERS';
  dataType: string; // robtarget, jointtarget, tooldata, wobjdata, num, bool, string, speeddata, zonedata
  name: string;
  init?: RapidExpr;
}

export type RapidStmt =
  | { kind: 'assign'; line: number; target: string; expr: RapidExpr }
  | { kind: 'call_stmt'; line: number; name: string; args: RapidExpr[]; namedArgs: Record<string, RapidExpr> }
  | { kind: 'for'; line: number; varName: string; from: RapidExpr; to: RapidExpr; step?: RapidExpr; body: RapidStmt[] }
  | { kind: 'while'; line: number; cond: RapidExpr; body: RapidStmt[] }
  | {
      kind: 'if';
      line: number;
      branches: Array<{ cond: RapidExpr; body: RapidStmt[]; line: number }>;
      elseBody?: RapidStmt[];
    }
  | { kind: 'return'; line: number };

export interface RapidProc {
  name: string;
  line: number;
  endLine: number;
  decls: RapidDecl[];
  body: RapidStmt[];
}

export interface RapidProgram {
  moduleName: string;
  decls: RapidDecl[];
  procs: Map<string, RapidProc>;
  diagnostics: Diagnostic[];
}

interface Token {
  type:
    | 'IDENT'
    | 'NUMBER'
    | 'STRING'
    | 'LBRACK'
    | 'RBRACK'
    | 'LPAREN'
    | 'RPAREN'
    | 'COMMA'
    | 'SEMI'
    | 'ASSIGN'
    | 'BACKSLASH'
    | 'OP'
    | 'EOF';
  value: string;
  line: number;
  col: number;
}

const KNOWN_INSTRUCTIONS = [
  'MoveJ',
  'MoveL',
  'MoveC',
  'MoveAbsJ',
  'Set',
  'Reset',
  'SetDO',
  'PulseDO',
  'WaitTime',
  'WaitDI',
  'TPWrite',
  'Stop',
  'Incr',
  'Decr',
  'Add',
  'AccSet',
  'VelSet',
  'ConfL',
  'ConfJ',
];

function levenshtein(a: string, b: string): number {
  const la = a.toLowerCase();
  const lb = b.toLowerCase();
  const dp: number[][] = Array.from({ length: la.length + 1 }, () => Array(lb.length + 1).fill(0));
  for (let i = 0; i <= la.length; i++) dp[i][0] = i;
  for (let j = 0; j <= lb.length; j++) dp[0][j] = j;
  for (let i = 1; i <= la.length; i++) {
    for (let j = 1; j <= lb.length; j++) {
      dp[i][j] = Math.min(
        dp[i - 1][j] + 1,
        dp[i][j - 1] + 1,
        dp[i - 1][j - 1] + (la[i - 1] === lb[j - 1] ? 0 : 1)
      );
    }
  }
  return dp[la.length][lb.length];
}

export function findClosestName(name: string, candidates: string[]): string | null {
  let best: string | null = null;
  let bestDist = Infinity;
  for (const c of candidates) {
    const d = levenshtein(name, c);
    if (d < bestDist && d <= Math.max(2, Math.floor(c.length * 0.4))) {
      bestDist = d;
      best = c;
    }
  }
  return best;
}

function tokenizeLine(rawLine: string, lineNum: number, diagnostics: Diagnostic[]): Token[] {
  const tokens: Token[] = [];
  let i = 0;
  const n = rawLine.length;

  while (i < n) {
    const ch = rawLine[i];
    if (ch === ' ' || ch === '\t' || ch === '\r') {
      i++;
      continue;
    }
    // RAPID comment starts with !
    if (ch === '!') {
      break;
    }
    // Also tolerate // comments as a common beginner mistake -> emit warning and skip
    if (ch === '/' && rawLine[i + 1] === '/') {
      diagnostics.push({
        id: `warn-comment-${lineNum}`,
        line: lineNum,
        column: i + 1,
        severity: 'warning',
        category: 'syntax',
        code: '40010',
        message: 'ABB RAPID 的注释符号是叹号 "!"，而不是 "//"',
        hint: '建议将 "//" 修改为 "!" 以符合 ABB 控制器真实语法',
      });
      break;
    }
    // String literal
    if (ch === '"') {
      const start = i;
      i++;
      let val = '';
      while (i < n && rawLine[i] !== '"') {
        val += rawLine[i++];
      }
      if (i >= n) {
        diagnostics.push({
          id: `err-str-${lineNum}-${start}`,
          line: lineNum,
          column: start + 1,
          severity: 'error',
          category: 'syntax',
          code: '40001',
          message: '字符串缺少右引号 "',
        });
      } else {
        i++;
      }
      tokens.push({ type: 'STRING', value: val, line: lineNum, col: start + 1 });
      continue;
    }
    // Numbers (including scientific notation like 9E+09)
    if (/[0-9]/.test(ch) || (ch === '.' && /[0-9]/.test(rawLine[i + 1] || ''))) {
      const start = i;
      while (i < n && /[0-9.]/.test(rawLine[i])) i++;
      if ((rawLine[i] === 'e' || rawLine[i] === 'E') && /[0-9+-]/.test(rawLine[i + 1] || '')) {
        i++;
        if (rawLine[i] === '+' || rawLine[i] === '-') i++;
        while (i < n && /[0-9]/.test(rawLine[i])) i++;
      }
      tokens.push({ type: 'NUMBER', value: rawLine.slice(start, i), line: lineNum, col: start + 1 });
      continue;
    }
    // Identifiers
    if (/[A-Za-z_\u4e00-\u9fa5]/.test(ch)) {
      const start = i;
      while (i < n && /[A-Za-z0-9_\u4e00-\u9fa5]/.test(rawLine[i])) i++;
      tokens.push({ type: 'IDENT', value: rawLine.slice(start, i), line: lineNum, col: start + 1 });
      continue;
    }
    // Two-char operators
    const two = rawLine.slice(i, i + 2);
    if (two === ':=') {
      tokens.push({ type: 'ASSIGN', value: ':=', line: lineNum, col: i + 1 });
      i += 2;
      continue;
    }
    if (two === '<>' || two === '<=' || two === '>=') {
      tokens.push({ type: 'OP', value: two, line: lineNum, col: i + 1 });
      i += 2;
      continue;
    }
    // Single-char punctuation
    const col = i + 1;
    if (ch === '[') tokens.push({ type: 'LBRACK', value: ch, line: lineNum, col });
    else if (ch === ']') tokens.push({ type: 'RBRACK', value: ch, line: lineNum, col });
    else if (ch === '(') tokens.push({ type: 'LPAREN', value: ch, line: lineNum, col });
    else if (ch === ')') tokens.push({ type: 'RPAREN', value: ch, line: lineNum, col });
    else if (ch === ',') tokens.push({ type: 'COMMA', value: ch, line: lineNum, col });
    else if (ch === ';') tokens.push({ type: 'SEMI', value: ch, line: lineNum, col });
    else if (ch === '\\') tokens.push({ type: 'BACKSLASH', value: ch, line: lineNum, col });
    else if ('+-*/=<>'.includes(ch)) tokens.push({ type: 'OP', value: ch, line: lineNum, col });
    else {
      diagnostics.push({
        id: `err-char-${lineNum}-${col}`,
        line: lineNum,
        column: col,
        severity: 'error',
        category: 'syntax',
        code: '40001',
        message: `无法识别的字符 "${ch}"（请检查是否误用了中文标点如；，（））`,
        hint: 'RAPID 代码中所有分号、逗号、括号必须为英文半角符号',
      });
    }
    i++;
  }
  return tokens;
}

class ExprParser {
  private pos = 0;
  constructor(
    private tokens: Token[],
    private line: number,
    private diagnostics: Diagnostic[]
  ) {}

  peek(offset = 0): Token {
    return this.tokens[this.pos + offset] || { type: 'EOF', value: '', line: this.line, col: 1 };
  }

  consume(): Token {
    return this.tokens[this.pos++] || { type: 'EOF', value: '', line: this.line, col: 1 };
  }

  hasMore(): boolean {
    return this.pos < this.tokens.length;
  }

  parseExpr(): RapidExpr {
    return this.parseOr();
  }

  private parseOr(): RapidExpr {
    let left = this.parseAnd();
    while (this.peek().type === 'IDENT' && this.peek().value.toUpperCase() === 'OR') {
      const op = this.consume().value.toUpperCase();
      const right = this.parseAnd();
      left = { kind: 'binary', line: this.line, op, left, right };
    }
    return left;
  }

  private parseAnd(): RapidExpr {
    let left = this.parseCompare();
    while (this.peek().type === 'IDENT' && this.peek().value.toUpperCase() === 'AND') {
      const op = this.consume().value.toUpperCase();
      const right = this.parseCompare();
      left = { kind: 'binary', line: this.line, op, left, right };
    }
    return left;
  }

  private parseCompare(): RapidExpr {
    let left = this.parseAddSub();
    while (this.peek().type === 'OP' && ['=', '<>', '<', '>', '<=', '>='].includes(this.peek().value)) {
      const op = this.consume().value;
      const right = this.parseAddSub();
      left = { kind: 'binary', line: this.line, op, left, right };
    }
    return left;
  }

  private parseAddSub(): RapidExpr {
    let left = this.parseMulDiv();
    while (this.peek().type === 'OP' && (this.peek().value === '+' || this.peek().value === '-')) {
      const op = this.consume().value;
      const right = this.parseMulDiv();
      left = { kind: 'binary', line: this.line, op, left, right };
    }
    return left;
  }

  private parseMulDiv(): RapidExpr {
    let left = this.parseUnary();
    while (
      (this.peek().type === 'OP' && (this.peek().value === '*' || this.peek().value === '/')) ||
      (this.peek().type === 'IDENT' && ['DIV', 'MOD'].includes(this.peek().value.toUpperCase()))
    ) {
      const op = this.consume().value.toUpperCase();
      const right = this.parseUnary();
      left = { kind: 'binary', line: this.line, op, left, right };
    }
    return left;
  }

  private parseUnary(): RapidExpr {
    if (this.peek().type === 'OP' && (this.peek().value === '-' || this.peek().value === '+')) {
      const op = this.consume().value;
      const right = this.parseUnary();
      return { kind: 'unary', line: this.line, op, right };
    }
    if (this.peek().type === 'IDENT' && this.peek().value.toUpperCase() === 'NOT') {
      this.consume();
      const right = this.parseUnary();
      return { kind: 'unary', line: this.line, op: 'NOT', right };
    }
    return this.parsePrimary();
  }

  private parsePrimary(): RapidExpr {
    const tok = this.peek();
    if (tok.type === 'NUMBER') {
      this.consume();
      return { kind: 'number', line: this.line, value: parseFloat(tok.value) };
    }
    if (tok.type === 'STRING') {
      this.consume();
      return { kind: 'string', line: this.line, value: tok.value };
    }
    if (tok.type === 'LBRACK') {
      this.consume();
      const elements: RapidExpr[] = [];
      while (this.hasMore() && this.peek().type !== 'RBRACK') {
        elements.push(this.parseExpr());
        if (this.peek().type === 'COMMA') this.consume();
        else break;
      }
      if (this.peek().type === 'RBRACK') {
        this.consume();
      } else {
        this.diagnostics.push({
          id: `err-rbrack-${this.line}-${tok.col}`,
          line: this.line,
          column: tok.col,
          severity: 'error',
          category: 'syntax',
          code: '40001',
          message: '数组/点位定义缺少闭合右方括号 "]"',
        });
      }
      return { kind: 'array', line: this.line, elements };
    }
    if (tok.type === 'LPAREN') {
      this.consume();
      const expr = this.parseExpr();
      if (this.peek().type === 'RPAREN') {
        this.consume();
      } else {
        this.diagnostics.push({
          id: `err-rparen-${this.line}-${tok.col}`,
          line: this.line,
          column: tok.col,
          severity: 'error',
          category: 'syntax',
          code: '40001',
          message: '表达式缺少闭合右括号 ")"',
        });
      }
      return expr;
    }
    if (tok.type === 'IDENT') {
      this.consume();
      const upper = tok.value.toUpperCase();
      if (upper === 'TRUE') return { kind: 'bool', line: this.line, value: true };
      if (upper === 'FALSE') return { kind: 'bool', line: this.line, value: false };
      // Function call like Offs(p1, 0, 0, 50)
      if (this.peek().type === 'LPAREN') {
        this.consume();
        const args: RapidExpr[] = [];
        const namedArgs: Record<string, RapidExpr> = {};
        while (this.hasMore() && this.peek().type !== 'RPAREN') {
          if (this.peek().type === 'BACKSLASH') {
            this.consume();
            const argName = this.consume().value;
            if (this.peek().type === 'ASSIGN') this.consume();
            namedArgs[argName.toLowerCase()] = this.parseExpr();
          } else {
            args.push(this.parseExpr());
          }
          if (this.peek().type === 'COMMA') this.consume();
          else if (this.peek().type === 'BACKSLASH') continue;
          else break;
        }
        if (this.peek().type === 'RPAREN') {
          this.consume();
        } else {
          this.diagnostics.push({
            id: `err-call-rparen-${this.line}-${tok.col}`,
            line: this.line,
            column: tok.col,
            severity: 'error',
            category: 'syntax',
            code: '40001',
            message: `函数调用 ${tok.value}(...) 缺少右括号 ")"`,
          });
        }
        return { kind: 'call', line: this.line, name: tok.value, args, namedArgs };
      }
      return { kind: 'ident', line: this.line, name: tok.value };
    }
    this.consume();
    this.diagnostics.push({
      id: `err-unexpected-${this.line}-${tok.col}`,
      line: this.line,
      column: tok.col,
      severity: 'error',
      category: 'syntax',
      code: '40001',
      message: `意外的语法符号 "${tok.value || '行尾'}"`,
    });
    return { kind: 'number', line: this.line, value: 0 };
  }
}

interface LogicalLine {
  line: number;
  tokens: Token[];
  raw: string;
}

export function parseRapid(source: string): RapidProgram {
  const diagnostics: Diagnostic[] = [];
  const rawLines = source.split('\n');
  const logicalLines: LogicalLine[] = [];

  for (let i = 0; i < rawLines.length; i++) {
    const tokens = tokenizeLine(rawLines[i], i + 1, diagnostics);
    if (tokens.length > 0) {
      logicalLines.push({ line: i + 1, tokens, raw: rawLines[i] });
    }
  }

  let moduleName = 'MainModule';
  let inModule = false;
  let hasModule = false;
  const topDecls: RapidDecl[] = [];
  const procs = new Map<string, RapidProc>();

  let idx = 0;

  function parseDecl(ll: LogicalLine): RapidDecl | null {
    const toks = ll.tokens;
    const storage = toks[0].value.toUpperCase() as 'CONST' | 'VAR' | 'PERS';
    if (toks.length < 3) {
      diagnostics.push({
        id: `err-decl-${ll.line}`,
        line: ll.line,
        severity: 'error',
        category: 'syntax',
        code: '40001',
        message: `${storage} 变量声明不完整，格式应为：${storage} 类型 名称 := 初始值;`,
      });
      return null;
    }
    const dataType = toks[1].value.toLowerCase();
    const name = toks[2].value;

    // Check trailing semicolon
    const last = toks[toks.length - 1];
    let endIdx = toks.length;
    if (last.type === 'SEMI') {
      endIdx = toks.length - 1;
    } else {
      diagnostics.push({
        id: `err-decl-semi-${ll.line}`,
        line: ll.line,
        severity: 'error',
        category: 'syntax',
        code: '40001',
        message: `第 ${ll.line} 行变量声明 "${name}" 末尾缺少分号 ";"`,
        hint: '在 ABB RAPID 中，每条声明和指令语句末尾都必须以英文分号 ";" 结束',
      });
    }

    let init: RapidExpr | undefined;
    if (endIdx > 3) {
      if (toks[3].type === 'ASSIGN') {
        const ep = new ExprParser(toks.slice(4, endIdx), ll.line, diagnostics);
        init = ep.parseExpr();
      } else if (toks[3].type === 'OP' && toks[3].value === '=') {
        diagnostics.push({
          id: `err-decl-assign-${ll.line}`,
          line: ll.line,
          column: toks[3].col,
          severity: 'error',
          category: 'syntax',
          code: '40001',
          message: `第 ${ll.line} 行赋值符号错误：RAPID 中赋值应使用 ":=" 而不是 "="`,
          hint: `请将 "${name} = ..." 改为 "${name} := ..."`,
        });
        const ep = new ExprParser(toks.slice(4, endIdx), ll.line, diagnostics);
        init = ep.parseExpr();
      }
    }
    return { kind: 'decl', line: ll.line, storage, dataType, name, init };
  }

  function parseBlock(stopKeywords: string[]): { stmts: RapidStmt[]; decls: RapidDecl[]; stopWord: string | null } {
    const stmts: RapidStmt[] = [];
    const decls: RapidDecl[] = [];

    while (idx < logicalLines.length) {
      const ll = logicalLines[idx];
      const first = ll.tokens[0];
      const upper = first.type === 'IDENT' ? first.value.toUpperCase() : '';

      if (stopKeywords.includes(upper)) {
        return { stmts, decls, stopWord: upper };
      }

      if (upper === 'CONST' || upper === 'VAR' || upper === 'PERS') {
        idx++;
        const d = parseDecl(ll);
        if (d) decls.push(d);
        continue;
      }

      if (upper === 'FOR') {
        idx++;
        // FOR i FROM 1 TO 4 [STEP 1] DO
        const toks = ll.tokens;
        const varName = toks[1]?.value || 'i';
        const fromIdx = toks.findIndex((t) => t.type === 'IDENT' && t.value.toUpperCase() === 'FROM');
        const toIdx = toks.findIndex((t) => t.type === 'IDENT' && t.value.toUpperCase() === 'TO');
        const stepIdx = toks.findIndex((t) => t.type === 'IDENT' && t.value.toUpperCase() === 'STEP');
        const doIdx = toks.findIndex((t) => t.type === 'IDENT' && t.value.toUpperCase() === 'DO');

        if (fromIdx < 0 || toIdx < 0 || doIdx < 0) {
          diagnostics.push({
            id: `err-for-${ll.line}`,
            line: ll.line,
            severity: 'error',
            category: 'syntax',
            code: '40001',
            message: 'FOR 循环语法错误，正确格式：FOR i FROM 1 TO 4 DO',
          });
        }

        const fromToks = fromIdx >= 0 && toIdx > fromIdx ? toks.slice(fromIdx + 1, toIdx) : [];
        const toEnd = stepIdx > toIdx ? stepIdx : doIdx > toIdx ? doIdx : toks.length;
        const toToks = toIdx >= 0 ? toks.slice(toIdx + 1, toEnd) : [];
        const stepToks = stepIdx > 0 && doIdx > stepIdx ? toks.slice(stepIdx + 1, doIdx) : [];

        const fromExpr = fromToks.length
          ? new ExprParser(fromToks, ll.line, diagnostics).parseExpr()
          : ({ kind: 'number', line: ll.line, value: 1 } as RapidExpr);
        const toExpr = toToks.length
          ? new ExprParser(toToks, ll.line, diagnostics).parseExpr()
          : ({ kind: 'number', line: ll.line, value: 1 } as RapidExpr);
        const stepExpr = stepToks.length
          ? new ExprParser(stepToks, ll.line, diagnostics).parseExpr()
          : undefined;

        const inner = parseBlock(['ENDFOR', 'ENDPROC', 'ENDMODULE']);
        if (inner.stopWord === 'ENDFOR') {
          idx++;
        } else {
          diagnostics.push({
            id: `err-endfor-${ll.line}`,
            line: ll.line,
            severity: 'error',
            category: 'syntax',
            code: '40005',
            message: `第 ${ll.line} 行的 FOR 循环缺少配对的 ENDFOR`,
          });
        }
        stmts.push({ kind: 'for', line: ll.line, varName, from: fromExpr, to: toExpr, step: stepExpr, body: inner.stmts });
        continue;
      }

      if (upper === 'WHILE') {
        idx++;
        const toks = ll.tokens;
        const doIdx = toks.findIndex((t) => t.type === 'IDENT' && t.value.toUpperCase() === 'DO');
        if (doIdx < 0) {
          diagnostics.push({
            id: `err-while-${ll.line}`,
            line: ll.line,
            severity: 'error',
            category: 'syntax',
            code: '40001',
            message: 'WHILE 循环缺少关键字 DO，格式应为：WHILE 条件 DO',
          });
        }
        const condToks = toks.slice(1, doIdx > 0 ? doIdx : toks.length);
        const cond = condToks.length
          ? new ExprParser(condToks, ll.line, diagnostics).parseExpr()
          : ({ kind: 'bool', line: ll.line, value: false } as RapidExpr);
        const inner = parseBlock(['ENDWHILE', 'ENDPROC', 'ENDMODULE']);
        if (inner.stopWord === 'ENDWHILE') {
          idx++;
        } else {
          diagnostics.push({
            id: `err-endwhile-${ll.line}`,
            line: ll.line,
            severity: 'error',
            category: 'syntax',
            code: '40005',
            message: `第 ${ll.line} 行的 WHILE 循环缺少配对的 ENDWHILE`,
          });
        }
        stmts.push({ kind: 'while', line: ll.line, cond, body: inner.stmts });
        continue;
      }

      if (upper === 'IF') {
        const ifLine = ll.line;
        idx++;
        const branches: Array<{ cond: RapidExpr; body: RapidStmt[]; line: number }> = [];
        let elseBody: RapidStmt[] | undefined;

        const parseIfCond = (lineObj: LogicalLine) => {
          const thenIdx = lineObj.tokens.findIndex((t) => t.type === 'IDENT' && t.value.toUpperCase() === 'THEN');
          if (thenIdx < 0) {
            diagnostics.push({
              id: `err-if-then-${lineObj.line}`,
              line: lineObj.line,
              severity: 'error',
              category: 'syntax',
              code: '40001',
              message: 'IF / ELSEIF 语句缺少 THEN 关键字',
            });
          }
          const cToks = lineObj.tokens.slice(1, thenIdx > 0 ? thenIdx : lineObj.tokens.length);
          return cToks.length
            ? new ExprParser(cToks, lineObj.line, diagnostics).parseExpr()
            : ({ kind: 'bool', line: lineObj.line, value: false } as RapidExpr);
        };

        let curCond = parseIfCond(ll);
        let curLine = ifLine;
        while (true) {
          const inner = parseBlock(['ELSEIF', 'ELSE', 'ENDIF', 'ENDPROC', 'ENDMODULE']);
          branches.push({ cond: curCond, body: inner.stmts, line: curLine });
          if (inner.stopWord === 'ELSEIF') {
            const elifLine = logicalLines[idx++];
            curCond = parseIfCond(elifLine);
            curLine = elifLine.line;
          } else if (inner.stopWord === 'ELSE') {
            idx++;
            const elseInner = parseBlock(['ENDIF', 'ENDPROC', 'ENDMODULE']);
            elseBody = elseInner.stmts;
            if (elseInner.stopWord === 'ENDIF') {
              idx++;
            } else {
              diagnostics.push({
                id: `err-endif-${ifLine}`,
                line: ifLine,
                severity: 'error',
                category: 'syntax',
                code: '40005',
                message: `第 ${ifLine} 行的 IF 语句缺少配对的 ENDIF`,
              });
            }
            break;
          } else if (inner.stopWord === 'ENDIF') {
            idx++;
            break;
          } else {
            diagnostics.push({
              id: `err-endif-${ifLine}`,
              line: ifLine,
              severity: 'error',
              category: 'syntax',
              code: '40005',
              message: `第 ${ifLine} 行的 IF 语句缺少配对的 ENDIF`,
            });
            break;
          }
        }
        stmts.push({ kind: 'if', line: ifLine, branches, elseBody });
        continue;
      }

      if (upper === 'RETURN') {
        idx++;
        stmts.push({ kind: 'return', line: ll.line });
        continue;
      }

      // Normal statement: assignment or instruction/proc call
      idx++;
      const toks = ll.tokens;
      const last = toks[toks.length - 1];
      let endIdx = toks.length;
      if (last.type === 'SEMI') {
        endIdx = toks.length - 1;
      } else {
        diagnostics.push({
          id: `err-semi-${ll.line}`,
          line: ll.line,
          column: last.col + last.value.length,
          severity: 'error',
          category: 'syntax',
          code: '40001',
          message: `第 ${ll.line} 行语句末尾缺少分号 ";"`,
          hint: 'ABB RAPID 每条运动指令、I/O 指令或赋值语句末尾都需要英文分号 ";"',
        });
      }

      // Assignment: x := expr
      if (endIdx >= 3 && toks[0].type === 'IDENT' && toks[1].type === 'ASSIGN') {
        const ep = new ExprParser(toks.slice(2, endIdx), ll.line, diagnostics);
        stmts.push({ kind: 'assign', line: ll.line, target: toks[0].value, expr: ep.parseExpr() });
        continue;
      }
      // Beginner mistake: x = expr
      if (endIdx >= 3 && toks[0].type === 'IDENT' && toks[1].type === 'OP' && toks[1].value === '=') {
        diagnostics.push({
          id: `err-assign-op-${ll.line}`,
          line: ll.line,
          column: toks[1].col,
          severity: 'error',
          category: 'syntax',
          code: '40001',
          message: `第 ${ll.line} 行赋值必须使用 ":=" 而不是 "="`,
          hint: `请将 "${toks[0].value} = ..." 改为 "${toks[0].value} := ..."`,
        });
        const ep = new ExprParser(toks.slice(2, endIdx), ll.line, diagnostics);
        stmts.push({ kind: 'assign', line: ll.line, target: toks[0].value, expr: ep.parseExpr() });
        continue;
      }

      // Instruction or procedure call: Name arg1, arg2\WObj:=wobj0;
      if (toks[0].type === 'IDENT') {
        const name = toks[0].value;
        const argToks = toks.slice(1, endIdx);
        const args: RapidExpr[] = [];
        const namedArgs: Record<string, RapidExpr> = {};
        if (argToks.length > 0) {
          const ep = new ExprParser(argToks, ll.line, diagnostics);
          while (ep.hasMore()) {
            if (ep.peek().type === 'BACKSLASH') {
              ep.consume();
              const optName = ep.consume().value;
              if (ep.peek().type === 'ASSIGN') {
                ep.consume();
                namedArgs[optName.toLowerCase()] = ep.parseExpr();
              } else {
                namedArgs[optName.toLowerCase()] = { kind: 'bool', line: ll.line, value: true };
              }
            } else {
              args.push(ep.parseExpr());
            }
            if (ep.peek().type === 'COMMA') ep.consume();
            else if (ep.peek().type === 'BACKSLASH') continue;
            else break;
          }
        }
        stmts.push({ kind: 'call_stmt', line: ll.line, name, args, namedArgs });
      }
    }

    return { stmts, decls, stopWord: null };
  }

  while (idx < logicalLines.length) {
    const ll = logicalLines[idx];
    const upper = ll.tokens[0].type === 'IDENT' ? ll.tokens[0].value.toUpperCase() : '';

    if (upper === 'MODULE') {
      hasModule = true;
      inModule = true;
      moduleName = ll.tokens[1]?.value || 'MainModule';
      idx++;
      continue;
    }
    if (upper === 'ENDMODULE') {
      inModule = false;
      idx++;
      continue;
    }
    if (upper === 'CONST' || upper === 'VAR' || upper === 'PERS') {
      idx++;
      const d = parseDecl(ll);
      if (d) topDecls.push(d);
      continue;
    }
    if (upper === 'PROC') {
      const startLine = ll.line;
      const procName = ll.tokens[1]?.value || 'unnamed';
      idx++;
      const inner = parseBlock(['ENDPROC', 'ENDMODULE']);
      let endLine = ll.line;
      if (inner.stopWord === 'ENDPROC') {
        endLine = logicalLines[idx].line;
        idx++;
      } else {
        diagnostics.push({
          id: `err-endproc-${startLine}`,
          line: startLine,
          severity: 'error',
          category: 'syntax',
          code: '40005',
          message: `第 ${startLine} 行的例行程序 PROC ${procName}() 缺少配对的 ENDPROC`,
        });
      }
      procs.set(procName.toLowerCase(), {
        name: procName,
        line: startLine,
        endLine,
        decls: inner.decls,
        body: inner.stmts,
      });
      continue;
    }

    // Stray top-level statement
    diagnostics.push({
      id: `err-top-${ll.line}`,
      line: ll.line,
      severity: 'error',
      category: 'syntax',
      code: '40002',
      message: `第 ${ll.line} 行出现未在 PROC 例行程序内的语句 "${ll.tokens[0].value}"`,
      hint: '运动指令与逻辑代码必须写在 PROC main() ... ENDPROC 内部',
    });
    idx++;
  }

  if (hasModule && inModule) {
    diagnostics.push({
      id: 'err-endmodule',
      line: rawLines.length,
      severity: 'error',
      category: 'syntax',
      code: '40005',
      message: `模块 MODULE ${moduleName} 缺少结尾的 ENDMODULE`,
    });
  }

  if (!procs.has('main')) {
    diagnostics.push({
      id: 'err-no-main',
      line: 1,
      severity: 'error',
      category: 'semantic',
      code: '40006',
      message: '未找到主程序入口 PROC main()',
      hint: 'ABB RAPID 程序需要包含主例行程序：PROC main() ... ENDPROC',
    });
  }

  // Static validation of unknown instructions inside procs
  const procNames = Array.from(procs.values()).map((p) => p.name);
  const allValidCalls = [...KNOWN_INSTRUCTIONS, ...procNames];
  const validCallSet = new Set(allValidCalls.map((s) => s.toLowerCase()));

  function checkCalls(stmts: RapidStmt[]) {
    for (const s of stmts) {
      if (s.kind === 'call_stmt') {
        if (!validCallSet.has(s.name.toLowerCase())) {
          const suggestion = findClosestName(s.name, allValidCalls);
          diagnostics.push({
            id: `err-unknown-cmd-${s.line}`,
            line: s.line,
            severity: 'error',
            category: 'semantic',
            code: '40002',
            message: `未识别的指令或子程序 "${s.name}"`,
            hint: suggestion
              ? `你是不是想写 "${suggestion}"？`
              : '支持常用指令：MoveJ, MoveL, MoveC, MoveAbsJ, SetDO, Set, Reset, WaitTime, TPWrite 或已定义的 PROC',
          });
        }
      } else if (s.kind === 'for' || s.kind === 'while') {
        checkCalls(s.body);
      } else if (s.kind === 'if') {
        for (const b of s.branches) checkCalls(b.body);
        if (s.elseBody) checkCalls(s.elseBody);
      }
    }
  }

  for (const proc of procs.values()) {
    checkCalls(proc.body);
  }

  return { moduleName, decls: topDecls, procs, diagnostics };
}
