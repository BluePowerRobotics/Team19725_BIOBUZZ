/**
 * 受限表达式求值器 —— CONTRACT §1.2 文法的**超集实现**。
 *
 * CONTRACT §1.2 原文：
 * ```
 * expr    := term (('+'|'-') term)*
 * term    := unary (('*'|'/'|'%') unary)*
 * unary   := '-' unary | primary
 * primary := number | ident | ident '.' ident | func '(' args ')' | '(' expr ')' | '@' ident
 * ident   := [A-Za-z_][A-Za-z0-9_]*
 * func    := min | max | abs | clamp | round | deg | rad
 * ```
 *
 * **为什么是超集**：§1.1 的 gate 示例写的是 `"guard": "shots >= 4"`，而上面这套纯算术文法
 * 根本无法解析 `>=`。契约里 `guard` 的语义是「表达式为真则跳转」，所以比较/逻辑运算在
 * 语义上是必需的。本实现按下面的优先级把它们**加在算术文法之上**（原有算术子集行为不变）：
 * ```
 * or      := and ('||' and)*
 * and     := not ('&&' not)*
 * not     := '!' not | cmp
 * cmp     := expr (('=='|'!='|'<'|'<='|'>'|'>=') expr)?
 * ```
 * 布尔用数值表示：真 = 1，假 = 0（非 0 即真）。这样 `shots >= 4`、`cycles >= 2 && x > 0`
 * 都是合法 guard，且与 Java 端「表达式结果为非 0 即成立」的判据一致。
 *
 * 说明（与 Java 端保持一致的语义）：
 * - `@prev` 表示上一节点的输出快照；`@prev.x` 取其中名为 `x` 的字段。
 * - 普通标识符（含点号链 `a.b`）从 `ctx.signals` 取。
 * - **除零 / 对零取模返回 `NaN`**（不抛错，便于 guard 求值时"静默为假"）。
 * - **未知变量 / 未知函数 / 参数个数不符 → 抛 `ExprError`**。
 *   若调用方不希望抛出，用 `tryEvalExpr`。
 *
 * 本文件对外导出：`Expr`, `ExprEvalContext`, `ExprError`, `parseExpr`,
 * `evalExpr`, `tryEvalExpr`, `validateExpr`, `evalExprSource`, `collectSignals`,
 * `emptyEvalContext`, `isValidExpr`, `toBool`, `EXPR_FUNCTIONS`。
 */

// ============================================================ 类型

/** 比较运算符 */
export type ExprCmpOp = '==' | '!=' | '<' | '<=' | '>' | '>=';

/** 逻辑运算符 */
export type ExprLogicOp = '&&' | '||';

/** 表达式 AST（纯数据，可 JSON 序列化，便于缓存 / 调试） */
export type Expr =
  | { type: 'num'; value: number }
  | { type: 'var'; name: string }
  | { type: 'prev'; name: string }
  | { type: 'unary'; op: '+' | '-' | '!'; arg: Expr }
  | { type: 'binary'; op: '+' | '-' | '*' | '/' | '%'; left: Expr; right: Expr }
  | { type: 'cmp'; op: ExprCmpOp; left: Expr; right: Expr }
  | { type: 'logic'; op: ExprLogicOp; left: Expr; right: Expr }
  | { type: 'call'; fn: ExprFunctionName; args: Expr[] };

/** 白名单函数名（与 CONTRACT §1.2 完全一致） */
export type ExprFunctionName = 'min' | 'max' | 'abs' | 'clamp' | 'round' | 'deg' | 'rad';

/** 求值上下文：信号表 + 上一节点输出快照 */
export interface ExprEvalContext {
  signals: Record<string, number>;
  prev: Record<string, number>;
}

/** 表达式错误（语法 / 未知变量 / 未知函数 / 元数不符） */
export class ExprError extends Error {
  /** 出错位置（源码字符下标），语法错误时有值 */
  readonly pos?: number;

  constructor(message: string, pos?: number) {
    super(pos === undefined ? message : `${message}（位置 ${pos}）`);
    this.name = 'ExprError';
    this.pos = pos;
  }
}

/** 函数白名单——调色板 / Inspector 列出可用函数时用 */
export const EXPR_FUNCTIONS: readonly ExprFunctionName[] = [
  'min',
  'max',
  'abs',
  'clamp',
  'round',
  'deg',
  'rad',
] as const;

/** 各函数允许的参数个数 */
const ARITY: Record<ExprFunctionName, { min: number; max: number }> = {
  min: { min: 1, max: Number.MAX_SAFE_INTEGER },
  max: { min: 1, max: Number.MAX_SAFE_INTEGER },
  abs: { min: 1, max: 1 },
  clamp: { min: 3, max: 3 },
  round: { min: 1, max: 1 },
  deg: { min: 1, max: 1 },
  rad: { min: 1, max: 1 },
};

/** 空的求值上下文 */
export function emptyEvalContext(): ExprEvalContext {
  return { signals: {}, prev: {} };
}

// ============================================================ 词法

type Token =
  | { k: 'num'; v: number; pos: number }
  | { k: 'ident'; v: string; pos: number }
  | { k: 'op'; v: '+' | '-' | '*' | '/' | '%' | '!' | '<' | '<=' | '>' | '>=' | '==' | '!=' | '&&' | '||'; pos: number }
  | { k: 'punc'; v: '(' | ')' | ',' | '.' | '@'; pos: number };

const IDENT_START = /[A-Za-z_]/;
const IDENT_PART = /[A-Za-z0-9_]/;
const DIGIT = /[0-9]/;

function isWhitespace(ch: string): boolean {
  return ch === ' ' || ch === '\t' || ch === '\n' || ch === '\r';
}

function tokenize(src: string): Token[] {
  const out: Token[] = [];
  let i = 0;
  const n = src.length;

  while (i < n) {
    const ch = src[i];
    if (isWhitespace(ch)) {
      i += 1;
      continue;
    }

    // 数字：123 / 123.5 / .5 / 1e-3
    if (DIGIT.test(ch) || (ch === '.' && i + 1 < n && DIGIT.test(src[i + 1]))) {
      const start = i;
      while (i < n && DIGIT.test(src[i])) i += 1;
      if (i < n && src[i] === '.') {
        i += 1;
        while (i < n && DIGIT.test(src[i])) i += 1;
      }
      if (i < n && (src[i] === 'e' || src[i] === 'E')) {
        let k = i + 1;
        if (k < n && (src[k] === '+' || src[k] === '-')) k += 1;
        if (k < n && DIGIT.test(src[k])) {
          while (k < n && DIGIT.test(src[k])) k += 1;
          i = k;
        }
      }
      const text = src.slice(start, i);
      const value = Number(text);
      if (!Number.isFinite(value)) {
        throw new ExprError(`非法数字字面量 "${text}"`, start);
      }
      out.push({ k: 'num', v: value, pos: start });
      continue;
    }

    // 标识符 / 函数名
    if (IDENT_START.test(ch)) {
      const start = i;
      while (i < n && IDENT_PART.test(src[i])) i += 1;
      out.push({ k: 'ident', v: src.slice(start, i), pos: start });
      continue;
    }

    if (ch === '+' || ch === '-' || ch === '*' || ch === '/' || ch === '%') {
      out.push({ k: 'op', v: ch, pos: i });
      i += 1;
      continue;
    }

    // 比较 / 逻辑运算符（两个字符的优先匹配）
    const two = src.slice(i, i + 2);
    if (two === '>=' || two === '<=' || two === '==' || two === '!=' || two === '&&' || two === '||') {
      out.push({ k: 'op', v: two, pos: i });
      i += 2;
      continue;
    }

    if (ch === '>' || ch === '<' || ch === '!') {
      out.push({ k: 'op', v: ch, pos: i });
      i += 1;
      continue;
    }

    // 单独的 '=' 常见于误写（应为 '=='），给出可读报错
    if (ch === '=') {
      throw new ExprError('单个 "=" 非法，相等比较请写 "=="', i);
    }
    if (ch === '&' || ch === '|') {
      throw new ExprError(`单个 "${ch}" 非法，逻辑运算请写 "${ch}${ch}"`, i);
    }

    if (ch === '(' || ch === ')' || ch === ',' || ch === '.' || ch === '@') {
      out.push({ k: 'punc', v: ch, pos: i });
      i += 1;
      continue;
    }

    throw new ExprError(`非法字符 "${ch}"`, i);
  }

  return out;
}

// ============================================================ 语法

class Parser {
  private pos = 0;

  constructor(private readonly toks: Token[]) {}

  parse(): Expr {
    if (this.toks.length === 0) {
      throw new ExprError('表达式为空', 0);
    }
    const e = this.parseOr();
    const rest = this.peek();
    if (rest !== undefined) {
      throw new ExprError(`表达式末尾有多余内容 "${tokenText(rest)}"`, rest.pos);
    }
    return e;
  }

  private peek(): Token | undefined {
    return this.toks[this.pos];
  }

  private next(): Token {
    const t = this.toks[this.pos];
    if (t === undefined) {
      throw new ExprError('表达式意外结束', this.lastPos());
    }
    this.pos += 1;
    return t;
  }

  private lastPos(): number {
    const prev = this.toks[this.pos - 1];
    return prev === undefined ? 0 : prev.pos;
  }

  private matchPunc(v: '(' | ')' | ',' | '.' | '@'): boolean {
    const t = this.peek();
    if (t !== undefined && t.k === 'punc' && t.v === v) {
      this.pos += 1;
      return true;
    }
    return false;
  }

  private expectPunc(v: '(' | ')' | ',' | '.' | '@'): Token {
    const t = this.next();
    if (t.k !== 'punc' || t.v !== v) {
      throw new ExprError(`期望 "${v}"，实际是 "${tokenText(t)}"`, t.pos);
    }
    return t;
  }

  // ---- 优先级（低 → 高）：|| , && , ! , 比较 , +- , */% , 一元 -, primary

  private parseOr(): Expr {
    let left = this.parseAnd();
    for (;;) {
      const t = this.peek();
      if (t === undefined || t.k !== 'op' || t.v !== '||') break;
      this.pos += 1;
      left = { type: 'logic', op: '||', left, right: this.parseAnd() };
    }
    return left;
  }

  private parseAnd(): Expr {
    let left = this.parseNot();
    for (;;) {
      const t = this.peek();
      if (t === undefined || t.k !== 'op' || t.v !== '&&') break;
      this.pos += 1;
      left = { type: 'logic', op: '&&', left, right: this.parseNot() };
    }
    return left;
  }

  private parseNot(): Expr {
    const t = this.peek();
    if (t !== undefined && t.k === 'op' && t.v === '!') {
      this.pos += 1;
      return { type: 'unary', op: '!', arg: this.parseNot() };
    }
    return this.parseCmp();
  }

  private parseCmp(): Expr {
    const left = this.parseExpr();
    const t = this.peek();
    if (t !== undefined && t.k === 'op' && isCmpOp(t.v)) {
      this.pos += 1;
      const right = this.parseExpr();
      return { type: 'cmp', op: t.v, left, right };
    }
    return left;
  }

  private parseExpr(): Expr {
    let left = this.parseTerm();
    for (;;) {
      const t = this.peek();
      if (t === undefined || t.k !== 'op' || (t.v !== '+' && t.v !== '-')) break;
      this.pos += 1;
      const right = this.parseTerm();
      left = { type: 'binary', op: t.v, left, right };
    }
    return left;
  }

  private parseTerm(): Expr {
    let left = this.parseUnary();
    for (;;) {
      const t = this.peek();
      if (t === undefined || t.k !== 'op' || (t.v !== '*' && t.v !== '/' && t.v !== '%')) break;
      this.pos += 1;
      const right = this.parseUnary();
      left = { type: 'binary', op: t.v, left, right };
    }
    return left;
  }

  private parseUnary(): Expr {
    const t = this.peek();
    if (t !== undefined && t.k === 'op' && (t.v === '-' || t.v === '+')) {
      this.pos += 1;
      const arg = this.parseUnary();
      return t.v === '-' ? { type: 'unary', op: '-', arg } : arg;
    }
    return this.parsePrimary();
  }

  private parsePrimary(): Expr {
    const t = this.next();

    if (t.k === 'num') {
      return { type: 'num', value: t.v };
    }

    if (t.k === 'punc' && t.v === '(') {
      // 括号内是「完整表达式」——比较/逻辑也要能出现在括号里，如 `!(x == 10)`
      const inner = this.parseOr();
      this.expectPunc(')');
      return inner;
    }

    if (t.k === 'punc' && t.v === '@') {
      const name = this.next();
      if (name.k !== 'ident') {
        throw new ExprError('"@" 后必须是标识符（如 @prev）', name.pos);
      }
      let field = 'value';
      if (this.matchPunc('.')) {
        const f = this.next();
        if (f.k !== 'ident') {
          throw new ExprError('"@prev." 后必须是字段名', f.pos);
        }
        field = f.v;
      }
      return { type: 'prev', name: field };
    }

    if (t.k === 'ident') {
      // 函数调用
      if (this.matchPunc('(')) {
        const fn = t.v;
        if (!isExprFunctionName(fn)) {
          throw new ExprError(`未知函数 "${fn}"（可用：${EXPR_FUNCTIONS.join(' / ')}）`, t.pos);
        }
        const args: Expr[] = [];
        if (!this.matchPunc(')')) {
          for (;;) {
            // 实参也可以是完整表达式（含比较），如 `clamp(a > b, 0, 1)`
            args.push(this.parseOr());
            if (this.matchPunc(',')) continue;
            this.expectPunc(')');
            break;
          }
        }
        const arity = ARITY[fn];
        if (args.length < arity.min || args.length > arity.max) {
          const expect =
            arity.min === arity.max ? `${arity.min} 个` : `至少 ${arity.min} 个`;
          throw new ExprError(`函数 "${fn}" 需要 ${expect}参数，实际 ${args.length} 个`, t.pos);
        }
        return { type: 'call', fn, args };
      }

      // 带点号链的信号名（如 auto.state）
      let name = t.v;
      while (this.matchPunc('.')) {
        const seg = this.next();
        if (seg.k !== 'ident') {
          throw new ExprError('"." 后必须是标识符', seg.pos);
        }
        name += `.${seg.v}`;
      }
      return { type: 'var', name };
    }

    throw new ExprError(`意外的符号 "${tokenText(t)}"`, t.pos);
  }
}

function tokenText(t: Token): string {
  return String(t.v);
}

const CMP_OPS: readonly ExprCmpOp[] = ['==', '!=', '<', '<=', '>', '>='];

function isCmpOp(v: string): v is ExprCmpOp {
  return (CMP_OPS as readonly string[]).includes(v);
}

function isExprFunctionName(v: string): v is ExprFunctionName {
  return (EXPR_FUNCTIONS as readonly string[]).includes(v);
}

/**
 * 解析表达式源码。
 * @throws {ExprError} 语法错误 / 未知函数 / 元数不符
 */
export function parseExpr(src: string): Expr {
  return new Parser(tokenize(src)).parse();
}

// ============================================================ 求值

/**
 * 数值 → 布尔。**非 0 即真，NaN 视为假**（guard 遇到除零等病态值应静默不跳转）。
 */
export function toBool(v: number): boolean {
  return v !== 0 && !Number.isNaN(v);
}

function requireNumber(v: number, what: string): number {
  if (Number.isNaN(v)) {
    throw new ExprError(`${what} 求值结果为 NaN`);
  }
  return v;
}

/**
 * 对 AST 求值。返回值 `1`/`0` 表示布尔。
 * @throws {ExprError} 未知变量 / @prev 字段缺失 / NaN 参与函数参数检查
 */
export function evalExpr(expr: Expr, ctx: ExprEvalContext): number {
  return evalNode(expr, ctx);
}

/**
 * 当作 guard 求值：非 0 且非 NaN → `true`。
 * 任何求值错误（未知信号等）都返回 `false`——**运行期 guard 不该让整条程序崩掉**。
 */
export function evalGuard(expr: Expr, ctx: ExprEvalContext): boolean {
  try {
    return toBool(evalNode(expr, ctx));
  } catch {
    return false;
  }
}

function evalNode(expr: Expr, ctx: ExprEvalContext): number {
  switch (expr.type) {
    case 'num':
      return expr.value;

    case 'var': {
      const v = ctx.signals[expr.name];
      if (v === undefined) {
        throw new ExprError(`未知变量 "${expr.name}"`);
      }
      if (typeof v !== 'number') {
        throw new ExprError(`变量 "${expr.name}" 不是数值`);
      }
      return v;
    }

    case 'prev': {
      const v = ctx.prev[expr.name];
      if (v === undefined) {
        throw new ExprError(`@prev 中没有字段 "${expr.name}"`);
      }
      if (typeof v !== 'number') {
        throw new ExprError(`@prev.${expr.name} 不是数值`);
      }
      return v;
    }

    case 'unary': {
      const v = evalNode(expr.arg, ctx);
      if (expr.op === '-') return -v;
      if (expr.op === '!') return toBool(v) ? 0 : 1;
      return v;
    }

    case 'cmp': {
      const a = evalNode(expr.left, ctx);
      const b = evalNode(expr.right, ctx);
      switch (expr.op) {
        case '==':
          return a === b ? 1 : 0;
        case '!=':
          return a !== b ? 1 : 0;
        case '<':
          return a < b ? 1 : 0;
        case '<=':
          return a <= b ? 1 : 0;
        case '>':
          return a > b ? 1 : 0;
        case '>=':
          return a >= b ? 1 : 0;
      }
      /* c8 ignore next */
      return 0;
    }

    case 'logic': {
      // 短路求值：与 Java 语义一致，右侧可能不会被求值
      const a = evalNode(expr.left, ctx);
      if (expr.op === '&&') {
        return toBool(a) ? (toBool(evalNode(expr.right, ctx)) ? 1 : 0) : 0;
      }
      return toBool(a) ? 1 : toBool(evalNode(expr.right, ctx)) ? 1 : 0;
    }

    case 'binary': {
      const a = evalNode(expr.left, ctx);
      const b = evalNode(expr.right, ctx);
      switch (expr.op) {
        case '+':
          return a + b;
        case '-':
          return a - b;
        case '*':
          return a * b;
        case '/':
          // 除零 → NaN（CONTRACT 语义：不抛错，让 guard 静默为假）
          return b === 0 ? NaN : a / b;
        case '%':
          return b === 0 ? NaN : a % b;
      }
      /* c8 ignore next */
      return NaN;
    }

    case 'call': {
      const args = expr.args.map((a) => evalNode(a, ctx));
      switch (expr.fn) {
        case 'min':
          return Math.min(...args);
        case 'max':
          return Math.max(...args);
        case 'abs':
          return Math.abs(requireNumber(args[0], 'abs'));
        case 'clamp':
          return Math.min(Math.max(args[0], args[1]), args[2]);
        case 'round':
          return Math.round(requireNumber(args[0], 'round'));
        case 'deg':
          return (args[0] * 180) / Math.PI;
        case 'rad':
          return (args[0] * Math.PI) / 180;
      }
      /* c8 ignore next */
      return NaN;
    }
  }
}

/** 求值结果（不抛错的版本） */
export type ExprResult = { ok: true; value: number } | { ok: false; error: string };

/** 求值，捕获 `ExprError` 并返回结构化结果——UI 高亮失败项用这个 */
export function tryEvalExpr(expr: Expr, ctx: ExprEvalContext): ExprResult {
  try {
    return { ok: true, value: evalExpr(expr, ctx) };
  } catch (err) {
    return { ok: false, error: err instanceof Error ? err.message : String(err) };
  }
}

/** 源码 → 求值（一步到位，不抛错） */
export function evalExprSource(src: string, ctx: ExprEvalContext): ExprResult {
  try {
    return tryEvalExpr(parseExpr(src), ctx);
  } catch (err) {
    return { ok: false, error: err instanceof Error ? err.message : String(err) };
  }
}

/**
 * 校验表达式源码。
 * @returns `null` 表示合法；否则返回中文错误信息
 */
export function validateExpr(src: string): string | null {
  try {
    parseExpr(src);
    return null;
  } catch (err) {
    return err instanceof Error ? err.message : String(err);
  }
}

/** 布尔便捷判断：`validateExpr(src) === null` */
export function isValidExpr(src: string): boolean {
  return validateExpr(src) === null;
}

/** 收集表达式里引用的全部信号名（Inspector 展示依赖用） */
export function collectSignals(expr: Expr): string[] {
  const found = new Set<string>();
  const walk = (e: Expr): void => {
    switch (e.type) {
      case 'var':
        found.add(e.name);
        return;
      case 'prev':
        found.add(`@prev.${e.name}`);
        return;
      case 'num':
        return;
      case 'unary':
        walk(e.arg);
        return;
      case 'binary':
      case 'cmp':
      case 'logic':
        walk(e.left);
        walk(e.right);
        return;
      case 'call':
        e.args.forEach(walk);
        return;
    }
  };
  walk(expr);
  return [...found];
}

/** 把 AST 反向拼回源码（回写到输入框 / 落盘用） */
export function stringifyExpr(expr: Expr): string {
  switch (expr.type) {
    case 'num':
      return String(expr.value);
    case 'var':
      return expr.name;
    case 'prev':
      return `@prev.${expr.name}`;
    case 'unary':
      return `${expr.op}${maybeParen(expr.arg)}`;
    case 'binary':
    case 'cmp':
      return `${maybeParen(expr.left)} ${expr.op} ${maybeParen(expr.right)}`;
    case 'logic':
      return `${maybeParen(expr.left)} ${expr.op} ${maybeParen(expr.right)}`;
    case 'call':
      return `${expr.fn}(${expr.args.map(stringifyExpr).join(', ')})`;
  }
}

function maybeParen(e: Expr): string {
  return e.type === 'num' || e.type === 'var' || e.type === 'prev' || e.type === 'call'
    ? stringifyExpr(e)
    : `(${stringifyExpr(e)})`;
}
