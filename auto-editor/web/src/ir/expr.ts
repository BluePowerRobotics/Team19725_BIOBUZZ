/**
 * TypeScript port of the side-effect free expression subset in
 * `TeamCode/.../Auto/Studio/ir/Expr.java` (used by GATE edges and $expr args).
 *
 * Grammar (same precedence as Java):
 *   expression := or
 *   or         := and ("||" and)*
 *   and        := not ("&&" not)*
 *   not        := "!" not | comparison
 *   comparison := additive [("=="|"!="|"<="|">="|"<"|">") additive]
 *   additive   := multiplicative (("+"|"-") multiplicative)*
 *   multiplicative := unary (("*"|"/") unary)*
 *   unary      := "-" unary | primary
 *   primary    := "(" expression ")" | string | number | identifier
 *
 * Identifiers may contain unicode letters/digits, `_` and `.`; `true` and
 * `false` are boolean literals. There are NO `$path`/`$pose` references in
 * expressions — pose/path references go in raw arguments.
 */
import type { ParamType } from './types';

export type ExprValueType = 'NUMBER' | 'BOOLEAN' | 'STRING';

export const PARAM_TYPE_TO_EXPR: Record<ParamType, ExprValueType> = {
  number: 'NUMBER',
  integer: 'NUMBER',
  boolean: 'BOOLEAN',
  string: 'STRING',
  enum: 'STRING',
};

class Parser {
  private pos = 0;
  readonly variables = new Set<string>();

  constructor(private readonly s: string) {}

  private atEnd(): boolean {
    return this.pos >= this.s.length;
  }

  private skipWhitespace(): void {
    while (!this.atEnd() && /\s/.test(this.s.charAt(this.pos))) this.pos++;
  }

  private match(token: string): boolean {
    this.skipWhitespace();
    if (this.s.startsWith(token, this.pos)) {
      this.pos += token.length;
      return true;
    }
    return false;
  }

  private expect(c: string): void {
    this.skipWhitespace();
    if (this.atEnd() || this.s.charAt(this.pos) !== c) {
      throw new Error(`expected '${c}' at position ${this.pos}`);
    }
    this.pos++;
  }

  parseExpression(): Node {
    return this.parseOr();
  }

  finish(): void {
    this.skipWhitespace();
    if (!this.atEnd()) {
      throw new Error(`unexpected trailing content '${this.s.substring(this.pos)}'`);
    }
  }

  private parseOr(): Node {
    let n = this.parseAnd();
    while (this.match('||')) n = { kind: 'binary', op: '||', left: n, right: this.parseAnd() };
    return n;
  }

  private parseAnd(): Node {
    let n = this.parseNot();
    while (this.match('&&')) n = { kind: 'binary', op: '&&', left: n, right: this.parseNot() };
    return n;
  }

  private parseNot(): Node {
    this.skipWhitespace();
    if (this.match('!')) return { kind: 'unary', op: '!', operand: this.parseNot() };
    return this.parseComparison();
  }

  private parseComparison(): Node {
    let n = this.parseAdditive();
    this.skipWhitespace();
    let op: string | null = null;
    for (const candidate of ['==', '!=', '<=', '>=', '<', '>']) {
      if (this.s.startsWith(candidate, this.pos)) {
        op = candidate;
        break;
      }
    }
    if (op !== null) {
      this.pos += op.length;
      n = { kind: 'binary', op, left: n, right: this.parseAdditive() };
    }
    return n;
  }

  private parseAdditive(): Node {
    let n = this.parseMultiplicative();
    for (;;) {
      this.skipWhitespace();
      if (this.atEnd()) return n;
      const c = this.s.charAt(this.pos);
      if (c === '+' || c === '-') {
        this.pos++;
        n = { kind: 'binary', op: c, left: n, right: this.parseMultiplicative() };
      } else {
        return n;
      }
    }
  }

  private parseMultiplicative(): Node {
    let n = this.parseUnary();
    for (;;) {
      this.skipWhitespace();
      if (this.atEnd()) return n;
      const c = this.s.charAt(this.pos);
      if (c === '*' || c === '/') {
        this.pos++;
        n = { kind: 'binary', op: c, left: n, right: this.parseUnary() };
      } else {
        return n;
      }
    }
  }

  private parseUnary(): Node {
    this.skipWhitespace();
    if (!this.atEnd() && this.s.charAt(this.pos) === '-') {
      this.pos++;
      return { kind: 'unary', op: '-', operand: this.parseUnary() };
    }
    return this.parsePrimary();
  }

  private parsePrimary(): Node {
    this.skipWhitespace();
    if (this.atEnd()) throw new Error('unexpected end of expression');
    const c = this.s.charAt(this.pos);
    if (c === '(') {
      this.pos++;
      const n = this.parseExpression();
      this.expect(')');
      return n;
    }
    if (c === '"' || c === "'") return this.parseString(c);
    if ((c >= '0' && c <= '9') || (c === '.' && this.pos + 1 < this.s.length && /[0-9]/.test(this.s.charAt(this.pos + 1)))) {
      return this.parseNumberToken();
    }
    if (/[A-Za-z_]/.test(c) || /[^\x00-\x7F]/.test(c)) {
      const name = this.parseIdentifier();
      if (name === 'true') return { kind: 'literal', type: 'BOOLEAN', value: true };
      if (name === 'false') return { kind: 'literal', type: 'BOOLEAN', value: false };
      this.variables.add(name);
      return { kind: 'variable', name };
    }
    throw new Error(`unexpected character '${c}' at position ${this.pos}`);
  }

  private parseIdentifier(): string {
    const start = this.pos;
    while (!this.atEnd()) {
      const c = this.s.charAt(this.pos);
      if (/[A-Za-z0-9_.]/.test(c) || /[^\x00-\x7F]/.test(c)) this.pos++;
      else break;
    }
    return this.s.substring(start, this.pos);
  }

  private parseNumberToken(): Node {
    const start = this.pos;
    while (!this.atEnd() && (/[0-9]/.test(this.s.charAt(this.pos)) || this.s.charAt(this.pos) === '.')) {
      this.pos++;
    }
    const token = this.s.substring(start, this.pos);
    if (token.indexOf('.') !== token.lastIndexOf('.')) throw new Error(`bad number '${token}'`);
    const value = Number(token);
    if (!Number.isFinite(value)) throw new Error(`bad number '${token}'`);
    return { kind: 'literal', type: 'NUMBER', value };
  }

  private parseString(quote: string): Node {
    this.pos++; // opening quote
    let out = '';
    for (;;) {
      if (this.atEnd()) throw new Error('unterminated string literal');
      const c = this.s.charAt(this.pos++);
      if (c === quote) return { kind: 'literal', type: 'STRING', value: out };
      if (c === '\\') {
        if (this.atEnd()) throw new Error('unterminated string escape');
        const e = this.s.charAt(this.pos++);
        switch (e) {
          case 'n':
            out += '\n';
            break;
          case 't':
            out += '\t';
            break;
          case 'r':
            out += '\r';
            break;
          case '\\':
            out += '\\';
            break;
          case '"':
            out += '"';
            break;
          case "'":
            out += "'";
            break;
          default:
            throw new Error(`bad string escape '\\${e}'`);
        }
      } else {
        out += c;
      }
    }
  }
}

type Node =
  | { kind: 'literal'; type: ExprValueType; value: number | string | boolean }
  | { kind: 'variable'; name: string }
  | { kind: 'unary'; op: '!' | '-'; operand: Node }
  | { kind: 'binary'; op: string; left: Node; right: Node };

function require(condition: boolean, message: string): asserts condition {
  if (!condition) throw new Error(message);
}

function typeOf(node: Node, parameterTypes: Record<string, ExprValueType>): ExprValueType {
  switch (node.kind) {
    case 'literal':
      return node.type;
    case 'variable': {
      const t = parameterTypes[node.name];
      if (!t) throw new Error(`unknown parameter '${node.name}'`);
      return t;
    }
    case 'unary': {
      if (node.op === '!') {
        require(typeOf(node.operand, parameterTypes) === 'BOOLEAN', '! requires a boolean operand');
        return 'BOOLEAN';
      }
      require(typeOf(node.operand, parameterTypes) === 'NUMBER', 'unary - requires a number');
      return 'NUMBER';
    }
    case 'binary': {
      const a = typeOf(node.left, parameterTypes);
      const b = typeOf(node.right, parameterTypes);
      switch (node.op) {
        case '&&':
        case '||':
          require(a === 'BOOLEAN' && b === 'BOOLEAN', `${node.op} requires boolean operands`);
          return 'BOOLEAN';
        case '==':
        case '!=':
          require(a === b, `${node.op} requires operands of the same type`);
          return 'BOOLEAN';
        case '<':
        case '<=':
        case '>':
        case '>=':
          require(a === 'NUMBER' && b === 'NUMBER', `${node.op} requires numeric operands`);
          return 'BOOLEAN';
        case '+':
          if (a === 'STRING' && b === 'STRING') return 'STRING';
        // fall through (Java semantics)
        case '-':
        case '*':
        case '/':
          require(a === 'NUMBER' && b === 'NUMBER', `${node.op} requires numeric operands`);
          return 'NUMBER';
        default:
          throw new Error(`unsupported operator ${node.op}`);
      }
    }
  }
}

function evaluateNode(node: Node, values: Record<string, number | string | boolean>): number | string | boolean {
  switch (node.kind) {
    case 'literal':
      return node.value;
    case 'variable': {
      if (!Object.prototype.hasOwnProperty.call(values, node.name)) throw new Error(`unknown parameter '${node.name}'`);
      return values[node.name]!;
    }
    case 'unary':
      if (node.op === '!') return !evaluateNode(node.operand, values);
      return -(evaluateNode(node.operand, values) as number);
    case 'binary': {
      const a = evaluateNode(node.left, values);
      if (node.op === '&&') return Boolean(a) && Boolean(evaluateNode(node.right, values));
      if (node.op === '||') return Boolean(a) || Boolean(evaluateNode(node.right, values));
      const b = evaluateNode(node.right, values);
      switch (node.op) {
        case '==':
          return a === b;
        case '!=':
          return a !== b;
        case '<':
          return (a as number) < (b as number);
        case '<=':
          return (a as number) <= (b as number);
        case '>':
          return (a as number) > (b as number);
        case '>=':
          return (a as number) >= (b as number);
        case '+':
          return (a as number) + (b as number);
        case '-':
          return (a as number) - (b as number);
        case '*':
          return (a as number) * (b as number);
        case '/':
          return (a as number) / (b as number);
        default:
          throw new Error(`unsupported operator ${node.op}`);
      }
    }
  }
}

export interface ParsedExpr {
  source: string;
  variables: Set<string>;
  type(parameterTypes: Record<string, ExprValueType>): ExprValueType;
  evaluate(values: Record<string, number | string | boolean>): number | string | boolean;
}

export function parseExpr(text: string): ParsedExpr {
  if (text == null || text.trim().length === 0) throw new Error('expression is empty');
  const parser = new Parser(text);
  const root = parser.parseExpression();
  parser.finish();
  return {
    source: text,
    variables: parser.variables,
    type: (parameterTypes) => typeOf(root, parameterTypes),
    evaluate: (values) => evaluateNode(root, values),
  };
}
