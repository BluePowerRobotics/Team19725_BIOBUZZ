package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * CONTRACT §1.2 的表达式：递归下降解析器 + 求值器。零第三方依赖。
 *
 * <p>文法（严格按 CONTRACT §1.2，另加比较/逻辑运算以支持 gate 边的
 * {@code "shots >= 4"} 这种写法）：</p>
 * <pre>
 * expr    := or
 * or      := and ( '||' and )*
 * and     := equality ( '&amp;&amp;' equality )*
 * equality:= comparison ( ('=='|'!=') comparison )*
 * compare := sum ( ('&lt;'|'&lt;='|'&gt;'|'&gt;=') sum )*
 * sum     := term ( ('+'|'-') term )*
 * term    := unary ( ('*'|'/'|'%') unary )*
 * unary   := ('-'|'!') unary | primary
 * primary := number | '@' ident ('.' ident)? | ident ('.' ident)? | func '(' args ')' | '(' expr ')'
 * ident   := [A-Za-z_][A-Za-z0-9_]*
 * func    := min | max | abs | clamp | round | deg | rad
 * </pre>
 *
 * <p>语义细节：</p>
 * <ul>
 *   <li>布尔上下文：非 0 为真；比较运算返回 1.0 / 0.0。</li>
 *   <li>{@code @prev.name} 读取上一节点输出快照；裸 {@code name} 读当前信号。</li>
 *   <li>{@code @prev} 单独出现时按 {@code prev} 变量解析。</li>
 *   <li>未知标识符求值为 {@link Double#NaN}（不抛异常），便于 gate 在信号缺失时安全为假。</li>
 *   <li>{@code deg(x)} = 弧度转角度，{@code rad(x)} = 角度转弧度。</li>
 * </ul>
 */
public final class Expr {

    /** 表达式语法错误。 */
    public static final class ExprException extends RuntimeException {
        private static final long serialVersionUID = 1L;

        public ExprException(String message) {
            super(message);
        }
    }

    /**
     * 变量解析器。名字一律先经 {@link #normalize(String)} 归一化再传入，
     * 因此实现方可以只关心小写、无空格的键。
     */
    public interface Resolver {
        /** 返回变量的值；未知返回 {@link Double#NaN}。 */
        double resolve(String name);
    }

    // ==================== 节点 ====================

    private abstract static class Node {
        abstract double eval(Resolver resolver);
    }

    private static final class ConstNode extends Node {
        private final double value;

        ConstNode(double value) {
            this.value = value;
        }

        @Override
        double eval(Resolver resolver) {
            return value;
        }
    }

    private static final class VarNode extends Node {
        private final String name;

        VarNode(String name) {
            this.name = name;
        }

        @Override
        double eval(Resolver resolver) {
            if (resolver == null) {
                return Double.NaN;
            }
            return resolver.resolve(name);
        }
    }

    private static final class UnaryNode extends Node {
        private final char op;
        private final Node operand;

        UnaryNode(char op, Node operand) {
            this.op = op;
            this.operand = operand;
        }

        @Override
        double eval(Resolver resolver) {
            double value = operand.eval(resolver);
            if (op == '-') {
                return -value;
            }
            // '!'
            return isTruthy(value) ? 0.0d : 1.0d;
        }
    }

    private static final class BinaryNode extends Node {
        private final String op;
        private final Node left;
        private final Node right;

        BinaryNode(String op, Node left, Node right) {
            this.op = op;
            this.left = left;
            this.right = right;
        }

        @Override
        double eval(Resolver resolver) {
            // 短路逻辑
            if ("&&".equals(op)) {
                if (!isTruthy(left.eval(resolver))) {
                    return 0.0d;
                }
                return isTruthy(right.eval(resolver)) ? 1.0d : 0.0d;
            }
            if ("||".equals(op)) {
                if (isTruthy(left.eval(resolver))) {
                    return 1.0d;
                }
                return isTruthy(right.eval(resolver)) ? 1.0d : 0.0d;
            }

            double a = left.eval(resolver);
            double b = right.eval(resolver);
            if ("+".equals(op)) {
                return a + b;
            }
            if ("-".equals(op)) {
                return a - b;
            }
            if ("*".equals(op)) {
                return a * b;
            }
            if ("/".equals(op)) {
                return b == 0.0d ? Double.NaN : a / b;
            }
            if ("%".equals(op)) {
                return b == 0.0d ? Double.NaN : a % b;
            }
            if ("==".equals(op)) {
                return a == b ? 1.0d : 0.0d;
            }
            if ("!=".equals(op)) {
                return a != b ? 1.0d : 0.0d;
            }
            if ("<".equals(op)) {
                return a < b ? 1.0d : 0.0d;
            }
            if ("<=".equals(op)) {
                return a <= b ? 1.0d : 0.0d;
            }
            if (">".equals(op)) {
                return a > b ? 1.0d : 0.0d;
            }
            if (">=".equals(op)) {
                return a >= b ? 1.0d : 0.0d;
            }
            return Double.NaN;
        }
    }

    private static final class FuncNode extends Node {
        private final String name;
        private final List<Node> args;

        FuncNode(String name, List<Node> args) {
            this.name = name;
            this.args = args;
        }

        @Override
        double eval(Resolver resolver) {
            int count = args.size();
            if ("min".equals(name)) {
                double result = Double.POSITIVE_INFINITY;
                for (int i = 0; i < count; i++) {
                    result = Math.min(result, args.get(i).eval(resolver));
                }
                return count == 0 ? Double.NaN : result;
            }
            if ("max".equals(name)) {
                double result = Double.NEGATIVE_INFINITY;
                for (int i = 0; i < count; i++) {
                    result = Math.max(result, args.get(i).eval(resolver));
                }
                return count == 0 ? Double.NaN : result;
            }
            if ("abs".equals(name)) {
                return count < 1 ? Double.NaN : Math.abs(args.get(0).eval(resolver));
            }
            if ("round".equals(name)) {
                return count < 1 ? Double.NaN : Math.rint(args.get(0).eval(resolver));
            }
            if ("deg".equals(name)) {
                return count < 1 ? Double.NaN : Math.toDegrees(args.get(0).eval(resolver));
            }
            if ("rad".equals(name)) {
                return count < 1 ? Double.NaN : Math.toRadians(args.get(0).eval(resolver));
            }
            if ("clamp".equals(name)) {
                if (count < 3) {
                    return Double.NaN;
                }
                double value = args.get(0).eval(resolver);
                double lo = args.get(1).eval(resolver);
                double hi = args.get(2).eval(resolver);
                if (lo > hi) {
                    double swap = lo;
                    lo = hi;
                    hi = swap;
                }
                return Math.max(lo, Math.min(hi, value));
            }
            return Double.NaN;
        }
    }

    // ==================== Expr 本体 ====================

    private final String source;
    private final Node root;

    private Expr(String source, Node root) {
        this.source = source;
        this.root = root;
    }

    /** 解析表达式。空串 / {@code null} 视为常量 0。 */
    public static Expr compile(String source) {
        if (source == null || source.trim().isEmpty()) {
            return new Expr(source == null ? "" : source, new ConstNode(0.0d));
        }
        Parser parser = new Parser(source);
        Node root = parser.parseOr();
        parser.skipWhitespace();
        if (!parser.atEnd()) {
            throw new ExprException("表达式尾部多余内容，位置 " + parser.pos + "：" + source);
        }
        return new Expr(source, root);
    }

    /** 解析失败时返回常量 0 的表达式，不抛异常。 */
    public static Expr compileOr(String source, double fallback) {
        try {
            return compile(source);
        } catch (RuntimeException e) {
            return new Expr(source == null ? "" : source, new ConstNode(fallback));
        }
    }

    /** 只做语法校验，不抛异常。 */
    public static boolean isValid(String source) {
        try {
            compile(source);
            return true;
        } catch (RuntimeException e) {
            return false;
        }
    }

    public static Expr of(double value) {
        return new Expr(Json.numberToString(value), new ConstNode(value));
    }

    public String source() {
        return source;
    }

    /** 求值。未知变量为 NaN；异常一律吞掉返回 NaN。 */
    public double eval(Resolver resolver) {
        try {
            return root.eval(resolver);
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    /** 求值并按"非 0 为真"转布尔。NaN 视为假。 */
    public boolean test(Resolver resolver) {
        return isTruthy(eval(resolver));
    }

    @Override
    public String toString() {
        return "Expr{" + source + "}";
    }

    // ==================== 工具 ====================

    /** 非 0 且非 NaN 为真。 */
    public static boolean isTruthy(double value) {
        return !Double.isNaN(value) && value != 0.0d;
    }

    /**
     * 标识符归一化：小写、去掉空格 / 下划线 / 连字符 / 括号 / 点。
     *
     * <p>这样 IR 里既可以写 {@code ballCount} 也可以写 {@code ball_count} 或
     * {@code Ball Count}，解析到同一个信号。</p>
     */
    public static String normalize(String name) {
        if (name == null) {
            return "";
        }
        StringBuilder sb = new StringBuilder(name.length());
        for (int i = 0; i < name.length(); i++) {
            char c = name.charAt(i);
            if (c == ' ' || c == '_' || c == '-' || c == '(' || c == ')' || c == '.') {
                continue;
            }
            sb.append(Character.toLowerCase(c));
        }
        return sb.toString();
    }

    /**
     * 基于 {@code Map<String,Double>} 的解析器：键会被 {@link #normalize(String)} 归一化，
     * 因此写入时用 {@code "ballCount"}、{@code "Ball Count"} 都能命中。
     */
    public static final class MapResolver implements Resolver {
        private final Map<String, Double> values = new HashMap<String, Double>();

        public MapResolver() {
        }

        public MapResolver put(String name, double value) {
            values.put(normalize(name), Double.valueOf(value));
            return this;
        }

        public MapResolver putAll(Map<String, Double> source) {
            if (source != null) {
                for (Map.Entry<String, Double> entry : source.entrySet()) {
                    put(entry.getKey(), entry.getValue() == null ? Double.NaN : entry.getValue().doubleValue());
                }
            }
            return this;
        }

        public boolean has(String name) {
            return values.containsKey(normalize(name));
        }

        @Override
        public double resolve(String name) {
            Double value = values.get(normalize(name));
            return value == null ? Double.NaN : value.doubleValue();
        }

        @Override
        public String toString() {
            return "MapResolver" + values;
        }
    }

    /** 把若干个"信号名 → 值"便捷地打包成 resolver。 */
    public static MapResolver resolver() {
        return new MapResolver();
    }

    // ==================== 解析器 ====================

    private static final class Parser {

        private final String text;
        private int pos;

        Parser(String text) {
            this.text = text;
            this.pos = 0;
        }

        boolean atEnd() {
            return pos >= text.length();
        }

        void skipWhitespace() {
            while (pos < text.length()) {
                char c = text.charAt(pos);
                if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
                    pos++;
                } else {
                    break;
                }
            }
        }

        private char peek() {
            if (pos >= text.length()) {
                return '\0';
            }
            return text.charAt(pos);
        }

        private boolean eat(String token) {
            skipWhitespace();
            if (text.startsWith(token, pos)) {
                pos += token.length();
                return true;
            }
            return false;
        }

        private void expect(char expected) {
            skipWhitespace();
            if (pos >= text.length() || text.charAt(pos) != expected) {
                throw new ExprException("位置 " + pos + " 期望 '" + expected + "'，实际 "
                        + (pos >= text.length() ? "EOF" : String.valueOf(text.charAt(pos)))
                        + " @ " + text);
            }
            pos++;
        }

        Node parseOr() {
            Node left = parseAnd();
            while (true) {
                skipWhitespace();
                if (text.startsWith("||", pos)) {
                    pos += 2;
                    left = new BinaryNode("||", left, parseAnd());
                } else {
                    return left;
                }
            }
        }

        private Node parseAnd() {
            Node left = parseEquality();
            while (true) {
                skipWhitespace();
                if (text.startsWith("&&", pos)) {
                    pos += 2;
                    left = new BinaryNode("&&", left, parseEquality());
                } else {
                    return left;
                }
            }
        }

        private Node parseEquality() {
            Node left = parseCompare();
            while (true) {
                skipWhitespace();
                if (text.startsWith("==", pos)) {
                    pos += 2;
                    left = new BinaryNode("==", left, parseCompare());
                } else if (text.startsWith("!=", pos)) {
                    pos += 2;
                    left = new BinaryNode("!=", left, parseCompare());
                } else {
                    return left;
                }
            }
        }

        private Node parseCompare() {
            Node left = parseSum();
            while (true) {
                skipWhitespace();
                String op = null;
                if (text.startsWith("<=", pos)) {
                    op = "<=";
                    pos += 2;
                } else if (text.startsWith(">=", pos)) {
                    op = ">=";
                    pos += 2;
                } else if (peek() == '<') {
                    op = "<";
                    pos += 1;
                } else if (peek() == '>') {
                    op = ">";
                    pos += 1;
                }
                if (op == null) {
                    return left;
                }
                left = new BinaryNode(op, left, parseSum());
            }
        }

        private Node parseSum() {
            Node left = parseTerm();
            while (true) {
                skipWhitespace();
                char c = peek();
                if (c == '+') {
                    pos++;
                    left = new BinaryNode("+", left, parseTerm());
                } else if (c == '-') {
                    pos++;
                    left = new BinaryNode("-", left, parseTerm());
                } else {
                    return left;
                }
            }
        }

        private Node parseTerm() {
            Node left = parseUnary();
            while (true) {
                skipWhitespace();
                char c = peek();
                if (c == '*') {
                    pos++;
                    left = new BinaryNode("*", left, parseUnary());
                } else if (c == '/') {
                    pos++;
                    left = new BinaryNode("/", left, parseUnary());
                } else if (c == '%') {
                    pos++;
                    left = new BinaryNode("%", left, parseUnary());
                } else {
                    return left;
                }
            }
        }

        private Node parseUnary() {
            skipWhitespace();
            char c = peek();
            if (c == '-') {
                pos++;
                return new UnaryNode('-', parseUnary());
            }
            if (c == '!') {
                // 排除 '!='
                if (!text.startsWith("!=", pos)) {
                    pos++;
                    return new UnaryNode('!', parseUnary());
                }
            }
            if (c == '+') {
                pos++;
                return parseUnary();
            }
            return parsePrimary();
        }

        private Node parsePrimary() {
            skipWhitespace();
            if (atEnd()) {
                throw new ExprException("表达式意外结束：" + text);
            }
            char c = peek();

            if (c == '(') {
                pos++;
                Node inner = parseOr();
                expect(')');
                return inner;
            }

            // @prev / @prev.name / @anything
            if (c == '@') {
                pos++;
                String name = readIdent();
                if (name.isEmpty()) {
                    throw new ExprException("'@' 后缺少标识符，位置 " + pos + " @ " + text);
                }
                StringBuilder full = new StringBuilder("prev");
                if (!"prev".equalsIgnoreCase(name)) {
                    full.setLength(0);
                    full.append(name);
                }
                if (peek() == '.') {
                    pos++;
                    String field = readIdent();
                    if (field.isEmpty()) {
                        throw new ExprException("'@prev.' 后缺少字段名，位置 " + pos + " @ " + text);
                    }
                    full.append('.').append(field);
                }
                return new VarNode(normalize(full.toString()));
            }

            // 数字
            if ((c >= '0' && c <= '9') || c == '.') {
                return new ConstNode(readNumber());
            }

            // 标识符 / 函数
            if (isIdentStart(c)) {
                String name = readIdent();
                skipWhitespace();
                if (peek() == '(') {
                    pos++;
                    List<Node> args = new ArrayList<Node>();
                    skipWhitespace();
                    if (peek() == ')') {
                        pos++;
                        return new FuncNode(name.toLowerCase(Locale.US), args);
                    }
                    while (true) {
                        args.add(parseOr());
                        skipWhitespace();
                        if (peek() == ',') {
                            pos++;
                            continue;
                        }
                        expect(')');
                        break;
                    }
                    return new FuncNode(name.toLowerCase(Locale.US), args);
                }
                // 裸标识符，可能带 . 字段
                StringBuilder full = new StringBuilder(name);
                if (peek() == '.') {
                    pos++;
                    String field = readIdent();
                    if (field.isEmpty()) {
                        throw new ExprException("'.' 后缺少字段名，位置 " + pos + " @ " + text);
                    }
                    full.append('.').append(field);
                }
                return new VarNode(normalize(full.toString()));
            }

            throw new ExprException("位置 " + pos + " 无法解析的字符 '" + c + "' @ " + text);
        }

        private boolean isIdentStart(char c) {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
        }

        private boolean isIdentPart(char c) {
            return isIdentStart(c) || (c >= '0' && c <= '9');
        }

        private String readIdent() {
            skipWhitespace();
            int start = pos;
            if (!atEnd() && isIdentStart(text.charAt(pos))) {
                pos++;
                while (pos < text.length() && isIdentPart(text.charAt(pos))) {
                    pos++;
                }
            }
            return text.substring(start, pos);
        }

        private double readNumber() {
            skipWhitespace();
            int start = pos;
            boolean seenDot = false;
            boolean seenExp = false;
            while (pos < text.length()) {
                char c = text.charAt(pos);
                if (c >= '0' && c <= '9') {
                    pos++;
                } else if (c == '.' && !seenDot && !seenExp) {
                    seenDot = true;
                    pos++;
                } else if ((c == 'e' || c == 'E') && !seenExp && pos > start) {
                    seenExp = true;
                    pos++;
                    if (pos < text.length() && (text.charAt(pos) == '+' || text.charAt(pos) == '-')) {
                        pos++;
                    }
                } else {
                    break;
                }
            }
            String token = text.substring(start, pos);
            try {
                return Double.parseDouble(token);
            } catch (NumberFormatException e) {
                throw new ExprException("非法数字：" + token + " @ " + text);
            }
        }
    }
}
