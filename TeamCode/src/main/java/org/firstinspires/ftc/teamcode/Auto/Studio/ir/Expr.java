package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.Map;
import java.util.Set;
import java.util.function.Function;

/**
 * Small, side-effect free expression subset used by {@code GATE} edges and
 * {@code $expr} node arguments: numbers, strings, booleans, parameter
 * identifiers, {@code ! && || == != < <= > >= + - * /} and parentheses.
 */
public final class Expr {
    public enum ValueType { NUMBER, BOOLEAN, STRING }

    private final String source;
    private final Node root;
    private final Set<String> variables;

    private Expr(String source, Node root, Set<String> variables) {
        this.source = source;
        this.root = root;
        this.variables = variables;
    }

    public static Expr parse(String text) {
        if (text == null || text.trim().isEmpty()) {
            throw new IllegalArgumentException("expression is empty");
        }
        Parser p = new Parser(text);
        Node n = p.parseExpression();
        p.skipWhitespace();
        if (!p.atEnd()) {
            throw new IllegalArgumentException("unexpected trailing content '" + text.substring(p.pos) + "'");
        }
        return new Expr(text, n, p.variables);
    }

    public String source() {
        return source;
    }

    public Set<String> variables() {
        return variables;
    }

    public ValueType type(Function<String, ValueType> parameterTypes) {
        return root.type(parameterTypes);
    }

    public Object eval(Map<String, Object> variables) {
        return root.eval(variables);
    }

    private interface Node {
        Object eval(Map<String, Object> vars);

        ValueType type(Function<String, ValueType> types);
    }

    private static final class Literal implements Node {
        final Object value;

        Literal(Object value) {
            this.value = value;
        }

        public Object eval(Map<String, Object> vars) {
            return value;
        }

        public ValueType type(Function<String, ValueType> types) {
            if (value instanceof Boolean) {
                return ValueType.BOOLEAN;
            }
            if (value instanceof Number) {
                return ValueType.NUMBER;
            }
            return ValueType.STRING;
        }
    }

    private static final class Variable implements Node {
        final String name;

        Variable(String name) {
            this.name = name;
        }

        public Object eval(Map<String, Object> vars) {
            if (!vars.containsKey(name)) {
                throw new IllegalArgumentException("unknown parameter '" + name + "'");
            }
            return vars.get(name);
        }

        public ValueType type(Function<String, ValueType> types) {
            ValueType t = types.apply(name);
            if (t == null) {
                throw new IllegalArgumentException("unknown parameter '" + name + "'");
            }
            return t;
        }
    }

    private static final class Unary implements Node {
        final String op;
        final Node operand;

        Unary(String op, Node operand) {
            this.op = op;
            this.operand = operand;
        }

        public Object eval(Map<String, Object> vars) {
            Object v = operand.eval(vars);
            if ("!".equals(op)) {
                return !asBoolean(v, "!");
            }
            double d = asNumber(v, "-");
            return -d;
        }

        public ValueType type(Function<String, ValueType> types) {
            if ("!".equals(op)) {
                require(operand.type(types) == ValueType.BOOLEAN, "! requires a boolean operand");
                return ValueType.BOOLEAN;
            }
            require(operand.type(types) == ValueType.NUMBER, "unary - requires a number");
            return ValueType.NUMBER;
        }
    }

    private static final class Binary implements Node {
        final String op;
        final Node left;
        final Node right;

        Binary(String op, Node left, Node right) {
            this.op = op;
            this.left = left;
            this.right = right;
        }

        public Object eval(Map<String, Object> vars) {
            if ("&&".equals(op)) {
                return asBoolean(left.eval(vars), "&&") && asBoolean(right.eval(vars), "&&");
            }
            if ("||".equals(op)) {
                return asBoolean(left.eval(vars), "||") || asBoolean(right.eval(vars), "||");
            }
            Object l = left.eval(vars);
            Object r = right.eval(vars);
            if ("==".equals(op) || "!=".equals(op)) {
                boolean eq;
                if (l instanceof Number && r instanceof Number) {
                    eq = ((Number) l).doubleValue() == ((Number) r).doubleValue();
                } else if (l instanceof Boolean && r instanceof Boolean) {
                    eq = l.equals(r);
                } else if (l instanceof String && r instanceof String) {
                    eq = l.equals(r);
                } else {
                    throw new IllegalArgumentException("cannot compare " + describe(l) + " and " + describe(r));
                }
                return "==".equals(op) ? eq : !eq;
            }
            if (l instanceof String && r instanceof String && "+".equals(op)) {
                return l + (String) r;
            }
            double a = asNumber(l, op);
            double b = asNumber(r, op);
            switch (op) {
                case "<":
                    return a < b;
                case "<=":
                    return a <= b;
                case ">":
                    return a > b;
                case ">=":
                    return a >= b;
                case "+":
                    return a + b;
                case "-":
                    return a - b;
                case "*":
                    return a * b;
                case "/":
                    if (b == 0) {
                        throw new IllegalArgumentException("division by zero");
                    }
                    return a / b;
                default:
                    throw new IllegalArgumentException("unsupported operator " + op);
            }
        }

        public ValueType type(Function<String, ValueType> types) {
            ValueType a = left.type(types);
            ValueType b = right.type(types);
            switch (op) {
                case "&&":
                case "||":
                    require(a == ValueType.BOOLEAN && b == ValueType.BOOLEAN, op + " requires boolean operands");
                    return ValueType.BOOLEAN;
                case "==":
                case "!=":
                    require(a == b || (a == ValueType.NUMBER && b == ValueType.NUMBER),
                            op + " requires operands of the same type");
                    return ValueType.BOOLEAN;
                case "<":
                case "<=":
                case ">":
                case ">=":
                    require(a == ValueType.NUMBER && b == ValueType.NUMBER, op + " requires numeric operands");
                    return ValueType.BOOLEAN;
                case "+":
                    if (a == ValueType.STRING && b == ValueType.STRING) {
                        return ValueType.STRING;
                    }
                    // fall through to numeric
                case "-":
                case "*":
                case "/":
                    require(a == ValueType.NUMBER && b == ValueType.NUMBER, op + " requires numeric operands");
                    return ValueType.NUMBER;
                default:
                    throw new IllegalArgumentException("unsupported operator " + op);
            }
        }
    }

    private static void require(boolean condition, String message) {
        if (!condition) {
            throw new IllegalArgumentException(message);
        }
    }

    private static boolean asBoolean(Object v, String op) {
        if (!(v instanceof Boolean)) {
            throw new IllegalArgumentException(op + " requires a boolean operand, got " + describe(v));
        }
        return (Boolean) v;
    }

    private static double asNumber(Object v, String op) {
        if (!(v instanceof Number)) {
            throw new IllegalArgumentException(op + " requires a numeric operand, got " + describe(v));
        }
        return ((Number) v).doubleValue();
    }

    private static String describe(Object v) {
        if (v == null) {
            return "null";
        }
        if (v instanceof Number) {
            return "number";
        }
        if (v instanceof Boolean) {
            return "boolean";
        }
        if (v instanceof String) {
            return "string";
        }
        return v.getClass().getSimpleName();
    }

    private static final class Parser {
        final String s;
        final Set<String> variables = new LinkedHashSet<>();
        int pos;

        Parser(String s) {
            this.s = s;
        }

        boolean atEnd() {
            return pos >= s.length();
        }

        void skipWhitespace() {
            while (!atEnd() && Character.isWhitespace(s.charAt(pos))) {
                pos++;
            }
        }

        boolean match(String token) {
            skipWhitespace();
            if (s.startsWith(token, pos)) {
                pos += token.length();
                return true;
            }
            return false;
        }

        void expect(char c) {
            skipWhitespace();
            if (atEnd() || s.charAt(pos) != c) {
                throw new IllegalArgumentException("expected '" + c + "' at position " + pos);
            }
            pos++;
        }

        Node parseExpression() {
            return parseOr();
        }

        Node parseOr() {
            Node n = parseAnd();
            while (match("||")) {
                n = new Binary("||", n, parseAnd());
            }
            return n;
        }

        Node parseAnd() {
            Node n = parseNot();
            while (match("&&")) {
                n = new Binary("&&", n, parseNot());
            }
            return n;
        }

        Node parseNot() {
            skipWhitespace();
            if (match("!")) {
                return new Unary("!", parseNot());
            }
            return parseComparison();
        }

        Node parseComparison() {
            Node n = parseAdditive();
            skipWhitespace();
            String op = null;
            for (String candidate : new String[]{"==", "!=", "<=", ">=", "<", ">"}) {
                if (s.startsWith(candidate, pos)) {
                    op = candidate;
                    break;
                }
            }
            if (op != null) {
                pos += op.length();
                n = new Binary(op, n, parseAdditive());
            }
            return n;
        }

        Node parseAdditive() {
            Node n = parseMultiplicative();
            while (true) {
                skipWhitespace();
                if (atEnd()) {
                    return n;
                }
                char c = s.charAt(pos);
                if (c == '+' || c == '-') {
                    pos++;
                    n = new Binary(String.valueOf(c), n, parseMultiplicative());
                } else {
                    return n;
                }
            }
        }

        Node parseMultiplicative() {
            Node n = parseUnary();
            while (true) {
                skipWhitespace();
                if (atEnd()) {
                    return n;
                }
                char c = s.charAt(pos);
                if (c == '*' || c == '/') {
                    pos++;
                    n = new Binary(String.valueOf(c), n, parseUnary());
                } else {
                    return n;
                }
            }
        }

        Node parseUnary() {
            skipWhitespace();
            if (!atEnd() && s.charAt(pos) == '-') {
                pos++;
                return new Unary("-", parseUnary());
            }
            return parsePrimary();
        }

        Node parsePrimary() {
            skipWhitespace();
            if (atEnd()) {
                throw new IllegalArgumentException("unexpected end of expression");
            }
            char c = s.charAt(pos);
            if (c == '(') {
                pos++;
                Node n = parseExpression();
                expect(')');
                return n;
            }
            if (c == '"' || c == '\'') {
                return new Literal(parseString(c));
            }
            if (c >= '0' && c <= '9' || (c == '.' && pos + 1 < s.length() && Character.isDigit(s.charAt(pos + 1)))) {
                return parseNumberToken();
            }
            if (Character.isLetter(c) || c == '_') {
                String name = parseIdentifier();
                if ("true".equals(name)) {
                    return new Literal(Boolean.TRUE);
                }
                if ("false".equals(name)) {
                    return new Literal(Boolean.FALSE);
                }
                variables.add(name);
                return new Variable(name);
            }
            throw new IllegalArgumentException("unexpected character '" + c + "' at position " + pos);
        }

        String parseIdentifier() {
            int start = pos;
            while (!atEnd()) {
                char c = s.charAt(pos);
                if (Character.isLetterOrDigit(c) || c == '_' || c == '.') {
                    pos++;
                } else {
                    break;
                }
            }
            return s.substring(start, pos);
        }

        Node parseNumberToken() {
            int start = pos;
            while (!atEnd() && (Character.isDigit(s.charAt(pos)) || s.charAt(pos) == '.')) {
                pos++;
            }
            String token = s.substring(start, pos);
            if (token.indexOf('.') != token.lastIndexOf('.')) {
                throw new IllegalArgumentException("bad number '" + token + "'");
            }
            double d;
            try {
                d = Double.parseDouble(token);
            } catch (NumberFormatException e) {
                throw new IllegalArgumentException("bad number '" + token + "'");
            }
            if (Double.isNaN(d) || Double.isInfinite(d)) {
                throw new IllegalArgumentException("bad number '" + token + "'");
            }
            return new Literal(d);
        }

        String parseString(char quote) {
            pos++; // opening quote
            StringBuilder sb = new StringBuilder();
            while (true) {
                if (atEnd()) {
                    throw new IllegalArgumentException("unterminated string literal");
                }
                char c = s.charAt(pos++);
                if (c == quote) {
                    return sb.toString();
                }
                if (c == '\\') {
                    if (atEnd()) {
                        throw new IllegalArgumentException("unterminated string escape");
                    }
                    char e = s.charAt(pos++);
                    switch (e) {
                        case 'n':
                            sb.append('\n');
                            break;
                        case 't':
                            sb.append('\t');
                            break;
                        case 'r':
                            sb.append('\r');
                            break;
                        case '\\':
                            sb.append('\\');
                            break;
                        case '"':
                            sb.append('"');
                            break;
                        case '\'':
                            sb.append('\'');
                            break;
                        default:
                            throw new IllegalArgumentException("bad string escape '\\" + e + "'");
                    }
                } else {
                    sb.append(c);
                }
            }
        }
    }
}
