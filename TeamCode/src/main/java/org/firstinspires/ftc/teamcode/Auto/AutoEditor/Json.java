package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * 极简 JSON 解析 / 序列化实现（零第三方依赖）。
 *
 * <p>为什么不用 Gson：TeamCode 的编译期 classpath（{@code build.dependencies.gradle}）里
 * 只有 8 个 org.firstinspires.ftc AAR + androidx.appcompat + roadrunner + dashboard + ejml，
 * 这些构件里都<b>没有</b> {@code com.google.gson}。FTC App 运行时确实带 Gson（
 * {@code FtcWebSocketMessage} 内部就在用），但它没有作为 TeamCode 的可编译依赖暴露出来，
 * 所以这里自带一份最小实现。</p>
 *
 * <p>支持标准 JSON：object / array / string / number / true / false / null。
 * 数字统一用 {@code double} 存储；整数值在序列化时输出为整数形式（{@code 4} 而不是 {@code 4.0}）。</p>
 *
 * <p>用法：</p>
 * <pre>
 * Json.Value root = Json.parse(text);
 * String name = root.get("name").asString("untitled");
 * Json.Value obj = Json.obj().put("version", 1).put("name", "demo");
 * String out = obj.toString();
 * </pre>
 */
public final class Json {

    private Json() {
    }

    /** JSON 语法错误。 */
    public static final class JsonException extends RuntimeException {
        private static final long serialVersionUID = 1L;

        public JsonException(String message) {
            super(message);
        }
    }

    // ==================== 解析 ====================

    /**
     * 解析一段 JSON 文本。空串 / {@code null} 返回 {@link Value#NULL}。
     *
     * @throws JsonException 语法错误
     */
    public static Value parse(String text) {
        if (text == null) {
            return Value.NULL;
        }
        String trimmed = text.trim();
        if (trimmed.isEmpty()) {
            return Value.NULL;
        }
        Parser parser = new Parser(trimmed);
        Value value = parser.parseValue();
        parser.skipWhitespace();
        if (!parser.atEnd()) {
            throw new JsonException("JSON 尾部有多余内容，位置 " + parser.position());
        }
        return value;
    }

    /** 解析失败时返回 {@code fallback}，不抛异常。 */
    public static Value parseOr(String text, Value fallback) {
        try {
            return parse(text);
        } catch (RuntimeException e) {
            return fallback == null ? Value.NULL : fallback;
        }
    }

    /** 建一个空 object。 */
    public static Value obj() {
        return Value.object();
    }

    /** 建一个空 array。 */
    public static Value arr() {
        return Value.array();
    }

    public static Value of(String value) {
        return Value.of(value);
    }

    public static Value of(double value) {
        return Value.of(value);
    }

    public static Value of(long value) {
        return Value.of(value);
    }

    public static Value of(boolean value) {
        return Value.of(value);
    }

    // ==================== 值 ====================

    /**
     * 一个 JSON 值。不可变类型（null/bool/number/string）在构造后只读；
     * object / array 支持 {@link #put} / {@link #add} 追加。
     */
    public static final class Value {

        public enum Type {
            NULL, BOOLEAN, NUMBER, STRING, ARRAY, OBJECT
        }

        public static final Value NULL = new Value(Type.NULL);
        public static final Value TRUE = new Value(Type.BOOLEAN, true);
        public static final Value FALSE = new Value(Type.BOOLEAN, false);

        private final Type type;
        private final boolean booleanValue;
        private final double numberValue;
        private final String stringValue;
        private final List<Value> arrayValue;
        private final Map<String, Value> objectValue;

        private Value(Type type) {
            this(type, false, 0.0d, null, null, null);
        }

        private Value(Type type, boolean booleanValue) {
            this(type, booleanValue, 0.0d, null, null, null);
        }

        private Value(Type type, double numberValue) {
            this(type, false, numberValue, null, null, null);
        }

        private Value(Type type, String stringValue) {
            this(type, false, 0.0d, stringValue, null, null);
        }

        private Value(Type type, List<Value> arrayValue) {
            this(type, false, 0.0d, null, arrayValue, null);
        }

        private Value(Type type, Map<String, Value> objectValue) {
            this(type, false, 0.0d, null, null, objectValue);
        }

        private Value(Type type, boolean booleanValue, double numberValue, String stringValue,
                      List<Value> arrayValue, Map<String, Value> objectValue) {
            this.type = type;
            this.booleanValue = booleanValue;
            this.numberValue = numberValue;
            this.stringValue = stringValue;
            this.arrayValue = arrayValue;
            this.objectValue = objectValue;
        }

        static Value object() {
            return new Value(Type.OBJECT, new LinkedHashMap<String, Value>());
        }

        static Value array() {
            return new Value(Type.ARRAY, new ArrayList<Value>());
        }

        public static Value of(String value) {
            return value == null ? NULL : new Value(Type.STRING, value);
        }

        public static Value of(double value) {
            if (Double.isNaN(value) || Double.isInfinite(value)) {
                return new Value(Type.NUMBER, 0.0d);
            }
            return new Value(Type.NUMBER, value);
        }

        public static Value of(long value) {
            return new Value(Type.NUMBER, (double) value);
        }

        public static Value of(boolean value) {
            return value ? TRUE : FALSE;
        }

        // ---------- 查询 ----------

        public Type getType() {
            return type;
        }

        public boolean isNull() {
            return type == Type.NULL;
        }

        public boolean isObject() {
            return type == Type.OBJECT;
        }

        public boolean isArray() {
            return type == Type.ARRAY;
        }

        public boolean isNumber() {
            return type == Type.NUMBER;
        }

        public boolean isString() {
            return type == Type.STRING;
        }

        public boolean isBoolean() {
            return type == Type.BOOLEAN;
        }

        /** object 的键集合；非 object 返回空集合。 */
        public Iterable<String> keys() {
            if (type != Type.OBJECT) {
                return new ArrayList<String>();
            }
            return objectValue.keySet();
        }

        /** object 的键值对；非 object 返回空 Map。 */
        public Map<String, Value> asObject() {
            if (type != Type.OBJECT) {
                return new LinkedHashMap<String, Value>();
            }
            return objectValue;
        }

        /** array 的元素；非 array 返回空 List。 */
        public List<Value> asArray() {
            if (type != Type.ARRAY) {
                return new ArrayList<Value>();
            }
            return arrayValue;
        }

        /** object 里是否有该键（且值不是 null）。 */
        public boolean has(String key) {
            return type == Type.OBJECT && key != null
                    && objectValue.containsKey(key) && !objectValue.get(key).isNull();
        }

        /**
         * 取 object 的成员。不存在 / 非 object / 值为 null 时返回 {@link #NULL}，
         * 因此可以安全链式调用 {@code root.get("a").get("b")}。
         */
        public Value get(String key) {
            if (type != Type.OBJECT || key == null) {
                return NULL;
            }
            Value value = objectValue.get(key);
            return value == null ? NULL : value;
        }

        /** 取 array 的第 index 个元素，越界返回 {@link #NULL}。 */
        public Value get(int index) {
            if (type != Type.ARRAY || index < 0 || index >= arrayValue.size()) {
                return NULL;
            }
            Value value = arrayValue.get(index);
            return value == null ? NULL : value;
        }

        /** object 的成员数 / array 的元素数；其它类型返回 0。 */
        public int size() {
            if (type == Type.OBJECT) {
                return objectValue.size();
            }
            if (type == Type.ARRAY) {
                return arrayValue.size();
            }
            return 0;
        }

        public String asString() {
            return asString("");
        }

        public String asString(String fallback) {
            switch (type) {
                case STRING:
                    return stringValue;
                case NUMBER:
                    return numberToString(numberValue);
                case BOOLEAN:
                    return booleanValue ? "true" : "false";
                case NULL:
                default:
                    return fallback;
            }
        }

        public double asDouble() {
            return asDouble(0.0d);
        }

        public double asDouble(double fallback) {
            switch (type) {
                case NUMBER:
                    return numberValue;
                case BOOLEAN:
                    return booleanValue ? 1.0d : 0.0d;
                case STRING:
                    try {
                        return Double.parseDouble(stringValue.trim());
                    } catch (RuntimeException e) {
                        return fallback;
                    }
                case NULL:
                default:
                    return fallback;
            }
        }

        public long asLong() {
            return asLong(0L);
        }

        public long asLong(long fallback) {
            if (type == Type.NUMBER) {
                return (long) Math.rint(numberValue);
            }
            if (type == Type.STRING) {
                try {
                    return (long) Math.rint(Double.parseDouble(stringValue.trim()));
                } catch (RuntimeException e) {
                    return fallback;
                }
            }
            if (type == Type.BOOLEAN) {
                return booleanValue ? 1L : 0L;
            }
            return fallback;
        }

        public int asInt() {
            return asInt(0);
        }

        public int asInt(int fallback) {
            return (int) asLong(fallback);
        }

        public boolean asBoolean() {
            return asBoolean(false);
        }

        public boolean asBoolean(boolean fallback) {
            switch (type) {
                case BOOLEAN:
                    return booleanValue;
                case NUMBER:
                    return numberValue != 0.0d;
                case STRING:
                    return "true".equalsIgnoreCase(stringValue.trim());
                case NULL:
                default:
                    return fallback;
            }
        }

        // ---------- 构造 ----------

        /** object 追加/覆盖一个成员。返回 this 便于链式调用。非 object 时抛异常。 */
        public Value put(String key, Value value) {
            requireType(Type.OBJECT, "put");
            objectValue.put(key, value == null ? NULL : value);
            return this;
        }

        public Value put(String key, String value) {
            return put(key, of(value));
        }

        public Value put(String key, double value) {
            return put(key, of(value));
        }

        public Value put(String key, long value) {
            return put(key, of(value));
        }

        public Value put(String key, boolean value) {
            return put(key, of(value));
        }

        /** array 追加一个元素。返回 this 便于链式调用。非 array 时抛异常。 */
        public Value add(Value value) {
            requireType(Type.ARRAY, "add");
            arrayValue.add(value == null ? NULL : value);
            return this;
        }

        public Value add(String value) {
            return add(of(value));
        }

        public Value add(double value) {
            return add(of(value));
        }

        public Value add(long value) {
            return add(of(value));
        }

        public Value add(boolean value) {
            return add(of(value));
        }

        private void requireType(Type expected, String operation) {
            if (type != expected) {
                throw new JsonException("JSON 类型错误：对 " + type + " 调用 " + operation
                        + "，期望 " + expected);
            }
        }

        // ---------- 序列化 ----------

        @Override
        public String toString() {
            StringBuilder sb = new StringBuilder(64);
            write(sb, false, 0);
            return sb.toString();
        }

        /** 带缩进的漂亮输出。 */
        public String toPrettyString() {
            StringBuilder sb = new StringBuilder(256);
            write(sb, true, 0);
            return sb.toString();
        }

        private void write(StringBuilder sb, boolean pretty, int depth) {
            switch (type) {
                case NULL:
                    sb.append("null");
                    break;
                case BOOLEAN:
                    sb.append(booleanValue ? "true" : "false");
                    break;
                case NUMBER:
                    sb.append(numberToString(numberValue));
                    break;
                case STRING:
                    writeEscaped(sb, stringValue);
                    break;
                case ARRAY: {
                    if (arrayValue.isEmpty()) {
                        sb.append("[]");
                        break;
                    }
                    sb.append('[');
                    for (int i = 0; i < arrayValue.size(); i++) {
                        if (i > 0) {
                            sb.append(',');
                        }
                        newlineIndent(sb, pretty, depth + 1);
                        arrayValue.get(i).write(sb, pretty, depth + 1);
                    }
                    newlineIndent(sb, pretty, depth);
                    sb.append(']');
                    break;
                }
                case OBJECT: {
                    if (objectValue.isEmpty()) {
                        sb.append("{}");
                        break;
                    }
                    sb.append('{');
                    boolean first = true;
                    for (Map.Entry<String, Value> entry : objectValue.entrySet()) {
                        if (!first) {
                            sb.append(',');
                        }
                        first = false;
                        newlineIndent(sb, pretty, depth + 1);
                        writeEscaped(sb, entry.getKey());
                        sb.append(':');
                        if (pretty) {
                            sb.append(' ');
                        }
                        Value value = entry.getValue();
                        (value == null ? NULL : value).write(sb, pretty, depth + 1);
                    }
                    newlineIndent(sb, pretty, depth);
                    sb.append('}');
                    break;
                }
                default:
                    sb.append("null");
                    break;
            }
        }

        private static void newlineIndent(StringBuilder sb, boolean pretty, int depth) {
            if (!pretty) {
                return;
            }
            sb.append('\n');
            for (int i = 0; i < depth; i++) {
                sb.append("  ");
            }
        }
    }

    // ==================== 内部工具 ====================

    /** 数字 → JSON 文本。整数值输出为整数形式，避免 {@code 4.0} 这种噪音。 */
    public static String numberToString(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return "0";
        }
        if (value == Math.rint(value) && Math.abs(value) < 1.0e15d) {
            return Long.toString((long) value);
        }
        return Double.toString(value);
    }

    /** 把字符串按 JSON 规则转义（含首尾引号）写入 sb。 */
    public static void writeEscaped(StringBuilder sb, String text) {
        sb.append('"');
        if (text != null) {
            for (int i = 0; i < text.length(); i++) {
                char c = text.charAt(i);
                switch (c) {
                    case '"':
                        sb.append("\\\"");
                        break;
                    case '\\':
                        sb.append("\\\\");
                        break;
                    case '\b':
                        sb.append("\\b");
                        break;
                    case '\f':
                        sb.append("\\f");
                        break;
                    case '\n':
                        sb.append("\\n");
                        break;
                    case '\r':
                        sb.append("\\r");
                        break;
                    case '\t':
                        sb.append("\\t");
                        break;
                    default:
                        if (c < 0x20 || c == 0x7f) {
                            sb.append("\\u");
                            String hex = Integer.toHexString(c);
                            for (int pad = hex.length(); pad < 4; pad++) {
                                sb.append('0');
                            }
                            sb.append(hex);
                        } else {
                            sb.append(c);
                        }
                        break;
                }
            }
        }
        sb.append('"');
    }

    /** 字符串转义（不带引号）。 */
    public static String escape(String text) {
        StringBuilder sb = new StringBuilder(text == null ? 0 : text.length() + 8);
        writeEscaped(sb, text);
        return sb.toString();
    }

    // ==================== 递归下降解析器 ====================

    private static final class Parser {

        private final String text;
        private int pos;

        Parser(String text) {
            this.text = text;
            this.pos = 0;
        }

        int position() {
            return pos;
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
                throw new JsonException("JSON 意外结束");
            }
            return text.charAt(pos);
        }

        private void expect(char expected) {
            if (pos >= text.length() || text.charAt(pos) != expected) {
                throw new JsonException("JSON 位置 " + pos + " 期望 '" + expected + "'，实际 "
                        + (pos >= text.length() ? "EOF" : String.valueOf(text.charAt(pos))));
            }
            pos++;
        }

        Value parseValue() {
            skipWhitespace();
            char c = peek();
            switch (c) {
                case '{':
                    return parseObject();
                case '[':
                    return parseArray();
                case '"':
                    return Value.of(parseString());
                case 't':
                    expectLiteral("true");
                    return Value.TRUE;
                case 'f':
                    expectLiteral("false");
                    return Value.FALSE;
                case 'n':
                    expectLiteral("null");
                    return Value.NULL;
                default:
                    return parseNumber();
            }
        }

        private void expectLiteral(String literal) {
            if (!text.startsWith(literal, pos)) {
                throw new JsonException("JSON 位置 " + pos + " 期望字面量 " + literal);
            }
            pos += literal.length();
        }

        private Value parseObject() {
            expect('{');
            Value result = Value.object();
            skipWhitespace();
            if (pos < text.length() && text.charAt(pos) == '}') {
                pos++;
                return result;
            }
            while (true) {
                skipWhitespace();
                String key = parseString();
                skipWhitespace();
                expect(':');
                Value value = parseValue();
                result.put(key, value);
                skipWhitespace();
                char c = peek();
                if (c == ',') {
                    pos++;
                    continue;
                }
                if (c == '}') {
                    pos++;
                    return result;
                }
                throw new JsonException("JSON 位置 " + pos + " object 期望 ',' 或 '}'，实际 " + c);
            }
        }

        private Value parseArray() {
            expect('[');
            Value result = Value.array();
            skipWhitespace();
            if (pos < text.length() && text.charAt(pos) == ']') {
                pos++;
                return result;
            }
            while (true) {
                result.add(parseValue());
                skipWhitespace();
                char c = peek();
                if (c == ',') {
                    pos++;
                    continue;
                }
                if (c == ']') {
                    pos++;
                    return result;
                }
                throw new JsonException("JSON 位置 " + pos + " array 期望 ',' 或 ']'，实际 " + c);
            }
        }

        private String parseString() {
            expect('"');
            StringBuilder sb = new StringBuilder(32);
            while (true) {
                if (pos >= text.length()) {
                    throw new JsonException("JSON 字符串未闭合");
                }
                char c = text.charAt(pos++);
                if (c == '"') {
                    return sb.toString();
                }
                if (c != '\\') {
                    sb.append(c);
                    continue;
                }
                if (pos >= text.length()) {
                    throw new JsonException("JSON 转义未完成");
                }
                char esc = text.charAt(pos++);
                switch (esc) {
                    case '"':
                        sb.append('"');
                        break;
                    case '\\':
                        sb.append('\\');
                        break;
                    case '/':
                        sb.append('/');
                        break;
                    case 'b':
                        sb.append('\b');
                        break;
                    case 'f':
                        sb.append('\f');
                        break;
                    case 'n':
                        sb.append('\n');
                        break;
                    case 'r':
                        sb.append('\r');
                        break;
                    case 't':
                        sb.append('\t');
                        break;
                    case 'u': {
                        if (pos + 4 > text.length()) {
                            throw new JsonException("JSON \\u 转义不完整");
                        }
                        String hex = text.substring(pos, pos + 4);
                        pos += 4;
                        try {
                            sb.append((char) Integer.parseInt(hex, 16));
                        } catch (NumberFormatException e) {
                            throw new JsonException("JSON \\u 转义非法：" + hex);
                        }
                        break;
                    }
                    default:
                        throw new JsonException("JSON 非法转义 \\" + esc);
                }
            }
        }

        private Value parseNumber() {
            int start = pos;
            if (pos < text.length() && (text.charAt(pos) == '-' || text.charAt(pos) == '+')) {
                pos++;
            }
            while (pos < text.length()) {
                char c = text.charAt(pos);
                if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E'
                        || c == '+' || c == '-') {
                    pos++;
                } else {
                    break;
                }
            }
            if (start == pos) {
                throw new JsonException("JSON 位置 " + start + " 不是合法值");
            }
            String token = text.substring(start, pos);
            try {
                return Value.of(Double.parseDouble(token));
            } catch (NumberFormatException e) {
                throw new JsonException("JSON 数字非法：" + token);
            }
        }
    }
}
