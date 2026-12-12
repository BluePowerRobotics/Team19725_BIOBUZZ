package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import com.acmerobotics.roadrunner.Pose2d;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * 把 IR 里的 {@code Map<String,String>} 按 {@link ActionSpec} 解析成强类型（CONTRACT §2.1）。
 *
 * <p>关键能力：任意 {@code number} / {@code int} / {@code pose} 参数的值如果以 {@code '='} 开头，
 * 就走 {@link Expr} 求值，例如 {@code "=@prev.shots - 1"} 或 {@code "=ballCount >= 2"}。</p>
 *
 * <p>典型用法（在 {@link AutoActionRegistry} 的 factory 里）：</p>
 * <pre>
 * Function&lt;ParsedParams, Action&gt; f = new Function&lt;ParsedParams, Action&gt;() {
 *     public Action apply(ParsedParams p) {
 *         return new EatAction(ctx.getSweeper(), p.getLong("durationMs", 2500L));
 *     }
 * };
 * </pre>
 *
 * <p>本类<b>不持有硬件</b>，只做纯数据解析，因此可以在单测里直接构造。</p>
 */
public final class ParsedParams {

    /** 参数解析失败。 */
    public static final class ParamException extends RuntimeException {
        private static final long serialVersionUID = 1L;

        public ParamException(String message) {
            super(message);
        }
    }

    /** 占位值：teamColor 参数写 {@code "TEAM"} 时表示"用程序的队色"。 */
    public static final String TEAM_PLACEHOLDER = "TEAM";

    private final ActionSpec spec;
    private final Map<String, String> raw;
    private final Map<String, Double> signals;
    private final Map<String, Double> prevSignals;
    private final Expr.Resolver resolver;
    private final String defaultTeamColor;

    private ParsedParams(ActionSpec spec, Map<String, String> raw,
                         Map<String, Double> signals, Map<String, Double> prevSignals,
                         String defaultTeamColor) {
        this.spec = spec;
        this.raw = raw == null ? new LinkedHashMap<String, String>() : raw;
        this.signals = signals == null ? new HashMap<String, Double>() : signals;
        this.prevSignals = prevSignals == null ? new HashMap<String, Double>() : prevSignals;
        this.defaultTeamColor = defaultTeamColor == null ? "RED" : defaultTeamColor;

        final Expr.MapResolver mapResolver = new Expr.MapResolver();
        mapResolver.putAll(this.prevSignals);
        mapResolver.putAll(this.signals);
        this.resolver = mapResolver;
    }

    // ==================== 构造 ====================

    /** 不带信号的解析（表达式里引用信号会得到 NaN）。 */
    public static ParsedParams of(ActionSpec spec, Map<String, String> raw) {
        return new ParsedParams(spec, copyOf(raw), null, null, "RED");
    }

    /** 带信号与上一节点快照的完整解析。 */
    public static ParsedParams of(ActionSpec spec, Map<String, String> raw,
                                  Map<String, Double> signals, Map<String, Double> prevSignals,
                                  String defaultTeamColor) {
        return new ParsedParams(spec, copyOf(raw), signals, prevSignals, defaultTeamColor);
    }

    private static Map<String, String> copyOf(Map<String, String> raw) {
        if (raw == null) {
            return new LinkedHashMap<String, String>();
        }
        return new LinkedHashMap<String, String>(raw);
    }

    // ==================== 元信息 ====================

    public ActionSpec spec() {
        return spec;
    }

    /** 原始字符串参数（只读视图）。 */
    public Map<String, String> raw() {
        return Collections.unmodifiableMap(raw);
    }

    public boolean has(String key) {
        return raw.containsKey(key) && raw.get(key) != null;
    }

    /** 原始字符串值；缺省返回 {@code null}。 */
    public String getRaw(String key) {
        return raw.get(key);
    }

    /** 该键是否是一个以 {@code '='} 开头的表达式。 */
    public boolean isExpression(String key) {
        String value = raw.get(key);
        return value != null && value.startsWith("=");
    }

    private ActionSpec.ParamSpec specOf(String key) {
        if (spec == null) {
            return null;
        }
        return spec.paramSpec(key);
    }

    /**
     * 取参数文本：IR 值优先，其次 {@link ActionSpec.ParamSpec#defaultValue}。
     * 都没有则返回 {@code null}。
     */
    private String text(String key) {
        String value = raw.get(key);
        if (value != null && !value.trim().isEmpty()) {
            return value;
        }
        ActionSpec.ParamSpec paramSpec = specOf(key);
        if (paramSpec != null && paramSpec.hasDefault()) {
            return paramSpec.defaultAsString();
        }
        return value;
    }

    // ==================== 数值 ====================

    /**
     * 数值参数。支持 {@code "=expr"} 表达式。
     *
     * @throws ParamException 文本无法解析成数字
     */
    public double getDouble(String key, double fallback) {
        String value = text(key);
        if (value == null || value.trim().isEmpty()) {
            return clampToSpec(key, fallback);
        }
        String trimmed = value.trim();
        double result;
        if (trimmed.startsWith("=")) {
            result = Expr.compileOr(trimmed.substring(1), fallback).eval(resolver);
            if (Double.isNaN(result)) {
                result = fallback;
            }
        } else {
            try {
                result = Double.parseDouble(trimmed);
            } catch (NumberFormatException e) {
                throw new ParamException("参数 " + key + " 期望 number，实际 \"" + value + "\"");
            }
        }
        return clampToSpec(key, result);
    }

    public double getDouble(String key) {
        return getDouble(key, 0.0d);
    }

    public long getLong(String key, long fallback) {
        return (long) Math.rint(getDouble(key, (double) fallback));
    }

    public long getLong(String key) {
        return getLong(key, 0L);
    }

    public int getInt(String key, int fallback) {
        return (int) Math.rint(getDouble(key, (double) fallback));
    }

    public int getInt(String key) {
        return getInt(key, 0);
    }

    /** 按 {@link ActionSpec.ParamSpec#min} / {@link ActionSpec.ParamSpec#max} 夹紧。 */
    private double clampToSpec(String key, double value) {
        ActionSpec.ParamSpec paramSpec = specOf(key);
        if (paramSpec == null) {
            return value;
        }
        double result = value;
        if (paramSpec.min != null) {
            result = Math.max(paramSpec.min.doubleValue(), result);
        }
        if (paramSpec.max != null) {
            result = Math.min(paramSpec.max.doubleValue(), result);
        }
        return result;
    }

    // ==================== 布尔 ====================

    /** 布尔参数。接受 {@code true/false/1/0/yes/no/on/off}；{@code "=expr"} 走表达式。 */
    public boolean getBool(String key, boolean fallback) {
        String value = text(key);
        if (value == null || value.trim().isEmpty()) {
            return fallback;
        }
        String trimmed = value.trim();
        if (trimmed.startsWith("=")) {
            return Expr.compileOr(trimmed.substring(1), fallback ? 1.0d : 0.0d).test(resolver);
        }
        if ("true".equalsIgnoreCase(trimmed) || "1".equals(trimmed)
                || "yes".equalsIgnoreCase(trimmed) || "on".equalsIgnoreCase(trimmed)) {
            return true;
        }
        if ("false".equalsIgnoreCase(trimmed) || "0".equals(trimmed)
                || "no".equalsIgnoreCase(trimmed) || "off".equalsIgnoreCase(trimmed)) {
            return false;
        }
        throw new ParamException("参数 " + key + " 期望 bool，实际 \"" + value + "\"");
    }

    public boolean getBool(String key) {
        return getBool(key, false);
    }

    // ==================== 枚举 ====================

    /**
     * 枚举参数。返回<b>原始大小写</b>的选项字符串（便于 {@code Enum.valueOf}）。
     *
     * @throws ParamException 值不在 {@code options} 里
     */
    public String getEnum(String key, String fallback) {
        String value = text(key);
        if (value == null || value.trim().isEmpty()) {
            return fallback;
        }
        String trimmed = value.trim();
        ActionSpec.ParamSpec paramSpec = specOf(key);
        if (paramSpec != null && paramSpec.options != null && !paramSpec.options.isEmpty()) {
            for (int i = 0; i < paramSpec.options.size(); i++) {
                String option = paramSpec.options.get(i);
                if (option != null && option.equalsIgnoreCase(trimmed)) {
                    return option;
                }
            }
            throw new ParamException("参数 " + key + " 期望 " + paramSpec.options
                    + " 之一，实际 \"" + value + "\"");
        }
        return trimmed;
    }

    public String getEnum(String key) {
        return getEnum(key, "");
    }

    // ==================== 队色 ====================

    /**
     * 队色参数。写 {@code "TEAM"}（或留空）时返回程序默认队色。
     *
     * @return {@code "RED"} 或 {@code "BLUE"}（大写）
     */
    public String getTeamColorName(String key) {
        String value = text(key);
        if (value == null || value.trim().isEmpty()) {
            return defaultTeamColor;
        }
        String trimmed = value.trim();
        if (TEAM_PLACEHOLDER.equalsIgnoreCase(trimmed)) {
            return defaultTeamColor;
        }
        if ("RED".equalsIgnoreCase(trimmed)) {
            return "RED";
        }
        if ("BLUE".equalsIgnoreCase(trimmed)) {
            return "BLUE";
        }
        throw new ParamException("参数 " + key + " 期望 RED/BLUE/TEAM，实际 \"" + value + "\"");
    }

    /** 队色参数 → {@code TeamColor} 枚举。 */
    public org.firstinspires.ftc.teamcode.Parameter.TeamColor getTeamColor(String key) {
        return parseTeamColor(getTeamColorName(key), defaultTeamColor);
    }

    /** 程序默认队色 → {@code TeamColor}。 */
    public org.firstinspires.ftc.teamcode.Parameter.TeamColor defaultTeamColor() {
        return parseTeamColor(defaultTeamColor, "RED");
    }

    /** 把 {@code "RED"} / {@code "BLUE"} 转成枚举，未知回退。 */
    public static org.firstinspires.ftc.teamcode.Parameter.TeamColor parseTeamColor(
            String name, String fallback) {
        if ("BLUE".equalsIgnoreCase(name)) {
            return org.firstinspires.ftc.teamcode.Parameter.TeamColor.BLUE;
        }
        if ("RED".equalsIgnoreCase(name)) {
            return org.firstinspires.ftc.teamcode.Parameter.TeamColor.RED;
        }
        return "BLUE".equalsIgnoreCase(fallback)
                ? org.firstinspires.ftc.teamcode.Parameter.TeamColor.BLUE
                : org.firstinspires.ftc.teamcode.Parameter.TeamColor.RED;
    }

    // ==================== 位姿 ====================

    /**
     * 位姿参数。接受三种写法：
     * <ul>
     *   <li>{@code "12.5,-24,90"} —— 逗号/分号分隔，heading 单位<b>度</b>；</li>
     *   <li>{@code "[12.5,-24,90]"} —— 带方括号；</li>
     *   <li>{@code "={x:12.5,y:-24,heading:90}"} —— 表达式/对象风格（也接受 {@code x=..;y=..}）。</li>
     * </ul>
     * 缺省值来自 {@link ActionSpec.ParamSpec#defaultValue}（{@code double[]{x,y,headingDeg}}）。
     */
    public Pose2d getPose(String key, Pose2d fallback) {
        double[] values = getPoseArray(key);
        if (values == null) {
            return fallback;
        }
        return new Pose2d(values[0], values[1], Math.toRadians(values[2]));
    }

    public Pose2d getPose(String key) {
        return getPose(key, new Pose2d(0.0d, 0.0d, 0.0d));
    }

    /** 位姿参数的原始三元组 {@code [x, y, headingDeg]}；取不到返回 {@code null}。 */
    public double[] getPoseArray(String key) {
        String value = text(key);
        if (value == null || value.trim().isEmpty()) {
            return null;
        }
        String trimmed = value.trim();
        if (trimmed.startsWith("=")) {
            trimmed = trimmed.substring(1).trim();
        }
        double[] parsed = parseTriple(trimmed);
        if (parsed != null) {
            return parsed;
        }
        throw new ParamException("参数 " + key + " 期望 pose（x,y,headingDeg），实际 \"" + value + "\"");
    }

    /** 解析 {@code "x,y,h"} / {@code "[x,y,h]"} / {@code "{x:..,y:..,heading:..}"}。 */
    private static double[] parseTriple(String text) {
        if (text == null || text.isEmpty()) {
            return null;
        }
        String body = text.trim();
        if (body.startsWith("[") && body.endsWith("]")) {
            body = body.substring(1, body.length() - 1);
        } else if (body.startsWith("{") && body.endsWith("}")) {
            body = body.substring(1, body.length() - 1);
        }

        // 先试"对象风格"：含 ':' 或 '='
        if (body.indexOf(':') >= 0 || body.indexOf('=') >= 0) {
            Double x = null;
            Double y = null;
            Double heading = null;
            String[] pairs = body.split("[,;]");
            for (int i = 0; i < pairs.length; i++) {
                String pair = pairs[i].trim();
                if (pair.isEmpty()) {
                    continue;
                }
                int sep = pair.indexOf(':');
                if (sep < 0) {
                    sep = pair.indexOf('=');
                }
                if (sep < 0) {
                    continue;
                }
                String name = pair.substring(0, sep).trim().toLowerCase(java.util.Locale.US);
                String rawValue = pair.substring(sep + 1).trim();
                double number = parseOrNaN(rawValue);
                if ("x".equals(name)) {
                    x = Double.valueOf(number);
                } else if ("y".equals(name)) {
                    y = Double.valueOf(number);
                } else if ("h".equals(name) || "heading".equals(name) || "theta".equals(name)) {
                    heading = Double.valueOf(number);
                }
            }
            if (x != null && y != null) {
                return new double[]{x.doubleValue(), y.doubleValue(),
                        heading == null ? 0.0d : heading.doubleValue()};
            }
            return null;
        }

        // 逗号/分号/空格分隔
        String[] parts = body.split("[,;\\s]+");
        List<Double> numbers = new ArrayList<Double>();
        for (int i = 0; i < parts.length; i++) {
            String part = parts[i].trim();
            if (part.isEmpty()) {
                continue;
            }
            double number = parseOrNaN(part);
            if (!Double.isNaN(number)) {
                numbers.add(Double.valueOf(number));
            }
        }
        if (numbers.size() < 2) {
            return null;
        }
        return new double[]{numbers.get(0).doubleValue(), numbers.get(1).doubleValue(),
                numbers.size() > 2 ? numbers.get(2).doubleValue() : 0.0d};
    }

    private static double parseOrNaN(String text) {
        try {
            return Double.parseDouble(text);
        } catch (NumberFormatException e) {
            return Double.NaN;
        }
    }

    // ==================== 位姿列表 ====================

    /**
     * 位姿列表参数。接受 {@code "[[0,0,0],[10,20,90]]"} 或
     * {@code "0,0,0; 10,20,90"}（分号分段）。
     */
    public List<Pose2d> getPoseList(String key) {
        String value = text(key);
        if (value == null || value.trim().isEmpty()) {
            return new ArrayList<Pose2d>();
        }
        String trimmed = value.trim();
        if (trimmed.startsWith("=")) {
            trimmed = trimmed.substring(1).trim();
        }
        List<Pose2d> result = new ArrayList<Pose2d>();
        if (trimmed.startsWith("[[") || trimmed.startsWith("[[")) {
            // [[x,y,h],[x,y,h]]
            String body = trimmed.substring(1, trimmed.length() - 1);
            int depth = 0;
            int start = -1;
            for (int i = 0; i < body.length(); i++) {
                char c = body.charAt(i);
                if (c == '[') {
                    if (depth == 0) {
                        start = i;
                    }
                    depth++;
                } else if (c == ']') {
                    depth--;
                    if (depth == 0 && start >= 0) {
                        double[] triple = parseTriple(body.substring(start, i + 1));
                        if (triple != null) {
                            result.add(new Pose2d(triple[0], triple[1], Math.toRadians(triple[2])));
                        }
                        start = -1;
                    }
                }
            }
            return result;
        }
        String[] chunks = trimmed.split(";");
        for (int i = 0; i < chunks.length; i++) {
            double[] triple = parseTriple(chunks[i]);
            if (triple != null) {
                result.add(new Pose2d(triple[0], triple[1], Math.toRadians(triple[2])));
            }
        }
        return result;
    }

    // ==================== 字符串 ====================

    /** 字符串参数（支持 {@code "=expr"}，求值后按整数/小数格式化）。 */
    public String getString(String key, String fallback) {
        String value = text(key);
        if (value == null) {
            return fallback;
        }
        String trimmed = value.trim();
        if (trimmed.startsWith("=")) {
            double result = Expr.compileOr(trimmed.substring(1), Double.NaN).eval(resolver);
            if (Double.isNaN(result)) {
                return fallback;
            }
            return Json.numberToString(result);
        }
        return value;
    }

    public String getString(String key) {
        return getString(key, "");
    }

    // ==================== 校验 ====================

    /**
     * 校验必填参数是否齐备。
     *
     * @return 缺失的键列表（空 = 通过）
     */
    public List<String> missingRequired() {
        List<String> missing = new ArrayList<String>();
        if (spec == null || spec.params == null) {
            return missing;
        }
        for (int i = 0; i < spec.params.size(); i++) {
            ActionSpec.ParamSpec paramSpec = spec.params.get(i);
            if (paramSpec == null) {
                continue;
            }
            boolean required = paramSpec.required || !paramSpec.hasDefault();
            if (required && (raw.get(paramSpec.key) == null || raw.get(paramSpec.key).trim().isEmpty())) {
                missing.add(paramSpec.key);
            }
        }
        return missing;
    }

    @Override
    public String toString() {
        return "ParsedParams{" + (spec == null ? "?" : spec.id) + " " + raw + "}";
    }
}
