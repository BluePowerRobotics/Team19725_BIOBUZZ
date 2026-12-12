package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import com.acmerobotics.roadrunner.Action;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

/**
 * 一个可注册动作的元数据 + 构造工厂（CONTRACT §2）。
 *
 * <p>{@link #factory} 是 {@code Function<ParsedParams, Action>} 而不是反射构造，
 * 因为真实 Action 的构造依赖单例与硬件（{@code RobotPosition.getInstance()}、
 * {@code Sweeper}、{@code Turret}），这些由 {@link AutoContext} 注入。</p>
 *
 * <p>关键约束（README §3.1 / R7）：<b>每次投递都要调用一次 factory 新建实例</b>，
 * 因为 {@code ActionRunner.add()} 对同一实例重复入队会直接跳过。</p>
 */
public class ActionSpec {

    /** 参数类型（CONTRACT §2.1）。 */
    public enum ParamType {
        NUMBER("number"),
        INT("int"),
        BOOL("bool"),
        ENUM("enum"),
        POSE("pose"),
        POSE_LIST("poseList"),
        TEAM_COLOR("teamColor"),
        STRING("string");

        public final String wireName;

        ParamType(String wireName) {
            this.wireName = wireName;
        }

        public static ParamType fromWire(String wire) {
            if (wire != null) {
                for (ParamType type : values()) {
                    if (type.wireName.equalsIgnoreCase(wire.trim())) {
                        return type;
                    }
                }
            }
            return STRING;
        }

        @Override
        public String toString() {
            return wireName;
        }
    }

    /** 时长模型（CONTRACT §2.2）。 */
    public enum DurKind {
        FIXED("fixed"), ESTIMATED("estimated"), OPEN("open");

        public final String wireName;

        DurKind(String wireName) {
            this.wireName = wireName;
        }

        @Override
        public String toString() {
            return wireName;
        }
    }

    /**
     * 一个参数的 schema（CONTRACT §2 的 {@code params[]} 元素）。
     *
     * <pre>
     * { "key": "leadMs", "label": "前摇", "type": "number",
     *   "default": 0, "unit": "ms", "min": 0, "max": 3000, "group": "timing" }
     * </pre>
     */
    public static class ParamSpec {

        /** 参数键（IR 里 {@code params} 的键名）。 */
        public String key;

        /** UI 显示名。 */
        public String label;

        /** 类型。 */
        public ParamType type = ParamType.NUMBER;

        /**
         * 默认值。
         *
         * <p>用 {@code Object} 而不是 {@code double}，是为了同时装 {@code Boolean}、
         * {@code String}（enum / teamColor）、{@code double[]}（pose）。</p>
         */
        public Object defaultValue;

        /** 单位（如 {@code "ms"} / {@code "in"} / {@code "deg"}），可为空。 */
        public String unit;

        /** 数值下界，{@code null} 表示不限。 */
        public Double min;

        /** 数值上界，{@code null} 表示不限。 */
        public Double max;

        /** {@link ParamType#ENUM} 的候选值。 */
        public List<String> options;

        /** UI 分组（{@code "main"} / {@code "timing"} / ...）。 */
        public String group = "main";

        /** 是否必填（无默认值时必须由 IR 提供）。 */
        public boolean required;

        public ParamSpec() {
        }

        public ParamSpec(String key, String label, ParamType type, Object defaultValue) {
            this.key = key;
            this.label = label;
            this.type = type == null ? ParamType.NUMBER : type;
            this.defaultValue = defaultValue;
        }

        // ---------- 链式配置 ----------

        public ParamSpec unit(String unit) {
            this.unit = unit;
            return this;
        }

        public ParamSpec range(double min, double max) {
            this.min = Double.valueOf(min);
            this.max = Double.valueOf(max);
            return this;
        }

        public ParamSpec group(String group) {
            this.group = group;
            return this;
        }

        public ParamSpec options(String... values) {
            this.options = new ArrayList<String>();
            if (values != null) {
                for (int i = 0; i < values.length; i++) {
                    this.options.add(values[i]);
                }
            }
            return this;
        }

        public ParamSpec required() {
            this.required = true;
            return this;
        }

        // ---------- 便捷工厂 ----------

        public static ParamSpec number(String key, String label, double defaultValue) {
            return new ParamSpec(key, label, ParamType.NUMBER, Double.valueOf(defaultValue));
        }

        public static ParamSpec integer(String key, String label, int defaultValue) {
            return new ParamSpec(key, label, ParamType.INT, Integer.valueOf(defaultValue));
        }

        public static ParamSpec bool(String key, String label, boolean defaultValue) {
            return new ParamSpec(key, label, ParamType.BOOL, Boolean.valueOf(defaultValue));
        }

        public static ParamSpec enumOf(String key, String label, String defaultValue, String... options) {
            ParamSpec spec = new ParamSpec(key, label, ParamType.ENUM, defaultValue);
            return spec.options(options);
        }

        /** pose 默认值用 {@code double[]{x, y, heading}} 表示。 */
        public static ParamSpec pose(String key, String label, double x, double y, double headingDeg) {
            return new ParamSpec(key, label, ParamType.POSE, new double[]{x, y, headingDeg});
        }

        public static ParamSpec teamColor(String key, String label) {
            return new ParamSpec(key, label, ParamType.TEAM_COLOR, "TEAM");
        }

        // ---------- 查询 ----------

        public boolean hasDefault() {
            return defaultValue != null;
        }

        /** 本参数的 JSON 表示（{@code params[]} 的一个元素）。 */
        public Json.Value toJson() {
            return paramToJson(this);
        }

        /** 默认值的字符串形式（写进 IR 时用）。 */
        public String defaultAsString() {
            if (defaultValue == null) {
                return "";
            }
            if (defaultValue instanceof double[]) {
                double[] pose = (double[]) defaultValue;
                StringBuilder sb = new StringBuilder(32);
                sb.append('[');
                for (int i = 0; i < pose.length; i++) {
                    if (i > 0) {
                        sb.append(',');
                    }
                    sb.append(Json.numberToString(pose[i]));
                }
                return sb.append(']').toString();
            }
            if (defaultValue instanceof Boolean) {
                return ((Boolean) defaultValue).booleanValue() ? "true" : "false";
            }
            if (defaultValue instanceof Number) {
                return Json.numberToString(((Number) defaultValue).doubleValue());
            }
            return String.valueOf(defaultValue);
        }

        @Override
        public String toString() {
            return "ParamSpec{" + key + ":" + type + "=" + defaultAsString() + "}";
        }
    }

    // ==================== ActionSpec 本体 ====================

    /** 动作 id，如 {@code "shoot.autoAim"}，全局唯一。 */
    public String id;

    /** UI 显示名。 */
    public String name;

    /** 分类 id（{@code shoot} / {@code motion} / {@code intake} / {@code system}）。 */
    public String category = "system";

    /** 实现类全名（文档用，便于人工溯源）。 */
    public String impl;

    /** 说明文本。 */
    public String doc = "";

    /** 时长模型。 */
    public DurKind durationKind = DurKind.OPEN;

    /** {@link DurKind#FIXED} / {@link DurKind#ESTIMATED} 的估算毫秒。 */
    public long estimateMs;

    /** 超时兜底毫秒；{@code <= 0} 表示没有超时边。 */
    public long timeoutMs;

    /** 参数 schema。 */
    public List<ParamSpec> params = new ArrayList<ParamSpec>();

    /** 读取的信号（文档用，如 {@code pose} / {@code ballCount}）。 */
    public List<String> reads = new ArrayList<String>();

    /** 写入的子系统（文档用，如 {@code turret} / {@code sweeper}）。 */
    public List<String> writes = new ArrayList<String>();

    /** 构造工厂：解析后的参数 → 新的 Action 实例。 */
    public Function<ParsedParams, Action> factory;

    public ActionSpec() {
    }

    public ActionSpec(String id, String name, String category,
                      Function<ParsedParams, Action> factory) {
        this.id = id;
        this.name = name;
        this.category = category == null ? "system" : category;
        this.factory = factory;
    }

    // ---------- 链式配置 ----------

    public ActionSpec impl(Class<?> clazz) {
        this.impl = clazz == null ? null : clazz.getName();
        return this;
    }

    public ActionSpec doc(String doc) {
        this.doc = doc == null ? "" : doc;
        return this;
    }

    public ActionSpec duration(DurKind kind, long estimateMs, long timeoutMs) {
        this.durationKind = kind == null ? DurKind.OPEN : kind;
        this.estimateMs = estimateMs;
        this.timeoutMs = timeoutMs;
        return this;
    }

    public ActionSpec param(ParamSpec spec) {
        if (params == null) {
            params = new ArrayList<ParamSpec>();
        }
        params.add(spec);
        return this;
    }

    public ActionSpec reads(String... signals) {
        if (reads == null) {
            reads = new ArrayList<String>();
        }
        if (signals != null) {
            for (int i = 0; i < signals.length; i++) {
                reads.add(signals[i]);
            }
        }
        return this;
    }

    public ActionSpec writes(String... subsystems) {
        if (writes == null) {
            writes = new ArrayList<String>();
        }
        if (subsystems != null) {
            for (int i = 0; i < subsystems.length; i++) {
                writes.add(subsystems[i]);
            }
        }
        return this;
    }

    // ---------- 查询 ----------

    public ParamSpec paramSpec(String key) {
        if (params == null || key == null) {
            return null;
        }
        for (int i = 0; i < params.size(); i++) {
            ParamSpec spec = params.get(i);
            if (spec != null && key.equals(spec.key)) {
                return spec;
            }
        }
        return null;
    }

    /** 有 factory 且 id 非空才算可用。 */
    public boolean isUsable() {
        return factory != null && id != null && !id.trim().isEmpty();
    }

    // ---------- JSON（CONTRACT §2） ----------

    /** 本 spec 的 JSON 表示（{@code actions[]} 的一个元素）。 */
    public Json.Value toJson() {
        Json.Value json = Json.obj();
        json.put("id", id == null ? "" : id);
        json.put("name", name == null ? id : name);
        json.put("category", category == null ? "system" : category);
        json.put("impl", impl == null ? "" : impl);
        json.put("doc", doc == null ? "" : doc);

        Json.Value duration = Json.obj();
        duration.put("kind", durationKind == null ? "open" : durationKind.wireName);
        duration.put("estimateMs", estimateMs);
        duration.put("timeoutMs", timeoutMs);
        json.put("duration", duration);

        Json.Value paramArray = Json.arr();
        if (params != null) {
            for (int i = 0; i < params.size(); i++) {
                ParamSpec spec = params.get(i);
                if (spec != null) {
                    paramArray.add(spec.toJson());
                }
            }
        }
        json.put("params", paramArray);

        Json.Value signalArray = Json.arr();
        json.put("signals", signalArray);

        json.put("reads", toJsonArray(reads));
        json.put("writes", toJsonArray(writes));
        return json;
    }

    private static Json.Value toJsonArray(List<String> values) {
        Json.Value array = Json.arr();
        if (values != null) {
            for (int i = 0; i < values.size(); i++) {
                if (values.get(i) != null) {
                    array.add(values.get(i));
                }
            }
        }
        return array;
    }

    @Override
    public String toString() {
        return "ActionSpec{" + id + " (" + category + ")" + "}";
    }

    // ---------- ParamSpec 的 JSON ----------

    /**
     * 参数 schema 的 JSON 表示。
     *
     * <p>放在这里（而不是 {@link ParamSpec#toJson()} 里直接调用）是为了让
     * 两个类都能独立编译，同时保持 {@code ActionSpec} 是唯一的 JSON 出口。</p>
     */
    static Json.Value paramToJson(ParamSpec spec) {
        Json.Value json = Json.obj();
        json.put("key", spec.key == null ? "" : spec.key);
        json.put("label", spec.label == null ? spec.key : spec.label);
        json.put("type", spec.type == null ? "string" : spec.type.wireName);

        Object defaultValue = spec.defaultValue;
        if (defaultValue instanceof Boolean) {
            json.put("default", ((Boolean) defaultValue).booleanValue());
        } else if (defaultValue instanceof Number) {
            json.put("default", ((Number) defaultValue).doubleValue());
        } else if (defaultValue instanceof double[]) {
            double[] pose = (double[]) defaultValue;
            Json.Value poseJson = Json.obj();
            poseJson.put("x", pose.length > 0 ? pose[0] : 0.0d);
            poseJson.put("y", pose.length > 1 ? pose[1] : 0.0d);
            poseJson.put("heading", pose.length > 2 ? pose[2] : 0.0d);
            json.put("default", poseJson);
        } else if (defaultValue != null) {
            json.put("default", String.valueOf(defaultValue));
        } else {
            json.put("default", Json.Value.NULL);
        }

        if (spec.unit != null) {
            json.put("unit", spec.unit);
        }
        if (spec.min != null) {
            json.put("min", spec.min.doubleValue());
        }
        if (spec.max != null) {
            json.put("max", spec.max.doubleValue());
        }
        if (spec.options != null && !spec.options.isEmpty()) {
            json.put("options", toJsonArray(spec.options));
        }
        json.put("group", spec.group == null ? "main" : spec.group);
        json.put("required", spec.required);
        return json;
    }
}
