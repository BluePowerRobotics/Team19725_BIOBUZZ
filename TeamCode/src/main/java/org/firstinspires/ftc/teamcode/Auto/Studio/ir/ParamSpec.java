package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Shared parameter declaration used by program params, action descriptors and
 * the web UI. The same instance drives validation, runtime and Java export.
 */
public final class ParamSpec {
    public enum Type {
        NUMBER, INTEGER, BOOLEAN, STRING, ENUM;

        public static Type fromJson(String s) {
            if (s == null) {
                throw new IllegalArgumentException("missing param type");
            }
            switch (s) {
                case "number":
                    return NUMBER;
                case "integer":
                    return INTEGER;
                case "boolean":
                    return BOOLEAN;
                case "string":
                    return STRING;
                case "enum":
                    return ENUM;
                default:
                    throw new IllegalArgumentException("unknown param type '" + s + "'");
            }
        }

        public String jsonName() {
            return name().toLowerCase(Locale.ROOT);
        }

        public Expr.ValueType valueType() {
            switch (this) {
                case NUMBER:
                case INTEGER:
                    return Expr.ValueType.NUMBER;
                case BOOLEAN:
                    return Expr.ValueType.BOOLEAN;
                default:
                    return Expr.ValueType.STRING;
            }
        }
    }

    public enum Apply {
        LIVE, NEXT_NODE, RESTART;

        public static Apply fromJson(String s) {
            if (s == null) {
                throw new IllegalArgumentException("missing param apply");
            }
            switch (s) {
                case "live":
                    return LIVE;
                case "nextNode":
                    return NEXT_NODE;
                case "restart":
                    return RESTART;
                default:
                    throw new IllegalArgumentException("unknown param apply '" + s + "'");
            }
        }

        public String jsonName() {
            switch (this) {
                case LIVE:
                    return "live";
                case NEXT_NODE:
                    return "nextNode";
                default:
                    return "restart";
            }
        }
    }

    /** What a string argument refers to; NONE is an ordinary string. */
    public enum Ref { NONE, PATH, POSE }

    public final String name;
    public final Type type;
    public final Object defaultValue;
    public final Double min;
    public final Double max;
    public final Double step;
    public final String unit;
    public final List<String> options;
    public final Apply apply;
    public final String description;
    public final Ref ref;

    public ParamSpec(String name, Type type, Object defaultValue, Double min, Double max, Double step,
                     String unit, List<String> options, Apply apply, String description, Ref ref) {
        this.name = name;
        this.type = type;
        this.defaultValue = defaultValue;
        this.min = min;
        this.max = max;
        this.step = step;
        this.unit = unit;
        this.options = options == null ? Collections.<String>emptyList()
                : Collections.unmodifiableList(new ArrayList<>(options));
        this.apply = apply;
        this.description = description;
        this.ref = ref == null ? Ref.NONE : ref;
    }

    public static ParamSpec of(String name, Type type, Object defaultValue, Apply apply) {
        return new ParamSpec(name, type, defaultValue, null, null, null, null, null, apply, null, Ref.NONE);
    }

    public ParamSpec withRef(Ref r) {
        return new ParamSpec(name, type, defaultValue, min, max, step, unit, options, apply, description, r);
    }

    public ParamSpec withDescription(String d) {
        return new ParamSpec(name, type, defaultValue, min, max, step, unit, options, apply, d, ref);
    }

    public ParamSpec withRange(Double minV, Double maxV) {
        return new ParamSpec(name, type, defaultValue, minV, maxV, step, unit, options, apply, description, ref);
    }

    /**
     * Parse a declaration. Unknown fields are tolerated here and reported by
     * the program parser when they appear in a program document.
     */
    public static ParamSpec parse(Map<String, Object> map, boolean allowRef) {
        Object nameObj = map.get("name");
        if (!(nameObj instanceof String) || ((String) nameObj).trim().isEmpty()) {
            throw new IllegalArgumentException("param name must be a non-empty string");
        }
        String name = (String) nameObj;
        Type type = Type.fromJson(requireString(map, "type"));
        Apply apply = Apply.fromJson(requireString(map, "apply"));
        if (!map.containsKey("default")) {
            throw new IllegalArgumentException("param '" + name + "' is missing default");
        }
        Double min = optNumber(map, "min");
        Double max = optNumber(map, "max");
        Double step = optNumber(map, "step");
        if (min != null && max != null && min > max) {
            throw new IllegalArgumentException("param '" + name + "': min > max");
        }
        if (step != null && step <= 0) {
            throw new IllegalArgumentException("param '" + name + "': step must be positive");
        }
        String unit = map.get("unit") instanceof String ? (String) map.get("unit") : null;
        String description = map.get("description") instanceof String ? (String) map.get("description") : null;
        List<String> options = null;
        if (map.get("options") != null) {
            if (!(map.get("options") instanceof List)) {
                throw new IllegalArgumentException("param '" + name + "': options must be an array");
            }
            options = new ArrayList<>();
            for (Object o : (List<?>) map.get("options")) {
                if (!(o instanceof String)) {
                    throw new IllegalArgumentException("param '" + name + "': options must be strings");
                }
                options.add((String) o);
            }
        }
        if (type == Type.ENUM && (options == null || options.isEmpty())) {
            throw new IllegalArgumentException("param '" + name + "': enum requires options");
        }
        Ref ref = Ref.NONE;
        if (allowRef && map.get("ref") != null) {
            if (!(map.get("ref") instanceof String)) {
                throw new IllegalArgumentException("param '" + name + "': ref must be a string");
            }
            switch ((String) map.get("ref")) {
                case "path":
                    ref = Ref.PATH;
                    break;
                case "pose":
                    ref = Ref.POSE;
                    break;
                default:
                    throw new IllegalArgumentException("param '" + name + "': unknown ref '" + map.get("ref") + "'");
            }
        }
        ParamSpec spec = new ParamSpec(name, type, null, min, max, step, unit, options, apply, description, ref);
        Object def;
        try {
            def = spec.normalize(map.get("default"));
        } catch (IllegalArgumentException e) {
            throw new IllegalArgumentException("param '" + name + "': default " + e.getMessage());
        }
        return new ParamSpec(name, type, def, min, max, step, unit, options, apply, description, ref);
    }

    public static String requireString(Map<String, Object> map, String key) {
        Object v = map.get(key);
        if (!(v instanceof String)) {
            throw new IllegalArgumentException("'" + key + "' must be a string");
        }
        return (String) v;
    }

    public static Double optNumber(Map<String, Object> map, String key) {
        Object v = map.get(key);
        if (v == null) {
            return null;
        }
        if (!(v instanceof Number)) {
            throw new IllegalArgumentException("'" + key + "' must be a number");
        }
        double d = ((Number) v).doubleValue();
        if (Double.isNaN(d) || Double.isInfinite(d)) {
            throw new IllegalArgumentException("'" + key + "' must be finite");
        }
        return d;
    }

    /** Validate and canonicalize a runtime value; throws IllegalArgumentException. */
    public Object normalize(Object raw) {
        if (raw == null) {
            throw new IllegalArgumentException("value is null");
        }
        switch (type) {
            case NUMBER: {
                if (!(raw instanceof Number)) {
                    throw new IllegalArgumentException("expected a number");
                }
                double d = ((Number) raw).doubleValue();
                checkRange(d);
                return d;
            }
            case INTEGER: {
                if (!(raw instanceof Number)) {
                    throw new IllegalArgumentException("expected an integer");
                }
                double d = ((Number) raw).doubleValue();
                if (d != Math.rint(d) || Math.abs(d) > 9.0e15) {
                    throw new IllegalArgumentException("expected an integer");
                }
                checkRange(d);
                return (long) d;
            }
            case BOOLEAN:
                if (!(raw instanceof Boolean)) {
                    throw new IllegalArgumentException("expected a boolean");
                }
                return raw;
            case STRING:
                if (!(raw instanceof String)) {
                    throw new IllegalArgumentException("expected a string");
                }
                return raw;
            case ENUM: {
                if (!(raw instanceof String)) {
                    throw new IllegalArgumentException("expected a string option");
                }
                if (!options.contains(raw)) {
                    throw new IllegalArgumentException("value '" + raw + "' is not one of " + options);
                }
                return raw;
            }
            default:
                throw new IllegalArgumentException("unsupported type");
        }
    }

    private void checkRange(double d) {
        if (Double.isNaN(d) || Double.isInfinite(d)) {
            throw new IllegalArgumentException("must be finite");
        }
        if (min != null && d < min) {
            throw new IllegalArgumentException("value " + d + " is below min " + min);
        }
        if (max != null && d > max) {
            throw new IllegalArgumentException("value " + d + " is above max " + max);
        }
    }

    public Map<String, Object> toJsonMap(boolean includeRef) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("name", name);
        m.put("type", type.jsonName());
        m.put("default", defaultValue);
        if (min != null) {
            m.put("min", min);
        }
        if (max != null) {
            m.put("max", max);
        }
        if (step != null) {
            m.put("step", step);
        }
        if (unit != null) {
            m.put("unit", unit);
        }
        if (options != null && !options.isEmpty()) {
            m.put("options", new ArrayList<>(options));
        }
        m.put("apply", apply.jsonName());
        if (description != null) {
            m.put("description", description);
        }
        if (includeRef && ref != Ref.NONE) {
            m.put("ref", ref.name().toLowerCase(Locale.ROOT));
        }
        return m;
    }
}
