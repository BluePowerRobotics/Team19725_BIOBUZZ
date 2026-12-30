package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.Auto.Studio.Json;
import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathException;
import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathJsonLoader;
import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathPlan;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionDescriptor;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionRegistry;

/**
 * Parses and validates an AutoProgram v1 JSON document. Every error message
 * names the offending JSON location (node id, edge index, pose/path id, ...).
 */
public final class ProgramParser {
    private static final Set<String> TOP_LEVEL = new HashSet<>(Arrays.asList(
            "schema", "name", "teamColor", "params", "paramValues", "poses", "paths", "entry", "nodes", "edges"));
    private static final Set<String> NODE_FIELDS = new HashSet<>(Arrays.asList(
            "id", "action", "args", "timeoutMs", "startMs", "endMs"));
    private static final Set<String> EDGE_FIELDS = new HashSet<>(Arrays.asList(
            "from", "to", "when", "expr"));
    private static final Set<String> POSE_FIELDS = new HashSet<>(Arrays.asList(
            "x", "y", "headingDeg"));

    private final ActionRegistry registry;

    public ProgramParser(ActionRegistry registry) {
        if (registry == null) {
            throw new IllegalArgumentException("registry must not be null");
        }
        this.registry = registry;
    }

    public AutoProgram parse(String json) {
        Object parsed;
        try {
            parsed = Json.parse(json);
        } catch (Json.JsonException e) {
            throw new IllegalArgumentException("invalid JSON: " + e.getMessage());
        }
        return parse(parsed);
    }

    public AutoProgram parse(Object rootValue) {
        Map<String, Object> root = Json.object(rootValue, "program");
        List<String> warnings = new ArrayList<>();

        Object schemaObj = root.get("schema");
        if (schemaObj == null) {
            throw new IllegalArgumentException("missing required field 'schema'");
        }
        if (!(schemaObj instanceof String)) {
            throw new IllegalArgumentException("schema must be a string");
        }
        if (!AutoProgram.SCHEMA.equals(schemaObj)) {
            throw new IllegalArgumentException("unsupported schema '" + schemaObj + "' (expected '"
                    + AutoProgram.SCHEMA + "')");
        }

        String name = requireNonEmptyString(root, "name", "root");

        String teamColor = null;
        if (root.containsKey("teamColor") && root.get("teamColor") != null) {
            Object tc = root.get("teamColor");
            if (!(tc instanceof String) || (!"RED".equals(tc) && !"BLUE".equals(tc))) {
                throw new IllegalArgumentException("teamColor must be 'RED' or 'BLUE'");
            }
            teamColor = (String) tc;
        }

        for (String key : root.keySet()) {
            if (!TOP_LEVEL.contains(key)) {
                warnings.add("unknown top-level field '" + key + "' ignored");
            }
        }

        // params
        Map<String, ParamSpec> params = new LinkedHashMap<>();
        if (root.containsKey("params") && root.get("params") != null) {
            List<Object> list = Json.array(root.get("params"), "params");
            for (int i = 0; i < list.size(); i++) {
                String loc = "params[" + i + "]";
                Map<String, Object> m = Json.object(list.get(i), loc);
                ParamSpec spec;
                try {
                    spec = ParamSpec.parse(m, true);
                } catch (IllegalArgumentException e) {
                    throw new IllegalArgumentException(loc + ": " + e.getMessage());
                }
                if (params.containsKey(spec.name)) {
                    throw new IllegalArgumentException("duplicate parameter '" + spec.name + "'");
                }
                if ((spec.ref == ParamSpec.Ref.POSE || spec.ref == ParamSpec.Ref.PATH)
                        && spec.type != ParamSpec.Type.STRING) {
                    throw new IllegalArgumentException("param '" + spec.name + "': ref '"
                            + spec.ref.name().toLowerCase() + "' requires type 'string'");
                }
                if (spec.type == ParamSpec.Type.ENUM && spec.options.isEmpty()) {
                    throw new IllegalArgumentException("param '" + spec.name + "': enum requires options");
                }
                params.put(spec.name, spec);
            }
        }

        // poses
        Map<String, PoseSpec> poses = new LinkedHashMap<>();
        if (root.containsKey("poses") && root.get("poses") != null) {
            Map<String, Object> pm = Json.object(root.get("poses"), "poses");
            for (Map.Entry<String, Object> e : pm.entrySet()) {
                String id = e.getKey();
                if (id.trim().isEmpty()) {
                    throw new IllegalArgumentException("pose id must be a non-empty string");
                }
                String loc = "poses." + id;
                Map<String, Object> m = Json.object(e.getValue(), loc);
                for (String key : m.keySet()) {
                    if (!POSE_FIELDS.contains(key)) {
                        warnings.add(loc + ": unknown field '" + key + "' ignored");
                    }
                }
                double x = requireFiniteNumber(m, "x", loc);
                double y = requireFiniteNumber(m, "y", loc);
                double heading = requireFiniteNumber(m, "headingDeg", loc);
                poses.put(id, new PoseSpec(x, y, heading));
            }
        }

        // paths
        Map<String, PathPlan> paths = new LinkedHashMap<>();
        Map<String, Map<String, Object>> rawPaths = new LinkedHashMap<>();
        if (root.containsKey("paths") && root.get("paths") != null) {
            Map<String, Object> pm = Json.object(root.get("paths"), "paths");
            for (Map.Entry<String, Object> e : pm.entrySet()) {
                String id = e.getKey();
                if (id.trim().isEmpty()) {
                    throw new IllegalArgumentException("path id must be a non-empty string");
                }
                String loc = "paths." + id;
                if (!(e.getValue() instanceof Map)) {
                    throw new IllegalArgumentException(loc + ": path document must be an object");
                }
                Map<String, Object> raw = deepCopyObject(e.getValue());
                rawPaths.put(id, raw);
                PathPlan plan;
                try {
                    plan = PathJsonLoader.load((Object) raw);
                } catch (PathException ex) {
                    throw new IllegalArgumentException(loc + ": " + ex.getMessage());
                }
                for (String w : plan.warnings) {
                    warnings.add(loc + ": " + w);
                }
                paths.put(id, plan);
            }
        }

        // paramValues
        Map<String, Object> paramValues = new LinkedHashMap<>();
        if (root.containsKey("paramValues") && root.get("paramValues") != null) {
            Map<String, Object> pv = Json.object(root.get("paramValues"), "paramValues");
            for (Map.Entry<String, Object> e : pv.entrySet()) {
                ParamSpec spec = params.get(e.getKey());
                if (spec == null) {
                    throw new IllegalArgumentException("paramValues references undeclared parameter '"
                            + e.getKey() + "'");
                }
                Object normalized;
                try {
                    normalized = spec.normalize(e.getValue());
                } catch (IllegalArgumentException ex) {
                    throw new IllegalArgumentException("paramValues." + e.getKey() + ": " + ex.getMessage());
                }
                if (spec.ref == ParamSpec.Ref.PATH && !paths.containsKey(normalized)) {
                    throw new IllegalArgumentException("paramValues." + e.getKey()
                            + ": references unknown path '" + normalized + "'");
                }
                paramValues.put(e.getKey(), normalized);
            }
        }
        // check default path references of declared params
        for (ParamSpec spec : params.values()) {
            if (spec.ref == ParamSpec.Ref.PATH) {
                if (!(spec.defaultValue instanceof String) || !paths.containsKey(spec.defaultValue)) {
                    throw new IllegalArgumentException("param '" + spec.name
                            + "': default references unknown path '" + spec.defaultValue + "'");
                }
            }
        }

        // entry / nodes
        Object entryObj = root.get("entry");
        if (entryObj == null) {
            throw new IllegalArgumentException("missing required field 'entry'");
        }
        if (!(entryObj instanceof String) || ((String) entryObj).trim().isEmpty()) {
            throw new IllegalArgumentException("entry must be a non-empty string");
        }
        String entry = (String) entryObj;

        if (!root.containsKey("nodes")) {
            throw new IllegalArgumentException("missing required field 'nodes'");
        }
        List<Object> nodeList = Json.array(root.get("nodes"), "nodes");
        if (nodeList.isEmpty()) {
            throw new IllegalArgumentException("nodes must be a non-empty array");
        }
        Map<String, NodeSpec> nodes = new LinkedHashMap<>();
        for (int i = 0; i < nodeList.size(); i++) {
            String loc = "nodes[" + i + "]";
            Map<String, Object> nm = Json.object(nodeList.get(i), loc);
            String id = requireNonEmptyString(nm, "id", loc);
            loc = "node '" + id + "'";
            if (nodes.containsKey(id)) {
                throw new IllegalArgumentException("duplicate node id '" + id + "'");
            }
            String action = requireNonEmptyString(nm, "action", loc);
            if (!registry.has(action)) {
                throw new IllegalArgumentException(loc + ": unknown action '" + action + "'");
            }
            ActionDescriptor descriptor = registry.descriptor(action);
            for (String key : nm.keySet()) {
                if (!NODE_FIELDS.contains(key)) {
                    warnings.add(loc + ": unknown field '" + key + "' ignored");
                }
            }
            Map<String, Object> argMap = new LinkedHashMap<>();
            if (nm.containsKey("args") && nm.get("args") != null) {
                argMap = Json.object(nm.get("args"), loc + " args");
            }
            for (String argName : argMap.keySet()) {
                if (descriptor.param(argName) == null) {
                    throw new IllegalArgumentException(loc + ": unknown argument '" + argName
                            + "' for action '" + action + "'");
                }
            }
            Map<String, ArgRef> args = new LinkedHashMap<>();
            for (ParamSpec ap : descriptor.params) {
                boolean present = argMap.containsKey(ap.name);
                Object raw = present ? argMap.get(ap.name) : null;
                args.put(ap.name, compileArg(loc, action, ap, present, raw, params, poses, paths));
            }
            long timeoutMs = 0;
            if (nm.containsKey("timeoutMs") && nm.get("timeoutMs") != null) {
                Object t = nm.get("timeoutMs");
                if (!(t instanceof Number)) {
                    throw new IllegalArgumentException(loc + ": timeoutMs must be a number");
                }
                double d = ((Number) t).doubleValue();
                if (Double.isNaN(d) || Double.isInfinite(d) || d != Math.rint(d) || d <= 0) {
                    throw new IllegalArgumentException(loc + ": timeoutMs must be a positive integer");
                }
                if (d > Long.MAX_VALUE / 2.0) {
                    throw new IllegalArgumentException(loc + ": timeoutMs is too large");
                }
                timeoutMs = (long) d;
            }
            long startMs = parseTimelineMs(nm, loc, "startMs", -1L);
            long endMs = parseTimelineMs(nm, loc, "endMs", -1L);
            if (endMs >= 0 && startMs < 0) {
                startMs = 0L;
            }
            if (endMs >= 0 && endMs <= startMs) {
                throw new IllegalArgumentException(loc + ": endMs must be greater than startMs");
            }
            nodes.put(id, new NodeSpec(id, action, args, timeoutMs, startMs, endMs));
        }
        if (!nodes.containsKey(entry)) {
            throw new IllegalArgumentException("entry references unknown node '" + entry + "'");
        }

        // edges
        List<EdgeSpec> edges = new ArrayList<>();
        if (root.containsKey("edges") && root.get("edges") != null) {
            List<Object> edgeList = Json.array(root.get("edges"), "edges");
            for (int i = 0; i < edgeList.size(); i++) {
                String loc = "edges[" + i + "]";
                Map<String, Object> em = Json.object(edgeList.get(i), loc);
                for (String key : em.keySet()) {
                    if (!EDGE_FIELDS.contains(key)) {
                        warnings.add(loc + ": unknown field '" + key + "' ignored");
                    }
                }
                String from = requireNonEmptyString(em, "from", loc);
                String to = requireNonEmptyString(em, "to", loc);
                if (!nodes.containsKey(from)) {
                    throw new IllegalArgumentException(loc + ": unknown from node '" + from + "'");
                }
                if (!nodes.containsKey(to)) {
                    throw new IllegalArgumentException(loc + ": unknown to node '" + to + "'");
                }
                EdgeSpec.When when;
                try {
                    Object w = em.get("when");
                    when = EdgeSpec.When.fromJson(w == null ? null : (w instanceof String ? (String) w : null));
                    if (w != null && !(w instanceof String)) {
                        throw new IllegalArgumentException("'when' must be a string");
                    }
                } catch (IllegalArgumentException ex) {
                    throw new IllegalArgumentException(loc + ": " + ex.getMessage());
                }
                Expr gate = null;
                String gateSource = null;
                if (when == EdgeSpec.When.GATE) {
                    Object x = em.get("expr");
                    if (!(x instanceof String) || ((String) x).trim().isEmpty()) {
                        throw new IllegalArgumentException(loc + ": GATE edge requires a non-empty 'expr' string");
                    }
                    gateSource = (String) x;
                    try {
                        gate = Expr.parse(gateSource);
                    } catch (IllegalArgumentException ex) {
                        throw new IllegalArgumentException(loc + ": invalid expression: " + ex.getMessage());
                    }
                    Set<String> vars = gate.variables();
                    for (String v : vars) {
                        if (!params.containsKey(v)) {
                            throw new IllegalArgumentException(loc + ": unknown parameter '" + v + "'");
                        }
                    }
                    Expr.ValueType type;
                    try {
                        type = gate.type(new java.util.function.Function<String, Expr.ValueType>() {
                            @Override
                            public Expr.ValueType apply(String n) {
                                ParamSpec s = params.get(n);
                                return s == null ? null : s.type.valueType();
                            }
                        });
                    } catch (IllegalArgumentException ex) {
                        throw new IllegalArgumentException(loc + ": " + ex.getMessage());
                    }
                    if (type != Expr.ValueType.BOOLEAN) {
                        throw new IllegalArgumentException(loc + ": gate expression must be boolean");
                    }
                } else if (em.get("expr") != null) {
                    throw new IllegalArgumentException(loc + ": 'expr' is only allowed on GATE edges");
                }
                edges.add(new EdgeSpec(from, to, when, gate, gateSource));
            }
        }
        checkUnconditionalCycles(nodes, edges);

        // reachability warning
        Set<String> reachable = new LinkedHashSet<>();
        List<String> queue = new ArrayList<>();
        queue.add(entry);
        reachable.add(entry);
        for (int qi = 0; qi < queue.size(); qi++) {
            String cur = queue.get(qi);
            for (EdgeSpec e : edges) {
                if (e.from.equals(cur) && reachable.add(e.to)) {
                    queue.add(e.to);
                }
            }
        }
        for (String id : nodes.keySet()) {
            if (!reachable.contains(id)) {
                warnings.add("node '" + id + "' is unreachable from entry");
            }
        }

        Map<String, Object> raw = deepCopyObject(root);
        return new AutoProgram(AutoProgram.SCHEMA, name, teamColor, params, paramValues, poses, paths,
                rawPaths, entry, nodes, edges, warnings, raw);
    }

    private ArgRef compileArg(String nodeLoc, String actionId, ParamSpec ap, boolean present, Object raw,
                              Map<String, ParamSpec> params, Map<String, PoseSpec> poses,
                              Map<String, PathPlan> paths) {
        String loc = nodeLoc + ": argument '" + ap.name + "'";
        if (!present) {
            if (ap.ref == ParamSpec.Ref.POSE) {
                if (ap.defaultValue instanceof String && poses.containsKey(ap.defaultValue)) {
                    return ArgRef.pose((String) ap.defaultValue);
                }
                throw new IllegalArgumentException(loc + " requires a pose reference ({\"$pose\": \"name\"})");
            }
            Object def = ap.defaultValue;
            if (ap.ref == ParamSpec.Ref.PATH && !paths.containsKey(def)) {
                throw new IllegalArgumentException(loc + " references unknown path '" + def + "'");
            }
            return ArgRef.literal(def);
        }
        if (raw == null) {
            throw new IllegalArgumentException(loc + " must not be null");
        }
        if (raw instanceof Map) {
            Map<String, Object> m;
            try {
                m = Json.object(raw, loc);
            } catch (IllegalArgumentException e) {
                throw new IllegalArgumentException(loc + ": " + e.getMessage());
            }
            if (m.size() == 1 && m.containsKey("$param")) {
                Object pn = m.get("$param");
                if (!(pn instanceof String) || ((String) pn).trim().isEmpty()) {
                    throw new IllegalArgumentException(loc + ": $param must be a non-empty string");
                }
                String pname = (String) pn;
                ParamSpec ps = params.get(pname);
                if (ps == null) {
                    throw new IllegalArgumentException(loc + " references undeclared parameter '" + pname + "'");
                }
                if (ap.ref == ParamSpec.Ref.POSE) {
                    throw new IllegalArgumentException(loc + " expects a pose reference ({\"$pose\": \"name\"})");
                }
                if (ap.ref == ParamSpec.Ref.PATH && ps.type != ParamSpec.Type.STRING) {
                    throw new IllegalArgumentException(loc + ": parameter '" + pname + "' must be a string");
                }
                if (ap.type.valueType() != ps.type.valueType()) {
                    throw new IllegalArgumentException(loc + ": parameter '" + pname + "' has type "
                            + ps.type.jsonName() + ", expected " + ap.type.jsonName());
                }
                if (ap.type == ParamSpec.Type.ENUM && ps.type != ParamSpec.Type.ENUM) {
                    throw new IllegalArgumentException(loc + ": parameter '" + pname
                            + "' must be an enum, expected " + ap.type.jsonName());
                }
                return ArgRef.param(pname);
            }
            if (m.size() == 1 && m.containsKey("$pose")) {
                Object pn = m.get("$pose");
                if (!(pn instanceof String) || ((String) pn).trim().isEmpty()) {
                    throw new IllegalArgumentException(loc + ": $pose must be a non-empty string");
                }
                String pname = (String) pn;
                if (ap.ref != ParamSpec.Ref.POSE) {
                    throw new IllegalArgumentException(loc + " does not accept a pose reference ($pose)");
                }
                if (!poses.containsKey(pname)) {
                    throw new IllegalArgumentException(loc + " references unknown pose '" + pname + "'");
                }
                return ArgRef.pose(pname);
            }
            if (m.size() == 1 && m.containsKey("$expr")) {
                Object en = m.get("$expr");
                if (!(en instanceof String) || ((String) en).trim().isEmpty()) {
                    throw new IllegalArgumentException(loc + ": $expr must be a non-empty string");
                }
                if (ap.ref == ParamSpec.Ref.POSE) {
                    throw new IllegalArgumentException(loc + " expects a pose reference ({\"$pose\": \"name\"})");
                }
                Expr expr;
                try {
                    expr = Expr.parse((String) en);
                } catch (IllegalArgumentException ex) {
                    throw new IllegalArgumentException(loc + ": invalid expression: " + ex.getMessage());
                }
                for (String v : expr.variables()) {
                    if (!params.containsKey(v)) {
                        throw new IllegalArgumentException(loc + ": unknown parameter '" + v + "'");
                    }
                }
                Expr.ValueType type;
                try {
                    type = expr.type(new java.util.function.Function<String, Expr.ValueType>() {
                        @Override
                        public Expr.ValueType apply(String n) {
                            ParamSpec s = params.get(n);
                            return s == null ? null : s.type.valueType();
                        }
                    });
                } catch (IllegalArgumentException ex) {
                    throw new IllegalArgumentException(loc + ": " + ex.getMessage());
                }
                if (type != ap.type.valueType()) {
                    throw new IllegalArgumentException(loc + ": expression has type "
                            + type.name().toLowerCase() + ", expected " + ap.type.jsonName());
                }
                return ArgRef.expr(expr);
            }
            throw new IllegalArgumentException(loc
                    + " must be a literal, {\"$param\": \"name\"}, {\"$pose\": \"name\"} or {\"$expr\": \"...\"}");
        }
        if (ap.ref == ParamSpec.Ref.POSE) {
            throw new IllegalArgumentException(loc + " requires a pose reference ({\"$pose\": \"name\"})");
        }
        Object normalized;
        try {
            normalized = ap.normalize(raw);
        } catch (IllegalArgumentException ex) {
            throw new IllegalArgumentException(loc + ": " + ex.getMessage());
        }
        if (ap.ref == ParamSpec.Ref.PATH && !paths.containsKey(normalized)) {
            throw new IllegalArgumentException(loc + " references unknown path '" + normalized + "'");
        }
        return ArgRef.literal(normalized);
    }

    private static void checkUnconditionalCycles(Map<String, NodeSpec> nodes, List<EdgeSpec> edges) {
        Map<String, List<String>> next = new LinkedHashMap<>();
        for (String id : nodes.keySet()) {
            next.put(id, new ArrayList<String>());
        }
        for (EdgeSpec e : edges) {
            if (e.when == EdgeSpec.When.ON_DONE) {
                next.get(e.from).add(e.to);
            }
        }
        // iterative DFS with colors 0=white, 1=gray, 2=black
        Map<String, Integer> color = new LinkedHashMap<>();
        for (String id : nodes.keySet()) {
            color.put(id, 0);
        }
        for (String start : nodes.keySet()) {
            if (color.get(start) != 0) {
                continue;
            }
            List<String> path = new ArrayList<>();
            Map<String, Integer> stackIdx = new LinkedHashMap<>();
            java.util.ArrayDeque<String> stack = new java.util.ArrayDeque<>();
            stack.push(start);
            color.put(start, 1);
            path.add(start);
            stackIdx.put(start, 0);
            while (!stack.isEmpty()) {
                String cur = stack.peek();
                List<String> outs = next.get(cur);
                int idx = stackIdx.get(cur);
                if (idx < outs.size()) {
                    stackIdx.put(cur, idx + 1);
                    String nxt = outs.get(idx);
                    if (color.get(nxt) == 0) {
                        color.put(nxt, 1);
                        stack.push(nxt);
                        path.add(nxt);
                        stackIdx.put(nxt, 0);
                    } else if (color.get(nxt) == 1) {
                        int at = path.lastIndexOf(nxt);
                        StringBuilder sb = new StringBuilder();
                        for (int i = at; i < path.size(); i++) {
                            sb.append(path.get(i)).append(" -> ");
                        }
                        sb.append(nxt);
                        throw new IllegalArgumentException("edges form an unconditional cycle without an exit: "
                                + sb + " (add a GATE or ON_TIMEOUT exit)");
                    }
                } else {
                    stack.pop();
                    color.put(cur, 2);
                    path.remove(path.size() - 1);
                }
            }
        }
    }

    private static String requireNonEmptyString(Map<String, Object> map, String key, String loc) {
        Object v = map.get(key);
        if (!(v instanceof String) || ((String) v).trim().isEmpty()) {
            throw new IllegalArgumentException(loc + ": '" + key + "' must be a non-empty string");
        }
        return (String) v;
    }

    /** Parses an optional non-negative integer millisecond field; absent/null yields {@code absent}. */
    private static long parseTimelineMs(Map<String, Object> map, String loc, String key, long absent) {
        if (!map.containsKey(key) || map.get(key) == null) {
            return absent;
        }
        Object v = map.get(key);
        if (!(v instanceof Number)) {
            throw new IllegalArgumentException(loc + ": " + key + " must be a number");
        }
        double d = ((Number) v).doubleValue();
        if (Double.isNaN(d) || Double.isInfinite(d) || d != Math.rint(d) || d < 0) {
            throw new IllegalArgumentException(loc + ": " + key + " must be a non-negative integer");
        }
        if (d > Long.MAX_VALUE / 2.0) {
            throw new IllegalArgumentException(loc + ": " + key + " is too large");
        }
        return (long) d;
    }

    private static double requireFiniteNumber(Map<String, Object> map, String key, String loc) {
        if (!map.containsKey(key)) {
            throw new IllegalArgumentException(loc + ": missing '" + key + "'");
        }
        Object v = map.get(key);
        if (!(v instanceof Number)) {
            throw new IllegalArgumentException(loc + ": '" + key + "' must be a number");
        }
        double d = ((Number) v).doubleValue();
        if (Double.isNaN(d) || Double.isInfinite(d)) {
            throw new IllegalArgumentException(loc + ": '" + key + "' must be finite");
        }
        return d;
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> deepCopyObject(Object value) {
        Map<String, Object> src = (Map<String, Object>) value;
        Map<String, Object> out = new LinkedHashMap<>();
        for (Map.Entry<String, Object> e : src.entrySet()) {
            out.put(e.getKey(), deepCopy(e.getValue()));
        }
        return out;
    }

    @SuppressWarnings("unchecked")
    private static Object deepCopy(Object value) {
        if (value instanceof Map) {
            Map<String, Object> out = new LinkedHashMap<>();
            for (Map.Entry<String, Object> e : ((Map<String, Object>) value).entrySet()) {
                out.put(e.getKey(), deepCopy(e.getValue()));
            }
            return out;
        }
        if (value instanceof List) {
            List<Object> out = new ArrayList<>();
            for (Object o : (List<Object>) value) {
                out.add(deepCopy(o));
            }
            return out;
        }
        return value;
    }
}
