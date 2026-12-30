package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathPlan;

/**
 * Parsed, validated AutoProgram v1 document. All collections are immutable;
 * {@link #raw} keeps the complete original document (including unknown
 * forward-compatible fields) so save/export never drops data.
 */
public final class AutoProgram {
    public static final String SCHEMA = "team19725.auto-program.v1";

    public final String schema;
    public final String name;
    /** "RED", "BLUE" or null when omitted. */
    public final String teamColor;
    public final Map<String, ParamSpec> params;
    /** Normalized explicit overrides from paramValues (may not mention every param). */
    public final Map<String, Object> paramValues;
    public final Map<String, PoseSpec> poses;
    public final Map<String, PathPlan> paths;
    /** Deep copy of each embedded .pp.json document, keyed by path id. */
    public final Map<String, Map<String, Object>> rawPaths;
    public final String entry;
    public final Map<String, NodeSpec> nodes;
    public final List<EdgeSpec> edges;
    public final List<String> warnings;
    /** Complete original document. */
    public final Map<String, Object> raw;

    public AutoProgram(String schema, String name, String teamColor,
                       Map<String, ParamSpec> params, Map<String, Object> paramValues,
                       Map<String, PoseSpec> poses, Map<String, PathPlan> paths,
                       Map<String, Map<String, Object>> rawPaths, String entry,
                       Map<String, NodeSpec> nodes, List<EdgeSpec> edges,
                       List<String> warnings, Map<String, Object> raw) {
        this.schema = schema;
        this.name = name;
        this.teamColor = teamColor;
        this.params = Collections.unmodifiableMap(new LinkedHashMap<>(params));
        this.paramValues = Collections.unmodifiableMap(new LinkedHashMap<>(paramValues));
        this.poses = Collections.unmodifiableMap(new LinkedHashMap<>(poses));
        this.paths = Collections.unmodifiableMap(new LinkedHashMap<>(paths));
        this.rawPaths = Collections.unmodifiableMap(new LinkedHashMap<>(rawPaths));
        this.entry = entry;
        this.nodes = Collections.unmodifiableMap(new LinkedHashMap<>(nodes));
        this.edges = Collections.unmodifiableList(new ArrayList<>(edges));
        this.warnings = Collections.unmodifiableList(new ArrayList<>(warnings));
        this.raw = raw;
    }

    public NodeSpec node(String id) {
        return nodes.get(id);
    }

    public ParamSpec param(String name) {
        return params.get(name);
    }

    public List<EdgeSpec> edgesFrom(String nodeId) {
        List<EdgeSpec> out = new ArrayList<>();
        for (EdgeSpec e : edges) {
            if (e.from.equals(nodeId)) {
                out.add(e);
            }
        }
        return out;
    }

    public Map<String, Object> rawPath(String id) {
        return rawPaths.get(id);
    }
}
