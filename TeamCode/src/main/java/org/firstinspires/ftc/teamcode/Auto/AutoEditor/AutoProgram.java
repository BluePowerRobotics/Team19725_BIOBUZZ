package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import java.util.ArrayList;
import java.util.List;

/**
 * IR 根（CONTRACT §1）。
 *
 * <pre>
 * {
 *   "version": 1,
 *   "name": "demo",
 *   "teamColor": "RED",
 *   "notes": "",
 *   "globals": { "START_SHOTS": 4, "AREA_CYCLE_MODE": 0, "SECOND_CYCLE_FIRST_AREA": false },
 *   "nodes": [ ... ],
 *   "allyZones": [ ... ]
 * }
 * </pre>
 *
 * <p>落盘位置：{@code AppUtil.getInstance().getSettingsFile("auto_program.json")}，
 * 与 CONTRACT §1 一致。</p>
 */
public class AutoProgram {

    /** 当前 IR 版本。读取时若版本不符会降级为"尽量解析"。 */
    public static final int CURRENT_VERSION = 1;

    /** 文件版本。 */
    public int version = CURRENT_VERSION;

    /** 程序名（UI 上的 tab 名）。 */
    public String name = "untitled";

    /** {@code "RED"} / {@code "BLUE"}。 */
    public String teamColor = "RED";

    /** 备注。 */
    public String notes = "";

    /** 全局开关，键 → 字符串值（对应 AutoRed 的 START_SHOTS / AREA_CYCLE_MODE / SECOND_CYCLE_FIRST_AREA）。 */
    public java.util.Map<String, String> globals = new java.util.LinkedHashMap<String, String>();

    /** 节点列表，顺序即时间轴顺序。 */
    public List<ProgramNode> nodes = new ArrayList<ProgramNode>();

    /** 队友禁区配方。 */
    public List<AllyZoneRecipe> allyZones = new ArrayList<AllyZoneRecipe>();

    public AutoProgram() {
    }

    public AutoProgram(String name) {
        this.name = name;
    }

    // ---------- 全局开关 ----------

    public String global(String key) {
        if (globals == null || key == null) {
            return null;
        }
        return globals.get(key);
    }

    public String global(String key, String fallback) {
        String value = global(key);
        return value == null ? fallback : value;
    }

    public int globalInt(String key, int fallback) {
        String value = global(key);
        if (value == null) {
            return fallback;
        }
        try {
            return (int) Math.rint(Double.parseDouble(value.trim()));
        } catch (RuntimeException e) {
            return fallback;
        }
    }

    public boolean globalBool(String key, boolean fallback) {
        String value = global(key);
        if (value == null) {
            return fallback;
        }
        String trimmed = value.trim();
        if ("true".equalsIgnoreCase(trimmed) || "1".equals(trimmed)) {
            return true;
        }
        if ("false".equalsIgnoreCase(trimmed) || "0".equals(trimmed)) {
            return false;
        }
        return fallback;
    }

    public void setGlobal(String key, String value) {
        if (globals == null) {
            globals = new java.util.LinkedHashMap<String, String>();
        }
        globals.put(key, value);
    }

    // ---------- 节点 ----------

    public ProgramNode nodeById(String id) {
        if (nodes == null || id == null) {
            return null;
        }
        for (int i = 0; i < nodes.size(); i++) {
            ProgramNode node = nodes.get(i);
            if (node != null && id.equals(node.id)) {
                return node;
            }
        }
        return null;
    }

    /** 节点在列表里的下标；找不到返回 -1。 */
    public int indexOf(String id) {
        if (nodes == null || id == null) {
            return -1;
        }
        for (int i = 0; i < nodes.size(); i++) {
            ProgramNode node = nodes.get(i);
            if (node != null && id.equals(node.id)) {
                return i;
            }
        }
        return -1;
    }

    /** 列表中 {@code node} 的下一个节点（时间轴顺序），末尾返回 {@code null}。 */
    public ProgramNode nextAfter(ProgramNode node) {
        if (nodes == null || node == null) {
            return null;
        }
        int index = indexOf(node.id);
        if (index < 0 || index + 1 >= nodes.size()) {
            return null;
        }
        return nodes.get(index + 1);
    }

    /** 第一个可执行节点（robot lane），没有返回 {@code null}。 */
    public ProgramNode firstExecutableNode() {
        if (nodes == null) {
            return null;
        }
        for (int i = 0; i < nodes.size(); i++) {
            ProgramNode node = nodes.get(i);
            if (node != null && node.isExecutable()) {
                return node;
            }
        }
        return null;
    }

    public boolean isEmpty() {
        return nodes == null || nodes.isEmpty();
    }

    public int nodeCount() {
        return nodes == null ? 0 : nodes.size();
    }

    // ---------- 校验 ----------

    /**
     * 结构校验，返回人类可读的问题列表（空列表 = 通过）。
     *
     * <p>检查项：节点 id 非空且唯一、动作 id 非空、边目标存在、gate 边有表达式、
     * timeout 边有正数毫秒、禁区多边形顶点数 ≥ 3。</p>
     */
    public List<String> validate() {
        List<String> problems = new ArrayList<String>();
        if (nodes == null) {
            problems.add("nodes 为 null");
            return problems;
        }
        java.util.Set<String> seen = new java.util.HashSet<String>();
        for (int i = 0; i < nodes.size(); i++) {
            ProgramNode node = nodes.get(i);
            if (node == null) {
                problems.add("nodes[" + i + "] 为 null");
                continue;
            }
            if (!node.hasId()) {
                problems.add("nodes[" + i + "] 缺少 id");
            } else if (!seen.add(node.id)) {
                problems.add("节点 id 重复：" + node.id);
            }
            if (!node.isRobotLane()) {
                continue;
            }
            if (node.action == null || node.action.trim().isEmpty()) {
                problems.add("节点 " + node.id + " 缺少 action");
            }
            List<Edge> edges = node.out == null ? new ArrayList<Edge>() : node.out;
            for (int j = 0; j < edges.size(); j++) {
                Edge edge = edges.get(j);
                if (edge == null) {
                    problems.add("节点 " + node.id + " 的 out[" + j + "] 为 null");
                    continue;
                }
                if (!edge.hasTarget()) {
                    problems.add("节点 " + node.id + " 的 out[" + j + "] 缺少 to");
                } else if (nodeById(edge.to) == null) {
                    problems.add("节点 " + node.id + " 的 out[" + j + "] 指向不存在的节点 " + edge.to);
                }
                if (edge.kind == Edge.Kind.GATE && (edge.guard == null || edge.guard.trim().isEmpty())) {
                    problems.add("节点 " + node.id + " 的 gate 边缺少 guard 表达式");
                }
                if (edge.kind == Edge.Kind.TIMEOUT && edge.ms <= 0L) {
                    problems.add("节点 " + node.id + " 的 timeout 边 ms 必须为正数");
                }
            }
        }
        if (allyZones != null) {
            for (int i = 0; i < allyZones.size(); i++) {
                AllyZoneRecipe zone = allyZones.get(i);
                if (zone == null) {
                    problems.add("allyZones[" + i + "] 为 null");
                } else if (!zone.hasShape()) {
                    problems.add("allyZones[" + i + "] 顶点不足 3 个");
                }
            }
        }
        return problems;
    }

    public AutoProgram copy() {
        AutoProgram result = new AutoProgram(name);
        result.version = version;
        result.teamColor = teamColor;
        result.notes = notes;
        result.globals = new java.util.LinkedHashMap<String, String>(globals == null
                ? new java.util.LinkedHashMap<String, String>() : globals);
        if (nodes != null) {
            for (int i = 0; i < nodes.size(); i++) {
                ProgramNode node = nodes.get(i);
                if (node == null) {
                    continue;
                }
                ProgramNode clone = new ProgramNode(node.id, node.action);
                clone.lane = node.lane;
                clone.startMs = node.startMs;
                clone.durMs = node.durMs;
                clone.durKind = node.durKind;
                clone.params = new java.util.LinkedHashMap<String, String>(node.params == null
                        ? new java.util.LinkedHashMap<String, String>() : node.params);
                if (node.out != null) {
                    for (int j = 0; j < node.out.size(); j++) {
                        Edge edge = node.out.get(j);
                        if (edge != null) {
                            clone.out.add(edge.copy());
                        }
                    }
                }
                result.nodes.add(clone);
            }
        }
        if (allyZones != null) {
            for (int i = 0; i < allyZones.size(); i++) {
                AllyZoneRecipe zone = allyZones.get(i);
                if (zone != null) {
                    result.allyZones.add(zone.copy(false));
                }
            }
        }
        return result;
    }

    @Override
    public String toString() {
        return "AutoProgram{" + name + " v" + version + " " + teamColor
                + " nodes=" + nodeCount() + " zones=" + (allyZones == null ? 0 : allyZones.size()) + "}";
    }
}
