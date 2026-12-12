package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import java.util.ArrayList;
import java.util.List;

/**
 * 一个 IR 节点（CONTRACT §1.1）。
 *
 * <pre>
 * {
 *   "id": "n1",
 *   "lane": "robot",
 *   "action": "shoot.autoAim",
 *   "t": { "start": 0, "dur": 2500, "durKind": "fixed" },
 *   "params": { "shots": "4" },
 *   "out": [ { "to": "n2", "kind": "onDone" } ]
 * }
 * </pre>
 *
 * <p>{@code lane} 取值 {@code robot} / {@code path} / {@code ally}：</p>
 * <ul>
 *   <li>{@code robot} —— 真正可执行的节点；</li>
 *   <li>{@code path} —— 只提供意图参数（例如给轨迹类动作喂参数），不单独投递；</li>
 *   <li>{@code ally} —— 只读展示（队友动作用，UI 上灰显）。</li>
 * </ul>
 *
 * <p>{@code durKind} 见 CONTRACT §2.2：{@code fixed} / {@code estimated} / {@code open}。</p>
 */
public class ProgramNode {

    /** 时长模型（CONTRACT §2.2）。 */
    public enum DurKind {
        /** 固定时长（{@link #durMs} 直接可用）。 */
        FIXED("fixed"),
        /** 预算时长（轨迹类动作离线算出的 duration）。 */
        ESTIMATED("estimated"),
        /** 条件驱动，只有 timeout 兜底。 */
        OPEN("open");

        public final String wireName;

        DurKind(String wireName) {
            this.wireName = wireName;
        }

        public static DurKind fromWire(String wire) {
            if (wire != null) {
                for (DurKind kind : values()) {
                    if (kind.wireName.equalsIgnoreCase(wire.trim())) {
                        return kind;
                    }
                }
            }
            return OPEN;
        }

        @Override
        public String toString() {
            return wireName;
        }
    }

    /** lane 取值。 */
    public enum Lane {
        ROBOT("robot"), PATH("path"), ALLY("ally");

        public final String wireName;

        Lane(String wireName) {
            this.wireName = wireName;
        }

        public static Lane fromWire(String wire) {
            if (wire != null) {
                for (Lane lane : values()) {
                    if (lane.wireName.equalsIgnoreCase(wire.trim())) {
                        return lane;
                    }
                }
            }
            return ROBOT;
        }

        @Override
        public String toString() {
            return wireName;
        }
    }

    /** 节点 id，程序内唯一（如 {@code "n1"}）。 */
    public String id;

    /** 车道，默认 {@link Lane#ROBOT}。 */
    public Lane lane = Lane.ROBOT;

    /** 动作 id（{@code ActionSpec.id}，如 {@code "shoot.autoAim"}）。 */
    public String action;

    /** 时间轴起点（毫秒，相对 autonomous 开始）。 */
    public long startMs;

    /** 时长（毫秒），含义取决于 {@link #durKind}。 */
    public long durMs;

    /** 时长模型，默认 {@link DurKind#OPEN}。 */
    public DurKind durKind = DurKind.OPEN;

    /**
     * 参数表：键 → 原始字符串值。
     *
     * <p>用字符串而非强类型，是为了让 {@code "=@prev.shots - 1"} 这类表达式能原样带过来，
     * 由 {@link ParsedParams} 在投递时求值。</p>
     */
    public java.util.Map<String, String> params = new java.util.LinkedHashMap<String, String>();

    /** 出边。为空时由执行器补一条隐式 onDone 指向下一节点。 */
    public List<Edge> out = new ArrayList<Edge>();

    public ProgramNode() {
    }

    public ProgramNode(String id, String action) {
        this.id = id;
        this.action = action;
    }

    // ---------- 查询 ----------

    public boolean isRobotLane() {
        return lane == null || lane == Lane.ROBOT;
    }

    /** 该节点是否可被解释执行（robot lane 且有 action id）。 */
    public boolean isExecutable() {
        return isRobotLane() && action != null && !action.trim().isEmpty();
    }

    public boolean hasId() {
        return id != null && !id.trim().isEmpty();
    }

    /** 读一个参数，缺省返回 {@code null}。 */
    public String param(String key) {
        if (params == null || key == null) {
            return null;
        }
        return params.get(key);
    }

    public void setParam(String key, String value) {
        if (params == null) {
            params = new java.util.LinkedHashMap<String, String>();
        }
        params.put(key, value);
    }

    /** 找第一条指定类型的出边；没有返回 {@code null}。 */
    public Edge firstEdge(Edge.Kind kind) {
        if (out == null || kind == null) {
            return null;
        }
        for (int i = 0; i < out.size(); i++) {
            Edge edge = out.get(i);
            if (edge != null && edge.kind == kind) {
                return edge;
            }
        }
        return null;
    }

    /** 有效出边列表（过滤 null 与无效边）。 */
    public List<Edge> validEdges() {
        List<Edge> result = new ArrayList<Edge>();
        if (out != null) {
            for (int i = 0; i < out.size(); i++) {
                Edge edge = out.get(i);
                if (edge != null && edge.isValid()) {
                    result.add(edge);
                }
            }
        }
        return result;
    }

    @Override
    public String toString() {
        return "ProgramNode{" + id + " " + action + " @" + startMs + "ms}";
    }
}
