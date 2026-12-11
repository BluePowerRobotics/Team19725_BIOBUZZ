package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

/**
 * 一条连线（边的目标 + 触发条件）。
 *
 * <p>对应 CONTRACT §1.1 的 {@code out[]} 元素：</p>
 * <pre>
 * { "to": "n2", "kind": "onDone" }
 * { "to": "n3", "kind": "timeout", "ms": 5000, "guard": null }
 * { "to": "n1", "kind": "gate",    "guard": "shots &gt;= 4" }
 * </pre>
 *
 * <p>语义是 <b>OR</b>：任一条边满足即跳转。{@code onDone} 是隐式默认边
 * （节点没有显式 onDone 时自动补一条指向下一节点）。</p>
 */
public class Edge {

    /** 边的三种触发方式，与 CONTRACT §1.1 一致。 */
    public enum Kind {
        /** 动作 {@code run()} 返回 false（完成）。 */
        ON_DONE("onDone"),
        /** 投递后经过 {@link #ms} 毫秒。 */
        TIMEOUT("timeout"),
        /** 表达式 {@link #guard} 求值为真。 */
        GATE("gate");

        public final String wireName;

        Kind(String wireName) {
            this.wireName = wireName;
        }

        /** 解析线上的 kind 字符串；未知返回 {@link #ON_DONE}。 */
        public static Kind fromWire(String wire) {
            if (wire != null) {
                for (Kind kind : values()) {
                    if (kind.wireName.equalsIgnoreCase(wire.trim())) {
                        return kind;
                    }
                }
            }
            return ON_DONE;
        }

        @Override
        public String toString() {
            return wireName;
        }
    }

    /** 目标节点 id。 */
    public String to;

    /** 触发方式。默认 {@link Kind#ON_DONE}。 */
    public Kind kind = Kind.ON_DONE;

    /** {@link Kind#TIMEOUT} 用：投递后多少毫秒触发。 */
    public long ms;

    /** {@link Kind#GATE} 用：条件表达式源码（CONTRACT §1.2 文法）。 */
    public String guard;

    /** 空构造，供手写 / 反序列化使用。 */
    public Edge() {
    }

    public Edge(String to, Kind kind) {
        this.to = to;
        this.kind = kind == null ? Kind.ON_DONE : kind;
    }

    public Edge(String to, Kind kind, long ms, String guard) {
        this(to, kind);
        this.ms = ms;
        this.guard = guard;
    }

    // ---------- 便捷构造 ----------

    public static Edge onDone(String to) {
        return new Edge(to, Kind.ON_DONE);
    }

    public static Edge timeout(String to, long ms) {
        return new Edge(to, Kind.TIMEOUT, ms, null);
    }

    public static Edge gate(String to, String guard) {
        return new Edge(to, Kind.GATE, 0L, guard);
    }

    // ---------- 查询 ----------

    /** 目标节点是否有效（非空串）。 */
    public boolean hasTarget() {
        return to != null && !to.trim().isEmpty();
    }

    /** 这条边是否可执行（目标有效；gate 需要表达式，timeout 需要正数毫秒）。 */
    public boolean isValid() {
        if (!hasTarget()) {
            return false;
        }
        if (kind == Kind.GATE) {
            return guard != null && !guard.trim().isEmpty();
        }
        if (kind == Kind.TIMEOUT) {
            return ms > 0L;
        }
        return true;
    }

    public Edge copy() {
        return new Edge(to, kind, ms, guard);
    }

    @Override
    public String toString() {
        StringBuilder sb = new StringBuilder(48);
        sb.append("Edge{").append(kind == null ? "onDone" : kind.wireName)
                .append(" -> ").append(to);
        if (kind == Kind.TIMEOUT) {
            sb.append(" after ").append(ms).append("ms");
        } else if (kind == Kind.GATE) {
            sb.append(" when \"").append(guard).append('"');
        }
        return sb.append('}').toString();
    }
}
