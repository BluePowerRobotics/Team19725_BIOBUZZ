package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * CONTRACT §4.1 的 10 个标准遥测键发布器。
 *
 * <p><b>红线</b>（FTC_Format.md）：本文件位于 {@code utility/}，<b>不得 import 任何 Controllers 包</b>，
 * 只接收 {@link Pose2d} 与 {@link Telemetry}，纯拼串 + 读位姿，不做硬件访问。</p>
 *
 * <p>键名统一 {@code auto.} 前缀，方便 Dashboard 与 WebSocket 两端共享同一套解析规则：</p>
 * <ul>
 *   <li>{@code auto.state}     状态机枚举名</li>
 *   <li>{@code auto.node.id}   当前 IR 节点 id</li>
 *   <li>{@code auto.elapsed}   已用时（ms）</li>
 *   <li>{@code auto.remaining} 剩余时间（ms）</li>
 *   <li>{@code auto.shots}     {@code "已发/目标"}</li>
 *   <li>{@code auto.cycles}    已完成循环数</li>
 *   <li>{@code auto.gate}      当前等待条件及真假</li>
 *   <li>{@code auto.inForbidden} 是否在盟友禁区</li>
 *   <li>{@code auto.zones}     当前生效的禁区名列表</li>
 *   <li>{@code auto.queue}     待执行队列</li>
 * </ul>
 */
public final class AutoTelemetryPublisher {

    public static final String KEY_STATE = "auto.state";
    public static final String KEY_NODE_ID = "auto.node.id";
    public static final String KEY_ELAPSED = "auto.elapsed";
    public static final String KEY_REMAINING = "auto.remaining";
    public static final String KEY_SHOTS = "auto.shots";
    public static final String KEY_CYCLES = "auto.cycles";
    public static final String KEY_GATE = "auto.gate";
    public static final String KEY_IN_FORBIDDEN = "auto.inForbidden";
    public static final String KEY_ZONES = "auto.zones";
    public static final String KEY_QUEUE = "auto.queue";

    /** 状态机的全部可能取值（与 AutoProgramOpMode 的 State 枚举一一对应）。 */
    public static final String STATE_IDLE = "IDLE";
    public static final String STATE_RUNNING = "RUNNING";
    public static final String STATE_WAIT_GATE = "WAIT_GATE";
    public static final String STATE_ESCAPE_ZONE = "ESCAPE_ZONE";
    public static final String STATE_PARKING = "PARKING";
    public static final String STATE_DONE = "DONE";
    public static final String STATE_ERROR = "ERROR";

    private final Telemetry telemetry;

    private String state = STATE_IDLE;
    private String nodeId = "";
    private long elapsedMs;
    private long remainingMs;
    private int shotsFired;
    private int shotsTarget;
    private int cycles;
    private String gate = "";
    private boolean inForbidden;
    private String zones = "";
    private String queue = "";

    public AutoTelemetryPublisher(Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    // ==================== 设置（链式，便于主循环一行写完） ====================

    public AutoTelemetryPublisher state(String state) {
        this.state = state == null ? "" : state;
        return this;
    }

    public AutoTelemetryPublisher nodeId(String nodeId) {
        this.nodeId = nodeId == null ? "" : nodeId;
        return this;
    }

    public AutoTelemetryPublisher elapsed(long elapsedMs) {
        this.elapsedMs = elapsedMs;
        return this;
    }

    public AutoTelemetryPublisher remaining(long remainingMs) {
        this.remainingMs = remainingMs;
        return this;
    }

    public AutoTelemetryPublisher shots(int fired, int target) {
        this.shotsFired = fired;
        this.shotsTarget = target;
        return this;
    }

    public AutoTelemetryPublisher cycles(int cycles) {
        this.cycles = cycles;
        return this;
    }

    public AutoTelemetryPublisher gate(String gate) {
        this.gate = gate == null ? "" : gate;
        return this;
    }

    public AutoTelemetryPublisher inForbidden(boolean inForbidden) {
        this.inForbidden = inForbidden;
        return this;
    }

    public AutoTelemetryPublisher zones(String zones) {
        this.zones = zones == null ? "" : zones;
        return this;
    }

    public AutoTelemetryPublisher queue(String queue) {
        this.queue = queue == null ? "" : queue;
        return this;
    }

    /**
     * 从位姿列表拼 {@code "x,y;x,y;..."}，供 WebSocket 的 trail 字段用。
     * 只读 {@link Pose2d}，不碰任何硬件类。
     */
    public static String trailToString(Iterable<Pose2d> trail) {
        if (trail == null) {
            return "";
        }
        StringBuilder builder = new StringBuilder();
        for (Pose2d pose : trail) {
            if (pose == null) {
                continue;
            }
            if (builder.length() > 0) {
                builder.append(';');
            }
            builder.append(round1(pose.position.x)).append(',').append(round1(pose.position.y));
        }
        return builder.toString();
    }

    // ==================== 发布 ====================

    /** 把 10 个键写进 telemetry（不调用 {@code update()}）。 */
    public void publish() {
        if (telemetry == null) {
            return;
        }
        telemetry.addData(KEY_STATE, state);
        telemetry.addData(KEY_NODE_ID, nodeId);
        telemetry.addData(KEY_ELAPSED, elapsedMs);
        telemetry.addData(KEY_REMAINING, remainingMs);
        telemetry.addData(KEY_SHOTS, shotsFired + "/" + shotsTarget);
        telemetry.addData(KEY_CYCLES, cycles);
        telemetry.addData(KEY_GATE, gate);
        telemetry.addData(KEY_IN_FORBIDDEN, inForbidden);
        telemetry.addData(KEY_ZONES, zones);
        telemetry.addData(KEY_QUEUE, queue);
    }

    /** 写完后立刻 update（OpMode 主循环用这个）。 */
    public void publishAndUpdate() {
        publish();
        if (telemetry != null) {
            telemetry.update();
        }
    }

    // ==================== 读取（给 WS 帧用） ====================

    public String state() {
        return state;
    }

    public String nodeId() {
        return nodeId;
    }

    public long elapsedMs() {
        return elapsedMs;
    }

    public long remainingMs() {
        return remainingMs;
    }

    public int shotsFired() {
        return shotsFired;
    }

    public int shotsTarget() {
        return shotsTarget;
    }

    public int cycles() {
        return cycles;
    }

    public String gate() {
        return gate;
    }

    public boolean inForbidden() {
        return inForbidden;
    }

    public String zones() {
        return zones;
    }

    public String queue() {
        return queue;
    }

    /** {@code "已发/目标"} 形式。 */
    public String shotsString() {
        return shotsFired + "/" + shotsTarget;
    }

    // ==================== 拼串工具 ====================

    /** 保留 1 位小数，避免遥测里出现 {@code 12.300000000000001}。 */
    public static String round1(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return "0";
        }
        long scaled = Math.round(value * 10.0d);
        StringBuilder builder = new StringBuilder();
        if (scaled < 0) {
            builder.append('-');
            scaled = -scaled;
        }
        builder.append(scaled / 10L);
        builder.append('.');
        builder.append(scaled % 10L);
        return builder.toString();
    }

    /** 保留 3 位小数（弧度 heading 用）。 */
    public static String round3(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return "0";
        }
        long scaled = Math.round(value * 1000.0d);
        StringBuilder builder = new StringBuilder();
        if (scaled < 0) {
            builder.append('-');
            scaled = -scaled;
        }
        builder.append(scaled / 1000L);
        builder.append('.');
        long fraction = scaled % 1000L;
        if (fraction < 100L) {
            builder.append('0');
        }
        if (fraction < 10L) {
            builder.append('0');
        }
        builder.append(fraction);
        return builder.toString();
    }

    /**
     * 拼 CONTRACT §4.2 的 20Hz 实时帧 JSON（不带 trail）。
     * 手写拼串而非 Gson：Gson 不在 TeamCode 编译 classpath 上（见交付说明）。
     */
    public String toFrameJson(long ms, Pose2d pose) {
        StringBuilder builder = new StringBuilder(256);
        builder.append('{');
        builder.append("\"type\":\"telemetry\"");
        builder.append(",\"ms\":").append(ms);
        if (pose != null) {
            builder.append(",\"x\":").append(round1(pose.position.x));
            builder.append(",\"y\":").append(round1(pose.position.y));
            builder.append(",\"heading\":").append(round3(pose.heading.toDouble()));
        } else {
            builder.append(",\"x\":0,\"y\":0,\"heading\":0");
        }
        builder.append(",\"state\":\"").append(escape(state)).append('"');
        builder.append(",\"nodeId\":\"").append(escape(nodeId)).append('"');
        builder.append(",\"shots\":\"").append(escape(shotsString())).append('"');
        builder.append(",\"cycles\":").append(cycles);
        builder.append(",\"inForbidden\":").append(inForbidden);
        builder.append(",\"zones\":\"").append(escape(zones)).append('"');
        builder.append(",\"queue\":\"").append(escape(queue)).append('"');
        builder.append(",\"remainingMs\":").append(remainingMs);
        builder.append('}');
        return builder.toString();
    }

    /** 同上，附带 {@code trail:[[x,y],...]}。 */
    public String toFrameJson(long ms, Pose2d pose, Iterable<Pose2d> trail) {
        String base = toFrameJson(ms, pose);
        StringBuilder builder = new StringBuilder(base.length() + 128);
        builder.append(base, 0, base.length() - 1);
        builder.append(",\"trail\":[");
        boolean first = true;
        if (trail != null) {
            for (Pose2d point : trail) {
                if (point == null) {
                    continue;
                }
                if (!first) {
                    builder.append(',');
                }
                first = false;
                builder.append('[').append(round1(point.position.x)).append(',')
                        .append(round1(point.position.y)).append(']');
            }
        }
        builder.append("]}");
        return builder.toString();
    }

    /** 最小 JSON 字符串转义（只处理必须转义的字符）。 */
    public static String escape(String text) {
        if (text == null) {
            return "";
        }
        StringBuilder builder = new StringBuilder(text.length() + 8);
        for (int i = 0; i < text.length(); i++) {
            char c = text.charAt(i);
            switch (c) {
                case '"':
                    builder.append("\\\"");
                    break;
                case '\\':
                    builder.append("\\\\");
                    break;
                case '\n':
                    builder.append("\\n");
                    break;
                case '\r':
                    builder.append("\\r");
                    break;
                case '\t':
                    builder.append("\\t");
                    break;
                default:
                    if (c < 0x20) {
                        builder.append(String.format(java.util.Locale.US, "\\u%04x", (int) c));
                    } else {
                        builder.append(c);
                    }
                    break;
            }
        }
        return builder.toString();
    }
}
