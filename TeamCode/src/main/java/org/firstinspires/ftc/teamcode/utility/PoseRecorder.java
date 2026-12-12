package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.roadrunner.Pose2d;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * 位姿轨迹记录器：50Hz 采样 + Ramer–Douglas–Peucker 抽稀（阈值 0.75 in）。
 *
 * <p><b>红线</b>（FTC_Format.md）：本文件位于 {@code utility/}，<b>不得 import 任何 Controllers 包</b>，
 * 只接收 {@link Pose2d}。因此调用方（{@code AutoCalibOpMode}）自己从
 * {@code RobotPosition.getInstance().getPose2d()} 取位姿再喂进来。</p>
 *
 * <p>用途有二：</p>
 * <ol>
 *   <li>{@code AutoCalibOpMode} 手动推车走一条路线，导出成位姿序列；</li>
 *   <li>{@code TraceRecorder} 的 3 秒拖尾（调用 {@link #simplify(List, double)}）。</li>
 * </ol>
 *
 * <p>线程模型：只在 OpMode 主循环里调用，非线程安全。</p>
 */
public final class PoseRecorder {

    /** 默认采样周期 50Hz = 20ms。 */
    public static final long DEFAULT_SAMPLE_PERIOD_MS = 20L;
    /** RDP 抽稀阈值（英寸）。 */
    public static final double DEFAULT_RDP_EPSILON_IN = 0.75d;
    /** 单次录制上限，防止长时间录制吃光内存。 */
    public static final int DEFAULT_MAX_SAMPLES = 20000;

    private final List<Pose2d> samples = new ArrayList<Pose2d>();
    private final long samplePeriodMs;
    private final int maxSamples;

    private boolean recording;
    private long lastSampleMs = Long.MIN_VALUE;
    private long recordStartMs = Long.MIN_VALUE;
    private long recordEndMs = Long.MIN_VALUE;

    public PoseRecorder() {
        this(DEFAULT_SAMPLE_PERIOD_MS, DEFAULT_MAX_SAMPLES);
    }

    public PoseRecorder(long samplePeriodMs, int maxSamples) {
        this.samplePeriodMs = samplePeriodMs > 0 ? samplePeriodMs : DEFAULT_SAMPLE_PERIOD_MS;
        this.maxSamples = maxSamples > 0 ? maxSamples : DEFAULT_MAX_SAMPLES;
    }

    // ==================== 录制控制 ====================

    /** 开始（或继续）录制；重复调用不清空已有数据。 */
    public void start(long nowMs) {
        recording = true;
        if (recordStartMs == Long.MIN_VALUE) {
            recordStartMs = nowMs;
        }
        recordEndMs = nowMs;
    }

    public void pause(long nowMs) {
        recording = false;
        recordEndMs = nowMs;
    }

    /** 开始/暂停切换。返回切换后的状态。 */
    public boolean toggle(long nowMs) {
        if (recording) {
            pause(nowMs);
        } else {
            start(nowMs);
        }
        return recording;
    }

    public boolean isRecording() {
        return recording;
    }

    public void clear() {
        samples.clear();
        recording = false;
        lastSampleMs = Long.MIN_VALUE;
        recordStartMs = Long.MIN_VALUE;
        recordEndMs = Long.MIN_VALUE;
    }

    // ==================== 采样 ====================

    /**
     * 按 50Hz 节流采样。
     *
     * @param nowMs 当前时间（ms）
     * @param pose  当前位姿，{@code null} 会被忽略
     * @return 本次是否真的记下了一个点
     */
    public boolean sample(long nowMs, Pose2d pose) {
        if (!recording || pose == null) {
            return false;
        }
        if (lastSampleMs != Long.MIN_VALUE && nowMs - lastSampleMs < samplePeriodMs) {
            return false;
        }
        if (samples.size() >= maxSamples) {
            recording = false;
            return false;
        }
        samples.add(pose);
        lastSampleMs = nowMs;
        recordEndMs = nowMs;
        return true;
    }

    /** 无视节流强制记一个点（关键帧用）。 */
    public void forceSample(long nowMs, Pose2d pose) {
        if (pose == null || samples.size() >= maxSamples) {
            return;
        }
        samples.add(pose);
        lastSampleMs = nowMs;
        recordEndMs = nowMs;
    }

    // ==================== 读取 ====================

    public int size() {
        return samples.size();
    }

    public boolean isEmpty() {
        return samples.isEmpty();
    }

    /** 只读视图（原始 50Hz 采样）。 */
    public List<Pose2d> samples() {
        return Collections.unmodifiableList(samples);
    }

    /** 录制时长（ms）；未开始过返回 0。 */
    public long elapsedMs() {
        if (recordStartMs == Long.MIN_VALUE) {
            return 0L;
        }
        return recordEndMs - recordStartMs;
    }

    /** 抽稀后的轨迹（默认阈值 0.75 in）。 */
    public List<Pose2d> simplified() {
        return simplify(samples, DEFAULT_RDP_EPSILON_IN);
    }

    public List<Pose2d> simplified(double epsilonIn) {
        return simplify(samples, epsilonIn);
    }

    /** 取最近 {@code windowMs} 内的采样（拖尾用）。 */
    public List<Pose2d> recent(int count) {
        if (count <= 0 || samples.isEmpty()) {
            return new ArrayList<Pose2d>();
        }
        int from = Math.max(0, samples.size() - count);
        return new ArrayList<Pose2d>(samples.subList(from, samples.size()));
    }

    /** 最近 {@code count} 个采样抽稀后的结果。 */
    public List<Pose2d> recentSimplified(int count, double epsilonIn) {
        return simplify(recent(count), epsilonIn);
    }

    // ==================== 导出 ====================

    /** 导出成 CONTRACT §3.2 {@code calib.result} 的 {@code poses:[{x,y,heading}]}（heading 为弧度）。 */
    public String toJson(boolean useSimplified) {
        List<Pose2d> source = useSimplified ? simplified() : samples;
        StringBuilder builder = new StringBuilder(source.size() * 40 + 32);
        builder.append("{\"poses\":[");
        for (int i = 0; i < source.size(); i++) {
            Pose2d pose = source.get(i);
            if (i > 0) {
                builder.append(',');
            }
            builder.append('{');
            builder.append("\"x\":").append(AutoTelemetryPublisher.round3(pose.position.x));
            builder.append(",\"y\":").append(AutoTelemetryPublisher.round3(pose.position.y));
            builder.append(",\"heading\":").append(AutoTelemetryPublisher.round3(pose.heading.toDouble()));
            builder.append('}');
        }
        builder.append("]}");
        return builder.toString();
    }

    /** 导出成 {@code [[x,y,heading],...]}，便于直接贴进 Java 代码。 */
    public String toArrayJson(boolean useSimplified) {
        List<Pose2d> source = useSimplified ? simplified() : samples;
        StringBuilder builder = new StringBuilder(source.size() * 28 + 16);
        builder.append('[');
        for (int i = 0; i < source.size(); i++) {
            Pose2d pose = source.get(i);
            if (i > 0) {
                builder.append(',');
            }
            builder.append('[').append(AutoTelemetryPublisher.round3(pose.position.x))
                    .append(',').append(AutoTelemetryPublisher.round3(pose.position.y))
                    .append(',').append(AutoTelemetryPublisher.round3(pose.heading.toDouble()))
                    .append(']');
        }
        builder.append(']');
        return builder.toString();
    }

    /** 导出成 Java 源码片段：{@code new Pose2d(x, y, Math.toRadians(deg))} 列表。 */
    public String toJavaSource(boolean useSimplified) {
        List<Pose2d> source = useSimplified ? simplified() : samples;
        StringBuilder builder = new StringBuilder(source.size() * 64 + 64);
        for (int i = 0; i < source.size(); i++) {
            Pose2d pose = source.get(i);
            builder.append("        new Pose2d(")
                    .append(AutoTelemetryPublisher.round3(pose.position.x)).append(", ")
                    .append(AutoTelemetryPublisher.round3(pose.position.y)).append(", ")
                    .append(AutoTelemetryPublisher.round3(pose.heading.toDouble())).append("),")
                    .append(" // ").append(i + 1)
                    .append('\n');
        }
        return builder.toString();
    }

    // ==================== RDP 抽稀 ====================

    /**
     * Ramer–Douglas–Peucker 折线抽稀（只考虑 x/y 平面距离，忽略 heading）。
     *
     * <p>实现为迭代式（显式栈），避免长轨迹递归爆栈。</p>
     *
     * @param points    输入点列
     * @param epsilonIn 距离阈值（英寸），{@code <= 0} 时原样返回
     */
    public static List<Pose2d> simplify(List<Pose2d> points, double epsilonIn) {
        if (points == null || points.size() < 3 || epsilonIn <= 0.0d) {
            return points == null ? new ArrayList<Pose2d>() : new ArrayList<Pose2d>(points);
        }
        int count = points.size();
        boolean[] keep = new boolean[count];
        keep[0] = true;
        keep[count - 1] = true;

        // 显式栈：每项 [start, end]
        int[] stack = new int[count * 2];
        int top = 0;
        stack[top++] = 0;
        stack[top++] = count - 1;

        while (top >= 2) {
            int end = stack[--top];
            int start = stack[--top];
            if (end - start < 2) {
                continue;
            }
            double maxDistance = -1.0d;
            int maxIndex = -1;
            for (int i = start + 1; i < end; i++) {
                double distance = perpendicularDistance(points.get(i), points.get(start), points.get(end));
                if (distance > maxDistance) {
                    maxDistance = distance;
                    maxIndex = i;
                }
            }
            if (maxDistance > epsilonIn && maxIndex > 0) {
                keep[maxIndex] = true;
                stack[top++] = start;
                stack[top++] = maxIndex;
                stack[top++] = maxIndex;
                stack[top++] = end;
            }
        }

        List<Pose2d> result = new ArrayList<Pose2d>();
        for (int i = 0; i < count; i++) {
            if (keep[i]) {
                result.add(points.get(i));
            }
        }
        return result;
    }

    /** 点到线段的垂直距离（线段退化成点时返回点到该点的距离）。 */
    public static double perpendicularDistance(Pose2d point, Pose2d lineStart, Pose2d lineEnd) {
        double px = point.position.x;
        double py = point.position.y;
        double ax = lineStart.position.x;
        double ay = lineStart.position.y;
        double bx = lineEnd.position.x;
        double by = lineEnd.position.y;

        double dx = bx - ax;
        double dy = by - ay;
        double lengthSquared = dx * dx + dy * dy;
        if (lengthSquared <= 1e-12d) {
            double ex = px - ax;
            double ey = py - ay;
            return Math.sqrt(ex * ex + ey * ey);
        }
        double t = ((px - ax) * dx + (py - ay) * dy) / lengthSquared;
        if (t < 0.0d) {
            t = 0.0d;
        } else if (t > 1.0d) {
            t = 1.0d;
        }
        double closestX = ax + t * dx;
        double closestY = ay + t * dy;
        double ex = px - closestX;
        double ey = py - closestY;
        return Math.sqrt(ex * ex + ey * ey);
    }

    @Override
    public String toString() {
        return "PoseRecorder{samples=" + samples.size() + ", recording=" + recording
                + ", elapsedMs=" + elapsedMs() + "}";
    }
}
