package org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.utility.PoseRecorder;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Deque;
import java.util.List;

/**
 * 20Hz 采样 {@code {ms,x,y,heading,nodeId}}，上限 3000 条，可导出 JSON（CONTRACT §4.2 trail）。
 *
 * <p>与 {@link PoseRecorder} 的分工：PoseRecorder 是 50Hz 原始录制 + RDP 抽稀（标定用），
 * TraceRecorder 是 20Hz 低带宽轨迹（回放/实时帧用），两者都只依赖 {@link Pose2d}，
 * 不 import 任何 Controllers 类。</p>
 *
 * <p>环形缓冲：满 3000 条后丢弃最旧的，保证长时间跑不会吃光内存。</p>
 */
public final class TraceRecorder {

    /** 采样周期 20Hz = 50ms。 */
    public static final long SAMPLE_PERIOD_MS = 50L;
    /** 上限条数（CONTRACT）。 */
    public static final int MAX_SAMPLES = 3000;
    /** 实时帧 trail 取最近 3 秒。 */
    public static final long TRAIL_WINDOW_MS = 3000L;
    /** trail 抽稀阈值（英寸）。 */
    public static final double TRAIL_EPSILON_IN = 0.75d;

    /** 单条采样。 */
    public static final class Sample {
        public final long ms;
        public final double x;
        public final double y;
        public final double heading;
        public final String nodeId;

        public Sample(long ms, double x, double y, double heading, String nodeId) {
            this.ms = ms;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.nodeId = nodeId == null ? "" : nodeId;
        }

        public Sample(long ms, Pose2d pose, String nodeId) {
            this(ms,
                    pose == null ? 0.0d : pose.position.x,
                    pose == null ? 0.0d : pose.position.y,
                    pose == null ? 0.0d : pose.heading.toDouble(),
                    nodeId);
        }

        @Override
        public String toString() {
            return "Sample{" + ms + ", " + x + ", " + y + ", " + heading + ", " + nodeId + "}";
        }
    }

    private final Deque<Sample> samples = new ArrayDeque<Sample>(MAX_SAMPLES + 1);
    private final int capacity;

    private boolean recording = true;
    private long lastSampleMs = Long.MIN_VALUE;
    private String programHash = "";

    public TraceRecorder() {
        this(MAX_SAMPLES);
    }

    public TraceRecorder(int capacity) {
        this.capacity = capacity > 0 ? capacity : MAX_SAMPLES;
    }

    // ==================== 控制 ====================

    public void start() {
        recording = true;
    }

    public void stop() {
        recording = false;
    }

    public boolean isRecording() {
        return recording;
    }

    public void clear() {
        samples.clear();
        lastSampleMs = Long.MIN_VALUE;
    }

    public void programHash(String hash) {
        this.programHash = hash == null ? "" : hash;
    }

    public String programHash() {
        return programHash;
    }

    // ==================== 采样 ====================

    /**
     * 按 20Hz 节流采样。主循环每帧调用即可。
     *
     * @return 本次是否真的记下了一条
     */
    public boolean sample(long nowMs, Pose2d pose, String nodeId) {
        if (!recording || pose == null) {
            return false;
        }
        if (lastSampleMs != Long.MIN_VALUE && nowMs - lastSampleMs < SAMPLE_PERIOD_MS) {
            return false;
        }
        append(new Sample(nowMs, pose, nodeId));
        lastSampleMs = nowMs;
        return true;
    }

    /** 无视节流强制记一条（节点切换等关键帧用）。 */
    public void forceSample(long nowMs, Pose2d pose, String nodeId) {
        if (pose == null) {
            return;
        }
        append(new Sample(nowMs, pose, nodeId));
        lastSampleMs = nowMs;
    }

    private void append(Sample sample) {
        while (samples.size() >= capacity) {
            samples.pollFirst();
        }
        samples.addLast(sample);
    }

    // ==================== 读取 ====================

    public int size() {
        return samples.size();
    }

    public boolean isEmpty() {
        return samples.isEmpty();
    }

    public List<Sample> samples() {
        return Collections.unmodifiableList(new ArrayList<Sample>(samples));
    }

    /** 最近 {@code windowMs} 内的采样。 */
    public List<Sample> recent(long windowMs) {
        if (windowMs <= 0 || samples.isEmpty()) {
            return new ArrayList<Sample>();
        }
        long threshold = Long.MIN_VALUE;
        Sample last = samples.peekLast();
        if (last != null) {
            threshold = last.ms - windowMs;
        }
        List<Sample> result = new ArrayList<Sample>();
        for (Sample sample : samples) {
            if (sample.ms >= threshold) {
                result.add(sample);
            }
        }
        return result;
    }

    /**
     * CONTRACT §4.2 的 {@code trail}：最近 3 秒，RDP 抽稀（0.75 in），返回
     * {@code [[x,y],[x,y],...]}。
     */
    public String trailJson() {
        List<Sample> window = recent(TRAIL_WINDOW_MS);
        List<Pose2d> poses = new ArrayList<Pose2d>(window.size());
        for (int i = 0; i < window.size(); i++) {
            Sample sample = window.get(i);
            poses.add(new Pose2d(sample.x, sample.y, sample.heading));
        }
        List<Pose2d> simplified = PoseRecorder.simplify(poses, TRAIL_EPSILON_IN);
        StringBuilder builder = new StringBuilder(simplified.size() * 24 + 8);
        builder.append('[');
        for (int i = 0; i < simplified.size(); i++) {
            if (i > 0) {
                builder.append(',');
            }
            Pose2d pose = simplified.get(i);
            builder.append('[')
                    .append(org.firstinspires.ftc.teamcode.utility.AutoTelemetryPublisher
                            .round1(pose.position.x))
                    .append(',')
                    .append(org.firstinspires.ftc.teamcode.utility.AutoTelemetryPublisher
                            .round1(pose.position.y))
                    .append(']');
        }
        builder.append(']');
        return builder.toString();
    }

    // ==================== 导出 ====================

    /**
     * 导出 CONTRACT §3.2 {@code trace.data}：
     * {@code {"programHash":"..","samples":[{"ms":..,"x":..,"y":..,"heading":..,"nodeId":".."}]}}。
     */
    public String toJson() {
        StringBuilder builder = new StringBuilder(samples.size() * 72 + 64);
        builder.append('{');
        builder.append("\"programHash\":\"").append(escape(programHash)).append('"');
        builder.append(",\"samples\":[");
        boolean first = true;
        for (Sample sample : samples) {
            if (!first) {
                builder.append(',');
            }
            first = false;
            builder.append('{');
            builder.append("\"ms\":").append(sample.ms);
            builder.append(",\"x\":").append(round3(sample.x));
            builder.append(",\"y\":").append(round3(sample.y));
            builder.append(",\"heading\":").append(round3(sample.heading));
            builder.append(",\"nodeId\":\"").append(escape(sample.nodeId)).append('"');
            builder.append('}');
        }
        builder.append("]}");
        return builder.toString();
    }

    /** 只导出 samples 数组（内嵌到别的响应里用）。 */
    public String samplesJson() {
        String full = toJson();
        int index = full.indexOf("\"samples\":");
        if (index < 0) {
            return "[]";
        }
        return full.substring(index + "\"samples\":".length(), full.length() - 1);
    }

    // ==================== 工具 ====================

    private static String round3(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return "0";
        }
        long scaled = Math.round(value * 1000.0d);
        boolean negative = scaled < 0;
        if (negative) {
            scaled = -scaled;
        }
        StringBuilder builder = new StringBuilder(12);
        if (negative) {
            builder.append('-');
        }
        builder.append(scaled / 1000L).append('.');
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

    private static String escape(String text) {
        return org.firstinspires.ftc.teamcode.utility.AutoTelemetryPublisher.escape(text);
    }

    @Override
    public String toString() {
        return "TraceRecorder{samples=" + samples.size() + ", recording=" + recording + "}";
    }
}
