package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;

/** One node of the program graph: an action id, its resolved arguments and an optional timeout. */
public final class NodeSpec {
    public final String id;
    public final String action;
    public final Map<String, ArgRef> args;
    /** 0 means no timeout. Positive values are milliseconds. */
    public final long timeoutMs;
    /**
     * Optional timeline window in milliseconds from program start: the runner
     * waits until {@code startMs} before entering this node, and treats
     * {@code endMs - startMs} as an additional duration limit. A negative
     * value means "not scheduled" (legacy sequential behaviour).
     */
    public final long startMs;
    /** End of the timeline window; negative means no scheduled end. */
    public final long endMs;

    public NodeSpec(String id, String action, Map<String, ArgRef> args, long timeoutMs) {
        this(id, action, args, timeoutMs, -1L, -1L);
    }

    public NodeSpec(String id, String action, Map<String, ArgRef> args, long timeoutMs,
            long startMs, long endMs) {
        this.id = id;
        this.action = action;
        this.args = args == null ? Collections.<String, ArgRef>emptyMap()
                : Collections.unmodifiableMap(new LinkedHashMap<>(args));
        this.timeoutMs = timeoutMs;
        this.startMs = startMs;
        this.endMs = endMs;
    }

    public boolean hasTimeout() {
        return timeoutMs > 0;
    }

    /** True when the node has a timeline start offset. */
    public boolean hasStart() {
        return startMs >= 0;
    }

    /** True when the node has a timeline end (a finite window). */
    public boolean hasWindow() {
        return startMs >= 0 && endMs > startMs;
    }

    /** Duration limit enforced by the runner: the smaller of timeoutMs and the timeline window. */
    public long effectiveTimeoutMs() {
        long effective = timeoutMs;
        if (hasWindow()) {
            long window = endMs - startMs;
            effective = effective > 0 ? Math.min(effective, window) : window;
        }
        return effective;
    }
}
