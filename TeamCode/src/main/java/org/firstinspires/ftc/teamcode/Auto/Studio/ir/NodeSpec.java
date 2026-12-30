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

    public NodeSpec(String id, String action, Map<String, ArgRef> args, long timeoutMs) {
        this.id = id;
        this.action = action;
        this.args = args == null ? Collections.<String, ArgRef>emptyMap()
                : Collections.unmodifiableMap(new LinkedHashMap<>(args));
        this.timeoutMs = timeoutMs;
    }

    public boolean hasTimeout() {
        return timeoutMs > 0;
    }
}
