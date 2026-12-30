package org.firstinspires.ftc.teamcode.Auto.Studio.registry;

/**
 * One running node action, advanced by the scheduler once per control cycle.
 * Implementations read {@code live} parameters through their {@link ActionArgs}
 * on every {@link #run(long)} call.
 */
public interface NodeAction {
    /** @return true while the action is still running, false when it completed. */
    boolean run(long nowMs);

    /** Release hardware outputs and internal state (timeout, stop, error, completion). */
    default void close() {
    }
}
