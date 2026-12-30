package org.firstinspires.ftc.teamcode.Auto.Studio.runtime;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.EdgeSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.NodeSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.params.RuntimeParams;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionArgs;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionRegistry;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionServices;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.NodeAction;

/**
 * Drives an {@link AutoProgram} one control cycle at a time. Purely synchronous
 * and clock-injected so it can be exercised from JVM tests without Android.
 *
 * <p>Edge selection after a node ends: GATE edges in declaration order first,
 * then {@code ON_DONE} for a completed action or {@code ON_TIMEOUT} for a
 * timeout/error. No matching edge terminates the program: {@code DONE} after a
 * normal completion, {@code ERROR} otherwise. Hardware is always released via
 * {@link ActionServices#safeStop()} on stop, completion and error.
 */
public final class ProgramRunner {
    public enum State { IDLE, RUNNING, DONE, STOPPED, ERROR }

    /** Guard against programs that chain zero-duration actions within one tick. */
    public static final int MAX_NODE_TRANSITIONS_PER_TICK = 64;

    private enum Outcome { DONE, TIMEOUT, ERROR }

    private final ActionRegistry registry;
    private final ActionServices services;

    private AutoProgram program;
    private RuntimeParams params;
    private State state = State.IDLE;
    private String currentNodeId;
    private String lastNodeId;
    private NodeAction currentAction;
    private long nodeStartMs;
    private boolean nodeEntered;
    /** Clock reading of the first tick of this run; timeline offsets are relative to it. */
    private long runStartMs = -1L;
    private String buildError;
    private String lastError;
    private String lastOutcome;

    public ProgramRunner(ActionRegistry registry, ActionServices services) {
        if (registry == null) {
            throw new IllegalArgumentException("registry required");
        }
        this.registry = registry;
        this.services = services;
    }

    /** Load a parsed program. Any running action is closed and hardware stopped; state becomes IDLE. */
    public void load(AutoProgram program, RuntimeParams params) {
        if (program == null) {
            throw new IllegalArgumentException("program required");
        }
        if (params == null) {
            throw new IllegalArgumentException("params required");
        }
        if (currentAction != null) {
            closeCurrentQuietly();
        }
        if (services != null) {
            services.safeStop();
        }
        this.program = program;
        this.params = params;
        this.state = State.IDLE;
        this.currentNodeId = null;
        this.lastNodeId = null;
        this.nodeEntered = false;
        this.runStartMs = -1L;
        this.buildError = null;
        this.lastError = null;
        this.lastOutcome = null;
    }

    /** Start from the entry node. Pending parameter values are applied first. */
    public void start() {
        if (program == null || params == null) {
            throw new IllegalStateException("no program loaded");
        }
        if (currentAction != null) {
            closeCurrentQuietly();
        }
        if (services != null) {
            services.safeStop();
        }
        params.restart();
        this.state = State.RUNNING;
        this.currentNodeId = program.entry;
        this.lastNodeId = null;
        this.nodeEntered = false;
        this.runStartMs = -1L;
        this.buildError = null;
        this.lastError = null;
        this.lastOutcome = null;
    }

    /** Stop the running program, close the active node, and stop hardware. */
    public void stop() {
        if (currentAction != null) {
            closeCurrentQuietly();
        }
        if (services != null) {
            services.safeStop();
        }
        if (state != State.IDLE) {
            state = State.STOPPED;
        }
        currentNodeId = null;
    }

    /** Stop the current run and start again from the entry node, applying pending values. */
    public void restart() {
        if (program == null || params == null) {
            throw new IllegalStateException("no program loaded");
        }
        if (currentAction != null) {
            closeCurrentQuietly();
        }
        if (services != null) {
            services.safeStop();
        }
        params.restart();
        this.state = State.RUNNING;
        this.currentNodeId = program.entry;
        this.lastNodeId = null;
        this.nodeEntered = false;
        this.runStartMs = -1L;
        this.buildError = null;
        this.lastError = null;
        this.lastOutcome = null;
    }

    /** Live parameter update; apply timing is decided by {@link RuntimeParams#set(String, Object)}. */
    public void setParam(String name, Object value) {
        if (params == null) {
            throw new IllegalStateException("no program loaded");
        }
        params.set(name, value);
    }

    /**
     * Advance the program by one control cycle.
     *
     * @param nowMs monotonic clock in milliseconds, shared with subsequent calls
     */
    public void tick(long nowMs) {
        if (state != State.RUNNING) {
            return;
        }
        if (runStartMs < 0) {
            runStartMs = nowMs;
        }
        int transitions = 0;
        while (state == State.RUNNING) {
            if (currentAction == null) {
                if (buildError == null) {
                    if (currentNodeId == null) {
                        finish(State.DONE, null);
                        return;
                    }
                    // Timeline scheduling: a node with a startMs window is not entered
                    // until that offset has elapsed since the first tick of this run.
                    NodeSpec pending = program.nodes.get(currentNodeId);
                    if (pending != null && pending.hasStart() && nowMs - runStartMs < pending.startMs) {
                        return;
                    }
                    enterNode(nowMs);
                    if (currentAction == null && buildError == null) {
                        // Defensive: enterNode always yields an action or a build error.
                        buildError = "node '" + currentNodeId + "' produced no action";
                    }
                }
            }

            String nodeId = currentNodeId;
            Outcome outcome;
            if (buildError != null) {
                outcome = Outcome.ERROR;
                lastError = buildError;
                buildError = null;
            } else {
                outcome = runNode(currentAction, nowMs, nodeId);
                if (outcome == null) {
                    return;
                }
            }

            closeCurrentQuietly();
            lastOutcome = outcome.name();

            String next;
            try {
                next = selectNext(nodeId, outcome);
            } catch (RuntimeException e) {
                finish(State.ERROR, "gate evaluation failed after node '" + nodeId + "': " + describe(e));
                return;
            }

            if (next == null) {
                if (outcome == Outcome.DONE) {
                    finish(State.DONE, null);
                } else {
                    finish(State.ERROR, lastError != null ? lastError
                            : "node '" + nodeId + "' failed");
                }
                return;
            }
            if (++transitions > MAX_NODE_TRANSITIONS_PER_TICK) {
                finish(State.ERROR, "too many node transitions within one tick (possible zero-duration cycle)");
                return;
            }
            currentNodeId = next;
            nodeEntered = false;
            currentAction = null;
            buildError = null;
        }
    }

    /** @return null if the action is still running, else the outcome. */
    private Outcome runNode(NodeAction action, long nowMs, String nodeId) {
        Outcome outcome;
        try {
            boolean running = action.run(nowMs);
            outcome = running ? null : Outcome.DONE;
        } catch (Throwable t) {
            lastError = "node '" + nodeId + "' failed: " + describe(t);
            return Outcome.ERROR;
        }
        if (outcome != null) {
            return outcome;
        }
        long timeoutMs = program.nodes.get(nodeId).effectiveTimeoutMs();
        if (timeoutMs > 0 && nodeEntered && nowMs - nodeStartMs >= timeoutMs) {
            lastError = "node '" + nodeId + "' timed out after " + timeoutMs + " ms";
            return Outcome.TIMEOUT;
        }
        return null;
    }

    private String selectNext(String nodeId, Outcome outcome) {
        List<EdgeSpec> edges = program.edgesFrom(nodeId);
        Map<String, Object> view = params.currentView();
        for (EdgeSpec e : edges) {
            if (!e.isGate()) {
                continue;
            }
            Object v;
            try {
                v = e.gate.eval(view);
            } catch (RuntimeException ex) {
                throw new IllegalArgumentException("edge '"
                        + (e.gateSource == null ? "?" : e.gateSource) + "' -> '" + e.to + "': " + describe(ex), ex);
            }
            if (!(v instanceof Boolean)) {
                throw new IllegalArgumentException("gate edge to '" + e.to + "' did not evaluate to boolean");
            }
            if ((Boolean) v) {
                return e.to;
            }
        }
        EdgeSpec.When wanted = outcome == Outcome.DONE ? EdgeSpec.When.ON_DONE : EdgeSpec.When.ON_TIMEOUT;
        for (EdgeSpec e : edges) {
            if (e.when == wanted) {
                return e.to;
            }
        }
        return null;
    }

    private void enterNode(long nowMs) {
        nodeStartMs = nowMs;
        nodeEntered = true;
        currentAction = null;
        buildError = null;
        NodeSpec node = program.nodes.get(currentNodeId);
        if (node == null) {
            buildError = "node '" + currentNodeId + "' is not defined";
            return;
        }
        try {
            params.beginNode();
            ActionRegistry.Registered reg = registry.get(node.action);
            if (reg == null) {
                buildError = "node '" + node.id + "': unknown action '" + node.action + "'";
                return;
            }
            if (reg.factory == null) {
                buildError = "node '" + node.id + "': action '" + node.action + "' has no runtime factory";
                return;
            }
            ActionArgs args = new ActionArgs(program, node, params, services);
            NodeAction action = reg.factory.create(args);
            if (action == null) {
                buildError = "node '" + node.id + "': action '" + node.action + "' factory returned null";
                return;
            }
            currentAction = action;
        } catch (Throwable t) {
            buildError = "node '" + node.id + "' failed to start: " + describe(t);
            currentAction = null;
        }
    }

    private void closeCurrentQuietly() {
        NodeAction action = currentAction;
        currentAction = null;
        if (currentNodeId != null) {
            lastNodeId = currentNodeId;
        }
        if (action != null) {
            try {
                action.close();
            } catch (Throwable t) {
                if (lastError == null) {
                    lastError = "node '" + lastNodeId + "' close failed: " + describe(t);
                }
            }
        }
    }

    private void finish(State terminal, String error) {
        if (currentAction != null) {
            closeCurrentQuietly();
        }
        if (services != null) {
            services.safeStop();
        }
        state = terminal;
        currentNodeId = null;
        buildError = null;
        if (error != null) {
            lastError = error;
        }
    }

    private static String describe(Throwable t) {
        String msg = t.getMessage();
        return msg == null || msg.isEmpty() ? t.getClass().getSimpleName() : msg;
    }

    // ---- read-only inspection (for the dashboard protocol and tests) ----

    public State state() {
        return state;
    }

    public boolean isRunning() {
        return state == State.RUNNING;
    }

    public AutoProgram program() {
        return program;
    }

    public RuntimeParams params() {
        return params;
    }

    public String currentNodeId() {
        return currentNodeId;
    }

    public String lastNodeId() {
        return lastNodeId;
    }

    public String lastError() {
        return lastError;
    }

    public String lastOutcome() {
        return lastOutcome;
    }

    public Map<String, Object> status() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("state", state.name());
        m.put("node", currentNodeId);
        m.put("lastNode", lastNodeId);
        m.put("lastOutcome", lastOutcome);
        m.put("error", lastError);
        m.put("program", program == null ? null : program.name);
        m.put("programName", program == null ? null : program.name);
        if (params != null) {
            m.put("params", params.status());
        }
        return m;
    }
}
