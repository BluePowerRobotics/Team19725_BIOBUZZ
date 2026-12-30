package org.firstinspires.ftc.teamcode.Auto.Studio.registry;

import java.util.Map;

import com.acmerobotics.roadrunner.Pose2d;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ArgRef;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.NodeSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.PoseSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.params.RuntimeParams;
import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathPlan;

/**
 * Resolved node arguments. Resolution is evaluated on every call against the
 * live parameter values, so {@code live} params take effect on the next control
 * cycle while {@code nextNode}/{@code restart} params stay frozen at the value
 * snapshotted when the node was built.
 */
public final class ActionArgs {
    private final AutoProgram program;
    private final NodeSpec node;
    private final RuntimeParams params;
    private final ActionServices services;

    public ActionArgs(AutoProgram program, NodeSpec node, RuntimeParams params, ActionServices services) {
        this.program = program;
        this.node = node;
        this.params = params;
        this.services = services;
    }

    public AutoProgram program() {
        return program;
    }

    public NodeSpec node() {
        return node;
    }

    public RuntimeParams params() {
        return params;
    }

    public ActionServices services() {
        return services;
    }

    public Object resolve(String argName) {
        ArgRef ref = node.args.get(argName);
        if (ref == null) {
            throw new IllegalArgumentException("node '" + node.id + "': unknown argument '" + argName + "'");
        }
        switch (ref.kind) {
            case LITERAL:
                return ref.literal;
            case PARAM:
                return params.currentValue(ref.name);
            case POSE: {
                PoseSpec p = program.poses.get(ref.name);
                if (p == null) {
                    throw new IllegalArgumentException("node '" + node.id + "': unknown pose '" + ref.name + "'");
                }
                return p;
            }
            case EXPR:
                return ref.expr.eval(params.currentView());
            default:
                throw new IllegalStateException("unknown arg ref kind " + ref.kind);
        }
    }

    public double number(String argName) {
        Object v = resolve(argName);
        if (!(v instanceof Number)) {
            throw new IllegalArgumentException("argument '" + argName + "' must be a number");
        }
        return ((Number) v).doubleValue();
    }

    public int integer(String argName) {
        double d = number(argName);
        if (d != Math.rint(d)) {
            throw new IllegalArgumentException("argument '" + argName + "' must be an integer");
        }
        return (int) d;
    }

    public boolean bool(String argName) {
        Object v = resolve(argName);
        if (!(v instanceof Boolean)) {
            throw new IllegalArgumentException("argument '" + argName + "' must be a boolean");
        }
        return (Boolean) v;
    }

    public String string(String argName) {
        Object v = resolve(argName);
        if (!(v instanceof String)) {
            throw new IllegalArgumentException("argument '" + argName + "' must be a string");
        }
        return (String) v;
    }

    public PoseSpec poseSpec(String argName) {
        Object v = resolve(argName);
        if (!(v instanceof PoseSpec)) {
            throw new IllegalArgumentException("argument '" + argName + "' must be a pose reference ($pose)");
        }
        return (PoseSpec) v;
    }

    public Pose2d pose2d(String argName) {
        PoseSpec p = poseSpec(argName);
        return new Pose2d(p.x, p.y, p.headingRad());
    }

    public PathPlan path(String argName) {
        String id = string(argName);
        PathPlan p = program.paths.get(id);
        if (p == null) {
            throw new IllegalArgumentException("node '" + node.id + "': unknown path '" + id + "'");
        }
        return p;
    }

    public Map<String, Object> liveView() {
        return params.currentView();
    }
}
