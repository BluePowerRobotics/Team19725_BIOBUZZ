package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

/** A compiled node argument: literal, parameter reference, pose reference or expression. */
public final class ArgRef {
    public enum Kind { LITERAL, PARAM, POSE, EXPR }

    public final Kind kind;
    public final Object literal;
    public final String name;
    public final Expr expr;

    private ArgRef(Kind kind, Object literal, String name, Expr expr) {
        this.kind = kind;
        this.literal = literal;
        this.name = name;
        this.expr = expr;
    }

    public static ArgRef literal(Object value) {
        return new ArgRef(Kind.LITERAL, value, null, null);
    }

    public static ArgRef param(String name) {
        return new ArgRef(Kind.PARAM, null, name, null);
    }

    public static ArgRef pose(String name) {
        return new ArgRef(Kind.POSE, null, name, null);
    }

    public static ArgRef expr(Expr expr) {
        return new ArgRef(Kind.EXPR, null, null, expr);
    }
}
