package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

/** A directed edge of the program graph. GATE edges carry a boolean expression. */
public final class EdgeSpec {
    public enum When {
        ON_DONE, ON_TIMEOUT, GATE;

        public static When fromJson(String s) {
            if (s == null) {
                return ON_DONE;
            }
            switch (s) {
                case "ON_DONE":
                    return ON_DONE;
                case "ON_TIMEOUT":
                    return ON_TIMEOUT;
                case "GATE":
                    return GATE;
                default:
                    throw new IllegalArgumentException("unknown edge when '" + s + "'");
            }
        }

        public String jsonName() {
            return name();
        }
    }

    public final String from;
    public final String to;
    public final When when;
    /** Present only for {@link When#GATE}. */
    public final Expr gate;
    /** Original gate text, for diagnostics and export. */
    public final String gateSource;

    public EdgeSpec(String from, String to, When when, Expr gate, String gateSource) {
        this.from = from;
        this.to = to;
        this.when = when;
        this.gate = gate;
        this.gateSource = gateSource;
    }

    public boolean isGate() {
        return when == When.GATE;
    }
}
