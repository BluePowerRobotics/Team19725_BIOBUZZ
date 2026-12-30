package org.firstinspires.ftc.teamcode.Auto.Studio.path;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * Hardware-free description of a visualizer path converted to Road Runner calls.
 * Coordinates are in the robot/RR frame (inches, degrees CCW from +x); the
 * visualizer canvas offset is applied once by {@link PathJsonLoader}.
 */
public final class PathPlan {
    public enum Kind { WAIT, SET_TANGENT, SET_REVERSED, CALL }

    public static final class Command {
        public final Kind kind;
        /** WAIT: seconds. SET_TANGENT: degrees. */
        public final double value;
        /** CALL only. */
        public final String route;
        public final String headingMode;
        public final double x;
        public final double y;
        public final double headingDeg;
        public final double endTangentDeg;
        /** CALL: RR builder method name (turnTo, strafeTo, splineToLinearHeading, ...). */
        public final String method;

        private Command(Kind kind, double value, String route, String headingMode, double x, double y,
                        double headingDeg, double endTangentDeg, String method) {
            this.kind = kind;
            this.value = value;
            this.route = route;
            this.headingMode = headingMode;
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.endTangentDeg = endTangentDeg;
            this.method = method;
        }

        static Command wait(double seconds) {
            return new Command(Kind.WAIT, seconds, null, null, 0, 0, 0, 0, "waitSeconds");
        }

        static Command setTangent(double degrees) {
            return new Command(Kind.SET_TANGENT, degrees, null, null, 0, 0, 0, 0, "setTangent");
        }

        static Command setReversed() {
            return new Command(Kind.SET_REVERSED, 0, null, null, 0, 0, 0, 0, "setReversed");
        }

        static Command call(String route, String headingMode, String method, double x, double y,
                            double headingDeg, double endTangentDeg) {
            return new Command(Kind.CALL, 0, route, headingMode, x, y, headingDeg, endTangentDeg, method);
        }
    }

    public final double startX;
    public final double startY;
    public final double startHeadingDeg;
    public final List<Command> commands;
    /** Non-fatal warnings produced while mirroring visualizer semantics. */
    public final List<String> warnings;

    PathPlan(double startX, double startY, double startHeadingDeg, List<Command> commands, List<String> warnings) {
        this.startX = startX;
        this.startY = startY;
        this.startHeadingDeg = startHeadingDeg;
        this.commands = Collections.unmodifiableList(new ArrayList<>(commands));
        this.warnings = Collections.unmodifiableList(new ArrayList<>(warnings));
    }

    public Pose2d startPose() {
        return new Pose2d(startX, startY, Math.toRadians(startHeadingDeg));
    }

    public static String fmt(double d) {
        double rounded = Math.rint(d * 10000.0) / 10000.0;
        if (rounded == Math.rint(rounded)) {
            return Long.toString((long) rounded);
        }
        String s = String.format(Locale.US, "%.4f", rounded);
        while (s.endsWith("0")) {
            s = s.substring(0, s.length() - 1);
        }
        if (s.endsWith(".")) {
            s = s.substring(0, s.length() - 1);
        }
        return s;
    }

    private static String vector(double x, double y) {
        return "new Vector2d(" + fmt(x) + ", " + fmt(y) + ")";
    }

    private static String pose(double x, double y, double headingDeg) {
        return "new Pose2d(" + fmt(x) + ", " + fmt(y) + ", Math.toRadians(" + fmt(headingDeg) + "))";
    }

    private static String deg(double d) {
        return "Math.toRadians(" + fmt(d) + ")";
    }

    /** Road Runner builder call text of one command, exactly matching the visualizer Java export. */
    public static String render(Command c) {
        switch (c.kind) {
            case WAIT:
                return "waitSeconds(" + fmt(c.value) + ")";
            case SET_TANGENT:
                return "setTangent(" + deg(c.value) + ")";
            case SET_REVERSED:
                return "setReversed(true)";
            default:
                break;
        }
        String route = c.route;
        String mode = c.headingMode;
        if ("turn".equals(route)) {
            return "turnTo(" + deg(c.headingDeg) + ")";
        }
        if ("strafeTo".equals(route)) {
            if ("tangent".equals(mode)) {
                return "strafeTo(" + vector(c.x, c.y) + ")";
            }
            if ("constant".equals(mode)) {
                return "strafeToConstantHeading(" + vector(c.x, c.y) + ")";
            }
            return c.method + "(" + vector(c.x, c.y) + ", " + deg(c.headingDeg) + ")";
        }
        if ("splineTo".equals(route)) {
            if ("tangent".equals(mode)) {
                return "splineTo(" + vector(c.x, c.y) + ", " + deg(c.endTangentDeg) + ")";
            }
            if ("constant".equals(mode)) {
                return "splineToConstantHeading(" + vector(c.x, c.y) + ", " + deg(c.endTangentDeg) + ")";
            }
            return c.method + "(" + pose(c.x, c.y, c.headingDeg) + ", " + deg(c.endTangentDeg) + ")";
        }
        double axis = "lineToX".equals(route) ? c.x : c.y;
        if ("tangent".equals(mode)) {
            return c.method + "(" + fmt(axis) + ")";
        }
        if ("constant".equals(mode)) {
            return c.method + "(" + fmt(axis) + ")";
        }
        return c.method + "(" + fmt(axis) + ", " + deg(c.headingDeg) + ")";
    }

    public List<String> callLines() {
        List<String> out = new ArrayList<>();
        for (Command c : commands) {
            out.add(render(c));
        }
        return out;
    }

    /** Chained builder text: "\\n.waitSeconds(...)\\n.strafeTo(...)". Empty when there are no commands. */
    public String builderChain() {
        StringBuilder sb = new StringBuilder();
        for (Command c : commands) {
            sb.append("\n            .").append(render(c));
        }
        return sb.toString();
    }
}
