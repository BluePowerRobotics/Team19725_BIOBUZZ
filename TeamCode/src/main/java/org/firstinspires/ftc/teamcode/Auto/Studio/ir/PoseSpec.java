package org.firstinspires.ftc.teamcode.Auto.Studio.ir;

/** A named pose in the robot (Road Runner) coordinate frame: inches, degrees CCW from +x. */
public final class PoseSpec {
    public final double x;
    public final double y;
    public final double headingDeg;

    public PoseSpec(double x, double y, double headingDeg) {
        if (Double.isNaN(x) || Double.isInfinite(x) || Double.isNaN(y) || Double.isInfinite(y)
                || Double.isNaN(headingDeg) || Double.isInfinite(headingDeg)) {
            throw new IllegalArgumentException("pose values must be finite");
        }
        this.x = x;
        this.y = y;
        this.headingDeg = headingDeg;
    }

    public double headingRad() {
        return Math.toRadians(headingDeg);
    }
}
