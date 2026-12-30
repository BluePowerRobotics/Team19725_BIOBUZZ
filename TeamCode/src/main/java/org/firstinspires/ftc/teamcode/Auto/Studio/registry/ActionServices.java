package org.firstinspires.ftc.teamcode.Auto.Studio.registry;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/** Hardware services injected into action factories (no static mutable switches). */
public interface ActionServices {
    MecanumDrive drive();

    Sweeper sweeper();

    Turret turretBig();

    Turret turretSmall();

    /** Fail-safe stop: zero drive power, stop sweeper, stow both turrets. Null-safe. */
    default void safeStop() {
        MecanumDrive d = drive();
        if (d != null) {
            try {
                d.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
            } catch (RuntimeException ignored) {
                // Hardware may be unavailable during teardown; keep releasing the rest.
            }
        }
        Sweeper s = sweeper();
        if (s != null) {
            try {
                s.setStop();
                s.update();
            } catch (RuntimeException ignored) {
            }
        }
        Turret tb = turretBig();
        if (tb != null) {
            try {
                tb.stop();
                tb.updateStow();
            } catch (RuntimeException ignored) {
            }
        }
        Turret ts = turretSmall();
        if (ts != null) {
            try {
                ts.stop();
                ts.updateStow();
            } catch (RuntimeException ignored) {
            }
        }
    }
}
