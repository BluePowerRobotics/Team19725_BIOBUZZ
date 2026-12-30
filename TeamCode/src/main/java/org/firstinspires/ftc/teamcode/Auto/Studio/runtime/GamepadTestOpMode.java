package org.firstinspires.ftc.teamcode.Auto.Studio.runtime;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * Minimal LinearOpMode for verifying the FtcDashboard virtual/keyboard gamepad
 * injection and its 500 ms watchdog. The drive follows gamepad1 (low speed) so
 * the watchdog zeroing is visible on the bench; gamepad2 is echoed in telemetry.
 * All output is zeroed when the OpMode stops.
 */
@TeleOp(name = "Auto Studio Gamepad Test", group = "Auto Studio")
public class GamepadTestOpMode extends LinearOpMode {
    private static final double SCALE = 0.25;
    private static final double DEADZONE = 0.08;

    @Override
    public void runOpMode() {
        MecanumDrive drive;
        try {
            MecanumDrive.useAutoProfile();
        } catch (Throwable ignored) {
        }
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        telemetry.addLine("Gamepad test: drive with gamepad1 left/right sticks (low speed)");
        telemetry.addLine("Use the FtcDashboard Gamepad View or send RECEIVE_GAMEPAD_STATE; input zeroes after ~500 ms without packets.");
        telemetry.update();
        try {
            waitForStart();
            if (isStopRequested()) {
                return;
            }
            while (opModeIsActive()) {
                double forward = applyDeadzone(-gamepad1.left_stick_y) * SCALE;
                double strafe = applyDeadzone(-gamepad1.left_stick_x) * SCALE;
                double rotate = applyDeadzone(-gamepad1.right_stick_x) * SCALE;
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, strafe), rotate));
                telemetry.addData("gp1", "lx=%.2f ly=%.2f rx=%.2f ry=%.2f A=%s B=%s X=%s Y=%s LB=%s RB=%s",
                        gamepad1.left_stick_x, gamepad1.left_stick_y,
                        gamepad1.right_stick_x, gamepad1.right_stick_y,
                        gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y,
                        gamepad1.left_bumper, gamepad1.right_bumper);
                telemetry.addData("gp1 triggers", "lt=%.2f rt=%.2f", gamepad1.left_trigger, gamepad1.right_trigger);
                telemetry.addData("gp2", "lx=%.2f ly=%.2f rx=%.2f ry=%.2f A=%s B=%s X=%s Y=%s",
                        gamepad2.left_stick_x, gamepad2.left_stick_y,
                        gamepad2.right_stick_x, gamepad2.right_stick_y,
                        gamepad2.a, gamepad2.b, gamepad2.x, gamepad2.y);
                telemetry.update();
                sleep(15);
            }
        } finally {
            try {
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
            } catch (Throwable ignored) {
            }
        }
    }

    private static double applyDeadzone(double v) {
        if (Double.isNaN(v) || Math.abs(v) < DEADZONE) {
            return 0;
        }
        double sign = v < 0 ? -1 : 1;
        return sign * Math.min(1.0, (Math.abs(v) - DEADZONE) / (1.0 - DEADZONE));
    }
}
