package org.firstinspires.ftc.teamcode.Auto.Studio.runtime;

import android.os.SystemClock;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Auto.Studio.server.AutoEditorServer;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Low-speed teleop used to pick a pose with the gamepad and publish it over the
 * Auto Studio WebSocket ({@code pick.state}). The web UI shows the live pose and
 * can turn the confirmed snapshot into a named pose.
 *
 * <p>Controls (gamepad1): left stick translates, right stick X rotates,
 * A confirms (freezes), B cancels (releases), START stops via the SDK. The
 * web link must stay alive (any message / heartbeat within the timeout);
 * otherwise the drive is zeroed and the OpMode exits. The drive is also zeroed
 * whenever the OpMode stops, the pose is not finite, or the pose is confirmed.</p>
 */
@TeleOp(name = "Auto Studio Pick Pose", group = "Auto Studio")
public class PickPoseOpMode extends LinearOpMode {
    private static final double DRIVE_SCALE = 0.30;
    private static final double ROTATE_SCALE = 0.25;
    private static final double DEADZONE = 0.08;
    private static final long PUBLISH_PERIOD_MS = 100;
    private static final long HEARTBEAT_WARN_MS = 500;

    @Override
    public void runOpMode() {
        AutoEditorServer server = AutoEditorServer.get();
        MecanumDrive drive;
        try {
            MecanumDrive.useAutoProfile();
        } catch (Throwable ignored) {
        }
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        server.attachPick();
        telemetry.addLine("Pick Pose - A confirm/freeze, B cancel, left stick move, right stick X rotate");
        telemetry.addLine("Open the Auto Studio page and keep it connected; the drive stops if the link is lost.");
        telemetry.update();
        boolean confirmed = false;
        boolean prevA = false;
        boolean prevB = false;
        try {
            waitForStart();
            if (isStopRequested()) {
                return;
            }
            long lastPublish = 0;
            long lastWarn = 0;
            while (opModeIsActive()) {
                long now = SystemClock.elapsedRealtime();
                Pose2d pose = drive.getPoseEstimate();
                Map<String, Object> poseMap = posePayload(pose);
                boolean valid = poseValid(pose);
                boolean linkAlive = server.isWebLinkAlive(System.currentTimeMillis());

                AutoEditorServer.Request req;
                while ((req = server.pollHostRequest(0)) != null) {
                    if ("pick.record".equals(req.type)) {
                        if (!valid) {
                            server.error(req, "POSE_UNAVAILABLE", "localization pose is not finite");
                        } else {
                            confirmed = true;
                            server.reply(req, "pick.recorded", poseResponse(poseMap));
                            server.publishPickState(poseMap, true, true, true, linkAlive);
                        }
                    } else {
                        server.error(req, "UNKNOWN_TYPE", "PickPose only handles pick.record");
                    }
                }

                if (!linkAlive) {
                    drive.setDrivePowers(zeroVelocity());
                    if (now - lastWarn >= HEARTBEAT_WARN_MS) {
                        lastWarn = now;
                        telemetry.addLine("Auto Studio link lost - stopping");
                        telemetry.update();
                    }
                    server.publishPickState(poseMap, valid, confirmed, false, false);
                    break;
                }

                boolean a = gamepad1.a;
                boolean b = gamepad1.b;
                if (a && !prevA) {
                    confirmed = true;
                }
                if (b && !prevB) {
                    confirmed = false;
                }
                prevA = a;
                prevB = b;

                if (confirmed || !valid) {
                    drive.setDrivePowers(zeroVelocity());
                } else {
                    double forward = applyDeadzone(-gamepad1.left_stick_y) * DRIVE_SCALE;
                    double strafe = applyDeadzone(-gamepad1.left_stick_x) * DRIVE_SCALE;
                    double rotate = applyDeadzone(-gamepad1.right_stick_x) * ROTATE_SCALE;
                    drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, strafe), rotate));
                }

                if (valid && now - lastPublish >= PUBLISH_PERIOD_MS) {
                    lastPublish = now;
                    server.publishPickState(poseMap, true, confirmed, true, true);
                    telemetry.addData("pose", "x=%.2f y=%.2f h=%.1f", pose.position.x, pose.position.y,
                            Math.toDegrees(pose.heading.toDouble()));
                    telemetry.addData("confirmed", confirmed);
                    telemetry.update();
                }
                sleep(10);
            }
        } catch (Throwable t) {
            server.error(null, "INTERNAL", t.getClass().getSimpleName() + ": " + t.getMessage());
        } finally {
            try {
                drive.setDrivePowers(zeroVelocity());
            } catch (Throwable ignored) {
            }
            try {
                server.detachPick();
            } catch (Throwable ignored) {
            }
        }
    }

    private static PoseVelocity2d zeroVelocity() {
        return new PoseVelocity2d(new Vector2d(0, 0), 0);
    }

    private static double applyDeadzone(double v) {
        if (Double.isNaN(v) || Math.abs(v) < DEADZONE) {
            return 0;
        }
        double sign = v < 0 ? -1 : 1;
        return sign * Math.min(1.0, (Math.abs(v) - DEADZONE) / (1.0 - DEADZONE));
    }

    private static boolean poseValid(Pose2d pose) {
        return pose != null && Double.isFinite(pose.position.x)
                && Double.isFinite(pose.position.y) && Double.isFinite(pose.heading.toDouble());
    }

    private static Map<String, Object> posePayload(Pose2d pose) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("x", pose.position.x);
        m.put("y", pose.position.y);
        m.put("headingDeg", Math.toDegrees(pose.heading.toDouble()));
        return m;
    }

    private static Map<String, Object> poseResponse(Map<String, Object> poseMap) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("pose", poseMap);
        return m;
    }
}
