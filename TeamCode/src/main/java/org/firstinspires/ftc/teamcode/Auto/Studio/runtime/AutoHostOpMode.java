package org.firstinspires.ftc.teamcode.Auto.Studio.runtime;

import android.os.SystemClock;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Auto.Studio.Json;
import org.firstinspires.ftc.teamcode.Auto.Studio.actions.BuiltinActions;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ProgramParser;
import org.firstinspires.ftc.teamcode.Auto.Studio.params.RuntimeParams;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionRegistry;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionServices;
import org.firstinspires.ftc.teamcode.Auto.Studio.server.AutoEditorServer;
import org.firstinspires.ftc.teamcode.Auto.Studio.server.ProgramStore;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Hosts the Auto Studio runtime on the robot. The OpMode itself owns all
 * hardware access and advances {@link ProgramRunner} one tick per loop; the
 * web frontend talks to it through {@link AutoEditorServer}.
 *
 * <p>LinearOpMode is required: the FtcDashboard gamepad-injection watchdog
 * only protects LinearOpModes, and every program/test OpMode in this project
 * follows that rule.</p>
 *
 * <p>During INIT the server is attached so the web UI can already inspect the
 * registry and saved programs. After START the saved {@code main} program is
 * loaded and run when present, so the robot can run standalone from the Driver
 * Station. The web UI can run any program, stop it, and change parameters
 * while the OpMode is active.</p>
 */
@Autonomous(name = "Auto Studio", group = "Auto Studio")
public class AutoHostOpMode extends LinearOpMode {
    private AutoEditorServer server;
    private MecanumDrive drive;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;
    private ActionServices services;
    private ActionRegistry registry;
    private ProgramRunner runner;
    private String lastStatusKey;
    private long lastStatusMs;
    private long lastTelemetryMs;

    @Override
    public void runOpMode() {
        server = AutoEditorServer.get();
        registry = BuiltinActions.registry();
        try {
            MecanumDrive.useAutoProfile();
        } catch (Throwable ignored) {
        }
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        services = new ActionServices() {
            @Override
            public MecanumDrive drive() {
                return drive;
            }

            @Override
            public Sweeper sweeper() {
                return sweeper;
            }

            @Override
            public Turret turretBig() {
                return turretBig;
            }

            @Override
            public Turret turretSmall() {
                return turretSmall;
            }
        };
        runner = new ProgramRunner(registry, services);
        server.attachHost();
        lastStatusKey = null;
        lastStatusMs = 0;
        lastTelemetryMs = 0;
        publish(false);
        telemetry.addData("Auto Studio", "Ready - open http://<robot-ip>:8080/auto/");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            cleanup();
            return;
        }

        // Standalone behavior: run the saved main program if it exists.
        try {
            String raw = ProgramStore.load(ProgramStore.MAIN);
            if (raw != null) {
                AutoProgram program = new ProgramParser(registry).parse(Json.parse(raw));
                RuntimeParams params = new RuntimeParams(program);
                runner.load(program, params);
                runner.start();
                publish(true);
            }
        } catch (Throwable t) {
            telemetry.addData("Auto Studio", "main program failed to load: " + t.getMessage());
            telemetry.update();
        }

        while (opModeIsActive()) {
            long now = SystemClock.elapsedRealtime();
            AutoEditorServer.Request req;
            while ((req = server.pollHostRequest(0)) != null) {
                try {
                    handleRequest(req);
                } catch (Throwable t) {
                    server.error(req, "INTERNAL", describe(t));
                }
            }
            try {
                runner.tick(now);
            } catch (Throwable t) {
                server.error(null, "INTERNAL", "runner tick failed: " + describe(t));
            }
            publish(true);
            if (now - lastTelemetryMs >= 100) {
                lastTelemetryMs = now;
                broadcastTelemetry(now);
            }
            sleep(5);
        }
        cleanup();
    }

    private void cleanup() {
        try {
            runner.stop();
        } catch (Throwable ignored) {
        }
        try {
            services.safeStop();
        } catch (Throwable ignored) {
        }
        try {
            server.publishStatus(runner.status());
        } catch (Throwable ignored) {
        }
        server.detachHost();
    }

    private void handleRequest(AutoEditorServer.Request req) {
        if ("program.run".equals(req.type)) {
            handleRun(req);
        } else if ("program.stop".equals(req.type)) {
            runner.stop();
            Map<String, Object> status = runner.status();
            server.reply(req, "program.stopped", status);
            server.publishStatus(status);
            lastStatusKey = null;
        } else if ("program.state".equals(req.type)) {
            server.reply(req, "program.state", runner.status());
        } else if ("params.state".equals(req.type)) {
            server.reply(req, "params.state", paramsPayload());
        } else if ("params.set".equals(req.type)) {
            handleParamsSet(req);
        } else if ("pick.record".equals(req.type)) {
            handlePickRecord(req);
        } else {
            server.error(req, "UNKNOWN_TYPE", "unsupported host request: " + req.type);
        }
    }

    private void handleRun(AutoEditorServer.Request req) {
        Object programObj = req.payload.get("program");
        String name = req.payload.get("name") instanceof String ? (String) req.payload.get("name") : null;
        if (programObj == null && name == null) {
            server.error(req, "BAD_REQUEST", "program or name required");
            return;
        }
        AutoProgram program;
        try {
            if (programObj != null) {
                program = new ProgramParser(registry).parse(programObj);
            } else {
                String raw = ProgramStore.load(name);
                if (raw == null) {
                    server.error(req, "NOT_FOUND", "program not found: " + name);
                    return;
                }
                program = new ProgramParser(registry).parse(Json.parse(raw));
            }
        } catch (RuntimeException e) {
            server.error(req, "PROGRAM_INVALID", describe(e));
            return;
        }
        RuntimeParams params = new RuntimeParams(program);
        Object overrides = req.payload.get("params");
        if (overrides instanceof Map) {
            try {
                Map<?, ?> map = (Map<?, ?>) overrides;
                for (Map.Entry<?, ?> e : map.entrySet()) {
                    params.set(String.valueOf(e.getKey()), e.getValue());
                }
            } catch (RuntimeException e) {
                server.error(req, "PARAM_INVALID", describe(e));
                return;
            }
        }
        runner.load(program, params);
        runner.start();
        Map<String, Object> status = runner.status();
        server.reply(req, "program.started", status);
        server.publishStatus(status);
        lastStatusKey = null;
    }

    private void handleParamsSet(AutoEditorServer.Request req) {
        if (runner.params() == null) {
            server.error(req, "NO_PROGRAM", "no program loaded");
            return;
        }
        try {
            Object values = req.payload.get("values");
            if (values instanceof Map) {
                Map<?, ?> map = (Map<?, ?>) values;
                for (Map.Entry<?, ?> e : map.entrySet()) {
                    runner.setParam(String.valueOf(e.getKey()), e.getValue());
                }
            } else {
                Object name = req.payload.get("name");
                if (!(name instanceof String)) {
                    server.error(req, "BAD_REQUEST", "name/value or values required");
                    return;
                }
                runner.setParam((String) name, req.payload.get("value"));
            }
        } catch (RuntimeException e) {
            server.error(req, "PARAM_INVALID", describe(e));
            return;
        }
        Map<String, Object> status = runner.status();
        server.reply(req, "params.state", paramsPayload());
        server.publishStatus(status);
        lastStatusKey = null;
    }

    private void handlePickRecord(AutoEditorServer.Request req) {
        Pose2d pose;
        try {
            pose = drive.getPoseEstimate();
        } catch (RuntimeException e) {
            server.error(req, "POSE_UNAVAILABLE", describe(e));
            return;
        }
        double headingDeg = Math.toDegrees(pose.heading.toDouble());
        Map<String, Object> poseMap = new LinkedHashMap<>();
        poseMap.put("x", pose.position.x);
        poseMap.put("y", pose.position.y);
        poseMap.put("headingDeg", headingDeg);
        Map<String, Object> payload = new LinkedHashMap<>();
        payload.put("pose", poseMap);
        server.reply(req, "pick.recorded", payload);
        server.setPickPose(pose.position.x, pose.position.y, headingDeg);
    }

    private Map<String, Object> paramsPayload() {
        RuntimeParams params = runner.params();
        if (params == null) {
            Map<String, Object> m = new LinkedHashMap<>();
            m.put("params", new java.util.ArrayList<>());
            m.put("restartRequired", false);
            return m;
        }
        return params.status();
    }

    private void publish(boolean forceBroadcast) {
        Map<String, Object> status = runner.status();
        String key = statusKey(status);
        long now = SystemClock.elapsedRealtime();
        if (forceBroadcast && key.equals(lastStatusKey) && now - lastStatusMs < 250) {
            return;
        }
        server.publishStatus(status);
        lastStatusKey = key;
        lastStatusMs = now;
    }

    private static String statusKey(Map<String, Object> status) {
        Object node = status.get("node");
        Object state = status.get("state");
        Object lastNode = status.get("lastNode");
        Object outcome = status.get("lastOutcome");
        Object error = status.get("error");
        Object program = status.get("program");
        return state + "|" + node + "|" + lastNode + "|" + outcome + "|" + error + "|" + program;
    }

    private void broadcastTelemetry(long now) {
        Map<String, Object> t = new LinkedHashMap<>();
        t.put("t", now);
        t.put("state", runner.state().name());
        t.put("node", runner.currentNodeId());
        t.put("lastNode", runner.lastNodeId());
        try {
            Pose2d pose = drive.getPoseEstimate();
            Map<String, Object> poseMap = new LinkedHashMap<>();
            poseMap.put("x", pose.position.x);
            poseMap.put("y", pose.position.y);
            poseMap.put("headingDeg", Math.toDegrees(pose.heading.toDouble()));
            t.put("pose", poseMap);
        } catch (RuntimeException ignored) {
        }
        if (runner.params() != null) {
            t.put("params", runner.params().status());
        }
        server.broadcast("telemetry", t);
        telemetry.addData("Auto Studio", runner.state() + " node=" + runner.currentNodeId());
        telemetry.update();
    }

    private static String describe(Throwable t) {
        String msg = t.getMessage();
        return msg == null || msg.isEmpty() ? t.getClass().getSimpleName() : msg;
    }
}
