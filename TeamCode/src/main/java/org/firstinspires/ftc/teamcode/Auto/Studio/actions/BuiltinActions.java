package org.firstinspires.ftc.teamcode.Auto.Studio.actions;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathPlan;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionArgs;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionDescriptor;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionFactory;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionRegistry;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionServices;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.NodeAction;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * Built-in action descriptors and runtime factories for the Auto Studio.
 * Every behavior is driven only by declared {@link ParamSpec}s and the
 * injected {@link ActionServices}; no static mutable switches.
 */
public final class BuiltinActions {
    private BuiltinActions() {
    }

    private static final List<String> EVENTS = Arrays.asList("ON_DONE", "ON_TIMEOUT");

    public static ActionRegistry registry() {
        ActionRegistry r = new ActionRegistry();
        DescriptorBuilder b = new DescriptorBuilder(r);

        b.add(new ActionDescriptor("wait", "等待", "Utility", "按秒等待（live 参数下一控制周期生效）",
                Arrays.<ParamSpec>asList(
                        ActionRegistry.num("seconds", 1.0, 0.0, 120.0, ParamSpec.Apply.LIVE, "s")),
                EVENTS), new ActionFactory() {
            @Override
            public NodeAction create(final ActionArgs args) {
                return new NodeAction() {
                    private long startMs = -1;

                    @Override
                    public boolean run(long nowMs) {
                        if (startMs < 0) {
                            startMs = nowMs;
                        }
                        return nowMs - startMs < (long) (args.number("seconds") * 1000.0);
                    }
                };
            }
        });

        b.add(new ActionDescriptor("motion.followPath", "沿路径移动", "Motion",
                "按导入的可视化器 v3 路径执行 Road Runner 轨迹",
                Arrays.<ParamSpec>asList(
                        ActionRegistry.string("path", "", ParamSpec.Apply.NEXT_NODE, ParamSpec.Ref.PATH),
                        ActionRegistry.num("maxWheelVel", 40.0, 5.0, 80.0, ParamSpec.Apply.NEXT_NODE, "in/s")),
                EVENTS), new ActionFactory() {
            @Override
            public NodeAction create(ActionArgs args) {
                final ActionServices services = args.services();
                final PathPlan plan = args.path("path");
                final double maxWheelVel = args.number("maxWheelVel");
                final MecanumDrive drive = services.drive();
                if (drive == null) {
                    throw new IllegalStateException("motion.followPath requires a drive");
                }
                Pose2d start = drive.getPoseEstimate();
                if (start == null) {
                    start = plan.startPose();
                }
                TrajectoryActionBuilder builder = drive.actionBuilder(start, 0.0, maxWheelVel);
                for (PathPlan.Command c : plan.commands) {
                    builder = apply(builder, c);
                }
                final Action action = builder.build();
                return new RoadRunnerNodeAction(services, action, true);
            }
        });

        b.add(new ActionDescriptor("motion.goTo", "直线移动到坐标", "Motion",
                "直线移动到 (x, y) 并转到 headingDeg（线性朝向插值）",
                Arrays.<ParamSpec>asList(
                        ActionRegistry.num("x", 0.0, -200.0, 200.0, ParamSpec.Apply.NEXT_NODE, "in"),
                        ActionRegistry.num("y", 0.0, -200.0, 200.0, ParamSpec.Apply.NEXT_NODE, "in"),
                        ActionRegistry.num("headingDeg", 0.0, -720.0, 720.0, ParamSpec.Apply.NEXT_NODE, "deg"),
                        ActionRegistry.num("maxWheelVel", 40.0, 5.0, 80.0, ParamSpec.Apply.NEXT_NODE, "in/s")),
                EVENTS), new ActionFactory() {
            @Override
            public NodeAction create(ActionArgs args) {
                final ActionServices services = args.services();
                MecanumDrive drive = services.drive();
                if (drive == null) {
                    throw new IllegalStateException("motion.goTo requires a drive");
                }
                Pose2d start = drive.getPoseEstimate();
                if (start == null) {
                    start = new Pose2d(0, 0, 0);
                }
                double x = args.number("x");
                double y = args.number("y");
                double heading = Math.toRadians(args.number("headingDeg"));
                double maxWheelVel = args.number("maxWheelVel");
                final Action action = drive.actionBuilder(start, 0.0, maxWheelVel)
                        .strafeToLinearHeading(new Vector2d(x, y), heading)
                        .build();
                return new RoadRunnerNodeAction(services, action, true);
            }
        });

        b.add(new ActionDescriptor("score.cycle", "发射一组", "Score",
                "固定炮台参数预转并供球发射；rpmTrim 为 live 参数",
                Arrays.<ParamSpec>asList(
                        ActionRegistry.num("rpmTrim", 0.0, -400.0, 400.0, ParamSpec.Apply.LIVE, "rpm"),
                        ActionRegistry.num("yawBig", 0.0, -1.0, 1.0, ParamSpec.Apply.NEXT_NODE, ""),
                        ActionRegistry.num("pitchBig", 0.25, 0.0, 1.0, ParamSpec.Apply.NEXT_NODE, ""),
                        ActionRegistry.num("yawSmall", -0.2, -1.0, 1.0, ParamSpec.Apply.NEXT_NODE, ""),
                        ActionRegistry.num("pitchSmall", 0.22, 0.0, 1.0, ParamSpec.Apply.NEXT_NODE, ""),
                        ActionRegistry.integer("bigSpeed", 0, 0.0, 3000.0, ParamSpec.Apply.NEXT_NODE, ""),
                        ActionRegistry.integer("smallSpeed", 1345, 0.0, 3000.0, ParamSpec.Apply.NEXT_NODE, ""),
                        ActionRegistry.integer("shotCount", 4, 1.0, 10.0, ParamSpec.Apply.NEXT_NODE, ""),
                        ActionRegistry.num("preSpinSec", 0.5, 0.0, 5.0, ParamSpec.Apply.NEXT_NODE, "s"),
                        ActionRegistry.num("holdSec", 1.5, 0.1, 5.0, ParamSpec.Apply.LIVE, "s"),
                        ActionRegistry.num("gapSec", 0.35, 0.0, 3.0, ParamSpec.Apply.NEXT_NODE, "s")),
                EVENTS), new ActionFactory() {
            @Override
            public NodeAction create(final ActionArgs args) {
                return new ShootCycleAction(args);
            }
        });

        b.add(new ActionDescriptor("intake.eat", "集球", "Intake", "吸球机构运行指定秒数后停止",
                Arrays.<ParamSpec>asList(
                        ActionRegistry.num("seconds", 1.5, 0.05, 30.0, ParamSpec.Apply.LIVE, "s")),
                EVENTS), new ActionFactory() {
            @Override
            public NodeAction create(final ActionArgs args) {
                final ActionServices services = args.services();
                return new NodeAction() {
                    private long startMs = -1;

                    @Override
                    public boolean run(long nowMs) {
                        if (startMs < 0) {
                            startMs = nowMs;
                        }
                        Sweeper s = services.sweeper();
                        if (s != null) {
                            s.setEat();
                            s.update();
                        }
                        return nowMs - startMs < (long) (args.number("seconds") * 1000.0);
                    }

                    @Override
                    public void close() {
                        Sweeper s = services.sweeper();
                        if (s != null) {
                            try {
                                s.setStop();
                                s.update();
                            } catch (RuntimeException ignored) {
                            }
                        }
                    }
                };
            }
        });

        addShovel(b, "intake.shovelDown", "铲子放下", true);
        addShovel(b, "intake.shovelUp", "铲子收起", false);

        b.add(new ActionDescriptor("system.stop", "安全停止", "Utility", "底盘归零、集球器停止、炮台收拢",
                new ArrayList<ParamSpec>(), EVENTS), new ActionFactory() {
            @Override
            public NodeAction create(ActionArgs args) {
                final ActionServices services = args.services();
                return new NodeAction() {
                    private boolean done;

                    @Override
                    public boolean run(long nowMs) {
                        if (done) {
                            return false;
                        }
                        services.safeStop();
                        done = true;
                        return false;
                    }
                };
            }
        });

        return r;
    }

    private static void addShovel(DescriptorBuilder b, String id, String title, final boolean down) {
        b.add(new ActionDescriptor(id, title, "Intake", "一次性动作：设置铲子位置",
                new ArrayList<ParamSpec>(), EVENTS), new ActionFactory() {
            @Override
            public NodeAction create(ActionArgs args) {
                final ActionServices services = args.services();
                return new NodeAction() {
                    private boolean done;

                    @Override
                    public boolean run(long nowMs) {
                        if (done) {
                            return false;
                        }
                        Sweeper s = services.sweeper();
                        if (s != null) {
                            if (down) {
                                s.setShovelDown();
                            } else {
                                s.setShovelUp();
                            }
                            s.update();
                        }
                        done = true;
                        return false;
                    }
                };
            }
        });
    }

    private static TrajectoryActionBuilder apply(TrajectoryActionBuilder b, PathPlan.Command c) {
        switch (c.kind) {
            case WAIT:
                return b.waitSeconds(c.value);
            case SET_TANGENT:
                return b.setTangent(Math.toRadians(c.value));
            case SET_REVERSED:
                return b.setReversed(true);
            case CALL:
                break;
            default:
                throw new IllegalStateException("unknown command kind " + c.kind);
        }
        Vector2d v = new Vector2d(c.x, c.y);
        double heading = Math.toRadians(c.headingDeg);
        double tangent = Math.toRadians(c.endTangentDeg);
        Pose2d pose = new Pose2d(c.x, c.y, heading);
        switch (c.method) {
            case "turnTo":
                return b.turnTo(heading);
            case "strafeTo":
                return b.strafeTo(v);
            case "strafeToConstantHeading":
                return b.strafeToConstantHeading(v);
            case "strafeToLinearHeading":
                return b.strafeToLinearHeading(v, heading);
            case "strafeToSplineHeading":
                return b.strafeToSplineHeading(v, heading);
            case "splineTo":
                return b.splineTo(v, tangent);
            case "splineToConstantHeading":
                return b.splineToConstantHeading(v, tangent);
            case "splineToLinearHeading":
                return b.splineToLinearHeading(pose, tangent);
            case "splineToSplineHeading":
                return b.splineToSplineHeading(pose, tangent);
            case "lineToX":
                return b.lineToX(c.x);
            case "lineToXConstantHeading":
                return b.lineToXConstantHeading(c.x);
            case "lineToXLinearHeading":
                return b.lineToXLinearHeading(c.x, heading);
            case "lineToXSplineHeading":
                return b.lineToXSplineHeading(c.x, heading);
            case "lineToY":
                return b.lineToY(c.y);
            case "lineToYConstantHeading":
                return b.lineToYConstantHeading(c.y);
            case "lineToYLinearHeading":
                return b.lineToYLinearHeading(c.y, heading);
            case "lineToYSplineHeading":
                return b.lineToYSplineHeading(c.y, heading);
            default:
                throw new IllegalArgumentException("unsupported path builder method '" + c.method + "'");
        }
    }

    private static final class DescriptorBuilder {
        private final ActionRegistry registry;

        DescriptorBuilder(ActionRegistry registry) {
            this.registry = registry;
        }

        void add(ActionDescriptor descriptor, ActionFactory factory) {
            registry.register(descriptor, factory);
        }
    }

    /** Advances a Road Runner Action; stops the drive on close when requested. */
    private static final class RoadRunnerNodeAction implements NodeAction {
        private final ActionServices services;
        private final Action action;
        private final boolean stopDriveOnClose;

        RoadRunnerNodeAction(ActionServices services, Action action, boolean stopDriveOnClose) {
            this.services = services;
            this.action = action;
            this.stopDriveOnClose = stopDriveOnClose;
        }

        @Override
        public boolean run(long nowMs) {
            return action.run(new TelemetryPacket());
        }

        @Override
        public void close() {
            if (!stopDriveOnClose) {
                return;
            }
            MecanumDrive d = services.drive();
            if (d != null) {
                try {
                    d.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
                } catch (RuntimeException ignored) {
                }
            }
        }
    }

    /** Fixed-parameter shoot cycle with live rpm trim. */
    private static final class ShootCycleAction implements NodeAction {
        private final ActionArgs args;
        private final ActionServices services;
        private final double yawBig;
        private final double pitchBig;
        private final double yawSmall;
        private final double pitchSmall;
        private final int bigSpeed;
        private final int smallSpeed;
        private final int shotCount;
        private final long preSpinMs;
        private final long gapMs;

        private long startMs = -1;
        private long phaseStartMs = -1;
        private int shotsDone;
        private int phase; // 0 = PRE_SPIN, 1 = GIVE, 2 = GAP

        ShootCycleAction(ActionArgs args) {
            this.args = args;
            this.services = args.services();
            this.yawBig = args.number("yawBig");
            this.pitchBig = args.number("pitchBig");
            this.yawSmall = args.number("yawSmall");
            this.pitchSmall = args.number("pitchSmall");
            this.bigSpeed = args.integer("bigSpeed");
            this.smallSpeed = args.integer("smallSpeed");
            this.shotCount = args.integer("shotCount");
            this.preSpinMs = (long) (args.number("preSpinSec") * 1000.0);
            this.gapMs = (long) (args.number("gapSec") * 1000.0);
        }

        @Override
        public boolean run(long nowMs) {
            if (startMs < 0) {
                startMs = nowMs;
                phaseStartMs = nowMs;
                phase = 0;
            }
            MecanumDrive drive = services.drive();
            if (drive != null) {
                try {
                    drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
                } catch (RuntimeException ignored) {
                }
            }
            long holdMs = (long) (args.number("holdSec") * 1000.0);
            if (holdMs < 100) {
                holdMs = 100;
            }
            int trim = (int) Math.round(args.number("rpmTrim"));
            int small = clamp(smallSpeed + trim, 0, 3000);
            Turret tb = services.turretBig();
            Turret ts = services.turretSmall();
            boolean trigger = phase == 1;
            boolean bigReady = tb == null || tb.update(yawBig, pitchBig, bigSpeed, false);
            boolean smallReady = ts == null || ts.update(yawSmall, pitchSmall, small, trigger);
            Sweeper sweeper = services.sweeper();
            if (sweeper != null) {
                try {
                    if (trigger) {
                        sweeper.setGiveBallWithIntake();
                    } else {
                        sweeper.setStop();
                    }
                    sweeper.update();
                } catch (RuntimeException ignored) {
                }
            }
            long phaseMs = nowMs - phaseStartMs;
            if (phase == 0) {
                if (phaseMs >= preSpinMs && (bigReady && smallReady || phaseMs >= preSpinMs + 2000)) {
                    phase = 1;
                    phaseStartMs = nowMs;
                }
            } else if (phase == 1) {
                if (phaseMs >= holdMs) {
                    shotsDone++;
                    if (shotsDone >= shotCount) {
                        return false;
                    }
                    phase = 2;
                    phaseStartMs = nowMs;
                }
            } else if (phase == 2 && phaseMs >= gapMs) {
                phase = 0;
                phaseStartMs = nowMs;
            }
            return true;
        }

        @Override
        public void close() {
            services.safeStop();
        }

        private static int clamp(int v, int lo, int hi) {
            return v < lo ? lo : (v > hi ? hi : v);
        }
    }
}
