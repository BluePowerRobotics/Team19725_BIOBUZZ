package org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 铲子抬起 / 放下 Action：<b>底盘原地不动</b>，把 {@link Sweeper} 的铲子舵机摆到目标位置，
 * 等 {@code durationMs} 让舵机真正走完，然后停转收工。
 *
 * <p>为什么需要它：
 * {@code AutoRed} 里「抬起铲子」是散落在各个状态开头的一句
 * {@code sweeper.raiseShovelIfNotUp()}，没有出现在状态机图上，队员在网页里看不到。
 * 把它变成可编排、可计时、参数可见的节点之后，
 * 「到哪里抬铲、到哪里放铲」就变成了图上的节点，而不是藏在代码里的副作用。
 *
 * <p>实现要点：目标位置只在第一帧设一次（{@link Sweeper#setShovelUp()} /
 * {@link Sweeper#setShovelDown()} 只改 target 字段），之后每帧必须调
 * {@link Sweeper#update()} 把目标下发到舵机——否则舵机不动
 * （Sweeper 每帧会把 targetPower 归零，见 Sweeper.java 的 update()）。
 *
 * <p>典型用法：进发射区前 {@code intake.shovelUp}，到取球点前 {@code intake.shovelDown}。
 */
public class ShovelAction implements Action {

    /** 底盘（锁死用） */
    private final MecanumDrive drive;
    private final Sweeper sweeper;
    /** true = 抬起，false = 放下 */
    private final boolean up;
    private final long durationMs;

    private ElapsedTime timer;
    private boolean initialized = false;

    public ShovelAction(Sweeper sweeper, boolean up) {
        this(RobotPosition.getInstance().getDrive(), sweeper, up, 250L);
    }

    public ShovelAction(Sweeper sweeper, boolean up, long durationMs) {
        this(RobotPosition.getInstance().getDrive(), sweeper, up, durationMs);
    }

    private ShovelAction(MecanumDrive drive, Sweeper sweeper, boolean up, long durationMs) {
        this.drive = drive;
        this.sweeper = sweeper;
        this.up = up;
        this.durationMs = durationMs;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        // 原地不动：每帧把底盘驱动归零
        if (drive != null) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }

        if (!initialized) {
            timer = new ElapsedTime();
            initialized = true;
        }

        if (sweeper != null) {
            // 目标位置只在第一帧设；但每帧都要 update() 才会真的下发
            if (up) {
                sweeper.setShovelUp();
            } else {
                sweeper.setShovelDown();
            }
            sweeper.update();
        }

        long elapsedMs = (long) timer.milliseconds();
        if (elapsedMs >= durationMs) {
            if (sweeper != null) {
                sweeper.setStop();
                sweeper.update();
            }
            packet.put("Shovel", up ? "Up done" : "Down done");
            return false;
        }

        packet.put("Shovel", up ? "Raising" : "Lowering");
        packet.put("Shovel elapsed(ms)", elapsedMs);
        packet.put("Shovel target", up ? "UP" : "DOWN");
        if (sweeper != null) {
            packet.put("Shovel pos", sweeper.getShovelPosition());
        }
        return true;
    }
}
