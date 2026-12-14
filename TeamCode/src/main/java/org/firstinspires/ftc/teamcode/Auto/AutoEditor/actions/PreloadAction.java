package org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 飞轮预载 Action：<b>底盘原地不动</b>，只让 {@link Turret} 把飞轮转速与仰角算好并提前加速，
 * 持续 {@code durationMs} 后停转。
 *
 * <p>为什么需要独立的一个 Action：
 * {@code AutoFullFeatured} 里「瞄准即发射」（{@code AutoAimAction}）本身已经带预载
 * （{@code Turret#update(allowFire=true, preload=true, ...)}），但那要求车已经到位——
 * 而从取球点开到发射区的 2~3 秒里飞轮是停着的，到位后才开始加速，白等 1~2 秒。
 * 把预载单独拆成可编排的节点，就能放在「移动」之前或「移动」之后、瞄准之前，
 * 由队员按实际路径决定在哪一段开始加速。
 *
 * <p>内部每帧调 {@link Turret#updateAutoAssist()}，它等于
 * {@code updateAuto(allowFire=true, preload=true, triggerInhibit=true)}：
 * 平转/俯仰/转速都按自动解算下发，但扳机恒关，所以不会意外发射。
 *
 * <p>典型用法：{@code TO_SHOOT_AREA} 之前插一个 2000ms 的本节点。
 * 注意它与「移动类 Action」是顺序执行的——想边走边加速请用移动 Action 的 {@code preload} 参数。
 */
public class PreloadAction implements Action {

    /** 底盘（锁死用） */
    private final MecanumDrive drive;
    private final Turret turret;
    private final long durationMs;

    private ElapsedTime timer;
    private boolean initialized = false;

    public PreloadAction(Turret turret) {
        this(RobotPosition.getInstance().getDrive(), turret, 1500L);
    }

    public PreloadAction(Turret turret, long durationMs) {
        this(RobotPosition.getInstance().getDrive(), turret, durationMs);
    }

    private PreloadAction(MecanumDrive drive, Turret turret, long durationMs) {
        this.drive = drive;
        this.turret = turret;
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

        long elapsedMs = (long) timer.milliseconds();
        if (elapsedMs >= durationMs) {
            // 到时停转，避免节点结束后飞轮一直空转耗电、也避免干扰下一段的手动控制
            turret.stop();
            packet.put("Preload", "Done");
            return false;
        }

        if (turret != null) {
            turret.updateAutoAssist();
        }

        packet.put("Preload", "Spinning");
        packet.put("Preload elapsed(ms)", elapsedMs);
        packet.put("Preload duration(ms)", durationMs);
        return true;
    }
}
