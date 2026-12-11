package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 自动瞄准与发射 Action：<b>底盘完全不动</b>，由 {@link Turret} 独立完成瞄准与发射。
 *
 * <p>发射时序由本 Action 直接编排（不再依赖 TriggerGate 的默认 0.15 s 保持），支持两种模式：
 * <ul>
 *   <li><b>连发 {@link FireMode#BURST}</b>：判定「飞轮达到速度 + 瞄准到位」后<b>只开一次扳机</b>，
 *       保持 {@link #burstHoldSec}（默认 3.0 s，可改），由集球器持续送球实现多球连发，到时结束；</li>
 *   <li><b>单发 {@link FireMode#SINGLE}</b>：共 {@link #singleShotCount} 发（可改），
 *       每次判定就绪后开 <b>一次</b>扳机，保持 {@link #singleShotHoldSec}（默认 1.5 s，可改），
 *       关闭 {@link #singleShotGapSec} 后再次等待就绪，开下一次扳机。</li>
 * </ul>
 *
 * <p>「就绪」= 平转到位 + 飞轮达到解算转速 + 俯仰到位 + 射程有效，由
 * {@link Turret#update(boolean, boolean, boolean, boolean)} 的 {@link Turret.FireReady} 给出。
 * 本 Action 在等待阶段传 {@code allowFire=false}（只预载、不扣扳机），就绪后才允许扣扳机，
 * 因此不会出现「飞轮没到位就出球」。
 *
 * <p>扳机时长由临时改写 {@link Turret#fireHoldTime} 实现：保持窗口内即使转速/俯仰出现
 * 逐帧抖动，扳机也不会提前断开；结束时恢复原值。
 *
 * <p><b>结束条件</b>：连发模式保持满设定时长即结束；单发模式完成设定发数即结束；
 * 等待就绪超过 {@link #aimWaitTimeoutMs} 或整体超过 {@link #timeoutMs} 强制结束。
 */
@Config
public class AutoAimAction implements Action {

    /** 发射模式 */
    public enum FireMode {
        /** 一次扳机连续发射（连发） */
        BURST,
        /** 每次扳机只发一次，重复多次（单发） */
        SINGLE
    }

    /** 开局是否「一次扳机连发」（true=连发；false=多次单发）——Dashboard 可改 */
    public static boolean openingBurstMode = true;
    /** 连发模式：一次扳机保持时长 (s) */
    public static double burstHoldSec = 3.0;
    /** 单发模式：总发射次数 */
    public static int singleShotCount = 4;
    /** 单发模式：每次扳机保持时长 (s) */
    public static double singleShotHoldSec = 1.5;
    /** 单发模式：两次扳机之间的关闭时间 (s) */
    public static double singleShotGapSec = 0.35;
    /** 等待「飞轮达到速度 + 瞄准到位」的最长时间 (ms)，超时放弃本次发射 */
    public static long aimWaitTimeoutMs = 3000;
    /** 开局发射的就绪等待上限 (ms)：冷启动飞轮升速更慢，单独放宽 */
    public static long openingAimWaitTimeoutMs = 6000;
    /** 整体兜底超时 (ms) */
    public static long timeoutMs = 20000;
    /** 调试开关：false 时只瞄准不发射 */
    public static boolean allowFire = true;
    /** 预载：等待阶段飞轮按预载转速待命，缩短响应 */
    public static boolean preload = true;

    /** 最近一次发射动作的结束状态（Fired / AimTimeout / FireTimeout / Timeout），供 Dashboard 观察 */
    public static volatile String lastStatus = "";
    /** 最近一次发射动作实际完成的扳机次数 */
    public static volatile int lastShotsDone = 0;

    /** 本 Action 内部的发射时序阶段 */
    private enum Phase {
        /** 等待「飞轮到位 + 瞄准完成」 */
        WAIT_READY,
        /** 已允许扣扳机，等待扳机实际打开 */
        WAIT_TRIGGER,
        /** 扳机保持中，按设定时长计时 */
        HOLDING,
        /** 单发模式两次发射之间的扳机关闭间隔 */
        GAP
    }

    private final MecanumDrive drive;
    private final Turret turret;
    private final Sweeper sweeper;   // 可选集球器；非空时在发射期间自动送球
    private final FireMode mode;
    private final int shotCount;
    private final double holdSec;
    private final long aimWaitMs;

    private ElapsedTime totalTimer;
    private ElapsedTime phaseTimer;
    private boolean initialized = false;
    private Turret.AimMode savedAimMode = null;
    private Phase phase = Phase.WAIT_READY;
    private int shotsDone = 0;
    private boolean finished = false;

    /**
     * 开局发射：按 {@link #openingBurstMode} 执行
     * （{@link FireMode#BURST} = 一次扳机 {@link #burstHoldSec} 秒连发；
     * {@link FireMode#SINGLE} = {@link #singleShotCount} 次单发，每次 {@link #singleShotHoldSec} 秒）。
     *
     * <p>一个 Action 即完成整组开局发射，调用方只需排队一次。
     */
    public static AutoAimAction opening(MecanumDrive drive, Turret turret, Sweeper sweeper) {
        if (openingBurstMode) {
            return new AutoAimAction(drive, turret, sweeper, FireMode.BURST, burstHoldSec, 1,
                    openingAimWaitTimeoutMs);
        }
        return new AutoAimAction(drive, turret, sweeper, FireMode.SINGLE,
                singleShotHoldSec, Math.max(1, singleShotCount), openingAimWaitTimeoutMs);
    }

    /** 单发模式：共 {@code shots} 次，每次扳机 {@link #singleShotHoldSec} 秒。 */
    public static AutoAimAction singleShots(MecanumDrive drive, Turret turret,
                                           Sweeper sweeper, int shots) {
        return new AutoAimAction(drive, turret, sweeper, FireMode.SINGLE,
                singleShotHoldSec, Math.max(1, shots), aimWaitTimeoutMs);
    }

    /**
     * @param drive  底盘（用于每帧下发 0 速度保持静止）
     * @param turret 炮台控制器
     */
    public AutoAimAction(MecanumDrive drive, Turret turret) {
        this(drive, turret, null);
    }

    /**
     * 预设的单次发射：单发模式 1 次，扳机保持 {@link #singleShotHoldSec}。
     * 用于循环中「每次到发射区打一发」等场景。
     *
     * @param drive   底盘（用于每帧下发 0 速度保持静止）
     * @param turret  炮台控制器
     * @param sweeper 集球器；非空时本 Action 在扳机释放期间强制 {@link Sweeper#setGiveBall()} 送球
     */
    public AutoAimAction(MecanumDrive drive, Turret turret, Sweeper sweeper) {
        this(drive, turret, sweeper, FireMode.SINGLE, singleShotHoldSec, 1, aimWaitTimeoutMs);
    }

    private AutoAimAction(MecanumDrive drive, Turret turret, Sweeper sweeper,
                          FireMode mode, double holdSec, int shotCount, long aimWaitMs) {
        this.drive = drive;
        this.turret = turret;
        this.sweeper = sweeper;
        this.mode = mode;
        this.holdSec = Math.max(0.05, holdSec);
        this.shotCount = mode == FireMode.BURST ? 1 : Math.max(1, shotCount);
        this.aimWaitMs = Math.max(200, aimWaitMs);
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (finished) {
            return false;
        }
        if (!initialized) {
            totalTimer = new ElapsedTime();
            phaseTimer = new ElapsedTime();
            // 自动阶段锁定小炮台：保存原模式 → 强制 SMALL → 结束时恢复
            savedAimMode = turret.getAimMode();
            turret.setAimMode(Turret.AimMode.SMALL);
            // 临时把 TriggerGate 的最短保持设为本次扳机时长：保持窗口内不受就绪抖动影响
            turret.setFireHoldTimeOverride(holdSec);
            phase = Phase.WAIT_READY;
            phaseTimer.reset();
            initialized = true;
        }

        // 底盘全程保持静止：炮台独立瞄准与发射
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));

        // 仅在「等待扳机打开 / 保持中」允许扣扳机；其余阶段只预载，确保飞轮与瞄准先到位
        boolean triggerEnabled = phase == Phase.WAIT_TRIGGER || phase == Phase.HOLDING;
        Turret.FireReady ready = turret.update(allowFire && triggerEnabled, preload, false, false);

        boolean firing = turret.isBigFiring() || turret.isSmallFiring();
        if (sweeper != null) {
            if (firing) {
                sweeper.setGiveBall();
            } else {
                sweeper.setStop();
            }
            sweeper.update();
        }

        long phaseMs = (long) phaseTimer.milliseconds();
        switch (phase) {
            case WAIT_READY:
                // 飞轮达到速度 + 瞄准到位后才允许开扳机
                if (ready.big || ready.small) {
                    phase = Phase.WAIT_TRIGGER;
                    phaseTimer.reset();
                } else if (phaseMs >= aimWaitMs) {
                    finish(packet, ready, "AimTimeout");
                    return false;
                }
                break;

            case WAIT_TRIGGER:
                // 以扳机实际打开的时刻作为保持计时起点
                if (firing) {
                    phase = Phase.HOLDING;
                    phaseTimer.reset();
                } else if (phaseMs >= aimWaitMs) {
                    finish(packet, ready, "FireTimeout");
                    return false;
                }
                break;

            case HOLDING:
                if (phaseMs >= (long) (holdSec * 1000)) {
                    shotsDone++;
                    if (mode == FireMode.BURST || shotsDone >= shotCount) {
                        finish(packet, ready, "Fired");
                        return false;
                    }
                    phase = Phase.GAP;   // 单发模式：先关扳机，间隔后再等待就绪
                    phaseTimer.reset();
                }
                break;

            case GAP:
                if (phaseMs >= (long) (singleShotGapSec * 1000)) {
                    phase = Phase.WAIT_READY;
                    phaseTimer.reset();
                }
                break;

            default:
                break;
        }

        long elapsedMs = (long) totalTimer.milliseconds();
        if (elapsedMs >= timeoutMs) {
            finish(packet, ready, "Timeout");
            return false;
        }

        packet.put("AutoAim mode", mode.name());
        packet.put("AutoAim phase", phase.name());
        packet.put("AutoAim hold(s)", holdSec);
        packet.put("AutoAim shots", shotsDone + "/" + shotCount);
        packet.put("AutoAim big ready", ready.big);
        packet.put("AutoAim small ready", ready.small);
        packet.put("AutoAim firing", firing);
        packet.put("AutoAim elapsed(ms)", elapsedMs);
        return true;
    }

    /** 结束：底盘停止，炮台停止（停飞轮、关扳机），集球器停转，恢复扳机保持与瞄准模式 */
    private void finish(TelemetryPacket packet, Turret.FireReady ready, String status) {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        turret.stop();
        if (sweeper != null) {
            sweeper.setStop();
            sweeper.update();
        }
        turret.setFireHoldTimeOverride(0);
        // 恢复进入前的瞄准模式（自动阶段强制 SMALL，手动阶段可能是 BOTH/BIG）
        if (savedAimMode != null) {
            turret.setAimMode(savedAimMode);
            savedAimMode = null;
        }
        finished = true;
        lastStatus = status;
        lastShotsDone = shotsDone;

        packet.put("AutoAim", status);
        packet.put("AutoAim mode", mode.name());
        packet.put("AutoAim shots", shotsDone + "/" + shotCount);
        packet.put("AutoAim big ready", ready.big);
        packet.put("AutoAim small ready", ready.small);
        packet.put("AutoAim elapsed(ms)", (long) totalTimer.milliseconds());
    }
}
