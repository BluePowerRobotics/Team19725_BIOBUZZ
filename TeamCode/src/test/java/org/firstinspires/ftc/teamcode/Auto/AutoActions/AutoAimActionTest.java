package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyBoolean;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.junit.Before;
import org.junit.Test;

/** {@link AutoAimAction} 单元测试（底盘不动、大炮台只预载、小炮台发射）。 */
public class AutoAimActionTest {

    @Before
    public void setUpTuning() {
        AutoAimAction.allowFire = true;
        AutoAimAction.preload = true;
        AutoAimAction.timeoutMs = 30_000;
        // 恢复默认时序，避免上一条用例把静态量改小后串场
        AutoAimAction.singleShotHoldSec = 1.5;
        AutoAimAction.singleShotGapSec = 0.35;
        AutoAimAction.aimWaitTimeoutMs = 3000;
        AutoAimAction.openingAimWaitTimeoutMs = 6000;
        AutoAimAction.singleShotCount = 4;
        AutoAimAction.lastStatus = "";
    }

    /** 首帧未发射（小炮台 ready=false），无下降沿 → 继续运行返回 true。 */
    @Test
    public void run_firstFrame_notFiring_returnsTrue() {
        try (MockRobot m = new MockRobot(new Pose2d(0, 0, 0))) {
            Turret turretBig = mock(Turret.class);
            Turret turretSmall = mock(Turret.class);
            when(turretBig.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.isFiring()).thenReturn(false);

            AutoAimAction action = new AutoAimAction(m.drive, turretBig, turretSmall);
            assertTrue(action.run(new TelemetryPacket()));

            // 底盘每帧下发 0 速度保持静止
            verify(m.drive).setDrivePowers(any());
            // 两个炮台每帧都被推进；大炮台只预载（allowFire 恒为 false）
            verify(turretBig).update(eq(false), anyBoolean(), anyBoolean());
            verify(turretSmall).update(anyBoolean(), anyBoolean(), anyBoolean());
        }
    }

    /**
     * 小炮台扳机打开并保持到设定时长 → 本次发射完成，返回 false 并停止两个炮台。
     *
     * <p>结束条件由相位状态机 {@code WAIT_READY → WAIT_TRIGGER → HOLDING → 结束 / GAP}
     * 的 {@code holdSec} 计时决定，而不是扳机是否回落。
     *
     * <p>{@code holdSec} 在构造时被钳到最小 0.05 s，这里用 120 ms 的真实等待跨过它。
     */
    @Test
    public void run_smallTriggerHeldForHoldSec_finishesAndStops() throws InterruptedException {
        AutoAimAction.singleShotHoldSec = 0;   // → 构造时钳到 0.05 s，缩短用例耗时
        try (MockRobot m = new MockRobot(new Pose2d(0, 0, 0))) {
            Turret turretBig = mock(Turret.class);
            Turret turretSmall = mock(Turret.class);
            when(turretBig.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(true);
            // 小炮台扳机全程打开（不再用下降沿判定结束）
            when(turretSmall.isFiring()).thenReturn(true);

            AutoAimAction action = new AutoAimAction(m.drive, turretBig, turretSmall);
            // 第 1 帧：WAIT_READY 就绪 → WAIT_TRIGGER（本帧 break，尚未进入 HOLDING）
            assertTrue(action.run(new TelemetryPacket()));
            // 第 2 帧：扳机已开 → HOLDING，并重置保持计时
            assertTrue(action.run(new TelemetryPacket()));

            Thread.sleep(120);   // 跨过 holdSec = 50 ms

            // 第 3 帧：HOLDING 计时到 → 单发模式下 shotsDone 达到 shotCount → "Fired"
            assertFalse(action.run(new TelemetryPacket()));
            assertEquals("Fired", AutoAimAction.lastStatus);
            verify(turretBig).stop();
            verify(turretSmall).stop();
        }
    }

    /**
     * 扳机一直没打开 → {@code WAIT_TRIGGER} 阶段按 {@code aimWaitMs}（最小 200 ms）超时放弃。
     */
    @Test
    public void run_triggerNeverOpens_finishesByFireTimeout() throws InterruptedException {
        AutoAimAction.aimWaitTimeoutMs = 0;   // → 构造时钳到 200 ms
        try (MockRobot m = new MockRobot(new Pose2d(0, 0, 0))) {
            Turret turretBig = mock(Turret.class);
            Turret turretSmall = mock(Turret.class);
            // 就绪成立（进入 WAIT_TRIGGER），但扳机始终为关
            when(turretBig.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(true);
            when(turretSmall.isFiring()).thenReturn(false);

            AutoAimAction action = new AutoAimAction(m.drive, turretBig, turretSmall);
            assertTrue(action.run(new TelemetryPacket()));   // WAIT_READY → WAIT_TRIGGER
            Thread.sleep(250);                               // 超过 200 ms

            assertFalse(action.run(new TelemetryPacket()));  // FireTimeout
            assertEquals("FireTimeout", AutoAimAction.lastStatus);
            verify(turretBig).stop();
            verify(turretSmall).stop();
        }
    }

    /** 超时保护：timeoutMs=0 时首帧即判定超时并结束。 */
    @Test
    public void run_timeout_returnsFalseAndStops() {
        AutoAimAction.timeoutMs = 0;
        try (MockRobot m = new MockRobot(new Pose2d(0, 0, 0))) {
            Turret turretBig = mock(Turret.class);
            Turret turretSmall = mock(Turret.class);
            when(turretBig.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.isFiring()).thenReturn(false);

            AutoAimAction action = new AutoAimAction(m.drive, turretBig, turretSmall);
            assertFalse(action.run(new TelemetryPacket()));
            verify(turretBig).stop();
            verify(turretSmall).stop();
        }
    }

    /** 已完成的 Action 再次调用 run 直接返回 false，不重复下发指令。 */
    @Test
    public void run_afterFinish_returnsFalse() {
        AutoAimAction.timeoutMs = 0;
        try (MockRobot m = new MockRobot(new Pose2d(0, 0, 0))) {
            Turret turretBig = mock(Turret.class);
            Turret turretSmall = mock(Turret.class);
            when(turretBig.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.update(anyBoolean(), anyBoolean(), anyBoolean())).thenReturn(false);
            when(turretSmall.isFiring()).thenReturn(false);

            AutoAimAction action = new AutoAimAction(m.drive, turretBig, turretSmall);
            assertFalse(action.run(new TelemetryPacket()));
            assertFalse(action.run(new TelemetryPacket()));
        }
    }
}
