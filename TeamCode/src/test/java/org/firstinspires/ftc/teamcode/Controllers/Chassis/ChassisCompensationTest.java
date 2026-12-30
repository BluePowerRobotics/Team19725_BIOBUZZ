package org.firstinspires.ftc.teamcode.Controllers.Chassis;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * ChassisCompensation 纯逻辑单测：trim 表选择与钳位、低频漂移的方向学习与转向暂停、
 * 平移航向保持的 P 输出/死区/司机优先/大误差重锚、松杆后航向回正与超时退出。
 * 不构造硬件；每个用例前重置 @Config 静态参数，结束后恢复默认值。
 */
public class ChassisCompensationTest {

    @Before
    public void setUp() {
        resetConfigDefaults();
    }

    @After
    public void tearDown() {
        resetConfigDefaults();
    }

    private static void resetConfigDefaults() {
        ChassisCompensation.trimEnabled = true;
        ChassisCompensation.driftCompEnabled = true;
        ChassisCompensation.headingHoldEnabled = false;

        ChassisCompensation.trimFLForward = 1.0;
        ChassisCompensation.trimFLReverse = 1.0;
        ChassisCompensation.trimFRForward = 1.0;
        ChassisCompensation.trimFRReverse = 1.0;
        ChassisCompensation.trimBLForward = 1.0;
        ChassisCompensation.trimBLReverse = 1.0;
        ChassisCompensation.trimBRForward = 1.0;
        ChassisCompensation.trimBRReverse = 1.0;

        ChassisCompensation.driftStartCmd = 0.08;
        ChassisCompensation.driftTurnDeadband = 0.03;
        ChassisCompensation.driftSettleSec = 0.15;
        ChassisCompensation.driftFilterTauSec = 0.30;
        ChassisCompensation.driftAdaptRate = 0.8;
        ChassisCompensation.driftMaxCorrection = 0.12;

        ChassisCompensation.headingHoldStartCmd = 0.08;
        ChassisCompensation.headingHoldTurnDeadband = 0.03;
        ChassisCompensation.headingHoldDeadbandDeg = 0.5;
        ChassisCompensation.headingHoldMaxErrorDeg = 20.0;
        ChassisCompensation.headingHoldKp = 1.0;
        ChassisCompensation.headingHoldKi = 0.0;
        ChassisCompensation.headingHoldKd = 0.05;
        ChassisCompensation.headingHoldMaxOmega = 0.4;

        ChassisCompensation.releaseHoldEnabled = true;
        ChassisCompensation.releaseHoldTimeoutSec = 1.5;
        ChassisCompensation.translationHoldEnabled = false;
        ChassisCompensation.releasePositionHoldEnabled = false;
        ChassisCompensation.translationHoldKp = 0.02;
        ChassisCompensation.translationHoldKd = 0.005;
        ChassisCompensation.translationHoldDeadbandIn = 0.5;
        ChassisCompensation.translationHoldMaxErrorIn = 12.0;
        ChassisCompensation.translationHoldMaxCorrection = 0.25;
        ChassisCompensation.translationHoldSettleSec = 0.10;
    }

    /** 让漂移补偿与航向保持快速、无延迟地进入工作状态（测试专用参数） */
    private static void fastCompensationConfig() {
        ChassisCompensation.driftSettleSec = 0.0;
        ChassisCompensation.driftFilterTauSec = 0.05;
        ChassisCompensation.driftAdaptRate = 1.0;
        ChassisCompensation.driftMaxCorrection = 0.5;
        ChassisCompensation.headingHoldKd = 0.0;
    }

    @Test
    public void trimDisabledForcesAllOnes() {
        ChassisCompensation.trimEnabled = false;
        ChassisCompensation.trimFLForward = 0.5;
        ChassisCompensation.trimBRReverse = 0.7;

        ChassisCompensation compensations = new ChassisCompensation();
        compensations.refreshTrimTables();

        assertArrayEquals(new double[]{1, 1, 1, 1}, compensations.getForwardTrims(), 0.0);
        assertArrayEquals(new double[]{1, 1, 1, 1}, compensations.getReverseTrims(), 0.0);
    }

    @Test
    public void trimTableOrderAndSanitize() {
        ChassisCompensation.trimEnabled = true;
        ChassisCompensation.trimFLForward = 0.90;
        ChassisCompensation.trimBLForward = 0.92;
        ChassisCompensation.trimBRForward = 0.94;
        ChassisCompensation.trimFRForward = 0.96;
        ChassisCompensation.trimFLReverse = 0.80;
        ChassisCompensation.trimBLReverse = 0.82;
        ChassisCompensation.trimBRReverse = 0.84;
        ChassisCompensation.trimFRReverse = 0.86;

        ChassisCompensation compensations = new ChassisCompensation();
        compensations.refreshTrimTables();

        // 顺序必须与 MecanumDrive 字段顺序一致：FL, BL, BR, FR
        assertArrayEquals(new double[]{0.90, 0.92, 0.94, 0.96}, compensations.getForwardTrims(), 1e-12);
        assertArrayEquals(new double[]{0.80, 0.82, 0.84, 0.86}, compensations.getReverseTrims(), 1e-12);

        ChassisCompensation.trimFLForward = 1.5;
        ChassisCompensation.trimBLForward = -0.2;
        ChassisCompensation.trimBRForward = Double.NaN;
        compensations.refreshTrimTables();

        assertArrayEquals(new double[]{1.0, 0.0, 1.0, 0.96}, compensations.getForwardTrims(), 1e-12);
    }

    @Test
    public void driftLearnsAndCompensatesPositiveYawRate() {
        fastCompensationConfig();
        ChassisCompensation compensations = new ChassisCompensation();

        double omegaOut = 0.0;
        for (int i = 0; i < 100; i++) {
            omegaOut = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.1);
        }

        assertTrue(compensations.isDriftActive());
        assertTrue("正向偏航漂移应学习成正偏置", compensations.getDriftBias() > 0.05);
        assertTrue("补偿输出应反向抵消漂移", omegaOut < -0.05);
        assertEquals(0, compensations.getPattern());
    }

    @Test
    public void driftPausesWhenDriverTurns() {
        fastCompensationConfig();
        ChassisCompensation compensations = new ChassisCompensation();

        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.1);
        assertTrue(compensations.isDriftActive());

        // 司机给转向指令：漂移补偿必须完全不干预，输出保持原指令
        double omegaOut = compensations.update(0.02, 1.0, 0.0, 0.5, 1.0, 0.0, 0.0);
        assertFalse(compensations.isDriftActive());
        assertEquals(0.5, omegaOut, 1e-12);
        assertEquals(-1, compensations.getPattern());
    }

    @Test
    public void driftIsLearnedSeparatelyPerDirection() {
        fastCompensationConfig();
        ChassisCompensation compensations = new ChassisCompensation();

        for (int i = 0; i < 100; i++) {
            compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.1);
        }
        double forwardBias = compensations.getDriftBias();
        assertTrue(forwardBias > 0.05);

        // 左平移方向：实测反向偏航漂移，应学到负偏置
        for (int i = 0; i < 100; i++) {
            compensations.update(0.02, 0.0, 1.0, 0.0, 1.0, 0.0, -0.1);
        }
        double leftBias = compensations.getDriftBias();
        assertTrue(leftBias < -0.05);

        // 回到前进方向：使用之前学到的正向偏置，而不是左移的偏置
        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        assertEquals(0, compensations.getPattern());
        assertEquals(forwardBias, compensations.getDriftBias(), 1e-9);
    }

    @Test
    public void headingHoldCorrectsErrorWithDeadbandAndReanchorsLargeError() {
        fastCompensationConfig();
        ChassisCompensation.headingHoldEnabled = true;
        ChassisCompensation.headingHoldKp = 1.0;
        ChassisCompensation.headingHoldMaxOmega = 0.4;
        ChassisCompensation compensations = new ChassisCompensation();

        // 第一帧建立目标航向 0
        double out = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        assertTrue(compensations.isHeadingHoldActive());
        assertTrue("航向保持激活时低频漂移补偿仍作为前馈输出", compensations.isDriftActive());
        assertEquals(0.0, out, 1e-12);

        // 车头偏到 +0.1 rad：误差 target - theta = -0.1，输出负角速度修正
        out = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        assertEquals(-0.1, compensations.getHeadingErrorRad(), 1e-12);
        assertEquals(-0.1, out, 1e-12);

        // 误差小于 0.5° 死区：不输出修正
        out = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.004, 0.0);
        assertEquals(0.0, out, 1e-12);

        // 误差超过 20°：视为大扰动，重新锚定到当前航向 0.5 rad
        out = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.5, 0.0);
        assertTrue(compensations.isHeadingHoldActive());
        assertEquals(0.0, compensations.getHeadingErrorRad(), 1e-12);
        assertEquals(0.0, out, 1e-12);

        // 锚定后再次偏到 0.55 rad：按新目标 0.5 rad 输出修正
        out = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.55, 0.0);
        assertEquals(-0.05, out, 1e-12);
    }

    @Test
    public void headingHoldYieldsToDriverAndRecapturesOnRelease() {
        fastCompensationConfig();
        ChassisCompensation.headingHoldEnabled = true;
        ChassisCompensation compensations = new ChassisCompensation();

        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        assertTrue(compensations.isHeadingHoldActive());

        // 司机给出转向指令：保持立即让位，输出不叠加修正
        double out = compensations.update(0.02, 1.0, 0.0, 0.5, 1.0, 0.2, 0.0);
        assertFalse(compensations.isHeadingHoldActive());
        assertEquals(0.5, out, 1e-12);

        // 司机松开转向后：以当前航向 0.2 为新目标重新进入保持
        out = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.2, 0.0);
        assertTrue(compensations.isHeadingHoldActive());
        assertEquals(0.0, compensations.getHeadingErrorRad(), 1e-12);
        assertEquals(0.0, out, 1e-12);
    }

    @Test
    public void resetClearsTransientStateButKeepsLearnedDriftBias() {
        fastCompensationConfig();
        ChassisCompensation compensations = new ChassisCompensation();

        for (int i = 0; i < 100; i++) {
            compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.1);
        }
        double learnedBias = compensations.getDriftBias();
        assertTrue(learnedBias > 0.05);

        compensations.reset();
        assertFalse(compensations.isDriftActive());
        assertFalse(compensations.isHeadingHoldActive());

        // reset 后回到前进方向：仍使用先前学到的偏置
        double out = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        assertTrue(compensations.isDriftActive());
        assertEquals(learnedBias, compensations.getDriftBias(), 1e-9);
        assertEquals(-learnedBias, out, 1e-9);
    }

    @Test
    public void headingHoldDisabledLeavesOmegaUntouched() {
        fastCompensationConfig();
        ChassisCompensation compensations = new ChassisCompensation();

        double out = compensations.update(0.02, 1.0, 0.0, 0.25, 1.0, 0.0, 0.0);
        assertFalse(compensations.isHeadingHoldActive());
        assertEquals(0.25, out, 1e-12);
    }

    @Test
    public void releaseHoldRecapturesHeadingWhenStickReleased() {
        fastCompensationConfig();
        ChassisCompensation.headingHoldEnabled = false;
        ChassisCompensation compensations = new ChassisCompensation();

        // 向前纯平移：记录本段起始航向 0（航向保持关闭，只由漂移补偿工作）
        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        assertFalse(compensations.isReleaseHoldActive());

        // 松杆且车头偏到 +0.1 rad（向左偏）：松杆回正输出 -0.1 把它拉回 0
        double out = compensations.update(0.02, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        assertTrue(compensations.isReleaseHoldActive());
        assertEquals(-0.1, out, 1e-12);
        assertEquals(-0.1, compensations.getHeadingErrorRad(), 1e-12);
    }

    @Test
    public void releaseHoldEndsAfterTimeout() {
        fastCompensationConfig();
        ChassisCompensation compensations = new ChassisCompensation();

        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        double out = compensations.update(0.02, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        assertTrue(compensations.isReleaseHoldActive());
        assertEquals(-0.1, out, 1e-12);

        // 1.5s / 0.02s = 75 帧后超时退出
        for (int i = 0; i < 76; i++) {
            compensations.update(0.02, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        }
        assertFalse(compensations.isReleaseHoldActive());
    }

    @Test
    public void releaseHoldDisabledLeavesReleasedOmegaUntouched() {
        fastCompensationConfig();
        ChassisCompensation.releaseHoldEnabled = false;
        ChassisCompensation compensations = new ChassisCompensation();

        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        double out = compensations.update(0.02, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        assertFalse(compensations.isReleaseHoldActive());
        assertEquals(0.0, out, 1e-12);
    }

    @Test
    public void headingIntegralAccumulatesSteadyError() {
        fastCompensationConfig();
        ChassisCompensation.headingHoldEnabled = true;
        ChassisCompensation.headingHoldKp = 0.5;
        ChassisCompensation.headingHoldKi = 0.5;
        ChassisCompensation.headingHoldKd = 0.0;
        ChassisCompensation compensations = new ChassisCompensation();

        // 第一帧建立目标 0
        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
        // 车头偏 0.1 rad：P 项 -0.05，积分项逐帧累积，输出幅值应越来越大
        double first = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        double second = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        double third = compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.1, 0.0);
        assertEquals(-0.05, first, 1e-12);
        assertTrue(second < first);
        assertTrue(third < second);
    }

    @Test
    public void translationHoldCorrectsCrossTrackErrorAndReanchors() {
        ChassisCompensation.headingHoldEnabled = false;
        ChassisCompensation.driftCompEnabled = false;
        ChassisCompensation.translationHoldEnabled = true;
        ChassisCompensation.translationHoldSettleSec = 0.0;
        ChassisCompensation.translationHoldDeadbandIn = 0.2;
        ChassisCompensation.translationHoldKp = 0.02;
        ChassisCompensation.translationHoldKd = 0.0;
        ChassisCompensation compensations = new ChassisCompensation();

        // 建立直线保持起点 (0,0)，目标方向 +x
        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0);
        // 偏到线左侧 0.5 in：应输出向右（负 strafe）修正
        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                1.0, 0.5, 1.0, 0.0);
        assertTrue(compensations.isTranslationHoldActive());
        assertEquals(0.5, compensations.getTranslationErrorIn(), 1e-9);
        assertEquals(0.0, compensations.getTranslationCorrectionForward(), 1e-12);
        assertEquals(-0.01, compensations.getTranslationCorrectionStrafe(), 1e-12);

        // 超过最大误差 12 in：重锚到当前点，不再输出修正
        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                1.0, 13.0, 1.0, 0.0);
        assertFalse(compensations.isTranslationHoldActive());
        assertEquals(0.0, compensations.getTranslationCorrectionStrafe(), 1e-12);
    }

    @Test
    public void releasePositionHoldPullsBackToReleasePoint() {
        ChassisCompensation.headingHoldEnabled = false;
        ChassisCompensation.releaseHoldEnabled = false;
        ChassisCompensation.driftCompEnabled = false;
        ChassisCompensation.translationHoldEnabled = false;
        ChassisCompensation.releasePositionHoldEnabled = true;
        ChassisCompensation.translationHoldDeadbandIn = 0.1;
        ChassisCompensation.translationHoldKp = 0.02;
        ChassisCompensation.translationHoldKd = 0.0;
        ChassisCompensation compensations = new ChassisCompensation();

        // 建立纯平移段
        compensations.update(0.02, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0);
        // 松杆瞬间位置 (1,0)：开始松杆位置保持
        compensations.update(0.02, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                1.0, 0.0, 0.0, 0.0);
        assertTrue(compensations.isReleaseHoldActive());
        assertTrue(compensations.isReleasePositionHoldActive());
        // 松杆后漂到 +y 0.2 in：应输出 -y（向右）修正把它拉回
        compensations.update(0.02, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                1.0, 0.2, 0.0, 0.0);
        assertTrue(compensations.isTranslationHoldActive());
        assertEquals(0.2, compensations.getTranslationErrorIn(), 1e-9);
        assertEquals(-0.004, compensations.getTranslationCorrectionStrafe(), 1e-12);
    }
}
