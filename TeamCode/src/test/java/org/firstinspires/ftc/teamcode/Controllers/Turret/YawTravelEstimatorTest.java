package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@link YawTravelEstimator}（舵机行程时间开环位置估计）的单元测试。
 *
 * <p>约定：舵机位置 0..1；{@code fullTravelTime} 为转全行程（0→1）所需秒数；
 * {@code scale} 为保守系数，估计速度 = {@code scale / fullTravelTime}。
 */
public class YawTravelEstimatorTest {

    private static final double EPS = 1e-9;

    /** 满行程 1 s、系数 1.0 时，每 0.1 s 推进 0.1 个舵机位置 */
    private static final double FULL_TRAVEL = 1.0;
    private static final double SCALE = 1.0;

    // ==================== 初始化 ====================

    @Test
    public void firstUpdate_assumesAtTarget() {
        YawTravelEstimator est = new YawTravelEstimator();
        assertTrue(!est.isInitialized());
        est.update(0.5, 0.02, FULL_TRAVEL, SCALE);
        assertTrue(est.isInitialized());
        assertEquals(0.5, est.getEstimatedPos(), EPS);
    }

    @Test
    public void reset_setsBaseline() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.25);
        assertTrue(est.isInitialized());
        assertEquals(0.25, est.getEstimatedPos(), EPS);
    }

    // ==================== 推进 ====================

    @Test
    public void smallStep_movesTowardTarget() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.0);
        // step = 0.02 * 1.0 / 1.0 = 0.02，目标 1.0 距离远，故按 step 推进
        est.update(1.0, 0.02, FULL_TRAVEL, SCALE);
        assertEquals(0.02, est.getEstimatedPos(), EPS);
    }

    @Test
    public void stepReachesTarget_snapsToTarget() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.0);
        // 剩余 0.02 ≤ step 0.02 → 吸附到目标，不越界
        est.update(0.02, 0.02, FULL_TRAVEL, SCALE);
        assertEquals(0.02, est.getEstimatedPos(), EPS);
    }

    @Test
    public void movesTowardZero_whenTargetLower() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(1.0);
        est.update(0.0, 0.05, FULL_TRAVEL, SCALE);
        assertEquals(0.95, est.getEstimatedPos(), EPS);
    }

    @Test
    public void convergence_afterSteps_equalsTarget() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.0);
        for (int i = 0; i < 200; i++) {
            est.update(0.8, 0.02, FULL_TRAVEL, SCALE);
        }
        assertEquals(0.8, est.getEstimatedPos(), EPS);
    }

    @Test
    public void targetChange_backAndForth_tracksCommand() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.0);
        for (int i = 0; i < 100; i++) {
            est.update(1.0, 0.02, FULL_TRAVEL, SCALE);
        }
        assertEquals(1.0, est.getEstimatedPos(), EPS);
        for (int i = 0; i < 100; i++) {
            est.update(0.0, 0.02, FULL_TRAVEL, SCALE);
        }
        assertEquals(0.0, est.getEstimatedPos(), EPS);
    }

    // ==================== 保护与保守方向 ====================

    @Test
    public void zeroTravelTime_noMovement() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.3);
        est.update(1.0, 0.02, 0.0, SCALE);
        assertEquals(0.3, est.getEstimatedPos(), EPS);
    }

    @Test
    public void nonPositiveScale_noMovement() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.3);
        est.update(1.0, 0.02, FULL_TRAVEL, 0.0);
        assertEquals(0.3, est.getEstimatedPos(), EPS);
    }

    @Test
    public void nonFiniteTarget_keepsPosition() {
        YawTravelEstimator est = new YawTravelEstimator();
        est.reset(0.3);
        est.update(Double.NaN, 0.02, FULL_TRAVEL, SCALE);
        assertEquals(0.3, est.getEstimatedPos(), EPS);
    }

    @Test
    public void conservativeScale_slowerThanActual() {
        YawTravelEstimator full = new YawTravelEstimator();
        full.reset(0.0);
        full.update(1.0, 0.02, FULL_TRAVEL, 1.0);

        YawTravelEstimator conservative = new YawTravelEstimator();
        conservative.reset(0.0);
        conservative.update(1.0, 0.02, FULL_TRAVEL, 0.85);

        assertTrue(conservative.getEstimatedPos() < full.getEstimatedPos());
    }
}
