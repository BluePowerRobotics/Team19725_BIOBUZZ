package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@link Shooter.SpeedModel}（固定仰角下的射速模型 {@code R²/ω² = A·R + B·R² + C}）的单元测试。
 *
 * <p>解算形式 {@code ω(R) = R / √(A·R + B·R² + C)}，单位：R [in]，ω [tick/s]。
 * 本测试只做纯计算，不触碰硬件。
 */
public class SpeedModelTest {

    private static final double EPS = 1e-9;

    /** 用手算公式独立复现模型，作为对照 */
    private static double expectedSpeed(double a, double b, double c, double r) {
        double denom = a * r + b * r * r + c;
        if (!(denom > 0)) {
            return 0.0;
        }
        return r / Math.sqrt(denom);
    }

    private static Shooter.SpeedModel model(double a, double b, double c,
                                            double minRange, double maxRange) {
        Shooter.SpeedModel m = new Shooter.SpeedModel();
        m.a = a;
        m.b = b;
        m.c = c;
        m.minRange = minRange;
        m.maxRange = maxRange;
        return m;
    }

    // ==================== speedFor ====================

    /** 区间内给定 A/B/C，解算结果应与手算一致（取整误差 ≤ 0.5） */
    @Test
    public void speedFor_matchesHandComputedValue() {
        Shooter.SpeedModel m = model(0.002, 0.0001, 3.0, 30, 90);
        double[] ranges = {40, 55, 70};
        for (double r : ranges) {
            double expected = expectedSpeed(0.002, 0.0001, 3.0, r);
            assertTrue("手算结果应为正: r=" + r, expected > 0);
            assertEquals(expected, m.speedFor(r), 0.5);
        }
    }

    /** 射程越界时按端点取值（不外推）：低于 minRange 用 minRange，高于 maxRange 用 maxRange */
    @Test
    public void speedFor_clampsRangeToEndpoints() {
        Shooter.SpeedModel m = model(0.002, 0.0001, 3.0, 40, 70);
        assertEquals(m.speedFor(40), m.speedFor(10));
        assertEquals(m.speedFor(70), m.speedFor(200));
    }

    /** 分母非正 ⇒ 无解，返回 0 */
    @Test
    public void speedFor_nonPositiveDenominator_returnsZero() {
        // A/B/C 全负：任何正射程都使分母为负
        Shooter.SpeedModel m = model(-0.01, -0.01, -1.0, 30, 90);
        assertEquals(0, m.speedFor(50));
    }

    /** 参数非法（未标定或区间反了）⇒ 返回 0 */
    @Test
    public void speedFor_invalidModel_returnsZero() {
        assertEquals(0, model(0, 0, 0, 30, 90).speedFor(50));
        assertEquals(0, model(0.002, 0.0001, 3.0, 90, 30).speedFor(50));
    }

    /** 非法参数（NaN）不参与解算 */
    @Test
    public void speedFor_nanCoefficient_returnsZero() {
        assertEquals(0, model(Double.NaN, 0.0001, 3.0, 30, 90).speedFor(50));
    }

    /** 转速应随射程单调增加（A/B/C 均为正时分母增长慢于 R²） */
    @Test
    public void speedFor_increasesWithRange() {
        Shooter.SpeedModel m = model(0.0, 0.0002, 2.0, 30, 90);
        int previous = Integer.MIN_VALUE;
        for (int r = 30; r <= 90; r += 10) {
            int speed = m.speedFor(r);
            assertTrue("转速应随射程增加: r=" + r, speed > previous);
            previous = speed;
        }
    }

    // ==================== isValid ====================

    /** A = B = C = 0 视为未标定 ⇒ 非法 */
    @Test
    public void isValid_allZeroCoefficients_isFalse() {
        assertFalse(model(0, 0, 0, 30, 90).isValid());
    }

    /** 区间反了或相等 ⇒ 非法 */
    @Test
    public void isValid_reversedRange_isFalse() {
        assertFalse(model(0.002, 0.0001, 3.0, 90, 30).isValid());
        assertFalse(model(0.002, 0.0001, 3.0, 50, 50).isValid());
    }

    /** 只要有一个系数非零且区间有效 ⇒ 合法 */
    @Test
    public void isValid_partiallyCalibrated_isTrue() {
        assertTrue(model(0, 0.0002, 0, 30, 90).isValid());
        assertTrue(model(0.002, 0.0001, 3.0, 30, 90).isValid());
    }

    // ==================== fit ====================

    /** 用已知 A/B/C 生成无噪声样本，拟合应还原系数（并写出样本的射程区间） */
    @Test
    public void fit_recoversKnownCoefficients() {
        double a = 0.0025;
        double b = 0.00008;
        double c = 2.5;
        double[] ranges = {40, 55, 70, 80};
        double[] speeds = new double[ranges.length];
        for (int i = 0; i < ranges.length; i++) {
            speeds[i] = expectedSpeed(a, b, c, ranges[i]);
        }

        Shooter.SpeedModel fitted = Shooter.SpeedModel.fit(ranges, speeds);
        assertNotNull(fitted);
        assertEquals(a, fitted.a, 1e-9);
        assertEquals(b, fitted.b, 1e-9);
        assertEquals(c, fitted.c, 1e-9);
        assertEquals(40, fitted.minRange, EPS);
        assertEquals(80, fitted.maxRange, EPS);
        // 拟合后对训练点的解算结果应与样本转速一致
        for (int i = 0; i < ranges.length; i++) {
            assertEquals(speeds[i], fitted.speedFor(ranges[i]), 1.0);
        }
    }

    /** 少于 3 个点无法定出 3 个系数 ⇒ null */
    @Test
    public void fit_tooFewPoints_returnsNull() {
        assertNull(Shooter.SpeedModel.fit(new double[]{40, 60}, new double[]{1000, 1200}));
        assertNull(Shooter.SpeedModel.fit(new double[]{40}, new double[]{1000}));
        assertNull(Shooter.SpeedModel.fit(new double[]{}, new double[]{}));
    }

    /** 全部样本同距离 ⇒ 矩阵奇异 ⇒ null */
    @Test
    public void fit_sameRangeSamples_returnsNull() {
        double[] ranges = {55, 55, 55};
        double[] speeds = {1100, 1150, 1200};
        assertNull(Shooter.SpeedModel.fit(ranges, speeds));
    }

    /** 样本含非正射程 / 非正转速 / 非有限值 ⇒ null */
    @Test
    public void fit_invalidSample_returnsNull() {
        assertNull(Shooter.SpeedModel.fit(new double[]{40, 60, 0}, new double[]{1000, 1200, 1300}));
        assertNull(Shooter.SpeedModel.fit(new double[]{40, 60, 70}, new double[]{1000, 0, 1300}));
        assertNull(Shooter.SpeedModel.fit(new double[]{40, 60, 70},
                new double[]{1000, Double.NaN, 1300}));
    }

    /** 数组长度不一致 / 空数组 ⇒ null */
    @Test
    public void fit_mismatchedArrays_returnsNull() {
        assertNull(Shooter.SpeedModel.fit(new double[]{40, 50, 60}, new double[]{1000, 1200}));
        assertNull(Shooter.SpeedModel.fit(null, null));
    }

    /** 拟合成功后解算结果对样本残差应在 1% 以内（含噪声的实测数据） */
    @Test
    public void fit_noisySamples_hasSmallResidual() {
        double[] ranges = {40, 50, 60, 70, 80};
        double[] speeds = new double[ranges.length];
        for (int i = 0; i < ranges.length; i++) {
            // ±0.5% 的确定性扰动，模拟实测抖动
            double jitter = 1.0 + 0.005 * ((i % 2 == 0) ? 1 : -1);
            speeds[i] = expectedSpeed(0.002, 0.0001, 3.0, ranges[i]) * jitter;
        }
        Shooter.SpeedModel fitted = Shooter.SpeedModel.fit(ranges, speeds);
        assertNotNull(fitted);
        for (int i = 0; i < ranges.length; i++) {
            // speedFor 返回整数 tick/s，容差取「1% 或 1 tick/s」中较大者，避开取整误差
            assertEquals(speeds[i], fitted.speedFor(ranges[i]),
                    Math.max(1.0, speeds[i] * 0.01));
        }
    }
}
