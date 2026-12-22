package org.firstinspires.ftc.teamcode.Controllers.Turret;

/**
 * 舵机行程时间开环位置估计器（纯逻辑，无硬件依赖）。
 *
 * <p><b>前提</b>：舵机与炮台完全耦合且位置绝对（无回差、无丢步），因此"舵机位置"唯一决定
 * "炮台角度"，无需任何绝对角度传感器即可把目标角与实际角放在同一空间比较。
 *
 * <p><b>估计方式</b>：本类<b>不测量</b>真实位置，而是按"舵机转全行程所需时间"线性推进一个
 * 估计位置 {@code estPos}（舵机位置 0..1）：
 * <pre>
 * step = dt · scale / fullTravelTime
 * if (|targetPos − estPos| ≤ step)  estPos = targetPos      // 认为已到位，吸附到目标
 * else                               estPos += sign(targetPos − estPos) · step
 * </pre>
 *
 * <p><b>保守系数 scale</b>（0..1]）：估计速度 = {@code scale / fullTravelTime}。
 * scale &lt; 1 表示估计<b>慢于</b>真实行程，因此到位判据会<b>偏晚</b>（偏安全方向：
 * 宁可晚一点判到位，也不要在炮台还没转到位时就开火）。
 *
 * <p><b>收敛性</b>：每帧最终都收敛到"当前下发的位置"，因此估计误差不会累积；
 * 估计器与真实位置的偏差只取决于"舵机实际速度比假设慢多少"。
 *
 * <p><b>已知局限</b>：舵机卡死、被外力推偏或速度显著偏离假设时，本估计器无法察觉，
 * "到位"判据将失去物理校验能力。
 */
public class YawTravelEstimator {

    /** 估计的实际舵机位置（0..1）；未初始化时为 NaN */
    private double estimatedPos = Double.NaN;

    /** 最近一次 update() 的估计速度（舵机位置/秒），供遥测显示 */
    private double posPerSec = 0;

    /**
     * 重置估计基准。
     *
     * @param initialPos 初始估计位置（舵机位置 0..1）
     */
    public void reset(double initialPos) {
        estimatedPos = initialPos;
        posPerSec = 0;
    }

    /** @return 估计位置是否已建立 */
    public boolean isInitialized() {
        return !Double.isNaN(estimatedPos);
    }

    /**
     * 推进一帧。
     *
     * @param targetPos      本帧下发的舵机目标位置（0..1）
     * @param dt             距上一帧的时长（秒，&gt; 0）
     * @param fullTravelTime 舵机转全行程（0→1）所需时间（秒，&gt; 0）
     * @param scale          保守系数（0..1]，越小估计越慢 → 到位判得越晚）
     * @return 更新后的估计位置
     */
    public double update(double targetPos, double dt, double fullTravelTime, double scale) {
        if (!Double.isFinite(targetPos)) {
            return estimatedPos;
        }
        if (!isInitialized()) {
            // 首次：假定已处在当前目标位置（调用方负责保证基准物理上成立）
            reset(targetPos);
            return estimatedPos;
        }
        if (fullTravelTime <= 1e-6 || scale <= 0 || !Double.isFinite(dt) || dt <= 0) {
            return estimatedPos;
        }

        posPerSec = scale / fullTravelTime;
        double step = posPerSec * dt;
        double diff = targetPos - estimatedPos;
        if (Math.abs(diff) <= step) {
            estimatedPos = targetPos;                       // 认为已到位，吸附到目标
        } else {
            estimatedPos += Math.signum(diff) * step;
        }
        return estimatedPos;
    }

    /** @return 估计的实际舵机位置（0..1）；未初始化时为 NaN */
    public double getEstimatedPos() {
        return estimatedPos;
    }

    /** @return 最近一次估计速度（舵机位置/秒） */
    public double getPosPerSec() {
        return posPerSec;
    }
}
