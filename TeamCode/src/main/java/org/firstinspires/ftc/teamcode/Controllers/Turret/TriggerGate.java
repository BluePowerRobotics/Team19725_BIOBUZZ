package org.firstinspires.ftc.teamcode.Controllers.Turret;

/**
 * 单个发射器扳机的状态机。纯逻辑、无硬件、无时间源，因此可以被穷举输入序列直接单元测试。
 *
 * <p><b>两种模式</b>
 * <ul>
 *   <li><b>锁存模式</b>（{@link #setLatched(boolean)} = true，TeleOp 自动瞄准使用，见
 *       {@link #updateLatched}）：一次发射会话内扳机<b>一旦打开就保持到会话结束</b>。
 *       中途转速/俯仰/平转的逐帧抖动只让上层停止送球，不再关扳机；会话结束
 *       （松开 A / 切出手动 / 进入中间区）、指向不可达或射程超出模型有效区间时当帧关闭。</li>
 *   <li><b>保持窗口模式</b>（默认，自动阶段使用，见 {@link #update}）：原"最短保持窗口"逻辑。</li>
 * </ul>
 */
final class TriggerGate {

    /**
     * 锁存打开后允许"连续失去发射资格"的帧数容限（3 帧 ≈ 60 ms）。
     *
     * <p>射程/指向在模型有效区间边界上会被位姿噪声逐帧翻转，若一帧不满足就关门，
     * 锁存立即作废、送球中断并把球顶在刚关上的闸门上。连续丢失超过该帧数才判定为
     * 真正失去发射资格（例如驶出射区、指向不可达），才关闭扳机。
     */
    private static final int CAPABLE_LOSS_TOLERANCE_FRAMES = 3;

    /** 最近一次决策后的扳机状态 */
    private boolean fired = false;
    /** 上一帧的扳机状态，用于检测"发射结束"（true → false 下降沿） */
    private boolean lastFired = false;
    /** 本帧是否出现下降沿（一次发射流程结束） */
    private boolean justClosed = false;
    /** 本段释放的最短保持截止时刻（秒）；0 表示不在保持窗口 */
    private double holdUntil = 0;
    /** true = 锁存模式（会话内一次打开即保持） */
    private boolean latched = false;
    /** 锁存打开后连续失去发射资格的帧数（用于过滤边界抖动） */
    private int capableLossFrames = 0;

    /** 切换锁存模式；模式变化时清空状态，避免跨模式残留窗口或假下降沿 */
    void setLatched(boolean latched) {
        if (this.latched != latched) {
            clear();
        }
        this.latched = latched;
    }

    /**
     * 保持窗口模式推进一帧。
     *
     * <p>行为：
     * <ol>
     *   <li>强制释放 → 立即释放，清保持窗口（松手后当帧即由下一分支关闭，不残留）；</li>
     *   <li>取消允许发射或平转不可行 → 立即关闭，清保持窗口；</li>
     *   <li>机构与平转均到位 → 释放，并把保持窗口推到 {@code now + holdSeconds}；</li>
     *   <li>否则 → 仅在"指向仍有效且仍在保持窗口内"时继续释放。</li>
     * </ol>
     *
     * <p>保持窗口只吸收转速/俯仰就绪的逐帧抖动，不吸收指向失效：窗口内的续开仍要求
     * {@code yawHoldOk}，否则球门切换或底盘持续转动时会被连续开到窗口结束。
     *
     * @param forceRelease 强制释放（无视就绪与平转可行性）
     * @param allowFire    是否允许发射
     * @param feasible     平转目标是否可达
     * @param canFire      平转到位且本发射器机构就绪
     * @param yawHoldOk    指向仍然有效（用于保持窗口内的续开）
     * @param nowSec       当前时刻（秒，单调）
     * @param holdSeconds  单段释放的最短保持时长
     * @return 本帧是否释放
     */
    boolean update(boolean forceRelease, boolean allowFire, boolean feasible,
                   boolean canFire, boolean yawHoldOk, double nowSec, double holdSeconds) {
        if (forceRelease) {
            fired = true;
            holdUntil = 0;
        } else if (!allowFire || !feasible) {
            fired = false;
            holdUntil = 0;
        } else if (canFire) {
            fired = true;
            holdUntil = nowSec + holdSeconds;
        } else {
            fired = yawHoldOk && nowSec < holdUntil;
        }
        justClosed = lastFired && !fired;
        lastFired = fired;
        return fired;
    }

    /**
     * 锁存模式推进一帧：一次打开即保持，只由"会话结束 / 持续失去发射资格"关闭。
     *
     * <p>语义：{@code fired = sessionOn && capable && (上一帧已打开 || force || ready)}。
     * 因此就绪抖动（转速、俯仰、平转未到位、射程超模）只影响上层能否开始送球，不再反复开关扳机；
     * 强制打开同样要求会话有效且具备发射资格，避免把球打进无效方向/无效射程。
     *
     * <p><b>资格抖动容限</b>：已打开后，{@code capable} 短暂为 false（射程/指向在模型边界上
     * 被位姿噪声逐帧翻转）不会立即关门 —— 必须连续 {@link #CAPABLE_LOSS_TOLERANCE_FRAMES} 帧
     * 失去资格才关闭。因此"一次达到发射条件"即持续送球，只有会话结束或（底盘被撞后的）持续性
     * 失去资格才会中断。
     *
     * @param force     强制打开（RB）
     * @param sessionOn 发射会话有效（已武装按住 A 且本射区允许发射）
     * @param capable   本发射器具备发射资格（指向可达 &amp;&amp; 射程在模型有效区间内）
     * @param ready     平转到位且机构就绪
     * @return 本帧是否释放
     */
    boolean updateLatched(boolean force, boolean sessionOn, boolean capable, boolean ready) {
        if (!sessionOn) {
            // 会话结束（松开 A / 切手动 / 进入中间区）：立即关闭并清容限
            fired = false;
            capableLossFrames = 0;
        } else if (capable) {
            capableLossFrames = 0;
            fired = fired || force || ready;
        } else if (fired && capableLossFrames < CAPABLE_LOSS_TOLERANCE_FRAMES) {
            // 资格短暂抖动：锁存保持，只累计丢失帧数
            capableLossFrames++;
        } else {
            // 连续失去资格：判定为真正不可发射，关闭
            fired = false;
            capableLossFrames = 0;
        }
        holdUntil = 0;
        justClosed = lastFired && !fired;
        lastFired = fired;
        return fired;
    }

    /** @return 本帧是否释放 */
    boolean isFired() {
        return fired;
    }

    /**
     * @return 本帧是否出现"释放 → 关闭"的下降沿，即一次发射流程结束
     *         （供上层清空球道计数，与扳机决策共用同一真值来源）
     */
    boolean justClosed() {
        return justClosed;
    }

    /** 清空（停止炮台 / 切出手动时调用），避免 {@code is*Firing()} 残留 true，也不留下假下降沿 */
    void clear() {
        fired = false;
        lastFired = false;
        justClosed = false;
        holdUntil = 0;
        capableLossFrames = 0;
    }
}
