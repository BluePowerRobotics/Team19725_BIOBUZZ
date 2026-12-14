package org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;

import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;

/**
 * 装饰器：在任意 Action 每帧执行的同时，<b>额外</b>让 {@link Turret} 做自动预载。
 *
 * <p>为什么用装饰器而不是去改那些移动 Action：
 * 移动 Action 全在 {@code AutoFullFeatured.AutoActions} 里，被 12 个已写好、已在用的
 * OpMode 引用。往它们的构造函数加 {@code Turret preload} 形参要动 12 处调用点，
 * 而且改错一次就影响比赛代码。装饰器只在新的一层包一下，原有类一行不改。
 *
 * <p>语义：{@code inner.run(packet)} 返回 {@code false} 时本节点也结束。
 * 预载判据完全沿用 {@link Turret#updateAutoAssist()}
 * （= {@code updateAuto(allowFire=true, preload=true, triggerInhibit=true)}），
 * 扳机恒关，不会误发。
 *
 * <p>⚠️ 注意：{@code updateAutoAssist()} 会同时接管<b>炮塔平转角</b>。
 * 如果被包住的 Action 自己也控制炮塔，两者会互相覆盖（后调的赢）。
 * 目前只用于"底盘在跑、炮塔空闲"的移动类 Action。
 */
public class PreloadingAction implements Action {

    private final Action inner;
    private final Turret turret;
    private final boolean enabled;

    /**
     * @param inner   被装饰的 Action
     * @param turret  炮塔；{@code null} 时退化成纯净版（等于不预载）
     * @param enabled false 时完全不干预，直接透传
     */
    public PreloadingAction(Action inner, Turret turret, boolean enabled) {
        this.inner = inner;
        this.turret = turret;
        this.enabled = enabled && turret != null;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (!enabled) {
            return inner.run(packet);
        }
        // 先跑本体（它会下发底盘速度），再叠加预载，避免本帧被覆盖
        boolean running = inner.run(packet);
        turret.updateAutoAssist();
        packet.put("Preload in motion", "on");
        return running;
    }

    @Override
    public void preview(@NonNull com.acmerobotics.dashboard.canvas.Canvas fieldOverlay) {
        inner.preview(fieldOverlay);
    }
}
