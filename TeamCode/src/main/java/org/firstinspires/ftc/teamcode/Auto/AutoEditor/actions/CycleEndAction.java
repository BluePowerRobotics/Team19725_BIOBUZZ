package org.firstinspires.ftc.teamcode.Auto.AutoEditor.actions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;

/**
 * 循环收尾节点：本身什么都不做，<b>立刻结束</b>，作用是把「跑完一圈」这件事在状态机图上显式画出来。
 *
 * <p>为什么需要它：
 * {@code AutoProgramOpMode.dispatch()} 里 {@code cyclesDone++} 原本只挂在
 * {@code shoot.autoCycle} 上——那是个「吸球+瞄准+发射」打包完成的复合 Action。
 * 但 {@code AutoRed} 那种手写循环是<b>拆开的</b>节点
 * （TO_EAT_POINT → EATING → TO_SHOOT_AREA → AIM_SHOOT），
 * 走完一圈没有一个地方把 {@code cyclesDone} 加一，
 * 于是 gate 边 {@code cycles >= 2} 永远不成立、程序会无限循环到 30 秒兜底停车。
 *
 * <p>补上本节点后，{@code dispatch()} 对 {@code system.cycleEnd} 也做 {@code cyclesDone++}，
 * 每圈末尾放一个本节点即可让 {@code cycles} 正确累加。
 *
 * <p>设计上刻意为「零时长」：它不占场地时间，只是给状态机一个可命名的锚点，
 * 让 gate 边与遥测里的 {@code auto.cycles} 有明确的语义位置。
 */
public class CycleEndAction implements Action {

    /** 是否已经执行过（一帧即可完成） */
    private boolean done = false;

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        packet.put("CycleEnd", "done");
        if (done) {
            return false;
        }
        done = true;
        // 第一帧就结束：本节点只做"打点"，不消耗时间
        return false;
    }
}
