package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Action.Move.ConservativeGoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.ConservativeGoToStopPose;

/**
 * <b>保守备份版</b>动态路线 PathOnly 基类：循环骨架完全复用 {@link DynamicRouteOnlyBase}，
 * 只把两处移动 Action 换成保守备份版（{@code Auto/AutoConservative/AutoActions}）。
 *
 * <h3>与全功能版的差别（必须与旧程序一致，勿随意替换）</h3>
 * <ul>
 *   <li><b>去发射区</b>：保守版是「起点 → 途经点 → 终点」逐段 {@code strafeToLinearHeading}，
 *       <b>不做</b>路径三等分点处的抬升侧判定与改道；全功能版走 {@code ShootAreaApproachAction}。</li>
 *   <li><b>禁区脱困</b>：保守版全程线性段；全功能版用五次样条连接。</li>
 * </ul>
 *
 * <p>取球点移动 Action 两个版本共用 {@code AutoActionGeneral.AutoActions}，因此无需覆写。
 */
public abstract class ConservativeRouteOnlyBase extends DynamicRouteOnlyBase {

    @Override
    protected Action areaAction(int cycleIndex) {
        return new ConservativeGoToShootAreaAction(teamColor(), targetArea(cycleIndex), goalPose(), areaThroughHive());
    }

    @Override
    protected Action escapeAction(Pose2d safePose) {
        return new ConservativeGoToStopPose(teamColor(), drive, safePose);
    }
}