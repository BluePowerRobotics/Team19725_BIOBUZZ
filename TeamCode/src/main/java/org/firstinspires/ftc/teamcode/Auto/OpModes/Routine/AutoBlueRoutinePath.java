package org.firstinspires.ftc.teamcode.Auto.OpModes.Routine;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「规定路线（JSON 起点版）」：直接继承 {@link RoutineBase}，不覆写任何行为。
 *
 * <p>与 {@link AutoBlueRoutine} 的差别<b>全部来自基类默认值</b>，不是额外逻辑：
 * <ul>
 *   <li>起点用 JSON 路径数据里的蓝方起点（{@link RoutineBase#startPose()} 的默认解析），
 *       而不是 {@code HypParams.startPoseBlue}；</li>
 *   <li>开局发射前<b>会</b>做 HIVE 换侧（{@link RoutineBase#hiveSwapEnabled()} 默认 {@code true}）。</li>
 * </ul>
 *
 * <p><b>红方没有对应程序</b>（历史如此），不要为对称而补。
 */
@Config
@Autonomous(name = "AutoBlueRoutine-Path", group = "Auto/Routine")
public class AutoBlueRoutinePath extends RoutineBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "RoutinePath";
    }
}
