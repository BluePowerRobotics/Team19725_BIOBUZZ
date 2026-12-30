package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「规定路线 + 地面吸球」（y 轴镜像起点）：流程与 {@link AutoBlueTakeGroundball} 完全一致，
 * 只有起止位姿换成 {@code startPoseBlueMirrorY} / {@code StopPoseBlueMirrorY}。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueTakeGroundballMirrorY", group = "Auto/Conservative")
public class AutoBlueTakeGroundballMirrorY extends TakeGroundballBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected boolean mirrorY() {
        return true;
    }
}
