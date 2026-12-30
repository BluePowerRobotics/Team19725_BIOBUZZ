package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队保守备份版吃球循环的 PathOnly：只跑两段移动，跳过瞄准 / 发射 / 吃球。
 * 路线取舍：取球点绕开 Hive、发射区穿 Hive 底部。
 */
@Disabled
@Config
@Autonomous(name = "ConservativeAutoBlue Continuous PathOnly", group = "AutoPath/PathOnly")
public class ConservativeAutoBlueContinuousPathOnly extends ConservativeRouteOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "ConservativeAutoBlue Continuous PathOnly";
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseBlue;
    }

    @Override
    protected boolean eatViaHive() {
        return false;
    }

    @Override
    protected boolean areaThroughHive() {
        return true;
    }
}