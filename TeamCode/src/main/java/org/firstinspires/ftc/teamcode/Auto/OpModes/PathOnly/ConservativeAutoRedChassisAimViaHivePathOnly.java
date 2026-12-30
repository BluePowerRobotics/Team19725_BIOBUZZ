package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队保守备份版吃球循环的 PathOnly：只跑两段移动，跳过瞄准 / 发射 / 吃球。
 * 路线取舍：两段均穿 Hive 底部。
 */
@Disabled
@Config
@Autonomous(name = "ConservativeAutoRed ChassisAimViaHive PathOnly", group = "AutoPath/PathOnly")
public class ConservativeAutoRedChassisAimViaHivePathOnly extends ConservativeRouteOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }

    @Override
    protected String programName() {
        return "ConservativeAutoRed ChassisAimViaHive PathOnly";
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseRed;
    }

    @Override
    protected boolean eatViaHive() {
        return true;
    }

    @Override
    protected boolean areaThroughHive() {
        return true;
    }
}