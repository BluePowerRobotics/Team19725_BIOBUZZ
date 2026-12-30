package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队保守备份版吃球循环的 PathOnly：只跑两段移动，跳过瞄准 / 发射 / 吃球。
 * 路线取舍：取球点与发射区均绕开 Hive（底盘转向版在 PathOnly 下与普通版路线相同）。
 */
@Disabled
@Config
@Autonomous(name = "ConservativeAutoBlue ChassisAim PathOnly", group = "AutoPath/PathOnly")
public class ConservativeAutoBlueChassisAimPathOnly extends ConservativeRouteOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "ConservativeAutoBlue ChassisAim PathOnly";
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
        return false;
    }
}