package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队全功能吃球循环的 PathOnly：只跑两段移动，跳过瞄准 / 发射 / 吃球。
 * 路线取舍：两段均穿 Hive 底部（底盘转向版在 PathOnly 下与 ViaHive 路线相同）。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlue ChassisAimViaHive PathOnly", group = "AutoPath/PathOnly")
public class AutoBlueChassisAimViaHivePathOnly extends DynamicRouteOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "AutoBlue ChassisAimViaHive PathOnly";
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseBlue;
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