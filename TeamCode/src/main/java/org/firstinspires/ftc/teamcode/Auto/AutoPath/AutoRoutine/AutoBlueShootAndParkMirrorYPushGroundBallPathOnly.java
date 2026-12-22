package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.PushGroundBall.PushGroundBallPathJsonData;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队 ShootAndPark-PushGroundBall 纯路径版（4 in 采样折线正式版）。
 *
 * <p>路径 = 红方路径的中心对称版（PathEngine.mirror）。不发射、不驱动炮台与清扫。
 */
@Autonomous(name = "AutoBlueShootAndParkMirrorY-PushGroundBall PathOnly", group = "AutoPath/AutoRoutine")
public class AutoBlueShootAndParkMirrorYPushGroundBallPathOnly extends ShootAndParkPathOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseBlueMirrorY;
    }

    @Override
    protected Action buildPath() {
        PushGroundBallPathJsonData.WAIT_AT_SEGMENT_END = true;
        return PushGroundBallPathJsonData.buildPathBlue();
    }

    @Override
    protected String routeName() {
        return "shoot-and-park push-ground-ball (blue, 4in sampled)";
    }
}
