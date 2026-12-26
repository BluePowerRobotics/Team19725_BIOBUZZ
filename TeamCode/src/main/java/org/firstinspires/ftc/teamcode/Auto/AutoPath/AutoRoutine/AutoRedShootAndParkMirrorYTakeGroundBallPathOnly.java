package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.TakeGroundBall.TakeGroundBallPathJsonData;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队 ShootAndPark-TakeGroundBall 纯路径版（4 in 采样折线正式版）。
 *
 * <p>路径 = pathShootAndPark-TakeGroundBall.pp.json 三段（推球 → 发射点 → 停靠）。
 * 不发射、不驱动炮台与清扫。
 */
@Autonomous(name = "AutoRedShootAndPark-TakeGroundBall PathOnly", group = "AutoPath/AutoRoutine")
public class AutoRedShootAndParkMirrorYTakeGroundBallPathOnly extends ShootAndParkPathOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }

    @Override
    protected Pose2d startPose() {
        return TakeGroundBallPathJsonData.startPose();
    }

    @Override
    protected Action buildPath() {
        TakeGroundBallPathJsonData.WAIT_AT_SEGMENT_END = true;
        return TakeGroundBallPathJsonData.buildPathRed();
    }

    @Override
    protected String routeName() {
        return "shoot-and-park take-ground-ball (red, 4in sampled)";
    }

    /** 三段总长约 155 in，54 in/s 档纯行驶已近 3 s → 用 4 s 阈值。 */
    @Override
    protected long parkThresholdMs() {
        return org.firstinspires.ftc.teamcode.Parameter.HypParams.PARK_TIME_THRESHOLD_LONG_MS;
    }
}
