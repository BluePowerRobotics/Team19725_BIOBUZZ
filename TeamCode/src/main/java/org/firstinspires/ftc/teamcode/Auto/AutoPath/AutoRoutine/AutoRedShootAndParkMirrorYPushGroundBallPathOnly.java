package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.PushGroundBall.PushGroundBallPathJsonData;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队 ShootAndPark-PushGroundBall 纯路径版（4 in 采样折线正式版）。
 *
 * <p>路径 = pathShootAndPark-PushGroundBall.pp.json 两段（推球 + 停靠）。
 * 与完整版 {@code AutoRedShootAndParkMirrorYPushGroundBall} 一致，但不发射、不驱动炮台与清扫。
 */
@Autonomous(name = "AutoRedShootAndPark-PushGroundBall PathOnly", group = "AutoPath/AutoRoutine")
public class AutoRedShootAndParkMirrorYPushGroundBallPathOnly extends ShootAndParkPathOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }

    @Override
    protected Pose2d startPose() {
        return PushGroundBallPathJsonData.startPose();
    }

    @Override
    protected Action buildPath() {
        PushGroundBallPathJsonData.WAIT_AT_SEGMENT_END = true;
        return PushGroundBallPathJsonData.buildPathRed();
    }

    @Override
    protected String routeName() {
        return "shoot-and-park push-ground-ball (red, 4in sampled)";
    }

    /** 两段推球 + 停靠总长约 80 in，停靠段自身较长 → 用 4 s 阈值。 */
    @Override
    protected long parkThresholdMs() {
        return org.firstinspires.ftc.teamcode.Parameter.HypParams.PARK_TIME_THRESHOLD_LONG_MS;
    }
}
