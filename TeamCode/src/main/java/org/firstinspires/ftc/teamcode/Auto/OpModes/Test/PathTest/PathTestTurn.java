package org.firstinspires.ftc.teamcode.Auto.OpModes.Test.PathTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 转向族测试：12 × 12 in 方框，{@code turn} / {@code turnTo} 原地转向 +
 * {@code setReversed} 倒车一段，最后回到起点位姿。
 */
@Disabled
@Config
@Autonomous(name = "PathTest: Turn", group = "Auto/Test")
public class PathTestTurn extends PathTestBase {

    @Override
    protected String testName() {
        return "转向族 turn/turnTo/setReversed";
    }

    @Override
    protected Action buildRoute(MecanumDrive drive, Pose2d start) {
        return PathTestPaths.turn(drive, start);
    }
}
