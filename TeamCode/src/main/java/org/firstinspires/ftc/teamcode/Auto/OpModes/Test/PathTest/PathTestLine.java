package org.firstinspires.ftc.teamcode.Auto.OpModes.Test.PathTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 直线族测试：24 × 12 in 矩形，8 个 {@code lineToX*} / {@code lineToY*} 方法各跑一段。
 */
@Disabled
@Config
@Autonomous(name = "PathTest: Line", group = "Auto/Test")
public class PathTestLine extends PathTestBase {

    @Override
    protected String testName() {
        return "直线族 lineToX/lineToY";
    }

    @Override
    protected Action buildRoute(MecanumDrive drive, Pose2d start) {
        return PathTestPaths.line(drive, start);
    }
}
