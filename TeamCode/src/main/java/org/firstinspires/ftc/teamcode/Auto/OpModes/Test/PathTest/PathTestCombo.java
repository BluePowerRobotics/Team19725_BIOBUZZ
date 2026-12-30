package org.firstinspires.ftc.teamcode.Auto.OpModes.Test.PathTest;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 经典组合测试：16 × 16 in 正方形平移 + 20 in 来回往返两趟。
 */
@Disabled
@Config
@Autonomous(name = "PathTest: Combo", group = "Auto/Test")
public class PathTestCombo extends PathTestBase {

    @Override
    protected String testName() {
        return "经典组合 正方形+来回";
    }

    @Override
    protected Action buildRoute(MecanumDrive drive, Pose2d start) {
        return PathTestPaths.combo(drive, start);
    }
}
