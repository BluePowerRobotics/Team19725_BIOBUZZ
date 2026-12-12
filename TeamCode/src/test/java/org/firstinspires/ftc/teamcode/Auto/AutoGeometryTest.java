package org.firstinspires.ftc.teamcode.Auto;

import static org.junit.Assert.assertEquals;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.junit.Test;

import java.util.List;

/**
 * {@link AutoGeometry} 对 {@code AutoPlan.md} 关键点的冒烟测试。
 *
 * <p>容差 0.1 in / 0.2°：文档坐标保留两位小数，这里允许四舍五入误差。
 */
public class AutoGeometryTest {

    private static final double IN_EPS = 0.1;
    private static final double RAD_EPS = Math.toRadians(0.2);

    private static void assertPose(Pose2d expected, Pose2d actual) {
        assertEquals(expected.position.x, actual.position.x, IN_EPS);
        assertEquals(expected.position.y, actual.position.y, IN_EPS);
        assertEquals(expected.heading.toDouble(), actual.heading.toDouble(), RAD_EPS);
    }

    // ---------- 文档 §0 / §1.1 ----------

    @Test
    public void startPoses_fixedRaisedSide() {
        // 红 = AudienceUp 抬起（+x 墙）；蓝 = AudienceDown 抬起（-x 墙）
        assertPose(HypParams.startPoseRed,
                AutoGeometry.startPose(TeamColor.RED, true, false));
        assertPose(HypParams.startPoseBlue,
                AutoGeometry.startPose(TeamColor.BLUE, true, true));
        // 功能 2 在放下侧起步
        assertPose(HypParams.startPoseRedMirrorY,
                AutoGeometry.startPose(TeamColor.RED, false, false));
        assertPose(HypParams.startPoseBlueMirrorY,
                AutoGeometry.startPose(TeamColor.BLUE, false, true));
    }

    @Test
    public void shootPose_matchesPlanTable() {
        assertPose(new Pose2d(53.5, -12.75, Math.PI),
                AutoGeometry.shootPose(TeamColor.RED, false, AutoConfig.shootRangeIn));
        assertPose(new Pose2d(-53.5, 12.75, 0.0),
                AutoGeometry.shootPose(TeamColor.BLUE, true, AutoConfig.shootRangeIn));
    }

    @Test
    public void flowerAndBackup_matchesPlanTable() {
        Pose2d shoot = AutoGeometry.shootPose(TeamColor.RED, false, AutoConfig.shootRangeIn);
        Pose2d flower = AutoGeometry.flowerApproachPose(TeamColor.RED, shoot, AutoConfig.flowerMarginIn);
        assertPose(new Pose2d(30.74, -58.47, Math.toRadians(-116.5)), flower);

        Pose2d back = AutoGeometry.backupPose(flower, AutoConfig.backupIn);
        assertPose(new Pose2d(36.08, -47.73, Math.toRadians(-116.5)), back);
    }

    @Test
    public void outerLaneWidths_matchPlan() {
        assertEquals(39.28, AutoGeometry.outerLaneAbsY(), 0.02);
        assertEquals(38.28, AutoGeometry.sideLaneAbsX(), 0.02);
    }

    // ---------- 文档 §1.2 / §4 ----------

    @Test
    public void aroundHiveWaypoints_red() {
        Pose2d shoot = AutoGeometry.shootPose(TeamColor.RED, false, AutoConfig.shootRangeIn);
        List<Pose2d> wps = AutoGeometry.aroundHiveShootWaypoints(TeamColor.RED, shoot);
        assertEquals(4, wps.size());
        assertPose(new Pose2d(-38.28, -39.28, 0.0), wps.get(0));
        assertPose(new Pose2d(38.28, -39.28, 0.0), wps.get(1));
        assertPose(new Pose2d(53.5, -39.28, Math.PI), wps.get(2));
        assertPose(shoot, wps.get(3));

        List<Pose2d> park = AutoGeometry.aroundHiveParkWaypoints(TeamColor.RED, shoot, 1);
        assertPose(new Pose2d(53.5, -30.0, Math.PI), park.get(0));   // A 点
        assertPose(HypParams.StopPoseRed, park.get(1));               // B 点
    }

    @Test
    public void aroundHiveWaypoints_blueIsCentralSymmetric() {
        Pose2d shoot = AutoGeometry.shootPose(TeamColor.BLUE, true, AutoConfig.shootRangeIn);
        List<Pose2d> wps = AutoGeometry.aroundHiveShootWaypoints(TeamColor.BLUE, shoot);
        assertPose(new Pose2d(38.28, 39.28, Math.PI), wps.get(0));
        assertPose(new Pose2d(-38.28, 39.28, Math.PI), wps.get(1));
        assertPose(new Pose2d(-53.5, 39.28, 0.0), wps.get(2));
        assertPose(shoot, wps.get(3));

        List<Pose2d> park = AutoGeometry.aroundHiveParkWaypoints(TeamColor.BLUE, shoot, 1);
        assertPose(new Pose2d(-53.5, 30.0, 0.0), park.get(0));
        assertPose(HypParams.StopPoseBlue, park.get(1));
    }

    @Test
    public void parkZone2_keepsYAndShiftsX() {
        Pose2d red = AutoGeometry.parkPose(TeamColor.RED, 2);
        Pose2d blue = AutoGeometry.parkPose(TeamColor.BLUE, 2);
        assertEquals(-38.68, red.position.x, 0.02);
        assertEquals(38.68, blue.position.x, 0.02);
        assertEquals(HypParams.StopPoseRed.position.y, red.position.y, 1e-9);
        assertEquals(HypParams.StopPoseRed.heading.toDouble(), red.heading.toDouble(), 1e-9);
        // Zone1 仍取 HypParams
        assertPose(HypParams.StopPoseRed, AutoGeometry.parkPose(TeamColor.RED, 1));
    }

    @Test(expected = IllegalArgumentException.class)
    public void driveRejectsEmptyWaypoints() {
        AutoActions.drive(null, HypParams.startPoseRed, java.util.Collections.emptyList());
    }
}
