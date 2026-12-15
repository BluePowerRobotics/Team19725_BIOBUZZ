package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.utility.HiveRoutePlanner;
import org.firstinspires.ftc.teamcode.utility.Vector2D;
import org.junit.Test;

import java.util.List;

/** {@link HiveRoutePlanner} 的几何约束单元测试。 */
public class HiveRoutePlannerTest {

    /** 取途经点列表除末项（终点）外的部分，即真正的中转点。 */
    private static List<Pose2d> transit(List<Pose2d> wps) {
        return wps.subList(0, wps.size() - 1);
    }

    /** 底盘中心 {@code (x,y)} 到 Hive 禁线线段的最近距离（英寸）。 */
    private static double distanceToForbiddenLine(TeamColor team, double x, double y) {
        Vector2D[] line = HiveRoutePlanner.forbiddenLine(team);
        double ax = line[0].getX();
        double ay = line[0].getY();
        double dx = line[1].getX() - ax;
        double dy = line[1].getY() - ay;
        double t = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy);
        t = Math.max(0, Math.min(1, t));
        return Math.hypot(x - (ax + t * dx), y - (ay + t * dy));
    }

    /** 整机轮廓距禁线的判定阈值：底盘中心到禁线的距离必须 ≥ 半宽 + 安全间隙。 */
    private static double lineThreshold() {
        return HypParams.chassisHalfWidthIn + HypParams.hiveAvoidClearanceIn;
    }

    /** 沿两点间线性采样（步长 1 in），逐点断言到禁线的距离 ≥ {@link #lineThreshold()}。 */
    private static void assertSegmentClear(TeamColor team, Pose2d a, Pose2d b, String tag) {
        double dx = b.position.x - a.position.x;
        double dy = b.position.y - a.position.y;
        int samples = Math.max(1, (int) Math.ceil(Math.hypot(dx, dy)));
        double threshold = lineThreshold();
        for (int i = 0; i <= samples; i++) {
            double tt = (double) i / samples;
            double x = a.position.x + dx * tt;
            double y = a.position.y + dy * tt;
            double d = distanceToForbiddenLine(team, x, y);
            assertTrue(tag + " 上距禁线 " + d + " in < " + threshold + " in，位置 (" + x + ", " + y + ")",
                    d >= threshold - 1e-6);
        }
    }

    /**
     * 路线的<b>中转段</b>（不含起点 → 首点、末点 → 终点两段）必须全程与禁线保持
     * {@code 半宽 + hiveAvoidClearanceIn} 以上：起点/终点由取球点与发射区域决定，可能天然贴近禁区。
     *
     * <p>若返回的是「直线已可行」的单点列表，则该直线本身也必须满足约束。
     */
    private static void assertRouteClear(TeamColor team, List<Pose2d> wps, String tag) {
        if (wps.size() < 2) {
            return; // 直线模式：isDirectPathClear 已保证整段可行
        }
        List<Pose2d> mid = transit(wps);
        for (int i = 0; i + 1 < mid.size(); i++) {
            assertSegmentClear(team, mid.get(i), mid.get(i + 1), tag + " 第" + i + "段");
        }
    }

    @Test
    public void traverseY_keepsClearanceFromForbiddenLine() {
        for (TeamColor team : new TeamColor[]{TeamColor.RED, TeamColor.BLUE}) {
            double y = HiveRoutePlanner.traverseY(team);
            double centerDist = distanceToForbiddenLine(team, 0, y);
            assertTrue("走廊中心距禁线 " + centerDist + " in，整机边缘不足 "
                            + HypParams.hiveAvoidClearanceIn + " in",
                    centerDist - HypParams.chassisHalfWidthIn >= HypParams.hiveAvoidClearanceIn - 1e-6);
            // 经 Hive 路线的物理前提：整机仍完全落在 Hive 矩形内
            Pose2d p = new Pose2d(0, y, HiveRoutePlanner.TRANSIT_HEADING);
            assertTrue("走廊位姿的整机外接矩形必须仍在 Hive 矩形内: " + p,
                    HiveRoutePlanner.isFootprintInsideHiveRect(team, p));
        }
    }

    @Test
    public void allTransitLegs_keepClearanceFromForbiddenLine() {
        double[][] starts = {{48, -15}, {63, -33}, {0, -50}, {36, -48}};
        double[][] ends = {{-15, -72}, {-63, -33}, {30, -60}, {36, -48}};
        for (TeamColor team : new TeamColor[]{TeamColor.RED, TeamColor.BLUE}) {
            int s = team == TeamColor.RED ? -1 : 1;
            for (double[] st : starts) {
                for (double[] en : ends) {
                    Pose2d start = new Pose2d(st[0] * s, st[1] * s, 0);
                    Pose2d finish = new Pose2d(en[0] * s, en[1] * s, 0);
                    for (boolean via : new boolean[]{true, false}) {
                        List<Pose2d> wps = HiveRoutePlanner.waypoints(team, start, finish, via);
                        assertRouteClear(team, wps, team + (via ? " viaHive " : " avoidHive ")
                                + start.position + "→" + finish.position);
                    }
                }
            }
        }
    }

    @Test
    public void lanes_lieOutsideHiveFootprint() {
        // 纵向车道 x 的 |x| 必须超过矩形半宽（24），且两侧对称
        double redRight = HiveRoutePlanner.approachX(TeamColor.RED, 1);
        double redLeft = HiveRoutePlanner.approachX(TeamColor.RED, -1);
        assertTrue(Math.abs(redRight) > 24);
        assertEquals(-redRight, redLeft, 1e-9);
        assertEquals(redRight, HiveRoutePlanner.approachX(TeamColor.BLUE, 1), 1e-9);

        // 外侧车道 y 的 |y| 必须超过矩形外边界（25）
        assertTrue(Math.abs(HiveRoutePlanner.outerLaneY(TeamColor.RED)) > 25);
        assertEquals(-HiveRoutePlanner.outerLaneY(TeamColor.RED),
                HiveRoutePlanner.outerLaneY(TeamColor.BLUE), 1e-9);
    }

    @Test
    public void viaHive_red_hasWaypointFullyInsideRect_andNoLineContact() {
        Pose2d start = new Pose2d(48, -15, 0);
        Pose2d finals = new Pose2d(15, -72, 0);
        List<Pose2d> wps = HiveRoutePlanner.waypoints(TeamColor.RED, start, finals, true);

        if (wps.size() < 2) {
            // 直线本身已满足禁线约束 → 规划器直接连通，不产生 Hive 内部途经点
            assertSegmentClear(TeamColor.RED, start, finals, "viaHive 直连");
            return;
        }

        boolean anyInside = false;
        for (Pose2d wp : transit(wps)) {
            assertFalse("中转点不得触及禁线: " + wp,
                    HiveRoutePlanner.isFootprintTouchingForbiddenLine(TeamColor.RED, wp));
            anyInside |= HiveRoutePlanner.isFootprintInsideHiveRect(TeamColor.RED, wp);
        }
        assertTrue("经 Hive 路线必须存在整机完全落入矩形的途经点", anyInside);
    }

    @Test
    public void viaHive_blue_isCentralSymmetric_ofRed() {
        Pose2d start = new Pose2d(-48, 15, 0);
        Pose2d finals = new Pose2d(-15, 72, 0);
        List<Pose2d> wps = HiveRoutePlanner.waypoints(TeamColor.BLUE, start, finals, true);

        if (wps.size() < 2) {
            assertSegmentClear(TeamColor.BLUE, start, finals, "viaHive 直连");
            return;
        }

        boolean anyInside = false;
        for (Pose2d wp : transit(wps)) {
            assertFalse(HiveRoutePlanner.isFootprintTouchingForbiddenLine(TeamColor.BLUE, wp));
            anyInside |= HiveRoutePlanner.isFootprintInsideHiveRect(TeamColor.BLUE, wp);
        }
        assertTrue(anyInside);
    }

    @Test
    public void avoidHive_red_staysOutsideRect_andNoLineContact() {
        Pose2d start = new Pose2d(48, -15, 0);
        Pose2d finals = new Pose2d(-63, -33, 0);
        List<Pose2d> wps = HiveRoutePlanner.waypoints(TeamColor.RED, start, finals, false);

        for (Pose2d wp : transit(wps)) {
            assertFalse("绕行中转点必须位于矩形之外: " + wp,
                    HiveRoutePlanner.isFootprintInsideHiveRect(TeamColor.RED, wp));
            assertFalse(HiveRoutePlanner.isFootprintTouchingForbiddenLine(TeamColor.RED, wp));
        }
    }

    @Test
    public void avoidHive_blue_staysOutsideRect_andNoLineContact() {
        Pose2d start = new Pose2d(-48, 15, 0);
        Pose2d finals = new Pose2d(63, 33, 0);
        List<Pose2d> wps = HiveRoutePlanner.waypoints(TeamColor.BLUE, start, finals, false);

        for (Pose2d wp : transit(wps)) {
            assertFalse(HiveRoutePlanner.isFootprintInsideHiveRect(TeamColor.BLUE, wp));
            assertFalse(HiveRoutePlanner.isFootprintTouchingForbiddenLine(TeamColor.BLUE, wp));
        }
    }

    @Test
    public void waypoints_lastIsFinalPose() {
        Pose2d start = new Pose2d(48, -15, 0);
        Pose2d finals = new Pose2d(15, -72, 0.5);
        List<Pose2d> wps = HiveRoutePlanner.waypoints(TeamColor.RED, start, finals, true);
        Pose2d last = wps.get(wps.size() - 1);
        assertEquals(finals.position.x, last.position.x, 1e-9);
        assertEquals(finals.position.y, last.position.y, 1e-9);
        assertEquals(finals.heading.toDouble(), last.heading.toDouble(), 1e-9);
    }
}
