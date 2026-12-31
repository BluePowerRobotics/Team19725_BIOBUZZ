package org.firstinspires.ftc.teamcode.Auto.Route.ParkMirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.ParkMirrorY.ParkMirrorYPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/ParkMirrorY} 组的<b>统一调用程序</b>：停靠路线（含分段）。
 *
 * <p>本组唯一的对外入口。数据与几何都在 {@link ParkMirrorYPathJsonData}（照抄 Road Runner 生成文件，
 * 蓝方由红方中心对称得到），本类只做「路线标识 → 段构建」的派发，<b>不做任何坐标或几何运算</b>。
 *
 * <p>共 2 段（生成文件帧）：{@code splineToSplineHeading → (-61.85, 52.75)}（切线 -180°）到停靠格外等待点，
 * 再 {@code strafeToConstantHeading → (-61.91, 47.25)} 进位。生成文件该链<b>没有</b> {@code setReversed}
 * 也没有 {@code turnTo}，起始切线就是起点航向（-90° 经 {@code toFieldFrame} 为 0° 红 / 180° 蓝）。
 *
 * <p>分段用途：程序先跑第 1 段到停靠格外等待点，比赛最后 4 s 再跑
 * {@link RouteKey#PARK_LAST_SEG} 进位，避免提前进格被判接触。
 */
public final class ParkMirrorYRoutes {

    private ParkMirrorYRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组负责的 {@link RouteKey}（{@code PARK_*}）
     * @param team 队伍颜色，决定红方直用 / 蓝方中心对称
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case PARK_SEG1:
                return team == TeamColor.RED
                        ? ParkMirrorYPathJsonData.buildSeg1Red()
                        : ParkMirrorYPathJsonData.buildSeg1Blue();
            case PARK_SEG2:
                return team == TeamColor.RED
                        ? ParkMirrorYPathJsonData.buildSeg2Red()
                        : ParkMirrorYPathJsonData.buildSeg2Blue();
            case PARK_LAST_SEG:
                return team == TeamColor.RED
                        ? ParkMirrorYPathJsonData.buildLastSegRed()
                        : ParkMirrorYPathJsonData.buildLastSegBlue();
            case PARK_FULL:
                return ParkMirrorYPathJsonData.buildPath(team);
            default:
                throw new IllegalArgumentException("ParkMirrorYRoutes 不处理路线 " + key);
        }
    }

    /** 红方起点（MirrorY 组，航向 0）。 */
    public static Pose2d startPose() {
        return ParkMirrorYPathJsonData.startPose();
    }

    /** 蓝方起点 = 红方起点中心对称。 */
    public static Pose2d startPoseBlue() {
        return ParkMirrorYPathJsonData.startPoseBlue();
    }

    /**
     * 段末停稳开关：{@code true} 时每段末等待，便于在 Road Runner 可视化里逐段核对。
     * 正式比赛程序应在构建前设为 {@code false}。
     */
    public static void setWaitAtSegmentEnd(boolean wait) {
        ParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = wait;
    }
}
