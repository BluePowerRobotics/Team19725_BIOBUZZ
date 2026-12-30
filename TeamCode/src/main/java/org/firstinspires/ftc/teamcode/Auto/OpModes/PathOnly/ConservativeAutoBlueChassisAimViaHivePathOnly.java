package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.Action.Move.ConservativeGoToNearestShootAreaViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.ConservativeGoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队保守备份版 PathOnly（<b>经 Hive 正下方</b>）。
 *
 * <p>与其他保守版 PathOnly 的唯一差别：发射区那一段沿用旧 {@code AutoBlueChassisAimViaHive}
 * 的特殊选点——默认去<b>最近的</b>发射区域（穿 Hive 正下方），只有「第二轮及以后 + 启用
 * {@code secondCycleFirstArea}」时才改去第一发射区域（绕开 Hive）。此分支<b>不</b>受
 * {@code areaCycleMode} 影响，与旧程序逐字一致（红方同名程序无此分支）。
 */
@Disabled
@Config
@Autonomous(name = "ConservativeAutoBlue ChassisAimViaHive PathOnly", group = "AutoPath/PathOnly")
public class ConservativeAutoBlueChassisAimViaHivePathOnly extends ConservativeRouteOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "ConservativeAutoBlue ChassisAimViaHive PathOnly";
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

    @Override
    protected Action areaAction(int cycleIndex) {
        if (cycleIndex >= 2 && secondCycleFirstArea) {
            return new ConservativeGoToShootAreaAction(teamColor(), ConservativeGoToShootAreaAction.FIRST,
                    goalPose(), false);
        }
        return new ConservativeGoToNearestShootAreaViaHiveAction(teamColor(), goalPose(), null);
    }
}