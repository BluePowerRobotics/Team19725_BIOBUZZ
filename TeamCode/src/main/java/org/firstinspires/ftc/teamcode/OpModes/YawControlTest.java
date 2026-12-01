package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Turret.YawControl;

/**
 * 平转<b>执行层</b>（{@link YawControl}）单独测试台：绕开 {@code YawController} 的解算，
 * 直接验证 tick 换算、PIDSVA 位置闭环与到位判据。
 *
 * <p><b>与 {@code TurretYawTest} 的分工</b>：
 * <ul>
 *   <li>{@code TurretTickTest}：开环标定 {@code tickPerRad} / {@code yawZeroTicks}；</li>
 *   <li>{@code TurretYawTest}：经解算层的闭环整定台（测钳制与折返抑制）；</li>
 *   <li>本程序：只测执行层，输入是"已经算好的目标角"，用于单独调整
 *       {@code kP/kI/kD/kS/kV}、{@code targetDeadbandTicks} 与到位容差。</li>
 * </ul>
 *
 * <p><b>操作</b>
 * <ul>
 *   <li>左摇杆 X：目标角（满幅 {@link #stickFullScaleDeg}°，带 5% 死区）</li>
 *   <li>RB 按住：注入 {@link #injectedErrorRad} 的附加指向残差，
 *       用于验证"残差超过 onTargetTolerance 时不算到位"这一契约</li>
 * </ul>
 *
 * <p><b>参数</b>：全部在 FTC Dashboard 的 {@code YawControl} 分组中实时修改。
 */
@TeleOp(name = "YawControlTest", group = "Test")
public class YawControlTest extends LinearOpMode {

    /** 摇杆满幅对应的目标角（度） */
    public static double stickFullScaleDeg = 90.0;
    /** RB 注入的附加指向残差（弧度），需大于 onTargetTolerance 才能看出到位判据变化 */
    public static double injectedErrorRad = 0.05;

    @Override
    public void runOpMode() {
        YawControl yawControl = new YawControl(hardwareMap, telemetry);

        telemetry.addLine("左摇杆 X → 目标角（满幅 " + stickFullScaleDeg + "°）");
        telemetry.addLine("RB 按住 → 注入附加残差，验证到位判据");
        telemetry.addLine("标定/整定：Dashboard → YawControl 分组");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            yawControl.stop();
            return;
        }

        while (opModeIsActive()) {
            double targetYaw = Math.toRadians(stickFullScaleDeg) * deadband(gamepad1.left_stick_x);
            double externalErrorRad = gamepad1.right_bumper ? injectedErrorRad : 0.0;

            boolean onTarget = yawControl.update(targetYaw, externalErrorRad);

            telemetry.addData("Target (deg)", "%.1f", Math.toDegrees(targetYaw));
            telemetry.addData("Injected error (rad)", "%.3f", externalErrorRad);
            telemetry.addData("onTarget (from update)", onTarget);
            // 执行层遥测：current / rate / power / onTarget / ticks
            yawControl.setTelemetry();
            telemetry.update();
        }

        yawControl.stop();
    }

    /** 摇杆死区：|x| < 0.05 视为 0，避免手动微抖导致目标漂移 */
    private static double deadband(double x) {
        return Math.abs(x) < 0.05 ? 0.0 : x;
    }
}
