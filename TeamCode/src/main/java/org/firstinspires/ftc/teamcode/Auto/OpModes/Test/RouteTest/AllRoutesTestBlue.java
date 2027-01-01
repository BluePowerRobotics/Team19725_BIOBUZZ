package org.firstinspires.ftc.teamcode.Auto.OpModes.Test.RouteTest;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝方固定路径链连续测试：按 {@link RouteTestChains#ALL} 顺序把 9 条固定路径连续跑一遍。
 * 路线键经 {@code AutoRoutes} 取，几何完全跟随 {@code Auto/Route}.
 */
@TeleOp(name = "Test: AllFixedRoutes Blue", group = "Auto/Test")
public class AllRoutesTestBlue extends AllRoutesTestBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programTitle() {
        return "All Fixed Routes (Blue)";
    }
}
