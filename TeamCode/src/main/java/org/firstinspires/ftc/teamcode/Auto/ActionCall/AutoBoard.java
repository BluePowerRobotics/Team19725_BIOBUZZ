package org.firstinspires.ftc.teamcode.Auto.ActionCall;

/**
 * 自动阶段<b>能力板块</b>：决定 {@link AutoActionDispatcher} 把同一个步骤交给哪张步骤表。
 *
 * <p>板块按「程序家族实际用到的能力」划分，而不是按历史目录：
 * <ul>
 *   <li>{@link #FULL_FEATURED}：完整功能族（吃球循环 + 自动瞄准 + 换区），
 *       {@code AutoBlue/AutoRed}、{@code ChassisAim}、{@code Cycle} 等；</li>
 *   <li>{@link #CONSERVATIVE}：一次得分族（ShootAndPark / PushGroundBall / TakeGroundBall /
 *       ParkOnly / FullSpline），用固定路线 + 完整版行驶动作；</li>
 *   <li>{@link #ROUTINE}：固定路线族（Routine / RoutineMirrorY / RoutinePushGroundBall …），
 *       用「固定途经点车道 + 盟友禁区守卫」；</li>
 * </ul>
 */
public enum AutoBoard {

    /** 完整功能族。 */
    FULL_FEATURED,

    /** 一次得分族。 */
    CONSERVATIVE,

    /** 固定路线族。 */
    ROUTINE
}
