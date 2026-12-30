package org.firstinspires.ftc.teamcode.Auto.Route;

/**
 * 自动阶段<b>路线标识</b>：{@link AutoRoutes} 的唯一寻址键。
 *
 * <p>每个枚举值对应某个路线组里一次「可入队」的段构建（与生成文件
 * {@code path*.java} 里的一次 {@code route(MecanumDrive)} 调用链一一对应）。
 * 调用方只认本枚举，不再直接引用 {@code *PathJsonData} 类，路线增删只改本层。
 *
 * <p>命名前缀与 {@code Route/} 下的组目录一一对应：
 * <ul>
 *   <li>{@code PARK_*} → {@code Route/ParkMirrorY}</li>
 *   <li>{@code SHOOT_AND_PARK_MIRROR_Y} → {@code Route/ShootAndParkMirrorY}</li>
 *   <li>{@code HIVE_DOWN_*} → {@code Route/HiveDown}</li>
 *   <li>{@code PARK_AFTER_HIVE_DOWN} → {@code Route/ParkAfterHiveDown}</li>
 *   <li>{@code SP_PUSH_*} → {@code Route/ShootAndParkPushGroundBall}</li>
 *   <li>{@code SP_TAKE_*} → {@code Route/ShootAndParkTakeGroundBall}</li>
 *   <li>{@code ROUTINE_*} → {@code Route/Routine}</li>
 *   <li>{@code ROUTINE_PUSH_*} → {@code Route/RoutinePushGroundBall}</li>
 * </ul>
 */
public enum RouteKey {

    // ==================== ParkMirrorY：停靠（含分段，供最后 4 s 进位） ====================
    /** 停靠第 1 段：起点 → 停靠格外等待点 */
    PARK_SEG1,
    /** 停靠第 2 段 */
    PARK_SEG2,
    /** 停靠末段：等待点 → 最终停靠点（约 8 in） */
    PARK_LAST_SEG,
    /** 停靠整条路径（不分段，时间不足时的兜底） */
    PARK_FULL,

    // ==================== ShootAndParkMirrorY：原地发射后单段停靠 ====================
    /** 发射结束 → 停靠点（单段停靠路径） */
    SHOOT_AND_PARK_MIRROR_Y,

    // ==================== HiveDown：HIVE 备用路线 ====================
    /** 完整备用路线：直线下到 HIVE 下方 + 终点原地转 180° */
    HIVE_DOWN,
    /** 备用路线第 1 段（不含掉头） */
    HIVE_DOWN_FIRST_SEG,
    /** 备用路线的倒走变体（反向行驶） */
    HIVE_DOWN_REVERSED,

    // ==================== ParkAfterHiveDown：备用分支专用停靠 ====================
    /** HIVE 下方发射后的专用停车路线（2 段，不含掉头） */
    PARK_AFTER_HIVE_DOWN,

    // ==================== ShootAndParkPushGroundBall：推球 + 停靠 ====================
    /** 整条推球路径（推球段 + 后续 + 停靠） */
    SP_PUSH_FULL,
    /** 仅推球段（末速度 0） */
    SP_PUSH_SEG_ONLY,
    /** 推球两段（推球段 + 紧接段） */
    SP_PUSH_TWO_SEGS,
    /** 推球段之后的行驶段 */
    SP_PUSH_AFTER,
    /** 推球分支的停靠段 */
    SP_PUSH_PARK,

    // ==================== ShootAndParkTakeGroundBall：取球 + 停靠 ====================
    /** 整条取球路径 */
    SP_TAKE_FULL,
    /** 仅取球段（末速度 0） */
    SP_TAKE_SEG_ONLY,
    /** 取球段之后的行驶段 */
    SP_TAKE_AFTER,

    // ==================== Routine：固定路线主序列（path1 / path3new） ====================
    /** 起点 → 第二发射点 */
    ROUTINE_TO_SECOND_SHOOT,
    /** 第二发射点 → 继续段 */
    ROUTINE_CONTINUE,
    /** 停靠段 */
    ROUTINE_PARKING,
    /** 自适应停靠段（按剩余时间选点） */
    ROUTINE_PARKING_SMART,
    /** 第二发射点 → 第一发射点 */
    ROUTINE_3_TO_FIRST,
    /** 第一发射点 → 第二发射点 */
    ROUTINE_3_BACK_TO_SECOND,

    // ==================== RoutinePushGroundBall：固定路线 + 推球 ====================
    /** 起点 → 第二发射点（推球族） */
    ROUTINE_PUSH_TO_SECOND_SHOOT,
    /** 起点 → 第二发射点（切线版） */
    ROUTINE_PUSH_TO_SECOND_SHOOT_TANGENTIAL,
    /** 继续段 */
    ROUTINE_PUSH_CONTINUE,
    /** 停靠段 */
    ROUTINE_PUSH_PARKING,
    /** 自适应停靠段 */
    ROUTINE_PUSH_PARKING_SMART,
    /** → 第一发射点 */
    ROUTINE_PUSH_3_TO_FIRST,
    /** 第一发射点 → 第二发射点 */
    ROUTINE_PUSH_3_BACK_TO_SECOND,
    /** 仅推球段 */
    ROUTINE_PUSH_SEG_ONLY,
    /** 推球后 → 第二发射点 */
    ROUTINE_PUSH_AFTER
}
