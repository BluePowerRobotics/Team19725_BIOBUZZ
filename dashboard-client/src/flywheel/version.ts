/**
 * Flywheel 检测器的现行版本号。
 *
 * 单一来源：Flywheel 预设的「飞轮事件」标题栏会显示它，用来确认机器人上跑的
 * 是不是最新构建 —— APK 里的 dashboard 是 TeamCode/src/main/assets/dash 下的
 * 静态资源，改了代码却没有重新 build + 拷贝 + 重新打包 APK，页面就会一直显示
 * 旧版本号。
 *
 * 规则：改动 flywheel 下的检测 / 图表逻辑时递增末位；判定口径或字段含义变化
 *       时递增中位；不兼容重写时递增首位。
 */
declare const __FLYWHEEL_BUILD__: string;

export const FLYWHEEL_VERSION = '1.0.0';

/**
 * 构建时刻（由 vite 的 define 在打包时注入，见 vite.config.ts）。
 * 版本号是人手写死的，构建时刻是自动的：两者一起看，就能区分
 * 「代码改了但版本号忘了改」和「APK 没重新打包」。
 */
export const FLYWHEEL_BUILD =
  typeof __FLYWHEEL_BUILD__ === 'string' && __FLYWHEEL_BUILD__ !== ''
    ? __FLYWHEEL_BUILD__
    : 'dev';

/** 界面显示用的短标签，例如 `v1.0.0 · 12-07 13:05`。 */
export const FLYWHEEL_VERSION_LABEL = `v${FLYWHEEL_VERSION} · ${FLYWHEEL_BUILD}`;

/** 悬浮说明用的完整标签。 */
export const FLYWHEEL_VERSION_TITLE = `flywheel 检测器 v${FLYWHEEL_VERSION}，构建于 ${FLYWHEEL_BUILD}`;
