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
 *
 * 变更记录：
 *   1.2.3（2026-12-09）标定模式三个数字放大：值由 `text-2xl` 升到 `text-4xl`、
 *        标签与单位由 `text-xs` 升到 `text-sm`，值行 `leading-tight` 改
 *        `leading-none` 把行高让给字号；顶栏 `ball= / RDY` 一并升到 `text-sm`。
 *        单位另起一行：`text-4xl` 的等宽 `1320` 约 86 px，再拼 `tick/s` 会在窄卡
 *        溢出。现场站在机器人旁看平板，小字读不出来。仅字号排版调整，检测逻辑
 *        未动，递增末位。
 *   1.2.2（2026-12-09）两张「目标/当前（1s 窗口）」卡各加一个「标定」开关，打开后
 *        把曲线换成 `AimModelCalibrationSimple` 最后一发摘要的三个数（pitch= /
 *        vTgt= / range=）。标定哪一侧，数字就落在对侧那张卡（用户定的映射），
 *        同侧只给一句占位提示。解析走 telemetry 的 log 通道（新 calibration.ts），
 *        曲线检测逻辑一行未动，递增末位。
 *   1.2.1（2026-12-09）仅打包与缓存相关改动，检测/图表逻辑一行未动。构建时刻由
 *        `MM-dd HH:MM` 改为 `YYYY-MM-DD HH:MM:SS`（见 vite.config.ts），同一分钟内
 *        连打两次也能区分；web 服务器侧另加响应缓存头（TeamCode 的
 *        DashboardCacheHeaders），index.html 不再进浏览器缓存。递增末位。
 *   1.2.0（2026-12-08）并卡判据：卡片边界由「连发分链」改为「卡片图表窗口」。
 *        以前 R4b 判定 `far && recovered` 就分链，新卡在旧卡窗口内落下；掉速补偿
 *        生效后回速变快（0.042 s 入带），分链频繁触发，一张标 1 球的卡里会画出
 *        第二颗球的掉速。现在只要下一颗球的谷底仍落在本卡 `tEnd + POST_MS` 窗口
 *        内，就并进本卡并重新开窗（`closed` 复位），不再单独出一张卡。属判定口径
 *        变化，递增中位。
 *   1.1.0（2026-12-08）事件卡与掉速 duty 卡叠加「掉速补偿触发」纵向红色虚线，
 *        锚点取 `shooterSmall drop events` 计数器自增帧（缺失时退化为每球谷底）。
 *        Sample 新增 `dropEvents` 字段，键表新增 DROP_EVENTS_KEYS —— 属于字段
 *        含义扩充而非判据变化，故递增中位。掉速检测/分组判据本身一行未动。
 *   1.0.0（2026-12-07）首次标注版本号，对应 12-05 的掉速判定重写
 *        （谷底起算 + 连发分链 + 肩部抑制 + 武装机制）。
 */
declare const __FLYWHEEL_BUILD__: string;

export const FLYWHEEL_VERSION = '1.2.3';

/**
 * 构建时刻（由 vite 的 define 在打包时注入，见 vite.config.ts）。
 * 版本号是人手写死的，构建时刻是自动的：两者一起看，就能区分
 * 「代码改了但版本号忘了改」和「APK 没重新打包」。
 */
export const FLYWHEEL_BUILD =
  typeof __FLYWHEEL_BUILD__ === 'string' && __FLYWHEEL_BUILD__ !== ''
    ? __FLYWHEEL_BUILD__
    : 'dev';

/** 界面显示用的短标签，例如 `v1.2.1 · 2026-12-09 07:06:33`。 */
export const FLYWHEEL_VERSION_LABEL = `v${FLYWHEEL_VERSION} · ${FLYWHEEL_BUILD}`;

/** 悬浮说明用的完整标签。 */
export const FLYWHEEL_VERSION_TITLE = `flywheel 检测器 v${FLYWHEEL_VERSION}，构建于 ${FLYWHEEL_BUILD}`;
