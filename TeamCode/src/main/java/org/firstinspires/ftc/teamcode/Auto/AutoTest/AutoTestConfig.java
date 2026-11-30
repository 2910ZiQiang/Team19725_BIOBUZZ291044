package org.firstinspires.ftc.teamcode.Auto.AutoTest;

import com.acmerobotics.dashboard.config.Config;

/**
 * AutoTest 测试族的可调参数（FTC Dashboard 实时修改）。
 *
 * <p>本目录下的程序<b>不是比赛程序</b>，只用于在真实场地上测试底盘能力：
 * 稳定性（急停 / 原地掉头）、高速性（全速直线）、连贯性（连续曲线不减速）。
 */
@Config
public final class AutoTestConfig {

    /** 单个测试的保护超时（秒）：超过即停车退出，避免测试程序跑飞 */
    public static double TIME_LIMIT_S = 25.0;

    // ==================== 视觉校准（仅 Vision 组） ====================

    /** 至少解出多少个 AprilTag 才允许校准 */
    public static int VISION_MIN_TAGS = 1;

    /** 姿态模糊度上限：超过视为不可靠，跳过本次校准 */
    public static double VISION_MAX_AMBIGUITY = 0.35;

    /** 两次校准的最小间隔（毫秒），避免同一块标签连续帧反复写入 */
    public static double VISION_REFRESH_MS = 120.0;

    /** 允许的单次位置修正上限（英寸）；超过视为视觉跳变，拒绝本次校准 */
    public static double VISION_MAX_SNAP_IN = 24.0;

    /** 允许的单次航向修正上限（度） */
    public static double VISION_MAX_SNAP_DEG = 35.0;

    private AutoTestConfig() {
    }
}
