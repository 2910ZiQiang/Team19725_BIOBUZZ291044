package org.firstinspires.ftc.teamcode.utility.Shooter;

import com.acmerobotics.dashboard.config.Config;

/**
 * 飞轮<b>掉速应对模式</b>的可调参数容器（{@code @Config}，全部 {@code public static}）。
 *
 * <p><b>为什么单独一个类、而且是 static</b>：FTC Dashboard 的 config 卡片只反射
 * <b>public static 非 final</b> 字段（{@code ReflectionConfig.java}），
 * {@link FlywheelParams} 是「一套机器一个实例」，它的字段是实例字段，
 * 在 Dashboard 上<b>看不见也改不动</b>。要用 Dashboard 在线切模式，就必须落在 static 上
 * ——这与 {@code utility.pastcalculater.Gen4Params}、{@code Shooter.telemetryDetailed} 是同一套路。
 *
 * <p><b>生效范围</b>：只有<b>小飞轮</b>（{@code Shooter.SMALL_PARAMS}）会把这些参数灌进计算器，
 * 大飞轮每帧被强制写回 {@link FlywheelCalculator.DropMode#MODE1_ORIGINAL}，控制算法逐位不变。
 *
 * <p>字段改动下一帧生效（{@code Shooter#updateMechanisms} 每帧调用 {@link #applyTo}）。
 */
@Config
public class FlywheelDropParams {

    // ==================================================================================
    //  模式选择
    // ==================================================================================

    /**
     * 当前掉速应对模式（Dashboard 渲染成下拉框）。
     *
     * <p>{@link FlywheelCalculator.DropMode#MODE1_ORIGINAL} 为原算法，不做任何额外动作。
     */
    public static FlywheelCalculator.DropMode mode = FlywheelCalculator.DropMode.MODE2_LOCK_DUTY;

    // ==================================================================================
    //  掉速检测（所有模式共用）
    // ==================================================================================

    /**
     * 掉速判定门槛 (tick/s)：原始误差 {@code ω*−ω > dropMinDepth} 立即判一次掉速。
     *
     * <p>对应 Dashboard 飞轮事件卡片的 {@code DROP_MIN_DEPTH = 80}。单帧即触发，不延后帧数回算。
     */
    public static double dropMinDepth = 50.0;

    /**
     * 二次掉速（多球连发）判据 (tick/s)：回速段里误差自最近低点<b>回升</b>超过本值，
     * 且回升后重新超过 {@link #dropMinDepth}，即判为下一颗球造成的又一次掉速。
     *
     * <p>这就是「回速曲线上出现向下拐点」。不设不应期：连发三颗球就触发三次。
     * 取 0 或负数则要求误差一路单调恶化才算同一次掉速（几乎不会二次触发）。
     */
    public static double dropReviveDepth = 15.0;

    /**
     * 布防门槛 (tick/s)：误差先进到本值以内才允许判定掉速（对应 Dashboard 的 SEGMENT_ARM_ABS）。
     *
     * <p>防的是「起转」和「换目标」被当成掉速：瞄准距离一变，目标就跳 20 tick/s 以上，
     * 误差从一开始就远超 {@link #dropMinDepth}。取 0 则只要误差进到 eBand 内就布防。
     */
    public static double dropArmAbs = 60.0;

    // ==================================================================================
    //  模式二：锁占空比
    // ==================================================================================

    /** 模式二：掉速后锁定的占空比 (0~1)，会被 {@code dutyMin/dutyMax} 再钳一次 */
    public static double dropLockDuty = 1.0;

    /** 模式二：锁定持续时长 (s)。掉速期内再次判定掉速会把计时刷回整段 */
    public static double dropLockHoldSec = 0.35;

    // ==================================================================================
    //  模式三：抬高目标速度
    // ==================================================================================

    /** 模式三：掉速后目标转速抬升量 (tick/s) */
    public static double dropBoostAmount = 50.0;

    /**
     * 模式三：抬升撤销判据（倍 eBand）。转速回到「掉速前目标」附近，
     * 即原始误差 {@code ≤ boostReleaseFrac·eBand} 时撤销抬升、恢复原目标。
     */
    public static double boostReleaseFrac = 1.0;

    // ==================================================================================
    //  模式四：kp 分档
    // ==================================================================================

    /**
     * 模式四：掉速期间的加速比例增益 (占空比)/(tick/s)。
     *
     * <p>保持 {@code kp·quantStep ≤ 0.05} 的工程约束（量化极限环），小球 quantStep=20
     * 时上限约 2.5e-3；原 kp 为 1.739e-3（=0.035），故取 2.4e-3（=0.048）。
     */
    public static double kpAccel = 2.4e-3;

    /** 模式四：进入回速带后的减速比例增益 (占空比)/(tick/s)；小球原 kp 1.739e-3 */
    public static double kpDecel = 1.2e-3;

    /**
     * 模式四：回速带边界（倍 eBand）。原始误差 {@code ≤ recoverFrac·eBand} 时
     * 由 {@link #kpAccel} 换到 {@link #kpDecel}；误差继续回到 {@code eBand} 以内则恢复原 kp。
     *
     * <p><b>必须让 {@code recoverFrac·eBand > dropMinDepth}</b>：否则「刚判掉速」与「已进回速带」
     * 是同一个瞬间（加速档一帧都用不上）。且状态机要求先过谷底才换档，两个条件同时生效。
     * 小球 eBand 约 40 tick/s、dropMinDepth=80，故取 3.0（=120）留出加速段行程。
     */
    public static double recoverFrac = 3.0;

    // ==================================================================================
    //  同步
    // ==================================================================================

    /**
     * 把本文件里的 static 参数灌进计算器（每帧调用，Dashboard 改动下一帧生效）。
     *
     * @param calc 目标计算器；{@code null} 直接返回
     */
    public static void applyTo(FlywheelCalculator calc) {
        if (calc == null) {
            return;
        }
        calc.mode = (mode != null) ? mode : FlywheelCalculator.DropMode.MODE1_ORIGINAL;
        calc.dropMinDepth = dropMinDepth;
        calc.dropReviveDepth = dropReviveDepth;
        calc.dropArmAbs = dropArmAbs;
        calc.dropLockDuty = dropLockDuty;
        calc.dropLockHoldSec = dropLockHoldSec;
        calc.dropBoostAmount = dropBoostAmount;
        calc.boostReleaseFrac = boostReleaseFrac;
        calc.kpAccel = kpAccel;
        calc.kpDecel = kpDecel;
        calc.recoverFrac = recoverFrac;
    }

    /**
     * 把计算器当前的掉速参数读回 static 字段（离线复算 / 从实机参数反推 Dashboard 值时用）。
     *
     * @param calc 源计算器；{@code null} 直接返回
     */
    public static void copyFrom(FlywheelCalculator calc) {
        if (calc == null) {
            return;
        }
        mode = calc.mode;
        dropMinDepth = calc.dropMinDepth;
        dropReviveDepth = calc.dropReviveDepth;
        dropArmAbs = calc.dropArmAbs;
        dropLockDuty = calc.dropLockDuty;
        dropLockHoldSec = calc.dropLockHoldSec;
        dropBoostAmount = calc.dropBoostAmount;
        boostReleaseFrac = calc.boostReleaseFrac;
        kpAccel = calc.kpAccel;
        kpDecel = calc.kpDecel;
        recoverFrac = calc.recoverFrac;
    }
}
