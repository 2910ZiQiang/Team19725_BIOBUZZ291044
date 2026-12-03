package org.firstinspires.ftc.teamcode.Controllers.Turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 平转电机（执行层）：只负责 yawMotor 的硬件访问与 tick ↔ 平转角换算，<b>不做闭环</b>。
 *
 * <p><b>坐标模型</b>：编码器给出的是相对上电位置的角 x（tick），真实平转角为
 * {@code y = x + x0}，其中 x0 是上电时的未知初始角（弧度）。本类按公式
 * {@code 目标 x = y − x0} 把上层下发的目标平转角 y 换算成目标 tick，
 * 再与每帧采样的实际 x 一起交给 {@link YawController} 做位置闭环。
 *
 * <p><b>采样约定</b>：硬件只在 {@link #update()} 内采样一次；{@link #getCurrentTicks()}
 * 只读缓存。{@link #readEncoderTicks()} 是显式的即时读数，仅用于首帧初始化等
 * "本帧还没有 update 过"的场景。
 *
 * <p>{@link #motorReversed} 由 {@link YawController} 在构造时传入：它同时翻转功率与编码器读数，
 * 保证"正功率 → tick 增加"——这是位置环稳定的前提。
 */
public class YawControl {

    /** 平转电机设备名 */
    private static final String MOTOR_NAME = "yawMotor";

    private final DcMotorEx motor;

    /** 最近一次 update() 采到的编码器读数（tick），即模型中的 x */
    private double currentTicks;
    /** 最近一次下发的目标编码器读数（tick），即模型中的目标 x */
    private double targetTicks;
    /** 最近一次下发的功率 */
    private double power;

    /**
     * 按设备名创建并完成电机模式配置。
     *
     * @param hardwareMap   硬件映射
     * @param motorReversed 方向开关：装配/接线相反（正功率使 tick 减少）时必须为 true
     */
    public YawControl(HardwareMap hardwareMap, boolean motorReversed) {
        this(hardwareMap.get(DcMotorEx.class, MOTOR_NAME), motorReversed);
    }

    /**
     * @param motor         已获取的平转电机；为 null 时只保留换算能力（单元测试用），不访问硬件
     * @param motorReversed 方向开关，见类注释
     */
    public YawControl(DcMotorEx motor, boolean motorReversed) {
        this.motor = motor;
        if (motor != null) {
            // 软件位置闭环：setPower 直接控制功率，编码器仍可读位置
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // 位置保持需要刹车，避免断电后炮台自由转动
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // 方向开关：保证"正功率 → tick 增加"（位置环稳定的前提）
            motor.setDirection(motorReversed
                    ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        }
        currentTicks = 0;
        targetTicks = 0;
        power = 0;
    }

    /** 每帧调用一次：采样编码器读数（本类唯一的硬件采样点） */
    public void update() {
        if (motor != null) {
            currentTicks = motor.getCurrentPosition();
        }
    }

    /** @return 最近一次 {@link #update()} 采到的编码器读数（tick） */
    public double getCurrentTicks() {
        return currentTicks;
    }

    /**
     * 即时读取编码器（不经过缓存）：只用于首帧初始化等本帧尚未 update 的场景，
     * 主循环内请使用 {@link #update()} + {@link #getCurrentTicks()}，避免同一帧重复采样。
     *
     * @return 当前编码器读数（tick）；无硬件时返回缓存值
     */
    public double readEncoderTicks() {
        return (motor != null) ? motor.getCurrentPosition() : currentTicks;
    }

    /** @param ticks 本帧下发的目标编码器读数（模型中的目标 x），由 {@link YawController} 按 y − x0 换算 */
    public void setTargetTicks(double ticks) {
        targetTicks = ticks;
    }

    /** @return 最近一次下发的目标编码器读数（tick） */
    public double getTargetTicks() {
        return targetTicks;
    }

    /** @param power 下发的功率，范围 [-1, 1] */
    public void setPower(double power) {
        this.power = power;
        if (motor != null) {
            motor.setPower(power);
        }
    }

    /** @return 最近一次下发的功率 */
    public double getPower() {
        return power;
    }

    /** 停止输出（功率归零），不改变机械位置 */
    public void stop() {
        setPower(0);
    }

    /** @return 底层电机；未配置时为 null */
    public DcMotorEx getMotor() {
        return motor;
    }

    /**
     * 目标 x = 目标 y − x0：把 Turret 下发的目标平转角换算成目标编码器读数。
     *
     * @param yaw              目标 y（弧度，0 = 朝车头），由上层下发
     * @param encoderOffsetRad 初始角 x0（弧度），由磁触发时的"实际 y − 实际 x"解出
     * @param tickPerRad       每弧度 tick 数（含符号）
     * @return 目标编码器读数（tick）
     */
    public static double yawToTicks(double yaw, double encoderOffsetRad, double tickPerRad) {
        return (yaw - encoderOffsetRad) * tickPerRad;
    }

    /**
     * 实际 y = 实际 x + x0：把编码器读数换算成实际平转角。
     *
     * @param ticks            编码器读数（tick），即实际 x
     * @param encoderOffsetRad 初始角 x0（弧度）
     * @param tickPerRad       每弧度 tick 数（含符号）；未标定（≈0）时返回 0
     * @return 实际平转角（弧度）
     */
    public static double ticksToYaw(double ticks, double encoderOffsetRad, double tickPerRad) {
        if (Math.abs(tickPerRad) < 1e-9) {
            return 0.0;
        }
        return ticks / tickPerRad + encoderOffsetRad;
    }
}
