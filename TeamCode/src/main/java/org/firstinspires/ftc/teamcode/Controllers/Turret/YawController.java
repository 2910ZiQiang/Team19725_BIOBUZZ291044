package org.firstinspires.ftc.teamcode.Controllers.Turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Processors.Sensors.AnalogEncoder;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 平转机构控制器（单侧）：舵机位置直写 + 绝对模拟编码器反馈到位判定。
 *
 * <p><b>角度约定</b>：yaw = 0 表示炮台朝向车头方向，逆时针为正。目标会被钳制到
 * ±{@link #yawRange} 内，避免撞机械限位。
 *
 * <p><b>换算</b>：
 * <ul>
 *   <li>目标角度 → 舵机位置：{@code rawPos = servoZeroPos + targetYaw / servoRadPerPos}，
 *       再钳到 {@code [servoMinPos, servoMaxPos]}；</li>
 *   <li>编码器 → 实测角度：{@code measuredYaw = normalizeAngle(encoderDir *
 *       (encAngle - encoderZeroRad) / encoderRadPerYaw)}；</li>
 *   <li>到位误差：{@code error = normalizeAngle(targetYaw - measuredYaw)}。</li>
 * </ul>
 *
 * <p><b>位置保持</b>：舵机每帧接收位置指令并在内部保持；{@link #stop()} 只清状态、
 * 不再写位置（舵机保持最后指令）。
 *
 * <p>用法：每帧调用一次 {@link #update(double)}，返回编码器判定的到位状态。
 */
@Config
public class YawController {

    // ==================== 设备名 ====================

    public static final String SERVO_BIG = "yawBig";
    public static final String SERVO_SMALL = "yawSmall";
    public static final String ENCODER_BIG = "encoderBig";
    public static final String ENCODER_SMALL = "encoderSmall";

    // ==================== 超参数 (FTC Dashboard 实时生效) ====================

    /** 平转机构最大角度绝对值（弧度），目标会被钳制到 ±该值 */
    public static double yawRange = Math.PI / 2;

    /** yaw = 0 时的舵机位置 */
    public static double bigServoZeroPos = 0.5;
    public static double smallServoZeroPos = 0.5;

    /** 每 1.0 舵机位置对应的炮台转角（rad，符号含方向） */
    public static double bigServoRadPerPos = Math.PI;
    public static double smallServoRadPerPos = Math.PI;

    /** 舵机允许位置区间（机械限位保护） */
    public static double bigServoMinPos = 0.0;
    public static double bigServoMaxPos = 1.0;
    public static double smallServoMinPos = 0.0;
    public static double smallServoMaxPos = 1.0;

    /** yaw = 0 时的编码器角度（rad，[0, 2π)） */
    public static double bigEncoderZeroRad = 0.0;
    public static double smallEncoderZeroRad = 0.0;

    /**
     * 传动比：编码器转过角度 / 炮台实际转过角度。
     * 约束：{@code |ratio * yawRange| ≤ π}，否则多圈卷绕产生歧义。
     */
    public static double bigEncoderRadPerYaw = 1.0;
    public static double smallEncoderRadPerYaw = 1.0;

    /** 编码器方向（±1） */
    public static double bigEncoderDir = 1.0;
    public static double smallEncoderDir = 1.0;

    /** 大炮台编码器标定电压（白：min/max） */
    public static double bigEncVoltMin = 0.014;
    public static double bigEncVoltMax = 3.239;

    /** 小炮台编码器标定电压（蓝：min/max） */
    public static double smallEncVoltMin = 0.013;
    public static double smallEncVoltMax = 3.236;

    /** AnalogEncoder 内置角度 EMA 系数 */
    public static double encoderAlpha = 0.8;

    /** 目标死区（弧度）：小于该变化不下发新舵机位置，防舵机高频抖动 */
    public static double targetDeadbandRad = 0.005;

    /** 到位判据：|目标 − 编码器实测| ≤ 该值 */
    public static double onTargetToleranceRad = 0.03;

    /** 连续满足容差的帧数（消抖）后才判到位 */
    public static int onTargetFrames = 3;

    // ==================== 运行时状态 ====================

    public final Turret.Side side;
    public final Servo servo;
    public final AnalogEncoder encoder;

    private final Telemetry telemetry;

    /** 最近一次下发的（已钳制、死区保持后的）目标角度 */
    private double targetYaw = 0;
    /** 已 latch 的目标角度（死区保持用），NaN = 尚未建立 */
    private double heldTargetYaw = Double.NaN;
    /** 最近一次下发的舵机位置 */
    private double servoPos = 0;
    /** 最近一次采样的编码器角度（rad，已滤波） */
    private double encoderAngle = 0;
    /** 最近一次由编码器换算出的实测 yaw（rad） */
    private double measuredYaw = 0;
    /** 最近一次到位误差（rad） */
    private double error = 0;
    /** 最近一次到位标志 */
    private boolean onTarget = false;
    /** 连续满足容差的帧数 */
    private int onTargetCount = 0;

    public YawController(HardwareMap hardwareMap, Telemetry telemetry, Turret.Side side) {
        this.telemetry = telemetry;
        this.side = side;
        boolean big = (side == Turret.Side.BIG);
        this.servo = hardwareMap.get(Servo.class, big ? SERVO_BIG : SERVO_SMALL);
        this.encoder = new AnalogEncoder(hardwareMap, big ? ENCODER_BIG : ENCODER_SMALL,
                big ? bigEncVoltMin : smallEncVoltMin,
                big ? bigEncVoltMax : smallEncVoltMax,
                encoderAlpha);
    }

    /**
     * 每帧调用一次：钳制目标 → 换算并写舵机位置 → 采样编码器 → 到位判定。
     *
     * @param yaw 目标平转角（弧度，0 表示朝车头）
     * @return 编码器判定是否到位（连续 {@link #onTargetFrames} 帧误差在容差内）
     */
    public boolean update(double yaw) {
        if (!Double.isFinite(yaw)) {
            stop();
            return false;
        }

        double clamped = Math.max(-yawRange, Math.min(yawRange, yaw));
        if (Double.isNaN(heldTargetYaw)
                || Math.abs(clamped - heldTargetYaw) >= targetDeadbandRad) {
            heldTargetYaw = clamped;
        }
        targetYaw = heldTargetYaw;

        double radPerPos = (side == Turret.Side.BIG) ? bigServoRadPerPos : smallServoRadPerPos;
        if (Math.abs(radPerPos) < 1e-9) {
            radPerPos = 1.0;
        }
        double minPos = (side == Turret.Side.BIG) ? bigServoMinPos : smallServoMinPos;
        double maxPos = (side == Turret.Side.BIG) ? bigServoMaxPos : smallServoMaxPos;
        double zeroPos = (side == Turret.Side.BIG) ? bigServoZeroPos : smallServoZeroPos;
        double rawPos = zeroPos + targetYaw / radPerPos;
        double lo = Math.max(0.0, Math.min(minPos, maxPos));
        double hi = Math.min(1.0, Math.max(minPos, maxPos));
        servoPos = Math.max(lo, Math.min(hi, rawPos));
        servo.setPosition(servoPos);

        // 每帧应用 Dashboard 可调的 EMA 系数
        encoder.setAlpha(encoderAlpha);
        encoderAngle = encoder.update();
        measuredYaw = encoderToYaw(encoderAngle);
        error = Vector2D.normalizeAngle(targetYaw - measuredYaw);

        if (Math.abs(error) <= onTargetToleranceRad) {
            if (onTargetCount < onTargetFrames) {
                onTargetCount++;
            }
        } else {
            onTargetCount = 0;
        }
        onTarget = onTargetCount >= onTargetFrames;
        return onTarget;
    }

    /** 编码器角度 → 炮台实测 yaw（rad，(-π, π]） */
    private double encoderToYaw(double encAngle) {
        boolean big = (side == Turret.Side.BIG);
        double zero = big ? bigEncoderZeroRad : smallEncoderZeroRad;
        double ratio = big ? bigEncoderRadPerYaw : smallEncoderRadPerYaw;
        double dir = big ? bigEncoderDir : smallEncoderDir;
        if (Math.abs(ratio) < 1e-9) {
            ratio = 1.0;
        }
        return Vector2D.normalizeAngle(dir * (encAngle - zero) / ratio);
    }

    // ==================== 读取 ====================

    /** @return 最近一次 update() 的滤波实测角度 [0, 2π) 换算后的 yaw（(-π, π]） */
    public double getCurrentYaw() {
        return measuredYaw;
    }

    /**
     * 立即采样编码器并返回实测 yaw（rad），不依赖本帧 update()。
     * 用于手动模式首帧初始化。
     */
    public double getMeasuredYaw() {
        encoderAngle = encoder.update();
        measuredYaw = encoderToYaw(encoderAngle);
        return measuredYaw;
    }

    /** @return 最近一次下发的目标平转角（弧度，钳制后） */
    public double getTargetYaw() {
        return targetYaw;
    }

    /** @return 最近一次计算的到位标志 */
    public boolean isOnTarget() {
        return onTarget;
    }

    /** @return 最近一次到位误差（弧度） */
    public double getError() {
        return error;
    }

    /** @return 最近一次下发的舵机位置 */
    public double getServoPos() {
        return servoPos;
    }

    /** @return 最近一次采样的编码器角度（rad，[0, 2π)） */
    public double getEncoderAngle() {
        return encoderAngle;
    }

    /** @return 本控制器对应的炮台侧别 */
    public Turret.Side getSide() {
        return side;
    }

    /**
     * 停止平转：只清到位状态与误差，不再向舵机写位置（舵机保持最后指令）。
     */
    public void stop() {
        onTarget = false;
        onTargetCount = 0;
        error = 0;
        heldTargetYaw = Double.NaN;
    }

    /** 输出遥测（只读 update() 缓存，调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        telemetry.addData("Yaw target (deg)", "%.1f", Math.toDegrees(targetYaw));
        telemetry.addData("Yaw current (deg)", "%.1f", Math.toDegrees(measuredYaw));
        telemetry.addData("Yaw error (deg)", "%.1f", Math.toDegrees(error));
        telemetry.addData("Yaw on target", onTarget);
        telemetry.addData("Yaw servo pos", "%.3f", servoPos);
        telemetry.addData("Yaw encoder (deg)", "%.1f", Math.toDegrees(encoderAngle));
    }
}
