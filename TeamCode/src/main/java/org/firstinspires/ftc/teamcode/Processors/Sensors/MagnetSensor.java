package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 磁传感器（程序层）：判定"炮台此刻是否就在预设的 y 上"，结果回传给上层。
 *
 * <p><b>物理含义</b>：磁铁与传感器一个装在车体、一个装在炮台上，二者对准时说明炮台真实
 * 平转角（<b>实际 y</b>）等于磁铁安装角 {@code magnetYaw}。这个实际 y 是人工预先测出来的
 * 常量，<b>不是</b> Turret 每帧下发的目标 y。磁传感器只报"进没进检测区"，不报角度，
 * 所以"在预设 y 上"必须同时满足两条：
 * <ul>
 *   <li>硬件检测到磁（真实角 = 磁铁安装角）；</li>
 *   <li>预设 y 有效（来自 {@code RobotPosition}，由 Turret 写入手测值），且与磁铁安装角一致。</li>
 * </ul>
 * 只看磁触发而不校验预设，会在"预设角与磁铁安装角不符"时把初始角 x0 标错，
 * 因此 {@link #presetToleranceRad} 用于拦截这种不一致。
 *
 * <p><b>不做的事</b>：不持有编码器、不计算 x0、不改零位——x0 的解算在
 * {@code YawController}，本类只回答"匹配与否"。
 */
public class MagnetSensor {

    /** 预设 y 与磁铁安装角的允许偏差（弧度）：超过即视为预设不对应本磁铁，不参与标定 */
    public static double presetToleranceRad = Math.toRadians(1.0);

    /**
     * 去抖帧数：连续 N 帧同向读数才翻转 {@link #isDetected()}，1 = 不去抖。
     *
     * <p>磁铁检测区边缘的电平抖动会产生"假上升沿"，把 {@code YawController} 的标定均值窗口
     * 反复重置成单帧读数，抵消掉"均值抵消检测区宽度"的作用；因此默认 2 帧。
     */
    public static int confirmFrames = 2;

    private final MagnetSensorHardware hardware;

    /** 连续检测到磁的帧数（去抖计数） */
    private int detectFrames;
    /** 连续未检测到磁的帧数（去抖计数） */
    private int clearFrames;

    /** 最近一帧（去抖后）的磁检测结果 */
    private boolean detected;
    /** 最近一帧的"在预设 y 上"判定结果 */
    private boolean matched;
    /** 最近一帧参与判定的预设 y（手动测量的实际 y，弧度），NaN = 上游未预设 */
    private double presetYaw = Double.NaN;

    /**
     * @param hardwareMap 硬件映射
     * @param deviceName  磁传感器数字口设备名
     */
    public MagnetSensor(HardwareMap hardwareMap, String deviceName) {
        this(new MagnetSensorHardware(hardwareMap, deviceName));
    }

    /**
     * @param hardware 已创建的硬件层磁传感器（本类负责每帧调用其 update()）
     */
    public MagnetSensor(MagnetSensorHardware hardware) {
        this.hardware = hardware;
    }

    /**
     * 每帧调用一次：采样磁传感器，并判断本帧是否位于预设 y。
     *
     * @param presetYaw 预设 y（弧度，来自 {@code RobotPosition}）；NaN / 非有限表示上游未预设
     * @param magnetYaw 磁铁安装角（弧度，炮台机械角）
     * @return 本帧是否"磁触发且预设 y 有效且与磁铁安装角一致"
     */
    public boolean update(double presetYaw, double magnetYaw) {
        this.presetYaw = presetYaw;
        boolean rawDetected = hardware.update();
        // 去抖：连续 confirmFrames 帧同向才翻转 detected，见 confirmFrames 注释
        int frames = Math.max(1, confirmFrames);
        if (rawDetected) {
            detectFrames = Math.min(detectFrames + 1, frames);
            clearFrames = 0;
            if (detectFrames >= frames) {
                detected = true;
            }
        } else {
            clearFrames = Math.min(clearFrames + 1, frames);
            detectFrames = 0;
            if (clearFrames >= frames) {
                detected = false;
            }
        }
        matched = detected
                && Double.isFinite(presetYaw)
                && Math.abs(Vector2D.normalizeAngle(presetYaw - magnetYaw)) <= presetToleranceRad;
        return matched;
    }

    /** @return 最近一帧（去抖后）是否检测到磁（不校验预设 y） */
    public boolean isDetected() {
        return detected;
    }

    /** @return 最近一帧是否"磁触发且在预设 y 上"（供遥测/调试） */
    public boolean isMatched() {
        return matched;
    }

    /** @return 最近一帧参与判定的预设 y（弧度），未预设时为 NaN */
    public double getPresetYaw() {
        return presetYaw;
    }

    /** @return 底层硬件层（供遥测读取原始电平） */
    public MagnetSensorHardware getHardware() {
        return hardware;
    }
}
