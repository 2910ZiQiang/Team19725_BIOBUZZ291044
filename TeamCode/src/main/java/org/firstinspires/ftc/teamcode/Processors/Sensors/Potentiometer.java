package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utility.Vector2D;
import org.firstinspires.ftc.teamcode.utility.filter.EMA;

/**
 * 电位器：把"电压随角度线性变化"的电位器（如 AS5600、MA3、
 * REV 通孔电位器的模拟输出）封装成实时角度量，输出单位为弧度。
 *
 * 标定约定（两个端点电压由实测得到，可用 AnalogTest 读出）：
 *   voltageAtZero  → 0 rad
 *   voltageAtFull  → 2π rad（360°）
 *   中间按电压线性插值；超出该区间的读数按端点钳位。
 *   把两个电压值颠倒配置即可反转角度方向，用于适配反向安装的电位器。
 *
 * 角度环绕处理：
 *   原始角度在 [0, 2π) 内会从 2π 跳回 0，直接对角度做 EMA 会在跨越 0 时
 *   把"跳变 2π"当成真实转动而污染滤波结果。因此滤波前先把相邻两帧的角度差
 *   归一化到 (-π, π]，累加成连续（单调）角度，对连续角度做 EMA，
 *   输出时再取模回 [0, 2π)。
 *   该做法要求每帧转过的角度小于 π，否则采样混叠，任何算法都无法还原方向。
 *
 * 用法（OpMode 主循环中，每帧调用 update()）：
 *   Potentiometer turretPotentiometer =
 *           new Potentiometer(hardwareMap, "turretPotentiometer", 0.32, 2.98, 0.8);
 *   while (opModeIsActive()) {
 *       turretPotentiometer.update();                    // 采样 + 环绕展开 + EMA
 *       double theta = turretPotentiometer.getAngle();   // 滤波角度 [0, 2π)
 *   }
 */

//白：max=3.239，min=0.014 蓝：max=3.236，min=0.013
public class Potentiometer {

    private static final double TWO_PI = 2 * Math.PI;

    /** 默认 EMA 平滑系数（越小越平滑、响应越慢） */
    public static double DEFAULT_ALPHA = 1;

    /** 标定区间的最小有效跨度（V），防止除零或误配置成同一点 */
    private static final double MIN_SPAN_VOLTS = 1e-3;

    private final AnalogInput analogInput;
    private final EMA angleEma;

    /** 0 rad 对应的电压（V），标定得到 */
    private double voltageAtZero = 0;
    /** 2π rad 对应的电压（V），标定得到 */
    private double voltageAtFull = 3.3;

    /** 是否已有上一帧原始角度（用于第一帧建立展开基准） */
    private boolean hasLastRaw;
    /** 上一帧原始角度 [0, 2π) */
    private double lastRawAngle;
    /** 展开后的连续角度（可越出 [0, 2π)，仅内部使用） */
    private double continuousAngle;

    /** 最近一次 update() 的原始电压（V） */
    private double voltage;
    /** 最近一次 update() 的原始角度 [0, 2π)（未滤波） */
    private double rawAngle;
    /** 最近一次 update() 的滤波角度 [0, 2π) */
    private double filteredAngle;

    /**
     * 指定标定电压与平滑系数创建电位器
     *
     * @param hardwareMap   硬件映射表
     * @param deviceName    模拟输入在配置中的设备名
     * @param voltageAtZero 0 rad 对应的电压（V）
     * @param voltageAtFull 2π rad 对应的电压（V）
     * @param alpha         EMA 平滑系数，范围 (0, 1]
     */
    public Potentiometer(HardwareMap hardwareMap, String deviceName,
                         double voltageAtZero, double voltageAtFull, double alpha) {
        this(hardwareMap.get(AnalogInput.class, deviceName), voltageAtZero, voltageAtFull, alpha);
    }

    /**
     * 指定标定电压，使用默认平滑系数创建电位器
     *
     * @param hardwareMap   硬件映射表
     * @param deviceName    模拟输入在配置中的设备名
     * @param voltageAtZero 0 rad 对应的电压（V）
     * @param voltageAtFull 2π rad 对应的电压（V）
     */
    public Potentiometer(HardwareMap hardwareMap, String deviceName,
                         double voltageAtZero, double voltageAtFull) {
        this(hardwareMap, deviceName, voltageAtZero, voltageAtFull, DEFAULT_ALPHA);
    }

    /**
     * @param analogInput   已获取的模拟输入设备
     * @param voltageAtZero 0 rad 对应的电压（V）
     * @param voltageAtFull 2π rad 对应的电压（V）
     * @param alpha         EMA 平滑系数，范围 (0, 1]
     */
    public Potentiometer(AnalogInput analogInput,
                         double voltageAtZero, double voltageAtFull, double alpha) {
        checkCalibration(voltageAtZero, voltageAtFull);
        this.analogInput = analogInput;
        this.angleEma = new EMA(alpha);
        this.voltageAtZero = voltageAtZero;
        this.voltageAtFull = voltageAtFull;
        this.hasLastRaw = false;
        this.lastRawAngle = 0.0;
        this.continuousAngle = 0.0;
        this.voltage = 0.0;
        this.rawAngle = 0.0;
        this.filteredAngle = 0.0;
    }

    /**
     * 采样一次模拟输入：读取电压 → 映射成角度 → 环绕展开 → EMA 滤波。
     * 应在 OpMode 主循环中每帧调用。
     *
     * @return 本次采样后的滤波角度 [0, 2π)
     */
    public double update() {
        double measured = analogInput.getVoltage();
        // 无效读数（NaN / 负值）不推进滤波，保持上一帧角度，避免断线读数把角度拉飞
        if (Double.isNaN(measured) || measured < 0) {
            return filteredAngle;
        }
        voltage = measured;
        rawAngle = wrapPositive(TWO_PI * voltageRatio(measured));

        if (!hasLastRaw) {
            // 第一帧：以原始角度作为展开基准，避免从 0 起算产生的跳变
            continuousAngle = rawAngle;
            hasLastRaw = true;
        } else {
            // 增量归一化到 (-π, π]，跨越 0 / 2π 时不会产生 2π 的假增量
            continuousAngle += Vector2D.normalizeAngle(rawAngle - lastRawAngle);
        }
        lastRawAngle = rawAngle;

        filteredAngle = wrapPositive(angleEma.update(continuousAngle));
        return filteredAngle;
    }

    /**
     * 当前滤波角度，来自最近一次 update()，范围 [0, 2π)
     */
    public double getAngle() {
        return filteredAngle;
    }

    /**
     * 当前原始角度（未滤波），来自最近一次 update()，范围 [0, 2π)
     */
    public double getRawAngle() {
        return rawAngle;
    }

    /**
     * 当前原始电压（V），来自最近一次 update()
     */
    public double getVoltage() {
        return voltage;
    }

    /**
     * 重新标定两端电压，下一帧生效（滤波状态保持不变）
     *
     * @param voltageAtZero 0 rad 对应的电压（V）
     * @param voltageAtFull 2π rad 对应的电压（V）
     */
    public void setCalibration(double voltageAtZero, double voltageAtFull) {
        checkCalibration(voltageAtZero, voltageAtFull);
        this.voltageAtZero = voltageAtZero;
        this.voltageAtFull = voltageAtFull;
    }

    /** 0 rad 对应的电压（V） */
    public double getVoltageAtZero() {
        return voltageAtZero;
    }

    /** 2π rad 对应的电压（V） */
    public double getVoltageAtFull() {
        return voltageAtFull;
    }

    /**
     * 调节 EMA 平滑系数，实时生效
     *
     * @param alpha 平滑系数，范围 (0, 1]
     */
    public void setAlpha(double alpha) {
        angleEma.setAlpha(alpha);
    }

    /** 当前 EMA 平滑系数 */
    public double getAlpha() {
        return angleEma.getAlpha();
    }

    /**
     * 重置滤波状态与展开基准（标定电压 / alpha 保持不变）。
     * <b>不读取硬件</b>：下一帧 {@link #update()} 会用真实采样重新建立状态。
     */
    public void reset() {
        angleEma.reset();
        hasLastRaw = false;
        lastRawAngle = 0.0;
        continuousAngle = 0.0;
        rawAngle = 0.0;
        filteredAngle = 0.0;
    }

    /**
     * 电压在标定区间内的归一化位置：
     *   span > 0 时返回 [0, 1]，span < 0（反向授线）时返回 [-1, 0]，
     *   越界读数按端点钳位。乘以 2π 即得角度。
     */
    private double voltageRatio(double measuredVolts) {
        double span = voltageAtFull - voltageAtZero;
        double ratio = (measuredVolts - voltageAtZero) / span;
        if (span > 0) {
            return Math.min(Math.max(ratio, 0.0), 1.0);
        }
        return Math.min(Math.max(ratio, -1.0), 0.0);
    }

    /** 把任意角度取模到 [0, 2π) */
    private static double wrapPositive(double angle) {
        double wrapped = angle % TWO_PI;
        if (wrapped < 0) {
            wrapped += TWO_PI;
        }
        return wrapped;
    }

    private static void checkCalibration(double voltageAtZero, double voltageAtFull) {
        if (Math.abs(voltageAtFull - voltageAtZero) < MIN_SPAN_VOLTS) {
            throw new IllegalArgumentException(
                    "voltageAtZero and voltageAtFull must differ by at least " + MIN_SPAN_VOLTS + " V");
        }
    }
}
