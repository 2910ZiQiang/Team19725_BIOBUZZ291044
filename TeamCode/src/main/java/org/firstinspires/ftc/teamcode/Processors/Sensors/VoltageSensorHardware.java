package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * 电池电压硬件层：只负责"读一次母线电压"，不做任何比较或判定。
 *
 * <p><b>层级位置</b>：{@link VoltageGate}（程序层）→ 本类（硬件层）→ {@code VoltageSensor}。
 * 上位对象每帧只调用本类一次 {@link #update()}；本类不反向依赖上层，
 * 也不判断"电压是否足够"（阈值与去抖属于程序层）。
 *
 * <p><b>读数口径</b>：取所有电压传感器中<b>最小的正读数</b>（与官方遥测同口径），
 * 避免多个 Hub 各自测压时挑到偏高的那一路。
 *
 * <p><b>非阻塞</b>：{@link #update()} 每个传感器只有一次 {@code getVoltage()}，无循环等待。
 */
public class VoltageSensorHardware {

    private final Iterable<VoltageSensor> sensors;

    /** 最近一次 update() 读到的母线电压（V）；无有效读数时为 0 */
    private double rawVoltage;

    /**
     * @param hardwareMap 硬件映射表（读取其 voltageSensor 集合）
     */
    public VoltageSensorHardware(HardwareMap hardwareMap) {
        this(hardwareMap.voltageSensor);
    }

    /**
     * 使用给定的电压传感器集合（供单元测试注入假硬件）
     *
     * @param sensors 电压传感器集合，允许为 null 或空
     */
    public VoltageSensorHardware(Iterable<VoltageSensor> sensors) {
        this.sensors = sensors;
        this.rawVoltage = 0.0;
    }

    /**
     * 读一次母线电压并缓存。
     *
     * @return 本次读数（V）；无传感器或全部读数无效时返回 0，
     *         0 不是合法电压，由上层 {@link VoltageGate} 判为"不足"
     */
    public double update() {
        double minPositive = Double.POSITIVE_INFINITY;
        if (sensors != null) {
            for (VoltageSensor sensor : sensors) {
                if (sensor == null) {
                    continue;
                }
                double voltage = sensor.getVoltage();
                // NaN / 非正读数一律丢弃，不能参与"最小值"比较
                if (Double.isNaN(voltage) || voltage <= 0) {
                    continue;
                }
                if (voltage < minPositive) {
                    minPositive = voltage;
                }
            }
        }
        rawVoltage = (minPositive == Double.POSITIVE_INFINITY) ? 0.0 : minPositive;
        return rawVoltage;
    }

    /** @return 最近一次 {@link #update()} 读到的母线电压（V），不重新访问硬件 */
    public double getRawVoltage() {
        return rawVoltage;
    }
}
