package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 电压闸门（程序层）：把硬件层的母线电压"验证"成"电压是否足够"的布尔结论，
 * 供 {@code Chassis} 决定是否解除底盘功率限制。
 *
 * <p><b>层级位置</b>：{@code Chassis} → 本类 → {@link VoltageSensorHardware}。
 * 本类不直接访问 {@code VoltageSensor}，也不被其他对象跨层调用；
 * 每帧只由 {@code Chassis.update()} 调用一次 {@link #update()}，
 * 采样因此只发生一次，{@link #isVoltageEnough()} 只读缓存。
 *
 * <p><b>验证规则（三层）</b>
 * <ol>
 *   <li><b>有效性</b>：NaN / ≤0 / 无传感器 → 立即判"不足"。保护功能本身坏了时
 *       必须朝保守方向失效（限速），不能朝激进方向（全功率）；</li>
 *   <li><b>阈值</b>：{@code voltage >= MinVoltage} 视为本帧足够；</li>
 *   <li><b>非对称去抖</b>：<b>不足立即生效</b>（低压保护要快）；
 *       <b>恢复需连续 {@code DebounceFrames} 帧足够</b>（电压在阈值边缘抖动时不会反复解除/收紧）。</li>
 * </ol>
 */
@Config
public class VoltageGate {

    /** 电压足够的阈值 (V)，Dashboard 可调；低于它即判不足 */
    public static double MinVoltage = 11.5;

    /** 恢复"足够"所需连续帧数；50 Hz 下 3 帧约 60 ms，Dashboard 可调 */
    public static int DebounceFrames = 3;

    private final VoltageSensorHardware hardware;

    /** 最近一次 update() 的结论（初始为不足，未采样前不解除限制） */
    private boolean voltageEnough;

    /** 连续"读数足够"的帧数，用于恢复方向的去抖 */
    private int consecutiveEnoughFrames;

    /** 最近一次 update() 读到的母线电压 (V)，仅供遥测，不重新采样 */
    private double voltage;

    /**
     * @param hardwareMap 硬件映射表
     */
    public VoltageGate(HardwareMap hardwareMap) {
        this(new VoltageSensorHardware(hardwareMap));
    }

    /**
     * 使用已创建的硬件层对象（供单元测试注入假硬件）
     *
     * @param hardware 硬件层对象（本类内部负责调用其 update()）
     */
    public VoltageGate(VoltageSensorHardware hardware) {
        this.hardware = hardware;
        this.voltageEnough = false;
        this.consecutiveEnoughFrames = 0;
        this.voltage = 0.0;
    }

    /**
     * 每帧调用一次：读硬件层电压 → 有效性 → 阈值 → 去抖 → 更新结论。
     *
     * @return 本帧电压是否足够（true 才允许解除功率限制）
     */
    public boolean update() {
        voltage = hardware.update();

        // 无效读数：立即判不足，不走去抖（fail-safe 要快，不能等 N 帧才收紧）
        if (Double.isNaN(voltage) || voltage <= 0) {
            voltageEnough = false;
            consecutiveEnoughFrames = 0;
            return false;
        }

        // 低于阈值：立即收紧，同样不走去抖
        if (voltage < MinVoltage) {
            voltageEnough = false;
            consecutiveEnoughFrames = 0;
            return false;
        }

        // 读数足够：已解除则保持；未解除则累计连续帧数，达到 N 帧才放行
        if (voltageEnough) {
            consecutiveEnoughFrames = 0;
            return true;
        }
        consecutiveEnoughFrames++;
        int requiredFrames = Math.max(1, DebounceFrames);
        if (consecutiveEnoughFrames >= requiredFrames) {
            voltageEnough = true;
            consecutiveEnoughFrames = 0;
        }
        return voltageEnough;
    }

    /** @return 最近一次 {@link #update()} 的结论，不重新访问硬件 */
    public boolean isVoltageEnough() {
        return voltageEnough;
    }

    /** @return 最近一次 {@link #update()} 读到的母线电压 (V)，供遥测 */
    public double getVoltage() {
        return voltage;
    }
}
