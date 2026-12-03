package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 磁传感器（硬件层）：把 Hub 数字口的电平透传成"是否检测到磁"的布尔量。
 *
 * <p>本类<b>只做硬件访问</b>：采样电平、按 {@link #detectedOnState} 判极性、缓存结果。
 * "检测到磁意味着炮台在哪个角度""要不要标定"属于程序层，见 {@link MagnetSensor}。
 *
 * <p><b>接线</b>：磁传感器配置为 Digital Device，设备名与调用方传入的名称一致（炮台用 "magnet"）。
 * 上电默认 {@link DigitalChannel.Mode#INPUT}。
 *
 * <p><b>极性标定</b>：先在"有磁 / 无磁"两种状态观察遥测原始电平，把 {@link #detectedOnState}
 * 设成"有磁"时读到的电平（高有效 = true，低有效 = false）。
 */
@Config
public class MagnetSensorHardware {

    /** 检测到磁时对应的原始电平：true = 高电平有效，false = 低电平有效 */
    public static boolean detectedOnState = true;

    private final DigitalChannel channel;

    /** 最近一次 update() 采到的原始电平（true = 高电平） */
    private boolean rawState;
    /** 最近一次 update() 的检测判定结果 */
    private boolean detected;

    /**
     * @param hardwareMap 硬件映射
     * @param deviceName  数字口在机器人配置中的设备名
     */
    public MagnetSensorHardware(HardwareMap hardwareMap, String deviceName) {
        this(hardwareMap.get(DigitalChannel.class, deviceName));
    }

    /**
     * @param channel 已获取的数字口；为 null 时恒不检测（单元测试 / 无传感器降级用）
     */
    public MagnetSensorHardware(DigitalChannel channel) {
        this.channel = channel;
        if (channel != null) {
            channel.setMode(DigitalChannel.Mode.INPUT);
        }
    }

    /**
     * 每帧调用一次：采样一次数字电平并更新检测判定。
     *
     * @return 本帧是否检测到磁（原始电平等于 {@link #detectedOnState}）
     */
    public boolean update() {
        if (channel == null) {
            detected = false;
            return false;
        }
        rawState = channel.getState();
        detected = (rawState == detectedOnState);
        return detected;
    }

    /** @return 最近一次 update() 的检测结果 */
    public boolean isDetected() {
        return detected;
    }

    /** @return 最近一次 update() 采到的原始电平（true = 高电平） */
    public boolean getRawState() {
        return rawState;
    }
}
