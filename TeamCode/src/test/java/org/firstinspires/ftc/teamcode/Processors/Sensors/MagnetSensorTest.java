package org.firstinspires.ftc.teamcode.Processors.Sensors;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.junit.Before;
import org.junit.Test;

/**
 * MagnetSensor 判定：只有"磁触发 + 预设 y 有效 + 预设与磁铁安装角一致"才算匹配；
 * 检测结果还要经过 confirmFrames 帧去抖。
 */
public class MagnetSensorTest {

    private FakeMagnetHardware hardware;
    private MagnetSensor sensor;

    @Before
    public void setUp() {
        // 静态配置可能被其它用例改过，逐例复位为默认去抖帧数
        MagnetSensor.confirmFrames = 2;
        hardware = new FakeMagnetHardware();
        sensor = new MagnetSensor(hardware);
    }

    /** 连续两帧同向读数后才算稳定结果，返回第二帧的判定 */
    private boolean settled(double presetYaw, double magnetYaw) {
        sensor.update(presetYaw, magnetYaw);
        return sensor.update(presetYaw, magnetYaw);
    }

    @Test
    public void matchesWhenDetectedAndPresetEqualsMagnetYaw() {
        hardware.detected = true;
        assertTrue(settled(0.0, 0.0));
        assertTrue(sensor.isMatched());
    }

    @Test
    public void singleFrameDoesNotFlipDetection() {
        hardware.detected = true;
        assertFalse(sensor.update(0.0, 0.0));   // 去抖：首帧不翻转
        assertTrue(sensor.update(0.0, 0.0));    // 连续两帧才确认
    }

    @Test
    public void releaseNeedsConfirmFrames() {
        hardware.detected = true;
        assertTrue(settled(0.0, 0.0));
        hardware.detected = false;
        assertTrue(sensor.update(0.0, 0.0));    // 单帧丢失：仍保持检测状态
        assertFalse(sensor.update(0.0, 0.0));   // 连续丢失才清除
    }

    @Test
    public void notMatchedWhenMagnetNotDetected() {
        hardware.detected = false;
        assertFalse(settled(0.0, 0.0));
    }

    @Test
    public void notMatchedWhenPresetMissing() {
        hardware.detected = true;
        assertFalse(settled(Double.NaN, 0.0));
    }

    @Test
    public void notMatchedWhenPresetDoesNotMatchMagnetYaw() {
        hardware.detected = true;
        // 预设 30°，磁铁装在 0°：预设不对应本磁铁，不能拿来解 x0
        assertFalse(settled(Math.toRadians(30), 0.0));
    }

    @Test
    public void matchesAcrossPlusMinusPiSeam() {
        hardware.detected = true;
        assertTrue(settled(Math.PI - 0.001, -Math.PI + 0.001));
    }

    private static class FakeMagnetHardware extends MagnetSensorHardware {
        boolean detected;

        FakeMagnetHardware() {
            super((DigitalChannel) null);
        }

        @Override
        public boolean update() {
            return detected;
        }

        @Override
        public boolean isDetected() {
            return detected;
        }
    }
}
