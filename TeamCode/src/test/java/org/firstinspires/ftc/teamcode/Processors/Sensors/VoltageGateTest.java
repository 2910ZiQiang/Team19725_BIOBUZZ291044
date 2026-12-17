package org.firstinspires.ftc.teamcode.Processors.Sensors;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * VoltageGate 验证：有效性 fail-safe、阈值比较、非对称去抖（不足立即、恢复需 N 帧）。
 */
public class VoltageGateTest {

    private VoltageSensor sensor;
    private VoltageGate gate;

    @Before
    public void setUp() {
        VoltageGate.MinVoltage = 11.5;
        VoltageGate.DebounceFrames = 3;
        sensor = mock(VoltageSensor.class);
        gate = new VoltageGate(new VoltageSensorHardware(Collections.singletonList(sensor)));
    }

    @After
    public void tearDown() {
        // 静态参数是全类共享的，测完还原，避免影响其他测试类
        VoltageGate.MinVoltage = 11.5;
        VoltageGate.DebounceFrames = 3;
    }

    private boolean frame(double voltage) {
        when(sensor.getVoltage()).thenReturn(voltage);
        return gate.update();
    }

    @Test
    public void notEnoughBeforeFirstUpdate() {
        assertFalse(gate.isVoltageEnough());
    }

    @Test
    public void recoversOnlyAfterDebounceFrames() {
        assertFalse(frame(12.0));   // 第 1 帧：累计中
        assertFalse(frame(12.0));   // 第 2 帧：累计中
        assertTrue(frame(12.0));    // 第 3 帧：达到 N 帧，放行
        assertTrue(gate.isVoltageEnough());
    }

    @Test
    public void lowVoltageTakesEffectImmediately() {
        frame(12.0);
        frame(12.0);
        assertTrue(frame(12.0));

        // 掉到阈值以下：立即收紧，不需要等 N 帧
        assertFalse(frame(11.4));
        assertFalse(gate.isVoltageEnough());
    }

    @Test
    public void invalidReadingTreatedAsInsufficient() {
        frame(12.0);
        frame(12.0);
        assertTrue(frame(12.0));

        assertFalse(frame(Double.NaN));
        assertFalse(gate.isVoltageEnough());
    }

    @Test
    public void zeroReadingTreatedAsInsufficient() {
        assertFalse(frame(0.0));
        assertFalse(gate.isVoltageEnough());
    }

    @Test
    public void noSensorAlwaysInsufficient() {
        VoltageGate noSensorGate = new VoltageGate(
                new VoltageSensorHardware(Collections.<VoltageSensor>emptyList()));
        for (int i = 0; i < 10; i++) {
            assertFalse(noSensorGate.update());
        }
        assertFalse(noSensorGate.isVoltageEnough());
    }

    @Test
    public void thresholdBoundaryCountsAsEnough() {
        frame(11.5);
        frame(11.5);
        assertTrue(frame(11.5));
    }

    @Test
    public void hardwarePicksLowestPositiveVoltage() {
        VoltageSensor high = mock(VoltageSensor.class);
        VoltageSensor low = mock(VoltageSensor.class);
        VoltageSensor invalid = mock(VoltageSensor.class);
        when(high.getVoltage()).thenReturn(12.1);
        when(low.getVoltage()).thenReturn(11.9);
        when(invalid.getVoltage()).thenReturn(0.0);

        List<VoltageSensor> sensors = Arrays.asList(high, invalid, low);
        VoltageSensorHardware hardware = new VoltageSensorHardware(sensors);
        assertEquals(11.9, hardware.update(), 1e-9);
        assertEquals(11.9, hardware.getRawVoltage(), 1e-9);
    }
}
