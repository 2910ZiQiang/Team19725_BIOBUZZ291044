package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/**
 * YawControl 的 y ↔ x 换算：x0 是上电时未知的初始角，目标 x = y − x0，实际 y = x + x0。
 */
public class YawControlMappingTest {

    private static final double TICK_PER_RAD = 1000.0;
    private static final double EPS = 1e-6;

    @Test
    public void yawToTicksSubtractsInitialOffset() {
        // x0 = 0.4 rad：目标 y = 0.4 时目标 x 应为 0（编码器读数对应上电位置）
        assertEquals(0.0, YawControl.yawToTicks(0.4, 0.4, TICK_PER_RAD), EPS);
        assertEquals(1000.0, YawControl.yawToTicks(1.4, 0.4, TICK_PER_RAD), EPS);
    }

    @Test
    public void yawToTicksRoundTripsTicksToYaw() {
        double x0 = -0.25;
        double yaw = 0.8;
        double ticks = YawControl.yawToTicks(yaw, x0, TICK_PER_RAD);
        assertEquals(yaw, YawControl.ticksToYaw(ticks, x0, TICK_PER_RAD), EPS);
    }

    @Test
    public void ticksToYawReturnsZeroWhenUncalibrated() {
        assertEquals(0.0, YawControl.ticksToYaw(1234, 0.1, 0.0), EPS);
    }
}
