package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/**
 * 磁标定公式：{@code x0 = 实际 y − 实际 x}，零位 {@code yawZeroTicks} 是它的等价表示。
 */
public class YawControllerCalibrationTest {

    /** 与队伍实测值同号（顺时针使 tick 减小），确保负号不会在公式里被吃掉 */
    private static final double TICK_PER_RAD = -553.9;
    private static final double EPS = 1e-9;

    @Test
    public void zeroTicksEncodesX0Definition() {
        double meanTicks = 1234.0;
        double actualYaw = Math.toRadians(35);
        double zeroTicks = YawController.zeroTicksForYaw(meanTicks, actualYaw, TICK_PER_RAD);
        double x0 = -zeroTicks / TICK_PER_RAD;
        assertEquals(actualYaw - meanTicks / TICK_PER_RAD, x0, EPS);
    }

    @Test
    public void calibratedZeroReproducesMeasuredTicks() {
        // 标定后命令 yaw = 实际 y 时，目标 x 应正好等于标定时的实测 x（零误差）
        double meanTicks = -820.0;
        double actualYaw = -0.4;
        double zeroTicks = YawController.zeroTicksForYaw(meanTicks, actualYaw, TICK_PER_RAD);
        double x0 = -zeroTicks / TICK_PER_RAD;
        assertEquals(meanTicks, YawControl.yawToTicks(actualYaw, x0, TICK_PER_RAD), 1e-6);
    }

    @Test
    public void calibratedZeroMakesActualYawRoundTrip() {
        double meanTicks = 300.0;
        double actualYaw = 0.2;
        double zeroTicks = YawController.zeroTicksForYaw(meanTicks, actualYaw, TICK_PER_RAD);
        double x0 = -zeroTicks / TICK_PER_RAD;
        assertEquals(actualYaw, YawControl.ticksToYaw(meanTicks, x0, TICK_PER_RAD), 1e-9);
    }
}
