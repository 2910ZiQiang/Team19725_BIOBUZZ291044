package org.firstinspires.ftc.teamcode.Controllers.Chassis;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * 底盘功率限制的纯逻辑：解除条件是"与"关系，受限系数钳位到 [0,1]。
 * 不构造 Chassis（需要硬件），只测可独立验证的判定函数。
 */
public class ChassisPowerLimitTest {

    private double originalScale;

    @Before
    public void setUp() {
        originalScale = Chassis.LimitedPowerScale;
    }

    @After
    public void tearDown() {
        Chassis.LimitedPowerScale = originalScale;
    }

    @Test
    public void boostRequiresBothConditions() {
        assertTrue(Chassis.isBoostAllowed(true, true));
        assertFalse(Chassis.isBoostAllowed(true, false));   // 按住但电压不足
        assertFalse(Chassis.isBoostAllowed(false, true));   // 电压够但没按
        assertFalse(Chassis.isBoostAllowed(false, false));
    }

    @Test
    public void limitedScalePassesThroughNormalValue() {
        Chassis.LimitedPowerScale = 0.4;
        assertEquals(0.4, Chassis.limitedScale(), 1e-9);
    }

    @Test
    public void limitedScaleClampsAboveOne() {
        Chassis.LimitedPowerScale = 1.5;
        assertEquals(1.0, Chassis.limitedScale(), 1e-9);
    }

    @Test
    public void limitedScaleClampsNegative() {
        Chassis.LimitedPowerScale = -0.2;
        assertEquals(0.0, Chassis.limitedScale(), 1e-9);
    }

    @Test
    public void limitedScaleFallsBackOnNaN() {
        Chassis.LimitedPowerScale = Double.NaN;
        // NaN 不能流进 motor.setPower，退回默认系数
        assertEquals(0.4, Chassis.limitedScale(), 1e-9);
    }
}
