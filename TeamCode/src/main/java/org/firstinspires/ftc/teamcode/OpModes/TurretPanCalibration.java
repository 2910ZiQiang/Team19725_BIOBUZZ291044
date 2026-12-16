package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.Processors.Sensors.AnalogEncoder;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 炮台平转标定测试（双舵机 + 双绝对编码器，不实例化完整 Turret）。
 *
 * <p><b>Dashboard 参数</b>：{@link #bigTestPos} / {@link #smallTestPos}（0..1，每帧写入对应舵机）。
 * 手柄一操左/右摇杆 X 可微调并回写这两个静态字段。
 *
 * <p><b>标定步骤</b>：
 * <ol>
 *   <li>小幅摆动找到 yaw = 0 的舵机位置 → 填对应 {@code bigServoZeroPos / smallServoZeroPos}，
 *       读该处编码器角 → 填 {@code bigEncoderZeroRad / smallEncoderZeroRad}；</li>
 *   <li>给一侧舵机一个已知位置增量（如 0.25），读编码器角度变化，求 {@code servoRadPerPos}
 *       （实际转角 ÷ 位置增量）与 {@code encoderRadPerYaw}（编码器转角 ÷ 实际转角），
 *       方向不对则取负 {@code servoRadPerPos} 或改 {@code encoderDir}；</li>
 *   <li>设定 {@code servoMinPos / MaxPos} 为机械安全区间，Dashboard 改参实时核对遥测角度。</li>
 * </ol>
 */
@Config
@TeleOp(name = "TurretPanCalibration", group = "Tests")
public class TurretPanCalibration extends LinearOpMode {

    /** 大炮台测试舵机位置 [0, 1] */
    public static double bigTestPos = 0.5;
    /** 小炮台测试舵机位置 [0, 1] */
    public static double smallTestPos = 0.5;
    /** 摇杆微调速率（位置/秒） */
    public static double stickPosRate = 0.3;

    private static final class SideCal {
        final String label;
        final boolean big;
        final Servo servo;
        final AnalogEncoder encoder;

        SideCal(HardwareMap hardwareMap, boolean big) {
            this.big = big;
            this.label = big ? "Big" : "Small";
            this.servo = hardwareMap.get(Servo.class,
                    big ? YawController.SERVO_BIG : YawController.SERVO_SMALL);
            this.encoder = new AnalogEncoder(hardwareMap,
                    big ? YawController.ENCODER_BIG : YawController.ENCODER_SMALL,
                    big ? YawController.bigEncVoltMin : YawController.smallEncVoltMin,
                    big ? YawController.bigEncVoltMax : YawController.smallEncVoltMax,
                    YawController.encoderAlpha);
        }

        double zeroPos() {
            return big ? YawController.bigServoZeroPos : YawController.smallServoZeroPos;
        }

        double radPerPos() {
            return big ? YawController.bigServoRadPerPos : YawController.smallServoRadPerPos;
        }

        double encoderToYaw(double encAngle) {
            double zero = big ? YawController.bigEncoderZeroRad : YawController.smallEncoderZeroRad;
            double ratio = big ? YawController.bigEncoderRadPerYaw : YawController.smallEncoderRadPerYaw;
            double dir = big ? YawController.bigEncoderDir : YawController.smallEncoderDir;
            if (Math.abs(ratio) < 1e-9) {
                ratio = 1.0;
            }
            return Vector2D.normalizeAngle(dir * (encAngle - zero) / ratio);
        }
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        SideCal big = new SideCal(hardwareMap, true);
        SideCal small = new SideCal(hardwareMap, false);

        telemetry.addLine("GP1 Lstick X: adjust bigTestPos | Rstick X: adjust smallTestPos");
        telemetry.addLine("Edit YawController @Config params in Dashboard, then read yaw below");
        telemetry.update();

        waitForStart();

        double lastTime = getRuntime();
        while (opModeIsActive()) {
            double now = getRuntime();
            double dt = now - lastTime;
            lastTime = now;
            if (dt <= 0 || dt > 0.5) {
                dt = 0.02;
            }

            // 摇杆微调并回写 Dashboard 静态字段
            bigTestPos = clamp01(bigTestPos + gamepad1.left_stick_x * stickPosRate * dt);
            smallTestPos = clamp01(smallTestPos + gamepad1.right_stick_x * stickPosRate * dt);

            big.servo.setPosition(clamp01(bigTestPos));
            small.servo.setPosition(clamp01(smallTestPos));

            big.encoder.setAlpha(YawController.encoderAlpha);
            small.encoder.setAlpha(YawController.encoderAlpha);
            double bigEncAngle = big.encoder.update();
            double smallEncAngle = small.encoder.update();

            double bigExpectedYaw = (bigTestPos - big.zeroPos()) * big.radPerPos();
            double smallExpectedYaw = (smallTestPos - small.zeroPos()) * small.radPerPos();

            telemetry.addLine("--- Big ---");
            telemetry.addData("Big servo pos", "%.4f", big.servo.getPosition());
            telemetry.addData("Big encoder voltage (V)", "%.3f", big.encoder.getVoltage());
            telemetry.addData("Big encoder angle (deg)", "%.1f", Math.toDegrees(bigEncAngle));
            telemetry.addData("Big measured yaw (deg)", "%.1f",
                    Math.toDegrees(big.encoderToYaw(bigEncAngle)));
            telemetry.addData("Big expected yaw (deg)", "%.1f", Math.toDegrees(bigExpectedYaw));

            telemetry.addLine("--- Small ---");
            telemetry.addData("Small servo pos", "%.4f", small.servo.getPosition());
            telemetry.addData("Small encoder voltage (V)", "%.3f", small.encoder.getVoltage());
            telemetry.addData("Small encoder angle (deg)", "%.1f", Math.toDegrees(smallEncAngle));
            telemetry.addData("Small measured yaw (deg)", "%.1f",
                    Math.toDegrees(small.encoderToYaw(smallEncAngle)));
            telemetry.addData("Small expected yaw (deg)", "%.1f", Math.toDegrees(smallExpectedYaw));
            telemetry.update();
        }
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
