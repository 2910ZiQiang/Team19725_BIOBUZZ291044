

package org.firstinspires.ftc.teamcode.OpModes;

import org.firstinspires.ftc.teamcode.utility.LynxBulkCache;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * 铲子（左右两个升降舵机）标定台：分别调节左右舵机，找出「抬起 / 放下」两档位置。
 *
 * <p><b>手柄映射（一操）</b>
 * <ul>
 *   <li>方向键 上 / 下 → 左铲子舵机 {@code shovelServoL} 位置 增 / 减</li>
 *   <li>方向键 右 / 左 → 右铲子舵机 {@code shovelServoR} 位置 增 / 减</li>
 * </ul>
 * 全部采用上升沿触发（{@code dpad*WasPressed()}），每按一次走一步，避免长按粘滞。
 *
 * <p><b>标定方法</b>：分别把左右舵机调到机械上「抬起」与「放下」的两个位置，
 * 读遥测里的 {@code Target L/R}，抄回
 * {@code Sweeper.ShovelUpPosL / ShovelDownPosL / ShovelUpPosR / ShovelDownPosR}。
 * 左右可能镜像（同一位置值对应不同方向），因此两侧独立调节、独立记录。
 *
 * <p><b>整定</b>：在 FTC Dashboard 的 {@code ShovelTest} 分组实时修改
 * positionStep / minPosition / maxPosition / 舵机名（改名称需重新 Init）。
 */
@Config
@TeleOp(name = "ShovelTest", group = "Tests")
public class ShovelTest extends LinearOpMode {

    // ==================== 可调参数（FTC Dashboard 实时生效） ====================

    /** 左铲子舵机在 Robot Configuration 中的名称（改动后需重新 Init） */
    public static String servoNameL = "shovelServoL";
    /** 右铲子舵机在 Robot Configuration 中的名称（改动后需重新 Init） */
    public static String servoNameR = "shovelServoR";

    /** 每次按键的位置增量 [0,1] */
    public static double positionStep = 0.02;
    /** 允许的最小位置（防机械过冲），范围 [0,1] */
    public static double minPosition = 0.0;
    /** 允许的最大位置（防机械过冲），范围 [0,1] */
    public static double maxPosition = 1.0;

    // ==================== 运行时状态 ====================

    private Servo servoL;
    private Servo servoR;
    /** 左铲子当前目标位置（归一化 [0,1]） */
    private double targetL = 0.5;
    /** 右铲子当前目标位置（归一化 [0,1]） */
    private double targetR = 0.5;

    @Override
    public void runOpMode() {
        LynxBulkCache.installAuto(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        servoL = hardwareMap.get(Servo.class, servoNameL);
        servoR = hardwareMap.get(Servo.class, servoNameR);
        // 以舵机当前的指令位置作为初始目标，避免上电即跳变
        targetL = servoL.getPosition();
        targetR = servoR.getPosition();

        telemetry.addData("Servo L / R", "%s / %s", servoNameL, servoNameR);
        telemetry.addLine("Dpad U/D: adjust LEFT servo");
        telemetry.addLine("Dpad L/R: adjust RIGHT servo");
        telemetry.addLine("Params: Dashboard group ShovelTest");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 方向键上升沿步进（左：上/下，右：左/右）
            int stepL = 0;
            if (gamepad1.dpadUpWasPressed()) stepL += 1;
            if (gamepad1.dpadDownWasPressed()) stepL -= 1;
            if (stepL != 0) {
                targetL = clamp(targetL + stepL * positionStep,
                        clamp01(minPosition), clamp01(maxPosition));
            }

            int stepR = 0;
            if (gamepad1.dpadRightWasPressed()) stepR += 1;
            if (gamepad1.dpadLeftWasPressed()) stepR -= 1;
            if (stepR != 0) {
                targetR = clamp(targetR + stepR * positionStep,
                        clamp01(minPosition), clamp01(maxPosition));
            }

            // 每帧下发，保证 Dashboard 改参后即时生效
            servoL.setPosition(targetL);
            servoR.setPosition(targetR);

            setTelemetry();
            telemetry.update();
        }
    }

    // ==================== 遥测 ====================

    private void setTelemetry() {
        telemetry.addData("Target L", "%.3f", targetL);
        telemetry.addData("Servo L", "%.3f", servoL.getPosition());
        telemetry.addData("Target R", "%.3f", targetR);
        telemetry.addData("Servo R", "%.3f", servoR.getPosition());
        telemetry.addData("Range", "%.2f ~ %.2f", minPosition, maxPosition);
        telemetry.addData("Battery (V)", "%.2f", getBatteryVoltage());
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** 把数值限制到 [0, 1] */
    private static double clamp01(double v) {
        return clamp(v, 0.0, 1.0);
    }

    /** 取各 Hub 电压最小值（近似电池电压） */
    private double getBatteryVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            min = Math.min(min, sensor.getVoltage());
        }
        return min;
    }
}
