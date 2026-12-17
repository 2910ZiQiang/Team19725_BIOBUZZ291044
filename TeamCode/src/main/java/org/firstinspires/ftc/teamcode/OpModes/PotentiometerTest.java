package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Processors.Sensors.Potentiometer;

/**
 * Potentiometer 电位器测试 / 标定程序。
 *
 * 每帧调用 update() 采样，实时显示：
 *   Voltage (V)              本帧原始电压
 *   Encoder angle (rad/deg)  按 Dashboard 标定值映射并 EMA 滤波后的角度 [0, 2π)
 *   Raw angle (rad)          未滤波角度
 *   Min / Max voltage (V)    本次运行自动记录到的电压极小 / 极大值（标定用）
 *   Range (V)                记录到的电压跨度
 *   Range angle (rad)        用"记录到的 min/max"临时映射出的角度（验证标定是否可用）
 *
 * 标定步骤：
 *   1. 把阀体/关节缓慢转满一圈（0° → 360°），观察 Min / Max voltage 收敛稳定；
 *   2. 把 Min / Max 填入 Dashboard → Config → PotentiometerTest 的
 *      voltageAtZero / voltageAtFull（方向反了就把两值对调）；
 *   3. 再用 Range angle 对照机械零点核对：0 rad 应为 0°，2π 前应接近 360°。
 *
 * 调参方式：FTC Dashboard → Config → PotentiometerTest
 *   voltageAtZero  0 rad 对应的电压（V）
 *   voltageAtFull  2π rad 对应的电压（V）
 *   alpha          EMA 平滑系数 (0, 1]，越接近 1 响应越快、抗噪越差
 *   resetCalibration  置 true 会清空一次 min/max 记录并重置滤波器（仅上升沿生效）
 */
@Config
@TeleOp(name = "PotentiometerTest", group = "Tests")
public class PotentiometerTest extends LinearOpMode {

    /** 电位器模拟口在机器人配置中的设备名（硬件参数，改动需重新 init） */
    private static final String DEVICE_NAME = "encoder";


    // ================= FTC Dashboard 可调参数 =================

    /** 0 rad 对应的电压（V），标定后填入 */
    public static double voltageAtZero = 0.0;

    /** 2π rad 对应的电压（V），标定后填入 */
    public static double voltageAtFull = 3.3;

    /** EMA 平滑系数 (0, 1] */
    public static double alpha = 0.8;

    /** 置 true 时清空一次 min/max 记录（仅上升沿生效） */
    public static boolean resetCalibration = false;


    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Potentiometer potentiometer = new Potentiometer(hardwareMap, DEVICE_NAME,
                voltageAtZero, voltageAtFull, clampAlpha(alpha));

        telemetry.addData("Device", DEVICE_NAME);
        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Rotate the potentiometer a full turn to record Min/Max voltage");
        telemetry.addLine("Tune voltageAtZero/voltageAtFull/alpha in FTC Dashboard > Config");
        telemetry.update();

        waitForStart();

        // 记录到的电压极值（标定用）；无有效读数时保持 ±∞，遥测显示 "--"
        double minVoltage = Double.POSITIVE_INFINITY;
        double maxVoltage = Double.NEGATIVE_INFINITY;
        boolean lastResetCalibration = false;

        while (opModeIsActive()) {
            // 上升沿：清空极值记录并重置滤波器
            if (resetCalibration && !lastResetCalibration) {
                minVoltage = Double.POSITIVE_INFINITY;
                maxVoltage = Double.NEGATIVE_INFINITY;
                potentiometer.reset();
            }
            lastResetCalibration = resetCalibration;

            // Dashboard 参数先应用，再采样（标定区间非法时跳过本帧，避免抛异常）
            if (Math.abs(voltageAtFull - voltageAtZero) >= 1e-3) {
                potentiometer.setCalibration(voltageAtZero, voltageAtFull);
            }
            potentiometer.setAlpha(clampAlpha(alpha));

            // 采样 + 环绕展开 + EMA（必须每帧调用）
            potentiometer.update();
            double voltage = potentiometer.getVoltage();

            minVoltage = Math.min(minVoltage, voltage);
            maxVoltage = Math.max(maxVoltage, voltage);

            // ---- 遥测 ----
            telemetry.addData("Voltage (V)", "%.4f", voltage);
            telemetry.addData("Encoder angle (rad)", "%.4f", potentiometer.getAngle());
            telemetry.addData("Encoder angle (deg)", "%.1f", Math.toDegrees(potentiometer.getAngle()));
            telemetry.addData("Raw angle (rad)", "%.4f", potentiometer.getRawAngle());

            addRangeTelemetry(minVoltage, maxVoltage, voltage);

            telemetry.addData("Calibration", "zero=%.4f V  full=%.4f V", voltageAtZero, voltageAtFull);
            telemetry.addData("Alpha", "%.3f", potentiometer.getAlpha());
            telemetry.update();
        }
    }

    /** 上报 min/max 记录，以及用记录值临时映射出的角度（验证标定） */
    private void addRangeTelemetry(double minVoltage, double maxVoltage, double voltage) {
        boolean hasRange = !Double.isInfinite(minVoltage) && !Double.isInfinite(maxVoltage);
        telemetry.addData("Min voltage (V)", hasRange ? String.format("%.4f", minVoltage) : "--");
        telemetry.addData("Max voltage (V)", hasRange ? String.format("%.4f", maxVoltage) : "--");

        double span = maxVoltage - minVoltage;
        if (!hasRange || span < 1e-3) {
            telemetry.addData("Range (V)", "--");
            telemetry.addData("Range angle (rad)", "--");
            return;
        }
        telemetry.addData("Range (V)", "%.4f", span);
        telemetry.addData("Range angle (rad)", "%.4f", wrapPositive(2 * Math.PI * (voltage - minVoltage) / span));
    }

    /** 把 alpha 限制到合法区间 (0, 1]，避免 Dashboard 非法值抛异常 */
    private static double clampAlpha(double value) {
        return Math.max(0.01, Math.min(1.0, value));
    }

    /** 把任意角度取模到 [0, 2π) */
    private static double wrapPositive(double angle) {
        double wrapped = angle % (2 * Math.PI);
        if (wrapped < 0) {
            wrapped += 2 * Math.PI;
        }
        return wrapped;
    }
}
