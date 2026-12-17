package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.utility.filter.EMA;

/**
 * 模拟输入端口测试程序。
 *
 * 每帧同时读取 4 个模拟端口（配置名 "0" ~ "3"），对每个端口独立计算 EMA：
 *   raw (V)   本帧原始电压
 *   ema (V)   本帧 EMA 滤波电压
 *   alpha     当前 EMA 平滑系数
 *
 * 调参方式：FTC Dashboard → Config → AnalogTest
 *   alpha         EMA 平滑系数 (0, 1]，越接近 1 响应越快、抗噪越差
 *   resetFilter   置 true 会重置一次全部滤波器状态（仅上升沿生效）
 *
 * 使用前：在 Robot Configuration 中把 4 路模拟传感器分别命名为 "0"、"1"、"2"、"3"。
 *         未配置的端口会在遥测中显示 MISSING，不影响其余端口读取。
 */
@Config
@TeleOp(name = "AnalogTest", group = "Tests")
public class AnalogTest extends LinearOpMode {

    /** 端口数量与各端口在机器人配置中的设备名 */
    private static final int PORT_COUNT = 4;
    private static final String[] PORT_NAMES = {"0", "1", "2", "3"};


    // ================= FTC Dashboard 可调参数 =================

    /** EMA 平滑系数 (0, 1] */
    public static double alpha = 0.8;

    /** 置 true 时重置一次全部滤波器状态 */
    public static boolean resetFilter = false;


    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 逐端口获取设备；未配置的端口留 null，主循环跳过读取
        AnalogInput[] ports = new AnalogInput[PORT_COUNT];
        EMA[] filters = new EMA[PORT_COUNT];
        for (int i = 0; i < PORT_COUNT; i++) {
            ports[i] = hardwareMap.tryGet(AnalogInput.class, PORT_NAMES[i]);
            filters[i] = new EMA(clampAlpha(alpha));
        }

        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Tune alpha/resetFilter in FTC Dashboard > Config");
        telemetry.update();

        waitForStart();

        boolean lastResetFilter = false;

        while (opModeIsActive()) {
            // 上升沿重置滤波器
            if (resetFilter && !lastResetFilter) {
                for (EMA filter : filters) {
                    filter.reset();
                }
            }
            lastResetFilter = resetFilter;

            // Dashboard 参数每帧生效
            double clampedAlpha = clampAlpha(alpha);
            for (EMA filter : filters) {
                filter.setAlpha(clampedAlpha);
            }

            // 采样 → EMA 滤波 → 上报
            for (int i = 0; i < PORT_COUNT; i++) {
                String prefix = "port " + PORT_NAMES[i];
                if (ports[i] == null) {
                    telemetry.addData(prefix, "MISSING (check Robot Configuration)");
                    continue;
                }
                double raw = ports[i].getVoltage();
                double filtered = filters[i].update(raw);
                telemetry.addData(prefix + " raw (V)", "%.3f", raw);
                telemetry.addData(prefix + " ema (V)", "%.3f", filtered);
            }

            telemetry.addData("alpha", "%.3f", clampedAlpha);
            telemetry.update();
        }
    }

    /** 把 alpha 限制到合法区间 (0, 1]，避免 Dashboard 非法值抛异常 */
    private static double clampAlpha(double value) {
        return Math.max(0.01, Math.min(1.0, value));
    }
}
