package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Processors.Sensors.MagnetSensorHardware;

/**
 * 磁传感器测试程序（数字接口）。
 *
 * 每帧读取一次磁传感器，实时返回是否检测到磁：
 *   Detected   1 = 检测到磁，0 = 未检测到
 *   Raw        原始数字电平（1 = 高电平，0 = 低电平）
 *   Polarity   检测到磁时对应的原始电平（MagnetSensorHardware.detectedOnState，Dashboard 可调）
 *
 * 使用前：在 Robot Configuration 中把磁传感器配置为 Digital Device，
 *        设备名与 DEVICE_NAME 保持一致（默认 "magnet"）。
 *
 * 校准：先在"有磁 / 无磁"两种状态下观察 Raw，再把 detectedOnState
 *      设为"有磁"时读到的电平（高有效 = true，低有效 = false）。
 *
 * <p><b>极性只有一份配置</b>：本程序直接读写
 * {@link MagnetSensorHardware#detectedOnState}，与比赛程序使用的磁传感器硬件层
 * 是同一个静态字段，标定完不需要再抄一遍。
 */
@Config
@TeleOp(name = "MagneticSensorTest", group = "Tests")
public class MagneticSensorTest extends LinearOpMode {

    /** 磁传感器在 Robot Configuration 中的设备名（改动后需重新 Init） */
    private static final String DEVICE_NAME = "magnet";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 与比赛程序共用同一个硬件层，保证极性配置与采样方式一致
        MagnetSensorHardware magnet = new MagnetSensorHardware(hardwareMap, DEVICE_NAME);

        telemetry.addData("Device", DEVICE_NAME);
        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Calibrate MagnetSensorHardware.detectedOnState in FTC Dashboard > Config");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // update() 内采样一次：原始电平 + 按极性判定
            magnet.update();

            telemetry.addData("Detected", magnet.isDetected() ? 1 : 0);
            telemetry.addData("Raw", magnet.getRawState() ? 1 : 0);
            telemetry.addData("Polarity (detectedOnState)",
                    MagnetSensorHardware.detectedOnState ? 1 : 0);
            telemetry.update();
        }
    }
}
