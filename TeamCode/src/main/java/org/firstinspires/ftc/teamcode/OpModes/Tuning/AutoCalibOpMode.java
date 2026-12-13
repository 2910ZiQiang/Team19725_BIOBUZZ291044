

package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import org.firstinspires.ftc.teamcode.utility.LynxBulkCache;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoEditor.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.AutoEditor.ParsedParams;
import org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server.ProgramStore;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.PoseRecorder;

import java.util.List;

/**
 * CONTRACT §6 的手动标定 OpMode：推着机器人走一圈，记录关键位姿。
 *
 * <p>用法：</p>
 * <ul>
 *   <li>手柄 A：开始 / 暂停采样</li>
 *   <li>手柄 Y：把当前采样导出成 telemetry（同时写一份到 settings 里的
 *       {@code auto_calib.json}，供 AutoEditor 前端 {@code calib.export} 取用）</li>
 *   <li>手柄 B：清空重来</li>
 * </ul>
 *
 * <p>采样 50Hz + RDP 抽稀（阈值 0.75in），见 {@link PoseRecorder}。本类只做「记录 + 导出」，
 * 不碰 {@code ActionRunner} 以外的执行逻辑，也不改写任何已有 OpMode。</p>
 */
@Config
@TeleOp(name = "AutoCalib", group = "Tuning")
public class AutoCalibOpMode extends LinearOpMode {

    /** 标定结果的落盘文件名（settings 目录，不带扩展名 —— ProgramStore 会补 {@code .json}）。 */
    public static final String CALIB_FILE = "auto_calib";

    /** 抽稀阈值（英寸），与 {@link PoseRecorder#DEFAULT_RDP_EPSILON_IN} 保持一致。 */
    public static double RDP_EPSILON_IN = PoseRecorder.DEFAULT_RDP_EPSILON_IN;
    /** 是否把抽稀后的点直接写进主程序（覆盖当前 auto_program.json 的 nodes）。 */
    public static boolean WRITE_TO_PROGRAM = false;

    private TeamColor teamColor = TeamColor.RED;

    private ActionRunner actionRunner;
    private Chassis chassis;
    private PoseRecorder recorder;
    private ElapsedTime runtime;
    private MultipleTelemetry multiTelemetry;

    private boolean aPressed;
    private boolean yPressed;
    private boolean bPressed;
    private String lastExport = "";

    @Override
    public void runOpMode() {
        LynxBulkCache.installAuto(hardwareMap);
        multiTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry = multiTelemetry;

        actionRunner = new ActionRunner();
        // Chassis 内部会调 RobotPosition.RobotPositioninit(...)，不要再单独调一次
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, HypParams.startPoseRed, true);

        recorder = new PoseRecorder(PoseRecorder.DEFAULT_SAMPLE_PERIOD_MS,
                PoseRecorder.DEFAULT_MAX_SAMPLES);
        runtime = new ElapsedTime();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("A", "开始/暂停采样");
        telemetry.addData("Y", "导出到 telemetry + " + CALIB_FILE + ".json");
        telemetry.addData("B", "清空");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            RobotPosition.getInstance().update();
            long nowMs = (long) runtime.milliseconds();

            chassis.update(gamepad1.left_stick_x, -gamepad1.left_stick_y,
                    gamepad1.right_stick_x);
            chassis.telemetry();

            // A：开始 / 暂停
            if (gamepad1.a && !aPressed) {
                boolean recording = recorder.toggle(nowMs);
                telemetry.addData("Log", recording ? "开始采样" : "暂停采样");
            }
            aPressed = gamepad1.a;

            // B：清空
            if (gamepad1.b && !bPressed) {
                recorder.clear();
                lastExport = "";
                telemetry.addData("Log", "已清空");
            }
            bPressed = gamepad1.b;

            // Y：导出
            if (gamepad1.y && !yPressed) {
                lastExport = export(nowMs);
                telemetry.addData("Log", "已导出 " + recorder.simplified(RDP_EPSILON_IN).size() + " 点");
            }
            yPressed = gamepad1.y;

            recorder.sample(nowMs, RobotPosition.getInstance().getPose2d());

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("Recording", recorder.isRecording());
            telemetry.addData("Samples", recorder.size());
            telemetry.addData("Simplified", recorder.simplified(RDP_EPSILON_IN).size());
            telemetry.addData("Elapsed(ms)", recorder.elapsedMs());
            telemetry.addData("x", AutoTelemetryFormat.round1(pose.position.x));
            telemetry.addData("y", AutoTelemetryFormat.round1(pose.position.y));
            telemetry.addData("heading(deg)",
                    AutoTelemetryFormat.round1(Math.toDegrees(pose.heading.toDouble())));
            if (!lastExport.isEmpty()) {
                telemetry.addData("Export", lastExport);
            }
            telemetry.update();
        }

        // 收尾：导出最后一批，保证断电前数据在盘上
        if (recorder.size() > 0) {
            export((long) runtime.milliseconds());
        }
        chassis.stop();
        chassis.update(0, 0, 0);
    }

    /**
     * 导出当前采样：抽稀后写 telemetry 的 poses 列表 + 落盘 {@link #CALIB_FILE}。
     *
     * @return 一行摘要（给 telemetry 用）
     */
    private String export(long nowMs) {
        List<Pose2d> simplified = recorder.simplified(RDP_EPSILON_IN);
        String json = recorder.toJson(true);
        ProgramStore.writeSettingsText(CALIB_FILE, json);

        if (WRITE_TO_PROGRAM) {
            AutoProgram program = ProgramStore.loadMain();
            if (program == null) {
                program = new AutoProgram("calib");
            }
            program.teamColor = teamColor.name();
            program.notes = "由 AutoCalib 于 " + nowMs + "ms 导出的路径点（" + simplified.size() + " 点）";
            ProgramStore.saveMain(program);
        }

        StringBuilder builder = new StringBuilder(simplified.size() * 16 + 8);
        builder.append('[');
        for (int i = 0; i < simplified.size(); i++) {
            Pose2d pose = simplified.get(i);
            if (i > 0) {
                builder.append(',');
            }
            builder.append('{')
                    .append("x:").append(AutoTelemetryFormat.round1(pose.position.x))
                    .append(",y:").append(AutoTelemetryFormat.round1(pose.position.y))
                    .append(",h:").append(AutoTelemetryFormat.round1(
                            Math.toDegrees(pose.heading.toDouble())))
                    .append('}');
        }
        builder.append(']');
        return builder.toString();
    }

    /**
     * 极小的格式化工具。
     *
     * <p>刻意不复用 {@code utility.AutoTelemetryPublisher.round1}：那个类属于 AutoEditor 的遥测
     * 出口，本 OpMode 只需要拼个显示串，避免两处耦合。</p>
     */
    static final class AutoTelemetryFormat {
        private AutoTelemetryFormat() {
        }

        static String round1(double value) {
            if (Double.isNaN(value) || Double.isInfinite(value)) {
                return "0.0";
            }
            long scaled = Math.round(value * 10.0d);
            StringBuilder builder = new StringBuilder();
            if (scaled < 0) {
                builder.append('-');
                scaled = -scaled;
            }
            builder.append(scaled / 10L).append('.').append(scaled % 10L);
            return builder.toString();
        }
    }

    /** 队色名（供 telemetry 展示）。 */
    String teamColorName() {
        return ParsedParams.parseTeamColor(teamColor.name(), "RED") == TeamColor.BLUE
                ? "BLUE" : "RED";
    }
}
