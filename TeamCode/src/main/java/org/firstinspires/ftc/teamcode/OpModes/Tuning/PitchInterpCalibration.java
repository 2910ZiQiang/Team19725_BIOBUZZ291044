package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Turret.Shooter;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 仰角插值标定测试：只标定 M3（大球）/ M6（小球）的 α ↔ 俯仰舵机位置标定点表。
 *
 * <p>两路俯仰舵机分别摆到 Dashboard 的 {@link #testPosBig} / {@link #testPosSmall}，
 * 用量角器实测物理仰角后填入 {@link #measuredAlphaBigDeg} / {@link #measuredAlphaSmallDeg}，
 * 按键把 `(pos, α)` 写入对应球的 {@link Shooter.PitchInterpModel}。两球的表<b>完全分开</b>。
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>A（按下）→ 记录大球点 (testPosBig, measuredAlphaBigDeg) 到 M3</li>
 *   <li>B（按下）→ 记录小球点 (testPosSmall, measuredAlphaSmallDeg) 到 M6</li>
 *   <li>X（按下）→ 撤销大球最后一点</li>
 *   <li>Y（按下）→ 撤销小球最后一点</li>
 * </ul>
 *
 * <p><b>Dashboard</b>：{@link #testPosBig}/{@link #testPosSmall} 实时生效；
 * 记录后立即写入静态 {@code Shooter.BIG_PARAMS / SMALL_PARAMS} 的模型，aimcalib 与自瞄
 * 可立即使用；但程序不做持久化，<b>重启后恢复静态块的值</b>，请把遥测打印的数组字面量
 * 抄回 {@code Shooter} 静态块。
 *
 * <p>安全：全程飞轮转速 0、扳机不释放，只动俯仰舵机。
 */
@Config
@TeleOp(name = "PitchInterpCalibration", group = "Tuning")
public class PitchInterpCalibration extends LinearOpMode {

    /** 大球俯仰舵机目标位置（0~1），实时生效 */
    public static double testPosBig = 0.5;
    /** 小球俯仰舵机目标位置（0~1），实时生效 */
    public static double testPosSmall = 0.25;
    /** 大球当前实测物理仰角 (deg)，按 A 时写入 M3 */
    public static double measuredAlphaBigDeg = 60.0;
    /** 小球当前实测物理仰角 (deg)，按 B 时写入 M6 */
    public static double measuredAlphaSmallDeg = 60.0;

    /** 主循环周期（毫秒）：与 aimcalib 一致，降低 USB/总线压力 */
    private static final int LOOP_PERIOD_MS = 20;

    private Turret turretBig;
    private Turret turretSmall;

    /** 标定点（与舵机位置一一对应，记录时保持 pos 升序） */
    private final List<Double> bigPos = new ArrayList<>();
    private final List<Double> bigDeg = new ArrayList<>();
    private final List<Double> smallPos = new ArrayList<>();
    private final List<Double> smallDeg = new ArrayList<>();

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        turretBig.stop();
        turretSmall.stop();

        telemetry.addLine("PitchInterpCalibration: 标定 alpha <-> pitchPos（大球 M3 / 小球 M6）");
        telemetry.addLine("Dashboard: testPosBig/testPosSmall 摆舵机，measuredAlpha*Deg 填量角器读数");
        telemetry.addLine("A: 记录大球 | B: 记录小球 | X: 撤销大球 | Y: 撤销小球");
        telemetry.addLine("写入仅本次运行有效，重启后请把遥测数组抄回 Shooter 静态块");
        telemetry.update();

        waitForStart();

        // 以静态块中已有点表作为本次编辑起点
        loadFromModel(Shooter.BIG_PARAMS.pitchInterp, bigPos, bigDeg);
        loadFromModel(Shooter.SMALL_PARAMS.pitchInterp, smallPos, smallDeg);

        while (opModeIsActive()) {
            double posBig = clampPitch(Shooter.BIG_PARAMS, testPosBig);
            double posSmall = clampPitch(Shooter.SMALL_PARAMS, testPosSmall);
            turretBig.update(0.0, posBig, 0, false);
            turretSmall.update(0.0, posSmall, 0, false);

            if (gamepad1.a && !lastA) {
                record(bigPos, bigDeg, posBig, measuredAlphaBigDeg,
                        Shooter.BIG_PARAMS.pitchInterp);
            }
            if (gamepad1.b && !lastB) {
                record(smallPos, smallDeg, posSmall, measuredAlphaSmallDeg,
                        Shooter.SMALL_PARAMS.pitchInterp);
            }
            if (gamepad1.x && !lastX) {
                undo(bigPos, bigDeg, Shooter.BIG_PARAMS.pitchInterp);
            }
            if (gamepad1.y && !lastY) {
                undo(smallPos, smallDeg, Shooter.SMALL_PARAMS.pitchInterp);
            }
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastX = gamepad1.x;
            lastY = gamepad1.y;

            emitShooter("Big", Shooter.BIG_PARAMS, posBig, bigPos, bigDeg);
            emitShooter("Small", Shooter.SMALL_PARAMS, posSmall, smallPos, smallDeg);
            telemetry.update();

            sleep(LOOP_PERIOD_MS);
        }

        turretBig.stop();
        turretSmall.stop();
    }

    /** 记录一个标定点：按 pos 升序插入，同 pos（1e-4）覆盖；随后整表写入模型 */
    private static void record(List<Double> positions, List<Double> degrees,
                               double pos, double alphaDeg, Shooter.PitchInterpModel model) {
        if (!Double.isFinite(pos) || !Double.isFinite(alphaDeg)) {
            return;
        }
        int index = 0;
        while (index < positions.size() && positions.get(index) < pos - 1e-4) {
            index++;
        }
        if (index < positions.size() && Math.abs(positions.get(index) - pos) <= 1e-4) {
            degrees.set(index, alphaDeg);       // 同位置覆盖
        } else {
            positions.add(index, pos);
            degrees.add(index, alphaDeg);
        }
        applyToModel(positions, degrees, model);
    }

    private static void undo(List<Double> positions, List<Double> degrees,
                             Shooter.PitchInterpModel model) {
        if (positions.isEmpty()) {
            return;
        }
        positions.remove(positions.size() - 1);
        degrees.remove(degrees.size() - 1);
        applyToModel(positions, degrees, model);
    }

    private static void applyToModel(List<Double> positions, List<Double> degrees,
                                     Shooter.PitchInterpModel model) {
        double[] pos = new double[positions.size()];
        double[] deg = new double[degrees.size()];
        for (int i = 0; i < pos.length; i++) {
            pos[i] = positions.get(i);
            deg[i] = degrees.get(i);
        }
        model.setPitchPoints(pos, deg);
    }

    private static void loadFromModel(Shooter.PitchInterpModel model,
                                      List<Double> positions, List<Double> degrees) {
        double[] pos = model.pitchPosPoints;
        double[] deg = model.pitchDegPoints;
        if (pos == null || deg == null || pos.length != deg.length) {
            return;
        }
        positions.clear();
        degrees.clear();
        for (int i = 0; i < pos.length; i++) {
            if (Double.isFinite(pos[i]) && Double.isFinite(deg[i])) {
                positions.add(pos[i]);
                degrees.add(deg[i]);
            }
        }
    }

    private void emitShooter(String tag, Shooter.Params params, double pos,
                             List<Double> positions, List<Double> degrees) {
        Shooter.PitchInterpModel model = params.pitchInterp;
        double alpha = model.alphaDegForPos(pos);
        telemetry.addData(tag + " testPos / modelValid",
                String.format(Locale.US, "%.3f / %s", pos, model.isValid() ? "YES" : "NO"));
        telemetry.addData(tag + " alpha(deg) @ pos",
                Double.isFinite(alpha) ? String.format(Locale.US, "%.1f", alpha) : "n/a");
        telemetry.addData(tag + " points", positions.size());
        telemetry.addLine(tag + " pos = " + formatArray(positions));
        telemetry.addLine(tag + " deg = " + formatArray(degrees));
    }

    /** 输出可直接粘贴回 Shooter 静态块的 Java 数组字面量 */
    private static String formatArray(List<Double> values) {
        StringBuilder sb = new StringBuilder("{");
        for (int i = 0; i < values.size(); i++) {
            if (i > 0) {
                sb.append(", ");
            }
            sb.append(String.format(Locale.US, "%.3f", values.get(i)));
        }
        return sb.append('}').toString();
    }

    /** 钳到该发射器的机械行程 [pitchMin, pitchMax]，拒绝 NaN */
    private static double clampPitch(Shooter.Params params, double pos) {
        if (!Double.isFinite(pos)) {
            return params.pitchMin;
        }
        return Math.max(params.pitchMin, Math.min(params.pitchMax, pos));
    }
}
