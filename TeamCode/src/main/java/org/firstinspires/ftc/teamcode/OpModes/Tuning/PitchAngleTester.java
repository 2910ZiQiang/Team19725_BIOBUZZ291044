package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Turret.Shooter;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;

import java.util.Locale;

/**
 * 仰角测试：用手柄方向键按"实际物理仰角"调节两路俯仰舵机。
 *
 * <p>目标以度为单位，经 M3/M6 标定表 {@code posForAlphaDeg / alphaDegForPos}
 * 换算成舵机位置后下发，并按机械行程夹紧；遥测同时显示目标角、舵机位置与实际可达仰角。
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>↑ / ↓：增大 / 减小当前选中球的仰角（按住连续调节，速率见 {@link #adjustDegPerSec}）</li>
 *   <li>←：选中大球　→：选中小球</li>
 * </ul>
 *
 * <p><b>Dashboard</b>：{@link #targetAlphaBigDeg} / {@link #targetAlphaSmallDeg} 可直接改目标角；
 * {@link #adjustDegPerSec} 调方向键速率。
 *
 * <p>安全：全程飞轮转速 0、扳机不释放，只动俯仰舵机。
 */
@Config
@TeleOp(name = "PitchAngleTester", group = "Tuning")
public class PitchAngleTester extends LinearOpMode {

    /** 大球目标实际仰角 (deg) */
    public static double targetAlphaBigDeg = 60.0;
    /** 小球目标实际仰角 (deg) */
    public static double targetAlphaSmallDeg = 55.0;
    /** 按住方向键时仰角调节速率 (deg/s) */
    public static double adjustDegPerSec = 20.0;

    private static final int LOOP_PERIOD_MS = 20;

    private Turret turretBig;
    private Turret turretSmall;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        turretBig.stop();
        turretSmall.stop();

        boolean selectBig = true;
        double posBig = clampPos(Shooter.BIG_PARAMS, 0.5);
        double posSmall = clampPos(Shooter.SMALL_PARAMS, 0.25);

        telemetry.addLine("PitchAngleTester：方向键按实际仰角调节（飞轮 0、扳机不释放）");
        telemetry.addLine("↑/↓ 增大/减小选中球仰角 | ← 选大球 | → 选小球");
        telemetry.addLine("Dashboard 可直接改 targetAlphaBigDeg / targetAlphaSmallDeg");
        telemetry.update();

        waitForStart();
        long lastNanos = System.nanoTime();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = Math.min((now - lastNanos) / 1e9, 0.1);
            lastNanos = now;

            if (gamepad1.dpad_left) {
                selectBig = true;
            }
            if (gamepad1.dpad_right) {
                selectBig = false;
            }

            double direction = (gamepad1.dpad_up ? 1.0 : 0.0) - (gamepad1.dpad_down ? 1.0 : 0.0);
            if (selectBig) {
                targetAlphaBigDeg += direction * adjustDegPerSec * dt;
            } else {
                targetAlphaSmallDeg += direction * adjustDegPerSec * dt;
            }

            // 目标角 -> 机械行程可达角 -> 舵机位置
            double bigDeg = clampAngle(Shooter.BIG_PARAMS, targetAlphaBigDeg);
            if (Double.isFinite(bigDeg)) {
                targetAlphaBigDeg = bigDeg;
                posBig = clampPos(Shooter.BIG_PARAMS,
                        Shooter.BIG_PARAMS.pitchInterp.posForAlphaDeg(bigDeg));
            }
            double smallDeg = clampAngle(Shooter.SMALL_PARAMS, targetAlphaSmallDeg);
            if (Double.isFinite(smallDeg)) {
                targetAlphaSmallDeg = smallDeg;
                posSmall = clampPos(Shooter.SMALL_PARAMS,
                        Shooter.SMALL_PARAMS.pitchInterp.posForAlphaDeg(smallDeg));
            }

            turretBig.update(0.0, posBig, 0, false);
            turretSmall.update(0.0, posSmall, 0, false);

            emit("Big", Shooter.BIG_PARAMS, targetAlphaBigDeg, posBig, selectBig);
            emit("Small", Shooter.SMALL_PARAMS, targetAlphaSmallDeg, posSmall, !selectBig);
            telemetry.update();

            sleep(LOOP_PERIOD_MS);
        }

        turretBig.stop();
        turretSmall.stop();
    }

    /** 按当前标定表把目标仰角夹到机械行程可达范围；模型非法返回 NaN */
    private static double clampAngle(Shooter.Params params, double alphaDeg) {
        double atMinPos = params.pitchInterp.alphaDegForPos(params.pitchMin);
        double atMaxPos = params.pitchInterp.alphaDegForPos(params.pitchMax);
        if (!Double.isFinite(alphaDeg) || !Double.isFinite(atMinPos) || !Double.isFinite(atMaxPos)) {
            return Double.NaN;
        }
        double lo = Math.min(atMinPos, atMaxPos);
        double hi = Math.max(atMinPos, atMaxPos);
        return Math.max(lo, Math.min(hi, alphaDeg));
    }

    /** 钳到该发射器的机械行程 [pitchMin, pitchMax]，拒绝 NaN */
    private static double clampPos(Shooter.Params params, double pos) {
        if (!Double.isFinite(pos)) {
            return params.pitchMin;
        }
        return Math.max(params.pitchMin, Math.min(params.pitchMax, pos));
    }

    private void emit(String tag, Shooter.Params params, double targetDeg, double pos, boolean selected) {
        double actualDeg = params.pitchInterp.alphaDegForPos(pos);
        telemetry.addData((selected ? "▶ " : "  ") + tag + " target",
                String.format(Locale.US, "%.1f deg", targetDeg));
        telemetry.addData(tag + " pos", String.format(Locale.US, "%.3f", pos));
        telemetry.addData(tag + " actual",
                Double.isFinite(actualDeg) ? String.format(Locale.US, "%.1f deg", actualDeg) : "模型非法");
    }
}
