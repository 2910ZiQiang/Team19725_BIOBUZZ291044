package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.Shooter.PrototypeShooter.PrototypeShooter;
import org.firstinspires.ftc.teamcode.utility.Shooter.InertiaEstimator;

import java.util.Locale;

/**
 * 标定方法六（研究报告 6.8）：<b>飞轮惯量反算 + 自适应 PI 增益反解</b>。
 *
 * <p>这是「不需要额外传感器的惯量测量」：飞轮上已经有编码器（测转速）和驱动器的电流/电压，
 * 这四样东西合起来足以反推出转动惯量，所以不必拆机器去称重、算半径。
 *
 * <p><b>为什么能算出来</b>（推导见 {@code doc/飞轮惯量反算与最优惯量分析}）：
 * <pre>
 *   电学：i = (V·u − ke·ω)/R                  （电压表 + 欧姆定律）
 *   机械：J·dω/dt = Kt·i − B·ω − τ_c          （牛顿第二定律）
 *   同一台电机 Kt = Ke = q·ke                  （能量守恒，不是巧合）
 * </pre>
 * 消去 i、用 Kt=Ke 消掉未知的 Kt，得到
 * <pre>
 *   dω/dt = G·V·u − a1·ω − γ ,   G = Kt/(J·R)
 *   ⇒  J = q²·(ke/R)/G ,         J/J_ref = G_ref/G
 * </pre>
 * 即 <b>只需要测出动态增益 G，惯量就有了</b>；而且换飞轮后 J 之比就是 G 的反比，
 * 连 ke、R、q 都不必再知道。
 *
 * <p><b>怎么测 G</b>：控制器一旦饱和（duty 顶到 1），闭环就退出，看到的是纯物理。
 * 把饱和段的转速轨迹按 {@code dω/dt = G·V − a1·ω − γ} 做积分形式拟合即可。
 * 单个饱和段里 G 与 a1 会沿脊线退化（同一条轨迹分不开），所以本 OpMode 自动跑
 * <b>两个不同目标转速</b>，用两个稳态点相减消掉 γ，得到比值
 * {@code G/a1 = (ω₂−ω₁)/(V₂u₂−V₁u₁)}，再一维拟合 a1 —— 这样才可解。
 *
 * <p><b>操作</b>
 * <ul>
 *   <li>Start 后自动跑一遍：静止 → {@link #targetA} 稳住 → {@link #targetB} 稳住</li>
 *   <li>A → 重跑整段序列（换飞轮后按这个）</li>
 *   <li>Y → 在 CSV 里打一个「手动打枪」标记（只写注释行，不清空已积累的数据；
 *       段首被球污染的那几十毫秒由 {@code InertiaEstimator.skipSegStart} 自动裁掉）</li>
 *   <li>X → 立即停转</li>
 * </ul>
 *
 * <p><b>读出什么</b>：J 绝对值 (kg·m²)、J/J_ref（相对大飞轮）、τ_p、G、R²、置信度，
 * 以及按 {@link #tauClTarget} 反解的 kp/ki 建议值（与当前 {@code FlywheelParams} 的差）。
 *
 * <p><b>调参</b>（Dashboard → InertiaTuner）：targetA/targetB 两个测量档位（要相差
 * ≥300 tick/s 才有足够激励）；settleSec 每档稳定时长；tauClTarget 期望闭环时间常数。
 */
@Config
@TeleOp(name = "Tune6.8 Inertia", group = "Tuning")
public class InertiaTuner extends LinearOpMode {

    // ==================== 可调参数 (FTC Dashboard 实时生效) ====================

    /** 第一个测量档位 (tick/s)。两个档位要相差 ≥300 tick/s */
    public static int targetA = 1600;

    /** 第二个测量档位 (tick/s)。必须高于 targetA（要产生一次向上的饱和加速段） */
    public static int targetB = 1900;

    /** 每档稳定时长 (s)：要够把稳态窗口填满（{@code ssWindow} 帧 @45 Hz ≈ 0.8 s） */
    public static double settleSec = 2.5;

    /** 期望的闭环时间常数 τ_cl (s)，用来反解 kp/ki */
    public static double tauClTarget = 0.20;

    /** 起始静止时长 (s)：让「从静止起转」这一段完整落在目标档位上 */
    public static double restSec = 1.0;

    /**
     * 单个档位最长等待 (s)。
     *
     * <p>要按最坏的惯量算：误差衰减到 2% 大约需要 {@code τ_p·ln(50)}，τ_p 放大到 3 倍
     * （约 2.5 s）时就是 8.7 s。留 15 s 才够大飞轮跑到真稳态，否则序列被强行推进、
     * 拿到「看着不动其实还在爬」的假稳态点，反算出的惯量会偏低两成。
     */
    public static double maxWaitSec = 15.0;

    // ==================== 内部 ====================

    private PrototypeShooter shooter;
    private final InertiaEstimator estimator = new InertiaEstimator();
    private final TuningLogger logger = new TuningLogger();
    private final ElapsedTime timer = new ElapsedTime();

    /** 序列状态 */
    private int phase = 0;
    private final ElapsedTime phaseTimer = new ElapsedTime();

    /** 最近一次有效估计的快照（供遥测/日志，避免用户在求解瞬间读数错位） */
    private boolean hasSnap = false;
    private double snapJ, snapJRel, snapTauP, snapG, snapA1, snapKd, snapR2, snapConf;
    private int snapCount = 0;

    /** 上一次看到的求解次数，用来判断是否产生了新结果 */
    private int lastOkCount = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        shooter = new PrototypeShooter(hardwareMap, telemetry);

        telemetry.addLine("Method 6.8  Flywheel inertia identification");
        telemetry.addLine("Auto: rest -> targetA -> targetB");
        telemetry.addLine("A: rerun    Y: mark a shot    X: stop");
        telemetry.addLine(String.format(Locale.US,
                "targets %d / %d, settle %.1f s, tauClTarget %.2f s",
                targetA, targetB, settleSec, tauClTarget));
        telemetry.update();

        waitForStart();

        // 清理参数面板里残留的目标转速，避免上一轮的 static 值把飞轮带起来
        shooter.setTargetVelocity(0);
        shooter.motor.setPower(0);

        logger.start(hardwareMap.appContext, "inertia",
                "t,target,velocity,duty,voltage,current,settled,jRel,jAbs,tauP,gainG,r2,conf");
        logger.log(String.format(Locale.US,
                "# inertia identification, targetA=%d targetB=%d settleSec=%.2f tauClTarget=%.2f",
                targetA, targetB, settleSec, tauClTarget));

        startSequence();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) startSequence();
            if (gamepad1.xWasPressed()) {
                shooter.stop();
                shooter.update();
                phase = 0;
            }
            // 手动打枪：只写标记，不清空已积累的数据
            // （段首被球污染的那几十毫秒由 InertiaEstimator.skipSegStart 自动裁掉）
            if (gamepad1.yWasPressed()) {
                logger.log(String.format(Locale.US, "# manual shot marker at t=%.3f", timer.seconds()));
            }

            stepSequence();

            // ---- 每帧喂估计器（这就是「在实机上同步反算惯量」）----
            double t = timer.seconds();
            double vel = shooter.getVelocity();
            double duty = shooter.getDuty();
            double vbus = shooter.getBusVoltage();
            boolean solved = estimator.update(t, vel, duty, vbus,
                    shooter.isSettled(), shooter.getTargetVelocity());
            if (solved) snapshot();

            logger.logRowValues(t, shooter.getTargetVelocity(), vel, duty,
                    Double.isNaN(vbus) ? 0.0 : vbus, shooter.getCurrent(),
                    shooter.isSettled() ? 1.0 : 0.0,
                    estimator.jRel, estimator.jAbs, estimator.tauP,
                    estimator.gainG, estimator.r2, estimator.confidence);

            showTelemetry();
            telemetry.update();
        }

        shooter.motor.setPower(0);
        logger.close();
    }

    // ==================== 自动序列 ====================

    /**
     * 序列：静止 restSec → targetA 稳定 settleSec → targetB 稳定 settleSec。
     *
     * <p>为什么两档都要：一个饱和段只能给出 {@code G 与 a1} 的一个「组合」，
     * 必须靠两个不同工况的稳态点相减才能定出比值，进而拆开 G 与 a1。
     */
    private void startSequence() {
        estimator.reset();
        hasSnap = false;
        phase = 1;
        phaseTimer.reset();
        timer.reset();
        logger.log("# --- sequence start ---");
    }

    /**
     * 这一档的<b>稳态窗口</b>是否已经填满（可以安全换档）。
     *
     * <p>不能用 {@code shooter.isSettled()} 换档：它是「误差刚入死区」的那一瞬间，
     * 之后立刻清零。实测 3 倍惯量下它第一次为真的那一帧就换档，稳态窗口只收到 1 帧
     * （均值还是 0），第二个档位算两点比值时直接无解。
     * 这里要求估计器自己攒够 {@code ssWindow} 帧、标准差在 {@code ssMaxSd} 以内，
     * 且转速与占空比都已停止漂移（见 {@code InertiaEstimator.quasiSteady/dutySteady}）。
     */
    private boolean windowFilled(int target) {
        return estimator.steadyReady(target);
    }

    private void stepSequence() {
        switch (phase) {
            case 0:
                // 空闲：目标保持 0
                shooter.setTargetVelocity(0);
                shooter.update();
                return;
            case 1:
                shooter.setTargetVelocity(0);
                shooter.update();
                if (phaseTimer.seconds() >= restSec) {
                    phase = 2;
                    phaseTimer.reset();
                    logger.log("# seq: spin up to " + targetA);
                }
                return;
            case 2:
                shooter.setTargetVelocity(targetA);
                shooter.update();
                // 换档条件必须是「稳态窗口已填满」，不能用 arrived()：
                // settled 是「刚入死区」的瞬间，大惯量下它第一次为真那帧就换档，
                // 稳态窗口只收到 1 帧，后面两点比值无从算起。
                if ((phaseTimer.seconds() >= settleSec && windowFilled(targetA))
                        || phaseTimer.seconds() >= maxWaitSec) {
                    // 超时被迫推进时一定要留证据：这一档的两个稳态点若有一个是假的，
                    // 两点比值就是假的，J 会系统性偏。日志里能靠这行反查。
                    if (!windowFilled(targetA)) {
                        logger.log(String.format(Locale.US,
                                "# WARN phase2 timeout at %.1f s, %d steady NOT ready: %s"
                                        + " -> J will be biased, raise maxWaitSec",
                                phaseTimer.seconds(), targetA, estimator.steadyWhy(targetA)));
                    }
                    phase = 3;
                    phaseTimer.reset();
                    logger.log("# seq: step up to " + targetB);
                }
                return;
            case 3:
                shooter.setTargetVelocity(targetB);
                shooter.update();
                if ((phaseTimer.seconds() >= settleSec && windowFilled(targetB))
                        || phaseTimer.seconds() >= maxWaitSec) {
                    if (!windowFilled(targetB)) {
                        logger.log(String.format(Locale.US,
                                "# WARN phase3 timeout at %.1f s, %d steady NOT ready: %s",
                                phaseTimer.seconds(), targetB, estimator.steadyWhy(targetB)));
                    }
                    phase = 4;
                    phaseTimer.reset();
                    logger.log("# seq: done, holding " + targetB);
                }
                return;
            default:
                // 保持 targetB 让用户看遥测
                shooter.setTargetVelocity(targetB);
                shooter.update();
        }
    }

    /** 求解成功时存一份快照，遥测读的是「上一次有效值」而不是随机瞬间值 */
    private void snapshot() {
        hasSnap = true;
        snapJ = estimator.jAbs;
        snapJRel = estimator.jRel;
        snapTauP = estimator.tauP;
        snapG = estimator.gainG;
        snapA1 = estimator.a1;
        snapKd = estimator.kd;
        snapR2 = estimator.r2;
        snapConf = estimator.confidence;
        snapCount++;

        double kp = estimator.suggestKp(tauClTarget);
        double ki = estimator.suggestKi(tauClTarget);
        logger.log(String.format(Locale.US,
                "# RESULT #%d  J=%.4e kgm2  J/Jref=%.3f  tauP=%.3f s  G=%.1f  a1=%.3f  Kd=%.0f"
                        + "  R2=%.4f  conf=%.2f  =>  kp=%.6f  ki=%.6f",
                snapCount, snapJ, snapJRel, snapTauP, snapG, snapA1, snapKd,
                snapR2, snapConf, kp, ki));
    }

    // ==================== 遥测 ====================

    private void showTelemetry() {
        telemetry.addData("phase", phaseName());
        telemetry.addData("target / velocity", "%d / %.0f",
                shooter.getTargetVelocity(), shooter.getVelocity());
        telemetry.addData("duty / current", "%.4f / %.2f A",
                shooter.getDuty(), shooter.getCurrent());
        telemetry.addData("vbus / settled", "%.2f V / %s",
                shooter.getBusVoltage(), shooter.isSettled());

        // ---- 卡住时最想知道的两件事：这一档还差多少、估计器在等什么 ----
        int watch = (phase >= 3) ? targetB : targetA;
        telemetry.addData("steady", "%d -> %s", watch, estimator.steadyWhy(watch));
        telemetry.addData("quasi gate", "%s (quasi=%s, 趋势=%.4f/%.4f)",
                estimator.quasiWhy, estimator.quasiNow,
                estimator.dutyTrendLast, estimator.quasiDutyDrift);
        telemetry.addData("phase timer", "%.1f s (换档须: >=%.1f s 且 steady ok, 或 >=%.1f s 强制)",
                phaseTimer.seconds(), settleSec, maxWaitSec);

        if (!hasSnap) {
            telemetry.addLine("--- inertia: waiting for a saturated segment + steady point ---");
            telemetry.addData("rejects", "%d  last: %s",
                    estimator.rejectCount, estimator.lastReject);
            telemetry.addData("CSV", logger.getPath());
            return;
        }

        telemetry.addLine("--- inertia estimate ---");
        telemetry.addData("J", "%.4e kg·m²   (J/Jref = %.3f)", snapJ, snapJRel);
        telemetry.addData("tau_p / G", "%.3f s / %.1f", snapTauP, snapG);
        telemetry.addData("a1 / Kd", "%.3f / %.0f", snapA1, snapKd);
        telemetry.addData("R2 / confidence", "%.4f / %.2f", snapR2, snapConf);
        telemetry.addData("info", "seg=%d win=%d spinUp=%s skipPolluted=%d",
                estimator.mainSegOut + 1, estimator.usedPairs,
                estimator.fromSpinUp, estimator.skippedPolluted);

        double kpSug = estimator.suggestKp(tauClTarget);
        double kiSug = estimator.suggestKi(tauClTarget);
        double kpNow = shooter.getParams().kp;
        double kiNow = shooter.getParams().ki;
        telemetry.addLine("--- adaptive PI (target tau_cl) ---");
        telemetry.addData("tau_cl target", "%.3f s", tauClTarget);
        telemetry.addData("kp suggest / now", "%.6f / %.6f", kpSug, kpNow);
        telemetry.addData("ki suggest / now", "%.6f / %.6f", kiSug, kiNow);
        if (kpNow > 1e-9 && kpSug > 0) {
            telemetry.addData("kp ratio (sug/now)", "%.3f", kpSug / kpNow);
        }
        telemetry.addData("CSV", logger.getPath());
    }

    private String phaseName() {
        switch (phase) {
            case 1:
                return "1 rest";
            case 2:
                return "2 spin-up " + targetA;
            case 3:
                return "3 step " + targetB;
            case 4:
                return "4 done";
            default:
                return "0 idle";
        }
    }
}
