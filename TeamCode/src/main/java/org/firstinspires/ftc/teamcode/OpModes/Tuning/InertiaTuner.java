

package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import org.firstinspires.ftc.teamcode.utility.LynxBulkCache;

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
 * 标定方法六（研究报告 6.8）：<b>飞轮惯量反算 + 自适应 PI 增益反解</b>（v2 协议）。
 *
 * <p>这条程序跑的是 2026-12-05 改进方法报告里的<b>推荐协议</b>
 * （{@code doc/实时惯量辨识的改进方法_2026-12-05.md} §5）：
 * <pre>
 *   静止 → A(低档) 等稳态 → B(高档) 等稳态 → 滑行 → 满油门 → 回到 A 折返等稳态
 * </pre>
 * 与旧协议（{@code 静止 → 1600 → 1900}）相比改了三处，每一处都对应一个已被实测
 * 定位的误差：
 * <ol>
 *   <li><b>拉开档位</b>（1600/1900 → {@link #targetA}/{@link #targetB} = 1000/1900）：
 *       旧档位只差 300 tick/s，占空比只差 0.123，任何一点取样误差都被
 *       1/0.123 ≈ 8 倍放大；实测 A 日志（1400↔1550）放大到 26.7 倍，直接算出
 *       J/J0 = 0.70。拉开到 1000/1900 后 du ≈ 0.35，放大降到 2.9 倍。</li>
 *   <li><b>加滑行段</b>：滑行窗（占空比 0）与满油门窗（占空比 1）等长配对时，
 *       {@code γ·T} 整项精确相消，对预热导致的摩擦漂移免疫。没有滑行段时这条
 *       路线根本不可用（旧日志全是「在某转速上打枪」，从未真正滑行过）。</li>
 *   <li><b>折返</b>：稳态窗口只被当前 target 喂，切档之后旧会话永久冻结，
 *       于是「两点比值」实际是「现在」减「刚才」。实测同一份 big_2012 早窗
 *       R=257.2（J=0.83）、晚窗 R=205.1（J=1.05），26% 的差异全来自取样时刻。
 *       回到 A 档让两个稳态点都保持新鲜。</li>
 * </ol>
 *
 * <p><b>为什么能量出惯量</b>（推导见 {@code doc/飞轮惯量反算与最优惯量分析}）：
 * <pre>
 *   电学：i = (V·u − ke·ω)/R
 *   机械：J·dω/dt = Kt·i − B·ω − τ_c ,   Kt = Ke = q·ke（能量守恒）
 *   ⇒  dω/dt = G·V·u − a1·ω − γ ,       G = Kt/(J·R)
 *   ⇒  J = q²·(ke/R)/G ,                J/J_ref = G_ref/G
 * </pre>
 * 其中 {@code q = ticksPerRev/2π = 28/2π = 4.45634}（已由用户确认 28 tick/转）。
 *
 * <p><b>操作</b>
 * <ul>
 *   <li>Start 后自动跑一遍完整协议</li>
 *   <li>A → 重跑整段序列（换飞轮后按这个）</li>
 *   <li>Y → 在 CSV 里打一个「手动打枪」标记（只写注释行，不清空已积累的数据）</li>
 *   <li>X → 立即停转（下一次 A 重新开始）</li>
 * </ul>
 *
 * <p><b>读出什么</b>：J 绝对值 (kg·m²)、J/J_ref、τ_p、G、R²、分组 IQR，
 * 以及按 {@link #tauClTarget} 反解的 kp/ki 建议值（与当前 {@code FlywheelParams} 的差）。
 */
@Config
@TeleOp(name = "Tune6.8 Inertia", group = "Tuning")
public class InertiaTuner extends LinearOpMode {

    // ==================== 可调参数 (FTC Dashboard 实时生效) ====================

    /**
     * 低档目标转速 (tick/s)。
     *
     * <p>必须与 {@link #targetB} 拉开 <b>≥700 tick/s</b>：两点连线斜率
     * {@code kff} 的误差会被 {@code 1/du} 放大，而 du 就是两个稳态占空比之差。
     * 实测 1400↔1550（du=0.0375）放大 26.7 倍、1600↔1900（du=0.123）放大 8.1 倍，
     * 1000↔1900（du≈0.35）只有 2.9 倍。
     */
    public static int targetA = 1000;

    /** 高档目标转速 (tick/s)。必须高于 targetA（要产生一次向上的饱和加速段） */
    public static int targetB = 1900;

    /** 折返档目标转速 (tick/s)：跑完滑行+满油门后回到这里，让两个稳态点都新鲜 */
    public static int targetC = 1000;

    /** 每档稳定时长 (s)：稳态窗口按 {@code ssWinSec} 秒换算成帧，不用帧数写死 */
    public static double settleSec = 2.5;

    /**
     * 单个档位最长等待 (s)。
     *
     * <p>要按最坏的惯量算：误差衰减到 2% 大约需要 {@code τ_p·ln(50)}，τ_p 放大到 3 倍
     * （约 2.5 s）时就是 8.7 s。留 15 s 才够大飞轮跑到真稳态，否则序列被强行推进、
     * 拿到「转速看着不动、占空比还在爬」的假稳态点 —— 旧协议就是这么算出 0.70 的。
     */
    public static double maxWaitSec = 15.0;

    /** 起始静止时长 (s)：让「从静止起转」这一段完整落在目标档位上 */
    public static double restSec = 1.0;

    /** 滑行时长 (s)：滑行窗按 {@code coastWinSec}=0.30 s 滚动切分，1.2 s 约 4 个窗 */
    public static double coastSec = 1.2;

    /** 满油门（开环占空比 = {@link #openLoopDuty}）时长 (s)：1.5 s 约 5 个油门窗 */
    public static double openLoopSec = 1.5;

    /** 满油门阶段下发的占空比：1.0 才够饱和，估计器只收 {@code duty >= satDuty(0.98)} 的段 */
    public static double openLoopDuty = 1.0;

    /** 期望的闭环时间常数 τ_cl (s)，用来反解 kp/ki */
    public static double tauClTarget = 0.20;

    // ==================== 内部 ====================

    private PrototypeShooter shooter;
    private final InertiaEstimator estimator = new InertiaEstimator();
    private final TuningLogger logger = new TuningLogger();
    private final ElapsedTime timer = new ElapsedTime();

    /** 序列状态：0 空闲 / 1 静止 / 2 A档 / 3 B档 / 4 滑行 / 5 满油门 / 6 折返 / 7 完成 */
    private int phase = 0;
    private final ElapsedTime phaseTimer = new ElapsedTime();

    /**
     * 这一帧真正下发的占空比。
     *
     * <p>满油门阶段走的是 {@code setOpenLoopPower}，绕过了控制器，
     * {@code shooter.getDuty()} 这时返回的是控制器的内部值（上一次闭环算出来的），
     * 与真正加在电机上的功率无关。所以必须自己记，不能读。
     */
    private double cmdDuty = 0.0;

    /** 满油门阶段喂给估计器的 target：必须非 0，否则估计器会按「滑行」处理而不收饱和段 */
    private double segTarget = 0.0;

    /** 最近一次有效估计的快照（供遥测/日志，避免用户在求解瞬间读数错位） */
    private boolean hasSnap = false;
    private double snapJ, snapJRel, snapTauP, snapG, snapA1, snapKd, snapR2, snapConf;
    private int snapCount = 0;
    private boolean snapFromPair = false;
    /** 本次解是否来自物理约束路线（单段退化时用它，β=a1−G·ke 必须为正） */
    private boolean snapFromPhysics = false;
    /** 本次解反推的机械阻尼 β = a1 − G·ke (1/s) */
    private double snapBeta = Double.NaN;
    private int snapIqr = 0;
    private double snapIqrFrac = Double.NaN;

    @Override
    public void runOpMode() throws InterruptedException {
        LynxBulkCache.installAuto(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        shooter = new PrototypeShooter(hardwareMap, telemetry);

        telemetry.addLine("Method 6.8  Flywheel inertia identification (v2 protocol)");
        telemetry.addLine("Auto: rest -> A -> B -> coast -> full throttle -> back to C");
        telemetry.addLine("A: rerun    Y: mark a shot    X: stop");
        telemetry.addLine(String.format(Locale.US,
                "targets %d / %d / %d, settle %.1f s, coast %.1f s, full %.2f V x %.1f s",
                targetA, targetB, targetC, settleSec, openLoopSec, openLoopSec));
        telemetry.update();

        waitForStart();

        // 清理参数面板里残留的目标转速，避免上一轮的 static 值把飞轮带起来
        shooter.setTargetVelocity(0);
        shooter.motor.setPower(0);

        logger.start(hardwareMap.appContext, "inertia",
                "t,target,velocity,duty,voltage,current,settled,phase,jRel,jAbs,tauP,gainG,r2,conf");
        logger.log(String.format(Locale.US,
                "# inertia v2 protocol: A=%d B=%d C=%d settleSec=%.2f coastSec=%.2f"
                        + " openLoop=%.2f/%%.1fs tauClTarget=%.2f",
                targetA, targetB, targetC, settleSec, coastSec, openLoopDuty, openLoopSec, tauClTarget));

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
            double vbus = shooter.getBusVoltage();
            boolean solved = estimator.update(t, vel, cmdDuty, vbus,
                    shooter.isSettled(), segTarget);
            if (solved) snapshot();

            logger.logRowValues(t, segTarget, vel, cmdDuty,
                    Double.isNaN(vbus) ? 0.0 : vbus, shooter.getCurrent(),
                    shooter.isSettled() ? 1.0 : 0.0, phase,
                    estimator.jRel, estimator.jAbs, estimator.tauP,
                    estimator.gainG, estimator.r2, estimator.confidence);

            showTelemetry();
            telemetry.update();
        }

        shooter.motor.setPower(0);
        logger.close();
    }

    // ==================== 自动序列 ====================

    private void startSequence() {
        estimator.reset();
        hasSnap = false;
        phase = 1;
        phaseTimer.reset();
        timer.reset();
        cmdDuty = 0.0;
        segTarget = 0.0;
        logger.log("# --- sequence start (v2 protocol) ---");
    }

    /**
     * 这一档的稳态窗口是否已经填满（可以安全换档）。
     *
     * <p>不能用 {@code shooter.isSettled()} 换档：它是「误差刚入死区」的那一瞬间，
     * 之后立刻清零。实测 3 倍惯量下它第一次为真的那一帧就换档，稳态窗口只收到 1 帧。
     */
    private boolean windowFilled(int target) {
        return estimator.steadyReady(target);
    }

    /** 闭环跑到某个档位，返回这一帧实际下发的占空比 */
    private void closedLoopTo(int target) {
        shooter.setTargetVelocity(target);
        shooter.update();
        cmdDuty = shooter.getDuty();
        segTarget = target;
    }

    private void stepSequence() {
        switch (phase) {
            case 0:
                // 空闲：目标保持 0，占空比 0
                closedLoopTo(0);
                return;
            case 1:
                closedLoopTo(0);
                if (phaseTimer.seconds() >= restSec) {
                    phase = 2;
                    phaseTimer.reset();
                    logger.log("# seq: spin up to A = " + targetA);
                }
                return;
            case 2:
                closedLoopTo(targetA);
                if ((phaseTimer.seconds() >= settleSec && windowFilled(targetA))
                        || phaseTimer.seconds() >= maxWaitSec) {
                    if (!windowFilled(targetA)) {
                        logger.log(String.format(Locale.US,
                                "# WARN A(%d) timeout at %.1f s: %s -> J will be biased",
                                targetA, phaseTimer.seconds(), estimator.steadyWhy(targetA)));
                    }
                    phase = 3;
                    phaseTimer.reset();
                    logger.log("# seq: step up to B = " + targetB);
                }
                return;
            case 3:
                closedLoopTo(targetB);
                if ((phaseTimer.seconds() >= settleSec && windowFilled(targetB))
                        || phaseTimer.seconds() >= maxWaitSec) {
                    if (!windowFilled(targetB)) {
                        logger.log(String.format(Locale.US,
                                "# WARN B(%d) timeout at %.1f s: %s -> J will be biased",
                                targetB, phaseTimer.seconds(), estimator.steadyWhy(targetB)));
                    }
                    phase = 4;
                    phaseTimer.reset();
                    logger.log(String.format(Locale.US, "# seq: coast %.2f s (duty=0)", coastSec));
                }
                return;
            case 4:
                // 滑行：target 置 0 ⇒ 控制器输出自然被限幅到 dutyMin=0，飞轮靠惯性减速。
                // target=0 也让估计器走「滑行窗收集」分支（见 InertiaEstimator.update）。
                closedLoopTo(0);
                cmdDuty = 0.0;
                if (phaseTimer.seconds() >= coastSec) {
                    phase = 5;
                    phaseTimer.reset();
                    logger.log(String.format(Locale.US, "# seq: full throttle %.2f for %.2f s",
                            openLoopDuty, openLoopSec));
                }
                return;
            case 5:
                // 满油门：开环绕过控制器。duty 必须自己记（getDuty() 这时是控制器内部值）。
                shooter.setOpenLoopPower(openLoopDuty);
                cmdDuty = openLoopDuty;
                // 喂非 0 的 target，估计器才会把这段当成饱和段而不是滑行
                segTarget = targetB;
                if (phaseTimer.seconds() >= openLoopSec) {
                    phase = 6;
                    phaseTimer.reset();
                    // 从开环切回闭环前必须重置控制器，否则积分器带着满油门期间的
                    // 巨大累积量回来，会先猛冲一下再收（PrototypeShooter 的注释也这么要求）
                    shooter.resetController();
                    logger.log("# seq: back to C = " + targetC);
                }
                return;
            case 6:
                closedLoopTo(targetC);
                if ((phaseTimer.seconds() >= settleSec && windowFilled(targetC))
                        || phaseTimer.seconds() >= maxWaitSec) {
                    if (!windowFilled(targetC)) {
                        logger.log(String.format(Locale.US,
                                "# WARN C(%d) timeout at %.1f s: %s",
                                targetC, phaseTimer.seconds(), estimator.steadyWhy(targetC)));
                    }
                    phase = 7;
                    phaseTimer.reset();
                    logger.log("# seq: done");
                }
                return;
            default:
                // 保持折返档让用户看遥测
                closedLoopTo(targetC);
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
        snapFromPair = estimator.fromCoastPair;
        snapFromPhysics = estimator.fromPhysics;
        snapBeta = estimator.betaOut;
        snapIqr = estimator.groupCount;
        snapIqrFrac = estimator.groupIqrFrac;
        snapCount++;

        double kp = estimator.suggestKp(tauClTarget);
        double ki = estimator.suggestKi(tauClTarget);
        logger.log(String.format(Locale.US,
                "# RESULT #%d  J=%.4e kgm2  J/Jref=%.3f  tauP=%.3f s  G=%.1f  a1=%.3f  Kd=%.0f"
                        + "  R2=%.4f  conf=%.2f  route=%s  beta=%.3f  groups=%d  iqr=%.3f"
                        + "  =>  kp=%.6f  ki=%.6f",
                snapCount, snapJ, snapJRel, snapTauP, snapG, snapA1, snapKd,
                snapR2, snapConf, routeName(), snapBeta, snapIqr, snapIqrFrac,
                kp, ki));
    }

    /** 三条路线的名字：滑行配对（对漂移免疫）/ 物理约束（单段退化时）/ 分段统计 */
    private String routeName() {
        if (snapFromPair) return "coastPair";
        if (snapFromPhysics) return "physics";
        return "segStat";
    }

    // ==================== 遥测 ====================

    private void showTelemetry() {
        telemetry.addData("phase", phaseName());
        telemetry.addData("target / velocity", "%d / %.0f",
                segTarget, shooter.getVelocity());
        telemetry.addData("duty (cmd) / current", "%.4f / %.2f A",
                cmdDuty, shooter.getCurrent());
        telemetry.addData("vbus / settled", "%.2f V / %s",
                shooter.getBusVoltage(), shooter.isSettled());

        // ---- 卡住时最想知道的两件事：这一档还差多少、估计器在等什么 ----
        int watch = (phase == 3 || phase == 5) ? targetB : targetA;
        telemetry.addData("steady", "%d -> %s", watch, estimator.steadyWhy(watch));
        telemetry.addData("quasi gate", "%s (quasi=%s, 趋势=%.4f/%.4f)",
                estimator.quasiWhy, estimator.quasiNow,
                estimator.dutyTrendLast, estimator.quasiDutyDrift);
        telemetry.addData("phase timer", "%.1f s (换档须: >=%.1f s 且 steady ok, 或 >=%.1f s 强制)",
                phaseTimer.seconds(), settleSec, maxWaitSec);

        // ---- 配对路线：没有滑行段时最想知道的两个数 ----
        telemetry.addData("coast / acc windows", "%d / %d",
                estimator.coastWinCount, estimator.accWinCount);
        if (estimator.pairRejectOut != null && !estimator.pairRejectOut.isEmpty()) {
            telemetry.addData("pair reject", estimator.pairRejectOut);
        }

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
        telemetry.addData("route", "%s   (beta=%.3f, groups=%d, IQR/中位=%.3f)",
                snapFromPair ? "coast-pair (对预热免疫)"
                        : (snapFromPhysics ? "physics (beta 物理约束)" : "segment-stat"),
                snapBeta, snapIqr, snapIqrFrac);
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
                return "2 A " + targetA;
            case 3:
                return "3 B " + targetB;
            case 4:
                return "4 coast";
            case 5:
                return "5 full throttle";
            case 6:
                return "6 return " + targetC;
            case 7:
                return "7 done";
            default:
                return "0 idle";
        }
    }
}
