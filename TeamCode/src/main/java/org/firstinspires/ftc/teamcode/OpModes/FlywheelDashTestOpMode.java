

package org.firstinspires.ftc.teamcode.OpModes;

import org.firstinspires.ftc.teamcode.utility.LynxBulkCache;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 飞轮模拟器：不接硬件，按一阶惯性模型生成大小两个飞轮的目标 / 当前转速，
 * 按 {@code FlywheelTest} 的键名发布，用来在没有机器时验证 Dashboard 的
 * Flywheel 预设（1s 窗口图、全时间图、起速 / 掉速自动检测）。
 *
 * <p>一个周期（默认 10 s）内目标转速按下面节奏变化，两个飞轮同步：
 * <ul>
 *   <li>0 ~ 2 s：0（停转）</li>
 *   <li>2 s：阶跃到低速档（大球 {@link #simBigLow} / 小球 {@link #simSmallLow}），
 *       产生一次「0 → 运转」起速事件</li>
 *   <li>{@link #simDipAtSec} 时给一个 0.15 s 的转速扰动，产生一次掉速 / 回速事件</li>
 *   <li>5 s：再抬到高速档（{@link #simBigHigh} / {@link #simSmallHigh}），
 *       因为阶跃 &gt; 500 tick/s，产生一次「运转 → 更高」起速事件</li>
 *   <li>8 s：目标归零，飞轮自由减速，不产生事件</li>
 * </ul>
 *
 * <p>全部参数都在 Dashboard 的 {@code FlywheelDashTestOpMode} 分组里实时可改：
 * 改大 {@link #simDipDepth} 看检测阈值，改 {@link #simCycleSec} 看事件密度。
 *
 * <p>键名与 {@code FlywheelTest} 完全一致（{@code Big target (tick/s)} 等），
 * 因此 Dashboard 会自动认到它，不需要额外配置。
 */
@Config
@TeleOp(name = "FlywheelDashTest (Sim)", group = "Tests")
public class FlywheelDashTestOpMode extends LinearOpMode {

    // ---- 模拟参数（Dashboard 可实时修改） ----

    /** 大飞轮低速档目标 (tick/s) */
    public static int simBigLow = 1600;
    /** 大飞轮高速档目标 (tick/s) */
    public static int simBigHigh = 2200;
    /** 小飞轮低速档目标 (tick/s) */
    public static int simSmallLow = 1200;
    /** 小飞轮高速档目标 (tick/s) */
    public static int simSmallHigh = 1800;

    /** 飞轮一阶惯性时间常数 (s)：越小升速越快 */
    public static double simTauSec = 0.18;
    /** 掉速扰动深度 (tick/s)：0 表示不制造掉速 */
    public static double simDipDepth = 300;
    /** 扰动开始时刻 (s，相对周期起点) */
    public static double simDipAtSec = 3.2;
    /** 扰动持续时间 (s) */
    public static double simDipSec = 0.15;
    /** 整个循环周期 (s) */
    public static double simCycleSec = 10.0;
    /** 控制周期 (ms) */
    public static int simPeriodMs = 20;

    private static final double LOW_PLATEAU_START = 2.0;
    private static final double HIGH_PLATEAU_START = 5.0;
    private static final double STOP_START = 8.0;

    // ---- 模拟状态 ----

    private double velocityBig = 0;
    private double velocitySmall = 0;
    private double dipLeftBig = 0;
    private double dipLeftSmall = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        LynxBulkCache.installAuto(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("SIMULATED flywheel data (no hardware)");
        telemetry.addLine("Cycle: 0 -> low -> dip -> high -> 0");
        telemetry.update();

        waitForStart();

        final ElapsedTime clock = new ElapsedTime();
        long lastNs = System.nanoTime();

        while (opModeIsActive()) {
            final long frameStartNs = System.nanoTime();
            final double dt = Math.min((frameStartNs - lastNs) / 1e9, 0.1);
            lastNs = frameStartNs;

            final double cycleT = phase(clock.seconds());
            final double targetBig = targetAt(cycleT, simBigLow, simBigHigh);
            final double targetSmall = targetAt(cycleT, simSmallLow, simSmallHigh);

            // 掉速扰动：在低速档 / 高速档中各触发一次，按 dipSec 线性释放
            dipLeftBig = triggerDip(cycleT, targetBig, dipLeftBig);
            dipLeftSmall = triggerDip(cycleT, targetSmall, dipLeftSmall);

            velocityBig = stepVelocity(velocityBig, targetBig, dt, dipLeftBig);
            velocitySmall = stepVelocity(velocitySmall, targetSmall, dt, dipLeftSmall);

            final double powerBig = dutyFor(targetBig, velocityBig);
            final double powerSmall = dutyFor(targetSmall, velocitySmall);

            telemetry.addData("Sim target big (tick/s)", "%.0f", targetBig);
            telemetry.addData("Sim target small (tick/s)", "%.0f", targetSmall);
            telemetry.addData("Sim phase (s)", "%.2f", cycleT);

            telemetry.addData("Big target (tick/s)", "%.0f", targetBig);
            telemetry.addData("Big current (tick/s)", "%.0f", velocityBig);
            telemetry.addData("Big error (tick/s)", "%.0f", targetBig - velocityBig);
            telemetry.addData("Big power", "%.4f", powerBig);

            telemetry.addData("Small target (tick/s)", "%.0f", targetSmall);
            telemetry.addData("Small current (tick/s)", "%.0f", velocitySmall);
            telemetry.addData("Small error (tick/s)", "%.0f", targetSmall - velocitySmall);
            telemetry.addData("Small power", "%.4f", powerSmall);

            telemetry.update();

            final long elapsedMs = (System.nanoTime() - frameStartNs) / 1000000;
            final long sleepMs = simPeriodMs - elapsedMs;
            if (sleepMs > 0) {
                sleep(sleepMs);
            }
        }
    }

    /** 周期内相位 (s)。 */
    private static double phase(double seconds) {
        final double cycle = Math.max(1.0, simCycleSec);
        return ((seconds % cycle) + cycle) % cycle;
    }

    /** 周期内的目标转速：0 → 低速 → 高速 → 0。 */
    private static double targetAt(double cycleT, int low, int high) {
        if (cycleT < LOW_PLATEAU_START) {
            return 0;
        }
        if (cycleT < HIGH_PLATEAU_START) {
            return low;
        }
        if (cycleT < STOP_START) {
            return high;
        }
        return 0;
    }

    /**
     * 到点就给当前飞轮注入一个掉速扰动（剩余量），并随时间线性衰减。
     *
     * @return 更新后的剩余扰动量 (tick/s)
     */
    private double triggerDip(double cycleT, double target, double dipLeft) {
        if (simDipDepth <= 0 || simDipSec <= 0) {
            return 0;
        }
        final boolean inLow = cycleT >= simDipAtSec && cycleT < simDipAtSec + simDipSec;
        final double highDipAt = simDipAtSec + HIGH_PLATEAU_START;
        final boolean inHigh = cycleT >= highDipAt && cycleT < highDipAt + simDipSec;
        if ((inLow || inHigh) && target > 0 && dipLeft <= 0) {
            return simDipDepth;
        }
        return dipLeft;
    }

    /** 一阶惯性 + 掉速扰动，返回新的当前转速。 */
    private double stepVelocity(double velocity, double target, double dt, double dipLeft) {
        if (dipLeft > 0) {
            final double releaseRate = simDipDepth / Math.max(1e-3, simDipSec);
            final double released = Math.min(dipLeft, releaseRate * dt);
            velocity -= released;
        }
        final double tau = Math.max(0.02, simTauSec);
        velocity += ((target - velocity) * dt) / tau;
        // 接近目标时按 20 tick/s 量化，模拟编码器分辨率
        if (Math.abs(target - velocity) < 10) {
            velocity = target;
        }
        return Math.max(0, velocity);
    }

    /** 简化占空比模型：kS*sign + kFF*目标 + kP*误差，钳制到 [0, 1]。 */
    private static double dutyFor(double target, double velocity) {
        final double kS = 0.02945;
        final double kff = 3.8307e-4;
        final double kp = 1.9095e-3;
        final double feedForward = kS * (target > 0 ? 1 : 0) + kff * target;
        return Math.min(1, Math.max(0, feedForward + kp * (target - velocity)));
    }
}
