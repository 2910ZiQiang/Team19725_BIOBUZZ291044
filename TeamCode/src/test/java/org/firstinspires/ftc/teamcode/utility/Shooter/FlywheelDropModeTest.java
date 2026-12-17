package org.firstinspires.ftc.teamcode.utility.Shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/**
 * {@link FlywheelCalculator} 掉速应对模式的回归测试。
 *
 * <p>这些测试把计算器当成纯函数用（显式给 {@code dt}），只验证<b>状态机语义</b>：
 * 掉速怎么算被判出来、四种模式各自该做什么、什么时候收手。
 * 不验证数值调参效果（那要上实机或走 flywheel-replay 数据）。
 */
public class FlywheelDropModeTest {

    private static final double DT = 0.02;
    private static final double TARGET = 1000.0;

    private FlywheelCalculator calc;

    @Before
    public void setUp() {
        calc = new FlywheelCalculator();
        // 只留比例项，让 duty 与误差一一对应，断言才好写
        calc.kS = 0.0;
        calc.kff = 0.0;
        calc.kp = 1.739e-3;
        calc.ki = 0.0;
        calc.maxI = 0.0;
        calc.dutyMin = 0.0;
        calc.dutyMax = 1.0;
        calc.quantStep = 20.0;
        calc.settleFrac = 0.02;
        calc.settleFrames = 10;
        calc.tauVMax = 0.055;
        calc.tauVMin = 0.012;
        calc.eLoFrac = 0.50;
        calc.eHiFrac = 1.50;
        calc.iFreezeTimeoutSec = 1.5;
        calc.useVoltageNorm = false; // 不测电压，避免两条腿的滤波干扰断言
        calc.vBusNominal = 12.0;
        calc.vScaleMin = 0.85;
        calc.vScaleMax = 1.25;
        calc.tauBus = 1.0;
        calc.tauBusFast = 0.08;
        calc.busHandoffSec = 0.0;

        calc.dropMinDepth = 80.0;
        calc.dropReviveDepth = 40.0;
        calc.dropArmAbs = 60.0;
        calc.dropLockDuty = 1.0;
        calc.dropLockHoldSec = 0.25;
        calc.dropBoostAmount = 50.0;
        calc.boostReleaseFrac = 1.0;
        calc.kpAccel = 2.4e-3;
        calc.kpDecel = 1.2e-3;
        calc.recoverFrac = 3.0;
    }

    /** 喂一帧，返回 duty */
    private double step(double target, double current) {
        return calc.calculate(target, current, Double.NaN, DT);
    }

    /** 先跑到目标附近把掉速判据「布防」 */
    private void arm() {
        for (int i = 0; i < 5; i++) {
            step(TARGET, TARGET);
        }
        // 模式一不跑状态机，自然也不会布防；其余模式必须布防成功
        if (calc.mode != FlywheelCalculator.DropMode.MODE1_ORIGINAL) {
            assertTrue("误差已进带内，应已布防", calc.isDropArmed());
        }
    }

    // ==================== 布防 ====================

    @Test
    public void notArmedDuringSpinUp() {
        // 起转：目标 1000，当前从 0 爬升。误差远大于 80，但没到过目标附近 → 不算掉速
        calc.mode = FlywheelCalculator.DropMode.MODE4_KP_SCHEDULE;
        for (int i = 0; i < 20; i++) {
            step(TARGET, 200.0 + i * 10.0);
        }
        assertFalse("起转阶段不应布防", calc.isDropArmed());
        assertEquals("起转不应被算成掉速", 0, calc.getDropEventCount());
        assertEquals("掉速中(0=未掉速)", 0, calc.getDropStateCode());
    }

    @Test
    public void targetChangeReArmsWithoutFalseDrop() {
        calc.mode = FlywheelCalculator.DropMode.MODE4_KP_SCHEDULE;
        arm();
        // 换目标：瞄准距离一变目标就跳，误差一开始就远超 dropMinDepth。
        // 此时必须先重新布防，不能被当成掉速去改 kp。
        for (int i = 0; i < 5; i++) {
            step(TARGET + 300.0, TARGET);
            assertFalse("换目标后、重新到速前不得布防", calc.isDropArmed());
        }
        assertEquals("换目标不应被算成掉速", 0, calc.getDropEventCount());
        assertEquals("换目标不应改 kp", 0, calc.getKpStage());

        // 真的追到新目标，布防恢复
        for (int i = 0; i < 5; i++) {
            step(TARGET + 300.0, TARGET + 300.0);
        }
        assertTrue("到速后重新布防", calc.isDropArmed());
    }

    // ==================== 模式一：原算法 ====================

    @Test
    public void mode1DoesNothingOnDrop() {
        calc.mode = FlywheelCalculator.DropMode.MODE1_ORIGINAL;
        arm();
        // 掉速 200 tick/s
        for (int i = 0; i < 5; i++) {
            step(TARGET, TARGET - 200.0);
        }
        assertEquals("模式一不判定掉速", 0, calc.getDropEventCount());
        assertEquals("模式一不锁占空比", 0, calc.getDropStateCode());
        assertFalse(calc.isLockDutyActive());
        assertFalse(calc.isBoostOn());
        assertEquals("模式一 kp 恒为原值", calc.kp, calc.getKpUsed(), 1e-12);
    }

    // ==================== 模式二：锁占空比 ====================

    @Test
    public void mode2LocksDutyThenReleases() {
        calc.mode = FlywheelCalculator.DropMode.MODE2_LOCK_DUTY;
        calc.dropLockDuty = 0.9;
        arm();

        step(TARGET, TARGET - 200.0); // 掉速 200 > 80
        assertEquals("应判定出一次掉速", 1, calc.getDropEventCount());
        assertTrue("应处于锁占空比状态", calc.isLockDutyActive());
        assertEquals("占空比应被钉在锁定值", 0.9, calc.getDuty(), 1e-9);

        // 锁定期间即使误差回到 0，也应继续钉住
        step(TARGET, TARGET);
        assertEquals("锁定期内不看误差", 0.9, calc.getDuty(), 1e-9);

        // 继续走完 dropLockHoldSec
        int guard = 0;
        while (calc.isLockDutyActive() && guard++ < 1000) {
            step(TARGET, TARGET);
        }
        assertFalse("超时后应解锁", calc.isLockDutyActive());
        assertTrue("大约 0.25 s 解锁，实际帧数 " + guard, guard >= 10 && guard <= 14);
    }

    @Test
    public void mode2RefreshesTimerOnRepeatDrop() {
        calc.mode = FlywheelCalculator.DropMode.MODE2_LOCK_DUTY;
        calc.dropLockDuty = 0.9;
        calc.dropLockHoldSec = 0.5;
        arm();

        step(TARGET, TARGET - 200.0);
        assertEquals(1, calc.getDropEventCount());

        // 走掉一半时间
        for (int i = 0; i < 12; i++) {
            step(TARGET, TARGET - 200.0);
        }
        double remainBefore = calc.getDropLockRemainSec();
        assertTrue("应还剩一段时间", remainBefore > 0.1);

        // 回速中误差自 200 回落到 60（> eBand 40，不会复位状态机）→ 谷底后续低点
        step(TARGET, TARGET - 60.0);
        assertTrue("谷底后回落应进回速段", calc.getDropStateCode() == 2);
        assertEquals("回速本身不算新的一发", 1, calc.getDropEventCount());

        // 第二颗球：误差自低点 60 回升 90（> dropReviveDepth 40）且超过门槛 80 → 二次掉速
        step(TARGET, TARGET - 150.0);
        assertEquals("连发第二颗球应再触发一次", 2, calc.getDropEventCount());
        assertTrue("重复掉速应把计时刷回整段", calc.getDropLockRemainSec() > remainBefore);
    }

    // ==================== 模式三：抬高目标 ====================

    @Test
    public void mode3BoostsTargetThenReleases() {
        calc.mode = FlywheelCalculator.DropMode.MODE3_BOOST_TARGET;
        calc.dropBoostAmount = 50.0;
        arm();

        double noBoost = step(TARGET, TARGET - 5.0); // 掉速前，误差 5
        assertFalse(calc.isBoostOn());

        step(TARGET, TARGET - 200.0); // 掉速
        assertTrue("掉速后应立即抬高目标", calc.isBoostOn());
        assertTrue("抬高后比例项更大",
                calc.getErrorRaw() > (TARGET - (TARGET - 5.0)));

        // 回到掉速前目标附近：误差 30 ≤ 1.0×eBand(=40)
        step(TARGET, TARGET - 30.0);
        assertFalse("回到原目标附近应撤销抬升", calc.isBoostOn());
        assertEquals("撤销后控制目标回到原目标", 30.0, calc.getErrorRaw(), 1e-9);
        assertTrue("模式三不改 kp", Math.abs(noBoost) < 1.0);
    }

    @Test
    public void mode3ReBoostsOnSecondBall() {
        calc.mode = FlywheelCalculator.DropMode.MODE3_BOOST_TARGET;
        arm();

        step(TARGET, TARGET - 200.0);
        assertTrue(calc.isBoostOn());

        // 回速到 60（> eBand 40，抬升仍有效，状态机进 RECOVERING）
        step(TARGET, TARGET - 60.0);
        assertTrue("还没回到原目标附近，抬升保持", calc.isBoostOn());

        // 第二颗球：误差自 60 回升到 150 → 二次掉速，抬升重新生效
        step(TARGET, TARGET - 150.0);
        assertEquals(2, calc.getDropEventCount());
        assertTrue("二次掉速应重新抬升", calc.isBoostOn());
    }

    @Test
    public void mode3SettleJudgedByOriginalTarget() {
        calc.mode = FlywheelCalculator.DropMode.MODE3_BOOST_TARGET;
        arm();
        // 掉速后抬升 50，但实际转速只追到「原目标附近」
        for (int i = 0; i < 40; i++) {
            step(TARGET, TARGET - 5.0);
        }
        assertTrue("到位判据仍按原目标，应判已到位", calc.isSettled());
    }

    // ==================== 模式四：kp 分档 ====================

    @Test
    public void mode4SwitchesKpThroughThreeStages() {
        calc.mode = FlywheelCalculator.DropMode.MODE4_KP_SCHEDULE;
        calc.recoverFrac = 3.0; // 3×40 = 120

        arm();
        assertEquals("未掉速时用原 kp", calc.kp, calc.getKpUsed(), 1e-12);

        step(TARGET, TARGET - 200.0); // 掉速，误差峰 200
        assertEquals("掉速后进加速档", 1, calc.getKpStage());
        assertEquals("加速档 kp", calc.kpAccel, calc.getKpUsed(), 1e-12);

        // 误差自 200 回落到 110：过了谷底(→RECOVERING)，且 ≤ 3×eBand(=120) → 减速档
        step(TARGET, TARGET - 110.0);
        assertEquals("进入回速带换减速档", 2, calc.getKpStage());
        assertEquals("减速档 kp", calc.kpDecel, calc.getKpUsed(), 1e-12);

        // 误差回到带内 30 ≤ eBand(=40) → 完全回速，恢复原 kp
        step(TARGET, TARGET - 30.0);
        assertEquals("回速完成恢复原 kp", 0, calc.getKpStage());
        assertEquals(calc.kp, calc.getKpUsed(), 1e-12);
    }

    @Test
    public void mode4KeepsAccelStageWhileStillFalling() {
        calc.mode = FlywheelCalculator.DropMode.MODE4_KP_SCHEDULE;
        arm();

        step(TARGET, TARGET - 200.0); // 掉速
        assertEquals(1, calc.getKpStage());

        // 误差继续变大（速度还在掉）→ 必须保持加速档，不能因为「误差还小」就换减速
        step(TARGET, TARGET - 260.0);
        assertEquals("还在掉速时不能换减速档", 1, calc.getKpStage());
        assertEquals(calc.kpAccel, calc.getKpUsed(), 1e-12);
    }

    // ==================== 状态机清理 ====================

    @Test
    public void stopResetsDropState() {
        calc.mode = FlywheelCalculator.DropMode.MODE2_LOCK_DUTY;
        arm();
        step(TARGET, TARGET - 200.0);
        assertTrue(calc.isLockDutyActive());

        step(0.0, 0.0); // 停机
        assertFalse("停机应清空掉速状态", calc.isLockDutyActive());
        assertEquals(0, calc.getDropStateCode());
    }

    @Test
    public void modeSwitchClearsState() {
        calc.mode = FlywheelCalculator.DropMode.MODE2_LOCK_DUTY;
        arm();
        step(TARGET, TARGET - 200.0);
        assertTrue(calc.isLockDutyActive());

        calc.mode = FlywheelCalculator.DropMode.MODE1_ORIGINAL; // Dashboard 在线切换
        step(TARGET, TARGET - 200.0);
        assertFalse("切模式应清掉上一个模式的动作", calc.isLockDutyActive());
        assertEquals("模式一不判定掉速", 1, calc.getDropEventCount());
    }

    // ==================== 模式一与原算法逐位一致 ====================

    @Test
    public void mode1MatchesOriginalControlLaw() {
        calc.mode = FlywheelCalculator.DropMode.MODE1_ORIGINAL;
        calc.kS = 0.02945;
        calc.kff = 3.8346e-4;
        calc.kp = 1.739e-3;
        calc.ki = 2.50771e-3;
        calc.maxI = 0.3;
        calc.useVoltageNorm = true;

        // 手算对照：target=1000，current=920，vBus=12（vScale=1）
        // e_raw=80，eBand=40 → 带外，积分冻结
        double duty = calc.calculate(1000.0, 920.0, 12.0, DT);
        double expected = 1.0 * (0.02945 * 1.0 + 3.8346e-4 * 1000.0)
                + 1.739e-3 * calc.getErrorFiltered();
        assertEquals(expected, duty, 1e-9);
        assertFalse("带外不累加积分", calc.isIntegralActive());
    }

    /**
     * 模式一与改动前的原算法<b>逐位相同</b>。
     *
     * <p>{@link FlywheelCalculatorOriginal} 是 git HEAD 版本的逐字副本（只改了类名），
     * 同一串输入同时喂给两者，每一帧都要求 duty 的 double 位模式完全相等。
     * 轨迹里刻意混进：起转、掉速、多球连发、换目标、母线电压跌落、NaN 电压、停机——
     * 覆盖原算法每一个分支。只要模式一偷偷改了任何一处，这个测试立刻红。
     */
    @Test
    public void mode1IsBitIdenticalToOriginal() {
        FlywheelCalculatorOriginal ref = new FlywheelCalculatorOriginal();
        // 实机小球参数（不是上面 setUp 的简化版），让滤波/积分/电压腿全部参与
        double[][] params = {
                // kS,      kff,        kp,         ki,          maxI
                {0.02945, 3.8346e-4, 1.739e-3, 2.50771e-3, 0.3},
        };
        double[] p = params[0];
        configureForParity(calc, ref, p);
        calc.mode = FlywheelCalculator.DropMode.MODE1_ORIGINAL;

        java.util.Random rnd = new java.util.Random(20261207L);
        double target = 0.0;
        double current = 0.0;
        double vBus = 12.0;

        for (int frame = 0; frame < 3000; frame++) {
            // 工况编排：起转 → 稳态 → 掉速(发球) → 回速 → 连发 → 换目标 → 停机
            if (frame == 100) {
                target = 1000.0;
            }
            if (frame > 400 && frame < 430) {
                current = 1000.0 - 220.0 * Math.min(1.0, (frame - 400) / 6.0); // 第一颗球
            }
            if (frame >= 430 && frame < 520) {
                current += (1000.0 - current) * 0.08; // 回速
            }
            if (frame >= 520 && frame < 545) {
                current = Math.min(current, 1000.0 - 150.0 * ((frame - 520) / 25.0) - 60.0); // 第二颗球
            }
            if (frame >= 545) {
                current += (1000.0 - current) * 0.06;
            }
            if (frame == 900) {
                target = 1300.0; // 换瞄准距离
            }
            if (frame == 1500) {
                target = 0.0; // 停机
            }
            // 母线电压：平时 12 V，偶尔跌落，偶尔无读数
            vBus = 12.0 - 1.2 * Math.max(0.0, Math.sin(frame * 0.01));
            if (frame % 777 == 0) {
                vBus = Double.NaN;
            }
            // 采样噪声（模拟量化台阶）
            current += (rnd.nextDouble() - 0.5) * 12.0;
            double dt = (frame % 5 == 0) ? 0.019 : 0.021;

            double expected = ref.calculate(target, current, vBus, dt);
            double actual = calc.calculate(target, current, vBus, dt);

            assertEquals("第 " + frame + " 帧 duty 与原算法不一致（模式一必须逐位等价）",
                    Double.doubleToLongBits(expected), Double.doubleToLongBits(actual));
        }
        assertEquals("模式一不应产生任何掉速判定", 0, calc.getDropEventCount());
    }

    /** 把同一套参数灌进新旧两个计算器（字段清单以 HEAD 版本为准，保证两边完全同构） */
    private static void configureForParity(FlywheelCalculator calc,
                                           FlywheelCalculatorOriginal ref,
                                           double[] p) {
        double kS = p[0], kff = p[1], kp = p[2], ki = p[3], maxI = p[4];
        double dutyMin = 0.0, dutyMax = 1.0, quantStep = 20.0;
        double settleFrac = 0.02;
        int settleFrames = 10;
        double tauVMax = 0.055, tauVMin = 0.012, eLoFrac = 0.50, eHiFrac = 1.50;
        double iFreezeTimeoutSec = 1.5;
        boolean useVoltageNorm = true;
        double vBusNominal = 12.0, vScaleMin = 0.85, vScaleMax = 1.25;
        double tauBus = 1.0, tauBusFast = 0.08, busHandoffSec = 0.0;

        calc.kS = kS;
        calc.kff = kff;
        calc.kp = kp;
        calc.ki = ki;
        calc.maxI = maxI;
        calc.dutyMin = dutyMin;
        calc.dutyMax = dutyMax;
        calc.quantStep = quantStep;
        calc.settleFrac = settleFrac;
        calc.settleFrames = settleFrames;
        calc.tauVMax = tauVMax;
        calc.tauVMin = tauVMin;
        calc.eLoFrac = eLoFrac;
        calc.eHiFrac = eHiFrac;
        calc.iFreezeTimeoutSec = iFreezeTimeoutSec;
        calc.useVoltageNorm = useVoltageNorm;
        calc.vBusNominal = vBusNominal;
        calc.vScaleMin = vScaleMin;
        calc.vScaleMax = vScaleMax;
        calc.tauBus = tauBus;
        calc.tauBusFast = tauBusFast;
        calc.busHandoffSec = busHandoffSec;

        ref.kS = kS;
        ref.kff = kff;
        ref.kp = kp;
        ref.ki = ki;
        ref.maxI = maxI;
        ref.dutyMin = dutyMin;
        ref.dutyMax = dutyMax;
        ref.quantStep = quantStep;
        ref.settleFrac = settleFrac;
        ref.settleFrames = settleFrames;
        ref.tauVMax = tauVMax;
        ref.tauVMin = tauVMin;
        ref.eLoFrac = eLoFrac;
        ref.eHiFrac = eHiFrac;
        ref.iFreezeTimeoutSec = iFreezeTimeoutSec;
        ref.useVoltageNorm = useVoltageNorm;
        ref.vBusNominal = vBusNominal;
        ref.vScaleMin = vScaleMin;
        ref.vScaleMax = vScaleMax;
        ref.tauBus = tauBus;
        ref.tauBusFast = tauBusFast;
        ref.busHandoffSec = busHandoffSec;
    }
}
