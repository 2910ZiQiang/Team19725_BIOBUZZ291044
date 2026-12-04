package org.firstinspires.ftc.teamcode.utility.Shooter;

import java.util.Locale;

/**
 * 飞轮<b>转动惯量实时估计器</b>（纯计算类，无硬件依赖）。
 *
 * <p><b>它解决什么问题</b>：飞轮的转动惯量 J 决定「一发球掉多少速」「起转要多久」，
 * 但 J 不能直接测量。本类从日常运行的数据里（满占空比的加速段 + 稳态点）反算 J，
 * 无需额外器材、无需专门的标定动作，只要每帧喂
 * {@code (t, ω, duty, V, settled, target)} 就会自动积累。
 *
 * <h2>物理模型（tick 域，忽略电感 L）</h2>
 * <pre>
 *   电学：  i = (V·u − ke·ω) / R
 *   机械：  J·dω_rad/dt = Kt·i − B·ω − τ_c
 *   合并：  dω/dt = G·V·u − a1·ω − γ
 *           G  = Kt/(J·R)           [tick/s² per V]
 *           a1 = Kt·ke/(J·R) + B/J  [1/s]，τ_p = 1/a1
 *           γ  = τ_c/J              [tick/s²]
 * </pre>
 * 惯量从 G 反推，且 R 会被约掉：
 * <pre>
 *   J = q²·ke/(G·R) = q²·(ke/R)/G      q = tick/rad = 28/(2π)
 * </pre>
 * 电学回归直接给出斜率 {@code ke/R}，所以不必单独知道 R（R 的分散是本项目
 * 最不可靠的参数）。同一电机时更简单：
 * <pre>
 *   J/J_ref = G_ref/G                  （q、ke、R 全约掉）
 * </pre>
 * 比值法只依赖 G，是换轮检测最可靠的手段。
 *
 * <h2>为什么必须「多段联合 + 稳态点锚定」</h2>
 * <p>单段拟合会失败，三条都实测验证过：
 * <ol>
 *   <li>满占空比段的一阶解有三个未知量（渐近线 A、极点 a1、起点），而打枪恢复段
 *       只有 0.2~0.4 s、只涨 200 tick/s，短段上 A 与 a1 退化（实测逐段拟合的 τ
 *       分散达 49%，甚至落到搜索边界）。</li>
 *   <li>七次打枪的恢复段<b>起点都是 1560、终点都是 1780、duty 都是 1.000</b>，
 *       本质是同一个实验重复七遍，条件数极差。只用它们会把 J 高估 43%。</li>
 *   <li>真正有信息量的是<b>从静止起转</b>那一段（0→1700，跨 1700 tick/s）。
 *       单独用它，J 的误差只有 −2%。</li>
 * </ol>
 *
 * <h2>求解：用积分把问题化成线性最小二乘</h2>
 * <p>饱和段上 u 已知，稳态点给出约束（下式的下标 ss 指同一档位的稳态点）
 * <pre>
 *   0 = G·V_ss·u_ss − a1·ω_ss − γ     ⇒     γ = G·V_ss·u_ss − a1·ω_ss
 * </pre>
 * 代回对象方程，γ 被消掉：
 * <pre>
 *   dω/dt = G·(V·u − V_ss·u_ss) − a1·(ω − ω_ss)
 * </pre>
 * 记 {@code X = V·u − V_ss·u_ss}、{@code Y = ω − ω_ss}，两边在窗口 [t0,t1] 上积分：
 * <pre>
 *   ω(t1) − ω(t0) = G·∫X dt − a1·∫Y dt
 * </pre>
 * 对 (G, a1) 是<b>线性</b>的⇒ 闭式 2×2 解，无需网格搜索，也不会出现
 * 三参数同时自由拟合的病态（那样做实测会得到 a1 = −16 的荒谬解）。
 *
 * <p><b>为什么必须积分而不能逐点差分</b>：REV hub 的转速按 20 tick/s 量化，
 * 采样 22 ms，单点 dω/dt 的量化噪声高达 20/0.022 ≈ 909 tick/s²，而 1900 tick/s
 * 处真实加速度只有约 790 tick/s²，信噪比不到 1。积分窗口取 0.15 s 后噪声降到约 16%。
 *
 * <h2>为什么稳态点要按目标转速「分会话」</h2>
 * <p>起转段是 0→1600，对应的稳态点是 1600；后面打枪的恢复段是 1560→1780，
 * 对应的稳态点是 1900。<b>若把 1600 的段和 1900 的稳态点混进同一个方程，
 * {V_ss·u_ss, ω_ss} 就全错了</b>——实测 G 被压到 103，J 高估 2.5 倍。
 * 所以每个饱和段都记住自己当时的 target，求解时去取同档位的稳态点。
 *
 * <h2>用法</h2>
 * <pre>
 *   estimator.update(t, velocity, duty, vbus, settled, target);   // 每帧（极轻，只存缓冲）
 *   if (estimator.hasResult) {
 *       double J   = estimator.jAbs;      // kg·m²
 *       double rel = estimator.jRel;      // 相对参考轮
 *       double kp  = estimator.suggestKp(0.18);
 *       double ki  = estimator.suggestKi(0.18);
 *   }
 * </pre>
 * 求解只在<b>段结束且同档位稳态点就绪</b>时触发（每场几次），耗时约 1 ms。
 *
 * <p><b>自适应 PI 只需要 {@link #tauP} 与 {@link #kd}</b>，不需要 q/ke/R：
 * <pre>
 *   τ_cl = τ_p/(1 + kp·Kd)   ⇒   kp = (τ_p/τ_cl − 1)/Kd ,  ki = kp/τ_p
 * </pre>
 *
 * @see FlywheelCalculator 控制律
 * @see FlywheelParams 参数集
 */
public class InertiaEstimator {

    // ==================================================================================
    //  可调配置
    // ==================================================================================

    /** 判定「满占空比」的门限：duty ≥ 该值才采样。控制器限幅在 1.0，留浮点余量 */
    public double satDuty = 0.98;

    /** 单段最少采样点 */
    public int minSegPoints = 8;

    /** 单段最小转速行程 (tick/s)：行程太小则信噪比不够 */
    public double minDeltaOmega = 150.0;

    /**
     * 裁掉的低速段 (tick/s)：死区 + 静摩擦阶段不符合一阶模型。
     *
     * <p>实测依据（tools/tuning/out/big_2012/diag_spinup.py → diag_spinup.txt）：
     * 起转段 0→1420 里，把 ω 下限从 0 提到 400 tick/s，解出的 a1 从 1.385 变到
     * 1.248、G 从 288 变到 259.6（离线真值 1.210 / 259.4，J 误差从 +11% 降到 +0.1%）。
     * 再往上提到 1000 反而退化到 1.753，因为只剩 2 个积分窗、信息量不够。
     *
     * <p>物理原因：低速时齿槽转矩与静摩擦占主导，它们不随 ω 线性增长，
     * 却被强行塞进 {@code dω/dt = G·V·u − a1·ω − γ} 的 γ 里，把这块拉亏。
     * 400 tick/s 约为额定转速的 21%，在这之上摩擦已充分滑动。
     */
    public double trimOmega = 400.0;

    /** 稳态窗口帧数（约 0.8 s @ 45 Hz） */
    public int ssWindow = 36;

    /** 稳态窗口内转速标准差上限 (tick/s)：超过说明还没稳，不用这个稳态点 */
    public double ssMaxSd = 30.0;

    /** 积分窗口 (s)：把相邻采样累积到至少这么久再当作一个方程，压量化噪声 */
    public double intWinSec = 0.15;

    /**
     * 每段开头裁掉的时间 (s)。
     *
     * <p>球离开飞轮需要一段时间。在球还压在飞轮上的那几十毫秒里，
     * 飞轮正在被球抽走动能、转速仍在下降，而模型（u=1）却断言强烈加速，
     * 这一段是纯粹的模型违背。实测：不裁时同一段解出的 G 只有真值的 30%~70%，
     * 裁掉 60 ms 后回到 80%~130%。
     */
    public double skipSegStart = 0.06;

    /** 段级离群阈值：某段 RMS 残差超过中位段的这么多倍就丢掉该段 */
    public double segOutlierRatio = 3.0;

    /**
     * 是否让 a1 在迭代中跟着重解。
     *
     * <p>false 时把 a1 锁在阶段一（主段）给出的初值上，只解 G。
     * 实测：真实日志里 a1 的沿脊线自由度会把它推到 1.87（真值 1.21），
     * 而主段（从静止起转、行程 1400 tick/s）单独给出的 a1 最干净。
     */
    public boolean a1Follow = true;

    /**
     * 是否优先只用「从静止起转」的段。
     *
     * <p>从静止起转的段没有球压在飞轮上，没有被抽走动能的那几十毫秒，
     * 行程又有 1400+ tick/s，是整份日志里最干净的数据。
     * 实测：只用它 + 两个稳态点的比值，J 误差 1%；混入 7 个打枪恢复段后升到 16%。
     * 一旦日志里出现打枪（段首被球污染），就必须靠这个开关把它挡在外面。
     */
    public boolean preferRestSegs = true;

    /** 「从静止起转」的判定阈值 (tick/s)：段内最低转速低于它才算 */
    public double restOmega = 120.0;

    /** 上一轮求解中被跳过的「被打枪污染」段数（诊断用） */
    public int skippedPolluted = 0;

    /** 上一次求解实际采用的低速裁剪下限 (tick/s)，诊断用 */
    public double trimUsedLast = Double.NaN;

    /** 母线电压标称值 (V)：电压读数无效时的兜底 */
    public double vBusNominal = 12.0;

    // ---- 物理常数（离线辨识，见 doc/飞轮惯量反算与最优惯量分析_2026-11-30.md）----

    /** 每转编码器计数 (tick/rev) = 28 ⇒ q = 28/(2π) = 4.45634 tick/rad */
    public double ticksPerRev = 28.0;

    /** 反电动势常数 ke (V per tick/s)：电学回归 4.21e-3 */
    public double ke = 0.00421;

    /** 等效电阻 (Ω)：实测 1.10~1.61，分散主因电流零漂 */
    public double resistance = 1.18;

    /** 参考动态增益 G_ref (tick/s² per V)：big_2012 = 259.4，用于比值法 */
    public double gRef = 259.4;

    // ==================================================================================
    //  段缓冲（保留若干段，优先保留行程大的）
    // ==================================================================================

    private static final int NSEG = 6;
    private static final int CAP_SEG = 220;

    private final double[][] segT = new double[NSEG][CAP_SEG];
    private final double[][] segW = new double[NSEG][CAP_SEG];
    private final double[][] segV = new double[NSEG][CAP_SEG];
    private final double[][] segU = new double[NSEG][CAP_SEG];
    private final int[] segN = new int[NSEG];
    private final double[] segSpanArr = new double[NSEG];

    /** 该段当时的 target：用它去找同档位的稳态点 */
    private final double[] segTargetVal = new double[NSEG];
    private int segCount = 0;

    /** 积分窗口缓存：每条记录就是方程 dw = G·Sx − a1·Sy 的一个样本 */
    private static final int MAX_WIN = 256;
    private final int[] winSeg = new int[MAX_WIN];
    private final double[] winSx = new double[MAX_WIN];
    private final double[] winSy = new double[MAX_WIN];
    private final double[] winDw = new double[MAX_WIN];
    private final double[] winWt = new double[MAX_WIN];
    private int winCount = 0;

    /** 稳健拟合中本轮参与统计的段，以及各段的残差 RMS */
    private final boolean[] segIncluded = new boolean[NSEG];
    private final double[] segRms = new double[NSEG];

    /** 各段单独解出的 G（固定 a1 时），用于中位数仲裁 */
    private final double[] segRmsArr = new double[NSEG];
    private double cosThetaLast = 1.0;

    // ---- 诊断输出（只读，供 tuning OpMode / 测试台打印）----

    /** 已收进池子的饱和段数（诊断用；池满后不再增加） */
    public int getSegCount() {
        return segCount;
    }

    /** 阶段一（主段）给出的 a1 初值，失败时为 NaN */
    public double a1InitOut = Double.NaN;

    /** 阶段一（主段）给出的 G 初值，失败时为 NaN */
    public double gInitOut = Double.NaN;

    /** 各段参与最终拟合的标记（true=保留） */
    public final boolean[] segKeptOut = new boolean[NSEG];

    /** 各段残差 RMS (tick/s)，0 表示该段无有效窗口 */
    public final double[] segRmsOut = new double[NSEG];

    /** 各段单独解出的 G（固定最终 a1 时） */
    public final double[] segGOut = new double[NSEG];

    /** 主段下标 */
    public int mainSegOut = -1;

    /** 最终参与方程的窗口数 */
    public int keptWindows = 0;

    /**
     * 由两个稳态工况相减得到的比值 G/a1 = (ω₂−ω₁)/(V₂u₂−V₁u₁)。
     * NaN 表示只拿到一个稳态档，退化回二维拟合。
     */
    public double twoPointRatio = Double.NaN;

    /** 正在收集的段 */
    private final double[] curT = new double[CAP_SEG];
    private final double[] curW = new double[CAP_SEG];
    private final double[] curV = new double[CAP_SEG];
    private final double[] curU = new double[CAP_SEG];
    private int curN = 0;
    private boolean collecting = false;

    private double lastTargetSeen = 0;

    /** 本次实际用到的积分窗口个数 */
    private int lastPairs = 0;

    // ==================================================================================
    //  稳态点：按目标转速分会话
    // ==================================================================================

    private static final int SES_N = 6;
    private static final int SS_CAP = 64;

    private final double[] sesTarget = new double[SES_N];
    private final double[][] sesW = new double[SES_N][SS_CAP];
    private final double[][] sesU = new double[SES_N][SS_CAP];
    private final double[][] sesV = new double[SES_N][SS_CAP];
    private final int[] sesHead = new int[SES_N];
    private final int[] sesCnt = new int[SES_N];

    /** 会话均值 */
    private final double[] sesWm = new double[SES_N];
    private final double[] sesUm = new double[SES_N];
    private final double[] sesVm = new double[SES_N];
    private final double[] sesSd = new double[SES_N];
    private final boolean[] sesValid = new boolean[SES_N];

    /** 该会话下还有段没解过 */
    private final boolean[] sesDirty = new boolean[SES_N];

    {
        for (int i = 0; i < SES_N; i++) sesTarget[i] = Double.NaN;
    }

    // ==================================================================================
    //  输出
    // ==================================================================================

    /** 是否已有一次成功的估计 */
    public boolean hasResult = false;

    /** 机械极点 a1 (1/s) */
    public double a1 = 0;

    /** 机械时间常数 τ_p = 1/a1 (s) */
    public double tauP = 0;

    /** 满占空比渐近线 A = (G·V−γ)/a1 (tick/s)：这台机器满油门能跑多快 */
    public double omegaInf = 0;

    /** 动态增益 G (tick/s² per V) */
    public double gainG = 0;

    /** 稳态增益 Kd = G·V_ss/a1 (tick/s per duty) */
    public double kd = 0;

    /** 库仑项 γ (tick/s²) */
    public double gamma = 0;

    /** 相对惯量 J/J_ref = G_ref/G */
    public double jRel = 0;

    /** 绝对惯量 J (kg·m²) = q²·(ke/R)/G */
    public double jAbs = 0;

    /** 置信度 [0,1] */
    public double confidence = 0;

    /** 拟合决定系数 R² */
    public double r2 = 0;

    /** 本次用到的最长段行程 (tick/s) */
    public double segSpan = 0;

    /** 本次用到的积分窗口个数 */
    public int usedPairs = 0;

    /** 是否含有「从静止起转」段（高信息量） */
    public boolean fromSpinUp = false;

    /** 最近一次失败原因 */
    public String lastReject = "";

    /** 成功次数 */
    public int okCount = 0;

    /** 丢弃次数 */
    public int rejectCount = 0;

    // ==================================================================================
    //  外部喂数据
    // ==================================================================================

    /**
     * 每帧调用一次。内部维护饱和段与稳态窗口，条件满足时自动求解。
     *
     * @param t       时间戳 (s)，单调递增
     * @param omega   转速 (tick/s)，用编码器原始读数，<b>不要</b>传滤波后的值
     * @param duty    上一帧实际下发的占空比 [0,1]
     * @param vbus    母线电压 (V)，无效传 {@link Double#NaN}
     * @param settled 控制器的「到位」标志
     * @param target  目标转速 (tick/s)，0 表示停转
     * @return 本次是否产生了新的有效估计
     */
    public boolean update(double t, double omega, double duty, double vbus,
                          boolean settled, double target) {
        lastTargetSeen = target;

        // ---- 估一下帧间隔（遥测/OpMode 都不传 dt，用它把「秒」换成「帧」）----
        if (lastT > 0) {
            double dt = t - lastT;
            if (dt > 0.004 && dt < 0.25) lastDtGuess = dt;
        }
        lastT = t;

        // ---- 停转：不采稳态（避免把静止当成稳态点），也不采饱和段 ----
        if (target <= 1.0) {
            if (collecting) {
                collecting = false;
                if (closeSegment()) markDirty(target);
                curN = 0;
            }
            qsN = 0;
            qsND = 0;
            quasiNow = false;
            return maybeSolve(target, t);
        }

        // ---- 准稳态判据（不依赖控制器的 settled 标志）----
        // 控制器的 settled 要求 |e| 连续 10 帧落在 ±eBand 内；大惯量时环路增益小、
        // 末段爬升很慢，这个标志会反复闪烁（实测 k=3 时整个序列只闪了 1 次），
        // 于是稳态会话永远攒不满、估计器无解。这里改用「看转速本身是否已经不动」：
        // 最近 0.8 s 内转速 (max−min) 不超过 4 个量化台阶、均值已进入目标 ±3%，
        // 且占空比在这 0.8 s 内也不再单向漂移（转速先到、占空比后到，见 dutySteady）。
        // 这三档门限都是用真实稳态数据标定出来的，见各字段的 javadoc。
        pushQuasi(omega);
        pushQuasiD(duty);
        boolean speedOk = quasiSteady(target);
        boolean dutyOk = dutySteady();
        if (speedOk && !dutyOk) {
            quasiWhy = String.format(Locale.US, "占空比还在收敛 (趋势 %.4f > %.4f)",
                    dutyTrendLast, quasiDutyDrift);
        }
        boolean quasi = speedOk && dutyOk;
        quasiNow = quasi;

        // ---- 稳态窗口 ----
        // 只用估计器自己的准稳态判断，不看控制器的 settled：settled 是「刚入死区」
        // 的一瞬间，之后立刻清零，用来触发稳态采样会只收到寥寥几帧。
        //
        // 母线电压无效时不能直接丢掉稳态点：台架上若一个 VoltageSensor 都没配
        // （getBusVoltage() 返回 NaN），这道门就会让稳态窗口永远空着、阶段 2 永久卡死，
        // 而现场看到的只是「一直没结果」。这里退回标称电压继续采，代价只是
        // sesVm 略微失真（它只影响 γ 与 ω_inf，不影响 J —— J 只由 G 与 ke/R 决定）。
        double vUse = (!Double.isNaN(vbus) && vbus > 6.0) ? vbus : vBusNominal;
        if (quasi) {
            pushSteady(target, omega, duty, vUse);
            // 解出过一次之后不能就此冻结：稳态窗口还在继续攒，第二档的稳态点
            // 往往比第一档晚到很久，冻结会把「只有一个稳态点」时算出的差结果
            // 当成最终答案（实测 k=0.5 时正好卡在这个坑里）。
            // 这里按节流重新标记，让解随数据累积持续刷新。
            if (t - lastSolveT >= resolveEverySec) {
                markDirty(target);
            }
        }

        // ---- 饱和段收集 ----
        if (duty >= satDuty) {
            if (!collecting) {
                collecting = true;
                curN = 0;
            }
            if (curN < CAP_SEG) {
                curT[curN] = t;
                curW[curN] = omega;
                curV[curN] = vbus;
                curU[curN] = duty;
                curN++;
            }
        } else if (collecting) {
            collecting = false;
            if (closeSegment()) markDirty(target);
            curN = 0;
        }

        return maybeSolve(target, t);
    }

    // ==================================================================================
    //  准稳态判据：只看转速是否已经不动，不看控制器标志
    // ==================================================================================

    /** 准稳态观察窗口 (s) */
    public double quasiWinSec = 0.8;

    /**
     * 窗口内 (max−min) 允许的量化台阶数。
     *
     * <p>实测（tools/tuning/out/big_2012/quasi_calib2.py → quasi_calib2.txt）：四个样本的
     * 真稳态 0.8 s 窗内转速极差中位是 40~60 tick/s，即 2~3 个台阶；而门限取 2.5 个台阶时
     * 通过率只有 0~3.5%。取 4.0 后通过率 78%~100%。控制器自身的死区
     * {@code eBand = max(2·quant, 0.02·ω*)} 在 1600 档就是 40 tick/s（2 个台阶），
     * 所以 4 个台阶已经和「控制器认为到位了」同量级，再严就是自欺。
     */
    public double quasiBandSteps = 4.0;

    /**
     * 均值允许偏离目标的比例。
     *
     * <p>曾用 3%，但三倍惯量下测到的「稳态点」占空比偏高 4.7%（0.6731 vs 真值 0.6428），
     * 导致两点相减得到的比值从 214 漂到 295、J 低估 19%，所以一度收到 2%。
     *
     * <p>但 2% 比控制器自己的死区还窄（1600 档 eBand=40 tick/s 是 2.5%），等于要求
     * 「比到位更到位」。实测真稳态窗的均值偏差中位只有 0.07%~0.18%，2% 与 3% 对
     * 稳态数据几乎没有区别；真正卡死的是占空比那道门（见 {@link #quasiDutyDrift}）。
     * 故回到 3%：既不会把爬升段当成稳态（爬升段偏差动辄 10% 以上），也不会把
     * 正常的死区内抖动挡在外面。
     */
    public double quasiTolFrac = 0.03;

    private static final int QS_N = 48;
    private final double[] qsW = new double[QS_N];
    private int qsN = 0;
    private int qsHead = 0;
    private final double[] qsD = new double[QS_N];
    private int qsND = 0;
    private int qsHeadD = 0;

    /** 上一帧到这一帧的 dt (s)，用于把秒换成帧数 */
    private double lastDtGuess = 0.02;

    /** 上一帧的时间戳 (s) */
    private double lastT = -1;

    /** 上一次成功求解的时间戳 (s) */
    private double lastSolveT = -1e9;

    /**
     * 有解之后的重解节流 (s)。
     *
     * <p>估计不是一次性的：第二个稳态点往往比第一个晚到很久，段池也会不断换血。
     * 解出一次就冻结，会把「只有一个稳态点」时算出的差结果当成最终答案。
     * 0.3 s 一次在 45 Hz 的循环里约每 13 帧一次，开销可以忽略。
     */
    public double resolveEverySec = 0.3;

    /** 编码器量化台阶 (tick/s)，用于准稳态判据 */
    public double quantStepGuess = 20.0;

    private void pushQuasi(double w) {
        qsW[qsHead] = w;
        qsHead = (qsHead + 1) % QS_N;
        if (qsN < QS_N) qsN++;
    }

    private void pushQuasiD(double u) {
        qsD[qsHeadD] = u;
        qsHeadD = (qsHeadD + 1) % QS_N;
        if (qsND < QS_N) qsND++;
    }

    /**
     * 占空比在观察窗口内的「趋势」上限：窗口后半均值与前半均值之差（占空比单位）。
     *
     * <p><b>为什么不用极差 (max−min)</b>：实测四个样本的真稳态（不含打枪）0.8 s 窗，
     * 占空比极差中位就有 0.0200~0.0403、p90 到 0.0718，而换档后 PI 收敛期的漂移
     * 约 0.065 —— 两者只差 1.4~2.7 倍，任何单一门限要么误杀真稳态、要么把半路
     * 占空比当稳态。这正是 Tune6.8 卡在阶段 2 的直接原因：设 0.010 时真稳态窗
     * 通过率只有 0~3.5%，{@code dutySteady()} 恒假 ⇒ {@code pushSteady} 从不执行
     * ⇒ {@code sesCnt} 永远到不了 {@code ssWindow} ⇒ {@code steadyReady()} 恒假
     * ⇒ 序列只能等 {@code maxWaitSec} 超时才推进。
     *
     * <p><b>趋势判据为什么可行</b>：把窗口对半切，比较前后半均值。零均值的量化抖动
     * 在两次平均里互相抵消（实测真稳态中位 0.0020~0.0040），而 PI 尚未收敛时的
     * 单调漂移几乎全部保留。区分度从 1.4~2.7 倍拉到 5~10 倍。
     *
     * <p>默认 0.008 时四个样本、全部档位的真稳态窗通过率 78%~99%。
     */
    public double quasiDutyDrift = 0.008;

    /**
     * 占空比是否也已经不再漂移（趋势判据，见 {@link #quasiDutyDrift}）。
     *
     * <p>转速先到、占空比后到：PI 的积分项要等误差完全衰减才停止变化。三倍惯量下
     * 实测转速在第 2.5 s 就稳住 1600，占空比却还要 3 s 才从 0.7296 降到 0.6644
     * （同档真值 0.6428）。用半路的占空比当稳态点，两点比值偏高 20%、J 低估 14%。
     *
     * <p>这里不要求它「准」——准是 {@link #quasiTolFrac} 管的事；只要求它在这个窗口
     * 里不再单向变化，说明 PI 已经收敛。
     */
    /**
     * 上一次 {@link #dutySteady()} 算出的占空比趋势值（后半均值−前半均值），诊断用。
     */
    public double dutyTrendLast = Double.NaN;

    private boolean dutySteady() {
        int need = (int) Math.ceil(quasiWinSec / Math.max(1e-3, lastDtGuess));
        need = Math.max(4, Math.min(QS_N - 1, need));
        if (qsND < need) return false;
        int half = need / 2;
        if (half < 2) return true;
        double early = 0;
        for (int k = 1; k <= half; k++) {
            early += qsD[(qsHeadD - k + QS_N) % QS_N];
        }
        double late = 0;
        for (int k = half + 1; k <= need; k++) {
            late += qsD[(qsHeadD - k + QS_N) % QS_N];
        }
        early /= half;
        late /= (need - half);
        dutyTrendLast = Math.abs(late - early);
        return dutyTrendLast <= quasiDutyDrift;
    }

    /**
     * 最近一帧的准稳态判断结果。
     *
     * <p>给外部的自动序列用：控制器自己的 {@code settled} 在带恒速策略时可能一直不亮，
     * 但「转速已经不动了」这件事本身足以作为「可以换下一档」的依据。
     */
    public boolean quasiNow = false;

    /**
     * 「为什么还不是准稳态」的人话说明（遥测用）。
     *
     * <p>调参现场最怕的就是「卡住但不知道卡在哪」。四道门任一不过都会在这里留下
     * 一句可以直接照做的提示，例如 {@code "转速还在动 240 > 80 (4.0 台阶)"}。
     */
    public String quasiWhy = "";

    /**
     * @return 最近 {@link #quasiWinSec} 内转速是否已经「不动了」，且均值到达目标附近。
     */
    private boolean quasiSteady(double target) {
        if (target <= 1.0) return false;
        int need = (int) Math.ceil(quasiWinSec / Math.max(1e-3, lastDtGuess));
        need = Math.max(4, Math.min(QS_N - 1, need));
        if (qsN < need) {
            quasiWhy = String.format(Locale.US, "窗口未填满 %d/%d 帧", qsN, need);
            return false;
        }
        double mn = Double.MAX_VALUE, mx = -Double.MAX_VALUE, sum = 0;
        for (int k = 1; k <= need; k++) {
            double v = qsW[(qsHead - k + QS_N) % QS_N];
            if (v < mn) mn = v;
            if (v > mx) mx = v;
            sum += v;
        }
        double mean = sum / need;
        if ((mx - mn) > quasiBandSteps * quantStepGuess) {
            quasiWhy = String.format(Locale.US, "转速还在动 %.0f > %.0f (%.1f 台阶)",
                    mx - mn, quasiBandSteps * quantStepGuess, quasiBandSteps);
            return false;
        }
        if (Math.abs(mean - target) > quasiTolFrac * target) {
            quasiWhy = String.format(Locale.US, "转速未到 target %.0f (偏 %+.0f, 容差 %.0f)",
                    mean, mean - target, quasiTolFrac * target);
            return false;
        }
        quasiWhy = "ok";
        return true;
    }

    /**
     * 若同档位有脏段且稳态点已就绪，就解一次。
     *
     * <p>不能在「段刚结束」时立刻解：起转段结束的瞬间还没 settle，
     * 同档位的稳态点尚不存在（这正是 v2 的一个坑）。
     */
    private boolean maybeSolve(double target, double t) {
        int si = findSession(target, false);
        if (si < 0 || !sesDirty[si] || !sesValid[si] || sesSd[si] > ssMaxSd) {
            return false;
        }
        sesDirty[si] = false;
        boolean ok = solve();
        if (!ok) {
            // 解不出来不算「解过了」，下一帧稳态点更新后再试
            sesDirty[si] = true;
        } else {
            lastSolveT = t;
        }
        return ok;
    }

    private void markDirty(double target) {
        int si = findSession(target, true);
        if (si >= 0) sesDirty[si] = true;
    }

    /** 直接喂一个已知稳态点（跳过自动窗口），用于离线复核 */
    public void setSteadyPoint(double omegaSS, double dutySS, double vbusSS) {
        setSteadyPoint(omegaSS, omegaSS, dutySS, vbusSS);
    }

    /** 直接喂一个已知稳态点，并指定它属于哪个目标转速 */
    public void setSteadyPoint(double target, double omegaSS, double dutySS, double vbusSS) {
        int si = findSession(target, true);
        if (si < 0) return;
        sesTarget[si] = target;
        sesCnt[si] = Math.max(sesCnt[si], 1);
        sesHead[si] = 0;
        sesW[si][0] = omegaSS;
        sesU[si][0] = dutySS;
        sesV[si][0] = vbusSS;
        sesWm[si] = omegaSS;
        sesUm[si] = dutySS;
        sesVm[si] = vbusSS;
        sesSd[si] = 0;
        sesValid[si] = true;
    }

    /** 清空全部状态（换飞轮、换电池后调用） */
    public void reset() {
        curN = 0;
        collecting = false;
        segCount = 0;
        for (int i = 0; i < NSEG; i++) {
            segN[i] = 0;
            segSpanArr[i] = 0;
            segTargetVal[i] = 0;
        }
        for (int i = 0; i < SES_N; i++) {
            sesTarget[i] = Double.NaN;
            sesCnt[i] = 0;
            sesHead[i] = 0;
            sesValid[i] = false;
            sesDirty[i] = false;
            sesWm[i] = sesUm[i] = sesVm[i] = sesSd[i] = 0;
        }
        hasResult = false;
        lastReject = "";
        okCount = 0;
        rejectCount = 0;
    }

    // ==================================================================================
    //  段管理
    // ==================================================================================

    /**
     * 把刚结束的饱和段并入段池。
     *
     * <p>段池满时，若新段行程比池里最小的那个还大，就替换它。这样「从静止起转」
     * 这种大行程段不会被后续一堆 220 tick/s 的打枪恢复段挤掉。
     *
     * @return 是否真的收进了段池
     */
    private boolean closeSegment() {
        if (curN < minSegPoints) {
            return false;
        }
        double wmin = Double.MAX_VALUE, wmax = -Double.MAX_VALUE;
        for (int k = 0; k < curN; k++) {
            if (curW[k] < wmin) wmin = curW[k];
            if (curW[k] > wmax) wmax = curW[k];
        }
        double span = wmax - wmin;
        if (span < minDeltaOmega) {
            return false;
        }

        int slot;
        if (segCount < NSEG) {
            slot = segCount++;
        } else {
            int worst = 0;
            for (int i = 1; i < NSEG; i++) {
                if (segSpanArr[i] < segSpanArr[worst]) worst = i;
            }
            if (span <= segSpanArr[worst]) {
                return false;
            }
            slot = worst;
        }

        int m = Math.min(curN, CAP_SEG);
        System.arraycopy(curT, 0, segT[slot], 0, m);
        System.arraycopy(curW, 0, segW[slot], 0, m);
        System.arraycopy(curV, 0, segV[slot], 0, m);
        System.arraycopy(curU, 0, segU[slot], 0, m);
        segN[slot] = m;
        segSpanArr[slot] = span;
        segTargetVal[slot] = lastTargetSeen;
        return true;
    }

    // ==================================================================================
    //  求解
    // ==================================================================================

    /**
     * 组织积分窗口：每条记录就是方程 {@code dw = G·Sx − a1·Sy} 的一个样本。
     *
     * @param skipPolluted 是否跳过被球污染的段（段内最低转速 ≥ {@link #restOmega}）
     * @param trim         低速裁剪下限 (tick/s)
     */
    private void buildWindows(boolean skipPolluted, double trim) {
        winCount = 0;
        skippedPolluted = 0;
        for (int s = 0; s < segCount; s++) {
            int n = segN[s];
            if (n < 2) continue;
            if (skipPolluted && minWof(s) >= restOmega) { skippedPolluted++; continue; }
            int si = findSession(segTargetVal[s], false);
            if (si < 0 || !sesValid[si] || sesSd[si] > ssMaxSd) continue;

            double ssW = sesWm[si];
            double xref = sesVm[si] * sesUm[si];
            double fallbackV = meanV(s);
            double tStart = segT[s][0];

            // 段首裁剪：球还在轮上抽动能的那几十毫秒里转速仍在下降，
            // 而模型断言 u=1 会强烈加速，这是纯模型违背，必须跳过。
            int kStart = 0;
            while (kStart < n - 2 && segT[s][kStart] - tStart < skipSegStart) kStart++;

            for (int k0 = kStart; k0 < n - 1; ) {
                int k1 = k0 + 1;
                while (k1 < n - 1 && segT[s][k1] - segT[s][k0] < intWinSec) k1++;
                double sx = 0, sy = 0;
                boolean ok = segT[s][k1] > segT[s][k0];
                if (ok) {
                    for (int k = k0; k < k1; k++) {
                        double dt = segT[s][k + 1] - segT[s][k];
                        if (dt <= 0) { ok = false; break; }
                        double v0 = segV[s][k];
                        if (Double.isNaN(v0) || v0 <= 6.0) v0 = fallbackV;
                        double v1 = segV[s][k + 1];
                        if (Double.isNaN(v1) || v1 <= 6.0) v1 = v0;
                        sx += 0.5 * ((v0 * segU[s][k] - xref) + (v1 * segU[s][k + 1] - xref)) * dt;
                        sy += 0.5 * ((segW[s][k] - ssW) + (segW[s][k + 1] - ssW)) * dt;
                    }
                }
                if (ok && Math.min(segW[s][k0], segW[s][k1]) >= trim && winCount < MAX_WIN) {
                    double dw = segW[s][k1] - segW[s][k0];
                    winSeg[winCount] = s;
                    winSx[winCount] = sx;
                    winSy[winCount] = sy;
                    winDw[winCount] = dw;
                    // 量化台阶 ±20 tick/s 与窗口 Δω 无关 ⇒ 相对信息量 ∝ Δω²
                    winWt[winCount] = Math.max(1.0, dw * dw);
                    winCount++;
                }
                k0 = k1;
            }
        }
    }

    private boolean solve() {
        if (segCount == 0) {
            return false;
        }

        // ---- 组织积分窗口：每条记录就是方程 dw = G·Sx − a1·Sy 的一个样本 ----
        winCount = 0;
        int used = 0;
        int usedSeg = 0;

        // ---- 段筛选：优先只用「从静止起转」的干净段 ----
        //  打枪恢复段的段首被球污染（球还压在轮上抽动能），而且 7 次打枪的起点终点
        //  几乎完全相同，等于同一个实验重复 7 遍，条件数极差。
        //  只要日志里存在起转段，就把它挡住；没有起转段时才退而用恢复段。
        boolean hasRestSeg = false;
        for (int s = 0; s < segCount; s++) {
            if (segN[s] >= 2 && minWof(s) < restOmega) { hasRestSeg = true; break; }
        }
        boolean skipPolluted = preferRestSegs && hasRestSeg;
        skippedPolluted = 0;

        // 低速裁剪带自适应降级：trimOmega=400 能让真实起转段精确回到真值，
        // 但轻惯量下 0→目标只要 0.42 s，ω>400 的部分根本凑不出 2 个积分窗
        // （实测 k=0.5 时只剩 1 个窗、直接无解）。所以按 400/250/120/60/0 逐级放宽，
        // 取第一个能凑够窗口的档位。宁可少裁一点，也不能整份日志无解。
        double[] trimLadder = {trimOmega, 250.0, 120.0, 60.0, 0.0};
        double trimUsed = trimOmega;
        for (int li = 0; li < trimLadder.length; li++) {
            buildWindows(skipPolluted, trimLadder[li]);
            trimUsed = trimLadder[li];
            if (winCount >= 3) break;
        }
        trimUsedLast = trimUsed;
        lastPairs = winCount;

        if (winCount < 2) {
            reject("可用积分窗口不足 (" + winCount + "), trim=" + String.format(Locale.US, "%.0f", trimUsed));
            return false;
        }

        // ---- 稳健两阶段拟合 ----
        //  阶段一：只用行程最大的段（典型是「从静止起转」）定 a1。
        //          单段内 G 与 a1 会沿脊线退化，但那一段的行程远大于打枪恢复段，
        //          方向信息最干净；这里先取出它的 (G, a1) 做种子。
        //  阶段二：固定候选 a1，在全部保留段上求 G 的加权解，选「段内 G 中位数
        //          与残差同时合理」的那个 a1。行程加权保证大行程段主导。
        int mainSeg = 0;
        for (int s = 1; s < segCount; s++) {
            if (segSpanArr[s] > segSpanArr[mainSeg]) mainSeg = s;
        }
        for (int s = 0; s < segCount; s++) {
            segIncluded[s] = true;
            segRms[s] = 0;
        }

        // ---- 先用全部窗口求一次普通解，作为候选与共线性检查的基准 ----
        double sxx = 0, sxy = 0, syy = 0, rxx = 0, ryy = 0;
        for (int i = 0; i < winCount; i++) {
            double w = winWt[i];
            sxx += w * winSx[i] * winSx[i];
            sxy += w * winSx[i] * winSy[i];
            syy += w * winSy[i] * winSy[i];
            rxx += w * winSx[i] * winDw[i];
            ryy += w * winSy[i] * winDw[i];
        }

        double norm = Math.sqrt(sxx * syy);
        if (norm < 1e-12) {
            reject("积分为零");
            return false;
        }
        double cosTheta = Math.abs(sxy) / norm;
        cosThetaLast = cosTheta;
        if (cosTheta > 0.99999) {
            reject(String.format(Locale.US, "Sx/Sy 共线 (cos=%.6f)", cosTheta));
            return false;
        }

        // ==================================================================================
        //  稳健拟合
        //  问题背景：一次打枪恢复段只有 200 tick/s 行程，且 7 次打枪的起点终点几乎相同
        //  （同一个实验重复 7 遍），条件数极差；实测逐段解出的隐含 G 从 17 到 412 不等。
        //  单段内 Sx 与 Sy 近乎共线（一条轨迹而已），G 与 a1 沿脊线退化 ——
        //  实测只用主段（从静止起转、行程 1400）会解出 a1=1.894（真值 1.21）。
        //  真正能切开这个退化的，是「两个不同档位的稳态点」：
        //      G·V₁·u₁ − a1·ω₁ = γ
        //      G·V₂·u₂ − a1·ω₂ = γ
        //  相减消掉 γ，得比值
        //      R = G/a1 = (ω₂ − ω₁)/(V₂u₂ − V₁u₁)
        //  于是每段方程 dw = G·Sx − a1·Sy 化成一维：
        //      dw = a1·(R·Sx − Sy)
        //  只剩 a1 一个未知量，段均分（SEG_MEAN）也能正常做。
        // ==================================================================================

        double gOverA1 = Double.NaN;
        int sesA = -1, sesB = -1;
        for (int i = 0; i < SES_N; i++) {
            if (!sesValid[i] || sesSd[i] > ssMaxSd) continue;
            for (int j = i + 1; j < SES_N; j++) {
                if (!sesValid[j] || sesSd[j] > ssMaxSd) continue;
                double x1 = sesVm[i] * sesUm[i];
                double x2 = sesVm[j] * sesUm[j];
                double dx = x2 - x1;
                double dw = sesWm[j] - sesWm[i];
                // 两个工况要真的分开：电压·占空比之差和转速之差都得够大
                if (Math.abs(dx) < 0.25 || Math.abs(dw) < 150.0) continue;
                double r = dw / dx;
                if (!(r > 30.0 && r < 2000.0)) continue;
                if (Double.isNaN(gOverA1)) {
                    gOverA1 = r;
                    sesA = i;
                    sesB = j;
                }
            }
        }
        twoPointRatio = gOverA1;

        double a1Init, gInit;
        boolean haveRatio = !Double.isNaN(gOverA1);

        if (haveRatio) {
            // ---- 有比值：一维拟合 a1 ----
            double num = 0, den = 0;
            for (int i = 0; i < winCount; i++) {
                double z = gOverA1 * winSx[i] - winSy[i];
                num += winWt[i] * z * winDw[i];
                den += winWt[i] * z * z;
            }
            a1Init = den > 1e-12 ? num / den : Double.NaN;
            gInit = a1Init * gOverA1;
        } else {
            // ---- 只有一个稳态点：退回主段 2×2 ----
            a1Init = Double.NaN;
            gInit = Double.NaN;
        }
        // 主段退化时退回全部窗口的普通解
        if (!(gInit > 0) || !(a1Init > 0.05 && a1Init < 8.0)) {
            double det = sxx * syy - sxy * sxy;
            if (Math.abs(det) > 1e-12) {
                gInit = (syy * rxx - sxy * ryy) / det;
                a1Init = (sxy * rxx - sxx * ryy) / det;
            }
        }
        if (!(gInit > 0) || !(a1Init > 0.05 && a1Init < 8.0)) {
            reject(String.format(Locale.US, "初值非物理 (G=%.1f a1=%.3f)", gInit, a1Init));
            return false;
        }
        a1InitOut = a1Init;
        gInitOut = gInit;
        mainSegOut = mainSeg;

        // ---- 阶段二：交替最小二乘 + 按段剔离群 ----
        double G = gInit;
        double a1 = a1Init;
        for (int iter = 0; iter < 4; iter++) {
            // (a) 给定 a1 时按段求各自的 G_s 与残差 RMS
            double rmsMed = 0;
            int nz = 0;
            for (int s = 0; s < segCount; s++) {
                segRms[s] = 0;
                double ssG = 0, ssSx2 = 0, ssE = 0;
                int c = 0;
                for (int i = 0; i < winCount; i++) {
                    if (winSeg[i] != s) continue;
                    ssSx2 += winWt[i] * winSx[i] * winSx[i];
                    ssG += winWt[i] * winSx[i] * (winDw[i] + a1 * winSy[i]);
                    double e = winDw[i] - (G * winSx[i] - a1 * winSy[i]);
                    ssE += e * e;
                    c++;
                }
                if (c > 0) {
                    segRms[s] = Math.sqrt(ssE / c);
                    segRmsArr[s] = ssSx2 > 1e-12 ? ssG / ssSx2 : 0;
                } else {
                    segRmsArr[s] = 0;
                }
            }
            double[] tmp = new double[NSEG];
            for (int s = 0; s < segCount; s++) {
                if (segRms[s] > 0) tmp[nz++] = segRms[s];
            }
            if (nz == 0) {
                reject("无有效段");
                return false;
            }
            java.util.Arrays.sort(tmp, 0, nz);
            rmsMed = tmp[nz / 2];

            // (b) 按「段残差是否远超中位段」决定该段是否参与
            double thr = rmsMed * segOutlierRatio;
            int kept = 0;
            for (int s = 0; s < segCount; s++) {
                segIncluded[s] = segRms[s] > 0 && segRms[s] <= thr;
                if (segIncluded[s]) kept++;
            }
            // 若剔得太狠（说明中位段本身也很差），保留残差最小的一半
            if (kept == 0 || (nz >= 3 && kept < 2)) {
                for (int s = 0; s < segCount; s++) {
                    segIncluded[s] = false;
                }
                int need = Math.max(1, nz / 2);
                for (int j = 0; j < need; j++) {
                    int best = -1;
                    for (int s = 0; s < segCount; s++) {
                        if (segRms[s] <= 0 || segIncluded[s]) continue;
                        if (best < 0 || segRms[s] < segRms[best]) best = s;
                    }
                    if (best >= 0) segIncluded[best] = true;
                }
            }

            // (c) 在保留段上重解
            if (haveRatio) {
                // 一维：dw = a1·(R·Sx − Sy)
                double num2 = 0, den2 = 0;
                for (int i = 0; i < winCount; i++) {
                    if (!segIncluded[winSeg[i]]) continue;
                    double z = gOverA1 * winSx[i] - winSy[i];
                    num2 += winWt[i] * z * winDw[i];
                    den2 += winWt[i] * z * z;
                }
                if (den2 > 1e-12) a1 = num2 / den2;
                G = a1 * gOverA1;
            } else {
                double nSx2 = 0, nG = 0, nSy2 = 0, nA1 = 0;
                for (int i = 0; i < winCount; i++) {
                    if (!segIncluded[winSeg[i]]) continue;
                    double w = winWt[i];
                    nSx2 += w * winSx[i] * winSx[i];
                    nG += w * winSx[i] * (winDw[i] + a1 * winSy[i]);
                    nSy2 += w * winSy[i] * winSy[i];
                    nA1 += w * winSy[i] * (G * winSx[i] - winDw[i]);
                }
                if (nSx2 > 1e-12) G = nG / nSx2;
                if (a1Follow && nSy2 > 1e-12) a1 = nA1 / nSy2;
            }
            if (!(G > 0) || !(a1 > 0)) {
                reject(String.format(Locale.US, "迭代解非物理 (G=%.1f a1=%.3f)", G, a1));
                return false;
            }
        }

        // ---- 物理边界 ----
        if (G < 5.0 || G > 5000.0) {
            reject(String.format(Locale.US, "G 越界 (%.1f)", G));
            return false;
        }
        if (a1 < 0.05 || a1 > 8.0) {
            reject(String.format(Locale.US, "a1 越界 (%.3f)", a1));
            return false;
        }

        // ---- SSE / R²（只用保留段）----
        double sse = 0, sst = 0, ybar = 0;
        int cnt = 0;
        for (int s = 0; s < segCount; s++) {
            if (!segIncluded[s]) continue;
            for (int k = 0; k < segN[s]; k++) {
                ybar += segW[s][k];
                cnt++;
            }
        }
        ybar = cnt > 0 ? ybar / cnt : 0;
        int usedKept = 0;
        for (int i = 0; i < winCount; i++) {
            if (!segIncluded[winSeg[i]]) continue;
            double e = winDw[i] - (G * winSx[i] - a1 * winSy[i]);
            sse += e * e;
            sst += winDw[i] * winDw[i];
            usedKept++;
        }
        double r2v = sst > 1e-9 ? 1.0 - sse / sst : 0.0;
        if (r2v < 0) r2v = 0;
        if (r2v > 1) r2v = 1;
        used = usedKept;
        lastPairs = usedKept;
        keptWindows = usedKept;
        for (int s = 0; s < NSEG; s++) {
            segKeptOut[s] = segIncluded[s];
            segRmsOut[s] = segRms[s];
            segGOut[s] = segRmsArr[s];
        }

        // ---- 输出：用最近用到的那个稳态点折算 Kd / γ / ω_inf ----
        int refSes = -1;
        for (int s = segCount - 1; s >= 0; s--) {
            int si = findSession(segTargetVal[s], false);
            if (si >= 0 && sesValid[si]) { refSes = si; break; }
        }
        if (refSes < 0) return false;
        double ssWr = sesWm[refSes];
        double ssUr = sesUm[refSes];
        double ssVr = sesVm[refSes];

        double q = ticksPerRev / (2.0 * Math.PI);
        this.a1 = a1;
        this.tauP = 1.0 / a1;
        this.gainG = G;
        this.kd = G * ssVr / a1;
        this.gamma = G * (ssVr * ssUr) - a1 * ssWr;
        this.omegaInf = (G * ssVr - this.gamma) / a1;
        this.jRel = gRef / G;
        this.jAbs = q * q * (ke / resistance) / G;
        this.r2 = r2v;
        this.usedPairs = used;
        this.segSpan = 0;
        this.fromSpinUp = false;
        boolean anySeg = false;
        for (int s = 0; s < segCount; s++) {
            if (segSpanArr[s] > this.segSpan) this.segSpan = segSpanArr[s];
            if (minWof(s) < 200.0) this.fromSpinUp = true;
            anySeg = true;
        }
        if (!anySeg) return false;

        double spanScore = Math.min(1.0, this.segSpan / 900.0);
        double r2Score = Math.max(0.0, Math.min(1.0, (r2v - 0.90) / 0.09));
        double spinBonus = this.fromSpinUp ? 1.0 : 0.45;
        double condBonus = Math.max(0.0, Math.min(1.0, (0.9999 - cosTheta) / 0.05));
        this.confidence = (r2Score * 0.4 + spanScore * 0.4 + condBonus * 0.2) * spinBonus;
        this.hasResult = true;
        this.lastReject = "";
        this.okCount++;
        return true;
    }

    private double minWof(int s) {
        double w = Double.MAX_VALUE;
        for (int k = 0; k < segN[s]; k++) {
            if (segW[s][k] < w) w = segW[s][k];
        }
        return w;
    }

    private double meanV(int s) {
        double a = 0;
        int c = 0;
        for (int k = 0; k < segN[s]; k++) {
            if (!Double.isNaN(segV[s][k]) && segV[s][k] > 6.0) {
                a += segV[s][k];
                c++;
            }
        }
        return c > 0 ? a / c : vBusNominal;
    }

    // ==================================================================================
    //  稳态会话
    // ==================================================================================

    /**
     * 按目标转速找（或分配）一个会话。
     *
     * @param create false 时只查不建
     * @return 会话下标，找不到返回 −1
     */
    private int findSession(double target, boolean create) {
        for (int i = 0; i < SES_N; i++) {
            if (!Double.isNaN(sesTarget[i]) && Math.abs(sesTarget[i] - target) < 5.0) {
                return i;
            }
        }
        if (!create) return -1;
        for (int i = 0; i < SES_N; i++) {
            if (Double.isNaN(sesTarget[i])) {
                sesTarget[i] = target;
                sesCnt[i] = 0;
                sesHead[i] = 0;
                sesValid[i] = false;
                sesDirty[i] = false;
                return i;
            }
        }
        // 全会话都占满：挑样本最少的那个丢
        int worst = 0;
        for (int i = 1; i < SES_N; i++) {
            if (sesCnt[i] < sesCnt[worst]) worst = i;
        }
        sesTarget[worst] = target;
        sesCnt[worst] = 0;
        sesHead[worst] = 0;
        sesValid[worst] = false;
        sesDirty[worst] = false;
        return worst;
    }

    private void pushSteady(double target, double w, double u, double v) {
        int si = findSession(target, true);
        if (si < 0) return;
        sesW[si][sesHead[si]] = w;
        sesU[si][sesHead[si]] = u;
        sesV[si][sesHead[si]] = v;
        sesHead[si] = (sesHead[si] + 1) % SS_CAP;
        if (sesCnt[si] < SS_CAP) sesCnt[si]++;

        int cnt = Math.min(sesCnt[si], ssWindow);
        if (cnt < 3) {
            sesValid[si] = false;
            return;
        }
        double a = 0, b = 0, c = 0;
        for (int k = 1; k <= cnt; k++) {
            int i = (sesHead[si] - k + SS_CAP) % SS_CAP;
            a += sesW[si][i];
            b += sesU[si][i];
            c += sesV[si][i];
        }
        sesWm[si] = a / cnt;
        sesUm[si] = b / cnt;
        sesVm[si] = c / cnt;

        double vr = 0;
        for (int k = 1; k <= cnt; k++) {
            int i = (sesHead[si] - k + SS_CAP) % SS_CAP;
            double d = sesW[si][i] - sesWm[si];
            vr += d * d;
        }
        sesSd[si] = Math.sqrt(vr / cnt);
        sesValid[si] = true;
    }

    private void reject(String why) {
        lastReject = why;
        rejectCount++;
    }

    // ==================================================================================
    //  派生：自适应 PI
    // ==================================================================================

    /**
     * 按目标闭环时间常数反解 kp。
     *
     * <p>一阶对象 + 纯 P 的闭环为 {@code kp·Kd/(τ_p s + 1 + kp·Kd)}，故
     * <pre>
     *   τ_cl = τ_p/(1 + kp·Kd)   ⇒   kp = (τ_p/τ_cl − 1)/Kd
     * </pre>
     * 注意常用的 {@code τ_cl ≈ 1/(kp·Kd)} 只是 kp·Kd ≫ 1 时的近似，
     * 用它设计会把增益算大（实测：按 0.20 s 设计，实际跑在 0.135 s）。
     *
     * @param tauClTarget 目标闭环时间常数 (s)，建议 0.15~0.25
     * @return kp (duty per tick/s)，未就绪或目标不合理时返回 0
     */
    public double suggestKp(double tauClTarget) {
        if (!hasResult || kd <= 1e-6 || tauClTarget <= 0) return 0;
        if (tauClTarget >= tauP) return 0;
        return (tauP / tauClTarget - 1.0) / kd;
    }

    /**
     * 按「抵消极点」给 ki：{@code ki = kp/τ_p} 把对象极点与误差极点对消，
     * 闭环退化成无过冲的一阶。
     */
    public double suggestKi(double tauClTarget) {
        double kp = suggestKp(tauClTarget);
        return (kp <= 0) ? 0 : kp / tauP;
    }

    /**
     * @return 各稳态会话的摘要（诊断用），格式 {@code "tgt=1600 w=1599.4 u=0.6329 V=12.52 sd=11.0 ok"}
     */
    public String steadySummary() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < SES_N; i++) {
            if (Double.isNaN(sesTarget[i])) continue;
            if (sb.length() > 0) sb.append(" | ");
            sb.append(String.format(Locale.US, "tgt=%.0f n=%d w=%.1f u=%.4f V=%.2f sd=%.1f %s",
                    sesTarget[i], sesCnt[i], sesWm[i], sesUm[i], sesVm[i], sesSd[i],
                    sesValid[i] ? "ok" : "pending"));
        }
        return sb.length() == 0 ? "(no steady session)" : sb.toString();
    }

    /**
     * 某个目标档位的稳态点是否已经攒够（可以直接用来定两点比值）。
     *
     * <p>自动序列换档时必须问这个，而不是问控制器的 {@code isSettled()}：
     * {@code isSettled()} 只在「误差刚进入死区、连续 {@code settleFrames} 帧」的那一刻为真，
     * 之后误差若因负载抖动出带就立刻清零。实测大惯量下它第一次为真的那一帧就换档，
     * 稳态窗口只收到 1 帧（n=1、均值还是 0），后面第二档算两点比值时直接无解。
     *
     * @param target 目标转速 (tick/s)
     * @return 该档位的稳态点已攒够且离散度可接受
     */
    public boolean steadyReady(double target) {
        int si = findSession(target, false);
        if (si < 0) return false;
        return sesValid[si] && sesSd[si] <= ssMaxSd && sesCnt[si] >= ssWindow;
    }

    /**
     * 某个目标档位距离「稳态点可用」还差什么（人话，遥测用）。
     *
     * <p>{@link #steadyReady} 只说「行/不行」，现场卡住时看不出是「帧数不够」
     * 还是「抖得厉害」。这里把两者的实际数字报出来。
     *
     * @param target 目标转速 (tick/s)
     * @return 例如 {@code "n=12/36 sd=8.6/30"} 或 {@code "ok"} 或 {@code "该档位还没采到点"}
     */
    public String steadyWhy(double target) {
        int si = findSession(target, false);
        if (si < 0) return "该档位还没采到点 (四道门未过: " + quasiWhy + ")";
        return String.format(Locale.US, "n=%d/%d sd=%.1f/%.0f %s",
                Math.min(sesCnt[si], ssWindow), ssWindow, sesSd[si], ssMaxSd,
                steadyReady(target) ? "ok" : "");
    }

    /** @return 单行摘要（遥测/日志用） */
    public String summary() {
        if (!hasResult) {
            return String.format(Locale.US, "J: no estimate yet (seg=%d ok=%d rej=%d %s)",
                    segCount, okCount, rejectCount, lastReject);
        }
        return String.format(Locale.US,
                "J=%.3e kgm2 (x%.2f)  G=%.1f  a1=%.3f  tau_p=%.3f s  Kd=%.0f  R2=%.4f  conf=%.2f%s",
                jAbs, jRel, gainG, a1, tauP, kd, r2, confidence,
                fromSpinUp ? "  [spin-up]" : "");
    }
}
