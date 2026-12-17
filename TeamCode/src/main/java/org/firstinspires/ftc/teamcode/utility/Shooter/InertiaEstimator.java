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

    /**
     * 稳态窗口的<b>物理时长</b> (s)。
     *
     * <p>以前只按帧数取窗（{@code ssWindow=36} 帧），这在 45 Hz 的台架日志上正好 0.8 s，
     * 但机器人 Dashboard 导出只有 13 Hz，于是 36 帧变成 2.7 s —— 窗口一开始就横跨了
     * 「还在爬升」和「已经稳住」两段。实测两份 AimModelCalibration 日志（12.8 / 13.3 Hz）
     * 都栽在这里。改成按时间取窗后，两种采样率拿到的是同一个物理时长。
     */
    public double ssWinSec = 0.8;

    /** 稳态窗口帧数下限（45 Hz 时 {@link #ssWinSec} 正好对应 36 帧） */
    public int ssWindow = 36;

    /**
     * 稳态窗口内转速标准差上限 (tick/s)：超过说明还没稳，不用这个稳态点。
     *
     * <p>45 Hz 台架日志的真稳态 sd 中位是 8.7~13.1；13 Hz 的机器人日志是 33~35
     * （采样稀疏，每个样本更像瞬时值）。取 40 让两种日志都能通过，
     * 同时仍能挡住「还在爬升」的假稳态（那时 sd 是 60~200）。
     */
    public double ssMaxSd = 40.0;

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

    // ---- 物理路线（单段退化时的第三条路，见 solvePhysicsPath）----

    /**
     * 物理路线的开关。
     *
     * <p>为什么还需要第三条路：滑行配对需要滑行段，两点比值需要两个档位的稳态点。
     * 真实日志里既没有滑行、又只跑一个档位时（打枪测试就是这种），前两条路都拿不到
     * 解，程序只能退回单段的 2×2 —— 而单段轨迹里 Sx 与 Sy 近似共线，2×2 会解出
     * 物理上不可能的阻尼（实测 β=a1−G·ke 出现 −0.13 与 +1.29 两种）。
     *
     * <p>这条路不放弃一阶模型，只是把「β 必须落在 [0, betaMax]」这个硬约束
     * 加进求解：沿退化脊线扫描 a1，每个 a1 用一维最小二乘闭式定出 G，再按
     * β 是否物理可容许筛一遍。这不改变数据拟合，只是把不可能的解剔掉。
     */
    public boolean usePhysicsPath = true;

    /**
     * 机械阻尼上限 (1/s)。
     *
     * <p>β = a1 − G·ke 是纯机械的轴承 + 皮带 + 空气阻尼，只占 a1 的 6%~15%
     * （四样本实测 0.085~0.213，对应 a1 的 6%/10%/12%/15%）。超过 0.45 就不是
     * 「轴承和皮带」了，而是把模型没写进去的东西（球压轮、齿槽、滤波滞后）塞给了
     * 阻尼项。用它当上限能把退化解挡住。
     */
    public double betaMax = 0.45;

    /**
     * 库仑型摩擦加速度项 γ 的下限 (tick/s²)，物理上应 &gt;= 0。
     *
     * <p>γ 是静摩擦 + 齿槽转矩 + 预紧折算出来的常数减速度，它只能阻碍转动，
     * 不可能凭空给飞轮加速。等价形式是前馈常数 {@code kS = γ/(G·V) >= 0}
     * —— 也就是「零转速时需要的占空比不能是负的」。
     *
     * <p>为什么光有 β 约束不够（2026-12-08 small 加配重日志 08_00_44）：
     * 那条日志只有一段起转段、七个挤在 200 tick/s 里的档位，求解器给出
     * {@code G=78.9, a1=0.725}（β=0.379 合法、R²=0.9992 很漂亮），可代回
     * 稳态方程 {@code γ = G·V·u_ss − a1·ω_ss} 之后，七个档位全是 −411 ~ −472。
     * 少了这条约束，求解器就停在一个「β 合法、γ 非法」的点上，因为它在
     * 爬升段拟合得更好看。代价是 a1 偏大 1.5~1.8 倍，{@code ki = kp/tau_p}
     * 跟着偏大 62%（kp 只依赖 G，所以只差 8%）。
     *
     * <p>会不会误伤正确解：把历史四份日志的离线真值代进同一不等式
     * {@code a1/G <= V·u/w}，余量分别是 +5.6% / +9.2% / +4.6% / +9.7%，
     * 全部通过。所以这条约束挡的是非法解，不是好解。
     */
    public double gammaMin = 0.0;

    /** 最近一次物理路线用到的 a1 (诊断用)，解失败时覆盖为最后一次尝试值 */
    public double physicsA1 = Double.NaN;

    /** 最近一次物理路线用到的 G (诊断用) */
    public double physicsG = Double.NaN;

    // ---- 滑行/油门「等长窗配对差分」（主路线，见 solveCoastPair）----

    /** 滑行判定：占空比低于此值且转速仍高于 {@link #coastMinOmega} */
    public double coastDutyMax = 0.02;

    /** 滑行判定：转速下限 (tick/s)，太低时齿槽转矩占主导、模型不成立 */
    public double coastMinOmega = 300.0;

    /**
     * 配对的时间邻近容差 (s)。
     *
     * <p>等长配对能让 γ 项精确相消，但前提是<b>两窗之间 γ 没变</b>。
     * 预热使摩擦按 1%/s 缓慢下滑，隔 100 s 的两个窗就等于各带了 100% 的偏差；
     * 隔几秒则几乎无差。所以滑行窗与油门窗必须挨着 —— 标定序列正是
     * 「滑行 1.2 s → 满油门 1.5 s」连着跑。
     */
    public double pairGapSec = 5.0;

    /** 配对的两窗时长允许的相对差（等长才能让 γ·T 相消） */
    public double pairDurTolFrac = 0.25;

    /**
     * 配对的两窗平均占空比之差下限。
     *
     * <p>这是精度的直接决定量：两窗激励差 {@code du} 越小，同样的占空比误差被放得越大。
     * 实测 big_2012 两稳态点 du=0.123 ⇒ 放大 8.1 倍；A(08:06) du=0.0375 ⇒ 26.7 倍，
     * 于是 J/Jref 从 1.15 一路跑到 1.51。滑行窗 u≈0、油门窗 u≈1，du≈1，放大 ≈1 倍。
     */
    public double pairMinDutyDiff = 0.12;

    /**
     * 分组统计的组大小（每组窗口数）。真实日志实测：全局一次解与分组中位能差 10%，
     * 而逐组解的 IQR 是 14%~93% —— 分组的意义就是让这个 IQR 暴露出来。
     */
    public int groupWinCount = 8;

    /**
     * 组间离散度门限：{@code IQR/中位} 超过它判为不可信（不输出解）。
     *
     * <p>取代原先拍脑袋的 {@code conf}：一个数字好看与否不重要，
     * 「各组到底一致不一致」才是能不能用的判据。
     */
    public double iqrRejectFrac = 0.15;

    /**
     * 两点配对的「新鲜度」容差 (s)。
     *
     * <p>老路线用两个稳态点相减 {@code R = G/a1 = (ω₂−ω₁)/(V₂u₂−V₁u₁)}，
     * 而稳态窗口只被当前 target 喂：切档之后旧的永久冻结。于是分子分母里
     * 一个是「现在」、一个是「刚才」，任何历史漂移都被原样搬进去。
     * 实测同一份 big_2012：早窗 R=257.2（J=0.83）、晚窗 R=205.1（J=1.05），
     * 26% 的差异完全来自取样时刻。这里拒绝一老一新的配对。
     *
     * <p>取 12 s 而不是 3 s：给了折返协议之后（{@code 1000→1900→滑行→1000}），
     * 两档的取样时刻天然只差一个折返周期（8~12 s），3 s 会把正常流程也挡掉；
     * 而「done 之后一直跑」那种一老一新的配对相隔是上百秒，12 s 仍能挡住。
     */
    public double pairFreshSec = 12.0;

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

    /** 上次求解用到的「滑行/油门」等长配对数 */
    public int pairCountOut = 0;

    /** 分组解的组数（每组 {@link #groupWinCount} 个配对） */
    public int groupCount = 0;

    /**
     * 分组解的相对四分位距 {@code IQR/中位}。
     *
     * <p>这是本估计器真正的质量指标：真实日志实测 14%~93%，
     * 超过 {@link #iqrRejectFrac} 说明各组给出的惯量互相矛盾，解不可用。
     */
    public double groupIqrFrac = Double.NaN;

    /** 本次解是否来自「滑行/油门等长配对」路线（对历史漂移免疫的那条） */
    public boolean fromCoastPair = false;

    /** 本次解是否来自「物理路线」（β = a1 − G·ke 落在 [0, betaMax] 的单段解） */
    public boolean fromPhysics = false;

    /** 本次解反推出的机械阻尼 β = a1 − G·ke (1/s)，物理路线之外也可能被填 */
    public double betaOut = Double.NaN;

    /** 正在收集的段 */
    private final double[] curT = new double[CAP_SEG];
    private final double[] curW = new double[CAP_SEG];
    private final double[] curV = new double[CAP_SEG];
    private final double[] curU = new double[CAP_SEG];
    private int curN = 0;
    private boolean collecting = false;

    /**
     * 滑行窗缓存（等长配对的主数据源之一）。
     *
     * <p>滑行段的每一次「积一个窗口」都存下来，等后面的满油门段来配对。
     * 两窗时长相等 ⇒ {@code ∫γ dt} 的积分区间长度相同 ⇒ 相减时 γ 精确相消，
     * 与 γ 当时是多少、有没有在漂，完全无关。这是本类里唯一对「历史漂移」
     * 免疫的路子（见 solveCoastPair 的推导）。
     */
    private static final int CAP_COAST = 128;
    private final double[] cstT0 = new double[CAP_COAST];
    private final double[] cstT1 = new double[CAP_COAST];
    private final double[] cstDw = new double[CAP_COAST];
    private final double[] cstSu = new double[CAP_COAST];
    private final double[] cstSw = new double[CAP_COAST];
    private final double[] cstUmean = new double[CAP_COAST];
    private int coastCount = 0;

    /** 满油门窗缓存（由 buildWindows 顺带填充，供配对用） */
    private static final int CAP_ACC = 512;
    private final double[] accT0 = new double[CAP_ACC];
    private final double[] accT1 = new double[CAP_ACC];
    private final double[] accDw = new double[CAP_ACC];
    private final double[] accSu = new double[CAP_ACC];
    private final double[] accSw = new double[CAP_ACC];
    private final double[] accUmean = new double[CAP_ACC];
    private int accCount = 0;

    /** 上次求解用到的配对数 */
    private int pairCount = 0;

    /** 是否走了等长配对路线（诊断用） */
    public boolean hasCoastPair = false;

    /** 配对路线相关的拒绝原因（诊断用） */
    private String lastPairReject = "";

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

    /**
     * 该会话<b>最近一次收样的时刻</b> (s)。
     *
     * <p>这是「done 之后 J 一直往下掉」的直接解药。稳态窗口只被当前 target 喂，
     * 切档之后旧会话就永久冻结；而两点比值 {@code (ω₂−ω₁)/(V₂u₂−V₁u₁)} 是把
     * 「现在」减「刚才」，历史漂移（预热让摩擦变小）会被原样搬进分母。
     * 实测同一份 big_2012：早窗 R=257.2、晚窗 R=205.1，J 从 0.83 跑到 1.05（26%）。
     * 有了时间戳就能拒绝「一老一新」的配对，见 {@link #pairFreshSec}。
     */
    private final double[] sesStamp = new double[SES_N];

    {
        for (int i = 0; i < SES_N; i++) sesStamp[i] = Double.NaN;
    }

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
            // 停转指令正是「滑行」的开始：占空比归零、飞轮靠惯性自由减速。
            // 这里必须先收滑行窗再 return，否则配对路线永远没有滑行数据。
            double vIdle = (!Double.isNaN(vbus) && vbus > 6.0) ? vbus : vBusNominal;
            collectCoast(t, omega, duty, vIdle);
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
        // 满占空比时的「转速不动」不能当稳态点：那不是闭环找到了平衡，
        // 而是飞轮已经顶到当前电压能给的最高转速（ω_inf）。它的占空比是 1.0、
        // 转速由母线电压决定，与「这一档的稳态工作点」毫无关系，一旦混进
        // sesUm/sesWm，两点比值就被拉偏。开环满油门段（InertiaTuner 的 phase 5）
        // 转速升到接近目标时会正好满足准稳态的转速条件，必须在这里挡住。
        if (quasi && duty < satDuty) {
            pushSteady(target, omega, duty, vUse, t);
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

        // ---- 滑行窗收集（等长配对的主路线，见 solveCoastPair）----
        collectCoast(t, omega, duty, vUse);

        return maybeSolve(target, t);
    }

    // ==================================================================================
    //  滑行窗：与满油门窗等长配对，γ 项精确相消
    // ==================================================================================

    /** 滑行窗时长 (s)。与 {@link #intWinSec} 同一量级即可，太短则量化噪声占主导 */
    public double coastWinSec = 0.30;

    private double cfT0 = Double.NaN;
    private double cfSu = 0, cfSw = 0, cfU = 0;
    private double cfW0 = Double.NaN;
    private double cfLastT = Double.NaN;
    private double cfLastW = Double.NaN;

    /**
     * 滑行累积。占空比已经归零、飞轮靠惯性自由减速的那一段。
     *
     * <p>这一段的物理最干净：{@code u=0}，电机不再出力，只剩摩擦与反电动势，
     * 而且没有任何球压在轮上。把它切成与后面满油门段等长的窗口，
     * 两个窗口相减时 {@code ∫γ dt} 因为积分区间等长而<b>精确抵消</b> ——
     * 这一步把「预热导致摩擦缓慢下滑」这个最麻烦的系统误差整个删掉了。
     */
    private void collectCoast(double t, double omega, double duty, double vuse) {
        boolean isCoast = duty <= coastDutyMax && omega >= coastMinOmega && omega > 0;
        if (!isCoast) {
            if (!Double.isNaN(cfT0)) closeCoast();
            cfT0 = Double.NaN;
            cfW0 = Double.NaN;
            cfLastT = Double.NaN;
            cfLastW = Double.NaN;
            return;
        }
        if (Double.isNaN(cfT0)) {
            cfT0 = t;
            cfW0 = omega;
            cfSu = 0;
            cfSw = 0;
            cfU = 0;
            cfLastT = t;
            cfLastW = omega;
            return;
        }
        double dt = t - cfLastT;
        if (dt > 0) {
            if (Double.isNaN(vuse) || vuse <= 6.0) vuse = vBusNominal;
            cfSu += 0.5 * (0 + 0) * dt;                       // u≡0，这一项其实恒为 0
            cfSw += 0.5 * (cfLastW + omega) * dt;
            cfU += 0.5 * (0 + 0) * dt;
        }
        cfLastT = t;
        cfLastW = omega;
        if (t - cfT0 >= coastWinSec) closeCoast();
    }

    private void closeCoast() {
        if (Double.isNaN(cfT0) || Double.isNaN(cfLastT)) return;
        double dur = cfLastT - cfT0;
        if (dur < 0.6 * coastWinSec) {
            cfT0 = Double.NaN;
            return;
        }
        double dw = cfLastW - cfW0;
        if (coastCount < CAP_COAST) {
            int i = coastCount++;
            cstT0[i] = cfT0;
            cstT1[i] = cfLastT;
            cstDw[i] = dw;
            cstSu[i] = cfSu;
            cstSw[i] = cfSw;
            cstUmean[i] = dur > 0 ? cfU / dur : 0;
        }
        // 滚动：下一窗从这一窗的末尾接着开始
        cfT0 = cfLastT;
        cfW0 = cfLastW;
        cfSu = 0;
        cfSw = 0;
        cfU = 0;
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
            sesStamp[i] = Double.NaN;
            sesWm[i] = sesUm[i] = sesVm[i] = sesSd[i] = 0;
        }
        coastCount = 0;
        accCount = 0;
        pairCount = 0;
        hasCoastPair = false;
        lastPairReject = "";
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

    /**
     * 把所有饱和段切成与滑行窗等长的「油门窗」，攒进配对池。
     *
     * <p>与 {@link #buildWindows} 的三点不同，都是为了配对路线能成立：
     * <ul>
     *   <li><b>不做任何筛选</b>——既不看 {@code skipPolluted} 也不看 {@code trim}，
     *       因为配对靠两窗相减，不靠单窗的绝对精度；</li>
     *   <li>攒的是<b>原始积分</b> {@code ∫V·u dt} 与 {@code ∫ω dt}，不减稳态参考
     *       （滑行窗那边 u≡0，减了参考就没法同口径相减）；</li>
     *   <li>段首照样裁掉 {@link #skipSegStart}：球压在轮上的那几十毫秒里转速仍在下降，
     *       与模型不兼容，会让配对出来的 G 系统性偏小。</li>
     * </ul>
     */
    private void buildAccPool() {
        accCount = 0;
        for (int s = 0; s < segCount; s++) {
            int n = segN[s];
            if (n < 2) continue;
            double fallbackV = meanV(s);
            double tStart = segT[s][0];
            int kStart = 0;
            while (kStart < n - 2 && segT[s][kStart] - tStart < skipSegStart) kStart++;
            for (int k0 = kStart; k0 < n - 1; ) {
                int k1 = k0 + 1;
                // 必须用 coastWinSec 而不是 intWinSec：配对的前提是两窗等长。油门窗按
                // 0.15 s 切、滑行窗按 0.30 s 切的话，时长差 50% 直接超过
                // pairDurTolFrac(0.25)，tryCoastPair 会把每一对都拒掉。
                while (k1 < n - 1 && segT[s][k1] - segT[s][k0] < coastWinSec) k1++;
                if (segT[s][k1] <= segT[s][k0]) break;
                double rawSu = 0, rawSw = 0;
                boolean ok = true;
                for (int k = k0; k < k1; k++) {
                    double dt = segT[s][k + 1] - segT[s][k];
                    if (dt <= 0) { ok = false; break; }
                    double v0 = segV[s][k];
                    if (Double.isNaN(v0) || v0 <= 6.0) v0 = fallbackV;
                    double v1 = segV[s][k + 1];
                    if (Double.isNaN(v1) || v1 <= 6.0) v1 = v0;
                    rawSu += 0.5 * (v0 * segU[s][k] + v1 * segU[s][k + 1]) * dt;
                    rawSw += 0.5 * (segW[s][k] + segW[s][k + 1]) * dt;
                }
                double dur = segT[s][k1] - segT[s][k0];
                if (ok && dur > 0 && accCount < CAP_ACC) {
                    int i = accCount++;
                    accT0[i] = segT[s][k0];
                    accT1[i] = segT[s][k1];
                    accDw[i] = segW[s][k1] - segW[s][k0];
                    accSu[i] = rawSu;
                    accSw[i] = rawSw;
                    accUmean[i] = rawSu / (dur * fallbackV);
                }
                k0 = k1;
            }
        }
    }

    /** 分组统计的最多组数 */
    private static final int MAX_GRP = 64;

    /** 等长配对的最多对数（防止 128×512 组合把循环拖死） */
    private static final int MAX_PPAIR = 400;

    private double grpG = Double.NaN;
    private double grpA1 = Double.NaN;
    private double pairG = Double.NaN;
    private double pairA1 = Double.NaN;
    private double pairR2 = 0;
    private double pairCos = 1;
    private int pairN = 0;

    /** 上一次求解时滑行窗 / 油门窗的可用个数（诊断用） */
    public int coastWinCount = 0;
    public int accWinCount = 0;

    /** 上一次等长配对被拒的原因（诊断用） */
    public String pairRejectOut = "";

    private boolean solve() {
        if (segCount == 0 && coastCount == 0) {
            return false;
        }

        // ---- 组织积分窗口：每条记录就是方程 dw = G·Sx − a1·Sy 的一个样本 ----
        winCount = 0;
        accCount = 0;
        int used = 0;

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

        double G, a1, r2v, cosTheta = 1.0;
        int usedKept = 0;
        fromCoastPair = false;
        fromPhysics = false;
        betaOut = Double.NaN;
        gammaGateUsed = false;
        physicsGamma = Double.NaN;
        pairCountOut = 0;
        groupCount = 0;
        groupIqrFrac = Double.NaN;
        hasCoastPair = false;

        // =============================================================================
        //  主路线：滑行窗 × 满油门窗 等长配对
        //  两窗等长 ⇒ ∫γdt 的积分区间长度相同 ⇒ 相减时 γ 项<b>精确相消</b>，
        //  与 γ 当时是多少、有没有随预热漂移完全无关。这条路线只用 duty + 转速，
        //  不需要电流、不需要母线电压、也不需要 kff。
        //  实测（tools/tuning/out/big_2012/rt_better.py）：推荐协议 45 Hz 1.08~1.10、
        //  13 Hz 0.99~1.02（真值 1.000），而旧的两点比值路线在 13 Hz 上跑到 1.20~1.21。
        // =============================================================================
        if (tryCoastPair()) {
            G = pairG;
            a1 = pairA1;
            r2v = pairR2;
            cosTheta = pairCos;
            usedKept = pairN;
            fromCoastPair = true;
            pairCountOut = pairN;
            hasCoastPair = true;
        } else if (solveSegmentPath()) {
            G = segG;
            a1 = segA1;
            r2v = segR2;
            cosTheta = segCos;
            usedKept = segUsed;
            // 没有两点比值时，单段 2×2 是退化的（Sx/Sy 近似共线），解出的
            // (G, a1) 只是沿脊线随便落的一点，可能给出物理上不可能的阻尼
            // （实测 small_2016 解出 β=1.296，真值 2.52，误差 43.7%）。
            // 这条路改用带 β 物理约束的扫描解；有比值时 2×2 是良态的，不动它。
            //
            // 物理路线也失败时不能退回那个退化解 —— 它是负摩擦或超大阻尼，
            // 宁可报「无解」让上层继续等数据，也不能把不可信的 J 刷到遥测上。
            if (!haveRatioFlag && usePhysicsPath) {
                if (!solvePhysicsPath()) {
                    return false;
                }
                G = physG;
                a1 = physA1;
                r2v = physR2;
                cosTheta = physCos;
                usedKept = physN;
                fromPhysics = true;
            }
        } else if (usePhysicsPath && solvePhysicsPath()) {
            G = physG;
            a1 = physA1;
            r2v = physR2;
            cosTheta = physCos;
            usedKept = physN;
            fromPhysics = true;
        } else {
            return false;
        }

        // ---- 物理边界 ----
        if (!(G > 0) || G < 5.0 || G > 5000.0) {
            reject(String.format(Locale.US, "G 越界 (%.1f)", G));
            return false;
        }
        if (!(a1 > 0) || a1 < 0.05 || a1 > 8.0) {
            reject(String.format(Locale.US, "a1 越界 (%.3f)", a1));
            return false;
        }

        // ---- 输出：用最近用到的那个稳态点折算 Kd / γ / ω_inf ----
        //  J 只由 G 决定（J/Jref = gRef/G、J = q²·(ke/R)/G），所以即使还没有稳态点，
        //  惯量也能给出来；Kd/γ/ω_inf 没有稳态点时为 NaN。
        int refSes = -1;
        for (int s = segCount - 1; s >= 0; s--) {
            int si = findSession(segTargetVal[s], false);
            if (si >= 0 && sesValid[si]) { refSes = si; break; }
        }
        if (refSes < 0) {
            for (int i = 0; i < SES_N; i++) {
                if (sesValid[i]) { refSes = i; break; }
            }
        }
        double ssWr = Double.NaN, ssUr = Double.NaN, ssVr = Double.NaN;
        if (refSes >= 0) {
            ssWr = sesWm[refSes];
            ssUr = sesUm[refSes];
            ssVr = sesVm[refSes];
        } else if (!fromCoastPair) {
            return false;
        }

        double q = ticksPerRev / (2.0 * Math.PI);
        this.a1 = a1;
        this.tauP = 1.0 / a1;
        this.gainG = G;
        // β = a1 − G·ke 是纯机械阻尼（轴承+皮带+空气），与反电动势那部分分开。
        // 正常范围 0.09~0.21（四样本实测），用它做物理自洽检查。
        this.betaOut = a1 - G * ke;
        this.kd = G * ssVr / a1;
        this.gamma = G * (ssVr * ssUr) - a1 * ssWr;
        this.omegaInf = (G * ssVr - this.gamma) / a1;

        // ---- 收口自洽检查：库仑摩擦项不能是负的 ----
        // 物理路线的扫描里已经加了这条约束（见 solvePhysicsPath），但另外两条
        // 路线（等长配对、两点比值的 2×2）没加。这里是最后一道闸：
        // γ 只会阻碍转动，算出负值说明这组 (G, a1) 与稳态工作点对不上，
        // 继续用它会把 J 和 ki 一起带偏（2026-12-08 日志实测：γ=−411~−472 时
        // a1 偏大 1.5~1.8 倍，ki 跟着偏大 62%）。
        // 没有稳态点（等长配对且未采到稳态）时 γ 是 NaN，此时无从判断，放行。
        if (!Double.isNaN(this.gamma) && this.gamma < gammaMin) {
            reject(String.format(Locale.US,
                    "解与稳态点不自洽: γ=%.1f < %.0f (G=%.1f a1=%.3f, 稳态 w=%.1f u=%.4f V=%.2f)",
                    this.gamma, gammaMin, G, a1, ssWr, ssUr, ssVr));
            return false;
        }

        this.jRel = gRef / G;
        this.jAbs = q * q * (ke / resistance) / G;
        this.r2 = r2v;
        this.usedPairs = usedKept;
        this.segSpan = 0;
        this.fromSpinUp = false;
        for (int s = 0; s < segCount; s++) {
            if (segSpanArr[s] > this.segSpan) this.segSpan = segSpanArr[s];
            if (minWof(s) < 200.0) this.fromSpinUp = true;
        }
        if (segCount == 0) this.fromSpinUp = fromCoastPair;

        double spanScore = Math.min(1.0, this.segSpan / 900.0);
        double r2Score = Math.max(0.0, Math.min(1.0, (r2v - 0.90) / 0.09));
        double spinBonus = this.fromSpinUp ? 1.0 : 0.45;
        double condBonus = Math.max(0.0, Math.min(1.0, (0.9999 - cosTheta) / 0.05));
        this.confidence = (r2Score * 0.4 + spanScore * 0.4 + condBonus * 0.2) * spinBonus;
        // 分组统计的分散度才是有意义的质量指标：IQR/中位 超过门限直接判不可用
        if (fromCoastPair) {
            this.confidence = Math.max(this.confidence, 0.30);
        }
        this.hasResult = true;
        this.lastReject = "";
        this.okCount++;
        return true;
    }

    // ==================================================================================
    //  路线一：等长配对（滑行窗 vs 满油门窗）
    // ==================================================================================

    /**
     * 用「滑行窗 / 满油门窗」等长配对解 (G, a1)。
     *
     * <p>方程：{@code Δω = G·∫V·u dt − a1·∫ω dt − γ·T}。
     * 两个窗口时长相等时 T 相同，相减得
     * {@code Δω_a − Δω_b = G·(∫Vu_a − ∫Vu_b) − a1·(∫ω_a − ∫ω_b)}，
     * γ 项整项消失。这是本估计器对「预热导致摩擦漂移」免疫的唯一路线。
     */
    private boolean tryCoastPair() {
        pairN = 0;
        pairG = Double.NaN;
        pairA1 = Double.NaN;
        pairR2 = 0;
        pairCos = 1;
        coastWinCount = coastCount;
        if (segCount > 0) buildAccPool();
        accWinCount = accCount;
        if (coastCount < 2 || accCount < 2) {
            lastPairReject = String.format(Locale.US, "滑行窗/油门窗不足 (coast=%d acc=%d)",
                    coastCount, accCount);
            pairRejectOut = lastPairReject;
            return false;
        }
        double sxx = 0, sxy = 0, syy = 0, rxx = 0, ryy = 0;
        double sy = 0, syy2 = 0;
        int n = 0;
        for (int c = 0; c < coastCount && n < MAX_PPAIR; c++) {
            double ta = cstT1[c] - cstT0[c];
            if (ta <= 0) continue;
            for (int a = 0; a < accCount && n < MAX_PPAIR; a++) {
                double tb = accT1[a] - accT0[a];
                if (tb <= 0) continue;
                // 等长：只有时长接近，γ·T 才能相消
                if (Math.abs(ta - tb) / Math.max(ta, tb) > pairDurTolFrac) continue;
                // 邻近：隔上一分钟，摩擦已经变了，配对就失去意义
                if (Math.abs(accT0[a] - cstT1[c]) > pairGapSec) continue;
                // 占空比必须真的分开，否则两个窗口是同一个实验
                if (accUmean[a] - cstUmean[c] < pairMinDutyDiff) continue;
                double y = accDw[a] - cstDw[c];
                double x1 = accSu[a] - cstSu[c];
                double x2 = accSw[a] - cstSw[c];
                if (Math.abs(x1) < 1e-6) continue;
                // 量化台阶与窗口无关 ⇒ 信息量 ∝ y²
                double w = Math.max(1.0, y * y);
                sxx += w * x1 * x1;
                sxy += w * x1 * x2;
                syy += w * x2 * x2;
                rxx += w * x1 * y;
                ryy += w * x2 * y;
                sy += w * y;
                syy2 += w * y * y;
                n++;
            }
        }
        if (n < 3) {
            lastPairReject = String.format(Locale.US,
                    "等长配对不足 (%d/需3, durTol=%.2f gap=%.1fs du>=%.2f)",
                    n, pairDurTolFrac, pairGapSec, pairMinDutyDiff);
            pairRejectOut = lastPairReject;
            return false;
        }
        double norm = Math.sqrt(sxx * syy);
        if (norm < 1e-12) {
            lastPairReject = "配对积分为零";
            return false;
        }
        double cos = Math.abs(sxy) / norm;
        if (cos > 0.99999) {
            lastPairReject = String.format(Locale.US, "配对窗口共线 (cos=%.6f)", cos);
            return false;
        }
        // 解 [A −B; B −C]·[G; a1] = [u; v]
        double det = sxy * sxy - sxx * syy;
        if (Math.abs(det) < 1e-12) {
            lastPairReject = "配对方程退化";
            return false;
        }
        double g = (-rxx * syy + sxy * ryy) / det;
        double a = (sxx * ryy - sxy * rxx) / det;
        if (!(g > 0) || !(a > 0)) {
            lastPairReject = String.format(Locale.US, "配对解非物理 (G=%.1f a1=%.3f)", g, a);
            return false;
        }
        // R²
        double ybar = sy / n;
        double sse = 0, sst = 0;
        for (int c = 0; c < coastCount; c++) {
            double ta = cstT1[c] - cstT0[c];
            if (ta <= 0) continue;
            for (int b = 0; b < accCount; b++) {
                double tb = accT1[b] - accT0[b];
                if (tb <= 0) continue;
                if (Math.abs(ta - tb) / Math.max(ta, tb) > pairDurTolFrac) continue;
                if (Math.abs(accT0[b] - cstT1[c]) > pairGapSec) continue;
                if (accUmean[b] - cstUmean[c] < pairMinDutyDiff) continue;
                double y = accDw[b] - cstDw[c];
                double x1 = accSu[b] - cstSu[c];
                double x2 = accSw[b] - cstSw[c];
                if (Math.abs(x1) < 1e-6) continue;
                double e = y - (g * x1 - a * x2);
                sse += e * e;
                sst += (y - ybar) * (y - ybar);
            }
        }
        pairG = g;
        pairA1 = a;
        pairR2 = sst > 1e-9 ? Math.max(0.0, Math.min(1.0, 1.0 - sse / sst)) : 0.0;
        pairCos = cos;
        pairN = n;
        lastPairReject = "";
        pairRejectOut = "";
        return true;
    }

    // ==================================================================================
    //  路线二：饱和段积分窗口（分组统计 + IQR 质量门）
    // ==================================================================================

    private double segG = Double.NaN;
    private double segA1 = Double.NaN;
    private double segR2 = 0;
    private double segCos = 1;
    private int segUsed = 0;

    private boolean solveSegmentPath() {
        haveRatioFlag = false;
        if (winCount < 2) {
            reject("可用积分窗口不足 (" + winCount + "), trim="
                    + String.format(Locale.US, "%.0f", trimUsedLast));
            return false;
        }

        // ---- 两点比值 R = G/a1 = (ω₂−ω₁)/(V₂u₂−V₁u₁) ----
        //  单段轨迹里 Sx 与 Sy 近乎共线，G 与 a1 沿脊线退化（实测只用主段会解出
        //  a1=1.894，真值 1.21）。两个不同档位的稳态点相减能消掉 γ，把二维压成一维。
        //
        //  ★ 新鲜度守卫：稳态窗口只被当前 target 喂，切档之后旧会话永久冻结，
        //    「两点比值」实际是「现在」减「刚才」。实测同一份 big_2012，早窗 R=257.2、
        //    晚窗 R=205.1，J 从 0.83 跑到 1.05（26%）。所以要求两点取样时刻相差
        //    不超过 pairFreshSec。
        double gOverA1 = Double.NaN;
        int sesA = -1, sesB = -1;
        double bestFresh = Double.MAX_VALUE;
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
                double fresh = Math.abs(sesStamp[j] - sesStamp[i]);
                if (!(fresh <= pairFreshSec)) continue;
                if (fresh < bestFresh) {
                    bestFresh = fresh;
                    gOverA1 = r;
                    sesA = i;
                    sesB = j;
                }
            }
        }
        twoPointRatio = gOverA1;
        boolean haveRatio = !Double.isNaN(gOverA1);
        haveRatioFlag = haveRatio;

        // ---- 分组统计：每 groupWinCount 个窗解一次，取中位，用 IQR 当质量门 ----
        //  实测（robust_stats.py）：同一批方程，全局一次解与分组成解取中位能差 10%，
        //  而逐组解的 IQR 达 14%~93%，比模拟大一个量级。这个 IQR 本身就是最有意义的
        //  质量指标，比拍脑袋的 confidence 可靠得多。
        for (int s = 0; s < segCount; s++) segIncluded[s] = true;
        // 分组统计<b>只在拿到两点比值时</b>才用：那时每个窗体里只剩 a1 一个未知量，
        // 组内解是良态的，中位数才有意义。没有比值时每组的 2×2 是退化的
        // （单段轨迹里 Sx/Sy 近似共线），组内解会四散，取中位反而把整体拖偏
        // （实测 k=3.0 单档场景：分组前 3.120 → 分组后 3.455，误差 4% 变 15%）。
        if (haveRatio && solveGroupStats(gOverA1)) {
            segG = grpG;
            segA1 = grpA1;
            segCos = 0.99;
            segUsed = winCount;
            segR2 = groupR2;
            return true;
        }

        // ---- 退回全局一次解（分组数不足 2 或 IQR 超门限时）----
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
        double cos = Math.abs(sxy) / norm;
        cosThetaLast = cos;
        if (cos > 0.99999) {
            reject(String.format(Locale.US, "Sx/Sy 共线 (cos=%.6f)", cos));
            return false;
        }

        double g, a;
        if (haveRatio) {
            double num = 0, den = 0;
            for (int i = 0; i < winCount; i++) {
                double z = gOverA1 * winSx[i] - winSy[i];
                num += winWt[i] * z * winDw[i];
                den += winWt[i] * z * z;
            }
            a = den > 1e-12 ? num / den : Double.NaN;
            g = a * gOverA1;
        } else {
            double det = sxx * syy - sxy * sxy;
            if (Math.abs(det) > 1e-12) {
                g = (syy * rxx - sxy * ryy) / det;
                a = (sxy * rxx - sxx * ryy) / det;
            } else {
                g = Double.NaN;
                a = Double.NaN;
            }
        }
        if (!(g > 0) || !(a > 0.05 && a < 8.0)) {
            String why = haveRatio ? String.format(Locale.US, "一维解非物理 (a1=%.3f)", a)
                    : String.format(Locale.US, "全局解非物理 (G=%.1f a1=%.3f)", g, a);
            reject(why);
            return false;
        }
        a1InitOut = a;
        gInitOut = g;
        mainSegOut = 0;
        for (int s = 1; s < segCount; s++) {
            if (segSpanArr[s] > segSpanArr[mainSegOut]) mainSegOut = s;
        }

        double sse = 0, sst = 0;
        for (int i = 0; i < winCount; i++) {
            double e = winDw[i] - (g * winSx[i] - a * winSy[i]);
            sse += e * e;
            sst += winDw[i] * winDw[i];
        }
        segG = g;
        segA1 = a;
        segCos = cos;
        segUsed = winCount;
        segR2 = sst > 1e-9 ? Math.max(0.0, Math.min(1.0, 1.0 - sse / sst)) : 0.0;
        for (int s = 0; s < NSEG; s++) {
            segKeptOut[s] = segIncluded[s];
            segRmsOut[s] = segRms[s];
            segGOut[s] = segRmsArr[s];
        }
        keptWindows = winCount;
        return true;
    }

    private double groupR2 = 0;

    /** 上一次 solveSegmentPath 是否拿到了两点比值（物理路线据此决定要不要接管） */
    private boolean haveRatioFlag = false;

    /**
     * 物理路线：带 {@code β = a1 − G·ke ∈ [0, betaMax]} 与 {@code γ >= gammaMin}
     * 两条约束的一维扫描。
     *
     * <p>为什么需要它：单段轨迹里 {@code Sx} 与 {@code Sy} 近似共线，2×2 的
     * 正规方程条件数极差，解会沿脊线乱跑。实测 small_2016 解出
     * {@code β = 1.296}（真值 2.52 → 43.7% 误差），物理上不可能 ——
     * 纯机械阻尼不可能大到 a1 的一倍还多。
     *
     * <p>做法不是换目标函数，而是把「解必须物理可容许」当约束加进去：沿 a1 扫描，
     * 每个 a1 用一维最小二乘闭式定出 G（固定 a1 时模型对 G 是线性的，不存在退化），
     * 再按 β 与 γ 筛。这样既不改变拟合良度，又能把退化解剔掉。
     *
     * <p>只约束 β 是不够的：β 只管「阻尼不能太大」，管不了「常数项不能是负的」。
     * 2026-12-08 的 small 加配重日志里，{@code G=78.9, a1=0.725} 的 β=0.379 完全
     * 合法、R²=0.9992 也很漂亮，可七个档位代回稳态方程全是 γ=−411~−472。
     * 补上 γ 约束后这类解就进不来了（见 {@link #gammaMin}）。
     *
     * <p>γ 的约束要有稳态点才有意义（{@code γ = G·V·u_ss − a1·ω_ss} 用的是稳态
     * 工作点）。没有稳态点时退化成只有 β 一条约束 —— 那种情况下界本来就无从谈起。
     */
    private boolean solvePhysicsPath() {
        physN = 0;
        physG = Double.NaN;
        physA1 = Double.NaN;
        physR2 = 0;
        physCos = 1;
        if (winCount < 2) {
            reject("物理路线: 可用积分窗口不足 (" + winCount + ")");
            return false;
        }

        // γ 约束需要参考稳态工作点；拿不到就只按 β 筛（并在诊断里标明）
        double rW = Double.NaN, rU = Double.NaN, rV = Double.NaN;
        int rs = -1;
        for (int s = segCount - 1; s >= 0; s--) {
            int si = findSession(segTargetVal[s], false);
            if (si >= 0 && sesValid[si]) { rs = si; break; }
        }
        if (rs < 0) {
            for (int i = 0; i < SES_N; i++) {
                if (sesValid[i]) { rs = i; break; }
            }
        }
        if (rs >= 0) {
            rW = sesWm[rs];
            rU = sesUm[rs];
            rV = sesVm[rs];
        }
        boolean gammaGate = !Double.isNaN(rW) && rW > 1.0 && rV > 1.0 && !Double.isNaN(rU);

        double bestSse = Double.MAX_VALUE;
        double bestG = Double.NaN, bestA1 = Double.NaN;
        double sst = 0;
        for (int i = 0; i < winCount; i++) sst += winWt[i] * winDw[i] * winDw[i];

        int nAccept = 0;
        int nBetaOnly = 0;
        boolean sawBetaOk = false;
        double lastBetaOkG = Double.NaN, lastBetaOkA1 = Double.NaN;
        double bestGamma = Double.NaN, bestBeta = Double.NaN;
        for (double aTry = 0.30; aTry <= 3.001; aTry += 0.005) {
            // 固定 a1 时 dw + a1·Sy = G·Sx，对 G 是线性的，一维最小二乘
            double num = 0, den = 0;
            for (int i = 0; i < winCount; i++) {
                double y = winDw[i] + aTry * winSy[i];
                num += winWt[i] * winSx[i] * y;
                den += winWt[i] * winSx[i] * winSx[i];
            }
            if (den < 1e-12) continue;
            double gTry = num / den;
            if (!(gTry > 0) || gTry < 5.0 || gTry > 5000.0) continue;
            double beta = aTry - gTry * ke;
            if (!(beta >= 0.0) || beta > betaMax) continue;
            sawBetaOk = true;
            nBetaOnly++;
            double sse = 0;
            for (int i = 0; i < winCount; i++) {
                double e = winDw[i] - (gTry * winSx[i] - aTry * winSy[i]);
                sse += winWt[i] * e * e;
            }
            if (sse < bestSse) {
                lastBetaOkG = gTry;
                lastBetaOkA1 = aTry;
            }
            // 第二条约束：库仑摩擦项不能是负的（物理上它只会阻碍转动）
            double gamTry = Double.NaN;
            if (gammaGate) {
                gamTry = gTry * (rV * rU) - aTry * rW;
                if (!(gamTry >= gammaMin)) continue;
            }
            nAccept++;

            if (sse < bestSse) {
                bestSse = sse;
                bestG = gTry;
                bestA1 = aTry;
                bestGamma = gamTry;
                bestBeta = beta;
            }
        }

        if (nAccept == 0) {
            if (gammaGate && nBetaOnly > 0) {
                // 记下「只按 β 筛时本来会被选中的那个解」，方便现场判断卡在哪条约束
                betaOut = Double.isNaN(lastBetaOkG)
                        ? Double.NaN : (lastBetaOkA1 - lastBetaOkG * ke);
                double gamAt = Double.isNaN(lastBetaOkG)
                        ? Double.NaN : lastBetaOkG * (rV * rU) - lastBetaOkA1 * rW;
                reject(String.format(Locale.US,
                        "物理路线: 无 γ>=%.0f 的可容许解 (β 可行 %d 点, "
                                + "最优点 G=%.1f a1=%.3f 得 γ=%.1f；"
                                + "稳态点 w=%.1f u=%.4f V=%.2f)",
                        gammaMin, nBetaOnly, lastBetaOkG, lastBetaOkA1, gamAt, rW, rU, rV));
            } else if (gammaGate) {
                reject(String.format(Locale.US,
                        "物理路线: 无 β∈[0,%.2f] 且 γ>=%.0f 的可容许解 (ke=%.5f)",
                        betaMax, gammaMin, ke));
            } else {
                reject(String.format(Locale.US,
                        "物理路线: 无 β∈[0,%.2f] 的可容许解 (ke=%.5f, 无稳态点故未加 γ 约束)",
                        betaMax, ke));
            }
            return false;
        }
        if (!gammaGate) {
            bestGamma = Double.NaN;
        }
        gammaGateUsed = gammaGate;
        physicsGamma = bestGamma;

        physG = bestG;
        physA1 = bestA1;
        physN = winCount;
        physR2 = sst > 1e-9 ? Math.max(0.0, Math.min(1.0, 1.0 - bestSse / sst)) : 0.0;
        physicsA1 = bestA1;
        physicsG = bestG;
        betaOut = bestA1 - bestG * ke;
        keptWindows = winCount;
        for (int s = 0; s < NSEG; s++) {
            segKeptOut[s] = segIncluded[s];
            segRmsOut[s] = segRms[s];
            segGOut[s] = segRmsArr[s];
        }
        return true;
    }

    private int physN = 0;
    private double physG = Double.NaN, physA1 = Double.NaN, physR2 = 0, physCos = 1;

    /** 上次物理路线是否真的加上了 γ 约束（没有稳态点时加不了，为 false） */
    public boolean gammaGateUsed = false;

    /** 上次物理路线选中解的 γ (tick/s²)，无稳态点时为 NaN */
    public double physicsGamma = Double.NaN;

    /**
     * 分组统计：每 {@link #groupWinCount} 个相邻窗口解一次，取中位，用 IQR 当质量门。
     *
     * <p>为什么按组解而不是全局一次解：全局最小二乘把「早期干净的数据」与「晚期
     * 漂移过的数据」混在一个正规方程里，结果既不是早期的、也不是晚期的。分组解给出
     * 一组互相独立的估计，中位抵抗个别污染段，IQR 直接量化「这批数据自相矛盾到什么
     * 程度」——实测（robust_stats.py）真实日志的 IQR/中位 是 14%~93%，而超过 15%
     * 的解在交叉核对里都是错的。
     */
    private boolean solveGroupStats(double ratio) {
        groupCount = 0;
        groupIqrFrac = Double.NaN;
        grpG = Double.NaN;
        grpA1 = Double.NaN;
        double[] gs = new double[MAX_GRP];
        double[] as = new double[MAX_GRP];
        boolean useRatio = !Double.isNaN(ratio);

        for (int s = 0; s < segCount && groupCount < MAX_GRP; s++) {
            if (!segIncluded[s]) continue;
            int i = 0;
            while (i < winCount && groupCount < MAX_GRP) {
                if (winSeg[i] != s) { i++; continue; }
                int j = i;
                double sxx = 0, sxy = 0, syy = 0, rxx = 0, ryy = 0;
                int c = 0;
                while (j < winCount && winSeg[j] == s && c < groupWinCount) {
                    double w = winWt[j];
                    sxx += w * winSx[j] * winSx[j];
                    sxy += w * winSx[j] * winSy[j];
                    syy += w * winSy[j] * winSy[j];
                    rxx += w * winSx[j] * winDw[j];
                    ryy += w * winSy[j] * winDw[j];
                    j++;
                    c++;
                }
                i = j;
                if (c < 3) continue;
                double g, a;
                if (useRatio) {
                    double num = 0, den = 0;
                    for (int k = 0; k < winCount; k++) {
                        if (winSeg[k] != s) continue;
                        if (k < j - c || k >= j) continue;
                        double z = ratio * winSx[k] - winSy[k];
                        num += winWt[k] * z * winDw[k];
                        den += winWt[k] * z * z;
                    }
                    if (den <= 1e-12) continue;
                    a = num / den;
                    g = a * ratio;
                } else {
                    double det = sxx * syy - sxy * sxy;
                    if (Math.abs(det) < 1e-12) continue;
                    g = (syy * rxx - sxy * ryy) / det;
                    a = (sxy * rxx - sxx * ryy) / det;
                }
                if (!(g > 0) || !(a > 0.05 && a < 8.0)) continue;
                gs[groupCount] = g;
                as[groupCount] = a;
                groupCount++;
            }
        }
        if (groupCount < 2) return false;

        double medG = median(gs, groupCount);
        double medA = median(as, groupCount);
        double q1 = quantile(gs, groupCount, 0.25);
        double q3 = quantile(gs, groupCount, 0.75);
        double iqr = q3 - q1;
        groupIqrFrac = medG > 0 ? iqr / medG : Double.NaN;
        if (!(medG > 0)) return false;
        // IQR/中位 超门限：各组互相矛盾，宁可不给结果也不给假结果
        if (groupIqrFrac > iqrRejectFrac) {
            groupCount = 0;
            return false;
        }
        grpG = medG;
        grpA1 = medA;

        // 用中位数解算一遍残差，作为组统计口径的 R²
        double sse = 0, sst = 0;
        for (int k = 0; k < winCount; k++) {
            double e = winDw[k] - (grpG * winSx[k] - grpA1 * winSy[k]);
            sse += e * e;
            sst += winDw[k] * winDw[k];
        }
        groupR2 = sst > 1e-9 ? Math.max(0.0, Math.min(1.0, 1.0 - sse / sst)) : 0.0;
        return true;
    }

    private static double median(double[] v, int n) {
        double[] t = new double[n];
        System.arraycopy(v, 0, t, 0, n);
        java.util.Arrays.sort(t);
        return (n % 2 == 1) ? t[n / 2] : 0.5 * (t[n / 2 - 1] + t[n / 2]);
    }

    private static double quantile(double[] v, int n, double p) {
        double[] t = new double[n];
        System.arraycopy(v, 0, t, 0, n);
        java.util.Arrays.sort(t);
        double pos = p * (n - 1);
        int lo = (int) Math.floor(pos);
        int hi = Math.min(n - 1, lo + 1);
        double f = pos - lo;
        return t[lo] * (1 - f) + t[hi] * f;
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
     * 稳态窗口实际取多少帧。
     *
     * <p>以前只按帧数取 36 帧：45 Hz 的台架正好 0.8 s，但机器人 Dashboard
     * 13 Hz 时这 36 帧要横跨 2.7 s，窗口一半在「还在爬升」、一半在「已经稳住」，
     * 均值必然偏高（两份 AimModelCalibration 日志 12.8/13.3 Hz 都栽在这里）。
     * 现在按 {@link #ssWinSec} 换算成帧数，两种采样率都是同一个物理时长。
     */
    private int ssWinFrames() {
        int n = (int) Math.ceil(ssWinSec / Math.max(1e-3, lastDtGuess));
        return Math.max(3, Math.min(SS_CAP, n));
    }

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

    private void pushSteady(double target, double w, double u, double v, double t) {
        int si = findSession(target, true);
        if (si < 0) return;
        sesStamp[si] = t;
        sesW[si][sesHead[si]] = w;
        sesU[si][sesHead[si]] = u;
        sesV[si][sesHead[si]] = v;
        sesHead[si] = (sesHead[si] + 1) % SS_CAP;
        if (sesCnt[si] < SS_CAP) sesCnt[si]++;

        int cnt = Math.min(sesCnt[si], ssWinFrames());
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
        return sesValid[si] && sesSd[si] <= ssMaxSd && sesCnt[si] >= ssWinFrames();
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
                Math.min(sesCnt[si], ssWinFrames()), ssWinFrames(), sesSd[si], ssMaxSd,
                steadyReady(target) ? "ok" : "");
    }

    /** @return 单行摘要（遥测/日志用） */
    public String summary() {
        if (!hasResult) {
            return String.format(Locale.US, "J: no estimate yet (seg=%d ok=%d rej=%d %s)",
                    segCount, okCount, rejectCount, lastReject);
        }
        return String.format(Locale.US,
                "J=%.3e kgm2 (x%.2f)  G=%.1f  a1=%.3f  tau_p=%.3f s  Kd=%.0f  R2=%.4f  conf=%.2f  "
                        + "beta=%.3f  gamma=%.1f%s%s%s",
                jAbs, jRel, gainG, a1, tauP, kd, r2, confidence,
                betaOut, gamma,
                fromCoastPair ? "  [coast-pair]" : (fromPhysics ? "  [physics]" : ""),
                fromPhysics && gammaGateUsed ? "  [gamma-gated]" : "",
                fromSpinUp ? "  [spin-up]" : "");
    }
}
