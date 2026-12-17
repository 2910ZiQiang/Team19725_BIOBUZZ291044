package org.firstinspires.ftc.teamcode.utility.Shooter;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

/**
 * 飞轮（发射机构）速度环计算器 —— <b>纯计算类</b>，不持有任何硬件引用。
 *
 * <p>本类只做一件事：{@code (目标转速 ω*, 当前转速 ω, 母线电压 V_bus, dt) → 占空比 duty}。
 * 电机、遥测、硬件初始化全部留在调用方（{@code Controllers.Shooter.PrototypeShooter}、
 * {@code Controllers.Turret.Shooter}），因此本类可离线复算（给一串采样即可回放整条控制轨迹），
 * 也便于单独做数值验证。
 *
 * <p><b>控制律（第 4 代，2026-10-22）</b>：
 * <pre>
 *   e_raw  = ω* - ω
 *   e_f    = ω* - ωf,   ωf = EMA(ω, τ(|e_raw|))          // 误差调度速度滤波
 *   s      = clamp(V_nom / V_busFilt, sMin, sMax)          // 母线电压归一化（只乘前馈）
 *   ff     = s·(kS·sgn(ω*) + kff·ω*)
 *   duty   = sat( ff + kp·e_f + ki·∫e_f , dutyMin, dutyMax )
 * </pre>
 * 与第 3 代（含 {@code boost} 掉速补偿）的差别：
 * <ul>
 *   <li><b>删除 boost</b>：实测发射时刻输出早已饱和（kp·e 一项就够把输出顶到 1.0），
 *       boost 的 0.4 在饱和段贡献恒为 0；它唯一真实的作用是把退饱和点从
 *       {@code e_desat=(1-ff)/kp}（102~165 tick/s）推迟到 {@code e≤0}，即抹掉整段线性收敛，
 *       结构性造成 +50~90 tick/s 过冲。掉速期间「多给一点」在物理上根本不可能——
 *       占空比已到 1，电机端电压就是母线电压。</li>
 *   <li><b>积分冻结</b>：掉速（误差出带）期间积分既不累加也不清零，而是<b>冻结</b>；
 *       误差回到带内才继续累加。这样恢复过程不攒积分、不产生过冲，靠原有稳态积分削掉残差。</li>
 *   <li><b>速度滤波</b>：稳态用 τ=t{@link #tauVMax} 压掉 20 tick/s 的量化噪声，
 *       大误差时 τ 收敛到 {@link #tauVMin}（≈1 帧），避免加速/退饱和滞后。</li>
 *   <li><b>母线电压归一化</b>：只对前馈做 {@code s} 缩放（不乘反馈），
 *       让「同一目标转速在不同电量下要的占空比」保持一致，积分不必长期负重。
 *       电压必须经过时间常数 ≈1 s 的低通：否则单发发射造成的 0.4 s 跌落会被当成电池没电，
 *       在恢复期末把前馈放大到 &gt;1，人造出一次饱和。</li>
 * </ul>
 *
 * <p><b>2026-11-06 取舍记录</b>（针对分支 {@code 简化的飞轮控制/SimpleShooter}，提交 {@code c8c0735}）：
 * 该提交把本类改写成「原始误差 P/I + 原始母线电压归一化 + 绝对积分门限 iZone=120 tick/s」，
 * 净删 133 行（占本文件 25%）。评审结论：<b>只有「删掉 inDrop 掉速状态机」被采纳</b>；
 * 速度 EMA、母线电压低通、相对积分门限三项全部退回。判据来自
 * {@code tools/tuning/analyze_generations.py} 的机器模型（A=3830 1/s、τ_plant=0.68 s、
 * 量化 20 tick/s、控制周期 20 ms）与实测转速序列回放：
 * <ol>
 *   <li><b>速度 EMA 不能删</b>：编码器只有 20 tick/s 分辨率，kp×quantStep=0.038 会原封不动
 *       印到 duty 上。同一段实测转速回放，稳态 duty 标准差 0.0053→0.0210（1750 目标）、
 *       0.0076→0.0197（1600）、0.0059→0.0207（2050），峰峰值 0.027→0.115（G4→SimpleShooter）。
 *       抖动会经电机/皮带变成可听的嗡嗡声与额外铜损，不是「看不见的细节」。</li>
 *   <li><b>电压低通不能删</b>：单发发射把母线从 12.4 V 拉到 11.2 V 约 0.4 s。没有低通时
 *       {@code s=12/V_raw} 立刻跳 1.000→1.071，前馈整段放大约 7%，再叠加电池 RC 回弹
 *       （+0.3 V、τ≈0.15 s）会在恢复期末人造过冲：模型里 +15.8→+24.1 tick/s。
 *       反之保留 τ=1.0 s 的 EMA，同样 0.4 s 跌落只走完 33%（12.40→12.00 V，s 变化 &lt;0.3%），
 *       所以真正起作用的是低通本身；再叠一层「掉速期间不吸收读数」的暂停（本类用
 *       {@code |e| ≥ eBand} 表达，见 {@link #updateBusVoltage}），恢复期过冲还能再砍一半。
 *       <b>删低通才是问题</b>。</li>
 *   <li><b>积分门限必须是相对量</b>：{@code eBand=max(0.02·|ω*|, 2·quantStep)}，1700 目标下 40 tick/s，
 *       600 目标下仍是 40（量化下限）。换成固定 120 等于低目标时把积分准入放宽 3 倍：
 *       模型里 0→600 过冲 +4.5→+11.0、0→1000 +1.8→+10.5 tick/s。
 *       门限随目标缩放正是「低目标也能追得稳」的原因，不能为少一个参数拍平成常数。</li>
 *   <li><b>掉速状态机可以删，但它那层电压冻结要留下</b>：模型里 depth 260 相同、回带 0.260 s
 *       相同、过冲 +10.2→+11.2，实测日志中 inDrop 时间占比仅 6.3%。它的积分冻结一半是死代码
 *       （进入条件是 |e|&gt;3·eBand，而积分门本来就是 |e|&lt;eBand，两者互斥），唯一实质作用是
 *       给电压采样一个冻结窗口。这不需要状态机：<b>{@code |e| ≥ eBand} 就等于「不在稳态」</b>，
 *       直接用它暂停电压 EMA 即可（见 {@link #updateBusVoltage}）。该写法与原状态机等效：
 *       掉速+跌压同发时过冲 +5.1/+6.6（2 V 深跌压 +6.6）对旧版 +5.4/+7.1；而只删不补是
 *       +12.0/+17.0，门限取 3·eBand 则只到 +10.0/+10.5（放得太早）。所以本类接受「无掉速态」，
 *       但<b>不</b>接受同一提交里其余三项删除。</li>
 * </ol>
 * <p><b>残余风险</b>：冻结窗口没有 hold-off，速度一回到到位带就恢复跟踪；若此刻电池 RC 回弹
 * 正处高点，s 会被压低约 1.5%（模型值），可接受。另外「持续 &gt;2 s 的深跌压」与深掉速同时
 * 出现时，误差门在带内不起作用，EMA 会正常跟下去——那已经是电池真没电的工况，本来就该跟。
 * 不要为了这种场景把滞回/超时/重播种三套时序搬回来。
 *
 * <p><b>掉速应对模式（可选，2026-12 按用户要求增补）</b>：{@link #mode} 默认
 * {@link DropMode#MODE1_ORIGINAL}，此时本类行为与上面控制律<b>逐位一致</b>，一行额外分支都不走。
 * 选中其它模式后才会启用「掉速检测状态机」，对发射瞬间的掉速做额外动作：
 * <ol>
 *   <li>{@link DropMode#MODE2_LOCK_DUTY}：判定掉速后把占空比锁定为 {@link #dropLockDuty}，
 *       持续 {@link #dropLockHoldSec} 秒；期间再次掉速会把计时刷回整段。</li>
 *   <li>{@link DropMode#MODE3_BOOST_TARGET}：判定掉速后把目标转速抬 {@link #dropBoostAmount}，
 *       转速回到掉速前目标附近（误差 ≤ {@link #boostReleaseFrac}·eBand）后撤掉抬升。</li>
 *   <li>{@link DropMode#MODE4_KP_SCHEDULE}：判定掉速后用 {@link #kpAccel}，
 *       误差进到回速带（≤ {@link #recoverFrac}·eBand）后换 {@link #kpDecel}，回速完成后恢复 {@link #kp}。</li>
 * </ol>
 * <b>与「取舍记录」的关系</b>：2026-11-06 删掉的是<b>默认常开、不做任何动作</b>的 inDrop 状态机；
 * 这里是一组<b>默认全关</b>、每个模式都带明确机械动作的可选开关，由上层（{@code Controllers.Turret.Shooter}）
 * 按发射器实例显式开启，属于用户显式要求的增补，不是把旧状态机换个名字加回来。
 * 掉速判据同样不复用「固定误差门限冻结积分」那套，而是按 Dashboard 飞轮事件卡片的语义实现：
 * <b>误差超过 {@link #dropMinDepth} 立即算一次掉速</b>，回速过程中误差自最近低点回升
 * 超过 {@link #dropReviveDepth}（速度再次下降）判为下一颗球造成的二次掉速。
 * 到位判据（{@link #isSettled()}）始终按<b>原始目标</b>计算，模式三抬高目标不影响「可发射」判断。
 *
 * <p><b>量纲</b>：所有增益单位均为「占空比」，所以本类不直接读写硬件，调用方负责把
 * {@code DcMotorEx#getVelocity()} 的 tick/s 与 {@code VoltageSensor#getVoltage()} 的 V 传进来。
 *
 * <p><b>参数从哪来</b>：一套机器一套参数，见 {@link FlywheelParams}（实机有两套：大球 / 小球）。
 * 调用方每帧把 {@code FlywheelParams#applyTo(FlywheelCalculator)} 调一遍即可，Dashboard 改动实时生效。
 */
public class FlywheelCalculator {

    // ==================== 可调参数（由 FlywheelParams#applyTo 每帧同步） ====================
    //
    // 这里<b>不放工程默认值</b>：一套机器一套参数，唯一出处是 utility/Shooter/FlywheelParams.java
    // 里的 BIG / SMALL 两个块。调用方必须先 applyTo 再 calculate（Controllers 里都是这么做的），
    // 否则所有增益为 0、输出恒为 dutyMin。

    /** 静摩擦前馈 (占空比)，按 {@code kS·sgn(ω*)} 施加 */
    public double kS;
    /** 稳态前馈增益 (占空比)/(tick/s) */
    public double kff;
    /** 比例增益 (占空比)/(tick/s) */
    public double kp;
    /** 积分增益 (占空比)/(tick/s·s) */
    public double ki;
    /** I 项限幅 (占空比) */
    public double maxI;

    /** 输出下限 (占空比) */
    public double dutyMin;
    /** 输出上限 (占空比) */
    public double dutyMax;

    /** 速度量化台阶 (tick/s) */
    public double quantStep;
    /**
     * 稳态误差带比例：{@code eBand = max(settleFrac·|ω*|, 2·quantStep)}。
     *
     * <p>eBand 同时是<b>到位判据</b>与<b>积分门限</b>（{@code |e| < eBand} 才累加积分）。
     * 门限必须随目标缩放：曾被改成固定 iZone=120 tick/s 后被否决，因为低目标下等于
     * 把积分准入放宽 3 倍（0→600 过冲 +4.5→+11.0 tick/s）。
     */
    public double settleFrac;
    /** 连续落在误差带内多少帧算到位 */
    public int settleFrames;

    /**
     * 稳态速度滤波时间常数 (s)。
     *
     * <p>稳态用它压掉 20 tick/s 的量化噪声。SimpleShooter 分支曾删掉整个速度滤波、
     * 直接用原始误差做 P/I，结果 kp×quantStep=0.038 原样出现在 duty 上：
     * 实测回放稳态 duty 标准差 0.0053→0.0210（1750）、0.0076→0.0197（1600），峰峰 0.027→0.115。
     * 需要「更跟手」请调小 {@link #tauVMax}，不要删滤波。
     */
    public double tauVMax;
    /** 大误差速度滤波时间常数 (s) */
    public double tauVMin;
    /** 误差调度下拐点（倍 eBand） */
    public double eLoFrac;
    /** 误差调度上拐点（倍 eBand） */
    public double eHiFrac;

    // 注：第 4 代原有 dropEnterFrac（|e| > dropEnterFrac·eBand 进入掉速态）已随 inDrop 状态机
    // 一起删除（2026-11-06，见类注释「取舍记录」第 4 条）。不要用固定误差门限把它换个名字加回来。
    /** 带外冻结积分的最长时长 (s)：超时清零，防「误差长期卡在带外 → 积分永久失效」 */
    public double iFreezeTimeoutSec;

    /** 是否启用母线电压归一化（只乘前馈） */
    public boolean useVoltageNorm;
    /** 额定母线电压 (V) */
    public double vBusNominal;
    /** 归一化系数下限 */
    public double vScaleMin;
    /** 归一化系数上限 */
    public double vScaleMax;
    /** 母线电压低通时间常数 (s)：与「带外暂停吸收」一起构成电压瞬态防护，不要调小（见 updateBusVoltage） */
    public double tauBus;

    /**
     * 掉速期<b>快腿</b>时间常数 (s)。{@code >0} 时启用双时间尺度母线估计，{@code ≤0} 关闭（退回单腿）。
     *
     * <p>同一条母线读数要回答两个问题，而它们的时间尺度差一个数量级：
     * <ul>
     *   <li><b>慢腿</b>（{@link #tauBus}）：「电池到底还剩多少电」——必须忽略单发 0.4 s 的跌压，
     *       否则恢复期会把跌压当成电量不足、把前馈放大到 &gt;1，人造一次饱和。</li>
     *   <li><b>快腿</b>（本项）：「这一刻母线被拽到多低」——必须跟得上，否则掉速期前馈给不够，
     *       满占空比提前退出（见 {@link #updateBusForScale}）。</li>
     * </ul>
     * 一个 τ 无法同时满足两者，所以分两条腿，靠交接斜坡拼接。
     */
    public double tauBusFast;

    /**
     * 退出掉速后「快腿 → 慢腿」的交接时长 (s)，{@code 0}（默认）表示回带即刻退回慢腿。
     *
     * <p>默认 0 是闭环预演选出来的：带符号快腿在回带帧本来就退回慢腿，不存在硬切台阶；
     * 反而加斜坡会让「刚回带仍偏低」的快腿多影响 0.2 s，把过冲从 +33.5 抬到 +39.0。
     * 保留这个旋钮只为对照实验（想让交接更平滑时可试 0.05~0.10）。
     */
    public double busHandoffSec;

    // ==================== 掉速应对模式（可选，默认全关） ====================

    /**
     * 掉速应对模式枚举。
     *
     * <p>FTC Dashboard 的 config 卡片会把 enum 渲染成下拉框（{@code EnumInput}），
     * 所以上层只要把它暴露成 {@code public static} 字段就能在线切换。
     * 标注 {@code @Deprecated} 的常量会从下拉框里隐藏，这里用来标记不再使用的旧模式（当前无）。
     */
    public enum DropMode {
        /** 模式一：原算法，逐位不变。（默认） */
        MODE1_ORIGINAL,
        /** 模式二：判定掉速后把占空比锁定为 {@link #dropLockDuty}，持续 {@link #dropLockHoldSec} 秒。 */
        MODE2_LOCK_DUTY,
        /** 模式三：判定掉速后把目标转速抬 {@link #dropBoostAmount}，回速后撤销。 */
        MODE3_BOOST_TARGET,
        /** 模式四：判定掉速后改用 {@link #kpAccel}，进入回速带后改用 {@link #kpDecel}，回速后恢复 {@link #kp}。 */
        MODE4_KP_SCHEDULE
    }

    /** 当前模式（默认模式一 = 原算法） */
    public DropMode mode = DropMode.MODE1_ORIGINAL;

    /**
     * 掉速判定门槛 (tick/s)：{@code 目标 − 当前 > dropMinDepth} 立即算一次掉速。
     *
     * <p>对应 Dashboard 飞轮事件卡片的 {@code DROP_MIN_DEPTH = 80}。这是<b>单帧</b>判据，
     * 不做「连续 N 帧」确认，也不延后帧数再回算——掉速必须当帧就触发动作。
     */
    public double dropMinDepth;

    /**
     * 二次掉速判据 (tick/s)：掉速期内，误差自最近低点<b>回升</b>超过本值（也就是转速再次下降、
     * 回速曲线上出现向下拐点）即判为下一颗球造成的又一次掉速。
     *
     * <p>对应 Dashboard 掉速分链规则里「回速拐点」的语义。取 0 或负数则退化为「误差一直变大才算同一次掉速」。
     * 多球连发时每一次拐点都会重新触发一次模式动作（不设不应期）。
     */
    public double dropReviveDepth;

    /**
     * 布防门槛 (tick/s)：误差先进到本值以内（或进到 eBand 以内，取大者）才允许判定掉速。
     *
     * <p>对应 Dashboard 的 {@code SEGMENT_ARM_ABS = 60}。没有这一道，起转与换目标
     * （瞄准距离一变，目标就跳 20 tick/s 以上）都会被当成掉速，模式二/三/四会在还没起转完时
     * 就乱动作。布防只在误差真的到过目标附近之后才放行。
     */
    public double dropArmAbs;

    /** 模式二：掉速后锁定的占空比 (0~1) */
    public double dropLockDuty;
    /** 模式二：锁定持续时长 (s)；掉速期内再次判定掉速会把计时刷回整段 */
    public double dropLockHoldSec;

    /** 模式三：掉速后目标转速抬升量 (tick/s) */
    public double dropBoostAmount;
    /** 模式三：抬升撤销判据——转速回到「掉速前目标」附近，误差 ≤ 本值×eBand 时撤销 */
    public double boostReleaseFrac;

    /** 模式四：掉速期间的加速比例增益 (占空比/(tick/s)) */
    public double kpAccel;
    /** 模式四：进入回速带后的减速比例增益 (占空比/(tick/s)) */
    public double kpDecel;
    /** 模式四：回速带边界（倍 eBand）：误差 ≤ 本值×eBand 即换用 {@link #kpDecel} */
    public double recoverFrac;

    // ==================== 运行时状态 ====================

    /** 最近一次输出的占空比 */
    private double duty = 0;

    /** 最近一次控制量各分量（供遥测：静摩擦 / 前馈 / 比例 / 积分） */
    private double lastKSTerm = 0, lastFFTerm = 0, lastPTerm = 0, lastITerm = 0;

    /** 积分累计量 ∫e_f·dt (tick/s·s) */
    private double integral = 0;

    /** 滤波后的转速 (tick/s) */
    private double velocityFilt = 0;

    /** 最近一次原始误差 / 滤波后误差 (tick/s) */
    private double errorRaw = 0, errorFilt = 0;

    /** 当前稳态误差带 (tick/s) */
    private double eBand = 0;

    /** 当前实际使用的速度滤波时间常数 (s) */
    private double tauVUsed = 0;

    /** 母线电压滤波值 (V)，初值 NaN 表示尚未采样 */
    private double vBusFilt = Double.NaN;

    /** 母线电压<b>快腿</b>滤波值 (V)：每拍都跟，不冻结；初值 NaN 表示尚未采样 */
    private double vBusFast = Double.NaN;

    /** 实际参与 {@code s} 计算的母线电压 (V)：两条腿的加权，供遥测 */
    private double vBusForScale = Double.NaN;

    /** 退出掉速后已走过的交接时长 (s) */
    private double busHandoffT = 0.0;

    /** 上一拍是否处于「不在稳态」（{@code |e| ≥ eBand} 且目标非 0） */
    private boolean offBandLast = false;

    /** 当前电压归一化系数 */
    private double vScale = 1.0;

    /** 积分是否处于活跃（累加）状态 */
    private boolean integralActive = false;

    /** 积分冻结累计时长 (s) */
    private double iFrozenT = 0;

    /** 稳态判据：连续在带内的帧数 */
    private int settleCnt = 0;

    /** 上一次的目标转速，用于检测目标改变 */
    private double lastTargetVel = Double.NaN;

    /** 是否已完成首帧初始化（首帧直接用实测值播种，避免滤波器从 0 爬升） */
    private boolean initialized = false;

    // ---- 掉速检测状态机（仅在 mode ≠ MODE1_ORIGINAL 时推进） ----

    /** 掉速阶段：未掉速 */
    private static final int DROP_IDLE = 0;
    /** 掉速阶段：误差仍在变大（速度还在往下掉） */
    private static final int DROP_FALLING = 1;
    /** 掉速阶段：误差已自峰顶回落（正在回速），仍在等「完全回速」 */
    private static final int DROP_RECOVERING = 2;

    /** 模式四的 kp 档位：跟随 {@link #kp} */
    private static final int KP_NORMAL = 0;
    /** 模式四的 kp 档位：掉速中的加速段，用 {@link #kpAccel} */
    private static final int KP_ACCEL = 1;
    /** 模式四的 kp 档位：回速带内，用 {@link #kpDecel} */
    private static final int KP_DECEL = 2;

    /** 当前掉速阶段（{@link #DROP_IDLE} / {@link #DROP_FALLING} / {@link #DROP_RECOVERING}） */
    private int dropPhase = DROP_IDLE;
    /** 本帧是否<b>新</b>判定出一次掉速（单帧脉冲，各模式据此触发动作） */
    private boolean dropTriggered = false;
    /** 用<b>原始目标</b>（不含模式三抬升）算出的误差 ω*−ω (tick/s)，掉速判据专用 */
    private double dropErr = 0;
    /** 本次掉速的误差峰（速度谷底）(tick/s) */
    private double dropPeakErr = 0;
    /** 自峰顶以来见过的最小误差 (tick/s)，用于识别「回速拐点」 */
    private double dropLowErr = 0;
    /** 最近一次掉速的跌幅 (tick/s)，供遥测 */
    private double dropDepth = 0;
    /** 累计判定出的掉速次数（含多球连发的每一次），供遥测 */
    private int dropEventCount = 0;
    /** 模式三：目标抬升是否处于锁存状态 */
    private boolean boostOn = false;
    /** 模式四：当前 kp 档位 */
    private int kpStage = KP_NORMAL;
    /** 模式二：锁占空比剩余时长 (s) */
    private double dropLockRemainSec = 0;
    /** 本帧实际使用的比例增益（模式四会切换，供遥测） */
    private double kpUsed = 0;
    /** 模式二：本帧是否处于「锁定占空比」状态 */
    private boolean lockDutyActive = false;
    /** 上一帧的模式，用于检测 Dashboard 在线切换并清空状态机（防止旧模式的动作残留） */
    private DropMode lastMode = DropMode.MODE1_ORIGINAL;
    /**
     * 是否已布防：误差先进过目标附近（≤ {@link #dropArmAbs} 或 eBand）才允许判定掉速。
     *
     * <p>没有这道闸，起转与换目标都会被判成掉速——换目标时目标跳 20 tick/s 以上，
     * 误差一开始就远超 {@link #dropMinDepth}。
     */
    private boolean dropArmed = false;

    /** dt 异常（首帧、长时间停顿、时钟回退）时使用的标称循环周期 (s) */
    public static final double DEFAULT_DT = 0.02;

    public FlywheelCalculator() {
        lastTime = seconds();
    }

    /** 上一次 calculate 的时间戳 (s)，仅 2 参数/3 参数入口使用 */
    private double lastTime;

    // ==================== 计算 ====================

    /**
     * 单步计算（内部自行推进 dt，用单调时钟）。
     *
     * <p>每帧只可调用一次（内部计时器、滤波器与积分状态会推进）。
     *
     * @param targetVel  目标转速 (tick/s)，0 表示停转
     * @param currentVel 当前转速 (tick/s)
     * @param vBus       母线电压 (V)；≤1 或 NaN 视为无有效读数（沿用上次滤波值）
     * @return 占空比，已限幅到 [dutyMin, dutyMax]
     */
    public double calculate(double targetVel, double currentVel, double vBus) {
        double currentTime = seconds();
        double dt = currentTime - lastTime;
        lastTime = currentTime;
        return calculate(targetVel, currentVel, vBus, dt);
    }

    /**
     * 单步计算（显式 dt，含母线电压）—— 实机主入口 / 离线复算入口。
     *
     * @param targetVel  目标转速 (tick/s)
     * @param currentVel 当前转速 (tick/s)
     * @param vBus       母线电压 (V)；≤1 或 NaN 视为无有效读数
     * @param dt         距上一步的时间 (s)；≤0 或 &gt;1 时用 {@link #DEFAULT_DT} 兜底
     * @return 占空比，已限幅到 [dutyMin, dutyMax]
     */
    public double calculate(double targetVel, double currentVel, double vBus, double dt) {
        if (dt <= 0 || dt > 1.0) {
            dt = DEFAULT_DT;
        }

        // ---- 首帧：直接用实测值播种滤波器，避免从 0 爬升造成假的「大误差」 ----
        if (!initialized) {
            velocityFilt = currentVel;
            vBusFilt = validVoltage(vBus) ? vBus : vBusNominal;
            vBusFast = vBusFilt; // 快腿与慢腿同点播种
            lastTargetVel = targetVel;
            initialized = true;
        }

        // ---- 目标改变：清掉瞬态状态（不清积分——积分由停机/超时负责） ----
        if (targetVel != lastTargetVel) {
            lastTargetVel = targetVel;
            iFrozenT = 0.0;
            settleCnt = 0;
            resetDropState(); // 换目标 = 换工况，掉速状态机从头再来（Dashboard 同款规则）
        }

        // ---- 掉速应对模式：推进状态机，得到本帧实际使用的控制目标与 kp ----
        // 模式一（默认）完全跳过：不读任何模式字段，逐位等价于原算法。
        double ctrlTarget = targetVel;
        if (mode != lastMode) {
            resetDropState();   // Dashboard 在线切换模式：清干净，避免旧模式动作残留一帧
            lastMode = mode;
        }
        if (mode != DropMode.MODE1_ORIGINAL) {
            updateDropState(targetVel, currentVel, dt);
            if (boostOn) {
                ctrlTarget = targetVel + dropBoostAmount; // 模式三：抬高控制目标
            }
        } else {
            dropTriggered = false;
        }
        double kpEff = kp;
        if (kpStage == KP_ACCEL) {
            kpEff = kpAccel;
        } else if (kpStage == KP_DECEL) {
            kpEff = kpDecel;
        }
        kpUsed = kpEff;

        // ---- 误差与稳态误差带 ----
        // 控制误差用 ctrlTarget（模式三抬升后），到位判据仍用原始 targetVel（见下方）
        errorRaw = ctrlTarget - currentVel;
        eBand = bandFor(ctrlTarget);

        // ---- 不维护掉速态（模式一） ----
        // 第 4 代在此做 inDrop 滞回（进 3·eBand、出 eBand），用来冻结积分与母线电压采样。
        // 该状态机已删除（2026-11-06，见类注释「取舍记录」第 4 条）：实测 inDrop 时间占比 6.3%，
        // 模型里删掉后跌深/回带时间/过冲基本不变。它对电压采样的冻结作用保留了下来，但不需要
        // 状态——updateBusVoltage 直接用 |e| ≥ eBand 判断「不在稳态」，效果与原状态机等效。
        // 这里只剩「带外冻结积分 + iFreezeTimeoutSec 兜底」，没有任何额外状态。
        // 2026-12：可选的掉速应对模式（mode ≠ MODE1）用的是上面 updateDropState 那套
        // 「单帧跌幅判据 + 回速拐点」，与此处被删的滞回状态机无关，且默认关闭。

        // ---- 速度滤波：τ 由原始误差调度（不能用滤波后的误差，否则会自反馈滞回） ----
        tauVUsed = tauForError(Math.abs(errorRaw));
        double alpha = dt / (tauVUsed + dt);
        velocityFilt += alpha * (currentVel - velocityFilt);
        errorFilt = ctrlTarget - velocityFilt;

        // ---- 母线电压低通（EMA；带外暂停吸收，见 updateBusVoltage）+ 归一化系数 ----
        updateBusVoltage(vBus, dt);
        vBusForScale = updateBusForScale(dt);
        vScale = 1.0;
        if (useVoltageNorm && validVoltage(vBusForScale)) {
            vScale = vBusNominal / vBusForScale;
            if (vScale < vScaleMin) {
                vScale = vScaleMin;
            } else if (vScale > vScaleMax) {
                vScale = vScaleMax;
            }
        }

        // ---- 前馈（静摩擦 + 稳态）：只有这两项乘电压归一化系数 ----
        // sgn(ω*)：ω*=0 时为 0，避免停转指令下静摩擦前馈把飞轮推转
        // 前馈跟随 ctrlTarget：模式三抬高目标时前馈一起抬，否则「只抬 P 不抬 FF」等于换个方式加比例
        double ffSign = ctrlTarget > 0 ? 1.0 : (ctrlTarget < 0 ? -1.0 : 0.0);
        lastKSTerm = vScale * kS * ffSign;
        lastFFTerm = vScale * kff * ctrlTarget;

        // ---- 比例（kpEff：模式四按档位切换，其余模式恒等于 kp） ----
        lastPTerm = kpEff * errorFilt;

        // ---- 积分：只在稳态误差带内累加；停机清零；带外冻结（超时强制清零） ----
        // 门限必须是相对量 eBand。SimpleShooter 换成固定 iZone=120 tick/s：1700 目标下两者等效
        // （eBand=40 的 3 倍），但 600 目标下等于把积分准入从 40 放宽到 120（3 倍），
        // 模型里 0→600 过冲 +4.5→+11.0、0→1000 +1.8→+10.5 tick/s。不要这么改。
        integralActive = ctrlTarget != 0 && Math.abs(errorRaw) < eBand;
        if (integralActive) {
            integral += errorFilt * dt;
            iFrozenT = 0.0;
        } else if (ctrlTarget == 0) {
            integral = 0.0;
            iFrozenT = 0.0;
        } else {
            iFrozenT += dt;
            if (iFreezeTimeoutSec > 0 && iFrozenT >= iFreezeTimeoutSec) {
                integral = 0.0; // 冻结超时：防「误差长期卡在带外 → 积分永久失效」
                iFrozenT = 0.0;
            }
        }
        double iTerm = ki * integral;
        // 抗饱和：对积分项回算限幅
        if (iTerm > maxI) {
            iTerm = maxI;
            if (ki != 0) {
                integral = maxI / ki;
            }
        } else if (iTerm < -maxI) {
            iTerm = -maxI;
            if (ki != 0) {
                integral = -maxI / ki;
            }
        }
        lastITerm = iTerm;

        // ---- 合成输出 ----
        double out = lastKSTerm + lastFFTerm + lastPTerm + lastITerm;
        if (out > dutyMax) {
            out = dutyMax;
        }
        if (out < dutyMin) {
            out = dutyMin;
        }

        // ---- 模式二：掉速锁占空比（覆盖闭环输出） ----
        // 掉速时闭环本来也在饱和，锁定值通常 ≥ 闭环输出；这条分支实际是在「把占空比钉住」，
        // 不让它在电压跌落/误差变化下抖动。再次判掉速时 updateDropState 已把计时刷回整段。
        if (lockDutyActive) {
            out = dropLockDuty;
            if (out > dutyMax) {
                out = dutyMax;
            } else if (out < dutyMin) {
                out = dutyMin;
            }
        }
        duty = out;

        // ---- 到位判据：连续 settleFrames 帧误差在带内 ----
        // 始终按原始目标判定：模式三把控制目标抬高 50 后，电机可能仍「差 50 没追上」，
        // 但按用户要求（按原目标）此时已经可以发射了。
        double settleErr = targetVel - currentVel;
        double settleBand = bandFor(targetVel);
        boolean nearBand = targetVel != 0 && Math.abs(settleErr) <= settleBand;
        if (nearBand) {
            if (settleCnt < settleFrames) {
                settleCnt++;
            }
        } else {
            settleCnt = 0;
        }

        // 模式状态机的「本帧」脉冲只在当前帧有效（updateDropState 开头会清零，这里不再重复）

        return out;
    }

    // ==================== 掉速应对状态机 ====================

    /**
     * 推进掉速检测状态机，并在本帧需要时设置各模式的动作（{@link #dropTriggered}）。
     *
     * <p><b>判据（对应 Dashboard 飞轮事件卡片）</b>：
     * <ol>
     *   <li><b>掉速触发</b>：原始误差 {@code ω*−ω > dropMinDepth}（默认 80 tick/s）。
     *       单帧即触发，不要求连续 N 帧、不延后帧数回算——掉速必须当帧就动作。</li>
     *   <li><b>掉速峰（速度谷底）</b>：触发后继续跟踪误差的局部极大值，
     *       误差一旦转头回落（速度开始回升）就进入回速段。</li>
     *   <li><b>二次掉速（多球）</b>：回速段里误差自最近低点<b>回升</b>超过
     *       {@link #dropReviveDepth}，且回升后重新超过 {@link #dropMinDepth}
     *       ——即回速曲线上出现向下拐点，判为下一颗球造成的又一次掉速，重新触发一遍动作。
     *       <b>不设不应期</b>：短时间内连发三颗球就触发三次。</li>
     *   <li><b>完全回速</b>：误差回到稳态误差带 {@code eBand} 以内，状态机回 {@link #DROP_IDLE}。</li>
     * </ol>
     *
     * <p>注意判据全部基于<b>原始目标</b>的误差（{@link #dropErr}），与模式三抬升后的控制目标无关，
     * 否则抬升会把自己「喂」成新的掉速。
     *
     * @param targetVel  原始目标转速 (tick/s)
     * @param currentVel 当前转速 (tick/s)
     * @param dt         本帧周期 (s)
     */
    private void updateDropState(double targetVel, double currentVel, double dt) {
        dropTriggered = false;
        dropErr = targetVel - currentVel;

        // 停机：清空状态机（停车期间没有「掉速」概念）
        if (targetVel == 0) {
            resetDropState();
            return;
        }

        // ---- 布防（对应 Dashboard 的 SEGMENT_ARM_ABS）----
        // 只有「先到过目标附近」才承认后面的误差是掉速。否则起转/换目标时误差从一开始就
        // 远超 dropMinDepth（瞄准距离一变，目标就抬 20 tick/s 以上），会被误判成掉速。
        if (!dropArmed) {
            double armBand = Math.max(dropArmAbs, eBandForDrop());
            if (Math.abs(dropErr) <= armBand) {
                dropArmed = true;
            }
            return;
        }

        if (dropErr > dropMinDepth) {
            switch (dropPhase) {
                case DROP_IDLE:
                    triggerDrop();
                    break;
                case DROP_RECOVERING:
                    // 回速拐点：误差自低点回升够多，且重新超过最小跌幅 → 下一颗球
                    if (dropErr > dropLowErr + dropReviveDepth && dropErr > dropMinDepth) {
                        triggerDrop();
                    } else if (dropErr < dropLowErr) {
                        dropLowErr = dropErr;
                    }
                    break;
                default: // DROP_FALLING：还在往下掉（或刚开始回），只更新峰与低点
                    if (dropErr > dropPeakErr) {
                        dropPeakErr = dropErr;
                        dropLowErr = dropErr;
                        dropDepth = dropErr;
                    } else if (dropErr < dropLowErr) {
                        dropLowErr = dropErr;
                    }
                    break;
            }
        } else if (dropPhase != DROP_IDLE) {
            // 误差已经不大：要么还在往下掉但还没到门槛，要么已经在回速
            if (dropErr > dropPeakErr) {
                dropPeakErr = dropErr;
                dropDepth = dropErr;
            }
            if (dropErr < dropLowErr) {
                dropLowErr = dropErr;
            }
        }

        // 峰后误差回落 = 开始回速（速度在回升）
        if (dropPhase == DROP_FALLING && dropErr < dropPeakErr) {
            dropPhase = DROP_RECOVERING;
        }

        // 各模式的阶段迁移
        switch (mode) {
            case MODE2_LOCK_DUTY:
                if (lockDutyActive) {
                    dropLockRemainSec -= dt;
                    if (dropLockRemainSec <= 0) {
                        // dropLockHoldSec ≤ 0 也走这条：时长用完即刻解锁，不会永远钉住
                        dropLockRemainSec = 0;
                        lockDutyActive = false;
                    }
                }
                break;
            case MODE3_BOOST_TARGET:
                // 转速已回到掉速前目标附近 → 撤掉抬升
                if (boostOn && dropErr <= boostReleaseFrac * eBandForDrop()) {
                    boostOn = false;
                }
                break;
            case MODE4_KP_SCHEDULE:
                // 进入回速带才换减速 kp。两个条件缺一不可：
                //   ① 必须已经过了谷底（DROP_RECOVERING）——否则「跌幅刚过 dropMinDepth、
                //      但误差仍在 3 倍带内」的瞬间会立刻跳到减速档，加速档一帧都用不上；
                //   ② 误差落入 recoverFrac×eBand。所以 recoverFrac 必须让
                //      recoverFrac×eBand > dropMinDepth，加速档才有实际行程（见参数注释）。
                if (kpStage == KP_ACCEL
                        && dropPhase == DROP_RECOVERING
                        && dropErr <= recoverFrac * eBandForDrop()) {
                    kpStage = KP_DECEL; // 换减速 kp，压住回速末端的冲劲
                }
                break;
            default:
                break;
        }

        // 完全回速：状态机复位，模式四恢复原 kp（模式二/三的动作各自按自己的条件退出）
        if (dropPhase != DROP_IDLE && dropErr <= eBandForDrop()) {
            dropPhase = DROP_IDLE;
            kpStage = KP_NORMAL;
        }
    }

    /** 判定出一次掉速：记峰、计数，并按当前模式触发动作（模式二/三/四各有不同的「反应」） */
    private void triggerDrop() {
        dropPhase = DROP_FALLING;
        dropPeakErr = dropErr;
        dropLowErr = dropErr;
        dropDepth = dropErr;
        dropTriggered = true;
        dropEventCount++;

        switch (mode) {
            case MODE2_LOCK_DUTY:
                // 锁占空比；重复掉速把计时刷回整段（用户要求：模式 2 刷新锁定时长）
                lockDutyActive = true;
                dropLockRemainSec = dropLockHoldSec;
                break;
            case MODE3_BOOST_TARGET:
                boostOn = true; // 立即抬高目标
                break;
            case MODE4_KP_SCHEDULE:
                kpStage = KP_ACCEL; // 立即换加速 kp
                break;
            default:
                break;
        }
    }

    /**
     * 掉速判据用的误差带。
     *
     * <p>用<b>原始目标</b>算，与 {@link #eBand}（可能基于模式三抬升后的目标）区分开：
     * 否则抬升目标会把误差带一并放大，回速判据跟着漂。
     */
    private double eBandForDrop() {
        return bandFor(lastTargetVel);
    }

    /** 清空掉速状态机（换目标 / 停机 / 复位时调用） */
    private void resetDropState() {
        dropPhase = DROP_IDLE;
        dropTriggered = false;
        dropErr = 0;
        dropPeakErr = 0;
        dropLowErr = 0;
        dropDepth = 0;
        boostOn = false;
        kpStage = KP_NORMAL;
        lockDutyActive = false;
        dropLockRemainSec = 0;
        dropArmed = false; // 换目标/切模式后必须重新布防，否则新目标的爬升段会被当成掉速
    }

    /**
     * 单步计算（内部推进 dt，<b>不含</b>母线电压）—— 兼容旧调用方式，实机请用带 vBus 的重载。
     *
     * <p>注意：Java 无法用「第三参数的含义」区分重载，因此<b>没有</b>
     * {@code calculate(t, ω, dt)} 这个三参数无电压版本。离线回放无电压列的旧日志请用
     * {@code calculate(t, ω, Double.NaN, dt)}（等价于电压归一化关闭）。
     *
     * @param targetVel  目标转速 (tick/s)
     * @param currentVel 当前转速 (tick/s)
     * @return 占空比
     */
    public double calculate(double targetVel, double currentVel) {
        return calculate(targetVel, currentVel, Double.NaN);
    }

    // ==================== 内部工具 ====================

    /**
     * 稳态误差带：{@code max(settleFrac·|ω*|, 2·quantStep)}。
     *
     * <p>下限 2 个量化台阶是物理下限——再小就没有意义，编码器给不出那样的分辨率；
     * 上限保证高转速下相对误差不会被压到 0（否则永远「不到位」）。
     *
     * @param targetVel 目标转速 (tick/s)
     * @return 误差带 (tick/s)
     */
    private double bandFor(double targetVel) {
        double floor = 2.0 * quantStep;
        double relative = settleFrac * Math.abs(targetVel);
        return relative > floor ? relative : floor;
    }

    /**
     * 误差调度的速度滤波时间常数：{@code |e| ≤ eLoFrac·eBand} 用 tauVMax，
     * {@code |e| ≥ eHiFrac·eBand} 用 tauVMin，中间线性过渡。
     *
     * <p>拐点必须落在 eBand 附近：残余过冲 ≈ 饱和加速度 × τ(eBand)，
     * 若 eBand 处 τ 还停在 30 ms，1700 目标下会留下 1146×0.03 ≈ 34 tick/s 的过冲。
     *
     * @param absError 原始误差绝对值 (tick/s)
     * @return τ (s)
     */
    private double tauForError(double absError) {
        double lo = eLoFrac * eBand;
        double hi = eHiFrac * eBand;
        double blend;
        if (hi <= lo) {
            blend = 1.0;
        } else {
            blend = (absError - lo) / (hi - lo);
            if (blend < 0) {
                blend = 0;
            } else if (blend > 1) {
                blend = 1;
            }
        }
        return tauVMax + (tauVMin - tauVMax) * blend;
    }

    /** @return 电压读数是否有效 */
    private static boolean validVoltage(double v) {
        return !Double.isNaN(v) && v > 1.0;
    }

    /**
     * 母线电压低通：纯 EMA，τ={@link #tauBus}；读数无效时保留上一次的滤波值。
     *
     * <p><b>不在稳态时暂停更新</b>（{@code |e| ≥ eBand}）：发射瞬间速度被打掉几百 tick/s，
     * 远超到位带，所以整个发射窗口内 {@code vBusFilt} 保持「发射前」的值；速度回到带内后
     * 才继续跟踪。这是旧 inDrop 状态机唯一有实效的一半（另一半积分冻结与 |e|&lt;eBand 的
     * 积分门互斥，是死代码），去掉状态机后用误差门直接表达，不需要滞回、hold-off、超时重播种。
     *
     * <p>为什么需要这个窗口：单发把母线从 12.4 V 拉到 10.4 V 约 0.4 s，而 τ=1.0 s 的 EMA
     * 只走完 33%。不暂停的话，那 1/3 的跌落会被一直记着到恢复期末——此时速度已经追平、
     * P 项≈0，duty≈ff+i，多出来的 s 就是纯粹的助推。掉速+跌压同发场景（1900 目标、冲量 270、
     * 12.4→10.4 V/0.4 s）实测：暂停 +5.1 tick/s，不暂停 +12.0；2 V 深跌压 +6.6 对 +17.0。
     * 注意门限不能用 3·eBand（那等于旧状态机的进入条件，放得太早，只到 +10.0/+10.5）。
     *
     * <p><b>不要</b>退化成 {@code s = 12/V_raw}（被否决的 SimpleShooter 写法）：同样的 0.4 s
     * 跌落让 s 立刻跳 1.000→1.071，恢复期末过冲 +15.8→+24.1。
     *
     * @param vBus 原始电压读数 (V)
     * @param dt   步长 (s)
     */
    private void updateBusVoltage(double vBus, double dt) {
        if (!validVoltage(vBus)) {
            return;
        }
        if (!validVoltage(vBusFilt)) {
            vBusFilt = vBus; // 首次有效读数直接播种，避免从 0 爬升
            vBusFast = vBus;
            return;
        }

        // ---- 快腿：每拍都跟，永不冻结（tauBusFast ≤ 0 时关闭，快腿跟随慢腿） ----
        if (tauBusFast > 0) {
            if (!validVoltage(vBusFast)) {
                vBusFast = vBus;
            } else {
                double aFast = dt / (tauBusFast + dt);
                if (aFast > 1) {
                    aFast = 1;
                }
                vBusFast += aFast * (vBus - vBusFast);
            }
        }

        // ---- 慢腿：不在到位带内 = 正在被扰动（发射、堵转、急变速），此拍不吸收电压读数 ----
        // 目标为 0（停机滑行）时不判：那会儿误差天然很大，但电压读数仍然是可信的。
        if (lastTargetVel != 0.0 && Math.abs(errorRaw) >= eBand) {
            return;
        }
        double alpha = dt / (tauBus + dt);
        if (alpha > 1) {
            alpha = 1;
        }
        vBusFilt += alpha * (vBus - vBusFilt);
    }

    /**
     * 选出本拍参与 {@code s} 计算的母线电压：<b>欠速时</b>取两条腿中较低的一条，其余时间用<b>慢腿</b>。
     *
     * <p><b>为什么需要这条快腿</b>：慢腿在大误差窗口内被刻意冻结（见 {@link #updateBusVoltage}），
     * 于是整个发射窗口 {@code s} 都停在「发射前」的值。实测 1900 目标、母线 12.4→10.7 V 时，
     * 冻结的 {@code s=0.956} 而真值该是 1.12：前馈占空比少 17%，退出饱和的误差门限
     * {@code e*=(1−ff)/kp} 从 79 被推到 145，满占空比提前 0.1~0.15 s 退出。
     *
     * <p><b>为什么必须带符号</b>（闭环预演得出，很反直觉）：回带之后母线还在 10.3 V 爬升，
     * 「真值 {@code s}=1.17」看着才是对的，但此刻飞轮已到目标转速——多出来的前馈是纯加速。
     * 实测/仿真一致：回带后继续用快腿，单发过冲 +32.4→+52.6 tick/s（多 20），
     * 而只对欠速帧（{@code e_raw>0}）用快腿时过冲 +33.5（几乎无差）、满占空比仍从
     * 0.198 s 涨到 0.220 s。所以快腿只借「掉下去」的信息，不借「还在低位」的信息。
     *
     * <p><b>为什么还要 {@code min()}</b>：只有「快腿确实低于慢腿」才说明母线正在掉；
     * 若快腿反而更高（母线在回爬），用慢腿更保守。
     *
     * @return 本拍用于 {@code s} 的母线电压 (V)；未采样时为 NaN
     */
    private double updateBusForScale(double dt) {
        boolean offBand = lastTargetVel != 0.0 && Math.abs(errorRaw) >= eBand;

        // 交接计时：仍在带外则清零；刚回带则开始累加
        if (offBand) {
            busHandoffT = 0.0;
        } else if (offBandLast) {
            busHandoffT = 0.0; // 这一拍刚回带，从 0 开始
        } else if (busHandoffT < busHandoffSec) {
            busHandoffT += dt;
        }
        offBandLast = offBand;

        // 快腿未启用或未播种：退回单腿（与改动前完全一致）
        if (tauBusFast <= 0 || !validVoltage(vBusFast) || !validVoltage(vBusFilt)) {
            return vBusFilt;
        }
        // 只有「带外 + 欠速」才借快腿；过速（e_raw<0）时 s 偏大只会把过冲做得更大
        double fastPick = Math.min(vBusFast, vBusFilt);
        if (offBand) {
            return errorRaw > 0 ? fastPick : vBusFilt;
        }
        if (busHandoffSec <= 0) {
            return vBusFilt; // 默认：回带即刻退回慢腿
        }
        double w = 1.0 - Math.min(1.0, busHandoffT / busHandoffSec);
        return w * fastPick + (1.0 - w) * vBusFilt;
    }

    // ==================== 状态重置 ====================

    /** 重置全部瞬态状态（从开环切回闭环前调用），假定当前转速为 0 */
    public void reset() {
        reset(0.0);
    }

    /**
     * 重置全部瞬态状态，并用给定转速播种速度滤波器（避免切回闭环的瞬间产生假的误差冲击）。
     *
     * @param currentVelocity 当前实测转速 (tick/s)
     */
    public void reset(double currentVelocity) {
        integral = 0.0;
        velocityFilt = currentVelocity;
        errorRaw = 0.0;
        errorFilt = 0.0;
        eBand = 0.0;
        tauVUsed = tauVMax;
        duty = 0.0;
        lastKSTerm = 0.0;
        lastFFTerm = 0.0;
        lastPTerm = 0.0;
        lastITerm = 0.0;
        integralActive = false;
        iFrozenT = 0.0;
        settleCnt = 0;
        lastTargetVel = Double.NaN;
        // 母线电压两条腿一并复位：不清会让开环切闭环瞬间带着上一条腿的脏值
        vBusFilt = Double.NaN;
        vBusFast = Double.NaN;
        vBusForScale = Double.NaN;
        busHandoffT = 0.0;
        offBandLast = false;
        resetDropState();
        lastMode = mode;
        kpUsed = kp;
        lastTime = seconds();
    }

    // ==================== 读取 ====================

    /** @return 最近一次输出的占空比 */
    public double getDuty() {
        return duty;
    }

    /** @return 内部积分累计量 ∫e_f·dt (tick/s·s) */
    public double getIntegral() {
        return integral;
    }

    /** @return 最近一次的静摩擦前馈分量（占空比，已乘电压归一化系数） */
    public double getKSTerm() {
        return lastKSTerm;
    }

    /** @return 最近一次的前馈分量 kff·ω*（占空比，已乘电压归一化系数） */
    public double getFfTerm() {
        return lastFFTerm;
    }

    /** @return 最近一次的比例分量 kp·e_f（占空比） */
    public double getPTerm() {
        return lastPTerm;
    }

    /** @return 最近一次的积分分量（占空比，已限幅） */
    public double getITerm() {
        return lastITerm;
    }

    /** @return 滤波后的转速 (tick/s) */
    public double getVelocityFiltered() {
        return velocityFilt;
    }

    /** @return 最近一次的原始误差 ω*−ω (tick/s) */
    public double getErrorRaw() {
        return errorRaw;
    }

    /** @return 最近一次的滤波后误差 ω*−ωf (tick/s) */
    public double getErrorFiltered() {
        return errorFilt;
    }

    /** @return 当前稳态误差带 (tick/s) */
    public double getErrorBand() {
        return eBand;
    }

    /** @return 当前使用的速度滤波时间常数 (s) */
    public double getTauV() {
        return tauVUsed;
    }

    /** @return 母线电压滤波值（慢腿）(V)；未采样时为 NaN */
    public double getBusVoltageFiltered() {
        return vBusFilt;
    }

    /** @return 母线电压<b>快腿</b>滤波值 (V)；未启用或未采样时为 NaN */
    public double getBusVoltageFast() {
        return vBusFast;
    }

    /** @return 本拍实际参与 {@code s} 计算的母线电压 (V)（两条腿加权）；未采样时为 NaN */
    public double getBusVoltageForScale() {
        return vBusForScale;
    }

    /** @return 掉速期快腿是否启用（{@code tauBusFast > 0}） */
    public boolean isBusFastActive() {
        return tauBusFast > 0;
    }

    /** @return 当前电压归一化系数 s（未启用恒为 1） */
    public double getVScale() {
        return vScale;
    }

    // 注：isVoltageFrozen() 随状态机一并删除（2026-11-06）。
    // 调用方遥测列 inDrop / indrop / drop_g4 已同步移除。若 CSV 里还想要这一列，
    // 只能自己按 |e| 判个门限——那就是把已论证过要删的状态机重新加回来，别这么做。
    // 2026-12：可选掉速应对模式（mode ≠ MODE1）自带状态机，遥测见下方 getDropStateCode()。

    /** @return 积分当前是否在累加（false = 冻结或停机） */
    public boolean isIntegralActive() {
        return integralActive;
    }

    /** @return 是否已到位（连续 {@link #settleFrames} 帧误差在带内） */
    public boolean isSettled() {
        return settleCnt >= settleFrames;
    }

    /**
     * @return 量化极限环幅值下限 kp × 一个量化台阶（占空比）。
     *         工程上应 ≤0.05；超过 0.1 会跑出明显的量化极限环，须降 kp 或加滤波。
     */
    public double getKpQuantization() {
        return kp * quantStep;
    }

    // ==================== 读取：掉速应对模式 ====================

    /**
     * @return 掉速阶段编码：0 = 未掉速，1 = 掉速中（速度还在往下掉），2 = 回速中。
     *         遥测里用这个单列，比三列 boolean 省空间。
     */
    public int getDropStateCode() {
        if (dropPhase == DROP_FALLING) {
            return 1;
        }
        return dropPhase == DROP_RECOVERING ? 2 : 0;
    }

    /** @return 本帧是否新判定出一次掉速（单帧脉冲，模式动作的触发标记） */
    public boolean isDropTriggered() {
        return dropTriggered;
    }

    /** @return 本次/最近一次掉速的跌幅 (tick/s)：误差峰即速度谷底低于目标的量 */
    public double getDropDepth() {
        return dropDepth;
    }

    /** @return 自上次 reset 以来累计判定出的掉速次数（多球连发每次拐点都计一次） */
    public int getDropEventCount() {
        return dropEventCount;
    }

    /** @return 掉速判据用的原始误差 ω*−ω (tick/s)，与模式三抬升无关 */
    public double getDropErrorRaw() {
        return dropErr;
    }

    /** @return 模式三：目标抬升是否处于锁存状态 */
    public boolean isBoostOn() {
        return boostOn;
    }

    /** @return 模式四：当前 kp 档位编码：0 = kp，1 = kpAccel，2 = kpDecel */
    public int getKpStage() {
        return kpStage;
    }

    /** @return 本帧实际参与比例项计算的 kp（模式四会切换，其余模式恒等于 {@link #kp}） */
    public double getKpUsed() {
        return kpUsed;
    }

    /** @return 模式二：本帧是否正处于「锁定占空比」状态 */
    public boolean isLockDutyActive() {
        return lockDutyActive;
    }

    /** @return 模式二：锁占空比剩余时长 (s) */
    public double getDropLockRemainSec() {
        return dropLockRemainSec;
    }

    /**
     * @return 本帧是否已布防（误差到过目标附近，掉速判据才开始工作）。
     *         起转 / 刚换目标时为 {@code false}，此时掉速不会误触发。
     */
    public boolean isDropArmed() {
        return dropArmed;
    }
}
