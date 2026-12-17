package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utility.AimGeometry;
import org.firstinspires.ftc.teamcode.utility.Shooter.FlywheelCalculator;
import org.firstinspires.ftc.teamcode.utility.Shooter.FlywheelDropParams;
import org.firstinspires.ftc.teamcode.utility.Shooter.FlywheelParams;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 单个发射器控制器：飞轮速度闭环 + 俯仰舵机 + 扳机舵机。
 *
 * <p><b>两个发射器共用一套控制律、各用一套参数</b>：实机是一个大球飞轮 + 一个小球飞轮，
 * 二者惯量、齿比、静摩擦都不同。所以飞轮参数不是静态裸字段，而是
 * {@link Params#flywheel}（类型 {@link FlywheelParams}）——大球持
 * {@code FlywheelParams.BIG}、小球持 {@code FlywheelParams.SMALL}，
 * 两套参数在 Dashboard 上独立可见、独立整定。
 *
 * <p><b>控制律与 {@code Controllers.Shooter.PrototypeShooter} 完全一致</b>（第 4 代，2026-10-22）：
 * <pre>
 *   duty = s·(kS·sgn(ω*) + kff·ω*) + kp·(ω*-ωf) + ki·∫(ω*-ωf)
 * </pre>
 * 计算逻辑全部在 {@link FlywheelCalculator}（{@code utility/Shooter}）里，本类每帧
 * {@code params.flywheel.applyTo(calculator)} 后调用一次 {@code calculate(...)}，
 * 因此台架上用 PrototypeShooter 标出来的参数可以原样搬到这里，两份代码不会漂移。
 *
 * <p><b>单位约定</b>：
 * <ul>
 *   <li>飞轮速度：{@link DcMotorEx#getVelocity()} 的默认单位 tick/s</li>
 *   <li>俯仰与扳机：舵机位置 [0, 1]（舵机空间，不一定是真实发射角度）</li>
 * </ul>
 *
 * <p><b>就绪判据</b>（{@link #update(int, double, boolean)} 的返回值）要求
 * 飞轮转速与俯仰舵机同时到位。俯仰舵机无位置反馈，因此以「目标变更后经过
 * {@link Params#pitchSettleTime} 秒」作为其到位的近似判据；飞轮侧用「误差在稳态带内」
 * 判定（{@link FlywheelCalculator#isSettled()}，连续 10 帧 ≈ 0.1 s）。
 */
@Config
public class Shooter {

    // ==================== 超参数 ====================

    // ==================== 自动瞄准模型（大球 M1~M3 / 小球 M4~M6） ====================

    /**
     * 射程 → 仰角模型（大球 M1 / 小球 M4）：余切线性回归。
     *
     * <p>{@code cot α = cotSlope · R + cotIntercept}，{@code α = atan2(1, cot α)}。
     * 射程先钳到 {@code [minRange, maxRange]}（不做外推），α 单位 rad，参数按 deg 标定后换算。
     */
    public static class PitchCotModel {
        /** 标定射程下限 (in) */
        public double minRange = 30.0;
        /** 标定射程上限 (in) */
        public double maxRange = 85.0;
        /** 余切模型斜率 (1/in) */
        public double cotSlope = 0.0;
        /** 余切模型截距（无量纲） */
        public double cotIntercept = 0.0;

        /** 供 Forge / Dashboard 反射使用的空构造 */
        public PitchCotModel() {
        }

        /** @return 参数是否可用于解算（有限值且区间有效） */
        public boolean isValid() {
            return Double.isFinite(minRange) && Double.isFinite(maxRange)
                    && minRange < maxRange
                    && Double.isFinite(cotSlope) && Double.isFinite(cotIntercept);
        }

        /** @return 射程对应的物理仰角 (rad)；射程钳到标定区间 */
        public double alphaRadFor(double range) {
            return Math.atan2(1.0, cotSlope * clampRange(range) + cotIntercept);
        }

        private double clampRange(double range) {
            if (!(range > minRange)) {
                return minRange;        // 含 NaN：退化为区间下限
            }
            return Math.min(range, maxRange);
        }
    }

    /**
     * 射程 → 飞轮转速模型（大球 M2 / 小球 M5）：按<b>射程平方 → 转速平方</b>做线性回归，即
     * {@code speed² = speedSlope · R² + speedIntercept}，解算时取 {@code speed = sqrt(speed²)}。
     * 射程先钳到 {@code [minRange, maxRange]}（不做外推）。
     */
    public static class SpeedModel {
        /** 标定射程下限 (in) */
        public double minRange = 30.0;
        /** 标定射程上限 (in) */
        public double maxRange = 85.0;
        /** 回归斜率 (tick/s)²/in²，对应自变量 x = R²、因变量 y = speed² */
        public double speedSlope = 0.0;
        /** 回归截距 (tick/s)²，对应因变量 y = speed² */
        public double speedIntercept = 0.0;

        /** 供 Forge / Dashboard 反射使用的空构造 */
        public SpeedModel() {
        }

        /** @return 参数是否可用于解算（有限值且区间有效） */
        public boolean isValid() {
            return Double.isFinite(minRange) && Double.isFinite(maxRange)
                    && minRange < maxRange
                    && Double.isFinite(speedSlope) && Double.isFinite(speedIntercept);
        }

        /** @return 射程对应的飞轮转速 (tick/s，未按 speedMax 钳制)；射程钳到标定区间 */
        public int speedFor(double range) {
            double clamped = clampRange(range);
            double speedSquared = speedSlope * clamped * clamped + speedIntercept;
            if (!(speedSquared > 0.0) || !Double.isFinite(speedSquared)) {
                return 0;       // 含 NaN / 非正 / 溢出：视为无有效转速
            }
            return (int) Math.round(Math.sqrt(speedSquared));
        }

        private double clampRange(double range) {
            if (!(range > minRange)) {
                return minRange;        // 含 NaN：退化为区间下限
            }
            return Math.min(range, maxRange);
        }
    }

    /**
     * 物理仰角 ↔ 俯仰舵机位置模型（大球 M3 / 小球 M6）：标定点分段线性插值。
     *
     * <p>{@code pitchPosPoints} 必须按升序排列，与 {@code pitchDegPoints}（实测仰角，deg）
     * 一一对应，至少 2 点。α 超出标定表端点时取端点位置（不做外推）。
     */
    public static class PitchInterpModel {
        /** 标定点的俯仰舵机位置（0~1，按升序） */
        public double[] pitchPosPoints = new double[0];
        /** 与 {@link #pitchPosPoints} 一一对应的实测物理仰角 (deg) */
        public double[] pitchDegPoints = new double[0];

        /** 供 Forge / Dashboard 反射使用的空构造 */
        public PitchInterpModel() {
        }

        /** @return 标定点表是否可用于插值（长度一致、≥2 点、有限值、pos 严格升序） */
        public boolean isValid() {
            if (pitchPosPoints == null || pitchDegPoints == null) {
                return false;
            }
            if (pitchPosPoints.length < 2 || pitchPosPoints.length != pitchDegPoints.length) {
                return false;
            }
            for (int i = 0; i < pitchPosPoints.length; i++) {
                if (!Double.isFinite(pitchPosPoints[i]) || !Double.isFinite(pitchDegPoints[i])) {
                    return false;
                }
                if (i > 0 && !(pitchPosPoints[i] > pitchPosPoints[i - 1])) {
                    return false;
                }
            }
            return true;
        }

        /** @return 仰角 (deg) 对应的舵机位置；越界取表端点，模型非法返回 NaN */
        public double posForAlphaDeg(double alphaDeg) {
            if (!isValid()) {
                return Double.NaN;
            }
            int n = pitchPosPoints.length;
            for (int i = 0; i < n - 1; i++) {
                double a0 = pitchDegPoints[i];
                double a1 = pitchDegPoints[i + 1];
                double lo = Math.min(a0, a1);
                double hi = Math.max(a0, a1);
                if (alphaDeg >= lo && alphaDeg <= hi) {
                    if (a1 == a0) {
                        return pitchPosPoints[i + 1];
                    }
                    double t = (alphaDeg - a0) / (a1 - a0);
                    return pitchPosPoints[i] + (pitchPosPoints[i + 1] - pitchPosPoints[i]) * t;
                }
            }
            // 超出标定表：取与 α 同侧的端点（表内 α 单调，方向由首尾决定）
            boolean alphaAscending = pitchDegPoints[n - 1] >= pitchDegPoints[0];
            if (Double.isNaN(alphaDeg)) {
                return pitchPosPoints[0];
            }
            return (alphaDeg < Math.min(pitchDegPoints[0], pitchDegPoints[n - 1]) == alphaAscending)
                    ? pitchPosPoints[0] : pitchPosPoints[n - 1];
        }

        /** @return 舵机位置对应的仰角 (deg)；越界取表端点，模型非法返回 NaN */
        public double alphaDegForPos(double pos) {
            if (!isValid()) {
                return Double.NaN;
            }
            int n = pitchPosPoints.length;
            for (int i = 0; i < n - 1; i++) {
                double p0 = pitchPosPoints[i];
                double p1 = pitchPosPoints[i + 1];
                if (pos >= p0 && pos <= p1) {
                    if (p1 == p0) {
                        return pitchDegPoints[i + 1];
                    }
                    double t = (pos - p0) / (p1 - p0);
                    return pitchDegPoints[i] + (pitchDegPoints[i + 1] - pitchDegPoints[i]) * t;
                }
            }
            if (Double.isNaN(pos) || !(pos > pitchPosPoints[0])) {
                return pitchDegPoints[0];
            }
            return pitchDegPoints[n - 1];
        }

        /**
         * 整表替换（标定测试程序运行中写入）。
         *
         * @param posAscending 按升序排列的舵机位置
         * @param alphaDeg     与之一一对应的实测仰角 (deg)
         */
        public void setPitchPoints(double[] posAscending, double[] alphaDeg) {
            this.pitchPosPoints = (posAscending != null) ? posAscending.clone() : new double[0];
            this.pitchDegPoints = (alphaDeg != null) ? alphaDeg.clone() : new double[0];
        }
    }

    /** 自动瞄准的单发射器解算结果 */
    public static class ShotSolution {
        /** 所需平转角（rad，0 = 车头，逆时针为正） */
        public final double yaw;
        /** 射程（英寸） */
        public final double range;
        /** 选中的俯仰舵机位置 */
        public final double pitch;
        /** 对应飞轮转速 (tick/s，已按 speedMax 钳制) */
        public final int speed;
        /**
         * 请求射程是否落在有效区间 {@code [minRange, maxRange]} 内。
         * false 表示射程已被钳到端点：速度/仰角只是端点近似，不应自动发射。
         */
        public final boolean rangeValid;

        public ShotSolution(double yaw, double range, double pitch, int speed, boolean rangeValid) {
            this.yaw = yaw;
            this.range = range;
            this.pitch = pitch;
            this.speed = speed;
            this.rangeValid = rangeValid;
        }
    }

    /**
     * 单个发射器的超参数。大球与小球各持一份实例，故各字段为实例字段。
     */
    public static class Params {
        /**
         * 飞轮速度环的完整参数集（前馈 / PI / 两个滤波器 / 电压归一化 / 量化判据）。
         * 大球传 {@link FlywheelParams#BIG}，小球传 {@link FlywheelParams#SMALL}；
         * <b>所有飞轮控制数值只在 {@link FlywheelParams} 里维护，本类不重复定义</b>。
         */
        public FlywheelParams flywheel = FlywheelParams.copyOf(FlywheelParams.BIG);

        // ---- 机械范围 ----
        /**
         * 俯仰舵机最小位置（机械行程下限）。
         *
         * <p>实机机械行程就是舵机全行程 <b>0~1</b>，故两项保持默认值，无需标定。
         * 手动瞄准直接用这两个值做行程映射（摇杆可以推到底），自动瞄准的解算结果
         * 由 {@link #solve} 钳进同一区间。
         */
        public double pitchMin = 0.0;
        /** 俯仰舵机最大位置（机械行程上限，见 {@link #pitchMin}） */
        public double pitchMax = 1.0;

        // ---- 自动瞄准：预载与连续模型 ----

        /** 该发射器预载最大飞轮转速 (tick/s)；预载解算超过该值时改用该值 + 当前解算仰角 */
        public int preSpeedMax = 2000;

        /**
         * 转速目标死区 (tick/s)：新解算值与当前目标之差小于该值时不改变目标。
         *
         * <p>自动瞄准下射程由位姿每帧重算（{@code speed = slope·range + intercept}），
         * 位姿噪声会让目标转速逐帧跳动；而 {@link FlywheelCalculator} 只要目标变化 1 tick/s
         * 就会把稳态计数清零，导致 {@link #isReady()} 永远不成立、扳机永不释放。
         * 取一个量化台阶（约 20 tick/s，对应射程约 0.6 in）作为死区即可消除该抖动。
         */
        public int speedDeadband = 20;

        /** 射程 → 仰角（余切回归），大球 M1 / 小球 M4 */
        public PitchCotModel pitchCot = new PitchCotModel();

        /** 射程 → 飞轮转速（线性回归），大球 M2 / 小球 M5 */
        public SpeedModel speedModel = new SpeedModel();

        /** 仰角 → 俯仰舵机位置（分段线性插值），大球 M3 / 小球 M6 */
        public PitchInterpModel pitchInterp = new PitchInterpModel();

        /**
         * 俯仰目标量化步长（舵机位置）：解算结果按该步长取整后再下发。
         *
         * <p>连续模型下射程噪声会让俯仰目标每帧微跳，而 {@link #updateMechanisms} 只要
         * 目标变化就会重置 {@link #pitchSettleTime} 的计时起点，导致 {@link #isReady()}
         * 永远不成立、自动扳机无法释放。量化后亚步长变化不再改写目标。
         */
        public double pitchQuantStep = 0.005;

        // ---- 扳机 ----
        /** 扳机释放（发射）时的舵机位置 */
        public double triggerOnPos = 1.0;
        /** 扳机关闭时的舵机位置 */
        public double triggerOffPos = 0.0;

        // ---- 就绪判据 ----
        /** 俯仰舵机动作时间 (秒)：目标变更后经过该时间即视为到位（转速判据见 {@link #fireSettleFrac}） */
        public double pitchSettleTime = 0.25;

        /**
         * 释放扳机的转速到位误差带比例（放宽版）。
         *
         * <p>控制侧的到位判据用 {@link FlywheelParams#settleFrac}（0.02），但那个误差带同时
         * 是<b>积分门限、电压冻结窗口、速度滤波拐点</b>的基准，放宽它会连带改变控制律。
         * 这里单独开一个只影响「是否允许释放扳机」的误差带比例：
         * {@code fireBand = max(fireSettleFrac·|ω*|, 2·quantStep)}，连续
         * {@link FlywheelParams#settleFrames} 帧落在带内即认为转速到位。
         *
         * <p>默认 0.05（±5%），比控制侧 0.02 更宽松，用于应对发射瞬间飞轮掉速导致的
         * 「迟迟不判到位、扳机不放」问题。设回 0.02 即退回与控制侧同带。
         */
        public double fireSettleFrac = 0.05;

        /**
         * 是否启用<b>飞轮掉速应对模式</b>（{@link FlywheelDropParams}）。
         *
         * <p><b>仅小球为 {@code true}</b>。大球保持 {@code false}：每帧被强制写回
         * {@link FlywheelCalculator.DropMode#MODE1_ORIGINAL}，控制算法与改动前逐位一致。
         * 这是一个实例开关而不是 Dashboard 字段：大球绝不允许被误切到实验模式。
         */
        public boolean dropModesEnabled = false;

        /** 供 Forge / Dashboard 反射使用的空构造 */
        public Params() {
        }

        /**
         * @param flywheel 该发射器的飞轮参数集
         */
        public Params(FlywheelParams flywheel) {
            this.flywheel = flywheel;
        }
    }

    /** 大球发射器超参数：飞轮参数指向 {@link FlywheelParams#BIG} */
    public static Params BIG_PARAMS = new Params(FlywheelParams.BIG);

    /** 小球发射器超参数：飞轮参数指向 {@link FlywheelParams#SMALL} */
    public static Params SMALL_PARAMS = new Params(FlywheelParams.SMALL);

    static {
        // 实机标定参数。共 6 个模型，大球 M1~M3 / 小球 M4~M6，参数与标定表互不共享：
        //       M1/M4: cot α = a·R + b（程序外拟合后填 cotSlope/cotIntercept）
        //       M2/M5: s² = k·R² + n（按射程平方→转速平方回归，程序外拟合后填 speedSlope/speedIntercept）
        //       M3/M6: α ↔ 俯仰舵机位置标定点（用 PitchInterpCalibration 标定后粘贴数组）
        //       任一模型未填完时 solve 安全回退（pitchMax + 转速 0，即不自动发射）。
        // 有效射程（区间外取端点、不外推）与预载转速上限，按发射器分别设置
        BIG_PARAMS.pitchCot.minRange = 15.0;
        BIG_PARAMS.pitchCot.maxRange = 65.0;
        BIG_PARAMS.speedModel.minRange = 15.0;
        BIG_PARAMS.speedModel.maxRange = 65.0;
        BIG_PARAMS.preSpeedMax = 1700;

        SMALL_PARAMS.pitchCot.minRange = 20.0;
        SMALL_PARAMS.pitchCot.maxRange = 60.0;
        SMALL_PARAMS.speedModel.minRange = 20.0;
        SMALL_PARAMS.speedModel.maxRange = 60.0;
        SMALL_PARAMS.preSpeedMax = 1850;

        // 大球 M1/M2（实机标定）：
        //   M1: cot α = 0.010089·R + 0.059100
        //   M2: s²   = 128.299·R² + 2120782
        BIG_PARAMS.pitchCot.cotSlope = 0.009089;
        BIG_PARAMS.pitchCot.cotIntercept = 0.059100;
        BIG_PARAMS.speedModel.speedSlope = 128.299;
        BIG_PARAMS.speedModel.speedIntercept = 2119782.0;

        //   M4: cot α = 0.008664·R + 0.219052
        //   M5: s²   = 198.1856·R² + 1485849
        SMALL_PARAMS.pitchCot.cotSlope = 0.008664;
        SMALL_PARAMS.pitchCot.cotIntercept = 0.219052;
        SMALL_PARAMS.speedModel.speedSlope = 198.1856;
        SMALL_PARAMS.speedModel.speedIntercept = 1485849.0;

        // M3（大球）/ M6（小球）：仰角 ↔ 俯仰舵机位置标定点。
        // 第一维为舵机位置（必须升序、与仰角一一对应），第二维为实测物理仰角 (deg)。
        BIG_PARAMS.pitchInterp.setPitchPoints(
                new double[]{0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0},
                new double[]{73, 72, 69.5, 65.8, 62.4, 59.7, 56.0, 53.5, 50.9, 49.5, 49.2});
        SMALL_PARAMS.pitchInterp.setPitchPoints(
                new double[]{0, 0.1, 0.2, 0.3, 0.4, 0.5},
                new double[]{66.4, 62.8, 59.3, 56.3, 54.3, 53.4});

        // 大球扳机位置：关闭 0.65 / 释放 0.4
        BIG_PARAMS.triggerOffPos = 0.65;
        BIG_PARAMS.triggerOnPos = 0.4;
        // 小球扳机位置：关闭 0.55 / 释放 0.3
        SMALL_PARAMS.triggerOffPos = 0.55;
        SMALL_PARAMS.triggerOnPos = 0.3;
        // 小球俯仰机械行程上限
        SMALL_PARAMS.pitchMax = 0.5;
        // 小飞轮启用掉速应对模式（大球固定模式一，见 Params#dropModesEnabled）
        SMALL_PARAMS.dropModesEnabled = true;
    }

    // ==================== 是否展开诊断遥测 ====================

    /** 是否在 6 行常规遥测之后展开飞轮控制量分解（整定/复盘时勾开） */
    public static boolean telemetryDetailed = false;

    // ==================== 运行时状态 ====================

    public final DcMotorEx motor;
    public final Servo pitchServo;
    public final Servo triggerServo;

    private final Params params;
    private final Telemetry telemetry;
    /** 飞轮电机设备名，同时用作遥测条目的前缀（大球/小球两个实例的 caption 必须可区分） */
    private final String name;
    /** 母线电压传感器（取全部正读数中的最小值） */
    private final Iterable<VoltageSensor> voltageSensors;
    /** 飞轮速度环计算器（与大球/小球各一份，避免状态串台） */
    private final FlywheelCalculator calculator = new FlywheelCalculator();

    /** 最近一次下发的目标转速 (tick/s，钳制后) */
    private int targetSpeed = 0;
    /** 最近一次下发的俯仰舵机位置（钳制后） */
    private double targetPitch = 0;
    /** 最近一次下发的扳机状态：true = 释放（发射） */
    private boolean triggerReleased = false;

    /** 上一次的俯仰目标，用于检测目标变更 */
    private double lastPitchCommand = Double.NaN;
    /** 俯仰目标最近一次变更的时刻 (秒) */
    private double pitchCommandTime = 0;
    /** 释放扳机判据的连续达标帧数（误差带用 {@link Params#fireSettleFrac}，帧数沿用飞轮 settleFrames） */
    private int fireSettleCount = 0;

    /** 最近一次下发的占空比（供遥测） */
    private double power = 0;

    /** 最近一次 update() 采到的飞轮转速 (tick/s)，供读取与遥测复用 */
    private double cachedVelocity = 0;
    /** 最近一次 update() 采到的电机电流 (A)，供读取与遥测复用 */
    private double cachedCurrent = 0;
    /** 最近一次 update() 采到的母线电压 (V)，无有效读数时为 NaN */
    private double cachedBusVoltage = Double.NaN;

    /**
     * @param hardwareMap      硬件映射
     * @param telemetry        遥测
     * @param motorName        飞轮电机设备名
     * @param pitchServoName   俯仰舵机设备名
     * @param triggerServoName 扳机舵机设备名
     * @param params           该发射器的超参数（大球传 {@link #BIG_PARAMS}，小球传 {@link #SMALL_PARAMS}）
     */
    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, String motorName,
                   String pitchServoName, String triggerServoName, Params params) {
        this.telemetry = telemetry;
        this.params = (params != null) ? params : BIG_PARAMS;
        this.name = motorName;
        this.motor = hardwareMap.get(DcMotorEx.class, motorName);
        this.pitchServo = hardwareMap.get(Servo.class, pitchServoName);
        this.triggerServo = hardwareMap.get(Servo.class, triggerServoName);
        this.voltageSensors = hardwareMap.voltageSensor;

        FlywheelParams fw = this.params.flywheel;
        motor.setDirection((fw != null && fw.motorReversed)
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        // 软件速度闭环：关闭固件速度环，让 setPower 直接控制功率
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // 飞轮惯性大，停转后让其自然滑行
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        if (fw != null) {
            fw.applyTo(calculator);
        }
        calculator.reset();

        pitchCommandTime = seconds();
    }

    /**
     * 每帧调用一次（不含扳机）：把目标钳制到可用范围后下发俯仰舵机，并对飞轮执行速度闭环。
     *
     * <p>与 {@link #update(int, double, boolean)} 的唯一区别是不触碰扳机。自动瞄准需要
     * 「先拿到本帧就绪结果、再决定是否扣扳机」，拆成两步后自动路径每帧只写一次扳机，
     * 而不是前一帧的"先关后开"两次写。
     *
     * @param speed 目标飞轮转速 (tick/s)，钳制到 [0, {@link FlywheelParams#speedMax}]；
     *              与当前目标之差小于 {@link Params#speedDeadband} 时保持原目标不变
     * @param pitch 目标俯仰舵机位置，钳制到 [{@link Params#pitchMin}, {@link Params#pitchMax}]
     * @return 飞轮转速与俯仰机构是否均已到位（即当前是否具备发射条件）
     */
    public boolean updateMechanisms(int speed, double pitch) {
        FlywheelParams fw = fw();
        double currentTime = seconds();

        // 钳制到可用范围
        int requestedSpeed = Math.max(0, Math.min(fw.speedMax, speed));
        // 死区：小改动不刷新目标，避免稳态判据被位姿噪声反复清零
        if (requestedSpeed == 0 || targetSpeed == 0
                || Math.abs(requestedSpeed - targetSpeed) >= params.speedDeadband) {
            targetSpeed = requestedSpeed;
        }
        targetPitch = Math.max(params.pitchMin, Math.min(params.pitchMax, pitch));

        // 舵机下发
        pitchServo.setPosition(targetPitch);

        // 俯仰目标变更时重新计时，用于近似判断舵机是否到位
        if (Double.isNaN(lastPitchCommand) || Math.abs(targetPitch - lastPitchCommand) > 1e-6) {
            lastPitchCommand = targetPitch;
            pitchCommandTime = currentTime;
        }

        // 飞轮速度闭环：参数每帧同步，Dashboard 改动即时生效
        fw.applyTo(calculator);
        // 掉速应对模式：只有小飞轮会把 Dashboard 上的模式与参数灌进来；
        // 大飞轮每帧被钉回模式一，控制算法与改动前逐位一致（用户要求：大飞轮不变）。
        if (params.dropModesEnabled) {
            FlywheelDropParams.applyTo(calculator);
        } else {
            calculator.mode = FlywheelCalculator.DropMode.MODE1_ORIGINAL;
        }
        // 本帧唯一的硬件采样点：转速 / 电流 / 母线电压全部缓存，getter 与遥测只读缓存
        cachedVelocity = motor.getVelocity();
        cachedCurrent = motor.getCurrent(CurrentUnit.AMPS);
        cachedBusVoltage = scanBusVoltage();

        // 释放扳机的转速就绪判据（放宽误差带）：只用 fireSettleFrac（比控制侧 settleFrac 松），
        // 帧数沿用飞轮 settleFrames。与控制侧的积分门/电压冻结/滤波拐点解耦，不影响控制律。
        double fireBand = Math.max(params.fireSettleFrac * Math.abs(targetSpeed), 2.0 * fw.quantStep);
        if (targetSpeed > 0 && Math.abs(targetSpeed - cachedVelocity) <= fireBand) {
            if (fireSettleCount < fw.settleFrames) {
                fireSettleCount++;
            }
        } else {
            fireSettleCount = 0;
        }

        power = calculator.calculate(targetSpeed, cachedVelocity, cachedBusVoltage);
        motor.setPower(power);

        return isReady();
    }

    /**
     * 机构目标 + 扳机一次下发（手动 / 测试路径）。
     *
     * <p>等价于 {@link #updateMechanisms(int, double)} 后紧跟 {@link #setTrigger(boolean)}；
     * 返回的是机构就绪结果，与扳机无关。
     *
     * @param release 扳机是否释放（true = 释放/发射）
     */
    public boolean update(int speed, double pitch, boolean release) {
        boolean ready = updateMechanisms(speed, pitch);
        setTrigger(release);
        return ready;
    }

    /** @return 飞轮参数；未配置时回退到大球参数（与构造时的方向推断保持同一口径） */
    private FlywheelParams fw() {
        return (params.flywheel != null) ? params.flywheel : FlywheelParams.BIG;
    }

    /**
     * 自动瞄准解算：由车辆位姿、球门位姿与发射器相对位置，解出所需平转角、射程，
     * 再按本发射器的 3 个连续模型（M1/M4 仰角、M2/M5 转速、M3/M6 仰角插值）算出俯仰位置与转速。
     *
     * <p>计算步骤：
     * <ol>
     *   <li>发射器地面投影 {@code p_s = p + R(θ)·relPos}；</li>
     *   <li>方位角 {@code β = atan2(y_g - y_s, x_g - x_s)}，所需平转角 {@code yaw = wrap(β - θ)}；</li>
     *   <li>射程 {@code d = ||p_g - p_s||}；</li>
     *   <li>仰角模型：{@code α = atan2(1, a·d̂ + b)}，{@code d̂} 为钳到标定区间的射程；</li>
     *   <li>插值模型：{@code α} 按标定点分段线性插值得到俯仰舵机位置，再按
     *       {@link Params#pitchQuantStep} 量化；</li>
     *   <li>转速模型：{@code s = k·d̂ + n}，取整后按 {@code speedMax} 钳制。</li>
     * </ol>
     *
     * <p>本方法只负责由位姿求 yaw 与射程，模型计算统一委托 {@link #solveAtRange(double, double)}，
     * 保证与"上层直接给射程"的路径共用同一份模型实现。
     *
     * @param robotPose 车辆位姿（场坐标系，x 车头方向基准）
     * @param goalPose  球门位置（仅 x/y 有效）
     * @param relPos    发射器旋转中心地面投影在车体相对坐标系中的坐标（x 车头、y 车体左侧）
     * @return 该发射器的解算结果
     */
    public ShotSolution solve(Pose2d robotPose, Pose2d goalPose, Vector2D relPos) {
        Vector2D shooterPos = AimGeometry.shooterGroundPos(robotPose, relPos);
        double range = AimGeometry.rangeTo(shooterPos, goalPose);
        double yaw = AimGeometry.bodyYaw(robotPose, shooterPos, goalPose);
        return solveAtRange(yaw, range);
    }

    /**
     * 用给定的平转角与射程套用本发射器的 3 个连续模型。
     *
     * <p>供上层在"射程不由球门点距离决定"时（例如共同瞄准模式按炮台指向到球门前沿的
     * 距离计算射程）直接传入射程；{@link #solve} 也委托本方法，保证模型只有一份实现。
     *
     * @param yaw   所需平转角（rad，0 = 车头，逆时针为正）
     * @param range 射程（英寸，模型内部再钳到标定区间）
     * @return 解算结果；模型未标定时退化为最高仰角 + 转速 0
     */
    public ShotSolution solveAtRange(double yaw, double range) {
        if (!params.pitchCot.isValid() || !params.speedModel.isValid()
                || !params.pitchInterp.isValid()) {
            // 任一模型未标定：退化为最高仰角 + 转速 0，保持机构安全
            return new ShotSolution(yaw, range, params.pitchMax, 0, false);
        }
        // 射程是否落在有效区间（区间外模型钳到端点，只能预载、不能自动发射）
        boolean rangeValid = Double.isFinite(range)
                && range >= params.pitchCot.minRange && range <= params.pitchCot.maxRange;
        // M1/M4: 射程 → 仰角；M3/M6: 仰角 → 舵机位置
        double alphaRad = params.pitchCot.alphaRadFor(range);
        double pos = params.pitchInterp.posForAlphaDeg(Math.toDegrees(alphaRad));
        // 量化：避免射程噪声让俯仰目标逐帧微跳、反复重置俯仰到位计时
        if (params.pitchQuantStep > 0) {
            pos = Math.round(pos / params.pitchQuantStep) * params.pitchQuantStep;
        }
        // M2/M5: 射程 → 转速
        return new ShotSolution(yaw, range, clampPitch(pos),
                clampSpeed(params.speedModel.speedFor(range)), rangeValid);
    }

    /** 把转速钳制到 [0, speedMax] */
    private int clampSpeed(int speed) {
        int max = (params.flywheel != null) ? params.flywheel.speedMax : Integer.MAX_VALUE;
        return Math.max(0, Math.min(max, speed));
    }

    /**
     * 把舵机位置钳制到机械行程 {@code [pitchMin, pitchMax]}。
     *
     * <p>实机机械行程为舵机全行程 0~1（{@link Params#pitchMin} / {@link Params#pitchMax} 的默认值），
     * 档位表的 {@code pitchPos} 必须落在其内。本方法在标定表填错（越界 / NaN）时兜底：
     * 越界值钳到端点，NaN 退化为最高档（安全姿态），保证下发给舵机的永远是行程内的有限值。
     *
     * @param pitch 目标舵机位置
     * @return 钳制后的舵机位置
     */
    private double clampPitch(double pitch) {
        if (!Double.isFinite(pitch)) {
            return params.pitchMax;
        }
        return Math.max(params.pitchMin, Math.min(params.pitchMax, pitch));
    }

    /**
     * @return 插值标定表中的最高俯仰位置（表为空/非法时返回 {@link Params#pitchMax}）。
     */
    public double getMaxPitch() {
        double max = Double.NEGATIVE_INFINITY;
        double[] points = params.pitchInterp.pitchPosPoints;
        if (points != null) {
            for (double pos : points) {
                if (Double.isFinite(pos) && pos > max) {
                    max = pos;
                }
            }
        }
        return Double.isFinite(max) ? clampPitch(max) : params.pitchMax;
    }

    /**
     * 仅更新扳机状态与舵机位置，不重算速度环。
     * 供自动瞄准在「本帧解算就绪」后单独扣扳机，避免用上一帧状态提前发射。
     *
     * @param release 扳机是否释放（true = 释放/发射）
     */
    public void setTrigger(boolean release) {
        triggerReleased = release;
        triggerServo.setPosition(release ? params.triggerOnPos : params.triggerOffPos);
    }

    /**
     * 停止发射：飞轮目标归零、扳机复位。
     * 俯仰舵机保持当前位置不变（不改动 {@code targetPitch}）。
     */
    public void stop() {
        targetSpeed = 0;
        triggerReleased = false;
        triggerServo.setPosition(params.triggerOffPos);
        motor.setPower(0);
        power = 0;
        fireSettleCount = 0;
        calculator.reset(cachedVelocity);
    }

    // ==================== 读取 ====================

    /**
     * @return 飞轮转速与俯仰机构是否均已到位。飞轮需在放宽误差带
     *         {@code max(Params#fireSettleFrac·|ω*|, 2·quantStep)} 内连续
     *         {@link FlywheelParams#settleFrames} 帧且目标非零，俯仰舵机以动作时间近似判断。
     */
    public boolean isReady() {
        boolean speedReady = targetSpeed > 0 && fireSettleCount >= fw().settleFrames;
        boolean pitchReady = seconds() - pitchCommandTime >= params.pitchSettleTime;
        return speedReady && pitchReady;
    }

    /** @return 该发射器的超参数（整定程序可改 {@code params.flywheel} 的字段） */
    public Params getParams() {
        return params;
    }

    /** @return 飞轮速度环计算器 */
    public FlywheelCalculator getCalculator() {
        return calculator;
    }

    /** @return 飞轮电机设备名 */
    public String getName() {
        return name;
    }

    /** @return 最近一次 update() 采到的飞轮转速 (tick/s) */
    public double getVelocity() {
        return cachedVelocity;
    }

    /** @return 最近一次下发的目标转速 (tick/s) */
    public int getTargetSpeed() {
        return targetSpeed;
    }

    /** @return 最近一次下发的俯仰舵机位置 */
    public double getTargetPitch() {
        return targetPitch;
    }

    /** @return 最近一次下发的扳机状态 */
    public boolean isTriggerReleased() {
        return triggerReleased;
    }

    /** @return 最近一次下发的占空比 */
    public double getPower() {
        return power;
    }

    /** @return 最近一次 update() 采到的电机电流 (A) */
    public double getCurrent() {
        return cachedCurrent;
    }

    /**
     * @return 最近一次 update() 采到的母线电压 (V)；无有效读数时 NaN
     */
    public double getBusVoltage() {
        return cachedBusVoltage;
    }

    /**
     * 遍历全部电压传感器采样母线电压：取所有正读数中的最小值。
     * 只在 {@link #update()} 内调用，其他接口只读 {@link #cachedBusVoltage}。
     */
    private double scanBusVoltage() {
        // HardwareMap 未提供电压传感器（如单元测试的空实现）时视为无有效读数
        if (voltageSensors == null) {
            return Double.NaN;
        }
        double result = -1;
        for (VoltageSensor sensor : voltageSensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) {
                result = (result < 0) ? voltage : Math.min(result, voltage);
            }
        }
        return result < 0 ? Double.NaN : result;
    }

    /**
     * 输出遥测（调用方需自行 telemetry.update()）。
     * caption 以设备名为前缀，避免大球/小球两个实例的条目互相覆盖
     * （FTC Dashboard 以 caption 为键，重名时后者覆盖前者）。
     */
    public void setTelemetry() {
        telemetry.addData(name + " speed target (tick/s)", targetSpeed);
        telemetry.addData(name + " speed current (tick/s)", "%.0f", cachedVelocity);
        telemetry.addData(name + " power", "%.4f", power);
        // 占空比分解（前馈 + PID 各项）常驻上报：Dashboard 飞轮看板要用它反算
        // duty 的组成（见 FTC_Format.md「飞轮遥测规范」）。四项之和 = 未限幅前的
        // 计算输出，power 是限幅后的实际下发值。
        telemetry.addData(name + " duty kS", "%.4f", calculator.getKSTerm());
        telemetry.addData(name + " duty FF", "%.4f", calculator.getFfTerm());
        telemetry.addData(name + " duty P", "%.4f", calculator.getPTerm());
        telemetry.addData(name + " duty I", "%.4f", calculator.getITerm());
        telemetry.addData(name + " pitch", "%.3f", targetPitch);
        telemetry.addData(name + " trigger released", triggerReleased);
        telemetry.addData(name + " ready", isReady());

        if (telemetryDetailed) {
            telemetry.addLine("-- " + name + " research --");
            telemetry.addData(name + " error raw (tick/s)", "%.0f", calculator.getErrorRaw());
            telemetry.addData(name + " error filt (tick/s)", "%.0f", calculator.getErrorFiltered());
            telemetry.addData(name + " tauV (ms)", "%.1f",calculator.getTauV() * 1000.0);
            telemetry.addData(name + " eBand (tick/s)", "%.0f", calculator.getErrorBand());
            telemetry.addData(name + " settled", calculator.isSettled());
            telemetry.addData(name + " vScale", "%.3f", calculator.getVScale());
            telemetry.addData(name + " vBus filt (V)", "%.2f", calculator.getBusVoltageFiltered());
            if (calculator.isBusFastActive()) {
                telemetry.addData(name + " vBus fast (V)", "%.2f", calculator.getBusVoltageFast());
                telemetry.addData(name + " vBus for s (V)", "%.2f", calculator.getBusVoltageForScale());
            }
            // 四项分解已移到上面的常驻段（duty kS / FF / P / I），这里不再重复
            // 上报同名数据，避免 telemetry 包体积翻倍。
            telemetry.addData(name + " kp*step", "%.4f", calculator.getKpQuantization());
            telemetry.addData(name + " current (A)", "%.2f", getCurrent());

            // ---- 掉速应对模式诊断（仅启用模式的实例，如小球） ----
            if (params.dropModesEnabled) {
                telemetry.addData(name + " drop mode", calculator.mode.name());
                // 0 = 未掉速，1 = 掉速中（速度还在掉），2 = 回速中
                telemetry.addData(name + " drop state", calculator.getDropStateCode());
                telemetry.addData(name + " drop depth (tick/s)", "%.0f", calculator.getDropDepth());
                telemetry.addData(name + " drop events", calculator.getDropEventCount());
                telemetry.addData(name + " drop err raw (tick/s)", "%.0f", calculator.getDropErrorRaw());
                telemetry.addData(name + " drop armed", calculator.isDropArmed());
                switch (calculator.mode) {
                    case MODE2_LOCK_DUTY:
                        telemetry.addData(name + " lock duty active", calculator.isLockDutyActive());
                        telemetry.addData(name + " lock duty remain (ms)",
                                "%.0f", calculator.getDropLockRemainSec() * 1000.0);
                        break;
                    case MODE3_BOOST_TARGET:
                        telemetry.addData(name + " boost on", calculator.isBoostOn());
                        break;
                    case MODE4_KP_SCHEDULE:
                        // 0 = 原 kp，1 = kpAccel，2 = kpDecel
                        telemetry.addData(name + " kp stage", calculator.getKpStage());
                        telemetry.addData(name + " kp used", "%.5f", calculator.getKpUsed());
                        break;
                    default:
                        break;
                }
            }
        }
    }
}
