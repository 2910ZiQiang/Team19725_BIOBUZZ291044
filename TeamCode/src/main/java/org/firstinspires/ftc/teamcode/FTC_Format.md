# FTC主程序架构规范

## 目录结构

一个标准的FTC主程序目录结构如下：

```
teamcode
├── Auto
|   ├── AutoActions
|       ├── ...（各种Action）
|   ├── AutoOpModes
|       ├── ...（各种AutoOpMode）
├── Controllers
|   ├── Chassis
|   ├── ...
├── Parameters
|   ├── HypParams
|   ├── TeamColor
|   ├── ...
├── Opmodes
|   ├── 主程序
|   ├── ...（各种Tester）
├── Processors
|   ├── RobotPosition
|       ├── RobotPosition(PinpointLocalizer.java)
|   |   ├── ...
|   ├── Vision
|       ├── limelightProcessor
|       ├── ...
├── roadrunner
├── utility
```

### Auto目录

Auto目录包含了小车的自动模式相关文件夹和文件。

AutoActions文件夹包含了小车自动模式的各个AutoAction文件，AutoAction文件是自动模式的控制程序，应当调用utility.ActionRunner类加载AutoActions文件夹中的action文件，实现自动控制。AutoActions文件夹下应当有一系列action派生类，命名为"...Action.java"，负责调用各个部件的类执行某个特定行为。

AutoOpModes文件夹包含了小车自动模式的主程序文件。

### Controllers目录

Controllers目录包含了小车各个部件的controller文件夹。每个controller文件夹应当以所控制的部件名称命名（如Chassis等），并包含该部件的控制代码。

每个部件的controller文件夹应当包含一个与文件夹同名的类作为主接口，该类的构造函数中应当初始化一切所需内容，且应当包含：

- 一个update方法，输入控制该部件的参数，用于在手动模式每帧调用，更新部件的状态。
- 一系列自动函数，用于执行一些自动设定的操作，供自动模式每帧调用。
  update函数和自动函数均应设计为非阻塞式，即在调用时不会阻塞主程序的执行。

### Opmodes目录

Opmodes目录包含了小车的主程序文件,各个Tester

主程序文件是比赛时直接运行的文件，通常以赛季名称命名

Tester文件用于测试部件功能，也应当放在Opmodes目录下，应当命名为"...Tester.java"。

### Parameters目录

Parameters目录包含了小车的参数文件夹，通常有：

- HypParams类，用于存储超参数
- TeamColor类，用于存储队伍颜色

### Processors目录

Processors目录包含了小车的信号处理器和状态估计器。

每个信号处理器应当以所处理的部件名称命名，并包含该部件的传感器读取及后处理代码。

状态估计器应当读取处理器和下属状态估计器的输出，并计算出该状态估计器的输出。 最终应当汇总到RobotPosition类，用于实时估计小车总状态，包括小车位姿，部件状态（如Sweeper是否有球）和与其有关的值（如是否位于发射区等）。

### utility目录

utility目录包含了小车的工具类，通常有：

- actionRunner类，用于加载并执行action文件夹中的action文件。
- vector2d, vector3d类，用于表示2D和3D向量。
- 实现高级数学和物理方法的工具包文件夹，如Algebra, Geometry, RK4等，可从github下载。
  utility下的任何程序都不应当直接或间接地控制小车的部件，也不能依赖Controllers目录下的类，但可以调用roadrunner中的工具类

## 基本代码规范

### 单位

所有程序应当使用统一的单位：

- 距离：英寸
- 角度：弧度(逆时针为正)
- 时间：秒/毫秒
- 质量：千克

有些官方类的单位与此不同，程序内应当在调用时立即转换

### 基本量命名：

以下量在所有程序中的名称均应相同：

- 小车绝对位置：x, y
- 其他物体绝对位置：Abs\_x, Abs\_y, Abs\_z
- 小车朝向：theta
- 小车绝对速度：Abs\_vx, Abs\_vy
- 小车相对速度：vx, vy, omega
- 相对位置：Rel\_x, Rel\_y, Rel\_z
- 相对方向：roll（滚转角，绕roadrunner x轴，即FTC SDK的y轴，左侧抬起为正）, pitch（俯仰角，绕roadrunner y轴，即FTC SDK的x轴，前仰为正）, yaw（绕z轴，左转为正，即偏航角）
- 绝对方向：Abs\_pitch, Abs\_yaw, Abs\_roll

### 类命名

以下类若用到，名称应当如下：

- RobotPosition类，用于实时估计总状态
- HypParams类，用于存储超参数
- Vector2D, Vector3D类，用于表示2D和3D向量。
- Chassis类，用于控制小车的底盘
- Limelight类，用于控制小车的Limelight相机
- Turret类，用于控制小车的炮塔
- Sweeper类，用于控制小车的集球器
- Grabber类，用于控制小车的抓取器

### 建系方法

FTC比赛中通常同时使用绝对坐标系和相对坐标系。

#### 绝对坐标系

绝对坐标系的定义如下：

**站在红方面向场地，原点位于中心，右x前y上z，单位长度1英寸**

![A square field with X, Y and Z axes shown.](https://ftc-docs.firstinspires.org/en/latest/_images/into-the-deep-field.png "A square field with X, Y and Z axes shown.")

![A diamond field with X, Y and Z axes shown.](https://ftc-docs.firstinspires.org/en/latest/_images/first-res-q-field.png "A diamond field with X, Y and Z axes shown.")

![A square field with X, Y and Z axes shown, with inverted ALLIANCE AREA.](https://ftc-docs.firstinspires.org/en/latest/_images/decode-field.png "A square field with X, Y and Z axes shown, with inverted ALLIANCE AREA.")

绝对坐标系通常用于全场定位，路径规划等。

#### 基准点与正方向

规定小车底盘的几何中心在地面的投影为小车的基准点。**若为4轮底盘，基准点为4轮接触地面点的对角连线交点**。小车的位置就是基准点的位置。

规定基准点指向底盘正前方的方向为小车的正方向。**若为4轮底盘，正方向由基准点指向小车前方两轮接触地面点连线的中点**。小车的前侧就是正方向指向的方向，左侧就是正方向水平逆时针转90度所指向的方向，后侧和右侧就是前侧和左侧的反方向。

#### 相对坐标系

相对坐标系（RoadRunner）的定义为：以小车的基准点为原点，以小车的**前侧为x轴正方向**，以小车的左侧为y轴正方向，以小车的上侧为z轴正方向。当小车位于(0,0,0)时，相对坐标系恰与绝对坐标系重合。

特别注意：FTC SDK内部的相对坐标系定义与roadrunner不同，以x为右，y为前，z为上，程序内应当将相对坐标转换为roadrunner坐标系。为方便读取imu数据，yawpitchroll的定义和正方向与FTC SDK保持一致。

相对坐标系通常用于底盘速度控制，落点预测等。

### 部分常用代码规范

#### HypParams类

HypParams类用于存储超参数。超参数是指所有取决于现实工程因素或临场战术设计而不干扰算法的量，例如：

- 场地尺寸（如场长、场宽、场高等）
- 小车工程参数
- 各代码超参（置信度等）
  超参应当通过直接测量或战术决策得到，而不需要标定或计算。如果一个量没有明确物理意义，或取决于其他超参（如线性回归得到），则不是超参，只能称为参数，应当在标定后硬编码到代码中，不存入HypParams类。例如：
- 飞轮转速与初速度的线性转换系数
- 弹道计算时使用的实验参数

#### RobotPosition类

RobotPosition类用于实时提供小车的本体感觉，如：

- 小车位姿和全场定位
- 小车部件相对位置
- 小车部件相对方向
- 小车部件绝对位置
- 小车部件绝对方向
- 小车部件状态（如Sweeper是否有球）和与其有关的值（如是否位于发射区等）。

该类应当为单例，使用getInstance方法获取实例。

## 开发规范

一个ftc功能的实现应当经历以下几步：

### 1. 策略分析

大多数功能的完全实现及其复杂，应当根据战术要求加以**简化**。具体简化到什么程度，应当在开发前决定，明确要解决的问题。开发的过程中，不再修改策略。

### 2. 数学推导

确定了要解决的问题后，就应当对问题做理论分析，提出一套可以解决问题的算法。一般的步骤包括：

- 数学建模：将问题转化为严谨的数学语言，并明确已知量和要求的量
- 数学推导：利用高等数学方法研究各个量之间的关系，解出要求的量的表达式
- 公开验证：将成果公开，经由成员评审，反复修正直到通过

理论成果完善后，应当将完整的建模，推导与结论整理成**docx和md格式**，存入prompt database本赛季文件夹下的**theory文件夹**中。文风应当简洁严谨，尽量使用数学表述而减少文字说明，便于以后vibe coding。

### 3. 程序开发

得到算法后，应当在主程序的合适位置将其实现：

- 对于全局功能（滤波器，方程求解）等，应当打包为包放入utility文件夹。
- 对于某个部件的特定功能，应当实现在对应部件下。
- 对于跨部件控制的功能，应当实现在actions或主程序中

确定了位置后，应当确定名称和架构。对于复杂的功能，应当将其实现为单个类。简单的功能可以直接实现为已有类的函数。

新建了类和函数后，应当根据之前的理论开始实现，建议直接用ai按照之前的docx文件生成代码。

完成后，应当**同步完成一个Tester**用于测试功能。

### 4. 功能验证

所有功能在比赛前都应当经过验证。若有问题，则按如下顺序检查:

- 检查代码实现是否符合理论要求
- 检查理论推导过程是否有误
- 检查建立的数学模型是否不够完善
- 检查当前策略是否过于复杂

修改优先级：**代码>理论结论>理论模型>策略**。在修改前者可以解决问题的情况下，应当避免修改后者。

## 架构规范

### 1. OpMode 与主循环

一个完整可执行的 FTC 程序称为 **OpMode（Operation Mode）**。

每个 OpMode 包含：

1. **init 序列**：创建对象、初始化参数；
2. **while 主循环**：反复执行，直到 Driver Station 发送结束指令。

主循环每执行一次称为 **一帧**，每秒帧数称为 **帧率**。该循环称为 **主循环（main loop）**。

每帧内，OpMode 会依次调用其他对象的 `update` 函数，称为 **更新（update）**。大多数对象每帧应更新一次。程序内通常用 `update` 函数封装全部更新功能，并包含该类的核心算法。

### 2. 每帧要做的四件事

在一帧中，程序主要完成四件事：

1. **信号处理**：读取并处理手柄和全体传感器的读数，这些读数统称为 **信号（Signal）**；
2. **状态估计**：根据上一帧记录的状态和当前处理完的信号，估计当前状态（State）；
3. **动作解算**：根据状态解算动作（Action）；
4. **控制**：根据动作控制执行器（Control）。

此外还有 **工具类（Utility）**，用于辅助以上计算。

典型功能对应关系：

| 环节   | 典型功能                               |
| :--- | :--------------------------------- |
| 信号处理 | 滤波（EMA）、Hive 角度解算、计算机视觉（色块分割/深度视觉） |
| 状态估计 | 定位（自适应 EKF）、球道计数（上升沿检测）、自动程序（状态机）  |
| 动作解算 | 自动瞄准（线性回归）、超持预防、动作预设、自动程序（状态机）     |
| 控制   | 定速/定位控制（PID）                       |

### 3. 分层嵌套对象结构

一个功能不一定只用一个对象实现。为了便于管理，应设计 **层层嵌套的对象结构**。这是本架构中非常重要的规范。

当一个对象被更新时，其 `update` 函数内应完成：

1. **根据上层对象的更新输入，计算所有下属对象的更新输入**；
2. **调用下属对象的** **`update`** **函数**，更新下属所有对象并读取输出；
3. **执行相应功能并计算自己的输出**，向自己的上层对象输出结果。

**不能跨层更新**。否则很容易导致同一个对象被重复更新，降低帧率。

以状态估计与信号处理为例，工具类省略：

```text
OpMode
  └─ RobotPosition（总状态估计器）
       ├─ AdaptiveEKF（融合定位器）
       │    ├─ MT1（视觉）
       │    │    └─ Limelight
       │    ├─ PinpointLocalizer（里程计）
       │    │    └─ Pinpoint
       │    └─ IMU
       └─ BallCounter
            └─ BreakBeam
                 └─ 光电门
```

计算顺序示例：

```text
MT1
Pinpoint
AdaptiveEKF
BreakBeam
BallCounter
RobotPosition
```

### 4. 非阻塞性要求

**帧内的更新算法必须是非阻塞的。**

否则帧率会暴跌，并同时阻碍其他算法的更新。只允许在主循环内使用阻塞式算法。

阻塞改非阻塞示例：炮台发射

**阻塞写法**

主循环内：

```text
// todo: 若按下 a，驱动飞轮，达速后触发扳机，返回是否已经发射
turret.update(robotPose, gamepad1.a)
```

炮台程序：

```text
bool turret.update(Pose2d robotPose, bool AllowLaunch):
    if (!AllowLaunch):
        shooter.update(vel: 0)
        trigger.update(launch: False)
        return False

    bool isReady = False
    while (!isReady):
        isReady = shooter.update(robotPose)
        trigger.update(launch: True)

    return True
```

问题：`while` 等待飞轮达速，属于阻塞式算法，会卡住主循环。

**非阻塞写法**

主循环只决定是否驱动飞轮，炮台自己决定是否发射：

```text
// 主循环内
// todo: 若按下 a，驱动飞轮，达速后触发扳机，返回是否已经发射
isTurretReady = turret.update(robotPose, gamepad1.a)
```

炮台程序：

```text
bool turret.update(Pose2d robotPose, bool isShooting):
    if (!isShooting):
        shooter.update(vel: 0)
        trigger.update(launch: False)
        return False

    if (shooter.update(robotPose)):
        trigger.update(launch: True)
        return True

    trigger.update(launch: False)
    return False
```

即：每帧检查一次飞轮是否达速，达速则触发扳机；否则本帧不触发，等待下一帧。

### 5. Init 序列规范

Init 序列内，执行顺序从左到右，工具类省略。对象初始化应完成：

1. **根据上层对象的初始化输入，计算所有下属对象的初始化输入**；
2. **调用下属对象的创建函数，创建下属所有对象**；
3. **赋值自己的参数，初始化自己**。

伪代码：

```text
def init(x):
    a = calc(x)
    b = A.init(a)
```

参数赋值顺序示例：

```text
MT1
Pinpoint
AdaptiveEKF
BreakBeam
BallCounter
RobotPosition
```

Init 同样遵循层层嵌套的对象结构，先创建下属对象，再初始化自身参数。

### 6. 其他非每帧函数

除了 `init` 和 `update`，很多对象还有一些无需每帧调用的函数，例如：

- 设置参数；
- 重置状态；
- 切换模式；
- 读取状态；
- 读取模式。
- 设置telemetry

这些函数的调用顺序同样遵循层层嵌套的对象结构，但**只有update函数可以读取硬件，其他接口只允许读取对象内部的变量**

- 不是所有对象都要被调用；
- 同一帧内也可以调用不止一次。

### 7. 工具类规范

工具类中包装了常用的计算逻辑，通常直接挂在一个其他对象下。工具类同样有 `init` 和 `update` 等。

- **工具类对象与其从属对象**：不接触任何硬件；
  - 从属对象包括下属对象、下属对象的下属对象、下属对象的下属对象的下属对象……；
- **非工具类的对象与其从属对象**：至少接触一个硬件。

工具类的制作需要同时保证**精度**，**抗扰性**，**通用性**，要求会比一般算法更高。

### 8.FTC 程序架构规范检查清单

1. 每个 OpMode 包含 init 序列和 while 主循环；
2. 每帧按“信号处理 → 状态估计 → 动作解算 → 控制”组织；
3. 使用层层嵌套对象结构管理功能；
4. 每个对象的 `update` 按“计算下属输入 → 调用下属 update → 计算自身输出”执行；
5. 禁止跨层更新，避免重复更新和帧率下降；
6. 帧内算法必须非阻塞，阻塞式算法只允许出现在主循环层；
7. 需要多种更新方式时使用方法重载，保持方法签名不同；
8. init 按嵌套顺序创建下属对象并初始化自身参数；
9. 非每帧函数也遵循嵌套结构，但不要求每帧调用；
10. 工具类不接触硬件

### 9. 飞轮遥测规范

飞轮（大小球发射机构）的转速是赛后复盘、掉速分析与 `tools/tuning/` 下整定脚本的唯一数据来源。
凡是含飞轮的 OpMode（主程序、自动程序、测试程序、标定程序）**必须每帧上报飞轮遥测**，
否则 Dashboard 飞轮看板与掉速分析拿不到数据。

#### 9.1 上报入口

- 含 `Turret` 字段的程序：在每帧 `telemetry.update()` **之前**调用 `turret.setTelemetry()`。
  该方法内部按嵌套结构依次调用 `yawController.setTelemetry()`、
  `shooterBig.setTelemetry()`、`shooterSmall.setTelemetry()`，不要绕过它直接调 `Shooter`。
- 自动程序同样要上报（自动阶段同样会掉速，是最重要的复盘数据）。
- 只有炮台局部变量的测试基类（如 `ActionTestBase`）：构造后调用 `publishTurretTelemetry(turret)`
  登记，由基类主循环每帧代为调用。
- 自建模拟程序（如 `FlywheelDashTestOpMode`）按 9.3 的测试程序口径自行 `addData`。

#### 9.2 必需 caption（`<device>` = 电机设备名，即 `shooterBig` / `shooterSmall`）

| caption | 含义 | 格式 |
| --- | --- | --- |
| `<device> speed target (tick/s)` | 目标转速 | 整数 |
| `<device> speed current (tick/s)` | 当前转速（滤波后） | `%.0f` |
| `<device> power` | 实际下发占空比（已限幅） | `%.4f` |
| `<device> duty kS` | 占空比分解：静摩擦补偿项 | `%.4f` |
| `<device> duty FF` | 占空比分解：速度前馈项 | `%.4f` |
| `<device> duty P` | 占空比分解：比例项 | `%.4f` |
| `<device> duty I` | 占空比分解：积分项 | `%.4f` |
| `<device> pitch` | 目标俯仰角 | `%.3f` |
| `<device> trigger released` | 推球机构是否释放 | boolean |
| `<device> ready` | 是否可发射（转速到位且俯仰到位） | boolean |

四项 `duty` 之和等于**限幅前**的计算输出，`power` 是限幅后的实际下发值；
两者不一致说明本帧被 `dutyMin/dutyMax` 截断，复盘时应以 `power` 为准、以四项之和判断控制器是否饱和。
Dashboard 飞轮看板用这四条反算「前馈 + PID」的组成曲线。

#### 9.3 测试程序口径

台架测试程序（`FlywheelTest`、`FlywheelDashTestOpMode` 等只跑一个电机、没有 `Turret` 的场景）
使用简化 caption，Dashboard 看板同样能识别：

| caption | 含义 |
| --- | --- |
| `Big target (tick/s)` / `Small target (tick/s)` | 大/小球目标转速 |
| `Big current (tick/s)` / `Small current (tick/s)` | 大/小球当前转速 |
| `Big power` / `Small power` | 大/小球占空比 |

单电机台架程序（`FlywheelRun`）使用扁平 caption，并**必须**先发 `flywheel side`：

| caption | 含义 |
| --- | --- |
| `flywheel side` | `BIG` / `SMALL`，指明下面这些扁平键属于哪一侧 |
| `target` / `velocity` / `duty` | 目标 / 当前 / 占空比 |
| `pTerm` / `iTerm` / `ffTerm` | 占空比分解（前馈 + PID） |

#### 9.4 注意

- caption 必须以设备名开头，大小球两个实例同名会互相覆盖（Dashboard 以 caption 为键）。
- 详细研究量（误差、tauV、母线电压、电流等）放在 `Shooter.telemetryDetailed` 开关之后，
  默认关闭以免 telemetry 包过大；但 9.2 表中的十项**始终上报**。
- 选择性发帧（为省带宽隔帧发）允许，Dashboard 会跳过缺失的帧而不是画 0；
  但飞轮目标与当前**必须同帧成对出现**，只发一个会让曲线出现虚假跳变。

#### 9.5 掉速应对模式诊断键（仅小飞轮）

`Shooter.SMALL_PARAMS.dropModesEnabled = true`，所以只有小飞轮会发布下面这些键（同样在
`telemetryDetailed` 开关之后）。大飞轮每帧被钉回 `MODE1_ORIGINAL`，不发布这些键。

| caption | 含义 |
| --- | --- |
| `shooterSmall drop mode` | 模式名，枚举 `MODE1_ORIGINAL` / `MODE2_LOCK_DUTY` / `MODE3_BOOST_TARGET` / `MODE4_KP_SCHEDULE` |
| `shooterSmall drop state` | `0` 未掉速、`1` 掉速中（速度还在掉）、`2` 回速中 |
| `shooterSmall drop armed` | 是否已布防（误差先到过目标附近才允许判掉速） |
| `shooterSmall drop depth (tick/s)` | 本次掉速深度（误差峰值） |
| `shooterSmall drop events` | 累计掉速次数 |
| `shooterSmall drop err raw (tick/s)` | 判据用的原始误差 |
| `shooterSmall lock duty active` / `lock duty remain (ms)` | 模式二：锁占空比状态与剩余时长 |
| `shooterSmall boost on` | 模式三：是否处于目标抬升状态 |
| `shooterSmall kp stage` / `kp used` | 模式四：`0` 原 kp、`1` kpAccel、`2` kpDecel / 本帧实际 kp |

参数本身在 Dashboard 的 `FlywheelDropParams` config 卡片里（全 `public static`，改动下一帧生效）。

### 10. 自动阶段遥测与状态机规范

自动阶段是复盘价值最高、也最难"看到"的一段程序：场上 30 秒跑完，人眼只看到结果，看不到它当时在第几个状态、等的是哪个 gate、还差多少时间。因此凡是**自动程序**（`@Autonomous` 的正式比赛程序、自动测试程序、以及 AutoEditor 解释执行的 `AutoProgram`）**必须**按本节口径上报，否则 AutoEditor 的状态展示器与时间轴回放拿不到数据。

> 完整的键名、帧格式、坐标系与协议定义见 `auto-editor/docs/CONTRACT.md §4`。本节只规定"什么必须发、什么时候发、命名怎么起"。

#### 10.1 三类自动程序的共同义务

每个自动程序的主循环每帧（`telemetry.update()` 之前）必须完成三件事：

1. **状态**：当前状态机状态名 + 当前状态已停留时长；
2. **进度**：全程序已用时长与剩余时长（对接 `HypParams.AUTONOMOUS_DURATION_MS`）；
3. **位姿**：`RobotPosition.getInstance().update()` 之后的 `x, y, theta`，供轨迹绘制。

这三件事由 `utility/AutoTelemetryPublisher` 统一发布，OpMode 只需每帧调一次 `publisher.publish(state, nodeId, actionRunner)`。**不要各写各的**，否则键名一散，状态展示器就得为一个程序写一份适配。

#### 10.2 必需 caption（`auto.` 前缀，固定不可改）

| caption | 含义 | 格式 |
| --- | --- | --- |
| `auto.state` | 当前状态机状态名（枚举名原样） | String |
| `auto.node.id` | 当前 IR 节点 id；手写程序填状态名亦可 | String |
| `auto.elapsed(ms)` | 自动阶段已用时长 | long |
| `auto.remaining(ms)` | 距 `AUTONOMOUS_DURATION_MS` 剩余时长 | long |
| `auto.shots` | 已发射/目标发射，如 `2/4` | `int/int` |
| `auto.cycles` | 已完成循环数 | int |
| `auto.gate` | 当前正在等待的条件及其真假，如 `shots>=4 (false)` | String |
| `auto.inForbidden` | 是否处于盟友活动区（防撞用） | boolean |
| `auto.zones` | 当前时刻生效的队友区域名，逗号分隔 | String |
| `auto.queue` | ActionRunner 待执行队列（节点 id，逗号分隔） | String |

四条 `auto.state` / `auto.node.id` / `auto.elapsed(ms)` / `auto.remaining(ms)` **每帧必发**；其余允许选择性发帧以省带宽（展示器会跳过缺失帧而不是画 0）。但 `auto.shots` 的"已发射"与"目标"必须同帧成对出现，只发一个会让展示器出现虚假跳变。

#### 10.3 状态机显示指南

状态展示器靠 `auto.state` 建图、靠 `auto.node.id` 点亮当前节点，所以状态名必须满足：

- **一个状态一个名字，全程不变**。同一个状态在多处出现（比如循环里的第二次取球）应当复用同名状态，靠 `auto.cycles` 区分，不要起 `TO_EAT_POINT_2` 这种名字——否则展示器会把它画成两个互不相干的节点。
- **状态名不得包含 `|` `,` 空格以外的分隔符**；`auto.zones` / `auto.queue` 用 `,` 分隔，故状态名自身**不得含逗号**。
- 状态名应当**语义化且稳定**：`START_SHOOT` / `TO_EAT_POINT` / `EATING` / `TO_SHOOT_AREA` / `AIM_SHOOT` / `CYCLE_END` / `PARKING`。用中文或以 `S1/S2` 编号会让赛后复盘无法定位。
- 存在"等待外部条件"的状态（等 Turret ready、等球入膛、等队友让位）时，**必须**把该条件写进 `auto.gate`，格式 `条件表达式 (true|false)`。展示器会把 `false` 的 gate 显示成黄色等待态，这是判断"卡在哪"的唯一线索。
- 有条件分支的状态机，分支条件本身应当能由 `auto.*` 已有键复算出来——即不要引入只有电话线里才知道的隐变量。

#### 10.4 自动阶段的飞轮遥测

按 9.1，含 `Turret` 的自动程序**同样每帧** `turret.setTelemetry()`。自动阶段掉速往往比 TeleOp 更严重（连续发射、无人工间歇），是最重要的复盘数据，不得因为"自动跑得快、数据不多"而省略。

#### 10.5 AutoEditor 解释执行的程序的额外义务

由 `AutoProgram` 解释执行（`AutoProgramOpMode`）的程序除上述外，还须：

- 每帧把当前 IR 节点 id 写入 `auto.node.id`（这是编辑器里"状态机实时视图"高亮节点块的唯一依据）；
- 20Hz 把 `{ms, x, y, heading, nodeId}` 写入 `TraceRecorder`，形成可回放轨迹；
- 节点跳转时立即上报一次（不等下一帧采样），否则短节点会被完全跳过，回放里看不到。

## 组织规范

多个ftc功能应当按照特定的顺序组织实现：

### 1. 需求自上而下提出

拿到赛题后，应当**立即提出小车的大致部件结构并分析主程序策略和自动策略**。分析完成后，应当搭出主程序框架，并在需要调用的各个功能出用\*\*//todo\*\*注释说明所需的功能，对下层的controllers提出需求。接下来，应当继续搭出各个controllers的框架，并继续用todo注释提出需求，依次类推，直到单个功能简单到可以数学建模为止。

但有一情况例外：当上层代码提出需求过于复杂，以至于底层代码不能实现时，则应当由底层代码向上层代码提出**反向需求**。提出时应当在上层代码调用该底层功能处标识\*\*//rejected\*\*注释，并提出反向需求，说明如何修改使得底层可以实现。

### 2.各个理论独立推导

确定了所有需求后，就应当由负责理论分析的人员开始推导各个理论。理论的推导不需要互相依赖，可以独立同步地进行，相通的理论也可以互相借鉴。各个理论应当在赛题提出2个月内完善。此时工程也需要同步完成小车的详细设计，为程序落地做准备。

### 3. 功能自下而上实现

理论和工程设计工作均完成后，就可以开始逐步实现之前留下的todo注释。顺序为：

- 1\. 优先实现纯数学，或不依赖其他功能的单部件功能
- 2\. 若一个功能的所有依赖功能均完成，则可以开始实现。依次类推，自下而上地逐步实现。
- 3\. 最后完成自动的actions和主程序，完成全部代码

实现功能时应当**同步测试**，在比赛前全部完成所有功能的代码和测试。

### 4. update函数嵌套

特别地，若一个功能需要每帧调用，则应当提供一个update函数，这个函数不仅需要更新这个功能，还应当调用**一次**该功能直接依赖的每个功能的update函数。最终，在主程序和actions中，应当**每帧调用**直接依赖的所有功能的update函数，从而按依赖关系层层更新。

## 功能的更新

一场比赛后，往往可以发现当前策略的一些缺陷，此时就应当更新相应功能：

### 1.确定新策略

比赛结束后，应当立即讨论出action和主程序需要升级的功能和新功能，用todo注释记录。随后逐层分析，**自上而下地**确定所有需要更新的功能，并**一并更新控制图**。对于主程序和actions不需要的功能，可以研究有关理论备用，但没有实现的必要。

### 2.更新理论

对于既有功能的更新，应当尽量延拓现有理论成果；在现有成果不能满足需求时，应当尽量保持现有模型不变，扩充模型，重新推导结论。只有在当前模型不能满足需求时，才考虑重新建模。
对于新功能，按赛前新功能的开发方法提出新理论即可。

### 3.更新代码

根据新的理论，应当**自下而上**更新代码，确保代码与理论一致。实现时，应当尽量保留旧的代码，只增不删。只有当新理论与旧理论有显著差异时，才考虑重构代码。只有当一个功能的所有依赖功能均更新完成，才能开始更新。最后更新主程序和actions。

### 4.测试代码

更新代码后，应当**同步测试**，在比赛前全部完成所有功能的代码和测试。
若有问题，则按如下顺序检查:

- 检查新代码实现是否符合新理论
- 若推导了新结论，检查新理论推导过程是否有误
- 若建立了新模型，检查建立的数学模型是否不够完善
- 检查上层需求是否过于复杂
- 检查当前策略是否过于复杂

修改优先级：**代码>理论结论>理论模型>反向需求>策略**。

### 5.功能的回退

若经过反复修改，不能实现新策略，应当及时回退到旧策略，按以下优先级回退：

- 自下而上的修改功能的调用，改为调用旧代码
- 若旧代码已被删除，从github历史中恢复，直接自下而上地替换文件
- 若github的历史代码不存在或已经不适配当前程序，应当动用最后手段：从prompt database获取过去的提示词和理论文件，让ai**全部重写**。
  回退时也应当尽量保留新功能，若之后解决了新功能的bug，可以重新升级。

## 成果的总结

一个赛季结束后，应当总结该赛季推导的所有理论和实现的所有功能，分析其在之后赛季可以复用的地方，补充到prompt database对应文件的末尾。之后的赛季若引用了之前赛季的成果，应当将之前赛季的md或docx复制到当前赛季的相同位置，并按当前赛季需要加以补充。
