# BIOBUZZ Dashboard — Flywheel 预设

`Flywheel` 预设（下拉框里的 **Flywheel**）是给飞轮整定 / 发射掉速分析用的实时看板：
上面看遥测与 OpMode，中间四张目标 / 当前转速图，下面是被检测到的「起速 / 掉速」事件放大图。

```
┌───────────────┬───────────────┬─────────────────────────┐
│ Op Mode       │ Telemetry     │                         │
├───────────────┼───────────────┤   Configuration         │  ← 第 1 行：opmode / telemetry + 右侧大 config（跨两行）
│ 小飞轮 1s 窗口 │ 大飞轮 1s 窗口 │                         │  ← 第 2 行：1s 滚动窗口
├───────────────┴───────────────┴─────────────────────────┤
│ 飞轮事件（自动检测：起速 / 掉速）  —— 固定两行卡片高      │  ← 第 3 行：事件表
├─────────────────────────────────────────────────────────┤
│ 掉速期 duty 放大图（占空比 · 前馈 + PID）—— 固定两行卡片高 │  ← 第 4 行：duty 表
├───────────────┬─────────────────────────────────────────┤
│               │ 小飞轮 全时间 目标/当前                  │  ← 第 5 行：logging + 全时间
│ Logging       ├─────────────────────────────────────────┤
│               │ 大飞轮 全时间 目标/当前                  │  ← 第 6 行
└───────────────┴─────────────────────────────────────────┘
```

- 第 1 行：`Op Mode`、`Telemetry` 与右侧跨两行的 `Configuration`，和官方 Dashboard 一样可直接改配置项。
- 第 2 行：以 1 s 窗口滚动的目标 / 当前转速，**目标 = 橙色，当前 = 蓝色**，和 Dashboard 自带 Graph 一样按最新遥测批刷新。
  两张卡右上角各有一个「标定」开关，打开后换成标定特化的三个数字（见文末「标定特化」）。
- 第 3 行：事件卡片。每检测到一次起速 / 掉速，立即冻结一张放大图（0.3 s 前置 + 事件 + 1 s 后置）。
  卡片是**静态画一次**的，检测完成后不再逐帧重绘，不影响帧率。标题里给出：

  | 内容 | 说明 |
  | --- | --- |
  | 事件类型 | `起速 0 → 运转` / `起速 提速` / `掉速 / 回速` |
  | 绝对时间 | `HH:MM:SS.mmm`（本机时钟） |
  | 开转后 | 相对该飞轮第一次开转的时间 |
  | 掉速 | `掉速 N 球` + `① 最低 v · 跌深 d` + `回速 ① t s · 目标 v tick/s` + `峰值 duty（持续 x s）· 超调` |
  | 起速 | `from → to tick/s · 起速 t s` + `峰值 duty` |

  图内虚线：目标线（橙）、±2% 容差带（灰）、每球谷值（各自颜色，标 `① v`）。
- 第 3 / 4 行的高度按「正好两行卡片」固定，卡片多了在区内滚动，整页仍然只有一屏多一点；
  每张卡片右上角可单独收起（Dashboard 的 tile 图标）。
- 第 4 行：**掉速期 duty（占空比）放大图**，只统计掉速事件，卡片集合与第 3 行一一对应（同样最近 15 张、新的在左）。
  纵轴固定 `1.2 … -0.4`（不随数据缩放，方便横向比较不同球的饱和程度）。
  默认画 `duty`（浅色主题深灰 / 深色主题浅灰）+ 四条彩色分解线：`kS`（粉）、`FF`（绿）、`P`（黄）、`I`（紫），
  四条线之和等于限幅前的控制器输出，`duty` 是限幅后实际给电机的值。
  每球一段同色高亮带，峰值线标签写成 `① 峰值 0.983（0.02 s）`，和事件卡的分球编号一一对应。
  两个开关在右上角：「分解线」关掉只留 `duty` 单线；「显示」关掉整栏收起（只留标题），选择记在
  `localStorage`（键 `flywheelDutyChart`），刷新后保持。开关只切换重绘一次的静态图，不占帧率。
  机器人没上报 `duty kS/FF/P/I` 时只画 `duty` 一条线，连 `power` 都没有时卡片显示「该事件未上报 duty」。
- 第 5 / 6 行：左侧 `Logging` 跨两行，右侧小 / 大飞轮各一张从「开转」开始累积的全时间曲线，
  横轴是开转后的秒数；开转时刻取该飞轮第一条 `目标 > 0` 的样本。

## 多球（连发）掉速怎么分组

连发时一次目标速度下会出现好几个下降点。判定口径与测后判据集
`_flywheel/final_detector.py`（A0806 / B0810 两场实测数据标定）完全一致，
参数在 `src/flywheel/constants.ts`，实现在 `src/flywheel/detect.ts`：

1. **掉速带**：`band = max(2% × 目标, DROP_BAND_FLOOR = 40)`。误差 `目标 − 当前 > band` 才算是掉速。
   40 是量化下限，防止小目标时带宽过窄。
2. **起点 = 谷底**：一发球的 `tStart` 取这段误差里的**局部极大点**，也就是速度最低的那一点——
   **发射瞬间**。不是「刚跌破线」的那一点，这样画出来的高亮带正好罩住整段下跌。
3. **终点 = 回速峰**：`tEnd` 取起点之后误差的**第一个局部极小点**，也就是速度的第一个局部极大点。
   链尾那一发用同一条规则落到「完全回速 / 达速」的点上，不需要分支判断。
4. **最小跌幅**：`depth < DROP_MIN_DEPTH（80）` 只是量化台阶，不算一发；`depth > DROP_MAX_DEPTH（500）`
   是冷启动或换目标，也不算球。目标刚变过的那 7 个包内出现的谷同样跳过（那是被目标拉过去的，不是打的）。
5. **去重**：相邻两个谷距离 ≤ `DROP_PEAK_DEDUP_MS（120 ms）` 是同一个谷被量化台阶撕成两半，只留深的那个。
6. **剔「肩」**：一个跌到一半就停住、紧接着跌得更深的小台阶（`depth < 0.5 × 下一发 depth` 且间隔 ≤ 0.4 s）
   是同一发的延续，不算独立一发。用户在 A0806 上明确指出 1454.14 这种「跌幅过小」的不算。
7. **分链**：两发之间 **间隔 > `DROP_CHAIN_GAP_MS`（0.4 s）且中间已回速**（出现 `当前 ≥ 目标 − band` 的点）
   才断链、开新卡。只满足其中一个条件（间隔很小，或间隔大但飞轮还没回速）都并入同一条链——
   这正是用户口径「0.4 s 以内出现第二次掉速视为连发；**如果前一次未回速**，不受 0.4 s 限制」。
8. **判决**：一条链 1 发 = `单发`，2 发 = `连发 x2`，≥3 发 = `超级连发 xN`。
   **只看速度波形，不看扳机**：有些球需要扳机顶一下才上得去（`trig` 高），有些全程 `trig` 低也一样出球。
9. 掉速卡报每球的**最低值 / 跌深 / 跌幅**：`跌幅 = 上一球回速末速 − 本球谷速`（首发即自身跌深）。
   duty 卡同步按球分段标注。



## 数据来源：自动识别键名

页面顶部会打印当前命中的键名（`数据源：…`），三种飞轮程序都能直接用，不需要改配置：

| 程序 | 目标键 | 当前键 | duty 分解键 |
| --- | --- | --- | --- |
| Turret / Shooter（正式车） | `shooterBig speed target (tick/s)` | `shooterBig speed current (tick/s)` | `shooterBig duty kS / duty FF / duty P / duty I` |
| FlywheelTest / 模拟 OpMode | `Big target (tick/s)` | `Big current (tick/s)` | —（只有 `Big power`） |
| FlywheelRun（单电机台架） | `target` + `flywheel side` | `velocity` + `flywheel side` | `kS term / ffTerm / pTerm / iTerm` |

- 键名按「设备专有 → 台架扁平」的顺序匹配，谁先出现用谁。
- 台架扁平键（`target` / `velocity` / `duty`）必须带 `flywheel side`（`BIG` / `SMALL`）才知道属于哪个飞轮；
  `FlywheelRun` 已自动发布该键。没有该键时默认算作大飞轮。
- 小飞轮的扁平键（`Small target (tick/s)` 等）来自 `FlywheelTest`，两个飞轮会同时出图。
- 正式车的 4 条 `duty` 分解键由 `Shooter.setTelemetry()` 常驻发布（规范见
  `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/FTC_Format.md` 第 9 节「飞轮遥测规范」）；
  老代码里的 `kS term / FF term / P term / I term` 也认。

### 掉速应对模式（仅小飞轮）

小飞轮（`shooterSmall`）多了一个可选的掉速应对模式，参数在 Dashboard 的
`FlywheelDropParams` 卡片里改（模式是下拉框，改完下一帧生效）；大飞轮不受影响，始终是原算法。

开启 `Shooter.telemetryDetailed` 后，小飞轮会多出这些诊断键：

| 键 | 含义 |
| --- | --- |
| `shooterSmall drop mode` | 当前模式 `MODE1_ORIGINAL` / `MODE2_LOCK_DUTY` / `MODE3_BOOST_TARGET` / `MODE4_KP_SCHEDULE` |
| `shooterSmall drop state` | 状态机阶段：`0` 未掉速、`1` 掉速中（速度还在掉）、`2` 回速中 |
| `shooterSmall drop armed` | 是否已「布防」（误差到过目标附近才允许判掉速，防起转/换目标误判） |
| `shooterSmall drop depth (tick/s)` | 本次掉速深度（误差峰值） |
| `shooterSmall drop events` | 累计掉速次数（多球连发会累加，不设不应期） |
| `shooterSmall drop err raw (tick/s)` | 判据用的原始误差 |
| `shooterSmall lock duty active` / `lock duty remain (ms)` | 模式二：是否锁占空比 / 剩余锁定时间 |
| `shooterSmall boost on` | 模式三：是否处于目标抬升状态 |
| `shooterSmall kp stage` / `kp used` | 模式四：`0` 原 kp、`1` kpAccel、`2` kpDecel / 本帧实际使用的 kp |

这些键只用于调参观察，飞轮事件卡片的掉速分组仍按目标/当前转速自行检测，不依赖它们。

### 选择性发帧（省带宽）也不会画出假 0

为了减少 telemetry 发送量，机器人可以在部分帧里不发飞轮速度 / 目标这些键。页面按下面的规则处理：

- **每一侧单独判断**：某个包里只有大飞轮的键，就只给大飞轮记一个样本，小飞轮的曲线保持上一次的值；
  不再用「整包有没有飞轮键」一刀切，缺键也不会写成 0。
- **键存在但值为空**的帧同样跳过，不写样本。
- 曲线遇到空洞：间隔 ≤ `GAP_CONNECT_MS`（500 ms）用两点连线跨过去，间隔更大就断开不连，
  避免把一段没数据的空白画成一条斜线。
- 事件检测的稳定判定改成按**时间**（`SETTLE_MS` = 200 ms），不再数「连续 N 帧」；
  丢帧时帧数会变少，按帧数判定会永远凑不够。掉速的起点 / 终点由波形的局部极值定，同样与帧数无关。
  两个样本间隔超过 `SAMPLE_GAP_MS`（400 ms）时，正在计时的稳定重新开始计。

## 事件判定规则

规则与 `_flywheel/final_detector.py`（A0806 手标 126 球 / B0810 实测）逐条对齐，
参数在 `src/flywheel/constants.ts` 里改，实现见 `src/flywheel/detect.ts`：

| 参数 | 值 | 含义 |
| --- | --- | --- |
| `MIN_TARGET` | 500 tick/s | 目标低于它的段不检测（待机） |
| `TARGET_BAND` | 2% | 稳态容差带（掉速判定 / 回速判定都用它） |
| `DROP_BAND_FLOOR` | 40 tick/s | 掉速带下限：`band = max(2%·目标, 40)` |
| `DROP_MIN_DEPTH` | 80 tick/s | 谷的跌幅小于它只是量化台阶，不算一发球 |
| `DROP_MAX_DEPTH` | 500 tick/s | 谷的跌幅大于它是冷启动 / 换目标，不算球 |
| `DROP_PEAK_DEDUP_MS` | 120 ms | 相邻两谷近于它 = 同一个谷被量化撕开，只留深的 |
| `DROP_CHAIN_GAP_MS` | 400 ms | 分链间隔上限（还要「中间已回速」才真的断链） |
| `DROP_CHAIN_CLOSE_MS` | 400 ms | 末球回速后静置这么久没有新掉速，就把这张卡冻结出图 |
| `DROP_CHAIN_MAX_MS` | 3000 ms | 一条链最长开这么久，超时强制出图（防止一直不回速的卡挂住） |
| `SHOULDER_RATIO` | 0.5 | 剔「肩」：跌幅不到同链下一发的一半就不算独立一发 |
| `SEGMENT_ARM_ABS` / `DROP_ARM_PACKETS` | 60 tick/s / 2 包 | 先稳定在目标 ±60 内 2 个包，才允许触发掉速 |
| `SETTLE_MS` | 200 ms | 起速连续进带 200 ms 算稳定 |
| `PEAK_BAND` | 0.02 | 「峰值持续」= duty 停在峰值 ±0.02 内的最长区间 |
| `SAMPLE_GAP_MS` | 400 ms | 两个样本间隔超过它就重新计时，防止长空洞被当成「一直在带内」 |
| `STEP_THRESHOLD` | 500 tick/s | 目标阶跃 ≥ 它才算一次起速事件 |

- **起速**：目标从 0 抬到 ≥ 500（`0 → 运转`），或从已有转速再抬 ≥ 500（`运转 → 更高`，包含「还没稳就再抬」的合并情况）。
  事件在连续 200 ms 进带后结束（记为「起速 t s」），超过 8 s 没稳也收尾（记为「未稳定」）。
- **掉速**：起点是谷底（发射瞬间），终点是其后第一个局部极大（回速峰）；
  链尾那一发落到完全回速 / 达速的点上。每球记录最低值、跌深、跌幅、回速时间、峰值 duty（含持续时间）、超调。
- **多球**：两发间隔 > 0.4 s **且中间已回速** 才另起一张卡，否则并入同链按球分段标注。
- 目标一变就把尚未回速的掉速组收尾（和 python 脚本一致：只统计完整掉速）。
- 事件图只采该目标段的样本，目标切换后立即收尾，避免把下一段的上升算成「超调」。

### 用真实比赛数据标定过

上面几条不是拍脑袋定的，全部来自 `_flywheel/final_detector.py` 在实测 CSV 上的逐包回放：

- **A0806**（小飞轮 20102 包 / 1544 s / 13 Hz，手标 126 球）：召回 **126/126**，
  链长与链内位置判定各 **126/126**，连发跌幅误差中位 **+0.8 tick/s**。
  手标里 18 处「多出来的掉速」经用户复核：16 处是他自己漏标，1 处冷启动，1 处（1454.14）是「肩」。
- **B0810**（小飞轮 14045 包 / 1028 s / 13.6 Hz）：**76 球 / 51 条链**，
  单发 33 · 连发 x2 26 · 超级连发 x3 9 · 超级连发 x4 8。
  同一份数据机器自动切分只给出 44 段（把连发整段合并了），本判据比它多认出 32 球。
- **0.4 s 这个数在 A0806 上不是随手取的**：链内 onset 间隔 0.159–0.390 s，跨链最小 0.414 s，
  两个簇之间是空的。A0806 里「间隔 > 0.4 s」的 101 对中 94 对已回速（正常断链）、
  7 对未回速（按定义并入连发），两组的回速缺口分别落在 −20…32 与 50…72，正好卡在 `band = 40` 上。
- **扳机不能用来分发射 / 未发射**：B0810 上 `trig` 全程为低的 831.81/832.03 那组，
  用户在图上确认「就是发射出去了，不存在机械扰动」。所以判决只看波形。

## 保留策略

- 全时间曲线保留最近 30 分钟（`HISTORY_RETENTION_MS`），事件最多存 200 条（`MAX_EVENTS`）。
- 事件图最多同时显示最近 15 张（`MAX_EVENT_CARDS`），更早的事件只保留文字元数据，
  点击「更早的事件」展开；需要原始曲线时用 Logging 导出的 CSV 反算（`tools/tuning/analyze_launch_events.py`）。
- 「清空」按钮清掉事件与历史；**下一次 OpMode 启动时自动清空**（同一 OpMode 停止后数据保留，方便复盘）。

### 停止 / 断连后保留画面

停止或断连后画面不会立刻变空，可以停在场边看数据：

- 两个 1 s 窗口的时间轴跟着**数据**走（`xMax = 最后一个样本`，`xMin = xMax - 1000 ms`），
  不再跟浏览器挂钟；没有新数据时窗口冻结在最后 1 秒，不会随时间滑空。
- 全时间图、事件卡片本来就在内存里，停止后原样保留。
- 四个视图标题下会显示会话状态：`运行中` / `已停止 20:55:40 · 保留至下次启动` /
  `遥测中断 · 已保留`（超过 `STALL_MS` = 1.5 s 没收到遥测包算中断）。
- 清空时机只有一个：**下一次真正进入 RUNNING**（`activeOpModeStatus` 由非 RUNNING 变 RUNNING）。
  切换下拉框里的 OpMode、INIT、停止都不会清空。
- 收到的遥测包里没有任何飞轮键时整包忽略，避免停止瞬间写进一排 0 造成假归零；
  机器人时钟回退超过 1 s（换程序重新计时）会自动开新会话。
- 页面刷新会丢失这些内存数据，不做本地持久化；要长期留存请用 Logging 导出的 CSV。

## 没有机器时：模拟 OpMode

`FlywheelDashTest (Sim)`（`TeamCode/.../OpModes/FlywheelDashTestOpMode.java`）不接硬件，按一阶惯性模型生成
两个飞轮的目标 / 当前转速，键名与 `FlywheelTest` 一致：

- 周期 10 s：0 → 低速档（大 1600 / 小 1200）→ 低速档内 0.15 s 掉速扰动 → 高速档（大 2200 / 小 1800）→ 0。
- 参数在 Dashboard 的 `FlywheelDashTestOpMode` 分组里实时可改（`simTauSec`、`simDipDepth`、`simCycleSec` 等）。
- 用来验证：键名识别、1 s 窗口、全时间图、起速 / 掉速自动检测与事件卡片。
- 模拟 OpMode 只发 `Big/Small power`，不发 `duty kS/FF/P/I`，所以第 4 行只显示 duty 单线；
  要看四条分解线，用正式车的 `Turret/Shooter` 程序（`Shooter.setTelemetry()` 已常驻上报）。

## 构建与部署

```powershell
cd dashboard-client
New-Item -ItemType Directory -Force .tmp
$env:TMP = $env:TEMP = (Resolve-Path .tmp).Path
node .\node_modules\typescript\bin\tsc --noEmit          # 内存紧张时加 --max-old-space-size=3072
node .\node_modules\vite\bin\vite.js build

# 把构建产物同步进 APK 的 assets（必须保留 assets/ 子目录）
Remove-Item ..\TeamCode\src\main\assets\dash\* -Recurse -Force
Copy-Item .\dist\* ..\TeamCode\src\main\assets\dash -Recurse -Force

cd ..
$env:JAVA_HOME = 'C:\Program Files\Java\jdk-20'
.\gradlew.bat :TeamCode:assembleDebug
adb install -r TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
```

装好后打开 `http://192.168.43.1:8080/dash`（或 Dashboard 的地址），下拉框选 **Flywheel**，
按 `Ctrl+Shift+R` 强刷一次确保加载新前端。

## 文件清单

| 文件 | 作用 |
| --- | --- |
| `src/components/views/flywheel/FlywheelLayout.tsx` | 预设的 6 行布局，唯一挂载 `useFlywheelIngest()` 的地方 |
| `.../FlywheelVelocityView.tsx` | 1 s 滚动窗口（自绘 canvas，时间轴跟数据走） |
| `.../FlywheelFullView.tsx` | 全时间图（自绘 canvas） |
| `.../FlywheelEventArea.tsx` | 第 3 行：事件卡片网格、更早事件、清空 |
| `.../FlywheelEventTile.tsx` | 单张静态事件卡片 |
| `.../FlywheelDutyArea.tsx` | 第 4 行：掉速期 duty 放大图网格 + 两个开关 |
| `src/flywheel/engine.ts` | 遥测历史 + 两个检测器的唯一入口（单例 `flywheelEngine`） |
| `src/flywheel/detect.ts` | 起速 / 掉速状态机（与 `_flywheel/final_detector.py` 同口径） |
| `src/flywheel/keys.ts` | 键名自动识别（三种程序 + duty 分解键） |
| `src/flywheel/constants.ts` | 全部阈值与颜色 |
| `src/flywheel/chart.ts` | 通用 canvas 折线图（坐标轴 / 参考线 / 区间 / 抽稀） |
| `src/flywheel/eventChart.ts` | 事件放大图 + 卡片文案 |
| `src/flywheel/dutyChart.ts` | 掉速期 duty 放大图（含 kS/FF/P/I 分解线） |
| `src/flywheel/useDutyChartVisible.ts` | 「显示」开关的持久化（localStorage） |
| `src/flywheel/calibration.ts` | 标定特化：解析 `AimModelCalibrationSimple` 的「上一发」log、当前这一发、标定模式开关 |
| `.../FlywheelCalibrationBody.tsx` | 标定模式下卡片中间那块（pitch / vTgt / range 三个大号数字） |

## 标定特化（AimModelCalibrationSimple）

`AimModelCalibrationSimple` 每帧把「上一发」摘要打进 telemetry 的 log：

```
--- Last shot ---
ball=SMALL pos=0.100 pitch=62.8deg cot=0.514 vTgt=1320 vAct=1320 range=39.5in vTgt2=1742400 vAct2=1742400 range2=1560.1 err=-24.1 RDY 12.8V
```

还没打过球时第二行是 `(no shot recorded yet)`。非 Simple 版（`AimModelCalibration`）前面多一个
`Big#3 t=1.2s ` 前缀，所以解析按 token 抓、不锚定行首；`vTgt2=` / `range2=` 是平方项，
正则里 `=` 紧跟数值，不会被误当成 `vTgt=` / `range=`。

第 2 行的两张卡片各有一个「标定」开关（互不影响，**不持久化**，刷新即回到曲线模式）。
打开后标题与「等待飞轮遥测…」状态行保留，中间换成三个大号数字：

| 数字 | 字段 | 单位 | 颜色 |
| --- | --- | --- | --- |
| pitch | 舵机目标仰角 | deg | 紫 `#a78bfa` |
| vTgt | 该发目标速度（1 s 窗口那种 tick/s） | tick/s | 橙（同目标线）|
| range | 该发测距 | in | 绿 `#34d399` |

字号按「站在机器人旁看平板」定：数值 `text-4xl`、标签与单位 `text-sm` 且单位另起一行（`text-4xl`
的等宽 `1320` 约 86 px，拼上 `tick/s` 会在窄卡里溢出），值行 `leading-none` 把行高让给字号
（v1.2.3 由 `text-2xl` / `text-xs` 放大而来），顶栏 `ball= / RDY` 也是 `text-sm`。

映射（用户定的）：**标定哪一侧，数字就落在对侧那张卡** —— 打小飞轮（`ball=SMALL`）时数字显示在
「大飞轮 目标/当前（1s 窗口）」卡上，打大飞轮时显示在小飞轮卡上。所以本卡与最新一发同侧时
只写一句「最新一发来自本侧，标定数据显示在对侧那张卡」，不重复显示同一发数字。

同一发被机器人重复发送时不会刷新「更新于」时间（内容真的变了才算新的一发）；新一轮 opmode
启动时清空（与飞轮历史同策略）。标定模式下不订阅引擎、不重绘曲线。

