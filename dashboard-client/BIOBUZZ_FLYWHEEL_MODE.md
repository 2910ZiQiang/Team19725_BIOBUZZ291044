# BIOBUZZ Dashboard — Flywheel 预设

`Flywheel` 预设（下拉框里的 **Flywheel**）是给飞轮整定 / 发射掉速分析用的实时看板：
上面看遥测与 OpMode，中间四张目标 / 当前转速图，下面是被检测到的「起速 / 掉速」事件放大图。

```
┌───────────────────────┬───────────────────────┐
│ Op Mode               │ Logging               │  ← 第 1 行：log 与 opmode
├───────────────────────┼───────────────────────┤
│ 小飞轮 目标/当前（1s 窗口）│ 大飞轮 目标/当前（1s 窗口）│  ← 第 2 行：1s 滚动窗口
├───────────────────────┼───────────────────────┤
│ 小飞轮 全时间 目标/当前   │ 大飞轮 全时间 目标/当前   │  ← 第 3 行：全时间
├───────────────────────┴───────────────────────┤
│ 飞轮事件（自动检测：起速 / 掉速）                 │  ← 第 4 行：事件放大图
├───────────────────────────────────────────────┤
│ 掉速期 duty 放大图（占空比 · 前馈 + PID）         │  ← 第 5 行：掉速期 duty
└───────────────────────────────────────────────┘
```

- 第 2 行：以 1 s 窗口滚动的目标 / 当前转速，**目标 = 橙色，当前 = 蓝色**，和 Dashboard 自带 Graph 一样按最新遥测批刷新。
- 第 3 行：从「开转」开始累积的全时间曲线，横轴是开转后的秒数；开转时刻取该飞轮第一条 `目标 > 0` 的样本。
- 第 4 行：事件卡片。每检测到一次起速 / 掉速，立即冻结一张放大图（0.3 s 前置 + 事件 + 1 s 后置）。
  卡片是**静态画一次**的，检测完成后不再逐帧重绘，不影响帧率。标题里给出：

  | 内容 | 说明 |
  | --- | --- |
  | 事件类型 | `起速 0 → 运转` / `起速 提速` / `掉速 / 回速` |
  | 绝对时间 | `HH:MM:SS.mmm`（本机时钟） |
  | 开转后 | 相对该飞轮第一次开转的时间 |
  | 掉速 | `跌深 N (x%) · 回速 t s` + `峰值 duty · 超调` |
  | 起速 | `from → to tick/s · 起速 t s` + `峰值 duty` |

  图内虚线：目标线（橙）、±2% 容差带（灰）、掉速谷值（红）。
- 第 5 行：**掉速期 duty（占空比）放大图**，只统计掉速事件，卡片集合与第 4 行一一对应（同样最近 15 张、新的在左）。
  默认画 `duty`（浅色主题深灰 / 深色主题浅灰）+ 四条彩色分解线：`kS`（粉）、`FF`（绿）、`P`（黄）、`I`（紫），
  四条线之和等于限幅前的控制器输出，`duty` 是限幅后实际给电机的值。
  两个开关在右上角：「分解线」关掉只留 `duty` 单线；「显示」关掉整栏收起（只留标题），选择记在
  `localStorage`（键 `flywheelDutyChart`），刷新后保持。开关只切换重绘一次的静态图，不占帧率。
  机器人没上报 `duty kS/FF/P/I` 时只画 `duty` 一条线，连 `power` 都没有时卡片显示「该事件未上报 duty」。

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

### 选择性发帧（省带宽）也不会画出假 0

为了减少 telemetry 发送量，机器人可以在部分帧里不发飞轮速度 / 目标这些键。页面按下面的规则处理：

- **每一侧单独判断**：某个包里只有大飞轮的键，就只给大飞轮记一个样本，小飞轮的曲线保持上一次的值；
  不再用「整包有没有飞轮键」一刀切，缺键也不会写成 0。
- **键存在但值为空**的帧同样跳过，不写样本。
- 曲线遇到空洞：间隔 ≤ `GAP_CONNECT_MS`（500 ms）用两点连线跨过去，间隔更大就断开不连，
  避免把一段没数据的空白画成一条斜线。
- 事件检测的稳定 / 回速判定改成按**时间**（`SETTLE_MS` / `ARM_MS` = 200 ms、`RECOVER_MS` = 120 ms），
  不再数「连续 N 帧」；丢帧后帧数会变少，按帧数判定会永远凑不够。
  两个样本间隔超过 `SAMPLE_GAP_MS`（400 ms）时，正在计时的稳定 / 回速重新开始计。

## 事件判定规则

规则照搬 `tools/tuning/analyze_launch_events.py`，参数在 `src/flywheel/constants.ts` 里改：

| 参数 | 值 | 含义 |
| --- | --- | --- |
| `MIN_TARGET` | 500 tick/s | 目标低于它的段不检测（待机） |
| `TARGET_BAND` | 2% | 稳态容差带（掉速判定 / 回速判定都用它） |
| `TARGET_QUANT_STEP` | 20 tick/s | 转速量化步长，防止小目标时带宽过窄 |
| `DROP_DELTA_ABS` / `DROP_DELTA_FRAC` | 100 / 6% | 掉速触发：`目标 - 当前 > max(100, 6%·目标)` |
| `SETTLE_MS` / `RECOVER_MS` | 200 ms / 120 ms | 连续进带这么久才算稳定 / 回速（按时间不按帧，丢帧也不受影响） |
| `ARM_MS` / `ARM_MIN_MS` | 200 ms / 250 ms | 先稳定才允许触发掉速（避免起速阶段的假掉速） |
| `SAMPLE_GAP_MS` | 400 ms | 两个样本间隔超过它就重新计时，防止长空洞被当成「一直在带内」 |
| `STEP_THRESHOLD` | 500 tick/s | 目标阶跃 ≥ 它才算一次起速事件 |

- **起速**：目标从 0 抬到 ≥ 500（`0 → 运转`），或从已有转速再抬 ≥ 500（`运转 → 更高`，包含「还没稳就再抬」的合并情况）。
  事件在连续 200 ms 进带后结束（记为「起速 t s」），超过 8 s 没稳也收尾（记为「未稳定」）。
- **掉速**：稳态段内误差超过触发阈值开始，连续 120 ms 回到 2% 带内结束；记录跌深、回速时间、峰值 duty、超调。
- 目标一变就丢弃尚未回速的掉速事件（和 python 脚本一致：只统计完整掉速）。
- 事件图只采该目标段的样本，目标切换后立即收尾，避免把下一段的上升算成「超调」。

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
- 模拟 OpMode 只发 `Big/Small power`，不发 `duty kS/FF/P/I`，所以第 5 行只显示 duty 单线；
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
| `src/components/views/flywheel/FlywheelLayout.tsx` | 预设的 5 行布局，唯一挂载 `useFlywheelIngest()` 的地方 |
| `.../FlywheelVelocityView.tsx` | 1 s 滚动窗口（自绘 canvas，时间轴跟数据走） |
| `.../FlywheelFullView.tsx` | 全时间图（自绘 canvas） |
| `.../FlywheelEventArea.tsx` | 事件区：卡片网格、更早事件、清空 |
| `.../FlywheelEventTile.tsx` | 单张静态事件卡片 |
| `.../FlywheelDutyArea.tsx` | 第 5 行：掉速期 duty 放大图网格 + 两个开关 |
| `src/flywheel/engine.ts` | 遥测历史 + 两个检测器的唯一入口（单例 `flywheelEngine`） |
| `src/flywheel/detect.ts` | 起速 / 掉速状态机（与 python 脚本同口径） |
| `src/flywheel/keys.ts` | 键名自动识别（三种程序 + duty 分解键） |
| `src/flywheel/constants.ts` | 全部阈值与颜色 |
| `src/flywheel/chart.ts` | 通用 canvas 折线图（坐标轴 / 参考线 / 区间 / 抽稀） |
| `src/flywheel/eventChart.ts` | 事件放大图 + 卡片文案 |
| `src/flywheel/dutyChart.ts` | 掉速期 duty 放大图（含 kS/FF/P/I 分解线） |
| `src/flywheel/useDutyChartVisible.ts` | 「显示」开关的持久化（localStorage） |
