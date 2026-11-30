# BIOBUZZ 定制的 Dashboard 前端 + “Test” 模式

这个目录是 **FTC Dashboard v0.5.1 官方 client 源码** 的本地副本（仅用于修改前端）。
机器人里的 Java 后端仍然使用官方 Maven 依赖
`com.acmerobotics.dashboard:dashboard:0.5.1`（见 `TeamCode/build.gradle`），
没有改动任何 Gradle 依赖。

> 完整的架构说明、扩展配方、构建排障与开发经验见
> [`BIOBUZZ_DASHBOARD_GUIDE.md`](./BIOBUZZ_DASHBOARD_GUIDE.md)。

工作方式：

```
机器人 App (TeamCode APK)
 ├─ 8080 端口：FtcRobotController 自带 Web 服务器
 │    └─ /dash/... →  APK 里的 assets/dash（本目录构建产物，覆盖 AAR 自带的旧版本）
 └─ 8000 端口：FtcDashboard 的 WebSocket 服务（遥测、@Config、OpMode 控制）
       ↑
浏览器 (http://192.168.43.1:8080/dash)  ← 本目录构建出的 React 应用连 8000 端口
```

所以：**改前端 ≠ 只改网页；前端必须重新打进 APK 的 assets，再重新安装 APK 才生效。**

## 新增的 “Test” 模式（右上角预设下拉里选择）

Test 预设是一个可上下滚动的长页面，按顺序包含：

**7 张固定窗口曲线**（窗口都是 1000 ms，进入即开始画）：

| 变量 | 数据来源 |
| --- | --- |
| `x` `y` `z` | OpMode 每帧发送的 0~100 随机数 |
| `a` `b` `c` | OpMode 每帧发送的 0~999 随机整数 |
| `o` | **故意不发送**：曲线应一直保持 0，用来验证“缺失变量置零” |

**全部 10 种官方视图**（对应 Custom 模式右上角 + 号里的列表）：
OpMode View、Field View、Graph View、Config View、Telemetry View、Logging View、
Camera View、Hardware View、Recorder View、Hardware Config View。

| 区块 | 组件 | 作用 |
| --- | --- | --- |
| 顶部 4 行 | `src/components/views/TestGraphView.tsx` | 固定变量 + 固定窗口的曲线，缺变量画 0 |
| 第 5~9 行 | 官方各 View 组件 | 与 Custom 模式里添加的视图一致（可交互） |

`TestGraphView` 的取数规则（对应需求“有则更新，无则置零”）：

- 每收到一个 telemetry packet，就产生一个点：
  `parseFloat(packet.data[variableKey])`；
- 如果这一帧没有该变量，或者值不是数字，就画 **0**（不是跳过）；
- 横轴用 packet 自己的 `timestamp`；`windowMs` 固定 1000。

预设本身注册在 `src/enums/LayoutPreset.tsx`：新增了 `TEST: 'TEST'` 和
`LAYOUT_DETAILS[TEST]`。Dashboard 右上角的下拉是遍历 `Object.keys(LayoutPreset)`
生成的，所以新增预设不需要改 `Dashboard.tsx`。

## 配套 OpMode

`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/DashboardTestOpMode.java`

- `@TeleOp(name = "DashTest (20 FPS)", group = "Test")`，不访问任何硬件；
- 绝对时间对齐 `50 ms` 一帧（20 FPS）；
- 每帧 `sendTelemetryPacket`：`x`/`y`/`z`（0~100 随机）、`a`/`b`/`c`
  （0~999 随机整数）、`runtime_s`（真实运行时间，秒）、`frame`（帧号），
  并 `addLine` 一行日志；**不发送 `o`**（用于观察置零）；
- **Field 视图**：每帧做一次随机游走（每帧最多 8 英寸、限制在 ±62 英寸内），
  用 `packet.fieldOverlay()` 画红色轨迹 + 蓝色机器人圆圈/朝向箭头；
  `new TelemetryPacket()` 默认携带 decode 场地底图，所以 Field 视图会显示
  “现有程序的地图 + 随机位姿”；
- **Camera 视图**：每 5 帧（约 4 FPS）生成一张 160x120 黑白随机噪点图，
  用 `FtcDashboard.getInstance().sendImage(bitmap)` 以 JPEG（base64）推给
  Dashboard；这是模拟摄像头输入，不依赖真实相机；
- 同时更新 Driver Station 的 telemetry，方便对照。

## 使用步骤

1. Android Studio 打开 `BIOBUZZ` 工程，直接 Run `TeamCode`（或 Build APK 后用
   `adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`）。
2. 电脑/手机连机器人 WiFi（Control Hub 为 `192.168.43.1`，RC 手机为 `192.168.49.1`）。
3. 浏览器打开 `http://192.168.43.1:8080/dash`。
4. 右上角预设下拉选择 **Test**。
5. Driver Station / Dashboard 的 OpMode 列表里选 **DashTest (20 FPS)**，Init → Start。
6. 页面从上往下：`x`/`y`/`z`/`a`/`b`/`c` 六条曲线各 1000 ms 滑动窗口，
   随后是横跨两列的 `o` 曲线（应恒为 0），再往下是 OpMode、Field、Graph、
   Config、Telemetry、Logging、Camera、Hardware、Recorder、Hardware Config
   十种官方视图。其中：
   - **Field**：场地底图（decode）上有一个蓝色机器人和红色随机游走轨迹，
     每帧都在动；
   - **Camera**：每 250 ms 换成一张新的黑白噪点图（模拟摄像头输入）。

> 如果页面顶部显示 “FTC Dashboard is Disabled”，先在 RC 菜单里执行
> Enable Dashboard（或运行 “Enable/Disable Dashboard” OpMode）。

## 修改前端后如何重新生成 APK 资源

本机没有全局 `yarn`，用 `npx` 调官方 yarn 1.x 即可（依赖已装过，可跳过 install）：

```powershell
cd G:\19725\code_part\project\BIOBUZZ\dashboard-client

# 首次或改过 package.json 时
npx -y yarn@1.22.22 install --frozen-lockfile --network-timeout 600000

# 构建（Windows 上必须把 TMP/TEMP 指到本地目录，否则 esbuild 会因
# “Access is denied” 清理临时文件失败）
New-Item -ItemType Directory -Force .tmp | Out-Null
$env:TMP = $env:TEMP = (Resolve-Path .tmp)
npx -y yarn@1.22.22 build

# 用新产物覆盖 APK 资产（TeamCode 的 assets 优先级高于 AAR）。
# 注意保留 assets\ 子目录：index.html 引用的是 /dash/assets/index.<hash>.js
Remove-Item ..\TeamCode\src\main\assets\dash -Recurse -Force
New-Item -ItemType Directory ..\TeamCode\src\main\assets\dash\assets -Force | Out-Null
Copy-Item .\dist\index.html ..\TeamCode\src\main\assets\dash\
Copy-Item .\dist\decode.webp ..\TeamCode\src\main\assets\dash\
Copy-Item .\dist\assets\* ..\TeamCode\src\main\assets\dash\assets -Recurse
```

然后重新 Run/Build APK。

构建时如果 Gradle 报 “insufficient memory / daemon disappeared”，是本机 commit
内存吃紧（Android Studio、浏览器等占满），可改用小堆构建（本机实测可用）：

```powershell
$env:JAVA_HOME = 'C:\Program Files\Java\jdk-20'
.\gradlew.bat --no-daemon --max-workers=1 "-Dorg.gradle.parallel=false" `
  "-Dorg.gradle.jvmargs=-Xmx512m -XX:MaxMetaspaceSize=256m -XX:ReservedCodeCacheSize=96m -XX:TieredStopAtLevel=1 -XX:CICompilerCount=2" `
  :TeamCode:assembleDebug --console=plain
```

（等价地：关掉一些占内存的程序，或在 `gradle.properties` 里临时调小
`org.gradle.jvmargs`。如果 Android Studio 的 Gradle daemon 正占着 1 GB 以上，
也可以先在 Studio 里 File → Invalidate Caches 之前用 `gradlew --stop`，
或直接关掉 Studio 再命令行构建。）

## 本次构建验证结果

- `npx yarn build` 通过（tsc + vite），产物 `dist/assets/index.33fe9cea.js`
  （515,434 B）+ `dist/assets/index.16a33bb0.css`。
- `:TeamCode:assembleDebug` 通过（小堆参数，约 36–50 s）；APK：
  `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`（约 54.99 MB）。
- 解包确认 `assets/dash/index.html` 指向 `/dash/assets/index.33fe9cea.js`，
  该 js 确实位于 `assets/dash/assets/` 下；bundle 内可搜到
  `waiting for `、`(window `、`"TEST"`、`Hardware Config View` 等字符串。
- APK 的 `assets/dash` 共 53 个文件：除新的 41 个外，官方 AAR 自带的
  `index.4c8ce9ca.js` 等旧 hash 资源也还在（index.html 不引用，仅多占约 0.5 MB）。
- 注意：拷资源时必须保留 `assets\` 子目录。若把 `dist\assets\*.js` 直接拷到
  `assets/dash/` 根下，index.html 会 404、页面白屏（本次踩过）。

## 从这里继续扩展

- **再加一条曲线**：在 `LayoutPreset.tsx` 的 TEST 布局里加一个
  `<TestGraphView variableKey="d" />`，并在 OpMode 里 `packet.put("d", ...)` 即可；
  `TestGraphView` 已参数化（`variableKey`、`windowMs`，默认 `x` / 1000）。
- **加新预设**：在 `src/enums/LayoutPreset.tsx` 里加字符串键 + `LAYOUT_DETAILS` 项，
  内容用 `TileGrid`/`Tile` 或现有视图拼装；下拉会自动出现。
- **从机器人发任意数据**：`TelemetryPacket.put(key, value)` 的值最终是字符串；
  发数字请确保 `Float.parseFloat` 可解析（Graph 视图只收可解析的 key）。
- **实时调参**：给任意类加 `@com.acmerobotics.dashboard.config.Config` 和
  `public static` 非 final 字段，Java 后端会通过 DexFile 扫描自动出现在
  Configuration 面板，改完立即生效（无需重启）。
