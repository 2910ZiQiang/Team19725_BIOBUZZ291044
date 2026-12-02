# BIOBUZZ 自定义仪表盘开发笔记

> 本文记录 2026-11-30 的 **Test 模式试点**：在官方 FTC Dashboard 的基础上，
> 不改机器人端 Gradle 依赖、只替换 APK 内的前端资产，完成了一套可交互的
> 自定义仪表盘页面 + 模拟数据 OpMode，并总结构建、排障与二次开发经验。
>
> 快速上手看 `BIOBUZZ_TEST_MODE.md`；想自己加功能看我这份笔记。

## 目录

1. [目标与边界](#1-目标与边界)
2. [系统架构](#2-系统架构)
3. [本次编写过程](#3-本次编写过程)
4. [现有功能](#4-现有功能)
5. [扩展指南](#5-扩展指南)
6. [构建与部署手册](#6-构建与部署手册)
7. [环境与排障](#7-环境与排障)
8. [经验与约定](#8-经验与约定)
9. [后续可做](#9-后续可做)
10. [附录](#10-附录)

---

## 1. 目标与边界

### 1.1 需求演进

| 轮次 | 需求 | 结果 |
| --- | --- | --- |
| 第一版 | 加一个 “Test” 预设：telemetry + OpMode 框 + 变量 `x` 的 1000 ms 曲线；同名变量有值则更新、无值则置零；配套 20 FPS 随机数据 OpMode | 完成，产出一个可上传的 APK |
| 第二版 | 把 Custom 模式右上角 “+” 里的 10 种官方视图全部放进 Test；再加 `y/z/a/b/c/o` 六张图（`o` 故意不发送） | 完成，9 行可滚动长页面 |
| 第三版 | Field 面板没有输入 → 用现有 decode 地图显示随机位姿；Camera 面板没有输入 → 推黑白随机图片 | 完成，Field 随机游走 + Camera 4 FPS 噪点 |

### 1.2 设计边界（很重要）

- **不改 Gradle 依赖**：机器人端仍然用官方 Maven 依赖
  `com.acmerobotics.dashboard:dashboard:0.5.1`（见 `TeamCode/build.gradle`），
  没有改 AAR、没有 `publishToMavenLocal`、没有改 AAR 源码。
- **只定制前端**：官方 client 源码（v0.5.1）拷到 `dashboard-client/`，加页面、加图、构建。
- **用资产覆盖**：构建产物拷进 `TeamCode/src/main/assets/dash/`，覆盖 AAR 自带的
  `assets/dash`，随 TeamCode APK 一起安装。
- **模拟数据 OpMode 不碰硬件**：不初始化任何电机/舵机/相机，只发 telemetry、
  场地画布和图片，保证任何机器人（甚至空配置）都能跑。

> 之所以不改 Gradle 依赖，是因为队伍平时用 Android Studio 直接 Run/上传 APK，
> 资产覆盖这条路对队员最透明：改前端 → 重新构建 APK → 上传，就生效。

---

## 2. 系统架构

### 2.1 两条通道

```
┌──────────────────────────── 机器人 App（TeamCode APK） ────────────────────────────┐
│                                                                                     │
│  FtcRobotController 自带 Web 服务器（端口 8080，Program & Manage 同款）              │
│    /dash  /dash/  /dash/assets/*  ──►  assets/dash/**（APK 内的静态文件）            │
│                                                                                     │
│  FtcDashboard WebSocket 服务器（NanoWSD，端口 8000）                                 │
│    ◄── 遥测（每 100 ms 批量）  ◄── @Config 变量  ◄── OpMode 列表/控制/硬件配置        │
│    ──► 接收 SAVE_CONFIG、INIT/START/STOP_OP_MODE、SET_HARDWARE_CONFIG 等             │
│                                                                                     │
│  OpMode（如 DashboardTestOpMode） ──► TelemetryPacket ──► DashboardCore 队列         │
└─────────────────────────────────────────────────────────────────────────────────────┘
                                        ▲
                                        │ ws://192.168.43.1:8000
                                        │
                             浏览器打开 http://192.168.43.1:8080/dash
                             （React + Redux 单页应用，即 dashboard-client 构建产物）
```

关键点：

- **8080 和 8000 是同一个 App 里的两个服务**：8080 提供网页和静态资产，
  8000 是纯 WebSocket 数据通道；
- 页面从 8080 加载后，前端代码主动连 8000（同主机名，端口写死 8000）；
- 页面本体是 **APK 内的 assets**，不是机器人上跑 Node/Java 网页服务，
  所以“改网页”=“重新打包 APK”。

### 2.2 关键实现位置（v0.5.1）

| 能力 | 位置 | 说明 |
| --- | --- | --- |
| 注册 `/dash` 与 `/dash/` | `FtcDashboard.java:1096` `internalAttachWebServer` | 把 `assets/dash/index.html` 注册为静态页 |
| 递归注册资产 | `FtcDashboard.java:1074-1094` `addAssetWebHandlers` | 遍历 `assets/dash` 下每个文件注册 URL |
| WebSocket 服务 | `FtcDashboard.java` 内 `new NanoWSD(8000)` | 每个连接包成 `DashWebSocket` |
| 遥测批量发送 | `DashboardCore`（`DEFAULT_TELEMETRY_TRANSMISSION_INTERVAL = 100`） | 每 100 ms 打包发；为省带宽，较早包的场地绘制会被清掉，一帧只画一次 |
| @Config 扫描 | `FtcDashboard.java:719` `addConfigClasses` | 用 `DexFile` 扫 APK 所有类，找带 `@Config` 且非 `@Disabled` 的类 |
| 前端连 socket | `client/src/store/middleware/socketMiddleware.ts:23-50` | 每 1 s 检查连接；连上后每 1 s 发 `GET_ROBOT_STATUS` 当心跳 |
| 图片 | `FtcDashboard.sendImage(Bitmap)` | 同步压 JPEG → Base64 → `ReceiveImage`；会先停掉摄像头推流 |
| Field 底图 | `TelemetryPacket` 构造器 | 默认往 `field` 画布放 decode 场地底图（144×144）+ 网格 |

### 2.3 协议速查

**消息类型**（`MessageType`，全部走 8000 WebSocket，JSON）：

| 方向 | 类型 | 关键字段 |
| --- | --- | --- |
| 客户端→机器人 | `GET_ROBOT_STATUS` | 无 |
| 客户端→机器人 | `GET_CONFIG` / `SAVE_CONFIG` | `configDiff` |
| 客户端→机器人 | `INIT_OP_MODE` / `START_OP_MODE` / `STOP_OP_MODE` | `opModeName` |
| 客户端→机器人 | `SET_HARDWARE_CONFIG` | `hardwareConfigName` |
| 机器人→客户端 | `RECEIVE_TELEMETRY` | `telemetry`: TelemetryPacket 数组 |
| 机器人→客户端 | `RECEIVE_CONFIG` | `configRoot` |
| 机器人→客户端 | `RECEIVE_OP_MODE_LIST` | `opModeInfoList` |
| 机器人→客户端 | `RECEIVE_HARDWARE_CONFIG_LIST` | `hardwareConfigList`、`currentHardwareConfig` |
| 机器人→客户端 | `RECEIVE_IMAGE` | `imageString`（base64 JPEG，无 `data:` 前缀） |
| 机器人→客户端 | `RECEIVE_ROBOT_STATUS` | `status`（enabled/activeOpMode/batteryVoltage 等） |
| 机器人→客户端 | `RECEIVE_GAMEPAD_STATE` | `gamepad1` / `gamepad2` |

**TelemetryPacket JSON 形状**：

```json
{
  "timestamp": 12345.678,
  "data": { "x": "42.10", "frame": "37" },
  "log": ["frame=37 runtime=1.850s …"],
  "field": { "ops": [ { "type": "image", … } ] },
  "fieldOverlay": { "ops": [ { "type": "stroke", … } ] }
}
```

注意：`data` 的值**全部是字符串**（`put(key, Object)` 内部 `toString`），
所以前端画图要先 `parseFloat`。`CanvasOp` 的 `type` 是小写字符串：
`grid / translate / rotation / scale / alpha / circle / polygon / polyline /
spline / stroke / fill / strokeWidth / text / image`。

**画布坐标**：Field 是 144×144 英寸、原点在中心、x 向右、y 向上（渲染时旋转 90°）。
`FieldView` 的渲染条件是：**同一包里 `fieldOverlay.ops` 非空**才显示
`field.ops + fieldOverlay.ops`；只画 `field` 不画 overlay 时，场地底图不会显示。

### 2.4 为什么“改前端必须重装 APK”

- `/dash` 的 HTML/JS/CSS 全部来自 APK 的 `assets/dash/`；
- 8080 服务器不会去磁盘上找源码，也不支持热更新；
- 因此流程固定为：`yarn build` → 拷资产 → `assembleDebug` → 安装 APK → 浏览器强刷。

本地开发的例外：用 `vite dev` 起一个 dev server（默认 3000 端口），
通过 `VITE_REACT_APP_HOST` 指定机器人 IP，也能直连 8000 调试 UI，
但最终交付仍要回到 APK 资产这条路。

---

## 3. 本次编写过程

### 3.1 第一版：最小闭环

1. 把官方 client（v0.5.1）拷成 `dashboard-client/`，保留原目录结构；
2. 新增 `src/components/views/TestGraphView.tsx`：固定变量 + 固定窗口 + 缺变量置零；
3. `src/enums/LayoutPreset.tsx` 加 `TEST: 'TEST'` 与布局（x 图 + Telemetry + OpMode）；
4. 新增 `DashboardTestOpMode`：20 FPS、不碰硬件、每帧随机 `x` 等；
5. 构建前端 → 覆盖 `TeamCode/src/main/assets/dash` → `assembleDebug` → 安装。

第一版跑通后确认了两件事：

- 官方 `Dashboard.tsx` 的下拉是遍历 `Object.keys(LayoutPreset)` 生成的，
  **新增字符串预设键即可出现**，不需要改 Dashboard；
- 前端资产确实按 app 模块优先于 AAR 的顺序合并，覆盖有效。

### 3.2 第二版：全视图 + 七曲线

- `TestGraphView` 参数化：`variableKey`（默认 `x`）、`windowMs`（默认 1000），
  于是同一份组件可以画 `x/y/z/a/b/c/o` 七张图；
- Test 布局改成 9 行：前 4 行放图（`o` 横跨两列），后 5 行放官方 10 种视图；
- OpMode 增加 `y/z`（0~100 浮点），`a/b/c` 用 0~999 整数，
  但**永远不发 `o`**，用来验证“缺失变量画 0”；
- 行高用 `TileGrid` 的 `gridTemplate` 固定（260px × 4 + 320px × 5），
  整页在 `TileGrid` 内部滚动。

### 3.3 第三版：Field 与 Camera 模拟

**Field**

1. 读 `FtcDashboard`/`FieldView` 源码确认：底图是 `TelemetryPacket` 默认带上的，
   但只有 overlay 非空时才渲染；
2. OpMode 每帧做一次随机游走（单帧 ≤ 8 英寸，钳制在 ±62 英寸），
   `trail` 保留最近 50 个位姿；
3. overlay 画红色轨迹（`strokePolyline`）+ 蓝色机器人（复用队伍
   `RoadRunner.Drawing.drawRobot`，圆圈半径 9 + 朝向箭头）；
4. 顺带 `packet.put("pose_x"/"pose_y")`，以后想加位姿曲线直接可用。

**Camera**

1. 确认 `FtcDashboard.sendImage(Bitmap)` 是 public，内部同步转 JPEG + Base64；
2. 每 5 帧（约 4 FPS）生成 160×120 黑白随机噪点 `Bitmap`，
   `sendImage` 后立即 `recycle()`（同步压缩已完成，安全）；
3. 前端 `CameraView` 自己拼 `data:image/jpeg;base64,...`，不需要额外改前端。

### 3.4 过程中的坑（详见第 7 节）

| 现象 | 根因 | 处理 |
| --- | --- | --- |
| 页面白屏，Network 里 `index.<hash>.js` 404 | 拷贝资产时把 `dist/assets/*` 拍平到了 `dash/` 根 | 保留 `dash/assets/` 子目录，只拷 `index.html`/`decode.webp` 到根 |
| `vite build` 报 esbuild `Access is denied` / `svgr service was stopped` | `%TEMP%` 下 esbuild 临时文件清理被拒（ACL/杀软） | `TMP`/`TEMP` 指到项目内 `.tmp` 再构建 |
| Gradle `daemon disappeared`，根目录出现 `hs_err_pid*.log` | Windows commit 限额被 Android Studio、其 Gradle daemon、后台应用占满 | 杀掉 Studio 的 Gradle daemon，改小堆参数构建 |
| APK 装上了但页面还是旧版 | 浏览器缓存了旧 `index.html`/bundle | Ctrl+Shift+R 强刷；确认 index.html 引用的是新 hash |

---

## 4. 现有功能

### 4.1 Test 预设布局（右上角预设选 Test）

| 行 | 左列 | 右列 |
| --- | --- | --- |
| 1 | `x` 曲线（1000 ms） | `y` 曲线（1000 ms） |
| 2 | `z` 曲线 | `a` 曲线 |
| 3 | `b` 曲线 | `c` 曲线 |
| 4 | `o` 曲线（横跨两列，故意无数据，应恒为 0） | — |
| 5 | OpMode View | Field View |
| 6 | Graph View | Config View |
| 7 | Telemetry View | Logging View |
| 8 | Camera View | Hardware View |
| 9 | Recorder View | Hardware Config View |

- 曲线组件：`TestGraphView`（固定变量/固定窗口/缺变量置零/无启动按钮，进入即画）；
- 后 5 行与 Custom 模式里添加的视图是同一批官方组件，可交互；
- 右上角“预设”选择会存到 `localStorage['layoutPreset']`（storageMiddleware）。

### 4.2 配套 OpMode 数据

`DashboardTestOpMode`（`@TeleOp(name="DashTest (20 FPS)", group="Test")`）：

| 数据 | 类型/范围 | 说明 |
| --- | --- | --- |
| `x` `y` `z` | 0~100 浮点，2 位小数 | 每帧随机 |
| `a` `b` `c` | 0~999 整数 | 每帧随机 |
| `o` | **不发送** | 用来验证置零逻辑 |
| `runtime_s` | 秒，3 位小数 | 真实运行时间 |
| `frame` | 整数 | 帧号 |
| `pose_x` `pose_y` | 英寸 | Field 随机游走位置 |
| log 行 | 字符串 | `frame/runtime/x/y/z` |
| Field 画布 | overlay ops | 红色轨迹 + 蓝色机器人 |
| Camera | JPEG | 每 5 帧一张 160×120 黑白噪点 |

帧率控制：`nextFrameNs += 50 ms` 的绝对时间对齐；单帧超时则重新对齐，
不会“补帧式”突发；`Thread.sleep` 睡剩余纳秒。

### 4.3 各视图在 Test 中的输入情况

| 视图 | 数据来源 | 当前状态 |
| --- | --- | --- |
| OpMode View | `RECEIVE_OP_MODE_LIST` | 可用，可 Init/Start/Stop |
| Field View | telemetry 的 `field`/`fieldOverlay` | 可用（随机位姿 + decode 底图） |
| Camera View | `RECEIVE_IMAGE` | 可用（4 FPS 黑白噪点） |
| Telemetry View | 每包 `data` + `log` | 可用 |
| Config View | `@Config` 类扫描结果 | 有 `@Config` 类才有内容 |
| Logging View | 每包 `log` | 可用（显示 OpMode 的 addLine） |
| Graph View | 任选可解析数值键 | 可用，但需先勾选变量并点开始 |
| Hardware View | 硬件配置/设备列表 | 取决于机器人配置 |
| Recorder View | 前端录制/回放 | 可用，记录收到的包 |
| Hardware Config View | 硬件配置文件列表 | 取决于机器人上的配置 |

### 4.4 已知限制

- Camera 是**模拟图**，不是真实相机；真实推流要 `startCameraStream`；
- Field 只有机器人位姿，没有游戏元素/障碍物；
- `o` 曲线故意没数据，用于验证置零；想让它有数据就在 OpMode 里 `put("o", …)`；
- 页面前 4 行固定 260px 高，后 5 行 320px；窗口大小变化时靠页面滚动，
  不是自适应布局；
- 官方 AAR 的旧 hash 资产仍会打进 APK（约多 0.5 MB），当前无副作用。

---

## 5. 扩展指南

### 5.1 加一条曲线

1. 在 `src/enums/LayoutPreset.tsx` 的 TEST 布局里加一个 `<Tile>`：
   `<TestGraphView variableKey="d" />`（想改窗口就传 `windowMs={2000}`）；
2. 在 OpMode 里 `packet.put("d", 数值)`；
3. 重新构建前端 + APK。

`TestGraphView` 会自动处理：变量缺失/非数字 → 画 0；有值 → `parseFloat` 画线。

### 5.2 加一个新预设

在 `src/enums/LayoutPreset.tsx`：

1. `LayoutPreset` 里加字符串键（例如 `FLYWHEEL: 'FLYWHEEL'`）；
2. `LAYOUT_DETAILS` 加对应 `{ name, content }`，用 `TileGrid`/`Tile` 拼；
3. 下拉会自动出现，无需改 `Dashboard.tsx`。

想默认选中：改 `storageMiddleware.ts` 里的兜底（当前 `LayoutPreset.DEFAULT`）
或让用户选一次（会写入 localStorage）。

### 5.3 加一个全新的自定义视图

官方 Custom 模式（`ConfigurableLayout`）的视图要登记 4 处：

1. `src/enums/ConfigurableView.ts`：加枚举值；
2. `src/components/ConfigurableLayout/ViewPicker.tsx`：加 `listContent` 条目
   （标题、图标、颜色）；
3. `src/components/ConfigurableLayout/ConfigurableLayout.tsx`：`VIEW_MAP` 加映射；
4. 需要默认布局就改 `DEFAULT_GRID`（以及 MEDIUM/TALL）。

如果只想放进固定预设，不必登记 ConfigurableLayout：直接在 `LAYOUT_DETAILS` 里
放你的组件即可（`TestGraphView` 就是这么做的）。

### 5.4 机器人 → Dashboard 的数据通道

```java
// 1) 数值/字符串 + 日志（最常用）
TelemetryPacket packet = new TelemetryPacket();
packet.put("rpm", 3120.5);            // 会被转成字符串 "3120.5"
packet.addLine("target=3100");        // Logging/Telemetry 视图显示
FtcDashboard.getInstance().sendTelemetryPacket(packet);

// 2) 场地绘制（Field 视图）
Canvas c = packet.fieldOverlay();     // 或 packet.field()
c.setStroke("#F44336").setStrokeWidth(2);
c.strokeCircle(0, 0, 9);
c.strokePolyline(xs, ys);

// 3) 图片（Camera 视图）
Bitmap bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888);
bmp.setPixels(pixels, 0, w, 0, 0, w, h);
FtcDashboard.getInstance().sendImage(bmp);

// 4) 可实时调参的变量（Configuration 视图）
@com.acmerobotics.dashboard.config.Config
public class Tuning {
    public static double kP = 0.42;   // public static 非 final 才能改
}
```

注意：

- 一次循环里**只发一个**用于场地的 packet，多发包会互相覆盖（只有最新包渲染）；
- `put` 的值最终是字符串，复杂对象请自己格式化；
- `sendImage` 会先 `stopCameraStream()`，正在推流时不要同时调用；
- `@Config` 只在 APK 内有效（DexFile 扫描），改字段后立即生效、掉电丢失。

### 5.5 真实相机推流

```java
FtcDashboard.getInstance().startCameraStream(camera, 0); // 0 = 自动/最大帧率
```

`CameraView` 不用改；注意带宽与 CPU，通常 10~15 FPS 足够调试。

### 5.6 前端本地开发（不重装 APK）

```powershell
cd dashboard-client
$env:VITE_REACT_APP_HOST = '192.168.43.1'   # 机器人 IP
$env:VITE_REACT_APP_PORT = '8000'
npx -y yarn@1.22.22 dev                      # 默认 http://localhost:3000/dash/
```

- `vite.config.ts` 的 `base` 是 `/dash/`，所以访问路径要带 `/dash/`；
- WebSocket 直连机器人 8000，跨域对 WS 不生效；
- 改完仍要按第 6 节把 `dist` 打进 APK 才算交付。

---

## 6. 构建与部署手册

### 6.1 前端构建

```powershell
cd G:\19725\code_part\project\BIOBUZZ\dashboard-client

# 首次/改过 package.json
npx -y yarn@1.22.22 install --frozen-lockfile --network-timeout 600000

# 必须把临时目录指到项目内（否则 Windows 上 esbuild 会 Access is denied）
New-Item -ItemType Directory -Force .tmp | Out-Null
$env:TMP = $env:TEMP = (Resolve-Path .tmp)
npx -y yarn@1.22.22 build        # = tsc && vite build
```

产物：`dist/index.html`、`dist/assets/index.<hash>.js`、`dist/assets/index.<hash>.css`、
`dist/decode.webp`、字体/图标。

### 6.2 同步到 APK 资产（保留目录结构！）

```powershell
$dash = '..\TeamCode\src\main\assets\dash'
Remove-Item $dash -Recurse -Force
New-Item -ItemType Directory "$dash\assets" -Force | Out-Null
Copy-Item .\dist\index.html $dash\
Copy-Item .\dist\decode.webp $dash\
Copy-Item .\dist\assets\* "$dash\assets" -Recurse
```

`index.html` 引用的是 `/dash/assets/index.<hash>.js`。
如果把 `dist\assets\*` 直接拷到 `dash\` 根下，页面会 404 白屏（本次踩过）。

### 6.3 构建 APK

```powershell
cd G:\19725\code_part\project\BIOBUZZ
$env:JAVA_HOME = 'C:\Program Files\Java\jdk-20'
.\gradlew.bat --no-daemon --max-workers=1 "-Dorg.gradle.parallel=false" `
  "-Dorg.gradle.jvmargs=-Xmx512m -XX:MaxMetaspaceSize=256m -XX:ReservedCodeCacheSize=96m -XX:TieredStopAtLevel=1 -XX:CICompilerCount=2" `
  :TeamCode:assembleDebug --console=plain
```

成功标志：`BUILD SUCCESSFUL`，产物
`TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`（约 55 MB，含前端资产）。

> PowerShell 下 gradlew 可能会打一行
> `'\' is not recognized as an internal or external command`，这是脚本兼容性噪声，
> 以构建日志与 APK 时间戳为准。

### 6.4 安装与打开

```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" install -r `
  TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
```

1. 电脑/手机连机器人 WiFi（Control Hub `192.168.43.1`，RC 手机 `192.168.49.1`）；
2. 浏览器打开 `http://192.168.43.1:8080/dash`，**Ctrl+Shift+R** 强刷；
3. 右上角预设选 **Test**；
4. OpMode 选 **DashTest (20 FPS)**，Init → Start。

### 6.5 验证清单

```powershell
# 1) 资产引用与文件都在
$apk = 'TeamCode\build\outputs\apk\debug\TeamCode-debug.apk'
tar -tf $apk | Select-String 'assets/dash'
tar -xOf $apk 'assets/dash/index.html'

# 2) bundle 里确实有新逻辑
tar -xOf $apk 'assets/dash/assets/index.<hash>.js' | Select-String 'waiting for ','(window '

# 3) 编译产物包含测试 OpMode
javap -p -classpath TeamCode\build\intermediates\javac\debug\compileDebugJavaWithJavac\classes `
  org.firstinspires.ftc.teamcode.OpModes.DashboardTestOpMode
```

---

## 7. 环境与排障

这一节是本次最耗时间的部分。机器是 Windows 11（8 逻辑核、15.8 GB 内存、
固定 8 GB 页面文件），Android Studio 常驻，后台还有会议/聊天/浏览器等应用。

### 7.1 Windows 的 commit 限额（核心原因）

Windows 不是 Linux 那种 overcommit。任务管理器/系统提交上限：

```
CommitLimit = 物理内存 + 页面文件 = 15.8 GB + 8 GB ≈ 23.85 GB
```

当时实测：**已提交约 22.2~22.7 GB，只剩 1.1~1.7 GB 余量**，而：

- Android Studio 本体常驻约 2.4~2.7 GB 提交；
- Studio 自带的 Gradle daemon（`jbr\bin\java.exe`）约 0.75~1 GB；
- 后台：Edge、微信、钉钉、腾讯会议、Steam、node（DSH）等每个几百 MB；
- 再启动一个 Gradle JVM，需要预留 G1 虚拟空间（本次报错是
  `mmap failed to map 161480704 bytes for G1 virtual space`），
  于是 JVM 在**启动阶段**就崩了，Gradle 侧看到的现象是
  `Gradle build daemon disappeared unexpectedly`。

崩溃日志特征（项目根目录 `hs_err_pid<pid>.log`）：

```
# There is insufficient memory for the Java Runtime Environment to continue.
# Native memory allocation (mmap) failed to map 161480704 bytes for G1 virtual space
# Out of Memory Error (os_windows.cpp:3528)
```

同一现象还有 `Chunk::new` 的 `malloc failed to allocate ...`。
日志末尾还会出现 `JVM crash log found: file:///.../hs_err_pid....log`。

**处理思路（按成本从低到高）**：

1. 杀掉 Studio 的 Gradle daemon（最有效，见 7.2）；
2. 关掉不用的会议/聊天/浏览器窗口；
3. 用 7.3 的小堆参数构建；
4. 仍不行就关掉 Android Studio，用命令行构建；
5. 加内存/调大页面文件（改完要重启生效，不推荐日常折腾）。

查看当前 commit：

```powershell
$os = Get-CimInstance Win32_OperatingSystem
"LimitGB={0:N2} UsedGB={1:N2} FreeGB={2:N2}" -f `
  ($os.TotalVirtualMemorySize/1MB), `
  (($os.TotalVirtualMemorySize-$os.FreeVirtualMemory)/1MB), `
  ($os.FreeVirtualMemory/1MB)
Get-CimInstance Win32_Process |
  Sort-Object PagefileUsage -Descending |
  Select-Object -First 10 @{n='MB';e={[math]::Round($_.PagefileUsage/1KB)}}, Name, ProcessId
```

### 7.2 Android Studio 的 Gradle daemon

Studio 在你同步/构建时会启动自己的 Gradle daemon（JVM 是 Studio 自带的 JBR），
它默认按项目 `gradle.properties` 的 `org.gradle.jvmargs=-Xmx1024M` 预留内存。
命令行再构建时若不复用它，就等于两个 1 GB 级 JVM 同时活着。

识别：

```powershell
Get-CimInstance Win32_Process |
  Where-Object { $_.Name -eq 'java.exe' -and $_.CommandLine -match 'jbr|GradleDaemon' } |
  Select-Object ProcessId, @{n='MB';e={[math]::Round($_.WorkingSetSize/1MB)}}, CommandLine
```

杀掉（会中断 Studio 里正在跑的构建，但不会丢代码）：

```powershell
Stop-Process -Id <pid> -Force
```

注意 Studio 下次同步/构建会再拉起新 daemon；所以**先杀、立刻在命令行构建**，
或者干脆关掉 Studio 再构建最稳。

### 7.3 Gradle / JVM 参数怎么理解

| 参数 | 作用 | 为什么这么设 |
| --- | --- | --- |
| `--no-daemon` | 不保留后台常驻 daemon | Gradle 8.9 仍会起一次性 daemon，但用完即退，不长期占内存 |
| `--max-workers=1` | 最多 1 个 worker 进程/线程 | 避免 AAPT2/R8 并行 worker 同时抢 commit |
| `-Dorg.gradle.parallel=false` | 关并行工程构建 | 本工程模块少，收益远小于内存代价 |
| `-Xmx512m` | Gradle JVM 最大堆 | 本工程足够（构建峰值约 400~500 MB 堆）；比默认 1 GB 省一半 |
| `-XX:MaxMetaspaceSize=256m` | 类元数据上限 | 防止 Metaspace 无界增长 |
| `-XX:ReservedCodeCacheSize=96m` | JIT 代码缓存 | 默认 240 MB，调小省虚拟/提交内存 |
| `-XX:TieredStopAtLevel=1` | 只用 C1 编译 | 构建是短任务，省 JIT 内存与编译时间 |
| `-XX:CICompilerCount=2` | 编译器线程数 | 8 核机器也够用，少占栈/缓冲 |

实测：杀 daemon + 这组参数，`assembleDebug` 约 36~50 s 成功；
未杀 daemon 时 JVM 在启动阶段就 mmap 失败。

### 7.4 JDK 选择

- PATH 上的 `java` 是 **25**，Gradle 8.9 / AGP 8.7 不支持（会报
  `Unsupported class file major version` 之类）；
- 本机装了 `C:\Program Files\Java\jdk-20`（20.0.2），命令行构建前必须：
  `$env:JAVA_HOME = 'C:\Program Files\Java\jdk-20'`；
- Android Studio 用自带 JBR，能正常构建；但命令行与 Studio 混用时注意 JDK 一致，
  避免奇怪的 class 版本问题；
- 工程 compileSdk 30、build-tools 34，NDK 未安装；当前没有 native 代码，
  不需要 NDK（`ndkVersion` 只是声明）。以后加 C++ 再装 21.3.6528147。

### 7.5 esbuild 的 TMP / ACL 问题

症状：

```
[vite:esbuild-transpile] remove C:\Users\...\Temp\esbuild-xxxx: Access is denied.
[vite-plugin-svgr] The service was stopped
```

原因：esbuild 是 Go 写的子进程，会在 `%TEMP%` 建临时文件，退出时删除；
本机 `%TEMP%` 目录的 ACL/杀毒软件实时扫描会拒绝删除，esbuild 认为服务损坏，
vite 构建失败（有时伴随内存不足，两者会叠加）。

修复：构建前把临时目录指到项目内：

```powershell
New-Item -ItemType Directory -Force .tmp | Out-Null
$env:TMP = $env:TEMP = (Resolve-Path .tmp)
```

`.tmp/` 已加入 `dashboard-client/.gitignore`。如果仍然偶发，可把
`G:\19725` 与 `%USERPROFILE%\AppData\Local\Temp` 加入 Defender 排除项。

### 7.6 浏览器缓存与资产目录

- APK 更新后浏览器可能仍用旧 `index.html`/bundle：**Ctrl+Shift+R**；
- 判断是否新版本：DevTools → Network 看 `index.<hash>.js` 是否为构建产物名；
- 如果 404/白屏：检查 APK 内 `assets/dash/index.html` 是否引用
  `assets/index.<hash>.js`，且该文件确实在 `assets/dash/assets/` 下；
- `decode.webp` 必须在 `assets/dash/` 根（`/dash/decode.webp` 是默认底图路径）；
- 旧 AAR 的 hash 资产仍会打包（APK 内 53 个文件而非 41 个），不影响使用；
  想彻底清理可在 `build.gradle` 里用 `packagingOptions` 排除，但不建议在试点期折腾。

### 7.7 其他环境因素

- **网络**：电脑必须连机器人 WiFi；PC 不在该网段时 8080/8000 都不通
  （本次最初探查就是这样，误以为服务没起）；
- **8080/8000 端口**：本机 mock 调试会占用同名端口，调试完记得关；
- **磁盘**：APK 55 MB、构建目录数百 MB、`node_modules` 约 300 MB，
  G 盘空间足够；但如果 G 盘近满，Gradle 打包会报 IO 错误；
- **Android Studio 索引**：`dashboard-client/` 里含 `node_modules`，Studio 索引
  可能变慢；可在 Studio 里把该目录标记 Excluded；
- **杀软**：Defender 实时扫描会拖慢 Gradle 打包与 esbuild（见 7.5）。

### 7.8 排障决策树

```
构建失败
├─ 看到 "daemon disappeared" / hs_err_pid*.log
│   ├─ 看 hs_err 头部是否 "insufficient memory"/"G1 virtual space"
│   │   ├─ 是 → 杀 Studio Gradle daemon；用小堆参数（7.2/7.3）
│   │   └─ 否 → 看栈信息，可能是 JDK 版本/AGP 问题
│   └─ 检查 JAVA_HOME 是否 jdk-20
├─ 看到 esbuild "Access is denied"/"service was stopped"
│   └─ 设 TMP/TEMP 到项目 .tmp（7.5）
├─ 前端 tsc 报错
│   └─ 按报错修 TS；不要跳过 tsc（build 脚本是 tsc && vite build）
└─ 构建成功但页面白屏/旧版
    ├─ 强刷浏览器
    ├─ 查 APK 内 index.html 引用的 hash 与 assets 目录
    └─ 查 DevTools Console/Network 报错
```

---

## 8. 经验与约定

1. **先确认数据链路，再调 UI**：8000 上有帧、页面才有内容；用 DevTools 的
   WS 帧（`GET_ROBOT_STATUS` / `RECEIVE_TELEMETRY`）判断是机器人没发还是前端没渲。
2. **一次循环只发一个场地 packet**：批量发送只渲染最新的场地绘制，多发会互相覆盖。
3. **telemetry 值全是字符串**：`put` 后前端要 `parseFloat`；`TestGraphView` 已处理
   缺失/非数字 → 0，而官方 `GraphView` 会跳过这些包（两者行为不同）。
4. **Field 底图是“附带”的**：只有 `fieldOverlay.ops` 非空时才渲染 `field.ops`；
   想让地图出现，必须画点东西。
5. **预设下拉是数据驱动的**：加字符串键就出现，不需要改 Dashboard。
6. **新视图要登记 4 处**（枚举/选择器/VIEW_MAP/默认布局），只放固定预设则不用。
7. **前端必须进 APK**：assets 是 APK 的一部分，改前端就要重装 APK；dev server 只用于调试。
8. **资产目录结构不能拍平**：`index.html` 引用 `/dash/assets/...`，hash 文件名不要手改。
9. **APK 资产优先于 AAR**：app 模块的 `assets/dash` 覆盖 AAR 同名文件，
   但 AAR 的旧 hash 文件仍会被打进 APK（目前无害）。
10. **@Config 只扫 APK 内的类**：`public static` 非 final 字段可实时改；值不持久化。
11. **Camera 用 `sendImage`**：同步压缩后立即 recycle 安全；与 `startCameraStream` 互斥。
12. **构建前先看内存**：commit 余量低于约 2 GB 就容易翻车；优先杀 Studio daemon。
13. **命令行构建用 jdk-20**：PATH 上的 Java 25 会让 Gradle 8.9 直接失败。
14. **yarn 用 1.22**：`npx -y yarn@1.22.22`，不要用 berry；`node_modules` 不入库。
15. **每次交付前做三件事**：构建成功、解包验证 asset、OpMode 编译产物存在。

---

## 9. 后续可做

- [ ] 接真实相机：`startCameraStream` + 降分辨率/帧率；
- [ ] 做队伍自己的视图：飞轮转速表、发射角、电流/电压波形；
- [ ] 把常用调参变量整理成 `@Config` 面板（飞轮 PID、弹道参数）；
- [ ] 录制/回放：Recorder View + 前端 replay reducer，用于赛后复盘；
- [ ] 在 Test 预设里加 `pose_x/pose_y/runtime_s` 曲线（数据已经在发）；
- [ ] 自动化冒烟：mock WebSocket 服务器 + Playwright 截图对比；
- [ ] 清理 AAR 旧资产，减小 APK（`packagingOptions` 排除旧 hash 文件）；
- [ ] 写一份给队员的“改前端 5 分钟上手”卡片（本文第 6 节可裁剪）。

---

## 10. 附录

### A. 本次改动文件清单

新增/修改（均在 `G:\19725\code_part\project\BIOBUZZ` 下）：

| 路径 | 类型 | 说明 |
| --- | --- | --- |
| `dashboard-client/` | 新增目录 | 官方 client v0.5.1 源码副本（含构建配置） |
| `dashboard-client/src/components/views/TestGraphView.tsx` | 新增 | 固定变量/窗口/缺省置零的曲线组件 |
| `dashboard-client/src/enums/LayoutPreset.tsx` | 修改 | 新增 `TEST` 预设与 9 行布局 |
| `dashboard-client/BIOBUZZ_TEST_MODE.md` | 新增 | 快速上手（Test 模式使用说明） |
| `dashboard-client/BIOBUZZ_DASHBOARD_GUIDE.md` | 新增 | 本文件（开发笔记） |
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/DashboardTestOpMode.java` | 新增 | 20 FPS 模拟数据 OpMode |
| `TeamCode/src/main/assets/dash/**` | 新增 | 构建后的前端资产（覆盖 AAR） |

未改：`build.gradle` 依赖、AAR、FtcRobotController、其他 TeamCode 代码。

### B. 参考

- 官方文档：<https://acmerobotics.github.io/ftc-dashboard/gettingstarted.html>
- 官方源码：<https://github.com/acmerobotics/ftc-dashboard>
- 本工程使用的版本：`com.acmerobotics.dashboard:dashboard:0.5.1`
- 官方前端技术栈：React 18 + Redux + Vite 3 + Tailwind

### C. 术语

| 术语 | 含义 |
| --- | --- |
| AAR | Android Archive，官方 dashboard 的 Java 库（含 assets） |
| assets | APK 内的只读静态资源目录，`/dash` 页面就来自这里 |
| preset | Dashboard 右上角的页面预设（Default/Field/Graph/Original/Test/Custom） |
| packet | 一个 `TelemetryPacket`，包含 data/log/field/fieldOverlay |
| overlay | 叠加在场地底图上的绘制层 |
| commit 限额 | Windows 的“已提交内存”上限 = 物理内存 + 页面文件 |
