# AX650 自瞄调试指令手册（v2.0）

> 适用：`infantry` 二进制 v2.0 优化版（sha256 `09afa2634f882aff435eb0ee5b73f185b80dc0a4708d8ef54e04df902a1892de`）
> 所有命令都在部署目录（含 `run.sh` 的目录）下执行。

---

## 1. 常用运行指令

### 1.1 日常调试（同步推理，无窗口）

```bash
sudo bash run.sh --mode debug-headless
```

- 作用：相机取流 + NPU 检测 + 跟踪全链路，串口读取关闭（`offline_debug` 提供假姿态），无 GUI 窗口（适合 ssh）
- 默认同步模式（`async_infer=0`），打印 `[VISION]` 帧率

### 1.2 日常调试（带可视化窗口）

```bash
sudo bash run.sh --mode debug
```

- 作用：同 1.1，但弹出 OpenCV 窗口（重投影可视化），需要桌面环境/显示器；无显示环境会报 `XOpenDisplay Fail`（无害，继续运行）

### 1.3 快速性能体检（30 秒自动测速）

```bash
sudo bash bench.sh 30
```

- 作用：root 时自动切换 `performance` 调速器，以 `RP_PERF=1 RP_PIN_CPU=1` 跑 30 秒**同步**模式，结束后自动打印吞吐与分阶段耗时摘要；日志存 `bench_sync_*.log`
- `30` 可换成任意秒数

### 1.4 同步/异步对比测速

```bash
BENCH_ASYNC=1 sudo bash bench.sh 30
```

- 作用：先跑 30 秒同步，再跑 30 秒**异步流水**（自动设 `RP_ASYNC_INFER=1`），两份摘要直接对比

### 1.5 异步模式直接运行

```bash
sudo env RP_ASYNC_INFER=1 RP_PERF=1 RP_PIN_CPU=1 bash run.sh --mode debug-headless
```

- 作用：异步双缓冲流水（CPU 预处理与 NPU 推理重叠，结果晚一帧、首帧跳过），板上实测有目标 ~95-107fps
- 注意：`sudo` 会清空环境变量，必须用 `sudo env 变量=值 ...` 的方式传入；变量写错位置（如放在命令末尾）不会生效，可用启动日志确认：`[AX_ENGINE] ... async=on`

### 1.6 冒烟测试（不接相机）

```bash
sudo bash run_smoke.sh
```

- 作用：用样例帧跑一次 AXModel 推理，验证模型/运行时库完整，**部署后先跑这个**

---

## 2. 环境变量开关

| 变量 | 取值 | 作用 |
|---|---|---|
| `RP_ASYNC_INFER` | `1`/`0` | 运行期开关异步流水（覆盖 detect.json 的 `async_infer`）；`0` 强制回同步 |
| `RP_PERF` | 任意非空 | 打开分阶段打点：`[CAMERA]`（接收端 wait/convert/clone）、`[AX_PERF]`（letterbox/cvt/h2d/npu/invalidate/decode）、`[DETECT]`（灯条精修耗时），每 60/100 帧一行的均值 |
| `RP_PIN_CPU` | 任意非空 | 线程绑核：receive=0 / process=1 / track=2 / send=3，避免 A55 簇间迁移 |
| `RP_CAPTURE_ONCE` | 任意非空 | 抓帧：第一个有效目标时把相机图/模型输入/三个输出张量存到 `debug_capture[_tag]/`（配合 `RP_CAPTURE_TAG=名字`） |
| `RP_DEBUG_SCORE` | 任意非空 | 每 60 帧打印最优候选的类别/分数/模型颜色/像素判色/角点，排查颜色过滤 |
| `RP_DEBUG_TRACK` | 任意非空 | 打印跟踪距离（ekf/pnp/match_error），排查 PnP/EKF |
| `RP_HEADLESS` | 由 `--mode debug-headless` 自动设置 | 关闭 imshow |

## 3. 关键日志行判读

| 行 | 含义 | 健康值（v2.0 实测） |
|---|---|---|
| `[AX_ENGINE] ... async=on/off, interp=1` | 启动配置确认 | async 按需、interp=1 |
| `[CAMERA] ... FrameRate=150 FrameRateEnable=1` | 相机帧率设置读回 | 150/1（`ThroughputLimit` 报错属正常，该相机不支持此节点） |
| `[CAMERA] frame=1440x1080 ... pixel_type=...` | 首帧实际尺寸/格式 | 1440×1080 |
| `[CAMERA] frames=... fps=... wait_ms=... convert_ms=... clone_ms=...` | 接收端分阶段 | fps≈113；convert≈6.9（debayer=neon 时；若 ~29 说明退回了 mvs） |
| `[VISION] frames=... fps=... armors=...` | 检测线程整体吞吐 | 有目标 95~107（异步）/90（同步）；无目标 ~113 |
| `[AX_PERF] avg_us[total=... letterbox=... cvt=... h2d_memcpy=... npu=... invalidate=... decode=...]` | 推理分阶段（同步） | total≈7.5-8ms |
| `[AX_PERF][async] ...` | 异步模式（npu/decode 由 worker 累计） | total≈5.7ms |
| `[DETECT] refine_avg_us=... armors=...` | 灯条精修耗时 | 有目标 3.6~4.7ms（随装甲距离） |

## 4. 关键配置项（`config/json/`）

### detect.json

| 字段 | 默认 | 说明 |
|---|---|---|
| `path.backend` | `ax_engine` | 推理后端 |
| `path.axmodel` | `../config/AXModel/infantry_v8n_20260726.axmodel` | 模型路径 |
| `ax_engine.width/height` | 640/480 | 模型输入尺寸（勿改，模型固定） |
| `ax_engine.score_threshold` / `score_threshold_white` | 0.25/0.25 | 类别置信度阈值（配合像素判色使用） |
| `ax_engine.nms_threshold` | 0.45 | NMS IoU 阈值 |
| `ax_engine.strict_color_filter` | true | 严格只保留己方目标颜色 |
| `ax_engine.pixel_color_filter` | true | 灯条像素判色（模型颜色分支不可靠，勿关） |
| `ax_engine.interp` | 1 | letterbox 插值：1=INTER_LINEAR（快），2=INTER_CUBIC（精度敏感时回退） |
| `ax_engine.async_infer` | 0 | 异步流水默认开关（1=开；也可用 `RP_ASYNC_INFER` 运行期覆盖） |

### sensors.json

| 字段 | 默认 | 说明 |
|---|---|---|
| `camera.hikrobot.fps` | 150 | 采集帧率（相机实际出帧上限 ~115-120，高于此值无效果） |
| `camera.hikrobot.pixel_format` | `bayer` | `rgb`=尝试相机片上转 BGR8（若机型支持则免去去拜耳） |
| `camera.hikrobot.debayer` | `neon` | 去拜耳内核：`neon`（快速 NEON，~6.9ms）；`mvs`（MVS 原版 ~29ms，仅回退排查用） |
| `serialport.enabled` | false | 接回 C 板后改 true |
| `offline_debug` | mode/my_color/yaw/pitch/roll | 无串口时的假姿态（mode=1 自瞄，my_color=0 红/1 蓝） |

## 5. 常见问题速查

| 现象 | 排查 |
|---|---|
| fps 只有 ~31 | `[CAMERA] convert_ms≈29` → sensors.json 的 `debayer` 被覆盖回 `mvs`，改回 `neon` |
| 设了环境变量没生效 | `sudo` 清空环境：用 `sudo env VAR=1 bash run.sh ...`；确认启动日志字段变化 |
| `armors` 恒 0 | 先用 `RP_DEBUG_SCORE=1` 看类别分数/颜色；`RP_CAPTURE_ONCE=1` 抓帧核对输入输出 |
| 异步模式异常 | `RP_ASYNC_INFER=0` 立即回同步；反馈日志给开发 |
| 远距精度下降 | `ax_engine.interp` 改回 `2`（INTER_CUBIC），其余不动 |
| 颜色判反 | 换相机/镜头后重跑红蓝验收；必要时联系开发核对 Bayer 布局 |
