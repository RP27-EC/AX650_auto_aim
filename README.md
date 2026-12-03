# AX650自瞄部署说明

封版日期：2026-12-02（v0.1.0 于 2026-11-30）  
目标平台：AX650N / AArch64  
推理后端：AX_ENGINE

v2.0 在 v0.1.0 基础上完成检测链路性能优化：板上实测 **42fps → 100+fps**（有目标95-105fps，无目标113-120fps，异步流水模式），检测精度语义不变（全部改动为等价性能变换 + NEON 加速，见`VERSION.txt`）。

## 1. 部署定位

已通过固定机位、单目标、无 C 板场景下的红蓝双色过滤测试，以及多轮板上性能测试（含异步流水、NEON 去拜耳）。尚未经多目标、移动场景、PnP/EKF、串口和整车联调。

## 2. 目录

```text
board/                 AX650 板端瘦身运行目录
  bin/                 ARM64 infantry 与 ax_engine_smoke
  config/              AXModel、相机、检测、跟踪等配置
  samples/             640x480 BGR 参考样帧
  check_env.sh         板端依赖和模型校验
  run_smoke.sh         无相机独立模型验收
  run.sh               完整视觉程序启动脚本
source/                本次封版对应的源码快照
VERSION.txt            版本和模型哈希
```

## 3. 板端环境要求

若只运行部署包不考虑板上修改编译-->仅需装好海康sdk

若需直接在板上编译-->海康sdk+[自瞄编译依赖一键离线补全](https://github.com/RP27-EC/AX650_auto_aim/tree/bootstrap/ax650-build-deps)

## 4. 验收

### 一、电脑端
1. 获取ax650 bsp sdk、海康aarch64 sdk

拉取后在项目根目录下拉取`ax650 bsp sdk`
```bash
git clone https://github.com/AXERA-TECH/ax650n_bsp_sdk.git
```
在[海康下载中心](https://www.hikrobotics.com/cn/machinevision/service/download/?module=0)下载aarch64 sdk，把deb包放在项目根目录并重命名为`MVS_aarch64.deb`

2. 搭建sysroot

运行`source/scripts`下的`make-sysroot.sh`，搭建好的sysroot将位于项目根目录下

3. 交叉编译（cd source）

在source下执行：（**注意星号中的路径要自己对应好**）
```bash
cmake -S . -B build-ax650 \
  -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-aarch64.cmake \
  -DAX650_SYSROOT=/**/Auto-Aim/ax650-sysroot \
  -DAXERA_MSP_ROOT=/**/Auto-Aim/ax650n_bsp_sdk/msp/out \
  -DRP_ENABLE_AX_ENGINE=ON \
  -DRP_ENABLE_OPENVINO=OFF \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build-ax650
```

4. 获取部署包

运行`source/scripts`下的`package-ax650.sh`，输出包位于`source/dist`，将部署包`infantry-ax650-aarch64.tar.gz`拷贝至u盘备用（同时准备好海康aarch64 sdk）

### 二、板端

1. 烧录上科大定制镜像

2. 安装aarch64海康相机sdk

#### 直接运行部署包

3. 拷贝部署包到板端并解压

```Bash
tar -xzf infantry-ax650-aarch64.tar.gz
```

4. 跑冒烟测试

运行`run_smoke.sh`，出现以下字段即视为成功

```Plain Text
REFERENCE SAMPLE CHECK PASSED
```

5. 跑单相机装甲板识别测试

```Bash
# 同步模式
sudo bash bensh.sh
# 异步模式
sudo env RP_ASYNC_INFER=1 bash run.sh
```

### 全量/增量编译

3. 拷贝源码与一键补全编译依赖包

4. 运行补全包中的`install-ax650-deps.sh`，静待完成

5. 在source运行下面的指令，静待编译完成
```Bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
      -DOpenVINO_DIR=/usr/local/openvino_2024.4.0/runtime/cmake
cmake --build build -j1  # 保守建议跑j1
```
（增量编译实测可行，不过耗时较久，删空行或注释跑增量重编要50s左右）

4. 跑冒烟测试

运行`board/run_smoke.sh`，出现以下字段即视为成功

```Plain Text
REFERENCE SAMPLE CHECK PASSED
```

5. 跑单相机装甲板识别测试

```Bash
# 同步模式
sudo bash bensh.sh
# 异步模式
sudo env RP_ASYNC_INFER=1 bash run.sh

## 5. 红蓝目标切换

编辑 `config/json/sensors.json`：

```json
"offline_debug": {
  "mode": 1,
  "my_color": 0,
  "yaw": 4096.0,
  "pitch": 4096.0,
  "roll": 4096.0
}
```

- `my_color: 0`：识别红装甲板
- `my_color: 1`：识别蓝装甲板
- `serialport.enabled: false`：无 C 板离线调试默认值，不执行串口收发。

改颜色只需改配置重启，不需要重编译。

## 6. 当前检测策略

`config/json/detect.json` 的关键配置：

```json
"score_threshold": 0.25,
"score_threshold_white": 0.25,
"nms_threshold": 0.45,
"strict_color_filter": true,
"pixel_color_filter": true
```

模型负责装甲类别和四点位置；装甲框附近的高亮、高饱和像素负责红蓝颜色判定。灭灯、白色或证据不足时颜色为 `2`，严格模式下拒绝。

诊断字段：

- `model_color`：模型原始颜色编号 `[蓝=0, 红=1, 白/灰=2, 紫=3]`，仅供诊断；
- `model_mapped_color`：模型颜色映射到工程编号后的结果；
- `pixel_color`：实际像素判色结果；
- `public_color`：最终用于过滤的工程颜色 `[红=0, 蓝=1, 未知/白=2]`；
- `kept_colors`：最终保留候选的工程颜色；
- `frames/fps`：检测线程整体吞吐，不等同于 NPU 单次推理帧率。

将 `pixel_color_filter` 改为 `false` 可回退到模型颜色路径，但当前实拍已证明模型颜色分支不可靠，不建议用于红蓝验收；若回退，应把两个类别阈值恢复为 `0.65` 并重新标定。

## 7. 常用调试指令

完整指令/参数/日志判读/配置说明见source/DEBUG.md，常用命令速览：

```bash
sudo bash run_smoke.sh                        # 冒烟测试（部署后先跑）
sudo bash run.sh --mode debug-headless        # 日常调试（同步推理、无窗口）
sudo bash run.sh --mode debug                 # 带可视化窗口（需桌面）
sudo bash bench.sh 30                         # 30 秒同步测速（自动打点+绑核+performance 调速器）
BENCH_ASYNC=1 sudo bash bench.sh 30           # 追加异步流水对比
sudo env RP_ASYNC_INFER=1 RP_PERF=1 RP_PIN_CPU=1 bash run.sh --mode debug-headless   # 异步模式（推荐）
```

## 8. 接回C板前

当前默认关闭串口。接回 C 板后不能仅把 `serialport.enabled` 改为 `true` 就视为验收完成，必须另行核对：

- 真实云台姿态与时间戳；
- 串口设备名、波特率和协议；
- PnP 四点与距离；
- TF、EKF、目标切换和丢失补帧；
- 控制输出限幅及整车安全联调。
