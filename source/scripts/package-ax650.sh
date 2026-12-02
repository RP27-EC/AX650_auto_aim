#!/usr/bin/env bash
# 将 AX_ENGINE 单后端交叉编译产物打包为 AX650N 可迁移运行目录。
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SYSROOT="${AX650_SYSROOT:-$ROOT_DIR/../ax650-sysroot}"
BUILD_DIR="${BUILD_DIR:-$ROOT_DIR/build-ax650}"
# 模型与样帧默认取自瘦身包自带的 board 目录（无需原始模型构建树）。
AXMODEL="${AXMODEL:-$ROOT_DIR/../board/config/AXModel/infantry_v8n_20260726.axmodel}"
SAMPLE="${SAMPLE:-$ROOT_DIR/../board/samples/infantry_bgr_640x480.bin}"
STAGE="$ROOT_DIR/dist/ax650"
ARCHIVE="$ROOT_DIR/dist/infantry-ax650-aarch64.tar.gz"
EXPECTED_MODEL_SHA256="89a8fefd4d9deae036d67aa89f1abc5722e478e6c68c6b570d1bf2afa9c9c800"

for f in "$BUILD_DIR/infantry" "$BUILD_DIR/src/detect/ax_engine_smoke" "$AXMODEL" "$SAMPLE"; do
    [ -f "$f" ] || { echo "缺少部署文件：$f" >&2; exit 1; }
done
for f in "$BUILD_DIR/infantry" "$BUILD_DIR/src/detect/ax_engine_smoke"; do
    aarch64-linux-gnu-readelf -h "$f" | grep -q 'AArch64' || {
        echo "$f 不是 AArch64 可执行文件" >&2; exit 1;
    }
done
actual_model_sha256="$(sha256sum "$AXMODEL" | cut -d' ' -f1)"
[ "$actual_model_sha256" = "$EXPECTED_MODEL_SHA256" ] || {
    echo "AXModel 哈希不匹配，拒绝打包未验收模型：$actual_model_sha256" >&2; exit 1;
}
[ "$(stat -c %s "$SAMPLE")" = "921600" ] || {
    echo "冒烟样帧必须为 640x480 BGR U8（921600 字节）" >&2; exit 1;
}

case "$STAGE" in "$ROOT_DIR"/dist/*) ;; *) echo "非法打包目录" >&2; exit 1 ;; esac
cmake -E remove_directory "$STAGE"
mkdir -p "$STAGE/bin" "$STAGE/runtime/lib" "$STAGE/config/AXModel" "$STAGE/samples" "$ROOT_DIR/dist"
cp "$BUILD_DIR/infantry" "$BUILD_DIR/src/detect/ax_engine_smoke" "$STAGE/bin/"
cp -a --no-preserve=timestamps,ownership "$ROOT_DIR/config/." "$STAGE/config/"
cp "$AXMODEL" "$STAGE/config/AXModel/infantry_v8n_20260726.axmodel"
cp "$SAMPLE" "$STAGE/samples/infantry_bgr_640x480.bin"

python3 - "$STAGE/config/json/detect.json" "$STAGE/config/json/sensors.json" <<'PY'
import json
import sys
p = sys.argv[1]
with open(p, encoding="utf-8") as f:
    data = json.load(f)
data["path"]["backend"] = "ax_engine"
data["path"]["axmodel"] = "../config/AXModel/infantry_v8n_20260726.axmodel"
for key in ("xml", "bin", "device"):
    data["path"].pop(key, None)
data.pop("openvino", None)
data["ax_engine"] = {
    "width": 640, "height": 480, "score_threshold": 0.25,
    "score_threshold_white": 0.25, "nms_threshold": 0.45,
    "strict_color_filter": True, "pixel_color_filter": True,
    "interp": 1, "async_infer": 0,
}
with open(p, "w", encoding="utf-8") as f:
    json.dump(data, f, ensure_ascii=False, indent=2)
    f.write("\n")

sensors_path = sys.argv[2]
with open(sensors_path, encoding="utf-8") as f:
    sensors = json.load(f)
sensors["serialport"]["enabled"] = False
sensors["offline_debug"] = {
    "mode": 1, "my_color": 0, "yaw": 4096.0, "pitch": 4096.0, "roll": 4096.0,
}
with open(sensors_path, "w", encoding="utf-8") as f:
    json.dump(sensors, f, ensure_ascii=False, indent=2)
    f.write("\n")
PY

declare -A SEEN=()
SEARCH_DIRS=(
    "$SYSROOT/usr/local/lib" "$SYSROOT/usr/lib" "$SYSROOT/usr/lib/aarch64-linux-gnu"
    "$SYSROOT/usr/lib/aarch64-linux-gnu/lapack" "$SYSROOT/usr/lib/aarch64-linux-gnu/blas"
    "$SYSROOT/lib/aarch64-linux-gnu"
)

collect_deps() {
    local binary="$1" line name dir candidate dest found needed
    needed="$(aarch64-linux-gnu-readelf -d "$binary" 2>/dev/null)"
    while IFS= read -r line; do
        [[ "$line" =~ \(NEEDED\).*\[([^]]+)\] ]] || continue
        name="${BASH_REMATCH[1]}"
        [ -z "${SEEN[$name]+x}" ] || continue
        SEEN[$name]=1
        case "$name" in
            linux-vdso.so.*|ld-linux-aarch64.so.*|libc.so.*|libm.so.*|libmvec.so.*|\
            libdl.so.*|libpthread.so.*|librt.so.*|libresolv.so.*|libanl.so.*|\
            libnss_*.so.*|libutil.so.*|libBrokenLocale.so.*|libthread_db.so.*|\
            libMvCameraControl.so|libax_engine.so|libax_sys.so|libax_interpreter.so)
                continue ;;
            libopenvino*.so*)
                echo "AX_ENGINE 单后端产物不应依赖 OpenVINO：$name" >&2; exit 1 ;;
        esac
        found=0
        for dir in "${SEARCH_DIRS[@]}"; do
            candidate="$dir/$name"
            [ -e "$candidate" ] || continue
            dest="$STAGE/runtime/lib/$name"
            [ -e "$dest" ] || cp -aL --no-preserve=timestamps,ownership "$candidate" "$dest"
            collect_deps "$dest"
            found=1
            break
        done
        if [ "$found" -eq 0 ]; then
            echo "未在 sysroot 找到运行库：$name（被 $binary 依赖）" >&2
            exit 1
        fi
    done <<< "$needed"
}

collect_deps "$STAGE/bin/infantry"
collect_deps "$STAGE/bin/ax_engine_smoke"

cat > "$STAGE/run.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MVCAM_COMMON_RUNENV=/opt/MVS/lib
export LD_LIBRARY_PATH="$ROOT/runtime/lib:/soc/lib:/opt/MVS/lib/aarch64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd "$ROOT/bin"
exec ./infantry "$@"
EOF
cat > "$STAGE/run_smoke.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="$ROOT/runtime/lib:/soc/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd "$ROOT"
exec ./bin/ax_engine_smoke ./config/AXModel/infantry_v8n_20260726.axmodel \
    ./samples/infantry_bgr_640x480.bin --check-sample
EOF
cat > "$STAGE/bench.sh" <<'EOF'
#!/usr/bin/env bash
# 检测链路分阶段测速：RP_PERF=1 打点 + 绑核，root 时切 performance 调速器。
# 用法：sudo bash bench.sh [秒数]；BENCH_ASYNC=1 追加异步双缓冲流水对比。
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MVCAM_COMMON_RUNENV=/opt/MVS/lib
export LD_LIBRARY_PATH="$ROOT/runtime/lib:/soc/lib:/opt/MVS/lib/aarch64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export RP_PERF=1
export RP_PIN_CPU=${RP_PIN_CPU:-1}
SECS=${1:-30}
if [ "$(id -u)" = "0" ]; then
    echo "[bench] 切换到 performance 调速器"
    for p in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
        echo performance > "$p" 2>/dev/null || true
    done
else
    echo "[bench] 非 root，跳过调速器设置（建议用 root 跑测速）"
fi
run_pass() {
    local tag="$1" async_val="${2:-}"
    if [ -n "$async_val" ]; then export RP_ASYNC_INFER="$async_val"; else unset RP_ASYNC_INFER || true; fi
    local log="$ROOT/bench_${tag}_$(date +%Y%m%d_%H%M%S).log"
    echo "[bench:$tag] 日志: $log"
    cd "$ROOT/bin"
    timeout "$SECS" ./infantry --mode debug-headless 2>&1 | tee "$log" || true
    echo
    echo "[bench:$tag] ==== 检测线程整体吞吐 ===="
    grep '\[VISION\]' "$log" | tail -5 || echo "（无输出，检查相机是否接好）"
    echo "[bench:$tag] ==== 推理分阶段耗时(avg us/frame) ===="
    grep '\[AX_PERF\]' "$log" | tail -5 || echo "（无输出）"
    echo
    unset RP_ASYNC_INFER || true
}
run_pass sync ""
if [ "${BENCH_ASYNC:-0}" = "1" ]; then
    echo "[bench] ==== 异步双缓冲流水对比（RP_ASYNC_INFER=1）===="
    run_pass async "1"
fi
EOF
chmod +x "$STAGE/run.sh" "$STAGE/run_smoke.sh" "$STAGE/bench.sh"

cat > "$STAGE/QUICKSTART.txt" <<'EOF'
AX650N AX_ENGINE 自瞄部署包 v2.0
===============================
本包使用最终 RGB 三输出 AXModel，不需要 Pulsar2、Sentinel 或 OpenVINO。
板端沿用 /soc/lib 的 AX_ENGINE 运行库和 /opt/MVS 的海康驱动，不要覆盖它们。
完整调试指令/参数/日志判读见仓库 DEBUG.md（部署目录外）。

1. 先做独立模型验收（不启动相机、串口和完整自瞄）：
   ./run_smoke.sh
   成功末尾必须打印：REFERENCE SAMPLE CHECK PASSED
   同时应保留 1 个 class=4、public_color=1（蓝色）的装甲，分数约 0.926。

2. 常用运行指令：
   ./run.sh --mode debug-headless                         # 日常调试：同步推理、无窗口、无串口
   ./run.sh --mode debug                                  # 带可视化窗口（需桌面）
   sudo bash bench.sh 30                                  # 30 秒同步测速（打点+绑核+performance 调速器）
   BENCH_ASYNC=1 sudo bash bench.sh 30                    # 追加异步流水对比
   sudo env RP_ASYNC_INFER=1 RP_PERF=1 RP_PIN_CPU=1 bash run.sh --mode debug-headless
                                                          # 异步流水模式（v2.0 推荐，有目标 95~107fps）
   注意：sudo 会清空环境变量，环境变量必须用 "sudo env VAR=值 ..." 传入，
   且位置在命令最前；可用启动日志 [AX_ENGINE] 行的 async=on/off 确认生效。

3. 关键配置（config/json/）：
   - sensors.json：camera.hikrobot.fps=150（采集帧率）；
     camera.hikrobot.debayer=neon（NEON 快速去拜耳 ~6.9ms，若 fps 掉回 ~31 说明被改回 mvs）；
     camera.hikrobot.pixel_format=bayer（rgb=尝试相机片上转 BGR8）；serialport.enabled=false。
   - detect.json：ax_engine.interp=1（1=INTER_LINEAR 快 / 2=INTER_CUBIC 精度敏感回退）；
     ax_engine.async_infer=0（默认，可用 RP_ASYNC_INFER=1 运行期开异步）；
     strict_color_filter=true、pixel_color_filter=true（模型管类别/位置，灯条像素管红蓝，
     灭灯/证据不足颜色=2 被拒绝）；pixel_color_filter 回退 false 时建议两个阈值恢复 0.65。

4. 诊断环境变量：RP_PERF=1（分阶段打点 [CAMERA]/[AX_PERF]/[DETECT]）、RP_PIN_CPU=1（绑核）、
   RP_CAPTURE_ONCE=1 RP_CAPTURE_TAG=red（抓帧）、RP_DEBUG_SCORE=1（颜色诊断）、RP_DEBUG_TRACK=1（跟踪距离）。

5. 上板后检查：
   - 启动日志包含 input=RGB U8 NHWC [1,480,640,3] 和三个输出；
   - 红蓝颜色、四点位置和 optimizeLight/PnP 是否符合实拍；
   - TF、EKF、串口输出是否正确；
   - 连续运行帧率、内存和稳定性。

配置：config/json/detect.json
后端：path.backend=ax_engine
模型：config/AXModel/infantry_v8n_20260726.axmodel
输入：BGR 相机帧经灰色 128 letterbox 后转 RGB，模型内部完成 /255。
输出：color_output/class_output/points_output，均为通道优先，不再 Sigmoid。
EOF

tar -C "$ROOT_DIR/dist" -czf "$ARCHIVE" ax650
(cd "$ROOT_DIR/dist" && sha256sum infantry-ax650-aarch64.tar.gz > infantry-ax650-aarch64.tar.gz.sha256)

echo "部署目录：$STAGE"
echo "部署包：$ARCHIVE"
echo "板端先运行 ./run_smoke.sh，通过后再运行 ./run.sh --mode debug-headless"
