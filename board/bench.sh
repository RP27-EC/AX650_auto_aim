#!/usr/bin/env bash
# AX650 板端检测链路分阶段测速（配合 RP_PERF=1 打点）。
#
# 用法：
#   sudo bash bench.sh 30              # 同步模式测 30 秒（root 自动切 performance 调速器）
#   BENCH_ASYNC=1 sudo bash bench.sh 30  # 追加异步双缓冲流水对比（RP_ASYNC_INFER=1）
#   RP_PIN_CPU=0 sudo bash bench.sh 30   # 关闭绑核对比
#
# 输出两行关键指标：
#   [VISION]  frames=... fps=...      检测线程整体吞吐（含预处理+NPU+后处理+精修）
#   [AX_PERF] avg_us[total=... letterbox=... cvt=... h2d_memcpy=... npu=... invalidate=... decode=...]
#     - npu 占大头  -> 用 BENCH_ASYNC=1 测异步流水；仍不够则换更小模型
#     - letterbox/cvt/h2d 占大头 -> 上 IVPS 硬件 resize+CSC 零拷贝
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MVCAM_COMMON_RUNENV=/opt/MVS/lib
export LD_LIBRARY_PATH="/soc/lib:/opt/MVS/lib/aarch64:/usr/local/lib:/usr/lib/aarch64-linux-gnu:/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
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
    if [ -n "$async_val" ]; then
        export RP_ASYNC_INFER="$async_val"
    else
        unset RP_ASYNC_INFER || true
    fi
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
