#!/usr/bin/env bash
# AX650N 板端离线一键补全自瞄编译依赖（Ubuntu 22.04 arm64）。
#
# 用法（root 执行）：
#   bash install-ax650-deps.sh [ax650-pkgs路径]
# 本脚本放在 ax650-pkgs 目录内，不带参数时默认取脚本所在目录作为包路径。
#
# 安装内容：
#   1. debs/*.deb     -> dpkg 离线安装（OpenCV/Eigen/Ceres/glog/gflags/fmt/lz4/zstd/pkg-config）
#   2. FlatBuffers 25.2.10 / Sophus 1.22.10 / g2o 20230223 -> 源码编译安装到 /usr/local
#   3. OpenVINO 2024.4.0 ARM64 -> 解压到 /usr/local/openvino_2024.4.0（避开仅剩 193MB 的 /opt 分区）
# 全程无需联网；可重复执行（已安装的步骤自动跳过）。
# 编译并发默认 2（AX650N 内存小，满核编译易 OOM 卡死）；可用 JOBS=4 等环境变量覆盖。
set -euo pipefail
JOBS="${JOBS:-2}"

PKGS_DIR="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
PKGS_DIR="$(cd "$PKGS_DIR" && pwd)"
OV_VERSION="2024.4.0"
OV_PREFIX="/usr/local/openvino_$OV_VERSION"
BUILD_ROOT="/root/ax650-deps-build"   # 源码构建目录，放根分区

[ "$(id -u)" -eq 0 ] || { echo "请用 root 运行" >&2; exit 1; }
[ "$(dpkg --print-architecture)" = "arm64" ] || { echo "本脚本仅用于 arm64 板端" >&2; exit 1; }
[ -d "$PKGS_DIR/debs" ] || { echo "找不到 $PKGS_DIR/debs" >&2; exit 1; }

# /opt 分区只有约 193MB 可用，所有安装必须走 /usr 与 /usr/local（根分区）
avail_mb=$(df -Pm / | awk 'NR==2{print $4}')
[ "$avail_mb" -ge 3072 ] || { echo "根分区剩余 ${avail_mb}MB，不足 3GB，请先清理" >&2; exit 1; }
mkdir -p "$BUILD_ROOT"

# ---- 1. deb 离线安装（多轮 dpkg 处理包内顺序，全部依赖已在 debs/ 内） ----
if ! dpkg -s libceres-dev libopencv-dev pkg-config >/dev/null 2>&1; then
    echo "==> 安装 deb 包"
    for round in 1 2 3; do
        if dpkg -i "$PKGS_DIR"/debs/*.deb; then break; fi
        echo "    第 $round 轮有未配置项，按依赖序重试..."
    done
    dpkg --audit || true
    dpkg -s libceres-dev libopencv-dev pkg-config >/dev/null 2>&1 || {
        echo "deb 安装后仍有缺失，请检查 debs/ 是否完整" >&2; exit 1; }
else
    echo "==> deb 依赖已安装，跳过"
fi

# ---- 2. FlatBuffers 25.2.10（工程生成码强制要求此版本） ----
if ! grep -q '^#define FLATBUFFERS_VERSION_REVISION 10' /usr/local/include/flatbuffers/base.h 2>/dev/null; then
    echo "==> 编译安装 FlatBuffers 25.2.10"
    rm -rf "$BUILD_ROOT/flatbuffers"
    mkdir -p "$BUILD_ROOT/flatbuffers"
    tar -xzf "$PKGS_DIR/src/flatbuffers-25.2.10.tar.gz" -C "$BUILD_ROOT/flatbuffers" --strip-components=1
    cmake -S "$BUILD_ROOT/flatbuffers" -B "$BUILD_ROOT/flatbuffers/build" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DFLATBUFFERS_BUILD_TESTS=OFF -DFLATBUFFERS_BUILD_GRPCTEST=OFF \
        -DFLATBUFFERS_BUILD_BENCHMARKS=OFF -DFLATBUFFERS_BUILD_FLATC=OFF \
        -DFLATBUFFERS_BUILD_STATICLIB=OFF -DFLATBUFFERS_BUILD_SHAREDLIB=OFF \
        -DFLATBUFFERS_BUILD_FLATLIB=ON
    cmake --build "$BUILD_ROOT/flatbuffers/build" -j"$JOBS"
    cmake --install "$BUILD_ROOT/flatbuffers/build"
else
    echo "==> FlatBuffers 25.2.10 已安装，跳过"
fi

# ---- 3. Sophus 1.22.10 ----
if [ ! -f /usr/local/include/sophus/se3.hpp ]; then
    echo "==> 编译安装 Sophus 1.22.10"
    rm -rf "$BUILD_ROOT/Sophus"
    mkdir -p "$BUILD_ROOT/Sophus"
    tar -xzf "$PKGS_DIR/src/Sophus-1.22.10.tar.gz" -C "$BUILD_ROOT/Sophus" --strip-components=1
    cmake -S "$BUILD_ROOT/Sophus" -B "$BUILD_ROOT/Sophus/build" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
    cmake --build "$BUILD_ROOT/Sophus/build" -j"$JOBS"
    cmake --install "$BUILD_ROOT/Sophus/build"
else
    echo "==> Sophus 已安装，跳过"
fi

# ---- 4. g2o 20230223（关闭私有 Ceres，避免与系统 Ceres 冲突） ----
if [ ! -e /usr/local/lib/libg2o_core.so ]; then
    echo "==> 编译安装 g2o 20230223"
    rm -rf "$BUILD_ROOT/g2o"
    mkdir -p "$BUILD_ROOT/g2o"
    tar -xzf "$PKGS_DIR/src/g2o-20230223_git.tar.gz" -C "$BUILD_ROOT/g2o" --strip-components=1
    cmake -S "$BUILD_ROOT/g2o" -B "$BUILD_ROOT/g2o/build" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DBUILD_SHARED_LIBS=ON -DG2O_USE_VENDORED_CERES=OFF \
        -DG2O_BUILD_APPS=OFF -DG2O_BUILD_EXAMPLES=OFF
    cmake --build "$BUILD_ROOT/g2o/build" -j"$JOBS"
    cmake --install "$BUILD_ROOT/g2o/build"
else
    echo "==> g2o 已安装，跳过"
fi

# ---- 5. OpenVINO 2024.4.0 ARM64（装 /usr/local，避开空间不足的 /opt） ----
if [ ! -f "$OV_PREFIX/runtime/lib/aarch64/libopenvino.so" ]; then
    echo "==> 解压 OpenVINO $OV_VERSION 到 $OV_PREFIX"
    gzip -t "$PKGS_DIR/openvino.tgz" || { echo "openvino.tgz 损坏" >&2; exit 1; }
    tmp="$BUILD_ROOT/openvino-extract"
    rm -rf "$tmp"; mkdir -p "$tmp"
    tar -xzf "$PKGS_DIR/openvino.tgz" -C "$tmp"
    ov_root="$(find "$tmp" -type d -path "*/opt/intel/openvino_$OV_VERSION" -print -quit)"
    if [ -z "$ov_root" ]; then
        ov_root="$(find "$tmp" -maxdepth 2 -type f -name setupvars.sh -printf '%h\n' -quit)"
    fi
    [ -n "$ov_root" ] || { echo "OpenVINO 包结构不符合预期" >&2; exit 1; }
    mkdir -p "$OV_PREFIX"
    cp -a "$ov_root/." "$OV_PREFIX/"
    rm -rf "$tmp"
else
    echo "==> OpenVINO 已安装，跳过"
fi

# ---- 6. 动态库路径注册 ----
cat > /etc/ld.so.conf.d/ax650-autoaim.conf <<EOF
/usr/local/lib
$OV_PREFIX/runtime/lib/aarch64
$OV_PREFIX/runtime/3rdparty/tbb/lib
EOF
ldconfig

# ---- 7. 校验 ----
echo "==> 依赖校验"
fail=0
for p in \
    /usr/include/opencv4/opencv2/opencv.hpp \
    /usr/include/eigen3/Eigen/Core \
    /usr/include/ceres/ceres.h \
    /usr/include/glog/logging.h \
    /usr/include/fmt/core.h \
    /usr/include/lz4.h \
    /usr/include/zstd.h \
    /usr/local/include/flatbuffers/base.h \
    /usr/local/include/sophus/se3.hpp \
    /usr/local/lib/libg2o_core.so \
    "$OV_PREFIX/runtime/lib/aarch64/libopenvino.so" \
    /opt/MVS/lib/aarch64/libMvCameraControl.so; do
    if [ -e "$p" ]; then echo "OK   $p"; else echo "MISS $p"; fail=1; fi
done
command -v pkg-config >/dev/null && echo "OK   pkg-config" || { echo "MISS pkg-config"; fail=1; }
[ "$fail" -eq 0 ] || { echo "存在缺失项，请把输出反馈给开发者" >&2; exit 1; }

cat <<EOF

全部依赖安装完成。
在板上原生编译自瞄：
  cd /path/to/26-auto-aim
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
      -DOpenVINO_DIR=$OV_PREFIX/runtime/cmake
  cmake --build build
EOF
