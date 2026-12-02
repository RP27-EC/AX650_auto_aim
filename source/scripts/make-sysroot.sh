#!/usr/bin/env bash
# 在 amd64 Ubuntu 22.04 主机上构建 AX650N 全量交叉编译 sysroot。
#
# 离线于板卡的方式（推荐用于统一开发环境）：
#   sudo env AX650_SYSROOT=/opt/ax650-sysroot \
#     MVS_DEB=/path/to/MVS_aarch64.deb bash scripts/make-sysroot.sh
#
# 从已装好依赖的板卡同步（版本与板卡最一致）：
#   sudo env AX650_SYSROOT=/opt/ax650-sysroot \
#     bash scripts/make-sysroot.sh --from-board root@192.168.1.10
#
# 可选环境变量：MIRROR、MVS_DEB、OPENVINO_URL、DEPS_SRC_DIR。
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SYSROOT="${AX650_SYSROOT:-$ROOT_DIR/../ax650-sysroot}"
MIRROR="${MIRROR:-https://mirrors.cernet.edu.cn/ubuntu-ports}"
MVS_DEB="${MVS_DEB:-$ROOT_DIR/../MVS_aarch64.deb}"
OPENVINO_VERSION="2024.4.0"
OPENVINO_URL="${OPENVINO_URL:-https://storage.openvinotoolkit.org/repositories/openvino/packages/2024.4/linux/l_openvino_toolkit_ubuntu20_2024.4.0.16579.c3152d32c9c_arm64.tgz}"
DEPS_SRC_DIR="${DEPS_SRC_DIR:-$ROOT_DIR/.deps-src}"
BOARD=""

while [ $# -gt 0 ]; do
    case "$1" in
        --from-board) BOARD="${2:?--from-board 需要 user@host}"; shift 2 ;;
        -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
        *) echo "未知参数：$1" >&2; exit 1 ;;
    esac
done

case "$SYSROOT" in /|/usr|/opt|/home|/root) echo "拒绝使用危险 sysroot 路径：$SYSROOT" >&2; exit 1 ;; esac
for tool in apt-get dpkg-deb aarch64-linux-gnu-g++ cmake git curl; do
    command -v "$tool" >/dev/null || {
        echo "缺少主机工具 $tool；Ubuntu 请先安装 g++-aarch64-linux-gnu cmake git curl" >&2
        exit 1
    }
done
mkdir -p "$SYSROOT" "$DEPS_SRC_DIR"

if [ -n "$BOARD" ]; then
    echo "==> 从 $BOARD 同步 ARM64 头文件、运行库及 SDK"
    ssh "$BOARD" 'cd / && for p in \
        usr/include usr/lib/aarch64-linux-gnu usr/share/pkgconfig \
        lib/aarch64-linux-gnu usr/local/include usr/local/lib \
        opt/MVS opt/intel; do [ ! -e "$p" ] || printf "%s\n" "$p"; \
        done | tar -cf - -T -' | tar --touch --no-same-owner --no-same-permissions -C "$SYSROOT" -xf -
else
    # 不修改主机 dpkg 状态：独立下载 Ubuntu 22.04 ARM64 包并逐个解包。
    # 相比 debootstrap/chroot，该方式无需 root、设备节点或 qemu，也不会混入 amd64 库。
    APT_ROOT="$ROOT_DIR/.apt-arm64"
    mkdir -p "$APT_ROOT/etc" "$APT_ROOT/state/lists/partial" \
        "$APT_ROOT/cache/archives/partial"
    : > "$APT_ROOT/state/status"
    cat > "$APT_ROOT/etc/sources.list" <<EOF
deb [arch=arm64 signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] $MIRROR jammy main universe
deb [arch=arm64 signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] $MIRROR jammy-updates main universe
deb [arch=arm64 signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] $MIRROR jammy-security main universe
EOF
    APT_OPTS=(
        -o APT::Architecture=arm64 -o APT::Architectures::=arm64
        -o "APT::Sandbox::User=$(id -un)" -o Debug::NoLocking=true
        -o Acquire::Languages=none
        -o "Dir::Etc::sourcelist=$APT_ROOT/etc/sources.list"
        -o Dir::Etc::sourceparts=-
        -o "Dir::State=$APT_ROOT/state" -o "Dir::State::status=$APT_ROOT/state/status"
        -o "Dir::Cache=$APT_ROOT/cache"
    )
    if [ ! -f "$SYSROOT/.deps_installed" ]; then
        echo "==> 下载 Ubuntu 22.04 ARM64 编译依赖（独立 APT 缓存）"
        apt-get "${APT_OPTS[@]}" update
        apt-get "${APT_OPTS[@]}" --download-only --no-install-recommends -y install \
            libc6-dev libstdc++-11-dev \
            libopencv-dev libeigen3-dev libfmt-dev \
            libgoogle-glog-dev libgflags-dev libflatbuffers-dev \
            libceres-dev liblz4-dev libzstd-dev
        echo "==> 解包 ARM64 头文件与库到 $SYSROOT"
        shopt -s nullglob
        debs=("$APT_ROOT/cache/archives/"*.deb)
        [ "${#debs[@]}" -gt 0 ] || { echo "APT 未下载任何 ARM64 包" >&2; exit 1; }
        for deb in "${debs[@]}"; do
            dpkg-deb --fsys-tarfile "$deb" | tar --touch --no-same-owner --no-same-permissions -C "$SYSROOT" -xf -
        done
        : > "$SYSROOT/.deps_installed"
    fi
fi

ALT_LIBDIR="$SYSROOT/usr/lib/aarch64-linux-gnu"
for entry in "libblas.so:blas/libblas.so" \
             "libblas.so.3:blas/libblas.so.3" \
             "liblapack.so:lapack/liblapack.so" \
             "liblapack.so.3:lapack/liblapack.so.3" \
             "libgfortran.so:libgfortran.so.5"; do
    link="${entry%%:*}"; target="${entry##*:}"
    [ -e "$ALT_LIBDIR/$target" ] || continue
    ln -sfn "$target" "$ALT_LIBDIR/$link"
done

# 海康 ARM64 SDK：从板同步时已存在则不重复解包。
if [ ! -e "$SYSROOT/opt/MVS/lib/aarch64/libMvCameraControl.so" ]; then
    [ -f "$MVS_DEB" ] || { echo "缺少海康 ARM64 安装包：$MVS_DEB" >&2; exit 1; }
    echo "==> 解包海康 MVS ARM64 SDK"
    tmp="$(mktemp -d "$DEPS_SRC_DIR/tmp.XXXXXX")"
    trap 'cmake -E remove_directory "$tmp"' EXIT
    dpkg-deb --fsys-tarfile "$MVS_DEB" | tar --touch --no-same-owner --no-same-permissions -C "$tmp" -xf -
    mkdir -p "$SYSROOT/opt/MVS"
    tar --touch --no-same-owner --no-same-permissions -xzf "$tmp/opt/MVClient_Install_Temp/MVS.tar.gz" -C "$SYSROOT/opt/MVS"
    cmake -E remove_directory "$tmp"
    trap - EXIT
fi

# OpenVINO 2024.4 官方 ARM64 包，同时用于编译和板端 CPU 推理。
OV_PREFIX="$SYSROOT/opt/intel/openvino_$OPENVINO_VERSION"
if [ ! -f "$OV_PREFIX/runtime/lib/aarch64/libopenvino.so" ]; then
    echo "==> 安装 OpenVINO $OPENVINO_VERSION ARM64"
    tmp="$(mktemp -d "$DEPS_SRC_DIR/tmp.XXXXXX")"
    trap 'cmake -E remove_directory "$tmp"' EXIT
    curl -fL --retry 3 "$OPENVINO_URL" -o "$tmp/openvino.tgz"
    gzip -t "$tmp/openvino.tgz" || { echo "OpenVINO 下载内容不是有效 gzip，请检查 URL" >&2; exit 1; }
    tar --touch --no-same-owner --no-same-permissions -xzf "$tmp/openvino.tgz" -C "$tmp"
    ov_root="$(find "$tmp" -type d -path "*/opt/intel/openvino_$OPENVINO_VERSION" -print -quit)"
    if [ -z "$ov_root" ]; then
        ov_root="$(find "$tmp" -maxdepth 2 -type f -name setupvars.sh -printf '%h\n' -quit)"
    fi
    [ -n "$ov_root" ] || { echo "OpenVINO 包目录结构不符合预期" >&2; exit 1; }
    mkdir -p "$OV_PREFIX"
    cp -a --no-preserve=timestamps,ownership "$ov_root/." "$OV_PREFIX/"
    cmake -E remove_directory "$tmp"
    trap - EXIT
fi

# Ubuntu 22.04 没有 libg2o-dev/libsophus-dev；固定版本源码交叉编译并安装到 sysroot。
export AX650_SYSROOT="$SYSROOT"
TOOLCHAIN="$ROOT_DIR/cmake/toolchain-aarch64.cmake"

# 工程内生成码要求 FlatBuffers 25.2.10，不能使用 Ubuntu 22.04 的 1.12。
if [ ! -f "$SYSROOT/usr/local/lib/cmake/flatbuffers/FlatBuffersTargets.cmake" ] || \
   ! grep -q '^#define FLATBUFFERS_VERSION_REVISION 10' \
    "$SYSROOT/usr/local/include/flatbuffers/base.h" 2>/dev/null; then
    echo "==> 安装 FlatBuffers 25.2.10（ARM64 静态库）"
    [ -d "$DEPS_SRC_DIR/flatbuffers/.git" ] || \
        git clone --depth 1 --branch v25.2.10 https://github.com/google/flatbuffers.git "$DEPS_SRC_DIR/flatbuffers"
    cmake -S "$DEPS_SRC_DIR/flatbuffers" -B "$DEPS_SRC_DIR/flatbuffers/build-arm" \
        -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DFLATBUFFERS_BUILD_TESTS=OFF -DFLATBUFFERS_BUILD_GRPCTEST=OFF \
        -DFLATBUFFERS_BUILD_BENCHMARKS=OFF -DFLATBUFFERS_BUILD_FLATC=OFF \
        -DFLATBUFFERS_BUILD_STATICLIB=OFF -DFLATBUFFERS_BUILD_SHAREDLIB=OFF \
        -DFLATBUFFERS_BUILD_FLATLIB=ON
    cmake --build "$DEPS_SRC_DIR/flatbuffers/build-arm" -j"$(nproc)"
    DESTDIR="$SYSROOT" cmake --install "$DEPS_SRC_DIR/flatbuffers/build-arm"
fi

if [ ! -f "$SYSROOT/usr/local/include/sophus/se3.hpp" ]; then
    echo "==> 交叉编译 Sophus 1.22.10"
    [ -d "$DEPS_SRC_DIR/Sophus/.git" ] || \
        git clone --depth 1 --branch 1.22.10 https://github.com/strasdat/Sophus.git "$DEPS_SRC_DIR/Sophus"
    cmake -S "$DEPS_SRC_DIR/Sophus" -B "$DEPS_SRC_DIR/Sophus/build-arm" \
        -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
        -DCMAKE_INSTALL_PREFIX=/usr/local -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
    cmake --build "$DEPS_SRC_DIR/Sophus/build-arm" -j"$(nproc)"
    DESTDIR="$SYSROOT" cmake --install "$DEPS_SRC_DIR/Sophus/build-arm"
fi

if [ ! -e "$SYSROOT/usr/local/lib/libg2o_core.so" ]; then
    echo "==> 交叉编译 g2o（关闭私有 Ceres，避免与系统 Ceres 冲突）"
    [ -d "$DEPS_SRC_DIR/g2o/.git" ] || \
        git clone --depth 1 --branch 20230223_git https://github.com/RainerKuemmerle/g2o.git "$DEPS_SRC_DIR/g2o"
    cmake -S "$DEPS_SRC_DIR/g2o" -B "$DEPS_SRC_DIR/g2o/build-arm" \
        -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
        -DCMAKE_INSTALL_PREFIX=/usr/local -DBUILD_SHARED_LIBS=ON \
        -DG2O_USE_VENDORED_CERES=OFF -DG2O_BUILD_APPS=OFF -DG2O_BUILD_EXAMPLES=OFF
    cmake --build "$DEPS_SRC_DIR/g2o/build-arm" -j"$(nproc)"
    DESTDIR="$SYSROOT" cmake --install "$DEPS_SRC_DIR/g2o/build-arm"
fi

echo "==> sysroot 校验"
for p in \
    usr/include/opencv4/opencv2/opencv.hpp \
    usr/include/eigen3/Eigen/Core \
    usr/include/ceres/ceres.h \
    usr/lib/aarch64-linux-gnu/libopencv_core.so \
    usr/lib/aarch64-linux-gnu/libflatbuffers.so \
    usr/lib/aarch64-linux-gnu/liblz4.so \
    usr/lib/aarch64-linux-gnu/libzstd.so \
    usr/local/include/sophus/se3.hpp \
    usr/local/include/flatbuffers/base.h \
    usr/local/lib/libflatbuffers.a \
    usr/local/lib/cmake/flatbuffers/FlatBuffersTargets.cmake \
    usr/local/lib/libg2o_core.so \
    opt/MVS/lib/aarch64/libMvCameraControl.so \
    opt/intel/openvino_$OPENVINO_VERSION/runtime/lib/aarch64/libopenvino.so; do
    [ -e "$SYSROOT/$p" ] || { echo "MISS $SYSROOT/$p" >&2; exit 1; }
    echo "OK   $p"
done
file "$SYSROOT/opt/MVS/lib/aarch64/libMvCameraControl.so" \
     "$SYSROOT/opt/intel/openvino_$OPENVINO_VERSION/runtime/lib/aarch64/libopenvino.so"

cat <<EOF

sysroot 已就绪：$SYSROOT
全量编译：
  cd "$ROOT_DIR"
  cmake -S . -B build-arm \\
    -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-aarch64.cmake \\
    -DAX650_SYSROOT="$SYSROOT" -DCMAKE_BUILD_TYPE=Release
  cmake --build build-arm -j\$(nproc)
EOF
