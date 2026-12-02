# aarch64 交叉编译工具链文件（amd64 主机 → AX650N）
#
# 用法：
#   cmake -S . -B build-arm \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-aarch64.cmake \
#         -DCMAKE_BUILD_TYPE=Release
#
# sysroot 默认取工程父目录下的 ax650-sysroot；也可用 -DAX650_SYSROOT=... 或
# export AX650_SYSROOT=... 指定其他位置。

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# ---- sysroot 位置 ----
if(NOT DEFINED AX650_SYSROOT)
    if(DEFINED ENV{AX650_SYSROOT})
        set(AX650_SYSROOT "$ENV{AX650_SYSROOT}")
    else()
        # 默认使用工程父目录下的 ax650-sysroot（make-sysroot.sh 的默认输出位置）
        get_filename_component(AX650_SYSROOT "${CMAKE_CURRENT_LIST_DIR}/../../ax650-sysroot" ABSOLUTE)
    endif()
endif()

if(NOT EXISTS "${AX650_SYSROOT}/usr/include")
    message(FATAL_ERROR
        "sysroot 不存在或为空：${AX650_SYSROOT}\n"
        "先执行 sudo bash scripts/make-sysroot.sh，或 -DAX650_SYSROOT=...")
endif()

# ---- 交叉编译器（apt install g++-aarch64-linux-gnu）----
set(CMAKE_C_COMPILER   aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)

set(CMAKE_SYSROOT ${AX650_SYSROOT})
set(CMAKE_FIND_ROOT_PATH ${AX650_SYSROOT})
# CMake 编译器 ABI 探测会新建子工程，必须把自定义 sysroot 变量传进去。
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES AX650_SYSROOT)

# 头文件/库/包只在 sysroot 里找；可执行文件（flatc 等）在主机找
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# make-sysroot.sh 将官方 ARM64 OpenVINO 安装到该目录；显式定位其 CMake 配置。
if(NOT DEFINED OpenVINO_DIR)
  file(GLOB RP_OPENVINO_CMAKE_CANDIDATES
    "${AX650_SYSROOT}/opt/intel/openvino_*/runtime/cmake")
  foreach(RP_OPENVINO_CMAKE_DIR IN LISTS RP_OPENVINO_CMAKE_CANDIDATES)
    if(EXISTS "${RP_OPENVINO_CMAKE_DIR}/OpenVINOConfig.cmake")
      set(OpenVINO_DIR "${RP_OPENVINO_CMAKE_DIR}" CACHE PATH "ARM64 OpenVINO CMake package")
      break()
    endif()
  endforeach()
endif()

# ---- pkg-config 也要指向 sysroot，否则会读到主机的 x86 .pc ----
set(ENV{PKG_CONFIG_SYSROOT_DIR} "${AX650_SYSROOT}")
set(ENV{PKG_CONFIG_LIBDIR}
    "${AX650_SYSROOT}/usr/lib/aarch64-linux-gnu/pkgconfig:${AX650_SYSROOT}/usr/share/pkgconfig")

# 链接期从 sysroot 里解析运行时依赖（libstdc++、libm、BLAS/LAPACK 等）
set(RP_AARCH64_LINK_DIRS
    "${AX650_SYSROOT}/usr/lib/aarch64-linux-gnu"
    "${AX650_SYSROOT}/usr/lib/aarch64-linux-gnu/blas"
    "${AX650_SYSROOT}/usr/lib/aarch64-linux-gnu/lapack"
    "${AX650_SYSROOT}/usr/local/lib")
set(RP_AARCH64_RPATH_LINK_FLAGS "")
foreach(RP_LINK_DIR IN LISTS RP_AARCH64_LINK_DIRS)
    string(APPEND RP_AARCH64_RPATH_LINK_FLAGS " -Wl,-rpath-link,${RP_LINK_DIR}")
endforeach()
string(STRIP "${RP_AARCH64_RPATH_LINK_FLAGS}" RP_AARCH64_RPATH_LINK_FLAGS)
set(CMAKE_EXE_LINKER_FLAGS_INIT    "${RP_AARCH64_RPATH_LINK_FLAGS}")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "${RP_AARCH64_RPATH_LINK_FLAGS}")
