#ifndef AX_ENGINE_INFER_HPP_
#define AX_ENGINE_INFER_HPP_

#include "InferCommon.hpp"
#include "ax_engine/AsyncTwoSlot.hpp"
#include "ax_engine/AxPostprocess.hpp"

#include <ax_engine_api.h>
#include <ax_sys_api.h>

#include <opencv2/core.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

class AxEngineInfer {
public:
    AxEngineInfer(std::string model_path, AxPostprocessParams params);
    ~AxEngineInfer();

    AxEngineInfer(const AxEngineInfer &) = delete;
    AxEngineInfer &operator=(const AxEngineInfer &) = delete;

    // 同步模式：返回本帧结果；异步模式：提交本帧、返回上一帧结果（首帧返回空）。
    std::vector<armor_infer::Armor> infer(const cv::Mat &src, int my_color);

    // 当前是否运行在异步双缓冲流水模式（ArmorDetect 据此切换 last_message_ 配对逻辑）。
    bool asyncEnabled() const { return async_; }

private:
    void initialize();
    void validateIo();
    void allocateIo();
    void release() noexcept;

    // ---- 异步流水 ----
    struct InferSlot {
        AX_ENGINE_IO_T io{};
        cv::Mat letterbox_bgr; // 该帧 640x480 BGR 拷贝（worker 像素判色用，与输入缓冲同帧）
        int my_color = 0;
    };
    std::vector<armor_infer::Armor> inferAsync(const cv::Mat &src, int my_color);
    // worker 线程入口：对单个 slot 跑 RunSync+invalidate+decode，异常时返回空结果。
    std::vector<armor_infer::Armor> runSlot(InferSlot &slot);

    std::string model_path_;
    AxPostprocessParams params_;
    std::vector<AX_U8> model_buffer_;
    AX_ENGINE_HANDLE handle_ = nullptr;
    AX_ENGINE_IO_INFO_T *io_info_ = nullptr;
    AX_ENGINE_IO_T io_{}; // 同步模式的单一 IO 组
    bool sys_initialized_ = false;
    bool engine_initialized_ = false;
    AX_U32 input_index_ = 0;
    AX_U32 color_index_ = 0;
    AX_U32 class_index_ = 0;
    AX_U32 points_index_ = 0;
    std::size_t candidate_count_ = 0;
    std::size_t input_bytes_ = 0;
    bool capture_done_ = false;
    unsigned long debug_frame_count_ = 0;
    std::vector<cv::Vec<cv::Point2d, 4>> last_points_;

    // 预处理缓冲复用：消除每帧 malloc/mmap 抖动（板端延迟抖动的主要来源之一）。
    cv::Mat resize_tmp_;   // letterbox 中间 BGR resize 结果
    cv::Mat letter_canvas_; // 宽高比不匹配时的灰色画布（当前 4:3->4:3 不会用到）
    cv::Mat input_rgb_;     // 最终送入 NPU 的连续 RGB 输入

    // 异步流水状态（仅 async_ 模式使用）
    bool async_ = false;
    std::vector<InferSlot> slots_; // 双 slot：A/B 交替，CMM 缓冲由 allocateIo 分配
    std::unique_ptr<AsyncTwoSlot<InferSlot, std::vector<armor_infer::Armor>>> pipeline_;

    // RP_PERF=1 时的分阶段耗时统计（微秒），每 100 帧打印一次。
    // 异步模式下 resize/cvt/h2d 由提交线程累计，npu/invalidate/decode 由 worker 累计。
    struct PerfStats {
        std::atomic<std::uint64_t> resize_us{0};
        std::atomic<std::uint64_t> cvt_us{0};
        std::atomic<std::uint64_t> memcpy_us{0};
        std::atomic<std::uint64_t> npu_us{0};
        std::atomic<std::uint64_t> invalidate_us{0};
        std::atomic<std::uint64_t> decode_us{0};
        std::atomic<std::uint64_t> total_us{0};
        std::atomic<unsigned long> frames{0};
        void reset() {
            resize_us.store(0);
            cvt_us.store(0);
            memcpy_us.store(0);
            npu_us.store(0);
            invalidate_us.store(0);
            decode_us.store(0);
            total_us.store(0);
            frames.store(0);
        }
    } perf_;
    void reportPerf();
};

#endif // AX_ENGINE_INFER_HPP_
