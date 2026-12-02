#include "ax_engine/AxEngineInfer.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace {

constexpr AX_U32 kCmmAlign = 128;
constexpr char kCmmToken[] = "rp-auto-aim";

[[noreturn]] void throwAxError(const std::string &operation, AX_S32 code) {
    std::ostringstream message;
    message << operation << " failed, AX return code=" << code << " (0x" << std::hex
            << static_cast<AX_U32>(code) << ")";
    throw std::runtime_error(message.str());
}

void checkAx(AX_S32 code, const std::string &operation) {
    if (code != 0) {
        throwAxError(operation, code);
    }
}

std::vector<AX_U8> readModel(const std::string &path) {
    std::ifstream stream(path, std::ios::binary | std::ios::ate);
    if (!stream) {
        throw std::runtime_error("Cannot open AXModel: " + path);
    }
    const auto end = stream.tellg();
    if (end <= 0 || static_cast<unsigned long long>(end) >
                            std::numeric_limits<AX_U32>::max()) {
        throw std::runtime_error("Invalid AXModel size: " + path);
    }
    std::vector<AX_U8> data(static_cast<std::size_t>(end));
    stream.seekg(0, std::ios::beg);
    if (!stream.read(reinterpret_cast<char *>(data.data()), end)) {
        throw std::runtime_error("Cannot read complete AXModel: " + path);
    }
    return data;
}

std::string shapeString(const AX_ENGINE_IOMETA_T &meta) {
    std::ostringstream text;
    text << '[';
    for (int i = 0; i < meta.nShapeSize; ++i) {
        if (i != 0) {
            text << ',';
        }
        text << meta.pShape[i];
    }
    text << ']';
    return text.str();
}

AX_U32 findTensor(const AX_ENGINE_IOMETA_T *metas, AX_U32 count, const char *name) {
    for (AX_U32 i = 0; i < count; ++i) {
        if (metas[i].pName != nullptr && std::strcmp(metas[i].pName, name) == 0) {
            return i;
        }
    }
    throw std::runtime_error(std::string("AXModel tensor not found: ") + name);
}

void releaseBuffer(AX_ENGINE_IO_BUFFER_T &buffer) noexcept {
    if (buffer.phyAddr != 0 || buffer.pVirAddr != nullptr) {
        AX_SYS_MemFree(buffer.phyAddr, buffer.pVirAddr);
    }
    buffer = AX_ENGINE_IO_BUFFER_T{};
}

void writeRaw(const std::filesystem::path &path, const void *data, std::size_t bytes) {
    std::ofstream stream(path, std::ios::binary);
    if (!stream || !stream.write(static_cast<const char *>(data),
                                 static_cast<std::streamsize>(bytes))) {
        throw std::runtime_error("Cannot write debug capture: " + path.string());
    }
}

} // namespace

namespace {

// 按官方 ax-samples 模式填充一组 IO：输入 uncached（CPU 直接写，NPU 读），
// 输出 cached（NPU 写后 MinvalidateCache 再读）。
void fillIo(AX_ENGINE_IO_T &io, const AX_ENGINE_IO_INFO_T *info) {
    io.nInputSize = info->nInputSize;
    io.pInputs = new AX_ENGINE_IO_BUFFER_T[io.nInputSize]{};
    for (AX_U32 i = 0; i < io.nInputSize; ++i) {
        auto &buffer = io.pInputs[i];
        buffer.nSize = info->pInputs[i].nSize;
        checkAx(AX_SYS_MemAlloc(&buffer.phyAddr, &buffer.pVirAddr, buffer.nSize, kCmmAlign,
                                reinterpret_cast<const AX_S8 *>(kCmmToken)),
                "AX_SYS_MemAlloc(input)");
    }

    io.nOutputSize = info->nOutputSize;
    io.pOutputs = new AX_ENGINE_IO_BUFFER_T[io.nOutputSize]{};
    for (AX_U32 i = 0; i < io.nOutputSize; ++i) {
        auto &buffer = io.pOutputs[i];
        buffer.nSize = info->pOutputs[i].nSize;
        checkAx(AX_SYS_MemAllocCached(&buffer.phyAddr, &buffer.pVirAddr, buffer.nSize,
                                      kCmmAlign, reinterpret_cast<const AX_S8 *>(kCmmToken)),
                "AX_SYS_MemAllocCached(output)");
    }
}

void releaseIo(AX_ENGINE_IO_T &io) noexcept {
    if (io.pInputs != nullptr) {
        for (AX_U32 i = 0; i < io.nInputSize; ++i) {
            releaseBuffer(io.pInputs[i]);
        }
        delete[] io.pInputs;
    }
    if (io.pOutputs != nullptr) {
        for (AX_U32 i = 0; i < io.nOutputSize; ++i) {
            releaseBuffer(io.pOutputs[i]);
        }
        delete[] io.pOutputs;
    }
    io = AX_ENGINE_IO_T{};
}

} // namespace

AxEngineInfer::AxEngineInfer(std::string model_path, AxPostprocessParams params)
    : model_path_(std::move(model_path)), params_(params) {
    try {
        initialize();
    } catch (...) {
        release();
        throw;
    }
}

AxEngineInfer::~AxEngineInfer() {
    release();
}

void AxEngineInfer::initialize() {
    if (params_.width != 640 || params_.height != 480) {
        throw std::invalid_argument("This AXModel requires input width=640 and height=480");
    }
    if (params_.score_threshold < 0.25) {
        std::cerr << "[AX_ENGINE] score_threshold < 0.25 is not reliable for this model"
                  << std::endl;
    }

    checkAx(AX_SYS_Init(), "AX_SYS_Init");
    sys_initialized_ = true;

    AX_ENGINE_NPU_ATTR_T npu_attr{};
    npu_attr.eHardMode = AX_ENGINE_VIRTUAL_NPU_DISABLE;
    checkAx(AX_ENGINE_Init(&npu_attr), "AX_ENGINE_Init");
    engine_initialized_ = true;

    model_buffer_ = readModel(model_path_);
    checkAx(AX_ENGINE_CreateHandle(&handle_, model_buffer_.data(),
                                   static_cast<AX_U32>(model_buffer_.size())),
            "AX_ENGINE_CreateHandle");
    checkAx(AX_ENGINE_CreateContext(handle_), "AX_ENGINE_CreateContext");
    checkAx(AX_ENGINE_GetIOInfo(handle_, &io_info_), "AX_ENGINE_GetIOInfo");
    for (AX_U32 i = 0; i < io_info_->nInputSize; ++i) {
        const auto &meta = io_info_->pInputs[i];
        std::cout << "[AX_ENGINE] input " << meta.pName << " shape=" << shapeString(meta)
                  << " layout=" << static_cast<int>(meta.eLayout)
                  << " dtype=" << static_cast<int>(meta.eDataType)
                  << " bytes=" << meta.nSize << std::endl;
    }
    for (AX_U32 i = 0; i < io_info_->nOutputSize; ++i) {
        const auto &meta = io_info_->pOutputs[i];
        std::cout << "[AX_ENGINE] output " << meta.pName << " shape=" << shapeString(meta)
                  << " layout=" << static_cast<int>(meta.eLayout)
                  << " dtype=" << static_cast<int>(meta.eDataType)
                  << " bytes=" << meta.nSize << std::endl;
    }
    validateIo();

    // 异步双缓冲流水开关：detect.json 的 ax_engine.async_infer 为默认，
    // 环境变量 RP_ASYNC_INFER 可临时覆盖（1 开 / 0 关），方便板上 A/B 测速。
    if (const char *value = std::getenv("RP_ASYNC_INFER")) {
        async_ = std::string(value) != "0";
    } else {
        async_ = params_.async_infer;
    }

    allocateIo();
    if (async_) {
        // 启动推理 worker 线程（RunSync/invalidate/decode 都在这里串行执行）。
        pipeline_ = std::make_unique<
                AsyncTwoSlot<InferSlot, std::vector<armor_infer::Armor>>>(slots_.data(),
                                                                          slots_.size());
        pipeline_->start([this](InferSlot &slot) { return runSlot(slot); });
    }

    std::cout << "[AX_ENGINE] model=" << model_path_ << ", input=RGB U8 NHWC [1,480,640,3]"
              << ", candidates=" << candidate_count_
              << ", strict_color_filter=" << (params_.strict_color_filter ? "on" : "off")
              << ", color_filter=" << (params_.pixel_color_filter ? "pixel" : "model")
              << ", async=" << (async_ ? "on" : "off")
              << ", interp=" << params_.interp << std::endl;
}

void AxEngineInfer::validateIo() {
    if (io_info_ == nullptr || io_info_->nInputSize != 1 || io_info_->nOutputSize != 3) {
        throw std::runtime_error("AXModel must expose exactly one input and three outputs");
    }

    input_index_ = findTensor(io_info_->pInputs, io_info_->nInputSize, "images");
    color_index_ = findTensor(io_info_->pOutputs, io_info_->nOutputSize, "color_output");
    class_index_ = findTensor(io_info_->pOutputs, io_info_->nOutputSize, "class_output");
    points_index_ = findTensor(io_info_->pOutputs, io_info_->nOutputSize, "points_output");

    const auto &input = io_info_->pInputs[input_index_];
    input_bytes_ = static_cast<std::size_t>(params_.width) * params_.height * 3;
    if (input.nShapeSize != 4 || input.pShape == nullptr || input.pShape[0] != 1 ||
        input.pShape[1] != params_.height || input.pShape[2] != params_.width ||
        input.pShape[3] != 3 || input.eLayout != AX_ENGINE_TENSOR_LAYOUT_NHWC ||
        input.eDataType != AX_ENGINE_DT_UINT8 || input.nSize != input_bytes_) {
        throw std::runtime_error("Unexpected images tensor: " + shapeString(input) +
                                 ", expected RGB U8 NHWC [1,480,640,3]");
    }
    if (input.pExtraMeta != nullptr && input.pExtraMeta->eColorSpace != AX_ENGINE_CS_RGB) {
        throw std::runtime_error("AXModel input color space is not RGB");
    }

    const std::pair<AX_U32, int> outputs[] = {
            {color_index_, 4}, {class_index_, 9}, {points_index_, 8}};
    for (const auto &[index, channels] : outputs) {
        const auto &meta = io_info_->pOutputs[index];
        const bool supported_layout = meta.eLayout == AX_ENGINE_TENSOR_LAYOUT_NCHW ||
                                      meta.eLayout == AX_ENGINE_TENSOR_LAYOUT_UNKNOWN;
        if (meta.nShapeSize != 3 || meta.pShape == nullptr || meta.pShape[0] != 1 ||
            meta.pShape[1] != channels || meta.pShape[2] != 6300 || !supported_layout ||
            meta.eDataType != AX_ENGINE_DT_FLOAT32 ||
            meta.nSize != static_cast<AX_U32>(channels * 6300 * sizeof(float))) {
            std::ostringstream message;
            message << "Unexpected output tensor " << meta.pName << ": shape=" << shapeString(meta)
                    << ", layout=" << static_cast<int>(meta.eLayout)
                    << ", dtype=" << static_cast<int>(meta.eDataType)
                    << ", bytes=" << meta.nSize
                    << "; expected FP32 NCHW (or UNKNOWN layout with verified NCHW shape), "
                    << channels * 6300 * sizeof(float) << " bytes";
            throw std::runtime_error(message.str());
        }
        if (candidate_count_ == 0) {
            candidate_count_ = static_cast<std::size_t>(meta.pShape[2]);
        } else if (candidate_count_ != static_cast<std::size_t>(meta.pShape[2])) {
            throw std::runtime_error("AXModel output candidate counts do not match");
        }
    }
}

void AxEngineInfer::allocateIo() {
    if (async_) {
        // 双 slot：A/B 交替，CPU 预处理与 NPU 执行重叠。
        slots_.resize(2);
        for (auto &slot : slots_) {
            fillIo(slot.io, io_info_);
        }
    } else {
        fillIo(io_, io_info_);
    }
}

std::vector<armor_infer::Armor> AxEngineInfer::infer(const cv::Mat &src, int my_color) {
    if (src.empty() || src.type() != CV_8UC3) {
        throw std::invalid_argument("AX_ENGINE input frame must be non-empty CV_8UC3 BGR");
    }
    if (async_) {
        return inferAsync(src, my_color);
    }

    const bool perf_enabled = std::getenv("RP_PERF") != nullptr;
    const auto t0 = std::chrono::steady_clock::now();

    cv::Mat bgr = src;
    // 复用缓冲的 letterbox：4:3 -> 4:3 精确匹配时直接 resize，无画布、无每帧分配。
    auto resized = armor_infer::letterBoxReuse(bgr, cv::Size2d(params_.width, params_.height),
                                               resize_tmp_, letter_canvas_, params_.interp);
    if (resized.resized_image.empty()) {
        throw std::invalid_argument("AX_ENGINE letterbox produced an empty image");
    }
    const auto t1 = std::chrono::steady_clock::now();

    cv::cvtColor(resized.resized_image, input_rgb_, cv::COLOR_BGR2RGB);
    if (!input_rgb_.isContinuous() || input_rgb_.total() * input_rgb_.elemSize() != input_bytes_) {
        throw std::runtime_error("AX_ENGINE RGB input is not continuous 640x480x3 U8");
    }
    const auto t2 = std::chrono::steady_clock::now();

    auto &input = io_.pInputs[input_index_];
    std::memcpy(input.pVirAddr, input_rgb_.data, input_bytes_);
    const auto t3 = std::chrono::steady_clock::now();

    checkAx(AX_ENGINE_RunSync(handle_, &io_), "AX_ENGINE_RunSync");
    const auto t4 = std::chrono::steady_clock::now();

    for (AX_U32 index : {color_index_, class_index_, points_index_}) {
        auto &buffer = io_.pOutputs[index];
        checkAx(AX_SYS_MinvalidateCache(buffer.phyAddr, buffer.pVirAddr, buffer.nSize),
                "AX_SYS_MinvalidateCache(output)");
    }
    const auto t5 = std::chrono::steady_clock::now();

    const auto *colors = static_cast<const float *>(io_.pOutputs[color_index_].pVirAddr);
    const auto *classes = static_cast<const float *>(io_.pOutputs[class_index_].pVirAddr);
    const auto *points = static_cast<const float *>(io_.pOutputs[points_index_].pVirAddr);

    auto armors = decodeAxEngineOutput(colors, classes, points, candidate_count_, my_color,
                                       params_, last_points_, &resized.resized_image);
    const auto t6 = std::chrono::steady_clock::now();
    ++debug_frame_count_;

    if (perf_enabled) {
        const auto us = [](const auto &a, const auto &b) {
            return static_cast<std::uint64_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(b - a).count());
        };
        perf_.resize_us.fetch_add(us(t0, t1));
        perf_.cvt_us.fetch_add(us(t1, t2));
        perf_.memcpy_us.fetch_add(us(t2, t3));
        perf_.npu_us.fetch_add(us(t3, t4));
        perf_.invalidate_us.fetch_add(us(t4, t5));
        perf_.decode_us.fetch_add(us(t5, t6));
        perf_.total_us.fetch_add(us(t0, t6));
        perf_.frames.fetch_add(1);
        if (debug_frame_count_ % 100 == 0) {
            reportPerf();
        }
    }

    // 抓取第一个真正通过当前后处理的目标，保证图片、输入、输出与有效检测严格对应。
    if (!capture_done_ && !armors.empty() && std::getenv("RP_CAPTURE_ONCE") != nullptr) {
        std::string tag;
        if (const char *value = std::getenv("RP_CAPTURE_TAG")) {
            tag = value;
        }
        for (char &c : tag) {
            if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_' && c != '-') {
                c = '_';
            }
        }
        if (tag.size() > 32) {
            tag.resize(32);
        }
        const auto directory = std::filesystem::absolute(
                "../debug_capture" + (tag.empty() ? "" : "_" + tag));
        std::filesystem::create_directories(directory);
        if (!cv::imwrite((directory / "camera_bgr.jpg").string(), src) ||
            !cv::imwrite((directory / "model_input.jpg").string(), resized.resized_image)) {
            throw std::runtime_error("Cannot save debug camera images");
        }
        writeRaw(directory / "model_input_rgb.bin", input_rgb_.data, input_bytes_);
        writeRaw(directory / "color_output.bin", colors, io_.pOutputs[color_index_].nSize);
        writeRaw(directory / "class_output.bin", classes, io_.pOutputs[class_index_].nSize);
        writeRaw(directory / "points_output.bin", points, io_.pOutputs[points_index_].nSize);
        capture_done_ = true;
        std::cout << "[AX_DEBUG] capture saved to " << directory
                  << " at inference_frame=" << debug_frame_count_ << std::endl;
    }
    if (std::getenv("RP_DEBUG_SCORE") != nullptr && debug_frame_count_ % 60 == 0) {
        std::size_t best_index = 0;
        int best_class = -1;
        float best_score = -1.0F;
        for (std::size_t i = 0; i < candidate_count_; ++i) {
            for (int c = 0; c < 9; ++c) {
                const float score = classes[c * candidate_count_ + i];
                if (std::isfinite(score) && score > best_score) {
                    best_score = score;
                    best_class = c;
                    best_index = i;
                }
            }
        }
        int best_model_color = 0;
        for (int c = 1; c < 4; ++c) {
            if (colors[c * candidate_count_ + best_index] >
                colors[best_model_color * candidate_count_ + best_index]) {
                best_model_color = c;
            }
        }
        cv::Vec<cv::Point2d, 4> best_landmarks;
        for (int point = 0; point < 4; ++point) {
            best_landmarks[point] = cv::Point2d(
                    points[(2 * point) * candidate_count_ + best_index],
                    points[(2 * point + 1) * candidate_count_ + best_index]);
        }
        const int mapped_model_color = publicColorFromAxModel(best_model_color);
        int pixel_color = params_.pixel_color_filter ? 2 : -1;
        if (params_.pixel_color_filter && best_score > 0) {
            pixel_color = classifyArmorPixelColor(resized.resized_image, best_landmarks);
        }
        const int best_color = params_.pixel_color_filter ? pixel_color : mapped_model_color;
        std::cout << "[AX_DEBUG] best_index=" << best_index << " class=" << best_class
                  << " score=" << best_score << " model_color=" << best_model_color
                  << " model_mapped_color=" << mapped_model_color << " pixel_color=" << pixel_color
                  << " public_color=" << best_color << " color_probs_blue_red_white_purple=["
                  << colors[best_index] << ',' << colors[candidate_count_ + best_index] << ','
                  << colors[2 * candidate_count_ + best_index] << ','
                  << colors[3 * candidate_count_ + best_index] << "] points=[";
        for (int k = 0; k < 8; ++k) {
            std::cout << points[k * candidate_count_ + best_index] << (k == 7 ? "" : ",");
        }
        std::cout << "] my_color=" << my_color << " kept=" << armors.size()
                  << " kept_colors=[";
        for (std::size_t k = 0; k < armors.size(); ++k) {
            std::cout << armors[k].color << (k + 1 == armors.size() ? "" : ",");
        }
        std::cout << "]" << std::endl;
    }
    return armors;
}

std::vector<armor_infer::Armor> AxEngineInfer::inferAsync(const cv::Mat &src, int my_color) {
    const bool perf_enabled = std::getenv("RP_PERF") != nullptr;
    const auto t0 = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point t_resize, t_cvt;

    // 双缓冲调度：等空闲 slot → 本帧预处理写入 → 提交 worker → 返回上一帧结果。
    // 背压与 slot 归还（fill 抛异常时）由 AsyncTwoSlot 保证。
    auto result = pipeline_->submit([&](InferSlot &slot) {
        cv::Mat bgr = src;
        auto resized = armor_infer::letterBoxReuse(
                bgr, cv::Size2d(params_.width, params_.height), resize_tmp_, letter_canvas_,
                params_.interp);
        if (resized.resized_image.empty()) {
            throw std::invalid_argument("AX_ENGINE letterbox produced an empty image");
        }
        t_resize = std::chrono::steady_clock::now();
        cv::cvtColor(resized.resized_image, input_rgb_, cv::COLOR_BGR2RGB);
        if (!input_rgb_.isContinuous() ||
            input_rgb_.total() * input_rgb_.elemSize() != input_bytes_) {
            throw std::runtime_error("AX_ENGINE RGB input is not continuous 640x480x3 U8");
        }
        t_cvt = std::chrono::steady_clock::now();
        std::memcpy(slot.io.pInputs[input_index_].pVirAddr, input_rgb_.data, input_bytes_);
        // worker 解码/像素判色需要与本帧输入对应的 BGR 图；深拷贝防止下一帧覆盖 resize_tmp_。
        resized.resized_image.copyTo(slot.letterbox_bgr);
        slot.my_color = my_color;
    });
    const auto t_memcpy = std::chrono::steady_clock::now();
    // 首帧（无历史结果）返回空，由 ArmorDetect 的 startup_ 逻辑跳过。
    std::vector<armor_infer::Armor> armors =
            result.has_value() ? std::move(result.value()) : std::vector<armor_infer::Armor>{};

    ++debug_frame_count_;
    if (perf_enabled) {
        const auto us = [](const auto &a, const auto &b) {
            return static_cast<std::uint64_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(b - a).count());
        };
        perf_.resize_us.fetch_add(us(t0, t_resize));
        perf_.cvt_us.fetch_add(us(t_resize, t_cvt));
        perf_.memcpy_us.fetch_add(us(t_cvt, t_memcpy));
        perf_.total_us.fetch_add(us(t0, std::chrono::steady_clock::now()));
        perf_.frames.fetch_add(1);
        if (debug_frame_count_ % 100 == 0) {
            reportPerf();
        }
    }
    return armors;
}

std::vector<armor_infer::Armor> AxEngineInfer::runSlot(InferSlot &slot) {
    const bool perf_enabled = std::getenv("RP_PERF") != nullptr;
    std::vector<armor_infer::Armor> armors;
    try {
        const auto t0 = std::chrono::steady_clock::now();
        checkAx(AX_ENGINE_RunSync(handle_, &slot.io), "AX_ENGINE_RunSync");
        const auto t1 = std::chrono::steady_clock::now();
        for (AX_U32 index : {color_index_, class_index_, points_index_}) {
            auto &buffer = slot.io.pOutputs[index];
            checkAx(AX_SYS_MinvalidateCache(buffer.phyAddr, buffer.pVirAddr, buffer.nSize),
                    "AX_SYS_MinvalidateCache(output)");
        }
        const auto t2 = std::chrono::steady_clock::now();
        const auto *colors =
                static_cast<const float *>(slot.io.pOutputs[color_index_].pVirAddr);
        const auto *classes =
                static_cast<const float *>(slot.io.pOutputs[class_index_].pVirAddr);
        const auto *points =
                static_cast<const float *>(slot.io.pOutputs[points_index_].pVirAddr);
        armors = decodeAxEngineOutput(colors, classes, points, candidate_count_,
                                      slot.my_color, params_, last_points_,
                                      &slot.letterbox_bgr);
        const auto t3 = std::chrono::steady_clock::now();
        if (perf_enabled) {
            const auto us = [](const auto &a, const auto &b) {
                return static_cast<std::uint64_t>(
                        std::chrono::duration_cast<std::chrono::microseconds>(b - a).count());
            };
            perf_.npu_us.fetch_add(us(t0, t1));
            perf_.invalidate_us.fetch_add(us(t1, t2));
            perf_.decode_us.fetch_add(us(t2, t3));
        }
    } catch (const std::exception &error) {
        std::cerr << "[AX_ENGINE] async worker error: " << error.what() << std::endl;
    } catch (...) {
        std::cerr << "[AX_ENGINE] async worker unknown error" << std::endl;
    }
    return armors;
}

void AxEngineInfer::reportPerf() {
    const unsigned long frames = perf_.frames.load();
    if (frames == 0) {
        return;
    }
    const auto avg = [frames](const std::atomic<std::uint64_t> &sum) {
        return static_cast<double>(sum.load()) / static_cast<double>(frames);
    };
    std::cout << "[AX_PERF]" << (async_ ? "[async]" : "")
              << " frames=" << frames
              << " avg_us[total=" << std::fixed << std::setprecision(1) << avg(perf_.total_us)
              << " letterbox=" << avg(perf_.resize_us)
              << " cvt=" << avg(perf_.cvt_us)
              << " h2d_memcpy=" << avg(perf_.memcpy_us)
              << " npu=" << avg(perf_.npu_us)
              << " invalidate=" << avg(perf_.invalidate_us)
              << " decode=" << avg(perf_.decode_us)
              << "] avg_fps=" << 1e6 / avg(perf_.total_us) << std::endl;
    perf_.reset();
}

void AxEngineInfer::release() noexcept {
    if (async_) {
        // 先停 worker（join），再释放 slot 的 CMM 缓冲。
        if (pipeline_) {
            pipeline_->stop();
        }
        for (auto &slot : slots_) {
            releaseIo(slot.io);
        }
        slots_.clear();
        pipeline_.reset();
    } else {
        releaseIo(io_);
    }

    if (handle_ != nullptr) {
        AX_ENGINE_DestroyHandle(handle_);
        handle_ = nullptr;
    }
    io_info_ = nullptr;
    if (engine_initialized_) {
        AX_ENGINE_Deinit();
        engine_initialized_ = false;
    }
    if (sys_initialized_) {
        AX_SYS_Deinit();
        sys_initialized_ = false;
    }
}
