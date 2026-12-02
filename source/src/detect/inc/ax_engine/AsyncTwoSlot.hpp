#ifndef AX_ASYNC_TWO_SLOT_HPP_
#define AX_ASYNC_TWO_SLOT_HPP_

// 双缓冲异步流水调度器（头文件库，无 AX 依赖，可在主机上单元测试）。
//
// 语义：
//   - submit(fill)：阻塞获取一个空闲 slot → 调用 fill(slot) 填充输入 → 提交给 worker
//     → 返回"上一个提交帧"的结果（首帧返回 std::nullopt，因为尚无历史结果）。
//   - worker 线程对每个提交的 slot 依次调用 run(slot) 得到 Result，push 进结果队列。
//   - 双 slot 天然背压：两个 slot 都在飞时 submit 阻塞，流水线退化为 worker 速率。
//   - fill 抛异常时 slot 自动归还，避免后续 submit 永久阻塞。
//
// 与 ArmorDetect 的配合：submit 返回上一帧结果 → 调用方需用 last_message_ 配对
// （首帧 nullopt 时只记录帧、跳过输出），延迟 +1 帧。

#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <optional>
#include <queue>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

template <typename Slot, typename Result>
class AsyncTwoSlot {
public:
    // slots 由外部持有（调用方负责其生命周期，且必须长于本对象；
    // 释放 slot 前必须先 stop()）。count 通常为 2。
    AsyncTwoSlot(Slot *slots, std::size_t count) : slots_(slots), count_(count) {
        for (std::size_t i = 0; i < count_; ++i) {
            free_.push(i);
        }
    }

    AsyncTwoSlot(const AsyncTwoSlot &) = delete;
    AsyncTwoSlot &operator=(const AsyncTwoSlot &) = delete;

    ~AsyncTwoSlot() {
        stop();
    }

    // 启动 worker 线程：run(slot) 在 worker 线程串行执行，返回该帧的 Result。
    // 只能在 submit 之前调用一次。
    void start(std::function<Result(Slot &)> run) {
        worker_ = std::thread([this, run = std::move(run)] { loop(run); });
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    // 填充并提交一帧，返回上一帧结果；首帧返回 std::nullopt。
    template <typename FillFn>
    std::optional<Result> submit(FillFn &&fill) {
        std::size_t slot_index = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this] { return stopping_ || !free_.empty(); });
            if (stopping_ || free_.empty()) {
                throw std::runtime_error("AsyncTwoSlot pipeline stopped");
            }
            slot_index = free_.front();
            free_.pop();
        }
        try {
            fill(slots_[slot_index]);
        } catch (...) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                free_.push(slot_index);
            }
            cv_.notify_one();
            throw;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pending_.push(slot_index);
        }
        cv_.notify_one();

        std::optional<Result> result;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (!submitted_any_) {
                submitted_any_ = true;
            } else {
                cv_.wait(lock, [this] { return stopping_ || !done_.empty(); });
                if (stopping_) {
                    return std::nullopt;
                }
                DoneItem item = std::move(done_.front());
                done_.pop();
                free_.push(item.slot);
                result = std::move(item.result);
                cv_.notify_one();
            }
        }
        return result;
    }

private:
    struct DoneItem {
        std::size_t slot = 0;
        Result result;
    };

    void loop(const std::function<Result(Slot &)> &run) {
        for (;;) {
            std::size_t slot_index = 0;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return stopping_ || !pending_.empty(); });
                if (stopping_ && pending_.empty()) {
                    return;
                }
                slot_index = pending_.front();
                pending_.pop();
            }
            Result result{};
            try {
                result = run(slots_[slot_index]);
            } catch (...) {
                // 单帧失败不拖垮流水线：投递空结果，让 submit 侧继续运行。
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                done_.push(DoneItem{slot_index, std::move(result)});
            }
            cv_.notify_one();
        }
    }

    Slot *slots_ = nullptr;
    std::size_t count_ = 0;
    std::queue<std::size_t> free_;
    std::queue<std::size_t> pending_;
    std::queue<DoneItem> done_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::thread worker_;
    bool stopping_ = false;
    bool submitted_any_ = false;
};

#endif // AX_ASYNC_TWO_SLOT_HPP_
