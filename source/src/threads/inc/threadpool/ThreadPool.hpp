#ifndef THREAD_POOL_HPP_
#define THREAD_POOL_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <mutex>
#include <pthread.h>
#include <queue>
#include <sched.h>
#include <thread>
#include <vector>

class ThreadPool {
public:
    ThreadPool() = default;
    ~ThreadPool();

    template<typename T>
    void addTask(T &&t);

    void run();
    void stop();

private:
    void launch_worker_once();
    std::vector<std::thread> workers_;
    std::queue<std::function<void()>> tasks_;
    std::condition_variable condition_;
    std::mutex queue_mutex_;
    std::atomic_bool stop_ = false;
};

inline void ThreadPool::launch_worker_once() {
    const size_t worker_index = this->workers_.size();
    this->workers_.emplace_back(
            [this, worker_index] {
                // 可选绑核（RP_PIN_CPU=1）：按创建顺序固定到独立核心。
                // 任务添加顺序为 receive(0)/process(1)/track(2)/send(3)/capture(4)，
                // 避免 A55 上生产-消费线程在簇间迁移带来的缓存与调度抖动。
                if (std::getenv("RP_PIN_CPU") != nullptr) {
                    const unsigned int cores =
                            static_cast<unsigned int>(std::thread::hardware_concurrency());
                    cpu_set_t set;
                    CPU_ZERO(&set);
                    if (cores > 0) {
                        CPU_SET(worker_index % cores, &set);
                    }
                    // 失败（权限不足、核心被隔离）不影响运行，静默回退。
                    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
                }
                for (;;) {
                    std::function<void()> task;
                    {
                        std::unique_lock<std::mutex> lock(this->queue_mutex_);
                        this->condition_.wait(lock, [this] { return this->stop_ || !this->tasks_.empty(); });
                        if (this->stop_ && this->tasks_.empty()) {
                            return;// 如果停止标志为 true 且任务队列为空，退出线程
                        }
                        task = std::move(this->tasks_.front());
                        this->tasks_.pop();
                    }
                    task();
                }
            });
}

inline void ThreadPool::run() {
    for (size_t i = 0; i < std::thread::hardware_concurrency(); ++i) {
        launch_worker_once();
    }
}

inline void ThreadPool::stop() {
    {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        stop_ = true;
    }
    condition_.notify_all();
    for (std::thread &worker: workers_) {
        if (worker.joinable()) {
            worker.join();
        }
    }
}

inline ThreadPool::~ThreadPool() {
    stop();
}

template<typename T>
void ThreadPool::addTask(T &&t) {
    std::unique_lock<std::mutex> lock(queue_mutex_);

    if (this->stop_) {
        throw std::runtime_error("thread pool already stopped");
    }

    this->tasks_.emplace(std::forward<T>(t));
    this->condition_.notify_one();
}

#endif// THREAD_POOL_HPP_