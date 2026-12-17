// A small persistent thread pool: run(n, f) calls f(0..n-1) on all cores and returns
// when all are done. Tasks are handed out one by one, so slow (little) cores just take fewer.
#pragma once
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace m3d {

class Pool {
public:
    static Pool &get() {
        static Pool pool(size());
        return pool;
    }

    int threads() const { return int(workers_.size()) + 1; }

    void run(int n, const std::function<void(int)> &f) {
        if (n <= 0) return;
        if (n == 1 || workers_.empty()) {
            for (int i = 0; i < n; i++) f(i);
            return;
        }
        std::unique_lock<std::mutex> lk(m_);
        job_ = &f;
        n_ = n;
        next_ = 0;
        active_ = int(workers_.size());
        gen_++;
        lk.unlock();
        cv_.notify_all();
        work();
        lk.lock();
        done_.wait(lk, [&] { return active_ == 0; });
        job_ = nullptr;
    }

    ~Pool() {
        {
            std::lock_guard<std::mutex> g(m_);
            stop_ = true;
        }
        cv_.notify_all();
        for (auto &t : workers_) t.join();
    }

private:
    static int size() {
        // 4 is fastest on the A56 (4 big + 4 little cores) and close to it on the PC.
        const char *e = getenv("M3D_THREADS");   // for benchmarking
        int n = e ? atoi(e) : std::min(4, int(std::thread::hardware_concurrency()));
        return std::max(1, std::min(8, n));
    }

    explicit Pool(int n) {
        for (int i = 1; i < n; i++) workers_.emplace_back([this] { loop(); });
    }

    void work() {
        for (int i; (i = next_.fetch_add(1)) < n_;) (*job_)(i);
    }

    void loop() {
        unsigned seen = 0;
        while (true) {
            std::unique_lock<std::mutex> lk(m_);
            cv_.wait(lk, [&] { return stop_ || gen_ != seen; });
            if (stop_) return;
            seen = gen_;
            lk.unlock();
            work();
            lk.lock();
            if (--active_ == 0) done_.notify_one();
        }
    }

    std::vector<std::thread> workers_;
    std::mutex m_;
    std::condition_variable cv_, done_;
    const std::function<void(int)> *job_ = nullptr;
    std::atomic<int> next_{0};
    int n_ = 0, active_ = 0;
    unsigned gen_ = 0;
    bool stop_ = false;
};

}  // namespace m3d
