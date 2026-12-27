#ifndef THEIA_UTIL_PARALLEL_FOR_H_
#define THEIA_UTIL_PARALLEL_FOR_H_

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>

#if !defined(_WIN32)
#include <pthread.h>
#endif

namespace theia {

namespace internal {

inline bool& InParallelForFlag() {
  thread_local bool in_parallel_for = false;
  return in_parallel_for;
}

class ScopedInParallelFor {
 public:
  ScopedInParallelFor() : prev_(InParallelForFlag()) {
    InParallelForFlag() = true;
  }
  ~ScopedInParallelFor() { InParallelForFlag() = prev_; }

 private:
  bool prev_;
};

// Lightweight persistent worker pool for ParallelFor.
// Workers are spawned lazily up to the largest requested thread count and shut
// down cleanly on program exit. Concurrent or nested ParallelFor calls never
// deadlock: nested calls detect InParallelForFlag() and run serially; if a
// second user thread calls ParallelFor while the pool is busy, try_lock fails
// and it falls back to serial execution on the calling thread.
class ParallelForPool {
 public:
  ParallelForPool() = default;
  ParallelForPool(const ParallelForPool&) = delete;
  ParallelForPool& operator=(const ParallelForPool&) = delete;

  ~ParallelForPool() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      shutdown_ = true;
    }
    cv_start_.notify_all();
    for (std::thread& worker : workers_) {
      if (worker.joinable()) {
        worker.join();
      }
    }
  }

  template <typename Task>
  bool TryRun(const size_t threads, Task& task) {
    std::unique_lock<std::mutex> run_lock(run_mutex_, std::try_to_lock);
    if (!run_lock.owns_lock()) {
      return false;
    }

    const size_t num_workers = threads - 1;
    auto trampoline = [](void* ctx) { (*static_cast<Task*>(ctx))(); };

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (workers_.size() < num_workers) {
        workers_.reserve(num_workers);
        const uint64_t initial_gen = generation_;
        for (size_t id = workers_.size(); id < num_workers; ++id) {
          workers_.emplace_back(&ParallelForPool::WorkerLoop, this, id,
                                initial_gen);
        }
      }
      task_fn_ = trampoline;
      task_ctx_ = &task;
      exception_ = nullptr;
      active_workers_ = num_workers;
      remaining_ = num_workers;
      ++generation_;
    }
    cv_start_.notify_all();

    std::exception_ptr caller_exception;
    {
      ScopedInParallelFor guard;
      try {
        task();
      } catch (...) {
        caller_exception = std::current_exception();
      }
    }

    std::exception_ptr worker_exception;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_done_.wait(lock, [this]() { return remaining_ == 0; });
      active_workers_ = 0;
      task_fn_ = nullptr;
      task_ctx_ = nullptr;
      worker_exception = exception_;
      exception_ = nullptr;
    }

    if (caller_exception) {
      std::rethrow_exception(caller_exception);
    }
    if (worker_exception) {
      std::rethrow_exception(worker_exception);
    }
    return true;
  }

 private:
  void WorkerLoop(const size_t worker_id, uint64_t my_gen) {
    while (true) {
      void (*fn)(void*) = nullptr;
      void* ctx = nullptr;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_start_.wait(lock, [this, worker_id, my_gen]() {
          return shutdown_ ||
                 (generation_ != my_gen && worker_id < active_workers_);
        });
        if (shutdown_) {
          return;
        }
        my_gen = generation_;
        fn = task_fn_;
        ctx = task_ctx_;
      }

      std::exception_ptr caught;
      {
        ScopedInParallelFor guard;
        try {
          fn(ctx);
        } catch (...) {
          caught = std::current_exception();
        }
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (caught && !exception_) {
          exception_ = caught;
        }
        if (--remaining_ == 0) {
          cv_done_.notify_one();
        }
      }
    }
  }

  std::mutex run_mutex_;
  std::mutex mutex_;
  std::condition_variable cv_start_;
  std::condition_variable cv_done_;
  std::vector<std::thread> workers_;

  void (*task_fn_)(void*) = nullptr;
  void* task_ctx_ = nullptr;
  std::exception_ptr exception_;
  uint64_t generation_ = 0;
  size_t active_workers_ = 0;
  size_t remaining_ = 0;
  bool shutdown_ = false;
};

// The process-wide pool. Constant-initialized, so the fork handler can reset it
// without taking any lock (including a static initialization guard).
inline std::atomic<ParallelForPool*>& ParallelForPoolSlot() {
  static std::atomic<ParallelForPool*> slot{nullptr};
  return slot;
}

#if !defined(_WIN32)
// A forked child has a copy of the pool but none of its worker threads, and the
// pool's mutexes may have been locked by threads that no longer exist. Drop the
// pool without destroying it (the destructor would join those threads); it is
// deliberately leaked and the child creates a new one on first use. A child
// forked from inside a ParallelFor task must exec or _exit rather than return
// from the task.
inline void ResetParallelForAfterFork() {
  ParallelForPoolSlot().store(nullptr, std::memory_order_relaxed);
  InParallelForFlag() = false;
}
#endif

// Registers the fork handler and shuts the pool down on program exit.
struct ParallelForPoolOwner {
  ParallelForPoolOwner() {
#if !defined(_WIN32)
    pthread_atfork(nullptr, nullptr, &ResetParallelForAfterFork);
#endif
  }
  ~ParallelForPoolOwner() { delete ParallelForPoolSlot().exchange(nullptr); }
};

inline ParallelForPool& GetParallelForPool() {
  static ParallelForPoolOwner owner;
  std::atomic<ParallelForPool*>& slot = ParallelForPoolSlot();
  ParallelForPool* pool = slot.load(std::memory_order_acquire);
  if (pool == nullptr) {
    ParallelForPool* fresh = new ParallelForPool;
    if (slot.compare_exchange_strong(pool, fresh, std::memory_order_acq_rel,
                                     std::memory_order_acquire)) {
      pool = fresh;
    } else {
      delete fresh;  // another thread won; it has no workers yet
    }
  }
  return *pool;
}

}  // namespace internal

// Runs fn(k) for every k in [0, n) on up to num_threads threads (the calling
// thread included). Each index is handled by exactly one thread, so results
// written per index do not depend on the thread count or scheduling.
//
// pyTheia is not built with OpenMP, so `#pragma omp parallel for` is a no-op;
// use this instead.
template <typename Fn>
void ParallelFor(const int num_threads, const size_t n, const Fn& fn) {
  const size_t threads =
      std::min(static_cast<size_t>(std::max(1, num_threads)), n);
  if (threads <= 1 || internal::InParallelForFlag()) {
    for (size_t k = 0; k < n; ++k) {
      fn(k);
    }
    return;
  }

  const size_t chunk_size = std::max<size_t>(1, n / (threads * 8));
  std::atomic<size_t> next(0);
  auto worker = [&]() {
    while (true) {
      const size_t begin = next.fetch_add(chunk_size, std::memory_order_relaxed);
      if (begin >= n) {
        break;
      }
      const size_t end = (n - begin < chunk_size) ? n : begin + chunk_size;
      for (size_t k = begin; k < end; ++k) {
        fn(k);
      }
    }
  };

  if (!internal::GetParallelForPool().TryRun(threads, worker)) {
    for (size_t k = 0; k < n; ++k) {
      fn(k);
    }
  }
}

}  // namespace theia

#endif  // THEIA_UTIL_PARALLEL_FOR_H_
