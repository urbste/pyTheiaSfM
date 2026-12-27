#include <atomic>
#include <chrono>
#include <cstddef>
#include <stdexcept>
#include <thread>
#include <vector>

#if !defined(_WIN32)
#include <sys/wait.h>
#include <unistd.h>
#endif

#include "gtest/gtest.h"
#include "theia/util/parallel_for.h"

namespace theia {
namespace {

// Runs one loop and checks that every index is visited once.
bool VisitsAllOnce(const int threads, const size_t n) {
  std::vector<int> visits(n, 0);
  ParallelFor(threads, n, [&](const size_t k) { ++visits[k]; });
  for (const int v : visits) {
    if (v != 1) return false;
  }
  return true;
}

}  // namespace

TEST(ParallelFor, ReuseWithChangingThreadCounts) {
  // Includes more threads than CPUs.
  const int threads[] = {1, 4, 2, 8, 3, 64, 6};
  for (int r = 0; r < 700; ++r) {
    ASSERT_TRUE(VisitsAllOnce(threads[r % 7], 1 + r % 97));
  }
}

TEST(ParallelFor, ReuseAfterPauses) {
  // Around and beyond the time for which workers spin.
  for (int r = 0; r < 200; ++r) {
    std::this_thread::sleep_for(std::chrono::microseconds(r % 5 * 30));
    ASSERT_TRUE(VisitsAllOnce(4, 16));
  }
}

TEST(ParallelFor, Nested) {
  std::atomic<int> count(0);
  for (int r = 0; r < 50; ++r) {
    ParallelFor(4, 8, [&](size_t) {
      ParallelFor(4, 8, [&](size_t) { ++count; });
    });
  }
  EXPECT_EQ(count.load(), 50 * 64);
}

TEST(ParallelFor, ConcurrentCallers) {
  std::atomic<int> failures(0);
  std::vector<std::thread> callers;
  for (int c = 0; c < 4; ++c) {
    callers.emplace_back([&failures, c]() {
      for (int r = 0; r < 500; ++r) {
        if (!VisitsAllOnce(2 + c, 50)) ++failures;
      }
    });
  }
  for (std::thread& caller : callers) caller.join();
  EXPECT_EQ(failures.load(), 0);
}

TEST(ParallelFor, Exceptions) {
  const std::thread::id caller = std::this_thread::get_id();
  for (const bool from_caller : {false, true}) {
    for (int r = 0; r < 100; ++r) {
      // One index per thread, so that both the caller and a worker run one.
      std::atomic<int> started(0);
      const auto fn = [&](size_t) {
        ++started;
        while (started.load() < 2) std::this_thread::yield();
        if ((std::this_thread::get_id() == caller) == from_caller) {
          throw std::runtime_error("task");
        }
      };
      ASSERT_THROW(ParallelFor(2, 2, fn), std::runtime_error);
      ASSERT_TRUE(VisitsAllOnce(2, 10));
    }
  }
}

#if !defined(_WIN32)
TEST(ParallelFor, Fork) {
  for (int r = 0; r < 20; ++r) {
    // Fork while the workers are idle, some of them perhaps still spinning.
    ASSERT_TRUE(VisitsAllOnce(4, 16));
    const pid_t pid = fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
      alarm(20);
      _exit(VisitsAllOnce(4, 100) && VisitsAllOnce(3, 100) ? 0 : 1);
    }
    int status = 0;
    ASSERT_EQ(waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFEXITED(status));
    ASSERT_EQ(WEXITSTATUS(status), 0);
    ASSERT_TRUE(VisitsAllOnce(4, 16));
  }
}
#endif

}  // namespace theia
