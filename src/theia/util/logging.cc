// Copyright (C) 2026 The Regents of the University of California (Regents).
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
//
//     * Neither the name of The Regents or University of California nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "theia/util/logging.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <ctime>
#include <mutex>
#include <string>

#ifdef __ANDROID__
#include <android/log.h>
#endif

namespace theia {
namespace {

bool ParseEnvInt(const char* name, int* out_value) {
#if defined(_MSC_VER)
  char* raw = nullptr;
  size_t len = 0;
  if (_dupenv_s(&raw, &len, name) != 0 || raw == nullptr) {
    return false;
  }
  const std::string value(raw);
  std::free(raw);
#else
  const char* raw = std::getenv(name);
  if (raw == nullptr || raw[0] == '\0') {
    return false;
  }
  const std::string value(raw);
#endif
  if (value.empty()) {
    return false;
  }
  char* end = nullptr;
  const long parsed = std::strtol(value.c_str(), &end, 10);
  if (end == value.c_str() || *end != '\0') {
    return false;
  }
  *out_value = static_cast<int>(parsed);
  return true;
}

int ReadEnvIntWithFallback(const char* primary,
                           const char* fallback,
                           int default_value) {
  int val = default_value;
  if (ParseEnvInt(primary, &val)) {
    return val;
  }
  if (ParseEnvInt(fallback, &val)) {
    return val;
  }
  return default_value;
}

const char* BaseName(const char* path) {
  if (path == nullptr) {
    return "";
  }
  const char* last_slash = std::strrchr(path, '/');
  const char* last_backslash = std::strrchr(path, '\\');
  const char* sep = last_slash;
  if (last_backslash != nullptr &&
      (sep == nullptr || last_backslash > sep)) {
    sep = last_backslash;
  }
  return sep != nullptr ? sep + 1 : path;
}

char SeverityChar(LogSeverity severity) {
  switch (severity) {
    case LogSeverity::INFO:
      return 'I';
    case LogSeverity::WARNING:
      return 'W';
    case LogSeverity::ERROR:
      return 'E';
    case LogSeverity::FATAL:
      return 'F';
  }
  return 'I';
}

struct LogState {
  std::atomic<int> vlog_level;
  std::atomic<int> min_log_level;
  std::atomic<LogSink> custom_sink{nullptr};
  std::mutex stderr_mutex;

  LogState() {
    const int initial_vlog =
        ReadEnvIntWithFallback("THEIA_VLOG", "GLOG_v", 0);
    const int raw_min_level =
        ReadEnvIntWithFallback("THEIA_MINLOGLEVEL", "GLOG_minloglevel", 0);
    const int clamped_min_level =
        (std::max)(static_cast<int>(LogSeverity::INFO),
                   (std::min)(static_cast<int>(LogSeverity::FATAL),
                              raw_min_level));
    vlog_level.store(initial_vlog, std::memory_order_relaxed);
    min_log_level.store(clamped_min_level, std::memory_order_relaxed);
  }
};

LogState& GetLogState() {
  static LogState state;
  return state;
}

void DefaultLogSink(LogSeverity severity,
                    const char* file,
                    int line,
                    const char* message) {
  const char* base = BaseName(file);
  const char* safe_msg = message != nullptr ? message : "";

#ifdef __ANDROID__
  int prio = ANDROID_LOG_INFO;
  switch (severity) {
    case LogSeverity::INFO:
      prio = ANDROID_LOG_INFO;
      break;
    case LogSeverity::WARNING:
      prio = ANDROID_LOG_WARN;
      break;
    case LogSeverity::ERROR:
      prio = ANDROID_LOG_ERROR;
      break;
    case LogSeverity::FATAL:
      prio = ANDROID_LOG_FATAL;
      break;
  }
  __android_log_print(prio, "Theia", "%s:%d] %s", base, line, safe_msg);
#else
  const auto now = std::chrono::system_clock::now();
  const auto us_since_epoch =
      std::chrono::duration_cast<std::chrono::microseconds>(
          now.time_since_epoch())
          .count();
  std::time_t secs = static_cast<std::time_t>(us_since_epoch / 1000000);
  int usec = static_cast<int>(us_since_epoch % 1000000);
  if (usec < 0) {
    usec += 1000000;
    --secs;
  }

  std::tm tm_buf{};
#if defined(_WIN32)
  localtime_s(&tm_buf, &secs);
#else
  localtime_r(&secs, &tm_buf);
#endif

  char prefix[256];
  const int prefix_len = std::snprintf(
      prefix,
      sizeof(prefix),
      "%c%02d%02d %02d:%02d:%02d.%06d %s:%d] ",
      SeverityChar(severity),
      tm_buf.tm_mon + 1,
      tm_buf.tm_mday,
      tm_buf.tm_hour,
      tm_buf.tm_min,
      tm_buf.tm_sec,
      usec,
      base,
      line);

  const size_t msg_len = std::strlen(safe_msg);
  const bool needs_newline = (msg_len == 0 || safe_msg[msg_len - 1] != '\n');

  std::string line_buf;
  line_buf.reserve(static_cast<size_t>(prefix_len > 0 ? prefix_len : 0) +
                   msg_len + (needs_newline ? 1 : 0));
  if (prefix_len > 0) {
    line_buf.append(
        prefix,
        (std::min)(static_cast<size_t>(prefix_len), sizeof(prefix) - 1));
  }
  line_buf.append(safe_msg, msg_len);
  if (needs_newline) {
    line_buf.push_back('\n');
  }

  std::lock_guard<std::mutex> lock(GetLogState().stderr_mutex);
  std::fwrite(line_buf.data(), 1, line_buf.size(), stderr);
  std::fflush(stderr);
#endif
}

}  // namespace

void SetVlogLevel(int level) {
  GetLogState().vlog_level.store(level, std::memory_order_relaxed);
}

int GetVlogLevel() {
  return GetLogState().vlog_level.load(std::memory_order_relaxed);
}

void SetMinLogLevel(LogSeverity level) {
  GetLogState().min_log_level.store(static_cast<int>(level),
                                    std::memory_order_relaxed);
}

LogSeverity GetMinLogLevel() {
  return static_cast<LogSeverity>(
      GetLogState().min_log_level.load(std::memory_order_relaxed));
}

void SetLogSink(LogSink sink) {
  GetLogState().custom_sink.store(sink, std::memory_order_release);
}

namespace logging {

LogMessage::LogMessage(const char* file, int line, LogSeverity severity)
    : file_(file), line_(line), severity_(severity) {}

LogMessage::~LogMessage() { Flush(); }

void LogMessage::Flush() {
  if (flushed_) {
    return;
  }
  flushed_ = true;
  const std::string text = stream_.str();
  const LogSink sink =
      GetLogState().custom_sink.load(std::memory_order_acquire);
  if (sink != nullptr) {
    sink(severity_, file_, line_, text.c_str());
  } else {
    DefaultLogSink(severity_, file_, line_, text.c_str());
  }
}

LogMessageFatal::LogMessageFatal(const char* file, int line)
    : LogMessage(file, line, LogSeverity::FATAL) {}

LogMessageFatal::LogMessageFatal(const char* file,
                                 int line,
                                 const char* prefix)
    : LogMessage(file, line, LogSeverity::FATAL) {
  if (prefix != nullptr) {
    stream_ << prefix;
  }
}

LogMessageFatal::LogMessageFatal(const char* file,
                                 int line,
                                 const std::string& prefix)
    : LogMessage(file, line, LogSeverity::FATAL) {
  stream_ << prefix;
}

LogMessageFatal::LogMessageFatal(const char* file,
                                 int line,
                                 std::string* check_result)
    : LogMessage(file, line, LogSeverity::FATAL) {
  if (check_result != nullptr) {
    stream_ << "Check failed: " << *check_result;
    delete check_result;
  }
}

LogMessageFatal::~LogMessageFatal() noexcept(false) {
  Flush();
#ifdef PYTHON_BUILD
  // Throwing while another exception unwinds the stack would terminate.
  if (std::uncaught_exceptions() == 0) {
    throw CheckFailedError(std::string(file_) + ":" + std::to_string(line_) +
                           ": " + stream_.str());
  }
#endif
  std::abort();
}

}  // namespace logging
}  // namespace theia
