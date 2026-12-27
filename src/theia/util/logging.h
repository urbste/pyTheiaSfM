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

#ifndef THEIA_UTIL_LOGGING_H_
#define THEIA_UTIL_LOGGING_H_

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#if defined(__GNUC__) || defined(__clang__)
#define THEIA_PREDICT_BRANCH_TAKEN(x) (__builtin_expect(static_cast<bool>(x), 1))
#define THEIA_PREDICT_BRANCH_NOT_TAKEN(x) \
  (__builtin_expect(static_cast<bool>(x), 0))
#else
#define THEIA_PREDICT_BRANCH_TAKEN(x) (static_cast<bool>(x))
#define THEIA_PREDICT_BRANCH_NOT_TAKEN(x) (static_cast<bool>(x))
#endif

// Protect LogSeverity::ERROR against <windows.h> defining `#define ERROR 0`.
#ifdef ERROR
#pragma push_macro("ERROR")
#undef ERROR
#define THEIA_LOGGING_RESTORE_ERROR_MACRO_ 1
#endif

namespace theia {

enum class LogSeverity : int {
  INFO = 0,
  WARNING = 1,
  ERROR = 2,
  FATAL = 3,
};

// Thrown by a failed CHECK or LOG(FATAL) in the Python build, so that the
// interpreter survives; nanobind translates it to RuntimeError. Plain C++
// builds abort instead.
class CheckFailedError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Runtime configuration (initialized once from THEIA_VLOG / GLOG_v and
// THEIA_MINLOGLEVEL / GLOG_minloglevel environment variables).
void SetVlogLevel(int level);
int GetVlogLevel();

void SetMinLogLevel(LogSeverity level);
LogSeverity GetMinLogLevel();

using LogSink = void (*)(LogSeverity severity,
                         const char* file,
                         int line,
                         const char* message);

// Installs a custom log sink. Passing nullptr restores the default stderr sink.
void SetLogSink(LogSink sink);

namespace logging {

inline constexpr LogSeverity kSeverity_INFO = LogSeverity::INFO;
inline constexpr LogSeverity kSeverity_WARNING = LogSeverity::WARNING;
inline constexpr LogSeverity kSeverity_ERROR = LogSeverity::ERROR;
inline constexpr LogSeverity kSeverity_FATAL = LogSeverity::FATAL;
// Fallback if <windows.h> pre-expanded ERROR to 0 through a wrapper macro.
inline constexpr LogSeverity kSeverity_0 = LogSeverity::ERROR;

inline bool IsSeverityEnabled(LogSeverity severity) {
  return static_cast<int>(severity) >= static_cast<int>(GetMinLogLevel());
}

class LogMessage {
 public:
  LogMessage(const char* file, int line, LogSeverity severity);
  ~LogMessage();

  LogMessage(const LogMessage&) = delete;
  LogMessage& operator=(const LogMessage&) = delete;

  std::ostringstream& stream() { return stream_; }

 protected:
  void Flush();

  const char* file_;
  int line_;
  LogSeverity severity_;
  std::ostringstream stream_;
  bool flushed_ = false;
};

class LogMessageFatal : public LogMessage {
 public:
  LogMessageFatal(const char* file, int line);
  LogMessageFatal(const char* file, int line, const char* prefix);
  LogMessageFatal(const char* file, int line, const std::string& prefix);
  LogMessageFatal(const char* file, int line, std::string* check_result);
  [[noreturn]] ~LogMessageFatal() noexcept(false);
};

// Swallows stream expressions inside no-op DLOG/DCHECK macros in NDEBUG builds.
class NullStream {
 public:
  template <typename T>
  NullStream& operator<<(const T&) {
    return *this;
  }
  NullStream& operator<<(std::ostream& (*)(std::ostream&)) { return *this; }
  NullStream& operator<<(std::ios_base& (*)(std::ios_base&)) { return *this; }
};

// Converts an ostream/NullStream expression to void with lower precedence than
// operator<<, allowing macros to be used cleanly inside unbraced if/else.
class LogMessageVoidify {
 public:
  void operator&(std::ostream&) const {}
  void operator&(const NullStream&) const {}
};

// Avoids ODR-use of static const integral data members without out-of-line
// definitions while preserving references for non-primitive types.
template <typename T>
inline const T& GetReferenceableValue(const T& t) {
  return t;
}
inline char GetReferenceableValue(char t) { return t; }
inline unsigned char GetReferenceableValue(unsigned char t) { return t; }
inline signed char GetReferenceableValue(signed char t) { return t; }
inline short GetReferenceableValue(short t) { return t; }
inline unsigned short GetReferenceableValue(unsigned short t) { return t; }
inline int GetReferenceableValue(int t) { return t; }
inline unsigned int GetReferenceableValue(unsigned int t) { return t; }
inline long GetReferenceableValue(long t) { return t; }
inline unsigned long GetReferenceableValue(unsigned long t) { return t; }
inline long long GetReferenceableValue(long long t) { return t; }
inline unsigned long long GetReferenceableValue(unsigned long long t) {
  return t;
}
inline bool GetReferenceableValue(bool t) { return t; }
inline float GetReferenceableValue(float t) { return t; }
inline double GetReferenceableValue(double t) { return t; }
inline std::nullptr_t GetReferenceableValue(std::nullptr_t t) { return t; }

// SFINAE streamability trait for formatting CHECK_OP failure values cleanly.
template <typename T, typename = void>
struct IsStreamable : std::false_type {};

template <typename T>
struct IsStreamable<T,
                    std::void_t<decltype(std::declval<std::ostream&>()
                                         << std::declval<const T&>())>>
    : std::true_type {};

template <typename T>
inline void FormatCheckValue(std::ostream& os, const T& val) {
  using Decayed = std::decay_t<T>;
  if constexpr (std::is_same_v<Decayed, std::nullptr_t>) {
    os << "nullptr";
  } else if constexpr (std::is_same_v<Decayed, const char*> ||
                       std::is_same_v<Decayed, char*>) {
    if (val == nullptr) {
      os << "(null)";
    } else {
      os << val;
    }
  } else if constexpr (IsStreamable<T>::value) {
    os << val;
  } else if constexpr (std::is_enum_v<Decayed>) {
    using Underlying = std::underlying_type_t<Decayed>;
    if constexpr (std::is_signed_v<Underlying>) {
      os << static_cast<long long>(val);
    } else {
      os << static_cast<unsigned long long>(val);
    }
  } else {
    os << "<unprintable>";
  }
}

template <typename T1, typename T2>
std::string* MakeCheckOpString(const T1& v1,
                               const T2& v2,
                               const char* exprtext) {
  std::ostringstream oss;
  oss << exprtext << " (";
  FormatCheckValue(oss, v1);
  oss << " vs. ";
  FormatCheckValue(oss, v2);
  oss << ") ";
  return new std::string(oss.str());
}

// Mixed signed/unsigned integral detection (avoids -Wsign-compare and gives
// mathematically exact comparisons like C++20 std::cmp_*).
template <typename T>
inline constexpr bool kIsNonBoolIntegral =
    std::is_integral_v<T> && !std::is_same_v<T, bool>;

template <typename T1, typename T2>
inline constexpr bool kIsMixedSignIntegral =
    kIsNonBoolIntegral<T1> && kIsNonBoolIntegral<T2> &&
    (std::is_signed_v<T1> != std::is_signed_v<T2>);

template <typename T1, typename T2>
inline bool SafeCompare_EQ(const T1& a, const T2& b) {
  if constexpr (kIsMixedSignIntegral<T1, T2>) {
    if constexpr (std::is_signed_v<T1>) {
      return a < 0 ? false : static_cast<std::make_unsigned_t<T1>>(a) == b;
    } else {
      return b < 0 ? false : a == static_cast<std::make_unsigned_t<T2>>(b);
    }
  } else {
    return a == b;
  }
}

template <typename T1, typename T2>
inline bool SafeCompare_NE(const T1& a, const T2& b) {
  return !SafeCompare_EQ(a, b);
}

template <typename T1, typename T2>
inline bool SafeCompare_LT(const T1& a, const T2& b) {
  if constexpr (kIsMixedSignIntegral<T1, T2>) {
    if constexpr (std::is_signed_v<T1>) {
      return a < 0 ? true : static_cast<std::make_unsigned_t<T1>>(a) < b;
    } else {
      return b < 0 ? false : a < static_cast<std::make_unsigned_t<T2>>(b);
    }
  } else {
    return a < b;
  }
}

template <typename T1, typename T2>
inline bool SafeCompare_LE(const T1& a, const T2& b) {
  if constexpr (kIsMixedSignIntegral<T1, T2>) {
    if constexpr (std::is_signed_v<T1>) {
      return a < 0 ? true : static_cast<std::make_unsigned_t<T1>>(a) <= b;
    } else {
      return b < 0 ? false : a <= static_cast<std::make_unsigned_t<T2>>(b);
    }
  } else {
    return a <= b;
  }
}

template <typename T1, typename T2>
inline bool SafeCompare_GT(const T1& a, const T2& b) {
  if constexpr (kIsMixedSignIntegral<T1, T2>) {
    if constexpr (std::is_signed_v<T1>) {
      return a < 0 ? false : static_cast<std::make_unsigned_t<T1>>(a) > b;
    } else {
      return b < 0 ? true : a > static_cast<std::make_unsigned_t<T2>>(b);
    }
  } else {
    return a > b;
  }
}

template <typename T1, typename T2>
inline bool SafeCompare_GE(const T1& a, const T2& b) {
  if constexpr (kIsMixedSignIntegral<T1, T2>) {
    if constexpr (std::is_signed_v<T1>) {
      return a < 0 ? false : static_cast<std::make_unsigned_t<T1>>(a) >= b;
    } else {
      return b < 0 ? true : a >= static_cast<std::make_unsigned_t<T2>>(b);
    }
  } else {
    return a >= b;
  }
}

#define THEIA_DEFINE_CHECK_OP_IMPL(name)                                     \
  template <typename T1, typename T2>                                        \
  inline std::string* Check_##name##Impl(                                    \
      const T1& v1, const T2& v2, const char* exprtext) {                    \
    if (THEIA_PREDICT_BRANCH_TAKEN(SafeCompare_##name(v1, v2))) {            \
      return nullptr;                                                        \
    }                                                                        \
    return MakeCheckOpString(v1, v2, exprtext);                              \
  }

THEIA_DEFINE_CHECK_OP_IMPL(EQ)
THEIA_DEFINE_CHECK_OP_IMPL(NE)
THEIA_DEFINE_CHECK_OP_IMPL(LT)
THEIA_DEFINE_CHECK_OP_IMPL(LE)
THEIA_DEFINE_CHECK_OP_IMPL(GT)
THEIA_DEFINE_CHECK_OP_IMPL(GE)

#undef THEIA_DEFINE_CHECK_OP_IMPL

inline std::string* CheckDoubleEqImpl(double v1,
                                      double v2,
                                      const char* expr1,
                                      const char* expr2) {
  const double scale =
      (std::max)(1.0, (std::max)(std::abs(v1), std::abs(v2)));
  if (THEIA_PREDICT_BRANCH_TAKEN(
          (std::isfinite(v1) && std::isfinite(v2) &&
           std::abs(v1 - v2) <= 1e-12 * scale) ||
          v1 == v2)) {
    return nullptr;
  }
  std::ostringstream oss;
  oss << expr1 << " == " << expr2 << " (" << v1 << " vs. " << v2 << ") ";
  return new std::string(oss.str());
}

inline std::string* CheckNearImpl(double v1,
                                  double v2,
                                  double margin,
                                  const char* expr1,
                                  const char* expr2,
                                  const char* expr_margin) {
  if (THEIA_PREDICT_BRANCH_TAKEN(std::abs(v1 - v2) <= margin)) {
    return nullptr;
  }
  std::ostringstream oss;
  oss << "|" << expr1 << " - " << expr2 << "| <= " << expr_margin << " (|"
      << v1 << " - " << v2 << "| = " << std::abs(v1 - v2) << " vs. " << margin
      << ") ";
  return new std::string(oss.str());
}

template <typename T>
T CheckNotNull(const char* file, int line, const char* expr, T&& t) {
  if (THEIA_PREDICT_BRANCH_NOT_TAKEN(!static_cast<bool>(t))) {
    LogMessageFatal(file, line, std::string("'") + expr + "' Must be non NULL");
  }
  return std::forward<T>(t);
}

template <typename T>
constexpr T&& PassThrough(T&& t) noexcept {
  return std::forward<T>(t);
}

}  // namespace logging
}  // namespace theia

#ifdef THEIA_LOGGING_RESTORE_ERROR_MACRO_
#pragma pop_macro("ERROR")
#undef THEIA_LOGGING_RESTORE_ERROR_MACRO_
#endif

// ---------------------------------------------------------------------------
// Severity dispatch helpers (token-pasting avoids <windows.h> ERROR expansion)
// ---------------------------------------------------------------------------
#define THEIA_LOG_INFO                                                       \
  (!::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_INFO))   \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::LogMessage(                                    \
                __FILE__, __LINE__, ::theia::logging::kSeverity_INFO)        \
                .stream()

#define THEIA_LOG_WARNING                                                      \
  (!::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_WARNING))  \
      ? (void)0                                                                \
      : ::theia::logging::LogMessageVoidify() &                                \
            ::theia::logging::LogMessage(                                      \
                __FILE__, __LINE__, ::theia::logging::kSeverity_WARNING)       \
                .stream()

#define THEIA_LOG_ERROR                                                      \
  (!::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_ERROR))  \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::LogMessage(                                    \
                __FILE__, __LINE__, ::theia::logging::kSeverity_ERROR)       \
                .stream()

#define THEIA_LOG_0 THEIA_LOG_ERROR

#define THEIA_LOG_FATAL \
  ::theia::logging::LogMessageFatal(__FILE__, __LINE__).stream()

#ifndef NDEBUG
#define THEIA_LOG_DFATAL THEIA_LOG_FATAL
#else
#define THEIA_LOG_DFATAL THEIA_LOG_ERROR
#endif

#define THEIA_LOG_IF_INFO(condition)                                         \
  (!(condition) ||                                                           \
   !::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_INFO))   \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::LogMessage(                                    \
                __FILE__, __LINE__, ::theia::logging::kSeverity_INFO)        \
                .stream()

#define THEIA_LOG_IF_WARNING(condition)                                        \
  (!(condition) ||                                                             \
   !::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_WARNING))  \
      ? (void)0                                                                \
      : ::theia::logging::LogMessageVoidify() &                                \
            ::theia::logging::LogMessage(                                      \
                __FILE__, __LINE__, ::theia::logging::kSeverity_WARNING)       \
                .stream()

#define THEIA_LOG_IF_ERROR(condition)                                        \
  (!(condition) ||                                                           \
   !::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_ERROR))  \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::LogMessage(                                    \
                __FILE__, __LINE__, ::theia::logging::kSeverity_ERROR)       \
                .stream()

#define THEIA_LOG_IF_0(condition) THEIA_LOG_IF_ERROR(condition)

#define THEIA_LOG_IF_FATAL(condition)                                        \
  (!(condition)) ? (void)0                                                   \
                 : ::theia::logging::LogMessageVoidify() &                   \
                       ::theia::logging::LogMessageFatal(__FILE__, __LINE__) \
                           .stream()

#ifndef NDEBUG
#define THEIA_LOG_IF_DFATAL(condition) THEIA_LOG_IF_FATAL(condition)
#else
#define THEIA_LOG_IF_DFATAL(condition) THEIA_LOG_IF_ERROR(condition)
#endif

// ---------------------------------------------------------------------------
// Public logging macros
// ---------------------------------------------------------------------------
#define LOG(severity) THEIA_LOG_##severity
#define LOG_IF(severity, condition) THEIA_LOG_IF_##severity(condition)

#define LOG_FIRST_N(severity, n)                                             \
  LOG_IF(severity, ([](int theia_max_n) -> bool {                            \
           static std::atomic<int> theia_log_first_n_counter{0};             \
           if (theia_log_first_n_counter.load(std::memory_order_relaxed) >=  \
               theia_max_n) {                                                \
             return false;                                                   \
           }                                                                 \
           return theia_log_first_n_counter.fetch_add(                       \
                      1, std::memory_order_relaxed) < theia_max_n;           \
         }(static_cast<int>(n))))

#define LOG_EVERY_N(severity, n)                                             \
  LOG_IF(severity, ([](int theia_every_n) -> bool {                          \
           if (theia_every_n <= 0) {                                         \
             return false;                                                   \
           }                                                                 \
           static std::atomic<uint64_t> theia_log_every_n_counter{0};        \
           return (theia_log_every_n_counter.fetch_add(                      \
                       1, std::memory_order_relaxed) %                       \
                   static_cast<uint64_t>(theia_every_n)) == 0;               \
         }(static_cast<int>(n))))

#define VLOG_IS_ON(level) (::theia::GetVlogLevel() >= (level))

#define VLOG(level)                                                          \
  (!VLOG_IS_ON(level) ||                                                     \
   !::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_INFO))   \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::LogMessage(                                    \
                __FILE__, __LINE__, ::theia::logging::kSeverity_INFO)        \
                .stream()

#define VLOG_IF(level, condition)                                            \
  (!VLOG_IS_ON(level) || !(condition) ||                                     \
   !::theia::logging::IsSeverityEnabled(::theia::logging::kSeverity_INFO))   \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::LogMessage(                                    \
                __FILE__, __LINE__, ::theia::logging::kSeverity_INFO)        \
                .stream()

#ifndef NDEBUG
#define DLOG(severity) LOG(severity)
#define DLOG_IF(severity, condition) LOG_IF(severity, condition)
#else
#define DLOG(severity)                                                       \
  true ? (void)0                                                             \
       : ::theia::logging::LogMessageVoidify() &                             \
             ::theia::logging::NullStream()
#define DLOG_IF(severity, condition)                                         \
  (true || static_cast<bool>(condition))                                     \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::NullStream()
#endif

// ---------------------------------------------------------------------------
// CHECK and DCHECK macros
// ---------------------------------------------------------------------------
#define CHECK(condition)                                                     \
  THEIA_PREDICT_BRANCH_TAKEN(static_cast<bool>(condition))                   \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::LogMessageFatal(                               \
                __FILE__, __LINE__, "Check failed: " #condition " ")         \
                .stream()

#define THEIA_CHECK_OP(name, op, val1, val2)                                 \
  while (std::string* _theia_check_op_str_ =                                 \
             ::theia::logging::Check_##name##Impl(                           \
                 ::theia::logging::GetReferenceableValue(val1),              \
                 ::theia::logging::GetReferenceableValue(val2),              \
                 #val1 " " #op " " #val2))                                   \
  ::theia::logging::LogMessageFatal(                                         \
      __FILE__, __LINE__, _theia_check_op_str_)                              \
      .stream()

#define CHECK_EQ(val1, val2) THEIA_CHECK_OP(EQ, ==, val1, val2)
#define CHECK_NE(val1, val2) THEIA_CHECK_OP(NE, !=, val1, val2)
#define CHECK_LT(val1, val2) THEIA_CHECK_OP(LT, <, val1, val2)
#define CHECK_LE(val1, val2) THEIA_CHECK_OP(LE, <=, val1, val2)
#define CHECK_GT(val1, val2) THEIA_CHECK_OP(GT, >, val1, val2)
#define CHECK_GE(val1, val2) THEIA_CHECK_OP(GE, >=, val1, val2)

#define CHECK_DOUBLE_EQ(val1, val2)                                          \
  while (std::string* _theia_check_op_str_ =                                 \
             ::theia::logging::CheckDoubleEqImpl(                            \
                 static_cast<double>(val1),                                  \
                 static_cast<double>(val2),                                  \
                 #val1,                                                      \
                 #val2))                                                     \
  ::theia::logging::LogMessageFatal(                                         \
      __FILE__, __LINE__, _theia_check_op_str_)                              \
      .stream()

#define CHECK_NEAR(val1, val2, tol)                                          \
  while (std::string* _theia_check_op_str_ =                                 \
             ::theia::logging::CheckNearImpl(                                \
                 static_cast<double>(val1),                                  \
                 static_cast<double>(val2),                                  \
                 static_cast<double>(tol),                                   \
                 #val1,                                                      \
                 #val2,                                                      \
                 #tol))                                                      \
  ::theia::logging::LogMessageFatal(                                         \
      __FILE__, __LINE__, _theia_check_op_str_)                              \
      .stream()

#define CHECK_NOTNULL(val) \
  ::theia::logging::CheckNotNull(__FILE__, __LINE__, #val, (val))

#ifndef NDEBUG
#define DCHECK(condition) CHECK(condition)
#define DCHECK_EQ(val1, val2) CHECK_EQ(val1, val2)
#define DCHECK_NE(val1, val2) CHECK_NE(val1, val2)
#define DCHECK_LT(val1, val2) CHECK_LT(val1, val2)
#define DCHECK_LE(val1, val2) CHECK_LE(val1, val2)
#define DCHECK_GT(val1, val2) CHECK_GT(val1, val2)
#define DCHECK_GE(val1, val2) CHECK_GE(val1, val2)
#define DCHECK_NOTNULL(val) CHECK_NOTNULL(val)
#else
#define THEIA_DCHECK_NOOP_PAIR(a, b)                                         \
  (true || ((void)(a), (void)(b), false))                                    \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::NullStream()
#define DCHECK(condition)                                                    \
  (true || static_cast<bool>(condition))                                     \
      ? (void)0                                                              \
      : ::theia::logging::LogMessageVoidify() &                              \
            ::theia::logging::NullStream()
#define DCHECK_EQ(val1, val2) THEIA_DCHECK_NOOP_PAIR(val1, val2)
#define DCHECK_NE(val1, val2) THEIA_DCHECK_NOOP_PAIR(val1, val2)
#define DCHECK_LT(val1, val2) THEIA_DCHECK_NOOP_PAIR(val1, val2)
#define DCHECK_LE(val1, val2) THEIA_DCHECK_NOOP_PAIR(val1, val2)
#define DCHECK_GT(val1, val2) THEIA_DCHECK_NOOP_PAIR(val1, val2)
#define DCHECK_GE(val1, val2) THEIA_DCHECK_NOOP_PAIR(val1, val2)
#define DCHECK_NOTNULL(val) ::theia::logging::PassThrough(val)
#endif

#endif  // THEIA_UTIL_LOGGING_H_
