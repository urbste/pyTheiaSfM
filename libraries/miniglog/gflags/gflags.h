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

#ifndef THEIA_MINIGLOG_GFLAGS_GFLAGS_H_
#define THEIA_MINIGLOG_GFLAGS_GFLAGS_H_

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "theia/util/logging.h"

namespace google {
namespace detail {

enum class FlagType { kBool, kInt32, kInt64, kDouble, kString };

struct FlagInfo {
  std::string name;
  FlagType type;
  void* ptr;
  std::string default_str;
  std::string help;
};

inline std::vector<FlagInfo>& FlagRegistry() {
  static std::vector<FlagInfo> registry;
  return registry;
}

inline std::string& UsageMessageStorage() {
  static std::string usage;
  return usage;
}

struct FlagRegistrar {
  FlagRegistrar(const char* name, bool* ptr, const char* help) {
    FlagRegistry().push_back(
        {name, FlagType::kBool, ptr, *ptr ? "true" : "false", help ? help : ""});
  }
  FlagRegistrar(const char* name, int32_t* ptr, const char* help) {
    FlagRegistry().push_back(
        {name, FlagType::kInt32, ptr, std::to_string(*ptr), help ? help : ""});
  }
  FlagRegistrar(const char* name, int64_t* ptr, const char* help) {
    FlagRegistry().push_back(
        {name, FlagType::kInt64, ptr, std::to_string(*ptr), help ? help : ""});
  }
  FlagRegistrar(const char* name, double* ptr, const char* help) {
    std::ostringstream oss;
    oss << *ptr;
    FlagRegistry().push_back(
        {name, FlagType::kDouble, ptr, oss.str(), help ? help : ""});
  }
  FlagRegistrar(const char* name, std::string* ptr, const char* help) {
    FlagRegistry().push_back(
        {name, FlagType::kString, ptr, *ptr, help ? help : ""});
  }
};

// Looks up a flag by name. Like gflags, '-' and '_' are interchangeable, so
// --list-options and --list_options name the same flag.
inline FlagInfo* FindFlag(std::string name) {
  for (char& c : name) {
    if (c == '-') {
      c = '_';
    }
  }
  for (auto& info : FlagRegistry()) {
    if (info.name == name) {
      return &info;
    }
  }
  return nullptr;
}

inline bool ParseBoolValue(const std::string& raw, bool* out) {
  std::string lower;
  lower.reserve(raw.size());
  for (unsigned char c : raw) {
    lower.push_back(static_cast<char>(std::tolower(c)));
  }
  if (lower == "1" || lower == "true" || lower == "t" || lower == "yes" ||
      lower == "y") {
    *out = true;
    return true;
  }
  if (lower == "0" || lower == "false" || lower == "f" || lower == "no" ||
      lower == "n") {
    *out = false;
    return true;
  }
  return false;
}

inline bool AssignFlagValue(FlagInfo* info, const std::string& val) {
  switch (info->type) {
    case FlagType::kBool: {
      bool parsed = false;
      if (!ParseBoolValue(val, &parsed)) {
        return false;
      }
      *static_cast<bool*>(info->ptr) = parsed;
      return true;
    }
    case FlagType::kInt32: {
      if (val.empty()) return false;
      char* end = nullptr;
      const long long parsed = std::strtoll(val.c_str(), &end, 0);
      if (end == val.c_str() || *end != '\0' ||
          parsed < std::numeric_limits<int32_t>::min() ||
          parsed > std::numeric_limits<int32_t>::max()) {
        return false;
      }
      *static_cast<int32_t*>(info->ptr) = static_cast<int32_t>(parsed);
      return true;
    }
    case FlagType::kInt64: {
      if (val.empty()) return false;
      char* end = nullptr;
      const long long parsed = std::strtoll(val.c_str(), &end, 0);
      if (end == val.c_str() || *end != '\0') {
        return false;
      }
      *static_cast<int64_t*>(info->ptr) = static_cast<int64_t>(parsed);
      return true;
    }
    case FlagType::kDouble: {
      if (val.empty()) return false;
      char* end = nullptr;
      const double parsed = std::strtod(val.c_str(), &end);
      if (end == val.c_str() || *end != '\0') {
        return false;
      }
      *static_cast<double*>(info->ptr) = parsed;
      return true;
    }
    case FlagType::kString:
      *static_cast<std::string*>(info->ptr) = val;
      return true;
  }
  return false;
}

inline const char* FlagTypeName(FlagType type) {
  switch (type) {
    case FlagType::kBool:
      return "bool";
    case FlagType::kInt32:
      return "int32";
    case FlagType::kInt64:
      return "int64";
    case FlagType::kDouble:
      return "double";
    case FlagType::kString:
      return "string";
  }
  return "";
}

// Logging flags that glog used to register itself: --v and --minloglevel.
struct LoggingFlags {
  int32_t v = ::theia::GetVlogLevel();
  int32_t minloglevel = static_cast<int32_t>(::theia::GetMinLogLevel());

  LoggingFlags() {
    FlagRegistry().push_back({"v",
                              FlagType::kInt32,
                              &v,
                              std::to_string(v),
                              "Show all VLOG(m) messages for m <= this."});
    FlagRegistry().push_back(
        {"minloglevel",
         FlagType::kInt32,
         &minloglevel,
         std::to_string(minloglevel),
         "Hide log messages below this level (0: INFO, 1: WARNING, 2: ERROR, "
         "3: FATAL)."});
  }

  void Apply() const {
    ::theia::SetVlogLevel(v);
    const int32_t level = minloglevel < 0 ? 0 : (minloglevel > 3 ? 3 : minloglevel);
    ::theia::SetMinLogLevel(static_cast<::theia::LogSeverity>(level));
  }
};

inline LoggingFlags& GetLoggingFlags() {
  static LoggingFlags flags;
  return flags;
}

inline void PrintHelpAndExit(const char* argv0) {
  const std::string& usage = UsageMessageStorage();
  if (!usage.empty()) {
    std::printf("%s\n", usage.c_str());
  } else if (argv0 != nullptr) {
    std::printf("Usage: %s [flags]\n", argv0);
  }
  if (!FlagRegistry().empty()) {
    std::printf("\nFlags:\n");
    for (const auto& info : FlagRegistry()) {
      std::printf("  --%-20s (%s, default: %s)\n",
                  info.name.c_str(),
                  FlagTypeName(info.type),
                  info.default_str.c_str());
      if (!info.help.empty()) {
        std::printf("      %s\n", info.help.c_str());
      }
    }
  }
  std::exit(0);
}

}  // namespace detail

inline void SetUsageMessage(const std::string& usage) {
  detail::UsageMessageStorage() = usage;
}

inline const std::string& ProgramUsage() {
  return detail::UsageMessageStorage();
}

inline uint32_t ParseCommandLineFlags(int* argc,
                                      char*** argv,
                                      bool remove_flags) {
  detail::LoggingFlags& logging_flags = detail::GetLoggingFlags();
  if (argc == nullptr || argv == nullptr || *argv == nullptr || *argc <= 1) {
    return 1;
  }

  const int orig_argc = *argc;
  char** const args = *argv;
  int write_idx = 1;
  bool stop_parsing = false;

  for (int i = 1; i < orig_argc; ++i) {
    const char* raw = args[i];
    if (stop_parsing || raw == nullptr || raw[0] != '-' || raw[1] == '\0') {
      if (remove_flags) {
        args[write_idx++] = args[i];
      }
      continue;
    }

    if (std::strcmp(raw, "--") == 0) {
      stop_parsing = true;
      continue;
    }

    const char* spec = raw + 1;
    if (*spec == '-') {
      ++spec;
    }

    const char* eq = std::strchr(spec, '=');
    const std::string key =
        eq != nullptr ? std::string(spec, static_cast<size_t>(eq - spec))
                      : std::string(spec);

    if (eq == nullptr &&
        (key == "help" || key == "h" || key == "helpshort")) {
      detail::PrintHelpAndExit(args[0]);
    }

    detail::FlagInfo* info = detail::FindFlag(key);
    bool negated_bool = false;
    if (info == nullptr && eq == nullptr && key.size() > 2 &&
        key[0] == 'n' && key[1] == 'o') {
      detail::FlagInfo* maybe_bool = detail::FindFlag(key.substr(2));
      if (maybe_bool != nullptr && maybe_bool->type == detail::FlagType::kBool) {
        info = maybe_bool;
        negated_bool = true;
      }
    }

    if (info == nullptr) {
      // Leave unknown flags (such as --gtest_*) intact in argv.
      if (remove_flags) {
        args[write_idx++] = args[i];
      }
      continue;
    }

    if (info->type == detail::FlagType::kBool && eq == nullptr) {
      *static_cast<bool*>(info->ptr) = !negated_bool;
      continue;
    }

    std::string val;
    if (eq != nullptr) {
      val = eq + 1;
    } else {
      if (i + 1 >= orig_argc) {
        std::fprintf(stderr,
                     "ERROR: missing value for flag --%s\n",
                     info->name.c_str());
        std::exit(1);
      }
      val = args[++i];
    }

    if (!detail::AssignFlagValue(info, val)) {
      std::fprintf(stderr,
                   "ERROR: illegal value '%s' specified for %s flag '%s'\n",
                   val.c_str(),
                   detail::FlagTypeName(info->type),
                   info->name.c_str());
      std::exit(1);
    }
  }

  logging_flags.Apply();
  if (remove_flags) {
    *argc = write_idx;
  }
  return 1;
}

}  // namespace google

namespace gflags = google;

#define DEFINE_bool(name, val, txt)                                        \
  bool FLAGS_##name = (val);                                               \
  static ::google::detail::FlagRegistrar _theia_flag_reg_##name(           \
      #name, &FLAGS_##name, (txt))

#define DEFINE_int32(name, val, txt)                                       \
  int32_t FLAGS_##name = (val);                                            \
  static ::google::detail::FlagRegistrar _theia_flag_reg_##name(           \
      #name, &FLAGS_##name, (txt))

#define DEFINE_int64(name, val, txt)                                       \
  int64_t FLAGS_##name = (val);                                            \
  static ::google::detail::FlagRegistrar _theia_flag_reg_##name(           \
      #name, &FLAGS_##name, (txt))

#define DEFINE_double(name, val, txt)                                      \
  double FLAGS_##name = (val);                                             \
  static ::google::detail::FlagRegistrar _theia_flag_reg_##name(           \
      #name, &FLAGS_##name, (txt))

#define DEFINE_string(name, val, txt)                                      \
  std::string FLAGS_##name = (val);                                        \
  static ::google::detail::FlagRegistrar _theia_flag_reg_##name(           \
      #name, &FLAGS_##name, (txt))

#define DECLARE_bool(name) extern bool FLAGS_##name
#define DECLARE_int32(name) extern int32_t FLAGS_##name
#define DECLARE_int64(name) extern int64_t FLAGS_##name
#define DECLARE_double(name) extern double FLAGS_##name
#define DECLARE_string(name) extern std::string FLAGS_##name

#endif  // THEIA_MINIGLOG_GFLAGS_GFLAGS_H_
