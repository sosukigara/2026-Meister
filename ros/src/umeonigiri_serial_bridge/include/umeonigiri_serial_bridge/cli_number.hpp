// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_SERIAL_BRIDGE__CLI_NUMBER_HPP_
#define UMEONIGIRI_SERIAL_BRIDGE__CLI_NUMBER_HPP_

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

namespace umeonigiri_serial_bridge {

/// Exit with code 2 on non-numeric or non-finite CLI arguments instead of throwing.
inline void ExitOnBadNumber(const char* name, const char* text) {
  std::fprintf(stderr, "ERROR: %s の値が数値ではありません: %s\n", name, text);
  std::exit(2);
}

inline int ParseIntArgument(const char* text, const char* name) {
  if (text == nullptr) {
    ExitOnBadNumber(name, "<null>");
  }
  std::size_t consumed = 0;
  int value = 0;
  try {
    value = std::stoi(text, &consumed);
  } catch (const std::exception&) {
    ExitOnBadNumber(name, text);
  }
  if (consumed != std::string(text).size()) {
    ExitOnBadNumber(name, text);
  }
  return value;
}

inline double ParseDoubleArgument(const char* text, const char* name) {
  if (text == nullptr) {
    ExitOnBadNumber(name, "<null>");
  }
  std::size_t consumed = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &consumed);
  } catch (const std::exception&) {
    ExitOnBadNumber(name, text);
  }
  if (consumed != std::string(text).size() || !std::isfinite(value)) {
    ExitOnBadNumber(name, text);
  }
  return value;
}

inline int ParsePositiveIntArgument(const char* text, const char* name) {
  const int value = ParseIntArgument(text, name);
  if (value <= 0) {
    std::fprintf(stderr, "ERROR: %s は正の整数である必要があります: %s\n", name, text);
    std::exit(2);
  }
  return value;
}

inline double ParsePositiveDoubleArgument(const char* text, const char* name) {
  const double value = ParseDoubleArgument(text, name);
  if (value <= 0.0) {
    std::fprintf(stderr, "ERROR: %s は正の数である必要があります: %s\n", name, text);
    std::exit(2);
  }
  return value;
}

}  // namespace umeonigiri_serial_bridge

#endif  // UMEONIGIRI_SERIAL_BRIDGE__CLI_NUMBER_HPP_
