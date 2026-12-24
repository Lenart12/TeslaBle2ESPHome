#pragma once
// The few parts of Go's testing package that the ported tests need.

#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "go/go.h"

namespace tesla::testing {

struct Test {
  const char *name;
  void (*run)();
};
inline std::vector<Test> &Tests() {
  static std::vector<Test> tests;
  return tests;
}
inline int failures = 0;

struct Register {
  Register(const char *name, void (*run)()) { Tests().push_back({name, run}); }
};

inline void Fail(const char *file, int line, const std::string &what) {
  failures++;
  std::printf("    %s:%d: %s\n", file, line, what.c_str());
}
inline std::string Describe(const error &err) { return err == nullptr ? "nil" : err->String(); }

}  // namespace tesla::testing

#define TEST(name) \
  static void Test##name(); \
  static const ::tesla::testing::Register register_##name(#name, Test##name); \
  static void Test##name()

#define CHECK(condition) \
  do { \
    if (!(condition)) \
      ::tesla::testing::Fail(__FILE__, __LINE__, #condition); \
  } while (false)
/// t.Fatal
#define REQUIRE(condition) \
  do { \
    if (!(condition)) { \
      ::tesla::testing::Fail(__FILE__, __LINE__, #condition); \
      return; \
    } \
  } while (false)
#define CHECK_OK(expression) \
  do { \
    if (::tesla::error e_ = (expression); e_ != nullptr) \
      ::tesla::testing::Fail(__FILE__, __LINE__, #expression ": " + e_->String()); \
  } while (false)
#define CHECK_IS(expression, target) \
  do { \
    if (::tesla::error e_ = (expression); !::tesla::errors::Is(e_, target)) \
      ::tesla::testing::Fail(__FILE__, __LINE__, #expression ": got " + ::tesla::testing::Describe(e_)); \
  } while (false)
