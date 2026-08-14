// A tiny test harness.
//
// Rather than pull in GoogleTest or Catch2 for a project this size, tests
// self-register through a static initialiser and the runner reports every
// failure rather than aborting on the first.

#pragma once

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace check {

struct TestCase {
  std::string name;
  std::function<void()> body;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> cases;
  return cases;
}

struct Registrar {
  Registrar(const std::string& name, std::function<void()> body) {
    registry().push_back({name, std::move(body)});
  }
};

struct Failure {
  std::string message;
};

inline void fail(const std::string& file, int line, const std::string& message) {
  throw Failure{file + ":" + std::to_string(line) + "  " + message};
}

inline bool near(double a, double b, double tolerance = 1e-9) {
  if (std::isnan(a) || std::isnan(b)) return false;
  return std::abs(a - b) <= tolerance;
}

inline int run_all() {
  std::size_t passed = 0;
  std::vector<std::string> failures;

  for (const TestCase& test : registry()) {
    try {
      test.body();
      ++passed;
      std::cout << "." << std::flush;
    } catch (const Failure& failure) {
      failures.push_back(test.name + "\n    " + failure.message);
      std::cout << "F" << std::flush;
    } catch (const std::exception& error) {
      failures.push_back(test.name + "\n    unexpected exception: " + error.what());
      std::cout << "E" << std::flush;
    }
  }

  std::cout << "\n\n";
  for (const std::string& failure : failures) {
    std::cout << "FAILED  " << failure << "\n\n";
  }
  std::cout << passed << " passed";
  if (!failures.empty()) std::cout << ", " << failures.size() << " failed";
  std::cout << " (" << registry().size() << " tests)\n";

  return failures.empty() ? 0 : 1;
}

}  // namespace check

#define TEST(name)                                                       \
  static void name();                                                    \
  static ::check::Registrar registrar_##name(#name, name);               \
  static void name()

#define CHECK(condition) \
  do {                   \
    if (!(condition)) ::check::fail(__FILE__, __LINE__, "CHECK failed: " #condition); \
  } while (0)

#define CHECK_FALSE(condition) CHECK(!(condition))

#define CHECK_EQ(a, b)                                                          \
  do {                                                                          \
    if (!((a) == (b)))                                                           \
      ::check::fail(__FILE__, __LINE__, "expected " #a " == " #b);              \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                   \
  do {                                                                          \
    if (!::check::near((a), (b), (tol)))                                         \
      ::check::fail(__FILE__, __LINE__,                                          \
                    "expected " #a " ~= " #b " (got " + std::to_string(a) +      \
                        " vs " + std::to_string(b) + ")");                       \
  } while (0)

#define CHECK_THROWS(expression)                                                \
  do {                                                                          \
    bool threw = false;                                                          \
    try {                                                                        \
      expression;                                                                \
    } catch (const std::exception&) {                                            \
      threw = true;                                                              \
    }                                                                            \
    if (!threw) ::check::fail(__FILE__, __LINE__, #expression " did not throw"); \
  } while (0)
