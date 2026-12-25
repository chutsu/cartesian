#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "core/Status.hpp"
#include "core/StatusOr.hpp"

namespace cartesian {

struct Base {
  virtual ~Base() = default;
};

struct Derived : Base {};

static Status fail(const bool error) {
  if (error) {
    return STATUS_ERROR(INVALID_ARGUMENT, "Failed with [%d]!", 42);
  }
  return {};
}

static StatusOr<int> half(const int x) {
  if (x % 2 != 0) {
    return STATUS_ERROR(INVALID_ARGUMENT, "[%d] is odd!", x);
  }
  return x / 2;
}

static Status chain(const bool error) {
  RETURN_IF_ERROR(fail(error));
  return {};
}

static StatusOr<int> quarter(const int x) {
  ASSIGN_OR_RETURN(const int y, half(x));
  ASSIGN_OR_RETURN(const int z, half(y));
  return z;
}

static StatusOr<std::shared_ptr<Base>> make_base() {
  return std::make_shared<Derived>();
}

TEST(Status, ok_and_error) {
  ASSERT_OK(fail(false));
  const Status status = fail(true);
  ASSERT_FALSE(status.ok());

  ASSERT_EQ(status.code, Status::INVALID_ARGUMENT);

  // The message has the file and line, the code, and is formatted like printf
  ASSERT_NE(status.error.find("TestStatus.cpp:"), std::string::npos);
  const std::string msg = "INVALID_ARGUMENT: Failed with [42]!";
  ASSERT_NE(status.error.find(msg), std::string::npos);
}

TEST(Status, code_name) {
  ASSERT_STREQ(code_name(Status::OK), "OK");
  ASSERT_STREQ(code_name(Status::NOT_FOUND), "NOT_FOUND");
  ASSERT_STREQ(code_name(Status::OUT_OF_RANGE), "OUT_OF_RANGE");
  ASSERT_STREQ(code_name(Status::NOT_IMPLEMENTED), "NOT_IMPLEMENTED");
}

TEST(Status, error_needs_a_code) {
  EXPECT_DEATH((void) STATUS_ERROR(OK, "Not an error"), "needs an error code");
}

TEST(Status, return_if_error) {
  ASSERT_OK(chain(false));
  ASSERT_NOT_OK(chain(true));
}

TEST(StatusOr, value_and_error) {
  const auto ok = half(4);
  ASSERT_OK(ok);
  ASSERT_EQ(*ok, 2);

  const auto error = half(3);
  ASSERT_NOT_OK(error);
  ASSERT_EQ(error.status.code, Status::INVALID_ARGUMENT);
  ASSERT_FALSE(error.value.has_value());
  ASSERT_NE(error.status.error.find("[3] is odd!"), std::string::npos);
}

TEST(StatusOr, assign_or_return) {
  ASSERT_EQ(*quarter(8), 2);
  ASSERT_NOT_OK(quarter(6)); // 6 / 2 = 3 is odd
  ASSERT_NOT_OK(quarter(5));
}

TEST(StatusOr, converts_the_value) {
  // A pointer to a derived type converts to the pointer of its base
  const auto base = make_base();
  ASSERT_OK(base);
  ASSERT_NE(dynamic_cast<Derived *>(base->get()), nullptr);
}

TEST(StatusOr, value_of_an_error_is_fatal) {
  EXPECT_DEATH((void) *half(3), "is odd");
  auto no_value = []() { const StatusOr<int> x{Status{}}; };
  EXPECT_DEATH(no_value(), "needs an error");
}

} // namespace cartesian
