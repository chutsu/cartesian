#pragma once

#include <gtest/gtest.h>

#include "core/Status.hpp"
#include "core/StatusOr.hpp"

/** Assert that `X`, a `Status` or a `StatusOr`, is ok, else print its error */
#define ASSERT_OK(X)                                                           \
  do {                                                                         \
    const auto &status_or_ = (X);                                              \
    const auto &status_ = ::cartesian::get_status(status_or_);                 \
    ASSERT_TRUE(status_.ok()) << status_.error;                                \
  } while (0)

/** Expect that `X`, a `Status` or a `StatusOr`, is ok, else print its error */
#define EXPECT_OK(X)                                                           \
  do {                                                                         \
    const auto &status_or_ = (X);                                              \
    const auto &status_ = ::cartesian::get_status(status_or_);                 \
    EXPECT_TRUE(status_.ok()) << status_.error;                                \
  } while (0)

/** Assert that `X`, a `Status` or a `StatusOr`, is an error */
#define ASSERT_NOT_OK(X)                                                       \
  do {                                                                         \
    const auto &status_or_ = (X);                                              \
    ASSERT_FALSE(::cartesian::get_status(status_or_).ok());                    \
  } while (0)
