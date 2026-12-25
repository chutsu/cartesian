#pragma once

/**
 * StatusOr: a value, or the error of an operation that failed at runtime.
 *
 * Contents:
 *
 * - Macros:
 *   - `ASSIGN_OR_RETURN`: Assign the value of a StatusOr or return its error
 *
 * - Types:
 *   - `StatusOr`: Value of an operation, or its error
 *
 * - Functions:
 *   - `get_status`: Status of a StatusOr, for RETURN_IF_ERROR
 *
 * A function that returns a value or fails returns a `StatusOr<T>`. It returns
 * the value, or an error `Status`:
 *
 *     StatusOr<YamlConfig> YamlConfig::load(const std::string &path) {
 *       if (fs::exists(path) == false) {
 *         return STATUS_ERROR(NOT_FOUND, "File not found [%s]!", path.c_str());
 *       }
 *       YamlConfig config;
 *       ...
 *       return config;
 *     }
 *
 * The caller checks it and reads the value with `*` or `->`, or assigns the
 * value and returns the error to its own caller:
 *
 *     const auto config = YamlConfig::load(path);
 *     if (config.ok() == false) {
 *       LOG_ERROR("%s", config.status.error.c_str());
 *       return -1;
 *     }
 *     printf("Loaded [%s]\n", config->file_path.c_str());
 *
 *     ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(path));
 *     RETURN_IF_ERROR(YamlConfig::load(path)); // Only the error
 *
 * Reading the value of an error is `FATAL`, so `*YamlConfig::load(path)` is for
 * code where a failure is a bug, e.g. a test. A returned `StatusOr` must be
 * used, discarding one fails the build. See `Status`.
 */

#include <optional>
#include <type_traits>
#include <utility>

#include "Macros.hpp"
#include "Status.hpp"

/*******************************************************************************
 * MACROS
 ******************************************************************************/

#define STATUS_CONCAT_INNER(A, B) A##B
#define STATUS_CONCAT(A, B) STATUS_CONCAT_INNER(A, B)

/**
 * Assign the value of `X`, a `StatusOr`, to `LHS`, or return its error. `LHS`
 * may declare a variable, `ASSIGN_OR_RETURN(const auto grid, load(path));`, so
 * it is a statement of its own, not the body of an `if` without braces.
 */
#define ASSIGN_OR_RETURN(LHS, X)                                               \
  ASSIGN_OR_RETURN_IMPL(STATUS_CONCAT(status_or_, __LINE__), LHS, X)

#define ASSIGN_OR_RETURN_IMPL(TMP, LHS, X)                                     \
  auto TMP = (X);                                                              \
  if (TMP.ok() == false) {                                                     \
    return TMP.status;                                                         \
  }                                                                            \
  LHS = std::move(*TMP.value)

namespace cartesian {

/*******************************************************************************
 * TYPES
 ******************************************************************************/

/**
 * Value of an operation that can fail at runtime, or its error. Converts from
 * the value and from an error `Status`, so a function returning a
 * `StatusOr<T>` can `return value;` or `return status;`. Discarding a returned
 * `StatusOr` fails the build.
 *
 *     const StatusOr<YamlConfig> config = YamlConfig::load(path);
 *     if (config.ok()) {
 *       printf("%s\n", config->file_path.c_str()); // Or (*config).file_path
 *     }
 */
template <typename T>
struct [[nodiscard]] StatusOr {
  Status status;          ///< Error, ok if there is a value
  std::optional<T> value; ///< Value, set if the status is ok

  /** Error, `status` must not be ok */
  StatusOr(const Status &status) : status{status} {
    if (status.ok()) {
      FATAL("StatusOr without a value needs an error!");
    }
  }

  /** Value, from anything convertible to `T` */
  template <
      typename U,
      typename = std::enable_if_t<std::is_convertible_v<U &&, T> &&
                                  !std::is_same_v<std::decay_t<U>, Status> &&
                                  !std::is_same_v<std::decay_t<U>, StatusOr>>>
  StatusOr(U &&value) : value{std::forward<U>(value)} {}

  /** Ok if there is a value */
  bool ok() const { return status.ok(); }

  /** Value, fatal with the error if there is none */
  T &operator*() {
    check();
    return *value;
  }

  /** Value, fatal with the error if there is none */
  const T &operator*() const {
    check();
    return *value;
  }

  /** Member of the value, fatal with the error if there is none */
  T *operator->() { return &**this; }

  /** Member of the value, fatal with the error if there is none */
  const T *operator->() const { return &**this; }

  /** Fatal with the error if there is no value */
  void check() const {
    if (ok() == false) {
      FATAL("StatusOr has no value: %s", status.error.c_str());
    }
  }
};

/*******************************************************************************
 * FUNCTIONS
 ******************************************************************************/

/** Status of a `StatusOr`, see `RETURN_IF_ERROR` */
template <typename T>
const Status &get_status(const StatusOr<T> &status_or) {
  return status_or.status;
}

} // namespace cartesian
