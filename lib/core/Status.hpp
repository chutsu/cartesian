#pragma once

/**
 * Status: errors at runtime, returned instead of thrown.
 *
 * Contents:
 *
 * - Macros:
 *   - `STATUS_ERROR`: Error status with a printf style message
 *   - `RETURN_IF_ERROR`: Return the error of a Status or StatusOr
 *
 * - Types:
 *   - `Status`: Outcome of an operation, ok or an error message
 *
 * - Functions:
 *   - `status_error`: Error status of STATUS_ERROR
 *   - `get_status`: Status of a Status, for RETURN_IF_ERROR
 *
 * A function that can fail at runtime, for example on a missing file or a bad
 * config, returns a `Status`. It is ok without an error message:
 *
 *     Status save(const std::string &path) {
 *       FILE *fp = fopen(path.c_str(), "w");
 *       if (fp == nullptr) {
 *         return STATUS_ERROR("Failed to open [%s]!", path.c_str());
 *       }
 *       ...
 *       return {};
 *     }
 *
 * The caller checks it, or returns the error to its own caller:
 *
 *     const Status status = save(path);
 *     if (status.ok() == false) {
 *       LOG_ERROR("%s", status.error.c_str());
 *     }
 *
 *     RETURN_IF_ERROR(save(path));
 *
 * `STATUS_ERROR` formats the message like `printf` and prefixes it with the
 * file and line. A returned `Status` must be used, discarding one fails the
 * build. Bugs, a broken precondition of the caller, are `FATAL` instead. For a
 * function that returns a value or an error see `StatusOr`.
 */

#include <string>

#include "Macros.hpp"

/*******************************************************************************
 * MACROS
 ******************************************************************************/

/** Error status, the message `M` is formatted like `printf` */
#define STATUS_ERROR(M, ...)                                                   \
  ::cartesian::status_error(__FILENAME__, __LINE__, M, ##__VA_ARGS__)

/** Return the error of `X`, a `Status` or a `StatusOr`, if it is not ok */
#define RETURN_IF_ERROR(X)                                                     \
  do {                                                                         \
    const auto &status_or_ = (X);                                              \
    const auto &status_ = ::cartesian::get_status(status_or_);                 \
    if (status_.ok() == false) {                                               \
      return status_;                                                          \
    }                                                                          \
  } while (0)

namespace cartesian {

/*******************************************************************************
 * TYPES
 ******************************************************************************/

/**
 * Outcome of an operation that can fail at runtime, for example reading a
 * file, a config or a dataset. A failure is an error message, a status without
 * one is ok. Errors that are bugs, a broken precondition of the caller, are
 * `FATAL` instead. Discarding a returned status fails the build.
 *
 *     const Status status = save(path);
 *     if (status.ok() == false) {
 *       LOG_ERROR("%s", status.error.c_str());
 *     }
 */
struct [[nodiscard]] Status {
  std::string error; ///< Error message, empty if ok

  /** Ok if there is no error */
  bool ok() const { return error.empty(); }
};

/*******************************************************************************
 * FUNCTIONS
 ******************************************************************************/

/** Error status with the `printf` style message `fmt`, see `STATUS_ERROR` */
Status status_error(const char *file, const int line, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

/** Status of a `Status`, itself, see `RETURN_IF_ERROR` */
inline const Status &get_status(const Status &status) { return status; }

} // namespace cartesian
