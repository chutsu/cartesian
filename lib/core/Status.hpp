#pragma once

/**
 * Status: errors at runtime, returned instead of thrown.
 *
 * Contents:
 *
 * - Macros:
 *   - `STATUS_ERROR`: Error status of a code, with a printf style message
 *   - `RETURN_IF_ERROR`: Return the error of a Status or StatusOr
 *
 * - Types:
 *   - `Status`: Outcome of an operation, ok or an error code and message
 *
 * - Functions:
 *   - `status_error`: Error status of STATUS_ERROR
 *   - `code_name`: Name of an error code, e.g. "NOT_FOUND"
 *   - `get_status`: Status of a Status, for RETURN_IF_ERROR
 *
 * A function that can fail at runtime, for example on a missing file or a bad
 * config, returns a `Status`. It is ok without an error, an error has the
 * code of its kind, see `Status::Code`, and a message:
 *
 *     Status save(const std::string &path) {
 *       FILE *fp = fopen(path.c_str(), "w");
 *       if (fp == nullptr) {
 *         return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", path.c_str());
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
 *     if (status.code == Status::IO_ERROR) {
 *       ... // The kind of the error
 *     }
 *
 *     RETURN_IF_ERROR(save(path));
 *
 * `STATUS_ERROR` formats the message like `printf` and prefixes it with the
 * file, the line and the code, "[Data.cpp:42] IO_ERROR: Failed to open [x]!".
 * A returned `Status` must be used, discarding one fails the build. Bugs, a
 * broken precondition of the caller, are `FATAL` instead. For a function that
 * returns a value or an error see `StatusOr`.
 */

#include <string>

#include "Macros.hpp"

/*******************************************************************************
 * MACROS
 ******************************************************************************/

/**
 * Error status of the code `CODE`, e.g. `NOT_FOUND`, see `Status::Code`, the
 * message `M` is formatted like `printf`
 */
#define STATUS_ERROR(CODE, M, ...)                                             \
  ::cartesian::status_error(::cartesian::Status::CODE,                         \
                            __FILENAME__,                                      \
                            __LINE__,                                          \
                            M,                                                 \
                            ##__VA_ARGS__)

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
 * file, a config or a dataset. A failure has the code of the kind of error and
 * a message, a status with the code `OK` is ok. Errors that are bugs, a broken
 * precondition of the caller, are `FATAL` instead. Discarding a returned
 * status fails the build.
 *
 *     const Status status = save(path);
 *     if (status.code == Status::IO_ERROR) {
 *       LOG_ERROR("%s", status.error.c_str());
 *     }
 */
struct [[nodiscard]] Status {
  /** Kind of error */
  enum Code {
    OK,                  ///< No error
    NOT_FOUND,           ///< A file, directory, key or item does not exist
    IO_ERROR,            ///< A file cannot be opened, read or written
    PARSE_ERROR,         ///< A file or a value does not parse
    INVALID_ARGUMENT,    ///< A value parses but is wrong, e.g. an unknown model
    OUT_OF_RANGE,        ///< A value is outside of its valid range
    FAILED_PRECONDITION, ///< The inputs of an operation are missing
    NOT_CONNECTED,       ///< There is no path between two frames
    NOT_CONVERGED,       ///< An optimization did not converge
    NOT_IMPLEMENTED,     ///< A feature is not implemented
    UNKNOWN,             ///< Any other error
  };

  Code code = OK;    ///< Kind of error, `OK` if there is none
  std::string error; ///< Message, "[file:line] CODE: message"

  /** Ok if there is no error */
  bool ok() const { return code == OK; }
};

/*******************************************************************************
 * FUNCTIONS
 ******************************************************************************/

/** Error status of `code` with the `printf` style message `fmt` */
Status status_error(const Status::Code code,
                    const char *file,
                    const int line,
                    const char *fmt,
                    ...) __attribute__((format(printf, 4, 5)));

/** Name of `code`, e.g. "NOT_FOUND" */
const char *code_name(const Status::Code code);

/** Status of a `Status`, itself, see `RETURN_IF_ERROR` */
inline const Status &get_status(const Status &status) { return status; }

} // namespace cartesian
