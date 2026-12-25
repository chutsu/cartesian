#pragma once

/**
 * Macros: logging, fatal errors and the colors of the terminal.
 *
 * Contents:
 *
 * - Terminal colors:
 *   - `KNRM`: Normal
 *   - `KRED`: Red
 *   - `KGRN`: Green
 *   - `KYEL`: Yellow
 *   - `KBLU`: Blue
 *   - `KMAG`: Magenta
 *   - `KCYN`: Cyan
 *   - `KWHT`: White
 *
 * - Other:
 *   - `STRINGIFY`: Token as a string
 *   - `TOSTRING`: Expanded macro as a string
 *   - `__FILENAME__`: Name of the source file, without its directory
 *   - `UNUSED`: Silence an unused variable
 *
 * - Logging:
 *   - `LOG_ERROR`: Print an error, with the file and line, in red
 *   - `LOG_INFO`: Print information
 *   - `LOG_WARN`: Print a warning, in yellow
 *
 * - Errors:
 *   - `FATAL`: Print an error and abort, for bugs
 *   - `FATAL_ASSERT`: FATAL if a condition is false
 *   - `CHECK`: FATAL if a condition is false, with the condition
 *
 * Examples:
 *
 *     LOG_INFO("Loaded %d images", num_images);
 *     LOG_WARN("Only %d views", num_views);
 *     LOG_ERROR("Failed to open [%s]!", path.c_str());
 *
 *     // Bugs, a broken precondition: print the error and abort. Errors at
 *     // runtime are a `Status`, see Status.hpp.
 *     FATAL("Invalid mode [%d]!", mode);
 *     FATAL_ASSERT(size > 0, "No data!");
 *     CHECK(index < size);
 *
 *     UNUSED(value);                   // Silence an unused variable
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>

/*******************************************************************************
 * TERMINAL COLORS
 ******************************************************************************/

#define KNRM "\x1B[1;0m"
#define KRED "\x1B[1;31m"
#define KGRN "\x1B[1;32m"
#define KYEL "\x1B[1;33m"
#define KBLU "\x1B[1;34m"
#define KMAG "\x1B[1;35m"
#define KCYN "\x1B[1;36m"
#define KWHT "\x1B[1;37m"

/*******************************************************************************
 * OTHER
 ******************************************************************************/

#define STRINGIFY(x) #x
#define TOSTRING(x) STRINGIFY(x)

#define __FILENAME__                                                           \
  (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : __FILE__)

#define UNUSED(expr)                                                           \
  do {                                                                         \
    (void) (expr);                                                             \
  } while (0)

/*******************************************************************************
 * LOGGING
 ******************************************************************************/

#define LOG_ERROR(M, ...)                                                      \
  fprintf(stderr,                                                              \
          "\033[31m[ERROR] [%s:%d] " M "\033[0m\n",                            \
          __FILENAME__,                                                        \
          __LINE__,                                                            \
          ##__VA_ARGS__)

#define LOG_INFO(M, ...) fprintf(stdout, "[INFO] " M "\n", ##__VA_ARGS__)
#define LOG_WARN(M, ...)                                                       \
  fprintf(stdout, "\033[33m[WARN] " M "\033[0m\n", ##__VA_ARGS__)

// #ifdef NDEBUG
// #define DEBUG(M, ...)
// #else
// #define DEBUG(M, ...) fprintf(stdout, "[DEBUG] " M "\n", ##__VA_ARGS__)
// #endif

/*******************************************************************************
 * ERRORS
 ******************************************************************************/

/**
 * Print the error `M`, formatted like `printf`, and abort. For bugs, a broken
 * precondition of the caller, errors at runtime are a `Status`.
 */
#define FATAL(M, ...)                                                          \
  do {                                                                         \
    fprintf(stderr,                                                            \
            "\033[31m[FATAL] [%s:%d] " M "\033[0m\n",                          \
            __FILENAME__,                                                      \
            __LINE__,                                                          \
            ##__VA_ARGS__);                                                    \
    std::abort();                                                              \
  } while (0)

/** `FATAL` with the error `M` if `X` is false */
#define FATAL_ASSERT(X, M, ...)                                                \
  do {                                                                         \
    if (!(X)) {                                                                \
      FATAL(M, ##__VA_ARGS__);                                                 \
    }                                                                          \
  } while (0)

#ifndef CHECK
#define CHECK(A)                                                               \
  do {                                                                         \
    if (!(A)) {                                                                \
      FATAL("Check failed: " TOSTRING(A));                                     \
    }                                                                          \
  } while (0)
#endif
