#pragma once

#include <cstdio>
#include <cstring>
#include <stdexcept>

/******************************************************************************
 *                                MACROS
 *****************************************************************************/

#define KNRM "\x1B[1;0m"
#define KRED "\x1B[1;31m"
#define KGRN "\x1B[1;32m"
#define KYEL "\x1B[1;33m"
#define KBLU "\x1B[1;34m"
#define KMAG "\x1B[1;35m"
#define KCYN "\x1B[1;36m"
#define KWHT "\x1B[1;37m"

#define STRINGIFY(x) #x
#define TOSTRING(x) STRINGIFY(x)

#define __FILENAME__                                                           \
  (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : __FILE__)

#define LOG_ERROR(M, ...)                                                      \
  fprintf(stderr,                                                              \
          "\033[31m[ERROR] [%s:%d] " M "\033[0m\n",                            \
          __FILENAME__,                                                        \
          __LINE__,                                                            \
          ##__VA_ARGS__)

#define LOG_INFO(M, ...) fprintf(stdout, "[INFO] " M "\n", ##__VA_ARGS__)
#define LOG_WARN(M, ...)                                                       \
  fprintf(stdout, "\033[33m[WARN] " M "\033[0m\n", ##__VA_ARGS__)

#define FATAL(M, ...)                                                          \
  {                                                                            \
    char msg[9046] = {0};                                                      \
    sprintf(msg,                                                               \
            "\033[31m[FATAL] [%s:%d] " M "\033[0m\n",                          \
            __FILENAME__,                                                      \
            __LINE__,                                                          \
            ##__VA_ARGS__);                                                    \
    throw std::runtime_error(msg);                                             \
  }

#define FATAL_ASSERT(X, M, ...)                                                \
  if (!(X)) {                                                                  \
    char msg[9046] = {0};                                                      \
    sprintf(msg,                                                               \
            "\033[31m[FATAL] [%s:%d] " M "\033[0m\n",                          \
            __FILENAME__,                                                      \
            __LINE__,                                                          \
            ##__VA_ARGS__);                                                    \
    throw std::runtime_error(msg);                                             \
  }

// #ifdef NDEBUG
// #define DEBUG(M, ...)
// #else
// #define DEBUG(M, ...) fprintf(stdout, "[DEBUG] " M "\n", ##__VA_ARGS__)
// #endif

#define UNUSED(expr)                                                           \
  do {                                                                         \
    (void) (expr);                                                             \
  } while (0)

#ifndef CHECK
#define CHECK(A)                                                               \
  if (!(A)) {                                                                  \
    char msg[9046] = {0};                                                      \
    sprintf(msg,                                                               \
            "\033[31m[CHECK FAILED] [%s:%d] " TOSTRING(A) "\033[0m\n",         \
            __FILENAME__,                                                      \
            __LINE__);                                                         \
    throw std::runtime_error(msg);                                             \
  }
#endif
