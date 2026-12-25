#include "Status.hpp"

#include <cstdarg>
#include <cstdio>
#include <string>

namespace cartesian {

/*******************************************************************************
 * FUNCTIONS
 ******************************************************************************/

Status status_error(const Status::Code code,
                    const char *file,
                    const int line,
                    const char *fmt,
                    ...) {
  if (code == Status::OK) {
    FATAL("An error status needs an error code!");
  }

  char msg[4096] = {0};
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);

  Status status;
  status.code = code;
  status.error = "[" + std::string{file} + ":" + std::to_string(line) + "] ";
  status.error += std::string{code_name(code)} + ": " + msg;
  return status;
}

const char *code_name(const Status::Code code) {
  switch (code) {
    case Status::OK: return "OK";
    case Status::NOT_FOUND: return "NOT_FOUND";
    case Status::IO_ERROR: return "IO_ERROR";
    case Status::PARSE_ERROR: return "PARSE_ERROR";
    case Status::INVALID_ARGUMENT: return "INVALID_ARGUMENT";
    case Status::OUT_OF_RANGE: return "OUT_OF_RANGE";
    case Status::FAILED_PRECONDITION: return "FAILED_PRECONDITION";
    case Status::NOT_CONNECTED: return "NOT_CONNECTED";
    case Status::NOT_CONVERGED: return "NOT_CONVERGED";
    case Status::NOT_IMPLEMENTED: return "NOT_IMPLEMENTED";
    case Status::UNKNOWN: return "UNKNOWN";
  }
  return "UNKNOWN";
}

} // namespace cartesian
