#include "Status.hpp"

#include <cstdarg>
#include <cstdio>
#include <string>

namespace cartesian {

/*******************************************************************************
 * FUNCTIONS
 ******************************************************************************/

Status status_error(const char *file, const int line, const char *fmt, ...) {
  char msg[4096] = {0};
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);

  Status status;
  status.error = "[" + std::string{file} + ":" + std::to_string(line) + "] ";
  status.error += msg;
  return status;
}

} // namespace cartesian
