#include "Time.hpp"

#include <cinttypes>
#include <cstdio>
#include <sys/time.h>
#include <time.h>

namespace cartesian {

/*****************************************************************************
 *                                TIME
 *****************************************************************************/

void timestamp_print(const timestamp_t &ts, const std::string &prefix) {
  if (prefix != "") {
    printf("%s: %" PRIu64 "\n", prefix.c_str(), ts);
  } else {
    printf("%" PRIu64 "\n", ts);
  }
}

timestamp_t sec2ts(const double sec) { return sec * 1.0e9; }

double ts2sec(const timestamp_t &ts) { return ts * 1.0e-9; }

void tsdecomp(const timestamp_t &ts, long int &sec, long int &nsec) {
  sec = ts * 1e-9;
  nsec = ts - (long int) (sec * 1e9);
}

timestamp_t tsform(const long int sec, const long int &nsec) {
  return (long int) (sec * 1e9) + nsec;
}

double ns2sec(const int64_t ns) { return ns * 1.0e-9; }

struct timespec tic() {
  struct timespec time_start;
  clock_gettime(CLOCK_MONOTONIC, &time_start);
  return time_start;
}

float toc(struct timespec *tic) {
  struct timespec toc;
  float time_elasped;

  clock_gettime(CLOCK_MONOTONIC, &toc);
  time_elasped = (toc.tv_sec - tic->tv_sec);
  time_elasped += (toc.tv_nsec - tic->tv_nsec) / 1000000000.0;

  return time_elasped;
}

float mtoc(struct timespec *tic) { return toc(tic) * 1000.0; }

double time_now() {
  struct timeval t;
  gettimeofday(&t, NULL);
  return ((double) t.tv_sec + ((double) t.tv_usec) / 1000000.0);
}

} // namespace cartesian
