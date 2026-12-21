#pragma once

#include <map>
#include <string>
#include <vector>

#include "DataType.hpp"
#include "Macros.hpp"
#include "Statistics.hpp"

namespace cartesian {

/*****************************************************************************
 *                                    TIME
 *****************************************************************************/

/**
 * Print timestamp.
 */
void timestamp_print(const timestamp_t &ts, const std::string &prefix = "");

/**
 * Convert seconds to timestamp.
 */
timestamp_t sec2ts(const double sec);

/**
 * Convert ts to second.
 */
double ts2sec(const timestamp_t &ts);

/**
 * Decompose timestamp to seconds and nano-seconds.
 */
void tsdecomp(const timestamp_t &ts, long int &sec, long int &nsec);

/**
 * Form timestamp from seconds and nano-seconds.
 */
timestamp_t tsform(const long int sec, const long int &nsec);

/**
 * Convert nano-second to second.
 */
double ns2sec(const int64_t ns);

/**
 * Start timer.
 */
struct timespec tic();

/**
 * Stop timer and return number of seconds.
 */
float toc(struct timespec *tic);

/**
 * Stop timer and return miliseconds elasped.
 */
float mtoc(struct timespec *tic);

/**
 * Get time now in milliseconds since epoch
 */
double time_now();

/**
 * Profiler
 */
struct profiler_t {
  std::map<std::string, timespec> timers;
  std::map<std::string, std::vector<double>> record;

  profiler_t() {}

  void start(const std::string &key) { timers[key] = tic(); }

  float stop(const std::string &key) {
    if (timers.count(key) == 0) {
      FATAL("Key [%s] does not exist in profiler!", key.c_str());
    }

    record[key].push_back(toc(&timers[key]));
    return record[key].back();
  }

  void print(const std::string &key, const bool show_last = true) {
    if (record.count(key) == 0) {
      FATAL("Key [%s] does not exist in profiler!", key.c_str());
    }

    if (show_last) {
      printf("[%s]: %.4fs\n", key.c_str(), record[key].back());
    } else {
      printf("Total [%s]: %.4fs\n", key.c_str(), sum(record[key]));
    }
  }
};

} // namespace cartesian
