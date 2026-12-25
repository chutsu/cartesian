#pragma once

/**
 * Time: timestamps in nanoseconds, timers and a profiler.
 *
 * Contents:
 *
 * - Timestamps:
 *   - `timestamp_print`: Print a timestamp
 *   - `sec2ts`: Seconds to timestamp [ns]
 *   - `ts2sec`: Timestamp [ns] to seconds
 *   - `tsdecomp`: Timestamp to seconds and nanoseconds
 *   - `tsform`: Seconds and nanoseconds to timestamp
 *   - `ns2sec`: Nanoseconds to seconds
 *
 * - Timers:
 *   - `tic`: Start a timer
 *   - `toc`: Time since tic [s]
 *   - `mtoc`: Time since tic [ms]
 *   - `time_now`: Time of day [s]
 *
 * - Profiler:
 *   - `Profiler`: Named timers and their records
 *
 * Examples:
 *
 *     const timestamp_t ts = sec2ts(1.5); // 1500000000
 *     ts2sec(ts);                      // 1.5
 *
 *     struct timespec t = tic();
 *     ...
 *     printf("%f [s]\n", toc(&t));     // Also mtoc() [ms]
 *
 *     Profiler profiler;
 *     profiler.start("solve");
 *     ...
 *     profiler.stop("solve");
 *     profiler.print("solve");
 */

#include <map>
#include <string>
#include <vector>

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * TIMESTAMPS
 ******************************************************************************/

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

/*******************************************************************************
 * TIMERS
 ******************************************************************************/

/**
 * Get time now in milliseconds since epoch
 */
double time_now();

/*******************************************************************************
 * PROFILER
 ******************************************************************************/

/**
 * Profiler: named timers, and the times they recorded, to time parts of a
 * program over many runs.
 *
 *     Profiler profiler;
 *     for (int i = 0; i < 10; i++) {
 *       profiler.start("solve");
 *       ...
 *       profiler.stop("solve");
 *     }
 *     profiler.print("solve", false); // The total time of the 10 runs
 */
struct Profiler {
  std::map<std::string, timespec> timers;            ///< Start of each timer
  std::map<std::string, std::vector<double>> record; ///< Times of each [s]

  /** Start the timer `key` */
  void start(const std::string &key);

  /** Stop the timer `key`, records and returns its time [s] */
  float stop(const std::string &key);

  /** Print the last time of `key`, or its total if not `show_last` */
  void print(const std::string &key, const bool show_last = true);
};

} // namespace cartesian
