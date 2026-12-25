#pragma once

#include <deque>

#include "../core/DataType.hpp"

namespace cartesian {

/**
 * A buffer of timestamped IMU measurements.
 *
 *     ImuBuffer buffer;
 *     buffer.add(ts, acc, gyr);
 *
 *     // The measurements between two camera frames, to preintegrate
 *     const ImuBuffer window = buffer.extract(ts_i, ts_j);
 *     buffer.trim_before(ts_j); // Keeps one before ts_j to interpolate
 */
struct ImuBuffer {
  std::deque<timestamp_t> timestamps;
  std::deque<Vec3> acc_data;
  std::deque<Vec3> gyr_data;

  /** Get number of measurements */
  int size() const;

  /** Get timestamp */
  timestamp_t getTimestamp(const int index) const;

  /** Get accelerometer measurement */
  Vec3 getAcc(const int index) const;

  /** Get gyroscope measurement */
  Vec3 getGyr(const int index) const;

  /** Add measurement */
  void add(const timestamp_t ts, const Vec3 &acc, const Vec3 gyr);

  /** Trim */
  void trim(const timestamp_t ts_end);

  /**
   * Trim the measurements before `ts`, but keep the last measurement at or
   * before `ts`, so a later `extract` starting at `ts` can interpolate
   */
  void trim_before(const timestamp_t ts);

  /** Extract */
  ImuBuffer extract(const timestamp_t ts_start, const timestamp_t ts_end);

  /** Estimate attitude */
  Mat3 estimateAttitude(const int limit = -1) const;

  /** Print */
  void print() const;
};

} // namespace cartesian
