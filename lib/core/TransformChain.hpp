#pragma once

#include <map>
#include <vector>

#include "DataType.hpp"
#include "StatusOr.hpp"

namespace cartesian {

/**
 * Transform Chain
 *
 * A graph of frames (cameras, calibration targets, ...) identified by an id,
 * with the measured transforms between them. Query the transform between any
 * two frames that are connected, directly or through other frames.
 *
 *     TransformChain chain;
 *     chain.insert(0, 1, T_01);        // Measurements of the pairs
 *     chain.insert(1, 2, T_12);
 *
 *     const StatusOr<Mat4> T_02 = chain.find(0, 2);
 *     if (T_02.ok() == false) {
 *       // The frames are not in the chain, or not connected
 *     }
 */
struct TransformChain {
  /** Measured transforms: adjlist[i][j] are the measurements of T_ij */
  std::map<int, std::map<int, std::vector<Mat4>>> adjlist;

  virtual ~TransformChain() = default;

  /** Insert a measurement of `T_ij`, between frames `i` and `j` */
  void insert(const int i, const int j, const Mat4 &T_ij);

  /**
   * Find the transform `T_ij` between frames `i` and `j`. The measurements of a
   * link are combined with their median, so that outliers do not matter, and
   * the links are chained along the shortest path between the frames. An
   * error if `i` or `j` is not in the chain, or if they are not connected.
   */
  StatusOr<Mat4> find(const int i, const int j) const;
};

} // namespace cartesian
