#pragma once

/**
 * TransformChain: the transform between two frames from measurements of the
 * transforms between pairs of frames, chained along the shortest path.
 *
 * Contents:
 *
 * - Chain:
 *   - `TransformChain`: Graph of frames and the transforms between them
 *   - `TransformChain::insert`: Insert a measured transform between two frames
 *   - `TransformChain::find`: Transform between two frames, chained
 *
 * Examples:
 *
 *     TransformChain chain;
 *     chain.insert(0, 1, T_01);        // Measurements of the pairs
 *     chain.insert(1, 2, T_12);
 *
 *     Mat4 T_02;
 *     if (chain.find(0, 2, T_02) != 0) {
 *       // The frames are not connected
 *     }
 */
#include <map>
#include <vector>

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * CHAIN
 ******************************************************************************/

/**
 * Transform Chain
 *
 * A graph of frames (cameras, calibration targets, ...) identified by an id,
 * with the measured transforms between them. Query the transform between any
 * two frames that are connected, directly or through other frames.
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
   * the links are chained along the shortest path between the frames. Returns 0
   * on success, -1 if `i` or `j` is not in the chain and -2 if they are not
   * connected.
   */
  int find(const int i, const int j, Mat4 &T_ij) const;
};

} // namespace cartesian
