#pragma once

#include <unordered_map>

#include "camera/CameraGeometry.hpp"
#include "factors/Factor.hpp"
#include "factors/ParamBlock.hpp"
#include "imu/ImuGeometry.hpp"

namespace cartesian {

/**
 * Solver base-class
 */
class Solver {
private:
  // Settings
  bool verbose_ = false;
  int max_iter_ = 30;

  double initial_cost = 0.0;
  double final_cost = 0.0;
  double num_iterations = 0.0;

  std::unorderd_map<int, Factor::Ptr> residual_blocks_;
  std::unorderd_map<int, CameraGeometry::Ptr> camera_geometries_;
  std::unorderd_map<int, ImuGeometry::Ptr> imu_geometries_;

public:
  Solver() = default;
  virtual ~Solver() = default;

  /** Set verbose */
  bool setVerbose(const bool verbose);

  /** Set max iterations */
  bool setMaxIter(const int max_iter);

  /** Return number of residual blocks */
  size_t getNumResidualBlocks() const;

  /** Add camera geometry */
  int addCameraGeometry(CameraGeometry::Ptr &camera_geometry);

  /** Add imu geometry */
  int addImuGeometry(CameraGeometry::Ptr &imu_geometry);

  /** Solve */
  virtual void solve() = 0;
};

} // namespace cartesian
