#include "Solver.hpp"

namespace cartesian {

Solver::setVerbose(const bool verbose) { this->verbose = verbose; }

Solver::setMaxIter(const int max_iter) { this->max_iter = max_iter; }

size_t Solver::getNumResidualBlocks() const { return residual_blocks.size(); }

void Solver::addCameraGeometry(CameraGeometry::Ptr &camera_geometry) {
  const int camera_index = camera_geometry->getCameraIndex();
  camera_geometry_[camera_index] = camera_geometry;
}

void Solver::addImuGeometry(ImuGeometry::Ptr &imu_geometry) {
  const int imu_index = imu_geometry->getImuIndex();
  imu_geometry_[imu_index] = imu_geometry;
}

} // namespace cartesian
