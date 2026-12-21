#pragma once

#include <memory>

#include "../core/DataType.hpp"

#include "ImuParams.hpp"

namespace cartesian {

/** IMU Geometry */
struct ImuGeometry {
  using Ptr = std::shared_ptr<ImuGeometry>;

  int imu_id;
  ImuParams imu_params;
  Vec7 extrinsic;

  ImuGeometry() = delete;
  ImuGeometry(const int imu_id_,
              const ImuParams &imu_params_,
              const VecX &extrinsic_);
  virtual ~ImuGeometry() = default;

  /** Set extrinsic */
  void setExtrinsic(const Mat4 &transform);
};

} // namespace cartesian
