#pragma once

#include <memory>

#include "../core/DataType.hpp"

#include "ImuParams.hpp"

namespace cartesian {

/**
 * An IMU, its parameters and its extrinsic pose.
 *
 *     auto imu = std::make_shared<ImuGeometry>(0, imu_params, tf_vec());
 *     imu->setExtrinsic(T_C0S);
 */
struct ImuGeometry {
  using Ptr = std::shared_ptr<ImuGeometry>;

  int imu_id;
  ImuParams imu_params;
  Vec7 extrinsic;

  ImuGeometry(const int imu_id_,
              const ImuParams &imu_params_,
              const VecX &extrinsic_);

  /** Set extrinsic */
  void setExtrinsic(const Mat4 &transform);
};

} // namespace cartesian
