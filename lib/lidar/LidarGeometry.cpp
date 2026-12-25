#include "LidarGeometry.hpp"

namespace cartesian {

LidarGeometry::LidarGeometry(const int lidar_id, const Vec7 &extrinsic)
    : lidar_id{lidar_id}, extrinsic{extrinsic} {}

void LidarGeometry::set_extrinsic(const Mat4 &pose) {
  extrinsic = tf_vec(pose);
}

} // namespace cartesian
