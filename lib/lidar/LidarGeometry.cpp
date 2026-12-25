#include "LidarGeometry.hpp"

namespace cartesian {

LidarGeometry::LidarGeometry(const int lidar_id, const Vec7 &extrinsic)
    : lidar_id{lidar_id}, extrinsic{extrinsic} {}

void LidarGeometry::set_extrinsic(const Mat4 &T_C0L) {
  extrinsic = tf_vec(T_C0L);
}

} // namespace cartesian
