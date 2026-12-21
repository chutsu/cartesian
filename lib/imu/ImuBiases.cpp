#include "ImuBiases.hpp"

namespace cartesian {

ImuBiases::ImuBiases(const Vec3 &acc, const Vec3 &gyr) { biases << acc, gyr; }

Eigen::VectorBlock<Vec6, 3> ImuBiases::acc() { return biases.head<3>(); }

Eigen::VectorBlock<const Vec6, 3> ImuBiases::acc() const {
  return biases.head<3>();
}

Eigen::VectorBlock<Vec6, 3> ImuBiases::gyr() { return biases.tail<3>(); }

Eigen::VectorBlock<const Vec6, 3> ImuBiases::gyr() const {
  return biases.tail<3>();
}

double *ImuBiases::data() { return biases.data(); }

const double *ImuBiases::data() const { return biases.data(); }

} // namespace cartesian
