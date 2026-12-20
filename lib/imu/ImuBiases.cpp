#include "ImuBiases.hpp"

namespace cartesian {

ImuBiases::ImuBiases(const Vec3 &acc, const Vec3 &gyr) {
  biases_ << acc, gyr;
}

Eigen::VectorBlock<Vec6, 3> ImuBiases::acc() { return biases_.head<3>(); }

Eigen::VectorBlock<const Vec6, 3> ImuBiases::acc() const {
  return biases_.head<3>();
}

Eigen::VectorBlock<Vec6, 3> ImuBiases::gyr() { return biases_.tail<3>(); }

Eigen::VectorBlock<const Vec6, 3> ImuBiases::gyr() const {
  return biases_.tail<3>();
}

Vec6 &ImuBiases::vec() { return biases_; }

const Vec6 &ImuBiases::vec() const { return biases_; }

double *ImuBiases::data() { return biases_.data(); }

const double *ImuBiases::data() const { return biases_.data(); }

} // namespace cartesian
