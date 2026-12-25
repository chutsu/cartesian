#include "TransformChain.hpp"

#include <deque>
#include <limits>

#include "LinearAlgebra.hpp"
#include "SO3.hpp"
#include "Statistics.hpp"
#include "Transform.hpp"

namespace cartesian {

/**
 * Median of the transforms: the median of every axis of the translations, and
 * of the rotation vectors of the rotations relative to the most central one
 * (the one with the smallest sum of angles to the others), which is robust to
 * outliers like the median is.
 */
static Mat4 median_transform(const std::vector<Mat4> &transforms) {
  // Rotation closest to all the others
  std::vector<Mat3> rotations;
  for (const auto &T : transforms) {
    rotations.push_back(tf_rot(T));
  }
  size_t center = 0;
  double min_sum = std::numeric_limits<double>::max();
  for (size_t i = 0; i < rotations.size(); i++) {
    double sum = 0.0;
    for (size_t j = 0; j < rotations.size(); j++) {
      sum += SO3::log(rotations[i].transpose() * rotations[j]).norm();
    }
    if (sum < min_sum) {
      min_sum = sum;
      center = i;
    }
  }

  // Median of every axis
  std::vector<double> r[3];
  std::vector<double> w[3];
  for (size_t i = 0; i < transforms.size(); i++) {
    const Vec3 r_i = tf_trans(transforms[i]);
    const Vec3 w_i = SO3::log(rotations[center].transpose() * rotations[i]);
    for (int k = 0; k < 3; k++) {
      r[k].push_back(r_i(k));
      w[k].push_back(w_i(k));
    }
  }
  const Vec3 r_med{median(r[0]), median(r[1]), median(r[2])};
  const Vec3 w_med{median(w[0]), median(w[1]), median(w[2])};
  return tf(Mat3{rotations[center] * SO3::exp(w_med)}, r_med);
}

void TransformChain::insert(const int i, const int j, const Mat4 &T_ij) {
  adjlist[i][j].push_back(T_ij);
  adjlist[j][i].push_back(T_ij.inverse());
}

StatusOr<Mat4> TransformChain::find(const int i, const int j) const {
  // Median of the measurements of a link
  auto link_transform = [&](const int a, const int b) {
    return median_transform(adjlist.at(a).at(b));
  };

  // Straight-forward case
  if (i == j) {
    return Mat4{Mat4::Identity()};
  }

  // Check if both frames are in the chain
  if (adjlist.count(i) == 0 || adjlist.count(j) == 0) {
    const int k = adjlist.count(i) ? j : i;
    return STATUS_ERROR(NOT_FOUND, "Frame [%d] is not in the chain!", k);
  }

  // Check if we have a direct link
  if (adjlist.at(i).count(j)) {
    return link_transform(i, j);
  }

  // Breadth first search for the shortest path from i to j
  std::deque<int> queue{i};
  std::map<int, int> parents; // Frame -> frame it was reached from
  parents[i] = i;
  while (queue.empty() == false && parents.count(j) == 0) {
    const int parent = queue.front();
    queue.pop_front();
    for (const auto &[child, _] : adjlist.at(parent)) {
      if (parents.count(child) == 0) {
        parents[child] = parent;
        queue.push_back(child);
      }
    }
  }
  if (parents.count(j) == 0) {
    return STATUS_ERROR(NOT_CONNECTED, "Frames [%d] and [%d]!", i, j);
  }

  // Chain the links along the path from j back to i, T_ij = T_i,n1 * T_n1,n2..
  Mat4 T_ij = Mat4::Identity();
  for (int child = j; child != i; child = parents.at(child)) {
    T_ij = link_transform(parents.at(child), child) * T_ij;
  }
  return T_ij;
}

} // namespace cartesian
