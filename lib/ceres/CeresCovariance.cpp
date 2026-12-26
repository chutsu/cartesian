#include "CeresCovariance.hpp"

#include <set>

#include "../core/Macros.hpp"

namespace cartesian {

Status CeresCovariance::estimate(ceres::Problem &problem,
                                 const Params &params,
                                 const double variance) {
  blocks.clear();
  covar.resize(0, 0);

  // Check the parameters, Ceres aborts for the bad ones
  std::set<const double *> unique;
  for (const auto &[name, ptr] : params) {
    const char *n = name.c_str();
    if (problem.HasParameterBlock(ptr) == false) {
      return STATUS_ERROR(INVALID_ARGUMENT, "No parameter [%s]!", n);
    }
    if (problem.IsParameterBlockConstant(ptr)) {
      return STATUS_ERROR(INVALID_ARGUMENT, "Parameter [%s] is fixed!", n);
    }
    if (unique.insert(ptr).second == false) {
      return STATUS_ERROR(INVALID_ARGUMENT, "Parameter [%s] is twice!", n);
    }
  }
  if (params.empty()) {
    return {};
  }

  // Every pair of the parameters
  std::vector<const double *> ptrs;
  for (const auto &[_, ptr] : params) {
    ptrs.push_back(ptr);
  }
  ceres::Covariance covariance(options);
  if (covariance.Compute(ptrs, &problem) == false) {
    return STATUS_ERROR(FAILED_PRECONDITION, "Parameters not constrained!");
  }

  // The joint covariance, in the order of the names
  std::map<std::string, Block> layout;
  int size = 0;
  for (const auto &[name, ptr] : params) {
    const int block_size = problem.ParameterBlockTangentSize(ptr);
    layout[name] = Block{size, block_size};
    size += block_size;
  }
  MatXRowMajor joint(size, size);
  double *data = joint.data();
  const bool ok = covariance.GetCovarianceMatrixInTangentSpace(ptrs, data);
  FATAL_ASSERT(ok, "Failed to get the covariance!");
  blocks = layout;
  covar = variance * joint;

  return {};
}

VecX CeresCovariance::get_sigma(const std::string &name) const {
  return get_covariance(name).diagonal().cwiseSqrt();
}

MatX CeresCovariance::get_covariance(const std::string &name) const {
  return get_covariance(name, name);
}

MatX CeresCovariance::get_covariance(const std::string &name_i,
                                     const std::string &name_j) const {
  const Block &i = get_block(name_i);
  const Block &j = get_block(name_j);
  return covar.block(i.offset, j.offset, i.size, j.size);
}

MatX CeresCovariance::get_joint_covariance(
    const std::vector<std::string> &names) const {
  // The rows and columns of the parameters in the covariance of all of them
  std::vector<int> idx;
  for (const auto &name : names) {
    const Block &block = get_block(name);
    for (int i = 0; i < block.size; i++) {
      idx.push_back(block.offset + i);
    }
  }
  return covar(idx, idx);
}

const CeresCovariance::Block &
CeresCovariance::get_block(const std::string &name) const {
  const auto it = blocks.find(name);
  FATAL_ASSERT(it != blocks.end(), "No covariance of [%s]!", name.c_str());
  return it->second;
}

} // namespace cartesian
