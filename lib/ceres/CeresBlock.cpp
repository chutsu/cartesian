#include "CeresBlock.hpp"

#include "../factors/Factor.hpp"

namespace cartesian {

CeresBlock add_factor(ceres::Problem &problem,
                      const Factor::Ptr &factor,
                      ceres::LossFunction *loss) {
  CeresBlock block;
  block.cost = CeresFactor::create(factor);
  const auto param_ptrs = factor->get_param_ptrs();
  block.id = problem.AddResidualBlock(block.cost.get(), loss, param_ptrs);

  return block;
}

} // namespace cartesian
