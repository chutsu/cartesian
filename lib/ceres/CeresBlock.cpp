#include "CeresBlock.hpp"

namespace cartesian {

CeresBlock add_factor(ceres::Problem &problem,
                      const FactorPtr &factor,
                      ceres::LossFunction *loss) {
  CeresBlock block;
  block.cost = CeresFactor::create(factor);
  block.id = problem.AddResidualBlock(block.cost.get(),
                                      loss,
                                      factor->get_param_ptrs());
  return block;
}

} // namespace cartesian
