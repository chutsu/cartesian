#pragma once
#include <memory>

#include <ceres/ceres.h>

#include "CeresFactor.hpp"

namespace cartesian {

/** Residual block of a factor in a Ceres problem */
struct CeresBlock {
  CeresFactor::Ptr cost;
  ceres::ResidualBlockId id = nullptr;
};

/**
 * Add `factor` to `problem` with an optional robust `loss`. The returned cost
 * function has to be kept alive while the residual block is in the problem.
 */
CeresBlock add_factor(ceres::Problem &problem,
                      const Factor::Ptr &factor,
                      ceres::LossFunction *loss = nullptr);

} // namespace cartesian
