#pragma once

/**
 * CeresBlock: a factor added to a Ceres problem, its cost function and residual
 * block.
 *
 * Contents:
 *
 * - Residual blocks:
 *   - `CeresBlock`: Cost function and residual block id
 *   - `add_factor`: Add a factor to a problem, with a robust loss
 *
 * Examples:
 *
 *     ceres::HuberLoss loss{1.0};
 *     const CeresBlock block = add_factor(problem, factor, &loss);
 *     ...
 *     problem.RemoveResidualBlock(block.id);
 */

#include <memory>

#include <ceres/ceres.h>

#include "CeresFactor.hpp"

namespace cartesian {

/*******************************************************************************
 * RESIDUAL BLOCKS
 ******************************************************************************/

/**
 * Residual block of a factor in a Ceres problem
 *
 *     const CeresBlock block = add_factor(problem, factor);
 *     ...
 *     problem.RemoveResidualBlock(block.id);
 */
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
