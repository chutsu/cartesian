#include "CeresFactor.hpp"

#include "../core/DataType.hpp"
#include "../core/Macros.hpp"
#include "../factors/Factor.hpp"

namespace cartesian {

/*******************************************************************************
 * COST FUNCTION
 ******************************************************************************/

CeresFactor::CeresFactor(const Factor::Ptr &factor) : factor{factor} {
  set_num_residuals(factor->num_residuals);
  auto block_sizes = mutable_parameter_block_sizes();
  for (const auto param_type : factor->get_param_types()) {
    block_sizes->push_back(ParamBlock::get_param_size(param_type));
  }
}

CeresFactor::Ptr CeresFactor::create(const Factor::Ptr &factor) {
  return std::make_shared<CeresFactor>(factor);
}

std::vector<double *> CeresFactor::get_param_ptrs() const {
  return factor->get_param_ptrs();
}

bool CeresFactor::Evaluate(double const *const *params,
                           double *res,
                           double **jacs) const {
  const int r_size = factor->num_residuals;
  const int num_params = factor->get_num_params();
  const auto &param_types = factor->get_param_types();

  // Without jacobians there is nothing to expand
  if (jacs == nullptr) {
    return factor->eval(params, res, nullptr);
  }

  // Minimal jacobians, only the ones Ceres asks for
  std::vector<MatXRowMajor> min_jacs(num_params);
  std::vector<double *> min_jac_ptrs(num_params, nullptr);
  for (int i = 0; i < num_params; i++) {
    if (jacs[i] != nullptr) {
      const int local_size = ParamBlock::get_local_size(param_types[i]);
      min_jacs[i] = MatXRowMajor::Zero(r_size, local_size);
      min_jac_ptrs[i] = min_jacs[i].data();
    }
  }
  if (factor->eval(params, res, min_jac_ptrs.data()) == false) {
    return false;
  }

  // Expand to the size of the parameters
  for (int i = 0; i < num_params; i++) {
    if (jacs[i] == nullptr) {
      continue;
    }

    using Type = ParamBlock::Type;
    const auto param_type = param_types[i];
    const int param_size = ParamBlock::get_param_size(param_type);
    const int local_size = ParamBlock::get_local_size(param_type);
    const bool pose = param_type == Type::POSE;
    const bool extrinsic = param_type == Type::EXTRINSIC;
    const bool fiducial = param_type == Type::FIDUCIAL;
    if (param_size == local_size) {
      Eigen::Map<MatXRowMajor>(jacs[i], r_size, param_size) = min_jacs[i];
    } else if (pose || extrinsic || fiducial) {

      Eigen::Map<MatXRowMajor> J(jacs[i], r_size, param_size);
      J.setZero();
      J.leftCols(local_size) = min_jacs[i];
    } else {
      FATAL("Not implemented!");
    }
  }

  return true;
}

/*******************************************************************************
 * ROBUST LOSS
 ******************************************************************************/

RobustLoss ceres_robust_loss(const ceres::LossFunction *loss) {
  if (loss == nullptr) {
    return nullptr;
  }
  return [loss](const double squared_norm) {
    double rho[3];
    loss->Evaluate(squared_norm, rho);
    return rho[1];
  };
}

} // namespace cartesian
