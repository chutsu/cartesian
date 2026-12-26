#include "SolverSummary.hpp"

#include <utility>
#include <vector>

namespace cartesian {

SolverSummary::SolverSummary(const ceres::Solver::Summary &summary)
    : converged{summary.termination_type == ceres::CONVERGENCE},
      usable{summary.IsSolutionUsable()}, message{summary.message},
      num_iterations{static_cast<int>(summary.iterations.size())},
      num_residuals{summary.num_residuals_reduced},
      num_params{summary.num_effective_parameters_reduced},
      initial_cost{summary.initial_cost},
      final_cost{summary.final_cost}, time{summary.total_time_in_seconds} {
  const int dof = num_residuals - num_params;
  reduced_chi2 = (dof > 0) ? 2.0 * final_cost / dof : 0.0;
}

Status SolverSummary::estimate_covariances(ceres::Problem &problem,
                                           const Params &params,
                                           const bool scale) {
  for (const auto &[name, ptr] : params) {
    if (problem.HasParameterBlock(ptr) == false) {
      const char *n = name.c_str();
      return STATUS_ERROR(INVALID_ARGUMENT, "No parameter [%s]!", n);
    }
    if (problem.IsParameterBlockConstant(ptr)) {
      const char *n = name.c_str();
      return STATUS_ERROR(INVALID_ARGUMENT, "Parameter [%s] is fixed!", n);
    }
  }

  // The covariance blocks of the parameters, also between them
  std::vector<std::pair<const double *, const double *>> blocks;
  for (const auto &[_, ptr] : params) {
    blocks.emplace_back(ptr, ptr);
  }
  ceres::Covariance::Options options;
  ceres::Covariance covariance(options);
  if (covariance.Compute(blocks, &problem) == false) {
    return STATUS_ERROR(FAILED_PRECONDITION, "Parameters not constrained!");
  }

  // The covariances, de-whitened by the variance of the whitened residuals
  const bool dof = (num_residuals > num_params);
  const double variance = (scale && dof) ? reduced_chi2 : 1.0;
  for (const auto &[name, ptr] : params) {
    const int size = problem.ParameterBlockTangentSize(ptr);
    Eigen::Matrix<double, -1, -1, Eigen::RowMajor> covar(size, size);
    covariance.GetCovarianceBlockInTangentSpace(ptr, ptr, covar.data());
    covariances[name] = variance * covar;
  }
  return {};
}

VecX SolverSummary::get_sigma(const std::string &name) const {
  return covariances.at(name).diagonal().cwiseSqrt();
}

void SolverSummary::print(FILE *fp) const {
  fprintf(fp, "summary:\n");
  fprintf(fp, "  converged: %s\n", converged ? "true" : "false");
  fprintf(fp, "  message: \"%s\"\n", message.c_str());
  fprintf(fp, "  num_iterations: %d\n", num_iterations);
  fprintf(fp, "  num_residuals: %d\n", num_residuals);
  fprintf(fp, "  num_params: %d\n", num_params);
  fprintf(fp, "  initial_cost: %e\n", initial_cost);
  fprintf(fp, "  final_cost: %e\n", final_cost);
  fprintf(fp, "  reduced_chi2: %f\n", reduced_chi2);
  fprintf(fp, "  time: %f  # [s]\n", time);
  for (const auto &[name, covar] : covariances) {
    const VecX sigma = get_sigma(name);
    fprintf(fp, "  %s_sigma: [", name.c_str());
    for (int i = 0; i < sigma.size(); i++) {
      fprintf(fp, "%s%.3e", (i == 0) ? "" : ", ", sigma(i));
    }
    fprintf(fp, "]\n");
  }
  fprintf(fp, "\n");
}

} // namespace cartesian
