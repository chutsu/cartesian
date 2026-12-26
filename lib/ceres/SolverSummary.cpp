#include "SolverSummary.hpp"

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
  // De-whitened by the variance of the whitened residuals
  const bool dof = (num_residuals > num_params);
  const double variance = (scale && dof) ? reduced_chi2 : 1.0;
  CeresCovariance estimator;
  RETURN_IF_ERROR(estimator.estimate(problem, params, variance));
  for (const auto &[name, _] : params) {
    covariances[name] = estimator.get_covariance(name);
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
