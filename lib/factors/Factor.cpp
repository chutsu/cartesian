#include "Factor.hpp"

#include "../core/DataType.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../core/Macros.hpp"

namespace cartesian {

static int compare_jacobian(const std::string &jac_name,
                            const MatX &fdiff,
                            const MatX &jac,
                            const double tol,
                            const bool print) {
  // Pre-check
  if (jac.size() == 0) {
    LOG_ERROR("Provided analytical jacobian is empty!");
    return false;
  } else if (fdiff.size() == 0) {
    LOG_ERROR("Provided numerical jacobian is empty!");
    return false;
  } else if (fdiff.rows() != jac.rows()) {
    LOG_ERROR("rows(fdiff) != rows(jac)");
    return false;
  } else if (fdiff.cols() != jac.cols()) {
    LOG_ERROR("cols(fdiff) != cols(jac)");
    return false;
  }

  // Check if any of the values are beyond the tol
  const MatX delta = (fdiff - jac);
  bool failed = false;
  for (long i = 0; i < delta.rows(); i++) {
    for (long j = 0; j < delta.cols(); j++) {
      if (fabs(delta(i, j)) >= tol) {
        failed = true;
      }
    }
  }

  // Print result
  int retval = 0;
  if (failed) {
    if (print) {
      LOG_ERROR("Check [%s] failed!\n", jac_name.c_str());
      print_matrix("num diff jac", fdiff);
      print_matrix("analytical jac", jac);
      print_matrix("difference matrix", delta);
      // exit(-1);
    }
    retval = -1;

  } else {
    if (print) {
      printf("Check [%s] passed!\n", jac_name.c_str());
      print_matrix("num diff jac", fdiff);
      print_matrix("analytical jac", jac);
      print_matrix("difference matrix", delta);
    }
    retval = 0;
  }

  return retval;
}

/*******************************************************************************
 * FACTOR
 ******************************************************************************/

Factor::Factor(const std::string &type,
               const std::vector<double *> &param_ptrs,
               const std::vector<ParamBlock::Type> &param_types,
               const int num_residuals)
    : type{type}, param_ptrs{param_ptrs}, param_types{param_types},
      num_residuals{num_residuals} {}

int Factor::get_num_params() const { return param_ptrs.size(); }

const std::vector<ParamBlock::Type> &Factor::get_param_types() const {
  return param_types;
}

std::vector<int> Factor::get_param_sizes() const {
  std::vector<int> sizes;
  for (const auto param_type : param_types) {
    sizes.push_back(ParamBlock::get_param_size(param_type));
  }
  return sizes;
}

std::vector<double *> Factor::get_param_ptrs() const { return param_ptrs; }

bool Factor::check_jacobian(const int param_idx,
                            const std::string &jac_name,
                            const double step,
                            const double tol,
                            const bool verbose) const {
  // Setup
  const int r_size = num_residuals;
  const size_t num_params = param_ptrs.size();

  // Jacobians
  double **jac_ptrs = (double **) calloc(num_params, sizeof(double *));
  for (size_t i = 0; i < num_params; i++) {
    const int local_size = ParamBlock::get_local_size(param_types[i]);
    const auto jac_size = r_size * local_size;
    jac_ptrs[i] = (double *) calloc(jac_size, sizeof(double));
  }

  // Base-line
  VecX r = zeros(r_size, 1);
  eval(param_ptrs.data(), r.data(), jac_ptrs);

  // Finite difference
  double *param = param_ptrs[param_idx];
  const auto param_type = param_types[param_idx];
  const int param_local_size = ParamBlock::get_local_size(param_type);
  MatX fdiff = zeros(r_size, param_local_size);
  VecX r_fd = zeros(r_size, 1);
  for (int i = 0; i < param_local_size; i++) {
    ParamBlock::perturb(param_type, i, step, param);
    eval(param_ptrs.data(), r_fd.data(), nullptr);
    fdiff.col(i) = (r_fd - r) / step;
    ParamBlock::perturb(param_type, i, -step, param);
  }

  // Check jacobian
  Eigen::Map<MatXRowMajor> J(jac_ptrs[param_idx], r_size, param_local_size);
  const int retval = compare_jacobian(jac_name, fdiff, J, tol, verbose);

  // Clean up
  for (size_t i = 0; i < num_params; i++) {
    free(jac_ptrs[i]);
  }
  free(jac_ptrs);

  return (retval == 0) ? true : false;
}

} // namespace cartesian
