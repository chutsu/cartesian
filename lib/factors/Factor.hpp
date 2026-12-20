#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "../core/Core.hpp"

#include "ParamBlock.hpp"

namespace cartesian {

// Forward declaration
class Factor;
using FactorPtr = std::shared_ptr<Factor>;
using FactorPtrs = std::vector<FactorPtr>;

/**
 * Robust loss as the weight it gives to a residual, rho'(s) where s is the
 * squared norm of the residual. Empty for none.
 */
using RobustLoss = std::function<double(const double)>;

/**
 * Factor
 *
 * A residual over a set of parameter blocks, independent of any solver. It
 * evaluates its residuals and the jacobians w.r.t. the minimal (tangent space)
 * parameters, so that any solver can use it. See `CeresFactor` to use a factor
 * in a Ceres problem.
 */
class Factor {
protected:
  // Data
  std::string type_;
  std::vector<double *> param_ptrs_;
  std::vector<ParamBlock::Type> param_types_;
  int num_residuals_;

public:
  /** Constructor */
  Factor() = delete;
  Factor(const std::string &type,
         const std::vector<double *> &param_ptrs,
         const std::vector<ParamBlock::Type> &param_types,
         const int num_residuals);

  /** Destructor */
  virtual ~Factor() = default;

  /** Get type */
  std::string get_type() const;

  /** Get number of residuals */
  int num_residuals() const;

  /** Get number of parameter blocks */
  int get_num_params() const;

  /** Get parameter types */
  const std::vector<ParamBlock::Type> &get_param_types() const;

  /** Get the size of each parameter block */
  std::vector<int> get_param_sizes() const;

  /** Get parameter block pointers */
  std::vector<double *> get_param_ptrs() const;

  /**
   * Evaluate the residuals `res` and, if `jacs` is not null, the jacobians
   * w.r.t. the minimal parameters. `jacs[i]` is a row-major `num_residuals x
   * local_size` matrix, or nullptr if it is not needed.
   */
  virtual bool eval(double const *const *params,
                    double *res,
                    double **jacs = nullptr) const = 0;

  /** Check jacobian */
  bool check_jacobian(const int param_idx,
                      const std::string &jac_name,
                      const double step = 1e-8,
                      const double tol = 1e-4,
                      const bool verbose = false) const;
};

} // namespace cartesian
