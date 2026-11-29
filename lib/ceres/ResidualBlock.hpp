#pragma once
#include <map>
#include <ceres/ceres.h>

#include "../core/Core.hpp"
#include "ParamBlock.hpp"

namespace cartesian {

// Forward declaration
class ResidualBlock;
using ResidualBlockPtr = std::shared_ptr<ResidualBlock>;
using ResidualBlockPtrs = std::vector<ResidualBlockPtr>;

/**
 * Linearization points of parameter blocks, by their pointer. For first
 * estimate jacobians: the jacobians are evaluated at these values instead of
 * the current ones, so that the factors stay consistent with a marginalization
 * prior that was linearized at them.
 */
using LinPoints = std::map<const double *, VecX>;
using LinPointsPtr = std::shared_ptr<const LinPoints>;

/** Residual Block */
class ResidualBlock : public ceres::CostFunction {
protected:
  // Data
  std::string type_;
  std::vector<double *> param_ptrs_;
  std::vector<ParamBlock::Type> param_types_;
  LinPointsPtr lin_points_; // First estimates of the parameters, if any

public:
  /** Constructor */
  ResidualBlock() = delete;
  ResidualBlock(const std::string &type,
                const std::vector<double *> &param_ptrs,
                const std::vector<ParamBlock::Type> &param_types,
                const int num_residuals);

  /** Destructor */
  virtual ~ResidualBlock() = default;

  /** Get type */
  std::string get_type() const;

  /** Get number of parameter blocks */
  int get_num_params() const;

  /** Get parameter types */
  const std::vector<ParamBlock::Type> &get_param_types() const;

  /** Get parameter block pointers */
  std::vector<double *> get_param_ptrs() const;

  /** Evaluate with minimal jacobians */
  virtual bool eval(double const *const *params,
                    double *res,
                    double **jacs = nullptr) const = 0;

  /**
   * Use first estimate jacobians: the parameters in `lin_points` are at their
   * value in it when the jacobians are evaluated, the residual is not affected
   */
  void set_lin_points(const LinPointsPtr &lin_points);

  /** Evaluate like `eval`, with the jacobians at the first estimates if any */
  bool eval_fej(double const *const *params,
                double *res,
                double **jacs = nullptr) const;

  /** Check jacobian */
  bool check_jacobian(const int param_idx,
                      const std::string &jac_name,
                      const double step = 1e-8,
                      const double tol = 1e-4,
                      const bool verbose = false) const;

  /** Ceres solver evaluate */
  bool Evaluate(double const *const *params,
                double *res,
                double **jacs = nullptr) const;
};

} // namespace cartesian
