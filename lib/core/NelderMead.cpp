#include "NelderMead.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

#include "Macros.hpp"

namespace cartesian {

NelderMead::Summary NelderMead::minimize(const CostFunction &f,
                                         const VecX &x0,
                                         const VecX &steps) const {
  // The coefficients, of [2] for the dimension n if adaptive, but n = 1 as
  // its sigma would be 0
  const int n = x0.size();
  const bool adapt = adaptive && n >= 2;
  const double a = adapt ? 1.0 : alpha;
  const double g = adapt ? 1.0 + 2.0 / n : gamma;
  const double r = adapt ? 0.75 - 0.5 / n : rho;
  const double s = adapt ? 1.0 - 1.0 / n : sigma;
  FATAL_ASSERT(a > 0.0, "Reflection alpha %f <= 0!", a);
  FATAL_ASSERT(g > 1.0 && g > a, "Expansion gamma %f <= 1 or alpha!", g);
  FATAL_ASSERT(r > 0.0 && r < 1.0, "Contraction rho %f not in (0, 1)!", r);
  FATAL_ASSERT(s > 0.0 && s < 1.0, "Shrink sigma %f not in (0, 1)!", s);

  // The first simplex
  std::vector<VecX> x(n + 1, x0);
  std::vector<double> fx(n + 1);
  for (int i = 0; i < n; i++) {
    x[i + 1](i) += steps(i);
  }
  int num_evals = 0;
  bool converged = false;
  for (int i = 0; i <= n; i++) {
    fx[i] = f(x[i]);
    num_evals++;
  }

  while (num_evals < max_evals) {
    // The vertices from the best to the worst
    std::vector<int> order(n + 1);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
      return fx[a] < fx[b];
    });
    const int best = order.front();
    const int worst = order.back();
    const int second = order[n - 1];
    if (std::abs(fx[worst] - fx[best]) < ftol) {
      converged = true;
      break;
    }

    // Each iteration replaces the worst vertex with a better point on the
    // line from it through the centroid of the others, or else shrinks the
    // simplex towards the best vertex. The centroid of the face opposite the
    // worst vertex, the vertices without it:
    VecX centroid = VecX::Zero(n);
    for (int i = 0; i <= n; i++) {
      centroid += (i == worst) ? VecX::Zero(n) : VecX(x[i] / n);
    }

    // Reflect: mirror the worst vertex through the centroid, `alpha` times as
    // far past the centroid as the worst vertex is before it, downhill if the
    // function falls away from the worst vertex
    const VecX xr = centroid + a * (centroid - x[worst]);
    const double fr = f(xr);
    num_evals++;

    // Expand: the reflection is better than every vertex, so the direction is
    // good, try `gamma` times as far past the centroid. Keep the better of the
    // reflection and the expansion, the simplex grows along a downhill
    // direction and speeds down long slopes
    if (fr < fx[best]) {
      const VecX xe = centroid + g * (centroid - x[worst]);
      const double fe = f(xe);
      num_evals++;
      x[worst] = (fe < fr) ? xe : xr;
      fx[worst] = std::min(fe, fr);
      continue;
    }

    // Accept the reflection: better than the second worst vertex, it is no
    // longer the worst, but not good enough to try expanding
    if (fr < fx[second]) {
      x[worst] = xr;
      fx[worst] = fr;
      continue;
    }

    // Contract: the reflection is no better than the second worst, the
    // simplex overshoots the valley. Try the point between the centroid and
    // the worst vertex, `rho` of the way to it, inside the simplex
    const VecX xc = centroid + r * (x[worst] - centroid);
    const double fc = f(xc);
    num_evals++;
    if (fc < fx[worst]) {
      x[worst] = xc;
      fx[worst] = fc;
      continue;
    }

    // Shrink: no point on the line improves on the worst vertex, the minimum
    // is likely within the simplex. Move every vertex towards the best one,
    // to `sigma` of its distance, n evaluations, to zoom in on it
    for (int i = 0; i <= n; i++) {
      if (i != best) {
        x[i] = x[best] + s * (x[i] - x[best]);
        fx[i] = f(x[i]);
        num_evals++;
      }
    }
  }

  // The summary, of the best vertex
  const auto it = std::min_element(fx.begin(), fx.end());
  Summary summary;
  summary.x = x[std::distance(fx.begin(), it)];
  summary.f_min = *it;
  summary.num_evals = num_evals;
  summary.converged = converged;
  return summary;
}

} // namespace cartesian
