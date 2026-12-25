#pragma once

/**
 * Algebra: signs, float comparison, binomial coefficients and ranges.
 *
 * Contents:
 *
 * - Numbers:
 *   - `sign`: Sign of a number, 0 within 1e-4 of zero
 *   - `fltcmp`: Compare two floats within 1e-4, -1, 0 or 1
 *   - `binomial`: Binomial coefficient n choose k
 *
 * - Ranges:
 *   - `linspace`: Evenly spaced values between two values
 *
 * Examples:
 *
 *     sign(-2.0);                      // -1, 0 within 1e-4 of zero
 *     fltcmp(1.0, 1.00005);            // 0, equal within 1e-4
 *     binomial(5, 2);                  // 10
 *     linspace(0.0, 1.0, 5);           // {0, 0.25, 0.5, 0.75, 1}
 */

#include <vector>

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * NUMBERS
 ******************************************************************************/

/**
 * Sign of number
 *
 * @param[in] x Number to check sign
 * @return
 *    - 0: Number is zero
 *    - 1: Positive number
 *    - -1: Negative number
 */
int sign(const double x);

/**
 * Floating point comparator
 *
 * @param[in] f1 First value
 * @param[in] f2 Second value
 * @return
 *    - 0: if equal
 *    - 1: if f1 > f2
 *    - -1: if f1 < f2
 */
int fltcmp(const double f1, const double f2);

/**
 * Calculate binomial coefficient
 *
 * @param[in] n
 * @param[in] k
 * @returns Binomial coefficient
 */
double binomial(const double n, const double k);

/*******************************************************************************
 * RANGES
 ******************************************************************************/

/**
 * Return evenly spaced numbers over a specified interval.
 */
template <typename T>
std::vector<T> linspace(const T start, const T end, const int num) {
  std::vector<T> linspaced;

  if (num == 0) {
    return linspaced;
  }
  if (num == 1) {
    linspaced.push_back(start);
    return linspaced;
  }

  const double diff = static_cast<double>(end - start);
  const double delta = diff / static_cast<double>(num - 1);
  for (int i = 0; i < num - 1; ++i) {
    linspaced.push_back(start + delta * i);
  }
  linspaced.push_back(end);
  return linspaced;
}

} // namespace cartesian
