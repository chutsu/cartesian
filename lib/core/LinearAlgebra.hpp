#pragma once

/**
 * LinearAlgebra: creating, stacking, converting and printing matrices, and
 * rank, null space, pseudo inverse and Schur complement.
 *
 * Contents:
 *
 * - Printing:
 *   - `print_shape`: Print the rows and cols of a matrix or vector
 *   - `print_array`: Print an array
 *   - `print_vector`: Print a vector
 *   - `print_matrix`: Print a matrix
 *   - `print_quaternion`: Print a quaternion
 *
 * - Conversions:
 *   - `array2str`: Array to a string
 *   - `array2vec`: Array to a vector
 *   - `vec2array`: Vector to an array
 *   - `mat2array`: Matrix to an array
 *   - `quat2array`: Quaternion to an array
 *   - `mat2vec`: Rows or columns of a matrix
 *   - `mat2vec3`: Rows or columns of a matrix as 3D vectors
 *   - `mat2vec2`: Rows or columns of a matrix as 2D vectors
 *   - `vecs2mat`: 3D vectors to homogeneous columns of a matrix
 *   - `vec2str`: Vector to a string, "[1, 2, 3]"
 *   - `arr2str`: Array to a string
 *   - `mat2str`: Matrix to a string
 *   - `load_matrix`: Matrix from and to column major values
 *
 * - Creating and stacking:
 *   - `zeros`: Matrix of zeros
 *   - `eye`: Identity matrix
 *   - `ones`: Matrix of ones
 *   - `hstack`: Stack matrices side by side
 *   - `vstack`: Stack matrices on top of each other
 *   - `dstack`: Block diagonal matrix
 *
 * - Operations:
 *   - `normalize`: Vector of unit length
 *   - `skew`: Skew symmetric matrix, skew(w) * v = w x v
 *   - `skewsq`: Square of the skew symmetric matrix
 *   - `enforce_psd`: Symmetric matrix with a positive diagonal
 *   - `equals`: Compare matrices within 1e-4
 *
 * - Decompositions:
 *   - `cond`: Condition number
 *   - `nullspace`: Null space
 *   - `pinv`: Pseudo inverse
 *   - `rank`: Rank
 *   - `full_rank`: Check the rank is full
 *   - `schurs_complement`: Marginalize parameters with the Schur complement
 *
 * Examples:
 *
 *     const MatX A = zeros(2, 3);      // Also eye(), ones()
 *     const MatX B = hstack(A, ones(2, 1)); // Also vstack(), dstack()
 *     const Mat3 S = skew(w);          // S * v = w.cross(v)
 *
 *     rank(A);
 *     const MatX N = nullspace(A);     // A * N = 0
 *     const MatX A_pinv = pinv(A);
 *
 *     print_matrix("A", A);
 *     const std::string s = vec2str(v); // "[1, 2, 3]"
 */

#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * PRINTING
 ******************************************************************************/

/**
 * Print shape of a matrix
 *
 * @param[in] name Name of matrix
 * @param[in] A Matrix
 */
void print_shape(const std::string &name, const MatX &A);

/**
 * Print shape of a vector
 *
 * @param[in] name Name of vector
 * @param[in] v Vector
 */
void print_shape(const std::string &name, const VecX &v);

/**
 * Print array
 *
 * @param[in] name Name of array
 * @param[in] array Target array
 * @param[in] size Size of target array
 */
void print_array(const std::string &name,
                 const double *array,
                 const size_t size);

/**
 * Print vector `v` with a `name`.
 */
void print_vector(const std::string &name, const VecX &v);

/**
 * Print vector `v` with a `name`.
 */
void print_vector(const std::string &name, const double *v, const int N);

/**
 * Print matrix `m` with a `name`.
 */
void print_matrix(const std::string &name,
                  const MatX &m,
                  const std::string &indent = "");

/**
 * Print quaternion `q` with a `name`.
 */
void print_quaternion(const std::string &name, const Quat &q);

/*******************************************************************************
 * CONVERSIONS
 ******************************************************************************/

/**
 * Array to string
 *
 * @param[in] array Target array
 * @param[in] size Size of target array
 * @returns String of array
 */
std::string array2str(const double *array, const size_t size);

/**
 * Convert double array to Eigen::Vector
 *
 * @param[in] x Input array
 * @param[in] size Size of input array
 * @param[out] y Output vector
 */
void array2vec(const double *x, const size_t size, VecX &y);

/**
 * Vector to array
 *
 * @param[in] v Vector
 * @returns Array
 */
double *vec2array(const VecX &v);

/**
 * Matrix to array
 *
 * @param[in] m Matrix
 * @returns Array
 */
double *mat2array(const MatX &m);

/**
 * Quaternion to array
 *
 * *VERY IMPORTANT*: The returned array is (x, y, z, w).
 *
 * @param[in] q Quaternion
 * @returns Array
 */
double *quat2array(const Quat &q);

/**
 * Vector to array
 *
 * @param[in] v Vector
 * @param[out] out Output array
 */
void vec2array(const VecX &v, double *out);

/**
 * Matrix to array
 *
 * @param[in] m Matrix
 * @param[in] out Output array
 */
void mat2array(const MatX &m, double *out);

/**
 * Matrix to list of vectors
 *
 * @param[in] m Matrix
 * @param[in] row_wise Row wise
 * @returns Vectors
 */
std::vector<VecX> mat2vec(const MatX &m, const bool row_wise = true);

/**
 * Matrix to list of vectors of size 3
 *
 * @param[in] m Matrix
 * @param[in] row_wise Row wise
 * @returns Vectors
 */
Vec3s mat2vec3(const MatX &m, const bool row_wise = true);

/**
 * Matrix to list of vectors of size 3
 *
 * @param[in] m Matrix
 * @param[in] row_wise Row wise
 * @returns Vectors
 */
Vec2s mat2vec2(const MatX &m, const bool row_wise = true);

/**
 * Vectors to matrix
 */
MatX vecs2mat(const Vec3s &vs);

/**
 * Vector to string
 *
 * @param[in] v Vector
 * @param[in] brackets Brakcets around vector string
 * @param[in] max_digits Max digits
 * @returns Vector as a string
 */
std::string vec2str(const VecX &v,
                    const bool brackets = true,
                    const bool max_digits = false);

/**
 * Vector to string
 *
 * @param[in] v Vector
 * @param[in] brackets Brakcets around vector string
 * @param[in] max_digits Max digits
 * @returns Vector as a string
 */
template <typename T>
std::string vec2str(const std::vector<T> &v,
                    const bool brackets = true,
                    const bool max_digits = false) {
  std::ostringstream ss;

  if (max_digits) {
    typedef std::numeric_limits<double> numeric_limits;
    ss << std::setprecision(numeric_limits::max_digits10);
  }

  if (brackets) {
    ss << "[";
  }

  for (int i = 0; i < v.size(); i++) {
    ss << v.at(i);
    if ((i + 1) != v.size()) {
      ss << ", ";
    }
  }

  if (brackets) {
    ss << "]";
  }

  return ss.str();
}

/**
 * Array to string
 *
 * @param[in] arr Array
 * @param[in] len Length of array
 * @param[in] brackets Brakcets around vector string
 * @returns Array as a string
 */
std::string arr2str(const double *arr, const size_t len, bool brackets = true);

/**
 * Matrix to string
 *
 * @param[in] m Matrix
 * @param[in] indent Indent string
 * @returns Array as a string
 */
std::string mat2str(const MatX &m,
                    const std::string &indent = "  ",
                    const bool max_digits = false);

/**
 * Load std::vector of doubles to an Eigen::Matrix
 *
 * @param[in] x Matrix values
 * @param[in] rows Number of matrix rows
 * @param[in] cols Number of matrix colums
 * @param[out] y Output matrix
 */
void load_matrix(const std::vector<double> &x,
                 const int rows,
                 const int cols,
                 MatX &y);

/**
 * Load an Eigen::Matrix into a std::vector of doubles
 *
 * @param[in] A Matrix
 * @param[out] x Output vector of matrix values
 */
void load_matrix(const MatX &A, std::vector<double> &x);

/*******************************************************************************
 * CREATING AND STACKING
 ******************************************************************************/

/**
 * Zeros-matrix
 *
 * @param rows Number of rows
 * @param cols Number of cols
 * @returns Zeros matrix
 */
MatX zeros(const int rows, const int cols);

/**
 * Zeros square matrix
 *
 * @param size Square size of matrix
 * @returns Zeros matrix
 */
MatX zeros(const int size);

/**
 * Identity-matrix
 *
 * @param rows Number of rows
 * @param cols Number of cols
 * @returns Identity matrix
 */
MatX eye(const int rows, const int cols);

/**
 * Identity square matrix
 *
 * @param size Square size of matrix
 * @returns Identity square matrix
 */
MatX eye(const int size);

/**
 * Ones-matrix
 *
 * @param rows Number of rows
 * @param cols Number of cols
 * @returns Ones square matrix
 */
MatX ones(const int rows, const int cols);

/**
 * Ones square matrix
 *
 * @param size Square size of matrix
 * @returns Ones square matrix
 */
MatX ones(const int size);

/**
 * Horizontally stack matrices A and B
 *
 * @param A Matrix A
 * @param B Matrix B
 * @returns Stacked matrix
 */
MatX hstack(const MatX &A, const MatX &B);

/**
 * Vertically stack matrices A and B
 *
 * @param A Matrix A
 * @param B Matrix B
 * @returns Stacked matrix
 */
MatX vstack(const MatX &A, const MatX &B);

/**
 * Diagonally stack matrices A and B
 *
 * @param A Matrix A
 * @param B Matrix B
 * @returns Stacked matrix
 */
MatX dstack(const MatX &A, const MatX &B);

/*******************************************************************************
 * OPERATIONS
 ******************************************************************************/

/**
 * Normalize vector x
 */
Vec2 normalize(const Vec2 &x);

/**
 * Normalize vector `v`.
 */
Vec3 normalize(const Vec3 &v);

/**
 * Skew symmetric-matrix
 *
 * @param w Input vector
 * @returns Skew symmetric matrix
 */
Mat3 skew(const Vec3 &w);

/**
 * Skew symmetric-matrix squared
 *
 * @param w Input vector
 * @returns Skew symmetric matrix squared
 */
Mat3 skewsq(const Vec3 &w);

/**
 * Enforce Positive Semi-Definite
 *
 * @param A Input matrix
 * @returns Positive semi-definite matrix
 */
MatX enforce_psd(const MatX &A);

/**
 * Check if two matrices `A` and `B` are equal.
 */
bool equals(const MatX &A, const MatX &B);

/*******************************************************************************
 * DECOMPOSITIONS
 ******************************************************************************/

/**
 * Condition number of `A`.
 */
double cond(const MatX &A);

/**
 * Null-space of A
 *
 * @param A Input matrix
 * @returns Null space of A
 */
MatX nullspace(const MatX &A);

/** Pseudo Inverse via SVD **/
MatX pinv(const MatX &A, const double tol = 1e-4);

/** Rank of matrix A **/
long int rank(const MatX &A);

/** Check if matrix A is full rank */
bool full_rank(const MatX &A);

/**
 * Perform Schur's Complement
 */
int schurs_complement(MatX &H,
                      VecX &b,
                      const size_t m,
                      const size_t r,
                      const bool precond = false);

} // namespace cartesian
