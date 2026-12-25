#include "LinearAlgebra.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

#include <Eigen/Dense>

#include "Algebra.hpp"
#include "Macros.hpp"
#include "Statistics.hpp"
#include "Transform.hpp"

namespace cartesian {

/*******************************************************************************
 * PRINTING
 ******************************************************************************/

void print_shape(const std::string &name, const MatX &A) {
  std::cout << name << ": " << A.rows() << "x" << A.cols() << std::endl;
}

void print_shape(const std::string &name, const VecX &v) {
  std::cout << name << ": " << v.rows() << "x" << v.cols() << std::endl;
}

void print_array(const std::string &name,
                 const double *array,
                 const size_t size) {
  printf("%s: ", name.c_str());
  for (size_t i = 0; i < size; i++) {
    printf("%.4f ", array[i]);
  }
  printf("\b\n");
}

void print_vector(const std::string &name, const VecX &v) {
  printf("%s: ", name.c_str());
  for (long i = 0; i < v.size(); i++) {
    // printf("%f", v(i));
    printf("%.8e", v(i));
    if ((i + 1) != v.size()) {
      printf(", ");
    }
  }
  printf("\n");
}

void print_vector(const std::string &name, const double *v, const int N) {
  Eigen::VectorXd vec;
  vec.resize(N);
  for (int i = 0; i < N; i++) {
    vec(i) = v[i];
  }

  print_vector(name, vec);
}

void print_matrix(const std::string &name,
                  const MatX &m,
                  const std::string &indent) {
  printf("%s:\n", name.c_str());
  for (long i = 0; i < m.rows(); i++) {
    printf("%s", indent.c_str());
    for (long j = 0; j < m.cols(); j++) {
      // printf("%f", m(i, j));
      printf("% 10.8f", m(i, j));
      if ((j + 1) != m.cols()) {
        printf(", ");
      }
    }
    printf("\n");
  }
  printf("\n");
}

void print_quaternion(const std::string &name, const Quat &q) {
  printf("%s: ", name.c_str());
  // printf("w:%f, x:%f, y:%f, z:%f\n", q.w(), q.x(), q.y(), q.z());
  printf("w:%.8e, x:%.8e, y:%.8e, z:%.8e\n", q.w(), q.x(), q.y(), q.z());
}

/*******************************************************************************
 * CONVERSIONS
 ******************************************************************************/

std::string array2str(const double *array, const size_t size) {
  std::stringstream os;
  for (size_t i = 0; i < (size - 1); i++) {
    os << array[i] << " ";
  }
  os << array[size - 1];

  return os.str();
}

void array2vec(const double *x, const size_t size, VecX &y) {
  y.resize(size);
  for (size_t i = 0; i < size; i++) {
    y(i) = x[i];
  }
}

double *vec2array(const VecX &v) {
  double *array = (double *) malloc(sizeof(double) * v.size());
  for (int i = 0; i < v.size(); i++) {
    array[i] = v(i);
  }
  return array;
}

double *mat2array(const MatX &m) {
  double *array = (double *) malloc(sizeof(double) * m.size());

  int index = 0;
  for (int i = 0; i < m.rows(); i++) {
    for (int j = 0; j < m.cols(); j++) {
      array[index] = m(i, j);
      index++;
    }
  }
  return array;
}

double *quat2array(const Quat &q) {
  double *array = (double *) malloc(sizeof(double) * 4);

  array[0] = q.x();
  array[1] = q.y();
  array[2] = q.z();
  array[3] = q.w();

  return array;
}

void vec2array(const VecX &v, double *out) {
  for (int i = 0; i < v.size(); i++) {
    out[i] = v(i);
  }
}

void mat2array(const MatX &A, double *out) {
  int index = 0;
  for (int i = 0; i < A.rows(); i++) {
    for (int j = 0; j < A.cols(); j++) {
      out[index] = A(i, j);
      index++;
    }
  }
}

std::vector<VecX> mat2vec(const MatX &m, bool row_wise) {
  std::vector<VecX> vectors;

  if (row_wise) {
    for (long i = 0; i < m.rows(); i++) {
      vectors.emplace_back(m.row(i));
    }
  } else {
    for (long i = 0; i < m.cols(); i++) {
      vectors.emplace_back(m.col(i));
    }
  }

  return vectors;
}

Vec3s mat2vec3(const MatX &m, bool row_wise) {
  Vec3s vectors;

  if (row_wise) {
    assert(m.cols() == 3);
    for (long i = 0; i < m.rows(); i++) {
      vectors.emplace_back(m.row(i));
    }
  } else {
    assert(m.rows() == 3);
    for (long i = 0; i < m.cols(); i++) {
      vectors.emplace_back(m.col(i));
    }
  }

  return vectors;
}

Vec2s mat2vec2(const MatX &m, bool row_wise) {
  Vec2s vectors;

  if (row_wise) {
    assert(m.cols() == 2);
    for (long i = 0; i < m.rows(); i++) {
      vectors.emplace_back(m.row(i));
    }
  } else {
    assert(m.rows() == 2);
    for (long i = 0; i < m.cols(); i++) {
      vectors.emplace_back(m.col(i));
    }
  }

  return vectors;
}

MatX vecs2mat(const Vec3s &vs) {
  MatX retval;
  retval.resize(4, vs.size());

  int idx = 0;
  for (const auto &v : vs) {
    const double x = v(0);
    const double y = v(1);
    const double z = v(2);
    retval.block(0, idx, 4, 1) = Vec4{x, y, z, 1.0};
    idx++;
  }

  return retval;
}

std::string vec2str(const VecX &v, const bool brackets, const bool max_digits) {
  std::ostringstream ss;

  if (max_digits) {
    typedef std::numeric_limits<double> numeric_limits;
    ss << std::setprecision(numeric_limits::max_digits10);
  }

  if (brackets) {
    ss << "[";
  }

  for (int i = 0; i < v.size(); i++) {
    ss << v(i);
    if ((i + 1) != v.size()) {
      ss << ", ";
    }
  }

  if (brackets) {
    ss << "]";
  }

  return ss.str();
}

std::string arr2str(const double *arr, const size_t len, bool brackets) {
  std::string str;

  if (brackets) {
    str += "[";
  }

  for (size_t i = 0; i < len; i++) {
    str += std::to_string(arr[i]);
    if ((i + 1) != len) {
      str += ", ";
    }
  }

  if (brackets) {
    str += "]";
  }

  return str;
}

std::string mat2str(const MatX &m,
                    const std::string &indent,
                    const bool max_digits) {
  std::string str;

  for (int i = 0; i < m.rows(); i++) {
    if ((i + 1) != m.rows()) {
      str += indent;
      str += vec2str(m.row(i), false, max_digits) + ",\n";
    } else {
      str += indent;
      str += vec2str(m.row(i), false, max_digits);
    }
  }

  return str;
}

void load_matrix(const std::vector<double> &x,
                 const int rows,
                 const int cols,
                 MatX &y) {
  int idx;

  // Setup
  idx = 0;
  y.resize(rows, cols);

  // Load matrix
  for (int i = 0; i < cols; i++) {
    for (int j = 0; j < rows; j++) {
      y(j, i) = x[idx];
      idx++;
    }
  }
}

void load_matrix(const MatX &A, std::vector<double> &x) {
  for (int i = 0; i < A.cols(); i++) {
    for (int j = 0; j < A.rows(); j++) {
      x.push_back(A(j, i));
    }
  }
}

/*******************************************************************************
 * CREATING AND STACKING
 ******************************************************************************/

MatX zeros(const int rows, const int cols) { return MatX::Zero(rows, cols); }

MatX zeros(const int size) { return MatX::Zero(size, size); }

MatX eye(const int rows, const int cols) { return MatX::Identity(rows, cols); }

MatX eye(const int size) { return MatX::Identity(size, size); }

MatX ones(const int rows, const int cols) {
  MatX A{rows, cols};
  A.fill(1.0);
  return A;
}

MatX ones(const int size) { return ones(size, size); }

MatX hstack(const MatX &A, const MatX &B) {
  MatX C(A.rows(), A.cols() + B.cols());
  C << A, B;
  return C;
}

MatX vstack(const MatX &A, const MatX &B) {
  MatX C(A.rows() + B.rows(), A.cols());
  C << A, B;
  return C;
}

MatX dstack(const MatX &A, const MatX &B) {
  MatX C = zeros(A.rows() + B.rows(), A.cols() + B.cols());
  C.block(0, 0, A.rows(), A.cols()) = A;
  C.block(A.rows(), A.cols(), B.rows(), B.cols()) = B;
  return C;
}

/*******************************************************************************
 * OPERATIONS
 ******************************************************************************/

Vec2 normalize(const Vec2 &x) { return x / x.norm(); }

Vec3 normalize(const Vec3 &v) { return v / v.norm(); }

Mat3 skew(const Vec3 &w) {
  const auto x = w.x();
  const auto y = w.y();
  const auto z = w.z();

  // clang-format off
  Mat3 S;
  S << 0.0,  -z,   y,
         z, 0.0,  -x,
        -y,   x, 0.0;
  // clang-format on
  return S;
}

Mat3 skewsq(const Vec3 &w) {
  Mat3 SS = (w * w.transpose()) - pow(w.norm(), 2) * eye(3);
  return SS;
}

MatX enforce_psd(const MatX &A) {
  MatX A_psd;

  A_psd.resize(A.rows(), A.cols());

  for (int i = 0; i < A.rows(); i++) {
    for (int j = 0; j < A.cols(); j++) {
      if (i == j) {
        A_psd(i, j) = std::fabs(A(i, j));
      } else {
        const double x = 0.5 * (A(i, j) + A(j, i));
        A_psd(i, j) = x;
        A_psd(j, i) = x;
      }
    }
  }

  return A_psd;
}

bool equals(const MatX &A, const MatX &B) {
  if (A.rows() != B.rows()) {
    return false;
  }

  if (A.cols() != B.cols()) {
    return false;
  }

  for (long i = 0; i < A.rows(); i++) {
    for (long j = 0; j < A.cols(); j++) {
      if (fltcmp(A(i, j), B(i, j)) != 0) {
        return false;
      }
    }
  }

  return true;
}

/*******************************************************************************
 * DECOMPOSITIONS
 ******************************************************************************/

double cond(const MatX &A) {
  Eigen::JacobiSVD<MatX> svd(A);
  const auto max_sigma = svd.singularValues()(0);
  const auto min_sigma = svd.singularValues()(svd.singularValues().size() - 1);
  return max_sigma / min_sigma;
}

MatX nullspace(const MatX &A) {
  Eigen::FullPivLU<MatX> lu(A);
  MatX A_null_space = lu.kernel();
  return A_null_space;
}

MatX pinv(const MatX &A, const double tol) {
  auto svd = A.jacobiSvd(Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto &vals_ = svd.singularValues();
  MatX vals_inv = zeros(A.cols(), A.rows());

  for (unsigned int i = 0; i < vals_.size(); ++i) {
    if (vals_(i) > tol) {
      vals_inv(i, i) = ((double) 1.0) / vals_(i);
    } else {
      vals_inv(i, i) = ((double) 0);
    }
  }

  return svd.matrixV() * vals_inv * svd.matrixU().adjoint();
}

long int rank(const MatX &A) {
  Eigen::FullPivLU<MatX> lu_decomp(A);
  return lu_decomp.rank();
}

bool full_rank(const MatX &A) {
  if (rank(A) != A.rows() || rank(A) != A.cols()) {
    return false;
  }

  return true;
}

int schurs_complement(MatX &H,
                      VecX &b,
                      const size_t m,
                      const size_t r,
                      const bool precond) {
  assert(m > 0 && r > 0);
  assert(H.isZero() == false);

  // Setup
  const long size = m + r;
  MatX H_marg = zeros(size, size);
  VecX b_marg = zeros(size, 1);

  // Precondition Hmm
  MatX Hmm = H.block(0, 0, m, m);
  if (precond) {
    Hmm = 0.5 * (Hmm + Hmm.transpose());
  }

  // Pseudo inverse of Hmm via Eigen-decomposition:
  //
  //   A_pinv = V * Lambda_pinv * V_transpose
  //
  // Where Lambda_pinv is formed by **replacing every non-zero diagonal entry
  // by its reciprocal, leaving the zeros in place, and transposing the
  // resulting matrix.**
  const double eps = 1.0e-8;
  const Eigen::SelfAdjointEigenSolver<MatX> eig(Hmm);
  const MatX V = eig.eigenvectors();
  const auto eigvals = eig.eigenvalues().array();
  const auto eigvals_inv = (eigvals > eps).select(eigvals.inverse(), 0);
  const MatX Lambda_inv = VecX(eigvals_inv).asDiagonal();
  const MatX Hmm_inv = V * Lambda_inv * V.transpose();
  // const MatX Hmm_inv = pinv(Hmm);
  // const MatX Hmm_inv = Hmm.inverse();
  const double inv_check = ((Hmm * Hmm_inv) - eye(m, m)).sum();
  if (fabs(inv_check) > 1e-4) {
    LOG_ERROR("FAILED!: Inverse identity check: %f", inv_check);
    return -1;
  }

  // Calculate Schur's complement
  const MatX Hmr = H.block(0, m, m, r);
  const MatX Hrm = H.block(m, 0, r, m);
  const MatX Hrr = H.block(m, m, r, r);
  const VecX bmm = b.segment(0, m);
  const VecX brr = b.segment(m, r);
  H_marg = Hrr - Hrm * Hmm_inv * Hmr;
  b_marg = brr - Hrm * Hmm_inv * bmm;

  H = H_marg;
  b = b_marg;
  return 0;
}

Mat4 oplus(const Quat &q) {
  // clang-format off
  Mat4 Q;
  Q(0,0) =  q.w(); Q(0,1) =  q.z(); Q(0,2) = -q.y(); Q(0,3) =  q.x();
  Q(1,0) = -q.z(); Q(1,1) =  q.w(); Q(1,2) =  q.x(); Q(1,3) =  q.y();
  Q(2,0) =  q.y(); Q(2,1) = -q.x(); Q(2,2) =  q.w(); Q(2,3) =  q.z();
  Q(3,0) = -q.x(); Q(3,1) = -q.y(); Q(3,2) = -q.z(); Q(3,3) =  q.w();
  // clang-format on
  return Q;
}

Mat<6, 7, Eigen::RowMajor> lift_pose_jacobian(const Mat4 pose) {
  Eigen::Matrix<double, 3, 4> Jq_pinv;
  Jq_pinv.bottomRightCorner<3, 1>().setZero();
  Jq_pinv.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2.0;

  const Quat q = tf_quat(pose);
  Eigen::Matrix4d Qplus = oplus(q.inverse());

  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> J_lift;
  J_lift.setZero();
  J_lift.topLeftCorner<3, 3>().setIdentity();
  J_lift.bottomRightCorner<3, 4>() = Jq_pinv * Qplus;

  return J_lift;
}

} // namespace cartesian
