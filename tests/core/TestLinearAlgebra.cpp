#include <vector>

#include <gtest/gtest.h>

#include "core/LinearAlgebra.hpp"

namespace cartesian {

TEST(LinearAlgebra, zeros_eye_ones) {
  ASSERT_EQ(zeros(2, 3).norm(), 0.0);
  ASSERT_EQ(zeros(2).rows(), 2);
  ASSERT_TRUE(equals(eye(3), MatX::Identity(3, 3)));
  ASSERT_TRUE(equals(eye(2, 3), MatX::Identity(2, 3)));
  ASSERT_DOUBLE_EQ(ones(2, 3).sum(), 6.0);
  ASSERT_DOUBLE_EQ(ones(3).sum(), 9.0);
}

TEST(LinearAlgebra, stack) {
  const MatX A = ones(2, 2);
  const MatX B = 2.0 * ones(2, 1);

  const MatX H = hstack(A, B);
  ASSERT_EQ(H.rows(), 2);
  ASSERT_EQ(H.cols(), 3);
  ASSERT_DOUBLE_EQ(H(0, 2), 2.0);

  const MatX V = vstack(A, B.transpose());
  ASSERT_EQ(V.rows(), 3);
  ASSERT_EQ(V.cols(), 2);
  ASSERT_DOUBLE_EQ(V(2, 0), 2.0);

  // Block diagonal
  const MatX D = dstack(A, B);
  ASSERT_EQ(D.rows(), 4);
  ASSERT_EQ(D.cols(), 3);
  ASSERT_DOUBLE_EQ(D(0, 0), 1.0);
  ASSERT_DOUBLE_EQ(D(2, 2), 2.0);
  ASSERT_DOUBLE_EQ(D(0, 2), 0.0);
  ASSERT_DOUBLE_EQ(D(2, 0), 0.0);
}

TEST(LinearAlgebra, skew) {
  const Vec3 w{1.0, 2.0, 3.0};
  const Vec3 v{-4.0, 0.5, 2.0};
  ASSERT_NEAR((skew(w) * v - w.cross(v)).norm(), 0.0, 1e-12);
  ASSERT_NEAR((skew(w) + skew(w).transpose()).norm(), 0.0, 1e-12);
  ASSERT_NEAR((skewsq(w) - skew(w) * skew(w)).norm(), 0.0, 1e-12);
}

TEST(LinearAlgebra, normalize) {
  ASSERT_NEAR(normalize(Vec3{3.0, 0.0, 4.0}).norm(), 1.0, 1e-12);
  ASSERT_NEAR((normalize(Vec2{0.0, 2.0}) - Vec2{0.0, 1.0}).norm(), 0, 1e-12);
}

TEST(LinearAlgebra, rank_and_nullspace) {
  MatX A(2, 3);
  A << 1.0, 2.0, 3.0, 2.0, 4.0, 6.0; // Rank 1
  ASSERT_EQ(rank(A), 1);
  ASSERT_FALSE(full_rank(A));
  ASSERT_TRUE(full_rank(eye(3)));

  const MatX N = nullspace(A);
  ASSERT_EQ(N.cols(), 2);
  ASSERT_NEAR((A * N).norm(), 0.0, 1e-12);
}

TEST(LinearAlgebra, pinv) {
  MatX A(3, 2);
  A << 1.0, 0.0, 0.0, 2.0, 1.0, 1.0;
  const MatX A_pinv = pinv(A);
  ASSERT_EQ(A_pinv.rows(), 2);
  ASSERT_EQ(A_pinv.cols(), 3);
  ASSERT_NEAR((A_pinv * A - eye(2)).norm(), 0.0, 1e-9);
  ASSERT_NEAR((A * A_pinv * A - A).norm(), 0.0, 1e-9);
}

TEST(LinearAlgebra, cond) {
  MatX A = eye(3);
  A(2, 2) = 0.1;
  ASSERT_NEAR(cond(A), 10.0, 1e-9);
}

TEST(LinearAlgebra, enforce_psd) {
  MatX A(2, 2);
  A << -2.0, 1.0, 3.0, 4.0;
  const MatX B = enforce_psd(A);
  ASSERT_NEAR((B - B.transpose()).norm(), 0.0, 1e-12); // Symmetric
  ASSERT_DOUBLE_EQ(B(0, 0), 2.0);
  ASSERT_DOUBLE_EQ(B(0, 1), 2.0);
}

TEST(LinearAlgebra, equals) {
  const MatX A = ones(2, 2);
  ASSERT_TRUE(equals(A, A));
  ASSERT_FALSE(equals(A, ones(2, 3)));
  ASSERT_FALSE(equals(A, 2.0 * A));
}

TEST(LinearAlgebra, load_matrix) {
  // Column major
  const std::vector<double> x{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  MatX A;
  load_matrix(x, 2, 3, A);
  ASSERT_DOUBLE_EQ(A(1, 0), 2.0);
  ASSERT_DOUBLE_EQ(A(0, 1), 3.0);

  std::vector<double> y;
  load_matrix(A, y);
  ASSERT_EQ(y, x);
}

TEST(LinearAlgebra, conversions) {
  MatX A(2, 3);
  A << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;

  const auto rows = mat2vec(A);
  ASSERT_EQ(rows.size(), 2);
  ASSERT_DOUBLE_EQ(rows[1](0), 4.0);
  const auto cols = mat2vec(A, false);
  ASSERT_EQ(cols.size(), 3);
  ASSERT_DOUBLE_EQ(cols[1](1), 5.0);

  // Homogeneous columns
  const MatX H = vecs2mat(Vec3s{Vec3{1.0, 2.0, 3.0}});
  ASSERT_EQ(H.rows(), 4);
  ASSERT_DOUBLE_EQ(H(3, 0), 1.0);

  const VecX v = Vec3{1.0, 2.0, 3.0};
  double out[3] = {0.0};
  vec2array(v, out);
  ASSERT_DOUBLE_EQ(out[2], 3.0);
  VecX w;
  array2vec(out, 3, w);
  ASSERT_NEAR((v - w).norm(), 0.0, 1e-12);
}

} // namespace cartesian
