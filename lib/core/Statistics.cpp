#include "Statistics.hpp"

#include <algorithm>
#include <cstdlib>

namespace cartesian {

/*******************************************************************************
 * RANDOM NUMBERS
 ******************************************************************************/

int randi(int ub, int lb) { return rand() % lb + ub; }

double randf(const double ub, const double lb) {
  const double f = (double) rand() / RAND_MAX;
  return lb + f * (ub - lb);
}

Vec3 mvn(std::default_random_engine &engine,
         const Vec3 &mu,
         const Vec3 &stdev) {
  std::normal_distribution<double> normal_x(mu(0), stdev(0));
  std::normal_distribution<double> normal_y(mu(1), stdev(1));
  std::normal_distribution<double> normal_z(mu(2), stdev(2));
  return Vec3{normal_x(engine), normal_y(engine), normal_z(engine)};
}

double gauss_normal() {
  static double V1, V2, S;
  static int phase = 0;
  double X;

  if (phase == 0) {
    do {
      double U1 = (double) rand() / RAND_MAX;
      double U2 = (double) rand() / RAND_MAX;

      V1 = 2 * U1 - 1;
      V2 = 2 * U2 - 1;
      S = V1 * V1 + V2 * V2;
    } while (S >= 1 || S == 0);

    X = V1 * sqrt(-2 * log(S) / S);
  } else {
    X = V2 * sqrt(-2 * log(S) / S);
  }

  phase = 1 - phase;
  return X;
}

/*******************************************************************************
 * STATISTICS
 ******************************************************************************/

double sum(const std::vector<double> &x) {
  double sum = 0.0;

  for (const auto &x_i : x) {
    sum += x_i;
  }

  return sum;
}

double median(const std::vector<double> &v) {
  // sort values
  std::vector<double> v_copy = v;
  std::sort(v_copy.begin(), v_copy.end());

  // obtain median
  if (v_copy.size() % 2 == 1) {
    // return middle value
    return v_copy[v_copy.size() / 2];

  } else {
    // grab middle two values and calc mean
    const double a = v_copy[v_copy.size() / 2];
    const double b = v_copy[(v_copy.size() / 2) - 1];
    return (a + b) / 2.0;
  }
}

double max(const std::vector<double> &x) {
  double max_value = x[0];
  for (const auto x_i : x) {
    if (x_i > max_value) {
      max_value = x_i;
    }
  }
  return max_value;
}

double mean(const std::vector<double> &x) {
  double sum = 0.0;
  for (const auto i : x) {
    sum += i;
  }

  const double N = x.size();
  return sum / N;
}

Vec2 mean(const Vec2s &x) {
  Vec2 x_hat{0.0, 0.0};

  for (const auto &v : x) {
    x_hat += v;
  }
  x_hat *= 1.0f / x.size();

  return x_hat;
}

Vec3 mean(const Vec3s &x) {
  Vec3 x_hat{0.0, 0.0, 0.0};

  for (const auto &v : x) {
    x_hat += v;
  }
  x_hat *= 1.0f / x.size();

  return x_hat;
}

double var(const std::vector<double> &x) {
  const double mu = mean(x);
  const double N = x.size();

  double sum = 0.0;
  for (const auto x_i : x) {
    sum += pow(x_i - mu, 2);
  }

  return sum / (N - 1.0);
}

Vec2 var(const Vec2s &vecs) {
  std::vector<double> x;
  std::vector<double> y;

  for (const Vec2 &v : vecs) {
    x.push_back(v(0));
    y.push_back(v(1));
  }

  return Vec2{var(x), var(y)};
}

Vec3 var(const Vec3s &vecs) {
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> z;

  for (const Vec3 &v : vecs) {
    x.push_back(v(0));
    y.push_back(v(1));
    z.push_back(v(2));
  }

  return Vec3{var(x), var(y), var(z)};
}

double stddev(const std::vector<double> &x) { return sqrt(var(x)); }

Vec2 stddev(const Vec2s &v) {
  const Vec2 v_var = var(v);
  return Vec2{sqrt(v_var.x()), sqrt(v_var.y())};
}

Vec3 stddev(const Vec3s &v) {
  const Vec3 v_var = var(v);
  return Vec3{sqrt(v_var.x()), sqrt(v_var.y()), sqrt(v_var.z())};
}

double rmse(const std::vector<double> &residuals) {
  double sse = 0.0;
  for (const auto r : residuals) {
    sse += r * r;
  }

  double n = residuals.size();
  double mse = sse / n;
  return sqrt(mse);
}

Vec2 rmse(const Vec2s &vecs) {
  std::vector<double> x;
  std::vector<double> y;

  for (const auto &v : vecs) {
    x.push_back(v.x());
    y.push_back(v.y());
  }

  return Vec2{rmse(x), rmse(y)};
}

Vec3 rmse(const Vec3s &vecs) {
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> z;

  for (const auto &v : vecs) {
    x.push_back(v.x());
    y.push_back(v.y());
    z.push_back(v.z());
  }

  return Vec3{rmse(x), rmse(y), rmse(z)};
}

/*******************************************************************************
 * TRAJECTORIES
 ******************************************************************************/

Mat4 align_trajectory(const std::map<timestamp_t, Vec3> &est,
                      const std::map<timestamp_t, Vec3> &gnd) {
  std::vector<Vec3> p_est;
  std::vector<Vec3> p_gnd;
  for (const auto &[ts, p] : est) {
    if (gnd.count(ts)) {
      p_est.push_back(p);
      p_gnd.push_back(gnd.at(ts));
    }
  }

  Eigen::Matrix<double, 3, Eigen::Dynamic> src(3, p_est.size());
  Eigen::Matrix<double, 3, Eigen::Dynamic> dst(3, p_est.size());
  for (size_t i = 0; i < p_est.size(); i++) {
    src.col(i) = p_est[i];
    dst.col(i) = p_gnd[i];
  }
  return Eigen::umeyama(src, dst, false); // No scale, it is metric
}

double trajectory_rmse(const std::map<timestamp_t, Vec3> &est,
                       const std::map<timestamp_t, Vec3> &gnd) {
  const Mat4 T = align_trajectory(est, gnd);

  std::vector<double> errors;
  for (const auto &[ts, p_est] : est) {
    if (gnd.count(ts) == 0) {
      continue;
    }
    const Vec3 p = T.block<3, 3>(0, 0) * p_est + T.block<3, 1>(0, 3);
    errors.push_back((p - gnd.at(ts)).norm());
  }
  return rmse(errors);
}

} // namespace cartesian
