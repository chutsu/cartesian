#include "CalibCameraLidarExp.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include <ceres/ceres.h>
#include <omp.h>
#include <opencv2/imgproc.hpp>

#include "ceres/CeresCovariance.hpp"
#include "core/NelderMead.hpp"
#include "core/Transform.hpp"
#include "factors/ParamBlock.hpp"

namespace cartesian {

/*******************************************************************************
 * SIMILARITY
 ******************************************************************************/

/** Cubic B-spline at `t`, and its derivative `dB` */
static double bspline(const double t, double &dB) {
  const double x = std::abs(t);
  const double sign = (t < 0.0) ? -1.0 : 1.0;
  if (x < 1.0) {
    dB = sign * (-2.0 * x + 1.5 * x * x);
    return 2.0 / 3.0 - x * x + 0.5 * x * x * x;
  }
  if (x < 2.0) {
    const double y = 2.0 - x;
    dB = -sign * 0.5 * y * y;
    return y * y * y / 6.0;
  }
  dB = 0.0;
  return 0.0;
}

double nid(const std::vector<double> &a,
           const std::vector<double> &b,
           const int bins,
           std::vector<double> *db) {
  const size_t n = std::min(a.size(), b.size());
  if (db) {
    db->assign(b.size(), 0.0);
  }
  if (n == 0) {
    return 1.0;
  }

  // The weights of each value on its 4 nearest bins, the bins padded by one
  // on each side so that the weights always sum to 1, and their derivatives
  const int m = bins + 2;
  auto weights = [&](const double v, int &k0, double w[4], double dw[4]) {
    const double x = std::clamp(v, 0.0, 1.0) * (bins - 1);
    const int k = static_cast<int>(std::floor(x));
    k0 = k - 1;
    for (int j = 0; j < 4; j++) {
      w[j] = bspline(x - (k0 + j), dw[j]);
      dw[j] *= bins - 1; // dx / dv
    }
  };
  std::vector<double> joint(m * m, 0.0);
  std::vector<double> hist_a(m, 0.0);
  std::vector<double> hist_b(m, 0.0);
  const double inv_n = 1.0 / n;
  const int num = n;
  const int num_threads = omp_get_max_threads();
  std::vector<std::vector<double>> joints(num_threads);
  std::vector<std::vector<double>> hists_a(num_threads);
  std::vector<std::vector<double>> hists_b(num_threads);
#pragma omp parallel
  {
    // The histograms of a thread's values, added in the order of the
    // threads after, the same sum each time
    const int t = omp_get_thread_num();
    std::vector<double> &joint_t = joints[t];
    std::vector<double> &hist_a_t = hists_a[t];
    std::vector<double> &hist_b_t = hists_b[t];
    joint_t.assign(m * m, 0.0);
    hist_a_t.assign(m, 0.0);
    hist_b_t.assign(m, 0.0);
#pragma omp for schedule(static)
    for (int i = 0; i < num; i++) {
      int ka;
      int kb;
      double wa[4];
      double wb[4];
      double dw[4];
      weights(a[i], ka, wa, dw);
      weights(b[i], kb, wb, dw);
      for (int p = 0; p < 4; p++) {
        const int ja = ka + p + 1;
        hist_a_t[ja] += wa[p];
        hist_b_t[kb + p + 1] += wb[p];
        for (int q = 0; q < 4; q++) {
          joint_t[ja * m + kb + q + 1] += wa[p] * wb[q];
        }
      }
    }
  }
  for (int t = 0; t < num_threads; t++) {
    if (joints[t].empty()) {
      continue; // A thread that did not run
    }
    for (int k = 0; k < m * m; k++) {
      joint[k] += joints[t][k] * inv_n;
    }
    for (int k = 0; k < m; k++) {
      hist_a[k] += hists_a[t][k] * inv_n;
      hist_b[k] += hists_b[t][k] * inv_n;
    }
  }

  // The entropies, and 1 - I(a; b) / H(a, b) = 2 - (H(a) + H(b)) / H(a, b)
  auto entropy = [](const std::vector<double> &p) {
    double e = 0.0;
    for (const double p_i : p) {
      e -= (p_i > 0.0) ? p_i * std::log(p_i) : 0.0;
    }
    return e;
  };
  const double h_a = entropy(hist_a);
  const double h_b = entropy(hist_b);
  const double h_ab = entropy(joint);
  if (h_ab <= 0.0) {
    return 0.0;
  }
  const double d = 2.0 - (h_a + h_b) / h_ab;
  if (db == nullptr) {
    return d;
  }

  // Its derivative w.r.t. each b, through H(b) and H(a, b), dH/dp = -log p
  // The logs once, not per value
  std::vector<double> log_b(m, 0.0);
  std::vector<double> log_ab(m * m, 0.0);
  for (int k = 0; k < m * m; k++) {
    log_ab[k] = (joint[k] > 0.0) ? std::log(joint[k]) : 0.0;
  }
  for (int k = 0; k < m; k++) {
    log_b[k] = (hist_b[k] > 0.0) ? std::log(hist_b[k]) : 0.0;
  }
  const double h2 = h_ab * h_ab;
#pragma omp parallel for schedule(static)
  for (int i = 0; i < num; i++) {
    // The weights again, cheaper than kept for each value
    int ka;
    int kb;
    double wa[4];
    double wb[4];
    double dwa[4];
    double dwb[4];
    weights(a[i], ka, wa, dwa);
    weights(b[i], kb, wb, dwb);
    double dh_b = 0.0;
    double dh_ab = 0.0;
    for (int q = 0; q < 4; q++) {
      const int kq = kb + q + 1;
      dh_b -= log_b[kq] * dwb[q] * inv_n;
      for (int p = 0; p < 4; p++) {
        const int ja = ka + p + 1;
        const double w = wa[p] * dwb[q] * inv_n;
        dh_ab -= log_ab[ja * m + kq] * w;
      }
    }
    (*db)[i] = (-dh_b * h_ab + (h_a + h_b) * dh_ab) / h2;
  }
  return d;
}

/*******************************************************************************
 * NORMALIZED GRADIENT FIELDS
 ******************************************************************************/

/**
 * The normalized gradient field of `f`, CV_32F: grad f / sqrt(|grad f|^2 +
 * eps^2) of each pixel, CV_32FC2, central differences, eps `eta` times the
 * mean |grad f| of the pixels of `mask` (CV_8U), of all without one
 */
static cv::Mat ngf_of(const cv::Mat &f,
                      const double eta,
                      const cv::Mat &mask = cv::Mat()) {
  cv::Mat gx;
  cv::Mat gy;
  cv::Sobel(f, gx, CV_32F, 1, 0, 1, 0.5);
  cv::Sobel(f, gy, CV_32F, 0, 1, 1, 0.5);
  cv::Mat mag;
  cv::magnitude(gx, gy, mag);
  const double eps = std::max(eta * cv::mean(mag, mask)[0], 1e-9);
  cv::Mat den;
  cv::sqrt(mag.mul(mag) + eps * eps, den);
  cv::Mat field;
  cv::merge(std::vector<cv::Mat>{gx / den, gy / den}, field);
  return field;
}

cv::Mat ngf_image(const cv::Mat &image, const double blur, const double eta) {
  cv::Mat f;
  image.convertTo(f, CV_32F);
  if (blur > 0.0) {
    cv::GaussianBlur(f, f, cv::Size(0, 0), blur);
  }
  return ngf_of(f, eta);
}

void lidar_ngf_points(const CameraGeometry &camera,
                      const Mat4 &T_CL,
                      const std::vector<Vec3> &points,
                      const std::vector<double> &intensities,
                      const double scale,
                      const double blur,
                      const double eta,
                      const double min_norm,
                      std::vector<int> &ids,
                      std::vector<Vec2> &normals) {
  // The intensity and the inverse depth of the point of each pixel
  cv::Mat image;
  cv::Mat index;
  const auto &I = intensities;
  render_lidar_image(camera, T_CL, points, I, scale, 2, image, index);
  cv::Mat value(index.size(), CV_32F, cv::Scalar(0));
  cv::Mat inv_depth(index.size(), CV_32F, cv::Scalar(0));
  cv::Mat valid(index.size(), CV_8U, cv::Scalar(0));
  for (int v = 0; v < index.rows; v++) {
    for (int u = 0; u < index.cols; u++) {
      const int i = index.at<int>(v, u);
      if (i >= 0) {
        value.at<float>(v, u) = image.at<uchar>(v, u) / 255.0f;
        const double d = tf_point(T_CL, points[i]).norm();
        inv_depth.at<float>(v, u) = 1.0 / std::max(d, 1e-3);
        valid.at<uchar>(v, u) = 1;
      }
    }
  }

  // Blurred by `blur`, in the pixels of the rendering, without the holes:
  // the blur of the values over the blur of where they are
  const double b = blur * scale;
  auto smooth = [&](const cv::Mat &f) {
    if (b <= 0.0) {
      return f.clone();
    }
    cv::Mat w;
    valid.convertTo(w, CV_32F);
    cv::Mat num;
    cv::Mat den;
    cv::GaussianBlur(f.mul(w), num, cv::Size(0, 0), b);
    cv::GaussianBlur(w, den, cv::Size(0, 0), b);
    return cv::Mat{num / cv::max(den, 1e-6)};
  };
  const cv::Mat n_value = ngf_of(smooth(value), eta, valid);
  const cv::Mat n_depth = ngf_of(smooth(inv_depth), eta, valid);

  // The point of each pixel with a strong gradient, a pixel and its 4
  // neighbours on the LiDAR, once a point: of the depth where it is strong,
  // an occluding edge, the surest across the sensors, else of the intensity
  ids.clear();
  normals.clear();
  std::vector<bool> taken(points.size(), false);
  for (int v = 1; v + 1 < index.rows; v++) {
    for (int u = 1; u + 1 < index.cols; u++) {
      const int i = index.at<int>(v, u);
      if (i < 0 || taken[i]) {
        continue;
      }
      const bool up = valid.at<uchar>(v - 1, u);
      const bool down = valid.at<uchar>(v + 1, u);
      const bool left = valid.at<uchar>(v, u - 1);
      const bool right = valid.at<uchar>(v, u + 1);
      if (!(up && down && left && right)) {
        continue;
      }
      const cv::Vec2f a = n_value.at<cv::Vec2f>(v, u);
      const cv::Vec2f d = n_depth.at<cv::Vec2f>(v, u);
      const cv::Vec2f n = (cv::norm(d) >= min_norm) ? d : a;
      const double norm = cv::norm(n);
      if (norm < min_norm) {
        continue;
      }
      ids.push_back(i);
      normals.emplace_back(n[0] / norm, n[1] / norm);
      taken[i] = true;
    }
  }
}

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

////////////////////////////////////////////////////////////////////////////////
// SETUP METHODS                                                              //
////////////////////////////////////////////////////////////////////////////////

std::string CalibCameraLidarExp::method() const {
  const bool features = (init == Init::FEATURES);
  std::string name = features ? "features" : (search ? "search" : "guess");
  if (features && search) {
    name += " + search";
  }
  switch (refine) {
    case Refine::EDGES: return name + " + edges";
    case Refine::NID: return name + " + NID";
    case Refine::NGF: return name + " + NGF";
  }
  return name;
}

////////////////////////////////////////////////////////////////////////////////
// COST METHODS                                                               //
////////////////////////////////////////////////////////////////////////////////

/** Every k-th of the indices `ids`, at most `max_ids`, all of them if 0 */
static std::vector<int> thin(const std::vector<int> &ids, const int max_ids) {
  const int n = ids.size();
  if (max_ids <= 0 || n <= max_ids) {
    return ids;
  }
  const int k = n / max_ids + 1;
  std::vector<int> kept;
  for (int i = 0; i < n; i += k) {
    kept.push_back(ids[i]);
  }
  return kept;
}

/** The 24 rotations of the axes, the signed permutations of determinant 1 */

std::vector<std::vector<int>>
CalibCameraLidarExp::render_views(const Vec7 &T_CL) const {
  const int num_views = views.size();
  std::vector<std::vector<int>> visible(num_views);
  const Mat4 T = tf(T_CL);
  const double d = min_depth;
  const double tol = depth_tol;
#pragma omp parallel for schedule(dynamic)
  for (int v = 0; v < num_views; v++) {
    const auto &pts = views[v].points;
    const auto ids = render_lidar(*camera, T, pts, cell, d, tol);
    visible[v] = thin(ids, max_points);
  }
  return visible;
}

double CalibCameraLidarExp::cost(const Vec7 &T_CL,
                                 const std::vector<std::vector<int>> &visible,
                                 const std::vector<cv::Mat> &images,
                                 Vec6 *grad) const {
  const Mat4 T = tf(T_CL);
  const Mat3 C = tf_rot(T);
  const auto &model = camera->camera_model;
  const auto &res = camera->resolution;
  const auto &intrinsic = camera->intrinsic;

  // The views in turn, the points of each in parallel, into arrays sized
  // once, then the ones that project packed to the front
  const int num_views = views.size();
  double sum = 0.0;
  Vec6 grad_sum = Vec6::Zero();
  // -- Kept between the calls, their memory allocated once. Of the calling
  // thread, the threads of the loops below have their own, the references
  // are to the caller's.
  static thread_local std::vector<double> a_buf;
  static thread_local std::vector<double> b_buf;
  static thread_local std::vector<Vec2> db_dz_buf;
  static thread_local std::vector<int> ids_buf;
  static thread_local std::vector<double> dnid_db_buf;
  std::vector<double> &a = a_buf;
  std::vector<double> &b = b_buf;
  std::vector<Vec2> &db_dz = db_dz_buf;
  std::vector<int> &ids = ids_buf;
  std::vector<double> &dnid_db = dnid_db_buf;
  for (int v = 0; v < num_views; v++) {
    const auto &view = views[v];
    const cv::Mat &image = images[v];
    const auto &vis = visible[v];
    const int n = vis.size();
    a.resize(n);
    b.resize(n);
    ids.resize(n);
    db_dz.resize(grad ? n : 0);
#pragma omp parallel for schedule(static)
    for (int k = 0; k < n; k++) {
      ids[k] = -1;
      const int i = vis[k];
      Vec2 z;
      const Vec3 p_C = tf_point(T, view.points[i]);
      if (p_C.z() < min_depth) {
        continue;
      }
      if (model->project(res, intrinsic, p_C, z) != 0) {
        continue;
      }

      // The image value at the projection, bilinear, and its derivative
      const int u = std::min(static_cast<int>(z.x()), image.cols - 2);
      const int w = std::min(static_cast<int>(z.y()), image.rows - 2);
      const double du = z.x() - u;
      const double dw = z.y() - w;
      const float *r0 = image.ptr<float>(w);
      const float *r1 = image.ptr<float>(w + 1);
      const double top = (1 - du) * r0[u] + du * r0[u + 1];
      const double bottom = (1 - du) * r1[u] + du * r1[u + 1];
      ids[k] = i;
      a[k] = view.intensities[i];
      b[k] = (1 - dw) * top + dw * bottom;
      if (grad) {
        const double d_top = r0[u + 1] - r0[u];
        const double d_bottom = r1[u + 1] - r1[u];
        const double gu = (1 - dw) * d_top + dw * d_bottom;
        db_dz[k] = Vec2{gu, bottom - top};
      }
    }
    int num_in = 0;
    for (int k = 0; k < n; k++) {
      if (ids[k] < 0) {
        continue;
      }
      ids[num_in] = ids[k];
      a[num_in] = a[k];
      b[num_in] = b[k];
      if (grad) {
        db_dz[num_in] = db_dz[k];
      }
      num_in++;
    }
    a.resize(num_in);
    b.resize(num_in);
    if (grad == nullptr) {
      sum += nid(a, b, nid_bins);
      continue;
    }

    // The gradient, through the image, the projection and the pose
    sum += nid(a, b, nid_bins, &dnid_db);
    const int num_threads = omp_get_max_threads();
    std::vector<Vec6> grads(num_threads, Vec6::Zero());
#pragma omp parallel
    {
      Vec6 &g = grads[omp_get_thread_num()];
#pragma omp for schedule(static)
      for (int k = 0; k < num_in; k++) {
        const Vec3 &p_L = view.points[ids[k]];
        const Vec3 p_C = tf_point(T, p_L);
        const Mat<2, 3> J_proj = model->project_jacobian(intrinsic, p_C);
        Mat<3, 6> J_pose;
        J_pose << Mat3::Identity(), -C * skew(p_L);
        const Vec2 J_z = dnid_db[k] * db_dz[k];
        g += (J_z.transpose() * J_proj * J_pose).transpose();
      }
    }
    for (const Vec6 &g : grads) {
      grad_sum += g; // In the order of the threads, the same sum each time
    }
  }

  if (grad) {
    *grad = grad_sum / num_views;
  }
  return sum / num_views;
}

////////////////////////////////////////////////////////////////////////////////
// INITIAL GUESS METHODS                                                      //
////////////////////////////////////////////////////////////////////////////////

/** The 24 rotations of the axes, proper, a permutation with signs */
static std::vector<Mat3> axis_rotations() {
  std::vector<Mat3> rotations;
  const int perms[6][3] =
      {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  for (const auto &perm : perms) {
    for (int signs = 0; signs < 8; signs++) {
      Mat3 C = Mat3::Zero();
      for (int i = 0; i < 3; i++) {
        C(i, perm[i]) = (signs >> i & 1) ? -1.0 : 1.0;
      }
      if (C.determinant() > 0.0) {
        rotations.push_back(C);
      }
    }
  }
  return rotations;
}

Status CalibCameraLidarExp::search_rotation() {
  if (camera == nullptr || views.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No camera or views added!");
  }

  // The images blurred, and the NID of a rotation, its points rendered
  std::vector<cv::Mat> images;
  for (const auto &view : views) {
    cv::Mat blurred;
    cv::GaussianBlur(view.image, blurred, cv::Size(0, 0), search_blur);
    images.push_back(blurred);
  }
  const Vec3 r = extrinsic.head<3>();
  auto nid_of = [&](const Mat3 &C) {
    const Vec7 T_CL = tf_vec(tf(C, r));
    return cost(T_CL, render_views(T_CL), images);
  };

  // The rotations of the axes
  double best_nid = std::numeric_limits<double>::max();
  Mat3 best = tf_rot(tf(extrinsic));
  for (const Mat3 &C : axis_rotations()) {
    const double d = nid_of(C);
    if (d < best_nid) {
      best_nid = d;
      best = C;
    }
  }

  // A grid about each axis around the best
  const Mat3 axes = best;
  const int n = std::round(search_range / search_step);
  for (int i = -n; i <= n; i++) {
    for (int j = -n; j <= n; j++) {
      for (int k = -n; k <= n; k++) {
        const Vec3 alpha = search_step * Vec3{1.0 * i, 1.0 * j, 1.0 * k};
        const double angle = alpha.norm();
        const Vec3 axis = (angle > 0.0) ? Vec3{alpha / angle} : Vec3::UnitX();
        const Eigen::AngleAxisd turn{angle, axis};
        const Mat3 C = axes * turn.toRotationMatrix();
        const double d = nid_of(C);
        if (d < best_nid) {
          best_nid = d;
          best = C;
        }
      }
    }
  }

  extrinsic = tf_vec(tf(best, r));
  if (verbose) {
    printf("search: nid %.5f\n", best_nid);
  }
  return {};
}

////////////////////////////////////////////////////////////////////////////////
// REFINEMENT METHODS                                                         //
////////////////////////////////////////////////////////////////////////////////

/**
 * The mean NID of the views at the extrinsic `T0` plus a change [dr, dalpha],
 * of the points `visible`, on the `images`, for L-BFGS
 */
struct NidFunction : ceres::FirstOrderFunction {
  const CalibCameraLidarExp &calib;
  const Vec7 T0;
  const std::vector<std::vector<int>> &visible;
  const std::vector<cv::Mat> &images;

  NidFunction(const CalibCameraLidarExp &calib,
              const Vec7 &T0,
              const std::vector<std::vector<int>> &visible,
              const std::vector<cv::Mat> &images)
      : calib{calib}, T0{T0}, visible{visible}, images{images} {}

  bool Evaluate(const double *x, double *cost, double *grad) const override {
    Vec7 T;
    ParamBlock::plus(ParamBlock::EXTRINSIC, T0.data(), x, T.data());
    Vec6 g;
    *cost = calib.cost(T, visible, images, grad ? &g : nullptr);
    if (grad) {
      Eigen::Map<Vec6>{grad} = g;
    }
    return true;
  }

  int NumParameters() const override { return 6; }
};

Status CalibCameraLidarExp::refine_nid() {
  // The extrinsic plus a change of its tangent space [dr, dalpha]
  auto plus = [&](const VecX &dx) {
    Vec7 T_CL;
    const auto type = ParamBlock::EXTRINSIC;
    ParamBlock::plus(type, extrinsic.data(), dx.data(), T_CL.data());
    return T_CL;
  };

  VecX steps(6);
  steps << Vec3::Constant(step_translation), Vec3::Constant(step_rotation);
  for (const double blur : blurs) {

    // The images of the views, blurred
    std::vector<cv::Mat> images;
    for (const auto &view : views) {
      cv::Mat blurred;
      cv::GaussianBlur(view.image, blurred, cv::Size(0, 0), blur);
      images.push_back(blurred);
    }

    // Render, refine, until the extrinsic settles
    for (int round = 0; round < max_rounds; round++) {
      const auto visible = render_views(extrinsic);
      const double before = cost(extrinsic, visible, images);
      VecX dx = VecX::Zero(6);
      if (use_gradient) {
        // L-BFGS on the gradient of the NID
        const auto &im = images;
        auto *f = new NidFunction{*this, extrinsic, visible, im};
        const ceres::GradientProblem problem{f};
        ceres::GradientProblemSolver::Options options;
        options.max_num_iterations = max_evals;
        options.logging_type = ceres::SILENT;
        ceres::GradientProblemSolver::Summary summary;
        ceres::Solve(options, problem, dx.data(), &summary);
      } else {
        auto f = [&](const VecX &x) { return cost(plus(x), visible, images); };
        NelderMead solver;
        solver.max_evals = max_evals;
        dx = solver.minimize(f, VecX::Zero(6), steps).x;
      }

      // The trust region: a step at most `max_step_translation` and
      // `max_step_rotation`, scaled back along it. The NID of the points
      // visible before is not trusted farther, a far step can land on a
      // lower NID of a wrong pose, e.g. of fewer points in the image.
      const double over_r = dx.head<3>().norm() / max_step_translation;
      const double over_a = dx.tail<3>().norm() / max_step_rotation;
      const double over = std::max(over_r, over_a);
      if (over > 1.0) {
        dx /= over;
      }

      // The NID at the new extrinsic, its points rendered again: the round
      // minimized it on the points visible before, a step far enough to
      // change them may make it worse. Then the step is undone, settled.
      const Vec7 previous = extrinsic;
      extrinsic = plus(dx);
      const double after = cost(extrinsic, render_views(extrinsic), images);
      if (verbose) {
        const double dr = dx.head<3>().norm();
        const double dalpha = dx.tail<3>().norm() * 180.0 / M_PI;
        printf("blur %.1f round %d: ", blur, round);
        printf("nid %.5f -> %.5f, ", before, after);
        printf("|dr| %.4f m, |dalpha| %.4f deg\n", dr, dalpha);
      }
      if (after >= before) {
        extrinsic = previous;
        break;
      }

      // Settled: the NID barely improves, or the extrinsic barely moves
      const bool flat = (before - after) < nid_tol;
      const bool small_r = dx.head<3>().norm() < min_translation;
      const bool small_alpha = dx.tail<3>().norm() < min_rotation;
      if (flat || (small_r && small_alpha)) {
        break;
      }
    }
    steps *= 0.5;
  }

  return {};
}

/**
 * The point `p_L` at the extrinsic `T0` plus a change [dr, dalpha] in the
 * camera frame, and the Jacobian of its projection w.r.t. the change, for the
 * residuals of `refine_edges`. False if it does not project.
 */
static bool project_change(const CameraGeometry &camera,
                           const Vec7 &T0,
                           const Vec3 &p_L,
                           const double *x,
                           Vec2 &z,
                           Eigen::Matrix<double, 2, 6> *J) {
  Vec7 T_x;
  ParamBlock::plus(ParamBlock::EXTRINSIC, T0.data(), x, T_x.data());
  const Mat4 T = tf(T_x);
  const Vec3 p_C = tf_point(T, p_L);
  const auto &model = camera.camera_model;
  const auto &res = camera.resolution;
  if (p_C.z() < 0.1 || model->project(res, camera.intrinsic, p_C, z) != 0) {
    return false;
  }
  if (J) {
    Eigen::Matrix<double, 3, 6> J_pose;
    J_pose << Mat3::Identity(), -tf_rot(T) * skew(p_L);
    *J = camera.project_jacobian(p_C) * J_pose;
  }
  return true;
}

/**
 * The alignment of the gradient of the image with the LiDAR's at the
 * projection of a point: 1 - (n_L . n_I)^2, of the direction `n_L` of the
 * LiDAR's gradient and the image's normalized gradient n_I there, 0 aligned,
 * either way, and 1 across or where the image is flat
 */
struct NgfResidual : ceres::SizedCostFunction<1, 6> {
  const CameraGeometry &camera;
  const Vec7 T0;
  const Vec3 p_L;
  const Vec2 n_L;       ///< Direction of the LiDAR's gradient, unit
  const cv::Mat &field; ///< `ngf_image` of the view, CV_32FC2

  NgfResidual(const CameraGeometry &camera,
              const Vec7 &T0,
              const Vec3 &p_L,
              const Vec2 &n_L,
              const cv::Mat &field)
      : camera{camera}, T0{T0}, p_L{p_L}, n_L{n_L}, field{field} {}

  bool Evaluate(double const *const *x, double *r, double **J) const override {
    Vec2 z;
    Eigen::Matrix<double, 2, 6> J_z;
    const bool want_J = (J && J[0]);
    if (!project_change(camera, T0, p_L, x[0], z, want_J ? &J_z : nullptr)) {
      r[0] = 1.0;
      if (want_J) {
        Eigen::Map<Vec6>{J[0]}.setZero();
      }
      return true;
    }

    // The field at the projection, bilinear, and its derivatives
    const int u = std::min(static_cast<int>(z.x()), field.cols - 2);
    const int w = std::min(static_cast<int>(z.y()), field.rows - 2);
    const double du = z.x() - u;
    const double dw = z.y() - w;
    const cv::Vec2f *r0 = field.ptr<cv::Vec2f>(w);
    const cv::Vec2f *r1 = field.ptr<cv::Vec2f>(w + 1);
    Vec2 n_I;
    Mat2 dn_dz; // d n_I / d [u, v], a row per component
    for (int c = 0; c < 2; c++) {
      const double f00 = r0[u][c];
      const double f01 = r0[u + 1][c];
      const double f10 = r1[u][c];
      const double f11 = r1[u + 1][c];
      const double top = (1 - du) * f00 + du * f01;
      const double bottom = (1 - du) * f10 + du * f11;
      n_I(c) = (1 - dw) * top + dw * bottom;
      dn_dz(c, 0) = (1 - dw) * (f01 - f00) + dw * (f11 - f10);
      dn_dz(c, 1) = bottom - top;
    }
    const double c = n_L.dot(n_I);
    r[0] = 1.0 - c * c;
    if (want_J) {
      const Vec2 dr_dz = -2.0 * c * dn_dz.transpose() * n_L;
      Eigen::Map<Vec6>{J[0]} = J_z.transpose() * dr_dz;
    }
    return true;
  }
};

Status CalibCameraLidarExp::refine_ngf() {
  // The points of the stage, by view, the directions of their gradients, and
  // the normalized gradient field of each image
  std::vector<std::vector<Vec3>> points(views.size());
  std::vector<std::vector<Vec2>> normals(views.size());
  std::vector<cv::Mat> fields;

  // The problem of a change [dr, dalpha] of the extrinsic `T0`
  auto build = [&](ceres::Problem &problem, const Vec7 &T0, Vec6 &dx) {
    for (size_t v = 0; v < views.size(); v++) {
      for (size_t i = 0; i < points[v].size(); i++) {
        const Vec3 &p = points[v][i];
        const Vec2 &n = normals[v][i];
        auto *f = new NgfResidual{*camera, T0, p, n, fields[v]};
        auto *loss = new ceres::CauchyLoss(ngf_loss);
        problem.AddResidualBlock(f, loss, dx.data());
      }
    }
  };

  for (const double blur : blurs) {
    // The fields of the images, blurred
    fields.clear();
    for (const auto &view : views) {
      fields.push_back(ngf_image(view.image, blur, ngf_eta));
    }

    // The points of the stage, rendered once at its start: rendered again
    // each round, they change, and the result jitters with them
    num_ngf_points = 0;
    const Mat4 T_start = tf(extrinsic);
    for (size_t v = 0; v < views.size(); v++) {
      const auto &pts = views[v].points;
      const auto &I = views[v].intensities;
      const double s = ngf_scale;
      const double e = ngf_lidar_eta;
      const double n = ngf_min_norm;
      std::vector<int> ids;
      std::vector<Vec2> ns;
      lidar_ngf_points(*camera, T_start, pts, I, s, blur, e, n, ids, ns);
      const size_t m = max_ngf_points;
      const size_t k = (m > 0 && ids.size() > m) ? ids.size() / m + 1 : 1;
      points[v].clear();
      normals[v].clear();
      for (size_t j = 0; j < ids.size(); j += k) {
        points[v].push_back(pts[ids[j]]);
        normals[v].push_back(ns[j]);
      }
      num_ngf_points += points[v].size();
    }

    // Solve, linearized again about the result, until it settles
    for (int round = 0; round < max_rounds; round++) {
      const Vec7 T0 = extrinsic;
      Vec6 dx = Vec6::Zero();
      ceres::Problem problem;
      build(problem, T0, dx);
      if (problem.NumResidualBlocks() == 0) {
        return STATUS_ERROR(NOT_FOUND, "No NGF points!");
      }
      ceres::Solver::Options options;
      options.max_num_iterations = 50;
      options.linear_solver_type = ceres::DENSE_QR;
      options.logging_type = ceres::SILENT;
      ceres::Solver::Summary summary;
      ceres::Solve(options, &problem, &summary);
      const auto type = ParamBlock::EXTRINSIC;
      ParamBlock::plus(type, T0.data(), dx.data(), extrinsic.data());
      if (verbose) {
        const double dr = dx.head<3>().norm();
        const double dalpha = dx.tail<3>().norm() * 180.0 / M_PI;
        const double c0 = summary.initial_cost;
        const double c1 = summary.final_cost;
        printf("ngf blur %.1f round %d: ", blur, round);
        printf("%d points, cost %.1f -> %.1f, ", num_ngf_points, c0, c1);
        printf("|dr| %.4f m, |dalpha| %.4f deg\n", dr, dalpha);
      }

      // Settled: the extrinsic barely moves
      const bool small_r = dx.head<3>().norm() < min_translation;
      const bool small_alpha = dx.tail<3>().norm() < min_rotation;
      if (small_r && small_alpha) {
        break;
      }
    }
  }

  // The covariance of the result, its residuals about it, scaled by their
  // reduced chi-square, the residuals have no noise model. The points next
  // to each other are not independent, it is optimistic.
  Vec6 dx = Vec6::Zero();
  ceres::Problem problem;
  build(problem, extrinsic, dx);
  double cost = 0.0;
  const auto eval = ceres::Problem::EvaluateOptions();
  problem.Evaluate(eval, &cost, nullptr, nullptr, nullptr);
  const int dof = problem.NumResiduals() - 6;
  const double variance = (dof > 0) ? 2.0 * cost / dof : 1.0;
  CeresCovariance estimator;
  const CeresCovariance::Params params{{"T", dx.data()}};
  const Status estimated = estimator.estimate(problem, params, variance);
  if (estimated.ok()) {
    covariance = estimator.get_covariance("T");
    sigma = estimator.get_sigma("T");
  }
  return {};
}

////////////////////////////////////////////////////////////////////////////////
// SOLVE METHODS                                                              //
////////////////////////////////////////////////////////////////////////////////

Status CalibCameraLidarExp::solve() {
  if (camera == nullptr) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No camera added!");
  }
  if (views.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No views added!");
  }
  if (verbose) {
    printf("CalibCameraLidarExp: %s\n", method().c_str());
  }

  // The NID at the guess, on the images as they are, as the result's, to
  // compare the methods
  std::vector<cv::Mat> raw;
  for (const auto &view : views) {
    raw.push_back(view.image);
  }

  // The initial guess, the rotation searched, then the refinement
  RETURN_IF_ERROR(initial_guess());
  if (search) {
    RETURN_IF_ERROR(search_rotation());
  }
  initial_nid = cost(extrinsic, render_views(extrinsic), raw);
  switch (refine) {
    case Refine::EDGES: RETURN_IF_ERROR(refine_edges()); break;
    case Refine::NID: RETURN_IF_ERROR(refine_nid()); break;
    case Refine::NGF: RETURN_IF_ERROR(refine_ngf()); break;
  }
  final_nid = cost(extrinsic, render_views(extrinsic), raw);

  return {};
}

} // namespace cartesian
