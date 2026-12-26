#include "CalibCameraLidarDirect.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <numeric>

#include <ceres/ceres.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "../core/LinearAlgebra.hpp"
#include "../core/Transform.hpp"
#include "../core/YamlConfig.hpp"
#include "../factors/ParamBlock.hpp"

namespace cartesian {

/*******************************************************************************
 * RENDERING
 ******************************************************************************/

std::vector<int> render_lidar(const CameraGeometry &camera,
                              const Mat4 &T_CL,
                              const std::vector<Vec3> &points,
                              const int cell,
                              const double min_depth,
                              const double depth_tol) {
  // The points in the image, their cell and depth
  const auto &model = camera.camera_model;
  const auto &res = camera.resolution;
  const int cols = (res.x() + cell - 1) / cell;
  const int rows = (res.y() + cell - 1) / cell;
  const double inf = std::numeric_limits<double>::max();
  std::vector<double> nearest(cols * rows, inf);
  std::vector<std::pair<int, double>> cells(points.size(), {-1, 0.0});
  for (size_t i = 0; i < points.size(); i++) {
    const Vec3 p_C = tf_point(T_CL, points[i]);
    if (p_C.z() < min_depth) {
      continue;
    }
    Vec2 z;
    if (model->project(res, camera.intrinsic, p_C, z) != 0) {
      continue;
    }
    const int c = static_cast<int>(z.y()) / cell * cols;
    const int k = c + static_cast<int>(z.x()) / cell;
    const double depth = p_C.norm();
    cells[i] = {k, depth};
    nearest[k] = std::min(nearest[k], depth);
  }

  // The points within the tolerance of the nearest of their cell
  std::vector<int> visible;
  for (size_t i = 0; i < points.size(); i++) {
    const auto &[k, depth] = cells[i];
    if (k >= 0 && depth <= nearest[k] * (1.0 + depth_tol)) {
      visible.push_back(i);
    }
  }
  return visible;
}

/*******************************************************************************
 * SIMILARITY
 ******************************************************************************/

std::vector<double> rank_intensities(const std::vector<double> &intensities) {
  const size_t n = intensities.size();
  std::vector<size_t> order(n);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    return intensities[a] < intensities[b];
  });

  // Equal intensities get the same rank, the mean of theirs
  std::vector<double> ranks(n, 0.0);
  size_t i = 0;
  while (i < n) {
    size_t j = i;
    while (j + 1 < n && intensities[order[j + 1]] == intensities[order[i]]) {
      j++;
    }
    const double rank = (n > 1) ? 0.5 * (i + j) / (n - 1) : 0.0;
    for (size_t k = i; k <= j; k++) {
      ranks[order[k]] = rank;
    }
    i = j + 1;
  }
  return ranks;
}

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
  std::vector<int> ka(n), kb(n);
  std::vector<std::array<double, 4>> wa(n), wb(n), dwb(n);
  std::vector<double> joint(m * m, 0.0);
  std::vector<double> hist_a(m, 0.0);
  std::vector<double> hist_b(m, 0.0);
  for (size_t i = 0; i < n; i++) {
    std::array<double, 4> unused;
    weights(a[i], ka[i], wa[i].data(), unused.data());
    weights(b[i], kb[i], wb[i].data(), dwb[i].data());
    for (int p = 0; p < 4; p++) {
      const int ja = ka[i] + p + 1;
      hist_a[ja] += wa[i][p] / n;
      hist_b[kb[i] + p + 1] += wb[i][p] / n;
      for (int q = 0; q < 4; q++) {
        joint[ja * m + kb[i] + q + 1] += wa[i][p] * wb[i][q] / n;
      }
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
  auto log_p = [](const double p) { return (p > 0.0) ? std::log(p) : 0.0; };
  for (size_t i = 0; i < n; i++) {
    double dh_b = 0.0;
    double dh_ab = 0.0;
    for (int q = 0; q < 4; q++) {
      const int kq = kb[i] + q + 1;
      dh_b -= log_p(hist_b[kq]) * dwb[i][q] / n;
      for (int p = 0; p < 4; p++) {
        const int ja = ka[i] + p + 1;
        const double w = wa[i][p] * dwb[i][q] / n;
        dh_ab -= log_p(joint[ja * m + kq]) * w;
      }
    }
    (*db)[i] = (-dh_b * h_ab + (h_a + h_b) * dh_ab) / (h_ab * h_ab);
  }
  return d;
}

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

/**
 * Minimize `f` over R^n from `x0` with Nelder-Mead, the first simplex `x0`
 * plus each of `steps`, for at most `max_evals` evaluations
 */
template <typename F>
static VecX nelder_mead(const F &f,
                        const VecX &x0,
                        const VecX &steps,
                        const int max_evals) {
  const int n = x0.size();
  std::vector<VecX> x(n + 1, x0);
  std::vector<double> fx(n + 1);
  for (int i = 0; i < n; i++) {
    x[i + 1](i) += steps(i);
  }
  int evals = 0;
  for (int i = 0; i <= n; i++) {
    fx[i] = f(x[i]);
    evals++;
  }

  while (evals < max_evals) {
    // The vertices from the best to the worst
    std::vector<int> order(n + 1);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
      return fx[a] < fx[b];
    });
    const int best = order.front();
    const int worst = order.back();
    const int second = order[n - 1];
    if (std::abs(fx[worst] - fx[best]) < 1e-10) {
      break;
    }

    // Reflect the worst through the centroid of the others, expand, contract
    // or shrink
    VecX centroid = VecX::Zero(n);
    for (int i = 0; i <= n; i++) {
      centroid += (i == worst) ? VecX::Zero(n) : VecX(x[i] / n);
    }
    const VecX xr = centroid + (centroid - x[worst]);
    const double fr = f(xr);
    evals++;
    if (fr < fx[best]) {
      const VecX xe = centroid + 2.0 * (centroid - x[worst]);
      const double fe = f(xe);
      evals++;
      x[worst] = (fe < fr) ? xe : xr;
      fx[worst] = std::min(fe, fr);
    } else if (fr < fx[second]) {
      x[worst] = xr;
      fx[worst] = fr;
    } else {
      const VecX xc = centroid + 0.5 * (x[worst] - centroid);
      const double fc = f(xc);
      evals++;
      if (fc < fx[worst]) {
        x[worst] = xc;
        fx[worst] = fc;
      } else {
        for (int i = 0; i <= n; i++) {
          if (i != best) {
            x[i] = x[best] + 0.5 * (x[i] - x[best]);
            fx[i] = f(x[i]);
            evals++;
          }
        }
      }
    }
  }

  const auto it = std::min_element(fx.begin(), fx.end());
  return x[std::distance(fx.begin(), it)];
}

/**
 * The mean NID of the views at the extrinsic `T0` plus a change [dr, dalpha],
 * of the points `visible`, on the `images`, for L-BFGS
 */
struct NidFunction : ceres::FirstOrderFunction {
  const CalibCameraLidarDirect &calib;
  const Vec7 T0;
  const std::vector<std::vector<int>> &visible;
  const std::vector<cv::Mat> &images;

  NidFunction(const CalibCameraLidarDirect &calib,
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

Status CalibCameraLidarDirect::load(const std::string &config_path) {
  ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(config_path));
  fs::path data_path;
  std::string model;
  Vec2i resolution;
  VecX intrinsic;
  RETURN_IF_ERROR(parse(config, "data_path", data_path));
  RETURN_IF_ERROR(parse(config, "cam0.camera_model", model));
  RETURN_IF_ERROR(parse(config, "cam0.resolution", resolution));
  RETURN_IF_ERROR(parse(config, "cam0.intrinsic", intrinsic));
  RETURN_IF_ERROR(parse(config, "lidar0.extrinsic", extrinsic, true));
  RETURN_IF_ERROR(add_camera(model, resolution, intrinsic));

  // The files by timestamp, their names
  auto list = [](const fs::path &dir, const std::string &ext) {
    std::map<timestamp_t, fs::path> files;
    if (fs::is_directory(dir)) {
      for (const auto &entry : fs::directory_iterator(dir)) {
        const auto &p = entry.path();
        if (p.extension() == ext) {
          files[std::stoll(p.stem().string())] = p;
        }
      }
    }
    return files;
  };
  const auto images = list(data_path / "cam0" / "data", ".png");
  const auto scans = list(data_path / "lidar0" / "data", ".pcd");
  if (images.empty() || scans.empty()) {
    const char *p = data_path.c_str();
    return STATUS_ERROR(NOT_FOUND, "No images or scans in [%s]!", p);
  }

  // Each image with the scan nearest it
  for (const auto &[ts, image_path] : images) {
    auto it = scans.lower_bound(ts);
    const bool last = (it == scans.end());
    const bool first = (it == scans.begin());
    if (last || (!first && ts - std::prev(it)->first < it->first - ts)) {
      it = std::prev(it);
    }
    const auto gray = cv::IMREAD_GRAYSCALE;
    const cv::Mat image = cv::imread(image_path.string(), gray);
    if (image.empty()) {
      const char *p = image_path.c_str();
      return STATUS_ERROR(IO_ERROR, "Failed to load [%s]!", p);
    }
    ASSIGN_OR_RETURN(const auto scan, LidarScan::load(it->second));
    add_view(image, *scan);
  }
  return {};
}

Status CalibCameraLidarDirect::add_camera(const std::string &model,
                                          const Vec2i &resolution,
                                          const VecX &intrinsic) {
  const auto &res = resolution;
  ASSIGN_OR_RETURN(camera, CameraGeometry::create(0, model, res, intrinsic));
  return {};
}

void CalibCameraLidarDirect::add_view(const cv::Mat &image,
                                      const LidarScan &scan) {
  DirectView view;
  cv::Mat gray = image;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  }
  gray.convertTo(view.image, CV_32F, 1.0 / 255.0);

  // Every k-th point, at most `max_points`
  const int n = scan.points.size();
  const int k = (max_points > 0 && n > max_points) ? n / max_points + 1 : 1;
  std::vector<double> intensities;
  for (int i = 0; i < n; i += k) {
    view.points.push_back(scan.points[i]);
    const bool has = scan.intensities.size() == scan.points.size();
    intensities.push_back(has ? scan.intensities[i] : 0.0);
  }
  view.intensities = rank_intensities(intensities);
  views.push_back(view);
}

double
CalibCameraLidarDirect::cost(const Vec7 &T_CL,
                             const std::vector<std::vector<int>> &visible,
                             const std::vector<cv::Mat> &images,
                             Vec6 *grad) const {
  const Mat4 T = tf(T_CL);
  const Mat3 C = tf_rot(T);
  const auto &model = camera->camera_model;
  const auto &res = camera->resolution;
  const auto &intrinsic = camera->intrinsic;

  // The views in parallel, their distances and gradients summed after
  const int num_views = views.size();
  std::vector<double> nids(num_views, 1.0);
  std::vector<Vec6> grads(num_views, Vec6::Zero());
#pragma omp parallel for schedule(dynamic)
  for (int v = 0; v < num_views; v++) {
    const auto &view = views[v];
    const cv::Mat &image = images[v];
    std::vector<double> a;
    std::vector<double> b;
    std::vector<int> ids;
    std::vector<Vec2> db_dz;
    for (const int i : visible[v]) {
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
      a.push_back(view.intensities[i]);
      b.push_back((1 - dw) * top + dw * bottom);
      if (grad) {
        const double d_top = r0[u + 1] - r0[u];
        const double d_bottom = r1[u + 1] - r1[u];
        const double gu = (1 - dw) * d_top + dw * d_bottom;
        db_dz.emplace_back(gu, bottom - top);
        ids.push_back(i);
      }
    }
    if (grad == nullptr) {
      nids[v] = nid(a, b, nid_bins);
      continue;
    }

    // The gradient, through the image, the projection and the pose
    std::vector<double> dnid_db;
    nids[v] = nid(a, b, nid_bins, &dnid_db);
    for (size_t k = 0; k < ids.size(); k++) {
      const Vec3 &p_L = view.points[ids[k]];
      const Vec3 p_C = tf_point(T, p_L);
      const MatX J_proj = model->project_jacobian(intrinsic, p_C);
      Eigen::Matrix<double, 3, 6> J_pose;
      J_pose << Mat3::Identity(), -C * skew(p_L);
      const Eigen::Matrix<double, 1, 6> J =
          db_dz[k].transpose() * J_proj * J_pose;
      grads[v] += dnid_db[k] * J.transpose();
    }
  }

  if (grad) {
    *grad = Vec6::Zero();
    for (const auto &g : grads) {
      *grad += g / num_views;
    }
  }
  return std::accumulate(nids.begin(), nids.end(), 0.0) / num_views;
}

Status CalibCameraLidarDirect::search_rotation() {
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
    const Mat4 T = tf(C, r);
    std::vector<std::vector<int>> visible(views.size());
    for (size_t v = 0; v < views.size(); v++) {
      const auto &pts = views[v].points;
      const double d = min_depth;
      visible[v] = render_lidar(*camera, T, pts, cell, d, depth_tol);
    }
    return cost(tf_vec(T), visible, images);
  };

  // The rotations of the axes, the signed permutations of determinant 1
  double best_nid = std::numeric_limits<double>::max();
  Mat3 best = tf_rot(tf(extrinsic));
  const int perms[6][3] =
      {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  for (const auto &perm : perms) {
    for (int signs = 0; signs < 8; signs++) {
      Mat3 C = Mat3::Zero();
      for (int i = 0; i < 3; i++) {
        C(i, perm[i]) = (signs >> i & 1) ? -1.0 : 1.0;
      }
      if (C.determinant() < 0.0) {
        continue;
      }
      const double d = nid_of(C);
      if (d < best_nid) {
        best_nid = d;
        best = C;
      }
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

Status CalibCameraLidarDirect::solve() {
  if (camera == nullptr) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No camera added!");
  }
  if (views.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No views added!");
  }
  if (init_search) {
    RETURN_IF_ERROR(search_rotation());
  }

  // The visible points of each view at the extrinsic
  auto render = [&](const Vec7 &T_CL) {
    const int num_views = views.size();
    std::vector<std::vector<int>> visible(num_views);
    const Mat4 T = tf(T_CL);
    const double d = min_depth;
    const double tol = depth_tol;
#pragma omp parallel for schedule(dynamic)
    for (int v = 0; v < num_views; v++) {
      const auto &pts = views[v].points;
      visible[v] = render_lidar(*camera, T, pts, cell, d, tol);
    }
    return visible;
  };

  // The extrinsic plus a change of its tangent space [dr, dalpha]
  auto plus = [&](const VecX &dx) {
    Vec7 T_CL;
    const auto type = ParamBlock::EXTRINSIC;
    ParamBlock::plus(type, extrinsic.data(), dx.data(), T_CL.data());
    return T_CL;
  };

  // The NID at the guess, on the images as they are, as the result's
  std::vector<cv::Mat> raw;
  for (const auto &view : views) {
    raw.push_back(view.image);
  }
  initial_nid = cost(extrinsic, render(extrinsic), raw);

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
      const auto visible = render(extrinsic);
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
        dx = nelder_mead(f, VecX::Zero(6), steps, max_evals);
      }
      extrinsic = plus(dx);
      const double after = cost(extrinsic, visible, images);
      if (verbose) {
        const double dr = dx.head<3>().norm();
        const double dalpha = dx.tail<3>().norm() * 180.0 / M_PI;
        printf("blur %.1f round %d: ", blur, round);
        printf("nid %.5f -> %.5f, ", before, after);
        printf("|dr| %.4f m, |dalpha| %.4f deg\n", dr, dalpha);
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

  final_nid = cost(extrinsic, render(extrinsic), raw);
  return {};
}

} // namespace cartesian
