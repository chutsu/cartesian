#include "Swf.hpp"

#include <algorithm>
#include <iostream>
#include <set>

#include "../camera/CameraGeometry.hpp"
#include "../core/Macros.hpp"
#include "../core/Transform.hpp"
#include "../imu/ImuGeometry.hpp"
#include "../imu/ImuParams.hpp"
#include "../imu/ImuPreintegrate.hpp"

namespace cartesian {

////////////////////////////////////////////////////////////////////////////////
// FRAME PROCESSING METHODS                                                   //
////////////////////////////////////////////////////////////////////////////////

void Swf::process_frame(const PendingFrame &frame) {
  if (camera_geoms.count(frame.camera_id) == 0) {
    FATAL("Camera [%d] was not added!", frame.camera_id);
  }

  // Add the pose and speed and biases, once for all the cameras
  if (poses.count(frame.ts) == 0 && add_node(frame.ts) == false) {
    return;
  }

  const int cam_id = frame.camera_id;
  const auto &camera = *camera_geoms.at(cam_id);
  trackers[cam_id].track_features(frame.ts, frame.image, camera, max_features);
  add_visual_factors(frame.camera_id, frame.ts);

  // Keep only the most recent frames in the problem
  while (window_size > 0 && static_cast<int>(window.size()) > window_size) {
    slide_window();
  }

  // The imu prediction drifts, optimize to correct it before the next frame
  const bool new_pose = timestamps.back() == frame.ts;
  const int num_frames = static_cast<int>(timestamps.size());
  const int num_points = static_cast<int>(points.size());
  const bool enabled = optimize_every > 0 && new_pose;
  const bool due = enabled && num_frames % optimize_every == 0;
  if (due && num_points >= optimize_min_points) {
    optimize(optimize_max_iters, false);
  }
}

void Swf::process_pending_frames() {
  // A frame can be processed once there is imu data at or after its timestamp
  while (pending_frames.empty() == false) {
    if (imu_buffer.size() == 0) {
      return;
    }
    if (pending_frames.front().ts > imu_buffer.timestamps.back()) {
      return;
    }

    const PendingFrame frame = pending_frames.front();
    pending_frames.pop_front();
    process_frame(frame);
  }
}

bool Swf::add_node(const timestamp_t ts) {
  if (imu_geoms.empty()) {
    FATAL("Imu was not added!");
  }
  const ImuParams &imu_params = imu_geoms.begin()->second->imu_params;

  // First node, the origin with the attitude from the gravity direction
  if (timestamps.empty()) {
    if (imu_buffer.size() < 2 || ts < imu_buffer.timestamps.front()) {
      return false;
    }

    // Assume the sensor starts at rest: the accelerometer measures gravity,
    // which gives the attitude, and the gyroscope its bias
    const int n = std::min(20, imu_buffer.size());
    const Mat3 C_WS = imu_buffer.estimateAttitude(n);
    Vec3 bg = Vec3::Zero();
    for (int i = 0; i < n; i++) {
      bg += imu_buffer.getGyr(i) / n;
    }
    add_pose(ts, tf(C_WS, Vec3::Zero()));
    add_velocity(ts, Vec3::Zero());
    add_imu_biases(ts, ImuBiases{Vec3::Zero(), bg});
    timestamps.push_back(ts);
    window.push_back(ts);
    imu_buffer.trim_before(ts);
    return true;
  }

  // Check there is imu data between the last and this node
  const timestamp_t ts_km1 = timestamps.back();
  if (ts <= ts_km1 || ts > imu_buffer.timestamps.back()) {
    return false;
  }
  const ImuBuffer imu_data = imu_buffer.extract(ts_km1, ts);
  if (imu_data.size() < 2) {
    return false;
  }

  // Predict the state at k from the state at k - 1 with the imu
  const Vec3 v_km1 = velocities.at(ts_km1);
  const Vec3 ba_km1 = imu_biases.at(ts_km1).bias_acc;
  const Vec3 bg_km1 = imu_biases.at(ts_km1).bias_gyr;
  const Mat4 T_km1 = tf(poses.at(ts_km1));

  const ImuPreintegrate pint{imu_params, imu_data, ba_km1, bg_km1};
  Mat4 T_k;
  Vec3 v_k;
  pint.predict(T_km1, v_km1, ba_km1, bg_km1, T_k, v_k);

  // Add pose, velocity and biases
  add_pose(ts, T_k);
  add_velocity(ts, v_k);
  add_imu_biases(ts, ImuBiases{ba_km1, bg_km1});

  // Add imu factor
  auto &biases_km1 = imu_biases.at(ts_km1);
  auto &biases_k = imu_biases.at(ts);
  auto resblock = ImuFactor::create(imu_params,
                                    imu_data,
                                    poses.at(ts_km1).data(),
                                    velocities.at(ts_km1).data(),
                                    biases_km1.bias_acc.data(),
                                    biases_km1.bias_gyr.data(),
                                    poses.at(ts).data(),
                                    velocities.at(ts).data(),
                                    biases_k.bias_acc.data(),
                                    biases_k.bias_gyr.data());
  const auto block = add_factor(*problem, resblock);
  // Of the frame it starts at
  factors[ts_km1].push_back({resblock, block.cost, block.id, -1});

  timestamps.push_back(ts);
  window.push_back(ts);
  imu_buffer.trim_before(ts);
  return true;
}

////////////////////////////////////////////////////////////////////////////////
// VISUAL FACTOR METHODS                                                      //
////////////////////////////////////////////////////////////////////////////////

void Swf::add_visual_factors(const int camera_id, const timestamp_t ts) {
  // Triangulate a track from the poses at its first and last measurements
  auto triangulate = [&](const FeatureTrack &track, Vec3 &p_W) {
    const timestamp_t ts1 = track.keypoints.begin()->first;
    const timestamp_t ts2 = track.keypoints.rbegin()->first;
    if (ts1 == ts2 || poses.count(ts1) == 0 || poses.count(ts2) == 0) {
      return false;
    }
    const auto &cam = *camera_geoms.at(track.camera_id);
    const Mat4 T_WC1 = get_camera_pose(ts1, track.camera_id);
    const Mat4 T_WC2 = get_camera_pose(ts2, track.camera_id);
    const double parallax = min_parallax_deg;
    const double max_err = max_reproj_error;
    return track.triangulate(cam, T_WC1, T_WC2, parallax, max_err, p_W);
  };

  auto &tracker = trackers.at(camera_id);
  for (const auto track_id : tracker.tracking) {
    auto &track = tracker.tracks.at(track_id);
    if (track.keypoints.count(ts) == 0) {
      continue;
    }

    // Has a point, add the new measurement. If the point is still the initial
    // guess, replace it once it can be triangulated
    if (track.point_id >= 0) {
      add_reproj_factor(track, ts);
      Vec3 p_W;
      if (track.triangulated == false && triangulate(track, p_W)) {
        points.at(track.point_id) = p_W;
        track.triangulated = true;
        guessed_points.erase(track.point_id);
      }
      continue;
    }

    // No point yet, triangulate when there is enough parallax. Without it
    // start from a guess along the first ray, the optimization corrects the
    // depth together with the poses. Add all the measurements so far.
    if (static_cast<int>(track.keypoints.size()) < min_track_length) {
      continue;
    }
    Vec3 p_W;
    const bool triangulated = triangulate(track, p_W);
    if (triangulated == false) {
      if (init_depth <= 0.0 || initial_guess(track, p_W) == false) {
        continue;
      }
    }
    add_point(p_W);
    track.point_id = static_cast<int>(points.size()) - 1;
    track.triangulated = triangulated;
    if (triangulated == false) {
      guessed_points.insert(track.point_id);
    }
    for (const auto &[ts_k, kp] : track.keypoints) {
      if (in_window(ts_k)) {
        add_reproj_factor(track, ts_k);
      }
    }
  }
}

bool Swf::initial_guess(const FeatureTrack &track, Vec3 &p_W) const {
  const timestamp_t ts1 = track.keypoints.begin()->first;
  if (poses.count(ts1) == 0) {
    return false;
  }
  const auto &kp1 = track.keypoints.begin()->second;
  const auto &camera_geom = camera_geoms.at(track.camera_id);
  const Mat4 T_WC1 = get_camera_pose(ts1, track.camera_id);
  const Vec3 ray = camera_geom->unit_ray(Vec2{kp1.pt.x, kp1.pt.y});
  p_W = tf_point(T_WC1, init_depth * ray);
  return true;
}

void Swf::add_reproj_factor(const FeatureTrack &track, const timestamp_t ts) {
  const auto &kp = track.keypoints.at(ts);
  const auto &cam = camera_geoms.at(track.camera_id);
  double *pose = poses.at(ts).data();
  double *point = points.at(track.point_id).data();
  const Vec2 z{kp.pt.x, kp.pt.y};
  auto resblock = CameraFactor::create(cam, pose, point, z, Mat2::Identity());
  const auto block = add_factor(*problem, resblock, loss.get());
  factors[ts].push_back({resblock, block.cost, block.id, track.point_id});
  point_refs[track.point_id]++;
}

////////////////////////////////////////////////////////////////////////////////
// WINDOW METHODS                                                             //
////////////////////////////////////////////////////////////////////////////////

bool Swf::in_window(const timestamp_t ts) const {
  return std::find(window.begin(), window.end(), ts) != window.end();
}

void Swf::slide_window() {
  const timestamp_t ts = window.front();
  window.pop_front();

  // Marginalize the state of the frame and its factors, the imu factor to the
  // next frame and the visual factors, with the previous prior if there is one.
  // The result is a prior on the next frame and on the points that other frames
  // still see, which carries what is known about them forward instead of
  // holding the next frame fixed. The points that no frame sees anymore are
  // marginalized too. The visual factors of the points that are still at the
  // initial guess (`init_depth`) are dropped instead, their depth is only a
  // guess.
  MarginalizationFactor::Ptr new_prior;
  if (marginalize) {
    set_constant_params();

    Factor::Ptrs marg_factors;
    std::vector<RobustLoss> losses;
    if (prior) {
      marg_factors.push_back(prior);
      losses.push_back(nullptr);
    }
    double *pose = poses.at(ts).data();
    double *vel = velocities.at(ts).data();
    double *ba = imu_biases.at(ts).bias_acc.data();
    double *bg = imu_biases.at(ts).bias_gyr.data();
    std::vector<double *> marg_params{pose, vel, ba, bg};
    for (const auto &factor : factors[ts]) {
      if (factor.point_id < 0) {
        marg_factors.push_back(factor.block);
        losses.push_back(nullptr);
        continue;
      }
      if (guessed_points.count(factor.point_id)) {
        continue;
      }
      marg_factors.push_back(factor.block);
      losses.push_back(ceres_robust_loss(loss.get()));
      if (point_refs.at(factor.point_id) == 1) {
        marg_params.push_back(points.at(factor.point_id).data());
      }
    }

    std::set<double *> fixed;
    for (const auto &factor : marg_factors) {
      for (auto ptr : factor->get_param_ptrs()) {
        if (problem->IsParameterBlockConstant(ptr)) {
          fixed.insert(ptr);
        }
      }
    }
    const auto &mf = marg_factors;
    const auto &mp = marg_params;
    new_prior = MarginalizationFactor::create(mf, mp, fixed, losses);
  }

  // Remove the factors of the frame, the visual factors and the imu factor
  // from the frame to the next one. The factors go before the parameters
  if (prior) {
    problem->RemoveResidualBlock(prior_id);
    prior = nullptr;
    prior_cost = nullptr;
  }
  for (const auto &factor : factors[ts]) {
    problem->RemoveResidualBlock(factor.id);

    // No frame in the window sees the point anymore
    if (factor.point_id >= 0 && --point_refs[factor.point_id] == 0) {
      problem->RemoveParameterBlock(points.at(factor.point_id).data());
      guessed_points.erase(factor.point_id);
    }
  }
  factors.erase(ts);

  // Remove the state of the frame, the estimate stays for the trajectory
  problem->RemoveParameterBlock(poses.at(ts).data());
  problem->RemoveParameterBlock(velocities.at(ts).data());
  problem->RemoveParameterBlock(imu_biases.at(ts).bias_acc.data());
  problem->RemoveParameterBlock(imu_biases.at(ts).bias_gyr.data());

  // Add the prior on the state of the next frame
  if (new_prior) {
    prior = new_prior;
    const auto block = add_factor(*problem, prior);
    prior_cost = block.cost;
    prior_id = block.id;
  }
}

std::vector<size_t> Swf::active_point_ids() const {
  std::vector<size_t> ids;
  for (const auto &[point_id, refs] : point_refs) {
    if (refs > 0) {
      ids.push_back(point_id);
    }
  }
  return ids;
}

////////////////////////////////////////////////////////////////////////////////
// OPTIMIZATION METHODS                                                       //
////////////////////////////////////////////////////////////////////////////////

void Swf::set_constant_params() {
  for (auto &[camera_id, camera] : camera_geoms) {
    if (estimate_camera == false) {
      problem->SetParameterBlockConstant(camera->intrinsic.data());
      problem->SetParameterBlockConstant(camera->extrinsic.data());
    }
  }
  for (auto &[imu_id, imu] : imu_geoms) {
    problem->SetParameterBlockConstant(imu->extrinsic.data());
  }
}

bool Swf::optimize(const int max_iters, const bool verbose) {
  if (timestamps.empty()) {
    return false;
  }

  // Fix the origin, the attitude is observable from gravity
  // Frames left the window: the prior from their marginalization constrains
  // the oldest one, without it hold the oldest one fixed
  const bool slid = window.size() < timestamps.size();
  if (slid == false || prior == nullptr) {
    const timestamp_t ts_anchor = window.front();
    problem->SetParameterBlockConstant(poses.at(ts_anchor).data());
    if (slid) {
      problem->SetParameterBlockConstant(velocities.at(ts_anchor).data());
      auto &biases = imu_biases.at(ts_anchor);
      problem->SetParameterBlockConstant(biases.bias_acc.data());
      problem->SetParameterBlockConstant(biases.bias_gyr.data());
    }
  }
  set_constant_params();

  // Solve
  ceres::Solver::Options options;
  options.minimizer_progress_to_stdout = verbose;
  options.linear_solver_type = ceres::DENSE_SCHUR;
  options.max_num_iterations = max_iters;
  options.num_threads = 4;
  ceres::Solver::Summary summary;
  ceres::Solve(options, problem.get(), &summary);
  final_cost = summary.final_cost;
  num_iters = summary.iterations.size();
  if (verbose) {
    std::cout << summary.BriefReport() << std::endl;
  }

  return summary.IsSolutionUsable();
}

////////////////////////////////////////////////////////////////////////////////
// SETUP METHODS                                                              //
////////////////////////////////////////////////////////////////////////////////

Swf::Swf() {
  // Setup solver
  prob_options.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.enable_fast_removal = true;
  problem = std::make_shared<ceres::Problem>(prob_options);
  loss = std::make_unique<ceres::HuberLoss>(2.0);
}

void Swf::add_camera(const int camera_id,
                     const std::string &camera_model,
                     const Vec2i &resolution,
                     const VecX &intrinsic,
                     const Vec7 &extrinsic) {
  // Add camera geometry
  const auto &model = camera_model;
  const auto &res = resolution;
  const int id = camera_id;
  const auto &ext = extrinsic;
  auto camera =
      std::make_shared<CameraGeometry>(id, model, res, intrinsic, ext);
  camera_geoms[camera_id] = camera;

  // Add camera intrinsic
  const int intrinsic_size = camera->intrinsic.size();
  problem->AddParameterBlock(camera->intrinsic.data(), intrinsic_size);

  // Add camera extrinsic
  problem->AddParameterBlock(camera->extrinsic.data(), 7);
  problem->SetManifold(camera->extrinsic.data(), &pose_plus);
  if (camera_id == 0) {
    problem->SetParameterBlockConstant(camera->extrinsic.data());
  }
}

void Swf::add_imu(const int imu_id,
                  const ImuParams &imu_params,
                  const Vec7 &extrinsic) {
  // Add imu geometry
  auto imu = std::make_shared<ImuGeometry>(imu_id, imu_params, extrinsic);
  imu_geoms[imu_id] = imu;

  // Add imu extrinsic
  problem->AddParameterBlock(imu->extrinsic.data(), 7);
  problem->SetManifold(imu->extrinsic.data(), &pose_plus);
}

////////////////////////////////////////////////////////////////////////////////
// DATA METHODS                                                               //
////////////////////////////////////////////////////////////////////////////////

void Swf::add_point(const Vec3 &point) {
  const size_t point_id = points.size();
  points[point_id] = point;
  problem->AddParameterBlock(points.at(point_id).data(), 3);
}

void Swf::add_pose(const timestamp_t ts, const Mat4 &pose) {
  poses[ts] = tf_vec(pose);
  problem->AddParameterBlock(poses.at(ts).data(), 7);
  problem->SetManifold(poses.at(ts).data(), &pose_plus);
}

void Swf::add_velocity(const timestamp_t ts, const Vec3 &v_WS) {
  velocities[ts] = v_WS;
  problem->AddParameterBlock(velocities.at(ts).data(), 3);
}

void Swf::add_imu_biases(const timestamp_t ts, const ImuBiases &biases) {
  imu_biases[ts] = biases;
  problem->AddParameterBlock(imu_biases.at(ts).bias_acc.data(), 3);
  problem->AddParameterBlock(imu_biases.at(ts).bias_gyr.data(), 3);
}

void Swf::add_camera_frame(const timestamp_t ts,
                           const int camera_id,
                           const cv::Mat &image) {
  pending_frames.push_back({ts, camera_id, image.clone()});
  process_pending_frames();
}

void Swf::add_imu_measurement(const timestamp_t ts,
                              const Vec3 &imu_acc,
                              const Vec3 &imu_gyr) {
  imu_buffer.add(ts, imu_acc, imu_gyr);
  process_pending_frames();
}

Mat4 Swf::get_camera_pose(const timestamp_t ts, const int camera_id) const {
  const Mat4 T_WS = tf(poses.at(ts));
  const Mat4 T_SCi = tf(camera_geoms.at(camera_id)->extrinsic);
  return T_WS * T_SCi;
}

////////////////////////////////////////////////////////////////////////////////
// OPTIMIZATION METHODS                                                       //
////////////////////////////////////////////////////////////////////////////////

bool Swf::solve(const bool verbose) { return optimize(50, verbose); }

} // namespace cartesian
