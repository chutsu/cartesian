#pragma once
#include <deque>
#include <map>
#include <set>

#include "../camera/CameraGeometry.hpp"
#include "../ceres/CeresBlock.hpp"
#include "../ceres/CeresFactor.hpp"
#include "../ceres/PoseManifold.hpp"
#include "../ceres/TiltManifold.hpp"
#include "../core/DataType.hpp"
#include "../factors/CameraFactor.hpp"
#include "../factors/ImuFactor.hpp"
#include "../factors/MarginalizationFactor.hpp"
#include "../imu/ImuBiases.hpp"
#include "../imu/ImuBuffer.hpp"
#include "../imu/ImuGeometry.hpp"
#include "../imu/ImuParams.hpp"

#include "FeatureTrack.hpp"
#include "FeatureTracker.hpp"

namespace cartesian {

/**
 * Visual-inertial structure from motion, poses are T_WS (imu frame)
 *
 * Add imu measurements and camera frames in time order. Each frame is
 * predicted with the preintegrated imu, its features are tracked and
 * triangulated, and the state is optimized every few frames. The sensor is
 * assumed to start at rest, at the origin.
 *
 * With `window_size` set, only the latest frames are optimized. The frame that
 * leaves the window is marginalized into a prior (`marginalize`), or else the
 * oldest frame in the window is held fixed.
 *
 *     Swf swf;
 *     swf.window_size = 30; // Optimize the last 30 frames
 *     swf.add_camera(0, "BrownConrady4", res, intrinsic, tf_vec(T_SC0));
 *     swf.add_imu(0, imu_params, tf_vec());
 *
 *     // The measurements in time order
 *     swf.add_imu_measurement(ts, acc, gyr);
 *     swf.add_camera_frame(ts, 0, image);
 *     ...
 *     swf.solve();
 *     const Mat4 T_WC0 = swf.get_camera_pose(ts, 0);
 */
struct Swf {
  //////////////////////////////////////////////////////////////////////////////
  // PRIVATE MEMBERS                                                          //
  //////////////////////////////////////////////////////////////////////////////

  struct PendingFrame {
    timestamp_t ts;
    int camera_id;
    cv::Mat image;
  };

  /** A factor in the problem, and the point it measures if any */
  struct FactorEntry {
    Factor::Ptr block;
    CeresFactor::Ptr cost; // Kept alive while the block is in problem
    ceres::ResidualBlockId id;
    int point_id = -1;
  };

  std::deque<PendingFrame> pending_frames;
  std::map<int, FeatureTracker> trackers;
  /** Factors, by the frame they are of */
  std::map<timestamp_t, std::vector<FactorEntry>> factors;
  /** Number of factors of the points */
  std::map<size_t, int> point_refs;
  /** Points at the initial guess, not triangulated */
  std::set<size_t> guessed_points;
  /** Marginalization of the old frames */
  MarginalizationFactor::Ptr prior;

  CeresFactor::Ptr prior_cost;
  ceres::ResidualBlockId prior_id = nullptr;

  //////////////////////////////////////////////////////////////////////////////
  // FRAME PROCESSING METHODS                                                 //
  //////////////////////////////////////////////////////////////////////////////

  /** Add the pose and factors of a frame, and track its features */
  void process_frame(const PendingFrame &frame);

  /** Process the queued frames that have imu data at or after their time */
  void process_pending_frames();

  /** Add the pose, speed and biases at `ts`, predicted with the imu */
  bool add_node(const timestamp_t ts);

  //////////////////////////////////////////////////////////////////////////////
  // VISUAL FACTOR METHODS                                                    //
  //////////////////////////////////////////////////////////////////////////////

  /** Add the reprojection factors of the features tracked at `ts` */
  void add_visual_factors(const int camera_id, const timestamp_t ts);

  /** Guess the point of a track, at `init_depth` along its first ray */
  bool initial_guess(const FeatureTrack &track, Vec3 &p_W) const;

  /** Add the reprojection factor of the track measurement at `ts` */
  void add_reproj_factor(const FeatureTrack &track, const timestamp_t ts);

  //////////////////////////////////////////////////////////////////////////////
  // WINDOW METHODS                                                           //
  //////////////////////////////////////////////////////////////////////////////

  /** Check if the frame at `ts` is in the problem */
  bool in_window(const timestamp_t ts) const;

  /** Remove the oldest frame from the problem, its estimate is kept */
  void slide_window();

  //////////////////////////////////////////////////////////////////////////////
  // OPTIMIZATION METHODS                                                     //
  //////////////////////////////////////////////////////////////////////////////

  /** Set the parameters that are not estimated constant in the problem */
  void set_constant_params();

  /** Optimize the problem for at most `max_iters` iterations */
  bool optimize(const int max_iters, const bool verbose);

  //////////////////////////////////////////////////////////////////////////////
  // SETTINGS                                                                 //
  //////////////////////////////////////////////////////////////////////////////

  int max_features = 100;        // Max number of features tracked / camera
  int min_track_length = 5;      // Min number of views to triangulate
  double min_parallax_deg = 1.0; // Min parallax to triangulate [deg]
  double max_reproj_error = 3.0; // Max error of a triangulated point [px]
  double init_depth = 1.0;       // Depth of points before they have parallax
  bool estimate_camera = false;  // Optimize the camera intrinsics+extrinsics
  int optimize_every = 5;        // Optimize every n poses, 0 to never
  int optimize_min_points = 10;  // Min number of points to optimize
  int optimize_max_iters = 10;   // Max iterations of the optimization
  int window_size = 0;           // Number of recent frames optimized, 0: all
  bool marginalize = true;       // Marginalize the frames that leave window

  //////////////////////////////////////////////////////////////////////////////
  // MEMBERS                                                                  //
  //////////////////////////////////////////////////////////////////////////////

  // Solver
  ceres::Problem::Options prob_options;
  std::shared_ptr<ceres::Problem> problem;
  std::unique_ptr<ceres::LossFunction> loss;
  PoseManifold pose_plus;
  TiltManifold tilt_plus;
  double final_cost = 0.0;
  int num_iters = 0;

  // Sensors
  std::map<int, CameraGeometry::Ptr> camera_geoms;
  std::map<int, ImuGeometry::Ptr> imu_geoms;

  // Data
  std::map<size_t, Vec3> points;
  std::map<size_t, Vec7> poses;
  std::map<timestamp_t, Vec3> velocities;      // Velocity v_WS
  std::map<timestamp_t, ImuBiases> imu_biases; // Accel and gyro biases
  std::vector<timestamp_t> timestamps;         // Timestamps of the poses
  std::deque<timestamp_t> window;              // Frames in the problem
  ImuBuffer imu_buffer;

  //////////////////////////////////////////////////////////////////////////////
  // SETUP METHODS                                                            //
  //////////////////////////////////////////////////////////////////////////////

  Swf();

  /** Add camera, `extrinsic` is the camera pose in the imu frame T_SCi */
  void add_camera(const int camera_id,
                  const std::string &camera_model,
                  const Vec2i &resolution,
                  const VecX &intrinsic,
                  const Vec7 &extrinsic);

  /** Add Imu */
  void add_imu(const int imu_id,
               const ImuParams &imu_params,
               const Vec7 &extrinsic);

  //////////////////////////////////////////////////////////////////////////////
  // DATA METHODS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Add point p_W, the point id is the number of points before it was added,
   * so the first point has id 0, the second id 1, and so on
   */
  void add_point(const Vec3 &point);

  /** Add sensor pose T_WS at time `ts` */
  void add_pose(const timestamp_t ts, const Mat4 &pose);

  /** Add velocity v_WS at time `ts` */
  void add_velocity(const timestamp_t ts, const Vec3 &v_WS);

  /** Add the accelerometer and gyroscope biases at time `ts` */
  void add_imu_biases(const timestamp_t ts,
                      const ImuBiases &biases = ImuBiases());

  /** Add a camera frame, tracks features and adds pose and visual factors */
  void add_camera_frame(const timestamp_t ts,
                        const int camera_id,
                        const cv::Mat &image);

  /** Add an imu measurement, adds the imu factors of the pending frames */
  void add_imu_measurement(const timestamp_t ts,
                           const Vec3 &imu_acc,
                           const Vec3 &imu_gyr);

  /** Camera pose T_WCi at time `ts` */
  Mat4 get_camera_pose(const timestamp_t ts, const int camera_id) const;

  /** Ids of the points that are in the problem, i.e. seen by a frame in it */
  std::vector<size_t> active_point_ids() const;

  //////////////////////////////////////////////////////////////////////////////
  // OPTIMIZATION METHODS                                                     //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Optimize the poses, speeds and biases, and points. The first pose is held
   * fixed, and so are the camera parameters unless `estimate_camera` is set.
   * Returns true if the solver converged.
   */
  bool solve(const bool verbose = false);
};

} // namespace cartesian
