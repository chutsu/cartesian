#include "CalibProblem.hpp"

#include <opencv2/imgcodecs.hpp>

#include "../camera/CameraGeometry.hpp"
#include "../camera/CameraModel.hpp"
#include "../core/Data.hpp"
#include "../core/Filesystem.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../core/Macros.hpp"
#include "../core/Transform.hpp"
#include "../core/YamlConfig.hpp"
#include "../imu/ImuGeometry.hpp"

#include "CalibTargetChain.hpp"
#include "CalibTargetConfig.hpp"
#include "CalibTargetGeometry.hpp"
#include "CameraChain.hpp"

namespace cartesian {

CalibProblem::CalibProblem() {
  // Setup solver
  setup_solver();
}

Status CalibProblem::load(const std::string &config_path) {
  this->config_path = config_path;

  // Parse config
  ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(config_path));

  // -- Parse data settings
  RETURN_IF_ERROR(parse(config, "data_path", data_path));

  // -- Parse calibration target settings
  for (int target_id = 0; target_id < 100; target_id++) {
    // Check if key exists
    const std::string prefix = "target" + std::to_string(target_id);
    if (yaml_has_key(config, prefix) == 0) {
      continue;
    }

    // Load calibration target config
    const auto parsed = CalibTargetConfig::parse(config, prefix, target_id);
    RETURN_IF_ERROR(parsed);
    add_target(**parsed, tf_vec());
  }

  // -- Parse camera settings
  for (int camera_id = 0; camera_id < 100; camera_id++) {
    // Check if key exists
    const std::string prefix = "cam" + std::to_string(camera_id);
    if (yaml_has_key(config, prefix) == 0) {
      continue;
    }

    // Parse
    Vec2i resolution;
    std::string camera_model;
    VecX intrinsic;
    Vec7 extrinsic = tf_vec();
    RETURN_IF_ERROR(parse(config, prefix + ".resolution", resolution));
    RETURN_IF_ERROR(parse(config, prefix + ".camera_model", camera_model));
    RETURN_IF_ERROR(parse(config, prefix + ".intrinsic", intrinsic, true));
    RETURN_IF_ERROR(parse(config, prefix + ".extrinsic", extrinsic, true));

    // Add camera and load its data
    const auto &model = camera_model;
    const auto &res = resolution;
    RETURN_IF_ERROR(add_camera(camera_id, model, res, intrinsic, extrinsic));
    RETURN_IF_ERROR(load_camera_data(camera_id));
  }

  // -- Parse LiDAR settings, the extrinsics are the initial guesses
  for (int lidar_id = 0; lidar_id < 100; lidar_id++) {
    const std::string prefix = "lidar" + std::to_string(lidar_id);
    if (yaml_has_key(config, prefix) == 0) {
      continue;
    }

    Vec7 extrinsic = tf_vec();
    RETURN_IF_ERROR(parse(config, prefix + ".extrinsic", extrinsic, true));
    add_lidar(lidar_id, extrinsic);
    RETURN_IF_ERROR(load_lidar_data(lidar_id));
  }

  // -- Parse IMU settings
  {
    const int imu_id = 0;
    const std::string prefix = "imu" + std::to_string(imu_id);
    if (yaml_has_key(config, prefix) == 0) {
      return {};
    }

    ImuParams imu;
    auto get = [&](const char *name, double &value) {
      return parse(config, prefix + "." + name, value);
    };
    RETURN_IF_ERROR(get("acc_noise_density", imu.acc_noise_density));
    RETURN_IF_ERROR(get("gyr_noise_density", imu.gyr_noise_density));
    RETURN_IF_ERROR(get("random_walk_acc", imu.bias_walk_acc));
    RETURN_IF_ERROR(get("random_walk_gyr", imu.bias_walk_gyr));
    add_imu(imu_id, imu, tf_vec());

    // Load IMU data
    RETURN_IF_ERROR(load_imu_data(imu_id));
  }

  return {};
}

////////////////////////////////////////////////////////////////////////////////
// SETUP METHODS                                                              //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::setup_solver() {
  prob_options.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  prob_options.enable_fast_removal = true;
  problem = std::make_shared<ceres::Problem>(prob_options);
}

////////////////////////////////////////////////////////////////////////////////
// LOAD METHODS                                                               //
////////////////////////////////////////////////////////////////////////////////

Status CalibProblem::load_camera_data(const int camera_id) {
  // Setup the detectors of the calibration targets, per target type
  std::map<std::string, std::vector<const CalibTargetConfig *>> configs;
  for (const auto &[target_id, config] : target_configs) {
    configs[config->type()].push_back(config.get());
  }
  std::vector<CalibTargetDetector::Ptr> detectors;
  for (const auto &[type, same_type] : configs) {
    for (auto &detector : same_type.front()->create_detectors(same_type)) {
      detectors.push_back(std::move(detector));
    }
  }

  // Form target dirs
  bool cache_exists = false;
  const std::string camera_string = "cam" + std::to_string(camera_id);
  const fs::path &camera_dir = data_path / camera_string / "data";

  for (const auto &[target_id, _] : target_geometries) {
    // Check if target dir exists
    const std::string target_prefix = "target" + std::to_string(target_id);
    const fs::path &target_dir = data_path / target_prefix / camera_string;
    if (fs::exists(target_dir)) {
      cache_exists = true;
      continue;
    }

    // Create target dir
    if (system(("mkdir -p " + target_dir.string()).c_str()) != 0) {
      const char *dir = target_dir.c_str();
      return STATUS_ERROR(IO_ERROR, "Cannot create dir [%s]!", dir);
    }
  }

  // Get image files, their names are their timestamps
  if (fs::is_directory(camera_dir) == false) {
    const char *dir = camera_dir.c_str();
    return STATUS_ERROR(NOT_FOUND, "No camera data dir [%s]!", dir);
  }
  std::vector<fs::path> image_paths;
  for (const auto &path : fs::directory_iterator(camera_dir)) {
    const std::string ts_str = path.path().stem();
    if (std::all_of(ts_str.begin(), ts_str.end(), ::isdigit) == false) {
      const char *p = path.path().c_str();
      return STATUS_ERROR(PARSE_ERROR, "Invalid image file [%s]!", p);
    }
    image_paths.push_back(path);
  }
  sort(image_paths.begin(), image_paths.end());

  // Detect calibration targets
  if (cache_exists == false) {
    const std::string desc = "Processing " + camera_string + " data: ";
    for (size_t k = 0; k < image_paths.size(); k++) {
      if (verbose) {
        print_progress((double) k / (double) image_paths.size(), desc);
      }

      const fs::path image_path = image_paths[k];
      const std::string ts_str = image_path.stem();
      const timestamp_t ts = std::stoull(ts_str);

      // Detect and save every calibration target, also the ones not found
      const auto &image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
      auto save = [&](const auto &target) {
        const std::string id_str = std::to_string(target->target_id);
        const fs::path target_prefix = "target" + id_str;
        const fs::path target_dir = data_path / target_prefix / camera_string;
        target->save(target_dir / (ts_str + ".csv"));
      };
      for (const auto &detector : detectors) {
        for (const auto &target : detector->detect(ts, camera_id, image)) {
          save(target);
        }
      }
    }
    if (verbose) {
      print_progress(1.0);
    }
  }

  // Load calibration targets
  const std::string desc = "Loading " + camera_string + " data: ";
  for (size_t k = 0; k < image_paths.size(); k++) {
    if (verbose) {
      print_progress((double) k / (double) image_paths.size(), desc);
    }

    const fs::path image_path = image_paths[k];
    const std::string ts_str = image_path.stem();
    const timestamp_t ts = std::stoull(ts_str);

    for (const auto &[target_id, _] : target_geometries) {
      const fs::path target_prefix = "target" + std::to_string(target_id);
      const fs::path target_dir = data_path / target_prefix / camera_string;
      const fs::path target_csv = target_dir / (ts_str + ".csv");

      // Load calibration target
      const auto &config = target_configs.at(target_id);
      ASSIGN_OR_RETURN(const auto calib_target, config->load(target_csv));

      // Add camera measurement
      add_camera_measurement(ts, camera_id, calib_target);
    }
  }
  if (verbose) {
    print_progress(1.0);
  }

  return {};
}

Status CalibProblem::load_imu_data(const int imu_id) {
  // Setup
  const std::string imu_string = "imu" + std::to_string(imu_id);
  const fs::path imu_path = data_path / imu_string / "data.csv";

  // Open IMU data.csv
  FILE *imu_csv = fopen(imu_path.c_str(), "r");
  if (imu_csv == nullptr) {
    const char *path = imu_path.c_str();
    return STATUS_ERROR(NOT_FOUND, "IMU data not found [%s]!", path);
  }
  const Status header = skip_line(imu_csv);
  if (header.ok() == false) {
    fclose(imu_csv);
    return header;
  }

  // Parse csv file
  const std::string desc = "Loading " + imu_string + " data: ";
  const char *scan_format = "%ld,%lf,%lf,%lf,%lf,%lf,%lf";
  const int num_rows = file_rows(imu_path) - 1;

  ImuBuffer imu_buffer;
  for (int i = 0; i < num_rows; i++) {
    if (verbose) {
      print_progress((double) i / (double) num_rows, desc);
    }

    // Parse line
    timestamp_t ts;
    Vec3 imu_acc;
    Vec3 imu_gyr;
    double *w = imu_gyr.data();
    double *a = imu_acc.data();
    const char *fmt = scan_format;
    FILE *fp = imu_csv;
    const int n = fscanf(fp, fmt, &ts, w, w + 1, w + 2, a, a + 1, a + 2);
    if (n != 7) {
      fclose(imu_csv);
      const char *path = imu_path.c_str();
      return STATUS_ERROR(PARSE_ERROR, "Bad line %d in [%s]!", i, path);
    }

    // Add to imu buffer
    imu_buffer.add(ts, imu_acc, imu_gyr);
  }
  if (verbose) {
    print_progress(1.0);
  }

  fclose(imu_csv);

  // Add imu data
  imu_data[imu_id] = imu_buffer;
  return {};
}

Status CalibProblem::load_lidar_data(const int lidar_id) {
  const std::string lidar_string = "lidar" + std::to_string(lidar_id);
  const fs::path lidar_dir = data_path / lidar_string / "data";
  if (fs::is_directory(lidar_dir) == false) {
    const char *dir = lidar_dir.c_str();
    return STATUS_ERROR(NOT_FOUND, "No lidar data dir [%s]!", dir);
  }

  for (const auto &entry : fs::directory_iterator(lidar_dir)) {
    if (entry.path().extension() != ".pcd") {
      continue;
    }
    ASSIGN_OR_RETURN(const auto scan, LidarScan::load(entry.path()));
    add_lidar_measurement(lidar_id, scan);
  }

  return {};
}

////////////////////////////////////////////////////////////////////////////////
// CAMERA METHODS                                                             //
////////////////////////////////////////////////////////////////////////////////

Status CalibProblem::add_camera(const int camera_id,
                                const std::string &camera_model,
                                const Vec2i &resolution,
                                const VecX &intrinsic,
                                const Vec7 &extrinsic) {
  // Add camera geometry
  const auto &model = camera_model;
  const auto &res = resolution;
  const int id = camera_id;
  const auto &ext = extrinsic;
  const auto created = CameraGeometry::create(id, model, res, intrinsic, ext);
  RETURN_IF_ERROR(created);
  const auto camera = *created;
  camera_geometries[camera_id] = camera;

  // Add camera intrinsic
  const int intrinsic_size = camera->intrinsic.size();
  problem->AddParameterBlock(camera->intrinsic.data(), intrinsic_size);

  // Add camera extrinsic
  problem->AddParameterBlock(camera->extrinsic.data(), 7);
  problem->SetManifold(camera->extrinsic.data(), &pose_plus);
  if (camera_id == 0) {
    problem->SetParameterBlockConstant(camera->extrinsic.data());
  }

  return {};
}

void CalibProblem::add_camera_measurement(
    const timestamp_t ts,
    const int camera_id,
    const CalibTarget::Ptr &calib_target) {
  const int target_id = calib_target->target_id;
  camera_data[camera_id][ts][target_id] = calib_target;
}

bool CalibProblem::has_camera_measurement(const timestamp_t ts,
                                          const int camera_id,
                                          const int target_id) const {
  if (camera_data.count(camera_id) == 0) {
    return false;
  } else if (camera_data.at(camera_id).count(ts) == 0) {
    return false;
  } else if (camera_data.at(camera_id).at(ts).count(target_id) == 0) {
    return false;
  }
  return true;
}

int CalibProblem::get_num_cameras() const { return camera_geometries.size(); }

std::map<int, CalibTarget::Data> &CalibProblem::get_all_camera_data() {
  return camera_data;
}

CalibTarget::Data &CalibProblem::get_camera_data(const int camera_id) {
  return camera_data.at(camera_id);
}

std::map<int, CameraGeometry::Ptr> &CalibProblem::get_all_camera_geometries() {
  return camera_geometries;
}

CameraGeometry::Ptr &CalibProblem::get_camera_geometry(const int camera_id) {
  return camera_geometries.at(camera_id);
}

Status CalibProblem::check_data() const {
  if (camera_data.size() == 0) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No camera data!");
  }
  if (camera_geometries.size() == 0) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No cameras added!");
  }
  if (target_geometries.size() == 0) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No targets added!");
  }
  return {};
}

Status CalibProblem::initialize_camera_intrinsics() {
  // Pre-check
  RETURN_IF_ERROR(check_data());

  // Initialize camera intrinsics
  std::map<int, std::map<int, Vec3>> target_points;
  for (const auto &[target_id, target_geometry] : target_geometries) {
    target_points[target_id] = target_geometry->points;
  }
  auto &data = get_all_camera_data();
  auto &cameras = get_all_camera_geometries();
  CalibInit::initialize_camera_intrinsics(data, target_points, cameras);

  return {};
}

Status CalibProblem::initialize_camera_extrinsics() {
  // Pre-check
  if (get_num_cameras() < 2) {
    return {};
  }
  RETURN_IF_ERROR(check_data());

  // Initialize camera extrinsics
  auto &data = get_all_camera_data();
  auto &cameras = get_all_camera_geometries();
  auto &targets = get_all_target_geometries();
  return CalibInit::initialize_camera_extrinsics(data, cameras, targets);
}

////////////////////////////////////////////////////////////////////////////////
// IMU METHODS                                                                //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::add_imu(const int imu_id,
                           const ImuParams &imu_params,
                           const Vec7 &extrinsic) {
  // Add IMU geometry
  auto imu = std::make_shared<ImuGeometry>(imu_id, imu_params, extrinsic);
  imu_geometries[imu_id] = imu;

  // Add IMU extrinsic
  problem->AddParameterBlock(imu_geometries[imu_id]->extrinsic.data(), 7);
  problem->SetManifold(imu_geometries[imu_id]->extrinsic.data(), &pose_plus);
}

int CalibProblem::get_num_imus() const { return imu_geometries.size(); }

std::map<int, ImuBuffer> &CalibProblem::get_all_imu_data() { return imu_data; }

ImuBuffer &CalibProblem::get_imu_data(const int imu_id) {
  return imu_data.at(imu_id);
}

std::map<int, ImuGeometry::Ptr> &CalibProblem::get_all_imu_geometries() {
  return imu_geometries;
}

ImuGeometry::Ptr &CalibProblem::get_imu_geometry(const int imu_id) {
  return imu_geometries.at(imu_id);
}

////////////////////////////////////////////////////////////////////////////////
// LIDAR METHODS                                                              //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::add_lidar(const int lidar_id, const Vec7 &extrinsic) {
  if (lidar_geometries.count(lidar_id)) {
    FATAL("LiDAR [%d] already exists!", lidar_id);
  }
  auto lidar = std::make_shared<LidarGeometry>(lidar_id, extrinsic);
  lidar_geometries[lidar_id] = lidar;
  problem->AddParameterBlock(lidar->extrinsic.data(), 7);
  problem->SetManifold(lidar->extrinsic.data(), &pose_plus);

  // The scale of the ranges, fixed unless a calibrator estimates it
  problem->AddParameterBlock(&lidar->scale, 1);
  problem->SetParameterBlockConstant(&lidar->scale);
}

void CalibProblem::add_lidar_measurement(const int lidar_id,
                                         const LidarScan::Ptr &scan) {
  lidar_data[lidar_id][scan->ts] = scan;
}

int CalibProblem::get_num_lidars() const { return lidar_geometries.size(); }

std::map<timestamp_t, LidarScan::Ptr> &
CalibProblem::get_lidar_data(const int lidar_id) {
  return lidar_data.at(lidar_id);
}

LidarGeometry::Ptr &CalibProblem::get_lidar_geometry(const int lidar_id) {
  return lidar_geometries.at(lidar_id);
}

////////////////////////////////////////////////////////////////////////////////
// CALIBRATION TARGET METHODS                                                 //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::add_target(const CalibTargetConfig &config,
                              const Vec7 &extrinsic) {
  target_configs[config.target_id] = config.clone();
  add_target(config.target_id, config.get_object_points(), extrinsic);
}

void CalibProblem::add_target(const int target_id,
                              const std::map<int, Vec3> &points,
                              const Vec7 &extrinsic) {
  // Add target geometry
  if (target_geometries.count(target_id)) {
    FATAL("Calibration target [%d] already exists!", target_id);
  }
  using Geometry = CalibTargetGeometry;
  auto target = std::make_shared<Geometry>(target_id, extrinsic, points);
  target_geometries[target_id] = target;

  // Target extrinsic
  problem->AddParameterBlock(target->extrinsic.data(), 7);
  problem->SetManifold(target->extrinsic.data(), &pose_plus);
  if (target_id == 0) {
    problem->SetParameterBlockConstant(target->extrinsic.data());
  }

  // Target points
  for (auto &[point_id, point] : points) {
    target->points[point_id] = point;
    problem->AddParameterBlock(target->points[point_id].data(), 3);
    problem->SetParameterBlockConstant(target->points[point_id].data());
  }
}

void CalibProblem::set_target_pose(const Mat4 &transform) {
  target_pose = tf_vec(transform);
  problem->AddParameterBlock(target_pose.data(), 7);

  // Fix gauge freedom: the target pose T_WT0 defines the world origin and
  // heading, so only its tilt (roll, pitch) is estimated. Translation and yaw
  // are unobservable and held fixed at their initial values.
  problem->SetManifold(target_pose.data(), &tilt_plus);
}

Vec7 &CalibProblem::get_target_pose() { return target_pose; }

double *CalibProblem::get_target_pose_ptr() { return target_pose.data(); }

int CalibProblem::get_num_targets() const { return target_geometries.size(); }

std::map<int, CalibTargetGeometry::Ptr> &
CalibProblem::get_all_target_geometries() {
  return target_geometries;
}

CalibTargetGeometry::Ptr &
CalibProblem::get_target_geometry(const int target_id) {
  return target_geometries.at(target_id);
}

Vec3 &CalibProblem::get_target_point(const int target_id, const int point_id) {
  return target_geometries.at(target_id)->points[point_id];
}

////////////////////////////////////////////////////////////////////////////////
// POSE METHODS                                                               //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::add_pose(const timestamp_t ts, const Mat4 &pose) {
  timestamps.insert(ts);
  poses[ts] = tf_vec(pose);
  problem->AddParameterBlock(poses.at(ts).data(), 7);
  problem->SetManifold(poses.at(ts).data(), &pose_plus);
}

Vec7 &CalibProblem::get_pose(const timestamp_t ts) { return poses[ts]; }

double *CalibProblem::get_pose_ptr(const timestamp_t ts) {
  return poses.at(ts).data();
}

////////////////////////////////////////////////////////////////////////////////
// VELOCITY AND IMU BIASES METHODS                                            //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::add_velocity(const timestamp_t ts, const Vec3 &v_WS) {
  velocities[ts] = v_WS;
  problem->AddParameterBlock(velocities.at(ts).data(), 3);
}

double *CalibProblem::get_velocity_ptr(const timestamp_t ts) {
  return velocities.at(ts).data();
}

void CalibProblem::add_imu_biases(const timestamp_t ts,
                                  const ImuBiases &biases) {
  imu_biases[ts] = biases;
  problem->AddParameterBlock(imu_biases.at(ts).bias_acc.data(), 3);
  problem->AddParameterBlock(imu_biases.at(ts).bias_gyr.data(), 3);
}

double *CalibProblem::get_bias_acc_ptr(const timestamp_t ts) {
  return imu_biases.at(ts).bias_acc.data();
}

double *CalibProblem::get_bias_gyr_ptr(const timestamp_t ts) {
  return imu_biases.at(ts).bias_gyr.data();
}

////////////////////////////////////////////////////////////////////////////////
// TIME-DELAY METHODS                                                         //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::add_time_delay() {
  if (time_delay_added) {
    return;
  }

  problem->AddParameterBlock(&time_delay, 1);
  problem->SetParameterLowerBound(&time_delay, 0, -0.1);
  problem->SetParameterUpperBound(&time_delay, 0, 0.1);
  // problem->SetParameterBlockConstant(&time_delay);

  time_delay_added = true;
}

double *CalibProblem::get_time_delay_ptr() { return &time_delay; }

////////////////////////////////////////////////////////////////////////////////
// CERES                                                                      //
////////////////////////////////////////////////////////////////////////////////

ceres::ResidualBlockId
CalibProblem::add_residual_block(const Factor::Ptr &factor) {
  const auto block = add_factor(*problem, factor);
  cost_functions[block.id] = block.cost;
  return block.id;
}

void CalibProblem::remove_residual_block(const ceres::ResidualBlockId id) {
  problem->RemoveResidualBlock(id);
  cost_functions.erase(id);
}

////////////////////////////////////////////////////////////////////////////////
// MISC METHODS                                                               //
////////////////////////////////////////////////////////////////////////////////

void CalibProblem::print_settings(FILE *fp) const {
  fprintf(fp, "settings:\n");
  fprintf(fp, "  data_path:   \"%s\"\n", data_path.c_str());
  fprintf(fp, "  config_path: \"%s\"\n", config_path.c_str());
  fprintf(fp, "\n");
}

void CalibProblem::print_calib_target_configs(FILE *fp) const {
  for (const auto &[target_id, target_config] : target_configs) {
    target_config->print(fp);
  }
}

void CalibProblem::print_target_geometries(FILE *fp,
                                           const bool max_digits) const {
  // Print target0 pose
  fprintf(fp, "target0:\n");
  fprintf(fp, "  pose: %s\n", vec2str(target_pose, true, max_digits).c_str());
  fprintf(fp, "\n");

  // Print target geometries
  for (const auto &[target_id, target] : target_geometries) {
    const auto extrinsic = vec2str(target->extrinsic, true, max_digits);
    fprintf(fp, "target%d:\n", target_id);
    fprintf(fp, "  extrinsic: %s\n", extrinsic.c_str());
    fprintf(fp, "\n");
  }
}

void CalibProblem::print_camera_geometries(FILE *fp,
                                           const bool max_digits) const {
  for (const auto &[camera_id, camera] : camera_geometries) {
    const auto model = camera->camera_model->type();
    const auto resolution = camera->resolution;
    const auto intrinsic = vec2str(camera->intrinsic, false, max_digits);
    const auto extrinsic = vec2str(camera->extrinsic, false, max_digits);

    fprintf(fp, "camera%d:\n", camera_id);
    fprintf(fp, "  model:     \"%s\"\n", model.c_str());
    fprintf(fp, "  resolution: [%d, %d]\n", resolution.x(), resolution.y());
    fprintf(fp, "  intrinsic:  [%s]\n", intrinsic.c_str());
    fprintf(fp, "  extrinsic:  [%s]\n", extrinsic.c_str());
    fprintf(fp, "\n");
  }
}

void CalibProblem::print_imu_geometries(FILE *fp, const bool max_digits) const {
  for (const auto &[imu_id, imu] : imu_geometries) {
    const auto extrinsic = vec2str(imu->extrinsic, false, max_digits);
    const auto imu_params = imu->imu_params;

    fprintf(fp, "imu%d:\n", imu_id);
    const double acc_nd = imu_params.acc_noise_density;
    const double gyr_nd = imu_params.gyr_noise_density;
    fprintf(fp, "  acc_noise_density:         %.4e\n", acc_nd);
    fprintf(fp, "  gyr_noise_density:         %.4e\n", gyr_nd);
    fprintf(fp, "  random_walk_acc:   %.4e\n", imu_params.bias_walk_acc);
    fprintf(fp, "  random_walk_gyr:   %.4e\n", imu_params.bias_walk_gyr);
    fprintf(fp, "  extrinsic:  [%s]\n", extrinsic.c_str());
    fprintf(fp, "\n");
  }
}

void CalibProblem::print_lidar_geometries(FILE *fp,
                                          const bool max_digits) const {
  for (const auto &[lidar_id, lidar] : lidar_geometries) {
    const auto extrinsic = vec2str(lidar->extrinsic, false, max_digits);
    fprintf(fp, "lidar%d:\n", lidar_id);
    fprintf(fp, "  extrinsic: [%s]\n", extrinsic.c_str());
    fprintf(fp, "  scale: %.6f\n", lidar->scale);
    fprintf(fp, "\n");
  }
}
void CalibProblem::print_time_delay(FILE *fp) const {
  fprintf(fp, "time_delay:\n");
  fprintf(fp, "  data: %f  # [s]\n", time_delay);
  fprintf(fp, "\n");
}

void CalibProblem::print_target_points(FILE *fp) const {
  for (const auto &[target_id, target_geometry] : target_geometries) {
    fprintf(fp, "# point_id, x, y, z\n");
    fprintf(fp, "target%d_points: [\n", target_id);
    for (const auto &[point_id, point] : target_geometry->points) {
      const auto &p = point;
      fprintf(fp, "  %d, %f, %f, %f\n", point_id, p.x(), p.y(), p.z());
    }
    fprintf(fp, "]\n");
    fprintf(fp, "\n");
  }
}

void CalibProblem::print_summary(FILE *fp, const bool max_digits) const {
  print_settings(fp);
  print_calib_target_configs(fp);
  print_camera_geometries(fp, max_digits);
  print_imu_geometries(fp, max_digits);
  print_lidar_geometries(fp, max_digits);
  print_time_delay(fp);
  print_target_geometries(fp, max_digits);
}

Status CalibProblem::save_results(const std::string &save_path) const {
  FILE *fp = fopen(save_path.c_str(), "w");
  if (fp == NULL) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", save_path.c_str());
  }

  print_settings(fp);
  print_calib_target_configs(fp);
  print_camera_geometries(fp, true);
  print_lidar_geometries(fp, true);

  fclose(fp);
  return {};
}

} // namespace cartesian
