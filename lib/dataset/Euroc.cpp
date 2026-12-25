#include "Euroc.hpp"

#include <algorithm>
#include <iterator>

#include <opencv2/imgcodecs.hpp>

#include "../core/Filesystem.hpp"
#include "../core/Macros.hpp"
#include "../core/YamlConfig.hpp"

namespace cartesian {

///////////////////////////////////////////////////////////////////////////////
// EurocImu                                                                  //
///////////////////////////////////////////////////////////////////////////////

/** Parse the IMU measurements of `fp`, a data.csv file of `num_rows` rows */
static Status parse_imu_data(FILE *fp,
                             const int num_rows,
                             const fs::path &data_path,
                             EurocImu &imu) {
  for (int i = 0; i < num_rows; i++) {
    // Skip first line
    if (i == 0) {
      RETURN_IF_ERROR(skip_line(fp));
      continue;
    }

    // Parse line
    timestamp_t ts = 0;
    double w[3] = {0.0};
    double a[3] = {0.0};
    const char *fmt = "%" SCNu64 ",%lf,%lf,%lf,%lf,%lf,%lf";
    int retval = fscanf(fp, fmt, &ts, &w[0], &w[1], &w[2], &a[0], &a[1], &a[2]);
    if (retval != 7) {
      const char *path = data_path.c_str();
      return STATUS_ERROR("Failed to parse line %d in [%s]!", i, path);
    }

    imu.timestamps.push_back(ts);
    imu.w_B.emplace_back(w[0], w[1], w[2]);
    imu.a_B.emplace_back(a[0], a[1], a[2]);
  }

  return {};
}

Status EurocImu::load(const fs::path &data_dir) {
  this->data_dir = data_dir;
  const fs::path &data_path = data_dir / "data.csv";
  const fs::path &sensor_path = data_dir / "sensor.yaml";

  // Load data
  int num_rows = 0;
  FILE *fp = file_open(data_path, "r", &num_rows);
  if (fp == nullptr) {
    return STATUS_ERROR("Failed to open [%s]!", data_path.c_str());
  }
  const Status status = parse_imu_data(fp, num_rows, data_path, *this);
  fclose(fp);
  RETURN_IF_ERROR(status);

  // Load calibration data
  ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(sensor_path));
  RETURN_IF_ERROR(parse(config, "sensor_type", sensor_type));
  RETURN_IF_ERROR(parse(config, "comment", comment));
  RETURN_IF_ERROR(parse(config, "T_BS", T_BS));
  RETURN_IF_ERROR(parse(config, "rate_hz", rate_hz));
  RETURN_IF_ERROR(parse(config, "gyroscope_noise_density", gyro_noise_density));
  RETURN_IF_ERROR(parse(config, "gyroscope_random_walk", gyro_random_walk));
  const auto acc_noise_key = "accelerometer_noise_density";
  RETURN_IF_ERROR(parse(config, acc_noise_key, accel_noise_density));
  RETURN_IF_ERROR(
      parse(config, "accelerometer_random_walk", accel_random_walk));

  return {};
}

void EurocImu::print() const {
  printf("sensor_type: %s\n", sensor_type.c_str());
  printf("comment: %s\n", comment.c_str());
  print_matrix("T_BS", T_BS);
  printf("rate_hz: %f\n", rate_hz);
  printf("gyroscope_noise_density: %e\n", gyro_noise_density);
  printf("gyroscope_random_walk: %e\n", gyro_random_walk);
  printf("accelerometer_noise_density: %e\n", accel_noise_density);
  printf("accelerometer_random_walk: %e\n", accel_random_walk);
}

///////////////////////////////////////////////////////////////////////////////
// EurocCamera                                                               //
///////////////////////////////////////////////////////////////////////////////

/** Parse the images of `fp`, a data.csv file of `num_rows` rows */
static Status parse_camera_data(FILE *fp,
                                const int num_rows,
                                const fs::path &data_path,
                                EurocCamera &camera) {
  for (int i = 0; i < num_rows; i++) {
    // Skip first line
    if (i == 0) {
      RETURN_IF_ERROR(skip_line(fp));
      continue;
    }

    // Parse line
    timestamp_t ts = 0;
    char filename[50] = {0};
    int retval = fscanf(fp, "%" SCNu64 ",%49s", &ts, filename);
    if (retval != 2) {
      const char *path = data_path.c_str();
      return STATUS_ERROR("Failed to parse line %d in [%s]!", i, path);
    }

    // Check if file exists
    const std::string image_file{filename};
    const fs::path image_path = camera.data_dir / "data" / image_file;
    if (fs::exists(image_path) == false) {
      const char *path = image_path.c_str();
      return STATUS_ERROR("File [%s] does not exist!", path);
    }

    // Add data
    camera.timestamps.emplace_back(ts);
    camera.image_paths.emplace_back(image_path);
  }

  return {};
}

Status EurocCamera::load(const fs::path &data_dir, const bool is_calib_data) {
  this->data_dir = data_dir;
  const fs::path &data_path = data_dir / "data.csv";
  const fs::path &sensor_path = data_dir / "sensor.yaml";

  // Load data
  int num_rows = 0;
  FILE *fp = file_open(data_path, "r", &num_rows);
  if (fp == nullptr) {
    return STATUS_ERROR("Failed to open [%s]!", data_path.c_str());
  }
  const Status status = parse_camera_data(fp, num_rows, data_path, *this);
  fclose(fp);
  RETURN_IF_ERROR(status);

  // Load calibration data, the one of a calibration sequence may not have the
  // camera model
  ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(sensor_path));
  const bool opt = is_calib_data;
  auto &dist_coeffs = distortion_coefficients;
  RETURN_IF_ERROR(parse(config, "sensor_type", sensor_type));
  RETURN_IF_ERROR(parse(config, "comment", comment));
  RETURN_IF_ERROR(parse(config, "T_BS", T_BS));
  RETURN_IF_ERROR(parse(config, "rate_hz", rate_hz));
  RETURN_IF_ERROR(parse(config, "resolution", resolution));
  RETURN_IF_ERROR(parse(config, "camera_model", camera_model, opt));
  RETURN_IF_ERROR(parse(config, "intrinsics", intrinsics, opt));
  RETURN_IF_ERROR(parse(config, "distortion_model", distortion_model, opt));
  RETURN_IF_ERROR(parse(config, "distortion_coefficients", dist_coeffs, opt));

  return {};
}

void EurocCamera::print() const {
  printf("sensor_type: %s\n", sensor_type.c_str());
  printf("comment: %s\n", comment.c_str());
  print_matrix("T_BS:\n", T_BS);
  printf("rate_hz: %f", rate_hz);
  printf("resolution: [%d, %d]\n", resolution.x(), resolution.y());
  printf("camera_model: %s\n", camera_model.c_str());
  printf("intrinsics: %s\n", vec2str(intrinsics).c_str());
  printf("distortion_model: %s\n", distortion_model.c_str());
  const std::string dist_coeffs = vec2str(distortion_coefficients);
  printf("distortion_coefficients: %s\n", dist_coeffs.c_str());
}

///////////////////////////////////////////////////////////////////////////////
// EurocGroundTruth                                                          //
///////////////////////////////////////////////////////////////////////////////

/**
 * Parse the ground truth of `fp`, a data.csv file of `num_rows` rows. A line is
 * the timestamp followed by 16 values: position (3), quaternion w, x, y, z (4),
 * velocity (3), gyro bias (3) and accel bias (3)
 */
static Status parse_ground_truth(FILE *fp,
                                 const int num_rows,
                                 const std::string &data_path,
                                 EurocGroundTruth &gt) {
  for (int i = 0; i < num_rows; i++) {
    // Skip first line
    if (i == 0) {
      RETURN_IF_ERROR(skip_line(fp));
      continue;
    }

    // Parse line
    timestamp_t ts = 0;
    double x[16] = {0.0};
    int retval = fscanf(fp, "%" SCNu64, &ts);
    for (int j = 0; j < 16 && retval == j + 1; j++) {
      retval += fscanf(fp, ",%lf", &x[j]);
    }
    if (retval != 17) {
      const char *path = data_path.c_str();
      return STATUS_ERROR("Failed to parse line %d in [%s]!", i, path);
    }

    gt.timestamps.push_back(ts);
    gt.p_RS_R.emplace_back(x[0], x[1], x[2]);
    gt.q_RS.emplace_back(x[3], x[4], x[5], x[6]);
    gt.v_RS_R.emplace_back(x[7], x[8], x[9]);
    gt.b_w_RS_S.emplace_back(x[10], x[11], x[12]);
    gt.b_a_RS_S.emplace_back(x[13], x[14], x[15]);
  }

  return {};
}

Status EurocGroundTruth::load(const fs::path &data_dir) {
  this->data_dir = data_dir;
  const std::string data_path = data_dir / "data.csv";
  int num_rows = 0;
  FILE *fp = file_open(data_path, "r", &num_rows);
  if (fp == nullptr) {
    return STATUS_ERROR("Failed to open [%s]!", data_path.c_str());
  }
  const Status status = parse_ground_truth(fp, num_rows, data_path, *this);
  fclose(fp);

  return status;
}

///////////////////////////////////////////////////////////////////////////////
// EurocData                                                                 //
///////////////////////////////////////////////////////////////////////////////

Status EurocData::load(const fs::path &data_path) {
  this->data_path = data_path;

  // Load IMU data
  RETURN_IF_ERROR(imu_data.load(data_path / "mav0" / "imu0"));
  for (size_t i = 0; i < imu_data.timestamps.size(); i++) {
    const timestamp_t ts = imu_data.timestamps[i];
    const Vec3 acc = imu_data.a_B[i];
    const Vec3 gyr = imu_data.w_B[i];
    timeline.add(ts, acc, gyr);
  }

  // Load camera data
  // -- Load cam0 data
  const auto cam0_path = data_path / "mav0" / "cam0";
  RETURN_IF_ERROR(cam0_data.load(cam0_path));
  for (size_t i = 0; i < cam0_data.timestamps.size(); i++) {
    const timestamp_t ts = cam0_data.timestamps[i];
    const auto image_path = cam0_data.image_paths[i];
    timeline.add(ts, 0, image_path);
  }
  // -- Load cam1 data
  const auto cam1_path = data_path / "mav0" / "cam1";
  RETURN_IF_ERROR(cam1_data.load(cam1_path));
  for (size_t i = 0; i < cam1_data.timestamps.size(); i++) {
    const timestamp_t ts = cam1_data.timestamps[i];
    const auto image_path = cam1_data.image_paths[i];
    timeline.add(ts, 1, image_path);
  }
  // -- Set camera image size
  if (cam0_data.image_paths.empty() || imu_data.timestamps.empty()) {
    return STATUS_ERROR("No images or IMU data in [%s]!", data_path.c_str());
  }
  cv::Mat image = cv::imread(cam0_data.image_paths[0]);
  image_size = cv::Size(image.size());

  // Load ground truth
  const auto gt_path = data_path / "mav0" / "state_groundtruth_estimate0";
  RETURN_IF_ERROR(ground_truth.load(gt_path));

  // Process timestamps
  ts_start = min_timestamp();
  ts_end = max_timestamp();
  ts_now = ts_start;

  // Get timestamps and calculate relative time
  auto it = timeline.timestamps.begin();
  auto it_end = timeline.timestamps.end();
  while (it != it_end) {
    const timestamp_t ts = *it;
    time[ts] = ((double) ts - ts_start) * 1e-9;

    // Advance to next non-duplicate entry.
    do {
      ++it;
    } while (ts == *it);
  }

  return {};
}

void EurocData::reset() {
  ts_start = min_timestamp();
  ts_end = max_timestamp();
  ts_now = ts_start;
  time_index = 0;
  imu_index = 0;
  frame_index = 0;
}

timestamp_t EurocData::min_timestamp() const {
  const timestamp_t cam0_ts0 = cam0_data.timestamps.front();
  const timestamp_t imu_ts0 = imu_data.timestamps.front();

  timestamps_t first_ts{cam0_ts0, imu_ts0};
  auto ts0 = std::min_element(first_ts.begin(), first_ts.end());
  const size_t first_ts_index = std::distance(first_ts.begin(), ts0);

  return first_ts[first_ts_index];
}

timestamp_t EurocData::max_timestamp() const {
  const timestamp_t cam0_last_ts = cam0_data.timestamps.back();
  const timestamp_t imu_last_ts = imu_data.timestamps.back();

  timestamps_t last_ts{cam0_last_ts, imu_last_ts};
  auto last_result = std::max_element(last_ts.begin(), last_ts.end());
  const timestamp_t last_ts_index = std::distance(last_ts.begin(), last_result);
  const timestamp_t max_ts = last_ts[last_ts_index];

  return max_ts;
}

Status EurocTarget::load(const fs::path &target_file) {
  file_path = target_file;
  ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(target_file));
  RETURN_IF_ERROR(parse(config, "target_type", type));
  RETURN_IF_ERROR(parse(config, "tagRows", tag_rows));
  RETURN_IF_ERROR(parse(config, "tagCols", tag_cols));
  RETURN_IF_ERROR(parse(config, "tagSize", tag_size));
  RETURN_IF_ERROR(parse(config, "tagSpacing", tag_spacing));

  return {};
}

void EurocTarget::print() const {
  printf("target_type: %s\n", type.c_str());
  printf("tag_rows: %d\n", tag_rows);
  printf("tag_cols: %d\n", tag_cols);
  printf("tag_size: %f\n", tag_size);
  printf("tag_spacing: %f\n", tag_spacing);
}

///////////////////////////////////////////////////////////////////////////////
// EurocCalib                                                                //
///////////////////////////////////////////////////////////////////////////////

Status EurocCalib::load(const fs::path &data_path) {
  this->data_path = data_path;

  // Load IMU data
  const fs::path imu_data_dir = data_path / "mav0" / "imu0";
  RETURN_IF_ERROR(imu_data.load(imu_data_dir));

  // Load cam0 data
  const fs::path cam0_dir = data_path / "mav0" / "cam0";
  RETURN_IF_ERROR(cam0_data.load(cam0_dir, true));

  // Load cam1 data
  const fs::path cam1_dir = data_path / "mav0" / "cam1";
  RETURN_IF_ERROR(cam1_data.load(cam1_dir, true));

  // Check if cam0 has same amount of images as cam1
  const size_t cam0_num_images = cam0_data.image_paths.size();
  const size_t cam1_num_images = cam1_data.image_paths.size();
  if (cam0_num_images != cam1_num_images) {
    if (cam0_num_images > cam1_num_images) {
      cam0_data.timestamps.pop_back();
      cam0_data.image_paths.pop_back();
    } else if (cam0_num_images < cam1_num_images) {
      cam1_data.timestamps.pop_back();
      cam1_data.image_paths.pop_back();
    }
  }

  // Get image size
  if (cam0_data.image_paths.empty()) {
    return STATUS_ERROR("No images in [%s]!", cam0_dir.c_str());
  }
  const cv::Mat image = cv::imread(cam0_data.image_paths[0]);
  image_size = cv::Size(image.size());

  // Load calibration target data
  const fs::path target_path = data_path / "april_6x6.yaml";
  RETURN_IF_ERROR(calib_target.load(target_path));

  return {};
}

Timeline EurocCalib::timeline() {
  // Create timeline
  Timeline timeline;

  // -- Add cam0 events
  for (size_t i = 0; i < cam0_data.timestamps.size(); i++) {
    const auto ts = cam0_data.timestamps[i];
    const auto img_path = cam0_data.image_paths[i];
    timeline.add(ts, 0, img_path);
  }
  // -- Add cam1 events
  for (size_t i = 0; i < cam1_data.timestamps.size(); i++) {
    const auto ts = cam1_data.timestamps[i];
    const auto img_path = cam1_data.image_paths[i];
    timeline.add(ts, 1, img_path);
  }
  // -- Add imu events
  for (size_t i = 0; i < imu_data.timestamps.size(); i++) {
    const timestamp_t ts = imu_data.timestamps[i];
    const auto acc = imu_data.a_B[i];
    const auto gyr = imu_data.w_B[i];
    timeline.add(ts, acc, gyr);
  }

  return timeline;
}

} // namespace cartesian
