#include "Kitti.hpp"

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <utility>

namespace cartesian {

static int file_lines(const char *fp) {
  FILE *f = fopen(fp, "r");
  int lines = 0;

  if (f == NULL) {
    return -1;
  }

  int ch;
  while ((ch = getc(f)) != EOF) {
    if (ch == '\n') {
      ++lines;
    }
  }
  fclose(f);

  return lines;
}

static void print_double_array(const char *prefix,
                               const double *arr,
                               const size_t n) {
  assert(prefix != NULL);
  assert(arr != NULL);
  assert(n != 0);

  printf("%s: ", prefix);
  for (size_t i = 0; i < n; i++) {
    printf("%.4f ", arr[i]);
  }
  printf("\n");
}

static StatusOr<int64_t> parse_dateline(const char *dt_str) {
  // Parse, the fields that are not parsed must be zero, and mktime() decides if
  // daylight saving time is in effect, else it may fail on garbage
  struct tm tm = {};
  tm.tm_isdst = -1;
  const char *fmt = "%d-%d-%d %d:%d:%d.%d";
  int Y = 0, M = 0, D = 0, h = 0, m = 0, s = 0, frac = 0;
  const int num_parsed = sscanf(dt_str, fmt, &Y, &M, &D, &h, &m, &s, &frac);
  if (num_parsed < 6) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to parse date [%s]!", dt_str);
  }
  tm.tm_year = Y - 1900; // Years since 1900
  tm.tm_mon = M - 1;     // 0-based months
  tm.tm_mday = D;
  tm.tm_hour = h;
  tm.tm_min = m;
  tm.tm_sec = s;

  // Convert to time_t (Unix timestamp)
  time_t timestamp = mktime(&tm);
  if (timestamp == -1) {
    return STATUS_ERROR(PARSE_ERROR, "Bad timestamp of [%s]!", dt_str);
  }

  // Convert to uint64_t: Combine seconds and fractional part
  return (int64_t) ((uint64_t) timestamp * 1000000000LL + frac);
}

static Status
parse_value(FILE *fp, const char *key, const char *value_type, void *value) {
  assert(fp != NULL);
  assert(key != NULL);
  assert(value_type != NULL);
  assert(value != NULL);

  // Parse line
  const size_t buf_len = 1024;
  char buf[1024] = {0};
  if (fgets(buf, buf_len, fp) == NULL) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to parse [%s]!", key);
  }

  // Split key-value
  char delim[2] = ":";
  char *key_str = strtok(buf, delim);
  char *value_str = strtok(NULL, "\n");

  // Check key matches
  if (key_str == NULL || value_str == NULL || strcmp(key_str, key) != 0) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to parse [%s]!", key);
  }

  // Typecase value
  if (strcmp(value_type, "string") == 0) {
    strcpy((char *) value, value_str);
  } else if (strcmp(value_type, "uint64_t") == 0) {
    *(uint64_t *) value = atol(value_str);
  } else if (strcmp(value_type, "int") == 0) {
    *(int *) value = atoi(value_str);
  } else if (strcmp(value_type, "float") == 0) {
    *(float *) value = atof(value_str);
  } else if (strcmp(value_type, "double") == 0) {
    *(double *) value = atof(value_str);
  } else {
    FATAL("Invalid value type [%s]!", value_type);
  }

  return {};
}

static Status
parse_double_array(FILE *fp, const char *key, double *array, int size) {
  assert(fp != NULL);
  assert(key != NULL);
  assert(array != NULL);

  // Parse line
  const size_t buf_len = 1024;
  char buf[1024] = {0};
  if (fgets(buf, buf_len, fp) == NULL) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to parse [%s]!", key);
  }

  // Split key-value
  char delim[2] = ":";
  char *key_str = strtok(buf, ":");
  char *value_str = strtok(NULL, delim);

  // Check key matches
  if (key_str == NULL || value_str == NULL || strcmp(key_str, key) != 0) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to parse [%s]!", key);
  }

  int i = 0;
  char *token = strtok(value_str, " ");
  while (token != NULL && i < size) {
    array[i++] = strtof(token, NULL);
    token = strtok(NULL, " ");
  }

  return {};
}

/** Parse the `num_rows` timestamps of `fp`, the file `path` */
static Status parse_timestamps(FILE *fp,
                               const int num_rows,
                               const char *path,
                               std::vector<int64_t> &timestamps) {
  for (int i = 0; i < num_rows; ++i) {
    char line[1024] = {0};
    if (fgets(line, sizeof(line), fp) == NULL) {
      return STATUS_ERROR(PARSE_ERROR, "Bad line %d in [%s]!", i, path);
    }
    ASSIGN_OR_RETURN(const int64_t ts, parse_dateline(line));
    timestamps.push_back(ts);
  }

  return {};
}

static StatusOr<std::vector<int64_t>> load_timestamps(const char *file_path) {
  const int num_rows = file_lines(file_path);
  if (num_rows == 0) {
    return std::vector<int64_t>();
  }

  FILE *fp = fopen(file_path, "r");
  if (fp == NULL) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", file_path);
  }

  std::vector<int64_t> timestamps;
  const Status status = parse_timestamps(fp, num_rows, file_path, timestamps);
  fclose(fp);
  RETURN_IF_ERROR(status);

  return timestamps;
}

/*******************************************************************************
 * SENSORS
 ******************************************************************************/

//////////////////
// KITTI CAMERA //
//////////////////

Status KittiCamera::load(const fs::path &data_dir) {
  const fs::path timestamps_path = data_dir / "timestamps.txt";
  ASSIGN_OR_RETURN(timestamps, load_timestamps(timestamps_path.c_str()));
  for (size_t i = 0; i < timestamps.size(); ++i) {
    char image_path[1024] = {0};
    const char *dir = data_dir.c_str();
    sprintf(image_path, "%s/%s/%010zu.png", dir, "data", i);
    image_paths.push_back(image_path);
  }

  return {};
}

////////////////
// KITTI OXTS //
////////////////

/** Parse the oxts entry `fp` of the measurement `i` */
static Status parse_oxts_entry(FILE *fp,
                               const char *entry_path,
                               const int i,
                               KittiOxts &oxts) {
  char format[1024] = {0};
  strcat(format, "%lf %lf %lf ");                     // GPS
  strcat(format, "%lf %lf %lf ");                     // Attitude
  strcat(format, "%lf %lf %lf %lf %lf ");             // Velocity
  strcat(format, "%lf %lf %lf %lf %lf %lf ");         // Acceleration
  strcat(format, "%lf %lf %lf %lf %lf %lf ");         // Angular Velocity
  strcat(format, "%lf %lf %29s %29s %29s %29s %29s"); // Satellite tracking

  char navstat_str[30] = {0}; // Navigation status
  char numsats_str[30] = {0}; // Number of satelllites tracked by GPS
  char posmode_str[30] = {0}; // Position mode
  char velmode_str[30] = {0}; // Velocity mode
  char orimode_str[30] = {0}; // Orientation mode
  int retval = fscanf(fp,
                      format,
                      // GPS
                      &oxts.lat[i],
                      &oxts.lon[i],
                      &oxts.alt[i],
                      // Attitude
                      &oxts.roll[i],
                      &oxts.pitch[i],
                      &oxts.yaw[i],
                      // Velocity
                      &oxts.vn[i],
                      &oxts.ve[i],
                      &oxts.vf[i],
                      &oxts.vl[i],
                      &oxts.vu[i],
                      // Acceleration
                      &oxts.ax[i],
                      &oxts.ay[i],
                      &oxts.az[i],
                      &oxts.af[i],
                      &oxts.al[i],
                      &oxts.au[i],
                      // Angular velocity
                      &oxts.wx[i],
                      &oxts.wy[i],
                      &oxts.wz[i],
                      &oxts.wf[i],
                      &oxts.wl[i],
                      &oxts.wu[i],
                      // Satellite tracking
                      &oxts.pos_accuracy[i],
                      &oxts.vel_accuracy[i],
                      navstat_str,
                      numsats_str,
                      posmode_str,
                      velmode_str,
                      orimode_str);
  if (retval != 30) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to parse [%s]!", entry_path);
  }

  // There's a bug in the KITTI OXTS data where in should be integer
  // but sometimes its float. Here we are parsing the satellite
  // tracking data as a string and converting it to integers.
  oxts.navstat[i] = strtol(navstat_str, NULL, 10);
  oxts.numsats[i] = strtol(numsats_str, NULL, 10);
  oxts.posmode[i] = strtol(posmode_str, NULL, 10);
  oxts.velmode[i] = strtol(velmode_str, NULL, 10);
  oxts.orimode[i] = strtol(orimode_str, NULL, 10);

  return {};
}

Status KittiOxts::load(const fs::path &data_dir) {
  // Parse timestamps
  const fs::path timestamps_path = data_dir / "timestamps.txt";
  ASSIGN_OR_RETURN(timestamps, load_timestamps(timestamps_path.c_str()));
  const size_t num_rows = timestamps.size();

  // Pre-allocate memory
  // -- GPS
  lat.resize(num_rows); // Latitude [deg]
  lon.resize(num_rows); // Longitude [deg]
  alt.resize(num_rows); // Altitude [m]
  // -- Attitude
  roll.resize(num_rows);  // Roll [rad]
  pitch.resize(num_rows); // Pitch [rad]
  yaw.resize(num_rows);   // Yaw [rad]
  // -- Velocity
  vn.resize(num_rows); // Velocity towards north [m/s]
  ve.resize(num_rows); // Velocity towards east [m/s]
  vf.resize(num_rows); // Forward velocity [m/s]
  vl.resize(num_rows); // Leftward velocity [m/s]
  vu.resize(num_rows); // Upward velocity [m/s]
  // -- Acceleration
  ax.resize(num_rows); // Acceleration in x [m/s^2]
  ay.resize(num_rows); // Acceleration in y [m/s^2]
  az.resize(num_rows); // Acceleration in z [m/s^2]
  af.resize(num_rows); // Forward acceleration [m/s^2]
  al.resize(num_rows); // Leftward acceleration [m/s^2]
  au.resize(num_rows); // Upward acceleration [m/s^2]
  // -- Angular velocity
  wx.resize(num_rows); // Angular rate around x [rad/s]
  wy.resize(num_rows); // Angular rate around y [rad/s]
  wz.resize(num_rows); // Angular rate around z [rad/s]
  wf.resize(num_rows); // Angular rate around foward axis [rad/s]
  wl.resize(num_rows); // Angular rate around left axis [rad/s]
  wu.resize(num_rows); // Angular rate around up axis [rad/s]
  // -- Satellite tracking data
  pos_accuracy.resize(num_rows); // Position accuracy [north / east in m]
  vel_accuracy.resize(num_rows); // Velocity accuracy [north / east in m/s]
  navstat.resize(num_rows);      // Navigation status
  numsats.resize(num_rows);      // Number of satelllites tracked by GPS
  posmode.resize(num_rows);      // Position mode
  velmode.resize(num_rows);      // Velocity mode
  orimode.resize(num_rows);      // Orientation mode

  // Parse oxts data
  for (size_t i = 0; i < num_rows; ++i) {
    char entry_path[1024] = {0};
    const char *dir = data_dir.c_str();
    sprintf(entry_path, "%s/%s/%010zu.txt", dir, "data", i);
    FILE *fp = fopen(entry_path, "r");
    if (fp == NULL) {
      return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", entry_path);
    }
    const Status status = parse_oxts_entry(fp, entry_path, i, *this);
    fclose(fp);
    RETURN_IF_ERROR(status);
  }

  return {};
}

///////////////////
// KittiVelodyne //
///////////////////

Status KittiVelodyne::load(const fs::path &data_dir) {
  // Setup timestamp paths
  const fs::path ts_path = data_dir / "timestamps.txt";
  const fs::path ts_start_path = data_dir / "timestamps_start.txt";
  const fs::path ts_end_path = data_dir / "timestamps_end.txt";

  // Load timestamps
  ASSIGN_OR_RETURN(timestamps, load_timestamps(ts_path.c_str()));
  ASSIGN_OR_RETURN(timestamps_start, load_timestamps(ts_start_path.c_str()));
  ASSIGN_OR_RETURN(timestamps_end, load_timestamps(ts_end_path.c_str()));

  // Check velodyne data directory exists
  const fs::path velodyne_data_dir = data_dir / "data";
  if (!fs::exists(velodyne_data_dir) || !fs::is_directory(velodyne_data_dir)) {
    const std::string dir = velodyne_data_dir.string();
    return STATUS_ERROR(NOT_FOUND, "No Velodyne data dir [%s]!", dir.c_str());
  }

  // Build pcd_paths from .bin files in data directory
  std::vector<fs::path> bin_files;
  for (const auto &entry : fs::directory_iterator(velodyne_data_dir)) {
    bin_files.push_back(entry.path());
  }

  // Sort numerically by stem (filename without extension)
  auto by_stem = [](const fs::path &a, const fs::path &b) {
    return a.stem().string() < b.stem().string();
  };
  std::sort(bin_files.begin(), bin_files.end(), by_stem);

  pcd_paths = std::move(bin_files);
  return {};
}

using KittiPoints = std::vector<std::array<float, 4>>;

/** Load the points of the binary pcd file `pcd_file` */
static StatusOr<KittiPoints> load_bin_points(FILE *pcd_file,
                                             const fs::path &pcd_path) {
  // Get the size of the file to know how many points
  fseek(pcd_file, 0, SEEK_END);
  const long int file_size = ftell(pcd_file);
  rewind(pcd_file);

  // Read points from the file
  const size_t num_points = file_size / (sizeof(float) * 4);
  std::vector<float> points(4 * num_points);
  const size_t point_size = sizeof(float) * 4;
  const size_t n = fread(points.data(), point_size, num_points, pcd_file);
  if (n != num_points) {
    const char *path = pcd_path.c_str();
    return STATUS_ERROR(IO_ERROR, "Failed to read the points of [%s]!", path);
  }

  // Form results
  KittiPoints result;
  for (size_t i = 0; i < num_points; ++i) {
    const auto x = points[i * 4 + 0];
    const auto y = points[i * 4 + 1];
    const auto z = points[i * 4 + 2];
    const auto intensity = points[i * 4 + 3];
    result.push_back({x, y, z, intensity});
  }

  return result;
}

/** Load the points of the text pcd file `pcd_file` */
static StatusOr<KittiPoints> load_txt_points(FILE *pcd_file,
                                             const fs::path &pcd_path) {
  KittiPoints result;
  const int num_rows = file_lines(pcd_path.c_str());
  for (int i = 0; i < num_rows; ++i) {
    float x, y, z, intensity = 0.0;
    const char *fmt = "%f %f %f %f"; // x y z intensity
    const int retval = fscanf(pcd_file, fmt, &x, &y, &z, &intensity);
    if (retval != 4) {
      const char *path = pcd_path.c_str();
      return STATUS_ERROR(PARSE_ERROR, "Bad line %d in [%s]!", i, path);
    }
    result.push_back({x, y, z, intensity});
  }

  return result;
}

StatusOr<KittiPoints> KittiVelodyne::load_points(const fs::path &pcd_path) {
  FILE *pcd_file = fopen(pcd_path.c_str(), "rb");
  if (pcd_file == NULL) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", pcd_path.c_str());
  }

  StatusOr<KittiPoints> result = KittiPoints{};
  if (pcd_path.extension() == ".bin") {
    result = load_bin_points(pcd_file, pcd_path);
  } else if (pcd_path.extension() == ".txt") {
    result = load_txt_points(pcd_file, pcd_path);
  }
  fclose(pcd_file);

  return result;
}

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

////////////////
// KittiCalib //
////////////////

/** Parse the camera calibrations of `fp`, a calib_cam_to_cam.txt file */
static Status parse_cam_to_cam(FILE *fp, KittiCalib &calib) {
  char calib_time[100] = {0};
  RETURN_IF_ERROR(parse_value(fp, "calib_time", "string", &calib_time));
  RETURN_IF_ERROR(parse_value(fp, "corner_dist", "double", &calib.corner_dist));
  calib.calib_time_cam_to_cam = std::string{calib_time};

  auto get = [&](const char *key, double *array, const int size) {
    return parse_double_array(fp, key, array, size);
  };
  RETURN_IF_ERROR(get("S_00", calib.S_00, 2));
  RETURN_IF_ERROR(get("K_00", calib.K_00, 9));
  RETURN_IF_ERROR(get("D_00", calib.D_00, 5));
  RETURN_IF_ERROR(get("R_00", calib.R_00, 9));
  RETURN_IF_ERROR(get("T_00", calib.T_00, 3));
  RETURN_IF_ERROR(get("S_rect_00", calib.S_rect_00, 2));
  RETURN_IF_ERROR(get("R_rect_00", calib.R_rect_00, 9));
  RETURN_IF_ERROR(get("P_rect_00", calib.P_rect_00, 12));

  RETURN_IF_ERROR(get("S_01", calib.S_01, 2));
  RETURN_IF_ERROR(get("K_01", calib.K_01, 9));
  RETURN_IF_ERROR(get("D_01", calib.D_01, 5));
  RETURN_IF_ERROR(get("R_01", calib.R_01, 9));
  RETURN_IF_ERROR(get("T_01", calib.T_01, 3));
  RETURN_IF_ERROR(get("S_rect_01", calib.S_rect_01, 2));
  RETURN_IF_ERROR(get("R_rect_01", calib.R_rect_01, 9));
  RETURN_IF_ERROR(get("P_rect_01", calib.P_rect_01, 12));

  RETURN_IF_ERROR(get("S_02", calib.S_02, 2));
  RETURN_IF_ERROR(get("K_02", calib.K_02, 9));
  RETURN_IF_ERROR(get("D_02", calib.D_02, 5));
  RETURN_IF_ERROR(get("R_02", calib.R_02, 9));
  RETURN_IF_ERROR(get("T_02", calib.T_02, 3));
  RETURN_IF_ERROR(get("S_rect_02", calib.S_rect_02, 2));
  RETURN_IF_ERROR(get("R_rect_02", calib.R_rect_02, 9));
  RETURN_IF_ERROR(get("P_rect_02", calib.P_rect_02, 12));

  RETURN_IF_ERROR(get("S_03", calib.S_03, 2));
  RETURN_IF_ERROR(get("K_03", calib.K_03, 9));
  RETURN_IF_ERROR(get("D_03", calib.D_03, 5));
  RETURN_IF_ERROR(get("R_03", calib.R_03, 9));
  RETURN_IF_ERROR(get("T_03", calib.T_03, 3));
  RETURN_IF_ERROR(get("S_rect_03", calib.S_rect_03, 2));
  RETURN_IF_ERROR(get("R_rect_03", calib.R_rect_03, 9));
  RETURN_IF_ERROR(get("P_rect_03", calib.P_rect_03, 12));

  return {};
}

/** Parse the IMU to Velodyne extrinsics of `fp`, calib_imu_to_velo.txt */
static Status parse_imu_to_velo(FILE *fp, KittiCalib &calib) {
  char calib_time[100] = {0};
  RETURN_IF_ERROR(parse_value(fp, "calib_time", "string", &calib_time));
  RETURN_IF_ERROR(parse_double_array(fp, "R", calib.R_velo_imu, 9));
  RETURN_IF_ERROR(parse_double_array(fp, "T", calib.T_velo_imu, 3));
  calib.calib_time_imu_to_velo = std::string{calib_time};

  return {};
}

/** Parse the Velodyne to camera extrinsics of `fp`, calib_velo_to_cam.txt */
static Status parse_velo_to_cam(FILE *fp, KittiCalib &calib) {
  char calib_time[100] = {0};
  RETURN_IF_ERROR(parse_value(fp, "calib_time", "string", &calib_time));
  RETURN_IF_ERROR(parse_double_array(fp, "R", calib.R_cam_velo, 9));
  RETURN_IF_ERROR(parse_double_array(fp, "T", calib.T_cam_velo, 3));
  RETURN_IF_ERROR(parse_double_array(fp, "delta_f", calib.delta_f, 2));
  RETURN_IF_ERROR(parse_double_array(fp, "delta_c", calib.delta_c, 2));
  calib.calib_time_velo_to_cam = std::string{calib_time};

  return {};
}

/** Parse the calibration file `path` with `parser` */
static Status parse_calib_file(const fs::path &path,
                               Status (*parser)(FILE *, KittiCalib &),
                               KittiCalib &calib) {
  FILE *fp = fopen(path.c_str(), "r");
  if (fp == NULL) {
    return STATUS_ERROR(IO_ERROR, "Failed to load [%s]!", path.c_str());
  }
  const Status status = parser(fp, calib);
  fclose(fp);

  return status;
}

Status KittiCalib::load(const fs::path &data_dir) {
  const auto cam_to_cam = data_dir / "calib_cam_to_cam.txt";
  const auto imu_to_velo = data_dir / "calib_imu_to_velo.txt";
  const auto velo_to_cam = data_dir / "calib_velo_to_cam.txt";
  RETURN_IF_ERROR(parse_calib_file(cam_to_cam, parse_cam_to_cam, *this));
  RETURN_IF_ERROR(parse_calib_file(imu_to_velo, parse_imu_to_velo, *this));
  RETURN_IF_ERROR(parse_calib_file(velo_to_cam, parse_velo_to_cam, *this));

  return {};
}

void KittiCalib::print() {
  printf("calib_time_cam_to_cam: %s\n", calib_time_cam_to_cam.c_str());
  printf("calib_time_imu_to_velo: %s\n", calib_time_imu_to_velo.c_str());
  printf("calib_time_velo_to_cam: %s\n", calib_time_velo_to_cam.c_str());
  printf("corner_dist: %f\n", corner_dist);
  print_double_array("S_00", S_00, 2);
  print_double_array("K_00", K_00, 9);
  print_double_array("D_00", D_00, 5);
  print_double_array("R_00", R_00, 9);
  print_double_array("T_00", T_00, 3);
  print_double_array("S_rect_00", S_rect_00, 2);
  print_double_array("R_rect_00", R_rect_00, 9);
  print_double_array("P_rect_00", P_rect_00, 12);
  printf("\n");

  print_double_array("S_01", S_01, 2);
  print_double_array("K_01", K_01, 9);
  print_double_array("D_01", D_01, 5);
  print_double_array("R_01", R_01, 9);
  print_double_array("T_01", T_01, 3);
  print_double_array("S_rect_01", S_rect_01, 2);
  print_double_array("R_rect_01", R_rect_01, 9);
  print_double_array("P_rect_01", P_rect_01, 12);
  printf("\n");

  print_double_array("S_02", S_02, 2);
  print_double_array("K_02", K_02, 9);
  print_double_array("D_02", D_02, 5);
  print_double_array("R_02", R_02, 9);
  print_double_array("T_02", T_02, 3);
  print_double_array("S_rect_02", S_rect_02, 2);
  print_double_array("R_rect_02", R_rect_02, 9);
  print_double_array("P_rect_02", P_rect_02, 12);
  printf("\n");

  print_double_array("S_03", S_03, 2);
  print_double_array("K_03", K_03, 9);
  print_double_array("D_03", D_03, 5);
  print_double_array("R_03", R_03, 9);
  print_double_array("T_03", T_03, 3);
  print_double_array("S_rect_03", S_rect_03, 2);
  print_double_array("R_rect_03", R_rect_03, 9);
  print_double_array("P_rect_03", P_rect_03, 12);
  printf("\n");

  print_double_array("R_velo_imu", R_velo_imu, 9);
  print_double_array("T_velo_imu", T_velo_imu, 3);
  printf("\n");

  print_double_array("R_cam_velo", R_cam_velo, 9);
  print_double_array("T_cam_velo", T_cam_velo, 3);
  print_double_array("delta_f", delta_f, 2);
  print_double_array("delta_c", delta_c, 2);
  printf("\n");
}

/*******************************************************************************
 * SEQUENCES
 ******************************************************************************/

///////////////
// Kitti Raw //
///////////////

Status KittiRaw::load(const fs::path &data_dir, const std::string &seq_name) {
  this->seq_name = seq_name;

  // Setup paths
  const auto image_00_path = data_dir / seq_name / "image_00";
  const auto image_01_path = data_dir / seq_name / "image_01";
  const auto image_02_path = data_dir / seq_name / "image_02";
  const auto image_03_path = data_dir / seq_name / "image_03";
  const auto velodyne_path = data_dir / seq_name / "velodyne_points";
  const auto oxts_path = data_dir / seq_name / "oxts";

  // Load data
  image_00 = std::make_shared<KittiCamera>();
  image_01 = std::make_shared<KittiCamera>();
  image_02 = std::make_shared<KittiCamera>();
  image_03 = std::make_shared<KittiCamera>();
  oxts = std::make_shared<KittiOxts>();
  velodyne = std::make_shared<KittiVelodyne>();
  calib = std::make_shared<KittiCalib>();
  RETURN_IF_ERROR(image_00->load(image_00_path));
  RETURN_IF_ERROR(image_01->load(image_01_path));
  RETURN_IF_ERROR(image_02->load(image_02_path));
  RETURN_IF_ERROR(image_03->load(image_03_path));
  RETURN_IF_ERROR(oxts->load(oxts_path));
  RETURN_IF_ERROR(velodyne->load(velodyne_path));
  RETURN_IF_ERROR(calib->load(data_dir));

  return {};
}

} // namespace cartesian
