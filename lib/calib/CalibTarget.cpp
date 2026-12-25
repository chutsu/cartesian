#include "CalibTarget.hpp"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "../core/Macros.hpp"

namespace cartesian {

/*******************************************************************************
 * CALIBRATION TARGET
 ******************************************************************************/

CalibTarget::CalibTarget(const std::string &target_type,
                         const timestamp_t &ts,
                         const int camera_id,
                         const int target_id,
                         const std::map<int, Vec3> &points)
    : target_type{target_type}, ts{ts}, camera_id{camera_id},
      target_id{target_id}, points{points} {}

bool CalibTarget::detected() const { return keypoints.size() > 0; }

int CalibTarget::get_num_detected() const { return keypoints.size(); }

void CalibTarget::get_measurements(std::vector<int> &point_ids,
                                   Vec2s &kps,
                                   Vec3s &object_points) const {
  for (const auto &[id, kp] : keypoints) {
    point_ids.push_back(id);
    kps.push_back(kp);
    object_points.push_back(points.at(id));
  }
}

bool CalibTarget::has(const int id) const { return keypoints.count(id) > 0; }

void CalibTarget::add(const int id, const Vec2 &kp) {
  if (points.count(id) == 0) {
    FATAL("Corner id [%d] is not on target [%d]!", id, target_id);
  }
  keypoints[id] = kp;
}

void CalibTarget::remove(const int id) { keypoints.erase(id); }

int CalibTarget::save_corners(const fs::path &save_path,
                              const std::vector<std::string> &config) const {
  // Check save dir
  const auto dir_path = save_path.parent_path();
  if (!fs::exists(dir_path) && !fs::create_directories(dir_path)) {
    LOG_ERROR("Could not create dir [%s]!", dir_path.c_str());
    return -1;
  }

  // Open file for saving
  std::ofstream file{save_path};
  if (file.is_open() == false) {
    LOG_ERROR("Failed to open [%s] for saving!", save_path.c_str());
    return -1;
  }
  file.precision(17);

  // Output header
  file << "timestamp " << ts << "\n";
  file << "camera_id " << camera_id << "\n";
  file << "target_type " << target_type << "\n";
  file << "target_id " << target_id << "\n";
  for (const auto &line : config) {
    file << line << "\n";
  }
  file << "corners_detected " << keypoints.size() << "\n";
  file << "\n";
  file << "# point_id kp_x kp_y pt_x pt_y pt_z\n";
  for (const auto &[id, kp] : keypoints) {
    const Vec3 &pt = points.at(id);
    file << id << " " << kp.x() << " " << kp.y() << " ";
    file << pt.x() << " " << pt.y() << " " << pt.z() << "\n";
  }

  return 0;
}

Status CalibTarget::load(const fs::path &data_path,
                         timestamp_t &ts,
                         int &camera_id,
                         std::string &target_type,
                         int &target_id,
                         std::map<std::string, std::string> &config,
                         std::map<int, Vec2> &corners) {
  std::ifstream file{data_path};
  if (file.is_open() == false) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", data_path.c_str());
  }

  // Parse "key value" lines until the blank line, then the corner lines
  std::string line;
  bool header = true;
  while (std::getline(file, line)) {
    if (line.empty()) {
      header = false;
      continue;
    }
    if (line[0] == '#') {
      continue;
    }

    std::istringstream ss{line};
    if (header) {
      std::string key;
      std::string value;
      ss >> key >> value;
      config[key] = value;

    } else {
      int id = 0;
      double kp_x = 0.0;
      double kp_y = 0.0;
      if (!(ss >> id >> kp_x >> kp_y)) {
        const char *path = data_path.c_str();
        const char *l = line.c_str();
        return STATUS_ERROR(PARSE_ERROR, "Bad line [%s] in [%s]!", l, path);
      }
      corners[id] = Vec2{kp_x, kp_y};
    }
  }

  // Pop the generic fields, what remains is the target configuration
  std::string ts_str;
  int num_corners = 0;
  const char *path = data_path.c_str();
  auto error = [&](const Status &status) {
    const char *e = status.error.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Bad header in [%s]: %s", path, e);
  };
  for (const Status &status :
       {get_field(config, "timestamp", ts_str),
        get_field(config, "camera_id", camera_id),
        get_field(config, "target_type", target_type),
        get_field(config, "target_id", target_id),
        get_field(config, "corners_detected", num_corners)}) {
    if (status.ok() == false) {
      return error(status);
    }
  }
  for (const auto key : {"timestamp",
                         "camera_id",
                         "target_type",
                         "target_id",
                         "corners_detected"}) {
    config.erase(key);
  }
  if (std::all_of(ts_str.begin(), ts_str.end(), ::isdigit) == false) {
    const char *t = ts_str.c_str();
    return STATUS_ERROR(PARSE_ERROR, "Bad timestamp [%s] in [%s]!", t, path);
  }
  ts = std::stoll(ts_str);
  if (static_cast<size_t>(num_corners) != corners.size()) {
    const size_t m = corners.size();
    const int n = num_corners;
    return STATUS_ERROR(PARSE_ERROR, "[%s]: %zu corners, not %d!", path, m, n);
  }

  return {};
}

Status CalibTarget::get_field(const std::map<std::string, std::string> &config,
                              const std::string &key,
                              std::string &value) {
  if (config.count(key) == 0) {
    return STATUS_ERROR(NOT_FOUND, "Missing [%s]!", key.c_str());
  }
  value = config.at(key);
  return {};
}

Status CalibTarget::get_field(const std::map<std::string, std::string> &config,
                              const std::string &key,
                              int &value) {
  std::string str;
  RETURN_IF_ERROR(get_field(config, key, str));
  char *end = nullptr;
  const long x = strtol(str.c_str(), &end, 10);
  if (str.empty() || *end != '\0') {
    const char *k = key.c_str();
    const char *v = str.c_str();
    return STATUS_ERROR(PARSE_ERROR, "[%s] is not an integer [%s]!", k, v);
  }
  value = static_cast<int>(x);
  return {};
}

Status CalibTarget::get_field(const std::map<std::string, std::string> &config,
                              const std::string &key,
                              double &value) {
  std::string str;
  RETURN_IF_ERROR(get_field(config, key, str));
  char *end = nullptr;
  const double x = strtod(str.c_str(), &end);
  if (str.empty() || *end != '\0') {
    const char *k = key.c_str();
    const char *v = str.c_str();
    return STATUS_ERROR(PARSE_ERROR, "[%s] is not a number [%s]!", k, v);
  }
  value = x;
  return {};
}

} // namespace cartesian
