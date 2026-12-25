#include "Data.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>

#include "Filesystem.hpp"
#include "LinearAlgebra.hpp"
#include "Macros.hpp"
#include "Transform.hpp"

namespace cartesian {

/*******************************************************************************
 * BINARY PARSING
 ******************************************************************************/

int8_t int8(const uint8_t *data, const size_t offset) {
  return (int8_t) (data[offset]);
}

uint8_t uint8(const uint8_t *data, const size_t offset) {
  return (uint8_t) (data[offset]);
}

int16_t int16(const uint8_t *data, const size_t offset) {
  return (int16_t) ((data[offset + 1] << 8) | (data[offset]));
}

uint16_t uint16(const uint8_t *data, const size_t offset) {
  return (uint16_t) ((data[offset + 1] << 8) | (data[offset]));
}

int32_t int32(const uint8_t *data, const size_t offset) {
  return (int32_t) ((data[offset + 3] << 24) | (data[offset + 2] << 16) |
                    (data[offset + 1] << 8) | (data[offset]));
}

uint32_t uint32(const uint8_t *data, const size_t offset) {
  return (uint32_t) ((data[offset + 3] << 24) | (data[offset + 2] << 16) |
                     (data[offset + 1] << 8) | (data[offset]));
}

/*******************************************************************************
 * STRINGS
 ******************************************************************************/

char *malloc_string(const char *s) {
  char *retval = (char *) malloc(sizeof(char) * strlen(s) + 1);
  strcpy(retval, s);
  return retval;
}

std::string replace(const std::string &in,
                    const std::string &from,
                    const std::string &to) {
  return std::regex_replace(in, std::regex(from), to);
}

/*******************************************************************************
 * CSV FILES
 ******************************************************************************/

int csv_rows(const char *fp) {
  // Load file
  FILE *infile = fopen(fp, "r");
  if (infile == NULL) {
    return -1;
  }

  // Loop through lines
  int nb_rows = 0;
  char line[1024] = {0};
  size_t len_max = 1024;
  while (fgets(line, len_max, infile) != NULL) {
    if (line[0] != '#') {
      nb_rows++;
    }
  }

  // Cleanup
  fclose(infile);

  return nb_rows;
}

int csv_cols(const char *fp) {
  // Load file
  FILE *infile = fopen(fp, "r");
  if (infile == NULL) {
    return -1;
  }

  // Get line that isn't the header
  char line[1024] = {0};
  size_t len_max = 1024;
  while (fgets(line, len_max, infile) != NULL) {
    if (line[0] != '#') {
      break;
    }
  }

  // Parse line to obtain number of elements
  int nb_elements = 1;
  int found_separator = 0;
  for (size_t i = 0; i < len_max; i++) {
    if (line[i] == ',') {
      found_separator = 1;
      nb_elements++;
    }
  }

  // Cleanup
  fclose(infile);

  return (found_separator) ? nb_elements : -1;
}

char **csv_fields(const char *fp, int *nb_fields) {
  // Load file
  FILE *infile = fopen(fp, "r");
  if (infile == NULL) {
    return NULL;
  }

  // Get last header line
  char field_line[1024] = {0};
  char line[1024] = {0};
  size_t len_max = 1024;
  while (fgets(line, len_max, infile) != NULL) {
    if (line[0] != '#') {
      break;
    } else {
      strcpy(field_line, line);
    }
  }

  // Parse fields
  *nb_fields = csv_cols(fp);
  char **fields = (char **) malloc(sizeof(char *) * *nb_fields);
  int field_idx = 0;
  char field_name[100] = {0};

  for (size_t i = 0; i < strlen(field_line); i++) {
    char c = field_line[i];

    // Ignore # and ' '
    if (c == '#' || c == ' ') {
      continue;
    }

    if (c == ',' || c == '\n') {
      // Add field name to fields
      fields[field_idx] = malloc_string(field_name);
      memset(field_name, '\0', sizeof(char) * 100);
      field_idx++;
    } else {
      // Append field name
      field_name[strlen(field_name)] = c;
    }
  }

  // Cleanup
  fclose(infile);

  return fields;
}

double **csv_data(const char *fp, int *nb_rows, int *nb_cols) {
  // Obtain number of rows and columns in csv data
  *nb_rows = csv_rows(fp);
  *nb_cols = csv_cols(fp);
  if (*nb_rows == -1 || *nb_cols == -1) {
    return NULL;
  }

  // Initialize memory for csv data
  double **data = (double **) malloc(sizeof(double *) * *nb_rows);
  for (int i = 0; i < *nb_cols; i++) {
    data[i] = (double *) malloc(sizeof(double) * *nb_cols);
  }

  // Load file
  FILE *infile = fopen(fp, "r");
  if (infile == NULL) {
    return NULL;
  }

  // Loop through data
  char line[1024] = {0};
  size_t len_max = 1024;
  int row_idx = 0;
  int col_idx = 0;

  while (fgets(line, len_max, infile) != NULL) {
    if (line[0] == '#') {
      continue;
    }

    char entry[100] = {0};
    for (size_t i = 0; i < strlen(line); i++) {
      char c = line[i];
      if (c == ' ') {
        continue;
      }

      if (c == ',' || c == '\n') {
        data[row_idx][col_idx] = strtod(entry, NULL);
        memset(entry, '\0', sizeof(char) * 100);
        col_idx++;
      } else {
        entry[strlen(entry)] = c;
      }
    }

    col_idx = 0;
    row_idx++;
  }

  // Cleanup
  fclose(infile);

  return data;
}

static int *parse_iarray_line(char *line) {
  char entry[1024] = {0};
  int index = 0;
  int *data = NULL;

  for (size_t i = 0; i < strlen(line); i++) {
    char c = line[i];
    if (c == ' ') {
      continue;
    }

    if (c == ',' || c == '\n') {
      if (data == NULL) {
        size_t array_size = strtod(entry, NULL);
        data = (int *) calloc(array_size + 1, sizeof(int));
      }
      data[index] = strtod(entry, NULL);
      index++;
      memset(entry, '\0', sizeof(char) * 100);
    } else {
      entry[strlen(entry)] = c;
    }
  }

  return data;
}

int **load_iarrays(const char *csv_path, int *nb_arrays) {
  FILE *csv_file = fopen(csv_path, "r");
  *nb_arrays = csv_rows(csv_path);
  int **array = (int **) calloc(*nb_arrays, sizeof(int *));

  char line[1024] = {0};
  int frame_idx = 0;
  while (fgets(line, 1024, csv_file) != NULL) {
    if (line[0] == '#') {
      continue;
    }

    array[frame_idx] = parse_iarray_line(line);
    frame_idx++;
  }
  fclose(csv_file);

  return array;
}

static double *parse_darray_line(char *line) {
  char entry[1024] = {0};
  int index = 0;
  double *data = NULL;

  for (size_t i = 0; i < strlen(line); i++) {
    char c = line[i];
    if (c == ' ') {
      continue;
    }

    if (c == ',' || c == '\n') {
      if (data == NULL) {
        size_t array_size = strtod(entry, NULL);
        data = (double *) calloc(array_size, sizeof(double));
      }
      data[index] = strtod(entry, NULL);
      index++;
      memset(entry, '\0', sizeof(char) * 100);
    } else {
      entry[strlen(entry)] = c;
    }
  }

  return data;
}

double **load_darrays(const char *csv_path, int *nb_arrays) {
  FILE *csv_file = fopen(csv_path, "r");
  *nb_arrays = csv_rows(csv_path);
  double **array = (double **) calloc(*nb_arrays, sizeof(double *));

  char line[1024] = {0};
  int frame_idx = 0;
  while (fgets(line, 1024, csv_file) != NULL) {
    if (line[0] == '#') {
      continue;
    }

    array[frame_idx] = parse_darray_line(line);
    frame_idx++;
  }
  fclose(csv_file);

  return array;
}

int csv_rows(const std::string &file_path) {
  // Load file
  std::ifstream infile(file_path);
  if (infile.good() != true) {
    return -1;
  }

  // Obtain number of lines
  int nb_rows = 0;
  std::string line;
  while (std::getline(infile, line)) {
    nb_rows++;
  }

  return nb_rows;
}

int csv_cols(const std::string &file_path) {
  int nb_elements = 1;
  bool found_separator = false;

  // Load file
  std::ifstream infile(file_path);
  if (infile.good() != true) {
    return -1;
  }

  // Obtain number of commas
  std::string line;
  std::getline(infile, line);
  for (size_t i = 0; i < line.length(); i++) {
    if (line[i] == ',') {
      found_separator = true;
      nb_elements++;
    }
  }

  return (found_separator) ? nb_elements : 0;
}

int csv2mat(const std::string &file_path, const bool header, MatX &data) {
  // Load file
  std::ifstream infile(file_path);
  if (infile.good() != true) {
    return -1;
  }

  // Obtain number of rows and cols
  int num_rows = csv_rows(file_path);
  int num_cols = csv_cols(file_path);
  if (num_cols == 0) {
    return -2;
  }

  // Skip header line?
  std::string line;
  if (header) {
    std::getline(infile, line);
    num_rows -= 1;
  }

  // Load data
  int line_no = 0;
  std::vector<double> vdata;
  data = zeros(num_rows, num_cols);

  while (std::getline(infile, line)) {
    std::istringstream ss(line);

    // Load data row
    std::string element;
    for (int i = 0; i < num_cols; i++) {
      std::getline(ss, element, ',');
      const double value = atof(element.c_str());
      data(line_no, i) = value;
    }

    line_no++;
  }

  return 0;
}

int csv2vec(const std::string &file_path, const bool header, VecX &data) {
  // Load file
  std::ifstream infile(file_path);
  if (infile.good() != true) {
    return -1;
  }

  // Obtain number of rows and cols
  int num_rows = csv_rows(file_path);
  if (num_rows == 0) {
    return -2;
  }

  // Skip header line?
  std::string line;
  if (header) {
    std::getline(infile, line);
    num_rows -= 1;
  }

  // Load data
  int line_no = 0;
  std::vector<double> vdata;
  data = zeros(num_rows, 1);

  while (std::getline(infile, line)) {
    const double value = atof(line.c_str());
    data(line_no) = value;
    line_no++;
  }

  return 0;
}

int mat2csv(const std::string &file_path, const MatX &data) {
  // Open file
  FILE *outfile = fopen(file_path.c_str(), "w");
  if (outfile == nullptr) {
    return -1;
  }

  // Save matrix
  for (int i = 0; i < data.rows(); i++) {
    for (int j = 0; j < data.cols(); j++) {
      fprintf(outfile, "%f", data(i, j));

      if ((j + 1) != data.cols()) {
        fprintf(outfile, ",");
      }
    }
    fprintf(outfile, "\n");
  }

  // Close file
  fclose(outfile);

  return 0;
}

int vec2csv(const std::string &file_path, const std::deque<Vec3> &data) {
  // Open file
  std::ofstream outfile(file_path);
  if (outfile.good() != true) {
    return -1;
  }

  // Save vector
  for (const auto &v : data) {
    outfile << v(0);
    outfile << ",";
    outfile << v(1);
    outfile << ",";
    outfile << v(2);
    outfile << std::endl;
  }

  // Close file
  outfile.close();
  return 0;
}

int ts2csv(const std::string &file_path, const std::deque<timestamp_t> &data) {
  // Open file
  std::ofstream outfile(file_path);
  if (outfile.good() != true) {
    return -1;
  }

  // Save vector
  for (const auto &ts : data) {
    outfile << ts << std::endl;
  }

  // Close file
  outfile.close();
  return 0;
}

/*******************************************************************************
 * PROGRESS
 ******************************************************************************/

void print_progress(const double percentage, const std::string &prefix) {
  const int PBWIDTH = 60;
  const std::string bar(PBWIDTH, '|');
  const char *PBSTR = bar.c_str();

  if ((fabs(percentage - 1.0) < 1e-10)) {
    printf("\n");
    return;
  }

  int val = (int) (percentage * 100);
  int lpad = (int) (percentage * PBWIDTH);
  int rpad = PBWIDTH - lpad;
  printf("\r%s[%.*s%*s]%3d%%", prefix.c_str(), lpad, PBSTR, rpad, "", val);
  fflush(stdout);
}

/*******************************************************************************
 * CONTAINERS
 ******************************************************************************/

bool all_true(const std::vector<bool> x) {
  for (const auto i : x) {
    if (i == false) {
      return false;
    }
  }

  return true;
}

/*******************************************************************************
 * SAVING AND LOADING
 ******************************************************************************/

Status save_data(const std::string &save_path,
                 const timestamps_t &ts,
                 const Vec3s &y) {
  std::ofstream file{save_path};
  if (file.good() != true) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", save_path.c_str());
  }

  for (size_t i = 0; i < ts.size(); i++) {
    file << ts[i] << ",";
    file << y[i](0) << ",";
    file << y[i](1) << ",";
    file << y[i](2) << std::endl;
  }

  file.close();
  return {};
}

Status save_data(const std::string &save_path,
                 const timestamps_t &ts,
                 const Quats &y) {
  std::ofstream file{save_path};
  if (file.good() != true) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", save_path.c_str());
  }

  for (size_t i = 0; i < ts.size(); i++) {
    file << ts[i] << ",";
    file << y[i].w() << ",";
    file << y[i].x() << ",";
    file << y[i].y() << ",";
    file << y[i].z() << std::endl;
  }

  file.close();
  return {};
}

Status save_features(const std::string &path, const Vec3s &features) {
  FILE *csv = fopen(path.c_str(), "w");
  if (csv == nullptr) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", path.c_str());
  }

  for (const auto &f : features) {
    fprintf(csv, "%f,%f,%f\n", f(0), f(1), f(2));
  }
  fflush(csv);
  fclose(csv);
  return {};
}

Status save_poses(const std::string &path,
                  const timestamps_t &timestamps,
                  const Mat4s &poses) {
  FILE *csv = fopen(path.c_str(), "w");
  if (csv == nullptr) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", path.c_str());
  }
  fprintf(csv, "#ts,rx,ry,rz,qx,qy,qz,qw\n");

  for (size_t k = 0; k < timestamps.size(); k++) {
    const auto ts = timestamps[k];
    const auto &r = tf_trans(poses[k]);
    const auto &q = tf_quat(poses[k]);
    fprintf(csv, "%ld,", ts);
    fprintf(csv, "%f,", r.x());
    fprintf(csv, "%f,", r.y());
    fprintf(csv, "%f,", r.z());
    fprintf(csv, "%f,", q.x());
    fprintf(csv, "%f,", q.y());
    fprintf(csv, "%f,", q.z());
    fprintf(csv, "%f\n", q.w());
  }

  fflush(csv);
  fclose(csv);
  return {};
}

Status save_extrinsics(const std::string &path, const Mat4 &extrinsics) {
  FILE *csv = fopen(path.c_str(), "w");
  if (csv == nullptr) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", path.c_str());
  }
  fprintf(csv, "#rx,ry,rz,qx,qy,qz,qw\n");

  const auto &q = tf_quat(extrinsics);
  const auto &r = tf_trans(extrinsics);
  fprintf(csv, "%f,", r.x());
  fprintf(csv, "%f,", r.y());
  fprintf(csv, "%f,", r.z());
  fprintf(csv, "%f,", q.x());
  fprintf(csv, "%f,", q.y());
  fprintf(csv, "%f,", q.z());
  fprintf(csv, "%f\n", q.w());

  fflush(csv);
  fclose(csv);
  return {};
}

Status save_imu_data(const std::string &path,
                     const timestamps_t &imu_ts,
                     const Vec3s &imu_acc,
                     const Vec3s &imu_gyr) {
  assert(imu_ts.size() == imu_acc.size());
  assert(imu_ts.size() == imu_gyr.size());

  FILE *csv = fopen(path.c_str(), "w");
  if (csv == nullptr) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", path.c_str());
  }
  for (size_t k = 0; k < imu_ts.size(); k++) {
    fprintf(csv, "%ld,", imu_ts[k]);

    fprintf(csv, "%f,", imu_acc[k].x());
    fprintf(csv, "%f,", imu_acc[k].y());
    fprintf(csv, "%f,", imu_acc[k].z());

    fprintf(csv, "%f,", imu_gyr[k].x());
    fprintf(csv, "%f,", imu_gyr[k].y());
    fprintf(csv, "%f", imu_gyr[k].z());

    fprintf(csv, "\n");
  }
  fflush(csv);
  fclose(csv);
  return {};
}

StatusOr<Mat4> load_pose(const std::string &fpath) {
  timestamps_t timestamps;
  Mat4s poses;
  RETURN_IF_ERROR(load_poses(fpath, timestamps, poses));
  if (poses.empty()) {
    return STATUS_ERROR(NOT_FOUND, "No pose in [%s]!", fpath.c_str());
  }
  return poses.front();
}

Status load_poses(const std::string &fpath,
                  timestamps_t &timestamps,
                  Mat4s &poses) {
  // Open file for loading
  int nb_rows = 0;
  FILE *fp = file_open(fpath.c_str(), "r", &nb_rows);
  if (fp == nullptr) {
    return STATUS_ERROR(IO_ERROR, "Failed to open [%s]!", fpath.c_str());
  }

  // Create format string
  std::string str_format;
  str_format = "%ld,";             // Timestamp[ns]
  str_format += "%lf,%lf,%lf,";    // Position
  str_format += "%lf,%lf,%lf,%lf"; // Quaternion

  // Parse file, the first line is the header
  for (int i = 0; i < nb_rows; i++) {
    if (i == 0) {
      const Status status = skip_line(fp);
      if (status.ok() == false) {
        fclose(fp);
        return status;
      }
      continue;
    }

    // Parse line
    timestamp_t ts = 0;
    double rx, ry, rz = 0.0;
    double qw, qx, qy, qz = 0.0;
    const char *fmt = str_format.c_str();
    int retval = fscanf(fp, fmt, &ts, &rx, &ry, &rz, &qx, &qy, &qz, &qw);
    if (retval != 8) {
      fclose(fp);
      const char *path = fpath.c_str();
      return STATUS_ERROR(PARSE_ERROR, "Bad line %d in [%s]!", i, path);
    }

    // Record
    timestamps.push_back(ts);
    Vec3 r{rx, ry, rz};
    Quat q{qw, qx, qy, qz};
    poses.push_back(tf(q, r));
  }

  fclose(fp);
  return {};
}

} // namespace cartesian
