#include <cstdio>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "core/DataType.hpp"
#include "core/Filesystem.hpp"

namespace cartesian {

/** Write `text` to the temporary file `name`, returns its path */
static std::string write_file(const std::string &name,
                              const std::string &text) {
  const fs::path path = fs::temp_directory_path() / name;
  std::ofstream file{path};
  file << text;
  return path.string();
}

TEST(Filesystem, file_rows) {
  const auto path = write_file("test_file_rows.txt", "a\nb\nc\n");
  ASSERT_EQ(file_rows(path), 3);
  ASSERT_EQ(file_rows("/does/not/exist.txt"), -1);
  fs::remove(path);
}

TEST(Filesystem, file_open) {
  const auto path = write_file("test_file_open.txt", "a\nb\n");
  int nb_rows = 0;
  FILE *fp = file_open(path, "r", &nb_rows);
  ASSERT_NE(fp, nullptr);
  ASSERT_EQ(nb_rows, 2);
  fclose(fp);

  ASSERT_EQ(file_open("/does/not/exist.txt", "r"), nullptr);
  fs::remove(path);
}

TEST(Filesystem, skip_line) {
  const auto path = write_file("test_skip_line.txt", "header\n42\n");
  FILE *fp = fopen(path.c_str(), "r");
  ASSERT_OK(skip_line(fp));
  int value = 0;
  ASSERT_EQ(fscanf(fp, "%d", &value), 1);
  ASSERT_EQ(value, 42);

  // There is no line left
  ASSERT_OK(skip_line(fp));
  ASSERT_NOT_OK(skip_line(fp));
  fclose(fp);
  fs::remove(path);
}

TEST(Filesystem, file_copy) {
  const auto src = write_file("test_file_copy_src.txt", "hello\nworld\n");
  const auto dest = (fs::temp_directory_path() / "test_file_copy.txt").string();
  ASSERT_EQ(file_copy(src, dest), 0);

  std::ifstream file{dest};
  const std::string text{std::istreambuf_iterator<char>(file), {}};
  ASSERT_EQ(text, "hello\nworld\n");

  // A missing source, and a destination that cannot be written
  ASSERT_EQ(file_copy("/does/not/exist.txt", dest), -1);
  ASSERT_EQ(file_copy(src, "/does/not/exist.txt"), -2);
  fs::remove(src);
  fs::remove(dest);
}

} // namespace cartesian
