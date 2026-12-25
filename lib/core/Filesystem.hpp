#pragma once

/**
 * Filesystem: opening, counting the lines of and copying files.
 *
 * Contents:
 *
 * - Files:
 *   - `file_open`: Open a file, and count its lines
 *   - `skip_line`: Skip a line of an open file
 *   - `file_rows`: Number of lines of a file, -1 if missing
 *   - `file_copy`: Copy a file
 *
 * Examples:
 *
 *     int nb_rows = 0;
 *     FILE *fp = file_open("data.csv", "r", &nb_rows);
 *     if (fp == nullptr) {
 *       return STATUS_ERROR(IO_ERROR, "Failed to open [data.csv]!");
 *     }
 *     RETURN_IF_ERROR(skip_line(fp)); // e.g. the header
 *     ...
 *     fclose(fp);
 *
 *     file_rows("data.csv");           // -1 if the file does not exist
 *     file_copy("src.txt", "dst.txt"); // 0 on success
 */

#include <string>

#include "DataType.hpp"
#include "Status.hpp"

namespace cartesian {

/*******************************************************************************
 * FILES
 ******************************************************************************/

/**
 * Open file in `path` with `mode` and set `nb_rows`.
 * @returns File pointer on success, nullptr on failure.
 */
FILE *file_open(const std::string &path,
                const std::string &mode,
                int *nb_rows = nullptr);

/**
 * Skip file line in file `fp`.
 */
Status skip_line(FILE *fp);

/**
 * Get number of rows in file.
 * @returns Number of rows in file else -1 for failure.
 */
int file_rows(const std::string &file_path);

/**
 * Copy file from path `src` to path `dest.
 *
 * @returns 0 for success else -1 if `src` file could not be opend, or -2 if
 * `dest` file could not be opened.
 */
int file_copy(const std::string &src, const std::string &dest);

} // namespace cartesian
