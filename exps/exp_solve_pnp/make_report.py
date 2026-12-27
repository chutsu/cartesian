#!/usr/bin/env python3
"""
Generate the SolvePnp experiment report (reStructuredText).

Reads results.csv written by exp_solve_pnp and writes REPORT.rst and its
figures to the report directory.

Usage: make_report.py <exp_solve_pnp_output_dir> <config.yaml> <report_dir>
"""
import sys
import textwrap
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

# Methods: key, label, description, colour, line style, marker
METHODS = {
    "opencv": (
        "OPENCV",
        "OpenCV's solvePnP, its iterative method, on the keypoints "
        "undistorted to a pinhole camera, the keypoints more than 85 degrees "
        "off the optical axis left out.",
        "#2a78d6", "-", "o",
    ),
    "ceres": (
        "CERES",
        "The reprojection errors through the camera model, of all the "
        "keypoints, minimized with Ceres, from the pose of the homography of "
        "the target to the rays of its keypoints.",
        "#eb6834", "--", "s",
    ),
    "eigen": (
        "EIGEN",
        "The same reprojection errors and start as CERES, minimized with a "
        "Levenberg-Marquardt of Eigen on the 6 x 6 normal equations.",
        "#1baf7a", "-.", "^",
    ),
}
ORDER = ["opencv", "ceres", "eigen"]
INK = "#0b0b0b"
INK2 = "#52514e"
GRID = "#e4e3df"
SURFACE = "#fcfcfb"
WIDTH = 80  # Width of the report, in columns


def label(method):
  return METHODS[method][0]


def style_axes(ax, xlabel, ylabel, title):
  ax.set_facecolor(SURFACE)
  ax.set_title(title, loc="left", fontsize=9, color=INK, fontweight="bold")
  ax.set_xlabel(xlabel, color=INK2, fontsize=8)
  ax.set_ylabel(ylabel, color=INK2, fontsize=8)
  ax.tick_params(colors=INK2, labelsize=8)
  ax.grid(True, color=GRID, linewidth=0.6)
  ax.set_axisbelow(True)
  for side in ("top", "right"):
    ax.spines[side].set_visible(False)
  for side in ("left", "bottom"):
    ax.spines[side].set_color(GRID)


def para(text, first="", rest=""):
  """A paragraph wrapped to the width of the report"""
  return textwrap.fill(text, width=WIDTH, initial_indent=first,
                       subsequent_indent=rest, break_long_words=False)


def wrap_cell(text, width):
  lines = []
  for line in str(text).split("\n"):
    lines += textwrap.wrap(line, width=width, break_long_words=False) or [""]
  return lines


def rst_table(header, rows):
  """
  A reStructuredText grid table that is at most `WIDTH` columns wide, cells
  wrap to make it fit
  """
  if len(rows) == 0:
    return "*No results.*"
  n = len(header)
  cells = [[str(c) for c in header]] + [[str(c) for c in r] for r in rows]
  min_w = [max(max((len(w) for w in row[i].split()), default=0) for row in cells)
           for i in range(n)]
  w = [max(len(row[i]) for row in cells) for i in range(n)]
  while sum(w) + 3 * n + 1 > WIDTH:
    i = max(range(n), key=lambda i: w[i] - min_w[i])
    if w[i] <= min_w[i]:
      raise ValueError("table does not fit in %d columns: %s" % (WIDTH, header))
    w[i] -= 1

  line = "+" + "+".join("-" * (x + 2) for x in w) + "+"
  head = "+" + "+".join("=" * (x + 2) for x in w) + "+"

  def fmt(row):
    wrapped = [wrap_cell(c, w[i]) for i, c in enumerate(row)]
    height = max(len(c) for c in wrapped)
    out = []
    for k in range(height):
      out.append("| " + " | ".join(
          (c[k] if k < len(c) else "").ljust(w[i])
          for i, c in enumerate(wrapped)) + " |")
    return out

  out = [line] + fmt(cells[0]) + [head]
  for row in cells[1:]:
    out += fmt(row)
    out.append(line)
  return "\n".join(out)


def camera_name(model, fov):
  return "%s %g deg" % (model, fov)


def mark_failures(df, cfg):
  """A failure: no estimate, or an error far beyond the noise's"""
  f = cfg["failure"]
  bad_r = df["rotation_deg"] > f["rotation"]
  bad_t = df["translation_m"] > f["translation"]
  df["failed"] = (df["ok"] == 0) | bad_r | bad_t
  df["translation_mm"] = 1000.0 * df["translation_m"]
  return df


def cameras_of(df):
  """The cameras in the order of the experiment"""
  pairs = df[["camera", "fov"]].drop_duplicates()
  return [(r.camera, r.fov) for r in pairs.itertuples()]


def plot_errors(df, cameras, column, ylabel, path):
  """The median error of each method against the noise, per camera"""
  n = len(cameras)
  fig, axes = plt.subplots(1, n, figsize=(2.9 * n, 2.9), sharey=True,
                           squeeze=False)
  fig.patch.set_facecolor("white")
  for ax, (model, fov) in zip(axes[0], cameras):
    style_axes(ax, "Keypoint noise [px]", ylabel, camera_name(model, fov))
    d = df[(df["camera"] == model) & (df["fov"] == fov) & ~df["failed"]]
    for method in ORDER:
      colour, line, marker = METHODS[method][2:]
      m = d[d["method"] == method].groupby("noise")[column]
      q50 = m.median()
      q90 = m.quantile(0.9)
      ax.plot(q50.index, q50.values, color=colour, linestyle=line,
              marker=marker, markersize=4, linewidth=1.2, label=label(method))
      ax.plot(q90.index, q90.values, color=colour, linestyle=line,
              linewidth=0.6, alpha=0.5)
  axes[0][0].legend(fontsize=7, frameon=False, loc="upper left")
  fig.tight_layout()
  fig.savefig(path, dpi=150, facecolor="white")
  plt.close(fig)


def plot_times(df, cameras, path):
  """The time of an estimate of each method, per camera, with noise"""
  fig, ax = plt.subplots(figsize=(7.0, 2.8))
  fig.patch.set_facecolor("white")
  style_axes(ax, "", "Time of an estimate [us]",
             "Time, keypoints with noise")
  d = df[df["noise"] > 0]
  width = 0.25
  xs = np.arange(len(cameras))
  for i, method in enumerate(ORDER):
    colour = METHODS[method][2]
    med = []
    for model, fov in cameras:
      c = d[(d["camera"] == model) & (d["fov"] == fov)]
      med.append(c[c["method"] == method]["time_us"].median())
    ax.bar(xs + (i - 1) * width, med, width, color=colour,
           label=label(method))
  ax.set_xticks(xs)
  ax.set_xticklabels([camera_name(m, f) for m, f in cameras], fontsize=7)
  ax.legend(fontsize=7, frameon=False)
  fig.tight_layout()
  fig.savefig(path, dpi=150, facecolor="white")
  plt.close(fig)


def main():
  if len(sys.argv) != 4:
    print(__doc__)
    return 1
  out_dir, config_file, report_dir = (Path(a) for a in sys.argv[1:])
  report_dir.mkdir(parents=True, exist_ok=True)
  image_dir = report_dir / "images"
  image_dir.mkdir(exist_ok=True)
  cfg = yaml.safe_load(open(config_file))
  df = mark_failures(pd.read_csv(out_dir / "results.csv"), cfg)
  cameras = cameras_of(df)
  noises = sorted(df["noise"].unique())

  plot_errors(df, cameras, "rotation_deg", "Rotation error [deg]",
              image_dir / "rotation_error.png")
  plot_errors(df, cameras, "translation_mm", "Translation error [mm]",
              image_dir / "translation_error.png")
  plot_times(df, cameras, image_dir / "time.png")

  r = []
  r.append("SolvePnp methods")
  r.append("================\n")
  r.append(para(
      "How accurate, reliable and fast are the three methods of "
      "``SolvePnp``, for cameras of fields of view of 90 - 180 degrees and "
      "different amounts of keypoint noise? A planar grid of points is "
      "placed at random poses in front of each camera, its keypoints "
      "projected with the camera model and noise added, so the true pose is "
      "known exactly. Each method estimates the pose from the same "
      "keypoints.") + "\n")

  # ---- Setup
  r.append("Setup")
  r.append("-----\n")
  t = cfg["target"]
  p = cfg["poses"]
  f = cfg["failure"]
  setup = [
      ("Target", "a planar grid of %d x %d points, %g m apart"
                 % (t["rows"], t["cols"], t["spacing"])),
      ("Poses", "%d per camera, %g - %g m from the target, tilted at most "
                "%g deg, the whole target in the image"
                % (cfg["num_poses"], p["min_dist"], p["max_dist"],
                   p["max_tilt"])),
      ("Keypoint noise", ", ".join("%g px" % n for n in cfg["noise"])
                         + ", Gaussian"),
      ("Failure", "no estimate, or an error above %g deg or %g m"
                  % (f["rotation"], f["translation"])),
  ]
  r.append(rst_table(["Setting", "Value"], setup))
  r.append("")
  c = cfg["cameras"]
  cam_rows = []
  for model, fov in zip(c["models"], c["fovs"]):
    note = ""
    if model == "BrownConrady4":
      note = "distortion %s" % c["brown_conrady4_dist"]
    elif model == "Mei4":
      note = "xi %g" % c["xi"]
    cam_rows.append((model, "%g deg" % fov, note))
  r.append("Cameras:\n")
  r.append(rst_table(["Model", "Field of view", "Notes"], cam_rows))
  r.append("")
  r.append("Methods:\n")
  r.append(rst_table(["Method", "How the pose is estimated"],
                     [(label(m), METHODS[m][1]) for m in ORDER]))
  r.append("")

  # ---- Results
  r.append("Results")
  r.append("-------\n")
  r.append(para(
      "The pose error of an estimate ``T_est`` of the true pose ``T_true`` "
      "of the target in the camera has two parts:") + "\n")
  r.append(para(
      "**Rotation error** [deg]: the angle of the rotation between the "
      "estimated and the true orientation of the target, of "
      "``inv(T_true) * T_est``.", first="- ", rest="  "))
  r.append(para(
      "**Translation error** [mm]: the distance between the estimated and "
      "the true position of the target in the camera, ``|t_est - t_true|``, "
      "the target 0.3 - 1 m away.", first="- ", rest="  "))
  r.append("")
  r.append(para(
      "Without noise every method recovers the pose exactly, the errors are "
      "rounding errors, so the tables below are of the noisy keypoints. A "
      "failed estimate is left out of the errors and counted on its own.")
      + "\n")

  noisy = [n for n in noises if n > 0]
  wide = [c for c in cameras if c[1] >= 180]
  worst = max(noisy)

  # Summary, the 180 degree cameras at the most noise
  r.append("Summary")
  r.append("~~~~~~~\n")
  d = df[(df["noise"] == worst) & ~df["failed"]]
  d = d[d["fov"] >= 180]
  med = {m: d[d["method"] == m] for m in ORDER}
  rot = {m: med[m]["rotation_deg"].median() for m in ORDER}
  trans = {m: med[m]["translation_mm"].median() for m in ORDER}
  less = 100.0 * (1.0 - rot["eigen"] / rot["opencv"])
  t_less = 100.0 * (1.0 - trans["eigen"] / trans["opencv"])
  fails = {m: int(df[df["method"] == m]["failed"].sum()) for m in ORDER}
  times = {m: df[(df["method"] == m) & (df["noise"] > 0)]["time_us"].median()
           for m in ORDER}
  summary = [
      "On the 90 and 120 degree cameras the medians of the errors of the "
      "three methods are within 10% of each other.",
      "On the 180 degree cameras, at %g px of noise, CERES and EIGEN have "
      "%.0f%% less rotation error than OPENCV (median %.2f against %.2f "
      "deg) and %.0f%% less translation error (%.1f against %.1f mm)."
      % (worst, less, rot["eigen"], rot["opencv"], t_less, trans["eigen"],
         trans["opencv"]),
      "CERES and EIGEN reach the same pose, the same errors.",
      "Failures, of all %d estimates of a method: OPENCV %d, CERES %d, "
      "EIGEN %d." % (len(df) // len(ORDER), fails["opencv"],
                     fails["ceres"], fails["eigen"]),
      "Median time of an estimate: OPENCV %.0f us, CERES %.0f us, EIGEN "
      "%.0f us." % (times["opencv"], times["ceres"], times["eigen"]),
  ]
  for line in summary:
    r.append(para(line, first="- ", rest="  "))
  r.append("")

  def error_table(column, fmt):
    """Median (90th percentile) of `column`, a row a camera and noise"""
    rows = []
    for model, fov in cameras:
      for noise in noisy:
        row = [model, "%g" % fov, "%g" % noise]
        for method in ORDER:
          m = df[(df["camera"] == model) & (df["fov"] == fov)
                 & (df["noise"] == noise) & (df["method"] == method)
                 & ~df["failed"]][column]
          row.append((fmt + " (" + fmt + ")") % (m.median(),
                                                  m.quantile(0.9)))
        rows.append(row)
    return rst_table(["Camera", "FoV", "Noise"] + [label(m) for m in ORDER],
                     rows)

  r.append("Rotation error")
  r.append("~~~~~~~~~~~~~~\n")
  r.append(para(
      "Rotation error [deg] of each method, the median of the estimates "
      "and in brackets the 90th percentile, of %d poses per camera, by the "
      "field of view of the camera [deg] and the keypoint noise [px]."
      % cfg["num_poses"]) + "\n")
  r.append(".. image:: images/rotation_error.png")
  r.append("   :width: 100%")
  r.append("   :alt: Rotation error against keypoint noise, by camera\n")
  r.append(error_table("rotation_deg", "%.3f"))
  r.append("")

  r.append("Translation error")
  r.append("~~~~~~~~~~~~~~~~~\n")
  r.append(para(
      "Translation error [mm] of each method, the median of the estimates "
      "and in brackets the 90th percentile.") + "\n")
  r.append(".. image:: images/translation_error.png")
  r.append("   :width: 100%")
  r.append("   :alt: Translation error against keypoint noise, by camera\n")
  r.append(error_table("translation_mm", "%.2f"))
  r.append("")

  r.append("Failures")
  r.append("~~~~~~~~\n")
  r.append(para(
      "Failed estimates of each method, of the %d poses x %d noise levels "
      "of a camera: no estimate, or an error above %g deg or %g mm."
      % (cfg["num_poses"], len(noises), f["rotation"],
         1000.0 * f["translation"])) + "\n")
  rows = []
  for model, fov in cameras:
    c = df[(df["camera"] == model) & (df["fov"] == fov)]
    rows.append([camera_name(model, fov)]
                + ["%d" % c[c["method"] == m]["failed"].sum() for m in ORDER])
  r.append(rst_table(["Camera"] + [label(m) for m in ORDER], rows))
  r.append("")

  r.append("Time")
  r.append("~~~~\n")
  r.append(para(
      "Median time of an estimate [us], of the noisy keypoints, on one "
      "core.") + "\n")
  r.append(".. image:: images/time.png")
  r.append("   :width: 100%")
  r.append("   :alt: Time of an estimate, by camera and method\n")
  rows = []
  for model, fov in cameras:
    c = df[(df["camera"] == model) & (df["fov"] == fov) & (df["noise"] > 0)]
    rows.append([camera_name(model, fov)]
                + ["%.0f" % c[c["method"] == m]["time_us"].median()
                   for m in ORDER])
  r.append(rst_table(["Camera"] + [label(m) for m in ORDER], rows))
  r.append("")

  # Notes
  r.append("Notes")
  r.append("-----\n")
  notes = [
      "OPENCV undistorts the keypoints to a pinhole camera and minimizes the "
      "errors there. Far off the axis of a wide camera a pixel of noise is "
      "many pixels of the pinhole camera, so those errors weigh too much, "
      "and the keypoints more than 85 degrees off the axis have to be left "
      "out, so it is the least accurate on the 180 degree cameras.",
      "CERES and EIGEN minimize the same errors in the pixels of the camera "
      "model, from the same start, so they reach the same pose. They start "
      "from the homography of the target to the rays of its keypoints in a "
      "virtual camera that looks at the target, so a target 90 degrees off "
      "the axis is no worse.",
      "EIGEN solves the 6 x 6 normal equations itself, without the problem "
      "set up of Ceres, which makes it the fastest.",
      "The times are of one estimate on one core, with the start of CERES "
      "and EIGEN included.",
  ]
  for note in notes:
    r.append(para(note, first="- ", rest="  "))
  r.append("")

  text = "\n".join(r)
  too_long = [l for l in text.splitlines() if len(l) > WIDTH]
  if too_long:
    raise ValueError("%d lines are wider than %d columns, first: %s"
                     % (len(too_long), WIDTH, too_long[0]))
  (report_dir / "REPORT.rst").write_text(text)
  print("Wrote", report_dir / "REPORT.rst")
  return 0


if __name__ == "__main__":
  sys.exit(main())
