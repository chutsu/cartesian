#!/usr/bin/env python3
"""
Generate the camera-LiDAR calibration experiment report (reStructuredText).

Reads results.csv written by exp_calib_camera_lidar and writes REPORT.rst and
its figures to the report directory.

Usage: make_report.py <exp_calib_camera_lidar_output_dir> <config.yaml> <report_dir>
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

# Initial guesses and refinements, their descriptions
INITS = {
    "features": "ALIKED and LightGlue features matched between the LiDAR "
                "intensity, rendered from the start, and the images, and the "
                "extrinsic solved from the matches of all the views with "
                "PnP. The default of ``CalibCameraLidar``.",
    "guess": "The start as it is.",
}
REFINES = {
    "edges": "Least squares of the distance of the LiDAR edge points, "
             "occluding and intensity edges, to the Canny edges of the "
             "images, with a Cauchy loss. The refinement of "
             "``CalibCameraLidar``.",
    "NID": "The normalized information distance of the LiDAR intensities "
           "and the image values where the points project, with L-BFGS and "
           "a trust region, the visible points rendered again each round. In "
           "``CalibCameraLidarExp`` only.",
    "NGF": "Least squares of normalized gradient fields, 1 - (n_L . n_I)^2 "
           "of the directions of the gradients of the LiDAR, intensity or "
           "depth, and of the image. In ``CalibCameraLidarExp`` only.",
}
# Methods, their colours and markers, by refinement, filled for "features"
STYLE = {
    "edges": ("#2a78d6", "o"),
    "NID": ("#eb6834", "s"),
    "NGF": ("#1baf7a", "^"),
}
INK = "#0b0b0b"
INK2 = "#52514e"
GRID = "#e4e3df"
SURFACE = "#fcfcfb"
WIDTH = 80  # Width of the report, in columns


def split(method):
  init, refine = method.split(" + ")
  return init, refine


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
  return textwrap.fill(" ".join(text.split()), width=WIDTH,
                       initial_indent=first, subsequent_indent=rest,
                       break_long_words=False)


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


def mark_failures(df, cfg):
  """A failure: no result, or an error far beyond the spread of the others"""
  f = cfg["failure"]
  bad_r = df["r_mm"] > 1000.0 * f["translation"]
  bad_a = df["rot_deg"] > f["rotation"]
  df["failed"] = (df["ok"] == 0) | bad_r | bad_a
  return df


def plot_dataset(df, methods, cfg, title, path):
  """The error of each result from the reference, a dot a start"""
  fig, axes = plt.subplots(1, 2, figsize=(8.0, 3.0))
  fig.patch.set_facecolor("white")
  f = cfg["failure"]
  columns = [("r_mm", "Translation error [mm]", 1000.0 * f["translation"]),
             ("rot_deg", "Rotation error [deg]", f["rotation"])]
  rng = np.random.default_rng(0)
  for ax, (column, ylabel, limit) in zip(axes, columns):
    style_axes(ax, "", ylabel, title)
    for i, method in enumerate(methods):
      init, refine = split(method)
      colour, marker = STYLE[refine]
      face = colour if init == "features" else "white"
      d = df[df["method"] == method]
      xs = i + rng.uniform(-0.15, 0.15, len(d))
      ys = d[column].clip(upper=1.5 * limit)
      ax.scatter(xs, ys, s=18, marker=marker, facecolors=face,
                 edgecolors=colour, linewidths=1.0)
      ok = d[~d["failed"]][column]
      if len(ok):
        ax.plot([i - 0.3, i + 0.3], [ok.median()] * 2, color=INK,
                linewidth=1.2)
    ax.axhline(limit, color=INK2, linewidth=0.8, linestyle=":")
    ax.set_ylim(0.0, 1.6 * limit)
    ax.set_xticks(range(len(methods)))
    ax.set_xticklabels([m.replace(" + ", "\n+ ") for m in methods],
                       fontsize=7)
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
  methods = list(cfg["methods"])
  datasets = [d for d in cfg["datasets"] if d in set(df["dataset"])]
  f = cfg["failure"]

  r = []
  r.append("Camera-LiDAR calibration")
  r.append("========================\n")
  r.append(para(
      "How close to a reference, how reliable and how fast are the methods "
      "of ``CalibCameraLidar``, and of the experiment's "
      "``CalibCameraLidarExp``, on real data of Livox LiDARs, from starts "
      "about the reference? Each method is an initial guess and a "
      "refinement. The references are other calibrations, not a ground "
      "truth, so an error from them is the error of the method and of the "
      "reference together.") + "\n")

  # ---- Setup
  r.append("Setup")
  r.append("-----\n")
  setup = [
      ("Starts", "%d per dataset, the same for every method, about the "
                 "reference: a rotation about a random axis up to %g deg and "
                 "a translation along a random direction up to %g m, "
                 "uniform, seed %d"
                 % (cfg["num_starts"], cfg["max_rotation"],
                    cfg["max_translation"], cfg["seed"])),
      ("Failure", "no result, or an error from the reference above %g mm "
                  "or %g deg" % (1000.0 * f["translation"], f["rotation"])),
      ("Time", "of the solve, the initial guess and the refinement, the "
               "views loaded before, on all the cores"),
  ]
  r.append(rst_table(["Setting", "Value"], setup))
  r.append("")
  r.append("Datasets:\n")
  r.append(rst_table(["Dataset", "Description"],
                     [(d, " ".join(cfg["datasets"][d]["description"].split()))
                      for d in datasets]))
  r.append("")
  inits = sorted({split(m)[0] for m in methods}, key=list(INITS).index)
  refines = sorted({split(m)[1] for m in methods}, key=list(REFINES).index)
  r.append("Initial guesses:\n")
  r.append(rst_table(["Initial guess", "How"], [(i, INITS[i]) for i in inits]))
  r.append("")
  r.append("Refinements, at the blurs of the images 4, 2 and 1 px:\n")
  r.append(rst_table(["Refinement", "How"],
                     [(x, REFINES[x]) for x in refines]))
  r.append("")

  # ---- Results
  r.append("Results")
  r.append("-------\n")
  hollow = ", filled for the features and hollow for the guess"
  hollow = hollow if len(inits) > 1 else ""
  r.append(para(
      "The error of each result from the reference, a dot a start%s, the "
      "bar the median of the results that did not fail, the dotted line the "
      "failure threshold. The errors beyond the plot are drawn at its top."
      % hollow) + "\n")
  for dataset in datasets:
    d = df[df["dataset"] == dataset]
    r.append(dataset)
    r.append("~" * len(dataset) + "\n")
    image = "errors_%s.png" % dataset
    plot_dataset(d, methods, cfg, dataset, image_dir / image)
    r.append(".. image:: images/%s" % image)
    r.append("   :width: 100%")
    r.append("   :alt: Errors from the reference of %s, by method\n" % dataset)
    starts = d.drop_duplicates("start")
    r.append(para(
        "Starts %.0f - %.0f mm and %.1f - %.1f deg from the reference."
        % (starts["start_r_mm"].min(), starts["start_r_mm"].max(),
           starts["start_rot_deg"].min(), starts["start_rot_deg"].max()))
        + "\n")
    rows = []
    offsets = []
    for method in methods:
      m = d[d["method"] == method]
      ok = m[~m["failed"]]
      if len(ok):
        rows.append((method, "%d / %d" % (m["failed"].sum(), len(m)),
                     "%.1f" % ok["r_mm"].median(),
                     "%.1f" % ok["r_mm"].max(),
                     "%.3f" % ok["rot_deg"].median(),
                     "%.5f" % ok["nid_result"].median(),
                     "%.0f" % m["time_s"].median()))
        offsets.append((method,
                        "[%+.1f, %+.1f, %+.1f]" % (ok["dx_mm"].mean(),
                                                   ok["dy_mm"].mean(),
                                                   ok["dz_mm"].mean()),
                        "%.1f" % np.sqrt(ok["dx_mm"].var(ddof=0)
                                         + ok["dy_mm"].var(ddof=0)
                                         + ok["dz_mm"].var(ddof=0))))
      else:
        rows.append((method, "%d / %d" % (m["failed"].sum(), len(m)),
                     "-", "-", "-", "-", "%.0f" % m["time_s"].median()))
    r.append(rst_table(["Method", "Failed", "Trans. 50% [mm]",
                        "Trans. max [mm]", "Rot. 50% [deg]", "NID 50%",
                        "Time 50% [s]"], rows))
    r.append("")
    r.append(para(
        "The mean offset of the results that did not fail from the "
        "reference, in the frame of the reference, and their spread about "
        "it, the rms of their distances to the mean. A method that ends at "
        "the same place from every start has a small spread, whatever its "
        "offset.") + "\n")
    r.append(rst_table(["Method", "Mean offset [mm]", "Spread [mm]"],
                       offsets))
    r.append("")

  # Notes
  r.append("Notes")
  r.append("-----\n")
  notes = [
      "The NID is computed for every method, after the initial guess and at "
      "the result, so the NID of the results compares the methods without a "
      "reference. A lower NID is not a more accurate extrinsic, the NID is "
      "flat near its minimum.",
  ]
  if "guess" in inits:
    notes.append(
        "The guess as it is needs a start within a few degrees and "
        "centimeters, the features solve the translation, from a rotation "
        "within about 15 degrees.")
  notes += [
      "The edges are of two kinds, the occluding edges of the depths of the "
      "LiDAR and the Canny edges of its rendered intensities. Where the "
      "intensities are noisy, as of the Mid-360, most of the intensity edges "
      "are noise, each near some edge of a textured image, so the residuals "
      "cannot tell them from the real ones, and the edges can diverge, as on "
      "``fast_calib_mid360``. Without the intensity edges they do not "
      "diverge there, but are about ten times less accurate on "
      "``koide3_avia``.",
      "The feature matching renders the LiDAR intensities, a dense scan "
      "renders like a photograph, a sparse one less so, and the matches of "
      "the PnP are not precise enough to stay in the refinement, the "
      "refinement is on the edges, the NID or the gradients alone.",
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
