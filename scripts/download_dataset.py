#!/usr/bin/env python3
"""
Download a dataset: EuRoC MAV, KITTI Odometry or KITTI Raw.

  ./download_dataset.py --dataset euroc                     # EuRoC (zip)
  ./download_dataset.py --dataset euroc --format rosbags    # EuRoC ROS bags
  ./download_dataset.py --dataset euroc --sequence imu_april MH_01  # Some
  ./download_dataset.py --dataset kitti-odom                # KITTI Odometry
  ./download_dataset.py --dataset kitti-raw                 # KITTI Raw
  ./download_dataset.py --dataset kitti-raw --dst-dir /tmp  # Into /tmp

The datasets are downloaded into `<dst-dir>/euroc`, `<dst-dir>/kitti_odometry`
or `<dst-dir>/kitti_raw`.
"""
import argparse
import io
import os
import sys
import time
import urllib.error
import urllib.request
import zipfile
import zlib
from typing import Dict, List, Optional

from tqdm import tqdm

################################################################################
# DOWNLOAD UTILS
################################################################################


def download(url: str, save_dir: str) -> None:
  """Download a file with a progress bar.

  The file is saved as `save_dir/<basename of url>`.

  Args:
    url: URL of the file to download.
    save_dir: Directory to save the file in, it must already exist.

  Returns:
    None.
  """
  # Get the size of the file first
  response = urllib.request.urlopen(url)
  total_size = int(response.info().get('Content-Length').strip())

  # Initialize the progress bar
  desc = f"Downloading [{os.path.basename(url)}]"
  pbar = tqdm(total=total_size, unit='B', unit_scale=True, desc=desc)
  response = None
  out_file = None

  try:
    # Open the URL and the output file
    response = urllib.request.urlopen(url)
    save_path = os.path.join(save_dir, os.path.basename(url))
    out_file = open(save_path, 'wb')

    # Read and write the file in chunks
    chunk_size = 1024
    while True:
      chunk = response.read(chunk_size)
      if not chunk:
        break
      out_file.write(chunk)
      pbar.update(len(chunk))

  finally:
    # Clean up: Close the file and the response
    pbar.close()

    if out_file:
      out_file.close()

    if response:
      response.close()


USER_AGENT = "Mozilla/5.0 (compatible; download_dataset.py)"


def http_range(url: str, start: int, end: int, retries: int = 5):
  """Open a request for the bytes `start` to `end` (inclusive) of `url`.

  Retries with a backoff if the server is busy (429) or fails (5xx).

  Args:
    url: URL of the file, the server must support range requests.
    start: First byte.
    end: Last byte.
    retries: Number of attempts.

  Returns:
    The response, read it to get the bytes.
  """
  headers = {"Range": f"bytes={start}-{end}", "User-Agent": USER_AGENT}
  for attempt in range(retries):
    try:
      response = urllib.request.urlopen(
          urllib.request.Request(url, headers=headers), timeout=60)
      if response.status != 206:
        raise RuntimeError(f"{url} does not support range requests")
      return response
    except urllib.error.HTTPError as error:
      if attempt + 1 == retries or (error.code != 429 and error.code < 500):
        raise
      time.sleep(10 * 2**attempt)
  raise RuntimeError("unreachable")


class HttpFile(io.RawIOBase):
  """A read-only, seekable file over HTTP range requests.

  It lets `zipfile` read the central directory of a remote zip file, which is
  at its end, without downloading the rest of it.
  """

  def __init__(self, url: str):
    super().__init__()
    self.url = url
    self.pos = 0
    with http_range(url, 0, 0) as response:
      self.size = int(response.headers["Content-Range"].split("/")[1])

  def readable(self) -> bool:
    return True

  def seekable(self) -> bool:
    return True

  def tell(self) -> int:
    return self.pos

  def seek(self, offset: int, whence: int = io.SEEK_SET) -> int:
    base = {io.SEEK_SET: 0, io.SEEK_CUR: self.pos, io.SEEK_END: self.size}
    self.pos = base[whence] + offset
    return self.pos

  def readinto(self, buffer) -> int:
    n = min(len(buffer), self.size - self.pos)
    if n <= 0:
      return 0
    with http_range(self.url, self.pos, self.pos + n - 1) as response:
      data = response.read()
    buffer[:len(data)] = data
    self.pos += len(data)
    return len(data)


def download_zip_member(url: str, member: str, save_path: str) -> None:
  """Download a single file out of a remote zip file, with a progress bar.

  Only the central directory of the zip file and the member are downloaded,
  the member is streamed with one range request and decompressed on the fly.

  Args:
    url: URL of the zip file, the server must support range requests.
    member: Path of the file in the zip file.
    save_path: Path to save the file to.

  Returns:
    None.

  Raises:
    RuntimeError: If the member is corrupted or uses an unsupported
      compression.
  """
  # Locate the member, its data follows its local header
  remote = HttpFile(url)
  with zipfile.ZipFile(io.BufferedReader(remote, buffer_size=1 << 16)) as zf:
    info = zf.getinfo(member)
  remote.seek(info.header_offset)
  header = remote.read(30)
  if header[:4] != b"PK\x03\x04":
    raise RuntimeError(f"Bad local header of [{member}]")
  name_len = int.from_bytes(header[26:28], "little")
  extra_len = int.from_bytes(header[28:30], "little")
  start = info.header_offset + 30 + name_len + extra_len
  end = start + info.compress_size - 1

  # Stream and decompress it
  if info.compress_type == zipfile.ZIP_DEFLATED:
    decompressor = zlib.decompressobj(-zlib.MAX_WBITS)
    decompress = decompressor.decompress
  elif info.compress_type == zipfile.ZIP_STORED:
    decompress = lambda chunk: chunk
  else:
    raise RuntimeError(f"Unsupported compression of [{member}]")

  desc = f"Downloading [{os.path.basename(member)}]"
  crc = 0
  with http_range(url, start, end) as response, open(save_path, "wb") as out, \
      tqdm(total=info.compress_size, unit='B', unit_scale=True, desc=desc) as pbar:
    while True:
      chunk = response.read(1 << 20)
      if not chunk:
        break
      data = decompress(chunk)
      crc = zlib.crc32(data, crc)
      out.write(data)
      pbar.update(len(chunk))
    if info.compress_type == zipfile.ZIP_DEFLATED:
      data = decompressor.flush()
      crc = zlib.crc32(data, crc)
      out.write(data)

  if crc != info.CRC or os.path.getsize(save_path) != info.file_size:
    os.remove(save_path)
    raise RuntimeError(f"Corrupted download of [{member}]")


def extract_zip(src: str, dst: Optional[str] = None) -> None:
  """Extract a zip file.

  Args:
    src: Path to the zip file.
    dst: Directory to extract into. Defaults to a directory next to the zip
      file, named after it without the `.zip` extension.

  Returns:
    None.
  """
  dst_path = dst
  if dst_path is None:
    dir_name = os.path.basename(src).replace(".zip", "")
    dst_path = os.path.join(os.path.dirname(src), dir_name)

  with zipfile.ZipFile(src, 'r') as zip_ref:
    zip_ref.extractall(dst_path)


################################################################################
# EUROC DATASET
################################################################################

# The EuRoC dataset is on the ETH Research Collection
# (https://doi.org/10.3929/ethz-b-000690084) as one zip file per environment.
# The sequences are in them as `<environment>/<sequence>/<sequence>.zip` (and
# `.bag`), the same paths as on the former server.
EUROC_URL = "https://www.research-collection.ethz.ch/server/api/core/bitstreams"
EUROC_ARCHIVES: Dict[str, str] = {
    "calibration_datasets": "5732e864-10f1-49e7-befb-669ee29ff770",
    "machine_hall": "7b2419c1-62b5-4714-b7f8-485e5fe3e5fe",
    "vicon_room1": "02ecda9a-298f-498b-970c-b7c44334d880",
    "vicon_room2": "ea12bc01-3677-4b4c-853d-87c7870b8c44",
}


def download_euroc_file(path: str, save_dir: str) -> str:
  """Download a file of the EuRoC dataset out of its environment zip file.

  Args:
    path: Path of the file in the dataset, e.g.
      `machine_hall/MH_01_easy/MH_01_easy.zip`.
    save_dir: Directory to save the file in, it must already exist.

  Returns:
    The path of the downloaded file, `save_dir/<basename of path>`.
  """
  environment = path.split("/")[0]
  url = f"{EUROC_URL}/{EUROC_ARCHIVES[environment]}/content"
  save_path = os.path.join(save_dir, os.path.basename(path))
  download_zip_member(url, path, save_path)
  return save_path


def euroc_name(path: str) -> str:
  """Get the name of a EuRoC sequence from its zip or bag path.

  Args:
    path: Path of the sequence, e.g. `machine_hall/MH_01_easy/MH_01_easy.zip`.

  Returns:
    The name without the extension and without the `_easy`, `_medium` and
    `_difficult` tags, e.g. `MH_01`.
  """
  name = os.path.basename(path)
  for ext in (".zip", ".bag"):
    name = name.replace(ext, "")
  for tag in ("_easy", "_medium", "_difficult"):
    name = name.replace(tag, "")
  return name


def select_euroc(paths: List[str], names: Optional[List[str]]) -> List[str]:
  """Select the EuRoC sequences with the given names.

  Args:
    paths: Paths of the sequences.
    names: Names of the sequences to select, e.g. `["imu_april", "MH_01"]`.
      Selects all of them if None.

  Returns:
    The selected paths.

  Raises:
    ValueError: If a name is not one of the sequences.
  """
  if names is None:
    return paths

  valid = {euroc_name(path) for path in paths}
  unknown = sorted(set(names) - valid)
  if unknown:
    raise ValueError(f"Unknown sequence {unknown}, choose from {sorted(valid)}")
  return [path for path in paths if euroc_name(path) in names]


def download_euroc_sequences(dst_dir: str,
                             sequences: Optional[List[str]] = None) -> None:
  """Download the EuRoC MAV sequences as zip files and extract them.

  The zip files are saved in `<dst_dir>/euroc/archive`, and each sequence is
  extracted into `<dst_dir>/euroc/<name>`, where the name has the `_easy`,
  `_medium` and `_difficult` tags removed, e.g. `MH_01`.

  Args:
    dst_dir: Directory to download the dataset into.
    sequences: Names of the sequences to download, e.g. `["imu_april"]`.
      Downloads all of them if None.

  Returns:
    None.

  Raises:
    ValueError: If a name is not one of the sequences.
  """
  seqs = [
      "calibration_datasets/cam_april/cam_april.zip",
      "calibration_datasets/cam_checkerboard/cam_checkerboard.zip",
      "calibration_datasets/imu_april/imu_april.zip",
      "machine_hall/MH_01_easy/MH_01_easy.zip",
      "machine_hall/MH_02_easy/MH_02_easy.zip",
      "machine_hall/MH_03_medium/MH_03_medium.zip",
      "machine_hall/MH_04_difficult/MH_04_difficult.zip",
      "machine_hall/MH_05_difficult/MH_05_difficult.zip",
      "vicon_room1/V1_01_easy/V1_01_easy.zip",
      "vicon_room1/V1_02_medium/V1_02_medium.zip",
      "vicon_room1/V1_03_difficult/V1_03_difficult.zip",
      "vicon_room2/V2_01_easy/V2_01_easy.zip",
      "vicon_room2/V2_02_medium/V2_02_medium.zip",
      "vicon_room2/V2_03_difficult/V2_03_difficult.zip",
  ]
  seqs = select_euroc(seqs, sequences)

  # Make destination folder if it doesn't exist already
  ds_path = os.path.join(dst_dir, "euroc")
  archive_path = os.path.join(ds_path, "archive")
  os.makedirs(ds_path, exist_ok=True)
  os.makedirs(archive_path, exist_ok=True)

  # Download sequences
  for seq in seqs:
    # Download
    zip_path = download_euroc_file(seq, archive_path)

    # Create sequence directory
    seq_name = euroc_name(seq)
    seq_dir = os.path.join(ds_path, seq_name)
    os.makedirs(seq_dir, exist_ok=True)

    # Extract sequence into directory
    extract_zip(zip_path, seq_dir)


def download_euroc_rosbags(dst_dir: str,
                           sequences: Optional[List[str]] = None) -> None:
  """Download the EuRoC MAV ROS bags.

  The bags are saved in `<dst_dir>/euroc`, renamed without the `_easy`,
  `_medium` and `_difficult` tags, e.g. `MH_01.bag`.

  Args:
    dst_dir: Directory to download the dataset into.
    sequences: Names of the sequences to download, e.g. `["MH_01"]`. Downloads
      all of them if None. The calibration sequences have no ROS bag.

  Returns:
    None.

  Raises:
    ValueError: If a name is not one of the sequences with a ROS bag.
  """
  bags = [
      "machine_hall/MH_01_easy/MH_01_easy.bag",
      "machine_hall/MH_02_easy/MH_02_easy.bag",
      "machine_hall/MH_03_medium/MH_03_medium.bag",
      "machine_hall/MH_04_difficult/MH_04_difficult.bag",
      "machine_hall/MH_05_difficult/MH_05_difficult.bag",
      "vicon_room1/V1_01_easy/V1_01_easy.bag",
      "vicon_room1/V1_02_medium/V1_02_medium.bag",
      "vicon_room1/V1_03_difficult/V1_03_difficult.bag",
      "vicon_room2/V2_01_easy/V2_01_easy.bag",
      "vicon_room2/V2_02_medium/V2_02_medium.bag",
      "vicon_room2/V2_03_difficult/V2_03_difficult.bag",
  ]
  bags = select_euroc(bags, sequences)

  # Make destination folder if it doesn't exist already
  ds_path = os.path.join(dst_dir, "euroc")
  os.makedirs(ds_path, exist_ok=True)

  # Download sequences
  for bag in bags:
    # Download
    old_bag_path = download_euroc_file(bag, ds_path)

    # Rename bag file without the easy, medium and difficult tags
    new_bag_path = os.path.join(ds_path, euroc_name(bag) + ".bag")
    os.rename(old_bag_path, new_bag_path)


################################################################################
# KITTI ODOMETRY DATASET
################################################################################


def download_kitti_odometry(dst_dir: str) -> None:
  """Download the KITTI Odometry dataset and extract it.

  The calibration, grayscale images and poses zip files are downloaded and
  extracted into `<dst_dir>/kitti_odometry`.

  Args:
    dst_dir: Directory to download the dataset into.

  Returns:
    None.
  """
  kitti_url = "https://s3.eu-central-1.amazonaws.com/avg-kitti"
  sequences = [
      "data_odometry_calib.zip", "data_odometry_gray.zip",
      "data_odometry_poses.zip"
  ]

  # Make destination folder if it doesn't exist already
  ds_path = os.path.join(dst_dir, "kitti_odometry")
  os.makedirs(ds_path, exist_ok=True)

  # Download sequence
  for seq in sequences:
    download(f"{kitti_url}/{seq}", ds_path)
    extract_zip(f"{ds_path}/{seq}", ds_path)


################################################################################
# KITTI RAW DATASET
################################################################################


def download_kitti_raw(dst_dir: str) -> None:
  """Download the KITTI Raw dataset and extract it.

  The calibration files, the synchronized drives and the extracted drives used
  for calibration are downloaded and extracted into `<dst_dir>/kitti_raw`.

  Args:
    dst_dir: Directory to download the dataset into.

  Returns:
    None.
  """
  kitti_url = "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data"
  sequences = [
      "2011_09_26_calib.zip", "2011_09_26_drive_0001", "2011_09_26_drive_0002",
      "2011_09_26_drive_0005", "2011_09_26_drive_0009", "2011_09_26_drive_0011",
      "2011_09_26_drive_0013", "2011_09_26_drive_0014", "2011_09_26_drive_0015",
      "2011_09_26_drive_0017", "2011_09_26_drive_0018", "2011_09_26_drive_0019",
      "2011_09_26_drive_0020", "2011_09_26_drive_0022", "2011_09_26_drive_0023",
      "2011_09_26_drive_0027", "2011_09_26_drive_0028", "2011_09_26_drive_0029",
      "2011_09_26_drive_0032", "2011_09_26_drive_0035", "2011_09_26_drive_0036",
      "2011_09_26_drive_0039", "2011_09_26_drive_0046", "2011_09_26_drive_0048",
      "2011_09_26_drive_0051", "2011_09_26_drive_0052", "2011_09_26_drive_0056",
      "2011_09_26_drive_0057", "2011_09_26_drive_0059", "2011_09_26_drive_0060",
      "2011_09_26_drive_0061", "2011_09_26_drive_0064", "2011_09_26_drive_0070",
      "2011_09_26_drive_0079", "2011_09_26_drive_0084", "2011_09_26_drive_0086",
      "2011_09_26_drive_0087", "2011_09_26_drive_0091", "2011_09_26_drive_0093",
      "2011_09_26_drive_0095", "2011_09_26_drive_0096", "2011_09_26_drive_0101",
      "2011_09_26_drive_0104", "2011_09_26_drive_0106", "2011_09_26_drive_0113",
      "2011_09_26_drive_0117", "2011_09_26_drive_0119", "2011_09_28_calib.zip",
      "2011_09_28_drive_0001", "2011_09_28_drive_0002", "2011_09_28_drive_0016",
      "2011_09_28_drive_0021", "2011_09_28_drive_0034", "2011_09_28_drive_0035",
      "2011_09_28_drive_0037", "2011_09_28_drive_0038", "2011_09_28_drive_0039",
      "2011_09_28_drive_0043", "2011_09_28_drive_0045", "2011_09_28_drive_0047",
      "2011_09_28_drive_0053", "2011_09_28_drive_0054", "2011_09_28_drive_0057",
      "2011_09_28_drive_0065", "2011_09_28_drive_0066", "2011_09_28_drive_0068",
      "2011_09_28_drive_0070", "2011_09_28_drive_0071", "2011_09_28_drive_0075",
      "2011_09_28_drive_0077", "2011_09_28_drive_0078", "2011_09_28_drive_0080",
      "2011_09_28_drive_0082", "2011_09_28_drive_0086", "2011_09_28_drive_0087",
      "2011_09_28_drive_0089", "2011_09_28_drive_0090", "2011_09_28_drive_0094",
      "2011_09_28_drive_0095", "2011_09_28_drive_0096", "2011_09_28_drive_0098",
      "2011_09_28_drive_0100", "2011_09_28_drive_0102", "2011_09_28_drive_0103",
      "2011_09_28_drive_0104", "2011_09_28_drive_0106", "2011_09_28_drive_0108",
      "2011_09_28_drive_0110", "2011_09_28_drive_0113", "2011_09_28_drive_0117",
      "2011_09_28_drive_0119", "2011_09_28_drive_0121", "2011_09_28_drive_0122",
      "2011_09_28_drive_0125", "2011_09_28_drive_0126", "2011_09_28_drive_0128",
      "2011_09_28_drive_0132", "2011_09_28_drive_0134", "2011_09_28_drive_0135",
      "2011_09_28_drive_0136", "2011_09_28_drive_0138", "2011_09_28_drive_0141",
      "2011_09_28_drive_0143", "2011_09_28_drive_0145", "2011_09_28_drive_0146",
      "2011_09_28_drive_0149", "2011_09_28_drive_0153", "2011_09_28_drive_0154",
      "2011_09_28_drive_0155", "2011_09_28_drive_0156", "2011_09_28_drive_0160",
      "2011_09_28_drive_0161", "2011_09_28_drive_0162", "2011_09_28_drive_0165",
      "2011_09_28_drive_0166", "2011_09_28_drive_0167", "2011_09_28_drive_0168",
      "2011_09_28_drive_0171", "2011_09_28_drive_0174", "2011_09_28_drive_0177",
      "2011_09_28_drive_0179", "2011_09_28_drive_0183", "2011_09_28_drive_0184",
      "2011_09_28_drive_0185", "2011_09_28_drive_0186", "2011_09_28_drive_0187",
      "2011_09_28_drive_0191", "2011_09_28_drive_0192", "2011_09_28_drive_0195",
      "2011_09_28_drive_0198", "2011_09_28_drive_0199", "2011_09_28_drive_0201",
      "2011_09_28_drive_0204", "2011_09_28_drive_0205", "2011_09_28_drive_0208",
      "2011_09_28_drive_0209", "2011_09_28_drive_0214", "2011_09_28_drive_0216",
      "2011_09_28_drive_0220", "2011_09_28_drive_0222", "2011_09_28_drive_0225",
      "2011_09_29_calib.zip", "2011_09_29_drive_0004", "2011_09_29_drive_0026",
      "2011_09_29_drive_0071", "2011_09_29_drive_0108", "2011_09_30_calib.zip",
      "2011_09_30_drive_0016", "2011_09_30_drive_0018", "2011_09_30_drive_0020",
      "2011_09_30_drive_0027", "2011_09_30_drive_0028", "2011_09_30_drive_0033",
      "2011_09_30_drive_0034", "2011_09_30_drive_0072", "2011_10_03_calib.zip",
      "2011_10_03_drive_0027", "2011_10_03_drive_0034", "2011_10_03_drive_0042",
      "2011_10_03_drive_0047", "2011_10_03_drive_0058"
  ]

  calib_sequences = [
    f"{kitti_url}/2011_09_26_drive_0119/2011_09_26_drive_0119_extract.zip",
    f"{kitti_url}/2011_09_28_drive_0225/2011_09_28_drive_0225_extract.zip",
    f"{kitti_url}/2011_09_29_drive_0108/2011_09_29_drive_0108_extract.zip",
    f"{kitti_url}/2011_09_30_drive_0072/2011_09_30_drive_0072_extract.zip",
    f"{kitti_url}/2011_10_03_drive_0058/2011_10_03_drive_0058_extract.zip",
  ]

  # Make destination folder if it doesn't exist already
  ds_path = os.path.join(dst_dir, "kitti_raw")
  os.makedirs(ds_path, exist_ok=True)

  # Download sequences
  for seq in sequences:
    # Download
    url_path = seq if seq[-4:] == ".zip" else f"{seq}/{seq}_sync.zip"
    download(f"{kitti_url}/{url_path}", ds_path)

    # Extract zip file
    zip_file = os.path.basename(url_path)
    extract_zip(f"{ds_path}/{zip_file}", ds_path)

  # Download calib seqeunces
  for url_path in calib_sequences:
    # Download
    download(url_path, ds_path)

    # Extract zip file
    zip_file = os.path.basename(url_path)
    extract_zip(f"{ds_path}/{zip_file}", ds_path)


################################################################################
# COMMAND LINE
################################################################################

DATASETS: Dict[str, str] = {
    "euroc": "EuRoC MAV dataset",
    "kitti-odom": "KITTI Odometry dataset",
    "kitti-raw": "KITTI Raw dataset",
}


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
  """Parse the command line arguments.

  Args:
    argv: Arguments to parse. Defaults to `sys.argv[1:]`.

  Returns:
    The parsed arguments, with the attributes `dataset`, `dst_dir`, `format`
    and `sequence`.
  """
  parser = argparse.ArgumentParser(
      description="Download the EuRoC MAV, KITTI Odometry or KITTI Raw dataset")
  parser.add_argument("-s",
                      "--dataset",
                      required=True,
                      choices=DATASETS,
                      help=", ".join(f"{k}: {v}" for k, v in DATASETS.items()))
  parser.add_argument("-d",
                      "--dst-dir",
                      default="/data",
                      help="directory to download into (default: /data)")
  parser.add_argument("-f",
                      "--format",
                      choices=["sequences", "rosbags"],
                      default="sequences",
                      help="euroc only, download the sequences as zip files "
                      "or as ROS bags (default: sequences)")
  parser.add_argument("-q",
                      "--sequence",
                      nargs="+",
                      metavar="NAME",
                      help="euroc only, names of the sequences to download, "
                      "e.g. imu_april MH_01 (default: all of them)")
  return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
  """Download the dataset chosen on the command line.

  Args:
    argv: Arguments to parse. Defaults to `sys.argv[1:]`.

  Returns:
    Exit code, 0 on success and 2 if the arguments are not valid.
  """
  args = parse_args(argv)
  if args.format != "sequences" and args.dataset != "euroc":
    print("error: --format is only for euroc", file=sys.stderr)
    return 2
  if args.sequence is not None and args.dataset != "euroc":
    print("error: --sequence is only for euroc", file=sys.stderr)
    return 2

  try:
    if args.dataset == "euroc" and args.format == "rosbags":
      download_euroc_rosbags(args.dst_dir, args.sequence)
    elif args.dataset == "euroc":
      download_euroc_sequences(args.dst_dir, args.sequence)
    elif args.dataset == "kitti-odom":
      download_kitti_odometry(args.dst_dir)
    elif args.dataset == "kitti-raw":
      download_kitti_raw(args.dst_dir)
  except ValueError as e:
    print(f"error: {e}", file=sys.stderr)
    return 2
  return 0


if __name__ == "__main__":
  sys.exit(main())
