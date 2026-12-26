"""Read the messages of a ROS1 bag (v2.0), uncompressed, bz2 or lz4 chunks."""
import bz2
import struct


def _fields(header):
    fields, i = {}, 0
    while i < len(header):
        n = struct.unpack_from("<I", header, i)[0]
        k, v = header[i + 4:i + 4 + n].split(b"=", 1)
        fields[k.decode()] = v
        i += 4 + n
    return fields


def _records(buf, i=0):
    while i + 4 <= len(buf):
        hlen = struct.unpack_from("<I", buf, i)[0]
        header = _fields(buf[i + 4:i + 4 + hlen])
        i += 4 + hlen
        dlen = struct.unpack_from("<I", buf, i)[0]
        data = buf[i + 4:i + 4 + dlen]
        i += 4 + dlen
        yield header, data


def messages(path, topic):
    """Yield (time [ns], data) of the messages of `topic`"""
    with open(path, "rb") as f:
        assert f.readline().startswith(b"#ROSBAG V2.0")
        buf = f.read()
    conns = {}
    for header, data in _records(buf):
        op = header["op"][0]
        if op == 0x07:  # Connection
            conns[struct.unpack("<I", header["conn"])[0]] = header["topic"].decode()
        elif op == 0x05:  # Chunk
            comp = header["compression"].decode()
            if comp == "bz2":
                data = bz2.decompress(data)
            elif comp == "lz4":
                import lz4.frame
                data = lz4.frame.decompress(data)
            for h, d in _records(data):
                hop = h["op"][0]
                if hop == 0x07:
                    conns[struct.unpack("<I", h["conn"])[0]] = h["topic"].decode()
                elif hop == 0x02 and conns.get(struct.unpack("<I", h["conn"])[0]) == topic:
                    sec, nsec = struct.unpack("<II", h["time"])
                    yield sec * 1000000000 + nsec, d


def topics(path):
    with open(path, "rb") as f:
        f.readline()
        buf = f.read()
    found = {}
    for header, data in _records(buf):
        if header["op"][0] == 0x07:
            found[header["topic"].decode()] = _fields(data).get("type", b"").decode()
    return found


def pointcloud2(data):
    """The fields and the points of a sensor_msgs/PointCloud2 message"""
    import numpy as np

    i = 4 + 8  # seq, stamp
    stamp = struct.unpack_from("<II", data, 4)
    n = struct.unpack_from("<I", data, i)[0]
    i += 4 + n  # frame_id
    height, width = struct.unpack_from("<II", data, i)
    i += 8
    nfields = struct.unpack_from("<I", data, i)[0]
    i += 4
    fields = []
    for _ in range(nfields):
        n = struct.unpack_from("<I", data, i)[0]
        name = data[i + 4:i + 4 + n].decode()
        i += 4 + n
        offset, dtype, count = struct.unpack_from("<IBI", data, i)
        i += 9
        fields.append((name, offset, dtype, count))
    i += 1  # is_bigendian
    point_step, row_step = struct.unpack_from("<II", data, i)
    i += 8
    n = struct.unpack_from("<I", data, i)[0]
    raw = data[i + 4:i + 4 + n]
    types = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    dt = np.dtype({"names": [f[0] for f in fields],
                   "formats": ["<" + types[f[2]] for f in fields],
                   "offsets": [f[1] for f in fields],
                   "itemsize": point_step})
    pts = np.frombuffer(raw, dtype=dt, count=height * width)
    return stamp[0] * 1000000000 + stamp[1], fields, pts
