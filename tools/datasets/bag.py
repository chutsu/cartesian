"""Read the messages of a ROS 2 sqlite bag, CDR little endian."""
import sqlite3
import struct
import sys


class Cdr:
    def __init__(self, data):
        self.b = data
        self.o = 4  # Encapsulation header

    def align(self, n):
        r = (self.o - 4) % n
        if r:
            self.o += n - r

    def u8(self):
        v = self.b[self.o]
        self.o += 1
        return v

    def u32(self):
        self.align(4)
        v = struct.unpack_from("<I", self.b, self.o)[0]
        self.o += 4
        return v

    def i32(self):
        self.align(4)
        v = struct.unpack_from("<i", self.b, self.o)[0]
        self.o += 4
        return v

    def f64(self):
        self.align(8)
        v = struct.unpack_from("<d", self.b, self.o)[0]
        self.o += 8
        return v

    def string(self):
        n = self.u32()
        s = self.b[self.o:self.o + n - 1].decode()
        self.o += n
        return s

    def raw(self, n):
        v = self.b[self.o:self.o + n]
        self.o += n
        return v

    def header(self):
        sec = self.i32()
        nsec = self.u32()
        frame = self.string()
        return sec * 1000000000 + nsec, frame


def messages(db, topic):
    con = sqlite3.connect(db)
    tid = con.execute("SELECT id FROM topics WHERE name=?", (topic,)).fetchone()[0]
    q = "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp"
    for ts, data in con.execute(q, (tid,)):
        yield ts, Cdr(bytes(data))


def image(c):
    stamp, frame = c.header()
    h = c.u32()
    w = c.u32()
    enc = c.string()
    c.u8()
    step = c.u32()
    n = c.u32()
    return stamp, h, w, enc, step, c.raw(n)


def camera_info(c):
    stamp, frame = c.header()
    h = c.u32()
    w = c.u32()
    model = c.string()
    nd = c.u32()
    d = [c.f64() for _ in range(nd)]
    k = [c.f64() for _ in range(9)]
    return stamp, h, w, model, d, k


def pointcloud2(c):
    """The fields and the points of a sensor_msgs/msg/PointCloud2, CDR"""
    import numpy as np

    stamp, frame = c.header()
    height = c.u32()
    width = c.u32()
    fields = []
    for _ in range(c.u32()):
        name = c.string()
        offset = c.u32()
        dtype = c.u8()
        count = c.u32()
        fields.append((name, offset, dtype, count))
    c.u8()  # is_bigendian
    point_step = c.u32()
    c.u32()  # row_step
    n = c.u32()
    raw = c.raw(n)
    types = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    dt = np.dtype({"names": [f[0] for f in fields],
                   "formats": ["<" + types[f[2]] for f in fields],
                   "offsets": [f[1] for f in fields],
                   "itemsize": point_step})
    return stamp, fields, np.frombuffer(raw, dtype=dt, count=height * width)
