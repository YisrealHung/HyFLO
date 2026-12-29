#!/usr/bin/env python3
"""Minimal pure-Python reader for ROS 1 bag files (format 2.0), no ROS needed.

Supports uncompressed and bz2 chunks (lz4 if the 'lz4' module is installed).
Only what the HyFLO tools need: list connections, iterate messages, and
decode sensor_msgs/LaserScan, nav_msgs/Odometry, sensor_msgs/Imu and
tf2_msgs/TFMessage (tf/tfMessage).

usage: ros1bag.py file.bag            # prints topics, types, counts, time span
"""
import bz2
import struct
import sys

OP_MSG, OP_BAGHDR, OP_INDEX, OP_CHUNK, OP_CHUNKINFO, OP_CONN = 2, 3, 4, 5, 6, 7


def _fields(buf):
    out, i = {}, 0
    while i < len(buf):
        n = struct.unpack_from("<I", buf, i)[0]
        i += 4
        k, _, v = buf[i:i + n].partition(b"=")
        out[k.decode()] = v
        i += n
    return out


def _records(buf):
    i = 0
    while i + 4 <= len(buf):
        hl = struct.unpack_from("<I", buf, i)[0]
        i += 4
        hdr = _fields(buf[i:i + hl])
        i += hl
        dl = struct.unpack_from("<I", buf, i)[0]
        i += 4
        yield hdr, buf[i:i + dl]
        i += dl


class Bag:
    def __init__(self, path):
        self.path = path
        self.conns = {}  # id -> dict(topic, type, md5, definition)
        with open(path, "rb") as f:
            if f.readline() != b"#ROSBAG V2.0\n":
                raise ValueError("not a ROS 1 bag v2.0")
            self.raw = f.read()
        self.compression = set()

    def _chunks(self):
        for hdr, data in _records(self.raw):
            op = hdr["op"][0]
            if op == OP_CONN:
                self._add_conn(hdr, data)
            elif op == OP_CHUNK:
                comp = hdr["compression"].decode()
                self.compression.add(comp)
                if comp == "bz2":
                    data = bz2.decompress(data)
                elif comp == "lz4":
                    import lz4.frame  # type: ignore
                    data = lz4.frame.decompress(data)
                elif comp != "none":
                    raise ValueError("unknown compression " + comp)
                yield data

    def _add_conn(self, hdr, data):
        cid = struct.unpack("<I", hdr["conn"])[0]
        if cid in self.conns:
            return
        d = _fields(data)
        self.conns[cid] = {"topic": hdr["topic"].decode(), "type": d["type"].decode(),
                           "md5": d["md5sum"].decode(), "definition": d.get("message_definition", b"").decode()}

    def messages(self, topics=None):
        """Yield (topic, type, t_seconds, raw_bytes) in file order (time-ordered within a chunk)."""
        for chunk in self._chunks():
            for hdr, data in _records(chunk):
                op = hdr["op"][0]
                if op == OP_CONN:
                    self._add_conn(hdr, data)
                elif op == OP_MSG:
                    c = self.conns[struct.unpack("<I", hdr["conn"])[0]]
                    if topics is None or c["topic"] in topics:
                        sec, nsec = struct.unpack("<II", hdr["time"])
                        yield c["topic"], c["type"], sec + nsec * 1e-9, data

    def summary(self):
        cnt, t0, t1 = {}, {}, {}
        for topic, typ, t, _ in self.messages():
            k = (topic, typ)
            cnt[k] = cnt.get(k, 0) + 1
            t0[k] = min(t0.get(k, t), t)
            t1[k] = max(t1.get(k, t), t)
        return cnt, t0, t1


# ---- ROS 1 deserialization (little endian) ---------------------------------

class _R:
    def __init__(self, b):
        self.b, self.i = b, 0

    def u32(self):
        v = struct.unpack_from("<I", self.b, self.i)[0]
        self.i += 4
        return v

    def f32(self):
        v = struct.unpack_from("<f", self.b, self.i)[0]
        self.i += 4
        return v

    def f64(self):
        v = struct.unpack_from("<d", self.b, self.i)[0]
        self.i += 8
        return v

    def string(self):
        n = self.u32()
        s = self.b[self.i:self.i + n].decode(errors="replace")
        self.i += n
        return s

    def time(self):
        s, n = struct.unpack_from("<II", self.b, self.i)
        self.i += 8
        return s + n * 1e-9

    def header(self):
        self.u32()  # seq
        return {"stamp": self.time(), "frame_id": self.string()}

    def f64s(self, n):
        v = struct.unpack_from("<%dd" % n, self.b, self.i)
        self.i += 8 * n
        return list(v)

    def f32s(self, n):
        v = struct.unpack_from("<%df" % n, self.b, self.i)
        self.i += 4 * n
        return list(v)


def decode_laserscan(b):
    r = _R(b)
    h = r.header()
    m = {"header": h, "angle_min": r.f32(), "angle_max": r.f32(), "angle_increment": r.f32(),
         "time_increment": r.f32(), "scan_time": r.f32(), "range_min": r.f32(), "range_max": r.f32()}
    m["ranges"] = r.f32s(r.u32())
    m["intensities"] = r.f32s(r.u32())
    return m


def _pose(r):
    return {"p": r.f64s(3), "q": r.f64s(4)}


def decode_odometry(b):
    r = _R(b)
    h = r.header()
    child = r.string()
    pose = _pose(r)
    pcov = r.f64s(36)
    lin, ang = r.f64s(3), r.f64s(3)
    return {"header": h, "child_frame_id": child, "pose": pose, "pose_cov": pcov,
            "linear": lin, "angular": ang, "twist_cov": r.f64s(36)}


def decode_imu(b):
    r = _R(b)
    h = r.header()
    q = r.f64s(4)
    qc = r.f64s(9)
    w = r.f64s(3)
    wc = r.f64s(9)
    a = r.f64s(3)
    return {"header": h, "orientation": q, "orientation_cov": qc, "angular_velocity": w,
            "angular_velocity_cov": wc, "linear_acceleration": a}


def decode_tf(b):
    r = _R(b)
    out = []
    for _ in range(r.u32()):
        h = r.header()
        child = r.string()
        t = r.f64s(3)
        q = r.f64s(4)
        out.append({"header": h, "child_frame_id": child, "t": t, "q": q})
    return out


if __name__ == "__main__":
    bag = Bag(sys.argv[1])
    cnt, t0, t1 = bag.summary()
    print("compression:", ",".join(sorted(bag.compression)))
    for (topic, typ), n in sorted(cnt.items()):
        dur = t1[(topic, typ)] - t0[(topic, typ)]
        print("%-32s %-34s %7d msgs  %7.1f s  %6.1f Hz" % (topic, typ, n, dur, (n - 1) / dur if dur > 0 else 0))
    allt0, allt1 = min(t0.values()), max(t1.values())
    print("span: %.3f .. %.3f  (%.1f s)" % (allt0, allt1, allt1 - allt0))
