"""Reader/writer for raw mapper recordings (*.rec), written by the Android app (Recorder.java).
The C++ tools read the same format (mapping/native/live_common.hpp).

    python3 mapping/rec.py examples/live-20261020-192954.rec     # summary (needs numpy)

Layout: one UTF-8 JSON header line ending in '\\n', then binary records, big-endian
(Java DataOutputStream), each starting with a one-byte tag:

  'F'  frame:   int64 t_ns, int32 exposure_ns, int32 iso, int32 n, n * 6 float32
                [x, y, r, cr, cb, peak] per spot (image pixels, chroma 128 = grey, peak luma)
  'G'  gyro:    int64 t_ns, 3 float32 (rad/s, device axes)
  'Q'  gravity-referenced orientation: int64 t_ns, 4 float32 quaternion w x y z (device -> world)
  'C'  text:    int64 t_ns, int16 len, len bytes UTF-8 (commands sent / replies, for the log)

Header keys: width, height, focal (px), round ("live"), hz (code slots per second),
level, threshold, exposure_ns, iso, ts_source (1 = camera timestamps share the sensor clock),
host (the controller), chains ("pin:count,..."), calibration {..., colour {r, g, b, grey}}
(the colour model the app learned) and config (the live::Config the engine was given:
n_leds, chains, codes, code_index, code_hz, max_lit, focal_px, walk_mode, ...).
"""
import json
import struct

import numpy as np

SPOT = 6


class Recording:
    def __init__(self, header, frames, gyro, quat, texts):
        self.header = header
        self.frames = frames      # list of (t_s, exposure_s, iso, spots[n, 6])
        self.gyro = gyro          # [m, 4] t_s, wx, wy, wz
        self.quat = quat          # [m, 5] t_s, w, x, y, z
        self.texts = texts        # list of (t_s, str)


def read(path):
    data = open(path, "rb").read()
    nl = data.index(b"\n")
    header = json.loads(data[:nl])
    pos = nl + 1
    frames, gyro, quat, texts = [], [], [], []
    n_data = len(data)
    while pos < n_data:
        tag = data[pos:pos + 1]
        pos += 1
        try:
            if tag == b"F":
                t, e, iso, n = struct.unpack_from(">qiii", data, pos)
                pos += 20
                spots = np.frombuffer(data, ">f4", n * SPOT, pos).astype(np.float64).reshape(n, SPOT)
                pos += 4 * SPOT * n
                frames.append((t * 1e-9, e * 1e-9, iso, spots))
            elif tag == b"G":
                t, a, b, c = struct.unpack_from(">qfff", data, pos)
                pos += 20
                gyro.append((t * 1e-9, a, b, c))
            elif tag == b"Q":
                t, w, x, y, z = struct.unpack_from(">qffff", data, pos)
                pos += 24
                quat.append((t * 1e-9, w, x, y, z))
            elif tag == b"C":
                t, ln = struct.unpack_from(">qh", data, pos)
                pos += 10
                texts.append((t * 1e-9, data[pos:pos + ln].decode("utf-8", "replace")))
                pos += ln
            else:
                raise ValueError(f"bad tag {tag!r} at {pos - 1}")
        except struct.error:
            break  # truncated last record (app killed while writing)
    return Recording(header, frames, np.array(gyro).reshape(-1, 4), np.array(quat).reshape(-1, 5), texts)


class Writer:
    def __init__(self, path, header):
        self.f = open(path, "wb")
        self.f.write(json.dumps(header).encode() + b"\n")

    def frame(self, t, exposure, iso, spots):
        spots = np.asarray(spots, dtype=">f4").reshape(-1, SPOT)
        self.f.write(b"F" + struct.pack(">qiii", int(round(t * 1e9)), int(exposure * 1e9), iso, len(spots)))
        self.f.write(spots.tobytes())

    def gyro(self, t, w):
        self.f.write(b"G" + struct.pack(">qfff", int(round(t * 1e9)), *w))

    def quat(self, t, q):
        self.f.write(b"Q" + struct.pack(">qffff", int(round(t * 1e9)), *q))

    def text(self, t, s):
        b = s.encode()
        self.f.write(b"C" + struct.pack(">qh", int(round(t * 1e9)), len(b)) + b)

    def close(self):
        self.f.close()


if __name__ == "__main__":
    import sys

    for path in sys.argv[1:]:
        r = read(path)
        h = r.header
        dur = r.frames[-1][0] - r.frames[0][0] if r.frames else 0
        spots = sum(len(f[3]) for f in r.frames) / max(len(r.frames), 1)
        print(f"{path}: {h.get('width')}x{h.get('height')}, focal {h.get('focal', 0):.0f} px, "
              f"{len(r.frames)} frames over {dur:.1f} s ({spots:.0f} spots/frame), "
              f"{len(r.gyro)} gyro, {len(r.quat)} orientation, {len(r.texts)} text records")
