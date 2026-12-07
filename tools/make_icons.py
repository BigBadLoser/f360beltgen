"""Generate the toolbar icons (pure Python, no dependencies).

    python tools/make_icons.py
"""

import math
import os
import struct
import zlib

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "BeltGen",
                   "resources", "BeltOnPath")


def png(path, w, h, rgba):
    raw = b"".join(b"\x00" + bytes(rgba[y * w * 4:(y + 1) * w * 4]) for y in range(h))

    def chunk(t, d):
        c = struct.pack(">I", len(d)) + t + d
        return c + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)

    data = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    with open(path, "wb") as f:
        f.write(data)


def stadium_sd(x, y, cx1, cx2, cy, r):
    """Signed distance to a stadium centre-line (distance to the loop curve)."""
    if x < cx1:
        return math.hypot(x - cx1, y - cy) - r
    if x > cx2:
        return math.hypot(x - cx2, y - cy) - r
    return abs(y - cy) - r


def shade(u, v):
    """Coverage in [0,1] for icon-space point (u, v) in [0,1]^2."""
    cx1, cx2, cy, r = 0.30, 0.70, 0.5, 0.22
    band = 0.055
    d = stadium_sd(u, v, cx1, cx2, cy, r)
    inside = abs(d) <= band
    # Teeth: small bumps on the inner side, every ~0.085 along the loop.
    if -band - 0.06 <= d < -band:
        if cx1 <= u <= cx2:
            s = u
        else:
            c = cx1 if u < cx1 else cx2
            s = math.atan2(v - cy, u - c) * r
        if (s / 0.085) % 1.0 < 0.5:
            inside = True
    # Pulleys.
    for c in (cx1, cx2):
        if math.hypot(u - c, v - cy) < 0.09:
            inside = True
    return 1.0 if inside else 0.0


def render(size, color):
    ss = 4
    buf = bytearray()
    for y in range(size):
        for x in range(size):
            acc = 0.0
            for j in range(ss):
                for i in range(ss):
                    acc += shade((x + (i + 0.5) / ss) / size, (y + (j + 0.5) / ss) / size)
            a = int(round(255 * acc / (ss * ss)))
            buf += bytes((color[0], color[1], color[2], a))
    return buf


def main():
    os.makedirs(OUT, exist_ok=True)
    for size in (16, 32, 64):
        png(os.path.join(OUT, "%dx%d.png" % (size, size)), size, size, render(size, (40, 40, 40)))
        png(os.path.join(OUT, "%dx%d-dark.png" % (size, size)), size, size,
            render(size, (220, 220, 220)))
    # @2x variants used on high-DPI displays.
    png(os.path.join(OUT, "16x16@2x.png"), 32, 32, render(32, (40, 40, 40)))
    png(os.path.join(OUT, "32x32@2x.png"), 64, 64, render(64, (40, 40, 40)))
    print("icons written to", os.path.normpath(OUT))


if __name__ == "__main__":
    main()
