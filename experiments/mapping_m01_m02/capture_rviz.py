#!/usr/bin/env python3
"""Capture RViz2 window screenshot on DISPLAY=:0 via xwd + Pillow (no ImageMagick needed)."""
import os
import re
import struct
import subprocess
import sys
from pathlib import Path
from PIL import Image


def find_rviz_window():
    env = dict(os.environ, DISPLAY=os.environ.get("DISPLAY", ":0"))
    out = subprocess.check_output(["xwininfo", "-root", "-tree"], env=env, text=True)
    candidates = []
    for line in out.splitlines():
        if "rviz" in line.lower():
            m = re.search(r"(0x[0-9a-fA-F]+)\s+\"([^\"]*)\".*?(\d+)x(\d+)\+", line)
            if m:
                wid, title, w, h = m.group(1), m.group(2), int(m.group(3)), int(m.group(4))
                if w >= 200 and h >= 200:
                    candidates.append((w * h, wid, title, w, h))
    if not candidates:
        raise RuntimeError("No RViz window found on DISPLAY=:0")
    candidates.sort(reverse=True)
    return candidates[0][1], candidates[0][2], candidates[0][3], candidates[0][4]


def decode_xwd(raw: bytes) -> Image.Image:
    # XWDFileHeader is 25 x uint32 big-endian (100 bytes)
    hdr = struct.unpack(">25I", raw[:100])
    header_size = hdr[0]
    file_version = hdr[1]
    if file_version != 7:
        raise RuntimeError(f"Unsupported XWD version: {file_version}")
    pixmap_depth = hdr[3]
    width = hdr[4]
    height = hdr[5]
    byte_order = hdr[7]
    bits_per_pixel = hdr[11]
    bytes_per_line = hdr[12]
    red_mask, green_mask, blue_mask = hdr[14], hdr[15], hdr[16]
    ncolors = hdr[19]

    offset = header_size + ncolors * 12  # XWDColor is 12 bytes
    pixels = raw[offset:]

    if bits_per_pixel == 32:
        # Typical X11 little-endian BGRA (red_mask=0xff0000, green_mask=0xff00, blue_mask=0xff)
        if byte_order == 0 and red_mask == 0xFF0000 and green_mask == 0x00FF00 and blue_mask == 0x0000FF:
            img = Image.frombuffer("RGB", (width, height), pixels, "raw", "BGRX", bytes_per_line, 1)
            return img.copy()
        elif byte_order == 0 and red_mask == 0x0000FF:
            img = Image.frombuffer("RGB", (width, height), pixels, "raw", "RGBX", bytes_per_line, 1)
            return img.copy()
    elif bits_per_pixel == 24:
        img = Image.frombuffer("RGB", (width, height), pixels, "raw", "BGR", bytes_per_line, 1)
        return img.copy()
    raise RuntimeError(f"Unsupported XWD pixel format: depth={pixmap_depth} bpp={bits_per_pixel} bo={byte_order} masks={hex(red_mask)},{hex(green_mask)},{hex(blue_mask)}")


def main():
    if len(sys.argv) < 2:
        print("Usage: capture_rviz.py <out.png>", file=sys.stderr)
        sys.exit(2)
    out_path = Path(sys.argv[1])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    wid, title, w, h = find_rviz_window()
    env = dict(os.environ, DISPLAY=os.environ.get("DISPLAY", ":0"))
    raw = subprocess.check_output(["xwd", "-id", wid, "-silent"], env=env)
    img = decode_xwd(raw)
    img.save(out_path)
    print(f"CAPTURED {out_path} ({img.size[0]}x{img.size[1]}) from {wid} '{title}'", flush=True)


if __name__ == "__main__":
    main()
