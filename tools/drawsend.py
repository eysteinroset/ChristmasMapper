#!/usr/bin/env python3
"""Send saved "Draw live" drawings to the controller (livemap, UDP 4212 + 4210), without the phone.

    tools/drawsend.py examples/drawings/star.json              # show it (it is kept in flash)
    tools/drawsend.py --book 6 a.json b.json c.json            # upload as flip-book pages and play, 6 s each
    tools/drawsend.py --test glitter                           # the whole tree in one paint (solid, glitter,
                                                               # pulse, rainbow, fire, snow, runner)

A drawing is {"rgb": "rrggbb" x n, "paint": "ttaabb" x n} by LED id - 1 (see firmware/livemap/paint.h),
the same JSON the app saves. The packet format is in docs/protocol.md.
"""
import argparse
import json
import os
import socket
import sys
import time
import zlib

BLOCK = 200          # LEDs per packet (1208 bytes)
TYPES = ["solid", "glitter", "pulse", "rainbow", "fire", "snow", "runner"]


def cells(path, leds):
    with open(path) as f:
        j = json.load(f)
    rgb, paint = j["rgb"], j.get("paint", "")
    out = bytearray(6 * leds)
    for i in range(min(leds, len(rgb) // 6)):
        out[6 * i:6 * i + 3] = bytes.fromhex(rgb[6 * i:6 * i + 6])
        if len(paint) >= 6 * i + 6:
            out[6 * i + 3:6 * i + 6] = bytes.fromhex(paint[6 * i:6 * i + 6])
    return bytes(out)


def send_slot(sock, ip, slot, data, rounds=2):
    leds = len(data) // 6
    for _ in range(rounds):
        for off in range(0, leds, BLOCK):
            n = min(BLOCK, leds - off)
            head = b"DP" + bytes([slot, 0]) + off.to_bytes(2, "little") + n.to_bytes(2, "little")
            sock.sendto(head + data[6 * off:6 * (off + n)], (ip, 4212))
            time.sleep(0.012)   # paced: a burst of packets can overrun the controller


def cmd(sock, ip, text, tries=4):
    for _ in range(tries):
        sock.sendto(text.encode(), (ip, 4210))
        try:
            return sock.recvfrom(2048)[0].decode(errors="replace").strip()
        except socket.timeout:
            pass
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=os.environ.get("XMAS_HOST", "xmaslights.local"))
    ap.add_argument("--leds", type=int, default=2000, help="canvas size (CODE_COUNT of the firmware)")
    ap.add_argument("--book", type=int, metavar="SEC", help="play the files as a flip book, SEC seconds per page")
    ap.add_argument("--test", choices=TYPES, help="paint the whole tree in one paint type")
    ap.add_argument("--brightness", type=int, help="1-255 (default: the effect brightness)")
    ap.add_argument("files", nargs="*")
    a = ap.parse_args()
    if not a.test and not a.files:
        ap.error("give a drawing (or --test <paint>)")
    if a.book and not 1 <= len(a.files) <= 6:
        ap.error("a flip book has 1-6 pages")
    try:
        ip = socket.gethostbyname(a.host)
    except socket.gaierror:
        sys.exit(f"Could not find {a.host} - try --host <IP address>")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.7)
    if a.test:
        t = TYPES.index(a.test)
        # warm orange; for "runner": a = position in the loop, b = 4 s loop
        data = b"".join(bytes([255, 60, 10, t, i % 256, 40]) for i in range(a.leds))
    elif a.book:
        for k, f in enumerate(a.files, 1):
            data = cells(f, a.leds)
            send_slot(sock, ip, k, data)
            time.sleep(0.06)
            r = cmd(sock, ip, f"page {k}")
            print(r, "(want crc=%08x)" % zlib.crc32(data))
        print(cmd(sock, ip, f"book {len(a.files)} {a.book}"))
        return
    else:
        data = cells(a.files[0], a.leds)
    print(cmd(sock, ip, "draw" + (f" {a.brightness}" if a.brightness else "")))
    send_slot(sock, ip, 0, data, rounds=3)


if __name__ == "__main__":
    main()
