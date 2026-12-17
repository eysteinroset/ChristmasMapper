#!/usr/bin/env python3
"""Send text commands to the ESP32 over the network (UDP port 4210). See docs/protocol.md.

    tools/cmd.py st                       # one command
    tools/cmd.py                          # interactive: type commands, Ctrl+D to quit
    tools/cmd.py --host 192.0.2.50 42   # by IP address (default: $XMAS_HOST or xmaslights.local)
"""
import argparse
import os
import socket
import sys

PORT = 4210


def send(sock, addr, cmd, tries=3):
    # UDP over WiFi can drop a packet now and then, so retry a few times.
    # The commands are safe to repeat (a repeated K does not restart the code).
    for _ in range(tries):
        sock.sendto(cmd.encode(), addr)
        try:
            data, _ = sock.recvfrom(2048)
            print(data.decode(errors="replace"))
            return
        except socket.timeout:
            pass
    print("(no reply - is the ESP32 on the network?)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=os.environ.get("XMAS_HOST", "xmaslights.local"))
    ap.add_argument("command", nargs="*")
    args = ap.parse_args()

    try:
        addr = (socket.gethostbyname(args.host), PORT)
    except socket.gaierror:
        sys.exit(f"Could not find {args.host} - try --host <IP address>")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.5)

    if args.command:
        send(sock, addr, " ".join(args.command))
        return

    print(f"Connected to {args.host} ({addr[0]}). Type commands, Ctrl+D to quit.")
    for line in sys.stdin:
        if line.strip():
            send(sock, addr, line.strip())


if __name__ == "__main__":
    main()
