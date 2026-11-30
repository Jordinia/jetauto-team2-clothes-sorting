#!/usr/bin/env python3
# encoding: utf-8
"""
Laptop-side HTTP MJPEG Dataset Recorder for Hiwonder JetAuto Pro.

Captures JPEG frames from `web_video_server` (`/usb_cam/image_raw` and/or
`/depth_cam/rgb/image_raw`) directly onto the laptop disk using Python's
standard library (`urllib.request`), consuming 0 bytes on the Jetson root disk.
"""

import argparse
import os
import signal
import sys
import threading
import time
import urllib.error
import urllib.request


JPEG_SOI = b"\xff\xd8"
JPEG_EOI = b"\xff\xd9"


class StreamRecorder(threading.Thread):
    def __init__(self, url, cam_name, out_dir, fps, max_count, duration, stop_event):
        super().__init__(daemon=True)
        self.url = url
        self.cam_name = cam_name
        self.out_dir = out_dir
        self.min_interval = 1.0 / max(fps, 0.05)
        self.max_count = max_count
        self.duration = duration
        self.stop_event = stop_event
        self.saved = 0
        self.error = None

    def run(self):
        os.makedirs(self.out_dir, exist_ok=True)
        start_time = time.time()
        last_saved_ts = 0.0
        buf = bytearray()

        try:
            req = urllib.request.Request(self.url, headers={"User-Agent": "Team2DatasetRecorder/1.0"})
            with urllib.request.urlopen(req, timeout=10) as resp:
                while not self.stop_event.is_set():
                    if self.duration > 0 and (time.time() - start_time) >= self.duration:
                        break
                    if self.max_count > 0 and self.saved >= self.max_count:
                        break

                    chunk = resp.read(16384)
                    if not chunk:
                        break
                    buf.extend(chunk)

                    # Extract complete JPEG frames from MJPEG stream using SOI/EOI markers
                    while True:
                        soi = buf.find(JPEG_SOI)
                        if soi == -1:
                            if len(buf) > 2:
                                del buf[:-2]
                            break
                        if soi > 0:
                            del buf[:soi]

                        eoi = buf.find(JPEG_EOI, 2)
                        if eoi == -1:
                            break

                        frame_bytes = bytes(buf[: eoi + 2])
                        del buf[: eoi + 2]

                        now = time.time()
                        if (now - last_saved_ts) >= self.min_interval:
                            last_saved_ts = now
                            ts = time.strftime("%Y%m%d_%H%M%S") + f"_{int((now % 1) * 1000):03d}"
                            fname = f"{self.cam_name}_{ts}_{self.saved:05d}.jpg"
                            fpath = os.path.join(self.out_dir, fname)
                            with open(fpath, "wb") as f:
                                f.write(frame_bytes)
                            self.saved += 1
                            if self.saved == 1 or self.saved % 10 == 0:
                                print(f"[{self.cam_name}] saved {self.saved} frames -> {fpath}")
                            if self.max_count > 0 and self.saved >= self.max_count:
                                break
        except urllib.error.URLError as exc:
            self.error = f"HTTP error on {self.url}: {exc}"
        except Exception as exc:
            self.error = f"Stream error on {self.cam_name}: {exc}"


def build_stream_url(robot_ip, port, topic, quality):
    return f"http://{robot_ip}:{port}/stream?topic={topic}&type=mjpeg&quality={quality}"


def parse_args():
    p = argparse.ArgumentParser(description="Record JetAuto Pro web_video_server MJPEG streams to laptop dataset")
    p.add_argument("--ip", default="192.168.0.139", help="JetAuto Pro IP address (default: 192.168.0.139)")
    p.add_argument("--port", type=int, default=8080, help="web_video_server port (default: 8080)")
    p.add_argument(
        "--label",
        default="unlabeled",
        help="Subfolder label under --out (e.g. light, dark_colored, empty_floor, unlabeled)",
    )
    p.add_argument("--out", default="dataset", help="Root output directory on laptop (default: ./dataset)")
    p.add_argument("--fps", type=float, default=2.0, help="Saved frame rate per camera (default: 2.0)")
    p.add_argument("--quality", type=int, default=80, help="MJPEG quality 1..100 (default: 80)")
    p.add_argument("--count", type=int, default=0, help="Stop after saving N frames per camera (0 = until Ctrl+C)")
    p.add_argument("--duration", type=float, default=0.0, help="Stop after S seconds (0 = until Ctrl+C)")
    p.add_argument(
        "--camera",
        choices=["usb", "orbbec", "both"],
        default="both",
        help="Which camera topic(s) to record (default: both)",
    )
    p.add_argument("--usb-topic", default="/usb_cam/image_raw", help="Wrist USB camera topic")
    p.add_argument("--orbbec-topic", default="/depth_cam/rgb/image_raw", help="Orbbec RGB camera topic")
    return p.parse_args()


def main():
    args = parse_args()
    target_dir = os.path.join(args.out, args.label)
    stop_event = threading.Event()

    def handle_sig(_sig, _frame):
        print("\nStopping recording...")
        stop_event.set()

    signal.signal(signal.SIGINT, handle_sig)

    recorders = []
    if args.camera in ("usb", "both"):
        url = build_stream_url(args.ip, args.port, args.usb_topic, args.quality)
        recorders.append(StreamRecorder(url, "usb_cam", target_dir, args.fps, args.count, args.duration, stop_event))
    if args.camera in ("orbbec", "both"):
        url = build_stream_url(args.ip, args.port, args.orbbec_topic, args.quality)
        recorders.append(
            StreamRecorder(url, "orbbec_rgb", target_dir, args.fps, args.count, args.duration, stop_event)
        )

    print(f"Recording to {os.path.abspath(target_dir)} at {args.fps:.2f} FPS (Ctrl+C to stop)...")
    for r in recorders:
        r.start()

    try:
        while any(r.is_alive() for r in recorders):
            time.sleep(0.25)
    except KeyboardInterrupt:
        stop_event.set()
        for r in recorders:
            r.join(timeout=2.0)

    total = 0
    for r in recorders:
        total += r.saved
        if r.error:
            print(f"[WARN] {r.error}", file=sys.stderr)
    print(f"Finished. Total frames saved: {total} in {os.path.abspath(target_dir)}")


if __name__ == "__main__":
    main()
