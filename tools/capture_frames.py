#!/usr/bin/env python
# -*- coding: utf-8 -*-
from __future__ import print_function, division

import argparse
import glob
import json
import os
import sys
import threading
import time

import numpy as np
import cv2

MIN_FREE_MB = 500  # stop before the disk gets dangerously full


def image_msg_to_numpy(msg):
    """Return (array, kind) where kind is 'bgr', 'mono', 'depth_mm' or 'depth_m'."""
    enc = msg.encoding.lower()
    h, w, step = msg.height, msg.width, msg.step
    buf = np.frombuffer(msg.data, dtype=np.uint8)

    def rows(nbytes_per_px, dtype, channels):
        arr = buf.reshape(h, step)[:, : w * nbytes_per_px]
        arr = np.ascontiguousarray(arr).view(dtype)
        if channels > 1:
            arr = arr.reshape(h, w, channels)
        else:
            arr = arr.reshape(h, w)
        if msg.is_bigendian and arr.dtype.itemsize > 1:
            arr = arr.byteswap()
        return arr

    if enc in ("rgb8",):
        return cv2.cvtColor(rows(3, np.uint8, 3), cv2.COLOR_RGB2BGR), "bgr"
    if enc in ("bgr8",):
        return rows(3, np.uint8, 3).copy(), "bgr"
    if enc in ("rgba8",):
        return cv2.cvtColor(rows(4, np.uint8, 4), cv2.COLOR_RGBA2BGR), "bgr"
    if enc in ("bgra8",):
        return cv2.cvtColor(rows(4, np.uint8, 4), cv2.COLOR_BGRA2BGR), "bgr"
    if enc in ("mono8", "8uc1"):
        return rows(1, np.uint8, 1).copy(), "mono"
    if enc in ("yuv422", "uyvy"):
        return cv2.cvtColor(rows(2, np.uint8, 2), cv2.COLOR_YUV2BGR_UYVY), "bgr"
    if enc in ("yuyv", "yuv422_yuy2", "yuy2"):
        return cv2.cvtColor(rows(2, np.uint8, 2), cv2.COLOR_YUV2BGR_YUY2), "bgr"
    if enc in ("16uc1", "mono16"):
        return rows(2, np.uint16, 1).copy(), "depth_mm"
    if enc in ("32fc1",):
        return rows(4, np.float32, 1).copy(), "depth_m"
    raise ValueError("Unsupported image encoding: %s" % msg.encoding)


def camera_info_to_dict(msg):
    return {
        "width": msg.width,
        "height": msg.height,
        "distortion_model": msg.distortion_model,
        "D": list(msg.D),
        "K": list(msg.K),
        "R": list(msg.R),
        "P": list(msg.P),
        "frame_id": msg.header.frame_id,
    }


def guess_info_topic(image_topic):
    parent = image_topic.rsplit("/", 1)[0]
    return parent + "/camera_info"


def default_out_dir():
    """Prefer the robot's SD card; fall back to ~/garment_dataset."""
    cands = sorted(glob.glob("/media/jetauto/*"))
    for c in cands:
        if os.path.isdir(c) and os.access(c, os.W_OK):
            return os.path.join(c, "garment_dataset")
    return os.path.expanduser("~/garment_dataset")


def free_mb(path):
    st = os.statvfs(path)
    return st.f_bavail * st.f_frsize / (1024.0 * 1024.0)


class Recorder(object):
    def __init__(self, args, rospy, Image, CameraInfo):
        self.args = args
        self.rospy = rospy
        self.lock = threading.Lock()
        self.color = None
        self.depth = None
        self.color_stamp = None
        self.depth_stamp = None
        self.infos = {}
        self.count = 0

        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.out = os.path.join(args.out, "%s_%s" % (args.tag, stamp))
        if not os.path.isdir(self.out):
            os.makedirs(self.out)

        rospy.Subscriber(args.color, Image, self.on_color, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber(guess_info_topic(args.color), CameraInfo,
                         lambda m: self.on_info("color", m), queue_size=1)
        if args.depth:
            rospy.Subscriber(args.depth, Image, self.on_depth, queue_size=1, buff_size=2 ** 24)
            rospy.Subscriber(guess_info_topic(args.depth), CameraInfo,
                             lambda m: self.on_info("depth", m), queue_size=1)

    def on_color(self, msg):
        try:
            img, _ = image_msg_to_numpy(msg)
        except ValueError as e:
            self.rospy.logwarn_throttle(5, str(e))
            return
        with self.lock:
            self.color = img
            self.color_stamp = msg.header.stamp.to_sec()

    def on_depth(self, msg):
        try:
            img, kind = image_msg_to_numpy(msg)
        except ValueError as e:
            self.rospy.logwarn_throttle(5, str(e))
            return
        if kind == "depth_m":  # store everything as uint16 millimetres
            img = np.nan_to_num(img) * 1000.0
            img = np.clip(img, 0, 65535).astype(np.uint16)
        with self.lock:
            self.depth = img
            self.depth_stamp = msg.header.stamp.to_sec()

    def on_info(self, which, msg):
        if which in self.infos:
            return
        self.infos[which] = camera_info_to_dict(msg)
        with open(os.path.join(self.out, "camera_info_%s.json" % which), "w") as f:
            json.dump(self.infos[which], f, indent=2)

    def save_once(self):
        with self.lock:
            color = None if self.color is None else self.color.copy()
            depth = None if self.depth is None else self.depth.copy()
            cs, ds = self.color_stamp, self.depth_stamp
        if color is None:
            self.rospy.logwarn_throttle(5, "No color frame yet on %s" % self.args.color)
            return False
        if free_mb(self.out) < MIN_FREE_MB:
            self.rospy.logerr("Less than %d MB free on %s, stopping." % (MIN_FREE_MB, self.out))
            self.rospy.signal_shutdown("disk almost full")
            return False
        self.count += 1
        name = "%06d" % self.count
        cv2.imwrite(os.path.join(self.out, "color_%s.jpg" % name), color,
                    [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if depth is not None:
            cv2.imwrite(os.path.join(self.out, "depth_%s.png" % name), depth)
        with open(os.path.join(self.out, "stamps.csv"), "a") as f:
            f.write("%s,%.3f,%s\n" % (name, cs, "" if ds is None else "%.3f" % ds))
        print("saved %s  (%d frames, %.0f MB free)" % (name, self.count, free_mb(self.out)))
        return True

    def write_session(self):
        meta = {
            "tag": self.args.tag,
            "note": self.args.note,
            "color_topic": self.args.color,
            "depth_topic": self.args.depth,
            "rate_hz": self.args.rate,
            "frames": self.count,
            "camera_info": self.infos,
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        with open(os.path.join(self.out, "session.json"), "w") as f:
            json.dump(meta, f, indent=2)


def list_image_topics(rospy):
    topics = rospy.get_published_topics()
    found = [(t, ty) for t, ty in topics if ty in ("sensor_msgs/Image", "sensor_msgs/CameraInfo")]
    if not found:
        print("No image topics are being published. Is the camera driver running?")
    for t, ty in sorted(found):
        print("%-50s %s" % (t, ty))


def main():
    ap = argparse.ArgumentParser(description="Save RGB/depth frames for the garment dataset.")
    ap.add_argument("--list", action="store_true", help="list image topics and exit")
    ap.add_argument("--color", help="RGB image topic")
    ap.add_argument("--depth", default="", help="depth image topic (optional)")
    ap.add_argument("--tag", default="session", help="short label, e.g. empty_floor, white_shirt")
    ap.add_argument("--note", default="", help="free-text note stored in session.json")
    ap.add_argument("--rate", type=float, default=1.0, help="frames per second to save")
    ap.add_argument("--max", type=int, default=0, help="stop after this many frames (0 = no limit)")
    ap.add_argument("--out", default=default_out_dir(), help="output root directory")
    args = ap.parse_args(rospy_argv_filter(sys.argv[1:]))

    import rospy
    from sensor_msgs.msg import Image, CameraInfo

    rospy.init_node("garment_capture", anonymous=True, disable_signals=False)

    if args.list:
        list_image_topics(rospy)
        return
    if not args.color:
        ap.error("--color is required (use --list to see topics)")

    rec = Recorder(args, rospy, Image, CameraInfo)
    print("Writing to %s  (Ctrl+C to stop)" % rec.out)
    rate = rospy.Rate(args.rate)
    try:
        while not rospy.is_shutdown():
            rec.save_once()
            if args.max and rec.count >= args.max:
                break
            rate.sleep()
    except rospy.ROSInterruptException:
        pass
    finally:
        rec.write_session()
        print("Done: %d frames in %s" % (rec.count, rec.out))


def rospy_argv_filter(argv):
    # drop ROS remapping args like __name:=foo so argparse does not choke
    return [a for a in argv if ":=" not in a]


if __name__ == "__main__":
    main()
