#!/usr/bin/env python3
"""
ROS 1 (JetAuto rosbridge_websocket :9090) -> ROS 2 Jazzy (WSL2 Ubuntu 24.04 rviz2) Bridge.

Uses only Python 3 standard library for RFC 6455 WebSocket communication plus
ROS 2 Jazzy `rclpy` message types so it works inside WSL2 NAT mode with zero
external pip packages and zero `.wslconfig` changes.

Bridges:
  - /map        (nav_msgs/OccupancyGrid)    -> TRANSIENT_LOCAL + RELIABLE
  - /tf_static  (tf2_msgs/TFMessage)         -> TRANSIENT_LOCAL + RELIABLE (accumulated)
  - /tf         (tf2_msgs/TFMessage)         -> VOLATILE + RELIABLE
  - /scan       (sensor_msgs/LaserScan)      -> VOLATILE + RELIABLE
  - /odom       (nav_msgs/Odometry)          -> VOLATILE + RELIABLE
"""

import argparse
import base64
import hashlib
import json
import math
import os
import select
import signal
import socket
import struct
import sys
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String as RosString
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


def load_robot_description_urdf(urdf_path):
    """Read `urdf_path` and rewrite `package://jetauto_description/` to `file://...` for ROS 2 RViz2."""
    import pathlib

    p = pathlib.Path(urdf_path)
    if not p.is_file():
        return None
    base_uri = p.resolve().parent.as_uri().rstrip("/") + "/"
    return p.read_text(encoding="utf-8").replace("package://jetauto_description/", base_uri)


def to_ros2_time(stamp_dict):
    if not isinstance(stamp_dict, dict):
        return Time(sec=0, nanosec=0)
    sec = int(stamp_dict.get("secs", stamp_dict.get("sec", 0)) or 0)
    nsec = int(stamp_dict.get("nsecs", stamp_dict.get("nanosec", 0)) or 0)
    return Time(sec=max(0, sec), nanosec=max(0, min(999999999, nsec)))


def clean_frame_id(frame_id):
    return str(frame_id or "").lstrip("/")


def safe_float(val, default=float("inf")):
    if val is None:
        return default
    if isinstance(val, str):
        low = val.strip().lower()
        if low in ("inf", "+inf", "infinity"):
            return float("inf")
        if low in ("-inf", "-infinity"):
            return float("-inf")
        if low == "nan":
            return float("nan")
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def recv_exact(sock, nbytes):
    buf = bytearray()
    while len(buf) < nbytes:
        chunk = sock.recv(nbytes - len(buf))
        if not chunk:
            raise ConnectionError("WebSocket connection closed by remote host")
        buf.extend(chunk)
    return bytes(buf)


class SimpleWebSocketClient:
    """Minimal RFC 6455 client built strictly on Python standard library."""

    def __init__(self, host, port, path="/", timeout=10.0, poll_timeout=0.5):
        self.host = host
        self.port = int(port)
        self.path = path
        self.timeout = timeout
        self.poll_timeout = poll_timeout
        self.sock = None
        self._leftover = b""
        self._send_lock = threading.Lock()

    def connect(self):
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        sock.settimeout(self.timeout)
        key = base64.b64encode(os.urandom(16)).decode("ascii")
        req = (
            f"GET {self.path} HTTP/1.1\r\n"
            f"Host: {self.host}:{self.port}\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n\r\n"
        )
        sock.sendall(req.encode("ascii"))

        header_bytes = bytearray()
        while b"\r\n\r\n" not in header_bytes:
            chunk = sock.recv(1024)
            if not chunk:
                sock.close()
                raise ConnectionError("EOF during WebSocket handshake")
            header_bytes.extend(chunk)
            if len(header_bytes) > 16384:
                sock.close()
                raise ValueError("HTTP handshake header too large")

        head_end = header_bytes.find(b"\r\n\r\n") + 4
        status_line = header_bytes[:head_end].decode("ascii", errors="replace").splitlines()[0]
        if "101" not in status_line:
            sock.close()
            raise ConnectionError(f"WebSocket upgrade rejected: {status_line}")

        expected_accept = base64.b64encode(
            hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode("ascii")).digest()
        ).decode("ascii")
        if expected_accept not in header_bytes[:head_end].decode("ascii", errors="replace"):
            sock.close()
            raise ConnectionError("Invalid Sec-WebSocket-Accept from server")

        self._leftover = bytes(header_bytes[head_end:])
        sock.settimeout(self.timeout)
        self.sock = sock

    def _recv_n(self, n):
        if self._leftover:
            take = self._leftover[:n]
            self._leftover = self._leftover[n:]
            if len(take) == n:
                return take
            return take + recv_exact(self.sock, n - len(take))
        return recv_exact(self.sock, n)

    def send_frame(self, opcode, payload_bytes):
        if self.sock is None:
            return
        mask = os.urandom(4)
        length = len(payload_bytes)
        header = bytearray([0x80 | (opcode & 0x0F)])
        if length < 126:
            header.append(0x80 | length)
        elif length < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack("!Q", length))
        header.extend(mask)

        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload_bytes))
        with self._send_lock:
            self.sock.sendall(bytes(header) + masked)

    def send_text(self, text):
        self.send_frame(0x1, text.encode("utf-8"))

    def recv_message(self):
        """Read next complete text/binary message, handling fragmentation and PING/CLOSE.

        Returns None on poll_timeout when idle before a frame starts so callers
        can check shutdown flags and print periodic telemetry cleanly.
        """
        fragments = []
        msg_opcode = None
        while True:
            if not fragments and not self._leftover:
                readable, _, _ = select.select([self.sock], [], [], self.poll_timeout)
                if not readable:
                    return None
            b1, b2 = self._recv_n(2)
            fin = bool(b1 & 0x80)
            opcode = b1 & 0x0F
            masked = bool(b2 & 0x80)
            length = b2 & 0x7F
            if length == 126:
                length = struct.unpack("!H", self._recv_n(2))[0]
            elif length == 127:
                length = struct.unpack("!Q", self._recv_n(8))[0]

            mask_key = self._recv_n(4) if masked else b""
            payload = self._recv_n(length) if length else b""
            if masked:
                payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))

            if opcode == 0x8:  # CLOSE
                raise ConnectionError("WebSocket server sent CLOSE")
            if opcode == 0x9:  # PING
                self.send_frame(0xA, payload)
                continue
            if opcode == 0xA:  # PONG
                continue

            if opcode != 0x0:
                msg_opcode = opcode
                fragments = [payload]
            else:
                fragments.append(payload)

            if fin:
                full = b"".join(fragments)
                if msg_opcode == 0x1:
                    return full.decode("utf-8")
                return full

    def close(self):
        if self.sock is not None:
            try:
                self.send_frame(0x8, b"")
            except Exception:
                pass
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None


def parse_transform_stamped(raw_tf):
    msg = TransformStamped()
    hdr = raw_tf.get("header", {})
    msg.header.stamp = to_ros2_time(hdr.get("stamp"))
    msg.header.frame_id = clean_frame_id(hdr.get("frame_id", ""))
    msg.child_frame_id = clean_frame_id(raw_tf.get("child_frame_id", ""))

    tf = raw_tf.get("transform", {})
    tr = tf.get("translation", {})
    rot = tf.get("rotation", {})
    msg.transform.translation.x = safe_float(tr.get("x"), 0.0)
    msg.transform.translation.y = safe_float(tr.get("y"), 0.0)
    msg.transform.translation.z = safe_float(tr.get("z"), 0.0)
    msg.transform.rotation.x = safe_float(rot.get("x"), 0.0)
    msg.transform.rotation.y = safe_float(rot.get("y"), 0.0)
    msg.transform.rotation.z = safe_float(rot.get("z"), 0.0)
    msg.transform.rotation.w = safe_float(rot.get("w"), 1.0)
    return msg


def parse_occupancy_grid(raw):
    msg = OccupancyGrid()
    hdr = raw.get("header", {})
    msg.header.stamp = to_ros2_time(hdr.get("stamp"))
    msg.header.frame_id = clean_frame_id(hdr.get("frame_id", "map")) or "map"

    info = raw.get("info", {})
    msg.info.map_load_time = to_ros2_time(info.get("map_load_time"))
    msg.info.resolution = safe_float(info.get("resolution"), 0.05)
    msg.info.width = int(info.get("width", 0))
    msg.info.height = int(info.get("height", 0))

    orig = info.get("origin", {})
    pos = orig.get("position", {})
    ori = orig.get("orientation", {})
    msg.info.origin.position.x = safe_float(pos.get("x"), 0.0)
    msg.info.origin.position.y = safe_float(pos.get("y"), 0.0)
    msg.info.origin.position.z = safe_float(pos.get("z"), 0.0)
    msg.info.origin.orientation.x = safe_float(ori.get("x"), 0.0)
    msg.info.origin.orientation.y = safe_float(ori.get("y"), 0.0)
    msg.info.origin.orientation.z = safe_float(ori.get("z"), 0.0)
    msg.info.origin.orientation.w = safe_float(ori.get("w"), 1.0)

    raw_data = raw.get("data", [])
    msg.data = [int(v) - 256 if int(v) > 127 else int(v) for v in raw_data]
    return msg


def parse_laser_scan(raw):
    msg = LaserScan()
    hdr = raw.get("header", {})
    msg.header.stamp = to_ros2_time(hdr.get("stamp"))
    msg.header.frame_id = clean_frame_id(hdr.get("frame_id", "lidar_frame")) or "lidar_frame"
    msg.angle_min = safe_float(raw.get("angle_min"), 0.0)
    msg.angle_max = safe_float(raw.get("angle_max"), 0.0)
    msg.angle_increment = safe_float(raw.get("angle_increment"), 0.0)
    msg.time_increment = safe_float(raw.get("time_increment"), 0.0)
    msg.scan_time = safe_float(raw.get("scan_time"), 0.0)
    msg.range_min = safe_float(raw.get("range_min"), 0.0)
    msg.range_max = safe_float(raw.get("range_max"), 12.0)
    msg.ranges = [safe_float(v, float("inf")) for v in raw.get("ranges", [])]
    msg.intensities = [safe_float(v, 0.0) for v in raw.get("intensities", [])]
    return msg


def parse_odom(raw):
    msg = Odometry()
    hdr = raw.get("header", {})
    msg.header.stamp = to_ros2_time(hdr.get("stamp"))
    msg.header.frame_id = clean_frame_id(hdr.get("frame_id", "odom")) or "odom"
    msg.child_frame_id = clean_frame_id(raw.get("child_frame_id", "base_footprint")) or "base_footprint"

    pose = raw.get("pose", {}).get("pose", {})
    pos = pose.get("position", {})
    ori = pose.get("orientation", {})
    msg.pose.pose.position.x = safe_float(pos.get("x"), 0.0)
    msg.pose.pose.position.y = safe_float(pos.get("y"), 0.0)
    msg.pose.pose.position.z = safe_float(pos.get("z"), 0.0)
    msg.pose.pose.orientation.x = safe_float(ori.get("x"), 0.0)
    msg.pose.pose.orientation.y = safe_float(ori.get("y"), 0.0)
    msg.pose.pose.orientation.z = safe_float(ori.get("z"), 0.0)
    msg.pose.pose.orientation.w = safe_float(ori.get("w"), 1.0)

    tw = raw.get("twist", {}).get("twist", {})
    lin = tw.get("linear", {})
    ang = tw.get("angular", {})
    msg.twist.twist.linear.x = safe_float(lin.get("x"), 0.0)
    msg.twist.twist.linear.y = safe_float(lin.get("y"), 0.0)
    msg.twist.twist.linear.z = safe_float(lin.get("z"), 0.0)
    msg.twist.twist.angular.x = safe_float(ang.get("x"), 0.0)
    msg.twist.twist.angular.y = safe_float(ang.get("y"), 0.0)
    msg.twist.twist.angular.z = safe_float(ang.get("z"), 0.0)
    return msg


def parse_path(raw):
    msg = Path()
    hdr = raw.get("header", {})
    msg.header.stamp = to_ros2_time(hdr.get("stamp"))
    msg.header.frame_id = clean_frame_id(hdr.get("frame_id", "map")) or "map"
    for item in raw.get("poses", []):
        ps = PoseStamped()
        phdr = item.get("header", {})
        ps.header.stamp = to_ros2_time(phdr.get("stamp")) or msg.header.stamp
        ps.header.frame_id = clean_frame_id(phdr.get("frame_id", msg.header.frame_id)) or msg.header.frame_id
        pose = item.get("pose", {})
        pos = pose.get("position", {})
        ori = pose.get("orientation", {})
        ps.pose.position.x = safe_float(pos.get("x"), 0.0)
        ps.pose.position.y = safe_float(pos.get("y"), 0.0)
        ps.pose.position.z = safe_float(pos.get("z"), 0.0)
        ps.pose.orientation.x = safe_float(ori.get("x"), 0.0)
        ps.pose.orientation.y = safe_float(ori.get("y"), 0.0)
        ps.pose.orientation.z = safe_float(ori.get("z"), 0.0)
        ps.pose.orientation.w = safe_float(ori.get("w"), 1.0)
        msg.poses.append(ps)
    return msg


def parse_marker_array(raw):
    msg = MarkerArray()
    for item in raw.get("markers", []):
        mk = Marker()
        hdr = item.get("header", {})
        mk.header.stamp = to_ros2_time(hdr.get("stamp"))
        mk.header.frame_id = clean_frame_id(hdr.get("frame_id", "map")) or "map"
        mk.ns = str(item.get("ns", ""))
        mk.id = int(item.get("id", 0))
        mk.type = int(item.get("type", 1))
        mk.action = int(item.get("action", 0))

        pose = item.get("pose", {})
        pos = pose.get("position", {})
        ori = pose.get("orientation", {})
        mk.pose.position.x = safe_float(pos.get("x"), 0.0)
        mk.pose.position.y = safe_float(pos.get("y"), 0.0)
        mk.pose.position.z = safe_float(pos.get("z"), 0.0)
        mk.pose.orientation.x = safe_float(ori.get("x"), 0.0)
        mk.pose.orientation.y = safe_float(ori.get("y"), 0.0)
        mk.pose.orientation.z = safe_float(ori.get("z"), 0.0)
        mk.pose.orientation.w = safe_float(ori.get("w"), 1.0)

        sc = item.get("scale", {})
        mk.scale.x = safe_float(sc.get("x"), 0.1)
        mk.scale.y = safe_float(sc.get("y"), 0.1)
        mk.scale.z = safe_float(sc.get("z"), 0.1)

        col = item.get("color", {})
        mk.color.r = safe_float(col.get("r"), 1.0)
        mk.color.g = safe_float(col.get("g"), 1.0)
        mk.color.b = safe_float(col.get("b"), 1.0)
        mk.color.a = safe_float(col.get("a"), 1.0)

        lt = item.get("lifetime", {})
        if isinstance(lt, dict):
            mk.lifetime = Duration(sec=int(lt.get("secs", lt.get("sec", 0)) or 0), nanosec=int(lt.get("nsecs", lt.get("nanosec", 0)) or 0))
        mk.frame_locked = bool(item.get("frame_locked", False))
        mk.text = str(item.get("text", ""))
        msg.markers.append(mk)
    return msg


class RosbridgeToRos2SlamBridge(Node):
    def __init__(self, args):
        super().__init__("jetauto_rosbridge_slam_bridge")
        self.args = args

        transient_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_tf_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        reliable_scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.pub_map = self.create_publisher(OccupancyGrid, "/map", transient_qos)
        self.pub_tf_static = self.create_publisher(TFMessage, "/tf_static", transient_qos)
        self.pub_tf = self.create_publisher(TFMessage, "/tf", reliable_tf_qos)
        self.pub_scan = self.create_publisher(LaserScan, "/scan", reliable_scan_qos)
        self.pub_odom = self.create_publisher(Odometry, "/odom", reliable_scan_qos)
        self.pub_patrol_path = self.create_publisher(Path, "/team2_mission/patrol_path", transient_qos)
        self.pub_global_plan = self.create_publisher(Path, "/move_base/GlobalPlanner/plan", reliable_scan_qos)
        self.pub_baskets = self.create_publisher(MarkerArray, "/team2_mission/baskets", transient_qos)
        self.pub_robot_desc = self.create_publisher(RosString, "/robot_description", transient_qos)

        self.robot_desc_xml = load_robot_description_urdf(getattr(args, "urdf", ""))
        self.publish_robot_description()

        self.static_tf_cache = {}
        self.counts = {"map": 0, "scan": 0, "tf": 0, "tf_static": 0, "odom": 0, "path": 0, "baskets": 0}
        self.last_map_dims = (0, 0)

    def publish_robot_description(self):
        if self.robot_desc_xml:
            self.pub_robot_desc.publish(RosString(data=self.robot_desc_xml))

    def handle_rosbridge_payload(self, payload_text):
        pkt = json.loads(payload_text)
        if pkt.get("op") != "publish":
            return
        topic = pkt.get("topic")
        msg_dict = pkt.get("msg")
        if not isinstance(msg_dict, dict):
            return

        if topic == self.args.map_topic:
            grid = parse_occupancy_grid(msg_dict)
            self.pub_map.publish(grid)
            self.counts["map"] += 1
            self.last_map_dims = (grid.info.width, grid.info.height)
        elif topic == self.args.scan_topic:
            self.pub_scan.publish(parse_laser_scan(msg_dict))
            self.counts["scan"] += 1
        elif topic == "/tf":
            tfs = [parse_transform_stamped(t) for t in msg_dict.get("transforms", [])]
            if tfs:
                self.pub_tf.publish(TFMessage(transforms=tfs))
                self.counts["tf"] += 1
        elif topic == "/tf_static":
            changed = False
            for raw_tf in msg_dict.get("transforms", []):
                tf_msg = parse_transform_stamped(raw_tf)
                key = (tf_msg.header.frame_id, tf_msg.child_frame_id)
                self.static_tf_cache[key] = tf_msg
                changed = True
            if changed:
                self.pub_tf_static.publish(TFMessage(transforms=list(self.static_tf_cache.values())))
                self.counts["tf_static"] += 1
        elif topic == self.args.odom_topic:
            self.pub_odom.publish(parse_odom(msg_dict))
            self.counts["odom"] += 1
        elif topic == "/team2_mission/patrol_path":
            self.pub_patrol_path.publish(parse_path(msg_dict))
            self.counts["path"] += 1
        elif topic == "/move_base/GlobalPlanner/plan":
            self.pub_global_plan.publish(parse_path(msg_dict))
            self.counts["path"] += 1
        elif topic == "/team2_mission/baskets":
            self.pub_baskets.publish(parse_marker_array(msg_dict))
            self.counts["baskets"] += 1


def subscribe_topics(ws, args):
    subs = [
        {"op": "subscribe", "id": "sub_map", "topic": args.map_topic, "type": "nav_msgs/OccupancyGrid",
         "throttle_rate": args.map_throttle_ms, "queue_length": 1},
        {"op": "subscribe", "id": "sub_scan", "topic": args.scan_topic, "type": "sensor_msgs/LaserScan",
         "throttle_rate": args.scan_throttle_ms, "queue_length": 1},
        {"op": "subscribe", "id": "sub_tf", "topic": "/tf", "type": "tf2_msgs/TFMessage",
         "throttle_rate": args.tf_throttle_ms, "queue_length": 20},
        {"op": "subscribe", "id": "sub_tf_static", "topic": "/tf_static", "type": "tf2_msgs/TFMessage",
         "throttle_rate": 0, "queue_length": 10},
        {"op": "subscribe", "id": "sub_odom", "topic": args.odom_topic, "type": "nav_msgs/Odometry",
         "throttle_rate": 100, "queue_length": 1},
        {"op": "subscribe", "id": "sub_patrol_path", "topic": "/team2_mission/patrol_path", "type": "nav_msgs/Path",
         "throttle_rate": 200, "queue_length": 1},
        {"op": "subscribe", "id": "sub_global_plan", "topic": "/move_base/GlobalPlanner/plan", "type": "nav_msgs/Path",
         "throttle_rate": 200, "queue_length": 1},
        {"op": "subscribe", "id": "sub_baskets", "topic": "/team2_mission/baskets", "type": "visualization_msgs/MarkerArray",
         "throttle_rate": 200, "queue_length": 1},
    ]
    for s in subs:
        ws.send_text(json.dumps(s))


def main():
    ap = argparse.ArgumentParser(description="Relay live JetAuto ROS 1 SLAM topics over rosbridge to ROS 2 rviz2")
    ap.add_argument("--ip", default="10.147.215.240", help="JetAuto IP address (default: 10.147.215.240)")
    ap.add_argument("--port", type=int, default=9090, help="rosbridge_websocket port (default: 9090)")
    ap.add_argument("--map-topic", default="/map", help="ROS 1 OccupancyGrid topic (default: /map)")
    ap.add_argument("--scan-topic", default="/scan", help="ROS 1 LaserScan topic (default: /scan)")
    ap.add_argument("--odom-topic", default="/odom", help="ROS 1 Odometry topic (default: /odom)")
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_urdf = os.path.join(repo_root, "jetauto_description", "jetauto_pro.urdf")
    ap.add_argument("--map-throttle-ms", type=int, default=500, help="Min ms between /map frames (default: 500)")
    ap.add_argument("--scan-throttle-ms", type=int, default=100, help="Min ms between /scan frames (default: 100)")
    ap.add_argument("--tf-throttle-ms", type=int, default=0, help="Min ms between /tf frames; 0 preserves arm joint updates (default: 0)")
    ap.add_argument("--urdf", default=default_urdf, help="Path to local jetauto_pro.urdf for /robot_description (RobotModel)")
    args = ap.parse_args()

    rclpy.init()
    node = RosbridgeToRos2SlamBridge(args)
    if node.robot_desc_xml:
        print(f"[URDF] Published /robot_description ({len(node.robot_desc_xml)} bytes) from {args.urdf}")
    stop_event = threading.Event()

    def handle_sig(_sig, _frame):
        stop_event.set()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print(f"Starting JetAuto SLAM -> ROS 2 Jazzy bridge targeting ws://{args.ip}:{args.port} (Ctrl+C to quit)")
    last_log_t = time.time()
    while not stop_event.is_set() and rclpy.ok():
        ws = SimpleWebSocketClient(args.ip, args.port)
        try:
            ws.connect()
            subscribe_topics(ws, args)
            node.publish_robot_description()
            print(f"[CONNECTED] Subscribed to {args.map_topic}, {args.scan_topic}, /tf, /tf_static, {args.odom_topic}")
            while not stop_event.is_set() and rclpy.ok():
                msg = ws.recv_message()
                if isinstance(msg, str):
                    node.handle_rosbridge_payload(msg)
                now = time.time()
                if (now - last_log_t) >= 5.0:
                    last_log_t = now
                    c = node.counts
                    w, h = node.last_map_dims
                    print(
                        f"[LIVE] map={c['map']} ({w}x{h}), scan={c['scan']}, "
                        f"tf={c['tf']}, tf_static={c['tf_static']}, odom={c['odom']}, baskets={c['baskets']}"
                    )
        except Exception as exc:
            if stop_event.is_set():
                break
            print(f"[WARN] Connection lost ({exc}); retrying in 1.5s...", file=sys.stderr)
            time.sleep(1.5)
        finally:
            ws.close()

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
