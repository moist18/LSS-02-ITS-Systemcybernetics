"""
ROS 2 Subscriber and Telemetry State Store for LSS-02 USV Cockpit.
Maintains live vehicle state, sensor telemetry, and topic health diagnostics.
Includes vision data from visionDepth.py:
  - /robot/vision/navigation  → CompressedImage JPEG frames (MJPEG stream buffer)
  - /robot/vision/raw_yaw     → Int32  (RC yaw command)
  - /robot/vision/depth_distance → Float32 (closest obstacle distance in meters)
  - /detect/object/bool       → Bool   (any object detected)
  - /detect/left_buoy/score   → Float32 (PGF score for left buoy candidate)
  - /detect/right_buoy/score  → Float32 (PGF score for right buoy candidate)
"""
import copy
import logging
import math
import random
import threading
import time
from collections import deque
from typing import Any, Dict, Optional

from .ros_connection import ros_connection, RCLPY_AVAILABLE

logger = logging.getLogger("ros_subscriber")


class ROSSubscriber:
    """
    Subscribes to ROS 2 topics and buffers incoming telemetry in a thread-safe dict.
    Provides fallback simulation data generation if running without physical hardware.
    """
    _instance: Optional["ROSSubscriber"] = None

    def __new__(cls, *args, **kwargs):
        if not cls._instance:
            cls._instance = super(ROSSubscriber, cls).__new__(cls)
        return cls._instance

    def __init__(self):
        if hasattr(self, "_initialized") and self._initialized:
            return
        self._initialized = True
        self._lock = threading.Lock()
        
        # Subscriptions dict
        self._subscriptions = {}

        # Vision: circular buffer of raw JPEG bytes from /robot/vision/navigation
        # maxlen=1 keeps only the latest frame (no memory growth)
        self._vision_frame_lock = threading.Lock()
        self._latest_vision_jpeg: Optional[bytes] = None

        # LiDAR: rendered bird's-eye-view JPEG from /livox/lidar PointCloud2
        self._lidar_frame_lock = threading.Lock()
        self._latest_lidar_jpeg: Optional[bytes] = None
        self._lidar_last_render = 0.0
        
        # Topic health tracking (message count, last timestamp, estimated Hz)
        self._topic_stats: Dict[str, Dict[str, Any]] = {
            "/cmd_vel": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 12.0},
            "/yolo_detector": {"count": 0, "last_time": 0.0, "hz": 30.0, "latency_ms": 18.0},
            "/odom_filtered": {"count": 0, "last_time": 0.0, "hz": 50.0, "latency_ms": 8.0},
            "/sensors/battery_state": {"count": 0, "last_time": 0.0, "hz": 10.0, "latency_ms": 4.0},
            "/mavros/global_position/global": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/sonar/bathymetry_raw": {"count": 0, "last_time": 0.0, "hz": 20.0, "latency_ms": 15.0},
            "/robot/cpu": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/robot/gpu": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/robot/vision/navigation": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/robot/vision/raw_yaw": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/robot/vision/depth_distance": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/detect/object/bool": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/detect/left_buoy/score": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/detect/right_buoy/score": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/livox/lidar": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
            "/robot/lidar": {"count": 0, "last_time": 0.0, "hz": 0.0, "latency_ms": 0.0},
        }

        # Cached telemetry state matching frontend cockpit widgets
        self._telemetry: Dict[str, Any] = {
            "timestamp": time.time(),
            "emergency_armed": False,
            "mode": "MANUAL",  # MANUAL, AUTO_WAYPOINT, DOCKING, HOLD
            "subsystems": {
                "gps": True,
                "compass": True,
                "vision": True,
                "lidar": True,
            },
            "navigation": {
                "latitude": -7.286340,    # ITS Surabaya Marine Basin baseline
                "longitude": 112.795933,
                "altitude": 1.2,
                "heading_deg": 214.0,     # HDG 214° SW
                "heading_label": "214° SW",
                "surge_velocity": 1.45,   # m/s
                "sway_velocity": 0.02,    # m/s
                "yaw_rate": -0.04,        # rad/s
                "knots": round(1.45 * 1.94384, 2),
                "roll": 0.5,
                "pitch": -0.8,
                "yaw": -2.55,
                "target_surge_limit": 1.45,
            },
            "thrusters": {
                "port_rpm": 1450,
                "stbd_rpm": 1479,
                "port_percent": 72,
                "stbd_percent": 74,
                "power_watts": 385.0,
            },
            "battery": {
                "voltage": 25.2,
                "current": 15.3,
                "percentage": 96.0,
                "temperature": 32.4,
                "type": "LiPo 6S",
                "capacity_ah": 22.0,
                "health": "Optimal",
            },
            "environment": {
                "water_temp_c": 28.4,
                "ambient_temp_c": 31.0,
                "pod_temp_c": 36.2,
                "humidity_percent": 68.5,
                "ph_level": 7.82,
                "cooling_flow_lpm": 3.4,
                "cooling_status": "NORMAL",
                "cpu_usage_percent": 0.0,
                "gpu_usage_percent": 0.0,
            },
            "sonar": {
                "depth_meters": 4.85,
                "frequency_khz": 200,
                "bottom_echo_db": -14.2,
                "profile_status": "CHIRP_LOCKED",
            },
            "detections": {
                "active_target": "Buoy_04",
                "confidence": 0.94,
                "target_distance_m": 12.8,
                "target_bearing_deg": -15.2,
                # Live fields populated by visionDepth.py subscribers
                "object_detected": False,
                "raw_yaw": 1500,
                "depth_distance_m": -1.0,
                "left_buoy_score": 0.0,
                "right_buoy_score": 0.0,
                "vision_fps": 0.0,
                "vision_stream_active": False,
            },
            # ── LiDAR: Livox MID-360 bird's-eye-view stream ──────────────────
            "lidar": {
                "stream_active": False,
                "fps": 0.0,
                "point_count": 0,
                "min_range_m": 0.0,
                "max_range_m": 0.0,
                "detected_objects": 0,
                "detection_bool": False,
            },
            "mission": {
                "current_id": "NONE",
                "status": "IDLE",
                "progress_percent": 0.0,
                "active_waypoint_index": 0,
                "total_waypoints": 0,
                "distance_to_wp_m": 0.0,
            }
        }

    def setup_subscribers(self):
        """Initializes ROS 2 subscribers if node is available."""
        node = ros_connection.get_node()
        if not node or not RCLPY_AVAILABLE:
            logger.info("ROSSubscriber: Running simulated subscriber loop.")
            return

        try:
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import BatteryState, CompressedImage, NavSatFix
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import Bool, Float32, Int32, String

            # Odometry subscription
            self._subscriptions["odom"] = node.create_subscription(
                Odometry,
                "/odom_filtered",
                self._odom_callback,
                10
            )

            # Battery state subscription
            self._subscriptions["battery"] = node.create_subscription(
                BatteryState,
                "/sensors/battery_state",
                self._battery_callback,
                10
            )

            # GPS fix (MAVROS) → live vessel position for the map
            self._subscriptions["gps_fix"] = node.create_subscription(
                NavSatFix,
                "/mavros/global_position/global",
                self._gps_callback,
                qos_profile_sensor_data,
            )

            # Operator mode name (String: manual/neutral/auto) from remote_node.
            # NOTE: /robot/mode itself is a Bool (RC auto flag) and must not be
            # re-published here with a different type.
            self._subscriptions["mode"] = node.create_subscription(
                String,
                "/robot/mode_name",
                self._mode_callback,
                10
            )

            # Cmd vel monitoring
            self._subscriptions["cmd_vel"] = node.create_subscription(
                Twist,
                "/cmd_vel",
                self._cmd_vel_callback,
                10
            )

            # Mission state
            self._subscriptions["mission"] = node.create_subscription(
                String,
                "/robot/mission",
                self._mission_callback,
                10
            )

            # ── Vision: visionDepth.py publishers ────────────────────────────
            # Compressed JPEG annotated frame (MJPEG stream source)
            self._subscriptions["vision_nav"] = node.create_subscription(
                CompressedImage,
                "/robot/vision/navigation",
                self._vision_navigation_callback,
                10
            )

            # RC yaw command (1000-2000 µs range, mid=1500 = straight)
            self._subscriptions["vision_raw_yaw"] = node.create_subscription(
                Int32,
                "/robot/vision/raw_yaw",
                self._vision_raw_yaw_callback,
                10
            )

            # Closest detected object distance from RealSense depth (meters, -1=invalid)
            self._subscriptions["vision_depth"] = node.create_subscription(
                Float32,
                "/robot/vision/depth_distance",
                self._vision_depth_callback,
                10
            )

            # Boolean: any YOLO object detected this frame
            self._subscriptions["obj_bool"] = node.create_subscription(
                Bool,
                "/detect/object/bool",
                self._obj_detection_callback,
                10
            )

            # PGF scoring: how well each side is covered by a buoy candidate
            self._subscriptions["left_score"] = node.create_subscription(
                Float32,
                "/detect/left_buoy/score",
                self._left_score_callback,
                10
            )
            self._subscriptions["right_score"] = node.create_subscription(
                Float32,
                "/detect/right_buoy/score",
                self._right_score_callback,
                10
            )
            # ─────────────────────────────────────────────────────────────────

            # Jetson compute utilization
            self._subscriptions["cpu"] = node.create_subscription(
                Float32,
                "/robot/cpu",
                self._cpu_callback,
                10
            )

            self._subscriptions["gpu"] = node.create_subscription(
                Float32,
                "/robot/gpu",
                self._gpu_callback,
                10
            )

            # ── LiDAR: Livox MID-360 ─────────────────────────────────────────
            # Raw PointCloud2 from Livox driver — rendered to BEV JPEG
            from sensor_msgs.msg import PointCloud2
            import rclpy.qos as _qos
            _lidar_qos = _qos.QoSProfile(
                reliability=_qos.ReliabilityPolicy.BEST_EFFORT,
                history=_qos.HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self._subscriptions["lidar_cloud"] = node.create_subscription(
                PointCloud2,
                "/livox/lidar",
                self._lidar_cloud_callback,
                _lidar_qos,
            )

            # Detection bool from livox.cpp node
            self._subscriptions["lidar_bool"] = node.create_subscription(
                Bool,
                "/robot/lidar",
                self._lidar_bool_callback,
                _lidar_qos,
            )
            # ─────────────────────────────────────────────────────────────────

            logger.info("ROS 2 subscribers attached successfully.")
        except Exception as e:
            logger.error(f"Failed to setup ROS 2 subscribers: {e}")

    # --- ROS Callbacks ---
    def _update_stats(self, topic: str):
        now = time.time()
        stat = self._topic_stats.get(topic)
        if stat:
            stat["count"] += 1
            dt = now - stat["last_time"]
            if dt > 0:
                inst_hz = 1.0 / dt
                stat["hz"] = round(0.8 * stat["hz"] + 0.2 * inst_hz, 1)
            stat["last_time"] = now

    def _gps_callback(self, msg):
        self._update_stats("/mavros/global_position/global")
        with self._lock:
            lat = float(msg.latitude)
            lon = float(msg.longitude)
            nav = self._telemetry["navigation"]
            if math.isfinite(lat) and math.isfinite(lon) and not (lat == 0.0 and lon == 0.0):
                nav["latitude"] = round(lat, 7)
                nav["longitude"] = round(lon, 7)
            if math.isfinite(msg.altitude):
                nav["altitude"] = round(float(msg.altitude), 2)
            self._telemetry["subsystems"]["gps"] = msg.status.status >= 0
            self._telemetry["timestamp"] = time.time()

    def _odom_callback(self, msg):
        self._update_stats("/odom_filtered")
        with self._lock:
            x_dot = msg.twist.twist.linear.x
            yaw_rate = msg.twist.twist.angular.z
            nav = self._telemetry["navigation"]
            nav["surge_velocity"] = round(x_dot, 2)
            nav["yaw_rate"] = round(yaw_rate, 2)
            nav["knots"] = round(x_dot * 1.94384, 2)
            
            # Thruster RPM estimation
            port_rpm = int((x_dot / 2.0) * 2000)
            self._telemetry["thrusters"]["port_rpm"] = max(0, port_rpm)
            self._telemetry["thrusters"]["stbd_rpm"] = max(0, int(port_rpm * 1.02))
            self._telemetry["thrusters"]["port_percent"] = min(100, int((port_rpm / 2000) * 100))
            self._telemetry["thrusters"]["stbd_percent"] = min(100, int((port_rpm * 1.02 / 2000) * 100))
            self._telemetry["timestamp"] = time.time()

    def _battery_callback(self, msg):
        self._update_stats("/sensors/battery_state")
        with self._lock:
            bat = self._telemetry["battery"]
            bat["voltage"] = round(float(msg.voltage), 2)
            bat["percentage"] = round(float(msg.percentage * 100.0 if msg.percentage <= 1.0 else msg.percentage), 1)
            bat["current"] = round(float(msg.current), 2)
            self._telemetry["timestamp"] = time.time()

    def _mode_callback(self, msg):
        with self._lock:
            raw = str(msg.data).strip()
            mapping = {"manual": "MANUAL", "neutral": "NEUTRAL", "auto": "AUTO"}
            self._telemetry["mode"] = mapping.get(raw.lower(), raw.upper() or "UNKNOWN")
            self._telemetry["timestamp"] = time.time()

    def _cmd_vel_callback(self, msg):
        self._update_stats("/cmd_vel")

    def _mission_callback(self, msg):
        with self._lock:
            self._telemetry["mission"]["status"] = str(msg.data)
            self._telemetry["timestamp"] = time.time()

    # ── Vision callbacks (visionDepth.py) ────────────────────────────────────

    def _vision_navigation_callback(self, msg):
        """Buffer latest annotated JPEG frame from /robot/vision/navigation."""
        self._update_stats("/robot/vision/navigation")
        # msg.data is bytes of a JPEG-encoded image (CompressedImage, format='jpeg')
        raw = bytes(msg.data)
        with self._vision_frame_lock:
            self._latest_vision_jpeg = raw
        # Mark stream as active and track FPS
        with self._lock:
            det = self._telemetry["detections"]
            det["vision_stream_active"] = True
            stat = self._topic_stats.get("/robot/vision/navigation", {})
            det["vision_fps"] = round(stat.get("hz", 0.0), 1)
            self._telemetry["timestamp"] = time.time()

    def _vision_raw_yaw_callback(self, msg):
        """RC yaw command (1000-2000 µs, 1500 = centre/straight)."""
        self._update_stats("/robot/vision/raw_yaw")
        with self._lock:
            self._telemetry["detections"]["raw_yaw"] = int(msg.data)
            self._telemetry["timestamp"] = time.time()

    def _vision_depth_callback(self, msg):
        """Closest detected object depth in metres (-1 = no valid reading)."""
        self._update_stats("/robot/vision/depth_distance")
        with self._lock:
            dist = round(float(msg.data), 2)
            self._telemetry["detections"]["depth_distance_m"] = dist
            # Also mirror into legacy target_distance_m so existing widgets work
            if dist > 0:
                self._telemetry["detections"]["target_distance_m"] = dist
            self._telemetry["timestamp"] = time.time()

    def _obj_detection_callback(self, msg):
        """True when at least one YOLO object is detected in the current frame."""
        with self._lock:
            self._telemetry["detections"]["object_detected"] = bool(msg.data)
            self._telemetry["timestamp"] = time.time()

    def _left_score_callback(self, msg):
        """PGF gap score for the left buoy candidate."""
        with self._lock:
            self._telemetry["detections"]["left_buoy_score"] = round(float(msg.data), 3)
            self._telemetry["timestamp"] = time.time()

    def _right_score_callback(self, msg):
        """PGF gap score for the right buoy candidate."""
        with self._lock:
            self._telemetry["detections"]["right_buoy_score"] = round(float(msg.data), 3)
            self._telemetry["timestamp"] = time.time()

    def _cpu_callback(self, msg):
        self._update_stats("/robot/cpu")
        with self._lock:
            usage = max(0.0, min(100.0, float(msg.data)))
            self._telemetry["environment"]["cpu_usage_percent"] = round(usage, 1)
            self._telemetry["timestamp"] = time.time()

    def _gpu_callback(self, msg):
        self._update_stats("/robot/gpu")
        with self._lock:
            usage = max(0.0, min(100.0, float(msg.data)))
            self._telemetry["environment"]["gpu_usage_percent"] = round(usage, 1)
            self._telemetry["timestamp"] = time.time()

    # ── LiDAR callbacks (Livox MID-360) ──────────────────────────────────────

    @staticmethod
    def _pointcloud2_to_xyz(msg):
        """Extract (x, y, z) as an (N, 3) float32 array from a PointCloud2 message."""
        try:
            import numpy as np
        except Exception:
            return None

        n = int(msg.width) * int(msg.height)
        if n <= 0:
            return None

        type_map = {1: "i1", 2: "u1", 3: "<i2", 4: "<u2", 5: "<i4", 6: "<u4", 7: "<f4", 8: "<f8"}
        offsets, formats = {}, {}
        for field in msg.fields:
            if field.name in ("x", "y", "z"):
                fmt = type_map.get(int(field.datatype))
                if fmt is None:
                    return None
                offsets[field.name] = int(field.offset)
                formats[field.name] = fmt

        if len(offsets) != 3:
            return None

        dtype = np.dtype({
            "names": ["x", "y", "z"],
            "formats": [formats["x"], formats["y"], formats["z"]],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": int(msg.point_step),
        })

        try:
            arr = np.frombuffer(bytes(msg.data), dtype=dtype, count=n)
        except Exception:
            return None

        return np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32)

    def _lidar_cloud_callback(self, msg):
        """Render /livox/lidar PointCloud2 into a bird's-eye-view JPEG frame."""
        self._update_stats("/livox/lidar")

        now = time.time()
        # Render at most ~12 fps regardless of the incoming cloud rate.
        if now - self._lidar_last_render < 0.08:
            return
        self._lidar_last_render = now

        try:
            import numpy as np
            import cv2
        except Exception as e:
            logger.warning(f"LiDAR render skipped (numpy/cv2 unavailable): {e}")
            return

        xyz = self._pointcloud2_to_xyz(msg)
        if xyz is None or len(xyz) == 0:
            return

        x, y = xyz[:, 0], xyz[:, 1]
        rng = np.sqrt(x * x + y * y)

        max_range = 30.0
        valid = np.isfinite(rng) & (rng > 0.15) & (rng <= max_range)
        if not np.any(valid):
            return

        x, y, rng = x[valid], y[valid], rng[valid]

        # Downsample large clouds for rendering performance.
        if len(rng) > 40000:
            step = len(rng) // 40000 + 1
            x, y, rng = x[::step], y[::step], rng[::step]

        size = 480
        scale = (size / 2.0 - 20.0) / max_range
        img = np.zeros((size, size, 3), np.uint8)

        # x = forward (up on image), y = left (left on image)
        px = np.clip((size / 2.0 - y * scale).astype(np.int32), 0, size - 1)
        py = np.clip((size / 2.0 - x * scale).astype(np.int32), 0, size - 1)

        norm = np.clip(rng / max_range, 0.0, 1.0)
        colors = cv2.applyColorMap(
            (norm * 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_JET
        ).reshape(-1, 3)
        img[py, px] = colors

        # Range rings + ego marker + label
        centre = (size // 2, size // 2)
        for r_m in (5, 10, 20):
            cv2.circle(img, centre, int(r_m * scale), (60, 60, 60), 1)
        cv2.circle(img, centre, 6, (255, 255, 255), -1)
        cv2.putText(img, f"{len(rng)} pts  max {max_range:.0f}m", (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)

        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if not ok:
            return

        with self._lidar_frame_lock:
            self._latest_lidar_jpeg = buf.tobytes()

        with self._lock:
            lidar = self._telemetry["lidar"]
            lidar["point_count"] = int(len(rng))
            lidar["min_range_m"] = round(float(rng.min()), 2)
            lidar["max_range_m"] = round(float(rng.max()), 2)
            lidar["stream_active"] = True
            stat = self._topic_stats.get("/livox/lidar", {})
            lidar["fps"] = round(stat.get("hz", 0.0), 1)
            self._telemetry["timestamp"] = time.time()

    def _lidar_bool_callback(self, msg):
        """Detection flag from livox.cpp on /robot/lidar."""
        self._update_stats("/robot/lidar")
        with self._lock:
            lidar = self._telemetry["lidar"]
            lidar["detection_bool"] = bool(msg.data)
            lidar["detected_objects"] = 1 if msg.data else 0
            self._telemetry["timestamp"] = time.time()

    # ─────────────────────────────────────────────────────────────────────────

    def get_latest_vision_jpeg(self) -> Optional[bytes]:
        """Returns the most recent annotated JPEG frame, or None if expired/not received."""
        stat = self._topic_stats.get("/robot/vision/navigation", {})
        last_time = stat.get("last_time", 0.0)
        # Expire frame if older than 2.5 seconds
        if last_time <= 0 or (time.time() - last_time > 2.5):
            return None
        with self._vision_frame_lock:
            return self._latest_vision_jpeg

    def get_latest_lidar_jpeg(self) -> Optional[bytes]:
        """Returns the most recent rendered LiDAR BEV frame, or None if expired/not received."""
        stat = self._topic_stats.get("/livox/lidar", {})
        last_time = stat.get("last_time", 0.0)
        # Expire frame if older than 2.5 seconds
        if last_time <= 0 or (time.time() - last_time > 2.5):
            return None
        with self._lidar_frame_lock:
            return self._latest_lidar_jpeg

    # --- Simulated Telemetry Updater ---
    def update_simulated_step(self, dt: float = 0.1):
        """Generates realistic slight sensor variations when running without hardware."""
        with self._lock:
            now = time.time()
            self._telemetry["timestamp"] = now
            nav = self._telemetry["navigation"]
            
            # Subtle pitch/roll water oscillations
            t = now * 1.5
            nav["roll"] = round(0.8 * math.sin(t) + 0.2 * math.sin(2.3 * t), 2)
            nav["pitch"] = round(-0.5 * math.cos(t * 0.9) + 0.2 * math.cos(3.1 * t), 2)
            
            # Subtle jitter on depth and sensors
            env = self._telemetry["environment"]
            env["pod_temp_c"] = round(36.0 + 0.5 * math.sin(now * 0.05), 1)
            env["humidity_percent"] = round(68.5 + 0.8 * math.sin(now * 0.02), 1)
            env["ph_level"] = round(7.82 + 0.02 * math.sin(now * 0.03), 2)
            env["cpu_usage_percent"] = round(
                max(0.0, min(100.0, 38.0 + 14.0 * math.sin(now * 0.3) + random.uniform(-2.0, 2.0))), 1
            )
            env["gpu_usage_percent"] = round(
                max(0.0, min(100.0, 52.0 + 22.0 * math.sin(now * 0.2 + 1.0) + random.uniform(-3.0, 3.0))), 1
            )

            sonar = self._telemetry["sonar"]
            sonar["depth_meters"] = round(4.85 + 0.05 * math.sin(now * 0.2), 2)

    # --- Getters & Setters ---
    def get_telemetry(self) -> Dict[str, Any]:
        """Returns deep copy of current vehicle telemetry."""
        with self._lock:
            # Check vision stream activity timeout (2.5 seconds threshold)
            nav_stat = self._topic_stats.get("/robot/vision/navigation", {})
            last_nav_time = nav_stat.get("last_time", 0.0)
            now = time.time()
            is_active = (now - last_nav_time < 2.5) if last_nav_time > 0 else False
            self._telemetry["detections"]["vision_stream_active"] = is_active
            if not is_active:
                self._telemetry["detections"]["vision_fps"] = 0.0

            # Check LiDAR stream activity timeout (2.5 seconds threshold)
            lidar_stat = self._topic_stats.get("/livox/lidar", {})
            last_lidar_time = lidar_stat.get("last_time", 0.0)
            is_lidar_active = (now - last_lidar_time < 2.5) if last_lidar_time > 0 else False
            self._telemetry["lidar"]["stream_active"] = is_lidar_active
            if is_lidar_active:
                self._telemetry["lidar"]["fps"] = round(lidar_stat.get("hz", 0.0), 1)
            else:
                self._telemetry["lidar"]["fps"] = 0.0
            return copy.deepcopy(self._telemetry)

    def get_topic_stats(self) -> Dict[str, Dict[str, Any]]:
        """Returns topic health and frequency information."""
        with self._lock:
            return copy.deepcopy(self._topic_stats)

    def update_telemetry_field(self, section: str, key: str, value: Any):
        """Thread-safe update of specific telemetry attributes."""
        with self._lock:
            if section in self._telemetry and isinstance(self._telemetry[section], dict):
                self._telemetry[section][key] = value
            else:
                self._telemetry[key] = value
            self._telemetry["timestamp"] = time.time()


ros_subscriber = ROSSubscriber()
