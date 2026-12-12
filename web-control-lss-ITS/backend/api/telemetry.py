"""
Telemetry API Endpoints for LSS-02 USV Cockpit.
Provides real-time snapshots of vehicle sensors, navigation, power, and topic status.
Includes an MJPEG stream endpoint that relays annotated CV frames from visionDepth.py
via the /robot/vision/navigation ROS CompressedImage topic.
"""
import asyncio
from fastapi import APIRouter, Response
from fastapi.responses import StreamingResponse
from typing import Any, Dict

try:
    from ros.ros_subscriber import ros_subscriber
except ImportError:
    from ..ros.ros_subscriber import ros_subscriber

router = APIRouter(prefix="/api/telemetry", tags=["Telemetry"])


@router.get("/", response_model=Dict[str, Any])
@router.get("/overview", response_model=Dict[str, Any])
async def get_full_telemetry():
    """Returns complete real-time vehicle telemetry snapshot."""
    return ros_subscriber.get_telemetry()


@router.get("/topics", response_model=Dict[str, Any])
async def get_topic_diagnostics():
    """Returns frequency, message count, and latency for monitored ROS 2 topics."""
    return ros_subscriber.get_topic_stats()


@router.get("/navigation")
async def get_navigation_telemetry():
    """Returns vessel position, speed, heading, and attitude."""
    telem = ros_subscriber.get_telemetry()
    return telem.get("navigation", {})


@router.get("/battery")
async def get_battery_telemetry():
    """Returns battery state, voltage, current, and charge percentage."""
    telem = ros_subscriber.get_telemetry()
    return telem.get("battery", {})


@router.get("/environment")
async def get_environmental_telemetry():
    """Returns pod cooling, ambient water temperature, humidity, and pH levels."""
    telem = ros_subscriber.get_telemetry()
    return telem.get("environment", {})


@router.get("/sonar")
async def get_sonar_telemetry():
    """Returns sonar bathymetry depth profile, chirp frequency, and bottom echo echo."""
    telem = ros_subscriber.get_telemetry()
    return telem.get("sonar", {})


@router.get("/detections")
async def get_vision_detections():
    """Returns current active vision detection targets (buoys, docking markers)."""
    telem = ros_subscriber.get_telemetry()
    return telem.get("detections", {})


@router.get("/lidar")
async def get_lidar_telemetry():
    """Returns LiDAR stream stats: point count, range, FPS, and detection flag."""
    telem = ros_subscriber.get_telemetry()
    return telem.get("lidar", {})


# ── MJPEG stream: relay annotated CV frames from visionDepth.py ──────────────

_BOUNDARY = b"frame"


async def _mjpeg_generator():
    """
    Async generator that yields MJPEG multipart frames pulled from the
    latest JPEG buffer populated by /robot/vision/navigation ROS topic.
    Falls back to a 1-second poll when no new frame has arrived yet.
    """
    _last_frame: bytes | None = None
    while True:
        jpeg = ros_subscriber.get_latest_vision_jpeg()
        if jpeg and jpeg is not _last_frame:
            _last_frame = jpeg
            yield (
                b"--" + _BOUNDARY + b"\r\n"
                b"Content-Type: image/jpeg\r\n\r\n"
                + jpeg
                + b"\r\n"
            )
            await asyncio.sleep(0.033)   # ~30 fps cap (matches visionDepth FPS target)
        else:
            await asyncio.sleep(0.05)    # wait for next ROS frame


@router.get(
    "/vision/stream",
    summary="MJPEG stream of annotated CV output from visionDepth.py",
    responses={200: {"content": {"multipart/x-mixed-replace": {}}}},
)
async def vision_mjpeg_stream():
    """
    Streams the annotated YOLO/PGF vision feed from the robot's
    /robot/vision/navigation ROS topic as a browser-compatible MJPEG stream.
    Connect via <img src="/api/telemetry/vision/stream"> in the frontend.
    """
    return StreamingResponse(
        _mjpeg_generator(),
        media_type=f"multipart/x-mixed-replace; boundary={_BOUNDARY.decode()}",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )


# ── MJPEG stream: relay rendered LiDAR BEV frames from /livox/lidar ──────────


async def _lidar_mjpeg_generator():
    """
    Async generator that yields MJPEG multipart frames pulled from the latest
    rendered bird's-eye-view buffer populated by /livox/lidar PointCloud2.
    """
    _last_frame: bytes | None = None
    while True:
        jpeg = ros_subscriber.get_latest_lidar_jpeg()
        if jpeg and jpeg is not _last_frame:
            _last_frame = jpeg
            yield (
                b"--" + _BOUNDARY + b"\r\n"
                b"Content-Type: image/jpeg\r\n\r\n"
                + jpeg
                + b"\r\n"
            )
            await asyncio.sleep(0.05)    # ~20 fps cap (render is throttled upstream)
        else:
            await asyncio.sleep(0.05)    # wait for next rendered frame


@router.get(
    "/lidar/stream",
    summary="MJPEG stream of rendered LiDAR bird's-eye-view from /livox/lidar",
    responses={200: {"content": {"multipart/x-mixed-replace": {}}}},
)
async def lidar_mjpeg_stream():
    """
    Streams the rendered Livox MID-360 point cloud (bird's-eye-view) as a
    browser-compatible MJPEG stream.
    Connect via <img src="/api/telemetry/lidar/stream"> in the frontend.
    """
    return StreamingResponse(
        _lidar_mjpeg_generator(),
        media_type=f"multipart/x-mixed-replace; boundary={_BOUNDARY.decode()}",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )
