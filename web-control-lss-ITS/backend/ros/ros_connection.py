"""
ROS 2 Connection and Node Lifecycle Manager for LSS-02 USV.
Handles rclpy initialization, node creation, multi-threaded spinning,
and transparent fallback to simulated mode if ROS 2 is not present.
"""
import logging
import threading
import time
from typing import Optional

try:
    from config import settings
except ImportError:
    from ..config import settings

logger = logging.getLogger("ros_connection")
logging.basicConfig(level=logging.INFO)

RCLPY_AVAILABLE = False
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    RCLPY_AVAILABLE = True
except Exception as e:
    logger.warning(
        f"rclpy not available in current runtime ({e}). "
        "Operating in simulated/gateway bridge mode."
    )


class ROSConnection:
    """
    Singleton class managing the ROS 2 node lifecycle and executor thread.
    """
    _instance: Optional["ROSConnection"] = None

    def __new__(cls, *args, **kwargs):
        if not cls._instance:
            cls._instance = super(ROSConnection, cls).__new__(cls)
        return cls._instance

    def __init__(self):
        if hasattr(self, "_initialized") and self._initialized:
            return
        self._initialized = True
        self.node: Optional[object] = None
        self.executor: Optional[object] = None
        self.thread: Optional[threading.Thread] = None
        self.is_running: bool = False
        self.is_simulated: bool = not RCLPY_AVAILABLE
        self.connected_since: Optional[float] = None
        self.rosbridge_connected: bool = False
        self._rosbridge_thread: Optional[threading.Thread] = None
        self._rosbridge_stop = threading.Event()
        self._lock = threading.Lock()

    @property
    def native_ros_connected(self) -> bool:
        """True when a native rclpy node is running (not the simulation fallback)."""
        return bool(self.is_running and not self.is_simulated)

    @property
    def is_connected(self) -> bool:
        """True when the backend has an active WebSocket link to rosbridge."""
        return bool(self.rosbridge_connected)

    def start(self):
        """Initializes ROS 2 node and starts executor in background thread."""
        with self._lock:
            if self.is_running:
                logger.info("ROSConnection is already running.")
                return

            if RCLPY_AVAILABLE:
                try:
                    if not rclpy.ok():
                        rclpy.init(args=None)
                    
                    self.node = Node(settings.ROS_NODE_NAME)
                    self.executor = MultiThreadedExecutor()
                    self.executor.add_node(self.node)

                    self.is_running = True
                    self.is_simulated = False
                    self.connected_since = time.time()

                    self.thread = threading.Thread(
                        target=self._spin_worker,
                        daemon=True,
                        name="ROS2_Executor_Thread"
                    )
                    self.thread.start()
                    logger.info(f"ROS 2 Node '{settings.ROS_NODE_NAME}' initialized successfully.")
                    self._start_rosbridge_monitor()
                    return
                except Exception as e:
                    logger.error(f"Failed to initialize rclpy node: {e}. Switching to simulation fallback.")
                    self.is_simulated = True

            # Simulation / Standalone Mode
            self.is_running = True
            self.is_simulated = True
            self.connected_since = time.time()
            logger.info("ROSConnection initialized in SIMULATION / STANDALONE mode.")
            self._start_rosbridge_monitor()

    def _start_rosbridge_monitor(self):
        """Starts a background monitor that keeps track of the rosbridge WebSocket link."""
        self._rosbridge_stop.clear()
        if self._rosbridge_thread and self._rosbridge_thread.is_alive():
            return
        self._rosbridge_thread = threading.Thread(
            target=self._rosbridge_worker,
            daemon=True,
            name="ROSBridge_Status_Monitor",
        )
        self._rosbridge_thread.start()

    def _rosbridge_worker(self):
        """Runs the async rosbridge connection monitor in its own event loop."""
        try:
            import asyncio
            asyncio.run(self._rosbridge_loop())
        except Exception as e:
            logger.warning(f"ROSBridge monitor stopped: {e}")

    async def _rosbridge_loop(self):
        """Maintains a WebSocket connection to rosbridge and tracks its status."""
        import asyncio

        try:
            import websockets
        except Exception as e:
            logger.info(f"websockets package unavailable ({e}); rosbridge monitor disabled.")
            return

        url = settings.ROSBRIDGE_WS_URL
        while not self._rosbridge_stop.is_set():
            try:
                async with websockets.connect(url, open_timeout=2, close_timeout=1) as ws:
                    self.rosbridge_connected = True
                    logger.info(f"Connected to ROSBridge at {url}.")
                    while not self._rosbridge_stop.is_set():
                        try:
                            await asyncio.wait_for(ws.recv(), timeout=5)
                        except asyncio.TimeoutError:
                            # No traffic is normal; the socket is still open.
                            continue
                        except Exception:
                            break
            except Exception:
                if self.rosbridge_connected:
                    logger.warning(f"ROSBridge link to {url} lost.")
                self.rosbridge_connected = False
                await asyncio.sleep(3)
            finally:
                if self._rosbridge_stop.is_set():
                    self.rosbridge_connected = False
                else:
                    await asyncio.sleep(1)

        self.rosbridge_connected = False

    def _spin_worker(self):
        """Worker loop running the ROS 2 executor."""
        logger.info("ROS 2 background spin thread started.")
        try:
            if self.executor:
                self.executor.spin()
        except Exception as e:
            logger.error(f"Error in ROS 2 executor spin loop: {e}")
        finally:
            logger.info("ROS 2 background spin thread terminated.")

    def stop(self):
        """Gracefully halts executor and destroys node."""
        self._rosbridge_stop.set()
        self.rosbridge_connected = False
        with self._lock:
            if not self.is_running:
                return

            self.is_running = False
            if RCLPY_AVAILABLE and self.executor and self.node:
                try:
                    self.executor.shutdown()
                    self.node.destroy_node()
                    if rclpy.ok():
                        rclpy.shutdown()
                    logger.info("ROS 2 Node and Executor stopped cleanly.")
                except Exception as e:
                    logger.error(f"Error shutting down ROS 2: {e}")
            self.node = None
            self.executor = None
            self.connected_since = None

    def get_node(self):
        """Returns the active rclpy node or None if in simulation mode."""
        return self.node

    def get_status(self) -> dict:
        """Returns connection diagnostics and node health."""
        uptime = round(time.time() - self.connected_since, 2) if self.connected_since else 0.0
        return {
            "is_running": self.is_running,
            "is_simulated": self.is_simulated,
            "is_connected": self.is_connected,
            "native_ros_connected": self.native_ros_connected,
            "rosbridge_connected": self.rosbridge_connected,
            "rosbridge_url": settings.ROSBRIDGE_WS_URL,
            "node_name": settings.ROS_NODE_NAME,
            "domain_id": settings.ROS_DOMAIN_ID,
            "uptime_seconds": uptime,
            "rclpy_available": RCLPY_AVAILABLE,
        }


ros_connection = ROSConnection()
