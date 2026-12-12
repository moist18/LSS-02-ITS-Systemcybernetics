"""
Path Planning YAML persistence for LSS-02 USV Cockpit.

Keeps the backend template (``backend/datas/path_planning.yaml``) and the ROS 2
launcher configuration files in sync with the waypoint plan built from the map.
The ``/gps_navigation`` node reads the same parameter layout from those YAML
files, so writing them here makes the route persistent across node restarts.
"""
import copy
import logging
import os
import threading
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional

import yaml

try:
    from config import settings
except ImportError:
    from ..config import settings

logger = logging.getLogger("path_planning_yaml")

GPS_NAV_NODE = "/gps_navigation"
NAVIGATION_KEY = "navigation"
CUSTOM_TRAJECTORY = "CUSTOM"
CUSTOM_SLOT = "custom"
CUSTOM_FILENAME = "custom_path_planning.yaml"


class PathPlanningYamlStore:
    """Thread-safe writer for the ROS 2 path planning YAML configuration."""

    _instance: Optional["PathPlanningYamlStore"] = None

    def __new__(cls, *args, **kwargs):
        if not cls._instance:
            cls._instance = super(PathPlanningYamlStore, cls).__new__(cls)
        return cls._instance

    def __init__(self):
        if hasattr(self, "_initialized") and self._initialized:
            return
        self._initialized = True
        self._lock = threading.Lock()

        backend_dir = Path(__file__).resolve().parents[1]
        project_dir = backend_dir.parent
        repo_dir = project_dir.parent

        self.template_path = backend_dir / "datas" / "path_planning.yaml"
        self.custom_template_path = backend_dir / "datas" / CUSTOM_FILENAME
        self.config_dirs = [
            repo_dir / "main/src/launcher/config/navigation",
            repo_dir / "main/install/launcher/share/launcher/config/navigation",
        ]

    def _configured_paths(self) -> List[Path]:
        raw = getattr(settings, "ROS2_PATH_PLANNING_YAMLS", "") or ""
        paths = []
        for item in raw.replace(os.pathsep, ",").split(","):
            item = item.strip()
            if item:
                paths.append(Path(item).expanduser().resolve())
        return paths

    def _target_paths(self) -> List[Path]:
        """Discovers launcher YAML files that contain /gps_navigation parameters."""
        targets: List[Path] = []
        for directory in self.config_dirs:
            if not directory.is_dir():
                continue
            for path in sorted(directory.glob("*.yaml")):
                if path in targets or path.name == CUSTOM_FILENAME:
                    continue
                try:
                    data = self._read_yaml(path)
                except Exception as exc:
                    logger.warning(f"Cannot inspect ROS 2 YAML '{path}': {exc}")
                    continue
                if isinstance(data, dict) and GPS_NAV_NODE in data:
                    targets.append(path)

        for path in self._configured_paths():
            if path not in targets:
                targets.append(path)
        return targets

    def _custom_target_paths(self) -> List[Path]:
        """Returns the dedicated custom-plan YAML paths (created on demand)."""
        targets: List[Path] = []
        for directory in self.config_dirs:
            path = directory / CUSTOM_FILENAME
            if path not in targets:
                targets.append(path)
        return targets

    @staticmethod
    def _normalize_trajectory(trajectory: Optional[str]) -> Optional[str]:
        value = str(trajectory or CUSTOM_TRAJECTORY).upper().strip()
        if value in ("A", "B"):
            return value
        if value in ("CUSTOM", "C"):
            return CUSTOM_TRAJECTORY
        return None

    @staticmethod
    def _read_yaml(path: Path) -> Dict[str, Any]:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
        return data if isinstance(data, dict) else {}

    @staticmethod
    def _atomic_write(path: Path, data: Dict[str, Any]) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = path.with_name(f".{path.name}.tmp.{os.getpid()}")
        try:
            with open(tmp_path, "w", encoding="utf-8") as handle:
                yaml.safe_dump(
                    data,
                    handle,
                    sort_keys=False,
                    default_flow_style=False,
                    allow_unicode=True,
                )
            os.replace(tmp_path, path)
        finally:
            if tmp_path.exists():
                try:
                    tmp_path.unlink()
                except OSError:
                    pass

    @staticmethod
    def _normalize_waypoints(waypoints: Iterable[Dict[str, Any]]) -> List[Dict[str, float]]:
        normalized = []
        for index, wp in enumerate(waypoints):
            try:
                lat = float(wp.get("lat", wp.get("latitude")))
                lon = float(wp.get("lon", wp.get("longitude")))
                alt = float(wp.get("alt", wp.get("altitude", 0.0)) or 0.0)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"Waypoint index {index} has invalid coordinates: {exc}") from exc
            normalized.append({"latitude": lat, "longitude": lon, "altitude": alt})
        return normalized

    @staticmethod
    def _apply_plan(
        data: Dict[str, Any],
        slot: str,
        waypoints: List[Dict[str, float]],
        radius: Optional[float],
    ) -> Dict[str, Any]:
        root = data.setdefault(GPS_NAV_NODE, {})
        if not isinstance(root, dict):
            root = {}
            data[GPS_NAV_NODE] = root

        params = root.setdefault("ros__parameters", {})
        if not isinstance(params, dict):
            params = {}
            root["ros__parameters"] = params

        navigation = params.setdefault(NAVIGATION_KEY, {})
        if not isinstance(navigation, dict):
            navigation = {}
            params[NAVIGATION_KEY] = navigation

        if radius is not None:
            navigation["radius"] = float(radius)

        slot_key = f"waypoints_{slot}"
        slot = navigation.get(slot_key)
        if not isinstance(slot, dict):
            slot = {}

        for key in [key for key in slot if str(key).startswith("waypoint_")]:
            del slot[key]

        slot["count"] = len(waypoints)
        for index, waypoint in enumerate(waypoints):
            slot[f"waypoint_{index}"] = {
                "latitude": waypoint["latitude"],
                "longitude": waypoint["longitude"],
                "altitude": waypoint["altitude"],
            }

        navigation[slot_key] = slot
        return data

    def update_waypoints(
        self,
        waypoints: Iterable[Dict[str, Any]],
        trajectory: str = CUSTOM_TRAJECTORY,
        radius: Optional[float] = None,
    ) -> Dict[str, Any]:
        """
        Writes a waypoint plan into the backend template and the matching ROS 2
        launcher YAML. Trajectory ``CUSTOM`` is stored in a dedicated
        ``custom_path_planning.yaml`` (``navigation.waypoints_custom``) so the
        number of waypoints can vary without touching the fixed A/B slots.

        Returns a summary with the list of files written and any errors.
        """
        normalized_trajectory = self._normalize_trajectory(trajectory)
        if normalized_trajectory is None:
            return {
                "success": False,
                "message": f"Invalid trajectory '{trajectory}'. Use 'A', 'B' or 'CUSTOM'.",
                "files": [],
                "errors": [],
            }

        is_custom = normalized_trajectory == CUSTOM_TRAJECTORY
        slot = CUSTOM_SLOT if is_custom else normalized_trajectory
        template_path = self.custom_template_path if is_custom else self.template_path
        target_paths = self._custom_target_paths() if is_custom else self._target_paths()

        try:
            normalized = self._normalize_waypoints(waypoints)
        except ValueError as exc:
            return {"success": False, "message": str(exc), "files": [], "errors": []}

        with self._lock:
            base_data: Dict[str, Any] = {}
            if template_path.exists():
                try:
                    base_data = self._read_yaml(template_path)
                except Exception as exc:
                    logger.warning(f"Failed to read template YAML '{template_path}': {exc}")
            if not base_data:
                base_data = {GPS_NAV_NODE: {"ros__parameters": {NAVIGATION_KEY: {}}}}

            local_data = self._apply_plan(
                copy.deepcopy(base_data), slot, normalized, radius
            )
            written: List[str] = []
            errors: List[Dict[str, str]] = []

            try:
                self._atomic_write(template_path, local_data)
                written.append(str(template_path))
            except Exception as exc:
                errors.append({"path": str(template_path), "error": str(exc)})
                logger.error(f"Failed to write backend template YAML: {exc}")

            for target in target_paths:
                try:
                    if target.exists():
                        target_data = self._read_yaml(target)
                    else:
                        target_data = copy.deepcopy(base_data)
                    self._apply_plan(target_data, slot, normalized, radius)
                    self._atomic_write(target, target_data)
                    written.append(str(target))
                except Exception as exc:
                    errors.append({"path": str(target), "error": str(exc)})
                    logger.warning(f"Failed to update ROS 2 YAML '{target}': {exc}")

            return {
                "success": bool(written),
                "trajectory": normalized_trajectory,
                "slot": slot,
                "count": len(normalized),
                "radius": float(radius) if radius is not None else None,
                "files": written,
                "errors": errors,
            }

    def get_snapshot(self) -> Dict[str, Any]:
        """Returns the backend YAML template and the discovered ROS 2 target files."""
        with self._lock:
            data: Dict[str, Any] = {}
            if self.template_path.exists():
                try:
                    data = self._read_yaml(self.template_path)
                except Exception as exc:
                    return {"success": False, "message": str(exc), "files": []}
            return {
                "success": self.template_path.exists(),
                "path": str(self.template_path),
                "data": data,
                "targets": [str(path) for path in self._target_paths()],
            }


path_planning_yaml_store = PathPlanningYamlStore()
