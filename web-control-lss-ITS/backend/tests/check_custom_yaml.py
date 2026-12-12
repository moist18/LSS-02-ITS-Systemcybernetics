"""Runnable self-check for the custom-slot path planning YAML writer.

Run:  python3 backend/tests/check_custom_yaml.py
Uses a temp dir so the real ROS 2 / backend YAML files are never touched.
No test framework required (plain asserts).
"""
import sys
import tempfile
import threading
from pathlib import Path

import yaml

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND))

from services.path_planning_yaml import (  # noqa: E402
    PathPlanningYamlStore,
    GPS_NAV_NODE,
    CUSTOM_FILENAME,
)


def main():
    tmp = Path(tempfile.mkdtemp())
    src, inst, datas = tmp / "src", tmp / "inst", tmp / "datas"
    for d in (src, inst, datas):
        d.mkdir(parents=True)

    seed = {
        GPS_NAV_NODE: {"ros__parameters": {"navigation": {
            "radius": 2.5,
            "waypoints_A": {"count": 4, "waypoint_0": {"latitude": -7.28, "longitude": 112.79, "altitude": 0.0}},
            "waypoints_B": {"count": 4, "waypoint_0": {"latitude": 0.0, "longitude": 0.0, "altitude": 0.0}},
        }}},
        "/compass_navigation": {"ros__parameters": {"compass": {"tolerance": 20.0}}},
        "/vision_navigation": {"ros__parameters": {"config": {"use_lidar": False}}},
    }
    (src / "gps_vision.yaml").write_text(yaml.safe_dump(seed, sort_keys=False))

    store = PathPlanningYamlStore.__new__(PathPlanningYamlStore)
    store._initialized = True
    store._lock = threading.Lock()
    store.template_path = datas / "path_planning.yaml"
    store.custom_template_path = datas / CUSTOM_FILENAME
    store.config_dirs = [src, inst]

    wps = [
        {"lat": -7.28634, "lon": 112.795933},
        {"lat": -7.2792, "lon": 112.8075},
        {"lat": -7.2928, "lon": 112.8141},
    ]
    res = store.update_waypoints(wps, trajectory="CUSTOM", radius=3.0)
    assert res["success"], res
    assert res["trajectory"] == "CUSTOM" and res["slot"] == "custom" and res["count"] == 3, res

    nav = yaml.safe_load((src / CUSTOM_FILENAME).read_text())[GPS_NAV_NODE]["ros__parameters"]["navigation"]
    assert nav["waypoints_custom"]["count"] == 3
    assert nav["waypoints_custom"]["waypoint_2"]["latitude"] == -7.2928
    assert nav["radius"] == 3.0
    assert "waypoints_A" not in nav and "waypoints_B" not in nav

    ab = yaml.safe_load((src / "gps_vision.yaml").read_text())
    assert "/compass_navigation" in ab and "/vision_navigation" in ab
    assert ab[GPS_NAV_NODE]["ros__parameters"]["navigation"]["waypoints_A"]["count"] == 4
    assert "waypoints_custom" not in ab[GPS_NAV_NODE]["ros__parameters"]["navigation"]
    assert (inst / CUSTOM_FILENAME).exists()

    store.update_waypoints(wps[:2], trajectory="CUSTOM", radius=3.0)
    slot2 = yaml.safe_load((src / CUSTOM_FILENAME).read_text())[GPS_NAV_NODE]["ros__parameters"]["navigation"]["waypoints_custom"]
    assert slot2["count"] == 2 and "waypoint_2" not in slot2, slot2

    assert not store.update_waypoints(wps, trajectory="Z")["success"]

    print("check_custom_yaml: ALL ASSERTS PASSED")


if __name__ == "__main__":
    main()
