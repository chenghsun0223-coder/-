"""唯讀載入原工作區的情境、場景建立函式及模型，並轉成共用功能庫設定。"""
from pathlib import Path
from copy import deepcopy
import hashlib
import importlib.util
import json
import math
import sys


PROJECT_ROOT = Path(__file__).resolve().parent
WORKSPACE_ROOT = PROJECT_ROOT.parent

# Use the shared library, arm controller and unmodified scene from this checkout.
sys.path[:0] = [str(PROJECT_ROOT), str(WORKSPACE_ROOT), str(WORKSPACE_ROOT / "輸送帶分揀整合專案")]
import factory_library as factory

SCENE_DIR = WORKSPACE_ROOT / "情境測試" / "情境四_AGV達量搬運"
SOURCE = {"config_path": SCENE_DIR / "scene_config.json", "builder_path": SCENE_DIR / "open_scene.py"}
SOURCE["config"] = json.loads(SOURCE["config_path"].read_text(encoding="utf-8-sig"))
CONFIG = SOURCE["config"]
ROUTE = CONFIG["parameters"]["pickup_departure"]
ORIGIN = ROUTE["from_station_id"]
DESTINATION = ROUTE["to_station_id"]
MIN_LOAD = ROUTE["min_confirmed_loaded_cubes"]
AGV = CONFIG["agvs"][0]["id"]
HOME = CONFIG["agvs"][0]["station_id"]
# Aliases are confined to the experiment. Only these IDs are accepted from tools.
ALIASES = {"BIN_01": "BIN_RED", "BIN_02": "BIN_GREEN", "BIN_03": "BIN_BLUE",
           "STATION_A": ORIGIN, "STATION_B": DESTINATION, "STATION_C": HOME}


def load_builder(source):
    spec = importlib.util.spec_from_file_location("existing_factory_scene", source["builder_path"])
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not callable(getattr(module, "build_stage", None)):
        raise ValueError("The selected original scene does not expose build_stage().")
    return module


def validate_assets(config, assets_root):
    used = {item["type"] for group in ("robots", "agvs") for item in config.get(group, [])}
    checks = {}
    for asset_id in used:
        path = assets_root / config["assets"][asset_id]["usd"]
        if not path.is_file():
            raise FileNotFoundError(f"Original model missing: {asset_id}: {path}")
        checks[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    return checks


def source_offsets(config):
    zone = config["pick_zone"]
    columns, rows = zone["grid"]
    spacing = zone["spacing_m"]
    z = config["cube_size_m"] / 2
    return [[(i % columns - (columns - 1) / 2) * spacing,
             (i // columns - (rows - 1) / 2) * spacing, z] for i in range(columns * rows)]


def bin_offsets(config):
    width, depth = config["bin_size_xy_m"]
    size = config["cube_size_m"]
    gap = size * 1.3
    columns = max(1, int((width - .02 - size) / gap) + 1)
    rows = max(1, int((depth - .02 - size) / gap) + 1)
    # 共用庫會另加 6 mm 底板與半顆高度；原情境底板頂面為原點，因此抵銷 6 mm。
    return [[(i % columns - (columns - 1) / 2) * gap,
             (i // columns - (rows - 1) / 2) * gap, -.006] for i in range(columns * rows)]


def create_library_state(config, palette):
    import factory_library as factory

    config = deepcopy(config)
    source = config["pick_zone"]
    offsets = bin_offsets(config)
    pickup = next((s["id"] for s in config.get("stations", []) if s["kind"] == "PICKUP"), None)
    destination = next((s["id"] for s in config.get("stations", []) if s["kind"] == "DROPOFF"), None)
    catalog = {"assets": {}, "arm_slots": [], "bin_slots": [], "camera_mounts": [],
               "scene": {"workflow": "STATIC_PICK", "sort_zone_id": source["id"]},
               "placement_tolerance_m": .03}
    for asset_id, spec in config["assets"].items():
        catalog["assets"][asset_id] = {"kind": "AGV" if "cargo_deck" in spec else "ROBOT_ARM",
                                       "asset_usd": spec["usd"], "reach_m": spec.get("reach_m", .855)}
    catalog["assets"]["EXISTING_RGB_CAMERA"] = {"kind": "CAMERA"}
    for robot in config["robots"]:
        catalog["arm_slots"].append({"id": "SLOT_" + robot["id"], "position_m": robot["position_m"],
                                      "allowed_asset_ids": [robot["type"]],
                                      "reachability_zone_ids": [source["id"]]})
    for box in config["bins"]:
        nearest_arm = min(config["robots"], key=lambda r: math.dist(r["position_m"], box["position_m"]))
        # 先使用遠離最近基座的空格，避免 Panda 基座前方的運動學死角。
        ordered = sorted(offsets, key=lambda o: math.dist(nearest_arm["position_m"],
                          [a + b for a, b in zip(box["position_m"], o)]), reverse=True)
        slot = {"id": box["id"], "position_m": box["position_m"], "capacity": len(offsets),
                "placement_offsets_m": ordered, "size_m": [*config["bin_size_xy_m"], .01]}
        if pickup:
            slot["station_id"] = pickup
        catalog["bin_slots"].append(slot)
    camera = config["sorting_camera"]
    catalog["camera_mounts"] = [{"id": "MOUNT_" + camera["id"], "position_m": camera["position_m"],
                                 "coverage_zone_ids": [source["id"], *[b["id"] for b in config["bins"]]]}]
    remaining = list(config["bins"])
    arms = []
    for robot in config["robots"]:
        if not remaining:
            raise ValueError("The existing scene needs one distinct configured home bin per arm.")
        box = min(remaining, key=lambda b: math.dist(robot["position_m"], b["position_m"]))
        remaining.remove(box)
        arms.append({"id": robot["id"], "asset_id": robot["type"], "slot_id": "SLOT_" + robot["id"],
                     "output_bin_id": box["id"], "display_name_en": robot["id"], "status": robot["status"]})
    stations = [{"id": s["id"], "display_name_en": s["id"], "position_m": [*s["center_xy_m"], 0]}
                for s in config.get("stations", [])]
    agvs = [{"id": v["id"], "display_name_en": v["id"], "home_station_id": v["station_id"],
             "reachable_station_ids": list(dict.fromkeys(config["route"]["station_ids"])),
             "status": v["status"], "asset_id": v["type"]} for v in config.get("agvs", [])]
    # 原場景的 USD displayColor 是線性色彩；相機輸出為顯示用 RGB，
    # 因此先將色票轉為 sRGB，避免把材質值直接當成相機色票。
    def srgb(channel):
        return 12.92 * channel if channel <= .0031308 else 1.055 * channel ** (1 / 2.4) - .055

    configuration = {"stations": stations,
                     "bins": [{"id": b["id"], "display_name_en": b["id"]} for b in config["bins"]],
                     "zones": [{"id": source["id"], "display_name_en": source["id"],
                                "position_m": source["position_m"], "placement_offsets_m": source_offsets(config)}],
                     "arms": arms,
                     "cameras": [{"id": camera["id"], "asset_id": "EXISTING_RGB_CAMERA",
                                  "mount_slot_id": "MOUNT_" + camera["id"], "role": "PRIMARY_SORTING",
                                  "display_name_en": camera["id"]}],
                     "colors": [{"id": key, "display_name_en": key, "rgb_srgb": [srgb(x) for x in palette[key]]}
                                for key in dict.fromkeys(obj["color"] for obj in config["objects"])],
                     "agvs": agvs}
    state = factory.create_factory(catalog, configuration)
    positions = source_offsets(config)
    for obj in config["objects"]:
        position = [a + b for a, b in zip(source["position_m"], positions[obj["slot"]])]
        factory.register_cube(state, obj["id"], obj["zone_id"], position, config["cube_size_m"], slot=obj["slot"])
    factory.register_batch(state, "SCENE_BATCH", [obj["id"] for obj in config["objects"]])
    threshold = config.get("parameters", {}).get("pickup_departure", {}).get("min_confirmed_loaded_cubes")
    if threshold is not None and pickup and destination:
        for box in config["bins"]:
            factory.configure_shipping(state, box["id"], "COUNT", threshold, pickup, destination)
    return state
