"""唯讀沿用原三臂套件的配置與 Franka 模型，建立接上共用功能庫的輸送帶場景。"""
from pathlib import Path
from copy import deepcopy
import json
import math
import random
import sys

PROJECT_ROOT = Path(__file__).resolve().parent
WORKSPACE_ROOT = PROJECT_ROOT.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(WORKSPACE_ROOT))


def load_settings():
    settings = json.loads((PROJECT_ROOT / "project_settings.json").read_text(encoding="utf-8"))
    for key in ("isaac_root", "assets_root"):
        path = Path(settings[key])
        settings[key] = (PROJECT_ROOT / path).resolve() if not path.is_absolute() else path.resolve()
    return settings


def load_helpers(settings):
    import scene_geometry
    return scene_geometry


def load_cell(settings):
    value = json.loads((PROJECT_ROOT / "cell_configuration.json").read_text(encoding="utf-8"))
    catalog, configuration = deepcopy(value["catalog"]), deepcopy(value["configuration"])
    catalog["scene"]["workflow"] = "CONVEYOR"
    belt = catalog["conveyor"]
    direction = belt["flow_direction"]
    if direction not in {"+X", "-X", "+Y", "-Y"}:
        raise ValueError("Unsupported conveyor flow_direction")
    axis, sign = (0 if direction.endswith("X") else 1), (1 if direction.startswith("+") else -1)
    slots = {s["id"]: s for s in catalog["arm_slots"]}
    bin_names = {b["id"]: b.get("display_name_en", b["id"]) for b in catalog["bin_slots"]}
    for box in configuration["bins"]:
        box.setdefault("display_name_en", bin_names[box["id"]])
    configuration["arms"] = [a for a in configuration["arms"] if a.get("enabled", True)]
    arms = configuration["arms"]
    inspection = min(sign * slots[a["slot_id"]]["position_m"][axis] for a in arms) - belt.get("camera_inspection_lead_m", .35)
    entry = sign * belt["center_m"][axis] - belt["size_m"][axis] / 2 + .07
    top = belt["center_m"][2] + belt["size_m"][2] / 2
    recipe = configuration["batch_recipe"]
    size = recipe["cube_size_m"]
    colors = [color for color, count in recipe["counts"].items() for _ in range(count)]
    if not colors or any(type(n) is not int or n < 1 for n in recipe["counts"].values()):
        raise ValueError("Batch recipe counts must be positive integers")
    spacing = min(max(.1, size * 1.6), (inspection - .12 - entry) / max(1, len(colors) - 1))
    if spacing < size * 1.15:
        raise ValueError("The configured batch does not fit upstream on this conveyor; reduce the batch or extend the belt.")
    random.Random(configuration.get("revision", 0)).shuffle(colors)
    objects, positions = [], {}
    for index, color in enumerate(colors):
        cid = f"CUBE_{index + 1:02d}"
        position = list(belt["center_m"])
        position[axis] = sign * (inspection - .12 - index * spacing)
        position[2] = top + size / 2 + .001
        positions[cid] = position
        objects.append({"id": cid, "color": color})
    for slot in catalog["bin_slots"]:
        center = slot["position_m"]
        nearest = min(arms, key=lambda a: math.dist(slots[a["slot_id"]]["position_m"], center))
        base = slots[nearest["slot_id"]]["position_m"]
        offsets = [[(i % 4 - 1.5) * .075, (i // 4 - 1) * .075, 0] for i in range(12)]
        slot.update(capacity=len(offsets), size_m=[.4, .28, .01],
                    placement_offsets_m=sorted(offsets, key=lambda o: math.dist(base, [x + y for x, y in zip(center, o)]), reverse=True))
    active_bins = {b["id"] for b in configuration["bins"]}
    bin_colors = {r["output_bin_id"]: r["color_id"] for r in configuration["sorting_rules"]}
    cameras = [c for c in configuration["cameras"] if c.get("enabled", True) and c["role"] == "PRIMARY_SORTING"]
    if len(cameras) != 1:
        raise ValueError("Exactly one primary RGB camera is required")
    camera = cameras[0]
    mount = next(m for m in catalog["camera_mounts"] if m["id"] == camera["mount_slot_id"])
    target = list(belt["center_m"]); target[axis] = sign * inspection; target[2] = top
    config = {"scenario": {"number": 1, "name": "三臂輸送帶分揀"}, "assets": {},
              "robots": [{"id": a["id"], "type": a["asset_id"], "position_m": slots[a["slot_id"]]["position_m"],
                          "yaw_deg": slots[a["slot_id"]].get("rotation_xyz_deg", [0, 0, 0])[2]} for a in arms],
              "objects": objects, "cube_positions": positions, "cube_size_m": size,
              "bins": [{"id": s["id"], "position_m": s["position_m"], "color": bin_colors.get(s["id"])}
                       for s in catalog["bin_slots"] if s["id"] in active_bins],
              "sorting_camera": {"id": camera["id"], "position_m": mount["position_m"], "target_m": target},
              "camera_asset": catalog["assets"][camera["asset_id"]], "agvs": [], "stations": [],
              "batch_id": recipe["id"], "conveyor": belt, "axis": axis, "sign": sign,
              "inspection_coordinate": inspection, "belt_top_z": top}
    for aid, asset in catalog["assets"].items():
        if asset["kind"] == "ROBOT_ARM":
            path = settings["assets_root"] / asset["asset_usd"]
            if not path.is_file():
                raise FileNotFoundError(f"Original Franka model is missing: {path}")
            config["assets"][aid] = {"usd": asset["asset_usd"], "initial_joint_angles_deg": [0, -45, 0, -135, 0, 90, 45]}
    return catalog, configuration, config


def create_state(catalog, configuration, config):
    import factory_library as factory
    state = factory.create_factory(catalog, configuration)
    for obj in config["objects"]:
        factory.register_cube(state, obj["id"], catalog["scene"]["sort_zone_id"], config["cube_positions"][obj["id"]], config["cube_size_m"])
    factory.register_batch(state, config["batch_id"], [obj["id"] for obj in config["objects"]])
    return state


def bin_frame_colors(state):
    """外框只表示目前分揀規則的目標顏色，不改變箱號或箱內方塊。"""
    snapshot = state.snapshot()
    mapping = {rule["output_bin_id"]: rule["color_id"] for rule in snapshot["sorting_rules"].values()}
    return {bid: snapshot["colors"][mapping[bid]]["rgb_srgb"] if bid in mapping else [.3, .3, .3]
            for bid in snapshot["bins"]}


def sync_bin_frames(stage, colors):
    """更新並讀回目前場景的料箱外框色彩，不儲存原始 USD 或模型檔。"""
    from pxr import Gf
    actual = {}
    for bid, srgb in colors.items():
        linear = [c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4 for c in srgb]
        rim = stage.GetPrimAtPath("/World/Bins/" + bid + "/Rim")
        if not rim.IsValid():
            raise ValueError("Bin frame is missing: " + bid)
        parts = list(rim.GetChildren())
        if not parts:
            raise ValueError("Bin frame has no visible parts: " + bid)
        for prim in parts:
            color = prim.GetAttribute("primvars:displayColor")
            if not color:
                raise ValueError("Bin frame has no display color: " + str(prim.GetPath()))
            color.Set([Gf.Vec3f(*linear)])
            if any(abs(float(a) - b) > 1e-6 for a, b in zip(color.Get()[0], linear)):
                raise ValueError("Bin frame color update was not confirmed: " + bid)
        actual[bid] = [float(c) for c in parts[0].GetAttribute("primvars:displayColor").Get()[0]]
    return actual


def build_stage(settings, config, configuration, helpers):
    from pxr import Gf, Usd, UsdGeom, UsdLux
    stage = Usd.Stage.CreateInMemory("ConveyorFactory.usda")
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    d = helpers.Display(stage)
    d.box("/World/Floor", (0, 0, -.045), (12, 12, .08), (.20, .23, .245))
    sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient"); sky.CreateIntensityAttr(235)
    light = UsdLux.DistantLight.Define(stage, "/World/Lighting/Key"); light.CreateIntensityAttr(1150)
    light.CreateAngleAttr(14); light.AddRotateXYZOp().Set(Gf.Vec3f(28, -32, -18))
    belt = config["conveyor"]; center, dimensions = belt["center_m"], belt["size_m"]
    d.box("/World/Conveyor/Belt", center, dimensions, (.035, .045, .055))
    d.rim("/World/Conveyor/Frame", center[:2], dimensions[:2], config["belt_top_z"], .016, .018, helpers.STEEL)
    count = max(8, math.ceil(dimensions[config["axis"]] / .22))
    for i in range(count):
        position = list(center); position[config["axis"]] += (i / count - .5) * dimensions[config["axis"]]
        position[2] = config["belt_top_z"] + .001
        size = [dimensions[0] * .8, .018, .002] if config["axis"] == 1 else [.018, dimensions[1] * .8, .002]
        d.box(f"/World/Conveyor/Markers/MARKER_{i:02d}", position, size, (.21, .29, .31))
    palette = {c["id"]: c["rgb_srgb"] for c in configuration["colors"]}
    def linear(value):
        return value / 12.92 if value <= .04045 else ((value + .055) / 1.055) ** 2.4
    for robot in config["robots"]:
        path = "/World/Robots/" + robot["id"]
        d.anchor(path, robot["position_m"], robot["yaw_deg"])
        model = d.reference(path + "/Model", settings["assets_root"] / config["assets"][robot["type"]]["usd"])
        helpers.franka_initial_pose(model, config["assets"][robot["type"]]["initial_joint_angles_deg"])
        x, y, z = robot["position_m"]
        d.box(path + "/Tag", (0, -.15, .002), (.24, .07, .004), helpers.INK)
        d.lettering(path + "/Name", robot["id"], (0, -.15, .005), .22, .05)
    for box in config["bins"]:
        path = "/World/Bins/" + box["id"]; d.anchor(path, box["position_m"])
        d.box(path + "/Floor", (0, 0, 0), (.4, .28, .01), (.20, .24, .26))
        color = palette.get(box["color"], [.3, .3, .3])
        d.rim(path + "/Rim", (0, 0), (.4, .28), .065, .012, .06, [linear(c) for c in color])
        d.lettering(path + "/Label", box["id"], (0, 0, .006), .25, .07)
    for obj in config["objects"]:
        d.box("/World/Cubes/" + obj["id"], config["cube_positions"][obj["id"]],
              [config["cube_size_m"]] * 3, [linear(c) for c in palette[obj["color"]]])
    camera = config["sorting_camera"]; aperture = 23
    focal = aperture / (2 * math.tan(math.radians(config["camera_asset"]["horizontal_fov_deg"]) / 2))
    d.camera("/World/Cameras/" + camera["id"], camera["position_m"], camera["target_m"], (0, 1, 0), focal, aperture)
    d.box("/World/Cameras/Housing", [camera["position_m"][0], camera["position_m"][1], camera["position_m"][2] + .08], (.10, .10, .06), helpers.INK)
    d.camera(helpers.OVERVIEW, (2.8, -3.7, 3.2), (.3, -.25, .2), (0, 0, 1), 28, 32)
    return stage

