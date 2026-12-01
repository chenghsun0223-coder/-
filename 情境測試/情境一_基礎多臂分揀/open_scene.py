"""Display the sibling scene_config.json as a stationary factory in Isaac Sim."""

import json
import os
from pathlib import Path
import re
import sys


INK = (0.047, 0.075, 0.096)
STEEL = (0.26, 0.34, 0.38)
WHITE = (0.91, 0.95, 0.94)
TEAL = (0.04, 0.66, 0.53)
AMBER = (0.98, 0.60, 0.08)
BLUE_TAPE = (0.16, 0.52, 0.96)
COLORS = {"RED": (0.83, 0.045, 0.035), "GREEN": (0.028, 0.56, 0.12),
          "BLUE": (0.045, 0.20, 0.91)}
STATION_TAPE = {"PARKING": TEAL, "PICKUP": AMBER, "DROPOFF": BLUE_TAPE}
OVERVIEW = "/World/Overview"


def by_id(items):
    from pxr import Sdf

    indexed = {}
    for item in items:
        key = item["id"]
        if not Sdf.Path.IsValidIdentifier(key) or key in indexed:
            raise ValueError(f"Invalid or duplicate USD identifier: {key}")
        indexed[key] = item
    return indexed


class Display:
    """Small USD authoring primitives. Positions are relative to the prim's parent."""

    def __init__(self, stage):
        self.stage = stage

    def anchor(self, path, xyz, yaw=0):
        from pxr import Gf, UsdGeom

        prim = UsdGeom.Xform.Define(self.stage, path)
        prim.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        if yaw:
            prim.AddRotateZOp().Set(float(yaw))
        return prim.GetPrim()

    def box(self, path, xyz, size, color):
        from pxr import Gf, UsdGeom

        box = UsdGeom.Cube.Define(self.stage, path)
        box.CreateSizeAttr(1.0)
        box.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
        box.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        box.AddScaleOp().Set(Gf.Vec3f(*size))
        box.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        return box.GetPrim()

    def rim(self, path, xy, size, top, width, height, color):
        x, y = xy
        w, d = size
        for suffix, sign in (("A", -1), ("B", 1)):
            self.box(path + "/X" + suffix, (x, y + sign*(d-width)/2, top-height/2),
                     (w, width, height), color)
            self.box(path + "/Y" + suffix, (x + sign*(w-width)/2, y, top-height/2),
                     (width, d-2*width, height), color)

    def beam(self, path, start, end, width, color):
        from pxr import Gf, UsdGeom

        a, b = Gf.Vec3d(*start), Gf.Vec3d(*end)
        part = self.anchor(path, (a+b)/2)
        orient = Gf.Rotation(Gf.Vec3d(0, 0, 1), (b-a).GetNormalized())
        UsdGeom.Xformable(part).AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(orient.GetQuat())
        self.box(path + "/Bar", (0, 0, 0), (width, width, (b-a).GetLength()), color)

    def lettering(self, path, label, center, width, height, color=WHITE):
        """Paint one flat USD mesh with the glyphs of the installed Windows font."""
        from PIL import ImageFont
        from pxr import Gf, UsdGeom

        try:
            font = ImageFont.truetype("segoeuib.ttf", 36)
        except OSError:
            font = ImageFont.load_default()
        mask = font.getmask(label, mode="L")
        nx, ny = mask.size
        pixels = bytes(mask).translate(bytes(int(i >= 110) for i in range(256)))
        pitch = min(width / nx, height / ny)
        cx, cy, cz = center
        points = []
        for row in range(ny):
            top = cy + (ny/2 - row)*pitch
            for run in re.finditer(b"\x01+", pixels[row*nx:(row+1)*nx]):
                left = cx + (run.start() - nx/2)*pitch
                right = cx + (run.end() - nx/2)*pitch
                points.extend(((left, top-pitch, cz), (right, top-pitch, cz),
                               (right, top, cz), (left, top, cz)))
        mesh = UsdGeom.Mesh.Define(self.stage, path)
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr([4] * (len(points)//4))
        mesh.CreateFaceVertexIndicesAttr(list(range(len(points))))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def camera(self, path, eye, target, up, focal, aperture):
        from pxr import Gf, UsdGeom

        eye, target, up = (Gf.Vec3d(*p) for p in (eye, target, up))
        camera = UsdGeom.Camera.Define(self.stage, path)
        camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, up).GetInverse())
        camera.CreateFocalLengthAttr(focal)
        camera.CreateHorizontalApertureAttr(aperture)
        camera.CreateVerticalApertureAttr(aperture*9/16)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.015, 200.0))
        camera.CreateFocusDistanceAttr((target-eye).GetLength())
        return camera

    def reference(self, path, asset, offset=(0, 0, 0)):
        prim = self.anchor(path, offset)
        prim.GetReferences().AddReference(asset.as_posix())
        if not prim.GetChildren():
            raise RuntimeError(f"USD reference could not be composed: {asset}")
        return prim


def franka_initial_pose(model, angles):
    """Author one static assembly from the joint frames in the referenced Panda USD."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    if len(angles) != 7:
        raise ValueError("Franka initial_joint_angles_deg needs seven angles")
    joints = {p.GetName(): UsdPhysics.Joint(p) for p in Usd.PrimRange(model) if p.IsA(UsdPhysics.Joint)}
    names = [f"panda_joint{i}" for i in range(1, 8)]
    values = dict(zip(names, angles))
    axes = {"X": Gf.Vec3d.XAxis(), "Y": Gf.Vec3d.YAxis(), "Z": Gf.Vec3d.ZAxis()}

    def frame(rotation, position):
        return Gf.Matrix4d(1).SetRotate(Gf.Quatd(rotation).GetNormalized()).SetTranslateOnly(Gf.Vec3d(position))

    for name in names + ["panda_hand_joint", "panda_finger_joint1", "panda_finger_joint2"]:
        joint = joints[name]
        parent = model.GetStage().GetPrimAtPath(joint.GetBody0Rel().GetTargets()[0])
        child = model.GetStage().GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
        a = frame(joint.GetLocalRot0Attr().Get(), joint.GetLocalPos0Attr().Get())
        b = frame(joint.GetLocalRot1Attr().Get(), joint.GetLocalPos1Attr().Get())
        bend = Gf.Matrix4d(1)
        if name in values:
            prim = joint.GetPrim()
            angle = values[name]
            bend.SetRotate(Gf.Rotation(axes[prim.GetAttribute("physics:axis").Get()], angle))
            prim.GetAttribute("state:angular:physics:position").Set(angle)
            prim.GetAttribute("drive:angular:physics:targetPosition").Set(angle)
        # The Panda's rigid links are siblings in model space. No timeline step is needed.
        pose = b.GetInverse() * bend * a * UsdGeom.Xformable(parent).GetLocalTransformation()
        child.GetAttribute("xformOp:translate").Set(pose.ExtractTranslation())
        child.GetAttribute("xformOp:orient").Set(Gf.Quatf(pose.ExtractRotationQuat().GetNormalized()))


def workstation(display, config, assets_root):
    bench = config["workbench"]
    bx, by = bench["center_xy_m"]
    width, depth = bench["size_xy_m"]
    z = bench["top_z_m"]
    bench_path = "/World/Workbench"
    display.box(bench_path + "/Top", (bx, by, z-0.027), (width, depth, 0.054), STEEL)
    for n, (sx, sy) in enumerate(((-1,-1), (-1,1), (1,-1), (1,1))):
        x, y = bx + sx*(width/2-0.065), by + sy*(depth/2-0.065)
        display.box(f"{bench_path}/Leg_{n}", (x, y, (z-0.054)/2),
                    (0.065, 0.065, z-0.054), INK)
    display.rim(bench_path + "/Frame", (bx, by), (width-0.075, depth-0.075),
                z-0.055, 0.034, 0.065, INK)

    for robot in by_id(config["robots"]).values():
        key = robot["id"]
        path = f"/World/Robots/{key}"
        x, y, base_z = robot["position_m"]
        arm = display.anchor(path, robot["position_m"], robot["yaw_deg"])
        arm.SetCustomDataByKey("initialStatus", robot["status"])
        asset = config["assets"][robot["type"]]
        model = display.reference(path + "/Model", assets_root / asset["usd"])
        franka_initial_pose(model, asset["initial_joint_angles_deg"])
        display.box(f"{bench_path}/Tag_{key}", (x, y-0.133, base_z+0.001),
                    (0.218, 0.046, 0.002), INK)
        display.lettering(f"{bench_path}/TagText_{key}", key, (x, y-0.133, base_z+0.0025),
                          0.198, 0.033)

    zone = config["pick_zone"]
    px, py, pz = zone["position_m"]  # Z is the surface supporting the cubes.
    source = "/World/Zones/" + zone["id"]
    display.anchor(source, (px, py, pz))
    zw, zd = zone["size_xy_m"]
    display.box(source + "/Surface", (0, 0, -0.005), (zw, zd, 0.01), INK)
    display.rim(source + "/Edge", (0, 0), (zw, zd), 0.001, 0.006, 0.002, TEAL)
    columns, rows = zone["grid"]
    spacing, size = zone["spacing_m"], config["cube_size_m"]
    if min(columns, rows) < 1 or size <= 0 or spacing < size:
        raise ValueError("Check pick_zone grid, spacing_m and cube_size_m")
    if (columns-1)*spacing + size > zw or (rows-1)*spacing + size > zd:
        raise ValueError("The pick grid extends beyond the source surface")
    occupied = set()
    for cube in by_id(config["objects"]).values():
        slot = cube["slot"]
        if (cube["zone_id"] != zone["id"] or type(slot) is not int or
                not 0 <= slot < columns*rows or slot in occupied):
            raise ValueError(f"Invalid or occupied pick slot for {cube['id']}: {slot}")
        occupied.add(slot)
        x = px + (slot % columns - (columns-1)/2)*spacing
        y = py + (slot // columns - (rows-1)/2)*spacing
        part = display.box("/World/Cubes/" + cube["id"], (x, y, pz+size/2),
                           (size, size, size), COLORS[cube["color"]])
        part.SetCustomDataByKey("initialSlot", slot)
        part.SetCustomDataByKey("sourceZone", zone["id"])

    for bin_spec in by_id(config["bins"]).values():
        path = "/World/Bins/" + bin_spec["id"]
        color = COLORS[bin_spec["color"]]
        bw, bd = config["bin_size_xy_m"]
        display.anchor(path, bin_spec["position_m"])
        display.box(path + "/Floor", (0, 0, -0.005), (bw, bd, 0.010), (0.20, 0.24, 0.26))
        display.rim(path + "/Rim", (0, 0), (bw, bd), 0.020, 0.009, 0.020, color)
        display.lettering(path + "/Label", bin_spec["id"], (0, 0, 0.0007), bw*0.77, bd*0.31)

    cam = config["sorting_camera"]
    path = "/World/Cameras/" + cam["id"]
    lens = cam["position_m"]
    display.camera(path, lens, cam["target_m"], (0, 1, 0), 22, 23)
    display.box(path + "/Housing", (0, 0, 0.049), (0.105, 0.078, 0.064), INK)
    display.box(path + "/Ring", (0, 0, 0.012), (0.045, 0.044, 0.009), TEAL)
    mx, my, mz = cam["mast_base_m"]
    mount = "/World/Workbench/CameraMount"
    head = (lens[0], lens[1], lens[2]+0.083)
    display.beam(mount + "/Mast", (mx, my, mz), (mx, my, head[2]), 0.033, STEEL)
    display.beam(mount + "/Crossbar", (mx, my, head[2]), head, 0.027, STEEL)


def cargo_frame(spec):
    deck = spec["cargo_deck"]
    return (*deck["load_xy_m"], deck["top_z_m"])


def vehicle(display, path, vehicle_spec, asset, model):
    deck = model["cargo_deck"]
    dx, dy = deck["center_xy_m"]
    w, d = deck["size_xy_m"]
    top = deck["top_z_m"]
    if asset.is_file():
        display.reference(path + "/Model", asset, model["model_offset_m"])
    else:
        print(f"Using marked AGV placeholder for missing USD: {asset}", flush=True)
        display.box(path + "/Placeholder/Body", (0, 0, 0.115), (1.43, 0.66, 0.23), STEEL)
        display.box(path + "/Placeholder/Nose", (0.64, 0, 0.232), (0.12, 0.57, 0.012), AMBER)
        display.stage.GetPrimAtPath(path).SetDisplayName(vehicle_spec["id"] + " (PLACEHOLDER)")
        display.lettering(path + "/Placeholder/Mark", "PLACEHOLDER",
                          (dx-0.24, dy, top+0.001), 0.31, 0.047)
    # A cargo carrier sits on the iw.hub lifting platform. +X points to the vehicle nose.
    support_z = model["support_z_m"]
    h = top-0.028-support_z
    for n, (sx, sy) in enumerate(((-1,-1), (-1,1), (1,-1), (1,1))):
        display.box(f"{path}/Carrier/Post_{n}", (dx+sx*(w/2-0.07), dy+sy*(d/2-0.06),
                    support_z+h/2), (0.048, 0.048, h), STEEL)
    display.box(path + "/Carrier/Deck", (dx, dy, top-0.014), (w, d, 0.028), INK)
    lx, ly, lz = cargo_frame(model)
    display.anchor(path + "/LoadPoint", (lx, ly, lz))
    display.rim(path + "/Carrier/LoadMark", (lx, ly), (0.15, d-0.09), top+0.001, 0.011, 0.002, AMBER)
    display.anchor(path + "/Carrier/Tag", (dx, dy, top+0.0015), -90)
    display.lettering(path + "/Carrier/Tag/Name", vehicle_spec["id"], (0, 0, 0), d*0.85, 0.085)


def transport(display, config, assets_root):
    stations = by_id(config["stations"])
    route = config["route"]
    aisle_y = route["aisle_y_m"]
    docks = {}
    lane_x = []
    model = config["assets"][config["route"]["vehicle_type"]]
    for key in dict.fromkeys(route["station_ids"]):
        station = stations[key]
        path = "/World/Stations/" + key
        cx, cy = station["center_xy_m"]
        sw, sd = station["size_xy_m"]
        color = STATION_TAPE[station["kind"]]
        display.anchor(path, (cx, cy, 0))
        display.rim(path + "/Boundary", (0, 0), (sw, sd), 0.004, 0.025, 0.002, color)
        if "receiving_surface" in station:
            pad = station["receiving_surface"]
            pad_path = path + "/" + pad["id"]
            pw, pd = pad["size_xy_m"]
            top = pad["top_z_m"]
            display.anchor(pad_path, (*pad["offset_xy_m"], 0))
            display.box(pad_path + "/Pedestal", (0, 0, (top-0.025)/2),
                        (pw-0.12, pd-0.12, top-0.025), STEEL)
            display.box(pad_path + "/Surface", (0, 0, top-0.0125), (pw, pd, 0.025), INK)
            display.rim(pad_path + "/Edge", (0, 0), (pw, pd), top+0.001, 0.011, 0.002, color)
            display.anchor(pad_path + "/UnloadPoint", (0, 0, top))
            display.lettering(pad_path + "/Label", "UNLOAD", (0, 0, top+0.0015), pw*0.83, 0.083)
        for name, dock in by_id(station["docks"]).items():
            x, y = dock["offset_xy_m"]
            wx, wy = x+cx, y+cy
            docks[(key, name)] = ((wx, wy, 0), dock["yaw_deg"])
            dock_path = path + "/" + name
            display.anchor(dock_path, (x, y, 0), dock["yaw_deg"])
            display.rim(dock_path + "/Bay", (0, 0), (1.52, 0.76), 0.005, 0.012, 0.002, color)
            if station["kind"] in ("PICKUP", "DROPOFF"):
                lx, ly, lz = cargo_frame(model)
                display.anchor(dock_path + "/LoadPoint", (lx, ly, lz))
                display.box(dock_path + "/LoadMarkX", (lx, ly, 0.005), (0.16, 0.026, 0.002), color)
                display.box(dock_path + "/LoadMarkY", (lx, ly, 0.0055), (0.026, 0.18, 0.002), color)
            lane_x.append(wx)
            display.box(f"/World/Route/{key}_{name}", (wx, (wy+aisle_y)/2, 0.0014),
                        (0.033, abs(wy-aisle_y), 0.002), (0.71, 0.75, 0.69))
        ty = -sd/2 - 0.145
        label_width = max(sw*0.86, 1.40)
        display.box(path + "/Sign", (0, ty, 0.004), (label_width, 0.235, 0.004), INK)
        display.box(path + "/SignStripe", (0, ty+0.106, 0.0065),
                    (label_width, 0.018, 0.001), color)
        display.lettering(path + "/Name", key, (0, ty-0.008, 0.007), label_width*0.94, 0.15)
    display.box("/World/Route/Aisle", ((max(lane_x)+min(lane_x))/2, aisle_y, 0.0014),
                (max(lane_x)-min(lane_x)+0.033, 0.033, 0.002), (0.71, 0.75, 0.69))

    occupied = set()
    for agv in by_id(config["agvs"]).values():
        berth = (agv["station_id"], agv["dock_id"])
        if berth in occupied:
            raise ValueError(f"Two AGVs share initial berth {berth}")
        occupied.add(berth)
        xyz, yaw = docks[berth]
        path = "/World/AGVs/" + agv["id"]
        root = display.anchor(path, xyz, yaw)
        root.SetCustomDataByKey("initialStatus", agv["status"])
        root.SetCustomDataByKey("initialStation", berth[0])
        model = config["assets"][agv["type"]]
        vehicle(display, path, agv, assets_root / model["usd"], model)


def build_stage(config, assets_root):
    from pxr import Gf, Usd, UsdGeom, UsdLux

    stage = Usd.Stage.CreateInMemory("FactoryScene.usda")
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    stage.SetDefaultPrim(world)
    world.SetDisplayName(config["scenario"]["name"])
    display = Display(stage)
    display.box("/World/Floor", (0, -0.9, -0.035), (44, 40, 0.07), (0.20, 0.23, 0.245))
    sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient")
    sky.CreateIntensityAttr(235)
    key = UsdLux.DistantLight.Define(stage, "/World/Lighting/Key")
    key.CreateIntensityAttr(1150)
    key.CreateAngleAttr(14)
    key.AddRotateXYZOp().Set(Gf.Vec3f(28, -32, -18))
    workstation(display, config, assets_root)
    if config.get("stations"):
        transport(display, config, assets_root)
    view = config["overview"]
    display.camera(OVERVIEW, view["eye_m"], view["target_m"], (0, 0, 1),
                   view["focal_length_mm"], 32)
    stage.GetRootLayer().customLayerData = {"cameraSettings": {
        "boundCamera": OVERVIEW,
        "Perspective": {"position": Gf.Vec3d(*view["eye_m"]), "target": Gf.Vec3d(*view["target_m"])},
    }}
    return stage


async def open_scene(config, assets_root):
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport

    stage = build_stage(config, assets_root)
    loaded, error = await omni.usd.get_context().attach_stage_async(stage)
    if not loaded:
        raise RuntimeError(error)
    viewport = get_active_viewport()
    if viewport:
        viewport.camera_path = OVERVIEW
    print(f"Factory scene {config['scenario']['number']} loaded: "
          f"{len(config['robots'])} arms, {len(config['objects'])} cubes, "
          f"{len(config.get('agvs', []))} AGVs.", flush=True)


def main():
    source = Path(__file__).resolve().with_name("scene_config.json")
    config = json.loads(source.read_text(encoding="utf-8-sig"))
    assets = Path(os.environ.get("SCENE_TEST_ASSETS_ROOT", r"C:\isaacsim_assets\Assets\Isaac\5.1")).resolve()
    for arm in config["robots"]:
        usd = assets / config["assets"][arm["type"]]["usd"]
        if not usd.is_file():
            raise FileNotFoundError(f"{arm['id']} Franka USD missing: {usd}")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": "--no-window" in sys.argv, "create_new_stage": False,
                         "anti_aliasing": 2,
                         "extra_args": ["--/app/viewport/grid/enabled=false",
                                        f"--/persistent/isaac/asset_root/default={assets.as_posix()}"]})
    try:
        app.run_coroutine(open_scene(config, assets))
        while app.is_running():
            app.update()
    finally:
        app.close(wait_for_replicator=False)


if __name__ == "__main__":
    main()
