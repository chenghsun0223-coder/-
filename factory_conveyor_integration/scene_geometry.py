"""提供輸送帶場景需要的 USD 幾何、鏡頭與原 Franka 關節初始姿態。"""
import re

INK = (0.047, 0.075, 0.096)
STEEL = (0.26, 0.34, 0.38)
WHITE = (0.91, 0.95, 0.94)
OVERVIEW = "/World/Overview"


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
