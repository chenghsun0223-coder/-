"""以原 Franka 模型的關節框架計算逆運動學，完成可見抓放後才回報共用功能庫。"""
import math
import numpy as np


class SceneObject:
    def __init__(self, stage, path):
        from pxr import UsdGeom
        self.stage, self.path = stage, path
        self.prim = stage.GetPrimAtPath(path)
        if not self.prim.IsValid():
            raise ValueError(f"Original scene object missing: {path}")
        self.xform = UsdGeom.Xformable(self.prim)
        self.translate = self.prim.GetAttribute("xformOp:translate")
        if not self.translate:
            self.translate = self.xform.AddTranslateOp().GetAttr()

    def position(self):
        from pxr import Usd
        return np.asarray(self.xform.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation(), dtype=float)

    def set_position(self, position):
        from pxr import Gf
        self.translate.Set(Gf.Vec3d(*[float(x) for x in position]))

    def set_yaw(self, degrees):
        attribute = self.prim.GetAttribute("xformOp:rotateZ")
        if not attribute:
            attribute = self.xform.AddRotateZOp().GetAttr()
        attribute.Set(float(degrees))

    def yaw(self):
        attribute = self.prim.GetAttribute("xformOp:rotateZ")
        return float(attribute.Get() or 0) if attribute else 0.0


class UsdFranka:
    """控制原場景已存在的連桿，不建立替代手臂，也不寫入模型資產檔。"""
    def __init__(self, stage, robot, asset):
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        self.stage = stage
        self.arm_id = robot["id"]
        self.model = stage.GetPrimAtPath(f"/World/Robots/{self.arm_id}/Model")
        self.base = np.asarray(UsdGeom.Xformable(self.model).ComputeLocalToWorldTransform(Usd.TimeCode.Default()), dtype=float)
        self.home = np.deg2rad(asset["initial_joint_angles_deg"])
        self.q = self.home.copy()
        self.width = .04
        joints = {p.GetName(): UsdPhysics.Joint(p) for p in Usd.PrimRange(self.model) if p.IsA(UsdPhysics.Joint)}
        self.frames = []
        self.lower, self.upper = [], []
        self.root_pose = None

        def frame(rotation, position):
            matrix = Gf.Matrix4d(1).SetRotate(Gf.Quatd(rotation).GetNormalized()).SetTranslateOnly(Gf.Vec3d(position))
            return np.asarray(matrix, dtype=float)

        names = [f"panda_joint{i}" for i in range(1, 8)] + ["panda_hand_joint", "panda_finger_joint1", "panda_finger_joint2"]
        for index, name in enumerate(names):
            joint = joints[name]
            parent = stage.GetPrimAtPath(joint.GetBody0Rel().GetTargets()[0])
            child = stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
            axis_name = joint.GetPrim().GetAttribute("physics:axis").Get() or "Z"
            axis = np.eye(3)[{"X": 0, "Y": 1, "Z": 2}[axis_name]]
            if index == 0:
                self.root_pose = np.asarray(UsdGeom.Xformable(parent).GetLocalTransformation(), dtype=float)
            self.frames.append({"name": name, "parent": str(parent.GetPath()), "child": child,
                                "a": frame(joint.GetLocalRot0Attr().Get(), joint.GetLocalPos0Attr().Get()),
                                "binv": np.linalg.inv(frame(joint.GetLocalRot1Attr().Get(), joint.GetLocalPos1Attr().Get())),
                                "axis": axis, "index": index})
            if index < 7:
                lo = joint.GetPrim().GetAttribute("physics:lowerLimit").Get()
                hi = joint.GetPrim().GetAttribute("physics:upperLimit").Get()
                self.lower.append(math.radians(float(lo if lo is not None else -180)) + .002)
                self.upper.append(math.radians(float(hi if hi is not None else 180)) - .002)
        self.lower, self.upper = np.asarray(self.lower), np.asarray(self.upper)
        self.apply(self.q)

    @staticmethod
    def _rotation(axis, angle):
        x, y, z = axis
        skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        return (np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)).T

    def forward(self, q, width=None):
        matrices = {self.frames[0]["parent"]: self.root_pose}
        hand = None
        for item in self.frames:
            bend = np.eye(4)
            index = item["index"]
            if index < 7:
                bend[:3, :3] = self._rotation(item["axis"], float(q[index]))
            elif index >= 8:
                bend[3, :3] = item["axis"] * (self.width if width is None else width)
            matrix = item["binv"] @ bend @ item["a"] @ matrices[item["parent"]]
            matrices[str(item["child"].GetPath())] = matrix
            if item["name"] == "panda_hand_joint":
                hand = matrix
        world = hand @ self.base
        tip = np.array([0, 0, .1034, 1]) @ world
        direction = np.array([0, 0, 1, 0]) @ world
        return tip[:3], direction[:3] / np.linalg.norm(direction[:3]), matrices

    def tip(self):
        return self.forward(self.q)[0]

    def solve(self, target, initial=None):
        target = np.asarray(target, dtype=float)
        best = None
        for seed in (self.q if initial is None else initial, self.home):
            q = np.clip(np.asarray(seed, dtype=float).copy(), self.lower, self.upper)
            for _ in range(180):
                position, direction, _ = self.forward(q)
                error = np.r_[target - position, .09 * (np.array([0, 0, -1]) - direction)]
                score = np.linalg.norm(error)
                if best is None or score < best[0]:
                    best = (score, q.copy(), float(np.linalg.norm(target - position)), float(-direction[2]))
                if np.linalg.norm(target - position) < .004 and direction[2] < -.97:
                    return q
                current = np.r_[position, .09 * direction]
                jacobian = np.empty((6, 7))
                for index in range(7):
                    probe = q.copy(); probe[index] += 1e-4
                    p, d, _ = self.forward(probe)
                    jacobian[:, index] = (np.r_[p, .09 * d] - current) / 1e-4
                delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + np.eye(6) * 2e-5, error)
                largest = max(1.0, np.max(np.abs(delta)) / .18)
                q = np.clip(q + delta / largest, self.lower, self.upper)
        if best[2] <= .012 and best[3] >= .97:
            return best[1]
        # 接近基座時局部解容易卡住；使用原模型關節限制重新搜尋。
        from scipy.optimize import least_squares
        rng = np.random.default_rng(4652)
        seeds = [best[1], *[rng.uniform(self.lower, self.upper) for _ in range(12)]]
        for seed in seeds:
            def residual(angles):
                pos, direction, _ = self.forward(angles)
                return np.r_[target - pos, .15 * (np.array([0, 0, -1]) - direction)]
            result = least_squares(residual, seed, bounds=(self.lower, self.upper), max_nfev=180,
                                   ftol=1e-7, xtol=1e-7, gtol=1e-7)
            pos, direction, _ = self.forward(result.x)
            distance = float(np.linalg.norm(target - pos))
            if distance <= .012 and direction[2] <= -.97:
                return result.x
            score = float(np.linalg.norm(residual(result.x)))
            if score < best[0]:
                best = (score, result.x.copy(), distance, float(-direction[2]))
        raise ValueError(f"IK_UNREACHABLE {self.arm_id}: target={target.round(3).tolist()}, error={best[2]:.3f}m")

    def apply(self, q, width=None):
        from pxr import Gf
        self.q = np.asarray(q, dtype=float).copy()
        if width is not None:
            self.width = float(width)
        _, _, matrices = self.forward(self.q)
        for item in self.frames:
            matrix = Gf.Matrix4d(*matrices[str(item["child"].GetPath())].reshape(-1).tolist())
            item["child"].GetAttribute("xformOp:translate").Set(matrix.ExtractTranslation())
            item["child"].GetAttribute("xformOp:orient").Set(Gf.Quatf(matrix.ExtractRotationQuat().GetNormalized()))


class ArmMotion:
    def __init__(self, session, stage, builder):
        self.session, self.stage = session, stage
        self.robots = {r["id"]: UsdFranka(stage, r, session.config["assets"][r["type"]]) for r in session.config["robots"]}
        self.cubes = {o["id"]: SceneObject(stage, "/World/Cubes/" + o["id"]) for o in session.config["objects"]}
        self.active = None
        self.phase = 0
        self.elapsed = 0.0

    def start(self, command):
        if self.active:
            return {"accepted": False, "reason": "ARM_CONTROLLER_BUSY"}
        p = command["payload"]
        robot = self.robots[p["arm_id"]]
        source = self.cubes[p["cube_id"]].position()
        target = np.asarray(p["destination_position_m"])
        goals = [source + [0, 0, .16], source, source,
                 source + [0, 0, .18], target + [0, 0, .18], target, target,
                 target + [0, 0, .18]]
        angles, previous = [], robot.q.copy()
        for goal in goals:
            previous = robot.solve(goal, previous)
            angles.append(previous)
        angles.append(robot.home.copy())
        self.active = {"command": command, "robot": robot, "angles": angles, "held": False,
                       "released": False, "offset": np.zeros(3)}
        self.phase, self.elapsed = 0, 0.0
        self._begin_phase()
        self.session.log("MOTION_STARTED", command_id=command["id"], cube_id=p["cube_id"], arm_id=p["arm_id"])
        return {"accepted": True}

    def _begin_phase(self):
        a = self.active
        a["start_q"] = a["robot"].q.copy()
        a["start_width"] = a["robot"].width
        a["duration"] = max(.45, float(np.max(np.abs(a["angles"][self.phase] - a["start_q"]))) / self.session.settings["joint_speed_rad_s"])
        if self.phase in (2, 6):
            a["duration"] = .4
        self.elapsed = 0.0
        phases = ("approaching", "lowering to cube", "closing fingers", "lifting cube",
                  "moving to destination", "lowering to destination", "opening fingers",
                  "retreating", "returning home")
        self.session.status = f"{a['command']['payload']['arm_id']}: {phases[self.phase]} {a['command']['payload']['cube_id']}"

    def stop(self, stop):
        import factory_library as f
        original = self.session.state.get("commands", stop["payload"]["interrupted_command_id"])
        p = original["payload"]
        held = bool(self.active and self.active["command"]["id"] == original["id"] and self.active["held"])
        position = self.cubes[p["cube_id"]].position().tolist()
        self.active = None
        f.confirm_arm_stopped(self.session.state, stop["id"] + "_STOP", stop["id"], p["arm_id"], held, position)
        if not held:
            offsets = self.session.state.get("zones", p["source_id"])["placement_offsets_m"]
            center = self.session.state.get("zones", p["source_id"])["position_m"]
            slot = min(range(len(offsets)), key=lambda i: np.linalg.norm(np.asarray(center) + offsets[i] - position))
            f.report_cube_recovered(self.session.state, stop["id"] + "_RECOVERED", p["arm_id"], p["cube_id"],
                                    p["source_id"], position, slot)
        return {"accepted": True}

    def step(self, dt):
        if not self.active:
            return
        import factory_library as f
        a = self.active; p = a["command"]["payload"]; robot = a["robot"]
        arm = self.session.state.get("arms", p["arm_id"])
        if arm["status"] not in {"READY", "STANDBY"}:
            return
        self.elapsed += dt
        fraction = min(1.0, self.elapsed / a["duration"])
        smooth = fraction * fraction * (3 - 2 * fraction)
        width = .002 if self.phase in (2, 3, 4, 5) else .04
        if self.phase in (2, 6):
            width = a["start_width"] + (width - a["start_width"]) * smooth
        robot.apply(a["start_q"] + (a["angles"][self.phase] - a["start_q"]) * smooth, width)
        cube = self.cubes[p["cube_id"]]
        if a["held"]:
            cube.set_position(robot.tip() + a["offset"])
        if fraction < 1:
            return
        if self.phase == 2:
            if np.linalg.norm(cube.position() - robot.tip()) > .025:
                raise RuntimeError("Grasp pose was not reached; no completion report was sent.")
            a["offset"] = cube.position() - robot.tip()
            a["held"] = True
            f.confirm_grasp(self.session.state, a["command"]["id"] + "_GRASP", a["command"]["id"],
                            p["arm_id"], p["cube_id"], cube.position().tolist())
        elif self.phase == 6:
            if np.linalg.norm(cube.position() - p["destination_position_m"]) > .03:
                raise RuntimeError("Placement pose was not reached; no completion report was sent.")
            cube.set_position(p["destination_position_m"])
            a["held"], a["released"] = False, True
            f.confirm_place(self.session.state, a["command"]["id"] + "_PLACE", a["command"]["id"],
                            p["arm_id"], p["cube_id"], p["destination_id"], cube.position().tolist())
            self.session.log("VISIBLE_PLACEMENT_CONFIRMED", cube_id=p["cube_id"], position_m=cube.position().tolist())
            if arm["status"] not in {"READY", "STANDBY"}:
                self.active = None
                return
        self.phase += 1
        if self.phase == len(a["angles"]):
            self.active = None
            self.session.status = "Transfer completed from confirmed 3D placement. Ready for more instructions."
        else:
            self._begin_phase()
