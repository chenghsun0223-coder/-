"""集中相機取像、舊版 Franka 運動學抓放與輸送帶動作，以及需實際控制器回報的 AGV 介接。"""
from copy import deepcopy
from uuid import uuid4

from ..state_tracking.progress_and_event_log import atomic, require, positive, FactoryError


def _report_id():
    return "REPORT_" + uuid4().hex.upper()


@atomic
def _dispatch_status(state, command_id, status, reason=None):
    command = state.get("commands", command_id)
    if (command["dispatch_status"], command.get("dispatch_reason")) != (status, reason):
        command.update(dispatch_status=status, dispatch_reason=reason)
        state.emit("ACTION_DISPATCH_STATUS", [command_id, *[v for k, v in command["payload"].items()
                                                           if k.endswith("_id")]], status=status, reason=reason)


@atomic
def _claim_dispatch(state, command_id):
    command = state.get("commands", command_id)
    if command["status"] != "REQUESTED" or command["dispatch_status"] not in {"PENDING", "BLOCKED"}:
        return None
    _dispatch_status(state, command_id, "SENDING")
    return command


class IsaacBridge:
    """綁定已啟動場景中的物件；單純匯入本庫不載入 Isaac、NumPy 或啟動 SimulationApp。"""

    def __init__(self, state):
        self.state = state
        self.cameras = {}
        self.render_steps = {}
        self.handlers = {}
        self.arm_controllers = {}
        self.scene_objects = {"arms": {}, "bins": {}, "cameras": {}}
        self.bin_material = None

    def _new_prim_path(self, root_path, collection, entity_id):
        import omni.usd
        require(isinstance(root_path, str) and root_path.startswith("/") and root_path != "/",
                "INVALID_USD_ROOT", "請由可信任的 Python 指定 USD 根路徑。")
        stage = omni.usd.get_context().get_stage()
        require(stage is not None, "ISAAC_STAGE_MISSING", "Isaac Sim 尚未開啟 USD 場景。")
        path = root_path.rstrip("/") + "/" + collection + "/" + entity_id
        require(not stage.GetPrimAtPath(path).IsValid(), "USD_PRIM_EXISTS", "該 USD 路徑已有物件，請綁定現有物件或另選根路徑。")
        return path

    def create_bin(self, bin_id, root_path="/World/Factory"):
        """沿用舊版可設定尺寸的托盤模型建立料箱；不產生或計入任何方塊。"""
        import numpy as np
        from isaacsim.core.experimental.objects import Cube
        from isaacsim.core.experimental.materials import PreviewSurfaceMaterial
        from ..devices.equipment_and_regions import _catalog_item
        with self.state._lock:
            box = deepcopy(self.state.get("bins", bin_id))
            slot = deepcopy(_catalog_item(self.state, "bin_slots", bin_id))
        require(box["position_m"] is not None, "BIN_POSITION_UNKNOWN", "料箱目前沒有已確認的世界座標。")
        path = self._new_prim_path(root_path, "Bins", bin_id)
        tray = Cube(paths=path, positions=np.asarray(box["position_m"]).reshape(1, -1), sizes=[1.0],
                    scales=np.asarray([slot.get("size_m", [.40, .28, .01])]), reset_xform_op_properties=True)
        if self.bin_material is None:
            self.bin_material = PreviewSurfaceMaterial(root_path.rstrip("/") + "/Materials/BIN_NEUTRAL")
            self.bin_material.set_input_values("diffuseColor", [.18, .20, .24])
        tray.apply_visual_materials(self.bin_material)
        self.scene_objects["bins"][bin_id] = tray
        return tray

    def create_camera(self, camera_id, root_path="/World/Factory", render_step=None):
        """沿用型錄解析度、安裝姿態及水平視角換算焦距，建立並綁定相機。"""
        import numpy as np
        import isaacsim.core.utils.numpy.rotations as rotations
        from isaacsim.sensors.camera import Camera
        from ..devices.equipment_and_regions import _catalog_item
        with self.state._lock:
            setting = deepcopy(self.state.get("cameras", camera_id))
            asset = deepcopy(_catalog_item(self.state, "assets", setting["asset_id"]))
            mount = deepcopy(_catalog_item(self.state, "camera_mounts", setting["mount_slot_id"]))
        path = self._new_prim_path(root_path, "Cameras", camera_id)
        resolution = asset.get("resolution_px")
        require(isinstance(resolution, (list, tuple)) and len(resolution) == 2
                and all(type(x) is int and x > 0 for x in resolution), "MISSING_CAMERA_INTRINSICS", "相機型錄缺少有效 resolution_px。")
        fov = asset.get("horizontal_fov_deg")
        require(type(fov) in (int, float) and np.isfinite(fov) and 0 < fov < 180,
                "MISSING_CAMERA_INTRINSICS", "相機型錄缺少有效 horizontal_fov_deg。")
        orientation = rotations.euler_angles_to_quats(np.asarray(mount.get("rotation_xyz_deg", [0, 90, 0])), degrees=True)
        camera = Camera(prim_path=path, position=np.asarray(mount["position_m"]),
                        frequency=asset.get("frequency_hz", 20), resolution=tuple(resolution), orientation=orientation)
        focal_length = camera.get_horizontal_aperture() / (2 * np.tan(np.deg2rad(fov) / 2))
        require(np.isfinite(focal_length) and focal_length > 0, "INVALID_FOCAL_LENGTH", "相機焦距換算無效。")
        camera.set_focal_length(float(focal_length))
        camera.initialize()
        self.bind_camera(camera_id, camera, render_step or replicator_render_step)
        self.scene_objects["cameras"][camera_id] = camera
        return camera

    def create_franka(self, arm_id, assets_root, cube_shapes, root_path="/World/Factory"):
        """沿用型錄 Franka USD 參照、槽位姿態及初始關節角建立手臂並綁定抓放控制器。"""
        import numpy as np
        import isaacsim.core.experimental.utils.stage as stage_utils
        import isaacsim.core.utils.numpy.rotations as rotations
        from isaacsim.core.experimental.prims import XformPrim
        from isaacsim.robot.manipulators.examples.franka.franka_experimental import FrankaExperimental
        from ..devices.equipment_and_regions import _catalog_item
        with self.state._lock:
            setting = deepcopy(self.state.get("arms", arm_id))
            asset = deepcopy(_catalog_item(self.state, "assets", setting["asset_id"]))
            slot = deepcopy(_catalog_item(self.state, "arm_slots", setting["slot_id"]))
        require(isinstance(assets_root, str) and assets_root.strip() and isinstance(asset.get("asset_usd"), str),
                "MISSING_ARM_ASSET", "須提供資產根位置及型錄的 asset_usd。")
        path = self._new_prim_path(root_path, "Arms", arm_id)
        stage_utils.define_prim(path, "Xform")
        orientation = rotations.euler_angles_to_quats(np.asarray(slot.get("rotation_xyz_deg", [0, 0, 0])), degrees=True)
        XformPrim(paths=path, translations=np.asarray(slot["position_m"]).reshape(1, -1),
                  orientations=np.asarray(orientation).reshape(1, -1), reset_xform_op_properties=True)
        robot_path = path + "/Robot"
        stage_utils.add_reference_to_stage(usd_path=assets_root.rstrip("/") + "/" + asset["asset_usd"],
                                           path=robot_path, variants=[("Gripper", "AlternateFinger"), ("Mesh", "Quality")])
        robot = FrankaExperimental(robot_path=robot_path, create_robot=False)
        robot.set_default_state(dof_positions=asset.get("default_dof_positions",
                                [.012, -.568, 0, -2.811, 0, 3.037, .741, .04, .04]))
        self.scene_objects["arms"][arm_id] = robot
        self.bind_franka(arm_id, robot, cube_shapes)
        return robot

    def initialize_arm_poses(self):
        """在 timeline 啟動及 articulation tensors 可用後才重設新增手臂的初始姿態。"""
        with self.state._lock:
            require(self.state.data["active_arm_command_id"] is None
                    and not any(a["held_cube_id"] for a in self.state.data["arms"].values()),
                    "ARM_MOTION_BUSY", "抓放或持物期間不可重設手臂姿態。")
        for robot in self.scene_objects["arms"].values():
            robot.reset_to_default_pose()
            robot.open_gripper()

    def bind_camera(self, camera_id, camera, render_step=None):
        with self.state._lock:
            self.state.get("cameras", camera_id)
        require(callable(getattr(camera, "get_rgba", None))
                and callable(getattr(camera, "get_image_coords_from_world_points", None)),
                "INVALID_CAMERA_BINDING", "相機需提供取像與世界座標投影方法。")
        require(render_step is None or callable(render_step), "INVALID_RENDER_STEP", "render_step 必須可呼叫。")
        self.cameras[camera_id] = camera
        self.render_steps[camera_id] = render_step

    def observe_cube(self, camera_id, cube_id, attempts=2):
        """沿用 1.4.0 的渲染重試與投影裁切；空影像、越界或模糊都回報等待。"""
        import numpy as np
        from ..devices.color_and_cube_recognition import record_camera_observation
        from ..devices.equipment_and_regions import require_camera
        positive(attempts, "attempts", integer=True)
        with self.state._lock:
            cube = deepcopy(self.state.get("cubes", cube_id))
            require_camera(self.state, camera_id, cube["location_id"])
        camera = self.cameras.get(camera_id)
        if camera is None:
            return {"status": "WAITING", "reason": "CAMERA_NOT_BOUND", "detected_color_id": None}
        image = None
        for _ in range(attempts):
            render_step = self.render_steps.get(camera_id)
            if render_step:
                render_step()
            rgba = camera.get_rgba()
            if rgba is not None:
                candidate = np.asarray(rgba)
                if candidate.ndim == 3 and candidate.shape[0] > 0 and candidate.shape[1] > 0 and candidate.shape[2] >= 3:
                    image = candidate
        if image is None:
            return {"status": "WAITING", "reason": "CAMERA_FRAME_NOT_READY", "detected_color_id": None}
        require(cube["position_m"] is not None, "CUBE_POSITION_UNKNOWN", "尚無可供投影的方塊位置。")
        projected = np.asarray(camera.get_image_coords_from_world_points(np.asarray([cube["position_m"]], dtype=np.float32)))
        if projected.ndim != 2 or projected.shape[0] < 1 or projected.shape[1] < 2 or not np.isfinite(projected[0, :2]).all():
            return {"status": "WAITING", "reason": "CAMERA_PROJECTION_NOT_READY", "detected_color_id": None}
        x, y = (int(round(v)) for v in projected[0, :2])
        radius = max(13, int(round(8 + cube["size_m"] * 260)))
        x0, x1 = max(0, x - radius), min(image.shape[1], x + radius + 1)
        y0, y1 = max(0, y - radius), min(image.shape[0], y + radius + 1)
        if x0 >= x1 or y0 >= y1:
            return {"status": "WAITING", "reason": "CUBE_OUTSIDE_CAMERA_IMAGE", "detected_color_id": None}
        result = record_camera_observation(self.state, _report_id(), camera_id, cube_id, image[y0:y1, x0:x1, :3])
        return {"status": "OBSERVED" if result["detected_color_id"] else "WAITING", **result}

    def bind_handler(self, action_kind, handler):
        """可信任 Python 傳入實際動作控制器；handler 收到含 command ID 的要求，完成時另送回報。"""
        allowed = {"ARM_TRANSFER", "STOP_ARM", "MOVE_AGV", "MOVE_EMPTY_AGV", "STOP_AGV",
                   "LOAD_CARGO", "UNLOAD_CARGO", "HANDOVER_CARGO", "RECOVERY_UNLOAD"}
        require(action_kind in allowed and callable(handler), "INVALID_HANDLER", "未知動作種類或控制器不可呼叫。")
        self.handlers[action_kind] = handler

    def receive_report(self, report):
        """僅接收白名單的可信任模擬器回報；LLM 的操作白名單不包含這些完成回報。"""
        from ..function_entry import REPORT_HANDLERS
        from inspect import signature
        require(isinstance(report, dict) and report.get("type") in REPORT_HANDLERS,
                "UNAPPROVED_REPORT", "不支援此完成回報。")
        function = REPORT_HANDLERS[report["type"]]
        params = {k: v for k, v in report.items() if k != "type"}
        try:
            signature(function).bind(self.state, **params)
        except TypeError as error:
            raise FactoryError("INVALID_REPORT_FIELDS", str(error)) from error
        return function(self.state, **params)

    def dispatch_pending(self):
        """送出要求；SENT 只表示控制器已接收，不會自動產生完成回報。"""
        snapshot = self.state.snapshot()
        commands = sorted([c for c in snapshot["commands"].values() if c["status"] == "REQUESTED"
                           and c["dispatch_status"] in {"PENDING", "BLOCKED"}],
                          key=lambda c: (not c["kind"].startswith("STOP_"), c["id"]))
        results = []
        for command in commands:
            handler = self.handlers.get(command["kind"])
            if handler is None:
                reason = "MISSING_" + command["kind"] + "_CONTROLLER"
                _dispatch_status(self.state, command["id"], "BLOCKED", reason)
                results.append({"command_id": command["id"], "status": "BLOCKED", "reason": reason})
                continue
            claimed = _claim_dispatch(self.state, command["id"])
            if claimed is None:
                continue
            try:
                result = handler(claimed)
                if result is False or (isinstance(result, dict) and result.get("accepted") is False):
                    reason = result.get("reason", "CONTROLLER_REJECTED") if isinstance(result, dict) else "CONTROLLER_REJECTED"
                    _dispatch_status(self.state, command["id"], "BLOCKED", reason)
                    results.append({"command_id": command["id"], "status": "BLOCKED", "reason": reason})
                else:
                    _dispatch_status(self.state, command["id"], "SENT")
                    results.append({"command_id": command["id"], "status": "SENT"})
            except Exception as error:
                # 控制器可能已經開始動作，因此不得在下一次輪詢自動重送。
                _dispatch_status(self.state, command["id"], "UNCERTAIN", str(error))
                results.append({"command_id": command["id"], "status": "UNCERTAIN", "reason": str(error)})
        return results

    def bind_franka(self, arm_id, robot, cube_shapes):
        controller = FrankaKinematicPickController(self, arm_id, robot, cube_shapes)
        self.arm_controllers[arm_id] = controller

        def start(command):
            target = self.arm_controllers.get(command["payload"]["arm_id"])
            if target is None:
                return {"accepted": False, "reason": "ARM_CONTROLLER_NOT_BOUND"}
            target.start(command)

        def stop(command):
            target = self.arm_controllers.get(command["payload"]["arm_id"])
            if target is None:
                return {"accepted": False, "reason": "ARM_STOP_CONTROLLER_NOT_BOUND"}
            target.stop(command)

        self.bind_handler("ARM_TRANSFER", start)
        self.bind_handler("STOP_ARM", stop)
        return controller

    def step_arms(self):
        dispatch = self.dispatch_pending()
        for controller in self.arm_controllers.values():
            controller.step()
        return dispatch

    def integration_status(self):
        actions = {"ARM_TRANSFER", "STOP_ARM", "MOVE_AGV", "MOVE_EMPTY_AGV", "STOP_AGV",
                   "LOAD_CARGO", "UNLOAD_CARGO", "HANDOVER_CARGO", "RECOVERY_UNLOAD"}
        return {"bound_camera_ids": sorted(self.cameras), "bound_arm_ids": sorted(self.arm_controllers),
                "bound_actions": sorted(self.handlers), "missing_actions": sorted(actions - self.handlers.keys()),
                "arm_motion_model": "KINEMATIC_ATTACHMENT",
                "required_agv_reports": ["AGV_ARRIVED", "LOADING_CONFIRMED", "UNLOADING_CONFIRMED",
                                         "AGV_STOPPED", "HANDOVER_CONFIRMED", "RECOVERY_UNLOAD_CONFIRMED"]}


def replicator_render_step():
    """已啟動 Isaac Sim 後才呼叫，可作為 bind_camera 的 render_step。"""
    import omni.replicator.core as rep
    rep.orchestrator.step(delta_time=0.0, pause_timeline=False)


class FrankaKinematicPickController:
    """整理自 1.4.0 的 Franka 運動學附著抓放；此模型沒有宣稱接觸力驗證或真實夾持。"""
    phase_steps = (55, 35, 18, 35, 70, 18, 25, 70)

    def __init__(self, bridge, arm_id, robot, cube_shapes):
        with bridge.state._lock:
            bridge.state.get("arms", arm_id)
        self.bridge, self.arm_id, self.robot = bridge, arm_id, robot
        self.cube_shapes = cube_shapes
        self.command = None
        self.active = False
        self.phase = self.tick = 0
        self.holding = self.released = False
        self.home_position = self.home_orientation = None

    def _position(self):
        import numpy as np
        raw = self.cube_shapes[self.command["payload"]["cube_id"]].get_world_poses()[0]
        return np.asarray(raw.numpy() if hasattr(raw, "numpy") else raw, dtype=float)[0]

    def _set_position(self, position):
        import numpy as np
        self.cube_shapes[self.command["payload"]["cube_id"]].set_world_poses(positions=np.asarray(position).reshape(1, -1))

    def start(self, command):
        import numpy as np
        if self.command and self.command["id"] == command["id"]:
            return
        require(not self.active and command["kind"] == "ARM_TRANSFER"
                and command["payload"]["arm_id"] == self.arm_id,
                "CONTROLLER_BUSY", "手臂控制器仍在執行或要求不符。")
        require(command["payload"]["cube_id"] in self.cube_shapes, "CUBE_NOT_BOUND", "尚未綁定方塊的 Isaac 物件。")
        self.command = deepcopy(command)
        _, position, orientation = self.robot.get_current_state()
        self.home_position, self.home_orientation = np.asarray(position[0]).copy(), np.asarray(orientation).copy()
        self.phase = self.tick = 0
        self.holding = self.released = False
        self.active = True

    def _report_place(self):
        from ..arm_operations.sorting_and_transfer import confirm_place
        p = self.command["payload"]
        return confirm_place(self.bridge.state, self.command["id"] + "_PLACE", self.command["id"],
                             self.arm_id, p["cube_id"], p["destination_id"], self._position().tolist())

    def stop(self, stop_command):
        from ..arm_operations.arm_faults_and_takeover import confirm_arm_stopped
        require(self.command and self.command["id"] == stop_command["payload"]["interrupted_command_id"],
                "STOP_TARGET_NOT_BOUND", "控制器沒有該筆中斷動作，須由場景回報實際停止及持物情形。")
        self.active = False
        if self.released:
            self._report_place()
            return
        confirm_arm_stopped(self.bridge.state, stop_command["id"] + "_STOP", stop_command["id"],
                            self.arm_id, self.holding, self._position().tolist())

    def step(self):
        if not self.active:
            return
        import numpy as np
        with self.bridge.state._lock:
            arm = self.bridge.state.get("arms", self.arm_id)
            if arm["status"] not in {"READY", "STANDBY"}:
                return
        p = self.command["payload"]
        position = self._position()
        target = np.asarray(p["destination_position_m"], dtype=float)
        orientation = self.robot.get_downward_orientation()
        final_tick = self.tick + 1 >= self.phase_steps[self.phase]
        if self.phase == 0:
            self.robot.set_end_effector_pose(position + [0, 0, .20], orientation, "damped-least-squares")
        elif self.phase == 1:
            self.robot.set_end_effector_pose(position + [0, 0, .10], orientation, "damped-least-squares")
        elif self.phase == 2:
            self.robot.close_gripper()
            if final_tick:
                from ..arm_operations.sorting_and_transfer import confirm_grasp
                confirm_grasp(self.bridge.state, self.command["id"] + "_GRASP", self.command["id"],
                              self.arm_id, p["cube_id"], position.tolist())
                self.holding = True
        elif self.phase in {3, 4}:
            _, current, _ = self.robot.get_current_state()
            goal = np.asarray(current) + [0, 0, .20] if self.phase == 3 else target + [0, 0, .12]
            self.robot.set_end_effector_pose(goal, orientation, "damped-least-squares")
            _, current, _ = self.robot.get_current_state()
            self._set_position(np.asarray(current)[0] + [0, 0, -.10])
        elif self.phase == 5:
            self._set_position(target)
            self.robot.open_gripper()
            self.holding, self.released = False, True
        elif self.phase == 6:
            self.robot.set_end_effector_pose(target + [0, 0, .25], orientation, "damped-least-squares")
        else:
            self.robot.set_end_effector_pose(self.home_position, self.home_orientation, "damped-least-squares")
        self.tick += 1
        if final_tick:
            self.phase, self.tick = self.phase + 1, 0
            if self.phase == len(self.phase_steps):
                self.active = False
                self._report_place()


class ConveyorKinematicController:
    """沿用舊版輸送帶座標移動、上游相機判色與停帶抓取；只操作已綁定的現有方塊。"""

    def __init__(self, bridge, cube_shapes, speed_m_s, camera_id):
        positive(speed_m_s, "speed_m_s")
        self.bridge, self.cube_shapes = bridge, cube_shapes
        self.speed_m_s, self.camera_id = speed_m_s, camera_id
        with bridge.state._lock:
            self.catalog = deepcopy(bridge.state.data["catalog"])
            bridge.state.get("cameras", camera_id)
        conveyor = self.catalog.get("conveyor", {})
        direction = conveyor.get("flow_direction")
        require(direction in {"+X", "-X", "+Y", "-Y"}, "INVALID_CONVEYOR", "型錄須提供輸送帶幾何及方向。")
        self.axis, self.sign = (0 if direction.endswith("X") else 1), (1 if direction.startswith("+") else -1)
        slots = {s["id"]: s for s in self.catalog["arm_slots"]}
        arms = bridge.state.snapshot()["arms"]
        require(bool(arms), "NO_ARMS", "尚無手臂。")
        self.stations = {aid: self.sign * slots[a["slot_id"]]["position_m"][self.axis] for aid, a in arms.items()}
        self.inspection = min(self.stations.values()) - conveyor.get("camera_inspection_lead_m", .35)
        self.exit = self.sign * conveyor["center_m"][self.axis] + conveyor["size_m"][self.axis] / 2

    def step(self, dt):
        import numpy as np
        from ..devices.color_and_cube_recognition import report_cube_position
        from ..arm_operations.sorting_and_transfer import sort_conveyor, request_next_pick
        positive(dt, "dt")
        snapshot = self.bridge.state.snapshot()
        slots = {slot["id"]: slot for slot in self.catalog["arm_slots"]}
        self.stations = {aid: self.sign * slots[a["slot_id"]]["position_m"][self.axis]
                         for aid, a in snapshot["arms"].items()}
        if snapshot["active_arm_command_id"]:
            return {"status": "PAUSED", "reason": "ARM_TRANSFER_PENDING"}
        if any(t["mode"] == "CONVEYOR" and t["status"] in {"PAUSED", "NEEDS_ATTENTION"} for t in snapshot["tasks"].values()):
            return {"status": "PAUSED", "reason": "ARM_FAULT_REPLANNING_REQUIRED"}
        source = self.catalog["scene"]["sort_zone_id"]
        candidates = [c for c in snapshot["cubes"].values() if c["location_id"] == source and c["status"] in {"AVAILABLE", "ASSIGNED"}]
        for cube in sorted(candidates, key=lambda c: self.sign * c["position_m"][self.axis], reverse=True):
            shape = self.cube_shapes.get(cube["id"])
            if shape is None:
                return {"status": "WAITING", "reason": "CUBE_NOT_BOUND", "cube_id": cube["id"]}
            raw = shape.get_world_poses()[0]
            position = np.asarray(raw.numpy() if hasattr(raw, "numpy") else raw, dtype=float)[0].copy()
            coordinate = self.sign * position[self.axis]
            limit = self.stations.get(cube["owner_arm_id"], self.exit)
            if cube["detected_color_id"] is None:
                limit = min(limit, self.inspection)
            next_coordinate = max(coordinate, min(coordinate + self.speed_m_s * dt, limit))
            position[self.axis] = self.sign * next_coordinate
            shape.set_world_poses(positions=position.reshape(1, -1))
            report_cube_position(self.bridge.state, _report_id(), cube["id"], position.tolist())
            if cube["detected_color_id"] is None and next_coordinate >= self.inspection:
                observation = self.bridge.observe_cube(self.camera_id, cube["id"])
                if observation.get("detected_color_id") is None:
                    return {"status": "WAITING", "reason": "CAMERA_COLOR_UNKNOWN", "cube_id": cube["id"]}
            current = self.bridge.state.snapshot()["cubes"][cube["id"]]
            try:
                if current["status"] == "AVAILABLE" and current["batch_id"]:
                    sort_conveyor(self.bridge.state, current["batch_id"])
                    current = self.bridge.state.snapshot()["cubes"][cube["id"]]
                if current["status"] == "ASSIGNED" and next_coordinate >= self.stations[current["owner_arm_id"]]:
                    command = request_next_pick(self.bridge.state, current["owner_arm_id"], current["task_id"], current["id"])
                    return {"status": "PICK_REQUESTED", "command": command}
            except FactoryError as error:
                return {"status": "WAITING", "reason": error.code, "message": error.reason}
            if next_coordinate >= self.exit and current["status"] == "AVAILABLE":
                return {"status": "WAITING", "reason": "NO_SORT_ASSIGNMENT_AT_EXIT", "cube_id": cube["id"]}
        return {"status": "ADVANCED"}
