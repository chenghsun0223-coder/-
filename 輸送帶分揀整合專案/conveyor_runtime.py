"""同步輸送帶實際位置、相機判色及到站抓放，並沿用共用狀態和既有 Franka 控制器。"""
from datetime import datetime, timezone
from queue import Queue, Empty
from threading import RLock, Thread
from time import monotonic
from uuid import uuid4
import json
from copy import deepcopy
import numpy as np

from conveyor_scene import PROJECT_ROOT, create_state, bin_frame_colors, sync_bin_frames
from arm_motion import ArmMotion, SceneObject
from factory_library.state_tracking.progress_and_event_log import atomic


@atomic(affects_planning=False)
def publish_positions(state, updates, frame):
    from factory_library import report_cube_position
    for cid, position in updates.items():
        report_cube_position(state, f"BELT_{frame}_{uuid4().hex[:12].upper()}_{cid}", cid, position)


class ConveyorSession:
    def __init__(self, catalog, configuration, config, helpers, stage, settings):
        import factory_library as factory
        from isaacsim.sensors.camera import Camera
        self.config, self.builder, self.stage, self.settings = config, helpers, stage, settings
        self.state = create_state(catalog, configuration, config)
        self.bridge = factory.IsaacBridge(self.state)
        self.arm_motion = ArmMotion(self, stage, helpers)
        self.bridge.bind_handler("ARM_TRANSFER", self.arm_motion.start)
        self.bridge.bind_handler("STOP_ARM", self.arm_motion.stop)
        self.camera_id = config["sorting_camera"]["id"]
        self.camera = Camera(prim_path="/World/Cameras/" + self.camera_id, resolution=tuple(settings["camera_resolution"]))
        self.camera.initialize(); self.bridge.bind_camera(self.camera_id, self.camera)
        self.runtime = PROJECT_ROOT / "runtime" / (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid4().hex[:6])
        self.runtime.mkdir(parents=True)
        self.lock, self.messages = RLock(), []
        self.queue, self.controls, self.results = Queue(), Queue(), Queue()
        self.waiting_instruction = None
        self.planning = self.paused = self.closed = False
        self.last_plan = self.last_result = None
        self.actual_positions = {}
        self.auto_replan = settings["auto_replan_on_fault"]
        self.last_event_index = self.last_ui_update = self.frame = 0
        self.last_dispatch_error = None; self.camera_ready = False
        self.last_status_write_error = None
        self._session_pointer_published = False
        self.sorting_enabled = False; self.belt_state = "WAITING_FOR_INSTRUCTION"
        self.last_telemetry = 0.; self.last_sort_revision = None
        self.markers = [SceneObject(stage, str(p.GetPath())) for p in stage.GetPrimAtPath("/World/Conveyor/Markers").GetChildren()]
        self.camera_attempts = {o["id"]: 0 for o in config["objects"]}
        self.frame_colors = {}; self.actual_frame_colors = {}
        self.status = "Camera warming up. Enter a conveyor sorting instruction."
        self.log("CONVEYOR_SESSION_STARTED", batch_id=config["batch_id"], source_models_preserved=True,
                 motion_model="EXISTING_MODEL_USD_KINEMATICS", belt_mode="INDEXED_STOP_DURING_PICK")
        self._sync_bin_frames()
        self.flush()

    def log(self, event, **details):
        entry = {"time_utc": datetime.now(timezone.utc).isoformat(), "event": event, **details}
        with self.lock:
            self.messages.append(entry)
            self.messages = self.messages[-200:]
            with (self.runtime / "session_events.jsonl").open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(entry, ensure_ascii=False, default=str) + "\n")
        print("[FactoryIntegration] " + json.dumps(entry, ensure_ascii=False, default=str), flush=True)

    def reachable_destinations(self):
        import factory_library as factory
        result = {}
        for arm_id in self.state.snapshot()["arms"]:
            result[arm_id] = [box["id"] for box in self.config["bins"] if factory.can_arm_reach(self.state, arm_id, box["id"])["reachable"]]
        return result

    def submit(self, instruction):
        if not isinstance(instruction, str) or not instruction.strip():
            raise ValueError("Please enter a Chinese or English instruction.")
        request_id = "INSTRUCTION_" + uuid4().hex[:12].upper()
        self.queue.put({"type": "instruction", "id": request_id, "instruction": instruction.strip()})
        self.log("INSTRUCTION_QUEUED", request_id=request_id, instruction=instruction.strip())
        return {"accepted": True, "request_id": request_id, "status": "QUEUED"}

    def request_control(self, value):
        if value.get("action") not in {"pause", "resume", "fault_after_place", "arm_fault", "auto_replan"}:
            raise ValueError("Unsupported control action")
        if value.get("action") in {"fault_after_place", "arm_fault"}:
            self.state.get("arms", value.get("arm_id"))
        self.controls.put({"type": "control", **value})
        return {"accepted": True, "status": "CONTROL_QUEUED"}

    def _control(self, value):
        import factory_library as factory
        action = value["action"]
        if action == "pause":
            self.paused = True
        elif action == "resume":
            self.paused = False
        elif action == "fault_after_place":
            factory.schedule_arm_fault(self.state, value["arm_id"])
        elif action == "arm_fault":
            factory.report_arm_fault(self.state, value["arm_id"], "OPERATOR_FAULT")
        else:
            self.auto_replan = bool(value["enabled"])
        self.log("OPERATOR_CONTROL", **value)
        if action == "arm_fault":
            self.bridge.dispatch_pending()

    def _execute_planner_result(self, request, result):
        import factory_library as factory
        self.last_plan = result.get("plan")
        if result.get("accepted"):
            result["execution"] = factory.execute_plan(self.state, result["plan"])
            result["accepted"] = result["execution"]["accepted"]
        self.last_result = {"request_id": request["id"], **result}
        self.planning = False
        if result.get("accepted"):
            operations = result["plan"]["operations"]
            query_only = all(op["op"].startswith("GET_") or op["op"] in {"QUERY_ENTITY", "FIND_SUPPORT_ARMS"} for op in operations)
            if query_only:
                self.status = "Query complete: " + result["plan"]["intent_summary"]
            else:
                self.status = "Plan accepted. New motion is paused." if self.paused else "Plan accepted. Executing existing scene actions."
        else:
            errors = result.get("execution", result.get("validation", {})).get("errors", [])
            self.status = "Plan rejected: " + " | ".join(errors)
        self.log("INSTRUCTION_RESULT", request_id=request["id"], instruction=request["instruction"], result=result)

    def _collect_events(self):
        events = self.state.snapshot()["events"]
        new = events[self.last_event_index:]
        self.last_event_index = len(events)
        for event in new:
            with (self.runtime / "factory_events.jsonl").open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(event, ensure_ascii=False) + "\n")
            if event["type"] == "ARM_FAULT":
                self.status = "Fault detected. Enter a takeover instruction."
                self.log("FAULT_REPLANNING_EVENT", factory_event=event)
                if self.auto_replan:
                    self.submit("目前出現故障，請依最新狀態接手未完成工作或運單；保留原批次、方塊及目的地。若無法安全接手，查詢並說明等待原因。")

    def _step_actions(self, dt):
        self.frame += 1
        try:
            while True:
                value = self.controls.get_nowait()
                try:
                    self._control(value)
                except Exception as error:
                    self.status = "Control rejected: " + str(error)
                    self.log("CONTROL_REJECTED", reason=str(error), control=value)
        except Empty:
            pass
        self.arm_motion.step(dt)
        try:
            while True:
                request, result = self.results.get_nowait()
                self._accept_planner_result(request, result)
        except Empty:
            pass
        if self.waiting_instruction is None and not self.planning:
            try:
                item = self.queue.get_nowait()
                if item["type"] == "control":
                    self._control(item)
                else:
                    self.waiting_instruction = item
            except Empty:
                pass
        # 新指令在目前動作完成後取快照；已開始的動作繼續送出真實完成回報。
        if self.waiting_instruction and not self.planning and self.arm_motion.active is None:
            request, self.waiting_instruction = self.waiting_instruction, None
            self._begin_planning(request)
        if not self.planning and self.waiting_instruction is None:
            self._observe()
        self._schedule()
        self._collect_events()
        if monotonic() - self.last_ui_update > .3:
            self.actual_positions = {cid: obj.position().tolist() for cid, obj in self.arm_motion.cubes.items()}
            self.flush()
            self.last_ui_update = monotonic()

    def _state_snapshot(self):
        state = self.state.snapshot()
        with self.lock:
            return {"ready": True, "scenario": self.config["scenario"], "status": self.status,
                    "planning": self.planning, "paused": self.paused,
                    "motion_model": "EXISTING_MODEL_USD_KINEMATICS",
                    "observed_count": sum(c["detected_color_id"] is not None for c in state["cubes"].values()),
                    "actual_positions_m": deepcopy(self.actual_positions), "state": state,
                    "last_plan": deepcopy(self.last_plan), "last_result": deepcopy(self.last_result),
                    "messages": deepcopy(self.messages[-30:]), "runtime_directory": str(self.runtime),
                    "status_write_error": self.last_status_write_error}

    def close(self):
        self.closed = True
        self.flush()
        product = getattr(self.camera, "_render_product", None)
        if product is not None and callable(getattr(product, "destroy", None)):
            product.destroy()

    def _sync_bin_frames(self):
        colors = bin_frame_colors(self.state)
        if colors != self.frame_colors:
            self.actual_frame_colors = sync_bin_frames(self.stage, colors)
            self.frame_colors = colors
            self.log("BIN_FRAME_COLORS_UPDATED", colors_srgb=colors, actual_colors_linear=self.actual_frame_colors)

    def _begin_planning(self, request):
        from conveyor_planner import ConveyorPlanner
        import factory_library as factory
        self._publish_positions()
        self.planning = True; self.status = "LLM planning: " + request["instruction"]
        self.log("LLM_REQUESTED", request_id=request["id"], instruction=request["instruction"], model=self.settings["model"])
        def work():
            try:
                model = ConveyorPlanner(self)
                result = factory.plan_instruction(self.state, request["instruction"], model)
                if not result.get("accepted") and result.get("validation", {}).get("code"):
                    model.feedback = {"plan": result.get("plan"), "errors": result["validation"]["errors"]}
                    self.log("PLAN_VALIDATION_RETRY", request_id=request["id"], feedback=model.feedback)
                    result = factory.plan_instruction(self.state, request["instruction"], model)
            except Exception as error:
                result = {"accepted": False, "validation": {"errors": [str(error)]}}
            self.results.put((request, result))
        Thread(target=work, daemon=True, name="ConveyorLLM").start()

    def _accept_planner_result(self, request, result):
        self._publish_positions()
        self._execute_planner_result(request, result)
        if result.get("accepted"):
            self._sync_bin_frames()
        if result.get("accepted") and any(o["op"] == "SORT_CONVEYOR" for o in result["plan"]["operations"]):
            self.sorting_enabled = True
            self.log("CONVEYOR_SORTING_ENABLED", batch_id=self.config["batch_id"])

    def _publish_positions(self):
        updates = {}
        for cid, cube in self.state.snapshot()["cubes"].items():
            if cube["status"] in {"AVAILABLE", "ASSIGNED"}:
                actual = self.arm_motion.cubes[cid].position().tolist()
                if np.linalg.norm(np.asarray(actual) - cube["position_m"]) > .00001:
                    updates[cid] = actual
        if updates:
            publish_positions(self.state, updates, self.frame)
        self.last_telemetry = monotonic()

    def _observe(self):
        import omni.replicator.core as rep
        import factory_library as factory
        if self.frame < 15:
            return
        if not self.camera_ready:
            rep.orchestrator.step(delta_time=0., pause_timeline=False)
            image = self.camera.get_rgba()
            if image is not None and image.ndim == 3 and image.size:
                self.camera_ready = True
                self.status = "Ready. Start conveyor sorting with a Chinese instruction."
                self.log("RGB_CAMERA_READY")
            return
        axis, sign = self.config["axis"], self.config["sign"]
        for cid, cube in self.state.snapshot()["cubes"].items():
            position = self.arm_motion.cubes[cid].position()
            if cube["status"] not in {"AVAILABLE", "ASSIGNED"} or cube["detected_color_id"] is not None:
                continue
            if sign * position[axis] < self.config["inspection_coordinate"] - .003:
                continue
            if self.camera_attempts[cid] >= 60:
                self.status = "Waiting: RGB color remains UNKNOWN for " + cid
                return
            self._publish_positions()
            self.camera_attempts[cid] += 1
            rep.orchestrator.step(delta_time=0., pause_timeline=False)
            image = self.camera.get_rgba()
            half = cube["size_m"] * .28
            corners = np.array([position + [x, y, cube["size_m"] / 2] for x in (-half, half) for y in (-half, half)])
            pixels = np.asarray(self.camera.get_image_coords_from_world_points(corners))
            if image is None or image.ndim != 3 or not np.isfinite(pixels).all():
                return
            x0, y0 = np.floor(pixels.min(axis=0)).astype(int)
            x1, y1 = np.ceil(pixels.max(axis=0)).astype(int)
            x0, x1 = max(0, x0), min(image.shape[1], x1 + 1)
            y0, y1 = max(0, y0), min(image.shape[0], y1 + 1)
            if x0 >= x1 or y0 >= y1:
                self.status = "Waiting: inspection cube is outside the RGB camera image"
                return
            result = factory.record_camera_observation(self.state, f"RGB_{self.frame}_{cid}", self.camera_id, cid, image[y0:y1, x0:x1, :3])
            if result["detected_color_id"]:
                self.log("ACTUAL_RGB_CLASSIFIED", cube_id=cid, **result)
            elif self.camera_attempts[cid] in {1, 20, 60}:
                self.log("RGB_UNKNOWN", cube_id=cid, **result)
            return

    def _advance_belt(self, dt):
        if self.paused or not self.sorting_enabled or self.planning or self.waiting_instruction:
            self.belt_state = "PAUSED" if self.paused else "WAITING_FOR_INSTRUCTION"; return
        if self.arm_motion.active or self.state.snapshot()["active_arm_command_id"]:
            self.belt_state = "INDEXED_PICK_HOLD"; return
        cubes = [c for c in self.state.snapshot()["cubes"].values() if c["status"] in {"AVAILABLE", "ASSIGNED"}]
        if not cubes:
            complete = all(c["status"] == "PLACED" for c in self.state.snapshot()["cubes"].values())
            self.belt_state = "COMPLETED" if complete else "WAITING_FOR_RECOVERY"
            return
        axis, sign = self.config["axis"], self.config["sign"]
        stops = []
        slots = {s["id"]: s for s in self.state.data["catalog"]["arm_slots"]}
        for cube in cubes:
            coordinate = sign * self.arm_motion.cubes[cube["id"]].position()[axis]
            target = self.config["inspection_coordinate"]
            if cube["detected_color_id"] is not None:
                if cube["status"] != "ASSIGNED":
                    stops.append(0.); continue
                arm = self.state.get("arms", cube["owner_arm_id"])
                target = sign * slots[arm["slot_id"]]["position_m"][axis]
            stops.append(max(0., target - coordinate))
        distance = min(self.settings["conveyor_speed_m_s"] * dt, min(stops))
        if distance < .000001:
            self.belt_state = "INSPECTION_OR_PICK_HOLD"; return
        self.belt_state = "RUNNING"
        for cube in cubes:
            shape = self.arm_motion.cubes[cube["id"]]; position = shape.position()
            position[axis] += sign * distance; shape.set_position(position)
        belt = self.config["conveyor"]; lo = belt["center_m"][axis] - belt["size_m"][axis] / 2
        length = belt["size_m"][axis]
        for marker in self.markers:
            position = marker.position(); position[axis] = lo + (position[axis] - lo + sign * distance) % length
            marker.set_position(position)
        if monotonic() - self.last_telemetry >= self.settings["telemetry_interval_seconds"]:
            self._publish_positions()

    def _schedule(self):
        import factory_library as factory
        if self.paused or self.planning or self.waiting_instruction or not self.sorting_enabled:
            return
        state = self.state.snapshot()
        observed = [c for c in state["cubes"].values() if c["status"] == "AVAILABLE" and c["detected_color_id"] is not None]
        if observed and self.last_sort_revision != state["planning_revision"]:
            try:
                factory.sort_conveyor(self.state, self.config["batch_id"])
            except factory.FactoryError as error:
                self.status = "Waiting: " + str(error)
                if str(error) != self.last_dispatch_error:
                    self.log("SORT_WAITING", reason=str(error)); self.last_dispatch_error = str(error)
            self.last_sort_revision = self.state.snapshot()["planning_revision"]
        state = self.state.snapshot()
        if self.arm_motion.active is None and state["active_arm_command_id"] is None:
            slots = {s["id"]: s for s in state["catalog"]["arm_slots"]}
            for cube in state["cubes"].values():
                if cube["status"] != "ASSIGNED":
                    continue
                arm = state["arms"][cube["owner_arm_id"]]
                actual = self.arm_motion.cubes[cube["id"]].position()
                station = slots[arm["slot_id"]]["position_m"][self.config["axis"]]
                if self.config["sign"] * (actual[self.config["axis"]] - station) < -.003:
                    continue
                try:
                    self._publish_positions()
                    factory.request_next_pick(self.state, arm["id"], cube["task_id"], cube["id"])
                    self.log("CONVEYOR_PICK_REQUESTED", cube_id=cube["id"], arm_id=arm["id"], actual_position_m=actual.tolist())
                    break
                except factory.FactoryError as error:
                    self.status = "Waiting: " + str(error)
                    if str(error) != self.last_dispatch_error:
                        self.log("PICK_WAITING", reason=str(error)); self.last_dispatch_error = str(error)
        for result in self.bridge.dispatch_pending():
            if result["status"] in {"BLOCKED", "UNCERTAIN"}:
                self.status = "Action waiting: " + result.get("reason", result["status"])
                self.log("ACTION_WAITING", **result)

    def step(self, dt):
        self._advance_belt(dt)
        self._step_actions(dt)
        if all(c["status"] == "PLACED" for c in self.state.snapshot()["cubes"].values()) and self.arm_motion.active is None:
            self.belt_state = "COMPLETED"
            self.status = "Batch completed: all conveyor cubes have confirmed 3D placements."

    def snapshot(self):
        value = self._state_snapshot()
        value.update(workflow="CONVEYOR", conveyor_state=self.belt_state, camera_ready=self.camera_ready,
                     sorting_enabled=self.sorting_enabled, batch_id=self.config["batch_id"],
                     bin_frame_colors_srgb=self.frame_colors, bin_frame_colors_linear=self.actual_frame_colors)
        return value

    def flush(self):
        """原子更新執行紀錄，檔案暫時被鎖住時保留記憶體狀態並於下一幀重試。"""
        value = self.snapshot()
        value["status_write_error"] = None
        temporary = self.runtime / "status.pending"
        try:
            temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")
            temporary.replace(self.runtime / "status.json")
            if not self._session_pointer_published:
                pointer = PROJECT_ROOT / "runtime/current_session.json"
                pending_pointer = PROJECT_ROOT / "runtime/current_session.pending"
                pending_pointer.write_text(json.dumps({"session_directory": str(self.runtime)}, ensure_ascii=False), encoding="utf-8")
                pending_pointer.replace(pointer)
                self._session_pointer_published = True
        except OSError as error:
            # 紀錄檔的鎖定不代表機械臂故障；HTTP 查詢仍讀取最新的共用狀態。
            message = str(error)
            if message != self.last_status_write_error:
                print("[Conveyor] STATUS_WRITE_WAITING: " + message, flush=True)
            self.last_status_write_error = message
            return False
        self.last_status_write_error = None
        return True
