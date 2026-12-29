"""把情境四的原始 USD 場景、RGB 相機與運動控制器接到同一份工廠狀態。"""
from datetime import datetime, timezone
import json

from scene_source import create_library_state, load_builder, validate_assets


class FactorySession:
    def __init__(self, config, builder, stage, settings):
        import factory_library as factory
        from arm_motion import ArmMotion
        from agv_motion import AgvMotion
        from isaacsim.sensors.camera import Camera
        self.config, self.builder, self.stage, self.settings = config, builder, stage, settings
        self.state = create_library_state(config, builder.COLORS)
        self.bridge = factory.IsaacBridge(self.state)
        self.arm_motion = ArmMotion(self, stage, builder)
        self.agv_motion = AgvMotion(self, stage)
        self.bridge.bind_handler("ARM_TRANSFER", self.arm_motion.start)
        self.bridge.bind_handler("STOP_ARM", self.arm_motion.stop)
        for kind in ("MOVE_AGV", "MOVE_EMPTY_AGV", "LOAD_CARGO", "UNLOAD_CARGO", "HANDOVER_CARGO", "RECOVERY_UNLOAD"):
            self.bridge.bind_handler(kind, self.agv_motion.start)
        self.bridge.bind_handler("STOP_AGV", self.agv_motion.stop)
        self.camera_id = config["sorting_camera"]["id"]
        self.camera = Camera(prim_path="/World/Cameras/" + self.camera_id, resolution=tuple(settings["camera_resolution"]))
        self.camera.initialize()
        self.bridge.bind_camera(self.camera_id, self.camera)
        self.runtime = settings["take"] / "runtime"
        self.runtime.mkdir()
        self.status = "Reading the existing RGB camera..."
        self.fault_after_loading = set()
        self.last_event_index = 0
        self.camera_attempts = {obj["id"]: 0 for obj in config["objects"]}
        self.camera_ready = False
        self.frame = 0
        self.log("SESSION_STARTED", scenario=config["scenario"], motion_model="EXISTING_MODEL_USD_KINEMATICS")

    def log(self, event, **details):
        entry = {"time_utc": datetime.now(timezone.utc).isoformat(), "event": event, **details}
        with (self.runtime / "session_events.jsonl").open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(entry, ensure_ascii=False, default=str) + "\n")

    def _observe(self):
        import omni.replicator.core as rep
        if self.frame < 15:
            return
        pending = [cube for cube in self.state.snapshot()["cubes"].values()
                   if cube["status"] in {"AVAILABLE", "ASSIGNED"} and cube["detected_color_id"] is None
                   and self.camera_attempts[cube["id"]] < 60]
        if not pending:
            return
        cube = pending[0]
        self.camera_attempts[cube["id"]] += 1
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
        result = self.bridge.observe_cube(self.camera_id, cube["id"])
        if result.get("detected_color_id"):
            self.log("ACTUAL_RGB_CLASSIFIED", cube_id=cube["id"], **result)
            observed = sum(c["detected_color_id"] is not None for c in self.state.snapshot()["cubes"].values())
            self.status = f"RGB observed {observed}/{len(self.config['objects'])} cubes."
            if observed == len(self.config["objects"]):
                self.camera_ready = True
                self.status = "Camera ready."
                self.log("CAMERA_INVENTORY_READY", observed_count=observed)
        elif self.camera_attempts[cube["id"]] in (1, 20, 60):
            self.log("ACTUAL_RGB_WAITING", cube_id=cube["id"], observation=result)
            from PIL import Image
            image = self.camera.get_rgba()
            if image is not None and getattr(image, "size", 0):
                Image.fromarray(image).save(self.runtime / "camera_latest.png")

    def _collect_events(self):
        events = self.state.snapshot()["events"]
        new = events[self.last_event_index:]
        self.last_event_index = len(events)
        for event in new:
            with (self.runtime / "factory_events.jsonl").open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(event, ensure_ascii=False) + "\n")
            if event["type"] in {"ARM_FAULT", "AGV_FAULT"}:
                raise RuntimeError("Equipment fault during replay: " + event["type"])

    def flush(self):
        data = {"status": self.status, "state": self.state.snapshot()}
        (self.runtime / "status.json").write_text(json.dumps(data, indent=2), encoding="utf-8")

    def close(self):
        self.flush()
        product = getattr(self.camera, "_render_product", None)
        if product is not None and callable(getattr(product, "destroy", None)):
            product.destroy()


async def load_scene(source, settings):
    """Load the original scene into a temporary USD stage for headless capture."""
    import omni.usd
    import omni.timeline
    from omni.kit.viewport.utility import get_active_viewport

    validate_assets(source["config"], settings["assets_root"])
    builder = load_builder(source)
    stage = builder.build_stage(source["config"], settings["assets_root"])
    stage.SetEditTarget(stage.GetRootLayer())
    loaded, error = await omni.usd.get_context().attach_stage_async(stage)
    if not loaded:
        raise RuntimeError(error)
    omni.timeline.get_timeline_interface().stop()
    viewport = get_active_viewport()
    if viewport:
        viewport.camera_path = builder.OVERVIEW
    return FactorySession(source["config"], builder, stage, settings)
