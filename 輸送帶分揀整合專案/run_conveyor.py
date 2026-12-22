"""啟動獨立的三臂輸送帶專案，讓中文指令驅動既有 Franka 模型及共用功能庫。"""
from pathlib import Path
from time import monotonic
import argparse
import hashlib
import json
import os
import sys
import tempfile
import traceback

sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
from conveyor_scene import PROJECT_ROOT, load_settings, load_helpers, load_cell, create_state, build_stage


class ConveyorApplication:
    def __init__(self, app, settings, headless):
        self.app, self.settings, self.headless = app, settings, headless
        self.session = self.panel = None
        self.pending_scene = None
        self.execution_trace = None
        self.video_recorder = None

    def request_scene(self, number):
        if self.video_recorder and self.video_recorder.ready:
            raise ValueError("Finish the current code video before resetting the batch.")
        if number != 1:
            raise ValueError("This project contains the original three-arm conveyor cell only")
        if self.session and (self.session.planning or self.session.arm_motion.active or self.session.sorting_enabled and self.session.belt_state != "COMPLETED" and not self.session.paused):
            self.session.status = "Pause the conveyor and wait for current motion to finish before resetting."
            raise ValueError(self.session.status)
        if self.session and any(c["held"] or c["status"] == "NEEDS_ATTENTION" for c in self.session.state.snapshot()["cubes"].values()):
            raise ValueError("Resolve the held/uncertain cube before resetting the batch")
        self.pending_scene = 1

    async def load_scene(self):
        import omni.usd
        import omni.timeline
        from omni.kit.viewport.utility import get_active_viewport
        from conveyor_runtime import ConveyorSession
        if self.panel:
            self.panel.close(); self.panel = None
        if self.session:
            self.session.close(); self.session = None
        catalog, configuration, config = load_cell(self.settings)
        helpers = load_helpers(self.settings)
        stage = build_stage(self.settings, config, configuration, helpers)
        stage.SetEditTarget(stage.GetRootLayer())
        loaded, error = await omni.usd.get_context().attach_stage_async(stage)
        if not loaded:
            raise RuntimeError(error)
        omni.timeline.get_timeline_interface().stop()
        viewport = get_active_viewport()
        if viewport:
            viewport.camera_path = helpers.OVERVIEW
        self.session = ConveyorSession(catalog, configuration, config, helpers, stage, self.settings)
        if self.execution_trace:
            self.execution_trace.set_session(self.session.runtime)
        if self.video_recorder:
            self.video_recorder.bind(self.session, self.execution_trace)
        if not self.headless:
            from command_panel import ConveyorPanel
            self.panel = ConveyorPanel(self)
        self.pending_scene = None


def main():
    parser = argparse.ArgumentParser(description="Three-arm conveyor using existing Franka assets and factory_library")
    parser.add_argument("--preflight", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--instruction")
    parser.add_argument("--max-seconds", type=float, default=0)
    parser.add_argument("--quit-when-done", action="store_true")
    parser.add_argument("--control-port", type=int)
    parser.add_argument("--trace-code", action="store_true")
    parser.add_argument("--show-code", action="store_true")
    parser.add_argument("--code-video")
    parser.add_argument("--ffmpeg-executable")
    args = parser.parse_args()
    settings = load_settings()
    if args.control_port is not None:
        if not 1 <= args.control_port <= 65535:
            raise ValueError("control-port must be between 1 and 65535")
        settings["control_port"] = args.control_port
    catalog, configuration, config = load_cell(settings)
    state = create_state(catalog, configuration, config)
    if args.preflight:
        print(json.dumps({"workflow": "CONVEYOR", "arms": list(state.data["arms"]), "cubes": len(state.data["cubes"]),
                          "flow_direction": config["conveyor"]["flow_direction"], "batch_id": config["batch_id"],
                          "all_colors_unknown": all(c["detected_color_id"] is None for c in state.data["cubes"].values()),
                          "sorting_rules": state.data["sorting_rules"]}, ensure_ascii=False, indent=2)); return 0
    portable = Path(tempfile.gettempdir()) / "factory_conveyor_integration" / hashlib.sha256(str(PROJECT_ROOT).encode()).hexdigest()[:12]
    portable.mkdir(parents=True, exist_ok=True)
    font = Path("C:/Windows/Fonts/msjh.ttc")
    font_args = []
    if font.is_file() and not args.headless:
        region = portable / "chinese_glyphs.txt"
        region.write_text("".join(chr(i) for i in range(0x3000, 0xA000)), encoding="utf-8")
        font_args = [f"--/app/font/customFontPath={font.as_posix()}", f"--/app/font/japaneseFontPath={font.as_posix()}",
                     "--/app/font/useJapaneseRegion=true", f"--/app/font/customRegionFiles=[{region.as_posix()}]", "--/app/font/overresolutionSize=30"]
    sys.argv = [sys.argv[0], "--portable-root", str(portable), "--/app/vulkan=false"]
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": args.headless, "create_new_stage": False, "width": 1280, "height": 720,
                         "window_width": settings["window_width"], "window_height": settings["window_height"], "anti_aliasing": 2,
                         "extra_args": ["--/app/window/title=Factory Conveyor Integration", "--/app/runLoops/main/rateLimitEnabled=true",
                                        "--/app/runLoops/main/rateLimitFrequency=30", "--/app/viewport/grid/enabled=false"] + font_args})
    application = ConveyorApplication(app, settings, args.headless)
    server = None; code = 0; submitted = False
    started = previous = monotonic()
    try:
        if args.trace_code or args.show_code or args.code_video:
            from execution_trace import create_factory_trace
            application.execution_trace = create_factory_trace(PROJECT_ROOT.parent)
        if args.code_video:
            from synchronized_video import SynchronizedCodeVideo
            application.video_recorder = SynchronizedCodeVideo(args.code_video, args.ffmpeg_executable)
        app.run_coroutine(application.load_scene())
        if application.execution_trace:
            application.execution_trace.start(trace_current_thread=False)
        from control_server import start_control_server
        server = start_control_server(application, settings["control_port"])
        if args.show_code and not args.headless:
            from execution_trace import open_code_window
            print("[Conveyor code] " + open_code_window(settings["control_port"]), flush=True)
        print(f"[Conveyor] http://127.0.0.1:{settings['control_port']}/status", flush=True)
        while app.is_running():
            app.update(); now = monotonic(); dt = min(.06, max(.001, now - previous)); previous = now
            if application.pending_scene is not None:
                app.run_coroutine(application.load_scene())
            session = application.session
            try:
                if application.execution_trace:
                    application.execution_trace.run(session.step, dt)
                else:
                    session.step(dt)
            except Exception as error:
                session.paused = True; session.status = "Stopped: " + str(error)
                session.log("EXECUTION_ERROR", reason=str(error), traceback=traceback.format_exc())
                if session.arm_motion.active:
                    import factory_library as factory
                    factory.report_arm_fault(session.state, session.arm_motion.active["command"]["payload"]["arm_id"], "MOTION_ERROR")
                    session.bridge.dispatch_pending()
            if application.panel:
                application.panel.update()
            if application.video_recorder:
                application.video_recorder.step()
            video_ready = (application.video_recorder is None or application.video_recorder.ready
                           and monotonic() - application.video_recorder.started >= 2)
            if args.instruction and session.camera_ready and not submitted and video_ready:
                if application.execution_trace:
                    application.execution_trace.run(session.submit, args.instruction)
                else:
                    session.submit(args.instruction)
                submitted = True
            if (args.quit_when_done and session.belt_state == "COMPLETED" and session.arm_motion.active is None
                    and all(c["status"] == "PLACED" for c in session.state.snapshot()["cubes"].values())
                    and (application.video_recorder is None or application.video_recorder.completed_at is not None
                         and monotonic() - application.video_recorder.completed_at >= 8)):
                break
            if args.max_seconds and now - started > args.max_seconds:
                code = 3; break
    finally:
        if server:
            server.shutdown(); server.server_close()
        if application.video_recorder:
            application.video_recorder.close()
        if application.session:
            application.session.close()
        if application.execution_trace:
            application.execution_trace.stop()
        app.close(wait_for_replicator=False)
    return code


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        error_path = PROJECT_ROOT / "runtime/startup_error.json"
        error_path.parent.mkdir(parents=True, exist_ok=True)
        error_path.write_text(json.dumps({"error": str(error), "traceback": traceback.format_exc()}, ensure_ascii=False, indent=2), encoding="utf-8")
        traceback.print_exc(); raise SystemExit(1)
