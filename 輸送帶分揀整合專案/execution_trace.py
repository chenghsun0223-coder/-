"""追蹤實際到達的 Python 業務程式行，提供唯讀程式碼視窗與執行紀錄。"""
from collections import deque
from datetime import datetime, timezone
from hashlib import sha256
from inspect import getsourcelines, unwrap
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, RLock, Thread, current_thread
from time import monotonic
from types import CodeType
import os
import json
import subprocess
import sys
import threading
from sequential_workflow import WorkflowStepHistory


class ExecutionTrace:
    """只觀察指定函式的真實 line 事件，不修改設備狀態或暫停執行。"""

    def __init__(self, source_root):
        self.source_root = Path(source_root).resolve()
        self.targets, self.sources = {}, {}
        self.lock = RLock()
        self.enabled = False
        self.latest = None
        self.recent = deque(maxlen=8)
        self.sequence = self.dropped_events = 0
        self.writer_error = self.trace_error = None
        self.journal = None
        self.started = monotonic()
        self.queue = Queue(maxsize=20000)
        self.stop_event = Event()
        self.writer = None
        self._started = False
        self.pending_writes = 0
        self._last_key = None
        self.workflow = WorkflowStepHistory()

    def watch(self, function, markers=()):
        """從實際來源計算行號；有指定文字時，只觀察包含該文字的程式行。"""
        function = unwrap(function)
        path = Path(function.__code__.co_filename).resolve()
        relative = path.relative_to(self.source_root).as_posix()
        raw = path.read_bytes()
        self.workflow.register_source(relative, raw)
        self.sources[relative] = {
            "lines": raw.decode("utf-8-sig").splitlines(),
            "sha256": sha256(raw).hexdigest(),
        }
        lines, first_line = getsourcelines(function)
        selected = {first_line + i for i, line in enumerate(lines)
                    if any(marker in line for marker in markers)} if markers else None
        if markers and not selected:
            raise ValueError("No trace checkpoints found in " + function.__qualname__)

        def register(code):
            self.targets[code] = (relative, selected)
            for value in code.co_consts:
                if isinstance(value, CodeType):
                    register(value)
        register(function.__code__)

    def set_session(self, runtime_directory):
        """每個批次使用自己的追蹤檔；舊佇列仍寫回原批次。"""
        with self.lock:
            self.journal = Path(runtime_directory) / "execution_trace.jsonl"
            self.latest = None
            self.recent.clear()
            self.sequence = 0
            self.started = monotonic()
            self._last_key = None
            self.workflow.reset(Path(runtime_directory).name)

    def start(self, trace_current_thread=True):
        if sys.gettrace() is not None or threading.gettrace() is not None:
            raise RuntimeError("Another Python tracer is already active.")
        self.previous_trace, self.previous_thread_trace = sys.gettrace(), threading.gettrace()
        self.stop_event.clear()
        self.writer = Thread(target=self._write_events, name="FactoryTraceWriter", daemon=True)
        self.writer.start()
        self._started = True
        self.enabled = True
        threading.settrace(self._trace)
        if trace_current_thread:
            sys.settrace(self._trace)

    def run(self, function, *args, **kwargs):
        """只在工廠作業更新期間啟用主執行緒追蹤，讓繪圖與影片編碼維持正常速度。"""
        previous = sys.gettrace()
        sys.settrace(self._trace)
        try:
            return function(*args, **kwargs)
        finally:
            sys.settrace(previous)

    def stop(self):
        if not self._started:
            return
        self._started = False
        self.enabled = False
        sys.settrace(self.previous_trace)
        threading.settrace(self.previous_thread_trace)
        self.stop_event.set()
        if self.writer:
            self.writer.join(timeout=2)

    @staticmethod
    def _context(frame):
        values = frame.f_locals
        result = {key: values[key] for key in ("arm_id", "cube_id", "batch_id", "command_id", "request_id", "plan_id")
                  if isinstance(values.get(key), (str, int))}
        plan = values.get("plan")
        if isinstance(plan, dict) and isinstance(plan.get("plan_id"), str):
            result["plan_id"] = plan["plan_id"]
        payload = values.get("p")
        if not isinstance(payload, dict):
            command = values.get("command")
            payload = command.get("payload", {}) if isinstance(command, dict) else {}
        for key in ("arm_id", "cube_id", "batch_id"):
            if isinstance(payload.get(key), (str, int)):
                result[key] = payload[key]
        if isinstance(values.get("cid"), str):
            result["cube_id"] = values["cid"]
        owner = values.get("self")
        if type(owner).__name__ == "ArmMotion":
            result["phase"] = owner.phase
            if owner.active:
                result["command_id"] = owner.active["command"]["id"]
                for key in ("arm_id", "cube_id", "batch_id"):
                    result[key] = owner.active["command"]["payload"][key]
        return result

    def _trace(self, frame, event, argument):
        if not self.enabled:
            return None
        target = self.targets.get(frame.f_code)
        if target is None:
            return None
        if event == "line" and (target[1] is None or frame.f_lineno in target[1]):
            try:
                context = self._context(frame)
                now = monotonic()
                with self.lock:
                    self.sequence += 1
                    record = {
                        "sequence": self.sequence,
                        "time_utc": datetime.now(timezone.utc).isoformat(),
                        "elapsed_s": round(now - self.started, 6),
                        "file": target[0],
                        "function": getattr(frame.f_code, "co_qualname", frame.f_code.co_name),
                        "line": frame.f_lineno,
                        "thread": current_thread().name,
                        "context": context,
                        "source_sha256": self.sources[target[0]]["sha256"],
                    }
                    self.latest = {**record, "seen_at": now}
                    key = (record["file"], record["function"], record["line"],
                           record["thread"], tuple(sorted(context.items())))
                    if key != self._last_key:
                        self.workflow.add(record)
                        self.recent.append(record)
                        self._last_key = key
                        if self.journal:
                            try:
                                self.queue.put_nowait((self.journal, record))
                            except Full:
                                self.dropped_events += 1
            except Exception as error:
                self.trace_error = str(error)
        return self._trace

    def workflow_snapshot(self, after=0, session_id=None):
        with self.lock:
            return {**self.workflow.snapshot(after, session_id), "enabled": self.enabled,
                    "trace_error": self.trace_error, "writer_error": self.writer_error}

    def snapshot(self):
        with self.lock:
            latest = dict(self.latest) if self.latest else None
            if latest:
                latest["age_ms"] = round((monotonic() - latest.pop("seen_at")) * 1000)
                source = self.sources[latest["file"]]["lines"]
                latest["source_start"] = 1
                latest["source_lines"] = source
            return {"enabled": self.enabled, "mode": "ACTUAL_PYTHON_LINE_EVENTS",
                    "latest": latest, "recent": list(self.recent),
                    "watched_code_objects": len(self.targets),
                    "queued_events": self.queue.qsize() + self.pending_writes,
                    "dropped_events": self.dropped_events,
                    "writer_error": self.writer_error, "trace_error": self.trace_error}

    def _write_events(self):
        pending = deque()
        while not self.stop_event.is_set() or not self.queue.empty() or pending:
            if not pending:
                try:
                    pending.append(self.queue.get(timeout=.1))
                except Empty:
                    continue
            while len(pending) < 300:
                try:
                    pending.append(self.queue.get_nowait())
                except Empty:
                    break
            path = pending[0][0]
            batch = []
            for item_path, record in pending:
                if item_path != path:
                    break
                batch.append(record)
            self.pending_writes = len(pending)
            try:
                text = "".join(json.dumps(row, ensure_ascii=False) + "\n" for row in batch)
                with path.open("a", encoding="utf-8") as handle:
                    handle.write(text)
            except OSError as error:
                self.writer_error = str(error)
                if self.stop_event.wait(.2):
                    return
            else:
                for _ in batch:
                    pending.popleft()
                self.pending_writes = len(pending)
                self.writer_error = None


def create_factory_trace(source_root):
    """登錄指令、相機、輸送、抓放及入箱的實際函式與執行行。"""
    from conveyor_runtime import ConveyorSession
    from conveyor_planner import ConveyorPlanner
    from arm_motion import ArmMotion
    from factory_library.command_processing import command_parsing_and_validation as plans
    from factory_library.devices.color_and_cube_recognition import record_camera_observation
    from factory_library.arm_operations import sorting_and_transfer as sorting
    from factory_library.agv_transport.bin_loading_and_dispatch import record_bin_placement

    trace = ExecutionTrace(source_root)
    for function in (ConveyorSession.submit, ConveyorPlanner.__call__,
                     plans.parse_plan_json, plans.validate_plan, plans.execute_plan, plans._commit_plan,
                     record_camera_observation, sorting.sort_conveyor, sorting.request_next_pick,
                     sorting.confirm_grasp, sorting.confirm_place, record_bin_placement):
        trace.watch(function)
    trace.watch(ConveyorSession._observe, ("image = self.camera.get_rgba()", "factory.record_camera_observation("))
    trace.watch(ConveyorSession._advance_belt, ("shape.set_position(",))
    trace.watch(ConveyorSession.step, ('self.belt_state = "COMPLETED"', 'self.status = "Batch completed:'))
    trace.watch(ArmMotion.start, ("robot.solve(", "self.active ="))
    trace.watch(ArmMotion._begin_phase, ("self.session.status =",))
    trace.watch(ArmMotion.step, ("robot.apply(", "cube.set_position(", "f.confirm_grasp(", "f.confirm_place("))
    return trace


def open_code_window(port):
    """使用既有瀏覽器開啟獨立的本機唯讀程式碼視窗。"""
    candidates = [
        Path(os.environ.get("PROGRAMFILES", "C:/Program Files")) / "Google/Chrome/Application/chrome.exe",
        Path(os.environ.get("PROGRAMFILES(X86)", "C:/Program Files (x86)")) / "Microsoft/Edge/Application/msedge.exe",
    ]
    browser = next((path for path in candidates if path.is_file()), None)
    if browser is None:
        raise FileNotFoundError("Microsoft Edge or Google Chrome is required for the code window.")
    url = "http://127.0.0.1:" + str(int(port)) + "/code"
    subprocess.Popen([str(browser), "--app=" + url, "--new-window", "--window-size=960,932",
                      "--window-position=1000,80", "--no-first-run", "--no-default-browser-check"])
    return url
