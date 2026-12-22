"""將真實程式行整理為可持續追加的流程步驟，供即時視窗與影片共用。"""
from collections import deque
from copy import deepcopy
from hashlib import sha256
from threading import RLock
from uuid import uuid4
import ast


def describe_workflow_step(hit, line):
    """合併控制迴圈的重複行，保留實際指令、抓放及入箱的到達順序。"""
    function, context = hit["function"], hit.get("context", {})
    phases = {0: "接近並下降到方塊", 2: "閉合夾爪", 3: "抬起方塊",
              4: "移到目的料箱", 5: "下降到放置位置", 6: "鬆開夾爪",
              7: "收回手臂並返回待命"}
    if function == "ConveyorSession._observe" and "image = self.camera.get_rgba()" in line:
        return ("camera_ready",), "讀取實際三維相機畫面"
    if function == "ConveyorSession.submit" and "self.queue.put(" in line:
        return ("instruction", context.get("request_id", "")), "接收中文指令，排入工作佇列"
    if function == "ConveyorPlanner.__call__" and "with build_opener(" in line:
        return ("llm", context.get("plan_id", "")), "送交 Ollama，等待結構化計畫"
    if function == "execute_plan" and "return _commit_plan(" in line:
        return ("plan", context.get("plan_id", "")), "呼叫計畫驗證與執行"
    if function == "ConveyorSession._advance_belt" and "shape.set_position(" in line:
        return ("belt",), "啟動輸送帶，依回報更新位置"
    if function == "ConveyorSession._observe" and "record_camera_observation(" in line:
        return ("classification",), "以相機影像判色，建立分揀工作"
    if function == "ArmMotion.step":
        cube, phase = context.get("cube_id"), context.get("phase")
        action = (cube, context.get("command_id", ""))
        if cube and phase in phases and phase != 3 and "robot.apply(" in line:
            return ("phase", *action, phase), phases[phase]
        if cube and phase == 3 and "cube.set_position(robot.tip()" in line:
            return ("phase", *action, phase), phases[phase]
        if cube and "f.confirm_grasp(" in line:
            return ("grasp", *action), "回報夾取結果，確認方塊已在手上"
        if cube and "f.confirm_place(" in line:
            return ("place", *action), "回報實際放置，更新入箱數量"
    if function == "ConveyorSession.step" and 'self.status = "Batch completed:' in line:
        return ("complete",), "整批入箱完成，手臂已歸位"
    return None


class WorkflowStepHistory:
    """只保存已觀察到的關鍵步驟，查詢與畫面更新不推動設備動作。"""

    def __init__(self, max_steps=4096):
        self.lock = RLock()
        self.sources = {}
        self.steps = deque(maxlen=max_steps)
        self.reset()

    def reset(self, session_name=""):
        with self.lock:
            self.session_id = (session_name + "_" if session_name else "") + uuid4().hex
            self.steps.clear()
            self.seen = set()
            self.ordinal = 0

    def register_source(self, filename, raw):
        digest = sha256(raw).hexdigest()
        with self.lock:
            if filename in self.sources and self.sources[filename]["sha256"] == digest:
                return
            text = raw.decode("utf-8-sig")
            self.sources[filename] = {
                "sha256": digest, "lines": text.splitlines(),
                "statements": [node for node in ast.walk(ast.parse(text)) if isinstance(node, ast.stmt)],
                "excerpts": {},
            }

    @staticmethod
    def _excerpt(source, line_number):
        if line_number not in source["excerpts"]:
            candidates = [node for node in source["statements"]
                          if node.lineno <= line_number <= node.end_lineno]
            node = min(candidates, key=lambda item: item.end_lineno - item.lineno)
            end = node.body[0].lineno - 1 if isinstance(node, (ast.With, ast.AsyncWith)) else node.end_lineno
            rows = source["lines"][node.lineno - 1:end]
            indent = min(len(row) - len(row.lstrip()) for row in rows if row.strip())
            source["excerpts"][line_number] = "\n".join(row[indent:] for row in rows)
        return source["excerpts"][line_number]

    def add(self, hit):
        """收到實際 line 事件才追加步驟，相同工作重複進入控制迴圈不重複追加。"""
        with self.lock:
            source = self.sources[hit["file"]]
            if source["sha256"] != hit["source_sha256"]:
                raise ValueError("The recorded source has changed: " + hit["file"])
            selected = describe_workflow_step(hit, source["lines"][hit["line"] - 1].strip())
            if selected is None:
                return None
            key, label = selected
            if key in self.seen:
                return None
            self.ordinal += 1
            step = {"ordinal": self.ordinal, "key": list(key), "label": label,
                    "file": hit["file"], "line": hit["line"],
                    "code": self._excerpt(source, hit["line"]),
                    "context": dict(hit.get("context", {})), "sequence": hit["sequence"],
                    "source_sha256": hit["source_sha256"],
                    "time_utc": hit["time_utc"], "elapsed_s": hit["elapsed_s"]}
            self.steps.append(step)
            self.seen.add(key)
            return deepcopy(step)

    def snapshot(self, after=0, session_id=None):
        if type(after) is not int or after < 0:
            raise ValueError("after must be a non-negative integer")
        with self.lock:
            reset = bool(session_id and session_id != self.session_id) or after > self.ordinal
            if reset:
                after = 0
            first = self.steps[0]["ordinal"] if self.steps else 0
            return {"session_id": self.session_id, "mode": "SEQUENTIAL_SOURCE_CHECKPOINTS",
                    "reset": reset, "first_ordinal": first, "last_ordinal": self.ordinal,
                    "history_truncated": first > 1, "gap": bool(first and after < first - 1),
                    "steps": deepcopy([step for step in self.steps if step["ordinal"] > after])}
