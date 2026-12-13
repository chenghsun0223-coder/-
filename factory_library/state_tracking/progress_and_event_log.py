"""保存全工廠共用狀態、原子更新、動作要求、去重回報與可依設備追查的事件歷程。"""
from copy import deepcopy
from functools import wraps
from hashlib import sha256
from threading import RLock
from datetime import datetime, timezone
import json
import math
import re


class FactoryError(ValueError):
    """可供上層程式判斷的拒絕代碼與繁體中文原因。"""

    def __init__(self, code, reason):
        self.code, self.reason = code, reason
        super().__init__(f"{code}: {reason}")


def require(condition, code, reason):
    if not condition:
        raise FactoryError(code, reason)


def identifier(value, label="id"):
    require(isinstance(value, str) and re.fullmatch(r"[A-Z][A-Z0-9_]{0,63}", value),
            "INVALID_ID", f"{label} 必須使用英文大寫字母、數字或底線，並以字母開頭。")
    return value


def positive(value, label, integer=False, allow_zero=False):
    valid = type(value) is int if integer else type(value) in (int, float)
    require(valid and math.isfinite(value) and (value >= 0 if allow_zero else value > 0),
            "INVALID_NUMBER", f"{label} 必須是{'非負' if allow_zero else '正'}{'整數' if integer else '有限數值'}。")
    return value


def vector(value, label="position_m"):
    require(isinstance(value, (list, tuple)) and len(value) == 3
            and all(type(x) in (int, float) and math.isfinite(x) for x in value),
            "INVALID_VECTOR", f"{label} 必須是三個有限數值。")
    return list(value)


def english_label(value):
    require(isinstance(value, str) and value.strip() and value.isascii()
            and all(c.isprintable() for c in value), "INVALID_LABEL", "display_name_en 必須是可列印的英文名稱。")
    return value


def fingerprint(value):
    return sha256(json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False,
                             separators=(",", ":")).encode("utf-8")).hexdigest()


class FactoryState:
    """同一個工廠的所有情境必須傳入同一實例；不會在磁碟建立任何檔案。"""

    def __init__(self):
        self._lock = RLock()
        self._depth = 0
        self.data = {name: {} for name in (
            "arms", "cameras", "bins", "zones", "colors", "cubes", "agvs", "stations",
            "batches", "tasks", "sorting_rules", "recipes", "waybills", "shipping_rules",
            "shipping_keys", "commands", "reports", "plans")}
        self.data.update(catalog={}, events=[], revision=0, planning_revision=0, sequence=0,
                         active_arm_command_id=None, batch_recipe=None)

    def snapshot(self):
        with self._lock:
            return deepcopy(self.data)

    def get(self, collection, entity_id):
        value = self.data[collection].get(entity_id)
        require(value is not None, "UNKNOWN_ID", f"{collection} 中找不到 {entity_id}。")
        return value

    def new_id(self, prefix):
        self.data["sequence"] += 1
        return f"{prefix}_{self.data['sequence']:08d}"

    def emit(self, event_type, entity_ids=(), **details):
        event = {"id": self.new_id("EVENT"), "type": event_type,
                 "time_utc": datetime.now(timezone.utc).isoformat(),
                 "entity_ids": list(dict.fromkeys(x for x in entity_ids if x)),
                 "details": deepcopy(details)}
        self.data["events"].append(event)
        return event


def atomic(function=None, *, affects_planning=True):
    """整次呼叫持鎖並可回滾；純位置回報保留完整版本，但不推進派工變更標記。"""
    if function is None:
        return lambda target: atomic(target, affects_planning=affects_planning)

    @wraps(function)
    def wrapped(state, *args, **kwargs):
        with state._lock:
            outer = state._depth == 0
            before = deepcopy(state.data) if outer else None
            state._depth += 1
            try:
                result = function(state, *args, **kwargs)
                if outer and state.data != before:
                    state.data["revision"] = before["revision"] + 1
                    # planning_revision 是最近一次非位置回報變更的完整 revision，
                    # 不是獨立計數器；舊快照沒有此欄位時採原版本作保守邊界。
                    state.data["planning_revision"] = (state.data["revision"] if affects_planning else
                                                       before.get("planning_revision", before["revision"]))
                return deepcopy(result)
            except Exception:
                if outer:
                    state.data = before
                raise
            finally:
                state._depth -= 1
    return wrapped


def new_command(state, kind, entity_ids, **payload):
    command_id = state.new_id("COMMAND")
    command = {"id": command_id, "kind": kind, "status": "REQUESTED",
               "payload": deepcopy(payload), "receipts": {}, "dispatch_status": "PENDING"}
    state.data["commands"][command_id] = command
    state.emit("ACTION_REQUESTED", [command_id, *entity_ids], kind=kind, **payload)
    return command


def once_report(state, report_id, payload, apply):
    identifier(report_id, "report_id")
    signature = fingerprint(payload)
    previous = state.data["reports"].get(report_id)
    if previous is not None:
        require(previous["fingerprint"] == signature, "REPORT_ID_CONFLICT", "同一回報 ID 帶有不同內容。")
        return previous["result"]
    result = apply()
    state.data["reports"][report_id] = {"fingerprint": signature, "result": deepcopy(result)}
    return result


def command_report(state, command_id, report_id, stage, payload, apply):
    """同一動作階段即使更換回報 ID，也不會重複計數或轉移貨物。"""
    command = state.get("commands", command_id)
    envelope = {"command_id": command_id, "stage": stage, **payload}

    def accept():
        signature = fingerprint(payload)
        previous = command["receipts"].get(stage)
        if previous:
            require(previous["fingerprint"] == signature, "REPORT_CONFLICT", "該動作階段已收到不同的完成內容。")
            return previous["result"]
        require(command["status"] != "CANCELLED", "CANCELLED_COMMAND", "此動作已取消，不能套用舊回報。")
        result = apply(command)
        command["receipts"][stage] = {"fingerprint": signature, "result": deepcopy(result)}
        entities = [command_id]
        for document in (command["payload"], payload):
            for key, value in document.items():
                if key.endswith("_id"):
                    entities.append(value)
                elif key.endswith("_ids") and isinstance(value, list):
                    entities.extend(value)
        state.emit(stage, entities, **payload)
        return result

    return once_report(state, report_id, envelope, accept)


def refresh_task(state, task_id):
    task = state.get("tasks", task_id)
    cubes = [state.get("cubes", x) for x in task["cube_ids"]]
    task["completed_cube_ids"] = [x["id"] for x in cubes if x["status"] == "PLACED"]
    task["completed_count"] = len(task["completed_cube_ids"])
    if task["completed_count"] == len(cubes):
        task["status"] = "COMPLETED"
    elif any(x["status"] == "NEEDS_ATTENTION" for x in cubes):
        task["status"] = "NEEDS_ATTENTION"
    elif any(x["owner_arm_id"] and state.get("arms", x["owner_arm_id"])["status"]
             not in {"READY", "STANDBY"} for x in cubes if x["status"] != "PLACED"):
        task["status"] = "PAUSED"
    else:
        task["status"] = "ACTIVE"
    return task


def query_entity(state, entity_id, kind=None):
    """以方塊、手臂、料箱、車輛、運單或其他實體 ID 查詢快照與歷程。"""
    with state._lock:
        kinds = [kind] if kind else ["cubes", "arms", "bins", "agvs", "waybills", "tasks",
                                    "batches", "zones", "stations", "cameras", "commands", "colors"]
        matches = {k: state.data[k][entity_id] for k in kinds if entity_id in state.data.get(k, {})}
        require(bool(matches), "UNKNOWN_ID", f"找不到 {entity_id}。")
        return deepcopy({"entities": matches, "history": [e for e in state.data["events"]
                                                           if entity_id in e["entity_ids"]]})


def get_events(state, after_event_id=None, event_type=None):
    with state._lock:
        events = state.data["events"]
        start = 0
        if after_event_id is not None:
            indices = [i for i, e in enumerate(events) if e["id"] == after_event_id]
            require(bool(indices), "UNKNOWN_CURSOR", "找不到事件游標。")
            start = indices[0] + 1
        return deepcopy([e for e in events[start:] if event_type is None or e["type"] == event_type])


def get_progress(state, batch_id=None):
    with state._lock:
        if batch_id is not None:
            state.get("batches", batch_id)
        cubes = [c for c in state.data["cubes"].values() if batch_id is None or c["batch_id"] == batch_id]
        return deepcopy({"revision": state.data["revision"], "batch_id": batch_id,
                         "total_count": len(cubes),
                         "completed_count": sum(c["status"] == "PLACED" for c in cubes),
                         "remaining_count": sum(c["status"] != "PLACED" for c in cubes),
                         "attention_cube_ids": [c["id"] for c in cubes if c["status"] == "NEEDS_ATTENTION"],
                         "cubes": cubes, "tasks": [t for t in state.data["tasks"].values()
                                                     if batch_id is None or t["batch_id"] == batch_id]})
