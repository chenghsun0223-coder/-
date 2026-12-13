"""查詢工位及手臂負載，並以指定數量轉派尚未抓取的方塊以避免重複領取。"""
from copy import deepcopy

from ..state_tracking.progress_and_event_log import atomic, require, positive, refresh_task, FactoryError
from ..devices.equipment_and_regions import require_arm_ready, require_reach


def get_workstation_loads(state, zone_id=None):
    """pending_count 包含未開始的已分派方塊；unassigned_count 是其中尚無負責人的數量。"""
    with state._lock:
        result = {}
        for cube in state.data["cubes"].values():
            task = state.data["tasks"].get(cube["task_id"])
            station = task["source_zone_id"] if task else cube["location_id"]
            if zone_id is not None and station != zone_id:
                continue
            load = result.setdefault(station, {"zone_id": station, "pending_count": 0,
                                               "assigned_count": 0, "unassigned_count": 0,
                                               "in_progress_count": 0, "completed_count": 0,
                                               "attention_count": 0, "cube_ids": []})
            load["cube_ids"].append(cube["id"])
            if cube["status"] in {"AVAILABLE", "ASSIGNED"}:
                load["pending_count"] += 1
                load["assigned_count" if cube["owner_arm_id"] else "unassigned_count"] += 1
            elif cube["status"] in {"PICK_REQUESTED", "HELD"}:
                load["in_progress_count"] += 1
            elif cube["status"] == "PLACED":
                load["completed_count"] += 1
            else:
                load["attention_count"] += 1
        return deepcopy(result)


def get_arm_work(state, arm_id=None):
    with state._lock:
        if arm_id is not None:
            state.get("arms", arm_id)
        result = {}
        for aid, arm in state.data["arms"].items():
            if arm_id is not None and aid != arm_id:
                continue
            cubes = [c for c in state.data["cubes"].values() if c["owner_arm_id"] == aid]
            result[aid] = {"arm_id": aid, "status": arm["status"], "held_cube_id": arm["held_cube_id"],
                           "assigned_cube_ids": [c["id"] for c in cubes if c["status"] == "ASSIGNED"],
                           "active_cube_ids": [c["id"] for c in cubes if c["status"] in {"PICK_REQUESTED", "HELD"}],
                           "attention_cube_ids": [c["id"] for c in cubes if c["status"] == "NEEDS_ATTENTION"],
                           "task_ids": sorted({c["task_id"] for c in cubes if c["task_id"] and c["status"] != "PLACED"})}
        return deepcopy(result)


def find_support_arms(state, source_zone_id, target_zone_id, exclude_arm_id=None):
    with state._lock:
        available, rejected = [], {}
        for arm_id in state.data["arms"]:
            if arm_id == exclude_arm_id:
                continue
            try:
                require_arm_ready(state, arm_id)
                require_reach(state, arm_id, source_zone_id)
                require_reach(state, arm_id, target_zone_id)
                available.append(arm_id)
            except FactoryError as error:
                rejected[arm_id] = error.reason
        return {"available_arm_ids": available, "rejected": rejected}


def reassign_unpicked(state, task_id, from_arm_id, arm_id, count, event_type):
    task = state.get("tasks", task_id)
    state.get("arms", from_arm_id)
    require(from_arm_id != arm_id, "SAME_ARM", "接手或支援必須使用另一支手臂。")
    require_arm_ready(state, arm_id)
    eligible = sorted([c for c in state.data["cubes"].values() if c["task_id"] == task_id
                       and c["owner_arm_id"] == from_arm_id and c["status"] == "ASSIGNED"], key=lambda c: c["id"])
    quantity = len(eligible) if count == "ALL" else positive(count, "count", integer=True)
    require(0 < quantity <= len(eligible), "INSUFFICIENT_UNPICKED_WORK", "可接手數量不足；已要求抓取、已夾取及已完成的方塊不可領取。")
    selected = eligible[:quantity]
    for cube in selected:
        require_reach(state, arm_id, cube["location_id"], None if task["mode"] == "CONVEYOR" else cube["position_m"])
        require_reach(state, arm_id, cube["original_destination_id"])
    for cube in selected:
        cube["owner_arm_id"] = arm_id
    refresh_task(state, task_id)
    ids = [c["id"] for c in selected]
    state.emit(event_type, [task_id, from_arm_id, arm_id, *ids], count=quantity,
               from_arm_id=from_arm_id, arm_id=arm_id)
    return {"task_id": task_id, "arm_id": arm_id, "cube_ids": ids, "count": quantity,
            "remaining_original_count": len(eligible) - quantity}


@atomic
def support_work(state, task_id, from_arm_id, arm_id, count):
    positive(count, "count", integer=True)
    return reassign_unpicked(state, task_id, from_arm_id, arm_id, count, "SUPPORT_ASSIGNED")
