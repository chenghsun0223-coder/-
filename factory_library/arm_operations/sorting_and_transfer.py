"""建立靜態搬運與輸送帶分揀工作，並以抓取及放置完成回報推進同一批方塊。"""
from copy import deepcopy
import math

from ..state_tracking.progress_and_event_log import (
    atomic, require, identifier, positive, english_label, vector, new_command, command_report, refresh_task,
)
from ..devices.equipment_and_regions import (
    location, require_arm_ready, require_reach, require_camera, destination_slot,
)
from ..devices.color_and_cube_recognition import register_batch


def validate_routing(state):
    rules = list(state.data["sorting_rules"].values())
    destinations = [r["output_bin_id"] for r in rules]
    require(len(set(destinations)) == len(destinations), "BIN_COLOR_CONFLICT", "沿用舊版規則：不同顏色不可共用同一輸出料箱。")
    for recipe in state.data["recipes"].values():
        require(all(c in state.data["sorting_rules"] for c in recipe["counts"]), "MISSING_SORT_RULE", "配方顏色缺少分揀規則。")


@atomic
def upsert_sort_rule(state, arm_id, camera_id, color_id, output_bin_id):
    require_arm_ready(state, arm_id)
    state.get("colors", color_id)
    state.get("bins", output_bin_id)
    source = state.data["catalog"].get("scene", {}).get("sort_zone_id")
    require(source is not None, "MISSING_SORT_ZONE", "型錄未設定 scene.sort_zone_id。")
    require_camera(state, camera_id, source)
    require_reach(state, arm_id, source)
    require_reach(state, arm_id, output_bin_id)
    old = state.data["sorting_rules"].get(color_id)
    if old and old["arm_id"] != arm_id and state.get("arms", old["arm_id"])["status"] in {"FAULTED", "MAINTENANCE"}:
        affected = [t for t in state.data["tasks"].values() if t["mode"] == "CONVEYOR"
                    and t["color_id"] == color_id and t["status"] != "COMPLETED"]
        if affected:
            require(old["output_bin_id"] == output_bin_id and old["camera_id"] == camera_id,
                    "RECOVERY_DESTINATION_CHANGED", "原批次接手必須保留原料箱及相機。")
            from .workstation_load_and_support import reassign_unpicked
            for task in affected:
                eligible = [cid for cid in task["cube_ids"] if state.get("cubes", cid)["status"] == "ASSIGNED"
                            and state.get("cubes", cid)["owner_arm_id"] == old["arm_id"]]
                if eligible:
                    reassign_unpicked(state, task["id"], old["arm_id"], arm_id, len(eligible), "WORK_TAKEN_OVER")
    rule = {"color_id": color_id, "arm_id": arm_id, "camera_id": camera_id, "output_bin_id": output_bin_id}
    state.data["sorting_rules"][color_id] = rule
    if not getattr(state, "_staging_plan", False):
        validate_routing(state)
    state.emit("SORT_RULE_UPDATED", [arm_id, camera_id, color_id, output_bin_id], rule=rule)
    return rule


@atomic
def set_batch_recipe(state, id, counts, cube_size_m, display_name_en=None):
    identifier(id)
    english_label(display_name_en or id)
    require(isinstance(counts, dict) and counts, "INVALID_RECIPE", "配方須包含顏色與數量。")
    positive(cube_size_m, "cube_size_m")
    require(cube_size_m <= .2, "INVALID_CUBE_SIZE", "沿用舊版尺寸上限 0.2 m。")
    for color_id, count in counts.items():
        state.get("colors", color_id)
        positive(count, "count", integer=True)
        require(color_id in state.data["sorting_rules"], "MISSING_SORT_RULE", f"{color_id} 尚未有分揀規則。")
    maximum = state.data["catalog"].get("limits", {}).get("max_cubes_per_batch")
    require(maximum is None or sum(counts.values()) <= maximum, "BATCH_TOO_LARGE", "配方總量超過型錄上限。")
    recipe = {"id": id, "counts": deepcopy(counts), "cube_size_m": cube_size_m,
              "display_name_en": display_name_en or id}
    state.data["recipes"][id] = recipe
    state.data["batch_recipe"] = deepcopy(recipe)
    state.emit("BATCH_RECIPE_SET", [id], counts=counts)
    return recipe


def _reserve_task(state, cube_ids, arm_id, camera_id, source_id, destination_id,
                  batch_id, mode, color_id="ALL", task_id=None):
    require_arm_ready(state, arm_id)
    require_camera(state, camera_id, source_id)
    require(source_id != destination_id, "SAME_LOCATION", "來源與目的地必須不同。")
    area = location(state, destination_id)
    require_reach(state, arm_id, destination_id)
    require(bool(cube_ids), "NO_ELIGIBLE_CUBES", "沒有可領取的方塊。")
    maximum = state.data["catalog"].get("limits", {}).get("max_cubes_per_batch")
    require(maximum is None or len(cube_ids) <= maximum, "BATCH_TOO_LARGE", "要求超過型錄單批上限。")
    occupied = sum(c["location_id"] == destination_id for c in state.data["cubes"].values())
    reserved = sum(c["destination_id"] == destination_id and c["status"] in
                   {"ASSIGNED", "PICK_REQUESTED", "HELD", "NEEDS_ATTENTION"}
                   for c in state.data["cubes"].values())
    require(occupied + reserved + len(cube_ids) <= area["capacity"], "DESTINATION_FULL", "目的地容量已佔用或預約。")
    if destination_id in state.data["bins"]:
        existing = state.data["bins"][destination_id]["batch_id"]
        pending_batches = {c["batch_id"] for c in state.data["cubes"].values()
                           if c["destination_id"] == destination_id and c["status"] != "PLACED"}
        require((existing is None or existing == batch_id) and pending_batches <= {batch_id},
                "BIN_BATCH_CONFLICT", "同一料箱不可混入不同批貨。")
    task_id = task_id or state.new_id("TASK")
    identifier(task_id)
    require(task_id not in state.data["tasks"], "DUPLICATE_ID", "工作 ID 已存在。")
    for cube_id in cube_ids:
        cube = state.get("cubes", cube_id)
        require(cube["status"] == "AVAILABLE" and cube["owner_arm_id"] is None,
                "CUBE_ALREADY_CLAIMED", f"{cube_id} 已被領取、夾取或完成。")
        require(cube["location_id"] == source_id and cube["batch_id"] == batch_id,
                "CUBE_LOCATION_CONFLICT", "方塊來源或批次不一致。")
        require(cube["detected_color_id"] is not None and cube["observation"]["camera_id"] == camera_id,
                "COLOR_UNKNOWN", "須等待指定相機完成判色。")
        require_reach(state, arm_id, source_id, None if mode == "CONVEYOR" else cube["position_m"])
        cube.update(status="ASSIGNED", owner_arm_id=arm_id, task_id=task_id,
                    destination_id=destination_id, original_destination_id=destination_id)
    task = {"id": task_id, "mode": mode, "batch_id": batch_id, "cube_ids": list(cube_ids),
            "source_zone_id": source_id, "target_zone_id": destination_id, "camera_id": camera_id,
            "original_arm_id": arm_id, "color_id": color_id, "status": "ACTIVE",
            "completed_count": 0, "completed_cube_ids": []}
    state.data["tasks"][task_id] = task
    state.emit("WORK_ASSIGNED", [task_id, batch_id, arm_id, destination_id, *cube_ids], count=len(cube_ids))
    return task


@atomic
def move_cubes(state, source_zone_id, target_zone_id, color_id, count, arm_id, camera_id,
               batch_id=None, task_id=None):
    """以相機已判色的現有方塊建立靜態要求；ALL 與整數數量相容舊版 JSON。"""
    source_area = location(state, source_zone_id)
    require(source_area.get("kind") != "CONVEYOR", "WRONG_TRANSPORT_MODE", "輸送帶來源請使用 SORT_CONVEYOR。")
    if color_id != "ALL":
        state.get("colors", color_id)
    if count != "ALL":
        positive(count, "count", integer=True)
    source = [c for c in state.data["cubes"].values() if c["location_id"] == source_zone_id
              and c["status"] == "AVAILABLE" and (batch_id is None or c["batch_id"] == batch_id)]
    require(all(c["detected_color_id"] is not None for c in source), "COLOR_UNKNOWN", "來源區仍有相機未完成判色的方塊。")
    eligible = sorted([c for c in source if color_id == "ALL" or c["detected_color_id"] == color_id], key=lambda c: c["id"])
    quantity = len(eligible) if count == "ALL" else count
    require(0 < quantity <= len(eligible), "INSUFFICIENT_CUBES", "要求數量超過相機觀測到的可用方塊。")
    selected = eligible[:quantity]
    batches = {c["batch_id"] for c in selected}
    if batches == {None}:
        batch_id = batch_id or state.new_id("BATCH")
        register_batch(state, batch_id, [c["id"] for c in selected])
    else:
        require(len(batches) == 1 and None not in batches, "BATCH_CONFLICT", "一次搬運只能使用同一批次。")
        batch_id = selected[0]["batch_id"]
    return _reserve_task(state, [c["id"] for c in selected], arm_id, camera_id, source_zone_id,
                         target_zone_id, batch_id, "STATIC_PICK", color_id, task_id)


@atomic
def sort_conveyor(state, batch_id):
    """依目前相機觀測與分揀規則分派該批方塊；未知方塊保留等待，呼叫不會生成新方塊。"""
    batch = state.get("batches", batch_id)
    source = state.data["catalog"].get("scene", {}).get("sort_zone_id")
    require(source is not None, "MISSING_SORT_ZONE", "型錄未設定輸送帶取物區。")
    require(location(state, source).get("kind") == "CONVEYOR", "WRONG_TRANSPORT_MODE", "分揀來源須配置為 CONVEYOR 區域。")
    tasks, waiting = [], []
    groups = {}
    for cube_id in batch["cube_ids"]:
        cube = state.get("cubes", cube_id)
        if cube["status"] != "AVAILABLE":
            continue
        require(cube["location_id"] == source, "WRONG_SOURCE", "方塊不在輸送帶取物區。")
        color_id = cube["detected_color_id"]
        if color_id is None:
            waiting.append({"cube_id": cube_id, "reason": "COLOR_UNKNOWN"})
            continue
        rule = state.data["sorting_rules"].get(color_id)
        require(rule is not None, "MISSING_SORT_RULE", f"{color_id} 沒有分揀規則。")
        groups.setdefault(color_id, []).append(cube_id)
    for color_id, cube_ids in groups.items():
        rule = state.data["sorting_rules"][color_id]
        tasks.append(_reserve_task(state, cube_ids, rule["arm_id"], rule["camera_id"], source,
                                   rule["output_bin_id"], batch_id, "CONVEYOR", color_id))
    return {"tasks": tasks, "waiting": waiting}


@atomic
def request_next_pick(state, arm_id, task_id=None, cube_id=None):
    """一次只允許一支手臂執行抓放；發出要求不變更實際位置、入箱件數或完成數。"""
    require_arm_ready(state, arm_id)
    require(state.data["active_arm_command_id"] is None, "ARM_MOTION_BUSY", "另一筆抓放尚未完成或尚未確認停止。")
    if task_id:
        state.get("tasks", task_id)
    if cube_id:
        state.get("cubes", cube_id)
    eligible = sorted([c for c in state.data["cubes"].values() if c["owner_arm_id"] == arm_id
                       and c["status"] == "ASSIGNED" and (task_id is None or c["task_id"] == task_id)
                       and (cube_id is None or c["id"] == cube_id)], key=lambda c: c["id"])
    require(bool(eligible), "NO_ASSIGNED_WORK", "該手臂沒有可執行的已分派方塊。")
    cube = eligible[0]
    task = state.get("tasks", cube["task_id"])
    require_camera(state, task["camera_id"], cube["location_id"])
    require(cube["detected_color_id"] is not None, "COLOR_UNKNOWN", "色票變更或相機尚未就緒，須重新觀測。")
    require(task["color_id"] == "ALL" or cube["detected_color_id"] == task["color_id"],
            "COLOR_CHANGED", "重新判色結果與原搬運要求不同，請重新規劃。")
    require_reach(state, arm_id, cube["location_id"], cube["position_m"])
    slot, target = destination_slot(state, cube["destination_id"], cube["size_m"])
    require_reach(state, arm_id, cube["destination_id"], target)
    command = new_command(state, "ARM_TRANSFER", [arm_id, cube["id"], task["id"], cube["batch_id"]],
                          arm_id=arm_id, cube_id=cube["id"], task_id=task["id"], batch_id=cube["batch_id"],
                          source_id=cube["location_id"], source_position_m=cube["position_m"],
                          destination_id=cube["destination_id"], destination_slot=slot,
                          destination_position_m=target, size_m=cube["size_m"])
    cube.update(status="PICK_REQUESTED", command_id=command["id"])
    state.data["active_arm_command_id"] = command["id"]
    return command


@atomic
def confirm_grasp(state, report_id, command_id, arm_id, cube_id, position_m):
    position = vector(position_m)
    payload = {"arm_id": arm_id, "cube_id": cube_id, "position_m": position}

    def apply(command):
        p = command["payload"]
        require(command["kind"] == "ARM_TRANSFER" and p["arm_id"] == arm_id and p["cube_id"] == cube_id,
                "REPORT_MISMATCH", "抓取回報與動作要求不符。")
        cube, arm = state.get("cubes", cube_id), state.get("arms", arm_id)
        require(cube["command_id"] == command_id and cube["status"] in {"PICK_REQUESTED", "NEEDS_ATTENTION"},
                "INVALID_TRANSITION", "目前狀態不可確認抓取。")
        interrupted = arm["status"] not in {"READY", "STANDBY"} or command["status"] == "INTERRUPTED"
        cube.update(held=True, location_id=arm_id, position_m=position, slot=None,
                    status="NEEDS_ATTENTION" if interrupted else "HELD")
        arm["held_cube_id"] = cube_id
        command["status"] = "INTERRUPTED" if interrupted else "RUNNING"
        refresh_task(state, cube["task_id"])
        return {"cube_id": cube_id, "status": cube["status"], "location_id": arm_id}

    return command_report(state, command_id, report_id, "GRASP_CONFIRMED", payload, apply)


@atomic
def confirm_place(state, report_id, command_id, arm_id, cube_id, destination_id, position_m):
    position = vector(position_m)
    payload = {"arm_id": arm_id, "cube_id": cube_id, "destination_id": destination_id, "position_m": position}

    def apply(command):
        p = command["payload"]
        require(command["kind"] == "ARM_TRANSFER" and p["arm_id"] == arm_id
                and p["cube_id"] == cube_id and p["destination_id"] == destination_id,
                "REPORT_MISMATCH", "放置回報與原動作或原目的地不符。")
        cube, arm = state.get("cubes", cube_id), state.get("arms", arm_id)
        require("GRASP_CONFIRMED" in command["receipts"] and cube["held"] and cube["command_id"] == command_id,
                "INVALID_TRANSITION", "尚未確認抓取，不能視為已放置。")
        tolerance = state.data["catalog"].get("placement_tolerance_m", .03)
        positive(tolerance, "placement_tolerance_m")
        require(math.dist(position, p["destination_position_m"]) <= tolerance,
                "PLACEMENT_OUTSIDE_TARGET", "實際位置未落在要求的放置位置範圍內。")
        cube.update(status="PLACED", held=False, location_id=destination_id, position_m=position,
                    slot=p["destination_slot"], container_id=destination_id if destination_id in state.data["bins"] else None)
        arm["held_cube_id"] = None
        command["status"] = "COMPLETED"
        for stop in state.data["commands"].values():
            if stop["kind"] == "STOP_ARM" and stop["payload"].get("interrupted_command_id") == command_id:
                stop["status"] = "COMPLETED"
        if state.data["active_arm_command_id"] == command_id:
            state.data["active_arm_command_id"] = None
        shipping = None
        if destination_id in state.data["bins"]:
            from ..agv_transport.bin_loading_and_dispatch import record_bin_placement
            shipping = record_bin_placement(state, command_id, cube_id, destination_id)
        task = refresh_task(state, cube["task_id"])
        state.emit("CUBE_PLACED", [cube_id, arm_id, destination_id, cube["task_id"], cube["batch_id"]], position_m=position)
        scheduled = arm["fault_after_placement"]
        if scheduled:
            scheduled["remaining_placements"] -= 1
            if scheduled["remaining_placements"] == 0:
                from .arm_faults_and_takeover import report_arm_fault
                code = scheduled["fault_code"]
                arm["fault_after_placement"] = None
                report_arm_fault(state, arm_id, code)
        return {"cube_id": cube_id, "status": "PLACED", "task_id": task["id"],
                "completed_count": task["completed_count"], "shipping": shipping}

    return command_report(state, command_id, report_id, "PLACE_CONFIRMED", payload, apply)
