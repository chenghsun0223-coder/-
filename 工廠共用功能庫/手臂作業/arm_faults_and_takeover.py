"""通報或排程手臂故障、保留未完成批次，並在確認條件後轉派或處理手上方塊。"""
from ..state_tracking.progress_and_event_log import (
    atomic, require, identifier, positive, vector, new_command, command_report, once_report, refresh_task,
)
from ..devices.equipment_and_regions import require_arm_ready, location
from .workstation_load_and_support import reassign_unpicked


@atomic
def report_arm_fault(state, arm_id, fault_code):
    arm = state.get("arms", arm_id)
    identifier(fault_code, "fault_code")
    arm.update(status="FAULTED", fault_code=fault_code)
    active_id = state.data["active_arm_command_id"]
    stop = None
    if active_id:
        command = state.get("commands", active_id)
        if command["payload"]["arm_id"] == arm_id:
            command["status"] = "INTERRUPTED"
            cube = state.get("cubes", command["payload"]["cube_id"])
            cube["status"] = "NEEDS_ATTENTION"
            existing = [c for c in state.data["commands"].values() if c["kind"] == "STOP_ARM"
                        and c["payload"].get("interrupted_command_id") == active_id and c["status"] == "REQUESTED"]
            stop = existing[0] if existing else new_command(state, "STOP_ARM", [arm_id, cube["id"]],
                                                          arm_id=arm_id, interrupted_command_id=active_id)
    affected = set()
    for cube in state.data["cubes"].values():
        if cube["owner_arm_id"] == arm_id and cube["status"] != "PLACED":
            affected.add(cube["task_id"])
    for task_id in affected:
        refresh_task(state, task_id)
    state.emit("ARM_FAULT", [arm_id, *affected], fault_code=fault_code,
               requires_replanning=True, held_cube_id=arm["held_cube_id"])
    return {"arm_id": arm_id, "status": "FAULTED", "affected_task_ids": sorted(affected),
            "held_cube_id": arm["held_cube_id"], "stop_command": stop}


@atomic
def set_arm_status(state, arm_id, status):
    require(status in {"READY", "STANDBY", "FAULTED", "MAINTENANCE"}, "INVALID_STATUS", "未知手臂狀態。")
    arm = state.get("arms", arm_id)
    if status in {"FAULTED", "MAINTENANCE"}:
        report_arm_fault(state, arm_id, arm.get("fault_code") or "STATUS_CHANGE")
        arm["status"] = status
    else:
        require(arm["held_cube_id"] is None and not any(c["owner_arm_id"] == arm_id and c["status"] == "NEEDS_ATTENTION"
                                                     for c in state.data["cubes"].values()),
                "UNRESOLVED_CUBE", "手上或動作中的方塊尚未處理，不能恢復派工。")
        arm.update(status=status, fault_code=None)
    for task_id in {c["task_id"] for c in state.data["cubes"].values() if c["owner_arm_id"] == arm_id and c["task_id"]}:
        refresh_task(state, task_id)
    state.emit("ARM_STATUS_SET", [arm_id], status=status)
    return {"arm_id": arm_id, "status": status}


@atomic
def schedule_arm_fault(state, arm_id, fault_code="SCHEDULED_FAULT", after_placements=1):
    """沿用舊版的放置完成後觸發故障；只計算該手臂收到的實際放置回報。"""
    arm = require_arm_ready(state, arm_id)
    identifier(fault_code, "fault_code")
    positive(after_placements, "after_placements", integer=True)
    require(arm["fault_after_placement"] is None, "FAULT_ALREADY_SCHEDULED", "此手臂已有排定故障。")
    arm["fault_after_placement"] = {"fault_code": fault_code, "remaining_placements": after_placements}
    state.emit("ARM_FAULT_SCHEDULED", [arm_id], after_placements=after_placements, fault_code=fault_code)
    return arm["fault_after_placement"]


@atomic
def takeover_work(state, task_id, failed_arm_id, arm_id, count="ALL"):
    failed = state.get("arms", failed_arm_id)
    require(failed["status"] in {"FAULTED", "MAINTENANCE"}, "ARM_NOT_FAULTED", "原手臂尚未故障或停用。")
    return reassign_unpicked(state, task_id, failed_arm_id, arm_id, count, "WORK_TAKEN_OVER")


@atomic
def confirm_arm_stopped(state, report_id, command_id, arm_id, holding, position_m):
    """回報已停止及實際是否持物；未確認放回之前，方塊仍不可交給另一支手臂。"""
    require(type(holding) is bool, "INVALID_REPORT", "holding 必須是布林值。")
    position = vector(position_m)
    payload = {"arm_id": arm_id, "holding": holding, "position_m": position}

    def apply(stop):
        require(stop["kind"] == "STOP_ARM" and stop["payload"]["arm_id"] == arm_id,
                "REPORT_MISMATCH", "停止回報與要求不符。")
        command = state.get("commands", stop["payload"]["interrupted_command_id"])
        cube = state.get("cubes", command["payload"]["cube_id"])
        arm = state.get("arms", arm_id)
        require(command["status"] != "COMPLETED", "ACTION_ALREADY_COMPLETED", "原動作已放置完成。")
        if holding:
            if "GRASP_CONFIRMED" not in command["receipts"]:
                from .sorting_and_transfer import confirm_grasp
                confirm_grasp(state, state.new_id("REPORT"), command["id"], arm_id, cube["id"], position)
            cube.update(held=True, location_id=arm_id, position_m=position, slot=None)
            arm["held_cube_id"] = cube["id"]
        else:
            # 放回的位置尚未確認，故不把原來持有的方塊自動改回來源區。
            require(not cube["held"], "RELEASE_POSITION_REQUIRED", "原先已確認持物，須先回報實際釋放位置。")
            cube["position_m"] = position
        cube["status"] = "NEEDS_ATTENTION"
        command["status"] = "STOPPED"
        stop["status"] = "COMPLETED"
        if state.data["active_arm_command_id"] == command["id"]:
            state.data["active_arm_command_id"] = None
        refresh_task(state, cube["task_id"])
        return {"arm_id": arm_id, "cube_id": cube["id"], "status": "NEEDS_ATTENTION", "holding": holding}

    return command_report(state, command_id, report_id, "ARM_STOPPED", payload, apply)


@atomic
def report_cube_recovered(state, report_id, arm_id, cube_id, location_id, position_m, slot):
    """由可信任介接確認問題方塊已實際釋放到可用區域；不把恢復動作算成原工作完成。"""
    position = vector(position_m)
    payload = {"type": "CUBE_RECOVERED", "arm_id": arm_id, "cube_id": cube_id,
               "location_id": location_id, "position_m": position, "slot": slot}

    def apply():
        cube, arm = state.get("cubes", cube_id), state.get("arms", arm_id)
        require(cube["owner_arm_id"] == arm_id and cube["status"] == "NEEDS_ATTENTION",
                "INVALID_TRANSITION", "方塊不是此手臂的待處理物件。")
        original = state.get("commands", cube["command_id"])
        require(original["status"] in {"STOPPED", "INTERRUPTED"}, "STOP_REQUIRED", "原動作尚未中斷。")
        area = location(state, location_id)
        require(type(slot) is int and 0 <= slot < area["capacity"], "INVALID_SLOT", "恢復位置格號不合法。")
        require(location_id != cube["original_destination_id"], "USE_PLACE_REPORT", "若完成原目的地放置，請使用原動作的放置完成回報。")
        require(not any(c["id"] != cube_id and c["location_id"] == location_id and c["slot"] == slot
                        for c in state.data["cubes"].values()), "SLOT_OCCUPIED", "恢復位置已被占用。")
        cube.update(held=False, location_id=location_id, position_m=position, slot=slot,
                    status="ASSIGNED", command_id=None, detected_color_id=None, observation=None)
        arm["held_cube_id"] = None
        original["status"] = "CANCELLED"
        if state.data["active_arm_command_id"] == original["id"]:
            state.data["active_arm_command_id"] = None
        for stop in state.data["commands"].values():
            if stop["kind"] == "STOP_ARM" and stop["payload"].get("interrupted_command_id") == original["id"]:
                stop["status"] = "COMPLETED"
        refresh_task(state, cube["task_id"])
        state.emit("CUBE_RECOVERED", [arm_id, cube_id, location_id, cube["task_id"], cube["batch_id"]], position_m=position)
        return {"cube_id": cube_id, "status": "ASSIGNED", "destination_id": cube["original_destination_id"]}

    return once_report(state, report_id, payload, apply)
