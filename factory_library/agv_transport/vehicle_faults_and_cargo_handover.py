"""處理 AGV 故障改派、停車確認、實際貨物交接及異地卸貨，並保留等待原因與原運單。"""
from ..state_tracking.progress_and_event_log import (
    atomic, require, identifier, vector, new_command, command_report,
)
from .waybills_and_vehicle_transport import (
    assign_vehicle, validate_vehicle, phase, set_phase, _manifest, place_cargo_at_station,
)


@atomic
def report_agv_fault(state, agv_id, fault_code):
    vehicle = state.get("agvs", agv_id)
    identifier(fault_code, "fault_code")
    vehicle.update(status="FAULTED", fault_code=fault_code)
    order_id = vehicle["order_id"] or vehicle["handover_order_id"]
    stop = None
    if order_id:
        order = state.get("waybills", order_id)
        command_id = vehicle["active_command_id"]
        if command_id:
            command = state.get("commands", command_id)
            command["status"] = "INTERRUPTED"
            if command["kind"] in {"LOAD_CARGO", "UNLOAD_CARGO", "RECOVERY_UNLOAD", "HANDOVER_CARGO"}:
                order["cargo_uncertain"] = True
            existing = [c for c in state.data["commands"].values() if c["kind"] == "STOP_AGV"
                        and c["payload"]["agv_id"] == agv_id and c["status"] == "REQUESTED"]
            stop = existing[0] if existing else new_command(state, "STOP_AGV", [agv_id, order_id],
                                                          agv_id=agv_id, waybill_id=order_id,
                                                          interrupted_command_id=command_id)
        order["waiting_reason"] = "CARGO_STATE_UNCONFIRMED" if order["cargo_uncertain"] else (
            "LOADED_AGV_FAULTED" if order["custody_agv_id"] else "ASSIGNED_AGV_FAULTED")
    elif vehicle["active_command_id"]:
        command = state.get("commands", vehicle["active_command_id"])
        command["status"] = "INTERRUPTED"
        stop = new_command(state, "STOP_AGV", [agv_id], agv_id=agv_id, waybill_id=None,
                           interrupted_command_id=command["id"])
    state.emit("AGV_FAULT", [agv_id, order_id], fault_code=fault_code, requires_replanning=True)
    return {"agv_id": agv_id, "status": "FAULTED", "waybill_id": order_id,
            "stop_command": stop, "waiting_reason": state.get("waybills", order_id)["waiting_reason"] if order_id else None}


@atomic
def reassign_vehicle(state, waybill_id, agv_id):
    """僅在貨物未上車且沒有未確認裝卸時，原封不動地改派同一運單。"""
    order = state.get("waybills", waybill_id)
    require(order["agv_id"] is not None, "NO_ASSIGNED_AGV", "運單尚無原車輛，請直接派車。")
    old = state.get("agvs", order["agv_id"])
    require(old["status"] in {"FAULTED", "MAINTENANCE"}, "AGV_NOT_FAULTED", "原車輛尚未故障或停用。")
    require(order["custody_agv_id"] is None and not order["cargo_uncertain"] and not order["delivered"],
            "HANDOVER_REQUIRED", "已載貨或裝卸狀態不明，須先取得實際交接或卸貨回報。")
    require(agv_id != old["id"], "SAME_AGV", "替代車不得與故障車相同。")
    if order["active_command_id"]:
        command = state.get("commands", order["active_command_id"])
        require(command["kind"] == "MOVE_AGV", "CARGO_STATE_UNCONFIRMED", "裝卸動作尚未確認。")
        command["status"] = "CANCELLED"
    previous = old["id"]
    old.update(order_id=None, active_command_id=None)
    order.update(agv_id=None, active_command_id=None)
    set_phase(order, "CREATED")
    assign_vehicle(state, waybill_id, agv_id)
    state.emit("VEHICLE_REASSIGNED", [waybill_id, previous, agv_id, order["bin_id"], *order["cube_ids"]])
    return order


@atomic
def confirm_agv_stopped(state, report_id, command_id, agv_id, station_id, cargo_loaded):
    """station_id=None 表示未確認位於任何站點；不把最後已知站點冒充目前交接位置。"""
    require(type(cargo_loaded) is bool, "INVALID_REPORT", "cargo_loaded 必須是布林值。")
    if station_id is not None:
        state.get("stations", station_id)
    payload = {"agv_id": agv_id, "station_id": station_id, "cargo_loaded": cargo_loaded}

    def apply(stop):
        require(stop["kind"] == "STOP_AGV" and stop["payload"]["agv_id"] == agv_id,
                "REPORT_MISMATCH", "停車回報與要求不符。")
        vehicle = state.get("agvs", agv_id)
        original = state.get("commands", stop["payload"]["interrupted_command_id"])
        if stop["payload"]["waybill_id"] is None:
            require(not cargo_loaded and vehicle["cargo_order_id"] is None,
                    "CARGO_CUSTODY_CONFLICT", "原空車動作不能回報持有未登錄貨物。")
            vehicle.update(location_id=station_id, station_confirmed=station_id is not None, active_command_id=None)
            if original["status"] != "COMPLETED":
                original["status"] = "CANCELLED"
            stop["status"] = "COMPLETED"
            return {"agv_id": agv_id, "station_id": station_id, "cargo_order_id": None}
        order = state.get("waybills", stop["payload"]["waybill_id"])
        require(original["kind"] != "HANDOVER_CARGO" or original["status"] in {"COMPLETED", "CANCELLED"},
                "HANDOVER_REPORT_REQUIRED", "交接中的貨物須先收到完整交接回報或取消確認。")
        owns = order["custody_agv_id"] == agv_id
        require(cargo_loaded or not owns, "UNLOAD_REPORT_REQUIRED", "原本已載貨，須有實際卸貨位置及完整清單回報才能清除歸屬。")
        if cargo_loaded and not owns:
            require(original["kind"] == "LOAD_CARGO" and order["agv_id"] == agv_id,
                    "CARGO_CUSTODY_CONFLICT", "無對應裝載要求卻回報持有貨物。")
            from .waybills_and_vehicle_transport import confirm_loading
            confirm_loading(state, state.new_id("REPORT"), original["id"], agv_id,
                            order["bin_id"], order["cube_ids"])
        vehicle.update(location_id=station_id, station_confirmed=station_id is not None, active_command_id=None)
        if original["status"] not in {"COMPLETED", "CANCELLED"}:
            original["status"] = "CANCELLED"
        if order["agv_id"] == agv_id:
            order.update(active_command_id=None, cargo_uncertain=False)
            if order["custody_agv_id"]:
                set_phase(order, "AT_DESTINATION" if station_id == order["destination_station_id"] else "LOADED")
            elif order["delivered"]:
                set_phase(order, "DELIVERED")
            else:
                set_phase(order, "AT_PICKUP" if station_id == order["pickup_station_id"] else "ASSIGNED")
            order["waiting_reason"] = "LOADED_AGV_FAULTED" if cargo_loaded else "ASSIGNED_AGV_FAULTED"
        stop["status"] = "COMPLETED"
        return {"agv_id": agv_id, "station_id": station_id, "cargo_order_id": vehicle["cargo_order_id"]}

    return command_report(state, command_id, report_id, "AGV_STOPPED", payload, apply)


@atomic
def request_cargo_handover(state, waybill_id, agv_id, station_id):
    order = state.get("waybills", waybill_id)
    require(order["custody_agv_id"] is not None and not order["cargo_uncertain"] and not order["delivered"],
            "CARGO_STATE_UNCONFIRMED", "須先確認原車持有本批貨物。")
    old = state.get("agvs", order["custody_agv_id"])
    require(old["status"] == "FAULTED" and old["active_command_id"] is None
            and order["active_command_id"] is None, "STOP_CONFIRMATION_REQUIRED", "須先確認故障車停止及原動作結果。")
    replacement = validate_vehicle(state, order, agv_id, station_id)
    require(old.get("station_confirmed", True) and replacement.get("station_confirmed", True)
            and old["location_id"] == replacement["location_id"] == station_id,
            "HANDOVER_NOT_COLOCATED", "故障車與替代車尚未實際到達同一交接站。")
    command = new_command(state, "HANDOVER_CARGO", [waybill_id, old["id"], agv_id, order["bin_id"], *order["cube_ids"]],
                          waybill_id=waybill_id, agv_id=old["id"], replacement_agv_id=agv_id,
                          station_id=station_id, bin_id=order["bin_id"], cube_ids=order["cube_ids"])
    old["active_command_id"] = replacement["active_command_id"] = order["active_command_id"] = command["id"]
    replacement.update(status="RESERVED", handover_order_id=waybill_id)
    order["handover_agv_id"] = agv_id
    set_phase(order, "HANDOVER_PENDING")
    return command


@atomic
def confirm_cargo_handover(state, report_id, command_id, from_agv_id, agv_id, bin_id, cube_ids, station_id):
    payload = {"from_agv_id": from_agv_id, "agv_id": agv_id, "bin_id": bin_id,
               "cube_ids": sorted(cube_ids), "station_id": station_id}

    def apply(command):
        p = command["payload"]
        require(command["kind"] == "HANDOVER_CARGO" and p["agv_id"] == from_agv_id
                and p["replacement_agv_id"] == agv_id and p["station_id"] == station_id,
                "REPORT_MISMATCH", "交接回報與原要求不符。")
        order = state.get("waybills", p["waybill_id"])
        _manifest(order, bin_id, cube_ids)
        require(order["custody_agv_id"] == from_agv_id and order["handover_agv_id"] == agv_id
                and order["active_command_id"] == command_id, "STALE_HANDOVER_REPORT", "貨物歸屬或交接要求已改變。")
        old, replacement = state.get("agvs", from_agv_id), state.get("agvs", agv_id)
        require(old["location_id"] == replacement["location_id"] == station_id,
                "HANDOVER_NOT_COLOCATED", "交接位置不一致。")
        old.update(cargo_order_id=None, order_id=None, active_command_id=None)
        replacement.update(cargo_order_id=order["id"], order_id=order["id"], active_command_id=None,
                           handover_order_id=None)
        if replacement["status"] != "FAULTED":
            replacement["status"] = "LOADED"
        order.update(agv_id=agv_id, custody_agv_id=agv_id, handover_agv_id=None,
                     active_command_id=None, cargo_uncertain=False)
        if agv_id not in order["history_agv_ids"]:
            order["history_agv_ids"].append(agv_id)
        set_phase(order, "LOADED")
        if replacement["status"] == "FAULTED":
            order["waiting_reason"] = "LOADED_AGV_FAULTED"
        state.get("bins", bin_id).update(location_id=agv_id, position_m=None)
        for cid in cube_ids:
            state.get("cubes", cid).update(location_id=agv_id, position_m=None)
        command["status"] = "COMPLETED"
        state.emit("CARGO_HANDED_OVER", [order["id"], from_agv_id, agv_id, bin_id, *cube_ids])
        return {"waybill_id": order["id"], "custody_agv_id": agv_id, "status": "LOADED"}

    return command_report(state, command_id, report_id, "HANDOVER_CONFIRMED", payload, apply)


@atomic
def confirm_handover_cancelled(state, report_id, command_id, custody_agv_id, bin_id, cube_ids):
    """實際確認交接未發生且貨物仍在原車，才釋放替代車預約並保留原運單等待。"""
    payload = {"custody_agv_id": custody_agv_id, "bin_id": bin_id, "cube_ids": sorted(cube_ids)}

    def apply(command):
        p = command["payload"]
        require(command["kind"] == "HANDOVER_CARGO" and p["agv_id"] == custody_agv_id,
                "REPORT_MISMATCH", "交接取消回報不是原持貨車。")
        order = state.get("waybills", p["waybill_id"])
        _manifest(order, bin_id, cube_ids)
        require(order["custody_agv_id"] == custody_agv_id and order["active_command_id"] == command_id,
                "STALE_HANDOVER_REPORT", "交接或貨物歸屬已改變。")
        old, replacement = state.get("agvs", custody_agv_id), state.get("agvs", p["replacement_agv_id"])
        old["active_command_id"] = replacement["active_command_id"] = order["active_command_id"] = None
        replacement["handover_order_id"] = None
        if replacement["status"] != "FAULTED":
            replacement["status"] = "READY"
        order.update(handover_agv_id=None, cargo_uncertain=False)
        set_phase(order, "LOADED")
        order["waiting_reason"] = "HANDOVER_UNAVAILABLE"
        command["status"] = "CANCELLED"
        for stop in state.data["commands"].values():
            if stop["kind"] == "STOP_AGV" and stop["payload"].get("interrupted_command_id") == command_id:
                stop["status"] = "COMPLETED"
        state.emit("HANDOVER_CANCELLED", [order["id"], custody_agv_id, replacement["id"], bin_id, *cube_ids])
        return {"waybill_id": order["id"], "custody_agv_id": custody_agv_id, "waiting_reason": "HANDOVER_UNAVAILABLE"}

    return command_report(state, command_id, report_id, "HANDOVER_CANCELLED", payload, apply)


@atomic
def request_recovery_unload(state, waybill_id, station_id):
    order = state.get("waybills", waybill_id)
    require(order["custody_agv_id"] is not None and not order["cargo_uncertain"], "CARGO_STATE_UNCONFIRMED", "貨物歸屬尚未確認。")
    vehicle = state.get("agvs", order["custody_agv_id"])
    require(vehicle["status"] == "FAULTED" and vehicle["active_command_id"] is None
            and order["active_command_id"] is None and vehicle.get("station_confirmed", True)
            and vehicle["location_id"] == station_id,
            "RECOVERY_NOT_READY", "故障車尚未確認停止在指定卸貨站。")
    state.get("stations", station_id)
    command = new_command(state, "RECOVERY_UNLOAD", [waybill_id, vehicle["id"], order["bin_id"], *order["cube_ids"]],
                          waybill_id=waybill_id, agv_id=vehicle["id"], station_id=station_id,
                          bin_id=order["bin_id"], cube_ids=order["cube_ids"])
    order["active_command_id"] = vehicle["active_command_id"] = command["id"]
    set_phase(order, "RECOVERY_UNLOADING")
    return command


@atomic
def confirm_recovery_unload(state, report_id, command_id, agv_id, bin_id, cube_ids, station_id, position_m):
    position = vector(position_m)
    payload = {"agv_id": agv_id, "bin_id": bin_id, "cube_ids": sorted(cube_ids),
               "station_id": station_id, "position_m": position}

    def apply(command):
        p = command["payload"]
        require(command["kind"] == "RECOVERY_UNLOAD" and p["agv_id"] == agv_id and p["station_id"] == station_id,
                "REPORT_MISMATCH", "故障卸貨回報與要求不符。")
        order, vehicle = state.get("waybills", p["waybill_id"]), state.get("agvs", agv_id)
        _manifest(order, bin_id, cube_ids)
        require(order["custody_agv_id"] == agv_id and order["active_command_id"] == command_id
                and vehicle["location_id"] == station_id, "CARGO_CUSTODY_CONFLICT", "貨物歸屬或位置不符。")
        place_cargo_at_station(state, order, station_id, position)
        order["active_command_id"] = vehicle["active_command_id"] = None
        if station_id == order["destination_station_id"]:
            order["delivered"] = True
            set_phase(order, "DELIVERED")
        else:
            # 原起點及目的地保留，僅調整下一次實際取貨站。
            order.update(pickup_station_id=station_id, agv_id=None)
            vehicle["order_id"] = None
            set_phase(order, "CREATED")
            order["waiting_reason"] = "WAITING_FOR_REPLACEMENT_AGV"
        command["status"] = "COMPLETED"
        state.emit("RECOVERY_CARGO_UNLOADED", [order["id"], agv_id, bin_id, station_id, *cube_ids])
        return {"waybill_id": order["id"], "status": order["status"], "custody_agv_id": None,
                "pickup_station_id": order["pickup_station_id"]}

    return command_report(state, command_id, report_id, "RECOVERY_UNLOAD_CONFIRMED", payload, apply)


@atomic
def restore_agv(state, agv_id):
    """記錄上層明確要求恢復可用；不代替實體維修或貨物交接回報。"""
    vehicle = state.get("agvs", agv_id)
    require(vehicle["active_command_id"] is None and not any(c["kind"] == "STOP_AGV"
            and c["payload"]["agv_id"] == agv_id and c["status"] == "REQUESTED"
            for c in state.data["commands"].values()), "VEHICLE_ACTION_PENDING", "尚未完成停車或其他動作確認。")
    if vehicle["order_id"]:
        order = state.get("waybills", vehicle["order_id"])
        require(not order["cargo_uncertain"], "CARGO_STATE_UNCONFIRMED", "貨物狀態未確認。")
        order["waiting_reason"] = None
    vehicle.update(status="LOADED" if vehicle["cargo_order_id"] else ("RESERVED" if vehicle["order_id"] else "READY"), fault_code=None)
    state.emit("AGV_RESTORED", [agv_id, vehicle["order_id"]])
    return vehicle
