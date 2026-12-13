"""管理運單、車輛指派及取貨到返航的要求與實際完成回報，避免提前轉移貨物。"""
from copy import deepcopy

from ..state_tracking.progress_and_event_log import (
    atomic, require, vector, new_command, command_report, FactoryError,
)
from .bin_loading_and_dispatch import cargo_weight


def phase(order):
    return order.get("resume_status", order["status"]) if order["status"] == "WAITING" else order["status"]


def set_phase(order, status):
    order.update(status=status, waiting_reason=None)
    order.pop("resume_status", None)


def validate_vehicle(state, order, agv_id, pickup_station_id=None):
    vehicle = state.get("agvs", agv_id)
    require(vehicle["status"] in {"READY", "STANDBY"} and vehicle["order_id"] is None
            and vehicle["cargo_order_id"] is None and vehicle["handover_order_id"] is None
            and vehicle["active_command_id"] is None,
            "AGV_UNAVAILABLE", f"{agv_id} 不可用、已有工作或尚有未確認動作。")
    stations = {pickup_station_id or order["pickup_station_id"], order["destination_station_id"], vehicle["home_station_id"]}
    require(stations <= set(vehicle["reachable_station_ids"]), "AGV_UNREACHABLE", "車輛不可達取貨、目的或返回站。")
    if vehicle["max_count"] is not None:
        require(len(order["cube_ids"]) <= vehicle["max_count"], "AGV_CAPACITY_EXCEEDED", "方塊件數超過車輛容量。")
    if vehicle["max_weight_kg"] is not None:
        weight, missing = cargo_weight(state, order["cube_ids"])
        require(not missing, "MISSING_CUBE_WEIGHTS", "車輛有載重上限，但貨物重量資料不足。")
        tare = state.get("bins", order["bin_id"])["tare_weight_kg"]
        require(tare is not None, "MISSING_BIN_TARE_WEIGHT", "車輛有載重上限，但尚無空箱實測重量，不能假設為零。")
        require(weight + tare <= vehicle["max_weight_kg"], "AGV_CAPACITY_EXCEEDED", "貨物與料箱總重超過車輛載重上限。")
    return vehicle


def get_available_vehicles(state, waybill_id):
    with state._lock:
        order = state.get("waybills", waybill_id)
        available, rejected = [], {}
        for agv_id in state.data["agvs"]:
            try:
                validate_vehicle(state, order, agv_id)
                available.append(agv_id)
            except FactoryError as error:
                rejected[agv_id] = error.reason
        return {"available_agv_ids": available, "rejected": rejected}


@atomic
def request_vehicle_move(state, agv_id, station_id):
    """要求空車前往交接或待命站；不改派載貨運單，也不提前更新車輛位置。"""
    vehicle = state.get("agvs", agv_id)
    state.get("stations", station_id)
    require(vehicle["status"] in {"READY", "STANDBY"} and vehicle["order_id"] is None
            and vehicle["cargo_order_id"] is None and vehicle["active_command_id"] is None
            and vehicle["handover_order_id"] is None, "AGV_UNAVAILABLE", "車輛不是可用空車。")
    require(station_id in vehicle["reachable_station_ids"], "AGV_UNREACHABLE", "車輛不可達該站。")
    command = new_command(state, "MOVE_EMPTY_AGV", [agv_id, station_id], agv_id=agv_id, station_id=station_id)
    vehicle.update(status="MOVING", active_command_id=command["id"], station_confirmed=False)
    return command


@atomic
def confirm_vehicle_position(state, report_id, command_id, agv_id, station_id):
    payload = {"agv_id": agv_id, "station_id": station_id}

    def apply(command):
        require(command["kind"] == "MOVE_EMPTY_AGV" and command["payload"]["agv_id"] == agv_id
                and command["payload"]["station_id"] == station_id,
                "REPORT_MISMATCH", "空車到站回報與要求不符。")
        vehicle = state.get("agvs", agv_id)
        require(vehicle["active_command_id"] == command_id, "STALE_VEHICLE_REPORT", "空車動作已變更。")
        vehicle.update(location_id=station_id, station_confirmed=True, active_command_id=None)
        if vehicle["status"] not in {"FAULTED", "MAINTENANCE"}:
            vehicle["status"] = "READY"
        command["status"] = "COMPLETED"
        return {"agv_id": agv_id, "station_id": station_id}

    return command_report(state, command_id, report_id, "EMPTY_AGV_ARRIVED", payload, apply)


@atomic
def assign_vehicle(state, waybill_id, agv_id):
    order = state.get("waybills", waybill_id)
    require(order["custody_agv_id"] is None and not order["cargo_uncertain"] and not order["delivered"],
            "CARGO_NOT_AVAILABLE", "貨物已載走、已交付或裝卸狀態尚未確認。")
    require(order["agv_id"] is None and phase(order) in {"CREATED", "ASSIGNED"},
            "ORDER_ALREADY_ASSIGNED", "運單已有負責車輛，請使用故障改派功能。")
    vehicle = validate_vehicle(state, order, agv_id)
    order["agv_id"] = agv_id
    if agv_id not in order["history_agv_ids"]:
        order["history_agv_ids"].append(agv_id)
    vehicle.update(status="RESERVED", order_id=waybill_id)
    set_phase(order, "ASSIGNED")
    state.emit("VEHICLE_ASSIGNED", [waybill_id, agv_id, order["bin_id"], *order["cube_ids"]])
    return order


def _ready_for_action(state, order):
    require(order["agv_id"] is not None, "NO_ASSIGNED_AGV", "運單尚未派車。")
    vehicle = state.get("agvs", order["agv_id"])
    require(vehicle["status"] not in {"FAULTED", "MAINTENANCE"}, "AGV_UNAVAILABLE", "負責車輛已故障或維護。")
    require(vehicle["order_id"] == order["id"] and vehicle["active_command_id"] is None
            and order["active_command_id"] is None and not order["cargo_uncertain"],
            "VEHICLE_ACTION_PENDING", "前一筆車輛動作或貨物狀態尚未確認。")
    return vehicle


def _request(state, order, kind, new_phase, station_id=None, trip=None):
    vehicle = _ready_for_action(state, order)
    payload = {"waybill_id": order["id"], "agv_id": vehicle["id"], "bin_id": order["bin_id"],
               "cube_ids": order["cube_ids"]}
    if station_id is not None:
        require(station_id in vehicle["reachable_station_ids"], "AGV_UNREACHABLE", "車輛不可達該站。")
        payload["station_id"] = station_id
    if trip is not None:
        payload["trip"] = trip
    command = new_command(state, kind, [order["id"], vehicle["id"], order["bin_id"], *order["cube_ids"]], **payload)
    vehicle["active_command_id"] = order["active_command_id"] = command["id"]
    vehicle["status"] = "MOVING" if kind == "MOVE_AGV" else new_phase
    if kind == "MOVE_AGV":
        vehicle["station_confirmed"] = False
    set_phase(order, new_phase)
    return command


@atomic
def request_pickup(state, waybill_id):
    order = state.get("waybills", waybill_id)
    require(phase(order) == "ASSIGNED", "INVALID_TRANSITION", "只有已派車運單可前往取貨。")
    return _request(state, order, "MOVE_AGV", "TO_PICKUP", order["pickup_station_id"], "PICKUP")


@atomic
def request_loading(state, waybill_id):
    order = state.get("waybills", waybill_id)
    require(phase(order) == "AT_PICKUP", "INVALID_TRANSITION", "尚未收到取貨站到站回報。")
    vehicle = state.get("agvs", order["agv_id"])
    box = state.get("bins", order["bin_id"])
    require(vehicle.get("station_confirmed", True) and vehicle["location_id"] == order["pickup_station_id"]
            and box["location_id"] == vehicle["location_id"], "NOT_COLOCATED", "車輛與料箱尚未確認位於同一取貨站。")
    return _request(state, order, "LOAD_CARGO", "LOADING", order["pickup_station_id"])


@atomic
def request_delivery(state, waybill_id):
    order = state.get("waybills", waybill_id)
    require(phase(order) == "LOADED" and order["custody_agv_id"] == order["agv_id"],
            "INVALID_TRANSITION", "尚未收到裝載完成回報。")
    return _request(state, order, "MOVE_AGV", "TO_DESTINATION", order["destination_station_id"], "DELIVERY")


@atomic
def request_unloading(state, waybill_id):
    order = state.get("waybills", waybill_id)
    require(phase(order) == "AT_DESTINATION" and order["custody_agv_id"] == order["agv_id"],
            "INVALID_TRANSITION", "尚未載貨到達目的站。")
    return _request(state, order, "UNLOAD_CARGO", "UNLOADING", order["destination_station_id"])


@atomic
def request_return(state, waybill_id):
    order = state.get("waybills", waybill_id)
    require(order["delivered"] and phase(order) == "DELIVERED" and order["custody_agv_id"] is None,
            "INVALID_TRANSITION", "尚未完成卸貨，不能返回待命。")
    vehicle = state.get("agvs", order["agv_id"])
    return _request(state, order, "MOVE_AGV", "RETURNING", vehicle["home_station_id"], "RETURN")


def _match(state, command, agv_id, kind):
    p = command["payload"]
    require(command["kind"] == kind and p["agv_id"] == agv_id, "REPORT_MISMATCH", "車輛回報與動作要求不符。")
    order, vehicle = state.get("waybills", p["waybill_id"]), state.get("agvs", agv_id)
    require(order["agv_id"] == agv_id and order["active_command_id"] == command["id"]
            and vehicle["active_command_id"] == command["id"], "STALE_VEHICLE_REPORT", "車輛或運單已改派，不能套用舊動作。")
    return order, vehicle


def _finish(command, order, vehicle):
    command["status"] = "COMPLETED"
    order["active_command_id"] = vehicle["active_command_id"] = None


@atomic
def confirm_arrival(state, report_id, command_id, agv_id, station_id):
    payload = {"agv_id": agv_id, "station_id": station_id}

    def apply(command):
        order, vehicle = _match(state, command, agv_id, "MOVE_AGV")
        require(command["payload"]["station_id"] == station_id, "WRONG_STATION", "到站回報不是本次要求的站點。")
        vehicle.update(location_id=station_id, station_confirmed=True)
        trip = command["payload"]["trip"]
        failed = vehicle["status"] in {"FAULTED", "MAINTENANCE"}
        if trip == "PICKUP":
            set_phase(order, "AT_PICKUP")
            if not failed:
                vehicle["status"] = "AT_PICKUP"
        elif trip == "DELIVERY":
            require(order["custody_agv_id"] == agv_id, "CARGO_CUSTODY_CONFLICT", "貨物不在此車。")
            set_phase(order, "AT_DESTINATION")
            if not failed:
                vehicle["status"] = "AT_DESTINATION"
        else:
            require(order["delivered"] and order["custody_agv_id"] is None, "CARGO_STILL_ONBOARD", "貨物尚未卸下。")
            set_phase(order, "COMPLETED")
            vehicle["order_id"] = None
            if not failed:
                vehicle["status"] = "READY"
        _finish(command, order, vehicle)
        if failed:
            order["waiting_reason"] = "ASSIGNED_AGV_FAULTED"
        return {"waybill_id": order["id"], "agv_id": agv_id, "station_id": station_id, "status": order["status"]}

    return command_report(state, command_id, report_id, "AGV_ARRIVED", payload, apply)


def _manifest(order, bin_id, cube_ids):
    require(isinstance(cube_ids, list) and len(cube_ids) == len(set(cube_ids))
            and order["bin_id"] == bin_id and set(order["cube_ids"]) == set(cube_ids),
            "MANIFEST_MISMATCH", "料箱或方塊清單與原運單不符。")


@atomic
def confirm_loading(state, report_id, command_id, agv_id, bin_id, cube_ids):
    payload = {"agv_id": agv_id, "bin_id": bin_id, "cube_ids": sorted(cube_ids)}

    def apply(command):
        order, vehicle = _match(state, command, agv_id, "LOAD_CARGO")
        _manifest(order, bin_id, cube_ids)
        require(order["custody_agv_id"] is None and not order["delivered"], "CARGO_CUSTODY_CONFLICT", "貨物已被載走或已交付。")
        box = state.get("bins", bin_id)
        require(box["location_id"] == vehicle["location_id"] == command["payload"]["station_id"],
                "NOT_COLOCATED", "裝載前車輛與料箱位置不符。")
        box.update(location_id=agv_id, position_m=None, status="ON_AGV")
        for cid in cube_ids:
            cube = state.get("cubes", cid)
            require(cube["container_id"] == bin_id, "CARGO_CUSTODY_CONFLICT", "方塊不屬於該箱。")
            cube.update(location_id=agv_id, position_m=None)
        order.update(custody_agv_id=agv_id, cargo_uncertain=False)
        vehicle["cargo_order_id"] = order["id"]
        if vehicle["status"] not in {"FAULTED", "MAINTENANCE"}:
            vehicle["status"] = "LOADED"
        set_phase(order, "LOADED")
        _finish(command, order, vehicle)
        if vehicle["status"] == "FAULTED":
            order["waiting_reason"] = "LOADED_AGV_FAULTED"
        state.emit("CARGO_LOADED", [order["id"], agv_id, bin_id, *cube_ids])
        return {"waybill_id": order["id"], "status": "LOADED", "custody_agv_id": agv_id}

    return command_report(state, command_id, report_id, "LOADING_CONFIRMED", payload, apply)


def place_cargo_at_station(state, order, station_id, position_m):
    box = state.get("bins", order["bin_id"])
    box.update(location_id=station_id, position_m=position_m, status="DELIVERED" if station_id == order["destination_station_id"] else "SEALED")
    for cid in order["cube_ids"]:
        # 已知貨物在料箱內及所屬站點；個別方塊的精確世界座標等待感測資料。
        state.get("cubes", cid).update(location_id=station_id, position_m=None)
    vehicle = state.get("agvs", order["custody_agv_id"])
    vehicle["cargo_order_id"] = None
    order.update(custody_agv_id=None, cargo_uncertain=False)


@atomic
def confirm_unloading(state, report_id, command_id, agv_id, bin_id, cube_ids, station_id, position_m):
    position = vector(position_m)
    payload = {"agv_id": agv_id, "bin_id": bin_id, "cube_ids": sorted(cube_ids),
               "station_id": station_id, "position_m": position}

    def apply(command):
        order, vehicle = _match(state, command, agv_id, "UNLOAD_CARGO")
        _manifest(order, bin_id, cube_ids)
        require(station_id == order["destination_station_id"] == vehicle["location_id"]
                and order["custody_agv_id"] == agv_id, "WRONG_UNLOAD_LOCATION", "卸貨地點或貨物歸屬不符。")
        place_cargo_at_station(state, order, station_id, position)
        order["delivered"] = True
        set_phase(order, "DELIVERED")
        if vehicle["status"] not in {"FAULTED", "MAINTENANCE"}:
            vehicle["status"] = "AT_DESTINATION"
        _finish(command, order, vehicle)
        state.emit("CARGO_DELIVERED", [order["id"], agv_id, bin_id, station_id, *cube_ids])
        return {"waybill_id": order["id"], "status": "DELIVERED", "custody_agv_id": None}

    return command_report(state, command_id, report_id, "UNLOADING_CONFIRMED", payload, apply)


@atomic
def wait_waybill(state, waybill_id, reason):
    require(isinstance(reason, str) and reason.strip(), "WAIT_REASON_REQUIRED", "請提供等待原因。")
    order = state.get("waybills", waybill_id)
    require(phase(order) != "COMPLETED", "ORDER_COMPLETED", "運單已完成。")
    if order["status"] != "WAITING":
        order["resume_status"] = order["status"]
    order.update(status="WAITING", waiting_reason=reason)
    state.emit("WAYBILL_WAITING", [waybill_id, order["agv_id"], order["bin_id"], *order["cube_ids"]], reason=reason)
    return order


def get_waybill(state, waybill_id):
    with state._lock:
        return deepcopy(state.get("waybills", waybill_id))
