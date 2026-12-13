"""依實際入箱回報累計件數或方塊淨重，達門檻後只為同一箱同一批貨建立一次運單。"""
from copy import deepcopy
import math

from ..state_tracking.progress_and_event_log import atomic, require, positive, once_report


def cargo_weight(state, cube_ids):
    missing = [cid for cid in cube_ids if state.get("cubes", cid)["weight_kg"] is None]
    if missing:
        return None, missing
    return sum(state.get("cubes", cid)["weight_kg"] for cid in cube_ids), []


def get_bin_load(state, bin_id):
    with state._lock:
        box = state.get("bins", bin_id)
        weight, missing = cargo_weight(state, box["cube_ids"])
        return deepcopy({"bin_id": bin_id, "batch_id": box["batch_id"], "cube_ids": box["cube_ids"],
                         "count": len(box["cube_ids"]), "weight_kg": weight,
                         "tare_weight_kg": box["tare_weight_kg"],
                         "gross_weight_kg": weight + box["tare_weight_kg"] if weight is not None and box["tare_weight_kg"] is not None else None,
                         "missing_weight_cube_ids": missing, "waybill_id": box["waybill_id"],
                         "status": box["status"], "location_id": box["location_id"],
                         "waiting_reason": box.get("shipping_wait_reason")})


@atomic
def report_bin_tare_weight(state, report_id, bin_id, weight_kg):
    """記錄實測空箱重量；未提供時維持未知，不當作零。"""
    positive(weight_kg, "weight_kg", allow_zero=True)
    payload = {"type": "BIN_TARE_WEIGHT", "bin_id": bin_id, "weight_kg": weight_kg}

    def apply():
        box = state.get("bins", bin_id)
        box["tare_weight_kg"] = weight_kg
        state.emit("BIN_TARE_WEIGHT_RECORDED", [bin_id, box["waybill_id"]], weight_kg=weight_kg)
        return {"bin_id": bin_id, "tare_weight_kg": weight_kg}

    return once_report(state, report_id, payload, apply)


@atomic
def configure_shipping(state, bin_id, metric, threshold, origin_station_id, destination_station_id):
    """WEIGHT_KG 使用已有實測資料的方塊淨重總和，不推估密度或料箱皮重。"""
    box = state.get("bins", bin_id)
    origin = state.get("stations", origin_station_id)
    state.get("stations", destination_station_id)
    require(origin_station_id != destination_station_id, "SAME_STATION", "取貨站與目的站必須不同。")
    require(metric in {"COUNT", "WEIGHT_KG"}, "INVALID_METRIC", "門檻只支援 COUNT 或 WEIGHT_KG。")
    positive(threshold, "threshold", integer=metric == "COUNT")
    require(box["waybill_id"] is None, "BIN_ALREADY_SHIPPED", "已有運單的料箱不可變更運送規則。")
    if box["location_id"] == bin_id:
        require(math.dist(box["position_m"], origin["position_m"]) <= 1e-6,
                "BIN_NOT_AT_ORIGIN", "料箱配置位置與取貨站不符，須先有實際到位資料。")
        box["location_id"] = origin_station_id
    require(box["location_id"] == origin_station_id, "BIN_NOT_AT_ORIGIN", "料箱目前不在指定取貨站。")
    rule = {"bin_id": bin_id, "metric": metric, "threshold": threshold,
            "origin_station_id": origin_station_id, "destination_station_id": destination_station_id}
    state.data["shipping_rules"][bin_id] = rule
    state.emit("SHIPPING_RULE_CONFIGURED", [bin_id, origin_station_id, destination_station_id], metric=metric, threshold=threshold)
    return {"rule": rule, "shipping": evaluate_shipping(state, bin_id)}


@atomic
def record_bin_placement(state, command_id, cube_id, bin_id):
    """由放置完成處理器呼叫；不能以派工要求或尚未放置的方塊增加裝箱量。"""
    box, cube = state.get("bins", bin_id), state.get("cubes", cube_id)
    command = state.get("commands", command_id)
    require(command["kind"] == "ARM_TRANSFER" and command["status"] == "COMPLETED"
            and command["payload"]["cube_id"] == cube_id and command["payload"]["destination_id"] == bin_id
            and cube["status"] == "PLACED" and not cube["held"] and cube["location_id"] == bin_id,
            "PLACEMENT_NOT_CONFIRMED", "尚無符合的實際放置完成回報。")
    if cube_id in box["cube_ids"]:
        return evaluate_shipping(state, bin_id)
    require(box["status"] == "OPEN", "BIN_SEALED", "料箱已封箱，不可加入新方塊。")
    require(box["batch_id"] in (None, cube["batch_id"]), "BIN_BATCH_CONFLICT", "同一箱不能混入另一批貨。")
    require(len(box["cube_ids"]) < box["capacity"], "BIN_FULL", "實際入箱數已達容量。")
    box["batch_id"] = cube["batch_id"]
    box["cube_ids"].append(cube_id)
    state.emit("BIN_PLACEMENT_RECORDED", [bin_id, cube_id, cube["batch_id"], command_id], count=len(box["cube_ids"]))
    return evaluate_shipping(state, bin_id)


@atomic
def evaluate_shipping(state, bin_id):
    box = state.get("bins", bin_id)
    if box["waybill_id"]:
        return {"status": "EXISTING_WAYBILL", "waybill_id": box["waybill_id"]}
    rule = state.data["shipping_rules"].get(bin_id)
    reason = None
    missing = []
    if not rule:
        reason = "SHIPPING_RULE_NOT_CONFIGURED"
    elif not box["cube_ids"]:
        reason = "NO_CONFIRMED_CARGO"
    elif box["location_id"] != rule["origin_station_id"]:
        reason = "BIN_NOT_AT_PICKUP_STATION"
    else:
        weight, missing = cargo_weight(state, box["cube_ids"])
        if rule["metric"] == "WEIGHT_KG" and missing:
            reason = "MISSING_CUBE_WEIGHTS"
        elif (len(box["cube_ids"]) if rule["metric"] == "COUNT" else weight) < rule["threshold"]:
            reason = "THRESHOLD_NOT_REACHED"
    if reason:
        if box.get("shipping_wait_reason") != reason or box.get("missing_weight_cube_ids") != missing:
            state.emit("SHIPPING_WAITING", [bin_id, box["batch_id"], *missing], reason=reason)
        box.update(shipping_wait_reason=reason, missing_weight_cube_ids=missing)
        explanations = {"SHIPPING_RULE_NOT_CONFIGURED": "尚未設定叫車門檻及站點。",
                        "NO_CONFIRMED_CARGO": "尚未收到實際入箱回報。",
                        "BIN_NOT_AT_PICKUP_STATION": "料箱不在取貨站。",
                        "MISSING_CUBE_WEIGHTS": "缺少部分方塊的實測重量。",
                        "THRESHOLD_NOT_REACHED": "目前實際裝箱量尚未達門檻。"}
        return {"status": "WAITING", "reason": reason, "message": explanations[reason],
                "missing_weight_cube_ids": missing, "waybill_id": None}
    key = f"{bin_id}:{box['batch_id']}"
    existing = state.data["shipping_keys"].get(key)
    if existing:
        return {"status": "EXISTING_WAYBILL", "waybill_id": existing}
    order_id = state.new_id("WAYBILL")
    weight, missing = cargo_weight(state, box["cube_ids"])
    order = {"id": order_id, "bin_id": bin_id, "batch_id": box["batch_id"],
             "cube_ids": list(box["cube_ids"]), "weight_kg": weight,
             "origin_station_id": rule["origin_station_id"], "pickup_station_id": rule["origin_station_id"],
             "destination_station_id": rule["destination_station_id"],
             "agv_id": None, "custody_agv_id": None, "status": "CREATED", "waiting_reason": None,
             "active_command_id": None, "cargo_uncertain": False, "delivered": False,
             "handover_agv_id": None, "history_agv_ids": []}
    state.data["waybills"][order_id] = order
    state.data["shipping_keys"][key] = order_id
    box.update(status="SEALED", waybill_id=order_id, shipping_wait_reason=None, missing_weight_cube_ids=[])
    state.emit("WAYBILL_CREATED", [order_id, bin_id, box["batch_id"], *box["cube_ids"]],
               origin_station_id=order["origin_station_id"], destination_station_id=order["destination_station_id"])
    return {"status": "CREATED", "waybill_id": order_id}
