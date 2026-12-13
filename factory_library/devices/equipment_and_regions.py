"""管理通用設備型錄、手臂、相機、料箱、區域、站點及車輛的配置與保守可達性檢查。"""
from copy import deepcopy
from inspect import signature
import math

from ..state_tracking.progress_and_event_log import (
    atomic, require, identifier, positive, vector, english_label, FactoryError,
)


def _catalog_item(state, section, item_id):
    items = state.data["catalog"].get(section, [])
    found = items.get(item_id) if isinstance(items, dict) else next((x for x in items if x["id"] == item_id), None)
    require(found is not None, "UNAPPROVED_ID", f"{item_id} 不在已配置的 {section} 型錄內。")
    return found


def _new(state, collection, entity_id):
    identifier(entity_id)
    require(entity_id not in state.data[collection], "DUPLICATE_ID", f"{entity_id} 已存在。")
    limit = state.data["catalog"].get("limits", {}).get("max_active_" + collection)
    if limit is not None:
        require(len(state.data[collection]) < limit, "CAPACITY_EXCEEDED", f"超過 {collection} 的型錄上限。")


@atomic
def configure_catalog(state, catalog):
    """由可信任的 Python 設定設備型錄；不開放 LLM 傳入座標、路徑或控制器。"""
    require(not any(state.data[k] for k in ("arms", "bins", "cameras", "cubes", "agvs", "zones", "stations")),
            "FACTORY_NOT_EMPTY", "已有設備或物件時不可替換底層型錄。")
    require(isinstance(catalog, dict), "INVALID_CATALOG", "型錄必須是物件。")
    for section in ("arm_slots", "bin_slots", "camera_mounts"):
        rows = catalog.get(section, [])
        require(isinstance(rows, list), "INVALID_CATALOG", f"{section} 必須是陣列。")
        seen = set()
        for row in rows:
            identifier(row["id"])
            require(row["id"] not in seen, "DUPLICATE_ID", f"{section} 中的 ID 重複。")
            seen.add(row["id"])
            if "position_m" in row:
                vector(row["position_m"])
    assets = catalog.get("assets", {})
    require(isinstance(assets, dict), "INVALID_CATALOG", "assets 必須以資產 ID 為鍵。")
    for asset_id, asset in assets.items():
        identifier(asset_id)
        require(isinstance(asset, dict), "INVALID_CATALOG", "資產設定必須是物件。")
        if asset.get("kind") == "ROBOT_ARM":
            positive(asset.get("reach_m"), "reach_m")
    for name, value in catalog.get("limits", {}).items():
        positive(value, name, integer=True)
    if "conveyor" in catalog:
        conveyor = catalog["conveyor"]
        require(isinstance(conveyor, dict) and conveyor.get("flow_direction") in {"+X", "-X", "+Y", "-Y"},
                "INVALID_CONVEYOR", "輸送帶須提供有效 flow_direction。")
        vector(conveyor.get("center_m"), "conveyor.center_m")
        size = vector(conveyor.get("size_m"), "conveyor.size_m")
        require(all(x > 0 for x in size), "INVALID_CONVEYOR", "輸送帶尺寸須為正值。")
    state.data["catalog"] = deepcopy(catalog)
    state.emit("CATALOG_CONFIGURED")
    return {"configured": True}


def _layout(state, slot, capacity):
    offsets = slot.get("placement_offsets_m")
    if offsets is not None:
        require(isinstance(offsets, list) and len(offsets) == capacity, "INVALID_LAYOUT", "放置偏移數量須等於容量。")
        return [vector(x, "placement_offsets_m") for x in offsets]
    setting = slot.get("grid", state.data["catalog"].get("static_pick", {}))
    if setting:
        columns, rows = setting["grid_columns"], setting["grid_rows"]
        gap = positive(setting["grid_spacing_m"], "grid_spacing_m")
        positive(columns, "grid_columns", integer=True)
        positive(rows, "grid_rows", integer=True)
        require(columns * rows >= capacity, "INVALID_LAYOUT", "網格格數不足。")
        return [[(i % columns - (columns - 1) / 2) * gap,
                 (i // columns - (rows - 1) / 2) * gap, 0.0] for i in range(capacity)]
    # 沿用舊輸送帶料箱的格距；容量來自型錄，並可由 placement_offsets_m 完整覆寫。
    columns = min(4, capacity)
    rows = math.ceil(capacity / columns)
    return [[(i % columns - (columns - 1) / 2) * .075,
             (i // columns - (rows - 1) / 2) * .075, 0.0] for i in range(capacity)]


@atomic
def add_bin(state, id, display_name_en):
    _new(state, "bins", id)
    english_label(display_name_en)
    slot = _catalog_item(state, "bin_slots", id)
    capacity = slot.get("capacity", state.data["catalog"].get("limits", {}).get("max_cubes_per_batch"))
    positive(capacity, "bin capacity", integer=True)
    position = vector(slot.get("position_m"))
    tare_weight = slot.get("tare_weight_kg")
    if tare_weight is not None:
        positive(tare_weight, "tare_weight_kg", allow_zero=True)
    station = slot.get("station_id")
    if station is not None:
        state.get("stations", station)
    state.data["bins"][id] = {"id": id, "display_name_en": display_name_en, "enabled": True,
                               "arm_id": None, "position_m": position, "capacity": capacity,
                               "placement_offsets_m": _layout(state, slot, capacity),
                               "location_id": station or id, "status": "OPEN", "cube_ids": [],
                               "batch_id": None, "waybill_id": None, "tare_weight_kg": tare_weight}
    state.emit("BIN_ADDED", [id])
    return state.data["bins"][id]


@atomic
def add_zone(state, id, display_name_en, position_m, placement_offsets_m, kind="SAFE_ZONE"):
    """配置非情境專屬的來源區、安全區或輸送帶；偏移均為相對區域中心的方塊中心。"""
    _new(state, "zones", id)
    require(id not in state.data["bins"], "DUPLICATE_ID", "區域 ID 不可與料箱重複。")
    english_label(display_name_en)
    identifier(kind, "kind")
    require(isinstance(placement_offsets_m, list) and placement_offsets_m, "INVALID_LAYOUT", "請提供區域的可放置位置。")
    offsets = [vector(p, "placement_offsets_m") for p in placement_offsets_m]
    state.data["zones"][id] = {"id": id, "display_name_en": display_name_en,
                                "position_m": vector(position_m), "kind": kind, "enabled": True,
                                "capacity": len(offsets), "placement_offsets_m": offsets}
    state.emit("ZONE_ADDED", [id])
    return state.data["zones"][id]


def location(state, location_id):
    for collection in ("zones", "bins", "stations"):
        if location_id in state.data[collection]:
            return state.data[collection][location_id]
    require(False, "UNKNOWN_LOCATION", f"未知位置 {location_id}。")


def arm_reach_reason(state, arm_id, location_id, position_m=None):
    arm = state.get("arms", arm_id)
    area = location(state, location_id)
    slot = _catalog_item(state, "arm_slots", arm["slot_id"])
    asset = _catalog_item(state, "assets", arm["asset_id"])
    if location_id in state.data["zones"] and location_id not in slot.get("reachability_zone_ids", []):
        return f"{arm_id} 未獲准服務 {location_id}。"
    if location_id in state.data["bins"] and "reachable_bin_ids" in slot and location_id not in slot["reachable_bin_ids"]:
        return f"{arm_id} 未獲准服務 {location_id}。"
    if area.get("enabled") is False:
        return f"{location_id} 已停用。"
    if location_id in state.data["bins"] and area["status"] != "OPEN":
        return f"{location_id} 已封箱或在運輸中。"
    base, target = vector(slot.get("position_m")), vector(position_m or area.get("position_m"))
    reach = asset["reach_m"] * .95
    # 舊版料箱使用保守平面距離；實際抓放點額外使用三維距離。
    distance = math.dist(base, target) if position_m is not None else math.dist(base[:2], target[:2])
    if distance > reach:
        return f"{arm_id} 到 {location_id} 需 {distance:.3f} m，超過保守可達距離 {reach:.3f} m。"
    conveyor = state.data["catalog"].get("conveyor")
    if conveyor and location_id == state.data["catalog"].get("scene", {}).get("sort_zone_id"):
        axis = 0 if conveyor["flow_direction"] in {"+X", "-X"} else 1
        if abs(base[axis] - conveyor["center_m"][axis]) > conveyor["size_m"][axis] / 2:
            return f"{arm_id} 不在輸送帶縱向工作範圍內。"
    return None


def can_arm_reach(state, arm_id, location_id, position_m=None):
    with state._lock:
        reason = arm_reach_reason(state, arm_id, location_id, position_m)
        return {"reachable": reason is None, "reason": reason}


def require_arm_ready(state, arm_id):
    arm = state.get("arms", arm_id)
    require(arm["enabled"] and arm["status"] in {"READY", "STANDBY"},
            "ARM_UNAVAILABLE", f"{arm_id} 的狀態為 {arm['status']}，不可派工。")
    require(not arm.get("held_cube_id"), "ARM_HOLDING_CUBE", f"{arm_id} 尚有待處理方塊。")
    return arm


def require_reach(state, arm_id, location_id, position_m=None):
    reason = arm_reach_reason(state, arm_id, location_id, position_m)
    require(reason is None, "UNREACHABLE", reason)


@atomic
def add_arm(state, id, asset_id, slot_id, output_bin_id, display_name_en):
    _new(state, "arms", id)
    english_label(display_name_en)
    asset = _catalog_item(state, "assets", asset_id)
    slot = _catalog_item(state, "arm_slots", slot_id)
    bin_state = state.get("bins", output_bin_id)
    require(asset.get("kind") == "ROBOT_ARM", "INVALID_ASSET", "資產不是 ROBOT_ARM。")
    require(asset_id in slot.get("allowed_asset_ids", []), "INCOMPATIBLE_SLOT", "此槽位未允許該手臂資產。")
    require(not any(a["slot_id"] == slot_id for a in state.data["arms"].values()), "SLOT_OCCUPIED", "手臂槽位已使用。")
    require(bin_state["arm_id"] is None, "BIN_ASSIGNED", "關聯料箱已有手臂。")
    vector(slot.get("position_m"))
    state.data["arms"][id] = {"id": id, "asset_id": asset_id, "slot_id": slot_id,
                               "output_bin_id": output_bin_id, "display_name_en": display_name_en,
                               "enabled": True, "status": "READY", "held_cube_id": None,
                               "fault_code": None, "fault_after_placement": None}
    require_reach(state, id, output_bin_id)
    bin_state["arm_id"] = id
    state.emit("ARM_ADDED", [id, output_bin_id])
    return state.data["arms"][id]


@atomic
def add_camera(state, id, asset_id, mount_slot_id, role, display_name_en):
    _new(state, "cameras", id)
    english_label(display_name_en)
    asset = _catalog_item(state, "assets", asset_id)
    _catalog_item(state, "camera_mounts", mount_slot_id)
    require(asset.get("kind") == "CAMERA", "INVALID_ASSET", "資產不是 CAMERA。")
    require(role in {"PRIMARY_SORTING", "OBSERVE_ONLY"}, "INVALID_ROLE", "未知相機角色。")
    require(not any(c["mount_slot_id"] == mount_slot_id for c in state.data["cameras"].values()),
            "SLOT_OCCUPIED", "相機槽位已使用。")
    if role == "PRIMARY_SORTING":
        require(not any(c["role"] == role and c["enabled"] for c in state.data["cameras"].values()),
                "DUPLICATE_PRIMARY_CAMERA", "只能有一台啟用的 PRIMARY_SORTING 相機。")
    state.data["cameras"][id] = {"id": id, "asset_id": asset_id, "mount_slot_id": mount_slot_id,
                                 "role": role, "display_name_en": display_name_en,
                                 "status": "READY", "enabled": True}
    state.emit("CAMERA_ADDED", [id])
    return state.data["cameras"][id]


def require_camera(state, camera_id, zone_id):
    camera = state.get("cameras", camera_id)
    mount = _catalog_item(state, "camera_mounts", camera["mount_slot_id"])
    require(camera["enabled"] and camera["status"] == "READY" and camera["role"] == "PRIMARY_SORTING",
            "CAMERA_UNAVAILABLE", "判色須使用可用的 PRIMARY_SORTING 相機。")
    require(zone_id in mount.get("coverage_zone_ids", []), "CAMERA_OUT_OF_COVERAGE", "相機未涵蓋指定來源區。")


@atomic
def add_station(state, id, display_name_en, position_m):
    _new(state, "stations", id)
    english_label(display_name_en)
    state.data["stations"][id] = {"id": id, "display_name_en": display_name_en,
                                   "position_m": vector(position_m)}
    state.emit("STATION_ADDED", [id])
    return state.data["stations"][id]


@atomic
def add_agv(state, id, display_name_en, home_station_id, reachable_station_ids,
            max_weight_kg=None, max_count=None, asset_id=None):
    _new(state, "agvs", id)
    english_label(display_name_en)
    state.get("stations", home_station_id)
    require(isinstance(reachable_station_ids, list) and reachable_station_ids,
            "INVALID_ROUTE", "請提供 AGV 可達站點。")
    for station_id in reachable_station_ids:
        state.get("stations", station_id)
    require(home_station_id in reachable_station_ids, "INVALID_ROUTE", "AGV 必須可返回待命站。")
    if max_weight_kg is not None:
        positive(max_weight_kg, "max_weight_kg")
    if max_count is not None:
        positive(max_count, "max_count", integer=True)
    if asset_id is not None:
        asset = _catalog_item(state, "assets", asset_id)
        require(asset.get("kind") == "AGV", "INVALID_ASSET", "資產不是 AGV。")
    state.data["agvs"][id] = {"id": id, "display_name_en": display_name_en, "asset_id": asset_id,
                               "home_station_id": home_station_id, "location_id": home_station_id, "station_confirmed": True,
                               "reachable_station_ids": list(dict.fromkeys(reachable_station_ids)),
                               "max_weight_kg": max_weight_kg, "max_count": max_count,
                               "status": "READY", "fault_code": None, "order_id": None,
                               "cargo_order_id": None, "active_command_id": None,
                               "handover_order_id": None}
    state.emit("AGV_ADDED", [id, home_station_id])
    return state.data["agvs"][id]


def destination_slot(state, destination_id, cube_size_m):
    """保留已佔位置及尚未完成要求的預約格，回傳方塊中心與格號。"""
    area = location(state, destination_id)
    require(area.get("status", "OPEN") == "OPEN", "DESTINATION_CLOSED", "目的料箱已封箱或正在運輸。")
    occupied = {c.get("slot") for c in state.data["cubes"].values() if c["location_id"] == destination_id}
    for command in state.data["commands"].values():
        if command["kind"] == "ARM_TRANSFER" and command["status"] in {"REQUESTED", "RUNNING", "INTERRUPTED"}:
            if command["payload"]["destination_id"] == destination_id:
                occupied.add(command["payload"]["destination_slot"])
    offsets = area["placement_offsets_m"]
    free = next((i for i in range(len(offsets)) if i not in occupied), None)
    require(free is not None, "DESTINATION_FULL", f"{destination_id} 沒有空放置格。")
    position = [a + b for a, b in zip(area["position_m"], offsets[free])]
    if destination_id in state.data["bins"]:
        position[2] += .006 + cube_size_m / 2
    return free, position


def _load_configured_items(state, configuration, section, add_function):
    """沿用設備新增函式，並在拒絕時指出設定段落、索引及原始原因。"""
    items = configuration.get(section, [])
    require(isinstance(items, list), "INVALID_CONFIGURATION", f"configuration.{section} 必須是陣列。")
    fields = set(signature(add_function).parameters) - {"state"}
    for index, item in enumerate(items):
        label = f"configuration.{section}[{index}]"
        require(isinstance(item, dict), "INVALID_CONFIGURATION", f"{label} 必須是物件。")
        try:
            add_function(state, **{key: value for key, value in item.items() if key in fields})
        except FactoryError as error:
            raise FactoryError(error.code, f"{label}：{error.reason}") from error
        except (TypeError, ValueError, KeyError) as error:
            raise FactoryError("INVALID_CONFIGURATION", f"{label} 無法載入：{error}") from error
    return items


@atomic
def load_configuration(state, catalog, configuration):
    """依設備相依順序載入設定；任一段失敗時整份回滾，不生成方塊或假造相機觀測。"""
    require(isinstance(configuration, dict), "INVALID_CONFIGURATION", "configuration 必須是物件。")
    configure_catalog(state, catalog)
    # 料箱及 AGV 參照站點，手臂參照料箱，分揀規則再參照區域、手臂、相機與顏色。
    _load_configured_items(state, configuration, "stations", add_station)
    _load_configured_items(state, configuration, "bins", add_bin)
    zones = _load_configured_items(state, configuration, "zones", add_zone)
    for index, item in enumerate(zones):
        enabled = item.get("enabled", True)
        require(type(enabled) is bool, "INVALID_CONFIGURATION", f"configuration.zones[{index}].enabled 必須是布林值。")
        state.data["zones"][item["id"]]["enabled"] = enabled
    sort_zone = catalog.get("scene", {}).get("sort_zone_id")
    if sort_zone and sort_zone not in state.data["bins"] and sort_zone not in state.data["zones"]:
        conveyor = catalog.get("conveyor")
        if conveyor:
            add_zone(state, sort_zone, sort_zone, conveyor["center_m"], [[0, 0, 0]], "CONVEYOR")
    arms = _load_configured_items(state, configuration, "arms", add_arm)
    for item in arms:
        status = item.get("status", "READY")
        require(status in {"READY", "STANDBY", "FAULTED", "MAINTENANCE"}, "INVALID_STATUS", "未知手臂狀態。")
        state.data["arms"][item["id"]].update(status=status, fault_code=item.get("fault_code"),
                                              enabled=item.get("enabled", True))
    _load_configured_items(state, configuration, "cameras", add_camera)
    agvs = _load_configured_items(state, configuration, "agvs", add_agv)
    for index, item in enumerate(agvs):
        status = item.get("status", "READY")
        require(status in {"READY", "STANDBY", "FAULTED", "MAINTENANCE"}, "INVALID_STATUS",
                f"configuration.agvs[{index}].status 必須是 READY、STANDBY、FAULTED 或 MAINTENANCE 初始狀態。")
        fault_code = item.get("fault_code")
        if fault_code is not None:
            identifier(fault_code, f"configuration.agvs[{index}].fault_code")
        state.data["agvs"][item["id"]].update(status=status, fault_code=fault_code)
    from .color_and_cube_recognition import add_color
    from ..arm_operations.sorting_and_transfer import upsert_sort_rule, set_batch_recipe
    _load_configured_items(state, configuration, "colors", add_color)
    _load_configured_items(state, configuration, "sorting_rules", upsert_sort_rule)
    if configuration.get("batch_recipe"):
        set_batch_recipe(state, **configuration["batch_recipe"])
    state.emit("LEGACY_CONFIGURATION_LOADED")
    return {"configured": True}
