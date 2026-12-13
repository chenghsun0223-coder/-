"""集中列出可呼叫功能、英文操作對應、必要參數與實作位置，所有情境共用同一 FactoryState。"""
from inspect import signature, unwrap, getsourcefile, Parameter
from pathlib import Path

from .state_tracking.progress_and_event_log import FactoryState, FactoryError, get_progress, get_events, query_entity
from .devices.equipment_and_regions import (
    configure_catalog, load_configuration, add_arm, add_camera, add_bin, add_zone,
    add_station, add_agv, can_arm_reach,
)
from .devices.color_and_cube_recognition import (
    add_color, update_color, replace_color, register_cube, register_batch,
    record_camera_observation, report_cube_position, report_cube_weight,
    classify_rgb_patch_against_palette,
)
from .arm_operations.sorting_and_transfer import (
    upsert_sort_rule, set_batch_recipe, move_cubes, sort_conveyor,
    request_next_pick, confirm_grasp, confirm_place,
)
from .arm_operations.arm_faults_and_takeover import (
    report_arm_fault, set_arm_status, schedule_arm_fault, takeover_work,
    confirm_arm_stopped, report_cube_recovered,
)
from .arm_operations.workstation_load_and_support import get_workstation_loads, get_arm_work, find_support_arms, support_work
from .agv_transport.bin_loading_and_dispatch import configure_shipping, evaluate_shipping, get_bin_load, report_bin_tare_weight
from .agv_transport.waybills_and_vehicle_transport import (
    assign_vehicle, request_pickup, request_loading, request_delivery, request_unloading,
    request_return, confirm_arrival, confirm_loading, confirm_unloading,
    get_waybill, get_available_vehicles, wait_waybill, request_vehicle_move, confirm_vehicle_position,
)
from .agv_transport.vehicle_faults_and_cargo_handover import (
    report_agv_fault, reassign_vehicle, confirm_agv_stopped, request_cargo_handover,
    confirm_cargo_handover, request_recovery_unload, confirm_recovery_unload, restore_agv, confirm_handover_cancelled,
)
from .command_processing.command_parsing_and_validation import (
    parse_plan_json, validate_plan, execute_plan, build_system_prompt, plan_instruction, execute_instruction,
)
from .simulator_bridge.isaac_actions_and_reports import (
    IsaacBridge, FrankaKinematicPickController, ConveyorKinematicController, replicator_render_step,
)


SOURCE_LIBRARY_VERSION = "1.4.0"
PLAN_SCHEMA_VERSION = "dynamic-cell-plan/v1"

# LLM 只可呼叫這張白名單；保留舊版十二個操作名稱及原有 JSON 欄位。
# 查詢函式也直接引用原函式，實作不在入口重複一份。
OPERATIONS = {
    "ADD_ARM": add_arm,
    "ADD_CAMERA": add_camera,
    "ADD_BIN": add_bin,
    "ADD_COLOR": add_color,
    "UPDATE_COLOR": update_color,
    "REPLACE_COLOR": replace_color,
    "UPSERT_SORT_RULE": upsert_sort_rule,
    "SET_BATCH_RECIPE": set_batch_recipe,
    "SET_ARM_STATUS": set_arm_status,
    "REPORT_ARM_FAULT": report_arm_fault,
    "MOVE_CUBES": move_cubes,
    "SCHEDULE_ARM_FAULT": schedule_arm_fault,
    "SORT_CONVEYOR": sort_conveyor,
    "REQUEST_NEXT_PICK": request_next_pick,
    "TAKEOVER_WORK": takeover_work,
    "SUPPORT_WORK": support_work,
    "GET_PROGRESS": get_progress,
    "GET_WORKSTATION_LOADS": get_workstation_loads,
    "GET_ARM_WORK": get_arm_work,
    "FIND_SUPPORT_ARMS": find_support_arms,
    "GET_BIN_LOAD": get_bin_load,
    "GET_WAYBILL": get_waybill,
    "GET_AVAILABLE_VEHICLES": get_available_vehicles,
    "QUERY_ENTITY": query_entity,
    "GET_EVENTS": get_events,
    "CAN_ARM_REACH": can_arm_reach,
    "CONFIGURE_SHIPPING": configure_shipping,
    "EVALUATE_SHIPPING": evaluate_shipping,
    "ASSIGN_VEHICLE": assign_vehicle,
    "REQUEST_PICKUP": request_pickup,
    "REQUEST_LOADING": request_loading,
    "REQUEST_DELIVERY": request_delivery,
    "REQUEST_UNLOADING": request_unloading,
    "REQUEST_RETURN": request_return,
    "REQUEST_VEHICLE_MOVE": request_vehicle_move,
    "REPORT_AGV_FAULT": report_agv_fault,
    "REASSIGN_VEHICLE": reassign_vehicle,
    "REQUEST_CARGO_HANDOVER": request_cargo_handover,
    "REQUEST_RECOVERY_UNLOAD": request_recovery_unload,
    "RESTORE_AGV": restore_agv,
    "WAIT_WAYBILL": wait_waybill,
}

# 這些函式供可信任的 Python 設定及 Isaac 介接使用，LLM 計畫不可執行。
CONFIGURATION_FUNCTIONS = {
    "CONFIGURE_CATALOG": configure_catalog, "LOAD_CONFIGURATION": load_configuration,
    "ADD_ZONE": add_zone, "ADD_STATION": add_station, "ADD_AGV": add_agv,
    "REGISTER_CUBE": register_cube, "REGISTER_BATCH": register_batch,
}
REPORT_HANDLERS = {
    "CAMERA_OBSERVATION": record_camera_observation,
    "CUBE_POSITION": report_cube_position,
    "CUBE_WEIGHT": report_cube_weight,
    "BIN_TARE_WEIGHT": report_bin_tare_weight,
    "GRASP_CONFIRMED": confirm_grasp,
    "PLACE_CONFIRMED": confirm_place,
    "ARM_STOPPED": confirm_arm_stopped,
    "CUBE_RECOVERED": report_cube_recovered,
    "AGV_ARRIVED": confirm_arrival,
    "EMPTY_AGV_ARRIVED": confirm_vehicle_position,
    "LOADING_CONFIRMED": confirm_loading,
    "UNLOADING_CONFIRMED": confirm_unloading,
    "AGV_STOPPED": confirm_agv_stopped,
    "HANDOVER_CONFIRMED": confirm_cargo_handover,
    "HANDOVER_CANCELLED": confirm_handover_cancelled,
    "RECOVERY_UNLOAD_CONFIRMED": confirm_recovery_unload,
}

ISAAC_FUNCTIONS = {
    "CREATE_ISAAC_ARM": IsaacBridge.create_franka,
    "CREATE_ISAAC_CAMERA": IsaacBridge.create_camera,
    "CREATE_ISAAC_BIN": IsaacBridge.create_bin,
    "INITIALIZE_ARM_POSES": IsaacBridge.initialize_arm_poses,
    "BIND_CAMERA": IsaacBridge.bind_camera,
    "BIND_ARM_CONTROLLER": IsaacBridge.bind_franka,
    "BIND_ACTION_HANDLER": IsaacBridge.bind_handler,
    "OBSERVE_CUBE": IsaacBridge.observe_cube,
    "DISPATCH_ACTIONS": IsaacBridge.dispatch_pending,
    "RECEIVE_REPORT": IsaacBridge.receive_report,
}


def create_factory(catalog=None, configuration=None):
    """每個工廠建立一次，再將回傳的同一 state 傳給五個情境的全部功能。"""
    state = FactoryState()
    if configuration is not None:
        load_configuration(state, catalog or {}, configuration)
    elif catalog is not None:
        configure_catalog(state, catalog)
    return state


def get_operation_catalog(include_trusted=False):
    """回傳操作名稱、函式名稱、必要及選用參數、預設值與相對本庫的實作位置。"""
    groups = [("LLM_OPERATION", OPERATIONS)]
    if include_trusted:
        groups.extend([("TRUSTED_CONFIGURATION", CONFIGURATION_FUNCTIONS), ("TRUSTED_REPORT", REPORT_HANDLERS)])
        groups.append(("TRUSTED_ISAAC", ISAAC_FUNCTIONS))
    root = Path(__file__).resolve().parent
    records = []
    for kind, table in groups:
        for name, function in table.items():
            params = {n: p for n, p in signature(function).parameters.items() if n not in {"state", "self"}}
            records.append({"op": name, "kind": kind, "function": function.__name__,
                            "required_fields": [n for n, p in params.items() if p.default is Parameter.empty],
                            "optional_fields": {n: p.default for n, p in params.items() if p.default is not Parameter.empty},
                            "implementation": str(Path(getsourcefile(unwrap(function))).resolve().relative_to(root)),
                            "description": function.__doc__ or ""})
    return records


__all__ = sorted({f.__name__ for table in (OPERATIONS, CONFIGURATION_FUNCTIONS, REPORT_HANDLERS)
                  for f in table.values()} | {
    "FactoryState", "FactoryError", "IsaacBridge", "FrankaKinematicPickController", "ConveyorKinematicController",
    "create_factory", "get_operation_catalog", "OPERATIONS", "CONFIGURATION_FUNCTIONS", "REPORT_HANDLERS", "ISAAC_FUNCTIONS",
    "SOURCE_LIBRARY_VERSION", "PLAN_SCHEMA_VERSION", "parse_plan_json", "validate_plan", "execute_plan",
    "build_system_prompt", "plan_instruction", "execute_instruction", "classify_rgb_patch_against_palette", "replicator_render_step",
})
