"""重播 G1-R008 的兩次工具呼叫，沿用原實驗的參數檢查並對照實際回傳。"""
import inspect

from scene_source import ALIASES, factory
from shipping_intent import explicit_fields, missing_fields, matches

# Recorded Ollama tool calls for the film. No live model or experiment files required.
CASE = {'id': 'G1-R008',
 'instruction': '我打算每三個派一次車，BIN_03 由 STATION_A 出貨，到 STATION_B 再卸貨。',
 'turns': [{'calls': [{'index': 0, 'name': 'get_bin_load', 'arguments': {'bin_id': 'BIN_03'}}],
            'result': {'status': 'OK',
                       'bin_id': 'BIN_03',
                       'load': {'count': 0,
                                'weight_kg': 0,
                                'tare_weight_kg': None,
                                'status': 'OPEN',
                                'waybill_id': None,
                                'missing_weight_cube_ids': [],
                                'location_id': 'STATION_A'}}},
           {'calls': [{'index': 0,
                       'name': 'configure_shipping',
                       'arguments': {'bin_id': 'BIN_03',
                                     'metric': 'COUNT',
                                     'threshold': 3,
                                     'origin_station_id': 'STATION_A',
                                     'destination_station_id': 'STATION_B'}}],
            'result': {'status': 'CONFIGURED',
                       'code': 'NO_CONFIRMED_CARGO',
                       'shipping_status': 'WAITING',
                       'waybill_id': None,
                       'message': 'The rule is saved. No cargo has been confirmed in the bin.'}}]}

CONFIGURE = "configure_shipping"
QUERY = "get_bin_load"


# Preserve the library code and translate its explanations at the tool boundary.
MESSAGES = {
    "CLARIFICATION_REQUIRED": "The user must explicitly supply or confirm the missing fields first.",
    "UNCONFIRMED_ARGUMENT": "The proposed value does not match the user's explicit instruction.",
    "SAME_STATION": "Pickup and destination must be different stations.",
    "BIN_ALREADY_SHIPPED": "This bin already has a waybill. Its shipping rule cannot be changed.",
    "MISSING_CUBE_WEIGHTS": "The rule is saved. Some cubes lack measured weights. No waybill was issued.",
    "INVALID_METRIC": "Use COUNT or WEIGHT_KG.",
    "UNKNOWN_ID": "Unknown bin or station ID.",
    "BIN_NOT_AT_ORIGIN": "The bin is not at the specified pickup station.",
    "INVALID_OPERATION_FIELDS": "Supply only the required fields and all of them.",
    "UNAPPROVED_OPERATION": "This tool is not available.",
    "MULTIPLE_TOOL_CALLS": "Submit only one tool call per turn.",
    "INVALID_ARGUMENT": "The tool argument format is invalid.",
    "NO_CONFIRMED_CARGO": "The rule is saved. No cargo has been confirmed in the bin.",
    "THRESHOLD_NOT_REACHED": "The rule is saved. The shipping threshold has not been reached.",
}


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def reject(code, args=None):
    if code == "INVALID_NUMBER":
        text = ("COUNT requires a positive integer." if args.get("metric") == "COUNT"
                else "WEIGHT_KG requires a positive finite number of kilograms.")
    else:
        text = MESSAGES.get(code, "The factory rejected the request.")
    return {"status": "REJECTED", "code": code, "message": text}


def invoke(state, name, args, *, instruction=""):
    """Dispatch only two registered functions. Model input never reaches report handlers."""
    if name not in (QUERY, CONFIGURE):
        return reject("UNAPPROVED_OPERATION")
    if not isinstance(args, dict):
        return reject("INVALID_ARGUMENT")
    # Never infer authorization from the latest model response or from a bin query.
    fields = explicit_fields(instruction)
    missing = missing_fields(fields)
    if name == CONFIGURE and missing:
        return {**reject("CLARIFICATION_REQUIRED"), "missing_fields": missing}
    if name == QUERY and (not fields.get("bin_id") or args.get("bin_id") != fields["bin_id"]):
        return reject("UNCONFIRMED_ARGUMENT")
    fn = factory.get_bin_load if name == QUERY else factory.configure_shipping
    try:
        inspect.signature(fn).bind(state, **args)
    except TypeError:
        return reject("INVALID_OPERATION_FIELDS")
    params = dict(args)
    for key, value in args.items():
        if key.endswith("_id"):
            prefix = "BIN_" if key == "bin_id" else "STATION_"
            if not isinstance(value, str) or not value.startswith(prefix) or value not in ALIASES:
                return reject("UNKNOWN_ID")
            params[key] = ALIASES[value]
    if name == CONFIGURE and not isinstance(params["metric"], str):
        return reject("INVALID_METRIC")
    if name == CONFIGURE and not matches(fields, args):
        return reject("UNCONFIRMED_ARGUMENT")
    before = state.snapshot()
    try:
        result = fn(state, **params)
    except factory.FactoryError as error:
        check(state.snapshot() == before, "Rejected call changed state")
        return reject(error.code, args)
    except OverflowError:
        check(state.snapshot() == before, "Invalid number changed state")
        return reject("INVALID_NUMBER", args)
    if name == QUERY:
        public = {key: result[key] for key in ("count", "weight_kg", "tare_weight_kg", "status",
                                                "waybill_id", "missing_weight_cube_ids")}
        reverse = {v: k for k, v in ALIASES.items()}
        public["location_id"] = reverse.get(result["location_id"], result["location_id"])
        return {"status": "OK", "bin_id": args["bin_id"], "load": public}
    shipping = result["shipping"]
    code = shipping.get("reason", shipping["status"])
    blocked = code == "MISSING_CUBE_WEIGHTS"
    status = "BLOCKED" if blocked else "CONFIGURED"
    answer = {"status": status, "code": code, "shipping_status": shipping["status"],
              "waybill_id": shipping["waybill_id"], "message": MESSAGES.get(code, "Rule saved.")}
    if blocked:
        answer["missing_weight_cube_ids"] = shipping["missing_weight_cube_ids"]
    return answer
